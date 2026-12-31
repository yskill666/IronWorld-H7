#!/usr/bin/env python3
"""
HeavyRobot 通用双环位置-速度 SWD 自动调参脚本（OpenOCD TCL 后端）
================================================================
适用模块（统一同一套 28B 控制结构体 + 24B 反馈结构体）：
  - gimbal   : 云台 Yaw GM6020（安全往返，默认 ±25°）
  - vtx      : 图传抬升 2×M2006（安全往返，默认 ±60°）
  - gantry_x : 龙门架前后 X 轴 2×M2006（安全往返，默认 ±60°）
  - gantry_z : 龙门架抬升 Z 轴 2×M2006（安全往返，默认 ±60°）
  - shoot    : 拨盘 M3508（无限位单向 +60° 阶跃）

安全同步机制：
  1. 单片机通过 fb 结构体实时上报自身的软限位 [limit_min_deg, limit_max_deg]（唯一数据源）。
  2. 脚本下发的是“绝对目标角度 target_deg”（幂等，不累计漂移），下发前严格钳制在
     [limit_min_deg + margin, limit_max_deg - margin] 内，绝不发超限目标。
  3. 单片机收到后仍走自身业务的软限位钳制，双保险不绕过。
  4. 复用 OpenOCD TCL (127.0.0.1:6666) 后端，兼容 EmberProbe WinUSB J-Link 驱动。

依赖：
  pip install pyelftools numpy scipy

运行示例：
  python auto_tune_pos_swd.py --module gimbal   --elf build/Debug/NewWorld.STM32H723VGT6.elf --auto-openocd
  python auto_tune_pos_swd.py --module vtx      --elf build/Debug/NewWorld.STM32H723VGT6.elf --auto-openocd
  python auto_tune_pos_swd.py --module gantry_x --elf build/Debug/Slave.STM32H723VGT6.elf    --auto-openocd
  python auto_tune_pos_swd.py --module gantry_z --elf build/Debug/Slave.STM32H723VGT6.elf    --auto-openocd
"""

from __future__ import annotations

import argparse
import csv
import socket
import struct
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
from elftools.elf.elffile import ELFFile
from scipy.optimize import minimize


# ==================== 1. 与单片机 C 结构体严格对齐的内存布局 ====================
# typedef struct {
#     uint32_t enable;
#     float    target_deg;     /* 绝对目标角度（由脚本严格限幅在软限位内） */
#     float    angle_kp;
#     float    angle_ki;
#     float    angle_max_rpm;
#     float    speed_kp;
#     uint32_t apply_seq;
# } pos_tune_t; -> 28 bytes (7 x uint32)
TUNE_FMT = "<IfffffI"
TUNE_WORDS = 7

# typedef struct {
#     float    target_deg;     /* 单片机软限位钳制后的实际目标角度 */
#     float    actual_deg;
#     int16_t  speed_rpm;
#     int16_t  cmd;
#     uint32_t active;         /* 1=安全档位激活；0=已断开 */
#     float    limit_min_deg;  /* 单片机上报的软限位下限（无软限位时与 max 相等） */
#     float    limit_max_deg;  /* 单片机上报的软限位上限 */
# } pos_tune_fb_t; -> 24 bytes (6 x uint32)
FB_FMT = "<ffhhIff"
FB_WORDS = 6


@dataclass
class ModulePreset:
    tune_sym: str
    fb_sym: str
    step_deg: float
    bidirectional: bool
    settle_band_deg: float
    trial_s: float
    rest_s: float
    margin_deg: float
    x0: Tuple[float, float, float, float]  # (angle_kp, angle_ki, angle_max_rpm, speed_kp)
    bounds: Tuple[Tuple[float, float], ...]


PRESETS: Dict[str, ModulePreset] = {
    "gimbal": ModulePreset(
        tune_sym="g_gimbal_tune",
        fb_sym="g_gimbal_tune_fb",
        step_deg=12.0,
        bidirectional=True,
        settle_band_deg=0.8,
        trial_s=0.60,
        rest_s=0.20,
        margin_deg=2.0,
        # 基于实测静摩擦 (~4200) 与内环安全上限：speed_kp 严禁超 80，angle_kp 严禁逼近 100
        # 适配当前固件 GIMBAL_YAW_LIMIT_DEG=±15°（余量 2° -> 安全区间 ±13°，12° 步长从 0° 起步不碰边）
        x0=(40.0, 50.0, 100.0, 65.0),
        bounds=((15.0, 65.0), (0.0, 120.0), (60.0, 120.0), (40.0, 80.0)),
    ),
    "vtx": ModulePreset(
        tune_sym="g_vtx_tune",
        fb_sym="g_vtx_tune_fb",
        step_deg=60.0,
        bidirectional=True,
        settle_band_deg=1.0,
        trial_s=0.70,
        rest_s=0.20,
        margin_deg=5.0,
        x0=(150.0, 30.0, 1800.0, 12.0),
        bounds=((40.0, 320.0), (0.0, 120.0), (800.0, 3000.0), (6.0, 24.0)),
    ),
    "gantry_x": ModulePreset(
        tune_sym="g_gantry_x_tune",
        fb_sym="g_gantry_x_tune_fb",
        step_deg=60.0,
        bidirectional=True,
        settle_band_deg=1.0,
        trial_s=0.70,
        rest_s=0.20,
        margin_deg=5.0,
        x0=(120.0, 30.0, 1800.0, 12.0),
        bounds=((40.0, 300.0), (0.0, 120.0), (800.0, 3000.0), (6.0, 24.0)),
    ),
    "gantry_z": ModulePreset(
        tune_sym="g_gantry_z_tune",
        fb_sym="g_gantry_z_tune_fb",
        step_deg=60.0,
        bidirectional=True,
        settle_band_deg=1.0,
        trial_s=0.75,
        rest_s=0.20,
        margin_deg=5.0,
        x0=(120.0, 30.0, 1800.0, 12.0),
        bounds=((40.0, 300.0), (0.0, 120.0), (800.0, 3000.0), (6.0, 24.0)),
    ),
    "shoot": ModulePreset(
        tune_sym="g_shoot_tune",
        fb_sym="g_shoot_tune_fb",
        step_deg=60.0,
        bidirectional=False,  # 拨盘无限位，只朝正方向连打 +60°
        settle_band_deg=1.0,
        trial_s=0.45,
        rest_s=0.15,
        margin_deg=0.0,
        x0=(100.0, 20.0, 2800.0, 12.0),
        bounds=((40.0, 260.0), (0.0, 100.0), (1500.0, 4200.0), (6.0, 22.0)),
    ),
}


@dataclass
class TrialMetrics:
    trial_id: int
    angle_kp: float
    angle_ki: float
    angle_max_rpm: float
    speed_kp: float
    target_deg: float
    cost: float
    settle_ms: float
    overshoot_deg: float
    ss_err_deg: float
    max_rpm: int
    cmd_jitter: float


def find_elf_symbols(elf_path: Path, names: List[str]) -> Dict[str, int]:
    found: Dict[str, int] = {}
    with elf_path.open("rb") as f:
        elf = ELFFile(f)
        symtab = elf.get_section_by_name(".symtab")
        if symtab is None:
            raise RuntimeError(f"{elf_path} 缺少 .symtab，请使用带调试信息的 Debug ELF")
        for sym in symtab.iter_symbols():
            if sym.name in names:
                found[sym.name] = int(sym["st_value"])
    missing = [n for n in names if n not in found]
    if missing:
        raise RuntimeError(
            f"在 {elf_path} 中未找到符号 {missing}，请确认已加入对应 C 调参钩子并重新编译"
        )
    return found


# ==================== 2. OpenOCD TCL 内存读写后端 ====================

class OpenOCDMemBackend:
    """通过 OpenOCD TCL RPC (127.0.0.1:6666) 不停机读写 RAM，兼容 WinUSB J-Link。"""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 6666,
        auto_launch: bool = False,
        openocd_bin: str = "openocd",
        speed_khz: int = 1000,
        log_path: Path = Path("tune_output/openocd.log"),
    ) -> None:
        self.proc: Optional[subprocess.Popen] = None
        self.log_file = None

        if auto_launch:
            log_path.parent.mkdir(parents=True, exist_ok=True)
            self.log_file = log_path.open("w", encoding="utf-8")
            cmd = [
                openocd_bin,
                "-f", "interface/jlink.cfg",
                "-c", "transport select swd",
                "-c", f"adapter speed {speed_khz}",
                "-f", "target/stm32h7x.cfg",
            ]
            print(f"[OpenOCD] 启动中 (日志: {log_path})")
            self.proc = subprocess.Popen(cmd, stdout=self.log_file, stderr=self.log_file)
            deadline = time.time() + 6.0
            while time.time() < deadline:
                if self.proc.poll() is not None:
                    self._close_log()
                    err_txt = log_path.read_text(encoding="utf-8", errors="ignore")
                    raise RuntimeError(f"OpenOCD 启动失败：\n{err_txt}")
                try:
                    test_sock = socket.create_connection((host, port), timeout=0.3)
                    test_sock.close()
                    break
                except OSError:
                    time.sleep(0.15)
            else:
                self.close()
                raise RuntimeError(f"等待 OpenOCD 端口 {port} 超时，请查看 {log_path}")

        self.sock = socket.create_connection((host, port), timeout=3.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def _close_log(self) -> None:
        if self.log_file is not None:
            try:
                self.log_file.close()
            except OSError:
                pass
            self.log_file = None

    def _rpc(self, command: str) -> str:
        payload = (command + "\x1a").encode("ascii")
        self.sock.sendall(payload)
        chunks = bytearray()
        while True:
            data = self.sock.recv(4096)
            if not data:
                raise RuntimeError("OpenOCD TCL 连接已断开")
            idx = data.find(b"\x1a")
            if idx != -1:
                chunks.extend(data[:idx])
                break
            chunks.extend(data)
        return chunks.decode("ascii", errors="ignore").strip()

    def read_u32(self, addr: int, count: int) -> List[int]:
        raw = self._rpc(f"mdw 0x{addr:08x} {count}")
        values: List[int] = []
        for line in raw.splitlines():
            if ":" not in line:
                continue
            _, rhs = line.split(":", 1)
            for tok in rhs.split():
                values.append(int(tok, 16))
        if len(values) < count:
            raise RuntimeError(f"mdw 读取不足: 期望 {count}，实际 {len(values)}，响应: {raw}")
        return values[:count]

    def write_u32(self, addr: int, words: List[int]) -> None:
        for i, w in enumerate(words):
            self._rpc(f"mww 0x{addr + i * 4:08x} 0x{w & 0xFFFFFFFF:08x}")

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass
        if self.proc is not None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=2.0)
            except Exception:
                self.proc.kill()
            self.proc = None
        self._close_log()


# ==================== 3. 限位同步、目标规划与评分 ====================

def clamp_params(params: Tuple[float, ...], bounds: Tuple[Tuple[float, float], ...]) -> Tuple[float, float, float, float]:
    out = [float(np.clip(v, lo, hi)) for v, (lo, hi) in zip(params, bounds)]
    return (out[0], out[1], out[2], out[3])


def resolve_safe_limits(
    mcu_min: float,
    mcu_max: float,
    margin_deg: float,
    cli_min: Optional[float],
    cli_max: Optional[float],
) -> Optional[Tuple[float, float]]:
    """合并单片机上报软限位与可选 CLI 限位，返回 (safe_min, safe_max)；无限位轴返回 None。"""
    has_mcu_limit = (mcu_max > mcu_min + 1e-3)
    if not has_mcu_limit and cli_min is None and cli_max is None:
        return None

    lo = (mcu_min + margin_deg) if has_mcu_limit else cli_min
    hi = (mcu_max - margin_deg) if has_mcu_limit else cli_max

    if cli_min is not None:
        lo = cli_min if lo is None else max(lo, cli_min)
    if cli_max is not None:
        hi = cli_max if hi is None else min(hi, cli_max)

    if lo is None or hi is None or hi <= lo:
        raise RuntimeError(
            f"有效安全行程为空: mcu=[{mcu_min:.2f}, {mcu_max:.2f}], margin={margin_deg:.2f}, "
            f"cli=[{cli_min}, {cli_max}] -> [{lo}, {hi}]"
        )
    return (float(lo), float(hi))


def plan_next_target(
    current_actual: float,
    step_deg: float,
    direction: float,
    bidirectional: bool,
    safe_limits: Optional[Tuple[float, float]],
) -> Tuple[float, float, float]:
    """
    计算下一次绝对目标角度，严格保证不超出 safe_limits。
    返回: (cmd_target_deg, signed_step_deg, next_direction)
    """
    if safe_limits is None:
        cmd_target = current_actual + step_deg * direction
        next_dir = -direction if bidirectional else direction
        return cmd_target, cmd_target - current_actual, next_dir

    safe_min, safe_max = safe_limits
    # 优先按当前方向走一步；若越界则自动反向
    cand = current_actual + step_deg * direction
    chosen_dir = direction
    if cand < safe_min or cand > safe_max:
        alt_dir = -direction
        alt_cand = current_actual + step_deg * alt_dir
        if safe_min <= alt_cand <= safe_max:
            cand = alt_cand
            chosen_dir = alt_dir
        else:
            # 两个方向满步长都会触边：取剩余空间更大的一侧并钳制到边界
            room_pos = safe_max - current_actual
            room_neg = current_actual - safe_min
            if room_pos >= room_neg:
                cand = safe_max
                chosen_dir = 1.0
            else:
                cand = safe_min
                chosen_dir = -1.0

    cmd_target = float(np.clip(cand, safe_min, safe_max))
    actual_step = cmd_target - current_actual
    if abs(actual_step) < max(5.0, 0.35 * step_deg):
        raise RuntimeError(
            f"当前角度 {current_actual:.2f}° 可用步长仅 {actual_step:.2f}°，"
            f"安全区间 [{safe_min:.2f}°, {safe_max:.2f}°] 过窄，请调小 --step-deg 或检查限位"
        )

    next_dir = -chosen_dir if bidirectional else chosen_dir
    return cmd_target, actual_step, next_dir


def evaluate_response(
    samples: List[Tuple[float, float, float, int, int]],
    start_actual: float,
    target_deg: float,
    signed_step_deg: float,
    band_deg: float,
    trial_s: float,
) -> Tuple[float, float, float, float, int, float]:
    if len(samples) < 5:
        return 1e6, trial_s * 1000.0, 999.0, 999.0, 0, 9999.0

    sign = 1.0 if signed_step_deg >= 0.0 else -1.0
    t0 = samples[0][0]

    ts = np.array([s[0] - t0 for s in samples])
    acts = np.array([s[2] for s in samples])
    rpms = np.array([s[3] for s in samples])
    cmds = np.array([s[4] for s in samples], dtype=np.float64)

    overshoot = float(np.max(sign * (acts - target_deg)))
    overshoot = max(0.0, overshoot)

    outside = np.where(np.abs(acts - target_deg) > band_deg)[0]
    if len(outside) == 0:
        settle_ms = 0.0
    elif outside[-1] + 1 < len(ts):
        settle_ms = float(ts[outside[-1] + 1] * 1000.0)
    else:
        settle_ms = float(trial_s * 1000.0)

    tail_n = max(3, len(acts) // 5)
    ss_err = float(abs(np.mean(acts[-tail_n:]) - target_deg))
    max_rpm = int(np.max(np.abs(rpms)))
    cmd_jitter = float(np.std(np.diff(cmds[-tail_n:]))) if tail_n >= 3 else 0.0

    # 综合代价：稳定时间 + 重罚过冲（目标 < 1°） + 稳态误差 + 指令抖动
    cost = (
        0.015 * settle_ms
        + 1.80 * overshoot
        + (5.0 * (overshoot - 1.5) if overshoot > 1.5 else 0.0)
        + 4.0 * ss_err
        + 0.002 * cmd_jitter
    )
    if abs(acts[-1] - start_actual) < 0.25 * abs(signed_step_deg):
        cost += 50.0  # 几乎没动（可能未使能或安全档被拨开）

    return cost, settle_ms, overshoot, ss_err, max_rpm, cmd_jitter


def write_tune_cmd(
    backend: OpenOCDMemBackend,
    tune_addr: int,
    enable: int,
    target_deg: float,
    params: Tuple[float, float, float, float],
    seq: int,
) -> None:
    akp, aki, amax, skp = params
    blob = struct.pack(TUNE_FMT, enable, target_deg, akp, aki, amax, skp, seq)
    words = list(struct.unpack(f"<{TUNE_WORDS}I", blob))
    backend.write_u32(tune_addr, words)


def read_fb(backend: OpenOCDMemBackend, fb_addr: int) -> Tuple[float, float, int, int, int, float, float]:
    words = backend.read_u32(fb_addr, FB_WORDS)
    blob = struct.pack(f"<{FB_WORDS}I", *words)
    return struct.unpack(FB_FMT, blob)


def run_optimization(args: argparse.Namespace) -> None:
    preset = PRESETS[args.module]
    step_deg = args.step_deg if args.step_deg is not None else preset.step_deg
    margin_deg = args.margin_deg if args.margin_deg is not None else preset.margin_deg

    elf_path = Path(args.elf)
    syms = find_elf_symbols(elf_path, [preset.tune_sym, preset.fb_sym])
    tune_addr = syms[preset.tune_sym]
    fb_addr = syms[preset.fb_sym]
    print(f"[{args.module}] 符号解析成功: {preset.tune_sym}=0x{tune_addr:08x}, {preset.fb_sym}=0x{fb_addr:08x}")

    out_dir = Path("tune_output")
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / f"tune_{args.module}_{int(time.time())}.csv"

    backend = OpenOCDMemBackend(
        host=args.host,
        port=args.port,
        auto_launch=args.auto_openocd,
        openocd_bin=args.openocd_bin,
        speed_khz=args.speed_khz,
        log_path=out_dir / "openocd.log",
    )

    seq = 1
    direction = 1.0
    history: List[TrialMetrics] = []
    trial_counter = 0
    last_actual = 0.0

    try:
        # 初始安全检查与软限位同步
        _, actual0, _, _, active, mcu_min, mcu_max = read_fb(backend, fb_addr)
        last_actual = actual0
        safe_limits = resolve_safe_limits(mcu_min, mcu_max, margin_deg, args.min_deg, args.max_deg)
        if safe_limits is not None:
            print(
                f"[限位同步] 单片机软限位=[{mcu_min:.2f}°, {mcu_max:.2f}°], "
                f"脚本安全区间=[{safe_limits[0]:.2f}°, {safe_limits[1]:.2f}°] (余量 {margin_deg:.1f}°)"
            )
        else:
            print("[限位同步] 当前模块为无限位轴")
        print(f"[安全检查] 当前 actual_deg={actual0:.2f}°, active={active} (如 active=0 请先将遥控器拨到工作档)")

        def objective(raw_x: np.ndarray) -> float:
            nonlocal seq, direction, trial_counter, last_actual
            if trial_counter >= args.max_trials:
                return 1e6

            params = clamp_params(tuple(raw_x), preset.bounds)
            _, start_act, _, _, act_flag, cur_min, cur_max = read_fb(backend, fb_addr)
            last_actual = start_act
            if act_flag == 0:
                raise RuntimeError("遥控器安全开关未激活 (active==0)，自动中止调参！")

            # 每次试验前都重新用单片机当前软限位校验一次，确保绝不越界
            cur_safe_limits = resolve_safe_limits(cur_min, cur_max, margin_deg, args.min_deg, args.max_deg)
            cmd_target, signed_step, direction = plan_next_target(
                start_act, step_deg, direction, preset.bidirectional, cur_safe_limits
            )

            seq += 1
            write_tune_cmd(backend, tune_addr, 1, cmd_target, params, seq)

            samples: List[Tuple[float, float, float, int, int]] = []
            t_start = time.perf_counter()
            while (time.perf_counter() - t_start) < preset.trial_s:
                now = time.perf_counter()
                tgt, act, rpm, cmd, act_flag, _, _ = read_fb(backend, fb_addr)
                last_actual = act
                if act_flag == 0:
                    raise RuntimeError("遥控器安全开关已断开 (active==0)，自动中止调参！")
                samples.append((now, tgt, act, rpm, cmd))

            # 使用单片机实际生效（经软限位钳制后）的最终目标值做评分
            effective_target = samples[-1][1] if samples else cmd_target
            cost, settle_ms, os_deg, ss_err, max_rpm, jitter = evaluate_response(
                samples, start_act, effective_target, signed_step, preset.settle_band_deg, preset.trial_s
            )

            trial_counter += 1
            m = TrialMetrics(
                trial_id=trial_counter,
                angle_kp=params[0],
                angle_ki=params[1],
                angle_max_rpm=params[2],
                speed_kp=params[3],
                target_deg=effective_target,
                cost=cost,
                settle_ms=settle_ms,
                overshoot_deg=os_deg,
                ss_err_deg=ss_err,
                max_rpm=max_rpm,
                cmd_jitter=jitter,
            )
            history.append(m)
            print(
                f"Trial {trial_counter:2d}/{args.max_trials} | tgt={m.target_deg:7.2f}° | "
                f"aKp={m.angle_kp:6.1f} aKi={m.angle_ki:5.1f} maxRPM={m.angle_max_rpm:6.0f} sKp={m.speed_kp:5.1f} | "
                f"settle={m.settle_ms:5.0f}ms OS={m.overshoot_deg:5.2f}° SS={m.ss_err_deg:5.2f}° | cost={m.cost:6.2f}"
            )
            time.sleep(preset.rest_s)
            return cost

        print(f"\n开始 [{args.module}] 自动调参（最多 {args.max_trials} 次，按 Ctrl+C 随时急停）...")
        # 构造较大初始单纯形（按各维度搜索区间的 35% 展开），避免默认 5% 步长在局部原地打转
        x0_arr = np.array(preset.x0, dtype=np.float64)
        simplex = np.tile(x0_arr, (len(x0_arr) + 1, 1))
        for i, (lo, hi) in enumerate(preset.bounds):
            delta = 0.35 * (hi - lo)
            cand = x0_arr[i] + delta
            if cand > hi:
                cand = max(lo, x0_arr[i] - delta)
            simplex[i + 1, i] = cand

        minimize(
            objective,
            x0=x0_arr,
            method="Nelder-Mead",
            options={"initial_simplex": simplex, "maxfev": args.max_trials, "xatol": 1.0, "fatol": 0.1},
        )
    except KeyboardInterrupt:
        print("\n[急停] 收到 Ctrl+C，正在清零调参使能...")
    finally:
        try:
            write_tune_cmd(backend, tune_addr, 0, last_actual, preset.x0, seq + 1)
        except Exception:
            pass
        backend.close()

    if not history:
        print("没有完成任何有效采样。")
        return

    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["trial", "target_deg", "angle_kp", "angle_ki", "angle_max_rpm", "speed_kp", "cost", "settle_ms", "overshoot_deg", "ss_err_deg", "max_rpm", "cmd_jitter"])
        for m in history:
            w.writerow([m.trial_id, f"{m.target_deg:.2f}", f"{m.angle_kp:.2f}", f"{m.angle_ki:.2f}", f"{m.angle_max_rpm:.1f}", f"{m.speed_kp:.2f}", f"{m.cost:.3f}", f"{m.settle_ms:.1f}", f"{m.overshoot_deg:.3f}", f"{m.ss_err_deg:.3f}", m.max_rpm, f"{m.cmd_jitter:.1f}"])

    best = min(history, key=lambda x: x.cost)
    print("\n================ 最优参数 ================")
    print(f"模块           : {args.module}")
    print(f"angle_kp       : {best.angle_kp:.2f}f")
    print(f"angle_ki       : {best.angle_ki:.2f}f")
    print(f"angle_max_rpm  : {best.angle_max_rpm:.1f}f")
    print(f"speed_kp       : {best.speed_kp:.2f}f")
    print(f"实测指标       : settle={best.settle_ms:.0f}ms, OS={best.overshoot_deg:.2f}°, SS={best.ss_err_deg:.3f}°, maxRPM={best.max_rpm}")
    print(f"完整记录已保存 : {csv_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="HeavyRobot 通用双环 SWD 自动调参工具（软限位同步版）")
    parser.add_argument("--module", required=True, choices=list(PRESETS.keys()), help="要调参的模块名")
    parser.add_argument("--elf", required=True, help="带调试符号的 Debug ELF 路径")
    parser.add_argument("--max-trials", type=int, default=20, help="最大试验次数")
    parser.add_argument("--step-deg", type=float, default=None, help="覆盖默认阶跃幅值 (度)")
    parser.add_argument("--min-deg", type=float, default=None, help="额外收紧脚本侧下限 (度)")
    parser.add_argument("--max-deg", type=float, default=None, help="额外收紧脚本侧上限 (度)")
    parser.add_argument("--margin-deg", type=float, default=None, help="相对单片机软限位的安全余量 (默认 5°)")
    parser.add_argument("--auto-openocd", action="store_true", help="自动拉起 OpenOCD（兼容 WinUSB）")
    parser.add_argument("--openocd-bin", default="openocd", help="OpenOCD 可执行文件名或路径")
    parser.add_argument("--speed-khz", type=int, default=1000, help="SWD 时钟速率 (kHz)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=6666)
    args = parser.parse_args()
    run_optimization(args)


if __name__ == "__main__":
    main()