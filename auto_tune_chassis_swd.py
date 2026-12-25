#!/usr/bin/env python3
"""
HeavyRobot 底盘四轮速度环 SWD 在线自动调参脚本（WinUSB / OpenOCD + J-Link 双后端）
================================================================================
适配 Windows 下 EmberProbe (WinUSB 驱动) 环境：
  - 默认使用 OpenOCD 后端（原生支持 WinUSB 驱动的 J-Link，无需改动任何驱动！）
  - 通过 OpenOCD TCL 端口 (127.0.0.1:6666) 不停机在线读写 STM32H7 RAM
  - 仍保留 --backend jlink 供 SEGGER 原版驱动使用

安全前提（务必确认）：
  1. 机器必须完全架空，四个麦轮悬空不接触桌面/地面！
  2. 先确保 EmberProbe Live Watch 已停止（避免争抢同一个 J-Link USB 口）。
  3. 单片机侧保留 DR16 硬急停：左拨杆 sw_l 拨离中位或关遥控器会立刻强制停机。
  4. 任意时刻按 Ctrl+C 会自动把 enable 和 step_rpm 写 0。

依赖安装：
  pip install pyelftools numpy scipy matplotlib

运行方式：
  python auto_tune_chassis_swd.py --elf build/Debug/NewWorld.STM32H723VGT6.elf --auto-openocd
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
#     float    step_rpm;
#     float    kp;
#     float    ki;
#     float    kd;
#     float    kf;
#     uint32_t apply_seq;
# } chassis_tune_t;  -> 28 bytes (7 x uint32)
TUNE_FMT = "<IfffffI"
TUNE_WORDS = 7

# typedef struct {
#     float   target[4];
#     int16_t speed[4];
#     int16_t cmd[4];
# } chassis_dbg_t;   -> 32 bytes (8 x uint32)
DBG_FMT = "<4f4h4h"
DBG_WORDS = 8

# 参数搜索安全边界（防止优化器试探出狂暴发散值）
BOUNDS = {
    "kp": (2.0, 35.0),
    "ki": (0.0, 300.0),
    "kd": (0.0, 0.2),
    "kf": (0.0, 5.0),
}


@dataclass
class TrialMetrics:
    kp: float
    ki: float
    kd: float
    kf: float
    cost: float
    ss_err_rpm: float
    overshoot_rpm: float
    rise_time_ms: float
    cmd_jitter: float
    saturated: bool


def find_elf_symbols(elf_path: Path, names: List[str]) -> Dict[str, int]:
    """从 .elf 符号表中读取全局结构体地址。"""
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
            f"在 {elf_path} 中未找到符号 {missing}，请确认已添加 g_chassis_tune 并重新编译"
        )
    return found


# ==================== 2. 内存读写后端（OpenOCD / J-Link） ====================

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
        self.log_path = log_path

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
            print(f"[OpenOCD] 正在启动 (日志: {log_path}): {' '.join(cmd)}")
            # 输出全部写文件，彻底避免 Windows PIPE 缓冲满导致 OpenOCD 卡死
            self.proc = subprocess.Popen(
                cmd,
                stdout=self.log_file,
                stderr=self.log_file,
            )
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
            except Exception:
                pass
            self.log_file = None

    def _rpc(self, command: str) -> str:
        self.sock.sendall((command + "\x1a").encode("ascii"))
        chunks: List[bytes] = []
        try:
            while True:
                data = self.sock.recv(4096)
                if not data:
                    raise RuntimeError(f"OpenOCD 连接已断开，请查看 {self.log_path}")
                if b"\x1a" in data:
                    head, _ = data.split(b"\x1a", 1)
                    chunks.append(head)
                    break
                chunks.append(data)
        except TimeoutError as exc:
            raise TimeoutError(
                f"OpenOCD 指令超时: {command}（可查看 {self.log_path}，或加 --speed 500 降低 SWD 时钟抗干扰）"
            ) from exc
        return b"".join(chunks).decode("ascii", errors="ignore").strip()

    def write_bytes(self, addr: int, data: bytes) -> None:
        words = struct.unpack(f"<{len(data) // 4}I", data)
        word_str = " ".join(f"0x{w:08x}" for w in words)
        self._rpc(f"write_memory 0x{addr:08x} 32 {{{word_str}}}")

    def read_bytes(self, addr: int, size: int) -> bytes:
        count = size // 4
        resp = self._rpc(f"read_memory 0x{addr:08x} 32 {count}")
        tokens = resp.split()
        if len(tokens) < count:
            raise RuntimeError(f"OpenOCD 读内存返回异常: {resp!r}")
        words = [int(tok, 16) for tok in tokens[:count]]
        return struct.pack(f"<{count}I", *words)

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
                try:
                    self.proc.kill()
                except Exception:
                    pass
        self._close_log()


class JLinkMemBackend:
    """SEGGER 原版驱动后端（仅当未刷 WinUSB 驱动时使用）。"""

    def __init__(self, device: str, speed_khz: int) -> None:
        try:
            import pylink
        except ImportError as exc:
            raise SystemExit("缺少 pylink-square，请先 pip install pylink-square") from exc
        self.jlink = pylink.JLink()
        self.jlink.open()
        self.jlink.set_tif(pylink.enums.JLinkInterfaces.SWD)
        self.jlink.connect(device, speed=speed_khz, verbose=False)

    def write_bytes(self, addr: int, data: bytes) -> None:
        self.jlink.memory_write8(addr, list(data))

    def read_bytes(self, addr: int, size: int) -> bytes:
        return bytes(self.jlink.memory_read8(addr, size))

    def close(self) -> None:
        try:
            self.jlink.close()
        except Exception:
            pass


# ==================== 3. 自动调参主逻辑 ====================

class ChassisSWDTuner:
    def __init__(
        self,
        backend: OpenOCDMemBackend | JLinkMemBackend,
        elf_path: Path,
        step_rpm: float,
        hold_sec: float,
        brake_sec: float,
        sample_hz: float,
        tune_kd: bool,
        tune_kf: bool,
    ) -> None:
        syms = find_elf_symbols(elf_path, ["g_chassis_tune", "g_chassis_dbg"])
        self.backend = backend
        self.tune_addr = syms["g_chassis_tune"]
        self.dbg_addr = syms["g_chassis_dbg"]

        self.step_rpm = float(np.clip(step_rpm, 300.0, 2500.0))
        self.hold_sec = hold_sec
        self.brake_sec = brake_sec
        self.sample_dt = 1.0 / sample_hz
        self.tune_kd = tune_kd
        self.tune_kf = tune_kf
        self.apply_seq = 1

        self.history: List[TrialMetrics] = []
        self.best_trace: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, TrialMetrics]] = None

        print(
            f"[OK] 已连接目标板 | g_chassis_tune=0x{self.tune_addr:08X} | "
            f"g_chassis_dbg=0x{self.dbg_addr:08X}"
        )
        # 电机转动前先试读一次内存，验证 SWD 通道畅通
        tgt, spd, cmd = self.read_dbg()
        print(f"[OK] SWD 首读成功 | speed={spd.astype(int).tolist()} cmd={cmd.astype(int).tolist()}")

    def write_tune(
        self,
        enable: bool,
        step_rpm: float,
        kp: float,
        ki: float,
        kd: float,
        kf: float,
        bump_seq: bool = False,
    ) -> None:
        if bump_seq:
            self.apply_seq += 1
        payload = struct.pack(
            TUNE_FMT,
            1 if enable else 0,
            float(step_rpm),
            float(kp),
            float(ki),
            float(kd),
            float(kf),
            self.apply_seq,
        )
        self.backend.write_bytes(self.tune_addr, payload)

    def read_dbg(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        raw = self.backend.read_bytes(self.dbg_addr, DBG_WORDS * 4)
        vals = struct.unpack(DBG_FMT, raw)
        target = np.array(vals[0:4], dtype=np.float64)
        speed = np.array(vals[4:8], dtype=np.float64)
        cmd = np.array(vals[8:12], dtype=np.float64)
        return target, speed, cmd

    def safe_stop(self) -> None:
        try:
            self.write_tune(False, 0.0, 12.0, 50.0, 0.0, 0.0, bump_seq=True)
        except Exception:
            pass

    def close(self) -> None:
        self.safe_stop()
        self.backend.close()

    def run_single_trial(self, kp: float, ki: float, kd: float, kf: float) -> TrialMetrics:
        # 1. 先停稳再更新参数
        self.write_tune(True, 0.0, kp, ki, kd, kf, bump_seq=True)
        time.sleep(0.20)

        # 2. 注入阶跃目标并高频采样
        self.write_tune(True, self.step_rpm, kp, ki, kd, kf, bump_seq=False)

        times: List[float] = []
        speeds: List[np.ndarray] = []
        cmds: List[np.ndarray] = []
        targets: List[np.ndarray] = []

        t0 = time.perf_counter()
        while True:
            now = time.perf_counter() - t0
            if now >= self.hold_sec:
                break
            tgt, spd, cmd = self.read_dbg()
            times.append(now)
            targets.append(tgt)
            speeds.append(spd)
            cmds.append(cmd)

            # 实时安全保护：任一轮飞车超过目标 1.8 倍立即中断本轮
            if np.max(np.abs(spd)) > self.step_rpm * 1.8:
                break

            sleep_left = self.sample_dt - (time.perf_counter() - t0 - now)
            if sleep_left > 0:
                time.sleep(sleep_left)

        # 3. 刹停冷却
        self.write_tune(True, 0.0, kp, ki, kd, kf, bump_seq=False)
        time.sleep(self.brake_sec)

        t_arr = np.array(times)
        tgt_arr = np.array(targets)
        spd_arr = np.array(speeds)
        cmd_arr = np.array(cmds)

        if len(t_arr) < 10 or np.max(np.abs(tgt_arr)) < 100.0:
            raise RuntimeError(
                "未检测到有效目标转速！请确认遥控器在线、左拨杆 sw_l 已拨到中位（MID），且四轮已通电。"
            )

        signs = np.sign(tgt_arr[-1])
        signs[signs == 0] = 1.0
        spd_aligned = spd_arr * signs
        cmd_aligned = cmd_arr * signs
        tgt_mag = np.abs(tgt_arr[-1])

        ss_start = int(len(t_arr) * 0.6)
        ss_err = float(np.mean(np.abs(tgt_mag - spd_aligned[ss_start:])))
        overshoot = float(np.mean(np.maximum(0.0, np.max(spd_aligned, axis=0) - tgt_mag)))

        rise_list = []
        for w in range(4):
            hit = np.where(spd_aligned[:, w] >= 0.9 * tgt_mag[w])[0]
            if len(hit) > 0:
                rise_list.append(t_arr[hit[0]] * 1000.0)
            else:
                rise_list.append(self.hold_sec * 1000.0 * 1.5)
        rise_ms = float(np.mean(rise_list))

        cmd_diff = np.diff(cmd_aligned[ss_start:], axis=0)
        cmd_jitter = float(np.mean(np.std(cmd_diff, axis=0))) if len(cmd_diff) > 2 else 0.0
        saturated = bool(np.mean(np.abs(cmd_arr[ss_start:]) >= 11900) > 0.3)

        cost = (
            2.5 * ss_err
            + 1.2 * overshoot
            + 0.35 * rise_ms
            + 0.08 * cmd_jitter
            + (500.0 if saturated else 0.0)
        )

        metrics = TrialMetrics(
            kp=kp,
            ki=ki,
            kd=kd,
            kf=kf,
            cost=cost,
            ss_err_rpm=ss_err,
            overshoot_rpm=overshoot,
            rise_time_ms=rise_ms,
            cmd_jitter=cmd_jitter,
            saturated=saturated,
        )
        self.history.append(metrics)

        if self.best_trace is None or cost < self.best_trace[3].cost:
            self.best_trace = (t_arr, spd_aligned, cmd_aligned, metrics)

        idx = len(self.history)
        print(
            f"[{idx:02d}] kp={kp:5.2f} ki={ki:6.2f} kd={kd:5.3f} kf={kf:4.2f} | "
            f"稳态误差={ss_err:5.1f}rpm 超调={overshoot:5.1f}rpm "
            f"上升={rise_ms:5.1f}ms 电流抖动={cmd_jitter:5.1f} -> score={cost:6.1f}"
        )
        return metrics

    def optimize(self, init_kp: float, init_ki: float, max_trials: int) -> TrialMetrics:
        x0 = [init_kp, init_ki]
        keys = ["kp", "ki"]
        if self.tune_kd:
            x0.append(0.01)
            keys.append("kd")
        if self.tune_kf:
            x0.append(0.5)
            keys.append("kf")

        def objective(x: np.ndarray) -> float:
            params = {"kp": init_kp, "ki": init_ki, "kd": 0.0, "kf": 0.0}
            penalty = 0.0
            for val, k in zip(x, keys):
                lo, hi = BOUNDS[k]
                if val < lo:
                    penalty += (lo - val) * 200.0
                    val = lo
                elif val > hi:
                    penalty += (val - hi) * 200.0
                    val = hi
                params[k] = float(val)

            if penalty > 0.0:
                return 5000.0 + penalty

            m = self.run_single_trial(
                params["kp"], params["ki"], params["kd"], params["kf"]
            )
            return m.cost

        simplex = [np.array(x0, dtype=float)]
        step_scales = {"kp": 4.0, "ki": 40.0, "kd": 0.02, "kf": 0.5}
        for i, k in enumerate(keys):
            pt = np.array(x0, dtype=float)
            pt[i] += step_scales[k]
            simplex.append(pt)

        minimize(
            objective,
            np.array(x0, dtype=float),
            method="Nelder-Mead",
            options={
                "initial_simplex": np.array(simplex),
                "maxfev": max_trials,
                "xatol": 0.2,
                "fatol": 2.0,
            },
        )

        return min(self.history, key=lambda m: m.cost)

    def save_report(self, out_dir: Path) -> None:
        out_dir.mkdir(parents=True, exist_ok=True)
        csv_path = out_dir / "chassis_tune_history.csv"
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                ["trial", "kp", "ki", "kd", "kf", "score", "ss_err_rpm", "overshoot_rpm", "rise_ms", "cmd_jitter"]
            )
            for i, m in enumerate(self.history, 1):
                writer.writerow(
                    [i, f"{m.kp:.3f}", f"{m.ki:.3f}", f"{m.kd:.4f}", f"{m.kf:.3f}",
                     f"{m.cost:.2f}", f"{m.ss_err_rpm:.2f}", f"{m.overshoot_rpm:.2f}",
                     f"{m.rise_time_ms:.1f}", f"{m.cmd_jitter:.1f}"]
                )
        print(f"[Saved] 调参记录已保存: {csv_path}")

        if self.best_trace is not None:
            try:
                import matplotlib.pyplot as plt

                t_arr, spd_arr, cmd_arr, best = self.best_trace
                fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
                labels = ["FL", "FR", "RL", "RR"]
                for i in range(4):
                    ax1.plot(t_arr * 1000.0, spd_arr[:, i], label=labels[i])
                    ax2.plot(t_arr * 1000.0, cmd_arr[:, i], label=labels[i])
                ax1.axhline(self.step_rpm, color="k", linestyle="--", label="Target")
                ax1.set_ylabel("Speed (RPM)")
                ax1.set_title(
                    f"Best: kp={best.kp:.2f}, ki={best.ki:.2f}, kd={best.kd:.3f}, kf={best.kf:.2f} | "
                    f"SS_Err={best.ss_err_rpm:.1f} rpm, Overshoot={best.overshoot_rpm:.1f} rpm"
                )
                ax1.legend(ncol=5, fontsize=8)
                ax1.grid(True, alpha=0.3)

                ax2.set_xlabel("Time (ms)")
                ax2.set_ylabel("Current Cmd")
                ax2.grid(True, alpha=0.3)
                fig.tight_layout()
                png_path = out_dir / "chassis_tune_best.png"
                fig.savefig(png_path, dpi=150)
                plt.close(fig)
                print(f"[Saved] 最优阶跃波形已保存: {png_path}")
            except Exception as exc:
                print(f"[Warn] 绘图跳过: {exc}")


def print_c_snippet(best: TrialMetrics) -> None:
    print("\n================ 最优参数（可直接粘贴到 chassis_control_dr16.c） ================")
    for name in ["CHASSIS_MOTOR_FL", "CHASSIS_MOTOR_FR", "CHASSIS_MOTOR_RL", "CHASSIS_MOTOR_RR"]:
        print(
            f"    [{name}] = {{.kp = {best.kp:.2f}f, .ki = {best.ki:.2f}f, "
            f".kd = {best.kd:.4f}f, .kf = {best.kf:.2f}f, "
            f".max_out = CHASSIS_PID_MAX_OUT, .deadband = 0.0f, .improve = PID_INC_IMPROVE_NONE}},"
        )
    print("===================================================================================\n")


def main() -> None:
    parser = argparse.ArgumentParser(description="HeavyRobot 底盘速度环 SWD 在线自动调参")
    parser.add_argument("--elf", type=Path, required=True, help="编译生成的 .elf 路径")
    parser.add_argument("--backend", choices=["openocd", "jlink"], default="openocd", help="连接后端（WinUSB 选 openocd）")
    parser.add_argument("--auto-openocd", action="store_true", help="自动启动并管理 OpenOCD 进程")
    parser.add_argument("--openocd-bin", default="openocd", help="openocd 可执行文件路径")
    parser.add_argument("--host", default="127.0.0.1", help="OpenOCD TCL 地址")
    parser.add_argument("--port", type=int, default=6666, help="OpenOCD TCL 端口（默认 6666）")
    parser.add_argument("--device", default="STM32H723VG", help="MCU 型号（仅 jlink 后端）")
    parser.add_argument("--speed", type=int, default=1000, help="SWD 时钟 kHz（默认 1000，抗电机干扰）")
    parser.add_argument("--step-rpm", type=float, default=1500.0, help="阶跃目标转速 RPM（默认 1500）")
    parser.add_argument("--hold", type=float, default=0.8, help="每轮阶跃保持秒数（默认 0.8s）")
    parser.add_argument("--brake", type=float, default=0.4, help="每轮刹停等待秒数（默认 0.4s）")
    parser.add_argument("--hz", type=float, default=100.0, help="SWD 采样频率 Hz（默认 100）")
    parser.add_argument("--init-kp", type=float, default=12.0, help="初始 kp（默认 12.0）")
    parser.add_argument("--init-ki", type=float, default=80.0, help="初始 ki（默认 80.0）")
    parser.add_argument("--max-trials", type=int, default=25, help="最大自动迭代轮数（默认 25）")
    parser.add_argument("--tune-kd", action="store_true", help="同时搜索 kd（默认只搜 PI）")
    parser.add_argument("--tune-kf", action="store_true", help="同时搜索前馈 kf")
    parser.add_argument("--out", type=Path, default=Path("tune_output"), help="日志和波形输出目录")
    args = parser.parse_args()

    print("⚠️  安全确认：请确保底盘已【完全架空】，四个麦轮悬空不接触桌面！")
    print("   遥控器左拨杆拨到中位（MID）后按回车开始；随时拨离中位可硬件急停。")
    input("按 Enter 开始自动调参...")

    if args.backend == "openocd":
        backend = OpenOCDMemBackend(
            host=args.host,
            port=args.port,
            auto_launch=args.auto_openocd,
            openocd_bin=args.openocd_bin,
            speed_khz=args.speed,
            log_path=args.out / "openocd.log",
        )
    else:
        backend = JLinkMemBackend(device=args.device, speed_khz=args.speed)

    tuner = ChassisSWDTuner(
        backend=backend,
        elf_path=args.elf,
        step_rpm=args.step_rpm,
        hold_sec=args.hold,
        brake_sec=args.brake,
        sample_hz=args.hz,
        tune_kd=args.tune_kd,
        tune_kf=args.tune_kf,
    )
    try:
        best = tuner.optimize(args.init_kp, args.init_ki, args.max_trials)
        tuner.save_report(args.out)
        print_c_snippet(best)
    except KeyboardInterrupt:
        print("\n[Stop] 用户中断，已发送停机指令。")
        if tuner.history:
            best = min(tuner.history, key=lambda m: m.cost)
            tuner.save_report(args.out)
            print_c_snippet(best)
    finally:
        tuner.close()


if __name__ == "__main__":
    main()