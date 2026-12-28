/**
 * @file vtx_control_dr16.h
 * @brief 图传抬升（2×M2006 同步升降 + 1×PWM 舵机俯仰）控制接口
 *
 * @details
 * 本模块只负责“图传末端”的两类执行器：
 *   - 升降：两颗 M2006 挂在 FDCAN1 的 0x1FF 控制组（ID 5/6，反馈 0x205/0x206），
 *     采用“位置环 → 速度环 → 电流指令”的串联双环，两轮各自闭环、共用同一个目标高度；
 *   - 舵机俯仰：通过一路 50 Hz PWM 输出 500~2500 us 脉宽控制。
 *
 * 是否允许动作由统一模式仲裁模块 robot_mode 的权限表决定：
 *   vtx_lift_en  = true 时，遥控器右摇杆横向通道 wheel 积分调节升降目标；
 *   vtx_servo_en = true 时，右摇杆纵向通道 ch_ry 积分调节舵机俯仰角度；
 *   某一项权限关闭时只保持该项目的目标、不响应摇杆；只有 enable_all=false 才整组停机刷零。
 *
 * @note 编译开关位于 vtx_control_dr16.c 顶部，默认只做软件解算和调试量更新，
 *       不向 M2006 发电流，也不启动 CubeMX 的 PWM 定时器，便于安全首测。
 */
#ifndef CALCULATE_VTX_CONTROL_DR16_H
#define CALCULATE_VTX_CONTROL_DR16_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "pid_location.h"

/** 图传升降 M2006 电机数量（左、右各一颗，同一控制组内同步） */
#define VTX_LIFT_MOTOR_COUNT    (2U)

/** 两颗升降电机在数组中的逻辑序号 */
typedef enum
{
    VTX_LIFT_L = 0, /* 左升降 M2006（设备 ID 5） */
    VTX_LIFT_R = 1  /* 右升降 M2006（设备 ID 6，安装方向反向） */
} vtx_lift_idx_e;

/**
 * @brief 单颗升降电机的多圈编码器解算状态
 *
 * M2006 的 C610 反馈只有单圈 0..8191 原始值，需要由软件保存上一拍原始值，
 * 把相邻两拍的过零跳变展开成有符号增量并累加，得到多圈输出轴角度。
 */
typedef struct
{
    uint16_t last_ecd;   /* 上一拍编码器原始值（0..8191），用于计算增量 */
    int32_t  total_ecd;  /* 展开后的累计编码器计数（有符号，已按安装方向统一） */
    bool     has_last;   /* 是否已有第一拍样本；false 时仅建立基准、不产生位移 */
} vtx_enc_t;

/**
 * @brief 图传升降与舵机控制块（单实例静态分配，不使用动态内存）
 */
typedef struct
{
    dj_motor_bus_t *bus;                              /* 所属 FDCAN1 大疆电机共享总线（拨盘/Yaw/升降共用） */
    dj_motor_t      motors[VTX_LIFT_MOTOR_COUNT];     /* 左右升降 M2006 对象，顺序按 vtx_lift_idx_e */
    vtx_enc_t       enc[VTX_LIFT_MOTOR_COUNT];        /* 两颗电机各自的多圈编码器累加状态 */
    pid_loc_t       pid_angle[VTX_LIFT_MOTOR_COUNT];  /* 外环位置式 PID：输出为转子目标转速 rpm */
    pid_loc_t       pid_speed[VTX_LIFT_MOTOR_COUNT];  /* 内环位置式 PID：输出为 M2006/C610 电流原始指令 */
    bool            was_enabled;                      /* 上一拍是否已进入升降工作态；用于首次接管时目标对齐 */
    float           target_deg;                       /* 升降机构目标输出轴角度（deg，多圈累计，范围 config 限幅） */
    float           servo_deg;                        /* 舵机当前逻辑目标角（deg，0..180 映射脉宽） */
    bool            inited;                           /* 初始化完成标志；false 时 Vtx_Mode() 直接返回 */
} vtx_ctrl_t;

/**
 * @brief 供 Live Watch / RTT 观测的扁平调试量
 *
 * 全部为可读标的量，调试器无需展开静态控制块即可观察升降 PID 结果与舵机输出。
 */
typedef struct
{
    float    target_deg;                         /* 升降目标输出轴角度（deg） */
    float    actual_deg[VTX_LIFT_MOTOR_COUNT];   /* 左右升降当前输出轴角度（deg，多圈累计） */
    int16_t  cmd[VTX_LIFT_MOTOR_COUNT];          /* 左右升降本拍算出的电流指令（未使能时仅观测，实际发 0） */
    float    servo_deg;                          /* 舵机当前逻辑角度（deg） */
    uint16_t servo_us;                           /* 由 servo_deg 换算出的目标高电平脉宽（us） */
} vtx_dbg_t;

extern vtx_dbg_t g_vtx_dbg;

/**
 * @brief 注册两颗升降 M2006 到 FDCAN1 共享大疆电机总线
 * @param can1_bus 已由 can_device 初始化的 FDCAN1 大疆电机总线对象
 * @return OK 成功；其他为 dj_motor_init() 返回的错误码
 * @note 必须在 bsp_can_start() 之前调用（can_device_register_all 阶段完成订阅），
 *       本函数不使能电机、不发控制帧。
 */
err_t vtx_control_init(dj_motor_bus_t *can1_bus);

/**
 * @brief 初始化两路升降的位置/速度 PID，并在宏打开时启动舵机 PWM
 * @note 由 gimbal_task 在调度循环开始前调用一次；默认 PWM 宏为 0 时只刷新调试脉宽。
 */
void  vtx_pid_init(void);

/**
 * @brief 图传抬升与舵机周期入口（拟以 2 ms 周期由 gimbal_task 调用）
 *
 * 每拍完成：反馈解码/多圈角度更新 → 查权限表 → 舵机积分与输出 → 升降目标积分 →
 * 任一升降电机离线则整组刷零 → 在线时两颗电机分别执行位置/速度双环并写命令。
 */
void  Vtx_Mode(void);

#endif /* CALCULATE_VTX_CONTROL_DR16_H */
