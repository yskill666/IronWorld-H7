#ifndef APP_CHASSIS_DYNAMICS_H
#define APP_CHASSIS_DYNAMICS_H

#define CHASSIS_DYNAMICS_WHEEL_COUNT (4U)
#define CHASSIS_COM_GAIN_MAX (3.0f)
/**
 * @brief 底盘质心偏置与单轮微调参数（尺寸单位统一为 m）
 *
 * 坐标系：+X 前，+Y 左，+wz 顺时针
 *   dx_m > 0：质心偏前；dx_m < 0：质心偏后
 *   dy_m > 0：质心偏左；dy_m < 0：质心偏右
 *   com_gain：偏心补偿强度 [0.0f, 1.0f]（0 关闭，1 全额理论比例）
 *   k_trim：  单轮物理微调系数 [0.05f, 1.0f]，顺序 [FL, FR, RL, RR]
 */
typedef struct 
{
    float half_wheelbase_m; /* 前后半轴距 Lx (m) */
    float half_track_m;     /* 左右半轮距 Ly (m) */
    float dx_m;             /* 质心 X 偏移 (m) */
    float dy_m;             /* 质心 Y 偏移 (m) */
    float com_gain;         /* 偏心补偿强度 [0.0f, 1.0f] */
    float k_trim[CHASSIS_DYNAMICS_WHEEL_COUNT];
} chassis_dynamics_config_t;

/* 配置质心与单轮微调参数（不调用时默认对称、com_gain = 0） */
void chassis_dynamics_set_config(const chassis_dynamics_config_t *cfg);

/* 与原工程完全一致的三个核心接口（输出顺序固定 [FL, FR, RL, RR] = [4, 3, 2, 1]） */
void chassis_dynamics_set_attitude(float yaw, float pitch, float roll,
                                   float motor_yaw, float motor_pitch);

void chassis_dynamics_inverse(float vx, float vy, float wz,
                              float out[CHASSIS_DYNAMICS_WHEEL_COUNT]);

void chassis_dynamics_feedforward(
    float out_current[CHASSIS_DYNAMICS_WHEEL_COUNT]);

#endif /* APP_CHASSIS_DYNAMICS_H */