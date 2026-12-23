#include "dj_motor_drv.h"
#include <string.h>

#define DJ_MOTOR_PI (3.14159265358979323846f)

/* 大端序读取 16 位无符号整数（高字节在前，低字节在后） */
static uint16_t read_u16_be(const uint8_t data[2])
{
    return (uint16_t)(((uint16_t)data[0] << 8U) | (uint16_t)data[1]);
}

static float get_reduction_ratio(dj_motor_type_e type)
{
    switch (type) {
        case DJ_MOTOR_M3508:  return DJ_MOTOR_M3508_REDUCTION_RATIO;
        case DJ_MOTOR_M2006:  return DJ_MOTOR_M2006_REDUCTION_RATIO;
        case DJ_MOTOR_GM6020: return DJ_MOTOR_GM6020_REDUCTION_RATIO;
        default:              return 1.0f;
    }
}

bool dj_motor_drv_group_is_valid(dj_motor_group_e group)
{
    return (group == DJ_MOTOR_GROUP_200) ||
           (group == DJ_MOTOR_GROUP_1FF) ||
           (group == DJ_MOTOR_GROUP_2FF);
}

uint8_t dj_motor_drv_group_index(dj_motor_group_e group)
{
    switch (group) {
        case DJ_MOTOR_GROUP_200: return 0U;
        case DJ_MOTOR_GROUP_1FF: return 1U;
        case DJ_MOTOR_GROUP_2FF: return 2U;
        default:                 return 0xFFU;
    }
}

err_t dj_motor_drv_derive_route(dj_motor_type_e type, uint8_t device_id,
                                dj_motor_route_t *route)
{
    if (route == NULL) {
        return PTR_NULL;
    }

    switch (type) {
        case DJ_MOTOR_M3508:
        case DJ_MOTOR_M2006:
            if (device_id < 1U || device_id > 8U) {
                return ARG_ERR;
            }
            route->feedback_id = (uint16_t)(0x200U + device_id);
            if (device_id <= 4U) {
                route->group = DJ_MOTOR_GROUP_200;
                route->slot  = (uint8_t)(device_id - 1U);
            } else {
                route->group = DJ_MOTOR_GROUP_1FF;
                route->slot  = (uint8_t)(device_id - 5U);
            }
            return OK;

        case DJ_MOTOR_GM6020:
            if (device_id < 1U || device_id > 7U) {
                return ARG_ERR;
            }
            route->feedback_id = (uint16_t)(0x204U + device_id);
            if (device_id <= 4U) {
                route->group = DJ_MOTOR_GROUP_1FF;
                route->slot  = (uint8_t)(device_id - 1U);
            } else {
                route->group = DJ_MOTOR_GROUP_2FF;
                route->slot  = (uint8_t)(device_id - 5U);
            }
            return OK;

        default:
            return ARG_ERR;
    }
}

int16_t dj_motor_drv_command_limit(dj_motor_type_e type)
{
    switch (type) {
        case DJ_MOTOR_M3508:  return (int16_t)DJ_MOTOR_M3508_LIMIT;
        case DJ_MOTOR_M2006:  return (int16_t)DJ_MOTOR_M2006_LIMIT;
        case DJ_MOTOR_GM6020: return (int16_t)DJ_MOTOR_GM6020_LIMIT;
        default:              return 0;
    }
}

int16_t dj_motor_drv_clamp_command(dj_motor_type_e type, int16_t command)
{
    int16_t limit = dj_motor_drv_command_limit(type);
    if (limit <= 0) {
        return 0;
    }
    if (command > limit) {
        return limit;
    }
    if (command < (int16_t)(-limit)) {
        return (int16_t)(-limit);
    }
    return command;
}

void dj_motor_drv_pack_commands(const int16_t commands[4], uint8_t payload[8])
{
    if (commands == NULL || payload == NULL) {
        return;
    }
    for (uint8_t i = 0U; i < 4U; i++) {
        uint16_t raw = (uint16_t)commands[i];
        payload[i * 2U]      = (uint8_t)(raw >> 8U); /* 高字节 */
        payload[i * 2U + 1U] = (uint8_t)(raw);       /* 低字节 */
    }
}

err_t dj_motor_drv_decode_feedback(const uint8_t data[8],
                                   dj_motor_raw_feedback_t *feedback)
{
    if (data == NULL || feedback == NULL) {
        return PTR_NULL;
    }
    feedback->encoder     = read_u16_be(&data[0]);
    feedback->speed_rpm   = (int16_t)read_u16_be(&data[2]);
    feedback->current     = (int16_t)read_u16_be(&data[4]);
    feedback->temperature = data[6];
    return OK;
}

float dj_motor_drv_encoder_to_rad(uint16_t encoder)
{
    return ((float)encoder / (float)DJ_MOTOR_ENCODER_RESOLUTION) * 2.0f * DJ_MOTOR_PI;
}

float dj_motor_drv_rpm_to_rad_s(dj_motor_type_e type, int16_t rpm)
{
    float reduction = get_reduction_ratio(type);
    return (((float)rpm / 60.0f) * 2.0f * DJ_MOTOR_PI) / reduction;
}

err_t dj_motor_drv_send_group(bsp_can_id_t can_id, dj_motor_group_e group,
                              const int16_t commands[4])
{
    if (commands == NULL) {
        return PTR_NULL;
    }
    if (!dj_motor_drv_group_is_valid(group)) {
        return ARG_ERR;
    }

    bsp_can_frame_t frame = {0};
    frame.id     = (uint32_t)group;
    frame.is_ext = false;
    frame.len    = BSP_CAN_DATA_SIZE;
    dj_motor_drv_pack_commands(commands, frame.data);

    return bsp_can_send(can_id, &frame);
}