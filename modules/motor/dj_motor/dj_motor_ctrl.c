#include "dj_motor_ctrl.h"
#include <string.h>
#include "bsp_can.h"
#include "fdcan.h"
/* ==================== 内部临界区与工具 ==================== */

static uint32_t motor_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void motor_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* 复位总线上 3 个控制组的状态（0x200 / 0x1FF / 0x2FF） */
static void groups_reset(dj_motor_bus_t *bus)
{
    static const dj_motor_group_e ids[DJ_MOTOR_GROUP_COUNT] = {
        DJ_MOTOR_GROUP_200,
        DJ_MOTOR_GROUP_1FF,
        DJ_MOTOR_GROUP_2FF,
    };

    for (uint8_t i = 0U; i < DJ_MOTOR_GROUP_COUNT; i++) {
        memset(&bus->groups[i], 0, sizeof(bus->groups[i]));
        bus->groups[i].id = ids[i];
    }
}

/* 通过控制组 ID 拿到对应的组状态指针 */
static dj_motor_group_state_t *get_group_state(dj_motor_bus_t *bus,
                                               dj_motor_group_e group_id)
{
    uint8_t idx = dj_motor_drv_group_index(group_id);
    if (bus == NULL || idx >= DJ_MOTOR_GROUP_COUNT) {
        return NULL;
    }
    return &bus->groups[idx];
}

/* 在临界区外发帧；发送成功时才清零 pending_mask */
static err_t send_snapshot(dj_motor_bus_t *bus,
                           dj_motor_group_state_t *group,
                           const int16_t commands[4],
                           bool clear_pending_on_ok)
{
    err_t ret = dj_motor_drv_send_group(bus->can_id, group->id, commands);
    if (ret == OK && clear_pending_on_ok) {
        uint32_t primask = motor_lock();
        group->pending_mask = 0U;
        motor_unlock(primask);
    }
    return ret;
}

/* ==================== CAN 中断接收回调 ==================== */

/* 运行在 CAN 中断上下文：只解原始整数和记时间戳，绝不做浮点运算 */
static void dj_motor_rx_callback(bsp_can_id_t can_id,
                                 const bsp_can_frame_t *frame,
                                 void *ctx)
{
    dj_motor_bus_t *bus = (dj_motor_bus_t *)ctx;
    if (bus == NULL || frame == NULL || bus->can_id != can_id) {
        return;
    }
    if (frame->is_ext || frame->len != BSP_CAN_DATA_SIZE) {
        return;
    }

    for (uint8_t i = 0U; i < bus->motor_count; i++) {
        dj_motor_t *motor = bus->motors[i];
        if (motor == NULL || !motor->initialized ||
            motor->route.feedback_id != frame->id) {
            continue;
        }

        dj_motor_raw_feedback_t raw;
        if (dj_motor_drv_decode_feedback(frame->data, &raw) != OK) {
            return;
        }

        motor->raw_feedback       = raw;
        motor->last_feedback_tick = HAL_GetTick();
        motor->feedback_valid     = true;
        return;
    }
}

/* ==================== 公开接口 ==================== */

err_t dj_motor_bus_init(dj_motor_bus_t *bus, bsp_can_id_t can_id)
{
    if (bus == NULL) {
        return PTR_NULL;
    }
    if ((unsigned)can_id >= BSP_CAN_COUNT) {
        return ARG_ERR;
    }

    memset(bus, 0, sizeof(*bus));
    bus->can_id = can_id;
    groups_reset(bus);

    /* 向 bsp_can 注册 1 个总线级回调，ctx 传 bus 指针 */
    err_t ret = bsp_can_subscribe(can_id, dj_motor_rx_callback, bus);
    if (ret != OK) {
        memset(bus, 0, sizeof(*bus));
        return ret;
    }

    bus->initialized = true;
    return OK;
}

err_t dj_motor_init(dj_motor_t *motor, dj_motor_bus_t *bus,
                    dj_motor_type_e type, uint8_t device_id, bool reversed)
{
    if (motor == NULL || bus == NULL) {
        return PTR_NULL;
    }
    if (!bus->initialized) {
        return STATE_ERR;
    }
    if (bus->motor_count >= DJ_MOTOR_BUS_CAPACITY) {
        return FULL;
    }
    if (motor->initialized) {
        return STATE_ERR;
    }

    /* 1. 推导路由 */
    dj_motor_route_t route;
    err_t ret = dj_motor_drv_derive_route(type, device_id, &route);
    if (ret != OK) {
        return ret;
    }

    dj_motor_group_state_t *group = get_group_state(bus, route.group);
    if (group == NULL || route.slot >= DJ_MOTOR_GROUP_SLOT_COUNT) {
        return ARG_ERR;
    }

    uint32_t primask = motor_lock();

    /* 2. 冲突检查：同一条 CAN 上反馈 ID 或 (控制组, 槽位) 不可重复 */
    for (uint8_t i = 0U; i < bus->motor_count; i++) {
        const dj_motor_t *existing = bus->motors[i];
        if (existing == NULL) {
            continue;
        }
        if (existing->route.feedback_id == route.feedback_id ||
            (existing->route.group == route.group &&
             existing->route.slot  == route.slot)) {
            motor_unlock(primask);
            return ARG_ERR;
        }
    }
    if (group->members[route.slot] != NULL) {
        motor_unlock(primask);
        return ARG_ERR;
    }

    /* 3. 写入电机实例并挂入总线与控制组 */
    memset(motor, 0, sizeof(*motor));
    motor->bus         = bus;
    motor->type        = type;
    motor->device_id   = device_id;
    motor->reversed    = reversed;
    motor->route       = route;
    motor->initialized = true;

    bus->motors[bus->motor_count++] = motor;
    group->members[route.slot]      = motor;
    group->group_mask              |= (uint8_t)(1U << route.slot);
    group->tx_buff[route.slot]      = 0;

    motor_unlock(primask);
    return OK;
}

err_t dj_motor_set_command(dj_motor_t *motor, int16_t command)
{
    if (motor == NULL) {
        return PTR_NULL;
    }
    if (!motor->initialized || motor->bus == NULL || !motor->bus->initialized) {
        return STATE_ERR;
    }

    dj_motor_group_state_t *group = get_group_state(motor->bus, motor->route.group);
    if (group == NULL || group->group_mask == 0U ||
        group->members[motor->route.slot] != motor) {
        return NOT_FOUND;
    }

    /* 先按型号限幅，再根据安装方向决定是否取反 */
    int16_t logical  = dj_motor_drv_clamp_command(motor->type, command);
    int16_t physical = motor->reversed ? (int16_t)(-logical) : logical;

    bool should_send = false;
    int16_t snapshot[DJ_MOTOR_GROUP_SLOT_COUNT] = {0};

    uint32_t primask = motor_lock();
    motor->command                     = logical;
    group->tx_buff[motor->route.slot]  = physical;
    group->pending_mask               |= (uint8_t)(1U << motor->route.slot);

    /* 组内所有已注册电机都写过本轮命令 -> 拷贝快照，准备在临界区外发送 */
    if (group->pending_mask == group->group_mask) {
        memcpy(snapshot, group->tx_buff, sizeof(snapshot));
        should_send = true;
    }
    motor_unlock(primask);

    if (!should_send) {
        return OK;
    }
    return send_snapshot(motor->bus, group, snapshot, true);
}

err_t dj_motor_force_flush_group(dj_motor_bus_t *bus, dj_motor_group_e group_id)
{
    if (bus == NULL) {
        return PTR_NULL;
    }
    if (!bus->initialized) {
        return STATE_ERR;
    }

    dj_motor_group_state_t *group = get_group_state(bus, group_id);
    if (group == NULL) {
        return ARG_ERR;
    }
    if (group->group_mask == 0U) {
        return NOT_FOUND;
    }

    int16_t snapshot[DJ_MOTOR_GROUP_SLOT_COUNT] = {0};
    uint32_t primask = motor_lock();
    memcpy(snapshot, group->tx_buff, sizeof(snapshot));
    motor_unlock(primask);

    return send_snapshot(bus, group, snapshot, true);
}

err_t dj_motor_zero_and_flush(dj_motor_bus_t *bus, dj_motor_group_e group_id)
{
    if (bus == NULL) {
        return PTR_NULL;
    }
    if (!bus->initialized) {
        return STATE_ERR;
    }

    dj_motor_group_state_t *group = get_group_state(bus, group_id);
    if (group == NULL) {
        return ARG_ERR;
    }
    if (group->group_mask == 0U) {
        return NOT_FOUND;
    }

    int16_t snapshot[DJ_MOTOR_GROUP_SLOT_COUNT] = {0};
    uint32_t primask = motor_lock();
    for (uint8_t slot = 0U; slot < DJ_MOTOR_GROUP_SLOT_COUNT; slot++) {
        group->tx_buff[slot] = 0;
        if (group->members[slot] != NULL) {
            group->members[slot]->command = 0;
        }
    }
    group->pending_mask = 0U;
    motor_unlock(primask);

    return send_snapshot(bus, group, snapshot, false);
}

err_t dj_motor_get_feedback(const dj_motor_t *motor, dj_motor_feedback_t *feedback)
{
    if (motor == NULL || feedback == NULL) {
        return PTR_NULL;
    }
    if (!motor->initialized) {
        return STATE_ERR;
    }

    /* 短临界区内只拷贝原始整数，浮点换算全放在临界区外 */
    uint32_t primask = motor_lock();
    dj_motor_raw_feedback_t raw = motor->raw_feedback;
    uint32_t tick               = motor->last_feedback_tick;
    bool valid                  = motor->feedback_valid;
    motor_unlock(primask);

    int16_t speed   = raw.speed_rpm;
    int16_t current = raw.current;
    float position  = dj_motor_drv_encoder_to_rad(raw.encoder);
    if (motor->reversed) {
        speed    = (int16_t)(-speed);
        current  = (int16_t)(-current);
        position = -position;
    }

    feedback->encoder_raw        = raw.encoder;
    feedback->speed_rpm          = speed;
    feedback->current            = current;
    feedback->temperature        = raw.temperature;
    feedback->position_rad       = position;
    feedback->speed_rad_s        = dj_motor_drv_rpm_to_rad_s(motor->type, speed);
    feedback->last_feedback_tick = tick;
    feedback->valid              = valid;
    return OK;
}

bool dj_motor_is_online(const dj_motor_t *motor, uint32_t now_tick,
                        uint32_t timeout_ticks)
{
    if (motor == NULL || !motor->initialized) {
        return false;
    }

    uint32_t primask = motor_lock();
    bool valid         = motor->feedback_valid;
    uint32_t last_tick = motor->last_feedback_tick;
    motor_unlock(primask);

    return valid && ((uint32_t)(now_tick - last_tick) <= timeout_ticks);
}
