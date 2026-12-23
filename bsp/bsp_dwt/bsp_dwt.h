#ifndef BSP_DWT_H
#define BSP_DWT_H

#include <stdint.h>
#include "comp_cmd.h"
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t s;
    uint16_t ms;
    uint16_t us;
} bsp_dwt_time_t;

/* ==================== 初始化与控制（返回状态码） ==================== */
err_t bsp_dwt_init(uint32_t cpu_freq_mhz);
err_t bsp_dwt_delay_s(float delay_s);
void  bsp_dwt_sys_time_update(void);

/* ==================== 高频读取（直接返回时间值） ==================== */
float    bsp_dwt_get_delta_t(uint32_t *cnt_last);
double   bsp_dwt_get_delta_t64(uint32_t *cnt_last);
float    bsp_dwt_get_timeline_s(void);
float    bsp_dwt_get_timeline_ms(void);
uint64_t bsp_dwt_get_timeline_us(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_DWT_H */