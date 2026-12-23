#include "bsp_log.h"

#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "stm32h7xx_hal.h"
#include "task.h"

/* ==================== 内部私有变量 ==================== */

static bool s_initialized = false;
static volatile bsp_log_level_t s_level = BSP_LOG_LEVEL_INFO;
static volatile err_t s_last_error = OK;

#if BSP_LOG_ENABLED
static char s_data_buf[BSP_LOG_DATA_BUFFER_SIZE] = {0};
static StaticSemaphore_t s_mutex_buf;
static SemaphoreHandle_t s_mutex = NULL;

static const char *const s_level_names[BSP_LOG_LEVEL_COUNT] = {
    "TRACE", "DEBUG", "INFO", "WARN", "ERROR", "FATAL"
};
#endif

/* ==================== 内部辅助函数 ==================== */

/* 检查当前是否允许打印（不能在中断里、不能在关中断/挂起调度器期间） */
static bool context_allows_write(void)
{
    if (__get_IPSR() != 0U) 
    {
        return false;
    }
    if (__get_PRIMASK() != 0U || __get_BASEPRI() != 0U) 
    {
        return false;
    }
    BaseType_t state = xTaskGetSchedulerState();
    return (state == taskSCHEDULER_NOT_STARTED 
             || state == taskSCHEDULER_RUNNING);
}

/* ==================== 公开函数 ==================== */

err_t bsp_log_init(void)
{
#if !BSP_LOG_ENABLED
    s_last_error = NOT_SUPPORT;
    return NOT_SUPPORT;
#else
    /* 1. 必须在非中断环境、且 FreeRTOS 调度器启动前初始化 */
    if(__get_IPSR() != 0U) 
    {
        s_last_error = STATE_ERR;
        return STATE_ERR;
    }
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) 
    {
        s_last_error = STATE_ERR;
        return STATE_ERR;
    }
    if (s_initialized) 
    {
        return OK;
    }

    /* 2. 初始化 SEGGER RTT，并把通道 0 设为“缓冲区满时直接跳过，不阻塞卡死” */
    SEGGER_RTT_Init();
    int rtt_ret = SEGGER_RTT_ConfigUpBuffer
    (BSP_LOG_CHANNEL_TERMINAL, 
                         "Terminal",
                             NULL, 
                            0U, 
     SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    if (rtt_ret < 0) 
    {
        s_last_error = INIT_ERR;
        return INIT_ERR;
    }

    /* 3. 配置通道 1 给 JScope 波形输出使用 */
    rtt_ret = SEGGER_RTT_ConfigUpBuffer(BSP_LOG_CHANNEL_DATA, 
                                                 "JScope_t4f4f4f4",
                                                      s_data_buf, 
                                           sizeof(s_data_buf),
                                    SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    
    if (rtt_ret < 0) 
    {
        s_last_error = INIT_ERR;
        return INIT_ERR;
    }

    /* 4. 创建静态互斥锁（不走动态内存 malloc） */
    s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_buf);
    if (s_mutex == NULL) 
    {
        s_last_error = INIT_ERR;
        return INIT_ERR;
    }

    s_initialized = true;
    s_last_error = OK;
    return OK;
#endif
}

err_t bsp_log_write(bsp_log_level_t level, const char *tag, const char *fmt, ...)
{
#if !BSP_LOG_ENABLED
    (void)level;
    (void)tag;
    (void)fmt;
    return NOT_SUPPORT;
#else
    if ((unsigned)level >= BSP_LOG_LEVEL_COUNT) 
    {
        s_last_error = ARG_ERR;
        return ARG_ERR;
    }
    if (tag == NULL || fmt == NULL) 
    {
        s_last_error = PTR_NULL;
        return PTR_NULL;
    }
    if (!s_initialized) 
    {
        s_last_error = INIT_ERR;
        return INIT_ERR;
    }
    /* 低于当前过滤等级的日志直接丢弃 */
    if (level < s_level) 
    {
        return PENDING;
    }
    if (!context_allows_write()) 
    {
        s_last_error = STATE_ERR;
        return STATE_ERR;
    }

    /* 调度器跑起来之后需要加锁，防止多个任务同时打印把字穿插在一起；锁忙则不等待直接跳过 */
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);

    if (running && xSemaphoreTake(s_mutex, 0U) != pdTRUE) 
    {
        s_last_error = BUSY;
        return BUSY;
    }

    int n1 = SEGGER_RTT_printf(BSP_LOG_CHANNEL_TERMINAL, 
                                                "[%s][%s] ",
                                          s_level_names[level], tag);

    va_list args;
    va_start(args, fmt);
    int n2 = SEGGER_RTT_vprintf(BSP_LOG_CHANNEL_TERMINAL, fmt, &args);
    va_end(args);

    unsigned n3 = SEGGER_RTT_Write(BSP_LOG_CHANNEL_TERMINAL,
                                                         "\r\n", 
                                                           2U);

    if (running) 
    {
        xSemaphoreGive(s_mutex);
    }

    if (n1 < 0 || n2 < 0 || n3 < 2U) 
    {
        s_last_error = NO_BUFF;
        return NO_BUFF;
    }

    s_last_error = OK;
    return OK;
#endif
}

err_t bsp_log_set_level(bsp_log_level_t level)
{
    if ((unsigned)level >= BSP_LOG_LEVEL_COUNT) 
    {
        s_last_error = ARG_ERR;
        return ARG_ERR;
    }
    s_level = level;
    s_last_error = OK;
    return OK;
}

err_t bsp_log_get_level(bsp_log_level_t *level)
{
    if (level == NULL) 
    {
        s_last_error = PTR_NULL;
        return PTR_NULL;
    }
    *level = s_level;
    return OK;
}

err_t bsp_log_get_last_error(void)
{
    return s_last_error;
}

/* RTT 原生 printf 不支持 %f，用这个函数把浮点数转成 "12.345" 格式的字符串再 %s 打印 */
int bsp_log_float_to_str(char *str, size_t size, float val)
{
    if (str == NULL || size == 0U) {
        return -1;
    }
    str[0] = '\0';

    if (!isfinite(val) || fabsf(val) > 4000000.0f) {
        return -1;
    }

    int64_t scaled = llround((double)val * 1000.0);
    const char *sign = (scaled < 0) ? "-" : "";
    uint64_t abs_val = (scaled < 0) ? (uint64_t)(-scaled) : (uint64_t)scaled;

    uint32_t int_part = (uint32_t)(abs_val / 1000ULL);
    uint32_t frac_part = (uint32_t)(abs_val % 1000ULL);

    int ret = snprintf(str, size, "%s%" PRIu32 ".%03" PRIu32, sign, int_part, frac_part);
    if (ret < 0) {
        str[0] = '\0';
        return -1;
    }
    return ret;
}
