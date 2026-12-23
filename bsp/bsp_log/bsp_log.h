#ifndef BSP_LOG_H
#define BSP_LOG_H

#include <stddef.h>
#include <stdint.h>
#include "comp_cmd.h"
#include "SEGGER_RTT.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 1. 编译总开关：1 开启日志，0 关闭日志 */
#ifndef BSP_LOG_ENABLED
#define BSP_LOG_ENABLED 1
#endif

/* 2. 通道编号与缓冲区大小 */
#define BSP_LOG_CHANNEL_TERMINAL  0U
#define BSP_LOG_CHANNEL_DATA      1U
#define BSP_LOG_DATA_BUFFER_SIZE  1024U

/* 3. 日志等级（从低到高，低于设定等级的日志会被过滤掉） */
typedef enum {
    BSP_LOG_LEVEL_TRACE = 0,
    BSP_LOG_LEVEL_DEBUG = 1,
    BSP_LOG_LEVEL_INFO  = 2,
    BSP_LOG_LEVEL_WARN  = 3,
    BSP_LOG_LEVEL_ERROR = 4,
    BSP_LOG_LEVEL_FATAL = 5,
    BSP_LOG_LEVEL_COUNT = 6
} bsp_log_level_t;

/* 4. 公开函数 */
err_t bsp_log_init(void);
err_t bsp_log_write(bsp_log_level_t level, const char *tag, const char *fmt, ...);
err_t bsp_log_set_level(bsp_log_level_t level);
err_t bsp_log_get_level(bsp_log_level_t *level);
err_t bsp_log_get_last_error(void);
int   bsp_log_float_to_str(char *str, size_t size, float val);

/* 5. 快捷宏：平时写代码直接调 LOG_INFO("dwt", "ok") 就行 */
#if BSP_LOG_ENABLED
#define LOG_TRACE(tag, ...) bsp_log_write(BSP_LOG_LEVEL_TRACE, tag, __VA_ARGS__)//打印跟踪信息
#define LOG_DEBUG(tag, ...) bsp_log_write(BSP_LOG_LEVEL_DEBUG, tag, __VA_ARGS__)//打印调试信息
#define LOG_INFO(tag, ...)  bsp_log_write(BSP_LOG_LEVEL_INFO,  tag, __VA_ARGS__)//打印基本信息
#define LOG_WARN(tag, ...)  bsp_log_write(BSP_LOG_LEVEL_WARN,  tag, __VA_ARGS__)//打印警告信息
#define LOG_ERROR(tag, ...) bsp_log_write(BSP_LOG_LEVEL_ERROR, tag, __VA_ARGS__)//打印错误信息
#define LOG_FATAL(tag, ...) bsp_log_write(BSP_LOG_LEVEL_FATAL, tag, __VA_ARGS__)//打印严重错误信息
#else
#define LOG_TRACE(tag, ...) ((void)0)
#define LOG_DEBUG(tag, ...) ((void)0)
#define LOG_INFO(tag, ...)  ((void)0)
#define LOG_WARN(tag, ...)  ((void)0)
#define LOG_ERROR(tag, ...) ((void)0)
#define LOG_FATAL(tag, ...) ((void)0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* BSP_LOG_H */