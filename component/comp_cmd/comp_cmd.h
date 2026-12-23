#ifndef COMP_CMD_H
#define COMP_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 底层与模块统一返回值类型（0 表示成功，非 0 表示异常或特殊状态）
 */
typedef enum {
    OK = 0,        /*!< 成功 */
    FAILED,        /*!< 通用失败 */
    PTR_NULL,      /*!< 空指针 */
    ARG_ERR,       /*!< 参数错误 */
    STATE_ERR,     /*!< 状态或调用上下文错误 */
    INIT_ERR,      /*!< 初始化失败 */
    BUSY,          /*!< 设备或资源忙 */
    TIMEOUT,       /*!< 超时 */
    FULL,          /*!< 容器/订阅表已满 */
    NOT_FOUND,     /*!< 未找到目标对象 */
    NO_BUFF,       /*!< 缓冲区空间不足 */
    SIZE_ERR,      /*!< 数据长度错误 */
    OUT_OF_RANGE,  /*!< 数值越界 */
    PENDING,       /*!< 挂起或已跳过 */
    NOT_SUPPORT    /*!< 当前配置或硬件不支持 */
} err_t;

#ifdef __cplusplus
}
#endif

#endif /* COMP_CMD_H */