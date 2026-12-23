target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/bsp_dwt/bsp_dwt.c
    ${CMAKE_CURRENT_LIST_DIR}/bsp_log/bsp_log.c
    ${CMAKE_CURRENT_LIST_DIR}/bsp_can/bsp_can.c
    ${CMAKE_CURRENT_LIST_DIR}/bsp_uart/bsp_uart.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/bsp_dwt
    ${CMAKE_CURRENT_LIST_DIR}/bsp_log
    ${CMAKE_CURRENT_LIST_DIR}/bsp_can
    ${CMAKE_CURRENT_LIST_DIR}/bsp_uart
)