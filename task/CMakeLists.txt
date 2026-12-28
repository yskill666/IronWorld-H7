target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/chassis_task/chassis_task.c
    ${CMAKE_CURRENT_LIST_DIR}/dr16_task/dr16_task.c
    ${CMAKE_CURRENT_LIST_DIR}/shoot_task/shoot_task.c
    ${CMAKE_CURRENT_LIST_DIR}/gimbal_task/gimbal_task.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/chassis_task
    ${CMAKE_CURRENT_LIST_DIR}/dr16_task
    ${CMAKE_CURRENT_LIST_DIR}/shoot_task
    ${CMAKE_CURRENT_LIST_DIR}/gimbal_task
)