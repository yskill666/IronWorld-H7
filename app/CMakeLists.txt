target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/can_device/can_device.c
    ${CMAKE_CURRENT_LIST_DIR}/board_comm/board_comm.c
    ${CMAKE_CURRENT_LIST_DIR}/chassis_dynamics/chassis_dynamics.c
    ${CMAKE_CURRENT_LIST_DIR}/shoot_dynamics/shoot_dynamics.c

)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/can_device
    ${CMAKE_CURRENT_LIST_DIR}/board_comm
    ${CMAKE_CURRENT_LIST_DIR}/chassis_dynamics
    ${CMAKE_CURRENT_LIST_DIR}/shoot_dynamics

)
