target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/chassis_control_dr16/chassis_control_dr16.c
    ${CMAKE_CURRENT_LIST_DIR}/shoot_control_dr16/shoot_control_dr16.c


)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/chassis_control_dr16
    ${CMAKE_CURRENT_LIST_DIR}/shoot_control_dr16


)