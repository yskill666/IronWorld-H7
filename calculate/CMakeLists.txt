target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/chassis_control_dr16/chassis_control_dr16.c
    ${CMAKE_CURRENT_LIST_DIR}/shoot_control_dr16/shoot_control_dr16.c
    ${CMAKE_CURRENT_LIST_DIR}/gimbal_control_dr16/gimbal_control_dr16.c
    ${CMAKE_CURRENT_LIST_DIR}/pitch_control_dr16/pitch_control_dr16.c
    ${CMAKE_CURRENT_LIST_DIR}/vtx_control_dr16/vtx_control_dr16.c


)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/chassis_control_dr16
    ${CMAKE_CURRENT_LIST_DIR}/shoot_control_dr16
    ${CMAKE_CURRENT_LIST_DIR}/gimbal_control_dr16
    ${CMAKE_CURRENT_LIST_DIR}/pitch_control_dr16
    ${CMAKE_CURRENT_LIST_DIR}/vtx_control_dr16


)