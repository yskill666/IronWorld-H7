target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/pid_location/pid_location.c
    ${CMAKE_CURRENT_LIST_DIR}/pid_incremental/pid_incremental.c

)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/pid_location
    ${CMAKE_CURRENT_LIST_DIR}/pid_incremental

)