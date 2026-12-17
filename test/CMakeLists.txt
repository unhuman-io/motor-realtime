add_executable(test_multipoll test_multipoll.cpp)
target_link_libraries(test_multipoll motor_manager)
add_test(NAME test_multipoll COMMAND test_multipoll)

add_executable(test_simulated_motor test_simulated_motor.cpp)
target_link_libraries(test_simulated_motor motor_manager)
add_test(NAME test_simulated_motor COMMAND test_simulated_motor)

add_executable(test_realtime_thread test_realtime_thread.cpp)
target_link_libraries(test_realtime_thread motor_manager)
add_test(NAME test_realtime_thread COMMAND test_realtime_thread)
# It asserts how a thread keeps time. CI runs it on its own runner and leaves it out on
# the shared ones (ctest -LE timing), where a pause of a millisecond fails it.
set_tests_properties(test_realtime_thread PROPERTIES LABELS timing)

add_executable(test_motor test_motor.cpp)
target_link_libraries(test_motor motor_manager)
add_test(NAME test_motor COMMAND test_motor)

add_executable(test_motor_manager_errors test_motor_manager_errors.cpp)
target_link_libraries(test_motor_manager_errors motor_manager)
add_test(NAME test_motor_manager_errors COMMAND test_motor_manager_errors)

add_executable(test_cstack test_cstack.cpp)
target_link_libraries(test_cstack motor_manager)
add_test(NAME test_cstack COMMAND test_cstack)

add_executable(test_motor_thread test_motor_thread.cpp)
target_link_libraries(test_motor_thread motor_manager)
add_test(NAME test_motor_thread COMMAND test_motor_thread)

add_executable(test_text_file test_text_file.cpp)
target_link_libraries(test_text_file motor_manager)
add_test(NAME test_text_file COMMAND test_text_file)

add_executable(test_named_lock test_named_lock.cpp)
target_link_libraries(test_named_lock motor_manager)
add_test(NAME test_named_lock COMMAND test_named_lock)

add_executable(test_uart_obot_exchange test_uart_obot_exchange.cpp)
target_link_libraries(test_uart_obot_exchange motor_manager util)
add_test(NAME test_uart_obot_exchange COMMAND test_uart_obot_exchange)

add_executable(test_udp_late_answer test_udp_late_answer.cpp)
target_link_libraries(test_udp_late_answer motor_manager)
add_test(NAME test_udp_late_answer COMMAND test_udp_late_answer)

if(TARGET motor_util)
    add_test(NAME motor_util_error_exit_code COMMAND motor_util --can nosuchif0:1)
    set_tests_properties(motor_util_error_exit_code PROPERTIES WILL_FAIL TRUE)
    add_test(NAME motor_util_complete COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test_motor_util_complete.sh $<TARGET_FILE:motor_util>)
endif()
