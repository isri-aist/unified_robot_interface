find_package(GTest REQUIRED)
include(GoogleTest)

function(add_test TEST_NAME)
  add_executable(${TEST_NAME} ${ARGN})
  target_link_libraries(${TEST_NAME} PRIVATE GTest::gtest_main)

  gtest_discover_tests(${TEST_NAME} LABELS "controller" TIMEOUT 10)
endfunction()

if(ROBOT_CONTROLLER_WITH_MC_RTC)
  find_package(mc_rtc REQUIRED)
  add_test(test_joint_names_mc_rtc test_joint_names_mc_rtc.cpp)
  target_link_libraries(
    test_joint_names_mc_rtc PRIVATE robot_controller::mc_rtc mc_rtc::mc_control
  )
endif()
