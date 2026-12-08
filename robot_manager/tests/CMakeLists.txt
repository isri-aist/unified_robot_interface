cmake_minimum_required(VERSION 3.22)
find_package(GTest CONFIG)

if(NOT GTest_FOUND)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
  )
  set(gtest_force_shared_crt
      ON
      CACHE BOOL "" FORCE
  )
  FetchContent_MakeAvailable(googletest)
endif()
include(GoogleTest)

# ── E2E tests ──
add_executable(test_config_delivery test_config_delivery.cpp)
target_link_libraries(test_config_delivery PRIVATE GTest::gtest_main)

# Register with special label so it can be opted in/out
gtest_discover_tests(
  test_config_delivery
  PROPERTIES LABELS "e2e"
  TIMEOUT 30
)

add_executable(test_local_launch test_local_launch.cpp)
target_link_libraries(test_local_launch PRIVATE GTest::gtest_main)
gtest_discover_tests(
  test_local_launch
  PROPERTIES LABELS "launch"
  TIMEOUT 30
)

# ── In-process manager tests (fake backend, in-process interfaces) ──
# manager_fixture.h is the shared rig; later suites reuse it. robot_manager does
# not link the manager-side robot_interface it uses, so link it here as uri does.
add_executable(test_manager_flat_robot test_manager_flat_robot.cpp)
target_link_libraries(
  test_manager_flat_robot
  PRIVATE GTest::gtest_main robot_manager robot_interface robot_interface_lib
          mc_rtc::mc_rtc_loader
)
# Prefer the build tree's libraries over an installed uri on LD_LIBRARY_PATH:
# DT_RPATH, unlike DT_RUNPATH, takes precedence over it.
target_link_options(test_manager_flat_robot PRIVATE -Wl,--disable-new-dtags)
gtest_discover_tests(
  test_manager_flat_robot
  PROPERTIES
  TIMEOUT 60
)

# Robots made of several parts, plus reading the configurations in ../etc.
add_executable(test_manager_robot_parts test_manager_robot_parts.cpp)
target_link_libraries(
  test_manager_robot_parts
  PRIVATE GTest::gtest_main robot_manager robot_interface robot_interface_lib
          mc_rtc::mc_rtc_loader
)
target_compile_definitions(
  test_manager_robot_parts
  PRIVATE URI_MANAGER_ETC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../etc"
)
target_link_options(test_manager_robot_parts PRIVATE -Wl,--disable-new-dtags)
gtest_discover_tests(
  test_manager_robot_parts
  PROPERTIES
  TIMEOUT 60
)

# A failed part fails its robot.
add_executable(test_manager_part_failure test_manager_part_failure.cpp)
target_link_libraries(
  test_manager_part_failure
  PRIVATE GTest::gtest_main robot_manager robot_interface robot_interface_lib
          mc_rtc::mc_rtc_loader
)
target_link_options(test_manager_part_failure PRIVATE -Wl,--disable-new-dtags)
gtest_discover_tests(
  test_manager_part_failure
  PROPERTIES
  TIMEOUT 60
)

# Startup checks: misconfigured robots are refused.
add_executable(test_manager_startup_checks test_manager_startup_checks.cpp)
target_link_libraries(
  test_manager_startup_checks
  PRIVATE GTest::gtest_main robot_manager robot_interface robot_interface_lib
          mc_rtc::mc_rtc_loader
)
target_link_options(test_manager_startup_checks PRIVATE -Wl,--disable-new-dtags)
gtest_discover_tests(
  test_manager_startup_checks
  PROPERTIES
  TIMEOUT 60
)

# Parts of one robot in different control modes, and partial state.
add_executable(test_manager_mixed_parts test_manager_mixed_parts.cpp)
target_link_libraries(
  test_manager_mixed_parts
  PRIVATE GTest::gtest_main robot_manager robot_interface robot_interface_lib
          mc_rtc::mc_rtc_loader
)
target_link_options(test_manager_mixed_parts PRIVATE -Wl,--disable-new-dtags)
gtest_discover_tests(
  test_manager_mixed_parts
  PROPERTIES
  TIMEOUT 60
)

# Startup fixes: a part without an interface fails its robot, time-step errors
# name the part, velocities only when every part reports them.
add_executable(test_manager_fix_round test_manager_fix_round.cpp)
target_link_libraries(
  test_manager_fix_round
  PRIVATE GTest::gtest_main robot_manager robot_interface robot_interface_lib
          mc_rtc::mc_rtc_loader
)
target_link_options(test_manager_fix_round PRIVATE -Wl,--disable-new-dtags)
gtest_discover_tests(
  test_manager_fix_round
  PROPERTIES
  TIMEOUT 60
)

# RobotInterfaceBase::isInitialized() follows the part's robot by default.
add_executable(test_interface_initialized test_interface_initialized.cpp)
target_link_libraries(
  test_interface_initialized
  PRIVATE GTest::gtest_main robot_manager robot_interface robot_interface_lib
          mc_rtc::mc_rtc_loader
)
target_link_options(test_interface_initialized PRIVATE -Wl,--disable-new-dtags)
gtest_discover_tests(
  test_interface_initialized
  PROPERTIES
  TIMEOUT 60
)
