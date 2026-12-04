# RobotDriverFake: the fake driver plugin shipped with URI (see
# RobotDriverFake.h). Built into its own directory so tests can point the
# driver search path at it without scanning the whole lib/ dir, and installed
# next to the other drivers.
include(${PROJECT_SOURCE_DIR}/cmake/AddRobotDriver.cmake)

add_library(RobotDriverFake SHARED RobotDriverFake.cpp)
target_link_libraries(
  RobotDriverFake PRIVATE robot_driver_api mc_rtc::mc_rtc_utils
)
add_robot_driver(RobotDriverFake)
jrl_target_set_output_directory(
  RobotDriverFake OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
)

install(TARGETS RobotDriverFake LIBRARY DESTINATION lib/robot_interface)
