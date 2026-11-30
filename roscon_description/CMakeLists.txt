cmake_minimum_required(VERSION 3.16)
project(roscon_description)
find_package(ament_cmake REQUIRED)
find_program(XACRO_EXECUTABLE xacro REQUIRED)
# Keep one editable robot model; older C++ demos read the expanded URDF.
add_custom_command(
  OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/irb1300.urdf
  COMMAND
    ${XACRO_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/urdf/irb1300.urdf.xacro -o
    ${CMAKE_CURRENT_BINARY_DIR}/irb1300.urdf
  DEPENDS urdf/irb1300.urdf.xacro urdf/irb1300_macro.xacro)
add_custom_target(robot_urdf ALL
                  DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/irb1300.urdf)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/irb1300.urdf
        DESTINATION share/${PROJECT_NAME}/urdf)
add_custom_command(
  OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/irb1300_welding.urdf
  COMMAND
    ${XACRO_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/urdf/irb1300_welding.urdf.xacro gazebo:=false
    simple_collision:=false -o ${CMAKE_CURRENT_BINARY_DIR}/irb1300_welding.urdf
  DEPENDS urdf/irb1300_welding.urdf.xacro urdf/irb1300_macro.xacro)
add_custom_target(welding_urdf ALL
                  DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/irb1300_welding.urdf)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/irb1300_welding.urdf
        DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY urdf meshes launch rviz docs
        DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE NOTICE.md DESTINATION share/${PROJECT_NAME})
ament_package()
