cmake_minimum_required(VERSION 3.16)
project(roscon_planner)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(roscon_kinematics REQUIRED)
find_library(MDN_SOLVER_LIBRARY mdn_solver
             HINTS "${roscon_kinematics_DIR}/../../../lib" REQUIRED)
find_package(roscon_collision REQUIRED)
find_package(roscon_msgs REQUIRED)
find_package(ompl REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(interactive_markers REQUIRED)
add_library(planner_common SHARED src/common/validation.cpp)
target_include_directories(planner_common PUBLIC include)
target_link_libraries(planner_common PUBLIC roscon_collision::scene_checker
                                            Eigen3::Eigen)
ament_target_dependencies(planner_common PUBLIC roscon_kinematics)
install(TARGETS planner_common LIBRARY DESTINATION lib)
add_library(
  point_to_point_planner SHARED
  src/point_to_point/planner.cpp src/point_to_point/joint_sampling.cpp
  src/point_to_point/chomp_refinement.cpp)
target_include_directories(point_to_point_planner PUBLIC include)
target_link_libraries(point_to_point_planner PUBLIC planner_common ompl::ompl)
ament_target_dependencies(point_to_point_planner PUBLIC roscon_kinematics)
add_library(surface_planner SHARED src/surface/planner.cpp src/surface/timing.cpp)
add_library(dual_planner SHARED src/dual/planner.cpp src/dual/surface.cpp)
target_link_libraries(dual_planner PUBLIC point_to_point_planner surface_planner)
install(TARGETS dual_planner LIBRARY DESTINATION lib)
add_executable(collision_benchmark scripts/benchmark/collision_benchmark.cpp)
target_link_libraries(collision_benchmark planner_common yaml-cpp)
install(TARGETS collision_benchmark DESTINATION lib/${PROJECT_NAME})
add_executable(dual_benchmark scripts/benchmark/dual_benchmark.cpp)
target_link_libraries(dual_benchmark dual_planner yaml-cpp)
install(TARGETS dual_benchmark DESTINATION lib/${PROJECT_NAME})
target_link_libraries(surface_planner PUBLIC planner_common)
add_executable(planning_node src/planning_node.cpp)
target_include_directories(planning_node PRIVATE src)
target_link_libraries(planning_node dual_planner surface_planner point_to_point_planner
                      ${MDN_SOLVER_LIBRARY})
ament_target_dependencies(
  planning_node
  rclcpp
  roscon_msgs
  sensor_msgs
  geometry_msgs
  trajectory_msgs
  visualization_msgs
  std_msgs
  std_srvs
  interactive_markers)
install(TARGETS surface_planner LIBRARY DESTINATION lib)
install(PROGRAMS scripts/dual_robot_demo.py scripts/dual_robot_model.py DESTINATION lib/${PROJECT_NAME})
install(TARGETS planning_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS point_to_point_planner LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(
  DIRECTORY config launch docs
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(roscon_description REQUIRED)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    scripts/dual_robot_model.py test/make_dual_fixtures.py)
  set(DUAL_FIXTURES ${CMAKE_CURRENT_BINARY_DIR}/dual_fixtures)
  execute_process(COMMAND /usr/bin/python3
    ${CMAKE_CURRENT_SOURCE_DIR}/test/make_dual_fixtures.py
    ${roscon_description_DIR}/../urdf/irb1300.urdf ${DUAL_FIXTURES}
    ${CMAKE_CURRENT_SOURCE_DIR}/scripts COMMAND_ERROR_IS_FATAL ANY)
  ament_add_gtest(test_dual_planner test/test_dual_planner.cpp)
  target_link_libraries(test_dual_planner dual_planner)
  target_compile_definitions(test_dual_planner PRIVATE DUAL_FIXTURES="${DUAL_FIXTURES}")
  ament_add_gtest(test_dual_collision test/test_dual_collision.cpp)
  target_link_libraries(test_dual_collision planner_common ${MDN_SOLVER_LIBRARY})
  target_compile_definitions(test_dual_collision PRIVATE DUAL_FIXTURES="${DUAL_FIXTURES}"
    MDN_MODEL="${roscon_kinematics_DIR}/../models/seed_mdn.json")
  ament_add_gtest(test_surface_ik test/test_surface_ik.cpp)
  target_include_directories(test_surface_ik PRIVATE src)
  target_link_libraries(test_surface_ik surface_planner ${MDN_SOLVER_LIBRARY})
  ament_target_dependencies(test_surface_ik rclcpp)
  target_compile_definitions(
    test_surface_ik
    PRIVATE ABB_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf"
            MDN_MODEL="${roscon_kinematics_DIR}/../models/seed_mdn.json")
  ament_add_gtest(test_surface test/test_surface.cpp)
  target_link_libraries(test_surface surface_planner)
  target_compile_definitions(
    test_surface
    PRIVATE
      BLOCKED_ENVIRONMENT="${CMAKE_CURRENT_SOURCE_DIR}/test/surface_blocked.yaml"
      ABB_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf"
      TEST_ENVIRONMENT="${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml")
  set_tests_properties(test_surface PROPERTIES TIMEOUT 180)
  ament_add_gtest(test_point_to_point test/test_point_to_point.cpp)
  target_link_libraries(test_point_to_point point_to_point_planner)
  set_tests_properties(test_point_to_point PROPERTIES TIMEOUT 240)
  target_compile_definitions(
    test_point_to_point
    PRIVATE
      ABB_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf"
      SWEEP_URDF="${CMAKE_CURRENT_SOURCE_DIR}/test/one_joint.urdf"
      SWEEP_ENVIRONMENT="${CMAKE_CURRENT_SOURCE_DIR}/test/sweep_obstacle.yaml"
      TEST_ENVIRONMENT="${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml")
  ament_add_pytest_test(dual_demo test/test_dual_demo.py TIMEOUT 240 ENV ROS_DOMAIN_ID=117)
  ament_add_pytest_test(zero_start test/test_zero_start.py TIMEOUT 30
    ENV PLANNER_EXECUTABLE=$<TARGET_FILE:planning_node>
        PLANNER_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
        PLANNER_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
        ROS_DOMAIN_ID=106)
  ament_add_pytest_test(
    surface_integration
    test/test_surface_integration.py
    TIMEOUT
    90
    ENV
    SURFACE_EXECUTABLE=$<TARGET_FILE:planning_node>
    SURFACE_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
    SURFACE_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
    SURFACE_EXAMPLE=${CMAKE_CURRENT_SOURCE_DIR}/config/surface_example.yaml
    MDN_MODEL=${roscon_kinematics_DIR}/../models/seed_mdn.json
    ROS_DOMAIN_ID=103)
  ament_add_pytest_test(
    surface_preview
    test/test_surface_preview.py
    TIMEOUT
    90
    ENV
    PLANNER_EXECUTABLE=$<TARGET_FILE:planning_node>
    PLANNER_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
    PLANNER_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
    SURFACE_EXAMPLE=${CMAKE_CURRENT_SOURCE_DIR}/config/surface_example.yaml
    MDN_MODEL=${roscon_kinematics_DIR}/../models/seed_mdn.json
    ROS_DOMAIN_ID=105)
  ament_add_pytest_test(
    point_to_point_integration
    test/test_point_to_point_integration.py
    TIMEOUT
    180
    ENV
    PLANNER_EXECUTABLE=$<TARGET_FILE:planning_node>
    PLANNER_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
    PLANNER_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
    ROS_DOMAIN_ID=102)
endif()
ament_export_include_directories(include)
ament_export_libraries(dual_planner point_to_point_planner surface_planner planner_common)
ament_export_dependencies(roscon_kinematics roscon_collision Eigen3)
ament_package()
