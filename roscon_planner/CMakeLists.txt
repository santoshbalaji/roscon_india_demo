cmake_minimum_required(VERSION 3.16)
project(roscon_planner)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(roscon_kinematics REQUIRED)
find_package(roscon_collision REQUIRED)
find_package(roscon_msgs REQUIRED)
find_package(ompl REQUIRED)
find_package(stomp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(interactive_markers REQUIRED)
add_library(planner_core SHARED src/planner.cpp src/stomp_refinement.cpp src/chomp_refinement.cpp)
target_include_directories(planner_core PUBLIC include)
target_link_libraries(planner_core PUBLIC roscon_collision::scene_checker ompl::ompl stomp::stomp Eigen3::Eigen)
ament_target_dependencies(planner_core PUBLIC roscon_kinematics)
add_library(cartesian_planner SHARED src/cartesian_planner.cpp)
target_link_libraries(cartesian_planner PUBLIC planner_core)
add_executable(planner_node src/node.cpp)
target_link_libraries(planner_node cartesian_planner)
ament_target_dependencies(planner_node rclcpp roscon_msgs sensor_msgs geometry_msgs trajectory_msgs visualization_msgs std_msgs std_srvs interactive_markers)
add_executable(cartesian_planner_node src/cartesian_node.cpp)
target_link_libraries(cartesian_planner_node cartesian_planner)
ament_target_dependencies(cartesian_planner_node rclcpp roscon_msgs trajectory_msgs)
install(TARGETS cartesian_planner LIBRARY DESTINATION lib)
install(TARGETS cartesian_planner_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS planner_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS planner_core LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch docs DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(roscon_description REQUIRED)
  ament_add_gtest(test_cartesian test/test_cartesian.cpp)
  target_link_libraries(test_cartesian cartesian_planner)
  target_compile_definitions(test_cartesian PRIVATE
    BLOCKED_ENVIRONMENT="${CMAKE_CURRENT_SOURCE_DIR}/test/cartesian_blocked.yaml"
    ABB_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf"
    TEST_ENVIRONMENT="${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml")
  set_tests_properties(test_cartesian PROPERTIES TIMEOUT 180)
  ament_add_gtest(test_planner test/test_planner.cpp)
  target_link_libraries(test_planner planner_core)
  set_tests_properties(test_planner PROPERTIES TIMEOUT 240)
  target_compile_definitions(test_planner PRIVATE
    ABB_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf"
    SWEEP_URDF="${CMAKE_CURRENT_SOURCE_DIR}/test/one_joint.urdf"
    SWEEP_ENVIRONMENT="${CMAKE_CURRENT_SOURCE_DIR}/test/sweep_obstacle.yaml"
    TEST_ENVIRONMENT="${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml")
  ament_add_pytest_test(cartesian_integration test/test_cartesian_integration.py TIMEOUT 90
    ENV CARTESIAN_EXECUTABLE=$<TARGET_FILE:cartesian_planner_node>
        CARTESIAN_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
        CARTESIAN_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
        CARTESIAN_EXAMPLE=${CMAKE_CURRENT_SOURCE_DIR}/config/cartesian_example.yaml
        ROS_DOMAIN_ID=103)
  ament_add_pytest_test(cartesian_preview test/test_cartesian_preview.py TIMEOUT 90
    ENV PLANNER_EXECUTABLE=$<TARGET_FILE:planner_node>
        PLANNER_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
        PLANNER_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
        CARTESIAN_EXAMPLE=${CMAKE_CURRENT_SOURCE_DIR}/config/cartesian_example.yaml
        ROS_DOMAIN_ID=105)
  ament_add_pytest_test(planner_integration test/test_integration.py TIMEOUT 180
    ENV PLANNER_EXECUTABLE=$<TARGET_FILE:planner_node>
        PLANNER_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
        PLANNER_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
        ROS_DOMAIN_ID=102)
endif()
ament_export_include_directories(include)
ament_export_libraries(planner_core cartesian_planner)
ament_export_dependencies(roscon_kinematics roscon_collision Eigen3)
ament_package()
