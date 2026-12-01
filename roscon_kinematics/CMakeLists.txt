cmake_minimum_required(VERSION 3.16)
project(roscon_kinematics)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(
  $<$<COMPILE_LANGUAGE:CXX>:-Wall> $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
  $<$<COMPILE_LANGUAGE:CXX>:-Wpedantic>)
find_package(ament_cmake REQUIRED)
find_package(roscon_description REQUIRED)
find_program(XACRO_EXECUTABLE xacro REQUIRED)
add_custom_command(
  OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/track.urdf
  COMMAND ${XACRO_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/urdf/track.urdf.xacro
          -o ${CMAKE_CURRENT_BINARY_DIR}/track.urdf
  DEPENDS urdf/track.urdf.xacro
          ${roscon_description_DIR}/../urdf/irb1300_macro.xacro)
add_custom_target(track_urdf ALL DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/track.urdf)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/track.urdf
        DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY urdf/ DESTINATION share/${PROJECT_NAME}/urdf)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(roscon_msgs REQUIRED)
find_package(roscon_collision REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
# Optional user-local installation; system IPOPT remains the default.
set(IPOPT_PREFIX
    ""
    CACHE PATH "Persistent IPOPT prefix containing lib/pkgconfig/ipopt.pc")
if(IPOPT_PREFIX)
  if(NOT EXISTS "${IPOPT_PREFIX}/lib/pkgconfig/ipopt.pc")
    message(FATAL_ERROR "IPOPT_PREFIX must contain lib/pkgconfig/ipopt.pc")
  endif()
  set(ENV{PKG_CONFIG_PATH}
      "${IPOPT_PREFIX}/lib/pkgconfig:$ENV{PKG_CONFIG_PATH}")
  # Install environment hooks so transitive dependencies (MUMPS, Scotch) resolve
  # after sourcing this workspace, not just inside the build shell.
  configure_file(config/ipopt_paths.dsv.in
                 ${CMAKE_CURRENT_BINARY_DIR}/ipopt_paths.dsv @ONLY)
  ament_environment_hooks(${CMAKE_CURRENT_BINARY_DIR}/ipopt_paths.dsv)
endif()
pkg_check_modules(IPOPT REQUIRED IMPORTED_TARGET ipopt)
# CUDA inference is optional at build time, but device selection is explicit at
# runtime.
option(ROSCON_ENABLE_CUDA "Build CUDA MDN inference" ON)
include(CheckLanguage)
if(ROSCON_ENABLE_CUDA)
  if(NOT CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES "75-real;75-virtual")
  endif()
  check_language(CUDA)
endif()
if(ROSCON_ENABLE_CUDA AND CMAKE_CUDA_COMPILER)
  enable_language(CUDA)
  find_package(CUDAToolkit REQUIRED)
  add_library(mdn_gpu STATIC src/mdn/gpu_mdn.cu)
  set_target_properties(mdn_gpu PROPERTIES CUDA_STANDARD 17
                                           CUDA_STANDARD_REQUIRED ON)
  target_compile_options(mdn_gpu
                         PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:--fmad=false>)
  target_link_libraries(mdn_gpu PRIVATE CUDA::cudart)
else()
  add_library(mdn_gpu STATIC src/mdn/gpu_mdn_unavailable.cpp)
endif()
set_target_properties(mdn_gpu PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(mdn_gpu PRIVATE include)
# Both methods depend only on common robot math, never on each other.
add_library(kinematics_common SHARED src/common/kinematics.cpp
                                     src/common/configuration.cpp)
target_include_directories(
  kinematics_common
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)
target_link_libraries(kinematics_common PUBLIC Eigen3::Eigen
                                               ${orocos_kdl_LIBRARIES})
ament_target_dependencies(kinematics_common PUBLIC kdl_parser urdf)

add_library(ik_solver SHARED src/ipopt/solver.cpp src/ipopt/seeds.cpp)
target_link_libraries(
  ik_solver
  PUBLIC kinematics_common
  PRIVATE PkgConfig::IPOPT)
add_library(mdn_solver SHARED src/mdn/learned_seeds.cpp src/mdn/refine.cpp)
target_link_libraries(
  mdn_solver
  PUBLIC kinematics_common
  PRIVATE mdn_gpu yaml-cpp)

add_executable(generate_ik_data src/training/generate_ik_data.cpp)
target_link_libraries(generate_ik_data mdn_solver yaml-cpp)
install(TARGETS generate_ik_data DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/train_mdn.py scripts/training_node.py
        DESTINATION lib/${PROJECT_NAME})
add_executable(ik_node src/node.cpp)
target_link_libraries(ik_node ik_solver mdn_solver
                      roscon_collision::scene_checker)
ament_target_dependencies(
  ik_node
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  std_srvs
  interactive_markers
  roscon_msgs)
install(
  TARGETS kinematics_common ik_solver mdn_solver ik_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
# Keep the track RViz layout identical; only its fixed frame differs.
file(READ ${CMAKE_CURRENT_SOURCE_DIR}/config/demo.rviz TRACK_RVIZ)
string(REPLACE "Fixed Frame: base_link" "Fixed Frame: track_base" TRACK_RVIZ
               "${TRACK_RVIZ}")
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/track.rviz "${TRACK_RVIZ}")
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/track.rviz
        DESTINATION share/${PROJECT_NAME}/config)
install(
  DIRECTORY launch config models docs
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES README.md LICENSE requirements-gpu.txt
        DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(roscon_description REQUIRED)
  ament_add_gtest(test_abb test/test_abb.cpp)
  target_link_libraries(test_abb ik_solver)
  target_compile_definitions(
    test_abb
    PRIVATE ABB_TEST_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf")
  ament_add_gtest(test_collision_filter test/test_collision_filter.cpp)
  target_link_libraries(test_collision_filter ik_solver
                        roscon_collision::scene_checker)
  target_compile_definitions(
    test_collision_filter
    PRIVATE ABB_TEST_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf"
            ABB_SCENE="${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml"
            EMPTY_SCENE="${CMAKE_CURRENT_SOURCE_DIR}/test/empty_scene.yaml"
            BLOCKED_SCENE="${CMAKE_CURRENT_SOURCE_DIR}/test/blocked_scene.yaml")
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    collision_filter_integration
    test/test_collision_integration.py
    TIMEOUT
    120
    ENV
    IK_EXECUTABLE=$<TARGET_FILE:ik_node>
    IK_PARAMETERS=${CMAKE_CURRENT_SOURCE_DIR}/config/solver.yaml
    IK_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
    IK_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
    ROS_DOMAIN_ID=96)
  ament_add_gtest(test_learned test/test_learned.cpp)
  target_link_libraries(test_learned mdn_solver yaml-cpp
                        roscon_collision::scene_checker)
  target_compile_definitions(
    test_learned
    PRIVATE ABB_TEST_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf"
            MDN_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/models/seed_mdn.json"
            ABB_SCENE="${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml")
  set_tests_properties(test_learned PROPERTIES TIMEOUT 120)
  ament_add_pytest_test(
    zero_start
    test/test_zero_start.py
    TIMEOUT
    45
    ENV
    IK_EXECUTABLE=$<TARGET_FILE:ik_node>
    IK_PARAMETERS=${CMAKE_CURRENT_SOURCE_DIR}/config/solver.yaml
    IK_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
    IK_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
    ROS_DOMAIN_ID=111)
  ament_add_pytest_test(
    learned_integration
    test/test_learned_integration.py
    TIMEOUT
    240
    ENV
    IK_EXECUTABLE=$<TARGET_FILE:ik_node>
    IK_PARAMETERS=${CMAKE_CURRENT_SOURCE_DIR}/config/solver.yaml
    IK_URDF=${roscon_description_DIR}/../urdf/irb1300.urdf
    IK_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
    IK_MODEL=${CMAKE_CURRENT_SOURCE_DIR}/models/seed_mdn.json
    IK_BLOCKED=${CMAKE_CURRENT_SOURCE_DIR}/test/learned_blocked_scene.yaml
    ROS_DOMAIN_ID=108)
  ament_add_pytest_test(train_mdn_gradients test/test_train_mdn.py TIMEOUT 30)
  ament_add_gtest(test_gpu_mdn test/test_gpu_mdn.cpp)
  target_link_libraries(test_gpu_mdn mdn_solver)
  add_dependencies(test_gpu_mdn track_urdf)
  target_compile_definitions(
    test_gpu_mdn
    PRIVATE ABB_TEST_URDF="${roscon_description_DIR}/../urdf/irb1300.urdf"
            TRACK_URDF="${CMAKE_CURRENT_BINARY_DIR}/track.urdf"
            MDN_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/models/seed_mdn.json"
            TRACK_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/models/track_mdn.json")
  ament_add_gtest(test_track test/test_track.cpp)
  target_link_libraries(test_track ik_solver mdn_solver)
  add_dependencies(test_track track_urdf)
  target_compile_definitions(
    test_track
    PRIVATE TRACK_URDF="${CMAKE_CURRENT_BINARY_DIR}/track.urdf"
            TRACK_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/models/track_mdn.json")
  ament_add_pytest_test(
    track_training
    test/test_track_training.py
    TIMEOUT
    180
    ENV
    IK_EXECUTABLE=$<TARGET_FILE:ik_node>
    IK_PARAMETERS=${CMAKE_CURRENT_SOURCE_DIR}/config/solver.yaml
    IK_ENVIRONMENT=${CMAKE_CURRENT_SOURCE_DIR}/config/environment.yaml
    TRACK_URDF=${CMAKE_CURRENT_BINARY_DIR}/track.urdf
    TRACK_MODEL=${CMAKE_CURRENT_SOURCE_DIR}/models/track_mdn.json
    TRAINING_NODE=${CMAKE_CURRENT_SOURCE_DIR}/scripts/training_node.py
    ROS_DOMAIN_ID=114)
  ament_add_gtest(test_solver test/test_solver.cpp)
  target_link_libraries(test_solver ik_solver)
  ament_add_gtest(test_mdn_solver test/test_mdn_solver.cpp)
  target_link_libraries(test_mdn_solver mdn_solver)
endif()
ament_export_include_directories(include)
ament_export_libraries(ik_solver kinematics_common mdn_solver)
ament_export_dependencies(yaml-cpp Eigen3 kdl_parser urdf orocos_kdl_vendor
                          orocos_kdl)
ament_package()
