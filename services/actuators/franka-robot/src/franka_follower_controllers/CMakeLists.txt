cmake_minimum_required(VERSION 3.8)
project(franka_follower_controllers)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  franka_msgs
  franka_semantic_components
  geometry_msgs
  sensor_msgs
  std_msgs
  Eigen3
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

add_library(
        ${PROJECT_NAME}
        SHARED
        src/joint_follower_controller.cpp
        src/cartesian_impedance_controller.cpp
        src/motion_generator.cpp
        src/safe_gravity_compensation_controller.cpp
)

target_include_directories(
        ${PROJECT_NAME}
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(
        ${PROJECT_NAME}
        PUBLIC
        ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

pluginlib_export_plugin_description_file(
        controller_interface franka_follower_controllers.xml
)

install(
        TARGETS
        ${PROJECT_NAME}
        RUNTIME DESTINATION bin
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
)

install(
        DIRECTORY include/
        DESTINATION include
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_reflex test/test_safety_reflex.cpp)
  target_include_directories(
          test_safety_reflex
          PUBLIC
          include
          ${EIGEN3_INCLUDE_DIRS}
  )
  ament_target_dependencies(
          test_safety_reflex
          Eigen3
  )

  # Cross-body capsule repulsion: the carriage transform math, the static-obstacle
  # placement and the RT no-allocation contract. Eigen-only, like the header it
  # covers (no rclcpp, no libfranka), so it runs standalone too.
  ament_add_gtest(test_collision_avoidance test/test_collision_avoidance.cpp)
  target_include_directories(
          test_collision_avoidance
          PUBLIC
          include
          ${EIGEN3_INCLUDE_DIRS}
  )
  ament_target_dependencies(
          test_collision_avoidance
          Eigen3
  )

  # Guards the W3 MotionGenerator reset()/constructor bit-identity (RT no-heap
  # refactor). Compiles motion_generator.cpp directly; needs rclcpp for
  # rclcpp::Duration.
  ament_add_gtest(test_motion_generator
          test/test_motion_generator.cpp
          src/motion_generator.cpp
  )
  target_include_directories(
          test_motion_generator
          PUBLIC
          include
          ${EIGEN3_INCLUDE_DIRS}
  )
  ament_target_dependencies(
          test_motion_generator
          rclcpp
          Eigen3
  )
endif()

ament_export_include_directories(
        include
)
ament_export_libraries(
        ${PROJECT_NAME}
)
ament_export_dependencies(
        controller_interface
        pluginlib
        rclcpp
        rclcpp_lifecycle
)

ament_package()
