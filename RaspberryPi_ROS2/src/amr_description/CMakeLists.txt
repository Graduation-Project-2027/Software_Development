cmake_minimum_required(VERSION 3.8)
project(amr_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY urdf launch rviz meshes worlds models
    DESTINATION share/${PROJECT_NAME}/
)

install(
    PROGRAMS scripts/lift_joint_states.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME lift_joint_states
)

ament_package()
