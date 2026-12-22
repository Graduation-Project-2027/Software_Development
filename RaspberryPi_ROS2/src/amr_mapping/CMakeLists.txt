cmake_minimum_required(VERSION 3.8)
project(amr_mapping)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

# With explicit PERMISSIONS these are copied, also by colcon build --symlink-install. A symlink would
# keep the mode from git (not executable, committed on Windows) and ros2 launch would not find them.
install(
  PROGRAMS
    scripts/scan_merger.py
    scripts/payload_filter.py
  DESTINATION lib/${PROJECT_NAME}
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE
)

ament_package()
