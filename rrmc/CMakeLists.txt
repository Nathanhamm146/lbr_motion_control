cmake_minimum_required(VERSION 3.8)
project(rrmc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)                    # NEW: For Float64MultiArray
find_package(tf2_kdl REQUIRED)
find_package(tf2_ros REQUIRED)                     # NEW: For Buffer and TransformListener
find_package(tf2_geometry_msgs REQUIRED)           # NEW: For geometry transformations
find_package(rosidl_default_generators REQUIRED)
find_package(libreflexxestype2 REQUIRED)
find_package(reflexxes_wrapper REQUIRED)

include_directories(include)

# rosidl_generate_interfaces( ${PROJECT_NAME} "srv/Fk.srv" DEPENDENCIES geometry_msgs sensor_msgs)
# rosidl_get_typesupport_target( cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp )

add_library(rrmc SHARED src/ik_solver.cpp)

# Remove the problematic reflexxes_type_ii library link
# target_link_libraries( rrmc "${cpp_typesupport_target}" reflexxes_type_ii )

ament_target_dependencies(rrmc 
  rclcpp 
  geometry_msgs 
  sensor_msgs 
  std_msgs                        # NEW: Added std_msgs
  kdl_parser 
  tf2_kdl
  tf2_ros                         # NEW: Added tf2_ros
  tf2_geometry_msgs               # NEW: Added tf2_geometry_msgs
  libreflexxestype2
  reflexxes_wrapper
)

target_include_directories(rrmc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${libreflexxestype2_INCLUDE_DIRS}>
  $<BUILD_INTERFACE:${reflexxes_wrapper_INCLUDE_DIRS}>
  $<INSTALL_INTERFACE:include>
)

add_executable(ik_solver src/node.cpp)
target_link_libraries(ik_solver rrmc)

ament_target_dependencies(ik_solver 
  rclcpp 
  geometry_msgs 
  sensor_msgs 
  std_msgs                        # NEW: Added std_msgs
  kdl_parser 
  tf2_kdl
  tf2_ros                         # NEW: Added tf2_ros  
  tf2_geometry_msgs               # NEW: Added tf2_geometry_msgs
  libreflexxestype2
)

install(TARGETS rrmc 
  LIBRARY DESTINATION lib
)

install(TARGETS ik_solver 
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python scripts (removed duplicate)
install(PROGRAMS
  scripts/trajectory_visualizer.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()