cmake_minimum_required(VERSION 3.8)
project(sfitc_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3 -march=native -ffast-math)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)

# Eigen3 on Ubuntu
find_package(Eigen3 REQUIRED)

add_executable(lu
  src/lu.cpp
)

target_include_directories(lu PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(lu
  rclcpp
  sensor_msgs
  nav_msgs
  message_filters
)

install(TARGETS lu
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
