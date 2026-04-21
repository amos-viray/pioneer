cmake_minimum_required(VERSION 3.8)
project(ariaNode)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(ariaNode src/ariaNode.cpp)

ament_target_dependencies(ariaNode
  geometry_msgs
  rclcpp
)

target_include_directories(ariaNode PUBLIC /AriaCoda/include)
target_link_directories(ariaNode PUBLIC /AriaCoda/lib)
target_link_libraries(ariaNode Aria)

set_target_properties(ariaNode PROPERTIES
  BUILD_RPATH "/AriaCoda/lib"
  INSTALL_RPATH "/AriaCoda/lib"
)

install(TARGETS ariaNode
  DESTINATION lib/${PROJECT_NAME})

ament_package()
