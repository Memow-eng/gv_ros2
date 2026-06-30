cmake_minimum_required(VERSION 3.8)

project(gv_ros2)

#set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_BUILD_TYPE "Debug")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(yaml-cpp REQUIRED)


message("cmake current source dir : ${CMAKE_CURRENT_SOURCE_DIR}")
SET(GV_INCLUDE_DIRS "/usr/local/include")

#find_package(OpenMP REQUIRED)
#if (OPENMP_FOUND)
#    MESSAGE("OPENMP Found")
#    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
#    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
#endif ()


find_package(OpenCV REQUIRED)

include_directories(
  ${GV_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)



set(dependencies
  cv_bridge
  image_transport
  rclcpp
  rclcpp_components
  std_msgs
  std_srvs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  pcl_ros
  pcl_conversions
)

add_executable(
  ${PROJECT_NAME}_node 
  src/gv_camera.h
  src/gv_camera.cpp
  src/gv_env.cpp
  )
# uvc usb-1.0 
target_link_libraries(
  ${PROJECT_NAME}_node
  ${OpenCV_LIBRARIES} 
  #pthread
  yaml-cpp 
  /usr/local/lib/libgvdev_sublib_d100.so
)

ament_target_dependencies(
  ${PROJECT_NAME}_node
  ${dependencies})

install(TARGETS
  ${PROJECT_NAME}_node
  DESTINATION 
  lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})


add_custom_target(res ALL DEPENDS ${RES_DIR_OUTPUT})

add_custom_command(TARGET res
  POST_BUILD 
  COMMAND echo "executing a res command"
  )

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
