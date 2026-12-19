cmake_minimum_required(VERSION 3.8)
project(kol3_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(vision_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

endif()

ament_package()

add_executable(yaklasma src/yaklasma.cpp)
ament_target_dependencies(yaklasma rclcpp geometry_msgs std_msgs)

# B10: YOLO düğümü, ONNX Runtime (WSL: x64, Pi 5: aarch64 sürümü aynı yere açılır)
set(ORT_KOK "$ENV{HOME}/onnxruntime" CACHE PATH "ONNX Runtime klasörü")
add_executable(yolo_dugumu src/yolo_dugumu.cpp)
target_include_directories(yolo_dugumu PRIVATE ${ORT_KOK}/include)
target_link_libraries(yolo_dugumu ${ORT_KOK}/lib/libonnxruntime.so)
set_target_properties(yolo_dugumu PROPERTIES INSTALL_RPATH ${ORT_KOK}/lib)
ament_target_dependencies(yolo_dugumu rclcpp sensor_msgs cv_bridge OpenCV vision_msgs)

install(TARGETS yaklasma yolo_dugumu DESTINATION lib/${PROJECT_NAME})
