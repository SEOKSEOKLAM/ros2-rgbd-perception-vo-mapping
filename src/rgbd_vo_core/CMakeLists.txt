cmake_minimum_required(VERSION 3.16)
project(rgbd_vo_core)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rgbd_perception_core REQUIRED)

add_library(${PROJECT_NAME} SHARED src/vo.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC ${OpenCV_LIBS} Eigen3::Eigen rgbd_perception_core::rgbd_perception_core)

add_executable(tum_rgbd_vo_runner src/tum_rgbd_vo_runner.cpp)
target_link_libraries(tum_rgbd_vo_runner PRIVATE ${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} tum_rgbd_vo_runner
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(OpenCV Eigen3 rgbd_perception_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vo test/test_vo.cpp)
  target_link_libraries(test_vo ${PROJECT_NAME})
endif()

ament_package()
