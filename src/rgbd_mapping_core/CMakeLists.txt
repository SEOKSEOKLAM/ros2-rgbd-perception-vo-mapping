cmake_minimum_required(VERSION 3.16)
project(rgbd_mapping_core)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(Eigen3 REQUIRED)
find_package(rgbd_perception_core REQUIRED)
find_package(rgbd_vo_core REQUIRED)

add_library(${PROJECT_NAME} SHARED src/mapping.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include> ${PCL_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PUBLIC ${OpenCV_LIBS} ${PCL_LIBRARIES} Eigen3::Eigen
  rgbd_perception_core::rgbd_perception_core rgbd_vo_core::rgbd_vo_core)
target_compile_definitions(${PROJECT_NAME} PUBLIC ${PCL_DEFINITIONS})

add_executable(tum_mapping_runner src/tum_mapping_runner.cpp)
target_link_libraries(tum_mapping_runner PRIVATE ${PROJECT_NAME})
add_executable(map_consistency_evaluator src/map_consistency_evaluator.cpp)
target_link_libraries(map_consistency_evaluator PRIVATE ${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS tum_mapping_runner map_consistency_evaluator RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(OpenCV PCL Eigen3 rgbd_perception_core rgbd_vo_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mapping test/test_mapping.cpp)
  target_link_libraries(test_mapping ${PROJECT_NAME})
endif()
ament_package()
