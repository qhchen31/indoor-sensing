cmake_minimum_required(VERSION 3.16)
project(offline_perception LANGUAGES C CXX)
find_package(ament_cmake REQUIRED)
find_package(PCL 1.12 REQUIRED COMPONENTS common registration)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
set(OFFLINE_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../include")
add_library(indoor_gicp SHARED cpp/gicp.cpp)
target_compile_features(indoor_gicp PRIVATE cxx_std_17)
target_compile_options(indoor_gicp PRIVATE -O2)
target_include_directories(indoor_gicp PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(indoor_gicp ${PCL_LIBRARIES})
add_library(indoor_frontend STATIC cpp/frontend.cpp)
target_compile_features(indoor_frontend PRIVATE cxx_std_17)
target_include_directories(indoor_frontend PUBLIC
  $<BUILD_INTERFACE:${OFFLINE_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(indoor_frontend PUBLIC indoor_gicp yaml-cpp)
add_executable(estimate_worker cpp/worker.cpp)
target_link_libraries(estimate_worker indoor_frontend)
enable_testing()
add_executable(frontend_development_controls cpp/development_controls.cpp)
target_link_libraries(frontend_development_controls indoor_frontend)
add_test(NAME frontend_analytic_controls COMMAND frontend_development_controls)
add_library(indoor_fusion STATIC cpp/fusion.cpp)
target_compile_features(indoor_fusion PRIVATE cxx_std_17)
target_include_directories(indoor_fusion PUBLIC
  $<BUILD_INTERFACE:${OFFLINE_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(indoor_fusion PUBLIC Eigen3::Eigen)
add_executable(fusion_worker cpp/fusion_worker.cpp)
target_link_libraries(fusion_worker indoor_fusion yaml-cpp)
add_executable(fusion_development_controls cpp/fusion_controls.cpp)
target_link_libraries(fusion_development_controls indoor_fusion)
add_test(NAME fusion_analytic_controls COMMAND fusion_development_controls)
install(TARGETS indoor_gicp indoor_frontend indoor_fusion
  EXPORT indoor_frontendTargets LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
install(FILES
  "${OFFLINE_INCLUDE_DIR}/perception/frontend.hpp"
  "${OFFLINE_INCLUDE_DIR}/perception/fusion.hpp"
  DESTINATION include/${PROJECT_NAME}/perception)
install(TARGETS estimate_worker fusion_worker RUNTIME DESTINATION lib/${PROJECT_NAME})
install(FILES frontend.yaml fusion.yaml DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_libraries(indoor_gicp indoor_frontend indoor_fusion)
ament_export_dependencies(PCL yaml-cpp Eigen3)
ament_package()
