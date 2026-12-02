cmake_minimum_required(VERSION 3.16)
project(indoor_sensing_msgs LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Protobuf REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/ProtoEnvelope.msg")
set(PROTOBUF_GENERATE_CPP_APPEND_PATH ON)
file(GLOB PROTO_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/proto/*.proto")
protobuf_generate_cpp(PROTO_CPP PROTO_HEADERS ${PROTO_SOURCES})
add_library(indoor_proto STATIC ${PROTO_CPP} ${PROTO_HEADERS})
set_target_properties(indoor_proto PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(indoor_proto PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/offline/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/offline/include/inputs>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(indoor_proto PUBLIC protobuf::libprotobuf)
rosidl_get_typesupport_target(CPP_TYPESUPPORT ${PROJECT_NAME} rosidl_typesupport_cpp)
include(CTest)
if(BUILD_TESTING)
  add_executable(codec_roundtrip examples/codec_roundtrip.cpp)
  target_link_libraries(codec_roundtrip PRIVATE indoor_proto "${CPP_TYPESUPPORT}")
  add_test(NAME protobuf_envelope_roundtrip COMMAND codec_roundtrip)
endif()

set(DESCRIPTOR "${CMAKE_CURRENT_BINARY_DIR}/indoor.desc")
add_custom_command(OUTPUT "${DESCRIPTOR}"
  COMMAND protobuf::protoc -I "${CMAKE_CURRENT_SOURCE_DIR}/proto"
    --descriptor_set_out=${DESCRIPTOR} --include_imports ${PROTO_SOURCES}
  DEPENDS ${PROTO_SOURCES} VERBATIM)
add_custom_target(indoor_descriptor ALL DEPENDS "${DESCRIPTOR}")

install(TARGETS indoor_proto EXPORT indoor_protoTargets ARCHIVE DESTINATION lib)
install(FILES ${PROTO_HEADERS} DESTINATION include/${PROJECT_NAME})
install(FILES offline/include/inputs/proto_codec.hpp DESTINATION include/${PROJECT_NAME}/inputs)
install(FILES "${DESCRIPTOR}" DESTINATION share/${PROJECT_NAME}/schema)
install(DIRECTORY proto config DESTINATION share/${PROJECT_NAME})
ament_export_targets(indoor_protoTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(rosidl_default_runtime Protobuf)
ament_package()
