cmake_minimum_required(VERSION 3.8)
project(chcnav)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)
set(dependencies rclcpp std_msgs geometry_msgs sensor_msgs tf2_geometry_msgs tf2_ros)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HcSentence.msg" "msg/HcInspvatzcb.msg" "msg/HcRawimub.msg"
  "msg/Int8Array.msg" "msg/String.msg" DEPENDENCIES std_msgs geometry_msgs
)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)

set(parser src/hc_msg_parser_node)
set(connector ${parser}/device_connector)
set(serial ${connector}/serial_common/serial)
set(protocol src/hc_cgi_protocol_process_node)
set(ntrip src/ntrip_server_node)

function(add_chc_node name)
  add_executable(${name} ${ARGN})
  target_compile_features(${name} PRIVATE cxx_std_17)
  target_link_libraries(${name} "${typesupport}" Threads::Threads)
  ament_target_dependencies(${name} ${dependencies})
  install(TARGETS ${name} DESTINATION lib/${PROJECT_NAME})
endfunction()

add_chc_node(hc_msg_parser_launch_node ${parser}/hc_msg_parser_launch_node.cpp
  ${parser}/hc_msg_parser/hc_msg_parser.c
  ${serial}/src/serial.cc ${serial}/src/impl/unix.cc
  ${serial}/src/impl/list_ports/list_ports_linux.cc)
target_include_directories(hc_msg_parser_launch_node PRIVATE ${parser}/hc_msg_parser
  ${connector} ${connector}/udp_common ${connector}/tcp_common ${connector}/file_common
  ${connector}/serial_common ${serial}/include)
add_chc_node(hc_cgi_protocol_process_node ${protocol}/hc_cgi_protocol_process_node.cpp ${protocol}/hc_cgi_protocol.c)
foreach(name IN ITEMS chcnav_fix_demo record_msg_to_file time_uniformity_node)
  add_chc_node(${name} src/demo/${name}.cpp)
endforeach()

set(sdk "${CMAKE_CURRENT_SOURCE_DIR}/lib/${CMAKE_SYSTEM_PROCESSOR}/libswas_sdk.a")
if(EXISTS "${sdk}")
  add_chc_node(ntrip_server_launch_node ${ntrip}/ntrip_server_launch_node.cpp ${ntrip}/swas_server.cpp)
  target_link_libraries(ntrip_server_launch_node "${sdk}" ${CMAKE_DL_LIBS})
endif()
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch FILES_MATCHING PATTERN "*.launch.xml")
ament_package()
