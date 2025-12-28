cmake_minimum_required(VERSION 3.8)
project(ros2_piper_tts)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(msg_files
  "msg/PiperAudioChunk.msg"
  "msg/PiperSynthesisOptions.msg"
  "msg/PiperVoiceInfo.msg"
)

set(srv_files
  "srv/GetDefaultSynthesisOptions.srv"
  "srv/GetVoice.srv"
  "srv/ListVoices.srv"
  "srv/LoadVoice.srv"
)

set(action_files
  "action/Synthesize.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
  DEPENDENCIES std_msgs builtin_interfaces
)

set(PIPER_LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../piper1-gpl/libpiper")
if(NOT EXISTS "${PIPER_LIB_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "libpiper not found at ${PIPER_LIB_DIR}. Run: vcs import src < src/ros2_piper_tts/ros2_piper_tts.repos")
endif()

add_subdirectory(${PIPER_LIB_DIR} ${CMAKE_CURRENT_BINARY_DIR}/libpiper_build)

add_library(ros2_piper_tts_core
  src/audio_serializer.cpp
  src/piper_engine.cpp
  src/wav_writer.cpp
)

target_include_directories(ros2_piper_tts_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(ros2_piper_tts_core
  piper
)

target_compile_features(ros2_piper_tts_core PUBLIC cxx_std_17)

add_executable(piper_node
  src/piper_node.cpp
)

target_link_libraries(piper_node
  ros2_piper_tts_core
)

target_include_directories(piper_node PRIVATE
  ${PIPER_LIB_DIR}/include
)

target_compile_features(piper_node PUBLIC cxx_std_17)

ament_target_dependencies(piper_node
  rclcpp
  rclcpp_action
  std_msgs
  builtin_interfaces
)

rosidl_target_interfaces(piper_node
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)

install(TARGETS ros2_piper_tts_core piper_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
