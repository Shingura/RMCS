cmake_minimum_required(VERSION 3.20)
project(custom_arm_protocol LANGUAGES CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O2 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

include_directories(${PROJECT_SOURCE_DIR}/include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_custom_arm_protocol test/test_protocol.cpp)
  if(TARGET test_custom_arm_protocol)
    target_include_directories(test_custom_arm_protocol PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_compile_features(test_custom_arm_protocol PRIVATE cxx_std_23)
  endif()

  ament_add_gtest(test_receiver_guard test/test_receiver_guard.cpp)
  if(TARGET test_receiver_guard)
    target_include_directories(test_receiver_guard PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_compile_features(test_receiver_guard PRIVATE cxx_std_23)
  endif()
endif()

ament_auto_package()
