cmake_minimum_required(VERSION 3.22)
project(resilientbot_control LANGUAGES CXX)

option(RB_TESTS "Build the C++ tests" ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(nlohmann_json 3.11 REQUIRED)

add_library(rb STATIC control-cpp/src/diagnosis.cpp control-cpp/src/engine.cpp control-cpp/src/joint.cpp
                      control-cpp/src/cartpole.cpp control-cpp/src/biped.cpp)
target_include_directories(rb PUBLIC control-cpp/include)
target_link_libraries(rb PUBLIC Eigen3::Eigen nlohmann_json::nlohmann_json)
target_compile_options(rb PRIVATE -Wall -Wextra $<$<BOOL:${RB_TESTS}>:-Werror>)

add_executable(rb_control control-cpp/src/main.cpp)
target_link_libraries(rb_control PRIVATE rb)
set_target_properties(rb_control PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/control-cpp)

if(RB_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(rb_tests control-cpp/tests/control_test.cpp)
  target_link_libraries(rb_tests PRIVATE rb GTest::gtest_main)
  gtest_discover_tests(rb_tests)
endif()
