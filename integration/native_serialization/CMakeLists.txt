cmake_minimum_required(VERSION 3.15)
project(native_serialization_consumer LANGUAGES CXX)

find_package(tesseract_planning REQUIRED COMPONENTS command_language)

add_executable(native_serialization_consumer consumer.cpp)
target_compile_features(native_serialization_consumer PRIVATE cxx_std_17)
target_link_libraries(native_serialization_consumer PRIVATE tesseract::command_language)

file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/consumer-$<CONFIG>.txt"
     CONTENT "$<TARGET_FILE:native_serialization_consumer>\n")
