cmake_minimum_required(VERSION 3.16)
project(pokedex_detection_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)
FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

enable_testing()

add_executable(test_detection
    test_detection.cpp
    ../main/detection_logic/detection_logic.cpp
)
target_include_directories(test_detection PRIVATE ../main/detection_logic)
target_link_libraries(test_detection PRIVATE GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(test_detection)
