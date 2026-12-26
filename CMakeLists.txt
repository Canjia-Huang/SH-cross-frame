cmake_minimum_required(VERSION 3.30)
project(SHCrossFrame_CLI LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

if(NOT TARGET Geolio::geolio)
    set(GEOLIO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../geolio" CACHE PATH "Geolio source tree")
    add_subdirectory(cmake/geolio)
endif()

add_executable(SHCrossFrame_CLI src/main.cpp)
if(MSVC)
    target_compile_options(SHCrossFrame_CLI PRIVATE /utf-8)
endif()
target_link_libraries(SHCrossFrame_CLI PRIVATE Geolio::geolio)

include(CTest)
if(BUILD_TESTING)
    add_test(NAME help COMMAND SHCrossFrame_CLI --help)
    add_test(NAME invalid_weight COMMAND SHCrossFrame_CLI
        -i "${CMAKE_CURRENT_SOURCE_DIR}/data/bipyramid.mesh" -w -1)
    add_test(NAME incompatible_option COMMAND SHCrossFrame_CLI
        -i "${CMAKE_CURRENT_SOURCE_DIR}/data/bipyramid.mesh" --method algohex -w 2)
    set_tests_properties(invalid_weight incompatible_option PROPERTIES WILL_FAIL TRUE)
    foreach(mode IN ITEMS face cell algohex surface)
        add_test(NAME ${mode} COMMAND "${CMAKE_COMMAND}"
            "-DCLI=$<TARGET_FILE:SHCrossFrame_CLI>" "-DMODE=${mode}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/smoke.cmake")
    endforeach()
endif()
