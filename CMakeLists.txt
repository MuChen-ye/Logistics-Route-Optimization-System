cmake_minimum_required(VERSION 3.16)
project(routeopt LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

add_library(routeopt_lib INTERFACE)
target_include_directories(routeopt_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(routeopt src/main.cpp)
target_link_libraries(routeopt PRIVATE routeopt_lib)
if(WIN32)
    target_link_libraries(routeopt PRIVATE shell32)
endif()

enable_testing()

foreach(t graph tsp vrp)
    add_executable(test_${t} tests/test_${t}.cpp)
    target_link_libraries(test_${t} PRIVATE routeopt_lib)
    target_compile_definitions(test_${t} PRIVATE ROUTE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME ${t} COMMAND test_${t})
endforeach()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    foreach(t routeopt test_graph test_tsp test_vrp)
        target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic)
    endforeach()
endif()
