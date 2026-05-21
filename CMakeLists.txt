cmake_minimum_required(VERSION 3.10)
project(nordif_dfu LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -DNDEBUG")

include_directories(${CMAKE_SOURCE_DIR}/include)

set(SOURCES
    src/main.cpp
    src/dfu.cpp
    src/serialPort.cpp
    src/ByteBuffer.cpp
)

add_executable(nordif_dfu ${SOURCES})

target_link_libraries(nordif_dfu pthread)
