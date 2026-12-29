cmake_minimum_required(VERSION 3.10)
project(micro_graph_optimizer)

# 优化级别交给 CMAKE_BUILD_TYPE 决定（默认 Release），这里只放通用编译选项。
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -fPIC")

IF(NOT CMAKE_BUILD_TYPE)
  SET(CMAKE_BUILD_TYPE Release)
ENDIF()

option(ENABLE_LOGGING "Enable logging." ON )
if(ENABLE_LOGGING)
add_definitions(-DGRAPH_ENABLE_LOG)
endif()

option(ENABLE_ASSERTIONS "Enable assertions." ON )
if(ENABLE_ASSERTIONS)
add_definitions(-DGRAPH_ENABLE_ASSERT)
endif()

find_package(Eigen3)

include_directories( 
    ${EIGEN3_INCLUDE_DIR}
    ${CMAKE_SOURCE_DIR}
    )

# 添加.h文件
include_directories(src
                    src/test
                    src/core
                    src/slam
                    src/types)

# 添加.cpp文件
aux_source_directory(src  SRC)
aux_source_directory(src/test  TEST)
aux_source_directory(src/slam  SLAM)
aux_source_directory(src/types  TYPES)

# core 分层目录，递归收集
file(GLOB_RECURSE CORE_SRC
     ${CMAKE_SOURCE_DIR}/src/core/*.cc
     ${CMAKE_SOURCE_DIR}/src/core/*.cpp)

add_executable(g2o_slam2d ${SRC} ${TEST} ${CORE_SRC} ${SLAM} ${TYPES})