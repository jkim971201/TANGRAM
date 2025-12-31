cmake_minimum_required(VERSION 3.5)

project(BusRouter LANGUAGES CXX)

set(CMAKE_C_COMPILER "g++")
set(CMAKE_CXX_STANDARD 20)

# multi-thread
find_package(OpenMP REQUIRED)
set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set (CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")

#list(APPEND CMAKE_PREFIX_PATH "/home/tools/ortools")
#list(APPEND CMAKE_PREFIX_PATH "/home/jkim/tools/ortools/install/lib64/cmake")
list(APPEND CMAKE_PREFIX_PATH
  "/opt/or-tools/lib64/cmake"
  "/opt/or-tools/lib/cmake"
)

find_package(ortools REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)

# Source Code
set(PROJECT_SRC 
  src/objects/Bus.cpp
  src/objects/Pin.cpp
  src/objects/MultiPin.cpp
  src/objects/Obstacle.cpp
  src/objects/TrackSegment.cpp

	src/main.cpp
  src/Ilp.cpp
	src/Router.cpp
  src/RTree.cpp
	src/MultiBend.cpp
  src/Compression.cpp
	src/Geometry.cpp
  src/DataIO.cpp
  src/Util.cpp
)

add_executable(${PROJECT_NAME} ${PROJECT_SRC})

target_include_directories(${PROJECT_NAME}
  PRIVATE
  src
  ${Boost_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  PRIVATE
  ${BOOST_LIBRARIES}
  ortools::ortools
)
