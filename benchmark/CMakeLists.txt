# Built by run.sh against the prefix of third_party/refbuild.
cmake_minimum_required(VERSION 3.20)
project(worldforge_benchmark CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(RTABMap REQUIRED COMPONENTS core)
add_executable(icl_to_db icl_to_db.cpp)
target_link_libraries(icl_to_db rtabmap::core)
# RTAB-Map's own mesh export, unchanged.
add_executable(rtabmap-export ${RTABMAP_SOURCE}/tools/Export/main.cpp)
target_link_libraries(rtabmap-export rtabmap::core)
