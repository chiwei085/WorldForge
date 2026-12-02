cmake_minimum_required(VERSION 3.20)
project(wf_refbuild_smoke CXX)
find_package(RTABMap REQUIRED COMPONENTS core)
add_executable(smoke main.cpp)
target_compile_features(smoke PRIVATE cxx_std_23)  # rtabmap/PCL/OpenCV headers consumed from C++23
target_link_libraries(smoke PRIVATE rtabmap::core)
# Which archive members (esp. PCL) the DB-reading path really pulls in.
target_link_options(smoke PRIVATE "-Wl,--why-extract=${CMAKE_BINARY_DIR}/why-extract.tsv")
