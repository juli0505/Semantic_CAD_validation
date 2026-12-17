cmake_minimum_required(VERSION 3.20)
project(Examples LANGUAGES CXX)
find_package(OpenCASCADE 7.9.3 EXACT CONFIG REQUIRED)
add_executable(examples examples.cpp)
target_compile_features(examples PRIVATE cxx_std_17)
target_include_directories(examples PRIVATE ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(examples PRIVATE TKDESTEP TKXSBase TKernel TKMath TKG3d TKGeomBase
    TKBRep TKTopAlgo TKBO TKPrim)
