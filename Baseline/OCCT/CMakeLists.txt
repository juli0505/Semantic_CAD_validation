cmake_minimum_required(VERSION 3.20)
project(DirectStep LANGUAGES CXX)
find_package(OpenCASCADE 7.9.3 EXACT CONFIG REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core)
add_executable(operator_direct operator_direct.cpp
    backend/BrepOperations.cpp backend/ShapeMeasures.cpp
    backend/ParallelRelation.cpp backend/SplineOffsetCertificate.cpp)
target_compile_features(operator_direct PRIVATE cxx_std_17)
target_include_directories(operator_direct PRIVATE . ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(operator_direct PRIVATE Qt5::Core TKDESTEP TKXSBase TKernel TKMath
    TKG3d TKGeomBase TKGeomAlgo TKBRep TKTopAlgo TKShHealing TKG2d TKBO TKPrim)
enable_testing()
add_test(NAME ReferenceControls COMMAND operator_direct --self-test)
