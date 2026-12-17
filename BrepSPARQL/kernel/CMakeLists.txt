cmake_minimum_required(VERSION 3.20)
find_package(Qt5 REQUIRED COMPONENTS Core)
find_package(OpenCASCADE REQUIRED)
add_library(BrepGeometry STATIC
    backend/BrepLoader.cpp
    backend/ParseUtils.cpp
    backend/ShapeVerifier.cpp
    backend/SourceCoverage.cpp
    backend/EdgeCarrier.cpp
    backend/GeometryHierarchy.cpp
    backend/MaterialModel.cpp
    backend/BrepOperations.cpp
    backend/ShapeMeasures.cpp
    backend/ParallelRelation.cpp
    backend/SplineOffsetCertificate.cpp
    backend/ToleranceGeometry.cpp)
set_target_properties(BrepGeometry PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(BrepGeometry PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(BrepGeometry PUBLIC Qt5::Core TKernel TKMath TKG3d TKGeomBase TKGeomAlgo TKBRep TKTopAlgo TKShHealing TKG2d TKBO TKPrim)
if(BUILD_TESTING)
    include("${CMAKE_CURRENT_SOURCE_DIR}/tests/targets.cmake")
endif()
