cmake_minimum_required(VERSION 3.20)
project(CadValidator CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Qt MOC runs automatically
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

# Qt5
include(CTest)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets OpenGL Network)

# OpenCASCADE
find_package(OpenCASCADE REQUIRED)
add_subdirectory("../BrepSPARQL/kernel" geometry-kernel)
message(STATUS "OpenCASCADE include: ${OpenCASCADE_INCLUDE_DIR}")
message(STATUS "OpenCASCADE libs:    ${OpenCASCADE_LIBRARY_DIR}")

# OpenGL
find_package(OpenGL REQUIRED)

# Viewer sources
set(SOURCES
    src/main.cpp
    src/occ/OcctQtWidget.cpp
    src/ui/MainWindow.cpp
    src/ui/ModelPanel.cpp
    src/ui/OccViewer.cpp
    src/ui/SparqlPanel.cpp
    src/ui/QueryCatalog.cpp
    resources/tube_queries.qrc
    src/ui/PmiPanel.cpp
    src/ui/GraphPanel.cpp
    src/backend/Rdf4jClient.cpp
    src/backend/PmiLoader.cpp
)

# Fix Qt 5.15 / MSVC 14.50+ incompatibility (stdext::make_checked_array_iterator removed)
if(MSVC)
    add_compile_definitions(_SILENCE_STDEXT_ARR_ITERS_DEPRECATION_WARNING)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /FI${CMAKE_CURRENT_SOURCE_DIR}/src/msvc_compat.h")
endif()

add_executable(CadValidator ${SOURCES})

target_include_directories(CadValidator PRIVATE
    src/
    ${OpenCASCADE_INCLUDE_DIR}
)

# On Windows with conda, OCC libraries live in the Library subtree.
# OpenCASCADE_LIBRARY_DIR is set by OpenCASCADEConfig.cmake.
if(WIN32)
    target_link_directories(CadValidator PRIVATE ${OpenCASCADE_LIBRARY_DIR})
endif()

target_link_libraries(CadValidator PRIVATE BrepGeometry
    # Qt
    Qt5::Core
    Qt5::Gui
    Qt5::Widgets
    Qt5::OpenGL
    Qt5::Network
    # OCCT rendering
    TKernel
    TKMath
    TKG3d
    TKGeomBase
    TKGeomAlgo
    TKBRep
    TKTopAlgo
    TKShHealing
    TKG2d
    TKMesh
    TKV3d
    TKOpenGl
    TKService
    # System OpenGL
    OpenGL::GL
)

if(BUILD_TESTING)
    find_package(Qt5 REQUIRED COMPONENTS Test)
    include("${CMAKE_CURRENT_SOURCE_DIR}/tests/targets.cmake")
endif()

# Copy OCCT and Qt DLLs beside Windows executables
if(WIN32)
    # windeployqt copies Qt DLLs
    find_program(WINDEPLOYQT windeployqt HINTS "${Qt5_DIR}/../../bin")
    get_filename_component(QT_BIN_DIR "${Qt5_DIR}/../../bin" ABSOLUTE)
    get_filename_component(CONDA_ENV_DIR "${QT_BIN_DIR}/../.." ABSOLUTE)
    if(WINDEPLOYQT)
        add_custom_command(TARGET CadValidator POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E chdir "${CMAKE_CURRENT_SOURCE_DIR}"
                ${CMAKE_COMMAND} -E env
                    "CONDA_PREFIX=${CONDA_ENV_DIR}"
                    "PATH=${QT_BIN_DIR};$ENV{PATH}"
                    "QT_PLUGIN_PATH=${CONDA_ENV_DIR}/Library/plugins"
                    ${WINDEPLOYQT}
                --no-translations --no-system-d3d-compiler
                $<TARGET_FILE:CadValidator>
            COMMENT "Running windeployqt..."
        )
    endif()
    # Copy OCC DLLs
    add_custom_command(TARGET CadValidator POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${OpenCASCADE_BINARY_DIR}"
            $<TARGET_FILE_DIR:CadValidator>
        COMMENT "Copying OCC DLLs..."
    )
endif()
