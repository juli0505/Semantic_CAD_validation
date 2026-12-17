add_executable(ParseUtilsTests
    ${CMAKE_CURRENT_LIST_DIR}/test_parse_utils.cpp
)
target_include_directories(ParseUtilsTests PRIVATE src/)
target_link_libraries(ParseUtilsTests PRIVATE BrepGeometry Qt5::Core Qt5::Test)
add_test(NAME ParseUtilsTests COMMAND ParseUtilsTests)

add_executable(QueryUiTests ${CMAKE_CURRENT_LIST_DIR}/test_query_ui.cpp src/ui/QueryCatalog.cpp src/ui/SparqlPanel.cpp src/backend/Rdf4jClient.cpp resources/tube_queries.qrc)
target_include_directories(QueryUiTests PRIVATE src/ ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(QueryUiTests PRIVATE BrepGeometry Qt5::Core Qt5::Widgets Qt5::Network Qt5::Test)
add_test(NAME QueryUiTests COMMAND QueryUiTests)

add_executable(GraphPanelTests ${CMAKE_CURRENT_LIST_DIR}/test_graph_panel.cpp src/ui/GraphPanel.cpp src/backend/Rdf4jClient.cpp)
target_include_directories(GraphPanelTests PRIVATE src/ ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(GraphPanelTests PRIVATE BrepGeometry Qt5::Core Qt5::Widgets Qt5::Network Qt5::Test)
add_test(NAME GraphPanelTests COMMAND GraphPanelTests)

add_executable(OccHighlightTests ${CMAKE_CURRENT_LIST_DIR}/test_occ_highlights.cpp src/ui/OccViewer.cpp src/occ/OcctQtWidget.cpp)
target_include_directories(OccHighlightTests PRIVATE src/ ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(OccHighlightTests PRIVATE BrepGeometry Qt5::Core Qt5::Gui Qt5::Widgets Qt5::OpenGL Qt5::Test TKV3d TKOpenGl TKService OpenGL::GL)
add_test(NAME OccHighlightTests COMMAND OccHighlightTests)
if(WIN32)
    foreach(target QueryUiTests GraphPanelTests OccHighlightTests)
        target_link_directories(${target} PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    endforeach()
endif()
