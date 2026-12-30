add_executable(muv_tests
    test_uvcore.cpp
    test_camera.cpp
    test_selection.cpp
    test_subobjectmap.cpp
    test_overlay3d.cpp
    test_phase5.cpp
    test_robustness.cpp
    test_multimesh.cpp
    test_uvtools.cpp
    test_edgealign.cpp
    test_optimize.cpp
    test_actions.cpp
    ${CMAKE_SOURCE_DIR}/src/uvui/src/ViewCamera2D.cpp
    ${CMAKE_SOURCE_DIR}/src/maxplugin/src/EditorActionCatalog.cpp
)
target_include_directories(muv_tests PRIVATE
    ${CMAKE_SOURCE_DIR}/src/uvui/src
    ${CMAKE_SOURCE_DIR}/src/maxplugin/src
)
target_link_libraries(muv_tests PRIVATE uvcore)

if(TARGET Qt5::Core)
    target_sources(muv_tests PRIVATE
        ${CMAKE_SOURCE_DIR}/src/uvui/src/UiPrefs.cpp
        ${CMAKE_SOURCE_DIR}/src/uvui/src/HotboxCustomConfig.cpp
    )
    target_link_libraries(muv_tests PRIVATE Qt5::Core)
    target_compile_definitions(muv_tests PRIVATE MUV_HAS_UIPREFS=1)
endif()

if(MSVC)
    target_compile_options(muv_tests PRIVATE /W4 /permissive-)
endif()

add_test(NAME muv_tests COMMAND muv_tests)
