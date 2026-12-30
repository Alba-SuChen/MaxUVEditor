add_library(muv_ui STATIC
    src/UVViewport.cpp
    src/UVViewport.h
    src/CheckerTexture.cpp
    src/CheckerTexture.h
    src/EdgeAlignDialog.cpp
    src/EdgeAlignDialog.h
    src/HotboxCustomConfig.cpp
    src/HotboxCustomConfig.h
    src/HotboxCustomizeDialog.cpp
    src/HotboxCustomizeDialog.h
    src/UiIcons.cpp
    src/UiIcons.h
    src/UiPrefs.cpp
    src/UiPrefs.h
    src/UVEditorPanel.cpp
    src/UVEditorPanel.h
    src/UVToolkit.cpp
    src/UVToolkit.h
    src/UvSnapshot.cpp
    src/UvSnapshot.h
    src/ViewCamera2D.cpp
    src/ViewCamera2D.h
    src/ViewportDragPolicy.h
)

target_include_directories(muv_ui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(muv_ui PUBLIC uvcore Qt5::Core Qt5::Gui Qt5::Widgets Qt5::Concurrent)

if(MSVC)
    target_compile_options(muv_ui PRIVATE /W4 /permissive-)
endif()
