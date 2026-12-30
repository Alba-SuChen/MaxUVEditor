add_executable(MaxUVDockViewer src/main.cpp)
target_link_libraries(MaxUVDockViewer PRIVATE muv_ui)

if(MSVC)
    target_compile_options(MaxUVDockViewer PRIVATE /W4 /permissive-)
endif()
