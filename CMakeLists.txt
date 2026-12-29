cmake_minimum_required(VERSION 3.16)
project(ImpulseEngine LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(BUILD_SANDBOX "Build the headless scenario runner" ON)

add_library(engine_core INTERFACE)
target_include_directories(engine_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(engine_core INTERFACE cxx_std_17)

# Strict warnings for this project's own code only, not for consumers or ImGui.
add_library(engine_warnings INTERFACE)
if(MSVC)
    target_compile_options(engine_warnings INTERFACE /W4)
else()
    target_compile_options(engine_warnings INTERFACE -Wall -Wextra)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(impulse_tests src/tests/unit_tests/utest_engine3d.cpp)
    target_link_libraries(impulse_tests PRIVATE engine_core engine_warnings)

    add_test(NAME unit_engine3d COMMAND impulse_tests)
    set_tests_properties(unit_engine3d PROPERTIES LABELS "unit")

    add_executable(impulse_scenario_tests src/tests/scenario_tests/stest_scenarios.cpp)
    target_link_libraries(impulse_scenario_tests PRIVATE engine_core engine_warnings)
    # One test per scenario so that ctest -j can spread them over the cores.
    foreach(index RANGE 15)
        add_test(NAME scenario_${index} COMMAND impulse_scenario_tests ${index})
        set_tests_properties(scenario_${index} PROPERTIES LABELS "scenario")
    endforeach()

    add_executable(impulse_stress_tests src/tests/scenario_tests/stest_stress.cpp)
    target_link_libraries(impulse_stress_tests PRIVATE engine_core engine_warnings)
    add_test(NAME stress_sphere_pit COMMAND impulse_stress_tests)
    set_tests_properties(stress_sphere_pit PROPERTIES LABELS "stress")
endif()

if(BUILD_SANDBOX)
    if(WIN32)
        add_library(imgui_runtime STATIC
            imgui/imgui.cpp
            imgui/imgui_draw.cpp
            imgui/imgui_tables.cpp
            imgui/imgui_widgets.cpp
            imgui/backends/imgui_impl_win32.cpp
            imgui/backends/imgui_impl_opengl2.cpp)
        target_include_directories(imgui_runtime SYSTEM PUBLIC imgui imgui/backends)
        if(MINGW)
            target_compile_definitions(imgui_runtime PRIVATE
                IMGUI_IMPL_WIN32_DISABLE_DWMAPI
                IMGUI_DISABLE_WIN32_FUNCTIONS
                IMGUI_IMPL_WIN32_DISABLE_GAMEPAD)
        endif()

        add_library(editor_ui STATIC src/editor/EditorUi.cpp src/render/SceneRenderer.cpp)
        target_link_libraries(editor_ui PRIVATE engine_warnings PUBLIC engine_core imgui_runtime opengl32)
        add_executable(ImpulseSandbox WIN32 src/render/Win32Sandbox.cpp)
        target_link_libraries(ImpulseSandbox PRIVATE editor_ui engine_warnings gdi32 user32)
        if(BUILD_TESTING)
            add_executable(impulse_ui_tests src/tests/ui_tests/utest_editor_ui.cpp)
            target_link_libraries(impulse_ui_tests PRIVATE editor_ui engine_warnings)
            add_test(NAME unit_editor_ui COMMAND impulse_ui_tests)
            set_tests_properties(unit_editor_ui PROPERTIES LABELS "unit")
        endif()
        add_executable(ImpulseSandboxCLI src/sandbox/main.cpp)
        target_link_libraries(ImpulseSandboxCLI PRIVATE engine_core engine_warnings)
    else()
        add_executable(ImpulseSandbox src/sandbox/main.cpp)
        target_link_libraries(ImpulseSandbox PRIVATE engine_core engine_warnings)
    endif()
endif()
