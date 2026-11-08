cmake_minimum_required(VERSION 3.20)
project(microlind-sim LANGUAGES CXX)

include(FetchContent)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
        Debug
        Release
        RelWithDebInfo
        MinSizeRel
    )
endif()

add_library(microlind-sim
    src/bus.cpp
    src/clock.cpp
    src/cpu.cpp
    src/cpu_micro_ops.cpp
    src/devices/compact_flash.cpp
    src/devices/interrupt_controller.cpp
    src/devices/parallel.cpp
    src/devices/privilege_gate.cpp
    src/devices/vdc.cpp
    src/simulator.cpp
    src/devices/memory.cpp
    src/devices/memory_mapper.cpp
    src/devices/serial.cpp
    src/logic.cpp
)

target_include_directories(microlind-sim PUBLIC include)

add_library(microlind-sim-app
    src/app/config_editor.cpp
    src/app/logic_validation.cpp
    src/app/session_file.cpp
    src/app/serial_pty.cpp
    src/app/sim_session.cpp
    src/app/vdc_render.cpp
    src/app/disassembler.cpp
    src/app/hardware_config.cpp
    src/app/image_loader.cpp
    src/app/sim_builder.cpp
    src/app/util.cpp
)
target_link_libraries(microlind-sim-app PUBLIC microlind-sim)

add_executable(microlind-sim-cli
    src/cli/main.cpp
)
target_link_libraries(microlind-sim-cli PRIVATE microlind-sim-app)

# Throughput benchmark; run manually from the repository root.
add_executable(microlind-sim-bench
    tests/bench_realtime.cpp
)
target_link_libraries(microlind-sim-bench PRIVATE microlind-sim-app)

include(CTest)
if(BUILD_TESTING)
    find_package(Threads REQUIRED)
    find_package(GTest CONFIG QUIET)
    if(NOT GTest_FOUND)
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
        set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
        FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG v1.15.2
            GIT_SHALLOW TRUE
            UPDATE_DISCONNECTED TRUE
        )
        FetchContent_MakeAvailable(googletest)
    endif()
    include(GoogleTest)

    add_executable(microlind-sim-tests
        tests/test_bus.cpp
        tests/test_privilege_gate.cpp
        tests/test_config_editor.cpp
        tests/test_cpu.cpp
        tests/test_cpu_timing.cpp
        tests/test_engine_parity.cpp
        tests/test_integration.cpp
        tests/test_logic.cpp
        tests/test_gui_runtime.cpp
        tests/test_microcycle.cpp
        tests/test_sim_session.cpp
        tests/test_serial_pty.cpp
        tests/test_vdc_render.cpp
        tests/test_vdc.cpp
        src/gui/gui_runtime.cpp
    )
    target_include_directories(microlind-sim-tests PRIVATE src/gui)
    target_link_libraries(microlind-sim-tests PRIVATE
        microlind-sim-app
        GTest::gmock
        GTest::gtest_main
        Threads::Threads
    )
    gtest_discover_tests(microlind-sim-tests
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )
endif()

option(MICROLIND_BUILD_GUI "Build the Dear ImGui desktop GUI" OFF)
set(MICROLIND_IMGUI_DIR "" CACHE PATH "Path to a Dear ImGui source checkout")
set(MICROLIND_IMGUI_GIT_TAG "docking" CACHE STRING "Dear ImGui git tag or branch to fetch when MICROLIND_IMGUI_DIR is empty")
set(MICROLIND_PFD_GIT_TAG "main" CACHE STRING "Portable File Dialogs git tag or branch to fetch")
set(MICROLIND_REPOSITORY_URL "https://github.com/MicroLind-Developers/microlind-sim" CACHE STRING "Project repository URL shown in the GUI About dialog")

if(MICROLIND_BUILD_GUI)
    find_package(SDL2 REQUIRED)
    find_package(PNG REQUIRED)
    find_package(Threads REQUIRED)

    if(NOT TARGET SDL2::SDL2)
        add_library(SDL2::SDL2 INTERFACE IMPORTED)
        set_target_properties(SDL2::SDL2 PROPERTIES
            INTERFACE_INCLUDE_DIRECTORIES "${SDL2_INCLUDE_DIRS}"
            INTERFACE_LINK_LIBRARIES "${SDL2_LIBRARIES}"
        )
    endif()

    if(MICROLIND_IMGUI_DIR)
        set(MICROLIND_RESOLVED_IMGUI_DIR "${MICROLIND_IMGUI_DIR}")
    else()
        FetchContent_Declare(
            imgui
            GIT_REPOSITORY https://github.com/ocornut/imgui.git
            GIT_TAG ${MICROLIND_IMGUI_GIT_TAG}
            GIT_SHALLOW TRUE
            UPDATE_DISCONNECTED TRUE
        )
        FetchContent_MakeAvailable(imgui)
        set(MICROLIND_RESOLVED_IMGUI_DIR "${imgui_SOURCE_DIR}")
    endif()
    if(NOT EXISTS "${MICROLIND_RESOLVED_IMGUI_DIR}/imgui.cpp")
        message(FATAL_ERROR "Dear ImGui source directory does not contain imgui.cpp")
    endif()

    add_library(microlind-imgui
        ${MICROLIND_RESOLVED_IMGUI_DIR}/imgui.cpp
        ${MICROLIND_RESOLVED_IMGUI_DIR}/imgui_draw.cpp
        ${MICROLIND_RESOLVED_IMGUI_DIR}/imgui_tables.cpp
        ${MICROLIND_RESOLVED_IMGUI_DIR}/imgui_widgets.cpp
        ${MICROLIND_RESOLVED_IMGUI_DIR}/backends/imgui_impl_sdl2.cpp
        ${MICROLIND_RESOLVED_IMGUI_DIR}/backends/imgui_impl_sdlrenderer2.cpp
    )
    target_include_directories(microlind-imgui PUBLIC
        ${MICROLIND_RESOLVED_IMGUI_DIR}
        ${MICROLIND_RESOLVED_IMGUI_DIR}/backends
    )
    target_link_libraries(microlind-imgui PUBLIC SDL2::SDL2)

    # Only the header is used. Its CMakeLists.txt is rejected by CMake 4, so
    # SOURCE_SUBDIR names a missing directory to keep it from being added.
    FetchContent_Declare(
        portable_file_dialogs
        GIT_REPOSITORY https://github.com/samhocevar/portable-file-dialogs.git
        GIT_TAG ${MICROLIND_PFD_GIT_TAG}
        GIT_SHALLOW TRUE
        UPDATE_DISCONNECTED TRUE
        # We only need the header; skip upstream's obsolete CMake 3.1 project.
        SOURCE_SUBDIR microlind-header-only
    )
    FetchContent_MakeAvailable(portable_file_dialogs)

    set(MICROLIND_GUI_HELP_SOURCE "${CMAKE_CURRENT_BINARY_DIR}/generated/gui_help_document.cpp")
    add_custom_command(
        OUTPUT "${MICROLIND_GUI_HELP_SOURCE}"
        COMMAND "${CMAKE_COMMAND}"
            "-DINPUT_FILE=${CMAKE_CURRENT_SOURCE_DIR}/FEATURE.md"
            "-DOUTPUT_FILE=${MICROLIND_GUI_HELP_SOURCE}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_text_file.cmake"
        DEPENDS
            "${CMAKE_CURRENT_SOURCE_DIR}/FEATURE.md"
            "${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_text_file.cmake"
        VERBATIM
    )

    add_executable(microlind-sim-gui
        "${MICROLIND_GUI_HELP_SOURCE}"
        src/gui/gui_debugger_panels.cpp
        src/gui/gui_config_editor.cpp
        src/gui/gui_file_panels.cpp
        src/gui/gui_logic_analyser.cpp
        src/gui/gui_memory_panels.cpp
        src/gui/gui_panels.cpp
        src/gui/gui_runtime.cpp
        src/gui/gui_speaker.cpp
        src/gui/gui_state.cpp
        src/gui/main.cpp
    )
    target_include_directories(microlind-sim-gui PRIVATE
        ${portable_file_dialogs_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/src/gui
    )
    target_compile_definitions(microlind-sim-gui PRIVATE
        MICROLIND_HAS_PORTABLE_FILE_DIALOGS=1
        MICROLIND_REPOSITORY_URL="${MICROLIND_REPOSITORY_URL}"
    )
    target_link_libraries(microlind-sim-gui PRIVATE microlind-sim-app microlind-imgui PNG::PNG Threads::Threads)
endif()

option(MICROLIND_WARNINGS "Enable extra warnings" ON)
if(MICROLIND_WARNINGS)
    target_compile_options(microlind-sim PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(microlind-sim-app PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(microlind-sim-cli PRIVATE -Wall -Wextra -Wpedantic)
    if(TARGET microlind-sim-tests)
        target_compile_options(microlind-sim-tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(TARGET microlind-sim-gui)
        target_compile_options(microlind-sim-gui PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(TARGET microlind-imgui)
        target_compile_options(microlind-imgui PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()
