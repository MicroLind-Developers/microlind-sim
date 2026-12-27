# MCP server that lets Claude (or any MCP client) drive the simulator.
# See README.md in this folder.

find_package(PNG REQUIRED)
find_package(nlohmann_json 3.11 CONFIG QUIET)
if(NOT nlohmann_json_FOUND)
    set(JSON_BuildTests OFF CACHE INTERNAL "")
    FetchContent_Declare(
        nlohmann_json
        GIT_REPOSITORY https://github.com/nlohmann/json.git
        GIT_TAG v3.12.0
        GIT_SHALLOW TRUE
        UPDATE_DISCONNECTED TRUE
    )
    FetchContent_MakeAvailable(nlohmann_json)
endif()

add_library(microlind-sim-mcp-core
    src/mcp_server.cpp
    src/sim_tools.cpp
)
target_include_directories(microlind-sim-mcp-core PUBLIC src)
target_link_libraries(microlind-sim-mcp-core
    PUBLIC microlind-sim-app nlohmann_json::nlohmann_json
    PRIVATE PNG::PNG
)

add_executable(microlind-sim-mcp src/main.cpp)
target_link_libraries(microlind-sim-mcp PRIVATE microlind-sim-mcp-core)

if(BUILD_TESTING)
    add_executable(microlind-sim-mcp-tests
        tests/test_mcp_server.cpp
        tests/test_sim_tools.cpp
    )
    target_link_libraries(microlind-sim-mcp-tests PRIVATE
        microlind-sim-mcp-core
        GTest::gmock
        GTest::gtest_main
    )
    gtest_discover_tests(microlind-sim-mcp-tests
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )
endif()

if(MICROLIND_WARNINGS)
    target_compile_options(microlind-sim-mcp-core PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(microlind-sim-mcp PRIVATE -Wall -Wextra -Wpedantic)
    if(TARGET microlind-sim-mcp-tests)
        target_compile_options(microlind-sim-mcp-tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()
