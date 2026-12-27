#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mcp_server.hpp"

#include "microlind/app/image_loader.hpp"
#include "microlind/app/sim_session.hpp"

namespace microlind::mcp {

// One simulated machine and the tools that act on it. The machine keeps its
// state between tool calls.
class SimTools {
public:
    explicit SimTools(std::optional<std::filesystem::path> default_config = std::nullopt);
    ~SimTools();

    SimTools(const SimTools&) = delete;
    SimTools& operator=(const SimTools&) = delete;

    void register_with(McpServer& server);
    [[nodiscard]] static std::string instructions();

private:
    struct ImageSpec {
        std::filesystem::path path;
        cli::RomFormat format{cli::RomFormat::Ihex};
        uint16_t base{0x8000};
    };

    // Everything the load tool was told, kept so that a bare load repeats it.
    struct LoadSpec {
        std::optional<std::filesystem::path> config;
        std::vector<ImageSpec> images;
        std::optional<std::filesystem::path> cf_image;
        bool cf_write_through{};
        CpuMode cpu{CpuMode::HD6309};
        BusDecodeMode bus_mode{BusDecodeMode::RangeMap};
    };

    ToolResult load(const Json& args);
    ToolResult reset(const Json& args);
    ToolResult run(const Json& args);
    ToolResult step(const Json& args);
    ToolResult registers(const Json& args);
    ToolResult memory_read(const Json& args);
    ToolResult memory_write(const Json& args);
    ToolResult disassemble(const Json& args);
    ToolResult breakpoints(const Json& args);
    ToolResult watchpoints(const Json& args);
    ToolResult trace(const Json& args);
    ToolResult serial(const Json& args);
    ToolResult screen(const Json& args);
    ToolResult devices(const Json& args);

    app::SimSession& session();
    app::RunResult step_one();
    void collect_serial();
    void send_serial(const std::string& text);
    [[nodiscard]] std::string state_summary();

    LoadSpec spec_;
    std::unique_ptr<app::SimSession> session_;
    std::filesystem::path cf_scratch_;
    std::string serial_log_;
};

} // namespace microlind::mcp
