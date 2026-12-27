#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <system_error>

#include "mcp_server.hpp"
#include "sim_tools.hpp"

namespace {

constexpr const char* kUsage =
    "Usage: microlind-sim-mcp [--root <dir>] [--config <hw.cfg>]\n"
    "\n"
    "MCP server for the microLind simulator. Speaks MCP on stdin/stdout, so it is\n"
    "normally started by an MCP client such as Claude.\n"
    "\n"
    "  --root <dir>       directory that relative paths are resolved from\n"
    "  --config <hw.cfg>  hardware config used when the load tool is given none\n";

} // namespace

int main(int argc, char** argv) {
    std::optional<std::filesystem::path> config;

    for (int i = 1; i < argc; ++i) {
        const std::string arg{argv[i]};
        if (arg == "--help" || arg == "-h") {
            std::cout << kUsage;
            return 0;
        }
        if (arg == "--root" && i + 1 < argc) {
            std::error_code error;
            std::filesystem::current_path(argv[++i], error);
            if (error) {
                std::cerr << "Cannot use --root " << argv[i] << ": " << error.message() << "\n";
                return 1;
            }
        } else if (arg == "--config" && i + 1 < argc) {
            config = argv[++i];
        } else {
            std::cerr << "Unknown or incomplete option: " << arg << "\n\n" << kUsage;
            return 1;
        }
    }

    // stdout carries protocol messages only, so send any stray output to stderr.
    std::ostream protocol(std::cout.rdbuf());
    std::cout.rdbuf(std::cerr.rdbuf());

    {
        microlind::mcp::SimTools tools(config);
        microlind::mcp::McpServer server("microlind-sim", "0.1.0", microlind::mcp::SimTools::instructions());
        tools.register_with(server);
        server.serve(std::cin, protocol);
    }

    std::cout.rdbuf(protocol.rdbuf());
    return 0;
}
