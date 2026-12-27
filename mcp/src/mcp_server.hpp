#pragma once

#include <functional>
#include <iosfwd>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace microlind::mcp {

using Json = nlohmann::ordered_json;

// Thrown by a tool when it cannot do what was asked. The message goes back to
// the model as a failed tool result, so it should say what to do instead.
class ToolError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct ToolResult {
    Json content = Json::array();

    static ToolResult text(std::string text);
    ToolResult& add_png(const std::vector<unsigned char>& png);
};

struct Tool {
    std::string name;
    std::string description;
    Json input_schema;
    bool read_only{};
    std::function<ToolResult(const Json& arguments)> call;
};

// Speaks MCP over newline-delimited JSON-RPC. Supports the stateless protocol
// (2026-07-28) and the older revisions that open with an initialize handshake.
class McpServer {
public:
    McpServer(std::string name, std::string version, std::string instructions);

    void add_tool(Tool tool);

    // Handles one message. Notifications have no reply.
    std::optional<Json> handle(const Json& message);
    std::optional<Json> handle_line(const std::string& line);

    // Serves until the input stream ends.
    void serve(std::istream& input, std::ostream& output);

private:
    Json dispatch(const std::string& method, const Json& params, bool modern);
    Json list_tools() const;
    Json call_tool(const Json& params) const;

    std::string name_;
    std::string version_;
    std::string instructions_;
    std::vector<Tool> tools_;
};

} // namespace microlind::mcp
