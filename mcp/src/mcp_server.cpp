#include "mcp_server.hpp"

#include <algorithm>
#include <array>
#include <istream>
#include <ostream>
#include <utility>

namespace microlind::mcp {

namespace {

constexpr int kParseError = -32700;
constexpr int kInvalidRequest = -32600;
constexpr int kMethodNotFound = -32601;
constexpr int kInvalidParams = -32602;
constexpr int kInternalError = -32603;
constexpr int kUnsupportedProtocolVersion = -32022;

constexpr const char* kModernVersion = "2026-07-28";
constexpr const char* kVersionKey = "io.modelcontextprotocol/protocolVersion";
constexpr const char* kServerInfoKey = "io.modelcontextprotocol/serverInfo";
constexpr int kCacheTtlMs = 3600000;

// Revisions that start with an initialize handshake, newest first.
constexpr std::array<const char*, 4> kLegacyVersions = {
    "2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"};

struct RpcError {
    int code{};
    std::string message;
    Json data;
};

Json error_reply(const Json& id, const RpcError& error) {
    Json body{{"code", error.code}, {"message", error.message}};
    if (!error.data.is_null()) body["data"] = error.data;
    return Json{{"jsonrpc", "2.0"}, {"id", id}, {"error", std::move(body)}};
}

std::string base64(const std::vector<unsigned char>& bytes) {
    static constexpr char kAlphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve((bytes.size() + 2) / 3 * 4);
    for (std::size_t i = 0; i < bytes.size(); i += 3) {
        const std::size_t left = bytes.size() - i;
        const unsigned value = (static_cast<unsigned>(bytes[i]) << 16) |
            (left > 1 ? static_cast<unsigned>(bytes[i + 1]) << 8 : 0u) |
            (left > 2 ? static_cast<unsigned>(bytes[i + 2]) : 0u);
        out += kAlphabet[(value >> 18) & 0x3F];
        out += kAlphabet[(value >> 12) & 0x3F];
        out += left > 1 ? kAlphabet[(value >> 6) & 0x3F] : '=';
        out += left > 2 ? kAlphabet[value & 0x3F] : '=';
    }
    return out;
}

// Catches misspelled and missing arguments, which would otherwise be ignored.
void check_argument_names(const Tool& tool, const Json& arguments) {
    const Json& properties = tool.input_schema.at("properties");
    for (const auto& [key, value] : arguments.items()) {
        if (properties.contains(key)) continue;
        std::string known;
        for (const auto& [name, schema] : properties.items()) {
            known += (known.empty() ? "" : ", ") + name;
        }
        throw ToolError("Unknown argument '" + key + "'. " + tool.name + " takes: " +
                        (known.empty() ? "no arguments" : known) + ".");
    }
    if (const auto required = tool.input_schema.find("required"); required != tool.input_schema.end()) {
        for (const auto& name : *required) {
            if (!arguments.contains(name.get<std::string>())) {
                throw ToolError("Missing argument '" + name.get<std::string>() + "'.");
            }
        }
    }
}

} // namespace

ToolResult ToolResult::text(std::string text) {
    ToolResult result;
    result.content.push_back(Json{{"type", "text"}, {"text", std::move(text)}});
    return result;
}

ToolResult& ToolResult::add_png(const std::vector<unsigned char>& png) {
    content.push_back(Json{{"type", "image"}, {"data", base64(png)}, {"mimeType", "image/png"}});
    return *this;
}

McpServer::McpServer(std::string name, std::string version, std::string instructions)
    : name_(std::move(name)), version_(std::move(version)), instructions_(std::move(instructions)) {}

void McpServer::add_tool(Tool tool) {
    tools_.push_back(std::move(tool));
}

Json McpServer::list_tools() const {
    Json tools = Json::array();
    for (const auto& tool : tools_) {
        tools.push_back(Json{
            {"name", tool.name},
            {"description", tool.description},
            {"inputSchema", tool.input_schema},
            {"annotations", {{"readOnlyHint", tool.read_only}, {"openWorldHint", false}}},
        });
    }
    return Json{{"tools", std::move(tools)}};
}

Json McpServer::call_tool(const Json& params) const {
    const auto name = params.find("name");
    if (name == params.end() || !name->is_string()) {
        throw RpcError{kInvalidParams, "tools/call needs a tool name", {}};
    }
    const auto tool = std::find_if(tools_.begin(), tools_.end(), [&](const Tool& candidate) {
        return candidate.name == name->get<std::string>();
    });
    if (tool == tools_.end()) {
        throw RpcError{kInvalidParams, "Unknown tool: " + name->get<std::string>(), {}};
    }
    const Json arguments = params.contains("arguments") ? params.at("arguments") : Json::object();
    if (!arguments.is_object()) {
        throw RpcError{kInvalidParams, "Tool arguments must be an object", {}};
    }

    std::string failure;
    try {
        check_argument_names(*tool, arguments);
        return Json{{"content", tool->call(arguments).content}, {"isError", false}};
    } catch (const Json::exception& error) {
        failure = std::string("Bad argument: ") + error.what();
    } catch (const std::exception& error) {
        failure = error.what();
    }
    return Json{{"content", ToolResult::text(failure).content}, {"isError", true}};
}

Json McpServer::dispatch(const std::string& method, const Json& params, bool modern) {
    const Json capabilities{{"tools", Json::object()}};
    const Json server_info{{"name", name_}, {"version", version_}};

    if (method == "tools/list") {
        Json result = list_tools();
        if (modern) {
            result["ttlMs"] = kCacheTtlMs;
            result["cacheScope"] = "public";
        }
        return result;
    }
    if (method == "tools/call") return call_tool(params);

    if (modern) {
        if (method == "server/discover") {
            return Json{
                {"supportedVersions", {kModernVersion}},
                {"capabilities", capabilities},
                {"instructions", instructions_},
                {"ttlMs", kCacheTtlMs},
                {"cacheScope", "public"},
            };
        }
    } else {
        if (method == "initialize") {
            const auto requested = params.find("protocolVersion");
            std::string version = kLegacyVersions.front();
            if (requested != params.end() && requested->is_string() &&
                std::find(kLegacyVersions.begin(), kLegacyVersions.end(), requested->get<std::string>()) !=
                    kLegacyVersions.end()) {
                version = requested->get<std::string>();
            }
            return Json{
                {"protocolVersion", version},
                {"capabilities", capabilities},
                {"serverInfo", server_info},
                {"instructions", instructions_},
            };
        }
        if (method == "ping") return Json::object();
    }
    throw RpcError{kMethodNotFound, "Method not found: " + method, {}};
}

std::optional<Json> McpServer::handle(const Json& message) {
    if (!message.is_object() || !message.contains("method") || !message.at("method").is_string()) {
        return error_reply(nullptr, {kInvalidRequest, "Invalid request", {}});
    }
    if (!message.contains("id")) return std::nullopt;

    const Json& id = message.at("id");
    const Json params = message.contains("params") ? message.at("params") : Json::object();
    try {
        if (!params.is_object()) throw RpcError{kInvalidParams, "params must be an object", {}};

        // A protocol version in _meta marks a request from the stateless protocol.
        std::optional<Json> requested;
        if (const auto meta = params.find("_meta"); meta != params.end() && meta->is_object()) {
            if (const auto version = meta->find(kVersionKey); version != meta->end()) requested = *version;
        }
        if (requested && *requested != kModernVersion) {
            throw RpcError{
                kUnsupportedProtocolVersion,
                "Unsupported protocol version",
                Json{{"supported", {kModernVersion}}, {"requested", *requested}}};
        }

        Json result = dispatch(message.at("method").get<std::string>(), params, requested.has_value());
        if (requested) {
            result["resultType"] = "complete";
            result["_meta"] = Json{{kServerInfoKey, {{"name", name_}, {"version", version_}}}};
        }
        return Json{{"jsonrpc", "2.0"}, {"id", id}, {"result", std::move(result)}};
    } catch (const RpcError& error) {
        return error_reply(id, error);
    } catch (const std::exception& error) {
        return error_reply(id, {kInternalError, error.what(), {}});
    }
}

std::optional<Json> McpServer::handle_line(const std::string& line) {
    const Json message = Json::parse(line, nullptr, false);
    if (message.is_discarded()) {
        return error_reply(nullptr, {kParseError, "Parse error", {}});
    }
    return handle(message);
}

void McpServer::serve(std::istream& input, std::ostream& output) {
    std::string line;
    while (std::getline(input, line)) {
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        if (const auto reply = handle_line(line)) {
            // Replace rather than throw on invalid UTF-8, for example in a file name.
            output << reply->dump(-1, ' ', false, Json::error_handler_t::replace) << '\n' << std::flush;
        }
    }
}

} // namespace microlind::mcp
