#include <sstream>
#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "mcp_server.hpp"

namespace {

using microlind::mcp::Json;
using microlind::mcp::McpServer;
using microlind::mcp::Tool;
using microlind::mcp::ToolError;
using microlind::mcp::ToolResult;
using ::testing::HasSubstr;

McpServer make_server() {
    McpServer server("test", "1.0", "How to use it.");
    const Json schema = Json::parse(
        R"({"type":"object","properties":{"text":{"type":"string"}},"required":["text"]})");
    server.add_tool(Tool{"echo", "Echo.", schema, true, [](const Json& args) {
        const auto text = args.at("text").get<std::string>();
        if (text == "fail") throw ToolError("It failed.");
        return ToolResult::text(text);
    }});
    return server;
}

Json reply_to(McpServer& server, const std::string& message) {
    const auto reply = server.handle_line(message);
    EXPECT_TRUE(reply.has_value());
    return reply.value_or(Json{});
}

TEST(McpServerTest, AnswersInitializeWithTheRequestedRevision) {
    auto server = make_server();
    const auto reply = reply_to(
        server, R"({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18"}})");
    EXPECT_EQ(reply["id"], 1);
    EXPECT_EQ(reply["result"]["protocolVersion"], "2025-06-18");
    EXPECT_EQ(reply["result"]["serverInfo"]["name"], "test");
    EXPECT_TRUE(reply["result"]["capabilities"]["tools"].is_object());
}

TEST(McpServerTest, OffersItsNewestHandshakeRevisionWhenTheRequestedOneIsUnknown) {
    auto server = make_server();
    const auto reply = reply_to(
        server, R"({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"1999-01-01"}})");
    EXPECT_EQ(reply["result"]["protocolVersion"], "2025-11-25");
}

TEST(McpServerTest, AnswersStatelessDiscovery) {
    auto server = make_server();
    const auto reply = reply_to(server, R"({"jsonrpc":"2.0","id":"d","method":"server/discover",
        "params":{"_meta":{"io.modelcontextprotocol/protocolVersion":"2026-07-28"}}})");
    const auto& result = reply["result"];
    EXPECT_EQ(result["supportedVersions"], Json::parse(R"(["2026-07-28"])"));
    EXPECT_EQ(result["resultType"], "complete");
    EXPECT_EQ(result["_meta"]["io.modelcontextprotocol/serverInfo"]["name"], "test");
}

TEST(McpServerTest, RejectsUnsupportedStatelessRevision) {
    auto server = make_server();
    const auto reply = reply_to(server, R"({"jsonrpc":"2.0","id":2,"method":"tools/list",
        "params":{"_meta":{"io.modelcontextprotocol/protocolVersion":"1900-01-01"}}})");
    EXPECT_EQ(reply["error"]["code"], -32022);
    EXPECT_EQ(reply["error"]["data"]["supported"], Json::parse(R"(["2026-07-28"])"));
    EXPECT_EQ(reply["error"]["data"]["requested"], "1900-01-01");
}

TEST(McpServerTest, ListsAndCallsTools) {
    auto server = make_server();
    const auto list = reply_to(server, R"({"jsonrpc":"2.0","id":3,"method":"tools/list"})");
    ASSERT_EQ(list["result"]["tools"].size(), 1u);
    EXPECT_EQ(list["result"]["tools"][0]["name"], "echo");
    EXPECT_FALSE(list["result"].contains("resultType"));

    const auto call = reply_to(server, R"({"jsonrpc":"2.0","id":4,"method":"tools/call",
        "params":{"name":"echo","arguments":{"text":"hi"}}})");
    EXPECT_EQ(call["result"]["content"][0]["text"], "hi");
    EXPECT_EQ(call["result"]["isError"], false);
}

TEST(McpServerTest, ReportsToolFailuresAsToolResults) {
    auto server = make_server();
    const auto call = [&](const std::string& arguments) {
        return reply_to(server, R"({"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"echo","arguments":)" +
                                    arguments + "}}")["result"];
    };
    EXPECT_EQ(call(R"({"text":"fail"})")["content"][0]["text"], "It failed.");
    EXPECT_EQ(call(R"({"text":"fail"})")["isError"], true);
    EXPECT_THAT(call(R"({"text":"a","txet":"b"})")["content"][0]["text"].get<std::string>(), HasSubstr("'txet'"));
    EXPECT_THAT(call("{}")["content"][0]["text"].get<std::string>(), HasSubstr("Missing argument 'text'"));
    EXPECT_EQ(call(R"({"text":7})")["isError"], true);
}

TEST(McpServerTest, ReportsProtocolErrors) {
    auto server = make_server();
    EXPECT_EQ(reply_to(server, "{nonsense")["error"]["code"], -32700);
    EXPECT_EQ(reply_to(server, "[]")["error"]["code"], -32600);
    EXPECT_EQ(reply_to(server, R"({"jsonrpc":"2.0","id":6,"method":"nope"})")["error"]["code"], -32601);
    EXPECT_EQ(reply_to(server, R"({"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"nope"}})")
                  ["error"]["code"], -32602);
}

TEST(McpServerTest, ServesOneReplyPerLineAndIgnoresNotifications) {
    auto server = make_server();
    std::istringstream input(
        "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n"
        "\n"
        "{\"jsonrpc\":\"2.0\",\"id\":8,\"method\":\"tools/call\",\"params\":{\"name\":\"echo\","
        "\"arguments\":{\"text\":\"two\\nlines\"}}}\n"
        "{\"jsonrpc\":\"2.0\",\"id\":9,\"method\":\"ping\"}\n");
    std::ostringstream output;
    server.serve(input, output);

    std::istringstream lines(output.str());
    std::string line;
    ASSERT_TRUE(std::getline(lines, line));
    EXPECT_EQ(Json::parse(line)["result"]["content"][0]["text"], "two\nlines");
    ASSERT_TRUE(std::getline(lines, line));
    EXPECT_EQ(Json::parse(line)["id"], 9);
    EXPECT_FALSE(std::getline(lines, line));
}

TEST(McpServerTest, EncodesImagesAsBase64) {
    ToolResult result;
    result.add_png({'M', 'a', 'n', 'M', 'a'});
    EXPECT_EQ(result.content[0]["data"], "TWFuTWE=");
    EXPECT_EQ(result.content[0]["mimeType"], "image/png");
}

} // namespace
