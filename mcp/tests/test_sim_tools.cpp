#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "mcp_server.hpp"
#include "sim_tools.hpp"

namespace {

using microlind::mcp::Json;
using microlind::mcp::McpServer;
using microlind::mcp::SimTools;
using ::testing::HasSubstr;
using ::testing::Not;
using ::testing::StartsWith;

constexpr const char* kConfig = "tests/data/hw_test.cfg";
constexpr const char* kBios = "examples/bios.ihex";

// A stand-in for MLOS at $8000: masks interrupts, prints "HI" and halts.
//   8000 ORCC #$50 / LDS #$C000 / LDX #$8011
//   8009 LDA ,X+ / BEQ $8012 / STA $F433 / BRA $8009
//   8012 BRA $8012 / FCC "HI",13,10,0
constexpr const char* kKernelBytes = "1A5010CEC0008E8014A6802705B7F43320F720FE48490D0A00";

struct Reply {
    std::string text;
    bool failed{};
    Json content;
};

class SimToolsTest : public ::testing::Test {
protected:
    void SetUp() override {
        const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
        directory_ = std::filesystem::temp_directory_path() / "microlind-sim-mcp-tests" / info->name();
        std::filesystem::remove_all(directory_);
        std::filesystem::create_directories(directory_);
        tools_.register_with(server_);
    }

    void TearDown() override { std::filesystem::remove_all(directory_); }

    Reply call(const std::string& tool, const Json& arguments = Json::object()) {
        const auto reply = server_.handle(Json{
            {"jsonrpc", "2.0"},
            {"id", 1},
            {"method", "tools/call"},
            {"params", {{"name", tool}, {"arguments", arguments}}},
        });
        const Json& result = reply->at("result");
        const Json& first = result["content"][0];
        return Reply{first.value("text", std::string{}), result["isError"].get<bool>(), result["content"]};
    }

    std::string ok(const std::string& tool, const Json& arguments = Json::object()) {
        const auto reply = call(tool, arguments);
        EXPECT_FALSE(reply.failed) << tool << ": " << reply.text;
        return reply.text;
    }

    std::string failure(const std::string& tool, const Json& arguments = Json::object()) {
        const auto reply = call(tool, arguments);
        EXPECT_TRUE(reply.failed) << tool << ": " << reply.text;
        return reply.text;
    }

    std::filesystem::path write_file(const std::string& name, const std::string& bytes) {
        const auto path = directory_ / name;
        std::ofstream(path, std::ios::binary) << bytes;
        return path;
    }

    static std::string read_file(const std::filesystem::path& path) {
        std::ifstream file(path, std::ios::binary);
        return {std::istreambuf_iterator<char>(file), {}};
    }

    std::filesystem::path write_kernel(const std::string& hex = kKernelBytes) {
        std::string bytes;
        for (std::size_t i = 0; i < hex.size(); i += 2) {
            bytes += static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16));
        }
        return write_file("mlos.bin", bytes);
    }

    void load_bios_and_kernel() {
        ok("load", {{"config", kConfig},
                    {"images", {{{"path", kBios}}, {{"path", write_kernel().string()}, {"base", "$8000"}}}}});
    }

    // The BIOS maps the RAM banks, so $8000 only shows the kernel once it has started.
    void start_bios() {
        EXPECT_THAT(ok("run", {{"until_serial", ">"}, {"max_instructions", 200000}}), HasSubstr("matched"));
    }

    void load_and_start_bios() {
        load_bios_and_kernel();
        start_bios();
    }

    SimTools tools_;
    McpServer server_{"test", "1.0", ""};
    std::filesystem::path directory_;
};

TEST_F(SimToolsTest, AsksForALoadFirst) {
    EXPECT_THAT(failure("run"), HasSubstr("Call load first"));
    EXPECT_THAT(failure("load"), HasSubstr("'config'"));
    EXPECT_THAT(failure("load", {{"config", kConfig}}), HasSubstr("'images'"));
}

TEST_F(SimToolsTest, BootsTheBiosToItsPrompt) {
    ok("load", {{"config", kConfig}, {"images", {{{"path", kBios}}}}});
    const auto report = ok("run", {{"until_serial", "Utility Menu\n>"}});
    EXPECT_THAT(report, StartsWith("Stopped: serial output matched"));
    EXPECT_THAT(report, HasSubstr("µLind BIOS Utility Menu\n>"));
    EXPECT_THAT(ok("serial"), HasSubstr("Initializing µLind..."));
}

TEST_F(SimToolsTest, RunsAKernelLoadedBesideTheBios) {
    load_and_start_bios();
    ok("registers", {{"set", {{"pc", "0x8000"}}}});
    const auto report = ok("run");
    EXPECT_THAT(report, HasSubstr("halted: the CPU jumps to itself at $8012"));
    EXPECT_THAT(report, HasSubstr("Serial output:\nHI\n"));
    EXPECT_THAT(ok("trace", {{"count", 1}}), HasSubstr("8012  bra $8012"));
}

TEST_F(SimToolsTest, BareLoadRereadsFilesAndKeepsBreakpoints) {
    load_and_start_bios();
    ok("breakpoints", {{"action", "add"}, {"address", "$800D"}, {"label", "print"}});
    write_kernel("1239");
    ok("load");
    start_bios();
    EXPECT_THAT(ok("memory_read", {{"address", "$8000"}, {"length", 2}}), HasSubstr("8000: 12 39"));
    EXPECT_THAT(ok("breakpoints"), HasSubstr("$800D hits=0 print"));
}

TEST_F(SimToolsTest, FailedLoadKeepsTheMachine) {
    load_and_start_bios();
    EXPECT_THAT(failure("load", {{"images", {{{"path", "missing.ihex"}}}}}), HasSubstr("Cannot open image"));
    EXPECT_THAT(failure("load", {{"images", {{{"path", write_file("bad.ihex", ":zz").string()}}}}}),
                HasSubstr("Malformed image"));
    EXPECT_THAT(failure("load", {{"images", {{{"path", write_file("empty.ihex", ":00000001FF\n").string()}}}}}),
                HasSubstr("no data"));
    EXPECT_THAT(failure("load", {{"config", "missing.cfg"}}), HasSubstr("missing.cfg"));
    EXPECT_THAT(ok("memory_read", {{"address", "$8000"}, {"length", 2}}), HasSubstr("8000: 1A 50"));
    ok("load");
}

TEST_F(SimToolsTest, StopsAtABreakpointAndCanLeaveItAgain) {
    load_and_start_bios();
    ok("registers", {{"set", {{"pc", "0x8000"}}}});
    ok("breakpoints", {{"action", "add"}, {"address", "0x800D"}});
    EXPECT_THAT(ok("run"), StartsWith("Stopped: breakpoint at $800D"));
    EXPECT_THAT(ok("run"), HasSubstr("Serial output:\nH\n"));
    EXPECT_THAT(ok("breakpoints"), HasSubstr("$800D hits=2"));
    EXPECT_THAT(ok("breakpoints", {{"action", "remove"}, {"address", "0x800D"}}), HasSubstr("No breakpoints"));
    EXPECT_THAT(ok("run"), HasSubstr("halted"));
}

TEST_F(SimToolsTest, StopsAtAnAddressAWatchpointAndALimit) {
    load_and_start_bios();
    ok("registers", {{"set", {{"pc", "0x8000"}}}});
    EXPECT_THAT(ok("run", {{"max_instructions", 1}}), StartsWith("Stopped: instruction limit\nRan 1 instructions"));
    EXPECT_THAT(ok("run", {{"until_address", "$8009"}}), StartsWith("Stopped: reached $8009"));
    ok("watchpoints", {{"action", "add"}, {"address", "$F433"}});
    EXPECT_THAT(ok("run"), StartsWith("Stopped: watchpoint: write of $48 at $F433"));
    EXPECT_THAT(ok("run", {{"timeout_ms", 1}, {"stop_on_halt", false}, {"max_instructions", 1000000000}}),
                HasSubstr("watchpoint"));
    ok("watchpoints", {{"action", "clear"}});
    EXPECT_THAT(ok("run", {{"timeout_ms", 1}, {"stop_on_halt", false}, {"max_instructions", 1000000000}}),
                StartsWith("Stopped: time limit"));
}

TEST_F(SimToolsTest, StepsIntoAndOverSubroutines) {
    load_and_start_bios();
    // 9000 BSR $9004 / NOP / NOP ; 9004 NOP / RTS
    ok("memory_write", {{"address", "$9000"}, {"hex", "8D 02 12 12 12 39"}});
    ok("registers", {{"set", {{"pc", "$9000"}, {"s", "$C000"}}}});
    EXPECT_THAT(ok("step"), HasSubstr("PC=9004"));
    ok("registers", {{"set", {{"pc", "$9000"}, {"s", "$C000"}}}});
    const auto over = ok("step", {{"over", true}});
    EXPECT_THAT(over, HasSubstr("2 instructions in the subroutine"));
    EXPECT_THAT(over, HasSubstr("PC=9002"));
}

TEST_F(SimToolsTest, TypedTextReachesTheMachine) {
    load_and_start_bios();
    // 9000 LDA $F431 / ANDA #1 / BEQ $9000 / LDA $F433 / STA $A000 / BRA *
    ok("memory_write", {{"address", "$9000"}, {"hex", "B6F431 8401 27F9 B6F433 B7A000 20FE"}});
    ok("registers", {{"set", {{"pc", "$9000"}, {"cc", "$50"}}}});
    EXPECT_THAT(ok("run", {{"serial_input", "Z"}}), HasSubstr("halted"));
    EXPECT_THAT(ok("memory_read", {{"address", "$A000"}, {"length", 1}}), HasSubstr("A000: 5A"));
}

TEST_F(SimToolsTest, RegistersAcceptPairsAndRejectBadValuesWithoutChanges) {
    load_and_start_bios();
    EXPECT_THAT(ok("registers", {{"set", {{"d", "$1234"}, {"W", "0x5678"}, {"x", 10}}}}),
                HasSubstr("A=12 B=34 E=56 F=78"));
    EXPECT_THAT(failure("registers", {{"set", {{"a", 1}, {"b", 256}}}}), HasSubstr("'b' must be at most 255"));
    EXPECT_THAT(failure("registers", {{"set", {{"q", 1}}}}), HasSubstr("Unknown register 'q'"));
    EXPECT_THAT(failure("registers", {{"set", {{"pc", "0x80zz"}}}}), HasSubstr("'pc' must be a number"));
    EXPECT_THAT(ok("registers"), HasSubstr("A=12 B=34"));
}

TEST_F(SimToolsTest, MemoryWriteReportsRom) {
    load_and_start_bios();
    EXPECT_THAT(ok("memory_write", {{"address", "$A000"}, {"text", "ok"}}), Not(HasSubstr("differently")));
    EXPECT_THAT(ok("memory_read", {{"address", "$A000"}, {"length", 2}}), HasSubstr("6F 6B"));
    EXPECT_THAT(ok("memory_write", {{"address", "$FF00"}, {"hex", "00"}}), HasSubstr("1 of them read back differently"));
    EXPECT_THAT(failure("memory_write", {{"address", "$FFFF"}, {"hex", "0000"}}), HasSubstr("do not fit"));
    EXPECT_THAT(failure("memory_write", {{"address", 0}, {"hex", "123"}}), HasSubstr("two digits"));
    EXPECT_THAT(failure("memory_write", {{"address", 0}}), HasSubstr("either 'hex' or 'text'"));
}

TEST_F(SimToolsTest, DisassemblesAndMarksTheProgramCounter) {
    load_and_start_bios();
    ok("registers", {{"set", {{"pc", "$8000"}}}});
    const auto listing = ok("disassemble", {{"count", 2}});
    EXPECT_THAT(listing, StartsWith("> 8000: 1A 50"));
    EXPECT_THAT(listing, HasSubstr("  8002: 10 CE C0 00"));
}

TEST_F(SimToolsTest, ShowsTheScreenAsTextAndImage) {
    load_and_start_bios();
    // Selects a VDC register through $F440 and writes it through $F441.
    const auto write_vdc = [&](int reg, int value) {
        ok("memory_write", {{"address", "$F440"}, {"hex", std::string{"0123456789ABCDEF"[reg >> 4]} + "0123456789ABCDEF"[reg & 15]}});
        ok("memory_write", {{"address", "$F441"}, {"hex", std::string{"0123456789ABCDEF"[value >> 4]} + "0123456789ABCDEF"[value & 15]}});
    };
    EXPECT_THAT(ok("screen"), HasSubstr("blank"));
    write_vdc(0x12, 0);
    write_vdc(0x13, 0);
    write_vdc(0x1F, 'O');
    write_vdc(0x1F, 'K');
    EXPECT_EQ(ok("screen"), "OK");

    const auto image = call("screen", {{"format", "image"}});
    ASSERT_FALSE(image.failed) << image.text;
    EXPECT_EQ(image.content[0]["mimeType"], "image/png");
    EXPECT_THAT(image.content[0]["data"].get<std::string>(), StartsWith("iVBORw0KGgo"));
}

TEST_F(SimToolsTest, DiskWritesStayInACopyUnlessAskedFor) {
    const std::string blank(512 * 4, '\0');
    const auto disk = write_file("cf.img", blank);
    // Writes one sector of $AA to LBA 0 through the CompactFlash registers at $F418.
    const auto write_sector = [&] {
        ok("memory_write", {{"address", "$F41A"}, {"hex", "01 00 00 00 E0 30"}});
        for (int i = 0; i < 512; ++i) ok("memory_write", {{"address", "$F418"}, {"hex", "AA"}});
    };

    ok("load", {{"config", kConfig}, {"images", {{{"path", kBios}}}}, {"cf_image", disk.string()}});
    EXPECT_THAT(ok("devices"), HasSubstr("CompactFlash: 512 sectors"));
    write_sector();
    EXPECT_EQ(read_file(disk), blank);

    ok("load", {{"cf_write_through", true}});
    write_sector();
    EXPECT_EQ(read_file(disk).substr(0, 513), std::string(512, '\xAA') + '\0');
}

TEST_F(SimToolsTest, ReportsDevices) {
    load_and_start_bios();
    const auto report = ok("devices");
    EXPECT_THAT(report, HasSubstr("$8000-$BFFF -> bank"));
    EXPECT_THAT(report, HasSubstr("CompactFlash: no card"));
    EXPECT_THAT(report, HasSubstr("0xF430-0xF43F serial"));
}

} // namespace
