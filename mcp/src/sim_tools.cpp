#include "sim_tools.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <functional>
#include <random>
#include <system_error>
#include <utility>

#include <png.h>

#include "microlind/app/disassembler.hpp"
#include "microlind/app/hardware_config.hpp"
#include "microlind/app/vdc_render.hpp"

namespace microlind::mcp {

namespace {

constexpr uint64_t kDefaultMaxInstructions = 5'000'000;
constexpr uint64_t kInstructionLimit = 1'000'000'000;
constexpr uint64_t kDefaultTimeoutMs = 10'000;
constexpr uint64_t kTimeoutLimitMs = 60'000;
constexpr uint32_t kMaxSteps = 256;
constexpr uint32_t kMaxMemoryBytes = 4096;
constexpr uint32_t kMaxDisassembly = 256;
constexpr std::size_t kSerialLogLimit = 1024 * 1024;
constexpr std::size_t kSerialReplyLimit = 8192;
constexpr std::size_t kRunSerialLimit = 2048;

template <typename... Args>
std::string format(const char* pattern, Args... args) {
    const int size = std::snprintf(nullptr, 0, pattern, args...);
    std::string out(static_cast<std::size_t>(std::max(size, 0)), '\0');
    std::snprintf(out.data(), out.size() + 1, pattern, args...);
    return out;
}

// --- JSON schema helpers -------------------------------------------------

Json object_schema(Json properties, std::vector<std::string> required = {}) {
    Json schema{{"type", "object"}, {"properties", std::move(properties)}, {"additionalProperties", false}};
    if (!required.empty()) schema["required"] = required;
    return schema;
}

Json number_schema(const std::string& description) {
    return Json{
        {"type", {"string", "integer"}},
        {"description", description + " Hex as \"0x8000\" or \"$8000\"; plain digits are decimal."}};
}

Json integer_schema(const std::string& description, uint64_t minimum, uint64_t maximum) {
    return Json{{"type", "integer"}, {"minimum", minimum}, {"maximum", maximum}, {"description", description}};
}

Json string_schema(const std::string& description) {
    return Json{{"type", "string"}, {"description", description}};
}

Json enum_schema(std::vector<std::string> values, const std::string& description) {
    return Json{{"type", "string"}, {"enum", std::move(values)}, {"description", description}};
}

Json boolean_schema(const std::string& description) {
    return Json{{"type", "boolean"}, {"description", description}};
}

// --- Argument helpers ----------------------------------------------------

uint64_t to_number(const Json& value, const std::string& name, uint64_t maximum) {
    std::optional<uint64_t> number;
    if (value.is_number_unsigned() || (value.is_number_integer() && value.get<int64_t>() >= 0)) {
        number = value.get<uint64_t>();
    } else if (value.is_string()) {
        std::string digits = value.get<std::string>();
        int base = 10;
        if (digits.rfind("0x", 0) == 0 || digits.rfind("0X", 0) == 0) {
            digits.erase(0, 2);
            base = 16;
        } else if (digits.rfind('$', 0) == 0) {
            digits.erase(0, 1);
            base = 16;
        }
        const bool valid = !digits.empty() && digits.size() <= 12 &&
            std::all_of(digits.begin(), digits.end(), [&](unsigned char ch) {
                return base == 16 ? std::isxdigit(ch) != 0 : std::isdigit(ch) != 0;
            });
        if (valid) number = std::stoull(digits, nullptr, base);
    }
    if (!number) {
        throw ToolError("'" + name + "' must be a number such as \"0x8000\", not " + value.dump() + ".");
    }
    if (*number > maximum) {
        throw ToolError(format("'%s' must be at most %llu (0x%llX).", name.c_str(),
                               static_cast<unsigned long long>(maximum), static_cast<unsigned long long>(maximum)));
    }
    return *number;
}

uint16_t address_arg(const Json& args, const char* name) {
    return static_cast<uint16_t>(to_number(args.at(name), name, 0xFFFF));
}

std::optional<uint16_t> optional_address(const Json& args, const char* name) {
    if (!args.contains(name)) return std::nullopt;
    return address_arg(args, name);
}

uint64_t count_arg(const Json& args, const char* name, uint64_t fallback, uint64_t maximum) {
    if (!args.contains(name)) return fallback;
    const uint64_t value = to_number(args.at(name), name, maximum);
    if (value == 0) throw ToolError(std::string("'") + name + "' must be at least 1.");
    return value;
}

std::string choice_arg(
    const Json& args,
    const char* name,
    const std::string& fallback,
    const std::vector<std::string>& choices) {
    const std::string value = args.value(name, fallback);
    if (std::find(choices.begin(), choices.end(), value) != choices.end()) return value;
    std::string known;
    for (const auto& choice : choices) known += (known.empty() ? "" : ", ") + choice;
    throw ToolError(std::string("'") + name + "' must be one of: " + known + ".");
}

cli::RomFormat format_from_extension(const std::filesystem::path& path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    if (extension == ".ihex" || extension == ".ihx" || extension == ".hex") return cli::RomFormat::Ihex;
    if (extension == ".srec" || extension == ".s19" || extension == ".mot") return cli::RomFormat::Srec;
    if (extension == ".bin" || extension == ".rom" || extension == ".raw") return cli::RomFormat::Raw;
    throw ToolError("Cannot tell the format of " + path.string() + " from its name. Pass format: ihex, srec or raw.");
}

// --- Text helpers --------------------------------------------------------

// Terminal output ends lines with CR, LF or both. Tools show and match them all as "\n".
std::string normalize_newlines(const std::string& bytes) {
    std::string out;
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        if (bytes[i] != '\r') {
            out += bytes[i];
        } else if (i + 1 == bytes.size() || bytes[i + 1] != '\n') {
            out += '\n';
        }
    }
    return out;
}

// Length of the multi-byte UTF-8 character at the given position, or 0 if there is none.
std::size_t utf8_length(const std::string& bytes, std::size_t position) {
    const auto lead = static_cast<unsigned char>(bytes[position]);
    const std::size_t length = lead >= 0xC2 && lead <= 0xDF ? 2
        : lead >= 0xE1 && lead <= 0xEC                      ? 3
                                                            : 0;
    if (length == 0 || position + length > bytes.size()) return 0;
    for (std::size_t i = 1; i < length; ++i) {
        if ((static_cast<unsigned char>(bytes[position + i]) & 0xC0) != 0x80) return 0;
    }
    return length;
}

// Shows every byte that is not readable text as \xNN.
std::string printable(const std::string& bytes) {
    const std::string text = normalize_newlines(bytes);
    std::string out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const auto byte = static_cast<unsigned char>(text[i]);
        if (byte == '\n' || byte == '\t' || (byte >= 0x20 && byte < 0x7F)) {
            out += text[i];
        } else if (const std::size_t length = utf8_length(text, i); length != 0) {
            out.append(text, i, length);
            i += length - 1;
        } else {
            out += format("\\x%02X", byte);
        }
    }
    return out;
}

std::string serial_tail(const std::string& bytes, std::size_t limit) {
    if (bytes.size() <= limit) return printable(bytes) + "\n";
    return format("[... %zu earlier bytes not shown ...]\n", bytes.size() - limit) +
        printable(bytes.substr(bytes.size() - limit)) + "\n";
}

std::string flag_text(uint8_t cc) {
    static constexpr char kNames[] = "EFHINZVC";
    std::string out;
    for (int i = 0; i < 8; ++i) {
        out += (cc & (0x80 >> i)) != 0 ? kNames[i] : '-';
    }
    return out;
}

std::string register_text(const Registers& r) {
    return format(
        "PC=%04X A=%02X B=%02X E=%02X F=%02X DP=%02X CC=%02X[%s] MD=%02X X=%04X Y=%04X U=%04X S=%04X V=%04X",
        r.pc, r.a, r.b, r.e, r.f, r.dp, r.cc, flag_text(r.cc).c_str(), r.md, r.x, r.y, r.u, r.s, r.v);
}

const char* access_name(app::WatchpointType type) {
    switch (type) {
    case app::WatchpointType::Read: return "read";
    case app::WatchpointType::Write: return "write";
    case app::WatchpointType::ReadWrite: return "readwrite";
    }
    return "?";
}

std::string trace_text(const std::vector<app::InstructionTraceEntry>& trace, std::size_t count) {
    std::string out;
    for (std::size_t i = trace.size() - std::min(count, trace.size()); i < trace.size(); ++i) {
        out += format("%04X  %-28s cycles=%u total=%llu\n", trace[i].pc, trace[i].instruction.c_str(),
                      trace[i].cycles, static_cast<unsigned long long>(trace[i].total_cycles));
    }
    return out;
}

std::vector<unsigned char> encode_png(const app::VdcFramebuffer& framebuffer) {
    png_image image{};
    image.version = PNG_IMAGE_VERSION;
    image.width = static_cast<png_uint_32>(framebuffer.width);
    image.height = static_cast<png_uint_32>(framebuffer.height);
    image.format = PNG_FORMAT_RGBA;

    png_alloc_size_t size = 0;
    if (png_image_write_to_memory(&image, nullptr, &size, 0, framebuffer.rgba.data(), 0, nullptr) == 0) {
        throw ToolError(std::string("Cannot encode the screen: ") + image.message);
    }
    std::vector<unsigned char> png(size);
    if (png_image_write_to_memory(&image, png.data(), &size, 0, framebuffer.rgba.data(), 0, nullptr) == 0) {
        throw ToolError(std::string("Cannot encode the screen: ") + image.message);
    }
    png.resize(size);
    return png;
}

// --- Machine helpers -----------------------------------------------------

// True when the CPU just jumped to itself with interrupts masked, which is how
// the BIOS and MLOS halt.
bool halted(app::SimSession& session, uint16_t previous_pc) {
    const auto& regs = session.simulator().cpu().regs();
    if (regs.pc != previous_pc) return false;
    if ((regs.cc & (CC_I | CC_F)) != (CC_I | CC_F)) return false;
    const uint8_t opcode = session.peek_memory(regs.pc);
    return opcode == 0x20 || opcode == 0x16 || opcode == 0x7E; // BRA, LBRA, JMP extended
}

std::string stop_text(const app::RunResult& result) {
    if (result.hit_breakpoint) return format("breakpoint at $%04X", result.breakpoint_address);
    return format("watchpoint: %s of $%02X at $%04X",
                  result.watchpoint_type == BusAccessType::Read ? "read" : "write",
                  result.watchpoint_value, result.watchpoint_address);
}

std::filesystem::path make_scratch_copy(const std::filesystem::path& source) {
    std::random_device random;
    const auto target = std::filesystem::temp_directory_path() /
        format("microlind-sim-mcp-%08x%08x.img", random(), random());
    std::filesystem::copy_file(source, target);
    std::filesystem::permissions(target, std::filesystem::perms::owner_read | std::filesystem::perms::owner_write);
    return target;
}

void remove_quietly(const std::filesystem::path& path) {
    if (path.empty()) return;
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

} // namespace

SimTools::SimTools(std::optional<std::filesystem::path> default_config) {
    spec_.config = std::move(default_config);
}

SimTools::~SimTools() {
    session_.reset();
    remove_quietly(cf_scratch_);
}

std::string SimTools::instructions() {
    return "Drives a simulated microLind computer (HD6309). Start with load, giving a hardware config and one or "
           "more program images, for example the BIOS and MLOS together. The machine keeps its state between calls. "
           "Use run with until_serial or until_address to reach a point, then inspect it with registers, "
           "memory_read, trace, screen and devices. After reassembling, call load with no arguments to reload the "
           "same files; breakpoints and watchpoints survive. After a load the RAM banks are not mapped yet: let the BIOS "
           "run to its prompt first, then set pc with registers to enter a program such as MLOS at 0x8000.";
}

void SimTools::register_with(McpServer& server) {
    const auto add = [&](const char* name, const char* description, Json schema, bool read_only,
                         ToolResult (SimTools::*method)(const Json&)) {
        server.add_tool(Tool{name, description, std::move(schema), read_only,
                             [this, method](const Json& args) { return (this->*method)(args); }});
    };

    const Json image_schema = object_schema(
        {
            {"path", string_schema("Image file.")},
            {"format", enum_schema({"ihex", "srec", "raw"}, "Default: taken from the file extension.")},
            {"base", number_schema("Load address, raw images only. Default 0x8000.")},
        },
        {"path"});

    add("load",
        "Build the machine from a hardware config and program images, then reset it. Images are combined in order, "
        "so the BIOS and MLOS can be loaded together. Anything left out keeps its value from the previous load, so a "
        "bare load rereads the same files after a rebuild. Relative paths start at the server's root directory.",
        object_schema({
            {"config", string_schema("Hardware config, for example examples/hw.cfg.")},
            {"images", {{"type", "array"}, {"minItems", 1}, {"items", image_schema},
                        {"description", "Program images. Later images overwrite earlier ones where they overlap."}}},
            {"cf_image", string_schema("CompactFlash disk image to use instead of the one named in the config.")},
            {"cf_write_through", boolean_schema(
                "Let the simulated machine modify the CompactFlash image file itself. By default it works on a "
                "temporary copy that is discarded on the next load.")},
            {"cpu", enum_schema({"HD6309", "MC6809"}, "Default HD6309.")},
            {"bus_mode", enum_schema({"range", "validate", "route"},
                "Address decoding. range (default) is fast; validate also logs mismatches with the PLD logic; route "
                "decodes every access through the PLD logic and is many times slower.")},
        }),
        false, &SimTools::load);

    add("reset", "Reset the CPU from the reset vector. Memory keeps its contents.", object_schema(Json::object()),
        false, &SimTools::reset);

    add("run",
        "Run until something stops the machine: a breakpoint, a watchpoint, until_address, until_serial, a halt, or a "
        "limit. Reports why it stopped, the registers, and the serial output produced meanwhile.",
        object_schema({
            {"until_address", number_schema("Stop when the program counter reaches this address.")},
            {"until_serial", string_schema(
                "Stop once the serial output of this run contains this text. \\n matches any line ending.")},
            {"serial_input", string_schema(
                "Text typed into the serial port before running. Use \\r for the Enter key.")},
            {"max_instructions", integer_schema("Default 5000000.", 1, kInstructionLimit)},
            {"timeout_ms", integer_schema("Limit on real time. Default 10000.", 1, kTimeoutLimitMs)},
            {"stop_on_halt", boolean_schema(
                "Stop when the CPU jumps to itself with interrupts masked. Default true.")},
        }),
        false, &SimTools::run);

    add("step", "Execute single instructions and list each one, with the registers afterwards.",
        object_schema({
            {"count", integer_schema("Default 1.", 1, kMaxSteps)},
            {"over", boolean_schema("Run a called subroutine to its return as one step. Default false.")},
        }),
        false, &SimTools::step);

    add("registers", "Show the CPU registers and the next instruction. Pass set to change registers first.",
        object_schema({
            {"set", {{"type", "object"}, {"additionalProperties", {{"type", {"string", "integer"}}}},
                     {"description", "New values by register name: a, b, d, e, f, w, dp, cc, md, x, y, u, s, v, pc. "
                                     "Example: {\"pc\": \"0x8000\"}."}}},
        }),
        false, &SimTools::registers);

    add("memory_read",
        "Hex dump of memory as the CPU sees it through the current banks. Reading has no side effects on devices.",
        object_schema({
            {"address", number_schema("First address.")},
            {"length", integer_schema("Bytes to read. Default 64.", 1, kMaxMemoryBytes)},
        }, {"address"}),
        true, &SimTools::memory_read);

    add("memory_write",
        "Write bytes over the bus, so writes to device registers take effect and writes to ROM do not.",
        object_schema({
            {"address", number_schema("First address.")},
            {"hex", string_schema("Bytes as hex, for example \"86 41 39\". Give either hex or text.")},
            {"text", string_schema("Bytes as text.")},
        }, {"address"}),
        false, &SimTools::memory_write);

    add("disassemble", "Disassemble memory.",
        object_schema({
            {"address", number_schema("First address. Default: the program counter.")},
            {"count", integer_schema("Instructions. Default 16.", 1, kMaxDisassembly)},
        }),
        true, &SimTools::disassemble);

    add("breakpoints", "List, add, remove or clear breakpoints. They stay set across load and reset.",
        object_schema({
            {"action", enum_schema({"list", "add", "remove", "clear"}, "Default list.")},
            {"address", number_schema("Address to add or remove.")},
            {"label", string_schema("Note shown in the list.")},
        }),
        false, &SimTools::breakpoints);

    add("watchpoints",
        "List, add, remove or clear watchpoints, which stop a run when an address is read or written. They stay set "
        "across load and reset.",
        object_schema({
            {"action", enum_schema({"list", "add", "remove", "clear"}, "Default list.")},
            {"address", number_schema("Address to add or remove.")},
            {"access", enum_schema({"read", "write", "readwrite"}, "Accesses to stop on. Default write.")},
            {"label", string_schema("Note shown in the list.")},
        }),
        false, &SimTools::watchpoints);

    add("trace", "Show the most recently executed instructions, oldest first. The last 256 since a reset are kept.",
        object_schema({{"count", integer_schema("Default 32.", 1, 256)}}), true, &SimTools::trace);

    add("serial",
        "Show serial output since the last load, and optionally type text into the serial port. Typed text is only "
        "read once the machine runs again.",
        object_schema({
            {"input", string_schema("Text to type. Use \\r for the Enter key.")},
            {"tail", integer_schema("Show at most this many bytes of output. Default 8192.", 1, kSerialLogLimit)},
        }),
        false, &SimTools::serial);

    add("screen", "Show the VDC display (80x25) as text, or as an image with colours and the real font.",
        object_schema({{"format", enum_schema({"text", "image", "both"}, "Default text.")}}), true,
        &SimTools::screen);

    add("devices",
        "Show the state of the memory mapper, CompactFlash, serial port, parallel port and VDC, plus the memory map.",
        object_schema(Json::object()), true, &SimTools::devices);
}

app::SimSession& SimTools::session() {
    if (!session_) throw ToolError("No machine is loaded. Call load first.");
    return *session_;
}

void SimTools::collect_serial() {
    const auto& pending = session_->serial_tx();
    if (pending.empty()) return;
    serial_log_.append(pending.begin(), pending.end());
    session_->clear_serial_tx();
}

void SimTools::send_serial(const std::string& text) {
    if (!session().inject_serial_text(text)) throw ToolError("The hardware config has no serial port.");
}

// Executes one instruction. A breakpoint on the current instruction does not
// count, otherwise a run could never leave a breakpoint it stopped at.
app::RunResult SimTools::step_one() {
    const uint16_t pc = session_->simulator().cpu().regs().pc;
    const bool on_breakpoint = session_->is_breakpoint(pc);
    if (on_breakpoint) session_->set_breakpoint_enabled(pc, false);
    const auto result = session_->run_instructions(1);
    if (on_breakpoint) session_->set_breakpoint_enabled(pc, true);
    collect_serial();
    return result;
}

std::string SimTools::state_summary() {
    auto& sim = session().simulator();
    const uint16_t pc = sim.cpu().regs().pc;
    return register_text(sim.cpu().regs()) + "\nnext: " + format("%04X  ", pc) +
        cli::disassemble(sim.bus(), sim.cpu(), pc).text + "\n";
}

ToolResult SimTools::load(const Json& args) {
    LoadSpec spec = spec_;
    if (args.contains("config")) {
        spec.config = args.at("config").get<std::string>();
        spec.cf_image.reset();
    }
    if (args.contains("images")) {
        spec.images.clear();
        for (const auto& entry : args.at("images")) {
            ImageSpec image;
            image.path = entry.at("path").get<std::string>();
            if (entry.contains("format")) {
                const auto name = choice_arg(entry, "format", "", {"ihex", "srec", "raw"});
                image.format = name == "ihex" ? cli::RomFormat::Ihex
                    : name == "srec"          ? cli::RomFormat::Srec
                                              : cli::RomFormat::Raw;
            } else {
                image.format = format_from_extension(image.path);
            }
            if (const auto base = optional_address(entry, "base")) {
                if (image.format != cli::RomFormat::Raw) {
                    throw ToolError("'base' only applies to raw images; " + image.path.string() +
                                    " carries its own addresses.");
                }
                image.base = *base;
            }
            spec.images.push_back(std::move(image));
        }
    }
    if (args.contains("cf_image")) spec.cf_image = args.at("cf_image").get<std::string>();
    spec.cf_write_through = args.value("cf_write_through", spec.cf_write_through);
    if (args.contains("cpu")) {
        spec.cpu = choice_arg(args, "cpu", "", {"HD6309", "MC6809"}) == "MC6809" ? CpuMode::MC6809 : CpuMode::HD6309;
    }
    if (args.contains("bus_mode")) {
        const auto name = choice_arg(args, "bus_mode", "", {"range", "validate", "route"});
        spec.bus_mode = name == "range" ? BusDecodeMode::RangeMap
            : name == "validate"        ? BusDecodeMode::Validate
                                        : BusDecodeMode::Route;
    }

    if (!spec.config) throw ToolError("Pass 'config', the hardware config to simulate, for example examples/hw.cfg.");
    if (spec.images.empty()) throw ToolError("Pass 'images', at least one program image to load.");

    std::string error;
    auto config = cli::load_hardware_config(*spec.config, error);
    if (!config) throw ToolError("Cannot load " + spec.config->string() + ": " + error);
    if (config->logic.present) config->logic.bus_mode = spec.bus_mode;

    std::string report;
    auto image = cli::blank_image();
    for (const auto& source : spec.images) {
        const auto extent = cli::overlay_image(image, source.path, source.format, source.base, error);
        if (!extent) throw ToolError(error);
        report += "Loaded " + source.path.string() +
            format(": %zu bytes, $%04X-$%04X\n", extent->bytes, extent->first, extent->last);
    }

    if (spec.cf_image) {
        if (!config->cf.present) throw ToolError("The hardware config has no [CF] section to attach cf_image to.");
        config->cf.image_path = *spec.cf_image;
    }
    std::filesystem::path scratch;
    if (config->cf.present && !config->cf.image_path.empty()) {
        const auto source = config->cf.image_path;
        if (!std::filesystem::is_regular_file(source)) {
            throw ToolError("Cannot open CompactFlash image: " + source.string());
        }
        report += "CompactFlash: " + source.string();
        if (config->cf.read_only) {
            report += " (read-only)\n";
        } else if (spec.cf_write_through) {
            report += " (writes change this file)\n";
        } else {
            scratch = make_scratch_copy(source);
            config->cf.image_path = scratch;
            report += " (temporary copy, the file itself is not changed)\n";
        }
    }

    auto session = std::make_unique<app::SimSession>(spec.cpu);
    session->clear_log();
    session->load_machine(std::move(*config), std::move(image), "Machine built.");
    if (session_) {
        session->set_breakpoints(session_->breakpoints());
        session->set_watchpoints(session_->watchpoints());
    }
    // Per-phase bus signals are only used by the GUI's logic analyser.
    session->simulator().bus().set_detailed_bus_phases(false);
    for (const auto& line : session->log()) report += line + "\n";
    session->reset();

    session_ = std::move(session);
    remove_quietly(cf_scratch_);
    cf_scratch_ = std::move(scratch);
    spec_ = std::move(spec);
    serial_log_.clear();
    return ToolResult::text(report + state_summary());
}

ToolResult SimTools::reset(const Json&) {
    session().reset();
    return ToolResult::text("Reset.\n" + state_summary());
}

ToolResult SimTools::run(const Json& args) {
    using Clock = std::chrono::steady_clock;

    auto& machine = session();
    const auto until_address = optional_address(args, "until_address");
    const std::string until_serial = normalize_newlines(args.value("until_serial", std::string{}));
    const uint64_t max_instructions =
        count_arg(args, "max_instructions", kDefaultMaxInstructions, kInstructionLimit);
    const auto deadline =
        Clock::now() + std::chrono::milliseconds(count_arg(args, "timeout_ms", kDefaultTimeoutMs, kTimeoutLimitMs));
    const bool stop_on_halt = args.value("stop_on_halt", true);
    if (args.contains("serial_input")) send_serial(args.at("serial_input").get<std::string>());

    if (serial_log_.size() > kSerialLogLimit) serial_log_.erase(0, serial_log_.size() - kSerialLogLimit);
    const std::size_t serial_start = serial_log_.size();
    const uint64_t cycles_start = machine.simulator().clock().total_cycles();

    std::string reason = "instruction limit";
    uint64_t executed = 0;
    while (executed < max_instructions) {
        const uint16_t pc = machine.simulator().cpu().regs().pc;
        const std::size_t serial_before = serial_log_.size();
        const auto result = step_one();
        ++executed;

        if (result.hit_breakpoint || result.hit_watchpoint) {
            reason = stop_text(result);
            break;
        }
        if (until_address && machine.simulator().cpu().regs().pc == *until_address) {
            reason = format("reached $%04X", *until_address);
            break;
        }
        if (!until_serial.empty() && serial_log_.size() != serial_before) {
            // Only the end of the output can hold a new match. Line breaks may take two bytes each.
            const std::size_t window = std::min(serial_log_.size() - serial_start, 2 * until_serial.size() + 2);
            const auto recent = normalize_newlines(serial_log_.substr(serial_log_.size() - window));
            if (recent.find(until_serial) != std::string::npos) {
                reason = "serial output matched";
                break;
            }
        }
        if (stop_on_halt && halted(machine, pc)) {
            reason = format("halted: the CPU jumps to itself at $%04X with interrupts masked", pc);
            break;
        }
        if (executed % 1024 == 0 && Clock::now() >= deadline) {
            reason = "time limit";
            break;
        }
    }

    const std::string output = serial_log_.substr(serial_start);
    std::string report = "Stopped: " + reason + "\n" +
        format("Ran %llu instructions, %llu cycles.\n", static_cast<unsigned long long>(executed),
               static_cast<unsigned long long>(machine.simulator().clock().total_cycles() - cycles_start)) +
        state_summary();
    report += output.empty() ? "No serial output.\n" : "Serial output:\n" + serial_tail(output, kRunSerialLimit);
    return ToolResult::text(report);
}

ToolResult SimTools::step(const Json& args) {
    auto& machine = session();
    const uint64_t count = count_arg(args, "count", 1, kMaxSteps);
    const bool over = args.value("over", false);
    std::string report;

    for (uint64_t i = 0; i < count; ++i) {
        const auto return_address = over ? machine.step_over_target() : std::nullopt;
        const uint16_t stack = machine.simulator().cpu().regs().s;
        auto result = step_one();
        report += trace_text(machine.trace(), 1);

        if (return_address) {
            // The stack check skips returns from deeper recursive calls.
            const auto returned = [&] {
                const auto& regs = machine.simulator().cpu().regs();
                return regs.pc == *return_address && regs.s >= stack;
            };
            uint64_t inside = 0;
            while (!returned() && !result.hit_breakpoint && !result.hit_watchpoint) {
                if (inside == kDefaultMaxInstructions) {
                    report += format("The subroutine did not return within %llu instructions.\n",
                                     static_cast<unsigned long long>(kDefaultMaxInstructions));
                    return ToolResult::text(report + state_summary());
                }
                result = step_one();
                ++inside;
            }
            report += format("      ... %llu instructions in the subroutine\n",
                             static_cast<unsigned long long>(inside));
        }
        if (result.hit_breakpoint || result.hit_watchpoint) {
            report += "Stopped: " + stop_text(result) + "\n";
            break;
        }
    }
    return ToolResult::text(report + state_summary());
}

ToolResult SimTools::registers(const Json& args) {
    auto& regs = session().simulator().cpu().regs();
    if (args.contains("set")) {
        Registers updated = regs;
        for (const auto& [key, value] : args.at("set").items()) {
            std::string name = key;
            std::transform(name.begin(), name.end(), name.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            const auto byte = [&, &value = value] { return static_cast<uint8_t>(to_number(value, name, 0xFF)); };
            const auto word = [&, &value = value] { return static_cast<uint16_t>(to_number(value, name, 0xFFFF)); };
            if (name == "a") updated.a = byte();
            else if (name == "b") updated.b = byte();
            else if (name == "e") updated.e = byte();
            else if (name == "f") updated.f = byte();
            else if (name == "dp") updated.dp = byte();
            else if (name == "cc") updated.cc = byte();
            else if (name == "md") updated.md = byte();
            else if (name == "x") updated.x = word();
            else if (name == "y") updated.y = word();
            else if (name == "u") updated.u = word();
            else if (name == "s") updated.s = word();
            else if (name == "v") updated.v = word();
            else if (name == "pc") updated.pc = word();
            else if (name == "d") {
                const uint16_t d = word();
                updated.a = static_cast<uint8_t>(d >> 8);
                updated.b = static_cast<uint8_t>(d);
            } else if (name == "w") {
                const uint16_t w = word();
                updated.e = static_cast<uint8_t>(w >> 8);
                updated.f = static_cast<uint8_t>(w);
            } else {
                throw ToolError("Unknown register '" + key + "'.");
            }
        }
        regs = updated;
    }
    return ToolResult::text(state_summary());
}

ToolResult SimTools::memory_read(const Json& args) {
    auto& machine = session();
    const uint32_t start = address_arg(args, "address");
    const auto length = static_cast<uint32_t>(count_arg(args, "length", 64, kMaxMemoryBytes));
    const uint32_t end = std::min<uint32_t>(start + length, 0x10000);

    std::string report;
    for (uint32_t row = start; row < end; row += 16) {
        std::string hex;
        std::string ascii;
        for (uint32_t address = row; address < std::min(row + 16, end); ++address) {
            const uint8_t value = machine.peek_memory(static_cast<uint16_t>(address));
            hex += format("%02X ", value);
            ascii += value >= 0x20 && value < 0x7F ? static_cast<char>(value) : '.';
        }
        report += format("%04X: %-48s %s\n", row, hex.c_str(), ascii.c_str());
    }
    return ToolResult::text(report);
}

ToolResult SimTools::memory_write(const Json& args) {
    auto& machine = session();
    const uint32_t start = address_arg(args, "address");
    if (args.contains("hex") == args.contains("text")) throw ToolError("Pass either 'hex' or 'text'.");

    std::string bytes;
    if (args.contains("text")) {
        bytes = args.at("text").get<std::string>();
    } else {
        std::string digits;
        for (const char ch : args.at("hex").get<std::string>()) {
            if (std::isspace(static_cast<unsigned char>(ch))) continue;
            if (!std::isxdigit(static_cast<unsigned char>(ch))) {
                throw ToolError("'hex' may only contain hex digits and spaces.");
            }
            digits += ch;
        }
        if (digits.size() % 2 != 0) throw ToolError("'hex' needs two digits for every byte.");
        for (std::size_t i = 0; i < digits.size(); i += 2) {
            bytes += static_cast<char>(std::stoul(digits.substr(i, 2), nullptr, 16));
        }
    }
    if (bytes.empty()) throw ToolError("There are no bytes to write.");
    if (bytes.size() > kMaxMemoryBytes) throw ToolError(format("Write at most %u bytes at a time.", kMaxMemoryBytes));
    if (start + bytes.size() > 0x10000) throw ToolError("The bytes do not fit below $FFFF.");

    std::size_t different = 0;
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        machine.write_memory(static_cast<uint16_t>(start + i), static_cast<uint8_t>(bytes[i]));
    }
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        if (machine.peek_memory(static_cast<uint16_t>(start + i)) != static_cast<uint8_t>(bytes[i])) ++different;
    }
    collect_serial();

    std::string report = format("Wrote %zu bytes at $%04X.\n", bytes.size(), start);
    if (different != 0) {
        report += format("%zu of them read back differently, as expected for ROM, unmapped addresses and device "
                         "registers.\n", different);
    }
    return ToolResult::text(report);
}

ToolResult SimTools::disassemble(const Json& args) {
    auto& sim = session().simulator();
    const uint16_t pc = sim.cpu().regs().pc;
    uint32_t address = optional_address(args, "address").value_or(pc);
    const uint64_t count = count_arg(args, "count", 16, kMaxDisassembly);

    std::string report;
    for (uint64_t i = 0; i < count && address <= 0xFFFF; ++i) {
        const auto line = cli::disassemble(sim.bus(), sim.cpu(), static_cast<uint16_t>(address));
        const uint32_t length = std::max<uint32_t>(line.length, 1);
        std::string bytes;
        for (uint32_t offset = 0; offset < length; ++offset) {
            bytes += format("%02X ", sim.bus().peek8(static_cast<uint16_t>(address + offset)));
        }
        const char* marker = address == pc ? ">" : session_->is_breakpoint(static_cast<uint16_t>(address)) ? "*" : " ";
        report += format("%s %04X: %-18s %s\n", marker, address, bytes.c_str(), line.text.c_str());
        address += length;
    }
    return ToolResult::text(report);
}

ToolResult SimTools::breakpoints(const Json& args) {
    auto& machine = session();
    const auto action = choice_arg(args, "action", "list", {"list", "add", "remove", "clear"});
    if (action == "clear") {
        machine.clear_breakpoints();
    } else if (action != "list") {
        if (!args.contains("address")) throw ToolError("Pass the 'address' to " + action + ".");
        const uint16_t address = address_arg(args, "address");
        if (action == "remove") {
            if (!machine.remove_breakpoint(address)) throw ToolError(format("No breakpoint at $%04X.", address));
        } else if (const auto label = args.value("label", std::string{}); !machine.add_breakpoint(address, label)) {
            if (args.contains("label")) machine.set_breakpoint_label(address, label);
        }
    }

    std::string report;
    for (const auto& breakpoint : machine.breakpoints()) {
        report += format("$%04X hits=%llu %s\n", breakpoint.address, static_cast<unsigned long long>(breakpoint.hits),
                         breakpoint.label.c_str());
    }
    return ToolResult::text(report.empty() ? "No breakpoints.\n" : report);
}

ToolResult SimTools::watchpoints(const Json& args) {
    auto& machine = session();
    const auto action = choice_arg(args, "action", "list", {"list", "add", "remove", "clear"});
    if (action == "clear") {
        machine.clear_watchpoints();
    } else if (action != "list") {
        if (!args.contains("address")) throw ToolError("Pass the 'address' to " + action + ".");
        const uint16_t address = address_arg(args, "address");
        if (action == "remove") {
            if (!machine.remove_watchpoint(address)) throw ToolError(format("No watchpoint at $%04X.", address));
        } else {
            const auto access = choice_arg(args, "access", "write", {"read", "write", "readwrite"});
            const auto type = access == "read" ? app::WatchpointType::Read
                : access == "write"            ? app::WatchpointType::Write
                                               : app::WatchpointType::ReadWrite;
            machine.add_watchpoint(address, type, args.value("label", std::string{}));
        }
    }

    std::string report;
    for (const auto& watchpoint : machine.watchpoints()) {
        report += format("$%04X %s hits=%llu %s\n", watchpoint.address, access_name(watchpoint.type),
                         static_cast<unsigned long long>(watchpoint.hits), watchpoint.label.c_str());
    }
    return ToolResult::text(report.empty() ? "No watchpoints.\n" : report);
}

ToolResult SimTools::trace(const Json& args) {
    const auto report = trace_text(session().trace(), count_arg(args, "count", 32, 256));
    return ToolResult::text(report.empty() ? "Nothing has been executed since the last reset.\n" : report);
}

ToolResult SimTools::serial(const Json& args) {
    session();
    std::string report;
    if (args.contains("input")) {
        const auto input = args.at("input").get<std::string>();
        send_serial(input);
        report = format("Typed %zu bytes. Use run to let the machine read them.\n", input.size());
    }
    const auto tail = count_arg(args, "tail", kSerialReplyLimit, kSerialLogLimit);
    report += serial_log_.empty() ? "No serial output since the last load.\n"
                                  : "Serial output:\n" + serial_tail(serial_log_, tail);
    return ToolResult::text(report);
}

ToolResult SimTools::screen(const Json& args) {
    const auto snapshot = session().vdc_snapshot();
    if (!snapshot.present) throw ToolError("The hardware config has no [VIDEO] section.");
    const auto wanted = choice_arg(args, "format", "text", {"text", "image", "both"});

    ToolResult result;
    if (wanted != "image") {
        std::string text;
        for (std::size_t row = 0; row < snapshot.rows; ++row) {
            std::string line;
            for (std::size_t column = 0; column < snapshot.columns; ++column) {
                const uint8_t code = snapshot.chars[row * snapshot.columns + column];
                line += code == 0 ? ' ' : code >= 0x20 && code < 0x7F ? static_cast<char>(code) : '?';
            }
            line.erase(line.find_last_not_of(' ') + 1);
            text += line + "\n";
        }
        text.erase(text.find_last_not_of('\n') + 1);
        result = ToolResult::text(text.empty() ? "The screen is blank." : text);
    }
    if (wanted != "text") {
        const auto framebuffer = app::render_vdc_framebuffer(snapshot, 0.0);
        if (framebuffer.width == 0 || framebuffer.height == 0) throw ToolError("The VDC has no visible picture yet.");
        result.add_png(encode_png(framebuffer));
    }
    return result;
}

ToolResult SimTools::devices(const Json&) {
    auto& machine = session();
    std::string report;

    if (const auto mapper = machine.mapper_snapshot(); mapper.present) {
        report += format("Memory mapper: %u bytes of RAM in banks of %u\n", mapper.available, mapper.bank_size);
        for (const auto& window : mapper.windows) {
            report += format("  $%04X-$%04X -> bank %u (register $%04X)\n", window.start, window.end,
                             window.selected_bank, mapper.bank_registers[window.window & 3]);
        }
    }
    if (const auto cf = machine.cf_snapshot(); cf.present) {
        if (cf.sector_count == 0) {
            report += "CompactFlash: no card\n";
        } else {
            const char* transfer = cf.transfer_mode == app::CfTransferMode::Read ? "reading"
                : cf.transfer_mode == app::CfTransferMode::Write                 ? "writing"
                                                                                 : "idle";
            report += format("CompactFlash: %u sectors, status=$%02X error=$%02X command=$%02X lba=%u, %s %zu/%zu\n",
                             cf.sector_count, cf.status, cf.error, cf.command, cf.selected_lba, transfer,
                             cf.transfer_index, cf.transfer_size);
        }
    }
    if (const auto serial = machine.serial_snapshot(); serial.present) {
        report += format("Serial: LED red=%d green=%d blue=%d, irq=%d\n", serial.led_red, serial.led_green,
                         serial.led_blue, serial.irq_asserted);
    }
    if (const auto via = machine.parallel_snapshot(); via.present) {
        report += format("Parallel: PA=$%02X (ddr $%02X) PB=$%02X (ddr $%02X) ACR=$%02X PCR=$%02X IFR=$%02X IER=$%02X "
                         "T1=$%04X%s, irq=%d\n",
                         via.port_a, via.ddr_a, via.port_b, via.ddr_b, via.acr, via.pcr, via.ifr, via.ier,
                         via.timer1_counter, via.timer1_running ? " running" : "", via.irq_asserted);
    }
    if (const auto vdc = machine.vdc_snapshot(); vdc.present) {
        report += format("VDC: display=$%04X attributes=$%04X font=$%04X cursor=$%04X update=$%04X\n",
                         vdc.display_start, vdc.attribute_start, vdc.character_start, vdc.cursor_position,
                         vdc.update_address);
    }
    const auto& cpu = machine.simulator().cpu();
    report += format("CPU: irq=%d firq=%d waiting=%d\n", cpu.irq_line_asserted(), cpu.firq_line_asserted(),
                     cpu.waiting_for_interrupt());
    report += "Memory map:\n";
    for (const auto& line : machine.memory_map()) report += "  " + line + "\n";
    return ToolResult::text(report);
}

} // namespace microlind::mcp
