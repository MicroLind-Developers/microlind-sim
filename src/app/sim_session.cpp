#include "microlind/app/sim_session.hpp"

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <utility>

#include "microlind/app/disassembler.hpp"
#include "microlind/app/logic_validation.hpp"
#include "microlind/app/sim_builder.hpp"
#include "microlind/app/vdc_render.hpp"

#include "microlind/devices/compact_flash.hpp"
#include "microlind/devices/memory_mapper.hpp"
#include "microlind/devices/parallel.hpp"
#include "microlind/devices/serial.hpp"
#include "microlind/devices/vdc.hpp"

namespace microlind::app {

namespace {

const char* watchpoint_log_label(WatchpointType type) {
    switch (type) {
    case WatchpointType::Read: return "read";
    case WatchpointType::Write: return "write";
    case WatchpointType::ReadWrite: return "read/write";
    }
    return "unknown";
}

bool watchpoint_matches(WatchpointType configured, WatchpointType requested) {
    if (requested == WatchpointType::ReadWrite) {
        return configured == WatchpointType::ReadWrite;
    }
    return configured == WatchpointType::ReadWrite || configured == requested;
}

WatchpointType merge_watchpoint_types(WatchpointType a, WatchpointType b) {
    return a == b ? a : WatchpointType::ReadWrite;
}

class RealtimeBusScope {
public:
    explicit RealtimeBusScope(Bus& bus)
        : bus_(bus),
          detailed_bus_phases_(bus.detailed_bus_phases()),
          access_logging_(bus.access_logging()) {
        bus_.set_detailed_bus_phases(false);
        bus_.set_access_logging(false);
    }

    ~RealtimeBusScope() {
        bus_.set_detailed_bus_phases(detailed_bus_phases_);
        bus_.set_access_logging(access_logging_);
    }

    RealtimeBusScope(const RealtimeBusScope&) = delete;
    RealtimeBusScope& operator=(const RealtimeBusScope&) = delete;

private:
    Bus& bus_;
    bool detailed_bus_phases_{};
    bool access_logging_{};
};

uint8_t mapper_bits_for_address(
    const app::HardwareConfig& cfg,
    const devices::MapperState* mapper_state,
    uint16_t address) {
    if (!cfg.mapper.present || mapper_state == nullptr) return 0;

    for (std::size_t i = 0; i < cfg.mapper.windows.size(); ++i) {
        const auto& window = cfg.mapper.windows[i];
        if (window.present && window.start <= address && address <= window.end) {
            return static_cast<uint8_t>(mapper_state->bank[i] & 0x07);
        }
    }

    if (!cfg.ram.present || cfg.ram.bank_size == 0 || address < cfg.ram.start || address > cfg.ram.end) {
        return 0;
    }

    const uint32_t offset = static_cast<uint32_t>(address - cfg.ram.start);
    const std::size_t window = static_cast<std::size_t>(offset / cfg.ram.bank_size);
    if (window >= 4) return 0;
    return static_cast<uint8_t>(mapper_state->bank[window] & 0x07);
}

} // namespace

SimSession::SimSession(CpuMode mode)
    : mode_(mode),
      sim_(mode_, 1'000'000) {
    adopt(app::build_machine(mode_, nullptr, nullptr, machine_options()));
    add_log("Session ready.");
}

app::MachineOptions SimSession::machine_options() {
    return app::MachineOptions{.serial_tx = [this](uint8_t value) { on_serial_tx(value); }};
}

std::vector<std::string> SimSession::adopt(app::Machine machine) {
    sim_ = std::move(machine.sim);
    devices_ = std::move(machine.devices);
    bind_serial_b();
    return std::move(machine.diagnostics);
}

void SimSession::set_mode(CpuMode mode) {
    if (mode_ == mode) return;
    mode_ = mode;
    rebuild("Changed CPU mode.");
}

bool SimSession::load_rom(const std::filesystem::path& path, app::RomFormat format, uint16_t raw_base) {
    if (path.empty()) {
        add_log("ROM path is empty.");
        return false;
    }

    auto loaded = app::load_image(path, format, raw_base);
    if (!loaded || loaded->data.empty()) {
        add_log("Failed to load ROM: " + path.string());
        return false;
    }

    image_ = std::move(loaded);
    rebuild("Loaded ROM: " + path.string());
    return true;
}

bool SimSession::load_hardware_config(const std::filesystem::path& path) {
    if (path.empty()) {
        add_log("Hardware config path is empty.");
        return false;
    }

    std::string error;
    auto loaded = app::load_hardware_config(path, error);
    if (!loaded) {
        add_log("Config error: " + error);
        return false;
    }

    hw_cfg_ = std::move(loaded);
    rebuild("Loaded hardware config: " + path.string());
    return true;
}

bool SimSession::attach_cf_image(const std::filesystem::path& path, uint32_t minimum_sectors) {
    if (!hw_cfg_ || !hw_cfg_->cf.present) {
        add_log("No CF device is configured.");
        return false;
    }
    if (path.empty()) {
        add_log("CF image path is empty.");
        return false;
    }

    std::ifstream image_file(path, std::ios::binary);
    if (!image_file) {
        add_log("Cannot open CF image: " + path.string());
        return false;
    }

    hw_cfg_->cf.image_path = path;
    hw_cfg_->cf.sectors = minimum_sectors;
    rebuild("Attached CF image: " + path.string());
    return true;
}

bool SimSession::remove_cf_image() {
    if (!hw_cfg_ || !hw_cfg_->cf.present) {
        add_log("No CF device is configured.");
        return false;
    }

    hw_cfg_->cf.image_path.clear();
    hw_cfg_->cf.sectors = 0;
    if (devices_.cf) {
        devices_.cf->unload_disk_image();
    }
    add_log("Removed CF image.");
    return true;
}

BusDecodeMode SimSession::logic_bus_mode() const {
    if (!hw_cfg_ || !hw_cfg_->logic.present) {
        return BusDecodeMode::RangeMap;
    }
    return hw_cfg_->logic.bus_mode;
}

bool SimSession::set_logic_bus_mode(BusDecodeMode mode) {
    if (!hw_cfg_ || !hw_cfg_->logic.present) {
        add_log("No PLD logic is configured.");
        return false;
    }
    if (hw_cfg_->logic.bus_mode == mode) {
        return true;
    }
    hw_cfg_->logic.bus_mode = mode;
    rebuild("Changed PLD bus mode.");
    return true;
}

void SimSession::reset() {
    sim_.reset_from_vector();
    sim_.reset_clock();
    clear_trace();
    add_log("Reset from vector.");
}

CpuTickResult SimSession::step_instruction() {
    poll_serial_ports();
    const uint16_t pc = sim_.cpu().regs().pc;
    const auto disasm = app::disassemble(sim_.bus(), sim_.cpu(), pc);
    sim_.bus().clear_access_log();
    sim_.bus().clear_decode_log();
    CpuTickResult result = sim_.tick();
    record_trace(pc, disasm.text, result);
    for (const auto& diagnostic : sim_.bus().decode_log()) {
        add_log(diagnostic);
    }
    poll_serial_ports();
    return result;
}

SimulatorMicrocycleResult SimSession::step_microcycle() {
    poll_serial_ports();
    const uint16_t pc = sim_.cpu().regs().pc;
    const auto disasm = app::disassemble(sim_.bus(), sim_.cpu(), pc);
    sim_.bus().clear_access_log();
    sim_.bus().clear_decode_log();
    SimulatorMicrocycleResult result = sim_.tick_microcycle();
    if (result.instruction_started) {
        pending_micro_trace_pc_ = pc;
        pending_micro_trace_instruction_ = disasm.text;
    }
    if (result.instruction_complete && pending_micro_trace_pc_) {
        record_trace(*pending_micro_trace_pc_, pending_micro_trace_instruction_, result.instruction_result);
        pending_micro_trace_pc_.reset();
        pending_micro_trace_instruction_.clear();
    }
    for (const auto& diagnostic : sim_.bus().decode_log()) {
        add_log(diagnostic);
    }
    poll_serial_ports();
    return result;
}

RunResult SimSession::run_instructions(uint32_t count, StepObserver after_step) {
    RunResult result;
    for (uint32_t i = 0; i < count; ++i) {
        if (check_breakpoint(result.executed, result)) {
            return result;
        }
        step_instruction();
        ++result.executed;
        if (after_step) after_step();
        if (check_watchpoints(result)) {
            return result;
        }
        if (check_breakpoint(result.executed, result)) {
            return result;
        }
    }
    return result;
}

RunResult SimSession::run_microcycles(uint32_t count, StepObserver after_step) {
    RunResult result;
    for (uint32_t i = 0; i < count; ++i) {
        if (!sim_.has_pending_microcycles() && check_breakpoint(result.executed, result)) {
            return result;
        }

        const auto step = step_microcycle();
        ++result.executed;
        if (after_step) after_step();
        if (check_watchpoints(result)) {
            return result;
        }
        if (step.instruction_complete && check_breakpoint(result.executed, result)) {
            return result;
        }
    }
    return result;
}

RealtimeRunResult SimSession::run_realtime_cycles(uint64_t cycle_budget, StepObserver after_step) {
    poll_serial_ports();
    RealtimeRunResult result;
    if (cycle_budget == 0) return result;

    RealtimeBusScope realtime_bus(sim_.bus());
    sim_.bus().clear_access_log();
    sim_.bus().clear_decode_log();
    while (result.cycles < cycle_budget) {
        const CpuTickResult tick = sim_.tick();
        ++result.instructions;
        if ((result.instructions % 256) == 0) poll_serial_ports();
        if (after_step) after_step();
        if (tick.cycles == 0) break;
        result.cycles += tick.cycles;
    }
    sim_.bus().clear_access_log();
    sim_.bus().clear_decode_log();
    poll_serial_ports();
    return result;
}

RunResult SimSession::run_until_address(uint16_t address, uint32_t max_instructions, StepObserver after_step) {
    RunResult result;
    for (uint32_t i = 0; i < max_instructions; ++i) {
        if (check_target(address, result.executed, result)) {
            return result;
        }
        if (check_breakpoint(result.executed, result)) {
            return result;
        }
        step_instruction();
        ++result.executed;
        if (after_step) after_step();
        if (check_watchpoints(result)) {
            return result;
        }
        if (check_target(address, result.executed, result)) {
            return result;
        }
        if (check_breakpoint(result.executed, result)) {
            return result;
        }
    }
    return result;
}

RunResult SimSession::run_until_return(uint32_t max_instructions, StepObserver after_step) {
    const auto target = return_address_from_stack();
    if (!target) {
        add_log("No return address is available on S.");
        return {};
    }
    return run_until_address(*target, max_instructions, std::move(after_step));
}

void SimSession::tick_cycles(uint64_t cycles) {
    sim_.tick_clock(cycles);
}

std::optional<uint16_t> SimSession::step_over_target() {
    const uint16_t pc = sim_.cpu().regs().pc;
    const uint8_t op0 = sim_.bus().peek8(pc);
    switch (op0) {
    case 0x8D: // BSR
    case 0x9D: // JSR direct
    case 0xAD: // JSR indexed
    case 0xBD: // JSR extended
    case 0x17: { // LBSR
        const auto disasm = app::disassemble(sim_.bus(), sim_.cpu(), pc);
        return static_cast<uint16_t>(pc + std::max<uint8_t>(disasm.length, 1));
    }
    default:
        return std::nullopt;
    }
}

std::optional<uint16_t> SimSession::return_address_from_stack() {
    const uint16_t s = sim_.cpu().regs().s;
    const uint16_t high = sim_.bus().peek8(s);
    const uint16_t low = sim_.bus().peek8(static_cast<uint16_t>(s + 1));
    return static_cast<uint16_t>((high << 8) | low);
}

uint8_t SimSession::read_memory(uint16_t address) {
    return sim_.bus().read8(address);
}

uint8_t SimSession::peek_memory(uint16_t address) {
    return sim_.bus().peek8(address);
}

void SimSession::write_memory(uint16_t address, uint8_t value) {
    sim_.bus().write8(address, value);
}

bool SimSession::inject_serial_text(std::string_view text) {
    return inject_serial_bytes(std::vector<uint8_t>(text.begin(), text.end()));
}

bool SimSession::inject_serial_bytes(const std::vector<uint8_t>& bytes) {
    if (!devices_.serial) {
        add_log("No serial device is mapped.");
        return false;
    }

    for (uint8_t ch : bytes) {
        devices_.serial->inject_rx(ch);
    }
    add_log("Injected " + std::to_string(bytes.size()) + " serial byte(s).");
    return true;
}

bool SimSession::set_serial_pty_enabled(bool channel_b, bool enabled) {
    auto& port = serial_ports_[channel_b ? 1 : 0];
    const std::string label = channel_b ? "B" : "A";
    if (!enabled) {
        port.close();
        add_log("Serial " + label + " PTY disabled.");
        return true;
    }
    if (!devices_.serial) {
        add_log("No serial device is mapped.");
        return false;
    }
    if (!port.open()) {
        add_log("Serial " + label + ": " + port.error());
        return false;
    }
    add_log("Serial " + label + " PTY: " + port.path());
    return true;
}

void SimSession::poll_serial_ports() {
    if (!devices_.serial) return;
    for (std::size_t channel = 0; channel < serial_ports_.size(); ++channel) {
        auto& port = serial_ports_[channel];
        if (!port.is_open()) continue;
        port.poll([this, channel](uint8_t value) {
            if (channel == 0) devices_.serial->inject_rx(value);
            else devices_.serial->inject_rx_b(value);
        });
        if (!port.is_open()) add_log(port.error());
    }
}

SerialSnapshot SimSession::serial_snapshot() const {
    SerialSnapshot snapshot;
    for (std::size_t channel = 0; channel < serial_ports_.size(); ++channel) {
        snapshot.pty_paths[channel] = serial_ports_[channel].path();
        snapshot.pty_errors[channel] = serial_ports_[channel].error();
    }
    snapshot.present = devices_.serial != nullptr;
    if (!devices_.serial) {
        return snapshot;
    }

    const auto led = devices_.serial->rgb_led();
    snapshot.output_port = devices_.serial->output_port();
    snapshot.led_red = led.red;
    snapshot.led_green = led.green;
    snapshot.led_blue = led.blue;
    snapshot.irq_asserted = devices_.serial->irq_asserted();
    return snapshot;
}

bool SimSession::set_parallel_input_bits(bool port_a, uint8_t mask, uint8_t value) {
    if (!devices_.parallel) return false;

    const uint8_t current = port_a ? devices_.parallel->input_a() : devices_.parallel->input_b();
    const uint8_t updated = static_cast<uint8_t>((current & ~mask) | (value & mask));
    if (port_a) {
        devices_.parallel->set_port_a_input(updated);
    } else {
        devices_.parallel->set_port_b_input(updated);
    }
    return true;
}

ParallelSnapshot SimSession::parallel_snapshot() const {
    ParallelSnapshot snapshot;
    snapshot.present = devices_.parallel != nullptr;
    if (!hw_cfg_ || !hw_cfg_->parallel.present || !devices_.parallel) {
        return snapshot;
    }

    snapshot.start = hw_cfg_->parallel.start;
    snapshot.end = hw_cfg_->parallel.end;
    snapshot.input_a = devices_.parallel->input_a();
    snapshot.input_b = devices_.parallel->input_b();
    snapshot.output_a = devices_.parallel->output_a();
    snapshot.output_b = devices_.parallel->output_b();
    snapshot.ddr_a = devices_.parallel->ddr_a();
    snapshot.ddr_b = devices_.parallel->ddr_b();
    snapshot.port_a = devices_.parallel->port_a();
    snapshot.port_b = devices_.parallel->port_b();
    snapshot.acr = devices_.parallel->acr();
    snapshot.pcr = devices_.parallel->pcr();
    snapshot.ifr = devices_.parallel->ifr();
    snapshot.ier = devices_.parallel->ier();
    snapshot.irq_asserted = devices_.parallel->irq_asserted();
    snapshot.timer1_counter = devices_.parallel->timer1_counter();
    snapshot.timer1_latch = devices_.parallel->timer1_latch();
    snapshot.timer1_running = devices_.parallel->timer1_running();
    snapshot.timer1_free_running = devices_.parallel->timer1_free_running();
    snapshot.pb7_timer_output_enabled = devices_.parallel->timer1_pb7_output_enabled();
    snapshot.pb7_timer_level = devices_.parallel->timer1_pb7_level();
    snapshot.pb7_pin_level = devices_.parallel->pb7_pin_level();
    snapshot.pb7_transition_count = devices_.parallel->pb7_transition_count();
    return snapshot;
}

VdcSnapshot SimSession::vdc_snapshot() const {
    VdcSnapshot snapshot;
    snapshot.present = devices_.vdc != nullptr;
    if (!hw_cfg_ || !hw_cfg_->video.present || !devices_.vdc) {
        return snapshot;
    }

    snapshot.start = hw_cfg_->video.start;
    snapshot.end = hw_cfg_->video.end;
    snapshot.selected_register = devices_.vdc->selected_register();
    snapshot.status = devices_.vdc->status();
    snapshot.registers = devices_.vdc->registers();
    snapshot.display_start = devices_.vdc->display_start();
    snapshot.attribute_start = devices_.vdc->attribute_start();
    snapshot.update_address = devices_.vdc->update_address();
    snapshot.cursor_position = devices_.vdc->cursor_position();
    snapshot.character_start = devices_.vdc->character_start();
    snapshot.frame_version = devices_.vdc->frame_version();
    if (vdc_bitmap_enabled(snapshot)) {
        const auto geometry = vdc_frame_geometry(snapshot);
        if (geometry.error) return snapshot;
        snapshot.bitmap_data.resize(geometry.bitmap_bytes);
        snapshot.bitmap_attrs.resize(geometry.attribute_bytes);
        for (int y = 0; y < geometry.height; ++y) {
            devices_.vdc->copy_vram(static_cast<uint16_t>(snapshot.display_start + y * geometry.stride),
                std::span<uint8_t>(snapshot.bitmap_data).subspan(
                    static_cast<std::size_t>(y) * geometry.byte_columns, geometry.byte_columns));
        }
        for (int row = 0; row < geometry.row_groups && !snapshot.bitmap_attrs.empty(); ++row) {
            devices_.vdc->copy_vram(static_cast<uint16_t>(snapshot.attribute_start + row * geometry.stride),
                std::span<uint8_t>(snapshot.bitmap_attrs).subspan(
                    static_cast<std::size_t>(row) * geometry.byte_columns, geometry.byte_columns));
        }
    } else {
        snapshot.chars = devices_.vdc->display_chars();
        snapshot.attrs = devices_.vdc->display_attrs();
        snapshot.character_data = devices_.vdc->character_data();
    }
    return snapshot;
}

bool SimSession::add_breakpoint(uint16_t address, std::string label) {
    const auto it = std::find_if(breakpoints_.begin(), breakpoints_.end(), [&](const Breakpoint& breakpoint) {
        return breakpoint.address == address;
    });
    if (it != breakpoints_.end()) return false;

    breakpoints_.push_back(Breakpoint{address, true, std::move(label), 0});
    std::sort(breakpoints_.begin(), breakpoints_.end(), [](const Breakpoint& a, const Breakpoint& b) {
        return a.address < b.address;
    });

    std::ostringstream out;
    out << "Added breakpoint at 0x" << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << address << ".";
    add_log(out.str());
    return true;
}

bool SimSession::remove_breakpoint(uint16_t address) {
    const auto it = std::find_if(breakpoints_.begin(), breakpoints_.end(), [&](const Breakpoint& breakpoint) {
        return breakpoint.address == address;
    });
    if (it == breakpoints_.end()) return false;
    breakpoints_.erase(it);

    std::ostringstream out;
    out << "Removed breakpoint at 0x" << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << address << ".";
    add_log(out.str());
    return true;
}

bool SimSession::is_breakpoint(uint16_t address) const {
    return std::any_of(breakpoints_.begin(), breakpoints_.end(), [&](const Breakpoint& breakpoint) {
        return breakpoint.address == address && breakpoint.enabled;
    });
}

bool SimSession::set_breakpoint_enabled(uint16_t address, bool enabled) {
    const auto it = std::find_if(breakpoints_.begin(), breakpoints_.end(), [&](const Breakpoint& breakpoint) {
        return breakpoint.address == address;
    });
    if (it == breakpoints_.end()) return false;
    it->enabled = enabled;
    return true;
}

bool SimSession::set_breakpoint_label(uint16_t address, std::string label) {
    const auto it = std::find_if(breakpoints_.begin(), breakpoints_.end(), [&](const Breakpoint& breakpoint) {
        return breakpoint.address == address;
    });
    if (it == breakpoints_.end()) return false;
    it->label = std::move(label);
    return true;
}

void SimSession::set_breakpoints(std::vector<Breakpoint> breakpoints) {
    breakpoints_ = std::move(breakpoints);
    std::sort(breakpoints_.begin(), breakpoints_.end(), [](const Breakpoint& a, const Breakpoint& b) {
        return a.address < b.address;
    });
}

bool SimSession::add_watchpoint(uint16_t address, WatchpointType type, std::string label) {
    auto it = std::find_if(watchpoints_.begin(), watchpoints_.end(), [&](const Watchpoint& watchpoint) {
        return watchpoint.address == address;
    });

    std::ostringstream out;
    if (it != watchpoints_.end()) {
        bool changed = false;
        if (!label.empty() && it->label != label) {
            it->label = std::move(label);
            changed = true;
        }
        if (!watchpoint_matches(it->type, type)) {
            it->type = merge_watchpoint_types(it->type, type);
            changed = true;
        }
        if (!changed) return false;
        out << "Updated watchpoint at 0x" << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << address
            << " to " << watchpoint_log_label(it->type) << ".";
        add_log(out.str());
        return true;
    }

    watchpoints_.push_back(Watchpoint{address, type, true, std::move(label), 0});
    std::sort(watchpoints_.begin(), watchpoints_.end(), [](const Watchpoint& a, const Watchpoint& b) {
        return a.address < b.address;
    });

    out << "Added " << watchpoint_log_label(type) << " watchpoint at 0x" << std::uppercase << std::hex << std::setw(4)
        << std::setfill('0') << address << ".";
    add_log(out.str());
    return true;
}

bool SimSession::remove_watchpoint(uint16_t address) {
    const auto it = std::find_if(watchpoints_.begin(), watchpoints_.end(), [&](const Watchpoint& watchpoint) {
        return watchpoint.address == address;
    });
    if (it == watchpoints_.end()) return false;
    watchpoints_.erase(it);

    std::ostringstream out;
    out << "Removed watchpoint at 0x" << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << address << ".";
    add_log(out.str());
    return true;
}

bool SimSession::remove_watchpoint(uint16_t address, WatchpointType type) {
    const auto it = std::find_if(watchpoints_.begin(), watchpoints_.end(), [&](const Watchpoint& watchpoint) {
        return watchpoint.address == address;
    });
    if (it == watchpoints_.end()) return false;

    if (!watchpoint_matches(it->type, type)) return false;
    if (it->type == WatchpointType::ReadWrite && type == WatchpointType::Read) {
        it->type = WatchpointType::Write;
    } else if (it->type == WatchpointType::ReadWrite && type == WatchpointType::Write) {
        it->type = WatchpointType::Read;
    } else {
        watchpoints_.erase(it);
    }

    std::ostringstream out;
    out << "Removed " << watchpoint_log_label(type) << " watchpoint at 0x" << std::uppercase << std::hex << std::setw(4)
        << std::setfill('0') << address << ".";
    add_log(out.str());
    return true;
}

bool SimSession::is_watchpoint(uint16_t address, WatchpointType type) const {
    return std::any_of(watchpoints_.begin(), watchpoints_.end(), [&](const Watchpoint& watchpoint) {
        return watchpoint.address == address && watchpoint.enabled && watchpoint_matches(watchpoint.type, type);
    });
}

bool SimSession::set_watchpoint_enabled(uint16_t address, bool enabled) {
    const auto it = std::find_if(watchpoints_.begin(), watchpoints_.end(), [&](const Watchpoint& watchpoint) {
        return watchpoint.address == address;
    });
    if (it == watchpoints_.end()) return false;
    it->enabled = enabled;
    return true;
}

bool SimSession::set_watchpoint_label(uint16_t address, std::string label) {
    const auto it = std::find_if(watchpoints_.begin(), watchpoints_.end(), [&](const Watchpoint& watchpoint) {
        return watchpoint.address == address;
    });
    if (it == watchpoints_.end()) return false;
    it->label = std::move(label);
    return true;
}

void SimSession::set_watchpoints(std::vector<Watchpoint> watchpoints) {
    watchpoints_ = std::move(watchpoints);
    std::sort(watchpoints_.begin(), watchpoints_.end(), [](const Watchpoint& a, const Watchpoint& b) {
        return a.address < b.address;
    });
}

void SimSession::clear_trace() {
    trace_.clear();
    pending_micro_trace_pc_.reset();
    pending_micro_trace_instruction_.clear();
    trace_cycle_base_ = sim_.clock().total_cycles();
}

std::vector<std::string> SimSession::memory_map() const {
    return sim_.bus().map_summary();
}

MapperSnapshot SimSession::mapper_snapshot() const {
    MapperSnapshot snapshot;
    if (!hw_cfg_ || !hw_cfg_->mapper.present || !devices_.mapper_state) return snapshot;

    snapshot.present = true;
    snapshot.bank_size = hw_cfg_->ram.bank_size;
    snapshot.available = hw_cfg_->ram.available;
    for (int i = 0; i < 4; ++i) {
        snapshot.bank_registers[i] = hw_cfg_->mapper.bank_reg[i];
        snapshot.selected_banks[i] = devices_.mapper_state->bank[i];
    }

    for (std::size_t i = 0; i < hw_cfg_->mapper.windows.size(); ++i) {
        const auto& window = hw_cfg_->mapper.windows[i];
        if (!window.present || window.start > window.end) continue;
        snapshot.windows.push_back(MapperWindowSnapshot{
            window.start,
            window.end,
            static_cast<uint8_t>(i),
            devices_.mapper_state->bank[i],
        });
    }
    if (!snapshot.windows.empty()) return snapshot;

    if (hw_cfg_->ram.present && hw_cfg_->ram.bank_size > 0) {
        const uint32_t ram_size = static_cast<uint32_t>(hw_cfg_->ram.end - hw_cfg_->ram.start + 1);
        const uint32_t window_count = (ram_size + hw_cfg_->ram.bank_size - 1) / hw_cfg_->ram.bank_size;
        for (uint32_t i = 0; i < window_count && i < 4; ++i) {
            const uint32_t start = static_cast<uint32_t>(hw_cfg_->ram.start) + i * hw_cfg_->ram.bank_size;
            const uint32_t end = std::min<uint32_t>(start + hw_cfg_->ram.bank_size - 1, hw_cfg_->ram.end);
            snapshot.windows.push_back(MapperWindowSnapshot{
                static_cast<uint16_t>(start),
                static_cast<uint16_t>(end),
                static_cast<uint8_t>(i),
                devices_.mapper_state->bank[i],
            });
        }
        if (hw_cfg_->mapper.bank_reg[3] != 0 && hw_cfg_->ram.bank_size == 0x4000 &&
            (hw_cfg_->ram.start > 0xC000 || hw_cfg_->ram.end < 0xDFFF)) {
            snapshot.windows.push_back(MapperWindowSnapshot{0xC000, 0xDFFF, 3, devices_.mapper_state->bank[3]});
        }
    }

    return snapshot;
}

CfSnapshot SimSession::cf_snapshot() const {
    CfSnapshot snapshot;
    if (!hw_cfg_ || !hw_cfg_->cf.present || !devices_.cf) return snapshot;

    const auto device = devices_.cf->snapshot();
    snapshot.present = true;
    snapshot.image_loaded = device.image_loaded;
    snapshot.start = hw_cfg_->cf.start;
    snapshot.end = hw_cfg_->cf.end;
    snapshot.image_path = device.image_path;
    snapshot.sector_count = device.sector_count;
    snapshot.read_only = device.read_only;
    snapshot.error = device.error;
    snapshot.features = device.features;
    snapshot.sector_count_reg = device.sector_count_reg;
    snapshot.sector_number = device.sector_number;
    snapshot.cylinder_low = device.cylinder_low;
    snapshot.cylinder_high = device.cylinder_high;
    snapshot.drive_head = device.drive_head;
    snapshot.status = device.status;
    snapshot.command = device.command;
    snapshot.selected_lba = device.selected_lba;
    snapshot.requested_sector_count = device.requested_sector_count;
    switch (device.transfer_mode) {
    case devices::CompactFlash::TransferMode::Read:
        snapshot.transfer_mode = CfTransferMode::Read;
        break;
    case devices::CompactFlash::TransferMode::Write:
        snapshot.transfer_mode = CfTransferMode::Write;
        break;
    case devices::CompactFlash::TransferMode::None:
        snapshot.transfer_mode = CfTransferMode::None;
        break;
    }
    snapshot.transfer_size = device.transfer_size;
    snapshot.transfer_index = device.transfer_index;
    return snapshot;
}

LogicDecodeSnapshot SimSession::logic_decode_snapshot(uint16_t address, bool rw) const {
    BusSignals signals;
    signals.address = address;
    signals.rw = rw;
    signals.e = true;
    signals.q = false;
    signals.memory_enable = true;
    signals.mapper_enable = true;
    signals.data = 0xFF;
    return logic_decode_snapshot(signals);
}

LogicDecodeSnapshot SimSession::logic_decode_snapshot(const BusSignals& signals) const {
    LogicDecodeSnapshot snapshot;
    snapshot.phase = signals.phase;
    snapshot.cycle_kind = signals.cycle_kind;
    snapshot.address = signals.address;
    snapshot.data = signals.data;
    snapshot.rw = signals.rw;
    snapshot.e = signals.e;
    snapshot.q = signals.q;
    snapshot.ba = signals.ba;
    snapshot.bs = signals.bs;
    snapshot.breq = signals.breq;
    snapshot.memory_enable = signals.memory_enable;
    snapshot.mapper_enable = signals.mapper_enable;
    snapshot.apply_read = signals.apply_read;
    snapshot.apply_write = signals.apply_write;
    snapshot.log_access = signals.log_access;

    if (!hw_cfg_ || !hw_cfg_->logic.present) {
        snapshot.error = "No [PLD_LOGIC] section is configured.";
        return snapshot;
    }

    snapshot.configured = true;
    snapshot.bus_mode = hw_cfg_->logic.bus_mode;
    snapshot.signal_logic_path = hw_cfg_->logic.signal_logic_path;
    snapshot.memory_logic_path = hw_cfg_->logic.memory_logic_path;
    snapshot.address_logic_path = hw_cfg_->logic.address_logic_path;

    if (!logic_devices_) {
        snapshot.error = logic_error_.empty() ? "PLD logic is not loaded." : logic_error_;
        return snapshot;
    }

    snapshot.available = true;
    snapshot.mapper_bits = mapper_bits_for_address(*hw_cfg_, devices_.mapper_state.get(), signals.address);
    snapshot.decoded = microlind::logic::decode_board_logic(*logic_devices_, microlind::logic::BoardSignals{
        .address = signals.address,
        .mapper_bits = snapshot.mapper_bits,
        .rw = signals.rw,
        .e = signals.e,
        .q = signals.q,
        .ba = signals.ba,
        .bs = signals.bs,
        .breq = signals.breq,
        .memory_enable = signals.memory_enable,
        .mapper_enable = signals.mapper_enable,
    });
    return snapshot;
}

void SimSession::add_log(std::string message) {
    log_.push_back(std::move(message));
    if (log_.size() > 256) {
        log_.erase(log_.begin());
    }
}

void SimSession::rebuild(std::string reason) {
    logic_devices_.reset();
    logic_error_.clear();
    if (hw_cfg_ && hw_cfg_->logic.present) {
        if (auto devices = app::load_board_logic_devices(hw_cfg_->logic, logic_error_)) {
            logic_devices_ = std::move(devices);
        }
    }
    const auto diagnostics = adopt(app::build_machine(
        mode_, image_ ? &*image_ : nullptr, hw_cfg_ ? &*hw_cfg_ : nullptr, machine_options()));
    if (!devices_.serial) {
        for (auto& port : serial_ports_) port.close();
    }
    for (const auto& diagnostic : diagnostics) {
        add_log(diagnostic);
    }
    add_log(std::move(reason));
}

void SimSession::bind_serial_b() {
    if (devices_.serial) {
        devices_.serial->set_tx_b_callback([this](uint8_t value) { on_serial_tx(value, true); });
    }
}

void SimSession::on_serial_tx(uint8_t value, bool channel_b) {
    auto& port = serial_ports_[channel_b ? 1 : 0];
    const bool was_open = port.is_open();
    port.transmit(value);
    if (was_open && !port.is_open()) add_log(port.error());
    if (channel_b) return;
    serial_tx_.push_back(value);
    if (serial_tx_.size() > 8192) {
        serial_tx_.erase(
            serial_tx_.begin(),
            serial_tx_.begin() + static_cast<std::ptrdiff_t>(serial_tx_.size() - 8192));
    }
}

void SimSession::record_trace(uint16_t pc, std::string instruction, CpuTickResult result) {
    trace_.push_back(InstructionTraceEntry{
        pc,
        std::move(instruction),
        result.cycles,
        sim_.clock().total_cycles() - trace_cycle_base_,
    });
    if (trace_.size() > 256) {
        trace_.erase(trace_.begin());
    }
}

bool SimSession::check_breakpoint(uint32_t executed, RunResult& result) {
    const uint16_t pc = sim_.cpu().regs().pc;
    const auto it = std::find_if(breakpoints_.begin(), breakpoints_.end(), [&](const Breakpoint& breakpoint) {
        return breakpoint.address == pc && breakpoint.enabled;
    });
    if (it == breakpoints_.end()) return false;

    ++it->hits;
    result.executed = executed;
    result.hit_breakpoint = true;
    result.breakpoint_address = pc;

    std::ostringstream out;
    out << "Hit breakpoint at 0x" << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << pc << ".";
    add_log(out.str());
    return true;
}

bool SimSession::check_target(uint16_t address, uint32_t executed, RunResult& result) {
    const uint16_t pc = sim_.cpu().regs().pc;
    if (pc != address) return false;

    result.executed = executed;
    result.hit_target = true;

    std::ostringstream out;
    out << "Reached 0x" << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << address << ".";
    add_log(out.str());
    return true;
}

bool SimSession::check_watchpoints(RunResult& result) {
    if (watchpoints_.empty()) return false;

    for (const auto& access : sim_.bus().access_log()) {
        const WatchpointType type = access.type == BusAccessType::Read ? WatchpointType::Read : WatchpointType::Write;
        const auto it = std::find_if(watchpoints_.begin(), watchpoints_.end(), [&](const Watchpoint& watchpoint) {
            return watchpoint.address == access.address && watchpoint.enabled && watchpoint_matches(watchpoint.type, type);
        });
        if (it == watchpoints_.end()) continue;

        ++it->hits;
        result.hit_watchpoint = true;
        result.watchpoint_address = access.address;
        result.watchpoint_type = access.type;
        result.watchpoint_value = access.value;

        std::ostringstream out;
        out << "Hit " << watchpoint_log_label(type) << " watchpoint at 0x" << std::uppercase << std::hex << std::setw(4)
            << std::setfill('0') << access.address << " value 0x" << std::setw(2) << static_cast<int>(access.value)
            << ".";
        add_log(out.str());
        return true;
    }

    return false;
}

} // namespace microlind::app
