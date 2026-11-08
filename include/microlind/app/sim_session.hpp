#pragma once

#include <cstdint>
#include <array>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "microlind/cpu.hpp"
#include "microlind/simulator.hpp"

#include "microlind/app/hardware_config.hpp"
#include "microlind/app/image_loader.hpp"
#include "microlind/app/serial_pty.hpp"
#include "microlind/app/sim_builder.hpp"
#include "microlind/logic.hpp"

namespace microlind::devices {
class CompactFlash;
struct MapperState;
class Vdc8568;
class W65C22;
class XR88C92;
}

namespace microlind::app {

struct InstructionTraceEntry {
    uint16_t pc{};
    std::string instruction;
    uint32_t cycles{};
    uint64_t total_cycles{};
};

struct RunResult {
    uint32_t executed{};
    bool hit_breakpoint{};
    bool hit_target{};
    bool hit_watchpoint{};
    uint16_t breakpoint_address{};
    uint16_t watchpoint_address{};
    BusAccessType watchpoint_type{BusAccessType::Read};
    uint8_t watchpoint_value{};
};

struct RealtimeRunResult {
    uint64_t cycles{};
    uint32_t instructions{};
};

enum class WatchpointType {
    Read,
    Write,
    ReadWrite,
};

struct Watchpoint {
    uint16_t address{};
    WatchpointType type{WatchpointType::Read};
    bool enabled{true};
    std::string label;
    uint64_t hits{};
};

struct Breakpoint {
    uint16_t address{};
    bool enabled{true};
    std::string label;
    uint64_t hits{};
};

struct MapperWindowSnapshot {
    uint16_t start{};
    uint16_t end{};
    uint8_t window{};
    uint8_t selected_bank{};
};

struct MapperSnapshot {
    bool present{};
    uint32_t bank_size{};
    uint32_t available{};
    uint16_t bank_registers[4]{};
    uint8_t selected_banks[4]{};
    std::vector<MapperWindowSnapshot> windows;
};

enum class CfTransferMode {
    None,
    Read,
    Write,
};

struct CfSnapshot {
    bool present{};
    bool image_loaded{};
    uint16_t start{};
    uint16_t end{};
    std::filesystem::path image_path{};
    uint32_t sector_count{};
    bool read_only{};
    uint8_t error{};
    uint8_t features{};
    uint8_t sector_count_reg{};
    uint8_t sector_number{};
    uint8_t cylinder_low{};
    uint8_t cylinder_high{};
    uint8_t drive_head{};
    uint8_t status{};
    uint8_t command{};
    uint32_t selected_lba{};
    uint32_t requested_sector_count{};
    CfTransferMode transfer_mode{CfTransferMode::None};
    std::size_t transfer_size{};
    std::size_t transfer_index{};
};

struct SerialSnapshot {
    bool present{};
    uint8_t output_port{};
    bool led_red{};
    bool led_green{};
    bool led_blue{};
    bool irq_asserted{};
    std::array<std::string, 2> pty_paths;
    std::array<std::string, 2> pty_errors;
};

struct ParallelSnapshot {
    bool present{};
    uint16_t start{};
    uint16_t end{};
    uint8_t port_a{};
    uint8_t port_b{};
    uint8_t input_a{};
    uint8_t input_b{};
    uint8_t output_a{};
    uint8_t output_b{};
    uint8_t ddr_a{};
    uint8_t ddr_b{};
    uint8_t acr{};
    uint8_t pcr{};
    uint8_t ifr{};
    uint8_t ier{};
    bool irq_asserted{};
    uint16_t timer1_counter{};
    uint16_t timer1_latch{};
    bool timer1_running{};
    bool timer1_free_running{};
    bool pb7_timer_output_enabled{};
    bool pb7_timer_level{};
    bool pb7_pin_level{};
    uint64_t pb7_transition_count{};
};

struct VdcSnapshot {
    static constexpr uint8_t Columns = 80;
    static constexpr uint8_t Rows = 25;
    static constexpr std::size_t Cells = static_cast<std::size_t>(Columns) * Rows;
    static constexpr std::size_t CharacterBytes = 8192;

    bool present{};
    uint16_t start{};
    uint16_t end{};
    uint8_t selected_register{};
    uint8_t status{};
    std::array<uint8_t, 0x25> registers{};
    uint16_t display_start{};
    uint16_t attribute_start{};
    uint16_t update_address{};
    uint16_t cursor_position{};
    uint16_t character_start{};
    uint8_t columns{Columns};
    uint8_t rows{Rows};
    uint64_t frame_version{};
    std::array<uint8_t, Cells> chars{};
    std::array<uint8_t, Cells> attrs{};
    std::array<uint8_t, CharacterBytes> character_data{};
    // Packed visible scan lines and row-group colors, with VRAM stride removed.
    std::vector<uint8_t> bitmap_data;
    std::vector<uint8_t> bitmap_attrs;
};

struct LogicDecodeSnapshot {
    bool configured{};
    bool available{};
    BusDecodeMode bus_mode{BusDecodeMode::RangeMap};
    BusPhase phase{BusPhase::QLowELow};
    BusCycleKind cycle_kind{BusCycleKind::Idle};
    uint16_t address{};
    uint8_t data{0xFF};
    uint8_t mapper_bits{};
    bool rw{true};
    bool e{};
    bool q{};
    bool ba{true};
    bool bs{true};
    bool breq{true};
    bool memory_enable{true};
    bool mapper_enable{true};
    bool apply_read{};
    bool apply_write{};
    bool log_access{};
    std::filesystem::path signal_logic_path;
    std::filesystem::path memory_logic_path;
    std::filesystem::path address_logic_path;
    microlind::logic::BoardDecodeResult decoded;
    std::string error;
};

class SimSession {
public:
    explicit SimSession(CpuMode mode = CpuMode::HD6309);

    [[nodiscard]] CpuMode mode() const { return mode_; }
    void set_mode(CpuMode mode);

    bool load_rom(const std::filesystem::path& path, app::RomFormat format, uint16_t raw_base);
    bool load_hardware_config(const std::filesystem::path& path);
    bool attach_cf_image(const std::filesystem::path& path, uint32_t minimum_sectors);
    bool remove_cf_image();
    [[nodiscard]] BusDecodeMode logic_bus_mode() const;
    bool set_logic_bus_mode(BusDecodeMode mode);

    void reset();
    CpuTickResult step_instruction();
    SimulatorMicrocycleResult step_microcycle();
    using StepObserver = std::function<void()>;

    RunResult run_instructions(uint32_t count, StepObserver after_step = {});
    RunResult run_microcycles(uint32_t count, StepObserver after_step = {});
    RealtimeRunResult run_realtime_cycles(uint64_t cycle_budget, StepObserver after_step = {});
    RunResult run_until_address(uint16_t address, uint32_t max_instructions, StepObserver after_step = {});
    RunResult run_until_return(uint32_t max_instructions, StepObserver after_step = {});
    void tick_cycles(uint64_t cycles);

    [[nodiscard]] std::optional<uint16_t> step_over_target();
    [[nodiscard]] std::optional<uint16_t> return_address_from_stack();

    [[nodiscard]] uint8_t read_memory(uint16_t address);
    [[nodiscard]] uint8_t peek_memory(uint16_t address);
    void write_memory(uint16_t address, uint8_t value);

    bool inject_serial_text(std::string_view text);
    bool inject_serial_bytes(const std::vector<uint8_t>& bytes);
    bool set_serial_pty_enabled(bool channel_b, bool enabled);
    void poll_serial_ports();

    bool add_breakpoint(uint16_t address, std::string label = {});
    bool remove_breakpoint(uint16_t address);
    void clear_breakpoints() { breakpoints_.clear(); }
    [[nodiscard]] bool is_breakpoint(uint16_t address) const;
    bool set_breakpoint_enabled(uint16_t address, bool enabled);
    bool set_breakpoint_label(uint16_t address, std::string label);
    void set_breakpoints(std::vector<Breakpoint> breakpoints);
    [[nodiscard]] const std::vector<Breakpoint>& breakpoints() const { return breakpoints_; }

    bool add_watchpoint(uint16_t address, WatchpointType type, std::string label = {});
    bool remove_watchpoint(uint16_t address);
    bool remove_watchpoint(uint16_t address, WatchpointType type);
    void clear_watchpoints() { watchpoints_.clear(); }
    [[nodiscard]] bool is_watchpoint(uint16_t address, WatchpointType type) const;
    bool set_watchpoint_enabled(uint16_t address, bool enabled);
    bool set_watchpoint_label(uint16_t address, std::string label);
    void set_watchpoints(std::vector<Watchpoint> watchpoints);
    [[nodiscard]] const std::vector<Watchpoint>& watchpoints() const { return watchpoints_; }

    [[nodiscard]] const std::vector<InstructionTraceEntry>& trace() const { return trace_; }
    void clear_trace();

    [[nodiscard]] bool serial_mapped() const { return devices_.serial != nullptr; }
    // Drive selected external VIA input pins without changing pins owned by other devices.
    bool set_parallel_input_bits(bool port_a, uint8_t mask, uint8_t value);
    [[nodiscard]] SerialSnapshot serial_snapshot() const;
    [[nodiscard]] ParallelSnapshot parallel_snapshot() const;
    [[nodiscard]] VdcSnapshot vdc_snapshot() const;
    [[nodiscard]] std::vector<std::string> memory_map() const;
    [[nodiscard]] MapperSnapshot mapper_snapshot() const;
    [[nodiscard]] CfSnapshot cf_snapshot() const;
    [[nodiscard]] LogicDecodeSnapshot logic_decode_snapshot(uint16_t address, bool rw) const;
    [[nodiscard]] LogicDecodeSnapshot logic_decode_snapshot(const BusSignals& signals) const;

    [[nodiscard]] const std::vector<uint8_t>& serial_tx() const { return serial_tx_; }
    void clear_serial_tx() { serial_tx_.clear(); }

    [[nodiscard]] const std::vector<std::string>& log() const { return log_; }
    void clear_log() { log_.clear(); }
    void add_log(std::string message);

    [[nodiscard]] const Simulator& simulator() const { return sim_; }
    [[nodiscard]] Simulator& simulator() { return sim_; }

private:
    void rebuild(std::string reason);
    // Takes ownership of a freshly built machine's simulator and devices,
    // and returns its build diagnostics.
    std::vector<std::string> adopt(app::Machine machine);
    [[nodiscard]] app::MachineOptions machine_options();
    void on_serial_tx(uint8_t value, bool channel_b = false);
    void bind_serial_b();
    void record_trace(uint16_t pc, std::string instruction, CpuTickResult result);
    bool check_breakpoint(uint32_t executed, RunResult& result);
    bool check_target(uint16_t address, uint32_t executed, RunResult& result);
    bool check_watchpoints(RunResult& result);

    CpuMode mode_;
    std::optional<app::LoadedImage> image_;
    std::optional<app::HardwareConfig> hw_cfg_;
    app::DeviceHandles devices_;
    std::optional<microlind::logic::BoardLogicDevices> logic_devices_;
    std::string logic_error_;
    Simulator sim_;
    std::vector<uint8_t> serial_tx_;
    std::array<SerialPty, 2> serial_ports_;
    std::vector<Breakpoint> breakpoints_;
    std::vector<Watchpoint> watchpoints_;
    std::vector<InstructionTraceEntry> trace_;
    std::optional<uint16_t> pending_micro_trace_pc_;
    std::string pending_micro_trace_instruction_;
    uint64_t trace_cycle_base_{};
    std::vector<std::string> log_;
};

} // namespace microlind::app
