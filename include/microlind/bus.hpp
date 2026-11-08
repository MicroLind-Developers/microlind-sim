#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace microlind {

enum class BusPhase {
    QHighELow,
    QHighEHigh,
    QLowEHigh,
    QLowELow,
};

enum class BusDeviceSelect {
    None,
    Ram,
    Rom,
    MemoryMapper,
    InterruptController,
    CompactFlash,
    Serial,
    Ps2,
    Parallel,
    Video,
    Sound,
    Expansion,
    Unknown,
};

enum class BusDecodeMode {
    RangeMap,
    Validate,
    Route,
};

enum class BusCycleKind {
    Idle,
    OpcodeFetch,
    OperandRead,
    OperandWrite,
    StackRead,
    StackWrite,
    VectorRead,
    Internal,
};

struct BusSignals {
    BusPhase phase{BusPhase::QLowELow};
    bool e{};
    bool q{};
    bool ba{true};
    bool bs{true};
    bool breq{true};
    bool rw{true};
    bool memory_enable{};
    bool mapper_enable{true};
    uint16_t address{};
    uint8_t data{0xFF};
    BusDeviceSelect decoded_select{BusDeviceSelect::None};
    BusDeviceSelect mapped_select{BusDeviceSelect::None};
    BusCycleKind cycle_kind{BusCycleKind::Idle};
    bool apply_read{};
    bool apply_write{};
    bool log_access{};
    // True when decoded_select already holds the decoder result for these
    // signals (E high, Q low), so the bus need not decode them again.
    bool decoded{};
};

struct BusDecodeResult {
    BusDeviceSelect select{BusDeviceSelect::None};
    bool selected{};
    std::string diagnostic;
};

class BusDevice {
public:
    virtual ~BusDevice() = default;
    virtual uint8_t read8(uint16_t offset) = 0;
    virtual uint8_t peek8(uint16_t offset) { return read8(offset); }
    virtual void write8(uint16_t offset, uint8_t value) = 0;
    virtual void tick(uint32_t /*cycles*/) {}
    virtual void tick_phase(const BusSignals& /*signals*/) {}
    // Checked once when the device is mapped. Devices that never use
    // tick() or tick_phase() return false to stay off the per-cycle paths.
    [[nodiscard]] virtual bool wants_ticks() const { return true; }
    [[nodiscard]] virtual bool wants_phase_ticks() const { return true; }
};

// Board-level bus rules layered over decode and routing, such as write
// protection or a status latch. The bus consults the policy only for
// addresses inside window(), plus every vector-fetch cycle.
class BusPolicy {
public:
    struct Window {
        uint16_t start{};
        uint16_t end{};
    };

    virtual ~BusPolicy() = default;
    [[nodiscard]] virtual Window window() const = 0;
    // Each executed bus cycle whose cycle_kind is VectorRead.
    virtual void on_vector_fetch(const BusSignals& /*signals*/) {}
    // True if the policy itself is the target at this address: it answers
    // reads with read(), and writes never reach a device.
    [[nodiscard]] virtual bool claims(uint16_t /*address*/) const { return false; }
    [[nodiscard]] virtual uint8_t read(uint16_t /*address*/) const { return 0xFF; }
    // Called once per committed write in the window. False blocks the write.
    virtual bool permit_write(uint16_t /*address*/) { return true; }
};

enum class BusErrorType {
    EmptyRange,
    Overlap,
};

struct BusError {
    BusErrorType type;
    uint16_t start;
    uint16_t end;
};

enum class BusAccessType {
    Read,
    Write,
};

struct BusAccess {
    BusAccessType type;
    uint16_t address{};
    uint8_t value{};
    BusDeviceSelect decoded_select{BusDeviceSelect::None};
    BusDeviceSelect mapped_select{BusDeviceSelect::None};
    BusCycleKind cycle_kind{BusCycleKind::OperandRead};
    bool apply_read{};
    bool apply_write{};
};

class Bus {
public:
    Bus() = default;

    // Installs (or, with nullptr, removes) the board bus policy. Generic
    // CPU/flat-memory buses have none.
    void set_policy(std::unique_ptr<BusPolicy> policy);
    [[nodiscard]] BusPolicy* policy() { return policy_.get(); }
    [[nodiscard]] const BusPolicy* policy() const { return policy_.get(); }

    std::optional<BusError> map_device(uint16_t start, uint16_t end, std::unique_ptr<BusDevice> device);
    std::optional<BusError> map_device(
        uint16_t start,
        uint16_t end,
        BusDeviceSelect select,
        std::unique_ptr<BusDevice> device);

    void set_decoder(BusDecodeMode mode, std::function<BusDecodeResult(const BusSignals&)> decoder);
    [[nodiscard]] BusDecodeMode decode_mode() const { return decode_mode_; }

    uint8_t read8(uint16_t address, BusCycleKind cycle_kind = BusCycleKind::OperandRead);
    uint8_t peek8(uint16_t address);
    void write8(uint16_t address, uint8_t value, BusCycleKind cycle_kind = BusCycleKind::OperandWrite);
    void tick_devices(uint32_t cycles);
    // Instruction-level timing for Simulator::tick(). Between begin and
    // finish, an access to a ticking device first advances all ticking
    // devices to that bus cycle, so devices observe the same time as when
    // the instruction is micro-stepped. finish delivers the rest.
    void begin_instruction_timing();
    void finish_instruction_timing(uint32_t instruction_cycles);
    void tick_idle_cycles(
        uint32_t cycles,
        uint16_t idle_address,
        BusCycleKind cycle_kind = BusCycleKind::Idle);
    void tick_bus_cycle(BusSignals signals);
    [[nodiscard]] uint64_t bus_cycle_count() const { return bus_cycle_count_; }
    void set_detailed_bus_phases(bool enabled) { detailed_bus_phases_ = enabled; }
    [[nodiscard]] bool detailed_bus_phases() const { return detailed_bus_phases_; }
    void set_access_logging(bool enabled) { access_logging_ = enabled; }
    [[nodiscard]] bool access_logging() const { return access_logging_; }

    std::vector<std::string> map_summary() const;
    void clear_access_log() { access_log_.clear(); }
    [[nodiscard]] const std::vector<BusAccess>& access_log() const { return access_log_; }
    void clear_decode_log() { decode_log_.clear(); }
    [[nodiscard]] const std::vector<std::string>& decode_log() const { return decode_log_; }
    void clear_phase_log() { phase_log_.clear(); }
    [[nodiscard]] const std::vector<BusSignals>& phase_log() const { return phase_log_; }
    [[nodiscard]] const BusSignals& last_signals() const { return last_signals_; }

private:
    struct MappedDevice {
        uint16_t start{};
        uint16_t end{};
        BusDeviceSelect select{BusDeviceSelect::Unknown};
        std::unique_ptr<BusDevice> device;
        bool ticks{};

        [[nodiscard]] bool contains(uint16_t address) const {
            return address >= start && address <= end;
        }

        [[nodiscard]] uint16_t offset(uint16_t address) const {
            return static_cast<uint16_t>(address - start);
        }
    };

    struct ResolvedAccess {
        MappedDevice* device{};
        BusDeviceSelect decoded_select{BusDeviceSelect::None};
        BusDeviceSelect mapped_select{BusDeviceSelect::None};
    };

    MappedDevice* find_range_device(uint16_t address);
    MappedDevice* find_selected_device(uint16_t address, BusDeviceSelect select);
    BusDecodeResult decode_signals(const BusSignals& signals, bool log_diagnostics);
    ResolvedAccess resolve_access(
        BusAccessType type,
        uint16_t address,
        uint8_t value,
        BusCycleKind cycle_kind,
        bool log_diagnostics);
    void record_access(BusAccess access, bool decoded);
    void rebuild_device_index();
    void log_phase(const BusSignals& signals);
    void log_access_signals(const BusSignals& signals);
    // current_cycles: cycles already counted that the access is part of.
    void catch_up_devices(const MappedDevice* accessed, uint64_t current_cycles = 0);
    [[nodiscard]] bool in_policy_window(uint16_t address) const {
        return policy_ && address >= policy_window_.start && address <= policy_window_.end;
    }
    [[nodiscard]] bool policy_claims(uint16_t address) const {
        return in_policy_window(address) && policy_->claims(address);
    }
    void observe_vector_fetch(const BusSignals& signals) {
        if (policy_ && signals.cycle_kind == BusCycleKind::VectorRead) policy_->on_vector_fetch(signals);
    }
    bool permit_write(uint16_t address) {
        return !in_policy_window(address) || policy_->permit_write(address);
    }
    void apply_cycle_access(BusSignals& signals);
    void log_decode_issue(std::string message);

    // Logs are trimmed in chunks so appending stays amortized O(1); each
    // keeps at least its limit of most recent entries.
    static constexpr std::size_t kPhaseLogLimit = 1024;
    static constexpr std::size_t kDecodeLogLimit = 256;
    // Large enough to hold every access of one maximal TFM (2 x 65535) so
    // per-instruction watchpoint checks never miss a hit.
    static constexpr std::size_t kAccessLogLimit = 1u << 18;

    std::vector<MappedDevice> devices_{};
    // address -> index into devices_ + 1 (0 = unmapped).
    std::vector<uint8_t> device_index_ = std::vector<uint8_t>(0x10000, 0);
    std::vector<BusDevice*> tick_devices_{};
    std::vector<BusDevice*> phase_devices_{};
    std::vector<BusAccess> access_log_{};
    std::vector<std::string> decode_log_{};
    std::vector<BusSignals> phase_log_{};
    BusSignals last_signals_{};
    uint64_t bus_cycle_count_{};
    bool instruction_timing_{};
    uint64_t instruction_start_cycle_{};
    uint64_t delivered_cycles_{};
    std::unique_ptr<BusPolicy> policy_;
    BusPolicy::Window policy_window_{};
    bool detailed_bus_phases_{true};
    bool access_logging_{true};
    BusDecodeMode decode_mode_{BusDecodeMode::RangeMap};
    std::function<BusDecodeResult(const BusSignals&)> decoder_;
};

} // namespace microlind
