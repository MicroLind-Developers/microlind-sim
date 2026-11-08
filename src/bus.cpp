#include "microlind/bus.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <utility>

namespace microlind {

namespace {
bool ranges_overlap(uint16_t a_start, uint16_t a_end, uint16_t b_start, uint16_t b_end) {
    return a_start <= b_end && b_start <= a_end;
}

const char* select_label(BusDeviceSelect select) {
    switch (select) {
    case BusDeviceSelect::None: return "none";
    case BusDeviceSelect::Ram: return "RAM";
    case BusDeviceSelect::Rom: return "ROM";
    case BusDeviceSelect::MemoryMapper: return "memory mapper";
    case BusDeviceSelect::InterruptController: return "interrupt controller";
    case BusDeviceSelect::CompactFlash: return "CompactFlash";
    case BusDeviceSelect::Serial: return "serial";
    case BusDeviceSelect::Ps2: return "PS/2";
    case BusDeviceSelect::Parallel: return "parallel";
    case BusDeviceSelect::Video: return "video";
    case BusDeviceSelect::Sound: return "sound";
    case BusDeviceSelect::Expansion: return "expansion";
    case BusDeviceSelect::Unknown: return "unknown";
    }
    return "unknown";
}

void set_phase(BusSignals& signals, BusPhase phase) {
    signals.phase = phase;
    switch (phase) {
    case BusPhase::QHighELow:
        signals.q = true;
        signals.e = false;
        break;
    case BusPhase::QHighEHigh:
        signals.q = true;
        signals.e = true;
        break;
    case BusPhase::QLowEHigh:
        signals.q = false;
        signals.e = true;
        break;
    case BusPhase::QLowELow:
        signals.q = false;
        signals.e = false;
        break;
    }
}

BusSignals signals_from_access(const BusAccess& access) {
    BusSignals signals;
    signals.rw = access.type == BusAccessType::Read;
    signals.memory_enable = true;
    signals.address = access.address;
    signals.data = access.value;
    signals.decoded_select = access.decoded_select;
    signals.mapped_select = access.mapped_select;
    signals.cycle_kind = access.cycle_kind;
    signals.ba = false;
    signals.bs = access.cycle_kind == BusCycleKind::VectorRead;
    signals.apply_read = access.apply_read;
    signals.apply_write = access.apply_write;
    return signals;
}

// Appends to a bounded log. Trimming happens once the log reaches twice its
// limit, so the cost of erasing is spread over `limit` appends.
template <typename T, typename U>
void append_bounded(std::vector<T>& log, U&& entry, std::size_t limit) {
    log.push_back(std::forward<U>(entry));
    if (log.size() >= 2 * limit) {
        log.erase(log.begin(), log.end() - static_cast<std::ptrdiff_t>(limit));
    }
}

BusSignals idle_signals(uint16_t address, BusCycleKind cycle_kind) {
    BusSignals signals;
    signals.memory_enable = false;
    signals.address = address;
    signals.data = 0xFF;
    signals.cycle_kind = cycle_kind;
    return signals;
}

}

std::optional<BusError> Bus::map_device(uint16_t start, uint16_t end, std::unique_ptr<BusDevice> device) {
    return map_device(start, end, BusDeviceSelect::Unknown, std::move(device));
}

std::optional<BusError> Bus::map_device(
    uint16_t start,
    uint16_t end,
    BusDeviceSelect select,
    std::unique_ptr<BusDevice> device) {
    if (start > end) {
        return BusError{BusErrorType::EmptyRange, start, end};
    }

    const bool overlaps = std::any_of(devices_.begin(), devices_.end(), [&](const MappedDevice& m) {
        return ranges_overlap(start, end, m.start, m.end);
    });

    if (overlaps) {
        return BusError{BusErrorType::Overlap, start, end};
    }

    devices_.push_back(MappedDevice{start, end, select, std::move(device)});
    std::sort(devices_.begin(), devices_.end(), [](const MappedDevice& a, const MappedDevice& b) {
        if (a.start == b.start) {
            return a.end < b.end;
        }
        return a.start < b.start;
    });
    rebuild_device_index();

    return std::nullopt;
}

void Bus::rebuild_device_index() {
    std::fill(device_index_.begin(), device_index_.end(), 0);
    tick_devices_.clear();
    phase_devices_.clear();
    for (std::size_t i = 0; i < devices_.size(); ++i) {
        const MappedDevice& m = devices_[i];
        if (i < 255) {
            std::fill(
                device_index_.begin() + m.start,
                device_index_.begin() + m.end + 1,
                static_cast<uint8_t>(i + 1));
        }
        devices_[i].ticks = m.device->wants_ticks();
        if (devices_[i].ticks) tick_devices_.push_back(m.device.get());
        if (m.device->wants_phase_ticks()) phase_devices_.push_back(m.device.get());
    }
}

void Bus::set_decoder(BusDecodeMode mode, std::function<BusDecodeResult(const BusSignals&)> decoder) {
    decode_mode_ = mode;
    decoder_ = std::move(decoder);
}

namespace {

BusSignals access_signals(BusAccessType type, uint16_t address, uint8_t value, BusCycleKind cycle_kind) {
    BusSignals signals;
    signals.rw = type == BusAccessType::Read;
    signals.e = true;
    signals.q = false;
    signals.memory_enable = true;
    signals.address = address;
    signals.data = value;
    signals.cycle_kind = cycle_kind;
    signals.ba = false;
    signals.bs = cycle_kind == BusCycleKind::VectorRead;
    return signals;
}

} // namespace

Bus::MappedDevice* Bus::find_range_device(uint16_t address) {
    if (const uint8_t index = device_index_[address]; index != 0) {
        return &devices_[index - 1];
    }
    if (devices_.size() < 255) return nullptr;
    const auto it = std::find_if(devices_.begin(), devices_.end(), [&](const MappedDevice& m) {
        return m.contains(address);
    });
    return it == devices_.end() ? nullptr : &*it;
}

Bus::MappedDevice* Bus::find_selected_device(uint16_t address, BusDeviceSelect select) {
    if (MappedDevice* range = find_range_device(address); range && range->select == select) {
        return range;
    }
    const auto it = std::find_if(devices_.begin(), devices_.end(), [&](const MappedDevice& m) {
        return m.select == select && m.contains(address);
    });
    return it == devices_.end() ? nullptr : &*it;
}

void Bus::log_decode_issue(std::string message) {
    append_bounded(decode_log_, std::move(message), kDecodeLogLimit);
}

void Bus::log_phase(const BusSignals& signals) {
    append_bounded(phase_log_, signals, kPhaseLogLimit);
}

void Bus::log_access_signals(const BusSignals& signals) {
    if (!signals.log_access || !access_logging_) return;
    append_bounded(access_log_, BusAccess{
        signals.rw ? BusAccessType::Read : BusAccessType::Write,
        signals.address,
        signals.data,
        signals.decoded_select,
        signals.mapped_select,
        signals.cycle_kind,
        signals.apply_read,
        signals.apply_write}, kAccessLogLimit);
}

BusDecodeResult Bus::decode_signals(const BusSignals& signals, bool log_diagnostics) {
    if (decode_mode_ == BusDecodeMode::RangeMap || !decoder_ || !signals.memory_enable) {
        return {};
    }

    BusDecodeResult decoded = decoder_(signals);
    if (log_diagnostics && !decoded.diagnostic.empty()) {
        log_decode_issue(decoded.diagnostic);
    }
    return decoded;
}

Bus::ResolvedAccess Bus::resolve_access(
    BusAccessType type,
    uint16_t address,
    uint8_t value,
    BusCycleKind cycle_kind,
    bool log_diagnostics) {
    BusSignals signals = access_signals(type, address, value, cycle_kind);
    BusDecodeResult decoded = decode_signals(signals, log_diagnostics);

    MappedDevice* range_device = find_range_device(address);
    MappedDevice* selected_device = range_device;
    if (decode_mode_ == BusDecodeMode::Route && decoded.selected) {
        selected_device = find_selected_device(address, decoded.select);
        if (!selected_device) {
            char buffer[160];
            std::snprintf(
                buffer,
                sizeof(buffer),
                "PLD route selected %s at 0x%04X, but no mapped device matches.",
                select_label(decoded.select),
                address);
            if (log_diagnostics) {
                log_decode_issue(buffer);
            }
        }
    } else if (decode_mode_ == BusDecodeMode::Route && !decoded.selected) {
        selected_device = nullptr;
    }

    const BusDeviceSelect mapped_select = selected_device ? selected_device->select : BusDeviceSelect::None;
    if (log_diagnostics && decode_mode_ == BusDecodeMode::Validate && decoded.selected) {
        if (!range_device) {
            char buffer[160];
            std::snprintf(
                buffer,
                sizeof(buffer),
                "PLD validation selected %s at 0x%04X, but the range map is unmapped.",
                select_label(decoded.select),
                address);
            log_decode_issue(buffer);
        } else if (range_device->select != BusDeviceSelect::Unknown && range_device->select != decoded.select) {
            char buffer[192];
            std::snprintf(
                buffer,
                sizeof(buffer),
                "PLD validation selected %s at 0x%04X, but range map selected %s.",
                select_label(decoded.select),
                address,
                select_label(range_device->select));
            log_decode_issue(buffer);
        }
    }

    return ResolvedAccess{
        selected_device,
        decoded.selected ? decoded.select : BusDeviceSelect::None,
        mapped_select,
    };
}

void Bus::record_access(BusAccess access, bool decoded) {
    if (access_logging_) {
        append_bounded(access_log_, access, kAccessLogLimit);
    }
    BusSignals signals = signals_from_access(access);
    signals.decoded = decoded;
    tick_bus_cycle(signals);
}

void Bus::set_policy(std::unique_ptr<BusPolicy> policy) {
    policy_ = std::move(policy);
    policy_window_ = policy_ ? policy_->window() : BusPolicy::Window{};
}

// Performs a read or write carried by a bus cycle (the CPU's micro-op
// engine). The target is resolved exactly as read8/write8 do:
// PLD routing in route mode, range map otherwise, with decode diagnostics.
void Bus::apply_cycle_access(BusSignals& signals) {
    observe_vector_fetch(signals);
    if (!signals.apply_read && !signals.apply_write) {
        return; // a direct read8/write8 cycle: already performed
    }
    const BusAccessType type = signals.apply_write ? BusAccessType::Write : BusAccessType::Read;
    const ResolvedAccess resolved = resolve_access(type, signals.address, signals.data, signals.cycle_kind, true);
    signals.decoded_select = resolved.decoded_select;
    signals.mapped_select = resolved.mapped_select;
    // bus_cycle_count_ already includes this cycle; devices catch up to
    // its start.
    catch_up_devices(resolved.device, 1);
    if (signals.apply_read) {
        if (policy_claims(signals.address)) {
            signals.data = policy_->read(signals.address);
        } else if (resolved.device) {
            signals.data = resolved.device->device->read8(resolved.device->offset(signals.address));
        }
    }
    if (signals.apply_write && permit_write(signals.address) && resolved.device) {
        resolved.device->device->write8(resolved.device->offset(signals.address), signals.data);
    }
}

uint8_t Bus::read8(uint16_t address, BusCycleKind cycle_kind) {
    observe_vector_fetch(access_signals(BusAccessType::Read, address, 0xFF, cycle_kind));
    if (policy_claims(address)) {
        const uint8_t value = policy_->read(address);
        record_access(BusAccess{BusAccessType::Read, address, value, BusDeviceSelect::None,
            BusDeviceSelect::None, cycle_kind, false, false}, false);
        return value;
    }
    ResolvedAccess resolved = resolve_access(BusAccessType::Read, address, 0xFF, cycle_kind, true);
    if (resolved.device) {
        catch_up_devices(resolved.device);
        const uint8_t value = resolved.device->device->read8(resolved.device->offset(address));
        record_access(BusAccess{
            BusAccessType::Read,
            address,
            value,
            resolved.decoded_select,
            resolved.mapped_select,
            cycle_kind,
            false,
            false}, true);
        return value;
    }
    record_access(BusAccess{BusAccessType::Read, address, 0xFF, resolved.decoded_select, resolved.mapped_select, cycle_kind}, true);
    return 0xFF;
}

uint8_t Bus::peek8(uint16_t address) {
    if (policy_claims(address)) return policy_->read(address);
    ResolvedAccess resolved = resolve_access(BusAccessType::Read, address, 0xFF, BusCycleKind::Internal, false);
    if (resolved.device) {
        return resolved.device->device->peek8(resolved.device->offset(address));
    }
    return 0xFF;
}

void Bus::write8(uint16_t address, uint8_t value, BusCycleKind cycle_kind) {
    ResolvedAccess resolved = resolve_access(BusAccessType::Write, address, value, cycle_kind, true);
    BusAccess access{
        BusAccessType::Write,
        address,
        value,
        resolved.decoded_select,
        resolved.mapped_select,
        cycle_kind,
        false,
        false};
    // The policy sees every write, even to an unmapped address.
    const bool permitted = permit_write(address);
    if (resolved.device && permitted) {
        catch_up_devices(resolved.device);
        resolved.device->device->write8(resolved.device->offset(address), value);
    }
    record_access(access, true);
}

void Bus::tick_devices(uint32_t cycles) {
    for (BusDevice* device : tick_devices_) {
        device->tick(cycles);
    }
}

void Bus::begin_instruction_timing() {
    instruction_timing_ = true;
    instruction_start_cycle_ = bus_cycle_count_;
    delivered_cycles_ = 0;
}

void Bus::finish_instruction_timing(uint32_t instruction_cycles) {
    instruction_timing_ = false;
    if (instruction_cycles > delivered_cycles_) {
        tick_devices(static_cast<uint32_t>(instruction_cycles - delivered_cycles_));
    }
}

void Bus::catch_up_devices(const MappedDevice* accessed, uint64_t current_cycles) {
    if (!instruction_timing_ || !accessed || !accessed->ticks) return;
    const uint64_t elapsed = bus_cycle_count_ - current_cycles - instruction_start_cycle_;
    if (elapsed > delivered_cycles_) {
        tick_devices(static_cast<uint32_t>(elapsed - delivered_cycles_));
        delivered_cycles_ = elapsed;
    }
}

void Bus::tick_idle_cycles(uint32_t cycles, uint16_t idle_address, BusCycleKind cycle_kind) {
    for (uint32_t i = 0; i < cycles; ++i) {
        tick_bus_cycle(idle_signals(idle_address, cycle_kind));
    }
}

void Bus::tick_bus_cycle(BusSignals signals) {
    ++bus_cycle_count_;
    if (!detailed_bus_phases_) {
        set_phase(signals, BusPhase::QLowEHigh);
        if (signals.apply_read || signals.apply_write) {
            // Resolves (decodes) the access itself.
            apply_cycle_access(signals);
        } else {
            observe_vector_fetch(signals);
            // Direct accesses were already decoded with these exact signals.
            if (!signals.decoded) {
                const BusDecodeResult decoded = decode_signals(signals, false);
                signals.decoded_select = decoded.selected ? decoded.select : BusDeviceSelect::None;
            }
            if (signals.mapped_select == BusDeviceSelect::None && signals.memory_enable) {
                if (MappedDevice* mapped = find_range_device(signals.address)) {
                    signals.mapped_select = mapped->select;
                }
            }
        }
        last_signals_ = signals;
        log_access_signals(signals);
        return;
    }

    bool applied_cycle_access = false;
    constexpr BusPhase phases[] = {
        BusPhase::QHighELow,
        BusPhase::QHighEHigh,
        BusPhase::QLowEHigh,
        BusPhase::QLowELow,
    };

    for (const BusPhase phase : phases) {
        set_phase(signals, phase);
        // E and Q change each phase, so the PLD must be decoded per phase.
        const BusDecodeResult decoded = decode_signals(signals, false);
        signals.decoded_select = decoded.selected ? decoded.select : BusDeviceSelect::None;
        if (signals.mapped_select == BusDeviceSelect::None && signals.memory_enable) {
            if (MappedDevice* mapped = find_range_device(signals.address)) {
                signals.mapped_select = mapped->select;
            }
        }
        if (!applied_cycle_access && signals.phase == BusPhase::QLowEHigh) {
            apply_cycle_access(signals);
            applied_cycle_access = true;
        }
        last_signals_ = signals;
        log_phase(signals);
        for (BusDevice* device : phase_devices_) {
            device->tick_phase(signals);
        }
    }
    log_access_signals(signals);
}

std::vector<std::string> Bus::map_summary() const {
    std::vector<std::string> out;
    out.reserve(devices_.size());
    for (const auto& m : devices_) {
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), "0x%04X-0x%04X %s", m.start, m.end, select_label(m.select));
        out.emplace_back(buffer);
    }
    return out;
}

} // namespace microlind
