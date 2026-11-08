#include "microlind/simulator.hpp"

#include <cstddef>

#include "microlind/devices/memory.hpp"

namespace microlind {

Simulator::Simulator(CpuMode mode, uint64_t clock_hz) : cpu_(mode), clock_(clock_hz) {}

std::optional<BusError> Simulator::map_device(uint16_t start, uint16_t end, std::unique_ptr<BusDevice> device) {
    return bus_.map_device(start, end, std::move(device));
}

std::optional<BusError> Simulator::map_device(
    uint16_t start,
    uint16_t end,
    BusDeviceSelect select,
    std::unique_ptr<BusDevice> device) {
    return bus_.map_device(start, end, select, std::move(device));
}

CpuTickResult Simulator::tick() {
    // One whole instruction (or the rest of one being micro-stepped). Device
    // time is delivered in one batch, except that an access to a ticking
    // device first catches all of them up to that cycle, so devices see the
    // same time as when micro-stepping.
    const uint64_t bus_cycles_before = bus_.bus_cycle_count();
    bus_.begin_instruction_timing();
    const CpuTickResult result = cpu_.tick(bus_);
    if (bus_.bus_cycle_count() == bus_cycles_before) {
        // SYNC/CWAI waiting for an interrupt: one idle cycle.
        bus_.tick_idle_cycles(1, cpu_.regs().pc, BusCycleKind::Internal);
    }
    // Only the cycles emitted here: an instruction that was being
    // micro-stepped already delivered its earlier cycles.
    const auto emitted = static_cast<uint32_t>(bus_.bus_cycle_count() - bus_cycles_before);
    clock_.advance_cycles(emitted);
    bus_.finish_instruction_timing(emitted);
    return result;
}

SimulatorMicrocycleResult Simulator::emit_cpu_microcycle() {
    BusSignals signals;
    CpuMicrocycleStatus prepared;
    if (!cpu_.prepare_microcycle(bus_, signals, prepared)) {
        return {};
    }

    bus_.tick_bus_cycle(signals);
    clock_.advance_cycles(1);
    bus_.tick_devices(1);

    const CpuMicrocycleStatus completed = cpu_.complete_microcycle(bus_.last_signals());
    return SimulatorMicrocycleResult{
        true,
        prepared.instruction_started,
        completed.instruction_complete,
        completed.instruction_result,
        bus_.last_signals(),
        completed.pending_bus_cycles,
    };
}

SimulatorMicrocycleResult Simulator::emit_cpu_wait_microcycle() {
    BusSignals signals;
    signals.address = cpu_.regs().pc;
    signals.cycle_kind = BusCycleKind::Internal;
    bus_.tick_bus_cycle(signals);
    clock_.advance_cycles(1);
    bus_.tick_devices(1);
    return SimulatorMicrocycleResult{
        true,
        false,
        false,
        CpuTickResult{1},
        bus_.last_signals(),
        0,
    };
}

SimulatorMicrocycleResult Simulator::tick_microcycle() {
    const SimulatorMicrocycleResult micro = emit_cpu_microcycle();
    if (micro.emitted) {
        return micro;
    }
    // SYNC/CWAI waiting for an interrupt.
    return emit_cpu_wait_microcycle();
}

void Simulator::run_cycles(uint64_t count) {
    for (uint64_t i = 0; i < count; ++i) {
        tick();
    }
}

void Simulator::tick_clock(uint64_t cycles) {
    bus_.tick_devices(static_cast<uint32_t>(cycles));
    bus_.tick_idle_cycles(static_cast<uint32_t>(cycles), cpu_.regs().pc);
    clock_.advance_cycles(cycles);
}

void Simulator::reset_from_vector() {
    cpu_.discard_micro_ops();
    cpu_.reset();
    const uint8_t hi = bus_.read8(0xFFFE, BusCycleKind::VectorRead);
    const uint8_t lo = bus_.read8(0xFFFF, BusCycleKind::VectorRead);
    cpu_.set_pc(static_cast<uint16_t>((hi << 8) | lo));
}

void Simulator::reset_clock() {
    clock_.reset();
}

bool default_memory_map(
    Simulator& sim,
    std::size_t ram_size,
    uint16_t rom_start,
    const std::vector<uint8_t>* rom_image) {
    auto ram = std::make_unique<devices::Memory>(ram_size, true);
    const uint16_t ram_end = static_cast<uint16_t>((ram_size - 1) & 0xFFFF);
    if (auto err = sim.map_device(0x0000, ram_end, BusDeviceSelect::Ram, std::move(ram))) {
        return false;
    }

    if (rom_image) {
        auto rom = std::make_unique<devices::Memory>(rom_image->size(), false);
        rom->load(0, *rom_image);
        const uint16_t end = static_cast<uint16_t>(rom_start + static_cast<uint16_t>(rom_image->size() - 1));
        if (auto err = sim.map_device(rom_start, end, BusDeviceSelect::Rom, std::move(rom))) {
            (void)err;
            return false;
        }
    }

    return true;
}

} // namespace microlind
