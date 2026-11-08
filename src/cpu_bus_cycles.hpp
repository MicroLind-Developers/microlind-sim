#pragma once

// Private CPU helpers: BusSignals constructors for micro-op read, write and internal cycles.
// Part of the cpu_detail.hpp set; included only by src/cpu*.cpp.

#include "cpu_stack_interrupt.hpp"

namespace microlind {
namespace {

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif

BusSignals read_cycle(uint16_t address, BusCycleKind kind) {
    BusSignals signals;
    signals.rw = true;
    signals.memory_enable = true;
    signals.address = address;
    signals.data = 0xFF;
    signals.cycle_kind = kind;
    signals.ba = false;
    signals.bs = kind == BusCycleKind::VectorRead;
    signals.apply_read = true;
    signals.log_access = true;
    return signals;
}

BusSignals write_cycle(uint16_t address, uint8_t value, BusCycleKind kind) {
    BusSignals signals;
    signals.ba = false;
    signals.bs = false;
    signals.rw = false;
    signals.memory_enable = true;
    signals.address = address;
    signals.data = value;
    signals.cycle_kind = kind;
    signals.apply_write = true;
    signals.log_access = true;
    return signals;
}

BusSignals internal_cycle(uint16_t address) {
    BusSignals signals;
    signals.rw = true;
    signals.memory_enable = false;
    signals.address = address;
    signals.data = 0xFF;
    signals.cycle_kind = BusCycleKind::Internal;
    return signals;
}

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

} // namespace
} // namespace microlind
