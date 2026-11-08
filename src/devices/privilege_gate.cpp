#include "microlind/devices/privilege_gate.hpp"

namespace microlind::devices {

void PrivilegeGate::on_vector_fetch(const BusSignals& signals) {
    if (signals.memory_enable && signals.rw && !signals.ba && signals.bs && signals.address >= 0xFFFA) {
        privileged_ = true; // SWI/NMI/reset, either byte; IRQ/trap/SWI2/3 excluded.
    }
}

uint8_t PrivilegeGate::read(uint16_t) const {
    return privileged_ ? 0x80 : 0x00; // Lower bits deliberately unspecified.
}

bool PrivilegeGate::permit_write(uint16_t address) {
    if (!privileged_) return false;
    if (address == kLatchAddress) {
        privileged_ = false;
        return false; // The latch consumes the write, never a peripheral.
    }
    return true;
}

} // namespace microlind::devices
