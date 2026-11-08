#pragma once

#include <cstdint>

#include "microlind/bus.hpp"

namespace microlind::devices {

// microLind stage-3 motherboard I/O write protection.
//
// Behavioral contract, not a model of the unfinished GAL equations:
// - Writes to $F400-$F7FF are blocked unless the privilege latch is set.
// - A qualified SWI/NMI/reset vector fetch ($FFFA-$FFFF, BA=0, BS=1) sets
//   the latch. IRQ, FIRQ, trap and SWI2/SWI3 vectors do not.
// - Writing $F405 clears the latch; the write never reaches a peripheral.
// - Reading $F405 returns the latch in bit 7 (lower bits unspecified, 0).
class PrivilegeGate final : public BusPolicy {
public:
    static constexpr uint16_t kIoStart = 0xF400;
    static constexpr uint16_t kIoEnd = 0xF7FF;
    static constexpr uint16_t kLatchAddress = 0xF405;

    [[nodiscard]] Window window() const override { return {kIoStart, kIoEnd}; }
    void on_vector_fetch(const BusSignals& signals) override;
    [[nodiscard]] bool claims(uint16_t address) const override { return address == kLatchAddress; }
    [[nodiscard]] uint8_t read(uint16_t address) const override;
    bool permit_write(uint16_t address) override;

    [[nodiscard]] bool privileged() const { return privileged_; }

private:
    bool privileged_{};
};

} // namespace microlind::devices
