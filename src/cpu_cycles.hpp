#pragma once

// Private CPU helpers: Mode-dependent (6809/6309 emulation vs native) cycle counts shared by the
// micro-op engine. Native-only overrides for fixed timing live in cpu_timing.hpp.
// Part of the cpu_detail.hpp set; included only by src/cpu*.cpp.

#include "cpu_decode.hpp"

namespace microlind {
namespace {

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif

uint8_t cmp16_immediate_cycles(uint8_t prefix, const Registers& regs, CpuMode mode) {
    if (!is_native_hd6309(regs, mode)) {
        return prefix == 0x00 ? 4 : 5;
    }
    return prefix == 0x00 ? 3 : 4;
}

uint8_t cmp16_direct_cycles(uint8_t prefix, const Registers& regs, CpuMode mode) {
    if (!is_native_hd6309(regs, mode)) {
        return prefix == 0x00 ? 6 : 7;
    }
    return prefix == 0x00 ? 4 : 5;
}

uint8_t cmp16_extended_cycles(uint8_t prefix, const Registers& regs, CpuMode mode) {
    if (!is_native_hd6309(regs, mode)) {
        return prefix == 0x00 ? 7 : 8;
    }
    return prefix == 0x00 ? 5 : 6;
}

uint8_t word_load_immediate_cycles(uint8_t prefix, uint8_t opcode, const Registers& regs, CpuMode mode) {
    if (prefix == 0x00) {
        return 3;
    }
    (void)opcode;
    (void)regs;
    (void)mode;
    return 4; // LDY/LDS immediate: 4 cycles in both modes.
}

uint8_t word_direct_cycles(uint8_t prefix, const Registers& regs, CpuMode mode) {
    if (!is_native_hd6309(regs, mode)) {
        return prefix == 0x00 ? 5 : 6;
    }
    return prefix == 0x00 ? 4 : 5;
}

uint8_t word_extended_cycles(uint8_t prefix, const Registers& regs, CpuMode mode) {
    if (!is_native_hd6309(regs, mode)) {
        return prefix == 0x00 ? 6 : 7;
    }
    return prefix == 0x00 ? 5 : 6;
}

uint8_t word_indexed_base_cycles(uint8_t prefix) {
    return prefix == 0x00 ? 5 : 6;
}

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

} // namespace
} // namespace microlind
