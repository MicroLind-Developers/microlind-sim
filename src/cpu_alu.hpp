#pragma once

// Private CPU helpers: Basic helpers, condition-code flag updates and 8/16-bit ALU primitives.
// Part of the cpu_detail.hpp set; included only by src/cpu*.cpp.

#include "microlind/cpu.hpp"

#include "microlind/bus.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace microlind {
namespace {

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif

uint8_t hi(uint16_t value) { return static_cast<uint8_t>((value >> 8) & 0xFF); }
uint8_t lo(uint16_t value) { return static_cast<uint8_t>(value & 0xFF); }

int32_t sign_extend16(uint16_t value) {
    return (value & 0x8000) ? static_cast<int32_t>(value) - 0x10000 : static_cast<int32_t>(value);
}

bool is_native_hd6309(const Registers& regs, CpuMode mode) {
    return mode == CpuMode::HD6309 && (regs.md & 0x01) != 0;
}

void set_logic8_flags(Registers& regs, uint8_t value, bool clear_carry) {
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | (clear_carry ? CC_C : 0)));
    if (value == 0) {
        regs.cc |= CC_Z;
    }
    if (value & 0x80) {
        regs.cc |= CC_N;
    }
}

uint8_t add8(Registers& regs, uint8_t left, uint8_t right, uint8_t carry = 0) {
    const uint16_t sum = static_cast<uint16_t>(left) + static_cast<uint16_t>(right) + carry;
    const uint8_t result = static_cast<uint8_t>(sum & 0xFF);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C | CC_H));
    if (result & 0x80) {
        regs.cc |= CC_N;
    }
    if (result == 0) {
        regs.cc |= CC_Z;
    }
    if (((left ^ right ^ result) & 0x80) && !((left ^ right) & 0x80)) {
        regs.cc |= CC_V;
    }
    if (sum & 0x100) {
        regs.cc |= CC_C;
    }
    if ((left ^ right ^ result) & 0x10) {
        regs.cc |= CC_H;
    }
    return result;
}

uint8_t sub8(Registers& regs, uint8_t left, uint8_t right, uint8_t carry = 0) {
    const uint16_t diff = static_cast<uint16_t>(left) - static_cast<uint16_t>(right) - carry;
    const uint8_t result = static_cast<uint8_t>(diff & 0xFF);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x80) {
        regs.cc |= CC_N;
    }
    if (result == 0) {
        regs.cc |= CC_Z;
    }
    if (((left ^ right) & (left ^ result) & 0x80) != 0) {
        regs.cc |= CC_V;
    }
    if (diff & 0x100) {
        regs.cc |= CC_C;
    }
    return result;
}

uint16_t add16(Registers& regs, uint16_t left, uint16_t right) {
    const uint32_t sum = static_cast<uint32_t>(left) + static_cast<uint32_t>(right);
    const uint16_t result = static_cast<uint16_t>(sum & 0xFFFF);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) {
        regs.cc |= CC_N;
    }
    if (result == 0) {
        regs.cc |= CC_Z;
    }
    if (((left ^ right ^ result) & 0x8000) && !((left ^ right) & 0x8000)) {
        regs.cc |= CC_V;
    }
    if (sum & 0x10000) {
        regs.cc |= CC_C;
    }
    return result;
}

uint16_t sub16(Registers& regs, uint16_t left, uint16_t right) {
    const uint32_t diff = static_cast<uint32_t>(left) - static_cast<uint32_t>(right);
    const uint16_t result = static_cast<uint16_t>(diff & 0xFFFF);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) {
        regs.cc |= CC_N;
    }
    if (result == 0) {
        regs.cc |= CC_Z;
    }
    if (((left ^ right) & (left ^ result) & 0x8000) != 0) {
        regs.cc |= CC_V;
    }
    if (diff & 0x10000) {
        regs.cc |= CC_C;
    }
    return result;
}

uint16_t add16_carry(Registers& regs, uint16_t left, uint16_t right, bool carry_in) {
    const uint32_t sum = static_cast<uint32_t>(left) + static_cast<uint32_t>(right) + (carry_in ? 1u : 0u);
    const uint16_t result = static_cast<uint16_t>(sum & 0xFFFF);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) {
        regs.cc |= CC_N;
    }
    if (result == 0) {
        regs.cc |= CC_Z;
    }
    if (((left ^ right ^ result) & 0x8000) && !((left ^ right) & 0x8000)) {
        regs.cc |= CC_V;
    }
    if (sum & 0x10000) {
        regs.cc |= CC_C;
    }
    return result;
}

uint16_t sub16_carry(Registers& regs, uint16_t left, uint16_t right, bool carry_in) {
    const uint32_t diff = static_cast<uint32_t>(left) - static_cast<uint32_t>(right) - (carry_in ? 1u : 0u);
    const uint16_t result = static_cast<uint16_t>(diff & 0xFFFF);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) {
        regs.cc |= CC_N;
    }
    if (result == 0) {
        regs.cc |= CC_Z;
    }
    if (((left ^ right) & (left ^ result) & 0x8000) != 0) {
        regs.cc |= CC_V;
    }
    if (diff & 0x10000) {
        regs.cc |= CC_C;
    }
    return result;
}

void set_reg_d_value(Registers& regs, uint16_t value) {
    regs.a = hi(value);
    regs.b = lo(value);
}

void set_logic16_flags(Registers& regs, uint16_t value, bool clear_carry) {
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | (clear_carry ? CC_C : 0)));
    if (value == 0) {
        regs.cc |= CC_Z;
    }
    if (value & 0x8000) {
        regs.cc |= CC_N;
    }
}

void set_tst16_flags(Registers& regs, uint16_t value) {
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (value == 0) regs.cc |= CC_Z;
    if (value & 0x8000) regs.cc |= CC_N;
}

uint16_t neg16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>(0u - value);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) regs.cc |= CC_N;
    if (result == 0) regs.cc |= CC_Z;
    if (value == 0x8000) regs.cc |= CC_V;
    if (value != 0) regs.cc |= CC_C;
    return result;
}

uint16_t com16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>(~value);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V));
    regs.cc |= CC_C;
    if (result & 0x8000) regs.cc |= CC_N;
    if (result == 0) regs.cc |= CC_Z;
    return result;
}

uint16_t lsr16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>(value >> 1);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (value & 0x0001) regs.cc |= CC_C;
    if (result == 0) regs.cc |= CC_Z;
    return result;
}

uint16_t asr16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>((value >> 1) | (value & 0x8000));
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) regs.cc |= CC_N;
    if (result == 0) regs.cc |= CC_Z;
    if (value & 0x0001) regs.cc |= CC_C;
    return result;
}

uint16_t dec16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>(value - 1);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V));
    if (result == 0) regs.cc |= CC_Z;
    if (result & 0x8000) regs.cc |= CC_N;
    if (result == 0x7FFF) regs.cc |= CC_V;
    return result;
}

uint16_t inc16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>(value + 1);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V));
    if (result == 0) regs.cc |= CC_Z;
    if (result & 0x8000) regs.cc |= CC_N;
    if (result == 0x8000) regs.cc |= CC_V;
    return result;
}

uint16_t lsl16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>(value << 1);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) regs.cc |= CC_N;
    if (result == 0) regs.cc |= CC_Z;
    if (value & 0x8000) regs.cc |= CC_C;
    if (((result ^ (regs.cc & CC_C ? 0x8000 : 0)) & 0x8000) != 0) regs.cc |= CC_V;
    return result;
}

uint16_t rol16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>((value << 1) | ((regs.cc & CC_C) ? 1 : 0));
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) regs.cc |= CC_N;
    if (result == 0) regs.cc |= CC_Z;
    if (value & 0x8000) regs.cc |= CC_C;
    if (((result ^ (regs.cc & CC_C ? 0x8000 : 0)) & 0x8000) != 0) regs.cc |= CC_V;
    return result;
}

uint16_t ror16_unary(Registers& regs, uint16_t value) {
    const uint16_t result = static_cast<uint16_t>((value >> 1) | ((regs.cc & CC_C) ? 0x8000 : 0));
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (result & 0x8000) regs.cc |= CC_N;
    if (result == 0) regs.cc |= CC_Z;
    if (value & 0x0001) regs.cc |= CC_C;
    if (((result ^ (regs.cc & CC_C ? 0x8000 : 0)) & 0x8000) != 0) regs.cc |= CC_V;
    return result;
}

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

} // namespace
} // namespace microlind
