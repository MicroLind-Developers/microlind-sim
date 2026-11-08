#pragma once

// Private CPU helpers: Opcode classification, operand and indexed-addressing decode, and the
// DIV/TFM/bit-transfer helpers used by both execution engines.
// Part of the cpu_detail.hpp set; included only by src/cpu*.cpp.

#include "cpu_alu.hpp"

namespace microlind {
namespace {

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif

bool is_alu8_immediate_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x80:
    case 0x81:
    case 0x82:
    case 0x84:
    case 0x85:
    case 0x88:
    case 0x89:
    case 0x8A:
    case 0x8B:
    case 0xC0:
    case 0xC1:
    case 0xC2:
    case 0xC4:
    case 0xC5:
    case 0xC8:
    case 0xC9:
    case 0xCA:
    case 0xCB:
        return true;
    default:
        return false;
    }
}

bool is_alu8_direct_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x90:
    case 0x91:
    case 0x92:
    case 0x94:
    case 0x95:
    case 0x98:
    case 0x99:
    case 0x9A:
    case 0x9B:
    case 0xD0:
    case 0xD1:
    case 0xD2:
    case 0xD4:
    case 0xD5:
    case 0xD8:
    case 0xD9:
    case 0xDA:
    case 0xDB:
        return true;
    default:
        return false;
    }
}

bool is_alu8_extended_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0xB0:
    case 0xB1:
    case 0xB2:
    case 0xB4:
    case 0xB5:
    case 0xB8:
    case 0xB9:
    case 0xBA:
    case 0xBB:
    case 0xF0:
    case 0xF1:
    case 0xF2:
    case 0xF4:
    case 0xF5:
    case 0xF8:
    case 0xF9:
    case 0xFA:
    case 0xFB:
        return true;
    default:
        return false;
    }
}

bool is_alu16_immediate_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x83:
    case 0xC3:
        return true;
    default:
        return false;
    }
}

bool is_alu16_direct_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x93:
    case 0xD3:
        return true;
    default:
        return false;
    }
}

bool is_alu16_extended_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0xB3:
    case 0xF3:
        return true;
    default:
        return false;
    }
}

bool is_alu16_indexed_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0xA3:
    case 0xE3:
        return true;
    default:
        return false;
    }
}

bool is_hd6309_d_alu_opcode(uint8_t opcode) {
    switch (opcode & 0x8F) {
    case 0x82:
    case 0x84:
    case 0x85:
    case 0x88:
    case 0x89:
    case 0x8A:
        return true;
    default:
        return false;
    }
}

bool is_hd6309_d_alu_immediate_opcode(uint8_t opcode) {
    return (opcode & 0xF0) == 0x80 && is_hd6309_d_alu_opcode(opcode);
}

bool is_hd6309_d_alu_direct_opcode(uint8_t opcode) {
    return (opcode & 0xF0) == 0x90 && is_hd6309_d_alu_opcode(opcode);
}

bool is_hd6309_d_alu_indexed_opcode(uint8_t opcode) {
    return (opcode & 0xF0) == 0xA0 && is_hd6309_d_alu_opcode(opcode);
}

bool is_hd6309_d_alu_extended_opcode(uint8_t opcode) {
    return (opcode & 0xF0) == 0xB0 && is_hd6309_d_alu_opcode(opcode);
}

bool is_cmp16_indexed_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        return opcode == 0xAC;
    case 0x11:
        switch (opcode) {
        case 0xA3:
        case 0xAC:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool register_code_is_16bit(uint8_t code) {
    return (code & 0x0F) <= 0x07;
}

bool is_memory_unary_direct_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x00:
    case 0x03:
    case 0x04:
    case 0x06:
    case 0x07:
    case 0x08:
    case 0x09:
    case 0x0A:
    case 0x0C:
    case 0x0D:
    case 0x0F:
        return true;
    default:
        return false;
    }
}

bool is_memory_unary_extended_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x70:
    case 0x73:
    case 0x74:
    case 0x76:
    case 0x77:
    case 0x78:
    case 0x79:
    case 0x7A:
    case 0x7C:
    case 0x7D:
    case 0x7F:
        return true;
    default:
        return false;
    }
}

bool is_memory_unary_indexed_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x60:
    case 0x63:
    case 0x64:
    case 0x66:
    case 0x67:
    case 0x68:
    case 0x69:
    case 0x6A:
    case 0x6C:
    case 0x6D:
    case 0x6F:
        return true;
    default:
        return false;
    }
}

bool is_immediate_memory_direct_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x01:
    case 0x02:
    case 0x05:
    case 0x0B:
        return true;
    default:
        return false;
    }
}

bool is_immediate_memory_indexed_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x61:
    case 0x62:
    case 0x65:
    case 0x6B:
        return true;
    default:
        return false;
    }
}

bool is_immediate_memory_extended_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x71:
    case 0x72:
    case 0x75:
    case 0x7B:
        return true;
    default:
        return false;
    }
}

bool immediate_memory_writes(uint8_t opcode) {
    return (opcode & 0x0F) != 0x0B;
}

uint8_t apply_immediate_memory_value(uint8_t opcode, uint8_t value, uint8_t mask) {
    switch (opcode & 0x0F) {
    case 0x01:
        return static_cast<uint8_t>(value | mask);
    case 0x02:
    case 0x0B:
        return static_cast<uint8_t>(value & mask);
    case 0x05:
        return static_cast<uint8_t>(value ^ mask);
    default:
        return value;
    }
}

bool is_bit_transfer_opcode(uint8_t opcode) {
    return opcode >= 0x30 && opcode <= 0x37;
}

bool bit_transfer_postbyte_is_valid(uint8_t post) {
    return ((post >> 6) & 0x03) != 0x03;
}

bool bit_transfer_writes_memory(uint8_t opcode) {
    return opcode != 0x36;
}

uint8_t* bit_transfer_register(Registers& regs, uint8_t post) {
    switch ((post >> 6) & 0x03) {
    case 0: return &regs.cc;
    case 1: return &regs.a;
    case 2: return &regs.b;
    default: return nullptr;
    }
}

uint8_t apply_bit_transfer_memory_result(uint8_t opcode, uint8_t reg_value, uint8_t post, uint8_t memory) {
    const uint8_t src_bit = static_cast<uint8_t>((post >> 3) & 0x07);
    const uint8_t dst_bit = static_cast<uint8_t>(post & 0x07);
    const uint8_t reg_bit = static_cast<uint8_t>((reg_value >> src_bit) & 0x01);
    const uint8_t mem_bit = static_cast<uint8_t>((memory >> dst_bit) & 0x01);
    uint8_t new_bit = 0;
    switch (opcode) {
    case 0x30:
        new_bit = static_cast<uint8_t>(reg_bit & mem_bit);
        break;
    case 0x31:
        new_bit = static_cast<uint8_t>(reg_bit & (mem_bit ^ 0x01));
        break;
    case 0x32:
        new_bit = static_cast<uint8_t>(reg_bit | mem_bit);
        break;
    case 0x33:
        new_bit = static_cast<uint8_t>(reg_bit | (mem_bit ^ 0x01));
        break;
    case 0x34:
        new_bit = static_cast<uint8_t>(reg_bit ^ mem_bit);
        break;
    case 0x35:
        new_bit = static_cast<uint8_t>(reg_bit ^ (mem_bit ^ 0x01));
        break;
    case 0x37:
        new_bit = reg_bit;
        break;
    default:
        new_bit = mem_bit;
        break;
    }
    return static_cast<uint8_t>((memory & static_cast<uint8_t>(~(1u << dst_bit))) | (new_bit << dst_bit));
}

bool is_divd_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x8D:
    case 0x9D:
    case 0xAD:
    case 0xBD:
        return true;
    default:
        return false;
    }
}

bool is_divq_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x8E:
    case 0x9E:
    case 0xAE:
    case 0xBE:
        return true;
    default:
        return false;
    }
}

void apply_divd_result(Registers& regs, uint8_t divisor) {
    const int16_t dividend = static_cast<int16_t>(static_cast<uint16_t>((static_cast<uint16_t>(regs.a) << 8) | regs.b));
    const int8_t signed_divisor = static_cast<int8_t>(divisor);
    const int quotient_wide = dividend / signed_divisor;
    const int remainder_wide = dividend % signed_divisor;
    if (quotient_wide < -32768 || quotient_wide > 32767) {
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_C));
        regs.cc |= CC_V;
        return;
    }

    const int16_t quotient = static_cast<int16_t>(quotient_wide);
    const int16_t remainder = static_cast<int16_t>(remainder_wide);
    regs.e = hi(static_cast<uint16_t>(quotient));
    regs.f = lo(static_cast<uint16_t>(quotient));
    set_reg_d_value(regs, static_cast<uint16_t>(remainder));
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (quotient == 0) regs.cc |= CC_Z;
    if (quotient < 0) regs.cc |= CC_N;
    if ((quotient & 0x01) != 0) regs.cc |= CC_C;
}

void apply_divq_result(Registers& regs, uint16_t divisor) {
    const uint32_t dividend =
        (static_cast<uint32_t>((static_cast<uint16_t>(regs.a) << 8) | regs.b) << 16) |
        static_cast<uint32_t>((static_cast<uint16_t>(regs.e) << 8) | regs.f);
    const int32_t signed_dividend = static_cast<int32_t>(dividend);
    const int32_t signed_divisor = static_cast<int16_t>(divisor);
    const int32_t quotient = signed_dividend / signed_divisor;
    const int32_t remainder = signed_dividend % signed_divisor;
    if (quotient < -32768 || quotient > 32767) {
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_C));
        regs.cc |= CC_V;
        return;
    }

    const uint16_t quotient_word = static_cast<uint16_t>(quotient & 0xFFFF);
    regs.e = hi(quotient_word);
    regs.f = lo(quotient_word);
    const uint16_t rem = static_cast<uint16_t>(remainder & 0xFFFF);
    regs.a = hi(rem);
    regs.b = lo(rem);
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (quotient == 0) regs.cc |= CC_Z;
    if (quotient & 0x8000) regs.cc |= CC_N;
    if (quotient & 0x01) regs.cc |= CC_C;
}

bool is_tfm_opcode(uint8_t opcode) {
    return opcode >= 0x38 && opcode <= 0x3B;
}

// TFM pointer registers: D, X, Y, U, S (docs/hd6309ref.txt: "the D
// register CAN be used with the TFM instructions").
bool tfm_register_code_is_valid(uint8_t code) {
    return code <= 0x04;
}

bool tfm_postbyte_is_valid(uint8_t post) {
    return tfm_register_code_is_valid(static_cast<uint8_t>(post >> 4)) &&
        tfm_register_code_is_valid(static_cast<uint8_t>(post & 0x0F));
}

uint16_t tfm_register_value(const Registers& regs, uint8_t code) {
    switch (code & 0x0F) {
    case 0x00: return static_cast<uint16_t>((static_cast<uint16_t>(regs.a) << 8) | regs.b);
    case 0x01: return regs.x;
    case 0x02: return regs.y;
    case 0x03: return regs.u;
    default: return regs.s;
    }
}

void tfm_register_add(Registers& regs, uint8_t code, int delta) {
    const auto value = static_cast<uint16_t>(tfm_register_value(regs, code) + delta);
    switch (code & 0x0F) {
    case 0x00:
        regs.a = static_cast<uint8_t>(value >> 8);
        regs.b = static_cast<uint8_t>(value & 0xFF);
        break;
    case 0x01: regs.x = value; break;
    case 0x02: regs.y = value; break;
    case 0x03: regs.u = value; break;
    default: regs.s = value; break;
    }
}

int8_t tfm_source_delta(uint8_t opcode) {
    switch (opcode) {
    case 0x38:
    case 0x3A:
        return 1;
    case 0x39:
        return -1;
    default:
        return 0;
    }
}

int8_t tfm_destination_delta(uint8_t opcode) {
    switch (opcode) {
    case 0x38:
    case 0x3B:
        return 1;
    case 0x39:
        return -1;
    default:
        return 0;
    }
}

uint32_t tfm_transfer_count(const Registers& regs) {
    const uint16_t w = static_cast<uint16_t>((static_cast<uint16_t>(regs.e) << 8) | regs.f);
    return w == 0 ? 0x10000u : w;
}

bool is_hd6309_d_or_w_unary_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x40:
    case 0x43:
    case 0x44:
    case 0x46:
    case 0x47:
    case 0x48:
    case 0x49:
    case 0x4A:
    case 0x4C:
    case 0x4D:
    case 0x4F:
    case 0x53:
    case 0x54:
    case 0x56:
    case 0x58:
    case 0x59:
    case 0x5A:
    case 0x5C:
    case 0x5D:
    case 0x5F:
        return true;
    default:
        return false;
    }
}

bool is_hd6309_e_or_f_unary_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x43:
    case 0x4A:
    case 0x4C:
    case 0x4D:
    case 0x4F:
    case 0x53:
    case 0x5A:
    case 0x5C:
    case 0x5D:
    case 0x5F:
        return true;
    default:
        return false;
    }
}

bool is_ef_alu_immediate_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x86:
    case 0xC6:
    case 0x80:
    case 0x81:
    case 0x8B:
    case 0xC0:
    case 0xC1:
    case 0xCB:
        return true;
    default:
        return false;
    }
}

bool is_ef_alu_direct_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0x96:
    case 0x97:
    case 0xD6:
    case 0xD7:
    case 0x90:
    case 0x91:
    case 0x9B:
    case 0xD0:
    case 0xD1:
    case 0xDB:
        return true;
    default:
        return false;
    }
}

bool is_ef_alu_indexed_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0xA6:
    case 0xA7:
    case 0xE6:
    case 0xE7:
    case 0xA0:
    case 0xA1:
    case 0xAB:
    case 0xE0:
    case 0xE1:
    case 0xEB:
        return true;
    default:
        return false;
    }
}

bool is_ef_alu_extended_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0xB6:
    case 0xB7:
    case 0xF6:
    case 0xF7:
    case 0xB0:
    case 0xB1:
    case 0xBB:
    case 0xF0:
    case 0xF1:
    case 0xFB:
        return true;
    default:
        return false;
    }
}

bool is_indexed_data_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0xA6:
    case 0xE6:
    case 0xEC:
    case 0xA7:
    case 0xE7:
    case 0xED:
        return true;
    default:
        return false;
    }
}

bool is_alu8_indexed_opcode(uint8_t opcode) {
    switch (opcode) {
    case 0xA0:
    case 0xA1:
    case 0xA2:
    case 0xA4:
    case 0xA5:
    case 0xA8:
    case 0xA9:
    case 0xAA:
    case 0xAB:
    case 0xE0:
    case 0xE1:
    case 0xE2:
    case 0xE4:
    case 0xE5:
    case 0xE8:
    case 0xE9:
    case 0xEA:
    case 0xEB:
        return true;
    default:
        return false;
    }
}

bool is_hd6309_w_special_postbyte(uint8_t post);

// Bytes of offset/address that follow the postbyte. hd6309 selects the
// W-relative meanings of $8F/$AF/$CF/$EF and $90/$B0/$D0/$F0.
uint8_t indexed_extension_byte_count(uint8_t post, bool hd6309) {
    if (hd6309 && is_hd6309_w_special_postbyte(post)) {
        return (post == 0xAF || post == 0xB0) ? 2 : 0;
    }
    if ((post & 0x80) == 0) {
        return 0;
    }
    switch (post & 0x0F) {
    case 0x08:
    case 0x0C:
        return 1;
    case 0x09:
    case 0x0D:
    case 0x0F:
        return 2;
    default:
        return 0;
    }
}

bool is_hd6309_w_special_postbyte(uint8_t post) {
    switch (post) {
    case 0x8F:
    case 0xAF:
    case 0xCF:
    case 0xEF:
    case 0x90:
    case 0xB0:
    case 0xD0:
    case 0xF0:
        return true;
    default:
        return false;
    }
}

// Extra cycles for an indexed postbyte (docs/hd6309ref.txt, indexed
// addressing tables).
//
// Doc conflict: the indirect table repeats the non-indirect values for
// [,W] (0), [n,W] (5), [,W++]/[,--W] (3) and [E,R]/[F,R] (1). An indirect
// mode adds two pointer reads, so [,W] cannot take fewer cycles than its
// bus accesses. We use the values of the sibling X/Y/U/S indirect forms:
// [,W]=3 like [,R], [n,W]=7 like [n16,R], [,W++]/[,--W]=6 like [,R++], and
// [E,R]/[F,R]=4 like [A,R]/[B,R].
std::optional<uint8_t> indexed_cycle_add_for_micro_op(uint8_t post, const Registers& regs, CpuMode mode) {
    const bool native_mode = is_native_hd6309(regs, mode);
    if (mode == CpuMode::HD6309 && is_hd6309_w_special_postbyte(post)) {
        switch (post) {
        case 0x8F: return 0;                                      // ,W
        case 0xAF: return static_cast<uint8_t>(native_mode ? 2 : 5); // n,W
        case 0xCF:                                                // ,W++
        case 0xEF: return static_cast<uint8_t>(native_mode ? 1 : 3); // ,--W
        case 0x90: return 3;                                      // [,W]
        case 0xB0: return 7;                                      // [n,W]
        default: return 6;                                        // [,W++] [,--W]
        }
    }
    const bool indirect = (post & 0x80) != 0 && (post & 0x10) != 0;
    if ((post & 0x80) == 0) {
        return 1;
    }

    switch (post & 0x0F) {
    case 0x00:
        return indirect ? std::nullopt : std::optional<uint8_t>{static_cast<uint8_t>(native_mode ? 1 : 2)};
    case 0x01:
        return indirect ? std::optional<uint8_t>{6} : std::optional<uint8_t>{static_cast<uint8_t>(native_mode ? 2 : 3)};
    case 0x02:
        return indirect ? std::nullopt : std::optional<uint8_t>{static_cast<uint8_t>(native_mode ? 1 : 2)};
    case 0x03:
        return indirect ? std::optional<uint8_t>{6} : std::optional<uint8_t>{static_cast<uint8_t>(native_mode ? 2 : 3)};
    case 0x04:
        return indirect ? std::optional<uint8_t>{3} : std::optional<uint8_t>{0};
    case 0x05:
    case 0x06:
        return indirect ? std::optional<uint8_t>{4} : std::optional<uint8_t>{1};
    case 0x07:
        if (mode != CpuMode::HD6309) return std::nullopt;
        return indirect ? std::optional<uint8_t>{4} : std::optional<uint8_t>{1};
    case 0x08:
        return indirect ? std::optional<uint8_t>{4} : std::optional<uint8_t>{1};
    case 0x09:
        return indirect ? std::optional<uint8_t>{7} : std::optional<uint8_t>{static_cast<uint8_t>(native_mode ? 3 : 4)};
    case 0x0A:
        if (mode != CpuMode::HD6309) return std::nullopt;
        return indirect ? std::optional<uint8_t>{4} : std::optional<uint8_t>{1};
    case 0x0B:
        return indirect ? std::optional<uint8_t>{4} : std::optional<uint8_t>{static_cast<uint8_t>(native_mode ? 2 : 4)};
    case 0x0C:
        return indirect ? std::optional<uint8_t>{4} : std::optional<uint8_t>{1};
    case 0x0D:
        return indirect ? std::optional<uint8_t>{8} : std::optional<uint8_t>{static_cast<uint8_t>(native_mode ? 3 : 5)};
    case 0x0E:
        if (mode != CpuMode::HD6309) return std::nullopt;
        return indirect ? std::optional<uint8_t>{4} : std::optional<uint8_t>{static_cast<uint8_t>(native_mode ? 1 : 4)};
    case 0x0F:
        return indirect ? std::optional<uint8_t>{5} : std::optional<uint8_t>{5};
    default:
        return std::nullopt;
    }
}

uint16_t indexed_base_value(const Registers& regs, uint8_t base) {
    switch (base & 0x03) {
    case 0: return regs.x;
    case 1: return regs.y;
    case 2: return regs.u;
    default: return regs.s;
    }
}

void set_indexed_base_value(Registers& regs, uint8_t base, uint16_t value) {
    switch (base & 0x03) {
    case 0: regs.x = value; break;
    case 1: regs.y = value; break;
    case 2: regs.u = value; break;
    default: regs.s = value; break;
    }
}

uint16_t reg_d_value(const Registers& regs) {
    return static_cast<uint16_t>((static_cast<uint16_t>(regs.a) << 8) | regs.b);
}

uint16_t indexed_effective_address_and_update(Registers& regs, uint8_t post, uint16_t extension, bool hd6309) {
    if (hd6309 && is_hd6309_w_special_postbyte(post)) {
        const auto w = static_cast<uint16_t>((static_cast<uint16_t>(regs.e) << 8) | regs.f);
        auto set_w = [&regs](uint16_t value) {
            regs.e = static_cast<uint8_t>(value >> 8);
            regs.f = static_cast<uint8_t>(value & 0xFF);
        };
        switch (post) {
        case 0x8F: // ,W
        case 0x90: // [,W]
            return w;
        case 0xAF: // n,W
        case 0xB0: // [n,W]
            return static_cast<uint16_t>(w + extension);
        case 0xCF: // ,W++
        case 0xD0: // [,W++]
            set_w(static_cast<uint16_t>(w + 2));
            return w;
        default: // ,--W  [,--W]
            set_w(static_cast<uint16_t>(w - 2));
            return static_cast<uint16_t>(w - 2);
        }
    }
    if ((post & 0x80) == 0) {
        const uint8_t base = static_cast<uint8_t>((post >> 5) & 0x03);
        const int8_t offset = static_cast<int8_t>(static_cast<int8_t>(post << 3) >> 3);
        return static_cast<uint16_t>(indexed_base_value(regs, base) + offset);
    }

    const uint8_t base = static_cast<uint8_t>((post >> 5) & 0x03);
    switch (post & 0x0F) {
    case 0x00: {
        const uint16_t address = indexed_base_value(regs, base);
        set_indexed_base_value(regs, base, static_cast<uint16_t>(address + 1));
        return address;
    }
    case 0x01: {
        const uint16_t address = indexed_base_value(regs, base);
        set_indexed_base_value(regs, base, static_cast<uint16_t>(address + 2));
        return address;
    }
    case 0x02: {
        const uint16_t address = static_cast<uint16_t>(indexed_base_value(regs, base) - 1);
        set_indexed_base_value(regs, base, address);
        return address;
    }
    case 0x03: {
        const uint16_t address = static_cast<uint16_t>(indexed_base_value(regs, base) - 2);
        set_indexed_base_value(regs, base, address);
        return address;
    }
    case 0x04:
        return indexed_base_value(regs, base);
    case 0x05:
        return static_cast<uint16_t>(indexed_base_value(regs, base) + static_cast<int8_t>(regs.b));
    case 0x06:
        return static_cast<uint16_t>(indexed_base_value(regs, base) + static_cast<int8_t>(regs.a));
    case 0x07:
        return static_cast<uint16_t>(indexed_base_value(regs, base) + static_cast<int8_t>(regs.e));
    case 0x08:
        return static_cast<uint16_t>(indexed_base_value(regs, base) + static_cast<int8_t>(extension & 0xFF));
    case 0x09:
        return static_cast<uint16_t>(indexed_base_value(regs, base) + extension);
    case 0x0A:
        return static_cast<uint16_t>(indexed_base_value(regs, base) + static_cast<int8_t>(regs.f));
    case 0x0B:
        return static_cast<uint16_t>(indexed_base_value(regs, base) + reg_d_value(regs));
    case 0x0C:
        return static_cast<uint16_t>(regs.pc + static_cast<int8_t>(extension & 0xFF));
    case 0x0D:
        return static_cast<uint16_t>(regs.pc + extension);
    case 0x0E:
        return static_cast<uint16_t>(indexed_base_value(regs, base) + static_cast<uint16_t>((static_cast<uint16_t>(regs.e) << 8) | regs.f));
    case 0x0F:
        return extension;
    default:
        return 0;
    }
}

bool is_cmp16_immediate_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        return opcode == 0x8C;
    case 0x11:
        switch (opcode) {
        case 0x83:
        case 0x8C:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_cmp16_direct_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        return opcode == 0x9C;
    case 0x11:
        switch (opcode) {
        case 0x93:
        case 0x9C:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_cmp16_extended_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        return opcode == 0xBC;
    case 0x11:
        switch (opcode) {
        case 0xB3:
        case 0xBC:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_word_load_immediate_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        switch (opcode) {
        case 0x8E:
        case 0xCE:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_word_load_direct_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        switch (opcode) {
        case 0x9E:
        case 0xDE:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_word_load_extended_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        switch (opcode) {
        case 0xBE:
        case 0xFE:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_word_load_indexed_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        switch (opcode) {
        case 0xAE:
        case 0xEE:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_word_store_direct_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        switch (opcode) {
        case 0x9F:
        case 0xDF:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_word_store_extended_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        switch (opcode) {
        case 0xBF:
        case 0xFF:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

bool is_word_store_indexed_opcode(uint8_t prefix, uint8_t opcode) {
    switch (prefix) {
    case 0x00:
    case 0x10:
        switch (opcode) {
        case 0xAF:
        case 0xEF:
            return true;
        default:
            return false;
        }
    default:
        return false;
    }
}

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

} // namespace
} // namespace microlind
