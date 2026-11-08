#pragma once

// Private CPU helpers: Branch conditions and ALU/register operation semantics applied by both
// execution engines.
// Part of the cpu_detail.hpp set; included only by src/cpu*.cpp.

#include "cpu_cycles.hpp"

namespace microlind {
namespace {

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif

bool branch_condition(uint8_t opcode, const Registers& regs) {
    switch (opcode) {
    case 0x20: return true; // BRA
    case 0x21: return false; // BRN
    case 0x22: return (regs.cc & (CC_Z | CC_C)) == 0; // BHI
    case 0x23: return (regs.cc & (CC_Z | CC_C)) != 0; // BLS
    case 0x24: return (regs.cc & CC_C) == 0; // BCC/BHS
    case 0x25: return (regs.cc & CC_C) != 0; // BCS/BLO
    case 0x26: return (regs.cc & CC_Z) == 0; // BNE
    case 0x27: return (regs.cc & CC_Z) != 0; // BEQ
    case 0x28: return (regs.cc & CC_V) == 0; // BVC
    case 0x29: return (regs.cc & CC_V) != 0; // BVS
    case 0x2A: return (regs.cc & CC_N) == 0; // BPL
    case 0x2B: return (regs.cc & CC_N) != 0; // BMI
    case 0x2C: return ((regs.cc & CC_N) >> 3) == ((regs.cc & CC_V) >> 1); // BGE
    case 0x2D: return ((regs.cc & CC_N) >> 3) != ((regs.cc & CC_V) >> 1); // BLT
    case 0x2E:
        return (regs.cc & CC_Z) == 0 && ((regs.cc & CC_N) >> 3) == ((regs.cc & CC_V) >> 1); // BGT
    case 0x2F:
        return (regs.cc & CC_Z) != 0 || ((regs.cc & CC_N) >> 3) != ((regs.cc & CC_V) >> 1); // BLE
    default:
        return false;
    }
}

void apply_alu8_immediate(Registers& regs, uint8_t opcode, uint8_t operand) {
    const bool target_b = (opcode & 0x40) != 0;
    uint8_t& target = target_b ? regs.b : regs.a;
    switch (opcode & 0x8F) {
    case 0x80:
        target = sub8(regs, target, operand, 0);
        break;
    case 0x81:
        sub8(regs, target, operand, 0);
        break;
    case 0x82:
        target = sub8(regs, target, operand, (regs.cc & CC_C) ? 1 : 0);
        break;
    case 0x84:
        target = static_cast<uint8_t>(target & operand);
        set_logic8_flags(regs, target, true);
        break;
    case 0x85:
        set_logic8_flags(regs, static_cast<uint8_t>(target & operand), false);
        break;
    case 0x88:
        target = static_cast<uint8_t>(target ^ operand);
        set_logic8_flags(regs, target, true);
        break;
    case 0x89:
        target = add8(regs, target, operand, (regs.cc & CC_C) ? 1 : 0);
        break;
    case 0x8A:
        target = static_cast<uint8_t>(target | operand);
        set_logic8_flags(regs, target, true);
        break;
    case 0x8B:
        target = add8(regs, target, operand, 0);
        break;
    case 0x86: // LDE/LDF
        target = operand;
        set_logic8_flags(regs, target, false);
        break;
    case 0x87: // STE/STF: the write cycle stored the value
        set_logic8_flags(regs, target, false);
        break;
    default:
        break;
    }
}

void apply_ef_alu8(Registers& regs, uint8_t opcode, uint8_t operand) {
    uint8_t& target = (opcode & 0x40) != 0 ? regs.f : regs.e;
    switch (opcode & 0x8F) {
    case 0x80:
        target = sub8(regs, target, operand, 0);
        break;
    case 0x81:
        sub8(regs, target, operand, 0);
        break;
    case 0x8B:
        target = add8(regs, target, operand, 0);
        break;
    case 0x86: // LDE/LDF
        target = operand;
        set_logic8_flags(regs, target, false);
        break;
    case 0x87: // STE/STF: the operand cycle already wrote the value
        set_logic8_flags(regs, target, false);
        break;
    default:
        break;
    }
}

void apply_alu16(Registers& regs, uint8_t opcode, uint16_t operand) {
    const uint16_t d = static_cast<uint16_t>((static_cast<uint16_t>(regs.a) << 8) | regs.b);
    const bool add = opcode == 0xC3 || opcode == 0xD3 || opcode == 0xE3 || opcode == 0xF3;
    const uint16_t result = add ? add16(regs, d, operand) : sub16(regs, d, operand);
    regs.a = hi(result);
    regs.b = lo(result);
}

void apply_cmpd(Registers& regs, uint16_t operand) {
    const uint16_t d = static_cast<uint16_t>((static_cast<uint16_t>(regs.a) << 8) | regs.b);
    sub16(regs, d, operand);
}

void apply_hd6309_d_alu(Registers& regs, uint8_t opcode, uint16_t operand) {
    const uint16_t d = reg_d_value(regs);
    switch (opcode & 0x8F) {
    case 0x82:
        set_reg_d_value(regs, sub16_carry(regs, d, operand, (regs.cc & CC_C) != 0));
        break;
    case 0x84: {
        const uint16_t result = static_cast<uint16_t>(d & operand);
        set_reg_d_value(regs, result);
        set_logic16_flags(regs, result, true);
        break;
    }
    case 0x85:
        set_logic16_flags(regs, static_cast<uint16_t>(d & operand), false);
        break;
    case 0x88: {
        const uint16_t result = static_cast<uint16_t>(d ^ operand);
        set_reg_d_value(regs, result);
        set_logic16_flags(regs, result, true);
        break;
    }
    case 0x89:
        set_reg_d_value(regs, add16_carry(regs, d, operand, (regs.cc & CC_C) != 0));
        break;
    case 0x8A: {
        const uint16_t result = static_cast<uint16_t>(d | operand);
        set_reg_d_value(regs, result);
        set_logic16_flags(regs, result, true);
        break;
    }
    default:
        break;
    }
}

void apply_register_alu(Cpu& cpu, Registers& regs, uint8_t opcode, uint8_t post) {
    const uint8_t dst = static_cast<uint8_t>(post & 0x0F);
    const uint8_t src = static_cast<uint8_t>(post >> 4);
    const bool dest16 = register_code_is_16bit(dst);
    const uint16_t source = read_reg_for_dest(regs, src, dest16);
    const uint16_t dest = read_reg_for_dest(regs, dst, dest16);
    uint16_t result = dest;
    bool write_result = true;

    switch (opcode) {
    case 0x30:
        result = dest16
            ? add16(regs, dest, source)
            : add8(regs, static_cast<uint8_t>(dest & 0xFF), static_cast<uint8_t>(source & 0xFF), 0);
        break;
    case 0x31:
        result = dest16
            ? add16_carry(regs, dest, source, (regs.cc & CC_C) != 0)
            : add8(regs, static_cast<uint8_t>(dest & 0xFF), static_cast<uint8_t>(source & 0xFF), (regs.cc & CC_C) ? 1 : 0);
        break;
    case 0x32:
        result = dest16
            ? sub16(regs, dest, source)
            : sub8(regs, static_cast<uint8_t>(dest & 0xFF), static_cast<uint8_t>(source & 0xFF), 0);
        break;
    case 0x33:
        result = dest16
            ? sub16_carry(regs, dest, source, (regs.cc & CC_C) != 0)
            : sub8(regs, static_cast<uint8_t>(dest & 0xFF), static_cast<uint8_t>(source & 0xFF), (regs.cc & CC_C) ? 1 : 0);
        break;
    case 0x34:
        result = static_cast<uint16_t>(dest & source);
        set_logic16_flags(regs, result, false);
        if (!dest16) set_logic8_flags(regs, static_cast<uint8_t>(result & 0xFF), false);
        break;
    case 0x35:
        result = static_cast<uint16_t>(dest | source);
        set_logic16_flags(regs, result, false);
        if (!dest16) set_logic8_flags(regs, static_cast<uint8_t>(result & 0xFF), false);
        break;
    case 0x36:
        result = static_cast<uint16_t>(dest ^ source);
        set_logic16_flags(regs, result, false);
        if (!dest16) set_logic8_flags(regs, static_cast<uint8_t>(result & 0xFF), false);
        break;
    case 0x37:
        if (dest16) {
            sub16(regs, dest, source);
        } else {
            sub8(regs, static_cast<uint8_t>(dest & 0xFF), static_cast<uint8_t>(source & 0xFF), 0);
        }
        write_result = false;
        break;
    default:
        write_result = false;
        break;
    }

    if (write_result) {
        write_reg_sized(cpu, dst, result, dest16);
    }
}

void apply_cmp16(Registers& regs, uint8_t prefix, uint8_t opcode, uint16_t operand) {
    uint16_t value = 0;
    if (prefix == 0x00) {
        value = regs.x;
    } else if (prefix == 0x10) {
        value = regs.y;
    } else if (prefix == 0x11 && (opcode == 0x83 || opcode == 0x93 || opcode == 0xA3 || opcode == 0xB3)) {
        value = regs.u;
    } else if (prefix == 0x11) {
        value = regs.s;
    }
    sub16(regs, value, operand);
}

void apply_tst8(Registers& regs, uint8_t value) {
    regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
    if (value == 0) {
        regs.cc |= CC_Z;
    }
    if (value & 0x80) {
        regs.cc |= CC_N;
    }
}

uint8_t apply_memory_unary(Registers& regs, uint8_t opcode, uint8_t value) {
    switch (opcode & 0x0F) {
    case 0x00: {
        const uint8_t result = static_cast<uint8_t>(0u - value);
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
        if (result & 0x80) regs.cc |= CC_N;
        if (result == 0) regs.cc |= CC_Z;
        if (value == 0x80) regs.cc |= CC_V;
        if (value != 0) regs.cc |= CC_C;
        return result;
    }
    case 0x03: {
        const uint8_t result = static_cast<uint8_t>(~value);
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V));
        regs.cc |= CC_C;
        if (result & 0x80) regs.cc |= CC_N;
        if (result == 0) regs.cc |= CC_Z;
        return result;
    }
    case 0x04: {
        const uint8_t result = static_cast<uint8_t>(value >> 1);
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
        regs.cc |= static_cast<uint8_t>(value & 0x01);
        if (result == 0) regs.cc |= CC_Z;
        return result;
    }
    case 0x06: {
        const uint8_t carry_in = (regs.cc & CC_C) ? 0x80 : 0x00;
        const uint8_t carry_out = static_cast<uint8_t>(value & 0x01);
        const uint8_t result = static_cast<uint8_t>((value >> 1) | carry_in);
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
        if (result & 0x80) regs.cc |= CC_N;
        if (result == 0) regs.cc |= CC_Z;
        if (carry_out != 0) regs.cc |= CC_C;
        if (((result ^ (carry_out ? 0x80 : 0x00)) & 0x80) != 0) regs.cc |= CC_V;
        return result;
    }
    case 0x07: {
        const uint8_t carry_out = static_cast<uint8_t>(value & 0x01);
        const uint8_t result = static_cast<uint8_t>((value >> 1) | (value & 0x80));
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
        if (result & 0x80) regs.cc |= CC_N;
        if (result == 0) regs.cc |= CC_Z;
        if (carry_out != 0) regs.cc |= CC_C;
        return result;
    }
    case 0x08: {
        const uint8_t carry_out = static_cast<uint8_t>((value >> 7) & 0x01);
        const uint8_t result = static_cast<uint8_t>(value << 1);
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
        if (result & 0x80) regs.cc |= CC_N;
        if (result == 0) regs.cc |= CC_Z;
        if (carry_out != 0) regs.cc |= CC_C;
        if (((result ^ (carry_out ? 0x80 : 0x00)) & 0x80) != 0) regs.cc |= CC_V;
        return result;
    }
    case 0x09: {
        const uint8_t carry_in = (regs.cc & CC_C) ? 1 : 0;
        const uint8_t carry_out = static_cast<uint8_t>((value >> 7) & 0x01);
        const uint8_t result = static_cast<uint8_t>((value << 1) | carry_in);
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V | CC_C));
        if (result & 0x80) regs.cc |= CC_N;
        if (result == 0) regs.cc |= CC_Z;
        if (carry_out != 0) regs.cc |= CC_C;
        if (((result ^ (carry_out ? 0x80 : 0x00)) & 0x80) != 0) regs.cc |= CC_V;
        return result;
    }
    case 0x0A: {
        const uint8_t result = static_cast<uint8_t>(value - 1);
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V));
        if (result == 0) regs.cc |= CC_Z;
        if (result & 0x80) regs.cc |= CC_N;
        if (result == 0x7F) regs.cc |= CC_V;
        return result;
    }
    case 0x0C: {
        const uint8_t result = static_cast<uint8_t>(value + 1);
        regs.cc &= static_cast<uint8_t>(~(CC_N | CC_Z | CC_V));
        if (result == 0) regs.cc |= CC_Z;
        if (result & 0x80) regs.cc |= CC_N;
        if (result == 0x80) regs.cc |= CC_V;
        return result;
    }
    default:
        return value;
    }
}

uint16_t word_register_value(const Registers& regs, uint8_t prefix, uint8_t opcode) {
    const bool x_or_y_opcode = opcode == 0x8E || opcode == 0x9E || opcode == 0xAE ||
        opcode == 0xBE || opcode == 0x9F || opcode == 0xAF || opcode == 0xBF;
    if (prefix == 0x00 && x_or_y_opcode) return regs.x;
    if (prefix == 0x00) return regs.u;
    if (x_or_y_opcode) return regs.y;
    return regs.s;
}

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

} // namespace
} // namespace microlind
