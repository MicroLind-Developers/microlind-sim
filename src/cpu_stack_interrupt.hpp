#pragma once

// Private CPU helpers: Stack push/pull byte sequencing, interrupt frames and vectors, and register
// writes for stack, LEA and word-load operations.
// Part of the cpu_detail.hpp set; included only by src/cpu*.cpp.

#include "cpu_execute.hpp"

namespace microlind {
namespace {

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif

uint8_t stack_mask_byte_count(uint8_t mask) {
    uint8_t count = 0;
    if (mask & 0x01) ++count;
    if (mask & 0x02) ++count;
    if (mask & 0x04) ++count;
    if (mask & 0x08) ++count;
    if (mask & 0x10) count = static_cast<uint8_t>(count + 2);
    if (mask & 0x20) count = static_cast<uint8_t>(count + 2);
    if (mask & 0x40) count = static_cast<uint8_t>(count + 2);
    if (mask & 0x80) count = static_cast<uint8_t>(count + 2);
    return count;
}

uint16_t stack_partner_register_value(const Registers& regs, bool use_u_stack) {
    return use_u_stack ? regs.s : regs.u;
}

uint8_t stack_push_byte(const Registers& regs, uint8_t mask, uint8_t index, bool use_u_stack) {
    uint8_t current = 0;
    const auto emit_byte = [&](uint8_t value, uint8_t& out) {
        if (current == index) {
            out = value;
            return true;
        }
        ++current;
        return false;
    };
    const auto emit_word = [&](uint16_t value, uint8_t& out) {
        if (emit_byte(lo(value), out)) return true;
        return emit_byte(hi(value), out);
    };

    uint8_t result = 0x00;
    if ((mask & 0x80) && emit_word(regs.pc, result)) return result;
    if ((mask & 0x40) && emit_word(stack_partner_register_value(regs, use_u_stack), result)) return result;
    if ((mask & 0x20) && emit_word(regs.y, result)) return result;
    if ((mask & 0x10) && emit_word(regs.x, result)) return result;
    if ((mask & 0x08) && emit_byte(regs.dp, result)) return result;
    if ((mask & 0x04) && emit_byte(regs.b, result)) return result;
    if ((mask & 0x02) && emit_byte(regs.a, result)) return result;
    if ((mask & 0x01) && emit_byte(regs.cc, result)) return result;
    return result;
}

uint8_t full_interrupt_stack_push_byte(const Registers& regs, uint8_t index) {
    Registers stacked = regs;
    stacked.cc = static_cast<uint8_t>(stacked.cc | CC_E);
    return stack_push_byte(stacked, 0xFF, index, false);
}

enum class InterruptSource : uint8_t {
    Irq = 0,
    Firq = 1,
    Nmi = 2,
};

bool native_hd6309_frame(const Registers& regs, CpuMode mode) {
    return mode == CpuMode::HD6309 && (regs.md & 0x01) != 0;
}

bool interrupt_uses_full_frame(const Registers& regs, InterruptSource source) {
    return source != InterruptSource::Firq || (regs.md & 0x02) != 0;
}

uint16_t interrupt_vector(InterruptSource source) {
    switch (source) {
    case InterruptSource::Firq: return 0xFFF6;
    case InterruptSource::Nmi: return 0xFFFC;
    case InterruptSource::Irq:
    default:
        return 0xFFF8;
    }
}

uint8_t interrupt_stack_byte_count(const Registers& regs, CpuMode mode, InterruptSource source) {
    if (!interrupt_uses_full_frame(regs, source)) {
        return 3;
    }
    return native_hd6309_frame(regs, mode) ? 14 : 12;
}

uint8_t interrupt_total_cycles(const Registers& regs, CpuMode mode, InterruptSource source) {
    if (!interrupt_uses_full_frame(regs, source)) {
        return 10;
    }
    return native_hd6309_frame(regs, mode) ? 21 : 19;
}

uint8_t interrupt_stack_push_byte(const Registers& regs, CpuMode mode, InterruptSource source, uint8_t index) {
    if (!interrupt_uses_full_frame(regs, source)) {
        Registers stacked = regs;
        stacked.cc = static_cast<uint8_t>(stacked.cc & ~CC_E);
        return stack_push_byte(stacked, 0x81, index, false);
    }

    if (!native_hd6309_frame(regs, mode)) {
        return full_interrupt_stack_push_byte(regs, index);
    }

    uint8_t current = 0;
    const auto emit_byte = [&](uint8_t value, uint8_t& out) {
        if (current == index) {
            out = value;
            return true;
        }
        ++current;
        return false;
    };
    const auto emit_word = [&](uint16_t value, uint8_t& out) {
        if (emit_byte(lo(value), out)) return true;
        return emit_byte(hi(value), out);
    };

    uint8_t result = 0x00;
    if (emit_word(regs.pc, result)) return result;
    if (emit_word(regs.u, result)) return result;
    if (emit_word(regs.y, result)) return result;
    if (emit_word(regs.x, result)) return result;
    if (emit_byte(regs.dp, result)) return result;
    if (emit_byte(regs.f, result)) return result;
    if (emit_byte(regs.e, result)) return result;
    if (emit_byte(regs.b, result)) return result;
    if (emit_byte(regs.a, result)) return result;
    if (emit_byte(static_cast<uint8_t>(regs.cc | CC_E), result)) return result;
    return result;
}

void apply_native_interrupt_pull_byte(Registers& regs, uint8_t index, uint8_t value, uint16_t& word_data) {
    uint8_t current = 0;
    const auto consume_byte = [&](auto&& setter) {
        if (current == index) {
            setter(value);
            return true;
        }
        ++current;
        return false;
    };
    const auto consume_word = [&](auto&& setter) {
        if (current == index) {
            word_data = static_cast<uint16_t>(static_cast<uint16_t>(value) << 8);
            return true;
        }
        ++current;
        if (current == index) {
            word_data = static_cast<uint16_t>(word_data | value);
            setter(word_data);
            return true;
        }
        ++current;
        return false;
    };

    if (consume_byte([&](uint8_t v) { regs.cc = v; })) return;
    if (consume_byte([&](uint8_t v) { regs.a = v; })) return;
    if (consume_byte([&](uint8_t v) { regs.b = v; })) return;
    if (consume_byte([&](uint8_t v) { regs.e = v; })) return;
    if (consume_byte([&](uint8_t v) { regs.f = v; })) return;
    if (consume_byte([&](uint8_t v) { regs.dp = v; })) return;
    if (consume_word([&](uint16_t v) { regs.x = v; })) return;
    if (consume_word([&](uint16_t v) { regs.y = v; })) return;
    if (consume_word([&](uint16_t v) { regs.u = v; })) return;
    consume_word([&](uint16_t v) { regs.pc = v; });
}

void apply_interrupt_masks(Registers& regs, InterruptSource source) {
    switch (source) {
    case InterruptSource::Irq:
        regs.cc = static_cast<uint8_t>(regs.cc | CC_I);
        break;
    case InterruptSource::Firq:
    case InterruptSource::Nmi:
        regs.cc = static_cast<uint8_t>(regs.cc | CC_I | CC_F);
        break;
    }
}

void set_stack_partner_register(Registers& regs, bool use_u_stack, uint16_t value) {
    if (use_u_stack) {
        regs.s = value;
    } else {
        regs.u = value;
    }
}

void apply_stack_pull_byte(Registers& regs, uint8_t mask, uint8_t index, bool use_u_stack, uint8_t value, uint16_t& word_data) {
    uint8_t current = 0;
    const auto consume_byte = [&](auto&& setter) {
        if (current == index) {
            setter(value);
            return true;
        }
        ++current;
        return false;
    };
    const auto consume_word = [&](auto&& setter) {
        if (current == index) {
            word_data = static_cast<uint16_t>(static_cast<uint16_t>(value) << 8);
            return true;
        }
        ++current;
        if (current == index) {
            word_data = static_cast<uint16_t>(word_data | value);
            setter(word_data);
            return true;
        }
        ++current;
        return false;
    };

    if ((mask & 0x01) && consume_byte([&](uint8_t v) { regs.cc = v; })) return;
    if ((mask & 0x02) && consume_byte([&](uint8_t v) { regs.a = v; })) return;
    if ((mask & 0x04) && consume_byte([&](uint8_t v) { regs.b = v; })) return;
    if ((mask & 0x08) && consume_byte([&](uint8_t v) { regs.dp = v; })) return;
    if ((mask & 0x10) && consume_word([&](uint16_t v) { regs.x = v; })) return;
    if ((mask & 0x20) && consume_word([&](uint16_t v) { regs.y = v; })) return;
    if ((mask & 0x40) && consume_word([&](uint16_t v) { set_stack_partner_register(regs, use_u_stack, v); })) return;
    if ((mask & 0x80) && consume_word([&](uint16_t v) { regs.pc = v; })) return;
}

void set_word_register(Registers& regs, uint8_t prefix, uint8_t opcode, uint16_t value) {
    const bool x_or_y_opcode = opcode == 0x8E || opcode == 0x9E || opcode == 0xAE || opcode == 0xBE;
    if (prefix == 0x00 && x_or_y_opcode) {
        regs.x = value;
    } else if (prefix == 0x00) {
        regs.u = value;
    } else if (x_or_y_opcode) {
        regs.y = value;
    } else {
        regs.s = value;
    }
}

void set_lea_register_value(Registers& regs, uint8_t opcode, uint16_t value) {
    switch (opcode) {
    case 0x30:
        regs.x = value;
        break;
    case 0x31:
        regs.y = value;
        break;
    case 0x32:
        regs.s = value;
        break;
    case 0x33:
        regs.u = value;
        break;
    default:
        break;
    }
}

// LEAX/LEAY set only Z; LEAS/LEAU leave CC alone (both HD6309 modes and
// the MC6809; confirmed by the project owner, 2026-11-08).
void apply_lea_flags(Registers& regs, uint8_t opcode, uint16_t address) {
    if (opcode != 0x30 && opcode != 0x31) return;
    regs.cc = static_cast<uint8_t>(address == 0 ? (regs.cc | CC_Z) : (regs.cc & ~CC_Z));
}

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

} // namespace
} // namespace microlind
