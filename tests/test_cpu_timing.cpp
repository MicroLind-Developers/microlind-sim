#include <cstdint>
#include <initializer_list>
#include <memory>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "microlind/bus.hpp"
#include "microlind/cpu.hpp"
#include "microlind/devices/memory.hpp"
#include "microlind/devices/parallel.hpp"
#include "microlind/simulator.hpp"

#include "../src/cpu_timing.hpp"

namespace {

using microlind::CpuMode;

constexpr uint16_t kStart = 0x1000;

struct Encoded {
    uint8_t prefix{};
    uint8_t opcode{};
};

// Writes prefix/opcode followed by zero operand bytes. Zero operands give
// direct page 0, extended $0000, and register postbyte D,D, so every fixed-
// timing instruction executes without trapping.
void load_program(microlind::Bus& bus, Encoded op) {
    uint16_t address = kStart;
    if (op.prefix != 0) bus.write8(address++, op.prefix);
    bus.write8(address++, op.opcode);
    for (int i = 0; i < 4; ++i) bus.write8(address++, 0x00);
}

void prime(microlind::Cpu& cpu, bool native) {
    auto& regs = cpu.regs();
    regs.pc = kStart;
    regs.s = 0x8000;
    regs.u = 0x9000;
    regs.x = 0x2000;
    regs.y = 0x2100;
    regs.cc = 0;
    regs.dp = 0;
    regs.md = native ? 0x01 : 0x00;
}

uint32_t tick_cycles(CpuMode mode, bool native, Encoded op) {
    microlind::Bus bus;
    bus.map_device(0, 0xFFFF, std::make_unique<microlind::devices::Memory>(0x10000, true));
    load_program(bus, op);
    microlind::Cpu cpu(mode);
    prime(cpu, native);
    return cpu.tick(bus).cycles;
}

struct MicroRun {
    uint32_t emitted{};
    uint32_t reported{};
};

MicroRun microcycle_cycles(CpuMode mode, bool native, Encoded op) {
    microlind::Simulator sim(mode, 1'000'000);
    sim.map_device(0, 0xFFFF, std::make_unique<microlind::devices::Memory>(0x10000, true));
    load_program(sim.bus(), op);
    prime(sim.cpu(), native);
    MicroRun run;
    for (int guard = 0; guard < 64; ++guard) {
        const auto step = sim.tick_microcycle();
        if (!step.emitted) break;
        ++run.emitted;
        if (step.instruction_complete) {
            run.reported = step.instruction_result.cycles;
            break;
        }
    }
    return run;
}

std::vector<Encoded> native_table_entries() {
    std::vector<Encoded> entries;
    for (const uint8_t prefix : {0x00, 0x10, 0x11}) {
        for (int opcode = 0; opcode < 256; ++opcode) {
            if (microlind::cpu_timing::native_cycles(prefix, static_cast<uint8_t>(opcode))) {
                entries.push_back({prefix, static_cast<uint8_t>(opcode)});
            }
        }
    }
    return entries;
}

TEST(CpuTimingTest, NativeModeUsesReferenceCyclesInBothExecutionPaths) {
    const auto entries = native_table_entries();
    ASSERT_GT(entries.size(), 200u);
    for (const auto op : entries) {
        SCOPED_TRACE(::testing::Message() << "prefix=0x" << std::hex << int(op.prefix) << " opcode=0x" << int(op.opcode));
        const uint32_t expected = *microlind::cpu_timing::native_cycles(op.prefix, op.opcode);
        EXPECT_EQ(tick_cycles(CpuMode::HD6309, true, op), expected);
        const auto micro = microcycle_cycles(CpuMode::HD6309, true, op);
        EXPECT_EQ(micro.emitted, expected);
        EXPECT_EQ(micro.reported, expected);
    }
}

TEST(CpuTimingTest, EmulationModeMatchesBetweenExecutionPaths) {
    for (const auto op : native_table_entries()) {
        SCOPED_TRACE(::testing::Message() << "prefix=0x" << std::hex << int(op.prefix) << " opcode=0x" << int(op.opcode));
        const uint32_t tick = tick_cycles(CpuMode::HD6309, false, op);
        const auto micro = microcycle_cycles(CpuMode::HD6309, false, op);
        EXPECT_EQ(micro.emitted, tick);
        EXPECT_EQ(micro.reported, tick);
        EXPECT_GT(tick, *microlind::cpu_timing::native_cycles(op.prefix, op.opcode));
    }
}

TEST(CpuTimingTest, ReferenceSpotChecks) {
    struct Case {
        Encoded op;
        uint32_t mc6809;
        uint32_t native;
    };
    const Case cases[] = {
        {{0x00, 0x96}, 4, 3},   // LDA direct
        {{0x00, 0x0C}, 6, 5},   // INC direct
        {{0x00, 0x3D}, 11, 10}, // MUL
        {{0x00, 0x39}, 5, 4},   // RTS
        {{0x00, 0x12}, 2, 1},   // NOP
        {{0x00, 0x3A}, 3, 1},   // ABX
        {{0x00, 0x1F}, 6, 4},   // TFR
        {{0x00, 0x27}, 3, 3},   // BEQ, not taken with CC=0
        {{0x00, 0x21}, 3, 3},   // BRN
        {{0x10, 0x8E}, 4, 4},   // LDY immediate
    };
    for (const auto& c : cases) {
        SCOPED_TRACE(::testing::Message() << "opcode=0x" << std::hex << int(c.op.opcode));
        EXPECT_EQ(tick_cycles(CpuMode::MC6809, false, c.op), c.mc6809);
        EXPECT_EQ(tick_cycles(CpuMode::HD6309, false, c.op), c.mc6809);
        EXPECT_EQ(tick_cycles(CpuMode::HD6309, true, c.op), c.native);
        EXPECT_EQ(microcycle_cycles(CpuMode::HD6309, true, c.op).emitted, c.native);
    }
}

// Loads and stores set N/Z from the value and clear V, in both engines.
struct FlagRun {
    uint8_t tick_cc{};
    uint8_t micro_cc{};
};

FlagRun load_store_flags(bool native, Encoded op) {
    FlagRun run;
    {
        microlind::Bus bus;
        bus.map_device(0, 0xFFFF, std::make_unique<microlind::devices::Memory>(0x10000, true));
        load_program(bus, op);
        microlind::Cpu cpu(CpuMode::HD6309);
        prime(cpu, native);
        cpu.regs().cc = microlind::CC_V | microlind::CC_C;
        cpu.tick(bus);
        run.tick_cc = cpu.regs().cc;
    }
    microlind::Simulator sim(CpuMode::HD6309, 1'000'000);
    sim.map_device(0, 0xFFFF, std::make_unique<microlind::devices::Memory>(0x10000, true));
    load_program(sim.bus(), op);
    prime(sim.cpu(), native);
    sim.cpu().regs().cc = microlind::CC_V | microlind::CC_C;
    for (int guard = 0; guard < 64; ++guard) {
        if (sim.tick_microcycle().instruction_complete) break;
    }
    run.micro_cc = sim.cpu().regs().cc;
    return run;
}

TEST(LoadStoreFlagsTest, ClearOverflowAndKeepCarryInBothEngines) {
    std::vector<Encoded> ops;
    // 8/16-bit loads and stores (A, B, D, X, U) in imm/dir/idx/ext.
    for (uint8_t op : {0x86, 0x96, 0xA6, 0xB6, 0xC6, 0xD6, 0xE6, 0xF6, 0xCC, 0xDC, 0xEC, 0xFC, 0x8E, 0x9E, 0xAE,
                       0xBE, 0xCE, 0xDE, 0xEE, 0xFE, 0x97, 0xA7, 0xB7, 0xD7, 0xE7, 0xF7, 0xDD, 0xED, 0xFD, 0x9F,
                       0xAF, 0xBF, 0xDF, 0xEF, 0xFF}) {
        ops.push_back({0x00, op});
    }
    // Y, S, W, Q (page 10) and E, F (page 11).
    for (uint8_t op : {0x8E, 0x9E, 0xAE, 0xBE, 0xCE, 0xDE, 0xEE, 0xFE, 0x9F, 0xAF, 0xBF, 0xDF, 0xEF, 0xFF, 0x86,
                       0x96, 0xA6, 0xB6, 0x97, 0xA7, 0xB7, 0xDC, 0xEC, 0xFC, 0xDD, 0xED, 0xFD}) {
        ops.push_back({0x10, op});
    }
    for (uint8_t op : {0x86, 0x96, 0xA6, 0xB6, 0x97, 0xA7, 0xB7, 0xC6, 0xD6, 0xE6, 0xF6, 0xD7, 0xE7, 0xF7}) {
        ops.push_back({0x11, op});
    }
    ops.push_back({0x00, 0xCD}); // LDQ immediate
    for (const bool native : {false, true}) {
        for (const auto op : ops) {
            SCOPED_TRACE(::testing::Message() << "native=" << native << " prefix=0x" << std::hex << int(op.prefix)
                                              << " opcode=0x" << int(op.opcode));
            const auto run = load_store_flags(native, op);
            EXPECT_EQ(run.tick_cc & microlind::CC_V, 0);
            EXPECT_NE(run.tick_cc & microlind::CC_C, 0);
            EXPECT_EQ(run.tick_cc, run.micro_cc);
        }
    }
}

class EfLoadStoreTest : public ::testing::Test {
protected:
    void SetUp() override {
        bus.map_device(0, 0xFFFF, std::make_unique<microlind::devices::Memory>(0x10000, true));
    }

    uint32_t run(std::initializer_list<uint8_t> program, bool native = false) {
        uint16_t address = kStart;
        for (uint8_t byte : program) bus.write8(address++, byte);
        prime(cpu, native);
        return cpu.tick(bus).cycles;
    }

    microlind::Bus bus;
    microlind::Cpu cpu{CpuMode::HD6309};
};

TEST_F(EfLoadStoreTest, LdeImmediateSetsFlags) {
    EXPECT_EQ(run({0x11, 0x86, 0x80}), 3u);
    EXPECT_EQ(cpu.regs().e, 0x80);
    EXPECT_NE(cpu.regs().cc & microlind::CC_N, 0);
    EXPECT_EQ(cpu.regs().cc & microlind::CC_Z, 0);
    EXPECT_EQ(cpu.regs().md & 0x40, 0); // No illegal-instruction trap.
    EXPECT_EQ(cpu.regs().pc, kStart + 3);
}

TEST_F(EfLoadStoreTest, LdfDirectAndExtendedReadMemory) {
    bus.write8(0x0042, 0x00);
    EXPECT_EQ(run({0x11, 0xD6, 0x42}), 5u);
    EXPECT_EQ(cpu.regs().f, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_Z, 0);

    bus.write8(0x3456, 0x5A);
    EXPECT_EQ(run({0x11, 0xF6, 0x34, 0x56}, true), 5u);
    EXPECT_EQ(cpu.regs().f, 0x5A);
}

TEST_F(EfLoadStoreTest, SteAndStfWriteMemory) {
    cpu.regs().e = 0x12;
    EXPECT_EQ(run({0x11, 0x97, 0x40}, true), 4u); // STE direct, native
    EXPECT_EQ(bus.peek8(0x0040), 0x12);

    prime(cpu, false);
    cpu.regs().e = 0x12;
    cpu.regs().f = 0x34;
    uint16_t address = kStart;
    for (uint8_t byte : {0x11, 0xB7, 0x50, 0x00}) bus.write8(address++, byte);
    EXPECT_EQ(cpu.tick(bus).cycles, 6u);
    EXPECT_EQ(bus.peek8(0x5000), 0x12);

    prime(cpu, false);
    cpu.regs().f = 0x34;
    address = kStart;
    for (uint8_t byte : {0x11, 0xE7, 0x84}) bus.write8(address++, byte); // STF ,X
    EXPECT_EQ(cpu.tick(bus).cycles, 5u);
    EXPECT_EQ(bus.peek8(0x2000), 0x34);
}

TEST_F(EfLoadStoreTest, IndexedLdeUsesIndexedTiming) {
    bus.write8(0x2000, 0x7F);
    EXPECT_EQ(run({0x11, 0xA6, 0x84}), 5u); // LDE ,X
    EXPECT_EQ(cpu.regs().e, 0x7F);
}

TEST(EfLoadStoreMc6809Test, IsRejectedOnMc6809) {
    microlind::Bus bus;
    bus.map_device(0, 0xFFFF, std::make_unique<microlind::devices::Memory>(0x10000, true));
    load_program(bus, {0x11, 0x86});
    bus.write8(kStart + 2, 0x55);
    microlind::Cpu cpu(CpuMode::MC6809);
    prime(cpu, false);
    cpu.tick(bus);
    EXPECT_NE(cpu.regs().e, 0x55);
}

// A VIA timer read in the middle of an instruction must see the same device
// time whether the instruction runs whole (Run) or micro-stepped.
microlind::Simulator via_sim() {
    microlind::Simulator sim(CpuMode::HD6309, 1'000'000);
    sim.map_device(0x0000, 0xF41F, std::make_unique<microlind::devices::Memory>(0xF420, true));
    sim.map_device(0xF420, 0xF42F, std::make_unique<microlind::devices::W65C22>());
    sim.map_device(0xF430, 0xFFFF, std::make_unique<microlind::devices::Memory>(0x10000 - 0xF430, true));
    uint16_t address = kStart;
    for (uint8_t byte : {0xB6, 0xF4, 0x24}) sim.bus().write8(address++, byte); // LDA $F424 (T1C-L)
    sim.bus().write8(0xF426, 0x40); // T1 latch low
    sim.bus().write8(0xF425, 0x00); // T1 counter high: load and start
    prime(sim.cpu(), false);
    return sim;
}

TEST(DeviceTimingTest, RunAndMicroStepSeeSameDeviceTimeMidInstruction) {
    auto run = via_sim();
    run.tick();
    const uint8_t run_value = run.cpu().regs().a;

    auto micro = via_sim();
    for (int guard = 0; guard < 16; ++guard) {
        if (micro.tick_microcycle().instruction_complete) break;
    }
    const uint8_t micro_value = micro.cpu().regs().a;

    EXPECT_EQ(run_value, micro_value);
    EXPECT_LT(run_value, 0x40); // The timer advanced before the read cycle.
    EXPECT_EQ(run.bus().peek8(0xF424), micro.bus().peek8(0xF424));
    EXPECT_EQ(run.clock().total_cycles(), micro.clock().total_cycles());
}

} // namespace
