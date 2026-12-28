#include <array>
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "microlind/bus.hpp"
#include "microlind/cpu.hpp"
#include "microlind/devices/interrupt_controller.hpp"
#include "microlind/devices/memory.hpp"
#include "microlind/devices/parallel.hpp"
#include "microlind/devices/serial.hpp"
#include "microlind/devices/vdc.hpp"
#include "microlind/simulator.hpp"

#include "test_harness.hpp"

namespace {

void write_bytes(microlind::Bus& bus, uint16_t address, std::initializer_list<uint8_t> bytes) {
    for (uint8_t byte : bytes) {
        bus.write8(address++, byte);
    }
}

void write_bytes(microlind::Bus& bus, uint16_t address, const std::vector<uint8_t>& bytes) {
    for (uint8_t byte : bytes) {
        bus.write8(address++, byte);
    }
}

void prime_hd6309_test_state(microlind::Bus& bus, microlind::Cpu& cpu) {
    bus.write8(0xFFF0, 0x34);
    bus.write8(0xFFF1, 0x56);
    bus.write8(0x0020, 0x12);
    bus.write8(0x0021, 0x34);
    bus.write8(0x1234, 0x56);
    bus.write8(0x1235, 0x78);
    bus.write8(0x2000, 0x12);
    bus.write8(0x2001, 0x34);
    bus.write8(0x9000, 0x12);
    bus.write8(0x9001, 0x34);
    bus.write8(0xA000, 0x78);
    bus.write8(0xA001, 0x56);

    auto& regs = cpu.regs();
    regs.a = 0x12;
    regs.b = 0x34;
    regs.e = 0x00;
    regs.f = 0x01;
    regs.dp = 0x00;
    regs.cc = 0x00;
    regs.md = 0x00;
    regs.x = 0x2000;
    regs.y = 0x2100;
    regs.u = 0xA000;
    regs.s = 0x9002;
}

void map_memory_around_irq_register(microlind::Bus& bus) {
    ASSERT_FALSE(bus.map_device(0x0000, 0xF403, std::make_unique<microlind::devices::Memory>(0xF404, true)));
    ASSERT_FALSE(bus.map_device(0xF405, 0xFFFF, std::make_unique<microlind::devices::Memory>(0x0BFB, true)));
}

TEST(InterruptControllerTest, ReportsPendingLevelAndMaskAndAssertsAboveMask) {
    bool irq_line = false;
    microlind::devices::InterruptController irq([&](bool asserted) {
        irq_line = asserted;
    });

    EXPECT_EQ(irq.peek8(0), 0xF0);
    EXPECT_FALSE(irq.irq_asserted());
    EXPECT_FALSE(irq_line);

    irq.write8(0, 0x20);
    EXPECT_EQ(irq.mask(), 0x02);
    EXPECT_EQ(irq.peek8(0), 0x20);

    irq.request(2);
    EXPECT_EQ(irq.pending_level(), 0x02);
    EXPECT_FALSE(irq.irq_asserted());
    EXPECT_FALSE(irq_line);

    irq.request(3);
    EXPECT_EQ(irq.pending_level(), 0x03);
    EXPECT_EQ(irq.read8(0), 0x23);
    EXPECT_TRUE(irq.irq_asserted());
    EXPECT_TRUE(irq_line);

    irq.write8(0, 0x40);
    EXPECT_EQ(irq.peek8(0), 0x43);
    EXPECT_FALSE(irq.irq_asserted());
    EXPECT_FALSE(irq_line);

    irq.write8(0, 0x10);
    EXPECT_TRUE(irq.irq_asserted());
    irq.clear(3);
    EXPECT_EQ(irq.peek8(0), 0x12);
    EXPECT_TRUE(irq.irq_asserted());
    EXPECT_TRUE(irq_line);

    irq.clear(2);
    EXPECT_EQ(irq.peek8(0), 0x10);
    EXPECT_FALSE(irq.irq_asserted());
    EXPECT_FALSE(irq_line);
}

TEST(InterruptControllerTest, TracksIndependentRequestLevels) {
    bool irq_line = false;
    microlind::devices::InterruptController irq([&](bool asserted) {
        irq_line = asserted;
    });

    irq.write8(0, 0x20);

    irq.request(1);
    EXPECT_EQ(irq.request_mask(), 0x0002);
    EXPECT_EQ(irq.pending_level(), 1);
    EXPECT_FALSE(irq.irq_asserted());
    EXPECT_FALSE(irq_line);

    irq.request(4);
    EXPECT_EQ(irq.request_mask(), 0x0012);
    EXPECT_EQ(irq.pending_level(), 4);
    EXPECT_TRUE(irq.irq_asserted());
    EXPECT_TRUE(irq_line);

    irq.clear(4);
    EXPECT_EQ(irq.request_mask(), 0x0002);
    EXPECT_EQ(irq.pending_level(), 1);
    EXPECT_FALSE(irq.irq_asserted());
    EXPECT_FALSE(irq_line);

    irq.request(3);
    EXPECT_EQ(irq.pending_level(), 3);
    EXPECT_TRUE(irq.irq_asserted());
    EXPECT_TRUE(irq_line);

    irq.clear(1);
    EXPECT_EQ(irq.pending_level(), 3);
    EXPECT_TRUE(irq.irq_asserted());
    EXPECT_TRUE(irq_line);

    irq.clear(3);
    EXPECT_EQ(irq.request_mask(), 0x0000);
    EXPECT_EQ(irq.pending_level(), 0);
    EXPECT_FALSE(irq.irq_asserted());
    EXPECT_FALSE(irq_line);
}

TEST(SerialDeviceTest, OutputPortControlsRgbLed) {
    microlind::devices::XR88C92 serial;

    serial.write8(0x0E, 0x50);
    EXPECT_EQ(serial.output_port(), 0x50);
    auto led = serial.rgb_led();
    EXPECT_TRUE(led.red);
    EXPECT_FALSE(led.green);
    EXPECT_TRUE(led.blue);

    serial.write8(0x0E, 0x20);
    EXPECT_EQ(serial.output_port(), 0x70);
    led = serial.rgb_led();
    EXPECT_TRUE(led.red);
    EXPECT_TRUE(led.green);
    EXPECT_TRUE(led.blue);

    serial.write8(0x0F, 0x50);
    EXPECT_EQ(serial.output_port(), 0x20);
    EXPECT_EQ(serial.read8(0x0E), 0x20);
    EXPECT_EQ(serial.peek8(0x0F), 0x20);
    led = serial.rgb_led();
    EXPECT_FALSE(led.red);
    EXPECT_TRUE(led.green);
    EXPECT_FALSE(led.blue);
}

TEST(SerialDeviceTest, RxReadyInterruptFollowsImrAndFifo) {
    bool irq_line = false;
    microlind::devices::XR88C92 serial(nullptr, [&](bool asserted) {
        irq_line = asserted;
    });

    EXPECT_EQ(serial.interrupt_status() & 0x01, 0x01);
    EXPECT_FALSE(serial.irq_asserted());
    EXPECT_FALSE(irq_line);

    serial.write8(0x05, 0x02);
    EXPECT_FALSE(serial.irq_asserted());
    EXPECT_FALSE(irq_line);

    serial.inject_rx(0x41);
    EXPECT_TRUE(serial.irq_asserted());
    EXPECT_TRUE(irq_line);
    EXPECT_EQ(serial.read8(0x05) & 0x02, 0x02);

    EXPECT_EQ(serial.read8(0x03), 0x41);
    EXPECT_FALSE(serial.irq_asserted());
    EXPECT_FALSE(irq_line);

    serial.write8(0x05, 0x01);
    EXPECT_TRUE(serial.irq_asserted());
    EXPECT_TRUE(irq_line);

    serial.write8(0x05, 0x00);
    EXPECT_FALSE(serial.irq_asserted());
    EXPECT_FALSE(irq_line);
}

TEST(SerialDeviceTest, SerialIrqCanDriveInterruptController) {
    bool cpu_irq_line = false;
    microlind::devices::InterruptController irq([&](bool asserted) {
        cpu_irq_line = asserted;
    });
    microlind::devices::XR88C92 serial(nullptr, [&](bool asserted) {
        if (asserted) {
            irq.request(1);
        } else {
            irq.clear(1);
        }
    });

    irq.write8(0, 0x00);
    serial.write8(0x05, 0x02);
    EXPECT_FALSE(cpu_irq_line);

    serial.inject_rx(0x41);
    EXPECT_EQ(irq.pending_level(), 1);
    EXPECT_TRUE(cpu_irq_line);

    EXPECT_EQ(serial.read8(0x03), 0x41);
    EXPECT_EQ(irq.pending_level(), 0);
    EXPECT_FALSE(cpu_irq_line);
}

TEST(ParallelDeviceTest, PortsRespectDataDirectionRegisters) {
    microlind::devices::W65C22 via;

    EXPECT_EQ(via.peek8(0x01), 0xFF);
    via.set_port_a_input(0xA5);
    via.write8(0x03, 0xF0); // DDRA
    via.write8(0x01, 0x3C); // ORA

    EXPECT_EQ(via.ddr_a(), 0xF0);
    EXPECT_EQ(via.output_a(), 0x3C);
    EXPECT_EQ(via.peek8(0x01), 0x35);

    via.set_port_b_input(0xF0);
    via.write8(0x02, 0x0F); // DDRB
    via.write8(0x00, 0xA5); // ORB
    EXPECT_EQ(via.peek8(0x00), 0xF5);
}

TEST(ParallelDeviceTest, TimerInterruptFollowsIerAndIfr) {
    bool irq_line = false;
    microlind::devices::W65C22 via([&](bool asserted) {
        irq_line = asserted;
    });

    via.write8(0x0E, 0xC0); // enable timer 1 IRQ
    via.write8(0x04, 0x02);
    via.write8(0x05, 0x00);
    EXPECT_FALSE(via.irq_asserted());

    via.tick(3);
    EXPECT_TRUE(via.irq_asserted());
    EXPECT_TRUE(irq_line);
    EXPECT_EQ(via.ifr() & 0xC0, 0xC0);

    via.write8(0x0D, 0x40);
    EXPECT_FALSE(via.irq_asserted());
    EXPECT_FALSE(irq_line);
    EXPECT_EQ(via.ifr() & 0x40, 0x00);
}

TEST(ParallelDeviceTest, Timer1OneShotDrivesPb7LowThenHigh) {
    microlind::devices::W65C22 via;

    via.write8(0x02, 0x80); // DDRB: PB7 is an output
    via.write8(0x00, 0x80); // ORB: PB7 latch starts high
    via.write8(0x0B, 0x80); // ACR: T1 one-shot output on PB7
    const uint64_t transitions_before_pulse = via.pb7_transition_count();
    via.write8(0x04, 0x02); // T1 low latch
    via.write8(0x05, 0x00); // T1 high/counter load starts the pulse

    EXPECT_TRUE(via.timer1_pb7_output_enabled());
    EXPECT_FALSE(via.timer1_free_running());
    EXPECT_FALSE(via.pb7_pin_level());
    EXPECT_EQ(via.peek8(0x00) & 0x80, 0x00);

    via.tick(2);
    EXPECT_FALSE(via.pb7_pin_level());
    via.tick(1);
    EXPECT_TRUE(via.pb7_pin_level());
    EXPECT_FALSE(via.timer1_running());
    EXPECT_EQ(via.ifr() & 0x40, 0x40);
    EXPECT_EQ(via.pb7_transition_count(), transitions_before_pulse + 2u);

    via.write8(0x0B, 0x00); // Return PB7 to the ORB latch.
    EXPECT_TRUE(via.pb7_pin_level());
    EXPECT_EQ(via.output_b() & 0x80, 0x80);
}

TEST(ParallelDeviceTest, Timer1FreeRunTogglesPb7AtEveryTimeout) {
    microlind::devices::W65C22 via;

    via.write8(0x00, 0x80); // Keep PB7 high while output control is configured.
    via.write8(0x02, 0x80); // DDRB
    via.write8(0x0B, 0xC0); // ACR: T1 free-run square wave on PB7
    via.write8(0x04, 0x01);
    via.write8(0x05, 0x00);

    EXPECT_FALSE(via.pb7_pin_level());
    EXPECT_EQ(via.timer1_counter(), 1u);
    EXPECT_EQ(via.timer1_latch(), 1u);

    via.tick(2);
    EXPECT_TRUE(via.pb7_pin_level());
    EXPECT_TRUE(via.timer1_running());
    EXPECT_EQ(via.timer1_counter(), 0xFFFFu); // One FFFF cycle before reload.

    // Free-run periods are N+2 cycles (W65C22 datasheet, Figure 2-4).
    via.tick(2);
    EXPECT_TRUE(via.pb7_pin_level());
    EXPECT_EQ(via.timer1_counter(), 0u);
    via.tick(1);
    EXPECT_FALSE(via.pb7_pin_level());
    EXPECT_EQ(via.pb7_transition_count(), 3u); // Load, then two timeouts

    via.tick(3);
    EXPECT_TRUE(via.pb7_pin_level());
    EXPECT_EQ(via.pb7_transition_count(), 4u);
}

TEST(ParallelDeviceTest, Pb7TimerOutputStillHonorsDdrb) {
    microlind::devices::W65C22 via;

    via.set_port_b_input(0x80);
    via.write8(0x0B, 0xC0);
    via.write8(0x04, 0x00);
    via.write8(0x05, 0x00);

    EXPECT_FALSE(via.timer1_pb7_level());
    EXPECT_TRUE(via.pb7_pin_level());
    EXPECT_EQ(via.pb7_transition_count(), 0u);

    via.write8(0x02, 0x80);
    EXPECT_FALSE(via.pb7_pin_level());
    EXPECT_EQ(via.pb7_transition_count(), 1u);
}

TEST(ParallelDeviceTest, WritingTimer1HighLatchClearsInterruptFlag) {
    microlind::devices::W65C22 via;

    via.write8(0x04, 0x00);
    via.write8(0x05, 0x00);
    via.tick(1);
    ASSERT_EQ(via.ifr() & 0x40, 0x40);

    via.write8(0x07, 0x12);
    EXPECT_EQ(via.ifr() & 0x40, 0x00);
    EXPECT_EQ(via.timer1_latch(), 0x1200);
}

// Reads n VRAM bytes through the device's side-effect-free copy.
std::vector<uint8_t> vram(const microlind::devices::Vdc8568& vdc, uint16_t address, std::size_t n) {
    std::vector<uint8_t> bytes(n);
    vdc.copy_vram(address, bytes);
    return bytes;
}

TEST(VdcDeviceTest, SelectsAndReadsWritableRegistersThroughTwoByteWindow) {
    microlind::devices::Vdc8568 vdc;

    EXPECT_EQ(vdc.read8(0x00) & 0x80, 0x80);

    vdc.write8(0x00, 0x06);
    EXPECT_EQ(vdc.read8(0x01), 25);

    vdc.write8(0x00, 0x1A);
    vdc.write8(0x01, 0x5A);
    EXPECT_EQ(vdc.peek8(0x01), 0x5A);
    EXPECT_EQ(vdc.registers()[0x1A], 0x5A);
}

TEST(VdcDeviceTest, DataRegisterAccessesPrivateVramAndIncrementsUpdateAddress) {
    microlind::devices::Vdc8568 vdc;

    vdc.write8(0x00, 0x12);
    vdc.write8(0x01, 0x20);
    vdc.write8(0x00, 0x13);
    vdc.write8(0x01, 0x00);
    vdc.write8(0x00, 0x1F);
    vdc.write8(0x01, 'A');
    EXPECT_EQ(vdc.update_address(), 0x2001);

    vdc.write8(0x00, 0x12);
    vdc.write8(0x01, 0x20);
    vdc.write8(0x00, 0x13);
    vdc.write8(0x01, 0x00);
    vdc.write8(0x00, 0x1F);
    EXPECT_EQ(vdc.peek8(0x01), 'A');
    EXPECT_EQ(vdc.update_address(), 0x2000);
    EXPECT_EQ(vdc.read8(0x01), 'A');
    EXPECT_EQ(vdc.update_address(), 0x2001);
}

TEST(VdcDeviceTest, BlockFillWritesWordCountBytesAndAdvancesUpdateAddress) {
    microlind::devices::Vdc8568 vdc;

    vdc.write8(0x00, 0x0C);
    vdc.write8(0x01, 0x20);
    vdc.write8(0x00, 0x0D);
    vdc.write8(0x01, 0x00);
    vdc.write8(0x00, 0x12);
    vdc.write8(0x01, 0x20);
    vdc.write8(0x00, 0x13);
    vdc.write8(0x01, 0x00);
    vdc.write8(0x00, 0x18);
    vdc.write8(0x01, 0x00); // fill mode
    vdc.write8(0x00, 0x1F);
    vdc.write8(0x01, 'X'); // first byte is the normal data-register write

    const uint64_t version_before_fill = vdc.frame_version();
    vdc.write8(0x00, 0x1E);
    vdc.write8(0x01, 3);

    const auto chars = vram(vdc, vdc.display_start(), 5);
    EXPECT_EQ(chars[0], 'X');
    EXPECT_EQ(chars[1], 'X');
    EXPECT_EQ(chars[2], 'X');
    EXPECT_EQ(chars[3], 'X');
    EXPECT_EQ(chars[4], 0x00);
    EXPECT_EQ(vdc.update_address(), 0x2004);
    EXPECT_EQ(vdc.frame_version(), version_before_fill + 1);
}

TEST(VdcDeviceTest, ZeroLengthBlockFillWrites256BytesAndWrapsVram) {
    microlind::devices::Vdc8568 vdc;

    vdc.write8(0x00, 0x0C);
    vdc.write8(0x01, 0xFF);
    vdc.write8(0x00, 0x0D);
    vdc.write8(0x01, 0xF0);
    vdc.write8(0x00, 0x12);
    vdc.write8(0x01, 0xFF);
    vdc.write8(0x00, 0x13);
    vdc.write8(0x01, 0xF0);
    vdc.write8(0x00, 0x1F);
    vdc.write8(0x01, '#');
    vdc.write8(0x00, 0x1E);
    vdc.write8(0x01, 0x00);

    const auto chars = vram(vdc, vdc.display_start(), 258);
    EXPECT_TRUE(std::all_of(chars.begin(), chars.begin() + 257, [](uint8_t value) { return value == '#'; }));
    EXPECT_EQ(chars[257], ' ');
    EXPECT_EQ(vdc.update_address(), 0x00F1);
}

TEST(VdcDeviceTest, DataRegisterIgnoresDisplayRowAddressIncrement) {
    microlind::devices::Vdc8568 vdc;

    vdc.write8(0x00, 0x1B);
    vdc.write8(0x01, 80);
    vdc.write8(0x00, 0x1F);
    vdc.write8(0x01, 'A');
    vdc.write8(0x01, 'B');

    const auto chars = vram(vdc, vdc.display_start(), 5);
    EXPECT_EQ(chars[0], 'A');
    EXPECT_EQ(chars[1], 'B');
    EXPECT_EQ(vdc.update_address(), 0x0002);
}

TEST(VdcDeviceTest, DisplaySnapshotReflectsDisplayRam) {
    microlind::devices::Vdc8568 vdc;

    vdc.write8(0x00, 0x12);
    vdc.write8(0x01, 0x00);
    vdc.write8(0x00, 0x13);
    vdc.write8(0x01, 0x00);
    vdc.write8(0x00, 0x1F);
    vdc.write8(0x01, 'H');
    vdc.write8(0x01, 'i');

    const auto chars = vram(vdc, vdc.display_start(), 5);
    EXPECT_EQ(chars[0], 'H');
    EXPECT_EQ(chars[1], 'i');
    EXPECT_EQ(chars[2], ' ');
}

TEST(VdcDeviceTest, AttributeSnapshotReflectsAttributeRamAndVisibleRegisterChanges) {
    microlind::devices::Vdc8568 vdc;

    vdc.write8(0x00, 0x14);
    vdc.write8(0x01, 0x20);
    vdc.write8(0x00, 0x15);
    vdc.write8(0x01, 0x00);
    vdc.write8(0x00, 0x12);
    vdc.write8(0x01, 0x20);
    vdc.write8(0x00, 0x13);
    vdc.write8(0x01, 0x00);
    vdc.write8(0x00, 0x1F);
    vdc.write8(0x01, 0xF9);
    vdc.write8(0x01, 0x42);

    const auto attrs = vram(vdc, vdc.attribute_start(), 2);
    EXPECT_EQ(attrs[0], 0xF9);
    EXPECT_EQ(attrs[1], 0x42);

    const uint64_t version = vdc.frame_version();
    for (const uint8_t visible_register : {0x09, 0x0A, 0x0B, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1C, 0x1D}) {
        vdc.write8(0x00, visible_register);
        vdc.write8(0x01, 0x01);
    }
    EXPECT_EQ(vdc.frame_version(), version + 10);
}

TEST(VdcDeviceTest, CharacterSnapshotUsesCharacterBaseRegister) {
    microlind::devices::Vdc8568 vdc;

    vdc.write8(0x00, 0x1C);
    vdc.write8(0x01, 0x40);
    EXPECT_EQ(vdc.character_start(), 0x4000);

    constexpr uint16_t glyph_address = 0x4000 + 65 * 16 + 3;
    vdc.write8(0x00, 0x12);
    vdc.write8(0x01, static_cast<uint8_t>(glyph_address >> 8));
    vdc.write8(0x00, 0x13);
    vdc.write8(0x01, static_cast<uint8_t>(glyph_address));
    vdc.write8(0x00, 0x1F);
    vdc.write8(0x01, 0x81);

    const auto characters = vram(vdc, vdc.character_start(), vdc.character_set_bytes());
    EXPECT_EQ(characters.size(), 8192u);
    EXPECT_EQ(characters[65 * 16 + 3], 0x81);

    // Cells taller than 16 scan lines use 32-byte glyphs in a 16 KiB set, so
    // CB13 ($1C bit 5) no longer selects the base.
    vdc.write8(0x00, 0x1C);
    vdc.write8(0x01, 0x60);
    EXPECT_EQ(vdc.character_start(), 0x6000);
    vdc.write8(0x00, 0x09);
    vdc.write8(0x01, 0x10);
    EXPECT_EQ(vdc.glyph_bytes(), 32u);
    EXPECT_EQ(vdc.character_start(), 0x4000);
    EXPECT_EQ(vdc.character_set_bytes(), 16384u);
}

TEST(CpuExecutionTest, HD6309InvalidOpcodeTrapsThroughFFF0Vector) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    bus.write8(0x0100, 0x15);
    bus.write8(0xFFF0, 0x12);
    bus.write8(0xFFF1, 0x34);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);

    cpu.regs().s = 0x8000;
    cpu.regs().cc = 0x00;
    cpu.regs().u = 0x7777;
    cpu.regs().a = 0x11;
    cpu.regs().b = 0x22;

    const auto result = cpu.tick(bus);
    // The trap stacks the entire frame like SWI, then vectors through $FFF0
    // (docs/A_Memo_on_the_secret_features_of_6309.txt, section 4).
    // Opcode fetch + 12 stack writes + vector + SWI's dead cycles.
    EXPECT_EQ(result.cycles, 19u);
    EXPECT_EQ(cpu.regs().pc, 0x1234);
    EXPECT_NE(cpu.regs().md & 0x40, 0);
    EXPECT_EQ(cpu.regs().s, 0x8000 - 12);
    EXPECT_EQ(cpu.regs().cc & (microlind::CC_E | microlind::CC_I | microlind::CC_F),
              microlind::CC_E | microlind::CC_I | microlind::CC_F);
    // Emulation frame, from S up: CC, A, B, DP, X, Y, U, PC.
    EXPECT_EQ(bus.read8(0x7FF4), microlind::CC_E); // stacked CC has E set
    EXPECT_EQ(bus.read8(0x7FF5), 0x11);
    EXPECT_EQ(bus.read8(0x7FF6), 0x22);
    EXPECT_EQ(bus.read8(0x7FFC), 0x77);
    EXPECT_EQ(bus.read8(0x7FFE), 0x01); // PC after the opcode: $0101
    EXPECT_EQ(bus.read8(0x7FFF), 0x01);
}

TEST(CpuExecutionTest, HD6309NativeTrapStacksWAndRtiReturns) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x15, 0x12});  // illegal, NOP
    write_bytes(bus, 0x4000, {0x3B});        // trap handler: RTI
    bus.write8(0xFFF0, 0x40);
    bus.write8(0xFFF1, 0x00);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().md = 0x01;
    cpu.regs().s = 0x8000;
    cpu.regs().cc = 0x00;
    cpu.regs().e = 0x33;
    cpu.regs().f = 0x44;

    EXPECT_EQ(cpu.tick(bus).cycles, 21u);
    EXPECT_EQ(cpu.regs().s, 0x8000 - 14);
    EXPECT_EQ(bus.read8(0x7FF5), 0x33); // W stacked after DP: E, F
    EXPECT_EQ(bus.read8(0x7FF6), 0x44);
    cpu.regs().e = 0;
    cpu.regs().f = 0;
    cpu.tick(bus); // RTI restores the entire frame (E set)
    EXPECT_EQ(cpu.regs().pc, 0x0101);
    EXPECT_EQ(cpu.regs().s, 0x8000);
    EXPECT_EQ(cpu.regs().e, 0x33);
    EXPECT_EQ(cpu.regs().f, 0x44);
}

TEST(CpuExecutionTest, ServicesIrqBeforeNextInstructionWhenUnmasked) {
    microlind::Bus bus;
    map_memory_around_irq_register(bus);
    bus.write8(0x0100, 0x12); // NOP must not execute before IRQ service.
    bus.write8(0xFFF8, 0x12);
    bus.write8(0xFFF9, 0x34);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.regs().u = 0xCAFE;
    cpu.regs().y = 0x5678;
    cpu.regs().x = 0x1234;
    cpu.regs().dp = 0xAB;
    cpu.regs().b = 0x22;
    cpu.regs().a = 0x11;
    cpu.regs().cc = microlind::CC_C;
    cpu.set_irq_line(true);

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 19u);
    EXPECT_EQ(cpu.regs().pc, 0x1234);
    EXPECT_EQ(cpu.regs().s, 0x8FF4);
    EXPECT_NE(cpu.regs().cc & microlind::CC_I, 0);
    EXPECT_NE(cpu.regs().cc & microlind::CC_E, 0);

    EXPECT_EQ(bus.peek8(0x8FFF), 0x00);
    EXPECT_EQ(bus.peek8(0x8FFE), 0x01);
    EXPECT_EQ(bus.peek8(0x8FFD), 0xFE);
    EXPECT_EQ(bus.peek8(0x8FFC), 0xCA);
    EXPECT_EQ(bus.peek8(0x8FFB), 0x78);
    EXPECT_EQ(bus.peek8(0x8FFA), 0x56);
    EXPECT_EQ(bus.peek8(0x8FF9), 0x34);
    EXPECT_EQ(bus.peek8(0x8FF8), 0x12);
    EXPECT_EQ(bus.peek8(0x8FF7), 0xAB);
    EXPECT_EQ(bus.peek8(0x8FF6), 0x22);
    EXPECT_EQ(bus.peek8(0x8FF5), 0x11);
    EXPECT_EQ(bus.peek8(0x8FF4), microlind::CC_E | microlind::CC_C);
}

TEST(CpuExecutionTest, MaskedIrqDoesNotInterruptInstructionExecution) {
    microlind::Bus bus;
    map_memory_around_irq_register(bus);
    bus.write8(0x0100, 0x12); // NOP
    bus.write8(0xFFF8, 0x12);
    bus.write8(0xFFF9, 0x34);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.regs().cc = microlind::CC_I;
    cpu.set_irq_line(true);

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 2u);
    EXPECT_EQ(cpu.regs().pc, 0x0101);
    EXPECT_EQ(cpu.regs().s, 0x9000);
}

TEST(CpuExecutionTest, SimulatorIrqRegisterDrivesCpuIrqLine) {
    microlind::Simulator sim(microlind::CpuMode::HD6309, 1'000'000);
    map_memory_around_irq_register(sim.bus());
    auto irq = std::make_unique<microlind::devices::InterruptController>(
        [driver = microlind::InterruptLineDriver(sim.cpu().irq_line())](bool asserted) { driver.set(asserted); });
    auto* irq_raw = irq.get();
    ASSERT_FALSE(sim.map_device(0xF404, 0xF404, microlind::BusDeviceSelect::InterruptController, std::move(irq)));

    sim.bus().write8(0x0100, 0x12);
    sim.bus().write8(0xFFF8, 0x45);
    sim.bus().write8(0xFFF9, 0x67);
    sim.bus().write8(0xF404, 0x20);
    irq_raw->request(3);

    sim.cpu().set_pc(0x0100);
    sim.cpu().regs().s = 0x9000;
    sim.cpu().regs().cc = 0x00;

    const auto result = sim.tick();
    EXPECT_EQ(result.cycles, 19u);
    EXPECT_TRUE(sim.cpu().irq_line_asserted());
    EXPECT_EQ(sim.cpu().regs().pc, 0x4567);
    EXPECT_EQ(sim.bus().peek8(0xF404), 0x23);
}

TEST(CpuExecutionTest, ResetMasksIrqAndFirq) {
    microlind::Bus bus;
    map_memory_around_irq_register(bus);
    bus.write8(0x0100, 0x12); // NOP

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.regs().cc = 0x00;
    cpu.reset();
    EXPECT_EQ(cpu.regs().cc, microlind::CC_I | microlind::CC_F);

    cpu.set_pc(0x0100);
    cpu.set_firq_line(true);
    cpu.tick(bus);
    EXPECT_EQ(cpu.regs().pc, 0x0101); // NOP executed, FIRQ not taken.
}

TEST(CpuExecutionTest, ServicesFirqWithShortFrameAndMaskBits) {
    microlind::Bus bus;
    map_memory_around_irq_register(bus);
    bus.write8(0x0100, 0x12);
    bus.write8(0xFFF6, 0x34);
    bus.write8(0xFFF7, 0x56);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.regs().cc = microlind::CC_C;
    cpu.set_firq_line(true);

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 10u);
    EXPECT_EQ(cpu.regs().pc, 0x3456);
    EXPECT_EQ(cpu.regs().s, 0x8FFD);
    EXPECT_EQ(cpu.regs().cc, microlind::CC_I | microlind::CC_F | microlind::CC_C);
    EXPECT_EQ(bus.peek8(0x8FFF), 0x00);
    EXPECT_EQ(bus.peek8(0x8FFE), 0x01);
    EXPECT_EQ(bus.peek8(0x8FFD), microlind::CC_C);
}

TEST(CpuExecutionTest, NmiHasPriorityAndUsesFullFrame) {
    microlind::Bus bus;
    map_memory_around_irq_register(bus);
    bus.write8(0xFFFC, 0x77);
    bus.write8(0xFFFD, 0x88);
    bus.write8(0xFFF6, 0x34);
    bus.write8(0xFFF7, 0x56);
    bus.write8(0xFFF8, 0x12);
    bus.write8(0xFFF9, 0x34);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.regs().u = 0xCAFE;
    cpu.regs().cc = microlind::CC_I | microlind::CC_F | microlind::CC_C;
    cpu.set_irq_line(true);
    cpu.set_firq_line(true);
    cpu.set_nmi_line(true);

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 19u);
    EXPECT_EQ(cpu.regs().pc, 0x7788);
    EXPECT_EQ(cpu.regs().s, 0x8FF4);
    EXPECT_EQ(cpu.regs().cc, microlind::CC_E | microlind::CC_I | microlind::CC_F | microlind::CC_C);
    EXPECT_EQ(bus.peek8(0x8FFF), 0x00);
    EXPECT_EQ(bus.peek8(0x8FFE), 0x01);
    EXPECT_EQ(bus.peek8(0x8FFC), 0xCA);
    EXPECT_EQ(bus.peek8(0x8FFD), 0xFE);
    EXPECT_EQ(bus.peek8(0x8FF4), microlind::CC_E | microlind::CC_I | microlind::CC_F | microlind::CC_C);
}

TEST(CpuExecutionTest, NmiIsEdgeLatchedUntilServiced) {
    microlind::Bus bus;
    map_memory_around_irq_register(bus);
    bus.write8(0xFFFC, 0x02);
    bus.write8(0xFFFD, 0x00);
    bus.write8(0x0200, 0x12); // NOP after first NMI.

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.set_nmi_line(true);
    EXPECT_TRUE(cpu.nmi_line_asserted());
    EXPECT_TRUE(cpu.nmi_latched());

    const auto first = cpu.tick(bus);
    EXPECT_EQ(first.cycles, 19u);
    EXPECT_EQ(cpu.regs().pc, 0x0200);
    EXPECT_TRUE(cpu.nmi_line_asserted());
    EXPECT_FALSE(cpu.nmi_latched());

    const auto nop = cpu.tick(bus);
    EXPECT_EQ(nop.cycles, 2u);
    EXPECT_EQ(cpu.regs().pc, 0x0201);
    EXPECT_FALSE(cpu.nmi_latched());

    cpu.set_nmi_line(false);
    EXPECT_FALSE(cpu.nmi_line_asserted());
    EXPECT_FALSE(cpu.nmi_latched());
    cpu.set_nmi_line(true);
    EXPECT_TRUE(cpu.nmi_latched());
}

TEST(InterruptLineTest, IsWiredOrAcrossDrivers) {
    auto line = std::make_shared<microlind::InterruptLine>();
    microlind::InterruptLineDriver first(line);
    microlind::InterruptLineDriver second(line);
    first.set(true);
    second.set(true);
    first.set(false);
    EXPECT_TRUE(line->asserted()); // Still held by the second driver.
    second.set(false);
    EXPECT_FALSE(line->asserted());
    EXPECT_EQ(line->rising_edges(), 1u);
}

TEST(CpuExecutionTest, DeviceAndCpuDriveTheSameIrqLine) {
    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    microlind::InterruptLineDriver device(cpu.irq_line());
    device.set(true);
    EXPECT_TRUE(cpu.irq_line_asserted());
    cpu.set_irq_line(true);
    device.set(false);
    EXPECT_TRUE(cpu.irq_line_asserted());
    cpu.set_irq_line(false);
    EXPECT_FALSE(cpu.irq_line_asserted());
}

TEST(CpuExecutionTest, ShortNmiPulseIsLatchedAndResetForgetsIt) {
    microlind::Bus bus;
    map_memory_around_irq_register(bus);
    bus.write8(0xFFFC, 0x02);
    bus.write8(0xFFFD, 0x00);
    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    microlind::InterruptLineDriver nmi(cpu.nmi_line());
    nmi.set(true);
    nmi.set(false); // Pulse ends before the instruction boundary.
    EXPECT_FALSE(cpu.nmi_line_asserted());
    EXPECT_TRUE(cpu.nmi_latched());
    cpu.reset();
    EXPECT_FALSE(cpu.nmi_latched());
    nmi.set(true);
    nmi.set(false);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.tick(bus);
    EXPECT_EQ(cpu.regs().pc, 0x0200);
    EXPECT_FALSE(cpu.nmi_latched());
}

TEST(CpuExecutionTest, NativeInterruptFrameStoresWAndRtiRestoresIt) {
    microlind::Bus bus;
    map_memory_around_irq_register(bus);
    bus.write8(0xFFF8, 0x03);
    bus.write8(0xFFF9, 0x00);
    bus.write8(0x0300, 0x3B); // RTI

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.regs().u = 0xCAFE;
    cpu.regs().y = 0x5678;
    cpu.regs().x = 0x1234;
    cpu.regs().dp = 0xAB;
    cpu.regs().e = 0x33;
    cpu.regs().f = 0x44;
    cpu.regs().b = 0x22;
    cpu.regs().a = 0x11;
    cpu.regs().md = 0x01;
    cpu.regs().cc = microlind::CC_C;
    cpu.set_irq_line(true);

    const auto irq_result = cpu.tick(bus);
    EXPECT_EQ(irq_result.cycles, 21u);
    EXPECT_EQ(cpu.regs().pc, 0x0300);
    EXPECT_EQ(cpu.regs().s, 0x8FF2);
    EXPECT_EQ(bus.peek8(0x8FF7), 0xAB);
    EXPECT_EQ(bus.peek8(0x8FF6), 0x44);
    EXPECT_EQ(bus.peek8(0x8FF5), 0x33);
    EXPECT_EQ(bus.peek8(0x8FF2), microlind::CC_E | microlind::CC_C);

    cpu.set_irq_line(false);
    cpu.regs().a = 0;
    cpu.regs().b = 0;
    cpu.regs().e = 0;
    cpu.regs().f = 0;
    cpu.regs().dp = 0;
    cpu.regs().x = 0;
    cpu.regs().y = 0;
    cpu.regs().u = 0;
    const auto rti_result = cpu.tick(bus);
    EXPECT_EQ(rti_result.cycles, 17u);
    EXPECT_EQ(cpu.regs().pc, 0x0100);
    EXPECT_EQ(cpu.regs().s, 0x9000);
    EXPECT_EQ(cpu.regs().a, 0x11);
    EXPECT_EQ(cpu.regs().b, 0x22);
    EXPECT_EQ(cpu.regs().e, 0x33);
    EXPECT_EQ(cpu.regs().f, 0x44);
    EXPECT_EQ(cpu.regs().dp, 0xAB);
    EXPECT_EQ(cpu.regs().x, 0x1234);
    EXPECT_EQ(cpu.regs().y, 0x5678);
    EXPECT_EQ(cpu.regs().u, 0xCAFE);
}

TEST(CpuExecutionTest, TfmReportsWideCycleCounts) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x11, 0x38, 0x12}); // TFM X+,Y+
    for (uint16_t i = 0; i < 0x0100; ++i) {
        bus.write8(static_cast<uint16_t>(0x2000 + i), static_cast<uint8_t>(i));
    }

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().x = 0x2000;
    cpu.regs().y = 0x3000;
    cpu.regs().e = 0x01;
    cpu.regs().f = 0x00;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 774u);
    EXPECT_EQ(cpu.regs().pc, 0x0103);
    EXPECT_EQ(cpu.regs().x, 0x2100);
    EXPECT_EQ(cpu.regs().y, 0x3100);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_EQ(cpu.regs().f, 0x00);
    EXPECT_EQ(bus.peek8(0x3000), 0x00);
    EXPECT_EQ(bus.peek8(0x30FF), 0xFF);
}

TEST(CpuExecutionTest, MC6809DoesNotExecuteHD6309SingleByteOpcode) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    bus.write8(0x0100, 0xCD);
    bus.write8(0x0101, 0x12);
    bus.write8(0x0102, 0x34);
    bus.write8(0x0103, 0x56);
    bus.write8(0x0104, 0x78);

    microlind::Cpu cpu(microlind::CpuMode::MC6809);
    cpu.set_pc(0x0100);

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 1u);
    EXPECT_EQ(cpu.regs().pc, 0x0101);
    EXPECT_EQ(cpu.regs().a, 0x00);
    EXPECT_EQ(cpu.regs().b, 0x00);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_EQ(cpu.regs().f, 0x00);
    EXPECT_EQ(cpu.regs().md & 0x40, 0);
}

TEST(CpuExecutionTest, MC6809DoesNotExecuteHD6309PrefixedOpcode) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    bus.write8(0x0200, 0x10);
    bus.write8(0x0201, 0x30);
    bus.write8(0x0202, 0x01);

    microlind::Cpu cpu(microlind::CpuMode::MC6809);
    cpu.set_pc(0x0200);
    cpu.regs().a = 0x00;
    cpu.regs().b = 0x02;
    cpu.regs().x = 0x1000;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 2u); // prefix and opcode fetches
    EXPECT_EQ(cpu.regs().pc, 0x0202);
    EXPECT_EQ(cpu.regs().x, 0x1000);
    EXPECT_EQ(cpu.regs().md & 0x40, 0);
}

TEST(CpuExecutionTest, MC6809DoesNotExecuteNewHD6309DRegisterOpcode) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0200, {0x10, 0x84, 0x0F, 0x0F});

    microlind::Cpu cpu(microlind::CpuMode::MC6809);
    cpu.set_pc(0x0200);
    cpu.regs().a = 0xFF;
    cpu.regs().b = 0xFF;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 2u); // prefix and opcode fetches
    EXPECT_EQ(cpu.regs().pc, 0x0202);
    EXPECT_EQ(cpu.regs().a, 0xFF);
    EXPECT_EQ(cpu.regs().b, 0xFF);
}

TEST(CpuExecutionTest, HD6309ExecutesHD6309SingleByteOpcode) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    bus.write8(0x0100, 0xCD);
    bus.write8(0x0101, 0x12);
    bus.write8(0x0102, 0x34);
    bus.write8(0x0103, 0x56);
    bus.write8(0x0104, 0x78);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 5u);
    EXPECT_EQ(cpu.regs().pc, 0x0105);
    EXPECT_EQ(cpu.regs().a, 0x12);
    EXPECT_EQ(cpu.regs().b, 0x34);
    EXPECT_EQ(cpu.regs().e, 0x56);
    EXPECT_EQ(cpu.regs().f, 0x78);
}

TEST(CpuExecutionTest, SexSignExtendsBIntoD) {
    struct Case {
        uint8_t initial_b;
        uint16_t expected_d;
        uint8_t expected_cc;
    };

    const Case cases[] = {
        {0x80, 0xFF80, static_cast<uint8_t>(microlind::CC_N | microlind::CC_V | microlind::CC_C)},
        {0x7F, 0x007F, static_cast<uint8_t>(microlind::CC_V | microlind::CC_C)},
        {0x00, 0x0000, static_cast<uint8_t>(microlind::CC_Z | microlind::CC_V | microlind::CC_C)},
    };

    for (const auto& test : cases) {
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, {0x1D});

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().a = 0x12;
        cpu.regs().b = test.initial_b;
        cpu.regs().cc = static_cast<uint8_t>(microlind::CC_V | microlind::CC_C);

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, 2u);
        EXPECT_EQ(static_cast<uint16_t>((cpu.regs().a << 8) | cpu.regs().b), test.expected_d);
        EXPECT_EQ(cpu.regs().cc, test.expected_cc);
    }
}

TEST(CpuExecutionTest, LbraUsesSignedSixteenBitOffsetAndWraps) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0xFF34, {0x16, 0x00, 0xC9});

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0xFF34);

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 5u);
    EXPECT_EQ(cpu.regs().pc, 0x0000);
    EXPECT_EQ(cpu.regs().md & 0x40, 0);
}

TEST(CpuExecutionTest, LbraUsesNativeHD6309Timing) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x16, 0xFF, 0xFD});

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().md = 0x01;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 4u);
    EXPECT_EQ(cpu.regs().pc, 0x0100);
}

TEST(CpuExecutionTest, BrnConsumesOffsetWithoutBranching) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x21, 0x7F});

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 3u);
    EXPECT_EQ(cpu.regs().pc, 0x0102);
}

TEST(CpuExecutionTest, PrefixedLongBranchesUseSignedWordOffsetAndConditionTiming) {
    struct LongBranchCase {
        std::string name;
        std::vector<uint8_t> program;
        uint8_t cc{};
        uint8_t expected_cycles{};
        uint16_t expected_pc{};
    };

    const LongBranchCase cases[] = {
        {"LBRN never", {0x10, 0x21, 0x00, 0x03}, 0x00, 5, 0x0104},
        {"LBNE taken", {0x10, 0x26, 0x00, 0x03}, 0x00, 6, 0x0107},
        {"LBNE not taken", {0x10, 0x26, 0x00, 0x03}, microlind::CC_Z, 5, 0x0104},
        {"LBEQ taken backward", {0x10, 0x27, 0xFF, 0xFC}, microlind::CC_Z, 6, 0x0100},
        {"LBMI taken wrap", {0x10, 0x2B, 0xFE, 0xF0}, microlind::CC_N, 6, 0xFFF4},
        {"LBGT not taken", {0x10, 0x2E, 0x00, 0x03}, microlind::CC_Z, 5, 0x0104},
        {"LBLE taken", {0x10, 0x2F, 0x00, 0x03}, microlind::CC_Z, 6, 0x0107},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.program);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().cc = test.cc;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, test.expected_pc);
    }
}

TEST(CpuExecutionTest, JmpDirectAndExtendedUseNativeHD6309Timing) {
    struct JumpCase {
        std::string name;
        std::vector<uint8_t> bytes;
        uint8_t dp{};
        uint8_t md{};
        uint8_t expected_cycles{};
        uint16_t expected_pc{};
    };

    const JumpCase cases[] = {
        {"JMP direct emulation", {0x0E, 0x34}, 0x12, 0x00, 3, 0x1234},
        {"JMP direct native", {0x0E, 0x34}, 0x12, 0x01, 2, 0x1234},
        {"JMP extended emulation", {0x7E, 0x20, 0x40}, 0x00, 0x00, 4, 0x2040},
        {"JMP extended native", {0x7E, 0x20, 0x40}, 0x00, 0x01, 3, 0x2040},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.bytes);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().dp = test.dp;
        cpu.regs().md = test.md;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, test.expected_pc);
    }
}

TEST(CpuExecutionTest, RegisterUnaryInstructionsUseNativeHD6309TimingAndSetFlags) {
    struct ClearCase {
        std::string name;
        uint8_t opcode{};
        uint8_t md{};
        uint8_t expected_cycles{};
        bool target_a{};
        uint8_t initial_target{};
        uint8_t initial_other{};
        uint8_t expected_target{};
        bool expect_z{};
        bool expect_n{};
        bool expect_v{};
        bool expect_carry{};
    };

    const ClearCase cases[] = {
        {"CLRA emulation", 0x4F, 0x00, 2, true, 0x80, 0x40, 0x00, true, false, false, false},
        {"CLRA native", 0x4F, 0x01, 1, true, 0x80, 0x40, 0x00, true, false, false, false},
        {"CLRB emulation", 0x5F, 0x00, 2, false, 0x40, 0x80, 0x00, true, false, false, false},
        {"CLRB native", 0x5F, 0x01, 1, false, 0x40, 0x80, 0x00, true, false, false, false},
        {"TSTA emulation", 0x4D, 0x00, 2, true, 0x80, 0x40, 0x80, false, true, false, true},
        {"TSTA native", 0x4D, 0x01, 1, true, 0x80, 0x40, 0x80, false, true, false, true},
        {"TSTB emulation", 0x5D, 0x00, 2, false, 0x00, 0x80, 0x00, true, false, false, true},
        {"TSTB native", 0x5D, 0x01, 1, false, 0x00, 0x80, 0x00, true, false, false, true},
        {"DECA emulation", 0x4A, 0x00, 2, true, 0x80, 0x40, 0x7F, false, false, true, true},
        {"DECA native", 0x4A, 0x01, 1, true, 0x01, 0x40, 0x00, true, false, false, true},
        {"DECB emulation", 0x5A, 0x00, 2, false, 0x80, 0x40, 0x7F, false, false, true, true},
        {"DECB native", 0x5A, 0x01, 1, false, 0x01, 0x40, 0x00, true, false, false, true},
        {"INCA emulation", 0x4C, 0x00, 2, true, 0x7F, 0x40, 0x80, false, true, true, true},
        {"INCA native", 0x4C, 0x01, 1, true, 0xFF, 0x40, 0x00, true, false, false, true},
        {"INCB emulation", 0x5C, 0x00, 2, false, 0x7F, 0x40, 0x80, false, true, true, true},
        {"INCB native", 0x5C, 0x01, 1, false, 0xFF, 0x40, 0x00, true, false, false, true},
        {"COMA emulation", 0x43, 0x00, 2, true, 0x00, 0x40, 0xFF, false, true, false, true},
        {"COMA native", 0x43, 0x01, 1, true, 0xFF, 0x40, 0x00, true, false, false, true},
        {"COMB emulation", 0x53, 0x00, 2, false, 0x00, 0x40, 0xFF, false, true, false, true},
        {"COMB native", 0x53, 0x01, 1, false, 0xFF, 0x40, 0x00, true, false, false, true},
        {"NEGA emulation", 0x40, 0x00, 2, true, 0x80, 0x40, 0x80, false, true, true, true},
        {"NEGA native", 0x40, 0x01, 1, true, 0x00, 0x40, 0x00, true, false, false, false},
        {"NEGB emulation", 0x50, 0x00, 2, false, 0x80, 0x40, 0x80, false, true, true, true},
        {"NEGB native", 0x50, 0x01, 1, false, 0x00, 0x40, 0x00, true, false, false, false},
        {"LSRA emulation", 0x44, 0x00, 2, true, 0x01, 0x40, 0x00, true, false, false, true},
        {"LSRA native", 0x44, 0x01, 1, true, 0x80, 0x40, 0x40, false, false, false, false},
        {"LSRB emulation", 0x54, 0x00, 2, false, 0x01, 0x40, 0x00, true, false, false, true},
        {"LSRB native", 0x54, 0x01, 1, false, 0x80, 0x40, 0x40, false, false, false, false},
        {"RORA emulation", 0x46, 0x00, 2, true, 0x02, 0x40, 0x81, false, true, true, false},
        {"RORA native", 0x46, 0x01, 1, true, 0x01, 0x40, 0x80, false, true, false, true},
        {"RORB emulation", 0x56, 0x00, 2, false, 0x02, 0x40, 0x81, false, true, true, false},
        {"RORB native", 0x56, 0x01, 1, false, 0x01, 0x40, 0x80, false, true, false, true},
        {"ASRA emulation", 0x47, 0x00, 2, true, 0x81, 0x40, 0xC0, false, true, false, true},
        {"ASRA native", 0x47, 0x01, 1, true, 0x02, 0x40, 0x01, false, false, false, false},
        {"ASRB emulation", 0x57, 0x00, 2, false, 0x81, 0x40, 0xC0, false, true, false, true},
        {"ASRB native", 0x57, 0x01, 1, false, 0x02, 0x40, 0x01, false, false, false, false},
        {"ASLA emulation", 0x48, 0x00, 2, true, 0x80, 0x40, 0x00, true, false, true, true},
        {"ASLA native", 0x48, 0x01, 1, true, 0x40, 0x20, 0x80, false, true, true, false},
        {"ASLB emulation", 0x58, 0x00, 2, false, 0x80, 0x40, 0x00, true, false, true, true},
        {"ASLB native", 0x58, 0x01, 1, false, 0x40, 0x20, 0x80, false, true, true, false},
        {"ROLA emulation", 0x49, 0x00, 2, true, 0x40, 0x20, 0x81, false, true, true, false},
        {"ROLA native", 0x49, 0x01, 1, true, 0x80, 0x40, 0x01, false, false, true, true},
        {"ROLB emulation", 0x59, 0x00, 2, false, 0x40, 0x20, 0x81, false, true, true, false},
        {"ROLB native", 0x59, 0x01, 1, false, 0x80, 0x40, 0x01, false, false, true, true},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        bus.write8(0x0100, test.opcode);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().a = test.target_a ? test.initial_target : test.initial_other;
        cpu.regs().b = test.target_a ? test.initial_other : test.initial_target;
        cpu.regs().cc = static_cast<uint8_t>(microlind::CC_N | microlind::CC_V | microlind::CC_C);
        cpu.regs().md = test.md;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, 0x0101);
        EXPECT_EQ(test.target_a ? cpu.regs().a : cpu.regs().b, test.expected_target);
        EXPECT_EQ(test.target_a ? cpu.regs().b : cpu.regs().a, test.initial_other);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_Z) != 0, test.expect_z);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_N) != 0, test.expect_n);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_V) != 0, test.expect_v);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_C) != 0, test.expect_carry);
    }
}

TEST(CpuExecutionTest, ImmediateAccumulatorAluInstructionsSetFlags) {
    struct AluCase {
        std::string name;
        uint8_t opcode{};
        bool target_a{};
        uint8_t initial_target{};
        uint8_t initial_other{};
        uint8_t operand{};
        uint8_t initial_cc{};
        uint8_t expected_target{};
        bool expect_z{};
        bool expect_n{};
        bool expect_v{};
        bool expect_carry{};
        bool expect_half{};
    };

    const AluCase cases[] = {
        {"SUBA immediate", 0x80, true, 0x10, 0x42, 0x20, 0, 0xF0, false, true, false, true, false},
        {"CMPA immediate", 0x81, true, 0x20, 0x42, 0x20, 0, 0x20, true, false, false, false, false},
        {"SBCA immediate", 0x82, true, 0x00, 0x42, 0x00, microlind::CC_C, 0xFF, false, true, false, true, false},
        {"ANDA immediate", 0x84, true, 0xF0, 0x42, 0x0F, microlind::CC_C, 0x00, true, false, false, true, false},
        {"BITA immediate", 0x85, true, 0x80, 0x42, 0x80, microlind::CC_C, 0x80, false, true, false, true, false},
        {"EORA immediate", 0x88, true, 0xFF, 0x42, 0x0F, microlind::CC_C, 0xF0, false, true, false, true, false},
        {"ADCA immediate", 0x89, true, 0x7F, 0x42, 0x00, microlind::CC_C, 0x80, false, true, true, false, true},
        {"ORA immediate", 0x8A, true, 0x10, 0x42, 0x80, microlind::CC_C, 0x90, false, true, false, true, false},
        {"ADDA immediate", 0x8B, true, 0x0F, 0x42, 0x01, 0, 0x10, false, false, false, false, true},
        {"SUBB immediate", 0xC0, false, 0x10, 0x42, 0x20, 0, 0xF0, false, true, false, true, false},
        {"CMPB immediate", 0xC1, false, 0x20, 0x42, 0x20, 0, 0x20, true, false, false, false, false},
        {"SBCB immediate", 0xC2, false, 0x00, 0x42, 0x00, microlind::CC_C, 0xFF, false, true, false, true, false},
        {"ANDB immediate", 0xC4, false, 0xF0, 0x42, 0x0F, microlind::CC_C, 0x00, true, false, false, true, false},
        {"BITB immediate", 0xC5, false, 0x80, 0x42, 0x80, microlind::CC_C, 0x80, false, true, false, true, false},
        {"EORB immediate", 0xC8, false, 0xFF, 0x42, 0x0F, microlind::CC_C, 0xF0, false, true, false, true, false},
        {"ADCB immediate", 0xC9, false, 0x7F, 0x42, 0x00, microlind::CC_C, 0x80, false, true, true, false, true},
        {"ORB immediate", 0xCA, false, 0x10, 0x42, 0x80, microlind::CC_C, 0x90, false, true, false, true, false},
        {"ADDB immediate", 0xCB, false, 0x0F, 0x42, 0x01, 0, 0x10, false, false, false, false, true},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, {test.opcode, test.operand});

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().a = test.target_a ? test.initial_target : test.initial_other;
        cpu.regs().b = test.target_a ? test.initial_other : test.initial_target;
        cpu.regs().cc = test.initial_cc;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, 2u);
        EXPECT_EQ(cpu.regs().pc, 0x0102);
        EXPECT_EQ(test.target_a ? cpu.regs().a : cpu.regs().b, test.expected_target);
        EXPECT_EQ(test.target_a ? cpu.regs().b : cpu.regs().a, test.initial_other);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_Z) != 0, test.expect_z);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_N) != 0, test.expect_n);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_V) != 0, test.expect_v);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_C) != 0, test.expect_carry);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_H) != 0, test.expect_half);
    }
}

TEST(CpuExecutionTest, DirectAccumulatorAluInstructionsUseNativeTimingAndSetFlags) {
    struct AluCase {
        std::string name;
        uint8_t opcode{};
        bool target_a{};
        uint8_t initial_target{};
        uint8_t initial_other{};
        uint8_t operand{};
        uint8_t initial_cc{};
        uint8_t expected_target{};
        bool expect_z{};
        bool expect_n{};
        bool expect_v{};
        bool expect_carry{};
        bool expect_half{};
    };

    const AluCase cases[] = {
        {"SUBA direct", 0x90, true, 0x10, 0x42, 0x20, 0, 0xF0, false, true, false, true, false},
        {"CMPA direct", 0x91, true, 0x20, 0x42, 0x20, 0, 0x20, true, false, false, false, false},
        {"SBCA direct", 0x92, true, 0x00, 0x42, 0x00, microlind::CC_C, 0xFF, false, true, false, true, false},
        {"ANDA direct", 0x94, true, 0xF0, 0x42, 0x0F, microlind::CC_C, 0x00, true, false, false, true, false},
        {"BITA direct", 0x95, true, 0x80, 0x42, 0x80, microlind::CC_C, 0x80, false, true, false, true, false},
        {"EORA direct", 0x98, true, 0xFF, 0x42, 0x0F, microlind::CC_C, 0xF0, false, true, false, true, false},
        {"ADCA direct", 0x99, true, 0x7F, 0x42, 0x00, microlind::CC_C, 0x80, false, true, true, false, true},
        {"ORA direct", 0x9A, true, 0x10, 0x42, 0x80, microlind::CC_C, 0x90, false, true, false, true, false},
        {"ADDA direct", 0x9B, true, 0x0F, 0x42, 0x01, 0, 0x10, false, false, false, false, true},
        {"SUBB direct", 0xD0, false, 0x10, 0x42, 0x20, 0, 0xF0, false, true, false, true, false},
        {"CMPB direct", 0xD1, false, 0x20, 0x42, 0x20, 0, 0x20, true, false, false, false, false},
        {"SBCB direct", 0xD2, false, 0x00, 0x42, 0x00, microlind::CC_C, 0xFF, false, true, false, true, false},
        {"ANDB direct", 0xD4, false, 0xF0, 0x42, 0x0F, microlind::CC_C, 0x00, true, false, false, true, false},
        {"BITB direct", 0xD5, false, 0x80, 0x42, 0x80, microlind::CC_C, 0x80, false, true, false, true, false},
        {"EORB direct", 0xD8, false, 0xFF, 0x42, 0x0F, microlind::CC_C, 0xF0, false, true, false, true, false},
        {"ADCB direct", 0xD9, false, 0x7F, 0x42, 0x00, microlind::CC_C, 0x80, false, true, true, false, true},
        {"ORB direct", 0xDA, false, 0x10, 0x42, 0x80, microlind::CC_C, 0x90, false, true, false, true, false},
        {"ADDB direct", 0xDB, false, 0x0F, 0x42, 0x01, 0, 0x10, false, false, false, false, true},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, {test.opcode, 0x34});
        bus.write8(0x1234, test.operand);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().dp = 0x12;
        cpu.regs().md = 0x01;
        cpu.regs().a = test.target_a ? test.initial_target : test.initial_other;
        cpu.regs().b = test.target_a ? test.initial_other : test.initial_target;
        cpu.regs().cc = test.initial_cc;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, 3u);
        EXPECT_EQ(cpu.regs().pc, 0x0102);
        EXPECT_EQ(test.target_a ? cpu.regs().a : cpu.regs().b, test.expected_target);
        EXPECT_EQ(test.target_a ? cpu.regs().b : cpu.regs().a, test.initial_other);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_Z) != 0, test.expect_z);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_N) != 0, test.expect_n);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_V) != 0, test.expect_v);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_C) != 0, test.expect_carry);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_H) != 0, test.expect_half);
    }
}

TEST(CpuExecutionTest, ExtendedAccumulatorAluInstructionsUseNativeTimingAndSetFlags) {
    struct AluCase {
        std::string name;
        uint8_t opcode{};
        bool target_a{};
        uint8_t initial_target{};
        uint8_t initial_other{};
        uint8_t operand{};
        uint8_t initial_cc{};
        uint8_t expected_target{};
        bool expect_z{};
        bool expect_n{};
        bool expect_v{};
        bool expect_carry{};
        bool expect_half{};
    };

    const AluCase cases[] = {
        {"SUBA extended", 0xB0, true, 0x10, 0x42, 0x20, 0, 0xF0, false, true, false, true, false},
        {"CMPA extended", 0xB1, true, 0x20, 0x42, 0x20, 0, 0x20, true, false, false, false, false},
        {"SBCA extended", 0xB2, true, 0x00, 0x42, 0x00, microlind::CC_C, 0xFF, false, true, false, true, false},
        {"ANDA extended", 0xB4, true, 0xF0, 0x42, 0x0F, microlind::CC_C, 0x00, true, false, false, true, false},
        {"BITA extended", 0xB5, true, 0x80, 0x42, 0x80, microlind::CC_C, 0x80, false, true, false, true, false},
        {"EORA extended", 0xB8, true, 0xFF, 0x42, 0x0F, microlind::CC_C, 0xF0, false, true, false, true, false},
        {"ADCA extended", 0xB9, true, 0x7F, 0x42, 0x00, microlind::CC_C, 0x80, false, true, true, false, true},
        {"ORA extended", 0xBA, true, 0x10, 0x42, 0x80, microlind::CC_C, 0x90, false, true, false, true, false},
        {"ADDA extended", 0xBB, true, 0x0F, 0x42, 0x01, 0, 0x10, false, false, false, false, true},
        {"SUBB extended", 0xF0, false, 0x10, 0x42, 0x20, 0, 0xF0, false, true, false, true, false},
        {"CMPB extended", 0xF1, false, 0x20, 0x42, 0x20, 0, 0x20, true, false, false, false, false},
        {"SBCB extended", 0xF2, false, 0x00, 0x42, 0x00, microlind::CC_C, 0xFF, false, true, false, true, false},
        {"ANDB extended", 0xF4, false, 0xF0, 0x42, 0x0F, microlind::CC_C, 0x00, true, false, false, true, false},
        {"BITB extended", 0xF5, false, 0x80, 0x42, 0x80, microlind::CC_C, 0x80, false, true, false, true, false},
        {"EORB extended", 0xF8, false, 0xFF, 0x42, 0x0F, microlind::CC_C, 0xF0, false, true, false, true, false},
        {"ADCB extended", 0xF9, false, 0x7F, 0x42, 0x00, microlind::CC_C, 0x80, false, true, true, false, true},
        {"ORB extended", 0xFA, false, 0x10, 0x42, 0x80, microlind::CC_C, 0x90, false, true, false, true, false},
        {"ADDB extended", 0xFB, false, 0x0F, 0x42, 0x01, 0, 0x10, false, false, false, false, true},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, {test.opcode, 0x12, 0x34});
        bus.write8(0x1234, test.operand);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().md = 0x01;
        cpu.regs().a = test.target_a ? test.initial_target : test.initial_other;
        cpu.regs().b = test.target_a ? test.initial_other : test.initial_target;
        cpu.regs().cc = test.initial_cc;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, 4u);
        EXPECT_EQ(cpu.regs().pc, 0x0103);
        EXPECT_EQ(test.target_a ? cpu.regs().a : cpu.regs().b, test.expected_target);
        EXPECT_EQ(test.target_a ? cpu.regs().b : cpu.regs().a, test.initial_other);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_Z) != 0, test.expect_z);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_N) != 0, test.expect_n);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_V) != 0, test.expect_v);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_C) != 0, test.expect_carry);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_H) != 0, test.expect_half);
    }
}

TEST(CpuExecutionTest, DRegisterAddSubUseNativeTimingAndSetFlags) {
    struct DAluCase {
        std::string name;
        std::vector<uint8_t> program;
        std::optional<uint16_t> memory_address;
        uint16_t memory_operand{};
        uint16_t initial_d{};
        uint16_t expected_d{};
        uint8_t md{};
        uint8_t expected_cycles{};
        bool expect_z{};
        bool expect_n{};
        bool expect_v{};
        bool expect_carry{};
    };

    const DAluCase cases[] = {
        {"ADDD immediate native", {0xC3, 0x00, 0x01}, std::nullopt, 0x0000, 0x0FFF, 0x1000, 0x01, 3, false, false, false, false},
        {"ADDD direct emulation", {0xD3, 0x34}, 0x1234, 0x0001, 0xFFFF, 0x0000, 0x00, 6, true, false, false, true},
        {"ADDD extended native", {0xF3, 0x12, 0x34}, 0x1234, 0x0001, 0x7FFF, 0x8000, 0x01, 5, false, true, true, false},
        {"SUBD immediate native", {0x83, 0x00, 0x01}, std::nullopt, 0x0000, 0x0000, 0xFFFF, 0x01, 3, false, true, false, true},
        {"SUBD direct emulation", {0x93, 0x34}, 0x1234, 0x0001, 0x8000, 0x7FFF, 0x00, 6, false, false, true, false},
        {"SUBD extended native", {0xB3, 0x12, 0x34}, 0x1234, 0x1234, 0x1234, 0x0000, 0x01, 5, true, false, false, false},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.program);
        if (test.memory_address.has_value()) {
            bus.write8(*test.memory_address, static_cast<uint8_t>((test.memory_operand >> 8) & 0xFF));
            bus.write8(static_cast<uint16_t>(*test.memory_address + 1), static_cast<uint8_t>(test.memory_operand & 0xFF));
        }

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().dp = 0x12;
        cpu.regs().md = test.md;
        cpu.regs().a = static_cast<uint8_t>((test.initial_d >> 8) & 0xFF);
        cpu.regs().b = static_cast<uint8_t>(test.initial_d & 0xFF);

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, static_cast<uint16_t>(0x0100 + test.program.size()));
        EXPECT_EQ(static_cast<uint16_t>((cpu.regs().a << 8) | cpu.regs().b), test.expected_d);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_Z) != 0, test.expect_z);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_N) != 0, test.expect_n);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_V) != 0, test.expect_v);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_C) != 0, test.expect_carry);
    }
}

TEST(CpuExecutionTest, CmpdUsesPrefixedTimingAndOnlyUpdatesFlags) {
    struct CmpdCase {
        std::string name;
        std::vector<uint8_t> program;
        std::optional<uint16_t> memory_address;
        uint16_t memory_operand{};
        uint16_t initial_d{};
        uint8_t md{};
        uint8_t expected_cycles{};
        bool expect_z{};
        bool expect_n{};
        bool expect_v{};
        bool expect_carry{};
    };

    const CmpdCase cases[] = {
        {"CMPD immediate native", {0x10, 0x83, 0x12, 0x34}, std::nullopt, 0x0000, 0x1234, 0x01, 4, true, false, false, false},
        {"CMPD direct emulation", {0x10, 0x93, 0x34}, 0x1234, 0x0001, 0x8000, 0x00, 7, false, false, true, false},
        {"CMPD extended native", {0x10, 0xB3, 0x12, 0x34}, 0x1234, 0x0001, 0x0000, 0x01, 6, false, true, false, true},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.program);
        if (test.memory_address.has_value()) {
            bus.write8(*test.memory_address, static_cast<uint8_t>((test.memory_operand >> 8) & 0xFF));
            bus.write8(static_cast<uint16_t>(*test.memory_address + 1), static_cast<uint8_t>(test.memory_operand & 0xFF));
        }

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().dp = 0x12;
        cpu.regs().md = test.md;
        cpu.regs().a = static_cast<uint8_t>((test.initial_d >> 8) & 0xFF);
        cpu.regs().b = static_cast<uint8_t>(test.initial_d & 0xFF);

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, static_cast<uint16_t>(0x0100 + test.program.size()));
        EXPECT_EQ(static_cast<uint16_t>((cpu.regs().a << 8) | cpu.regs().b), test.initial_d);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_Z) != 0, test.expect_z);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_N) != 0, test.expect_n);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_V) != 0, test.expect_v);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_C) != 0, test.expect_carry);
    }
}

TEST(CpuExecutionTest, IndexAndStackComparesUseNativeTimingAndOnlyUpdateFlags) {
    struct CmpCase {
        std::string name;
        std::vector<uint8_t> program;
        std::optional<uint16_t> memory_address;
        uint16_t memory_operand{};
        char target{};
        uint16_t initial_value{};
        uint8_t md{};
        uint8_t expected_cycles{};
        bool expect_z{};
        bool expect_n{};
        bool expect_v{};
        bool expect_carry{};
    };

    const CmpCase cases[] = {
        {"CMPX immediate native", {0x8C, 0x12, 0x34}, std::nullopt, 0x0000, 'x', 0x1234, 0x01, 3, true, false, false, false},
        {"CMPX direct emulation", {0x9C, 0x34}, 0x1234, 0x0001, 'x', 0x8000, 0x00, 6, false, false, true, false},
        {"CMPY extended native", {0x10, 0xBC, 0x12, 0x34}, 0x1234, 0x0001, 'y', 0x0000, 0x01, 6, false, true, false, true},
        {"CMPU direct native", {0x11, 0x93, 0x34}, 0x1234, 0x0001, 'u', 0x0000, 0x01, 5, false, true, false, true},
        {"CMPS immediate emulation", {0x11, 0x8C, 0x12, 0x34}, std::nullopt, 0x0000, 's', 0x1234, 0x00, 5, true, false, false, false},
        {"CMPS extended native", {0x11, 0xBC, 0x12, 0x34}, 0x1234, 0x0001, 's', 0x8000, 0x01, 6, false, false, true, false},
    };

    const auto set_target = [](microlind::Cpu& cpu, char target, uint16_t value) {
        switch (target) {
        case 'x': cpu.regs().x = value; break;
        case 'y': cpu.regs().y = value; break;
        case 'u': cpu.regs().u = value; break;
        case 's': cpu.regs().s = value; break;
        }
    };
    const auto target_value = [](const microlind::Cpu& cpu, char target) {
        switch (target) {
        case 'x': return cpu.regs().x;
        case 'y': return cpu.regs().y;
        case 'u': return cpu.regs().u;
        case 's': return cpu.regs().s;
        }
        return uint16_t{};
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.program);
        if (test.memory_address.has_value()) {
            bus.write8(*test.memory_address, static_cast<uint8_t>((test.memory_operand >> 8) & 0xFF));
            bus.write8(static_cast<uint16_t>(*test.memory_address + 1), static_cast<uint8_t>(test.memory_operand & 0xFF));
        }

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().dp = 0x12;
        cpu.regs().md = test.md;
        set_target(cpu, test.target, test.initial_value);

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, static_cast<uint16_t>(0x0100 + test.program.size()));
        EXPECT_EQ(target_value(cpu, test.target), test.initial_value);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_Z) != 0, test.expect_z);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_N) != 0, test.expect_n);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_V) != 0, test.expect_v);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_C) != 0, test.expect_carry);
    }
}

TEST(CpuExecutionTest, IndexAndStackWordLoadsStoresUseNativeTimingAndSetFlags) {
    struct WordCase {
        std::string name;
        std::vector<uint8_t> program;
        bool store{};
        std::optional<uint16_t> memory_address;
        uint16_t memory_value{};
        char target{};
        uint16_t initial_value{};
        uint16_t expected_value{};
        uint8_t md{};
        uint8_t expected_cycles{};
        bool expect_z{};
        bool expect_n{};
    };

    const WordCase cases[] = {
        {"LDX direct native", {0x9E, 0x34}, false, 0x1234, 0x8000, 'x', 0x1111, 0x8000, 0x01, 4, false, true},
        {"LDY immediate native", {0x10, 0x8E, 0x00, 0x00}, false, std::nullopt, 0x0000, 'y', 0x1111, 0x0000, 0x01, 4, true, false},
        {"LDU extended emulation", {0xFE, 0x12, 0x34}, false, 0x1234, 0x1234, 'u', 0x1111, 0x1234, 0x00, 6, false, false},
        {"LDS extended native", {0x10, 0xFE, 0x12, 0x34}, false, 0x1234, 0xFFFF, 's', 0x1111, 0xFFFF, 0x01, 6, false, true},
        {"STX direct native", {0x9F, 0x34}, true, 0x1234, 0x0000, 'x', 0x1234, 0x1234, 0x01, 4, false, false},
        {"STY extended native", {0x10, 0xBF, 0x12, 0x34}, true, 0x1234, 0x0000, 'y', 0x8000, 0x8000, 0x01, 6, false, true},
        {"STS direct emulation", {0x10, 0xDF, 0x34}, true, 0x1234, 0x0000, 's', 0x0000, 0x0000, 0x00, 6, true, false},
    };

    const auto set_target = [](microlind::Cpu& cpu, char target, uint16_t value) {
        switch (target) {
        case 'x': cpu.regs().x = value; break;
        case 'y': cpu.regs().y = value; break;
        case 'u': cpu.regs().u = value; break;
        case 's': cpu.regs().s = value; break;
        }
    };
    const auto target_value = [](const microlind::Cpu& cpu, char target) {
        switch (target) {
        case 'x': return cpu.regs().x;
        case 'y': return cpu.regs().y;
        case 'u': return cpu.regs().u;
        case 's': return cpu.regs().s;
        }
        return uint16_t{};
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.program);
        if (test.memory_address.has_value() && !test.store) {
            bus.write8(*test.memory_address, static_cast<uint8_t>((test.memory_value >> 8) & 0xFF));
            bus.write8(static_cast<uint16_t>(*test.memory_address + 1), static_cast<uint8_t>(test.memory_value & 0xFF));
        }

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().dp = 0x12;
        cpu.regs().md = test.md;
        set_target(cpu, test.target, test.initial_value);

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, static_cast<uint16_t>(0x0100 + test.program.size()));
        EXPECT_EQ(target_value(cpu, test.target), test.expected_value);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_Z) != 0, test.expect_z);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_N) != 0, test.expect_n);
        EXPECT_EQ((cpu.regs().cc & microlind::CC_V) != 0, false);
        if (test.store && test.memory_address.has_value()) {
            EXPECT_EQ(bus.peek8(*test.memory_address), static_cast<uint8_t>((test.initial_value >> 8) & 0xFF));
            EXPECT_EQ(bus.peek8(static_cast<uint16_t>(*test.memory_address + 1)), static_cast<uint8_t>(test.initial_value & 0xFF));
        }
    }
}

TEST(CpuExecutionTest, LbsrPushesReturnAddressAndBranches) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x17, 0x00, 0x03});

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 9u);
    EXPECT_EQ(cpu.regs().pc, 0x0106);
    EXPECT_EQ(cpu.regs().s, 0x8FFE);
    EXPECT_EQ(bus.peek8(0x8FFE), 0x01);
    EXPECT_EQ(bus.peek8(0x8FFF), 0x03);
}

TEST(CpuExecutionTest, BsrUsesNativeHD6309Timing) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x8D, 0xFE});

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.regs().md = 0x01;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 6u);
    EXPECT_EQ(cpu.regs().pc, 0x0100);
    EXPECT_EQ(cpu.regs().s, 0x8FFE);
    EXPECT_EQ(bus.peek8(0x8FFE), 0x01);
    EXPECT_EQ(bus.peek8(0x8FFF), 0x02);
}

TEST(CpuExecutionTest, LbsrUsesNativeHD6309Timing) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x17, 0xFF, 0xFD});

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.regs().md = 0x01;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 7u);
    EXPECT_EQ(cpu.regs().pc, 0x0100);
}

TEST(CpuExecutionTest, JsrUsesDocumentedHD6309Timing) {
    struct JsrCase {
        std::string name;
        std::vector<uint8_t> bytes;
        uint8_t dp{};
        uint16_t x{};
        uint8_t md{};
        uint8_t expected_cycles{};
        uint16_t expected_pc{};
        uint16_t expected_return{};
    };

    const std::vector<JsrCase> cases = {
        {"JSR direct emulation", {0x9D, 0x34}, 0x12, 0x0000, 0x00, 7, 0x1234, 0x0102},
        {"JSR direct native", {0x9D, 0x34}, 0x12, 0x0000, 0x01, 6, 0x1234, 0x0102},
        {"JSR indexed emulation", {0xAD, 0x84}, 0x00, 0x2345, 0x00, 7, 0x2345, 0x0102},
        {"JSR indexed native", {0xAD, 0x84}, 0x00, 0x2345, 0x01, 6, 0x2345, 0x0102},
        {"JSR extended emulation", {0xBD, 0x23, 0x45}, 0x00, 0x0000, 0x00, 8, 0x2345, 0x0103},
        {"JSR extended native", {0xBD, 0x23, 0x45}, 0x00, 0x0000, 0x01, 7, 0x2345, 0x0103},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.bytes);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().dp = test.dp;
        cpu.regs().x = test.x;
        cpu.regs().s = 0x9000;
        cpu.regs().md = test.md;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, test.expected_pc);
        EXPECT_EQ(cpu.regs().s, 0x8FFE);
        EXPECT_EQ(bus.peek8(0x8FFE), static_cast<uint8_t>((test.expected_return >> 8) & 0xFF));
        EXPECT_EQ(bus.peek8(0x8FFF), static_cast<uint8_t>(test.expected_return & 0xFF));
    }
}

TEST(CpuExecutionTest, UsesDocumentedIndexedCycleAdditions) {
    struct CycleCase {
        std::string name;
        std::vector<uint8_t> bytes;
        uint16_t x{};
        uint8_t a{};
        uint8_t b{};
        uint8_t md{};
        uint8_t expected_cycles{};
        uint16_t expected_pc{};
    };

    const std::vector<CycleCase> cases = {
        {"LDB ,X", {0xE6, 0x84}, 0x2000, 0x00, 0x00, 0x00, 4, 0x0102},
        {"LDB 5-bit,X", {0xE6, 0x01}, 0x2000, 0x00, 0x00, 0x00, 5, 0x0102},
        {"LDB 8-bit,X", {0xE6, 0x88, 0x01}, 0x2000, 0x00, 0x00, 0x00, 5, 0x0103},
        {"LDB 16-bit,X emulation", {0xE6, 0x89, 0x00, 0x01}, 0x2000, 0x00, 0x00, 0x00, 8, 0x0104},
        {"LDB 16-bit,X native", {0xE6, 0x89, 0x00, 0x01}, 0x2000, 0x00, 0x00, 0x01, 7, 0x0104},
        {"LDB D,X emulation", {0xE6, 0x8B}, 0x2000, 0x00, 0x01, 0x00, 8, 0x0102},
        {"LDB D,X native", {0xE6, 0x8B}, 0x2000, 0x00, 0x01, 0x01, 6, 0x0102},
        {"JMP ,X", {0x6E, 0x84}, 0x2100, 0x00, 0x00, 0x00, 3, 0x2100},
        {"JMP 16-bit,PC emulation", {0x6E, 0x8D, 0x00, 0x04}, 0x2000, 0x00, 0x00, 0x00, 8, 0x0108},
        {"JMP 16-bit,PC native", {0x6E, 0x8D, 0x00, 0x04}, 0x2000, 0x00, 0x00, 0x01, 6, 0x0108},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.bytes);
        bus.write8(0x2000, 0x5A);
        bus.write8(0x2001, 0xA5);
        bus.write8(0x2100, 0x12);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().x = test.x;
        cpu.regs().a = test.a;
        cpu.regs().b = test.b;
        cpu.regs().md = test.md;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, test.expected_pc);
    }
}

TEST(CpuExecutionTest, UsesDocumentedIndexedIndirectCycleExceptions) {
    struct CycleCase {
        std::string name;
        std::vector<uint8_t> bytes;
        uint16_t x{};
        uint8_t a{};
        uint8_t b{};
        uint8_t expected_cycles{};
    };

    const std::vector<CycleCase> cases = {
        {"LDB [D,X]", {0xE6, 0x9B}, 0x2000, 0x00, 0x10, 8},
        {"LDB [16-bit,PC]", {0xE6, 0x9D, 0x20, 0x00}, 0x2000, 0x00, 0x00, 12},
        {"LDB [extended]", {0xE6, 0x9F, 0x20, 0x10}, 0x2000, 0x00, 0x00, 9},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.bytes);
        bus.write8(0x2010, 0x21);
        bus.write8(0x2011, 0x00);
        bus.write8(0x2100, 0xA5);
        bus.write8(0x2104, 0x21);
        bus.write8(0x2105, 0x00);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().x = test.x;
        cpu.regs().a = test.a;
        cpu.regs().b = test.b;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().b, 0xA5);
    }
}

TEST(CpuExecutionTest, UnsupportedIndexedPostbytesTrapWithoutMemorySideEffects) {
    struct TrapCase {
        std::string name;
        std::vector<uint8_t> bytes;
    };

    const std::vector<TrapCase> cases = {
        {"LDB [,-X]", {0xE6, 0x92}},
        {"STA [,-X]", {0xA7, 0x92}},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.bytes);
        bus.write8(0xFFF0, 0x45);
        bus.write8(0xFFF1, 0x67);
        bus.write8(0x1FFF, 0x11);
        bus.write8(0x2000, 0x22);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().a = 0x99;
        cpu.regs().b = 0x88;
        cpu.regs().x = 0x2000;

        cpu.regs().s = 0x8000;
        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, 20u); // opcode, postbyte, then the 18-cycle trap
        EXPECT_EQ(cpu.regs().pc, 0x4567);
        EXPECT_EQ(cpu.regs().s, 0x8000 - 12);
        EXPECT_NE(cpu.regs().md & 0x40, 0);
        EXPECT_EQ(cpu.regs().x, 0x2000);
        EXPECT_EQ(cpu.regs().a, 0x99);
        EXPECT_EQ(cpu.regs().b, 0x88);
        EXPECT_EQ(bus.read8(0x1FFF), 0x11);
        EXPECT_EQ(bus.read8(0x2000), 0x22);
    }
}

TEST(CpuExecutionTest, MC6809RejectsHD6309OnlyIndexedPostbytes) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0xE6, 0x87}); // LDB E,X on HD6309; unsupported on MC6809.
    bus.write8(0x2000, 0x55);

    microlind::Cpu cpu(microlind::CpuMode::MC6809);
    cpu.set_pc(0x0100);
    cpu.regs().b = 0x88;
    cpu.regs().e = 0x00;
    cpu.regs().x = 0x2000;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 2u); // opcode, postbyte
    EXPECT_EQ(cpu.regs().pc, 0x0102);
    EXPECT_EQ(cpu.regs().b, 0x88);
    EXPECT_EQ(cpu.regs().md & 0x40, 0);
}

TEST(CpuExecutionTest, ResolvesHD6309EFWRegisterIndexedAddresses) {
    struct AddressCase {
        std::string name;
        std::vector<uint8_t> bytes;
        uint8_t e{};
        uint8_t f{};
        uint16_t w{};
        uint8_t expected_value{};
        uint8_t expected_cycles{};
    };

    const std::vector<AddressCase> cases = {
        {"LDB E,X", {0xE6, 0x87}, 0x05, 0x00, 0x0000, 0xE5, 5},
        {"LDB F,X", {0xE6, 0x8A}, 0x00, 0xFC, 0x0000, 0xF2, 5},
        {"LDB W,X", {0xE6, 0x8E}, 0x00, 0x00, 0x0010, 0xA1, 8},
        // Indirect E/F/W timing: sibling-consistent values, see cpu_decode.hpp.
        {"LDB [E,X]", {0xE6, 0x97}, 0x06, 0x00, 0x0000, 0x5E, 8},
        {"LDB [F,X]", {0xE6, 0x9A}, 0x00, 0xFD, 0x0000, 0x5F, 8},
        {"LDB [W,X]", {0xE6, 0x9E}, 0x00, 0x00, 0x0012, 0x5A, 8},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.bytes);
        bus.write8(0x2005, 0xE5);
        bus.write8(0x1FFC, 0xF2);
        bus.write8(0x2010, 0xA1);
        bus.write8(0x2006, 0x21);
        bus.write8(0x2007, 0x5E);
        bus.write8(0x1FFD, 0x21);
        bus.write8(0x1FFE, 0x5F);
        bus.write8(0x2012, 0x21);
        bus.write8(0x2013, 0x5A);
        bus.write8(0x215A, 0x5A);
        bus.write8(0x215E, 0x5E);
        bus.write8(0x215F, 0x5F);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().x = 0x2000;
        cpu.regs().e = test.e;
        cpu.regs().f = test.f;
        cpu.regs().md = 0x00;
        if (test.w != 0) {
            cpu.regs().e = static_cast<uint8_t>((test.w >> 8) & 0xFF);
            cpu.regs().f = static_cast<uint8_t>(test.w & 0xFF);
        }

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().b, test.expected_value);
    }
}

TEST(CpuExecutionTest, ResolvesHD6309WRelativeIndexedAddresses) {
    struct AddressCase {
        std::string name;
        std::vector<uint8_t> bytes;
        uint16_t w{};
        uint8_t md{};
        uint8_t expected_value{};
        uint8_t expected_cycles{};
        uint16_t expected_w{};
    };

    const std::vector<AddressCase> cases = {
        {"LDB ,W", {0xE6, 0x8F}, 0x2100, 0x00, 0xA0, 4, 0x2100},
        {"LDB n,W emulation", {0xE6, 0xAF, 0x00, 0x04}, 0x2100, 0x00, 0xA4, 9, 0x2100},
        {"LDB n,W native", {0xE6, 0xAF, 0x00, 0x04}, 0x2100, 0x01, 0xA4, 6, 0x2100},
        {"LDB ,W++", {0xE6, 0xCF}, 0x2100, 0x00, 0xA0, 7, 0x2102},
        {"LDB ,--W", {0xE6, 0xEF}, 0x2102, 0x00, 0xA0, 7, 0x2100},
        {"LDB [,W]", {0xE6, 0x90}, 0x2200, 0x00, 0xB0, 7, 0x2200},
        {"LDB [n,W]", {0xE6, 0xB0, 0x00, 0x04}, 0x2200, 0x00, 0xB4, 11, 0x2200},
        {"LDB [,W++]", {0xE6, 0xD0}, 0x2200, 0x00, 0xB0, 10, 0x2202},
        {"LDB [,--W]", {0xE6, 0xF0}, 0x2202, 0x00, 0xB0, 10, 0x2200},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.bytes);
        bus.write8(0x2100, 0xA0);
        bus.write8(0x2104, 0xA4);
        bus.write8(0x2200, 0x23);
        bus.write8(0x2201, 0x00);
        bus.write8(0x2204, 0x23);
        bus.write8(0x2205, 0x04);
        bus.write8(0x2300, 0xB0);
        bus.write8(0x2304, 0xB4);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().e = static_cast<uint8_t>((test.w >> 8) & 0xFF);
        cpu.regs().f = static_cast<uint8_t>(test.w & 0xFF);
        cpu.regs().md = test.md;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().b, test.expected_value);
        EXPECT_EQ(static_cast<uint16_t>((cpu.regs().e << 8) | cpu.regs().f), test.expected_w);
    }
}

TEST(CpuExecutionTest, UsesDocumentedDivqImmediateCycles) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x11, 0x8E, 0x00, 0x02});

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().e = 0x00;
    cpu.regs().f = 0x10;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 36u);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_EQ(cpu.regs().f, 0x08);
}

TEST(CpuExecutionTest, HD6309OnlyOpcodesAreRejectedInMC6809AndAcceptedInHD6309) {
    struct OpcodeCase {
        std::string name;
        std::vector<uint8_t> bytes;
    };

    const std::vector<OpcodeCase> opcodes = {
        {"OIM direct", {0x01, 0x01, 0x20}},
        {"AIM direct", {0x02, 0x01, 0x20}},
        {"EIM direct", {0x05, 0x01, 0x20}},
        {"TIM direct", {0x0B, 0x01, 0x20}},
        {"SEXW", {0x14}},
        {"OIM indexed", {0x61, 0x01, 0x84}},
        {"AIM indexed", {0x62, 0x01, 0x84}},
        {"EIM indexed", {0x65, 0x01, 0x84}},
        {"TIM indexed", {0x6B, 0x01, 0x84}},
        {"OIM extended", {0x71, 0x01, 0x20, 0x00}},
        {"AIM extended", {0x72, 0x01, 0x20, 0x00}},
        {"EIM extended", {0x75, 0x01, 0x20, 0x00}},
        {"TIM extended", {0x7B, 0x01, 0x20, 0x00}},
        {"LDQ immediate", {0xCD, 0x12, 0x34, 0x56, 0x78}},

        {"ADDR", {0x10, 0x30, 0x01}},
        {"ADCR", {0x10, 0x31, 0x01}},
        {"SUBR", {0x10, 0x32, 0x01}},
        {"SBCR", {0x10, 0x33, 0x01}},
        {"ANDR", {0x10, 0x34, 0x01}},
        {"ORR", {0x10, 0x35, 0x01}},
        {"EORR", {0x10, 0x36, 0x01}},
        {"CMPR", {0x10, 0x37, 0x01}},
        {"PSHSW", {0x10, 0x38}},
        {"PULSW", {0x10, 0x39}},
        {"PSHUW", {0x10, 0x3A}},
        {"PULUW", {0x10, 0x3B}},
        {"NEGD", {0x10, 0x40}},
        {"COMD", {0x10, 0x43}},
        {"LSRD", {0x10, 0x44}},
        {"RORD", {0x10, 0x46}},
        {"ASRD", {0x10, 0x47}},
        {"LSLD", {0x10, 0x48}},
        {"ROLD", {0x10, 0x49}},
        {"DECD", {0x10, 0x4A}},
        {"INCD", {0x10, 0x4C}},
        {"TSTD", {0x10, 0x4D}},
        {"CLRD", {0x10, 0x4F}},
        {"COMW", {0x10, 0x53}},
        {"LSRW", {0x10, 0x54}},
        {"RORW", {0x10, 0x56}},
        {"LSLW", {0x10, 0x58}},
        {"ROLW", {0x10, 0x59}},
        {"DECW", {0x10, 0x5A}},
        {"INCW", {0x10, 0x5C}},
        {"TSTW", {0x10, 0x5D}},
        {"CLRW", {0x10, 0x5F}},
        {"SUBW immediate", {0x10, 0x80, 0x00, 0x01}},
        {"CMPW immediate", {0x10, 0x81, 0x00, 0x01}},
        {"SBCD immediate", {0x10, 0x82, 0x00, 0x01}},
        {"ANDD immediate", {0x10, 0x84, 0xFF, 0xFF}},
        {"BITD immediate", {0x10, 0x85, 0xFF, 0xFF}},
        {"LDW immediate", {0x10, 0x86, 0x00, 0x01}},
        {"EORD immediate", {0x10, 0x88, 0xFF, 0xFF}},
        {"ADCD immediate", {0x10, 0x89, 0x00, 0x01}},
        {"ORD immediate", {0x10, 0x8A, 0x00, 0x01}},
        {"ADDW immediate", {0x10, 0x8B, 0x00, 0x01}},
        {"SUBW direct", {0x10, 0x90, 0x20}},
        {"CMPW direct", {0x10, 0x91, 0x20}},
        {"SBCD direct", {0x10, 0x92, 0x20}},
        {"ANDD direct", {0x10, 0x94, 0x20}},
        {"BITD direct", {0x10, 0x95, 0x20}},
        {"LDW direct", {0x10, 0x96, 0x20}},
        {"STW direct", {0x10, 0x97, 0x20}},
        {"EORD direct", {0x10, 0x98, 0x20}},
        {"ADCD direct", {0x10, 0x99, 0x20}},
        {"ORD direct", {0x10, 0x9A, 0x20}},
        {"ADDW direct", {0x10, 0x9B, 0x20}},
        {"SUBW indexed", {0x10, 0xA0, 0x84}},
        {"CMPW indexed", {0x10, 0xA1, 0x84}},
        {"SBCD indexed", {0x10, 0xA2, 0x84}},
        {"ANDD indexed", {0x10, 0xA4, 0x84}},
        {"BITD indexed", {0x10, 0xA5, 0x84}},
        {"LDW indexed", {0x10, 0xA6, 0x84}},
        {"STW indexed", {0x10, 0xA7, 0x84}},
        {"EORD indexed", {0x10, 0xA8, 0x84}},
        {"ADCD indexed", {0x10, 0xA9, 0x84}},
        {"ORD indexed", {0x10, 0xAA, 0x84}},
        {"ADDW indexed", {0x10, 0xAB, 0x84}},
        {"SUBW extended", {0x10, 0xB0, 0x20, 0x00}},
        {"CMPW extended", {0x10, 0xB1, 0x20, 0x00}},
        {"SBCD extended", {0x10, 0xB2, 0x20, 0x00}},
        {"ANDD extended", {0x10, 0xB4, 0x20, 0x00}},
        {"BITD extended", {0x10, 0xB5, 0x20, 0x00}},
        {"LDW extended", {0x10, 0xB6, 0x20, 0x00}},
        {"STW extended", {0x10, 0xB7, 0x20, 0x00}},
        {"EORD extended", {0x10, 0xB8, 0x20, 0x00}},
        {"ADCD extended", {0x10, 0xB9, 0x20, 0x00}},
        {"ORD extended", {0x10, 0xBA, 0x20, 0x00}},
        {"ADDW extended", {0x10, 0xBB, 0x20, 0x00}},
        {"LDQ direct", {0x10, 0xDC, 0x20}},
        {"STQ direct", {0x10, 0xDD, 0x20}},
        {"LDQ indexed", {0x10, 0xEC, 0x84}},
        {"STQ indexed", {0x10, 0xED, 0x84}},
        {"LDQ extended", {0x10, 0xFC, 0x20, 0x00}},
        {"STQ extended", {0x10, 0xFD, 0x20, 0x00}},

        {"BAND", {0x11, 0x30, 0x00, 0x20}},
        {"BIAND", {0x11, 0x31, 0x00, 0x20}},
        {"BOR", {0x11, 0x32, 0x00, 0x20}},
        {"BIOR", {0x11, 0x33, 0x00, 0x20}},
        {"BEOR", {0x11, 0x34, 0x00, 0x20}},
        {"BIEOR", {0x11, 0x35, 0x00, 0x20}},
        {"LDBT", {0x11, 0x36, 0x00, 0x20}},
        {"STBT", {0x11, 0x37, 0x00, 0x20}},
        {"TFM plus plus", {0x11, 0x38, 0x12}},
        {"TFM minus minus", {0x11, 0x39, 0x12}},
        {"TFM plus minus", {0x11, 0x3A, 0x12}},
        {"TFM minus plus", {0x11, 0x3B, 0x12}},
        {"BITMD", {0x11, 0x3C, 0x40}},
        {"LDMD", {0x11, 0x3D, 0x40}},
        {"COME", {0x11, 0x43}},
        {"DECE", {0x11, 0x4A}},
        {"INCE", {0x11, 0x4C}},
        {"TSTE", {0x11, 0x4D}},
        {"CLRE", {0x11, 0x4F}},
        {"COMF", {0x11, 0x53}},
        {"DECF", {0x11, 0x5A}},
        {"INCF", {0x11, 0x5C}},
        {"TSTF", {0x11, 0x5D}},
        {"CLRF", {0x11, 0x5F}},
        {"SUBE immediate", {0x11, 0x80, 0x01}},
        {"CMPE immediate", {0x11, 0x81, 0x01}},
        {"ADDE immediate", {0x11, 0x8B, 0x01}},
        {"DIVD immediate", {0x11, 0x8D, 0x02}},
        {"DIVQ immediate", {0x11, 0x8E, 0x00, 0x02}},
        {"MULD immediate", {0x11, 0x8F, 0x00, 0x02}},
        {"SUBE direct", {0x11, 0x90, 0x20}},
        {"CMPE direct", {0x11, 0x91, 0x20}},
        {"ADDE direct", {0x11, 0x9B, 0x20}},
        {"DIVD direct", {0x11, 0x9D, 0x20}},
        {"DIVQ direct", {0x11, 0x9E, 0x20}},
        {"MULD direct", {0x11, 0x9F, 0x20}},
        {"SUBE indexed", {0x11, 0xA0, 0x84}},
        {"CMPE indexed", {0x11, 0xA1, 0x84}},
        {"ADDE indexed", {0x11, 0xAB, 0x84}},
        {"DIVD indexed", {0x11, 0xAD, 0x84}},
        {"DIVQ indexed", {0x11, 0xAE, 0x84}},
        {"MULD indexed", {0x11, 0xAF, 0x84}},
        {"SUBE extended", {0x11, 0xB0, 0x20, 0x00}},
        {"CMPE extended", {0x11, 0xB1, 0x20, 0x00}},
        {"ADDE extended", {0x11, 0xBB, 0x20, 0x00}},
        {"DIVD extended", {0x11, 0xBD, 0x20, 0x00}},
        {"DIVQ extended", {0x11, 0xBE, 0x20, 0x00}},
        {"MULD extended", {0x11, 0xBF, 0x20, 0x00}},
        {"SUBF immediate", {0x11, 0xC0, 0x01}},
        {"CMPF immediate", {0x11, 0xC1, 0x01}},
        {"ADDF immediate", {0x11, 0xCB, 0x01}},
        {"SUBF direct", {0x11, 0xD0, 0x20}},
        {"CMPF direct", {0x11, 0xD1, 0x20}},
        {"ADDF direct", {0x11, 0xDB, 0x20}},
        {"SUBF indexed", {0x11, 0xE0, 0x84}},
        {"CMPF indexed", {0x11, 0xE1, 0x84}},
        {"ADDF indexed", {0x11, 0xEB, 0x84}},
        {"SUBF extended", {0x11, 0xF0, 0x20, 0x00}},
        {"CMPF extended", {0x11, 0xF1, 0x20, 0x00}},
        {"ADDF extended", {0x11, 0xFB, 0x20, 0x00}},
    };

    for (const auto& opcode : opcodes) {
        SCOPED_TRACE(opcode.name);

        {
            microlind::Bus bus;
            microlind::test::map_flat_ram(bus);
            microlind::Cpu cpu(microlind::CpuMode::MC6809);
            prime_hd6309_test_state(bus, cpu);
            cpu.set_pc(0x0100);
            for (std::size_t i = 0; i < opcode.bytes.size(); ++i) {
                bus.write8(static_cast<uint16_t>(0x0100 + i), opcode.bytes[i]);
            }

            const auto result = cpu.tick(bus);
            const uint16_t expected_pc = static_cast<uint16_t>(0x0100 + (opcode.bytes[0] == 0x10 || opcode.bytes[0] == 0x11 ? 2 : 1));
            EXPECT_EQ(result.cycles, expected_pc - 0x0100u); // the opcode fetches
            EXPECT_EQ(cpu.regs().pc, expected_pc);
            EXPECT_EQ(cpu.regs().md & 0x40, 0);
        }

        {
            microlind::Bus bus;
            microlind::test::map_flat_ram(bus);
            microlind::Cpu cpu(microlind::CpuMode::HD6309);
            prime_hd6309_test_state(bus, cpu);
            cpu.set_pc(0x0100);
            for (std::size_t i = 0; i < opcode.bytes.size(); ++i) {
                bus.write8(static_cast<uint16_t>(0x0100 + i), opcode.bytes[i]);
            }

            const auto result = cpu.tick(bus);
            EXPECT_NE(result.cycles, 1u);
            EXPECT_NE(cpu.regs().pc, 0x3456);
            EXPECT_EQ(cpu.regs().md & 0x80, 0);
        }
    }
}

TEST(CpuExecutionTest, HD6309ExecutesDRegisterLogicInstructions) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {
        0x10, 0x84, 0x0F, 0x0F, // ANDD #$0F0F
        0x10, 0x88, 0xF0, 0x00, // EORD #$F000
        0x10, 0x85, 0xF0, 0x00, // BITD #$F000
    });

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().a = 0xF0;
    cpu.regs().b = 0xF0;

    EXPECT_EQ(cpu.tick(bus).cycles, 5u);
    EXPECT_EQ(cpu.regs().a, 0x00);
    EXPECT_EQ(cpu.regs().b, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_Z, 0);

    EXPECT_EQ(cpu.tick(bus).cycles, 5u);
    EXPECT_EQ(cpu.regs().a, 0xF0);
    EXPECT_EQ(cpu.regs().b, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_N, 0);

    EXPECT_EQ(cpu.tick(bus).cycles, 5u);
    EXPECT_EQ(cpu.regs().a, 0xF0);
    EXPECT_EQ(cpu.regs().b, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_N, 0);
    EXPECT_EQ(cpu.regs().cc & microlind::CC_Z, 0);
}

TEST(CpuExecutionTest, UpdatesArithmeticAndShiftFlags) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {
        0xC3, 0x00, 0x01,       // ADDD #$0001
        0x83, 0x00, 0x01,       // SUBD #$0001
        0x10, 0x48,             // LSLD
        0x10, 0x8B, 0x00, 0x01, // ADDW #$0001
    });

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().a = 0x7F;
    cpu.regs().b = 0xFF;

    EXPECT_EQ(cpu.tick(bus).cycles, 4u);
    EXPECT_EQ(cpu.regs().a, 0x80);
    EXPECT_EQ(cpu.regs().b, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_N, 0);
    EXPECT_NE(cpu.regs().cc & microlind::CC_V, 0);
    EXPECT_EQ(cpu.regs().cc & microlind::CC_C, 0);

    cpu.regs().a = 0x00;
    cpu.regs().b = 0x00;
    EXPECT_EQ(cpu.tick(bus).cycles, 4u);
    EXPECT_EQ(cpu.regs().a, 0xFF);
    EXPECT_EQ(cpu.regs().b, 0xFF);
    EXPECT_NE(cpu.regs().cc & microlind::CC_N, 0);
    EXPECT_NE(cpu.regs().cc & microlind::CC_C, 0);

    cpu.regs().a = 0x80;
    cpu.regs().b = 0x01;
    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().a, 0x00);
    EXPECT_EQ(cpu.regs().b, 0x02);
    EXPECT_NE(cpu.regs().cc & microlind::CC_C, 0);
    EXPECT_NE(cpu.regs().cc & microlind::CC_V, 0);

    cpu.regs().e = 0xFF;
    cpu.regs().f = 0xFF;
    EXPECT_EQ(cpu.tick(bus).cycles, 5u);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_EQ(cpu.regs().f, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_Z, 0);
    EXPECT_NE(cpu.regs().cc & microlind::CC_C, 0);
}

TEST(CpuExecutionTest, HD6309ExecutesDAndEFUnaryInstructions) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {
        0x10, 0x43, // COMD
        0x10, 0x4A, // DECD
        0x10, 0x4C, // INCD
        0x10, 0x4F, // CLRD
        0x11, 0x43, // COME
        0x11, 0x5A, // DECF
        0x11, 0x5C, // INCF
        0x11, 0x5D, // TSTF
        0x11, 0x4F, // CLRE
    });

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().a = 0x00;
    cpu.regs().b = 0xF0;
    cpu.regs().e = 0x00;
    cpu.regs().f = 0x01;

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().a, 0xFF);
    EXPECT_EQ(cpu.regs().b, 0x0F);
    EXPECT_NE(cpu.regs().cc & microlind::CC_C, 0);

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().a, 0xFF);
    EXPECT_EQ(cpu.regs().b, 0x0E);

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().a, 0xFF);
    EXPECT_EQ(cpu.regs().b, 0x0F);

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().a, 0x00);
    EXPECT_EQ(cpu.regs().b, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_Z, 0);

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().e, 0xFF);
    EXPECT_NE(cpu.regs().cc & microlind::CC_N, 0);

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().f, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_Z, 0);

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().f, 0x01);

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().f, 0x01);
    EXPECT_EQ(cpu.regs().cc & microlind::CC_Z, 0);

    EXPECT_EQ(cpu.tick(bus).cycles, 3u);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_NE(cpu.regs().cc & microlind::CC_Z, 0);
}

TEST(CpuExecutionTest, HD6309ExecutesDivdAddressingModes) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {
        0x11, 0x8D, 0x05,       // DIVD #$05
        0x11, 0x9D, 0x20,       // DIVD <$20
        0x11, 0xAD, 0x84,       // DIVD ,X
        0x11, 0xBD, 0x20, 0x00, // DIVD $2000
    });
    bus.write8(0x0020, 0x05);
    bus.write8(0x1234, 0xFE);
    bus.write8(0x2000, 0x07);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);

    cpu.regs().a = 0x00;
    cpu.regs().b = 0x15;
    EXPECT_EQ(cpu.tick(bus).cycles, 25u);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_EQ(cpu.regs().f, 0x04);
    EXPECT_EQ(cpu.regs().a, 0x00);
    EXPECT_EQ(cpu.regs().b, 0x01);

    cpu.regs().a = 0x00;
    cpu.regs().b = 0x16;
    EXPECT_EQ(cpu.tick(bus).cycles, 27u);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_EQ(cpu.regs().f, 0x04);
    EXPECT_EQ(cpu.regs().a, 0x00);
    EXPECT_EQ(cpu.regs().b, 0x02);

    cpu.regs().x = 0x1234;
    cpu.regs().a = 0xFF;
    cpu.regs().b = 0xF7;
    EXPECT_EQ(cpu.tick(bus).cycles, 27u);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_EQ(cpu.regs().f, 0x04);
    EXPECT_EQ(cpu.regs().a, 0xFF);
    EXPECT_EQ(cpu.regs().b, 0xFF);

    cpu.regs().a = 0x00;
    cpu.regs().b = 0x0F;
    EXPECT_EQ(cpu.tick(bus).cycles, 28u);
    EXPECT_EQ(cpu.regs().e, 0x00);
    EXPECT_EQ(cpu.regs().f, 0x02);
    EXPECT_EQ(cpu.regs().a, 0x00);
    EXPECT_EQ(cpu.regs().b, 0x01);
}

TEST(CpuExecutionTest, HD6309DivdByZeroTrapsThroughFFF0Vector) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x11, 0x8D, 0x00});
    bus.write8(0xFFF0, 0x45);
    bus.write8(0xFFF1, 0x67);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().a = 0x12;
    cpu.regs().b = 0x34;

    cpu.regs().s = 0x8000;
    // Three instruction bytes, then the trap: 12 stack writes, the vector and
    // SWI's dead cycles (the docs give no divide-by-zero timing).
    EXPECT_EQ(cpu.tick(bus).cycles, 21u);
    EXPECT_EQ(cpu.regs().pc, 0x4567);
    EXPECT_NE(cpu.regs().md & 0x80, 0);
    EXPECT_EQ(cpu.regs().s, 0x8000 - 12);
    EXPECT_EQ(bus.read8(0x7FFE), 0x01); // stacked PC: next instruction, $0103
    EXPECT_EQ(bus.read8(0x7FFF), 0x03);
}

TEST(CpuExecutionTest, HD6309DivisionByZeroTrapsAcrossAddressingModes) {
    struct TrapCase {
        std::string name;
        std::vector<uint8_t> bytes;
        uint8_t expected_cycles{};
    };

    const std::vector<TrapCase> cases = {
        // Bus cycles up to the zero divisor, then the 18-cycle trap.
        {"DIVD immediate", {0x11, 0x8D, 0x00}, 21},
        {"DIVD direct", {0x11, 0x9D, 0x20}, 22},
        {"DIVD indexed", {0x11, 0xAD, 0x84}, 22},
        {"DIVD extended", {0x11, 0xBD, 0x20, 0x00}, 23},
        {"DIVQ immediate", {0x11, 0x8E, 0x00, 0x00}, 22},
        {"DIVQ direct", {0x11, 0x9E, 0x20}, 23},
        {"DIVQ indexed", {0x11, 0xAE, 0x84}, 23},
        {"DIVQ extended", {0x11, 0xBE, 0x20, 0x00}, 24},
    };

    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        microlind::Bus bus;
        microlind::test::map_flat_ram(bus);
        write_bytes(bus, 0x0100, test.bytes);
        bus.write8(0xFFF0, 0x45);
        bus.write8(0xFFF1, 0x67);
        bus.write8(0x0020, 0x00);
        bus.write8(0x0021, 0x00);
        bus.write8(0x2000, 0x00);
        bus.write8(0x2001, 0x00);

        microlind::Cpu cpu(microlind::CpuMode::HD6309);
        cpu.set_pc(0x0100);
        cpu.regs().a = 0x12;
        cpu.regs().b = 0x34;
        cpu.regs().e = 0x56;
        cpu.regs().f = 0x78;
        cpu.regs().x = 0x2000;
        cpu.regs().s = 0x8000;

        const auto result = cpu.tick(bus);
        EXPECT_EQ(result.cycles, test.expected_cycles);
        EXPECT_EQ(cpu.regs().pc, 0x4567);
        EXPECT_NE(cpu.regs().md & 0x80, 0);
        EXPECT_EQ(cpu.regs().s, 0x8000 - 12);
    }
}

TEST(CpuExecutionTest, HD6309TfmAcceptsDAsPointer) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {0x11, 0x38, 0x01}); // TFM D+,X+
    write_bytes(bus, 0x3000, {0xA1, 0xA2, 0xA3});

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().a = 0x30;
    cpu.regs().b = 0x00;
    cpu.regs().x = 0x4000;
    cpu.regs().e = 0x00;
    cpu.regs().f = 0x03;

    EXPECT_EQ(cpu.tick(bus).cycles, 6u + 3u * 3u);
    EXPECT_EQ(cpu.regs().pc, 0x0103);
    EXPECT_EQ(bus.read8(0x4000), 0xA1);
    EXPECT_EQ(bus.read8(0x4002), 0xA3);
    EXPECT_EQ(cpu.regs().a, 0x30);
    EXPECT_EQ(cpu.regs().b, 0x03);
    EXPECT_EQ(cpu.regs().x, 0x4003);
    EXPECT_EQ(cpu.regs().md & 0x40, 0);
}

TEST(CpuExecutionTest, LeaXYSetOnlyZAndLeaSUSetNoFlags) {
    for (const auto mode : {microlind::CpuMode::MC6809, microlind::CpuMode::HD6309}) {
        for (const uint8_t opcode : {0x30, 0x31, 0x32, 0x33}) {
            SCOPED_TRACE(::testing::Message() << std::hex << int(opcode));
            microlind::Bus bus;
            microlind::test::map_flat_ram(bus);
            write_bytes(bus, 0x0100, {opcode, 0x84}); // LEAr ,X
            microlind::Cpu cpu(mode);
            cpu.set_pc(0x0100);
            cpu.regs().x = 0x0000;
            cpu.regs().cc = microlind::CC_N | microlind::CC_V | microlind::CC_C;
            cpu.tick(bus);
            const bool xy = opcode == 0x30 || opcode == 0x31;
            EXPECT_EQ(cpu.regs().cc, xy ? (microlind::CC_N | microlind::CC_V | microlind::CC_C | microlind::CC_Z)
                                        : (microlind::CC_N | microlind::CC_V | microlind::CC_C));
        }
    }
}

TEST(CpuExecutionTest, HD6309ExecutesBitmdAndAndr) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {
        0x11, 0x3C, 0x40, // BITMD #$40
        0x10, 0x34, 0x01, // ANDR D,X
    });

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().md = 0x40;
    cpu.regs().a = 0x0F;
    cpu.regs().b = 0x0F;
    cpu.regs().x = 0xFF00;

    EXPECT_EQ(cpu.tick(bus).cycles, 4u);
    EXPECT_EQ(cpu.regs().cc & microlind::CC_Z, 0);

    EXPECT_EQ(cpu.tick(bus).cycles, 4u);
    EXPECT_EQ(cpu.regs().x, 0x0F00);
    EXPECT_EQ(cpu.regs().cc & microlind::CC_Z, 0);
}

TEST(CpuExecutionTest, PulsPullsBAndPcFromSystemStack) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x03C0, {0x35, 0x84}); // PULS B,PC
    bus.write8(0x9000, 0x7A);
    bus.write8(0x9001, 0x12);
    bus.write8(0x9002, 0x34);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x03C0);
    cpu.regs().s = 0x9000;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 8u);
    EXPECT_EQ(cpu.regs().b, 0x7A);
    EXPECT_EQ(cpu.regs().pc, 0x1234);
    EXPECT_EQ(cpu.regs().s, 0x9003);
}

TEST(CpuExecutionTest, PshsUsesDocumentedStackMaskOrder) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x03C0, {0x34, 0x84}); // PSHS B,PC

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x03C0);
    cpu.regs().s = 0x9000;
    cpu.regs().b = 0x7A;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 8u);
    EXPECT_EQ(cpu.regs().s, 0x8FFD);
    EXPECT_EQ(bus.peek8(0x8FFD), 0x7A);
    EXPECT_EQ(bus.peek8(0x8FFE), 0x03);
    EXPECT_EQ(bus.peek8(0x8FFF), 0xC2);
}

TEST(CpuExecutionTest, PuluPullsBAndPcFromUserStack) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0400, {0x37, 0x84}); // PULU B,PC
    bus.write8(0xA000, 0x5C);
    bus.write8(0xA001, 0x56);
    bus.write8(0xA002, 0x78);

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0400);
    cpu.regs().u = 0xA000;

    const auto result = cpu.tick(bus);
    EXPECT_EQ(result.cycles, 8u);
    EXPECT_EQ(cpu.regs().b, 0x5C);
    EXPECT_EQ(cpu.regs().pc, 0x5678);
    EXPECT_EQ(cpu.regs().u, 0xA003);
}

TEST(CpuExecutionTest, HD6309ExecutesWStackShortcuts) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    write_bytes(bus, 0x0100, {
        0x10, 0x38, // PSHSW
        0x10, 0x39, // PULSW
        0x10, 0x3A, // PSHUW
        0x10, 0x3B, // PULUW
    });

    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    cpu.regs().s = 0x9000;
    cpu.regs().u = 0xA000;
    cpu.regs().e = 0xBE;
    cpu.regs().f = 0xEF;

    EXPECT_EQ(cpu.tick(bus).cycles, 6u);
    EXPECT_EQ(cpu.regs().s, 0x8FFE);
    EXPECT_EQ(bus.read8(0x8FFE), 0xBE);
    EXPECT_EQ(bus.read8(0x8FFF), 0xEF);

    cpu.regs().e = 0x00;
    cpu.regs().f = 0x00;
    EXPECT_EQ(cpu.tick(bus).cycles, 6u);
    EXPECT_EQ(cpu.regs().s, 0x9000);
    EXPECT_EQ(cpu.regs().e, 0xBE);
    EXPECT_EQ(cpu.regs().f, 0xEF);

    EXPECT_EQ(cpu.tick(bus).cycles, 6u);
    EXPECT_EQ(cpu.regs().u, 0x9FFE);
    EXPECT_EQ(bus.read8(0x9FFE), 0xBE);
    EXPECT_EQ(bus.read8(0x9FFF), 0xEF);

    cpu.regs().e = 0x00;
    cpu.regs().f = 0x00;
    EXPECT_EQ(cpu.tick(bus).cycles, 6u);
    EXPECT_EQ(cpu.regs().u, 0xA000);
    EXPECT_EQ(cpu.regs().e, 0xBE);
    EXPECT_EQ(cpu.regs().f, 0xEF);
}

TEST(CpuExecutionTest, LogicalAndTestInstructionsLeaveCarryAlone) {
    struct Case { std::string name; std::array<uint8_t, 4> program; };
    const Case cases[] = {
        {"ANDD", {0x10, 0x84, 0x0F, 0x0F}}, {"BITD", {0x10, 0x85, 0x0F, 0x0F}},
        {"EORD", {0x10, 0x88, 0x0F, 0x0F}}, {"ORD", {0x10, 0x8A, 0x0F, 0x0F}},
        {"TSTD", {0x10, 0x4D, 0x12, 0x12}}, {"TSTW", {0x10, 0x5D, 0x12, 0x12}},
        {"LDE", {0x11, 0x86, 0x0F, 0x12}},  {"LDF", {0x11, 0xC6, 0x0F, 0x12}},
    };
    for (const auto& test : cases) {
        for (const uint8_t carry : {uint8_t{0}, uint8_t{microlind::CC_C}}) {
            SCOPED_TRACE(test.name);
            microlind::Bus bus;
            microlind::test::map_flat_ram(bus);
            for (uint16_t i = 0; i < test.program.size(); ++i) bus.write8(0x0100 + i, test.program[i]);
            microlind::Cpu cpu(microlind::CpuMode::HD6309);
            cpu.set_pc(0x0100);
            cpu.regs().cc = carry;
            cpu.tick(bus);
            EXPECT_EQ(cpu.regs().cc & microlind::CC_C, carry);
        }
    }
}

TEST(CpuExecutionTest, LoadsAndStoresEAndF) {
    microlind::Bus bus;
    microlind::test::map_flat_ram(bus);
    const std::array<uint8_t, 16> program{
        0x11, 0x86, 0x81,       // LDE #$81
        0x11, 0xB7, 0x02, 0x00, // STE $0200
        0x11, 0xF6, 0x02, 0x00, // LDF $0200
        0x11, 0xD7, 0x40,       // STF <$40
        0x12, 0x12,
    };
    for (uint16_t i = 0; i < program.size(); ++i) bus.write8(0x0100 + i, program[i]);
    microlind::Cpu cpu(microlind::CpuMode::HD6309);
    cpu.set_pc(0x0100);
    for (int i = 0; i < 4; ++i) cpu.tick(bus);
    EXPECT_EQ(cpu.regs().pc, 0x010E);
    EXPECT_EQ(cpu.regs().e, 0x81);
    EXPECT_EQ(cpu.regs().f, 0x81);
    EXPECT_EQ(bus.read8(0x0200), 0x81);
    EXPECT_EQ(bus.read8(0x0040), 0x81);
    EXPECT_NE(cpu.regs().cc & microlind::CC_N, 0);
}

TEST(SerialDeviceTest, ChannelBReceivesAndInterrupts) {
    microlind::devices::XR88C92 serial;
    serial.write8(0x05, 0x20); // IMR: channel B receive
    serial.inject_rx(0x41);
    EXPECT_FALSE(serial.irq_asserted());
    serial.inject_rx_b(0x42);
    EXPECT_TRUE(serial.irq_asserted());
    EXPECT_EQ(serial.read8(0x09) & 0x01, 0x01);
    EXPECT_EQ(serial.read8(0x0B), 0x42);
    EXPECT_FALSE(serial.irq_asserted());
    EXPECT_EQ(serial.read8(0x09) & 0x01, 0x00);
}

} // namespace
