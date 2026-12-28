#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <utility>

#include "microlind/devices/memory.hpp"
#include "microlind/devices/vdc.hpp"
#include "microlind/simulator.hpp"

namespace {

class VdcBlockCopyTest : public testing::Test {
protected:
    void write_register(uint8_t reg, uint8_t value) {
        vdc.write8(0, reg);
        vdc.write8(1, value);
    }

    void write_address(uint8_t high_reg, uint16_t address) {
        write_register(high_reg, static_cast<uint8_t>(address >> 8));
        write_register(static_cast<uint8_t>(high_reg + 1), static_cast<uint8_t>(address));
    }

    void write_byte(uint16_t address, uint8_t value) {
        write_address(0x12, address);
        write_register(0x1F, value);
    }

    uint8_t peek_byte(uint16_t address) {
        write_address(0x12, address);
        vdc.write8(0, 0x1F);
        return vdc.peek8(1);
    }

    uint16_t source_address() const {
        return static_cast<uint16_t>((vdc.registers()[0x20] << 8) | vdc.registers()[0x21]);
    }

    void prepare_copy(uint16_t source, uint16_t destination) {
        write_address(0x20, source);
        write_address(0x12, destination);
        write_register(0x18, 0xD5); // copy bit together with other display control bits
    }

    microlind::devices::Vdc8568 vdc;
};

struct CopyCase {
    uint16_t source;
    uint16_t destination;
    uint16_t count;
};

class VdcBlockCopyCountTest : public VdcBlockCopyTest, public testing::WithParamInterface<CopyCase> {};

TEST_P(VdcBlockCopyCountTest, CopiesExactCountAndAdvancesBothAddresses) {
    const auto [source, destination, count] = GetParam();
    for (uint16_t i = 0; i < count; ++i) {
        write_byte(static_cast<uint16_t>(source + i), static_cast<uint8_t>(i ^ 0xA5));
    }
    write_byte(static_cast<uint16_t>(destination - 1), 0x5A);
    write_byte(static_cast<uint16_t>(destination + count), 0xC3);
    write_register(0x1B, 80); // display row stride must not affect block transfers
    prepare_copy(source, destination);

    const auto version = vdc.frame_version();
    // Selecting or reading the count register does not start a copy.
    vdc.write8(0, 0x1E);
    vdc.peek8(1);
    vdc.read8(1);
    EXPECT_EQ(vdc.update_address(), destination);
    EXPECT_EQ(source_address(), source);
    EXPECT_EQ(vdc.frame_version(), version);

    vdc.write8(1, static_cast<uint8_t>(count));

    EXPECT_EQ(vdc.update_address(), static_cast<uint16_t>(destination + count));
    EXPECT_EQ(source_address(), static_cast<uint16_t>(source + count));
    EXPECT_EQ(vdc.frame_version(), version + 1);
    // Busy for two 8-dot character clocks per copied byte (read and write):
    // at the default 1 MHz CPU and 16 MHz dot clock that is count CPU cycles.
    EXPECT_EQ(vdc.status() & 0x80, 0);
    vdc.tick(static_cast<uint32_t>(count - 1));
    EXPECT_EQ(vdc.status() & 0x80, 0);
    vdc.tick(1);
    EXPECT_EQ(vdc.status() & 0x80, 0x80);
    for (uint16_t i = 0; i < count; ++i) {
        SCOPED_TRACE(i);
        EXPECT_EQ(peek_byte(static_cast<uint16_t>(destination + i)), static_cast<uint8_t>(i ^ 0xA5));
        EXPECT_EQ(peek_byte(static_cast<uint16_t>(source + i)), static_cast<uint8_t>(i ^ 0xA5));
    }
    EXPECT_EQ(peek_byte(static_cast<uint16_t>(destination - 1)), 0x5A);
    EXPECT_EQ(peek_byte(static_cast<uint16_t>(destination + count)), 0xC3);
}

INSTANTIATE_TEST_SUITE_P(CountsAndWrapping, VdcBlockCopyCountTest, testing::Values(
    CopyCase{0x40FF, 0x20FF, 1},
    CopyCase{0x40FE, 0x20FE, 3},
    CopyCase{0x4000, 0x2000, 255},
    CopyCase{0x4000, 0x2000, 256},
    CopyCase{0xFFF0, 0x2000, 256},
    CopyCase{0x4000, 0xFFF0, 256}));

TEST_F(VdcBlockCopyTest, HigherOverlappingDestinationRepeatsEarlierWrites) {
    write_byte(0x2000, 'A');
    write_byte(0x2001, 'B');
    write_byte(0x2002, 'C');
    prepare_copy(0x2000, 0x2001);
    write_register(0x1E, 3);

    for (uint16_t address = 0x2000; address < 0x2004; ++address) {
        EXPECT_EQ(peek_byte(address), 'A');
    }
}

TEST_F(VdcBlockCopyTest, LowerOverlappingDestinationCopiesSuccessiveSourceBytes) {
    write_byte(0x2001, 'A');
    write_byte(0x2002, 'B');
    write_byte(0x2003, 'C');
    prepare_copy(0x2001, 0x2000);
    write_register(0x1E, 3);

    EXPECT_EQ(peek_byte(0x2000), 'A');
    EXPECT_EQ(peek_byte(0x2001), 'B');
    EXPECT_EQ(peek_byte(0x2002), 'C');
    EXPECT_EQ(peek_byte(0x2003), 'C');
}

TEST_F(VdcBlockCopyTest, CopyToSameAddressPreservesDataAndWrapsBothPointers) {
    write_byte(0xFFFF, 'A');
    write_byte(0x0000, 'B');
    prepare_copy(0xFFFF, 0xFFFF);
    write_register(0x1E, 2);

    EXPECT_EQ(source_address(), 0x0001);
    EXPECT_EQ(vdc.update_address(), 0x0001);
    EXPECT_EQ(peek_byte(0xFFFF), 'A');
    EXPECT_EQ(peek_byte(0x0000), 'B');
}

TEST_F(VdcBlockCopyTest, RepeatedCountsContinueCopyAndClearingCopyBitRestoresFill) {
    write_byte(0x4000, 'A');
    write_byte(0x4001, 'B');
    write_byte(0x4002, 'C'); // also latches the fill byte in register $1F
    prepare_copy(0x4000, 0x2000);
    write_register(0x1E, 1);
    write_register(0x1E, 2);

    EXPECT_EQ(source_address(), 0x4003);
    EXPECT_EQ(vdc.update_address(), 0x2003);
    EXPECT_EQ(vdc.registers()[0x1F], 'C');
    write_register(0x18, 0x55);
    write_register(0x1E, 2);
    EXPECT_EQ(source_address(), 0x4003);
    EXPECT_EQ(vdc.update_address(), 0x2005);
    EXPECT_EQ(peek_byte(0x2000), 'A');
    EXPECT_EQ(peek_byte(0x2001), 'B');
    EXPECT_EQ(peek_byte(0x2002), 'C');
    EXPECT_EQ(peek_byte(0x2003), 'C');
    EXPECT_EQ(peek_byte(0x2004), 'C');
    EXPECT_EQ(peek_byte(0x2005), 0x00);
}

TEST_F(VdcBlockCopyTest, VramCopyWrapsWithoutChangingDeviceState) {
    write_byte(0xFFFF, 0x81);
    write_byte(0x0000, 0x42);
    write_byte(0x0001, 0x24);
    const auto registers = vdc.registers();
    const auto version = vdc.frame_version();
    const auto selected = vdc.selected_register();
    std::array<uint8_t, 3> bytes{};
    vdc.copy_vram(0xFFFF, bytes);
    EXPECT_EQ(bytes, (std::array<uint8_t, 3>{0x81, 0x42, 0x24}));
    vdc.copy_vram(0xFFFF, {});
    EXPECT_EQ(vdc.registers(), registers);
    EXPECT_EQ(vdc.frame_version(), version);
    EXPECT_EQ(vdc.selected_register(), selected);
}

TEST_F(VdcBlockCopyTest, BitmapGeometryRegisterChangesInvalidateDisplay) {
    EXPECT_EQ(vdc.registers()[0x01], 80);
    EXPECT_EQ(vdc.registers()[0x1B], 0);
    for (uint8_t reg : {0x01, 0x06, 0x08, 0x1B}) {
        const auto version = vdc.frame_version();
        write_register(reg, 1);
        EXPECT_EQ(vdc.frame_version(), version + 1);
    }
}

// Status: bit 7 ready, bit 6 light pen, bit 5 vertical blank, bits 2-0
// version (C128 Programmer's Reference Guide).
TEST(VdcTimingTest, StatusReportsReadyVersionAndNoBlankAtFrameStart) {
    microlind::devices::Vdc8568 vdc;
    EXPECT_EQ(vdc.status(), 0x80 | microlind::devices::Vdc8568::Version);
    EXPECT_EQ(vdc.read8(0), vdc.status());
    EXPECT_EQ(vdc.raster_line(), 0u);
}

TEST(VdcTimingTest, VerticalBlankFollowsDisplayedRowsAtFiftyHertz) {
    // 1 MHz CPU: 16 dots per cycle. Reset timing (PAL): 128 x 8 = 1024 dots
    // per line, 39 x 8 = 312 lines, 25 x 8 = 200 displayed lines.
    microlind::devices::Vdc8568 vdc(1'000'000);
    ASSERT_EQ(vdc.dots_per_line(), 1024u);
    ASSERT_EQ(vdc.lines_per_frame(), 312u);
    ASSERT_EQ(vdc.displayed_lines(), 200u);

    vdc.tick(12799); // dot 204784: line 199
    EXPECT_EQ(vdc.raster_line(), 199u);
    EXPECT_FALSE(vdc.vertical_blank());
    vdc.tick(1); // dot 204800: line 200
    EXPECT_TRUE(vdc.vertical_blank());
    EXPECT_EQ(vdc.status() & 0x20, 0x20);
    EXPECT_EQ(vdc.field_count(), 0u);
    vdc.tick(19968 - 12800); // 319488 dots: the next frame starts
    EXPECT_EQ(vdc.raster_line(), 0u);
    EXPECT_FALSE(vdc.vertical_blank());
    EXPECT_EQ(vdc.field_count(), 1u);
    vdc.tick(19968 * 49); // 50 frames per (simulated) second at 1 MHz
    EXPECT_EQ(vdc.field_count(), 50u);

    // Fractional dots carry over: a 3 MHz CPU gives 16/3 dots per cycle.
    microlind::devices::Vdc8568 fast(3'000'000);
    for (int i = 0; i < 192; ++i) fast.tick(1);
    EXPECT_EQ(fast.raster_line(), 1u); // 192 * 16 / 3 = 1024 dots
}

TEST(VdcTimingTest, InterlaceSplitsTheFrameIntoTwoFields) {
    microlind::devices::Vdc8568 vdc(1'000'000);
    vdc.write8(0, 0x05);
    vdc.write8(1, 0x01); // 313 lines: fields of 157 and 156
    vdc.write8(0, 0x08);
    vdc.write8(1, 0x03);
    ASSERT_TRUE(vdc.interlaced());
    EXPECT_EQ(vdc.lines_in_field(0), 157u);
    EXPECT_EQ(vdc.lines_in_field(1), 156u);
    EXPECT_EQ(vdc.displayed_lines(), 100u);

    vdc.tick(100 * 64); // line 100 of field 0
    EXPECT_EQ(vdc.field(), 0u);
    EXPECT_TRUE(vdc.vertical_blank());
    vdc.tick(57 * 64); // line 0 of field 1
    EXPECT_EQ(vdc.field(), 1u);
    EXPECT_EQ(vdc.raster_line(), 0u);
    EXPECT_FALSE(vdc.vertical_blank());
    EXPECT_EQ(vdc.field_count(), 1u);
    vdc.tick(156 * 64); // the next frame
    EXPECT_EQ(vdc.field(), 0u);
    EXPECT_EQ(vdc.field_count(), 2u);
}

TEST(VdcTimingTest, DoubleWidthCharacterClocksSpanTwiceTheDots) {
    microlind::devices::Vdc8568 vdc;
    EXPECT_EQ(vdc.dots_per_character(), 8u);
    vdc.write8(0, 0x16);
    vdc.write8(1, 0x89);
    vdc.write8(0, 0x19);
    vdc.write8(1, 0x17);
    EXPECT_EQ(vdc.dots_per_character(), 16u);
    vdc.write8(0, 0x00);
    vdc.write8(1, 0x3F); // C128 40-column timing: 64 clocks of 16 dots
    EXPECT_EQ(vdc.dots_per_line(), 1024u);
}

TEST(VdcTimingTest, BlockFillIsBusyForOneCharacterClockPerByte) {
    microlind::devices::Vdc8568 vdc;
    vdc.write8(0, 0x1F);
    vdc.write8(1, 0x20);
    vdc.write8(0, 0x1E);
    vdc.write8(1, 4); // 4 bytes: 32 dots = 2 cycles at 1 MHz
    EXPECT_TRUE(vdc.busy());
    EXPECT_EQ(vdc.status() & 0x80, 0);
    vdc.tick(1);
    EXPECT_TRUE(vdc.busy());
    vdc.tick(1);
    EXPECT_EQ(vdc.status() & 0x80, 0x80);
}

TEST(VdcTimingTest, BlockCopyIsBusyTwiceAsLongAsFill) {
    microlind::devices::Vdc8568 vdc;
    vdc.write8(0, 0x18);
    vdc.write8(1, 0x80);
    vdc.write8(0, 0x1E);
    vdc.write8(1, 4); // 4 bytes: 64 dots = 4 cycles at 1 MHz
    vdc.tick(3);
    EXPECT_TRUE(vdc.busy());
    vdc.tick(1);
    EXPECT_FALSE(vdc.busy());
}

TEST(VdcRegisterTest, UnusedBitsReadBackAsOne) {
    microlind::devices::Vdc8568 vdc;
    const auto read = [&vdc](uint8_t reg) {
        vdc.write8(0, reg);
        return vdc.read8(1);
    };
    const auto write = [&vdc](uint8_t reg, uint8_t value) {
        vdc.write8(0, reg);
        vdc.write8(1, value);
    };
    for (auto [reg, unused] : {std::pair<uint8_t, uint8_t>{0x05, 0xE0}, {0x08, 0xFC}, {0x09, 0xE0},
             {0x0A, 0x80}, {0x0B, 0xE0}, {0x17, 0xE0}, {0x1C, 0x0F}, {0x1D, 0xE0}, {0x24, 0xF0}, {0x25, 0x3F}}) {
        write(reg, 0x00);
        EXPECT_EQ(read(reg), unused) << int(reg);
        EXPECT_EQ(vdc.registers()[reg], 0x00);
    }
    write(0x01, 0x00);
    EXPECT_EQ(read(0x01), 0x00);
    EXPECT_EQ(read(0x26), 0xFF); // no such register
}

TEST(VdcRegisterTest, ResetShowsAnUnscrolledFiftyHertzTextScreen) {
    microlind::devices::Vdc8568 vdc;
    const auto& regs = vdc.registers();
    EXPECT_EQ(regs[0x00], 0x7F);
    EXPECT_EQ(regs[0x04], 0x26);
    EXPECT_EQ(regs[0x19] & 0x0F, (regs[0x16] >> 4)); // scroll = cell width - 1
    EXPECT_EQ(regs[0x1C] & 0x10, 0x10);              // 64 KiB addressing
    microlind::devices::Vdc8568 small(1'000'000, microlind::devices::Vdc8568::VramSize16K);
    EXPECT_EQ(small.vram_size(), 16384u);
    EXPECT_EQ(small.registers()[0x1C] & 0x10, 0x00);
}

TEST(VdcVramTest, SixteenKilobytesWrapAtFourteenAddressBits) {
    microlind::devices::Vdc8568 vdc(1'000'000, microlind::devices::Vdc8568::VramSize16K);
    EXPECT_EQ(vdc.vram_index(0x4001), 0x0001u);
    EXPECT_EQ(vdc.vram_index(0xFFFF), 0x3FFFu);
    // Data written at $4001 reads back at $0001.
    vdc.write8(0, 0x12); vdc.write8(1, 0x40);
    vdc.write8(0, 0x13); vdc.write8(1, 0x01);
    vdc.write8(0, 0x1F); vdc.write8(1, 0x5A);
    std::array<uint8_t, 1> byte{};
    vdc.copy_vram(0x0001, byte);
    EXPECT_EQ(byte[0], 0x5A);
}

TEST(VdcVramTest, MismatchedAddressingModeRemapsAddressBits) {
    // 16 KiB addressing on 64 KiB chips: A8-A13 move up one bit, A8 repeats.
    microlind::devices::Vdc8568 large(1'000'000, microlind::devices::Vdc8568::VramSize64K);
    large.write8(0, 0x1C);
    large.write8(1, 0x20);
    EXPECT_EQ(large.vram_index(0x00FF), 0x00FFu);
    EXPECT_EQ(large.vram_index(0x0100), 0x0300u);
    EXPECT_EQ(large.vram_index(0x0200), 0x0400u);
    EXPECT_EQ(large.vram_index(0x3F00), 0x7F00u);
    // 64 KiB addressing on 16 KiB chips: A8 and A15 are lost.
    microlind::devices::Vdc8568 small(1'000'000, microlind::devices::Vdc8568::VramSize16K);
    small.write8(0, 0x1C);
    small.write8(1, 0x30);
    EXPECT_EQ(small.vram_index(0x0100), 0x0000u);
    EXPECT_EQ(small.vram_index(0x0200), 0x0100u);
    EXPECT_EQ(small.vram_index(0xFFFF), 0x3FFFu);
    EXPECT_EQ(small.vram_index(0x7E00), 0x3F00u);
}

TEST(VdcTimingTest, CpuLoopWaitsForVerticalBlankThroughTheBus) {
    microlind::Simulator sim(microlind::CpuMode::HD6309, 1'000'000);
    auto ram = std::make_unique<microlind::devices::Memory>(0xF000, true);
    const uint8_t program[] = {
        0xB6, 0xF4, 0x40, // loop: LDA $F440
        0x84, 0x20,       //       ANDA #$20
        0x27, 0xF9,       //       BEQ loop
        0x12,             //       NOP
    };
    for (std::size_t i = 0; i < sizeof program; ++i) ram->write8(static_cast<uint16_t>(0x1000 + i), program[i]);
    ASSERT_FALSE(sim.map_device(0x0000, 0xEFFF, std::move(ram)));
    ASSERT_FALSE(sim.map_device(0xF440, 0xF441, microlind::BusDeviceSelect::Video,
                                std::make_unique<microlind::devices::Vdc8568>(1'000'000)));
    sim.cpu().set_pc(0x1000);

    uint64_t cycles = 0;
    while (sim.cpu().regs().pc != 0x1007 && cycles < 100'000) cycles += sim.tick().cycles;
    ASSERT_EQ(sim.cpu().regs().pc, 0x1007);
    // Blanking starts at CPU cycle 12800; the loop is 11 cycles long.
    EXPECT_GE(cycles, 12800u);
    EXPECT_LE(cycles, 12800u + 11u);
}

} // namespace
