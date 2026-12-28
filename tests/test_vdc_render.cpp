#include <gtest/gtest.h>
#include <utility>

#include "microlind/app/vdc_render.hpp"

namespace {

using microlind::app::VdcRgb;
using microlind::app::VdcSnapshot;
using microlind::app::render_vdc_framebuffer;
using microlind::app::vdc_rgb;

VdcRgb pixel(const microlind::app::VdcFramebuffer& framebuffer, int x, int y) {
    const std::size_t offset = (static_cast<std::size_t>(y) * framebuffer.width + x) * 4;
    return {
        framebuffer.rgba[offset],
        framebuffer.rgba[offset + 1],
        framebuffer.rgba[offset + 2]};
}

constexpr uint16_t kScreen = 0x0000;
constexpr uint16_t kAttributes = 0x0800;
constexpr uint16_t kCharacters = 0x2000;

// A text screen of 8-dot cells, unscrolled, cursor off, white on black, with
// screen memory at $0000, attributes at $0800 and the character set at $2000.
VdcSnapshot text_snapshot(uint8_t columns, uint8_t rows, uint8_t lines) {
    VdcSnapshot snapshot;
    snapshot.present = true;
    auto& regs = snapshot.registers;
    regs[0x00] = 0x7F;
    regs[0x01] = columns;
    regs[0x06] = rows;
    regs[0x09] = static_cast<uint8_t>(lines - 1);
    regs[0x0A] = 0x20;  // cursor off
    regs[0x16] = 0x78;
    regs[0x17] = static_cast<uint8_t>(lines - 1);
    regs[0x19] = 0x07;  // unscrolled, attributes off
    regs[0x1A] = 0xF0;
    regs[0x22] = 0x7D;
    regs[0x23] = 0x64;
    snapshot.display_start = kScreen;
    snapshot.attribute_start = kAttributes;
    snapshot.character_start = kCharacters;
    snapshot.vram.assign(65536, 0);
    return snapshot;
}

void glyph_line(VdcSnapshot& snapshot, int character, int line, uint8_t bits) {
    snapshot.vram[kCharacters + character * 16 + line] = bits;
}

const VdcRgb kWhite = vdc_rgb(15);
const VdcRgb kBlack = vdc_rgb(0);

TEST(VdcRenderTest, RendersCharacterRamBitsAndShowsLinesUpToCdv) {
    auto snapshot = text_snapshot(1, 1, 3);
    snapshot.registers[0x17] = 1;  // glyph lines 0..1; line 2 is blank
    snapshot.vram[kScreen] = 1;
    glyph_line(snapshot, 1, 0, 0x81);
    glyph_line(snapshot, 1, 1, 0x40);
    glyph_line(snapshot, 1, 2, 0xFF);

    const auto frame = render_vdc_framebuffer(snapshot);

    ASSERT_EQ(frame.width, 8);
    ASSERT_EQ(frame.height, 3);
    EXPECT_EQ(pixel(frame, 0, 0), kWhite);
    EXPECT_EQ(pixel(frame, 1, 0), kBlack);
    EXPECT_EQ(pixel(frame, 7, 0), kWhite);
    EXPECT_EQ(pixel(frame, 1, 1), kWhite);
    EXPECT_EQ(pixel(frame, 0, 2), kBlack);
}

TEST(VdcRenderTest, AttributesGiveForegroundAndAlternateSetWithGlobalBackground) {
    auto snapshot = text_snapshot(1, 1, 1);
    snapshot.registers[0x19] = 0x47;
    snapshot.registers[0x1A] = 0xF2;
    snapshot.vram[kScreen] = 1;
    snapshot.vram[kAttributes] = 0x89;  // alternate set, light red
    snapshot.vram[kCharacters + (256 + 1) * 16] = 0x80;

    const auto frame = render_vdc_framebuffer(snapshot);

    EXPECT_EQ(pixel(frame, 0, 0), vdc_rgb(9));
    EXPECT_EQ(pixel(frame, 1, 0), vdc_rgb(2));
}

TEST(VdcRenderTest, GlobalAndCellReverseCancelEachOther) {
    auto snapshot = text_snapshot(1, 1, 1);
    snapshot.registers[0x19] = 0x47;
    snapshot.registers[0x1A] = 0xF2;
    snapshot.vram[kScreen] = 1;
    snapshot.vram[kAttributes] = 0x49;  // reverse, light red
    glyph_line(snapshot, 1, 0, 0x80);

    auto frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 0, 0), vdc_rgb(2));
    EXPECT_EQ(pixel(frame, 1, 0), vdc_rgb(9));

    snapshot.registers[0x18] = 0x40;
    frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 0, 0), vdc_rgb(9));
    EXPECT_EQ(pixel(frame, 1, 0), vdc_rgb(2));
}

TEST(VdcRenderTest, BlinkCountsFieldsAtOneSixteenthOrOneThirtySecond) {
    VdcSnapshot snapshot;
    for (uint64_t field : {0u, 7u, 16u}) {
        snapshot.field_count = field;
        EXPECT_TRUE(microlind::app::vdc_blink_visible(snapshot)) << field;
    }
    for (uint64_t field : {8u, 15u}) {
        snapshot.field_count = field;
        EXPECT_FALSE(microlind::app::vdc_blink_visible(snapshot)) << field;
    }
    snapshot.registers[0x18] = 0x20;
    snapshot.field_count = 15;
    EXPECT_TRUE(microlind::app::vdc_blink_visible(snapshot));
    snapshot.field_count = 16;
    EXPECT_FALSE(microlind::app::vdc_blink_visible(snapshot));
}

TEST(VdcRenderTest, BlinkingCharacterDisappearsWithItsUnderline) {
    auto snapshot = text_snapshot(1, 1, 2);
    snapshot.registers[0x19] = 0x47;
    snapshot.registers[0x1D] = 1;
    snapshot.vram[kScreen] = 1;
    snapshot.vram[kAttributes] = 0x3F;  // underline, blink, white
    glyph_line(snapshot, 1, 0, 0x80);

    snapshot.field_count = 0;
    auto frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 0, 0), kWhite);
    EXPECT_EQ(pixel(frame, 7, 1), kWhite);
    snapshot.field_count = 8;
    frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 0, 0), kBlack);
    EXPECT_EQ(pixel(frame, 7, 1), kBlack);
}

TEST(VdcRenderTest, CursorModesBlinkWithFieldCount) {
    VdcSnapshot snapshot;
    snapshot.registers[0x0A] = 0x00;
    EXPECT_TRUE(microlind::app::vdc_cursor_visible(snapshot));
    snapshot.registers[0x0A] = 0x20;
    EXPECT_FALSE(microlind::app::vdc_cursor_visible(snapshot));
    snapshot.registers[0x0A] = 0x40;
    snapshot.field_count = 8;
    EXPECT_TRUE(microlind::app::vdc_cursor_visible(snapshot));
    snapshot.field_count = 16;
    EXPECT_FALSE(microlind::app::vdc_cursor_visible(snapshot));
    snapshot.registers[0x0A] = 0x60;
    EXPECT_TRUE(microlind::app::vdc_cursor_visible(snapshot));
    snapshot.field_count = 8;
    EXPECT_FALSE(microlind::app::vdc_cursor_visible(snapshot));
}

TEST(VdcRenderTest, CursorLinesFollowStartAndEndRules) {
    VdcSnapshot snapshot;
    snapshot.registers[0x09] = 7;  // 8-line cells
    const auto lines = [&snapshot](uint8_t start, uint8_t end) {
        snapshot.registers[0x0A] = start;
        snapshot.registers[0x0B] = end;
        std::string shown;
        for (int line = 0; line < 8; ++line) shown += microlind::app::vdc_cursor_line(snapshot, line) ? '#' : '.';
        return shown;
    };
    EXPECT_EQ(lines(1, 5), ".####...");  // end line is excluded
    EXPECT_EQ(lines(3, 3), "...#....");  // equal: one line
    EXPECT_EQ(lines(6, 2), "##....##");  // start > end: inverted
    EXPECT_EQ(lines(5, 20), ".....###"); // end beyond the cell: to the bottom
    EXPECT_EQ(lines(20, 3), "........"); // start beyond the cell: no cursor
}

TEST(VdcRenderTest, CursorReversesTheCellAtItsVramAddressOnStridedRows) {
    auto snapshot = text_snapshot(3, 2, 1);
    snapshot.registers[0x0A] = 0x00;  // steady, line 0 only
    snapshot.registers[0x0B] = 0x00;
    snapshot.registers[0x1B] = 1;     // one skipped byte per row: stride 4
    snapshot.display_start = 0x1000;
    // Row 1 starts at $1004, so the cursor at $1004 is the first cell of row 1.
    snapshot.cursor_position = 0x1004;
    snapshot.vram[0x1004] = 1;
    glyph_line(snapshot, 1, 0, 0x80);

    const auto frame = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(frame.width, 24);
    ASSERT_EQ(frame.height, 2);
    EXPECT_EQ(pixel(frame, 0, 1), kBlack);  // glyph pixel reversed
    EXPECT_EQ(pixel(frame, 1, 1), kWhite);
    EXPECT_EQ(pixel(frame, 8, 1), kBlack);  // not $1005 - 1
    EXPECT_EQ(pixel(frame, 0, 0), kBlack);
}

TEST(VdcRenderTest, UnderlineFillsTheCellAndGapAndIgnoresCdv) {
    auto snapshot = text_snapshot(1, 1, 3);
    snapshot.registers[0x16] = 0x95;  // 10-dot cells, 8 pattern pixels
    snapshot.registers[0x17] = 0;     // only glyph line 0
    snapshot.registers[0x19] = 0x47 + 2;  // unscrolled for 10-dot cells
    snapshot.registers[0x1D] = 2;
    snapshot.vram[kAttributes] = 0x2F;

    const auto frame = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(frame.width, 10);
    for (int x = 0; x < 10; ++x) EXPECT_EQ(pixel(frame, x, 2), kWhite) << x;
    EXPECT_EQ(pixel(frame, 0, 1), kBlack);
}

TEST(VdcRenderTest, TallCellsUseThirtyTwoByteGlyphs) {
    auto snapshot = text_snapshot(1, 1, 18);
    snapshot.vram[kScreen] = 2;
    snapshot.vram[kCharacters + 2 * 32 + 17] = 0x80;  // last scan line of glyph 2

    ASSERT_EQ(microlind::app::vdc_glyph_bytes(snapshot), 32u);
    const auto frame = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(frame.height, 18);
    EXPECT_EQ(pixel(frame, 0, 17), kWhite);
    EXPECT_EQ(pixel(frame, 1, 17), kBlack);
}

TEST(VdcRenderTest, DisplayedWidthFollowsTheMeasuredNibbleRule) {
    VdcSnapshot snapshot;
    const auto shown = [&snapshot](uint8_t horizontal, uint8_t control = 0) {
        snapshot.registers[0x16] = horizontal;
        snapshot.registers[0x19] = control;
        return microlind::app::vdc_character_width(snapshot).displayed;
    };
    EXPECT_EQ(shown(0x78), 8);
    EXPECT_EQ(shown(0x76), 7);
    EXPECT_EQ(shown(0x77), 0);
    EXPECT_EQ(shown(0x32), 3);
    EXPECT_EQ(shown(0x35), 4);
    EXPECT_EQ(shown(0x94), 7);
    EXPECT_EQ(shown(0x95), 8);
    EXPECT_EQ(shown(0x97), 0);
    EXPECT_EQ(shown(0x99), 2);
    EXPECT_EQ(shown(0x9A), 8);
    // Double width: cells are ($16 >> 4) double pixels.
    EXPECT_EQ(shown(0x89, 0x10), 8);
    EXPECT_EQ(shown(0x86, 0x10), 7);
    EXPECT_EQ(shown(0x88, 0x10), 1);  // equal nibbles
    // Semigraphics has no zero width.
    EXPECT_EQ(shown(0x77, 0x20), 8);
}

TEST(VdcRenderTest, SemigraphicsExtendsTheLastPixelThroughTheGapUnlessSaturated) {
    auto snapshot = text_snapshot(1, 1, 1);
    snapshot.registers[0x16] = 0x95;  // 10-dot cells, 8 pattern pixels
    snapshot.registers[0x19] = 0x29;  // semigraphics, unscrolled
    snapshot.vram[kScreen] = 1;
    glyph_line(snapshot, 1, 0, 0x01);

    auto frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 7, 0), kWhite);
    EXPECT_EQ(pixel(frame, 8, 0), kWhite);
    EXPECT_EQ(pixel(frame, 9, 0), kWhite);

    snapshot.registers[0x16] = 0x96;  // width saturates at 8: no gap fill
    frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 7, 0), kWhite);
    EXPECT_EQ(pixel(frame, 8, 0), kBlack);

    snapshot.registers[0x16] = 0x73;  // 4 pattern pixels in an 8-dot cell
    snapshot.registers[0x19] = 0x27;
    glyph_line(snapshot, 1, 0, 0x10);
    frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 2, 0), kBlack);
    for (int x = 3; x < 8; ++x) EXPECT_EQ(pixel(frame, x, 0), kWhite) << x;

    snapshot.registers[0x19] = 0x07;  // without semigraphics only pixel 3
    frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 3, 0), kWhite);
    EXPECT_EQ(pixel(frame, 4, 0), kBlack);
}

TEST(VdcRenderTest, DoubleWidthDoublesEveryPixel) {
    auto snapshot = text_snapshot(2, 1, 1);
    snapshot.registers[0x16] = 0x89;  // 8 double pixels per cell
    snapshot.registers[0x19] = 0x17;  // double width, unscrolled
    snapshot.vram[kScreen] = 1;
    glyph_line(snapshot, 1, 0, 0x81);

    const auto frame = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(frame.width, 32);
    EXPECT_EQ(microlind::app::vdc_frame_geometry(snapshot).pixel_scale, 2);
    EXPECT_EQ(pixel(frame, 0, 0), kWhite);
    EXPECT_EQ(pixel(frame, 1, 0), kWhite);
    EXPECT_EQ(pixel(frame, 2, 0), kBlack);
    EXPECT_EQ(pixel(frame, 14, 0), kWhite);
    EXPECT_EQ(pixel(frame, 15, 0), kWhite);
    EXPECT_EQ(pixel(frame, 16, 0), kBlack);
}

TEST(VdcRenderTest, HorizontalScrollMovesLeftFromCellWidthMinusOne) {
    auto snapshot = text_snapshot(2, 1, 1);
    snapshot.vram[kScreen] = 1;
    snapshot.vram[kScreen + 2] = 2;  // the extra cell fetched past column 1
    glyph_line(snapshot, 1, 0, 0x20);
    glyph_line(snapshot, 2, 0, 0x80);

    auto frame = render_vdc_framebuffer(snapshot);  // $19 = 7: unscrolled
    EXPECT_EQ(pixel(frame, 2, 0), kWhite);
    EXPECT_EQ(pixel(frame, 0, 0), kBlack);
    EXPECT_EQ(pixel(frame, 15, 0), kBlack);

    snapshot.registers[0x19] = 0x05;  // two pixels left
    frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 0, 0), kWhite);
    EXPECT_EQ(pixel(frame, 2, 0), kBlack);
    EXPECT_EQ(pixel(frame, 14, 0), kWhite);  // first pixel of the extra cell

    snapshot.registers[0x19] = 0x08;  // beyond the cell width - 1: blank
    EXPECT_TRUE(microlind::app::vdc_display_blanked(snapshot));
    frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 2, 0), kBlack);
}

TEST(VdcRenderTest, VerticalScrollStartsTheFirstRowAtTheScrollLine) {
    auto snapshot = text_snapshot(1, 1, 4);
    snapshot.vram[kScreen] = 1;
    snapshot.vram[kScreen + 1] = 2;  // the next row, partly shown at the bottom
    glyph_line(snapshot, 1, 2, 0x80);
    glyph_line(snapshot, 2, 0, 0x40);
    snapshot.registers[0x18] = 0x02;

    const auto frame = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(frame.height, 4);
    EXPECT_EQ(pixel(frame, 0, 0), kWhite);
    EXPECT_EQ(pixel(frame, 1, 2), kWhite);
}

TEST(VdcRenderTest, DisplayEnableRegistersCanBlankEveryLine) {
    auto snapshot = text_snapshot(1, 1, 1);
    snapshot.registers[0x1A] = 0xF2;
    EXPECT_FALSE(microlind::app::vdc_display_blanked(snapshot));
    snapshot.registers[0x22] = 0x80;  // begin beyond the line total
    snapshot.registers[0x23] = 0x10;
    EXPECT_TRUE(microlind::app::vdc_display_blanked(snapshot));
    EXPECT_EQ(pixel(render_vdc_framebuffer(snapshot), 0, 0), kBlack);
    snapshot.registers[0x22] = 0x10;  // begin == end inside the line
    EXPECT_TRUE(microlind::app::vdc_display_blanked(snapshot));
    snapshot.registers[0x23] = 0x40;
    EXPECT_FALSE(microlind::app::vdc_display_blanked(snapshot));
    EXPECT_EQ(pixel(render_vdc_framebuffer(snapshot), 0, 0), vdc_rgb(2));
}

VdcSnapshot bitmap_snapshot(uint8_t columns = 2, uint8_t rows = 2, uint8_t lines = 2) {
    auto snapshot = text_snapshot(columns, rows, lines);
    snapshot.registers[0x19] = 0x87;
    snapshot.registers[0x1A] = 0xF2;
    snapshot.display_start = 0x4000;
    snapshot.attribute_start = 0x8000;
    return snapshot;
}

TEST(VdcRenderTest, BitmapUsesScanLineOrderAndMostSignificantBitFirst) {
    auto snapshot = bitmap_snapshot();
    const std::array<uint8_t, 8> bits{0x80, 0x01, 0xAA, 0x55, 0xFF, 0x00, 0x00, 0xFF};
    std::copy(bits.begin(), bits.end(), snapshot.vram.begin() + 0x4000);
    // A solid cursor must not decorate the bitmap.
    snapshot.registers[0x0A] = 0x00;
    snapshot.cursor_position = 0x4000;
    const auto frame = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(frame.width, 16);
    ASSERT_EQ(frame.height, 4);
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 16; ++x) {
            EXPECT_EQ(pixel(frame, x, y), (bits[y * 2 + x / 8] & (0x80 >> (x % 8))) ? kWhite : vdc_rgb(2));
            EXPECT_EQ(frame.rgba[(y * 16 + x) * 4 + 3], 255);
        }
    }
}

TEST(VdcRenderTest, BitmapAttributesUseBothColorNibblesPerRow) {
    auto snapshot = bitmap_snapshot();
    snapshot.registers[0x19] = 0xC7;
    std::fill_n(snapshot.vram.begin() + 0x4000, 8, 0xAA);
    const std::array<uint8_t, 4> colors{0x2F, 0xF2, 0x49, 0x94};
    std::copy(colors.begin(), colors.end(), snapshot.vram.begin() + 0x8000);
    auto frame = render_vdc_framebuffer(snapshot);
    for (int y = 0; y < 4; ++y) {
        for (int column = 0; column < 2; ++column) {
            const auto color = colors[(y / 2) * 2 + column];
            EXPECT_EQ(pixel(frame, column * 8, y), vdc_rgb(color & 0x0F));
            EXPECT_EQ(pixel(frame, column * 8 + 1, y), vdc_rgb(color >> 4));
        }
    }
    snapshot.registers[0x18] = 0x40;
    frame = render_vdc_framebuffer(snapshot);
    EXPECT_EQ(pixel(frame, 0, 0), vdc_rgb(2));
    EXPECT_EQ(pixel(frame, 1, 0), kWhite);
}

TEST(VdcRenderTest, InterlacedBitmapStoresOneFieldAfterTheOther) {
    auto snapshot = bitmap_snapshot(1, 1, 4);
    snapshot.registers[0x08] = 0x03;
    // Field lines: frame lines 0 and 2 come first, then 1 and 3.
    const std::array<uint8_t, 4> stored{0x80, 0x40, 0x20, 0x10};
    std::copy(stored.begin(), stored.end(), snapshot.vram.begin() + 0x4000);
    const auto geometry = microlind::app::vdc_frame_geometry(snapshot);
    EXPECT_TRUE(geometry.interlaced);
    const auto frame = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(frame.height, 4);
    EXPECT_EQ(pixel(frame, 0, 0), kWhite);
    EXPECT_EQ(pixel(frame, 2, 1), kWhite);
    EXPECT_EQ(pixel(frame, 1, 2), kWhite);
    EXPECT_EQ(pixel(frame, 3, 3), kWhite);
}

TEST(VdcRenderTest, BitmapHasNative640By200DimensionsAndCanSwitchBackToText) {
    auto snapshot = bitmap_snapshot(80, 25, 8);
    snapshot.vram[0x4000] = 0x80;
    snapshot.vram[0x4000 + 80 * 200 - 1] = 0x01;
    const auto bitmap = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(bitmap.width, 640);
    ASSERT_EQ(bitmap.height, 200);
    EXPECT_EQ(bitmap.rgba.size(), 640u * 200u * 4u);
    EXPECT_EQ(pixel(bitmap, 0, 0), kWhite);
    EXPECT_EQ(pixel(bitmap, 639, 199), kWhite);

    snapshot.registers[0x19] = 0x07;
    snapshot.display_start = 0x0000;
    snapshot.vram[0] = 1;
    glyph_line(snapshot, 1, 0, 0x40);
    const auto text = render_vdc_framebuffer(snapshot);
    ASSERT_EQ(text.width, 640);
    ASSERT_EQ(text.height, 200);
    EXPECT_EQ(pixel(text, 0, 0), vdc_rgb(2));
    EXPECT_EQ(pixel(text, 1, 0), kWhite);
}

TEST(VdcRenderTest, RejectsInvalidGeometryAndMissingVram) {
    const auto valid = bitmap_snapshot();
    EXPECT_EQ(microlind::app::vdc_frame_error(valid), nullptr);
    for (auto [reg, value] : {std::pair{0x01, 0}, {0x06, 0}, {0x06, 255}}) {
        auto snapshot = valid;
        snapshot.registers[reg] = static_cast<uint8_t>(value);
        if (value == 255) snapshot.registers[0x09] = 7;
        EXPECT_NE(microlind::app::vdc_frame_error(snapshot), nullptr) << reg;
        EXPECT_TRUE(render_vdc_framebuffer(snapshot).rgba.empty());
    }
    auto snapshot = valid;
    snapshot.vram.pop_back();
    EXPECT_NE(microlind::app::vdc_frame_error(snapshot), nullptr);
    snapshot = valid;
    snapshot.present = false;
    EXPECT_TRUE(render_vdc_framebuffer(snapshot).rgba.empty());
    snapshot = valid;
    snapshot.registers[0x08] = 2;  // interlace sync: same picture as non-interlaced
    EXPECT_FALSE(microlind::app::vdc_frame_geometry(snapshot).interlaced);
}

} // namespace
