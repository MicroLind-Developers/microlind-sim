#include "microlind/app/vdc_render.hpp"

#include <algorithm>
#include <array>

namespace microlind::app {
namespace {

constexpr uint8_t kRegHorizontalTotal = 0x00;
constexpr uint8_t kRegColumns = 0x01;
constexpr uint8_t kRegRows = 0x06;
constexpr uint8_t kRegInterlace = 0x08;
constexpr uint8_t kRegCharacterTotalVertical = 0x09;
constexpr uint8_t kRegCursorStart = 0x0A;
constexpr uint8_t kRegCursorEnd = 0x0B;
constexpr uint8_t kRegCharacterHorizontal = 0x16;
constexpr uint8_t kRegCharacterVertical = 0x17;
constexpr uint8_t kRegVerticalScroll = 0x18;
constexpr uint8_t kRegHorizontalScroll = 0x19;
constexpr uint8_t kRegColor = 0x1A;
constexpr uint8_t kRegAddressIncrement = 0x1B;
constexpr uint8_t kRegUnderlineScan = 0x1D;
constexpr uint8_t kRegDisplayEnableBegin = 0x22;
constexpr uint8_t kRegDisplayEnableEnd = 0x23;

// $18
constexpr uint8_t kGlobalReverse = 0x40;
constexpr uint8_t kSlowBlink = 0x20;
// $19
constexpr uint8_t kBitmapMode = 0x80;
constexpr uint8_t kAttributesEnabled = 0x40;
constexpr uint8_t kSemigraphics = 0x20;
constexpr uint8_t kDoubleWidth = 0x10;
// Attribute byte (text mode)
constexpr uint8_t kAlternateCharset = 0x80;
constexpr uint8_t kReverse = 0x40;
constexpr uint8_t kUnderline = 0x20;
constexpr uint8_t kBlink = 0x10;

constexpr int kMaxWidth = 2048;
constexpr int kMaxHeight = 1024;

constexpr std::array<VdcRgb, 16> kRgbiPalette = {{
    {0x00, 0x00, 0x00}, // black
    {0x55, 0x55, 0x55}, // dark gray
    {0x00, 0x00, 0xAA}, // dark blue
    {0x55, 0x55, 0xFF}, // light blue
    {0x00, 0xAA, 0x00}, // dark green
    {0x55, 0xFF, 0x55}, // light green
    {0x00, 0xAA, 0xAA}, // dark cyan
    {0x55, 0xFF, 0xFF}, // light cyan
    {0xAA, 0x00, 0x00}, // dark red
    {0xFF, 0x55, 0x55}, // light red
    {0xAA, 0x00, 0xAA}, // dark magenta
    {0xFF, 0x55, 0xFF}, // light magenta
    {0xAA, 0x55, 0x00}, // brown
    {0xFF, 0xFF, 0x55}, // yellow
    {0xAA, 0xAA, 0xAA}, // light gray
    {0xFF, 0xFF, 0xFF}, // white
}};

// Dots per cell, gap included: ($16 >> 4) + 1, or ($16 >> 4) double-width
// pixels with $19 bit 4.
int cell_dots(const VdcSnapshot& snapshot) {
    const int total = snapshot.registers[kRegCharacterHorizontal] >> 4;
    if ((snapshot.registers[kRegHorizontalScroll] & kDoubleWidth) != 0) return std::max(1, total);
    return total + 1;
}

// Pixels of the pattern byte shown for a cell-total nibble `total` and a
// displayed-width nibble `shown`. Values above the cell width or 8 pixels
// wrap rather than clip, as measured on hardware (VICE's vdc-draw.c table).
int displayed_pixels(int total, int shown) {
    if (total <= 7) {
        if (shown < total) return shown + 1;
        if (shown == total) return 0;
        return total + 1;
    }
    if (shown < 7) return std::min(shown + total - 6, 8);
    if (shown == 7) return 0;
    return shown <= total ? shown - 7 : 8;
}

// Semigraphics continues through the gap when the displayed width above did
// not saturate at 8 pixels.
bool gap_extends(int total, int shown) {
    if (total < 7) return false;
    if (total == 7) return shown <= 7;
    return shown <= 14 - total || (shown >= 8 && shown <= total);
}

void set_pixel(std::vector<uint8_t>& rgba, int width, int x, int y, const VdcRgb& color) {
    const std::size_t offset = (static_cast<std::size_t>(y) * width + x) * 4;
    rgba[offset] = color.red;
    rgba[offset + 1] = color.green;
    rgba[offset + 2] = color.blue;
    rgba[offset + 3] = 0xFF;
}

} // namespace

VdcRgb vdc_rgb(uint8_t color) {
    return kRgbiPalette[color & 0x0F];
}

bool vdc_attributes_enabled(const VdcSnapshot& snapshot) {
    return (snapshot.registers[kRegHorizontalScroll] & kAttributesEnabled) != 0;
}

bool vdc_bitmap_enabled(const VdcSnapshot& snapshot) {
    return (snapshot.registers[kRegHorizontalScroll] & kBitmapMode) != 0;
}

std::size_t vdc_glyph_bytes(const VdcSnapshot& snapshot) {
    return (snapshot.registers[kRegCharacterTotalVertical] & 0x1F) > 15 ? 32 : 16;
}

VdcCharacterWidth vdc_character_width(const VdcSnapshot& snapshot) {
    const uint8_t horizontal = snapshot.registers[kRegCharacterHorizontal];
    const int total = horizontal >> 4;
    const int shown = horizontal & 0x0F;
    const bool double_width = (snapshot.registers[kRegHorizontalScroll] & kDoubleWidth) != 0;
    // Double-width cells are one pixel narrower than the nibble says.
    const int effective_total = double_width && shown < 8 && total >= 1 ? total - 1 : total;

    VdcCharacterWidth width;
    width.displayed = displayed_pixels(effective_total, shown);
    bool semigraphics = (snapshot.registers[kRegHorizontalScroll] & kSemigraphics) != 0;
    if (double_width && total == shown) {
        // Double width with equal nibbles behaves as semigraphics either way.
        semigraphics = true;
        if (shown <= 8) width.displayed = 1;
    }
    if (semigraphics) {
        if (width.displayed == 0) width.displayed = 8;
        width.gap_extends = gap_extends(effective_total, shown);
    }
    return width;
}

VdcFrameGeometry vdc_frame_geometry(const VdcSnapshot& snapshot) {
    VdcFrameGeometry geometry;
    if (!snapshot.present) {
        geometry.error = "No VDC is configured.";
        return geometry;
    }
    const auto& regs = snapshot.registers;
    geometry.columns = regs[kRegColumns];
    geometry.rows = regs[kRegRows];
    geometry.cell_width = cell_dots(snapshot);
    geometry.cell_height = (regs[kRegCharacterTotalVertical] & 0x1F) + 1;
    geometry.pixel_scale = (regs[kRegHorizontalScroll] & kDoubleWidth) != 0 ? 2 : 1;
    geometry.stride = geometry.columns + regs[kRegAddressIncrement];
    geometry.interlaced = (regs[kRegInterlace] & 0x03) == 0x03;
    geometry.width = geometry.columns * geometry.cell_width * geometry.pixel_scale;
    geometry.height = geometry.rows * geometry.cell_height;
    // Bound allocations: up to 8 MiB of RGBA data per frame.
    if (geometry.width <= 0 || geometry.height <= 0 || geometry.width > kMaxWidth || geometry.height > kMaxHeight) {
        geometry.error = "The VDC frame dimensions are invalid or exceed 2048x1024.";
    }
    return geometry;
}

const char* vdc_frame_error(const VdcSnapshot& snapshot) {
    const auto geometry = vdc_frame_geometry(snapshot);
    if (geometry.error) return geometry.error;
    if (snapshot.vram.size() != 65536) return "The VDC snapshot has no VRAM copy.";
    return nullptr;
}

bool vdc_display_blanked(const VdcSnapshot& snapshot) {
    const auto& regs = snapshot.registers;
    const uint8_t total = regs[kRegHorizontalTotal];
    const uint8_t begin = regs[kRegDisplayEnableBegin];
    const uint8_t end = regs[kRegDisplayEnableEnd];
    // Display enable never rises inside the line (VICE's two known cases).
    if ((begin > total && end <= total) || (begin == end && end <= total)) return true;
    // A horizontal scroll beyond the cell width - 1 blanks the line.
    return (regs[kRegHorizontalScroll] & 0x0F) > cell_dots(snapshot) - 1;
}

bool vdc_blink_visible(const VdcSnapshot& snapshot) {
    // Character blink at 1/16 or 1/32 of the field rate.
    const uint64_t half_period = (snapshot.registers[kRegVerticalScroll] & kSlowBlink) != 0 ? 16u : 8u;
    return (snapshot.field_count & half_period) == 0;
}

bool vdc_cursor_visible(const VdcSnapshot& snapshot) {
    switch ((snapshot.registers[kRegCursorStart] >> 5) & 0x03) {
    case 0: return true;                                // steady
    case 1: return false;                               // off
    case 2: return (snapshot.field_count & 8u) != 0;    // 1/16 field rate
    default: return (snapshot.field_count & 16u) != 0;  // 1/32 field rate
    }
}

bool vdc_cursor_line(const VdcSnapshot& snapshot, int line) {
    // The cursor covers lines start..end-1; start == end gives one line and
    // start > end wraps (an inverted cursor). An end beyond the cell is never
    // reached, so the cursor runs to the bottom of the cell; a start beyond
    // the cell is never reached either, so there is no cursor (oxyron.de).
    const int start = snapshot.registers[kRegCursorStart] & 0x1F;
    const int end = snapshot.registers[kRegCursorEnd] & 0x1F;
    if (start > (snapshot.registers[kRegCharacterTotalVertical] & 0x1F)) return false;
    if (start == end) return line == start;
    if (start < end) return line >= start && line < end;
    return line >= start || line < end;
}

VdcFramebuffer render_vdc_framebuffer(const VdcSnapshot& snapshot) {
    VdcFramebuffer framebuffer;
    if (vdc_frame_error(snapshot)) return framebuffer;
    const auto geometry = vdc_frame_geometry(snapshot);
    framebuffer.width = geometry.width;
    framebuffer.height = geometry.height;
    framebuffer.rgba.resize(static_cast<std::size_t>(framebuffer.width) * framebuffer.height * 4);

    const auto& regs = snapshot.registers;
    if (vdc_display_blanked(snapshot)) {
        for (int y = 0; y < framebuffer.height; ++y) {
            for (int x = 0; x < framebuffer.width; ++x) set_pixel(framebuffer.rgba, framebuffer.width, x, y, vdc_rgb(0));
        }
        return framebuffer;
    }

    const auto vram = [&snapshot](uint32_t address) { return snapshot.vram[address & 0xFFFF]; };
    const bool bitmap = vdc_bitmap_enabled(snapshot);
    const bool attributes = vdc_attributes_enabled(snapshot);
    const bool reverse_screen = (regs[kRegVerticalScroll] & kGlobalReverse) != 0;
    const bool semigraphics_mode = (regs[kRegHorizontalScroll] & kSemigraphics) != 0 ||
        ((regs[kRegHorizontalScroll] & kDoubleWidth) != 0 &&
            (regs[kRegCharacterHorizontal] >> 4) == (regs[kRegCharacterHorizontal] & 0x0F));
    const VdcCharacterWidth width = vdc_character_width(snapshot);
    const uint8_t displayed_mask = static_cast<uint8_t>(0xFF00u >> width.displayed);
    const uint8_t last_pixel = width.displayed > 0 ? static_cast<uint8_t>(0x80u >> (width.displayed - 1)) : 0;
    const uint8_t after_last = static_cast<uint8_t>(0xFFu >> width.displayed);
    const std::size_t glyph_bytes = vdc_glyph_bytes(snapshot);
    const int glyph_lines = regs[kRegCharacterVertical] & 0x1F;
    const int underline_line = regs[kRegUnderlineScan] & 0x1F;
    const bool blink_visible = vdc_blink_visible(snapshot);
    const bool cursor_visible = !bitmap && vdc_cursor_visible(snapshot);
    const uint8_t default_foreground = regs[kRegColor] >> 4;
    const uint8_t background = regs[kRegColor] & 0x0F;

    const int cell = geometry.cell_width;
    const int scale = geometry.pixel_scale;
    // Scroll: the unscrolled position is the cell width - 1; smaller values
    // move the picture left, fetching one extra cell per row on the right.
    const int scroll_offset = cell - 1 - (regs[kRegHorizontalScroll] & 0x0F);
    const int vertical_scroll = regs[kRegVerticalScroll] & 0x1F;
    const int field_lines = geometry.rows * geometry.cell_height / 2;

    std::vector<VdcRgb> line_pixels(static_cast<std::size_t>(geometry.columns + 1) * cell);
    for (int y = 0; y < geometry.height; ++y) {
        // The first row starts at line $18 & $1F of its cells.
        const int content_line = y + vertical_scroll;
        const int row = content_line / geometry.cell_height;
        const int line = content_line % geometry.cell_height;
        const uint32_t row_offset = static_cast<uint32_t>(row) * geometry.stride;

        for (int column = 0; column <= geometry.columns; ++column) {
            uint8_t pattern = 0;
            bool gap = false;
            uint8_t foreground = default_foreground;
            uint8_t cell_background = background;
            uint8_t attribute = 0;
            if (attributes) attribute = vram(snapshot.attribute_start + row_offset + column);

            if (bitmap) {
                // Interlaced bitmaps store one field after the other.
                const uint32_t scan_line = geometry.interlaced
                    ? static_cast<uint32_t>((content_line & 1) * field_lines + (content_line >> 1))
                    : static_cast<uint32_t>(content_line);
                pattern = static_cast<uint8_t>(vram(snapshot.display_start + scan_line * geometry.stride + column) & displayed_mask);
                if (attributes) {
                    foreground = attribute & 0x0F;
                    cell_background = attribute >> 4;
                }
            } else {
                const uint32_t cell_address = (snapshot.display_start + row_offset + column) & 0xFFFF;
                const uint8_t character = vram(cell_address);
                if (line <= glyph_lines) {
                    const uint32_t glyph = snapshot.character_start +
                        ((attribute & kAlternateCharset) != 0 ? 256u * glyph_bytes : 0u) +
                        character * glyph_bytes + static_cast<uint32_t>(line);
                    pattern = static_cast<uint8_t>(vram(glyph) & displayed_mask);
                }
                if (attributes) {
                    foreground = attribute & 0x0F;
                    if ((attribute & kUnderline) != 0 && line == underline_line) {
                        pattern = 0xFF;
                        gap = true;
                    }
                    if ((attribute & kBlink) != 0 && !blink_visible) {
                        pattern = 0;
                        gap = false;
                    }
                }
                if (semigraphics_mode && (pattern & last_pixel) != 0) {
                    pattern |= after_last;
                    gap = width.gap_extends;
                }
                if ((attribute & kReverse) != 0) {
                    pattern ^= 0xFF;
                    gap = !gap;
                }
                if (cursor_visible && cell_address == snapshot.cursor_position && vdc_cursor_line(snapshot, line)) {
                    pattern ^= 0xFF;
                    gap = !gap;
                }
            }
            if (bitmap && semigraphics_mode && (pattern & last_pixel) != 0) {
                pattern |= after_last;
                gap = width.gap_extends;
            }
            if (reverse_screen) {
                pattern ^= 0xFF;
                gap = !gap;
            }

            const VdcRgb on = vdc_rgb(foreground);
            const VdcRgb off = vdc_rgb(cell_background);
            for (int x = 0; x < cell; ++x) {
                const bool lit = x < 8 ? (pattern & (0x80u >> x)) != 0 : gap;
                line_pixels[static_cast<std::size_t>(column) * cell + x] = lit ? on : off;
            }
        }

        for (int dot = 0; dot < geometry.columns * cell; ++dot) {
            const VdcRgb& color = line_pixels[static_cast<std::size_t>(dot + scroll_offset)];
            for (int repeat = 0; repeat < scale; ++repeat) {
                set_pixel(framebuffer.rgba, framebuffer.width, dot * scale + repeat, y, color);
            }
        }
    }
    return framebuffer;
}

} // namespace microlind::app
