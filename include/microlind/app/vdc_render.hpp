#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "microlind/app/sim_session.hpp"

namespace microlind::app {

struct VdcRgb {
    uint8_t red{};
    uint8_t green{};
    uint8_t blue{};

    friend bool operator==(const VdcRgb&, const VdcRgb&) = default;
};

struct VdcFramebuffer {
    int width{};
    int height{};
    std::vector<uint8_t> rgba;
};

// The displayed area: $01 cells across by $06 rows of (($09 & $1F) + 1)
// lines, one framebuffer pixel per VDC dot.
struct VdcFrameGeometry {
    int width{};
    int height{};
    int columns{};
    int rows{};
    int cell_width{};   // dots per cell, gap included
    int cell_height{};  // lines per cell row
    int pixel_scale{1}; // 2 with double-width pixels ($19 bit 4)
    int stride{};       // bytes from one row (text) or scan line (bitmap) to the next
    // Interlace with doubled vertical resolution ($08 = 3): the frame holds
    // both fields, so its lines are half the usual height on a monitor.
    bool interlaced{};
    const char* error{};
};

// Pixels of the 8-bit pattern shown per cell, and whether semigraphics
// extends the last one through the gap between cells. From $16 (and $19
// bit 4); see docs/VDC_INFO.md "Character width".
struct VdcCharacterWidth {
    int displayed{};
    bool gap_extends{};
};

[[nodiscard]] bool vdc_bitmap_enabled(const VdcSnapshot& snapshot);
[[nodiscard]] bool vdc_attributes_enabled(const VdcSnapshot& snapshot);
[[nodiscard]] VdcFrameGeometry vdc_frame_geometry(const VdcSnapshot& snapshot);
// nullptr means that the geometry and the VRAM payload are valid.
[[nodiscard]] const char* vdc_frame_error(const VdcSnapshot& snapshot);
// Bytes per glyph in the character set: 16, or 32 for cells taller than 16
// scan lines.
[[nodiscard]] std::size_t vdc_glyph_bytes(const VdcSnapshot& snapshot);
[[nodiscard]] VdcCharacterWidth vdc_character_width(const VdcSnapshot& snapshot);
// True when $22/$23 or the horizontal scroll blank every displayed line.
[[nodiscard]] bool vdc_display_blanked(const VdcSnapshot& snapshot);

[[nodiscard]] VdcRgb vdc_rgb(uint8_t color);
// Blink phases count vertical syncs (snapshot.field_count).
[[nodiscard]] bool vdc_blink_visible(const VdcSnapshot& snapshot);
[[nodiscard]] bool vdc_cursor_visible(const VdcSnapshot& snapshot);
[[nodiscard]] bool vdc_cursor_line(const VdcSnapshot& snapshot, int line);
[[nodiscard]] VdcFramebuffer render_vdc_framebuffer(const VdcSnapshot& snapshot);

} // namespace microlind::app
