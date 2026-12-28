#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "microlind/bus.hpp"

namespace microlind::devices {

class Vdc8568 : public BusDevice {
public:
    // $00-$24 exist on both chips; $25 (HSYNC/VSYNC polarity) is 8568 only.
    static constexpr uint8_t RegisterCount = 0x26;
    // The chip addresses 64 KiB; VRAM is 16 KiB (4416 DRAMs) or 64 KiB (4464).
    static constexpr std::size_t AddressSpace = 65536;
    static constexpr std::size_t VramSize16K = 16384;
    static constexpr std::size_t VramSize64K = 65536;

    static constexpr uint32_t DefaultDotClockHz = 16'000'000;
    // Status bits 2-0: chip version (0 = 8563 R7/R8, 1 = 8563 R9, 2 = 8568).
    static constexpr uint8_t Version = 2;

    // cpu_hz converts the CPU cycles delivered by tick() into VDC dots.
    // vram_size is the fitted VRAM: VramSize16K or VramSize64K.
    explicit Vdc8568(uint32_t cpu_hz = 1'000'000, std::size_t vram_size = VramSize64K,
        uint32_t dot_clock_hz = DefaultDotClockHz);

    [[nodiscard]] static bool valid_vram_size(std::size_t size) {
        return size == VramSize16K || size == VramSize64K;
    }

    uint8_t read8(uint16_t offset) override;
    uint8_t peek8(uint16_t offset) override;
    void write8(uint16_t offset, uint8_t value) override;
    void tick(uint32_t cycles) override;
    [[nodiscard]] bool wants_phase_ticks() const override { return false; }
    [[nodiscard]] bool wants_ticks() const override { return true; }

    // Raster timing (C128 Programmer's Reference Guide, chapter 10): a line
    // is ($00 + 1) character clocks; a character clock is (($16 >> 4) + 1)
    // dots, or 2 * ($16 >> 4) dots with double-width pixels ($19 bit 4). A
    // frame is ($04 + 1) character rows of (($09 & $1F) + 1) lines plus
    // ($05 & $1F) adjust lines. With interlace ($08 = 3) the frame is split
    // into two fields of half the lines each. Vertical blank covers the lines
    // of a field after the $06 displayed rows.
    [[nodiscard]] uint32_t dots_per_character() const;
    [[nodiscard]] uint32_t dots_per_line() const;
    [[nodiscard]] uint32_t lines_per_frame() const;
    [[nodiscard]] uint32_t lines_in_field(uint32_t field) const;
    [[nodiscard]] uint32_t displayed_lines() const;
    [[nodiscard]] bool interlaced() const { return (regs_[0x08] & 0x03) == 0x03; }
    // Field within the frame (always 0 without interlace) and the raster line
    // within that field.
    [[nodiscard]] uint32_t field() const;
    [[nodiscard]] uint32_t raster_line() const;
    [[nodiscard]] bool vertical_blank() const;
    // Fields (vertical syncs) since reset; drives cursor and character blink.
    [[nodiscard]] uint64_t field_count() const { return field_count_; }
    // Block fill keeps the ready bit clear for one character clock per byte,
    // block copy for two (it reads and writes every byte).
    [[nodiscard]] bool busy() const { return busy_dots_ != 0; }

    [[nodiscard]] uint8_t selected_register() const { return selected_register_; }
    [[nodiscard]] uint8_t status() const;
    // Register contents as written; reads through the data port also set the
    // unused bits (see register_read_value()).
    [[nodiscard]] const std::array<uint8_t, RegisterCount>& registers() const { return regs_; }
    [[nodiscard]] static uint8_t register_read_value(uint8_t reg, uint8_t value);
    [[nodiscard]] uint16_t display_start() const;
    [[nodiscard]] uint16_t attribute_start() const;
    [[nodiscard]] uint16_t update_address() const;
    [[nodiscard]] uint16_t cursor_position() const;
    // Character generator: 16 bytes per glyph (8 KiB set), or 32 bytes per
    // glyph (16 KiB set) when $09 selects more than 16 scan lines per cell.
    [[nodiscard]] uint16_t character_start() const;
    [[nodiscard]] std::size_t glyph_bytes() const;
    [[nodiscard]] std::size_t character_set_bytes() const { return glyph_bytes() * 512; }
    [[nodiscard]] uint64_t frame_version() const { return frame_version_; }

    [[nodiscard]] std::size_t vram_size() const { return vram_.size(); }
    // $1C bit 4: the chip drives 64 KiB (4464) instead of 16 KiB (4416) addresses.
    [[nodiscard]] bool addresses_64k() const { return (regs_[RegCharacterBase] & 0x10) != 0; }
    // VRAM cell that a 16-bit chip address reaches with the fitted VRAM and
    // the addressing mode in $1C bit 4.
    [[nodiscard]] std::size_t vram_index(uint16_t address) const;
    // Read-only copy of chip addresses (16-bit wrapping) through vram_index();
    // no register side effects.
    void copy_vram(uint16_t address, std::span<uint8_t> destination) const;

private:
    static constexpr uint8_t RegDisplayStartHigh = 0x0C;
    static constexpr uint8_t RegDisplayStartLow = 0x0D;
    static constexpr uint8_t RegCursorHigh = 0x0E;
    static constexpr uint8_t RegCursorLow = 0x0F;
    static constexpr uint8_t RegUpdateAddressHigh = 0x12;
    static constexpr uint8_t RegUpdateAddressLow = 0x13;
    static constexpr uint8_t RegAttributeStartHigh = 0x14;
    static constexpr uint8_t RegAttributeStartLow = 0x15;
    static constexpr uint8_t RegCharacterHorizontal = 0x16;
    static constexpr uint8_t RegCharacterVertical = 0x17;
    static constexpr uint8_t RegBlockControl = 0x18;
    static constexpr uint8_t RegHorizontalScroll = 0x19;
    static constexpr uint8_t RegColor = 0x1A;
    static constexpr uint8_t RegAddressIncrement = 0x1B;
    static constexpr uint8_t RegCharacterBase = 0x1C;
    static constexpr uint8_t RegUnderlineScan = 0x1D;
    static constexpr uint8_t RegWordCount = 0x1E;
    static constexpr uint8_t RegData = 0x1F;
    static constexpr uint8_t RegBlockStartHigh = 0x20;
    static constexpr uint8_t RegBlockStartLow = 0x21;

    [[nodiscard]] uint8_t read_selected_register(bool side_effects);
    void write_selected_register(uint8_t value);
    void perform_block_fill();
    void perform_block_copy();
    void increment_update_address();
    void set_update_address(uint16_t address);
    [[nodiscard]] uint8_t vram_read(uint16_t address) const { return vram_[vram_index(address)]; }
    void vram_write(uint16_t address, uint8_t value) { vram_[vram_index(address)] = value; }

    [[nodiscard]] uint64_t dots_per_frame() const;
    void start_busy(std::size_t character_clocks);

    std::vector<uint8_t> vram_;
    std::array<uint8_t, RegisterCount> regs_{};
    uint8_t selected_register_{};
    uint64_t frame_version_{};
    uint32_t cpu_hz_;
    uint32_t dot_clock_hz_;
    uint64_t dot_remainder_{}; // fraction of a dot, in units of 1/cpu_hz_
    uint64_t frame_dot_{};     // dots since the start of the current frame
    uint64_t field_count_{};
    uint64_t busy_dots_{};
};

} // namespace microlind::devices
