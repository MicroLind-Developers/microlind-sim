#include "microlind/devices/vdc.hpp"

#include <algorithm>

namespace microlind::devices {
namespace {

// Status (C128 Programmer's Reference Guide): bit 7 ready, bit 6 light pen,
// bit 5 vertical blank, bits 2-0 version.
constexpr uint8_t kStatusReady = 0x80;
constexpr uint8_t kStatusVerticalBlank = 0x20;
constexpr uint8_t kBlockCopy = 0x80;
constexpr uint8_t kDoubleWidth = 0x10;

// Unused register bits read back as 1 (oxyron.de VDC reference, C64-Wiki).
constexpr std::array<uint8_t, Vdc8568::RegisterCount> kUnusedBits = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0xE0, 0x00, 0x00, // $00-$07
    0xFC, 0xE0, 0x80, 0xE0, 0x00, 0x00, 0x00, 0x00, // $08-$0F
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE0, // $10-$17
    0x00, 0x00, 0x00, 0x00, 0x0F, 0xE0, 0x00, 0x00, // $18-$1F
    0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F,             // $20-$25
};

uint16_t word_from_regs(const std::array<uint8_t, Vdc8568::RegisterCount>& regs, uint8_t high, uint8_t low) {
    return static_cast<uint16_t>((static_cast<uint16_t>(regs[high]) << 8) | regs[low]);
}

} // namespace

Vdc8568::Vdc8568(uint32_t cpu_hz, std::size_t vram_size, uint32_t dot_clock_hz)
    : vram_(valid_vram_size(vram_size) ? vram_size : VramSize64K, 0x00),
      cpu_hz_(cpu_hz == 0 ? 1 : cpu_hz),
      dot_clock_hz_(dot_clock_hz) {
    // The chip's own power-on register contents are undefined. Start from
    // the C128 KERNAL's PAL set-up (50 Hz): 128 character clocks of 8 dots
    // per line (15625 Hz) and 39 rows of 8 lines (312 lines, 50.08 Hz),
    // showing an unscrolled 80x25 text screen.
    regs_[0x00] = 0x7F;
    regs_[0x01] = 80;
    regs_[0x02] = 0x66;
    regs_[0x03] = 0x49;
    regs_[0x04] = 0x26;
    regs_[0x05] = 0x00;
    regs_[0x06] = 25;
    regs_[0x07] = 0x20;
    regs_[0x08] = 0x00;
    regs_[0x09] = 0x07;
    regs_[0x0A] = 0x00;
    regs_[0x0B] = 0x07;
    regs_[RegAttributeStartHigh] = 0x08;
    regs_[RegAttributeStartLow] = 0x00;
    regs_[RegCharacterHorizontal] = 0x78;
    regs_[RegCharacterVertical] = 0x08;
    regs_[RegBlockControl] = 0x20;
    // 8568 (and 8563 R9): a horizontal scroll equal to the cell width - 1 is
    // the unscrolled position.
    regs_[RegHorizontalScroll] = 0x47;
    regs_[RegColor] = 0xF0;
    regs_[RegAddressIncrement] = 0x00;
    regs_[RegCharacterBase] = vram_.size() == VramSize64K ? 0x30 : 0x20;
    regs_[RegUnderlineScan] = 0x07;
    regs_[0x22] = 0x7D;
    regs_[0x23] = 0x64;
    regs_[0x24] = 0x05;

    // Reset screen: 80x25 spaces with white attributes at $0800.
    constexpr uint16_t cells = 80 * 25;
    for (uint16_t i = 0; i < cells; ++i) {
        vram_write(i, 0x20);
        vram_write(static_cast<uint16_t>(0x0800 + i), 0x0F);
    }
}

uint8_t Vdc8568::register_read_value(uint8_t reg, uint8_t value) {
    return reg < RegisterCount ? static_cast<uint8_t>(value | kUnusedBits[reg]) : 0xFF;
}

uint8_t Vdc8568::status() const {
    return static_cast<uint8_t>((busy() ? 0 : kStatusReady) | (vertical_blank() ? kStatusVerticalBlank : 0) | Version);
}

void Vdc8568::tick(uint32_t cycles) {
    dot_remainder_ += static_cast<uint64_t>(cycles) * dot_clock_hz_;
    const uint64_t dots = dot_remainder_ / cpu_hz_;
    dot_remainder_ %= cpu_hz_;
    if (dots == 0) return;
    busy_dots_ = busy_dots_ > dots ? busy_dots_ - dots : 0;

    // Count the vertical syncs crossed: one per field.
    const uint64_t frame_dots = dots_per_frame();
    const uint64_t first_field_dots = static_cast<uint64_t>(dots_per_line()) * lines_in_field(0);
    const auto field_at = [&](uint64_t dot) -> uint64_t {
        return interlaced() && dot >= first_field_dots ? 1 : 0;
    };
    const uint64_t start = frame_dot_ % frame_dots;
    const uint64_t position = start + dots;
    const uint64_t frames = position / frame_dots;
    frame_dot_ = position % frame_dots;
    field_count_ += frames * (interlaced() ? 2 : 1) + field_at(frame_dot_) - field_at(start);
}

uint32_t Vdc8568::dots_per_character() const {
    const uint32_t total = static_cast<uint32_t>(regs_[RegCharacterHorizontal] >> 4);
    if ((regs_[RegHorizontalScroll] & kDoubleWidth) != 0) {
        return std::max<uint32_t>(1, 2 * total);
    }
    return total + 1;
}

uint32_t Vdc8568::dots_per_line() const {
    return (static_cast<uint32_t>(regs_[0x00]) + 1) * dots_per_character();
}

uint32_t Vdc8568::lines_per_frame() const {
    const uint32_t cell_lines = static_cast<uint32_t>(regs_[0x09] & 0x1F) + 1;
    return (static_cast<uint32_t>(regs_[0x04]) + 1) * cell_lines + (regs_[0x05] & 0x1F);
}

uint32_t Vdc8568::lines_in_field(uint32_t field) const {
    const uint32_t lines = lines_per_frame();
    if (!interlaced()) return lines;
    // The first field takes the odd line when the frame total is odd.
    return field == 0 ? (lines + 1) / 2 : lines / 2;
}

uint32_t Vdc8568::displayed_lines() const {
    const uint32_t lines = static_cast<uint32_t>(regs_[0x06]) * ((regs_[0x09] & 0x1F) + 1u);
    return interlaced() ? lines / 2 : lines;
}

uint64_t Vdc8568::dots_per_frame() const {
    return static_cast<uint64_t>(dots_per_line()) * lines_per_frame();
}

uint32_t Vdc8568::field() const {
    // Registers may have changed the frame since the last tick.
    const uint64_t dot = frame_dot_ % dots_per_frame();
    return interlaced() && dot / dots_per_line() >= lines_in_field(0) ? 1 : 0;
}

uint32_t Vdc8568::raster_line() const {
    const auto line = static_cast<uint32_t>((frame_dot_ % dots_per_frame()) / dots_per_line());
    return field() == 1 ? line - lines_in_field(0) : line;
}

bool Vdc8568::vertical_blank() const {
    return raster_line() >= displayed_lines();
}

void Vdc8568::start_busy(std::size_t character_clocks) {
    busy_dots_ = static_cast<uint64_t>(character_clocks) * dots_per_character();
}

std::size_t Vdc8568::vram_index(uint16_t address) const {
    // With matching DRAMs the address is used as is (16 KiB: 14 bits). When
    // $1C bit 4 does not match the fitted chips, the row/column multiplexing
    // moves address bits (behaviour as modelled by VICE's vdc-mem.c).
    if (vram_.size() == VramSize64K) {
        if (addresses_64k()) return address;
        // 16 KiB addressing on 4464s: A8-A13 land on A9-A14, A8 is repeated.
        return static_cast<std::size_t>((address & 0x80FF) | ((address & 0x3F00) << 1) | (address & 0x0100));
    }
    if (!addresses_64k()) return address & 0x3FFF;
    // 64 KiB addressing on 4416s: A8 and A15 are lost, A9-A14 land on A8-A13.
    return static_cast<std::size_t>((address & 0x00FF) | ((address & 0x7E00) >> 1));
}

uint8_t Vdc8568::read8(uint16_t offset) {
    if ((offset & 0x01) == 0) {
        return status();
    }
    return read_selected_register(true);
}

uint8_t Vdc8568::peek8(uint16_t offset) {
    if ((offset & 0x01) == 0) {
        return status();
    }
    return read_selected_register(false);
}

void Vdc8568::write8(uint16_t offset, uint8_t value) {
    if ((offset & 0x01) == 0) {
        selected_register_ = value;
        return;
    }
    write_selected_register(value);
}

uint16_t Vdc8568::display_start() const {
    return word_from_regs(regs_, RegDisplayStartHigh, RegDisplayStartLow);
}

uint16_t Vdc8568::attribute_start() const {
    return word_from_regs(regs_, RegAttributeStartHigh, RegAttributeStartLow);
}

uint16_t Vdc8568::update_address() const {
    return word_from_regs(regs_, RegUpdateAddressHigh, RegUpdateAddressLow);
}

uint16_t Vdc8568::cursor_position() const {
    return word_from_regs(regs_, RegCursorHigh, RegCursorLow);
}

uint16_t Vdc8568::character_start() const {
    // A 16 KiB set ignores CB13 (bit 5 of $1C).
    const uint8_t mask = glyph_bytes() == 32 ? 0xC0 : 0xE0;
    return static_cast<uint16_t>((regs_[RegCharacterBase] & mask) << 8);
}

std::size_t Vdc8568::glyph_bytes() const {
    // Cells of more than 16 scan lines ($09 & $1F > 15) use 32 bytes per glyph
    // (VICE vdc model; C128 Programmer's Reference Guide, chapter 10).
    return (regs_[0x09] & 0x1F) > 15 ? 32 : 16;
}

void Vdc8568::copy_vram(uint16_t address, std::span<uint8_t> destination) const {
    for (auto& byte : destination) {
        byte = vram_read(address);
        address = static_cast<uint16_t>(address + 1);
    }
}

uint8_t Vdc8568::read_selected_register(bool side_effects) {
    if (selected_register_ == RegData) {
        const uint8_t value = vram_read(update_address());
        if (side_effects) {
            increment_update_address();
        }
        return value;
    }
    if (selected_register_ < regs_.size()) {
        return register_read_value(selected_register_, regs_[selected_register_]);
    }
    return 0xFF;
}

void Vdc8568::write_selected_register(uint8_t value) {
    if (selected_register_ == RegData) {
        regs_[RegData] = value;
        vram_write(update_address(), value);
        ++frame_version_;
        increment_update_address();
        return;
    }
    if (selected_register_ >= regs_.size()) return;
    regs_[selected_register_] = value;
    if (selected_register_ == RegWordCount) {
        if ((regs_[RegBlockControl] & kBlockCopy) != 0) {
            perform_block_copy();
        } else {
            perform_block_fill();
        }
        return;
    }
    // Any other register can change the picture (geometry, colours, scroll,
    // addressing mode).
    ++frame_version_;
}

void Vdc8568::perform_block_fill() {
    const std::size_t count = regs_[RegWordCount] == 0 ? 256 : regs_[RegWordCount];
    uint16_t address = update_address();
    for (std::size_t i = 0; i < count; ++i) {
        vram_write(address, regs_[RegData]);
        address = static_cast<uint16_t>(address + 1);
    }
    set_update_address(address);
    ++frame_version_;
    start_busy(count);
}

void Vdc8568::perform_block_copy() {
    const std::size_t count = regs_[RegWordCount] == 0 ? 256 : regs_[RegWordCount];
    uint16_t source = word_from_regs(regs_, RegBlockStartHigh, RegBlockStartLow);
    uint16_t destination = update_address();
    // Copy forwards byte by byte so overlapping ranges see earlier writes.
    for (std::size_t i = 0; i < count; ++i) {
        regs_[RegData] = vram_read(source);
        vram_write(destination, regs_[RegData]);
        source = static_cast<uint16_t>(source + 1);
        destination = static_cast<uint16_t>(destination + 1);
    }
    // Afterwards $1F holds the last byte copied (C64-Wiki).
    regs_[RegBlockStartHigh] = static_cast<uint8_t>(source >> 8);
    regs_[RegBlockStartLow] = static_cast<uint8_t>(source & 0xFF);
    set_update_address(destination);
    ++frame_version_;
    start_busy(2 * count);
}

void Vdc8568::increment_update_address() {
    set_update_address(static_cast<uint16_t>(update_address() + 1));
}

void Vdc8568::set_update_address(uint16_t address) {
    regs_[RegUpdateAddressHigh] = static_cast<uint8_t>((address >> 8) & 0xFF);
    regs_[RegUpdateAddressLow] = static_cast<uint8_t>(address & 0xFF);
}

} // namespace microlind::devices
