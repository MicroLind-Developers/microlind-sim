#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace microlind::cli {

enum class RomFormat { None, Raw, Ihex, Srec };

struct LoadedImage {
    std::vector<uint8_t> data;
    uint16_t base{0};
};

// Address range and size of the data an image file contributed.
struct ImageExtent {
    std::size_t bytes{};
    uint16_t first{};
    uint16_t last{};
};

std::vector<uint8_t> load_file(const std::filesystem::path& path);
std::vector<uint8_t> load_ihex(const std::filesystem::path& path);
std::vector<uint8_t> load_srec(const std::filesystem::path& path);
std::optional<LoadedImage> load_image(
    const std::filesystem::path& path,
    RomFormat fmt,
    uint16_t base_override = 0x8000);

// A 64K image filled with 0xFF, ready for overlay_image().
LoadedImage blank_image();

// Copies the data bytes of one image file into a 64K image, leaving every other
// byte alone, so several programs (for example BIOS and MLOS) can be combined.
// On failure the image is unchanged and error says why.
std::optional<ImageExtent> overlay_image(
    LoadedImage& image,
    const std::filesystem::path& path,
    RomFormat fmt,
    uint16_t raw_base,
    std::string& error);

} // namespace microlind::cli
