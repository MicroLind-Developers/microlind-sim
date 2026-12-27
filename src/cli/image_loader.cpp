#include "microlind/app/image_loader.hpp"

#include <algorithm>
#include <exception>
#include <fstream>
#include <istream>
#include <iterator>
#include <string>
#include <string_view>
#include <utility>

namespace microlind::cli {

std::vector<uint8_t> load_file(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    return std::vector<uint8_t>(std::istreambuf_iterator<char>(file), {});
}

namespace {

constexpr std::size_t kAddressSpace = 65536;

uint8_t parse_hex_byte(std::string_view s) {
    return static_cast<uint8_t>(std::stoul(std::string{s}, nullptr, 16));
}

// Calls store(address, value) for every data byte in an Intel HEX stream.
template <typename Store>
void parse_ihex(std::istream& input, Store&& store) {
    std::string line;
    while (std::getline(input, line)) {
        if (line.empty() || line[0] != ':') continue;
        std::string_view sv(line);
        const uint8_t count = parse_hex_byte(sv.substr(1, 2));
        const uint16_t addr = static_cast<uint16_t>(std::stoul(std::string{sv.substr(3, 4)}, nullptr, 16));
        const uint8_t type = parse_hex_byte(sv.substr(7, 2));
        if (type == 0x00) {
            for (uint8_t i = 0; i < count; ++i) {
                const size_t idx = 9 + i * 2;
                if (idx + 2 > sv.size()) break;
                store(static_cast<uint16_t>(addr + i), parse_hex_byte(sv.substr(idx, 2)));
            }
        } else if (type == 0x01) {
            break; // EOF
        }
    }
}

// Calls store(address, value) for every S1/S2/S3 data byte. Clips addresses to 64K.
template <typename Store>
void parse_srec(std::istream& input, Store&& store) {
    std::string line;
    while (std::getline(input, line)) {
        if (line.size() < 4 || line[0] != 'S') continue;
        const char t = line[1];
        if (t == '1' || t == '2' || t == '3') {
            std::string_view sv(line);
            const uint8_t count = parse_hex_byte(sv.substr(2, 2));
            size_t idx = 4;
            uint32_t addr = 0;
            if (t == '1') {
                addr = std::stoul(std::string{sv.substr(idx, 4)}, nullptr, 16);
                idx += 4;
            } else if (t == '2') {
                addr = std::stoul(std::string{sv.substr(idx, 6)}, nullptr, 16);
                idx += 6;
            } else {
                addr = std::stoul(std::string{sv.substr(idx, 8)}, nullptr, 16);
                idx += 8;
            }
            const uint8_t data_len = static_cast<uint8_t>(count - (idx / 2 - 2) - 1);
            for (uint8_t i = 0; i < data_len; ++i) {
                if (idx + 2 > sv.size()) break;
                store(static_cast<uint16_t>(addr + i), parse_hex_byte(sv.substr(idx, 2)));
                idx += 2;
            }
        }
    }
}

} // namespace

// Very small Intel HEX loader: only supports data records (00) and EOF (01).
// Address range is clipped to 64K.
std::vector<uint8_t> load_ihex(const std::filesystem::path& path) {
    std::vector<uint8_t> image(kAddressSpace, 0xFF);
    std::ifstream file(path);
    parse_ihex(file, [&](uint16_t address, uint8_t value) { image[address] = value; });
    return image;
}

// Minimal S-Record (S1/S2/S3) loader. Clips addresses to 64K.
std::vector<uint8_t> load_srec(const std::filesystem::path& path) {
    std::vector<uint8_t> image(kAddressSpace, 0xFF);
    std::ifstream file(path);
    parse_srec(file, [&](uint16_t address, uint8_t value) { image[address] = value; });
    return image;
}

std::optional<LoadedImage> load_image(
    const std::filesystem::path& path,
    RomFormat fmt,
    uint16_t base_override) {
    LoadedImage img;
    switch (fmt) {
    case RomFormat::Raw:
        img.data = load_file(path);
        img.base = base_override;
        break;
    case RomFormat::Ihex:
        img.data = load_ihex(path);
        img.base = 0x0000;
        break;
    case RomFormat::Srec:
        img.data = load_srec(path);
        img.base = 0x0000;
        break;
    case RomFormat::None:
        return std::nullopt;
    }
    return img;
}

LoadedImage blank_image() {
    return LoadedImage{std::vector<uint8_t>(kAddressSpace, 0xFF), 0x0000};
}

std::optional<ImageExtent> overlay_image(
    LoadedImage& image,
    const std::filesystem::path& path,
    RomFormat fmt,
    uint16_t raw_base,
    std::string& error) {
    if (image.base != 0 || image.data.size() != kAddressSpace) {
        error = "Overlay target must cover the whole address space";
        return std::nullopt;
    }

    std::ifstream file(path, std::ios::binary);
    if (!file || std::filesystem::is_directory(path)) {
        error = "Cannot open image: " + path.string();
        return std::nullopt;
    }

    // Work on a copy so a malformed file leaves the target untouched.
    std::vector<uint8_t> merged = image.data;
    ImageExtent extent;
    const auto store = [&](uint16_t address, uint8_t value) {
        merged[address] = value;
        extent.first = extent.bytes == 0 ? address : std::min(extent.first, address);
        extent.last = extent.bytes == 0 ? address : std::max(extent.last, address);
        ++extent.bytes;
    };

    try {
        switch (fmt) {
        case RomFormat::Ihex:
            parse_ihex(file, store);
            break;
        case RomFormat::Srec:
            parse_srec(file, store);
            break;
        case RomFormat::Raw: {
            uint32_t address = raw_base;
            for (char ch = 0; file.get(ch); ++address) {
                if (address >= kAddressSpace) {
                    error = "Raw image does not fit below $FFFF: " + path.string();
                    return std::nullopt;
                }
                store(static_cast<uint16_t>(address), static_cast<uint8_t>(ch));
            }
            break;
        }
        case RomFormat::None:
            error = "No image format given for " + path.string();
            return std::nullopt;
        }
    } catch (const std::exception&) {
        error = "Malformed image: " + path.string();
        return std::nullopt;
    }

    if (extent.bytes == 0) {
        error = "Image contains no data: " + path.string();
        return std::nullopt;
    }

    image.data = std::move(merged);
    return extent;
}

} // namespace microlind::cli
