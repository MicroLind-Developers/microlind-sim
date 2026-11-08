#pragma once

#include <cstdint>
#include <memory>
#include <stdexcept>

namespace microlind {

// Wired-OR, active-asserted interrupt line (IRQ, FIRQ or NMI).
//
// Each driver registers its own source, and the line is asserted while any
// source asserts it. Lines are shared between the CPU and the devices that
// drive them, so they outlive moves of the Simulator that owns the CPU.
// rising_edges() counts deasserted->asserted transitions so an edge-
// triggered input (NMI) cannot miss a pulse shorter than an instruction.
class InterruptLine {
public:
    using SourceId = uint8_t;
    static constexpr SourceId kMaxSources = 32;

    SourceId add_source() {
        if (next_source_ >= kMaxSources) throw std::length_error("too many interrupt line sources");
        return next_source_++;
    }

    void set(SourceId source, bool asserted) {
        const uint32_t bit = uint32_t{1} << source;
        const bool was_asserted = sources_ != 0;
        sources_ = asserted ? (sources_ | bit) : (sources_ & ~bit);
        if (!was_asserted && sources_ != 0) ++rising_edges_;
    }

    [[nodiscard]] bool asserted() const { return sources_ != 0; }
    [[nodiscard]] bool asserted_by(SourceId source) const { return (sources_ >> source) & 1u; }
    [[nodiscard]] uint64_t rising_edges() const { return rising_edges_; }

private:
    uint32_t sources_{};
    SourceId next_source_{};
    uint64_t rising_edges_{};
};

// One driver's connection to a shared InterruptLine.
class InterruptLineDriver {
public:
    InterruptLineDriver() = default;
    explicit InterruptLineDriver(std::shared_ptr<InterruptLine> line)
        : line_(std::move(line)), id_(line_->add_source()) {}

    void set(bool asserted) const {
        if (line_) line_->set(id_, asserted);
    }
    [[nodiscard]] bool connected() const { return line_ != nullptr; }
    [[nodiscard]] bool asserted() const { return line_ && line_->asserted_by(id_); }

private:
    std::shared_ptr<InterruptLine> line_;
    InterruptLine::SourceId id_{};
};

} // namespace microlind
