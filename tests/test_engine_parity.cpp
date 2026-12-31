// Engine parity sweep: every opcode, in MC6809, HD6309 emulation and HD6309
// native mode, over a set of indexed/register postbytes and register states.
// The whole-instruction path (Simulator::tick) and the cycle-by-cycle path
// (Simulator::tick_microcycle) must agree on the final registers, the cycle
// count and the ordered list of bus reads and writes.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "microlind/bus.hpp"
#include "microlind/cpu.hpp"
#include "microlind/simulator.hpp"

namespace {

using microlind::BusDevice;
using microlind::CpuMode;
using microlind::Registers;
using microlind::Simulator;

struct Access {
    bool write{};
    uint16_t address{};
    uint8_t value{};
    bool operator==(const Access&) const = default;
};

// Flat RAM that records reads and writes (not peeks) in order.
class RecordingRam final : public BusDevice {
public:
    explicit RecordingRam(std::vector<Access>* log) : log_(log), data_(0x10000) {
        for (std::size_t i = 0; i < data_.size(); ++i) data_[i] = static_cast<uint8_t>(i * 7 + 3);
    }
    uint8_t read8(uint16_t offset) override {
        log_->push_back({false, offset, data_[offset]});
        return data_[offset];
    }
    uint8_t peek8(uint16_t offset) override { return data_[offset]; }
    void write8(uint16_t offset, uint8_t value) override {
        log_->push_back({true, offset, value});
        data_[offset] = value;
    }
    void poke(uint16_t offset, uint8_t value) { data_[offset] = value; }
    [[nodiscard]] bool wants_ticks() const override { return false; }
    [[nodiscard]] bool wants_phase_ticks() const override { return false; }

private:
    std::vector<Access>* log_;
    std::vector<uint8_t> data_;
};

struct Case {
    CpuMode mode{CpuMode::MC6809};
    bool native{};
    uint8_t prefix{};
    uint8_t opcode{};
    uint8_t operand{};
    int seed{};
};

struct Outcome {
    Registers regs{};
    uint32_t cycles{};
    std::vector<Access> accesses;
};

bool same_regs(const Registers& l, const Registers& r) {
    return l.a == r.a && l.b == r.b && l.e == r.e && l.f == r.f && l.dp == r.dp && l.cc == r.cc && l.md == r.md &&
        l.x == r.x && l.y == r.y && l.u == r.u && l.v == r.v && l.s == r.s && l.pc == r.pc;
}

std::string describe(const Registers& r) {
    std::ostringstream out;
    out << std::hex << "A=" << int(r.a) << " B=" << int(r.b) << " E=" << int(r.e) << " F=" << int(r.f)
        << " DP=" << int(r.dp) << " CC=" << int(r.cc) << " MD=" << int(r.md) << " X=" << r.x << " Y=" << r.y
        << " U=" << r.u << " V=" << r.v << " S=" << r.s << " PC=" << r.pc;
    return out.str();
}

std::string describe(const std::vector<Access>& accesses) {
    std::ostringstream out;
    out << std::hex;
    for (const auto& a : accesses) out << (a.write ? " W" : " R") << a.address << "=" << int(a.value);
    return out.str();
}

constexpr uint16_t kPc = 0x1000;

// One simulator per engine and CPU mode, reused across cases: each run
// undoes its memory writes and resets the CPU.
class Harness {
public:
    explicit Harness(CpuMode mode) : sim_(mode, 1'000'000) {
        auto ram = std::make_unique<RecordingRam>(&log_);
        mem_ = ram.get();
        sim_.map_device(0x0000, 0xFFFF, std::move(ram));
        sim_.bus().set_access_logging(false);
        sim_.bus().set_detailed_bus_phases(false);
    }

    Outcome run(const Case& c, bool micro) {
        for (const Access& a : log_) {
            if (a.write) mem_->poke(a.address, static_cast<uint8_t>(a.address * 7 + 3));
        }
        // Restore code bytes too, in case the previous case overwrote them.
        for (uint16_t at = kPc; at < kPc + 8; ++at) mem_->poke(at, static_cast<uint8_t>(at * 7 + 3));
        log_.clear();

        uint16_t at = kPc;
        if (c.prefix != 0) mem_->poke(at++, c.prefix);
        mem_->poke(at++, c.opcode);
        mem_->poke(at++, c.operand);
        for (uint8_t extra : {0x20, 0x30, 0x40, 0x50}) mem_->poke(at++, extra);

        sim_.cpu().discard_micro_ops();
        sim_.cpu().reset();
        auto& r = sim_.cpu().regs();
        r.pc = kPc;
        r.a = 0x12;
        r.b = c.seed == 0 ? 0x34 : 0x80;
        r.e = 0x00;
        r.f = c.seed == 0 ? 0x03 : 0x01; // small W keeps TFM short
        r.dp = c.seed == 0 ? 0x00 : 0x40;
        r.x = 0x2000;
        r.y = 0x3000;
        r.u = 0x7000;
        r.s = 0x8000;
        r.v = 0x1234;
        r.cc = c.seed == 0 ? 0x00 : 0x0F;
        r.md = c.native ? 0x01 : 0x00;

        Outcome out;
        if (micro) {
            for (int guard = 0; guard < 2000; ++guard) {
                const auto step = sim_.tick_microcycle();
                out.cycles += 1;
                if (step.instruction_complete) break;
            }
        } else {
            out.cycles = sim_.tick().cycles;
        }
        out.regs = sim_.cpu().regs();
        out.accesses = log_;
        return out;
    }

    [[nodiscard]] const Simulator& sim() const { return sim_; }

private:
    std::vector<Access> log_;
    Simulator sim_;
    RecordingRam* mem_{};
};

// Instructions that take a postbyte (indexed, register, stack, TFM, bit
// transfer) get the full operand list; the rest only need two.
bool takes_postbyte(uint8_t prefix, uint8_t op) {
    const uint8_t hi = op & 0xF0;
    if (hi == 0x60 || hi == 0xA0 || hi == 0xE0) return true;
    if (prefix == 0x00) return op == 0x1E || op == 0x1F || (op >= 0x30 && op <= 0x37);
    return op >= 0x30 && op <= 0x3B;
}

std::vector<Case> all_cases(const Simulator& probe6809, const Simulator& probe6309) {
    // Indexed postbytes (,R  n5  ,R+ ,R++ ,-R ,--R  B,R A,R D,R  n8 n16  PC-rel
    // indirect forms, HD6309 W forms) doubling as register / TFM / stack
    // postbytes for the inherent-with-postbyte instructions.
    const std::vector<uint8_t> full = {0x84, 0x05, 0x80, 0x81, 0x82, 0x83, 0x85, 0x86, 0x8B, 0x88, 0x89, 0x8C, 0x8D,
                                       0x94, 0x91, 0x98, 0x9F, 0x8F, 0x90, 0xAF, 0xB0, 0xCF, 0xD0, 0x12, 0x34, 0xFF,
                                       0x00};
    const std::vector<uint8_t> short_list = {0x84, 0x00};
    std::vector<Case> cases;
    struct ModeSel {
        CpuMode mode;
        bool native;
    };
    for (const ModeSel m : {ModeSel{CpuMode::MC6809, false}, ModeSel{CpuMode::HD6309, false},
                            ModeSel{CpuMode::HD6309, true}}) {
        const Simulator& probe = m.mode == CpuMode::MC6809 ? probe6809 : probe6309;
        for (const uint8_t prefix : {0x00, 0x10, 0x11}) {
            for (int op = 0; op < 256; ++op) {
                if (prefix == 0 && (op == 0x10 || op == 0x11)) continue;
                const auto opcode = static_cast<uint8_t>(op);
                // Invalid opcodes need no postbyte variations.
                const bool valid = probe.cpu().opcode_valid(prefix, opcode);
                for (const uint8_t operand : valid && takes_postbyte(prefix, opcode) ? full : short_list) {
                    for (int seed = 0; seed < 2; ++seed) {
                        cases.push_back({m.mode, m.native, prefix, opcode, operand, seed});
                    }
                }
            }
        }
    }
    return cases;
}

int mode_index(const Case& c) { return c.mode == CpuMode::MC6809 ? 0 : c.native ? 2 : 1; }

const char* mode_label(const Case& c) {
    static const char* const labels[] = {"6809", "6309-emu", "6309-native"};
    return labels[mode_index(c)];
}

std::string describe_failure(const Case& c, const Outcome& expected, const Outcome& actual) {
    std::ostringstream out;
    out << mode_label(c) << std::hex << " prefix=" << int(c.prefix) << " op=" << int(c.opcode)
        << " operand=" << int(c.operand) << " seed=" << c.seed << std::dec << "\n  tick : " << expected.cycles
        << "cyc " << describe(expected.regs) << "\n        " << describe(expected.accesses)
        << "\n  micro: " << actual.cycles << "cyc " << describe(actual.regs) << "\n        "
        << describe(actual.accesses);
    return out.str();
}

// Simulator::tick and Simulator::tick_microcycle must agree.
TEST(EngineParityTest, TickAndMicrocycleAgreeOnEveryOpcode) {
    Harness tick6809(CpuMode::MC6809), micro6809(CpuMode::MC6809);
    Harness tick6309(CpuMode::HD6309), micro6309(CpuMode::HD6309);
    int failures = 0;
    for (const Case& c : all_cases(tick6809.sim(), tick6309.sim())) {
        const bool m6809 = c.mode == CpuMode::MC6809;
        const Outcome tick = (m6809 ? tick6809 : tick6309).run(c, false);
        const Outcome micro = (m6809 ? micro6809 : micro6309).run(c, true);
        const bool ok = same_regs(tick.regs, micro.regs) && tick.cycles == micro.cycles &&
            tick.accesses == micro.accesses;
        if (!ok && ++failures <= 25) ADD_FAILURE() << describe_failure(c, tick, micro);
    }
    EXPECT_EQ(failures, 0);
}

// FNV-1a digest of every case of one opcode: final registers, cycle count
// and the ordered bus accesses.
struct Digest {
    uint64_t value = 1469598103934665603ull;
    void add(uint64_t v, int bytes) {
        for (int i = 0; i < bytes; ++i) {
            value ^= (v >> (8 * i)) & 0xFF;
            value *= 1099511628211ull;
        }
    }
    void add(const Outcome& o) {
        const Registers& r = o.regs;
        add(o.cycles, 4);
        for (uint8_t v : {r.a, r.b, r.e, r.f, r.dp, r.cc, r.md}) add(v, 1);
        for (uint16_t v : {r.x, r.y, r.u, r.v, r.s, r.pc}) add(v, 2);
        add(o.accesses.size(), 4);
        for (const Access& a : o.accesses) {
            add(a.write ? 1 : 0, 1);
            add(a.address, 2);
            add(a.value, 1);
        }
    }
};

struct ReferenceEntry {
    int mode;
    uint8_t prefix;
    uint8_t opcode;
    uint64_t digest;
};

// Recorded from the original per-instruction handler engine (before the
// micro-op engine became the only one), then regenerated on 2026-11-08 for
// three owner-confirmed changes only: HD6309 traps stack the entire frame,
// TFM accepts D, and LEAX/LEAY set only Z / LEAS/LEAU no flags. Regenerated
// again on 2026-12-31 for the carry fixes: AND/OR/EOR/TST leave C alone and
// CLRA/CLRB clear it. Regenerate only for an intended behaviour change, after checking which opcodes moved: ENGINE_REFERENCE_OUT=<file> microlind-sim-tests
// --gtest_filter=EngineParityTest.MatchesReferenceDigests
const ReferenceEntry kReference[] = {
#include "engine_parity_reference.inc"
};

TEST(EngineParityTest, MatchesReferenceDigests) {
    Harness h6809(CpuMode::MC6809), h6309(CpuMode::HD6309);
    std::vector<ReferenceEntry> actual;
    for (const Case& c : all_cases(h6809.sim(), h6309.sim())) {
        const Outcome o = (c.mode == CpuMode::MC6809 ? h6809 : h6309).run(c, false);
        if (actual.empty() || actual.back().mode != mode_index(c) || actual.back().prefix != c.prefix ||
            actual.back().opcode != c.opcode) {
            actual.push_back({mode_index(c), c.prefix, c.opcode, Digest{}.value});
        }
        Digest d{actual.back().digest};
        d.add(o);
        actual.back().digest = d.value;
    }

    if (const char* out_path = std::getenv("ENGINE_REFERENCE_OUT")) {
        FILE* out = std::fopen(out_path, "w");
        ASSERT_NE(out, nullptr);
        std::fprintf(out, "// Generated by EngineParityTest.MatchesReferenceDigests; see test_engine_parity.cpp.\n");
        for (const auto& e : actual) {
            std::fprintf(out, "{%d, 0x%02X, 0x%02X, 0x%016llXull},\n", e.mode, e.prefix, e.opcode,
                         static_cast<unsigned long long>(e.digest));
        }
        std::fclose(out);
        GTEST_SKIP() << "wrote " << actual.size() << " reference digests to " << out_path;
    }

    ASSERT_EQ(actual.size(), std::size(kReference));
    int failures = 0;
    for (std::size_t i = 0; i < actual.size(); ++i) {
        const auto& a = actual[i];
        const auto& e = kReference[i];
        if (a.mode != e.mode || a.prefix != e.prefix || a.opcode != e.opcode || a.digest != e.digest) {
            if (++failures <= 25) {
                ADD_FAILURE() << std::hex << "mode " << a.mode << " prefix " << int(a.prefix) << " opcode "
                              << int(a.opcode) << ": digest differs from the reference";
            }
        }
    }
    EXPECT_EQ(failures, 0);
}

} // namespace
