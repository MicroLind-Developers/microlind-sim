// Throughput benchmark for the simulator hot path. Not part of ctest.
//
// Usage: microlind-sim-bench [examples-dir] [cycles]
//
// The examples directory is copied to a temporary directory first, because
// the example CompactFlash image is writable and the BIOS may modify it.

#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "microlind/app/sim_session.hpp"

namespace fs = std::filesystem;
using microlind::app::SimSession;

namespace {

struct BenchResult {
    double seconds{};
    uint64_t cycles{};
    uint64_t instructions{};
};

fs::path prepare_workdir(const fs::path& examples) {
    const fs::path work = fs::temp_directory_path() / "microlind-sim-bench";
    fs::remove_all(work);
    fs::create_directories(work);
    for (const auto& entry : fs::directory_iterator(examples)) {
        if (entry.is_regular_file()) fs::copy_file(entry.path(), work / entry.path().filename());
    }

    // hw_range.cfg: hw.cfg without any [PLD_LOGIC] section.
    // hw_route.cfg: hw_range.cfg plus a route-mode [PLD_LOGIC] section.
    std::ifstream base(work / "hw.cfg");
    std::string range_text;
    bool in_logic = false;
    for (std::string line; std::getline(base, line);) {
        if (!line.empty() && line.front() == '[') {
            std::string section = line;
            for (auto& ch : section) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
            in_logic = section.rfind("[PLD_LOGIC]", 0) == 0 || section.rfind("[LOGIC]", 0) == 0;
        }
        if (!in_logic) range_text += line + "\n";
    }
    std::ofstream(work / "hw_range.cfg") << range_text;
    std::ofstream(work / "hw_route.cfg") << range_text << "\n[PLD_LOGIC]\n"
                                          << "SIGNAL_LOGIC=signal-logic.pld\n"
                                          << "MEMORY_LOGIC=mem-logic.pld\n"
                                          << "ADDRESS_LOGIC=address-logic.pld\n"
                                          << "BUS_MODE=route\n";
    return work;
}

bool load(SimSession& session, const fs::path& cfg, const fs::path& rom) {
    if (!session.load_hardware_config(cfg)) return false;
    if (!session.load_rom(rom, microlind::app::RomFormat::Ihex, 0)) return false;
    session.reset();
    return true;
}

// Realtime path: what GUI True Run uses (no phase detail, no access logging).
BenchResult run_realtime(SimSession& session, uint64_t cycles) {
    const auto start = std::chrono::steady_clock::now();
    uint64_t done = 0;
    uint64_t instructions = 0;
    while (done < cycles) {
        const auto result = session.run_realtime_cycles(100'000);
        if (result.cycles == 0) break;
        done += result.cycles;
        instructions += result.instructions;
    }
    const auto end = std::chrono::steady_clock::now();
    return {std::chrono::duration<double>(end - start).count(), done, instructions};
}

// Debug path: what the CLI `run` command uses (detailed phases + access logging).
BenchResult run_detailed(SimSession& session, uint64_t cycles) {
    auto& sim = session.simulator();
    sim.bus().set_detailed_bus_phases(true);
    sim.bus().set_access_logging(true);
    const auto start = std::chrono::steady_clock::now();
    uint64_t done = 0;
    uint64_t instructions = 0;
    while (done < cycles) {
        const auto result = sim.tick();
        if (result.cycles == 0) break;
        done += result.cycles;
        ++instructions;
    }
    const auto end = std::chrono::steady_clock::now();
    return {std::chrono::duration<double>(end - start).count(), done, instructions};
}

void report(const char* name, const BenchResult& r) {
    const double mhz = r.seconds > 0 ? static_cast<double>(r.cycles) / r.seconds / 1e6 : 0.0;
    std::printf("%-18s %10.3f s %12llu cycles %10llu instr %9.3f MHz emulated\n",
        name,
        r.seconds,
        static_cast<unsigned long long>(r.cycles),
        static_cast<unsigned long long>(r.instructions),
        mhz);
}

} // namespace

int main(int argc, char** argv) {
    const fs::path examples = argc > 1 ? fs::path(argv[1]) : fs::path("examples");
    const uint64_t cycles = argc > 2 ? std::strtoull(argv[2], nullptr, 0) : 20'000'000ull;
    if (!fs::exists(examples / "hw.cfg") || !fs::exists(examples / "bios.ihex")) {
        std::fprintf(stderr, "examples directory must contain hw.cfg and bios.ihex: %s\n", examples.string().c_str());
        return 2;
    }

    const fs::path work = prepare_workdir(examples);
    const fs::path rom = work / "bios.ihex";
    // The detailed path is much slower; give it a smaller budget.
    const uint64_t detailed_cycles = cycles / 10;

    struct Case {
        const char* name;
        const char* cfg;
        bool detailed;
        uint64_t cycles;
    };
    const Case cases[] = {
        {"range/realtime", "hw_range.cfg", false, cycles},
        {"route/realtime", "hw_route.cfg", false, cycles},
        {"range/detailed", "hw_range.cfg", true, detailed_cycles},
        {"route/detailed", "hw_route.cfg", true, detailed_cycles},
    };

    int status = 0;
    for (const auto& c : cases) {
        SimSession session;
        if (!load(session, work / c.cfg, rom)) {
            std::fprintf(stderr, "%s: failed to load %s\n", c.name, c.cfg);
            status = 1;
            continue;
        }
        report(c.name, c.detailed ? run_detailed(session, c.cycles) : run_realtime(session, c.cycles));
    }

    fs::remove_all(work);
    return status;
}
