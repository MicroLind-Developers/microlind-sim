#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "microlind/app/hardware_config.hpp"
#include "microlind/app/image_loader.hpp"

#include "microlind/cpu.hpp"
#include "microlind/simulator.hpp"

namespace microlind::devices {
class CompactFlash;
struct MapperState;
class Vdc8568;
class W65C22;
class XR88C92;
}

namespace microlind::app {

// Non-owning handles to the devices a built machine contains. Pointers are
// null for devices the configuration does not include, and stay valid for
// the lifetime of the Simulator they were built into (also after moves).
struct DeviceHandles {
    microlind::devices::XR88C92* serial{};
    microlind::devices::W65C22* parallel{};
    microlind::devices::Vdc8568* vdc{};
    microlind::devices::CompactFlash* cf{};
    microlind::devices::CompactFlash* cf2{};
    std::shared_ptr<microlind::devices::MapperState> mapper_state;
};

struct MachineOptions {
    // Serial channel A transmit sink. Empty prints each byte to stdout.
    std::function<void(uint8_t)> serial_tx;
};

struct Machine {
    Simulator sim;
    DeviceHandles devices;
    // Build-time PLD validation and bus-mode messages, in order.
    std::vector<std::string> diagnostics;
};

// Builds the simulated board described by cfg (or a flat RAM/ROM machine
// without one), loads image into it and resets the CPU from its vector.
Machine build_machine(CpuMode mode, const LoadedImage* image, const HardwareConfig* cfg, MachineOptions options = {});

} // namespace microlind::app
