#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace microlind::logic {

enum class LogicDialect {
    Auto,
    WinCUPL,
    GALasm,
    PALasm,
};

enum class NodeKind {
    Signal,
    Not,
    And,
    Or,
};

struct ExprNode {
    NodeKind kind{NodeKind::Signal};
    std::string signal;
    std::vector<ExprNode> children;
};

struct Pin {
    int number{};
    std::string signal;
    bool active_low{};
};

struct Equation {
    std::string output;
    bool output_active_low{};
    std::string expression_text;
    ExprNode expression;
};

struct LogicDeviceDescription {
    std::string name;
    std::string device;
    LogicDialect dialect{LogicDialect::Auto};
    std::vector<Pin> inputs;
    std::vector<Pin> outputs;
    std::vector<Equation> equations;
};

struct ParseResult {
    LogicDeviceDescription device;
    std::vector<std::string> errors;

    [[nodiscard]] bool ok() const { return errors.empty(); }
};

struct EvalContext {
    std::unordered_map<std::string, bool> signals;
};

struct EvalResult {
    std::unordered_map<std::string, bool> outputs;
    std::vector<std::string> errors;

    [[nodiscard]] bool ok() const { return errors.empty(); }
};

struct BoardLogicDevices {
    LogicDeviceDescription signal_logic;
    LogicDeviceDescription memory_logic;
    LogicDeviceDescription address_logic;
};

struct BoardSignals {
    uint16_t address{};
    uint8_t mapper_bits{};
    bool rw{true};
    bool e{true};
    bool q{false};
    bool ba{true};
    bool bs{true};
    bool breq{true};
    bool memory_enable{true};
    bool mapper_enable{true};
};

struct BoardDecodeResult {
    std::vector<std::string> errors;

    bool rw1{};
    bool mem_wr{};
    bool mem_rd{};
    bool bavail{};
    bool rd{};
    bool wr{};

    bool rom_en{};
    bool raml_en{};
    bool ramh_en{};
    bool ramx_en{};
    bool io_en{};
    bool map_rd{};
    bool bank_sel0{};
    bool bank_sel1{};
    uint8_t bank_select{};

    bool mapper_register_en{};
    bool irq_en{};
    bool ps2_en{};
    bool cf_en{};
    bool par_en{};
    bool ser_en{};
    bool vdc_en{};
    bool snd_en{};
    bool exp_en{};

    [[nodiscard]] bool ok() const { return errors.empty(); }
};

// A logic device compiled for fast repeated evaluation. Inputs are passed as
// a bit word whose bit i is the value of input_names[i] given to compile().
// Equations are evaluated exactly like evaluate(): each one sees only those
// inputs, and active-low outputs are inverted.
class CompiledLogicDevice {
public:
    static CompiledLogicDevice compile(
        const LogicDeviceDescription& device,
        const std::vector<std::string>& input_names);

    // False when an equation references a signal outside input_names, the
    // device has more than 32 equations, or it references too many inputs.
    // Use the interpreted evaluate() in that case; it reports the errors.
    [[nodiscard]] bool ok() const { return ok_; }
    // Index of the equation that drives `name` (the last one, matching
    // evaluate()), or -1 when the device has no such output.
    [[nodiscard]] int output_index(std::string_view name) const;
    // Bit i of the result is the value of equation i.
    [[nodiscard]] uint32_t evaluate(uint64_t inputs) const {
        uint32_t index = 0;
        for (std::size_t i = 0; i < input_bits_.size(); ++i) {
            index |= static_cast<uint32_t>((inputs >> input_bits_[i]) & 1u) << i;
        }
        return table_[index];
    }

private:
    bool ok_{};
    std::vector<std::string> outputs_;
    std::vector<uint8_t> input_bits_;  // referenced inputs, as bit positions
    std::vector<uint32_t> table_;      // truth table over referenced inputs
};

// The three board PLDs compiled for decode_board_logic(). Falls back to the
// interpreted path (with its diagnostics) when any device fails to compile
// or lacks an output the board decode reads.
struct CompiledBoardLogic {
    BoardLogicDevices source;
    CompiledLogicDevice signal_logic;
    CompiledLogicDevice memory_logic;
    CompiledLogicDevice address_logic;
    std::vector<int> signal_outputs;
    std::vector<int> memory_outputs;
    std::vector<int> address_outputs;
    bool ok{};
};

ParseResult parse_pld(std::string_view source, LogicDialect dialect = LogicDialect::Auto);
LogicDeviceDescription parse_simple_logic(std::string_view source);
EvalResult evaluate(const LogicDeviceDescription& device, const EvalContext& context);
BoardDecodeResult decode_board_logic(const BoardLogicDevices& devices, const BoardSignals& signals);
CompiledBoardLogic compile_board_logic(const BoardLogicDevices& devices);
// Same result as the interpreted overload, without allocating.
BoardDecodeResult decode_board_logic(const CompiledBoardLogic& logic, const BoardSignals& signals);

} // namespace microlind::logic
