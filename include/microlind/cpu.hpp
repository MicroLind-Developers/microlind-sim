#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "microlind/interrupt_line.hpp"

namespace microlind {

class Bus;
class Cpu;
enum class BusCycleKind;
struct BusSignals;
struct Registers;
uint16_t read_reg_for_dest(const Registers& regs, uint8_t src_code, bool dest_is_16);
void write_reg_sized(Cpu& cpu, uint8_t dest_code, uint16_t value, bool dest_is_16);

// Condition Code register bits (6809/6309 compatible).
enum : uint8_t {
    CC_C = 0x01,
    CC_V = 0x02,
    CC_Z = 0x04,
    CC_N = 0x08,
    CC_I = 0x10,
    CC_H = 0x20,
    CC_F = 0x40,
    CC_E = 0x80,
};

enum class CpuMode {
    MC6809,
    HD6309,
};

struct CpuTickResult {
    uint32_t cycles{};
};

struct CpuMicrocycleStatus {
    bool instruction_started{};
    bool instruction_complete{};
    CpuTickResult instruction_result{};
    std::size_t pending_bus_cycles{};
};

struct Registers {
    uint8_t a{};
    uint8_t b{};
    uint8_t e{}; // 6309
    uint8_t f{}; // 6309
    uint8_t dp{};
    uint8_t cc{};
    uint8_t md{}; // 6309 mode register
    uint16_t x{};
    uint16_t y{};
    uint16_t u{};
    uint16_t v{};
    uint16_t z{};
    uint16_t s{};
    uint16_t pc{};
};

class Cpu {
public:
    explicit Cpu(CpuMode mode);

    [[nodiscard]] CpuMode mode() const { return mode_; }
    CpuTickResult tick(Bus& bus);
    void reset();
    Registers& regs() { return regs_; }
    const Registers& regs() const { return regs_; }
    void set_pc(uint16_t pc) { regs_.pc = pc; }
    [[nodiscard]] uint16_t last_pc() const { return last_pc_; }
    [[nodiscard]] uint8_t last_opcode() const { return last_opcode_; }
    [[nodiscard]] uint8_t last_prefix() const { return last_prefix_; }
    const std::string& opcode_name(uint8_t prefix, uint8_t opcode) const;
    // True if the opcode is implemented in this CPU mode (not op_invalid).
    [[nodiscard]] bool opcode_valid(uint8_t prefix, uint8_t opcode) const;
    uint8_t opcode_length(Bus& bus, uint16_t pc) const;
    [[nodiscard]] bool has_pending_micro_ops() const;
    // Interrupt inputs are shared wired-OR lines; devices drive them through
    // their own InterruptLineDriver. set_*_line drives the CPU's own source,
    // for tests and direct control.
    [[nodiscard]] const std::shared_ptr<InterruptLine>& irq_line() const { return irq_line_; }
    [[nodiscard]] const std::shared_ptr<InterruptLine>& firq_line() const { return firq_line_; }
    [[nodiscard]] const std::shared_ptr<InterruptLine>& nmi_line() const { return nmi_line_; }
    void set_irq_line(bool asserted) { irq_direct_.set(asserted); }
    void set_firq_line(bool asserted) { firq_direct_.set(asserted); }
    void set_nmi_line(bool asserted) { nmi_direct_.set(asserted); }
    [[nodiscard]] bool irq_line_asserted() const { return irq_line_->asserted(); }
    [[nodiscard]] bool firq_line_asserted() const { return firq_line_->asserted(); }
    [[nodiscard]] bool nmi_line_asserted() const { return nmi_line_->asserted(); }
    // NMI is edge-triggered: latched by any rising edge not yet serviced.
    [[nodiscard]] bool nmi_latched() const { return nmi_line_->rising_edges() != nmi_edges_consumed_; }
    [[nodiscard]] bool irq_pending() const;
    [[nodiscard]] bool firq_pending() const;
    [[nodiscard]] bool nmi_pending() const;
    [[nodiscard]] bool interrupt_line_asserted() const;
    [[nodiscard]] bool waiting_for_interrupt() const { return sync_wait_ || cwai_wait_; }
    bool prepare_microcycle(Bus& bus, BusSignals& signals, CpuMicrocycleStatus& status);
    CpuMicrocycleStatus complete_microcycle(const BusSignals& signals);
    void discard_micro_ops();

private:
    friend uint16_t read_reg_for_dest(const Registers& regs, uint8_t src_code, bool dest_is_16);
    friend void write_reg_sized(Cpu& cpu, uint8_t dest_code, uint16_t value, bool dest_is_16);

    enum class AddressMode : uint8_t {NONE, IMMEDIATE, DIRECT, INDEXED, EXTENDED };

    // Opcode metadata for names, lengths and validity. Execution is the
    // micro-op engine (cpu_micro_ops.cpp).
    struct Instruction {
        uint8_t op{};
        std::string name;
        uint8_t bytes{};
        uint8_t cycles{};
        bool hd6309_only{};
        bool valid{};
        AddressMode address_mode{AddressMode::NONE};
    };

    enum class MicroOpKind : uint8_t {
        None,
        Nop,
        LoadImmediate,
        LoadDirect,
        StoreDirect,
        LoadExtended,
        StoreExtended,
        Branch,
        Lbra,
        LongBranch,
        IrqEntry,
        InterruptVector,
        Swi,
        Rti,
        Cwai,
        Sync,
        Bsr,
        Lbsr,
        Rts,
        JsrDirect,
        JsrExtended,
        JsrIndexed,
        JmpDirect,
        JmpExtended,
        JmpIndexed,
        RegisterUnary,
        Alu8Immediate,
        Alu8Direct,
        Alu8Extended,
        Alu16Immediate,
        Alu16Direct,
        Alu16Extended,
        CmpdImmediate,
        CmpdDirect,
        CmpdExtended,
        DAluImmediate,
        DAluDirect,
        DAluExtended,
        Cmp16Immediate,
        Cmp16Direct,
        Cmp16Extended,
        WordLoadImmediate,
        WordLoadDirect,
        WordLoadExtended,
        WordStoreDirect,
        WordStoreExtended,
        StackPush,
        StackPull,
        WStackPush,
        WStackPull,
        ImmediateMemoryDirect,
        ImmediateMemoryExtended,
        IndexedImmediateMemory,
        MemoryUnaryDirect,
        MemoryUnaryExtended,
        MiscInherent,
        CcImmediate,
        MdImmediate,
        RegisterTransfer,
        RegisterAlu,
        BitTransfer,
        DivDImmediate,
        DivDDirect,
        DivDExtended,
        IndexedDivD,
        DivQImmediate,
        DivQDirect,
        DivQExtended,
        IndexedDivQ,
        Tfm,
        PrefixedRegisterUnary,
        IndexedLoad8,
        IndexedLoad16,
        IndexedStore8,
        IndexedStore16,
        IndexedAlu8,
        IndexedMemoryUnary,
        IndexedAlu16,
        IndexedCmpd,
        IndexedDAlu,
        IndexedCmp16,
        IndexedWordLoad,
        IndexedWordStore,
        IndexedLea,
        WLoadImmediate,
        WLoadDirect,
        WLoadExtended,
        WStoreDirect,
        WStoreExtended,
        WAluImmediate,
        WAluDirect,
        WAluExtended,
        WCmpImmediate,
        WCmpDirect,
        WCmpExtended,
        QLoadDirect,
        QLoadExtended,
        QStoreDirect,
        QStoreExtended,
        EFAluImmediate,
        EFAluDirect,
        EFAluExtended,
        IndexedEFAlu,
        IndexedWLoad,
        IndexedWStore,
        IndexedWAlu,
        IndexedWCmp,
        IndexedQLoad,
        IndexedQStore,
        Illegal,
        Trap,
    };

    enum class MicroOpTarget : uint8_t {
        None,
        A,
        B,
        D,
        Q,
    };

    enum class MicroOpWidth : uint8_t {
        None,
        Byte = 1,
        Word = 2,
        Long = 4,
    };

    struct MicroOpState {
        MicroOpKind kind{MicroOpKind::None};
        uint16_t start_pc{};
        uint8_t opcode{};
        uint8_t prefix{};
        int32_t step{};
        int32_t total_cycles{};
        uint8_t direct_offset{};
        uint16_t effective_address{};
        uint16_t data{};
        uint32_t data32{};
        bool branch_taken{};
        bool indexed_indirect{};
        MicroOpTarget target{MicroOpTarget::None};
        MicroOpWidth width{MicroOpWidth::None};
        // Native HD6309: dead cycles still to drop, and the total dropped.
        int32_t skip_internal{};
        int32_t skipped{};
        // Trap: cycles of the instruction before it handed over to the trap.
        int32_t prior_cycles{};
    };

    void set_flags_nz8(uint8_t value);
    void set_flags_nz16(uint16_t value);
    // Loads and stores: N and Z from the value, V cleared.
    void set_flags_nz8_v0(uint8_t value);
    void set_flags_nz16_v0(uint16_t value);

    uint8_t* reg8_by_code(uint8_t code);
    bool set_reg16_by_code(uint8_t code, uint16_t value);
    uint16_t reg_w() const;
    void set_reg_w(uint16_t value);
    uint32_t reg_q() const;
    void set_reg_q(uint32_t value);
    bool start_micro_op(Bus& bus, uint8_t opcode);
    bool start_interrupt_micro_op(uint8_t interrupt_source, bool stack_frame);
    void start_illegal_micro_op(Bus& bus);
    void begin_trap(uint8_t md_flag);
    BusSignals micro_op_signals() const;
    BusSignals ef_operand_cycle() const;
    void apply_w_word_op(uint16_t operand);
    void apply_micro_step(const BusSignals& signals);
    CpuMicrocycleStatus micro_op_status(bool instruction_started, bool instruction_complete) const;

    CpuMode mode_{};
    Registers regs_{};
    uint64_t cycles_executed_{};
    uint16_t last_pc_{};
    uint8_t last_opcode_{};
    uint8_t last_prefix_{};
    MicroOpState micro_op_{};

    Instruction instructions0_[256]{};
    Instruction instructions10_[256]{};
    Instruction instructions11_[256]{};
    bool sync_wait_{false};
    bool cwai_wait_{false};
    void consume_nmi() { nmi_edges_consumed_ = nmi_line_->rising_edges(); }

    std::shared_ptr<InterruptLine> irq_line_{std::make_shared<InterruptLine>()};
    std::shared_ptr<InterruptLine> firq_line_{std::make_shared<InterruptLine>()};
    std::shared_ptr<InterruptLine> nmi_line_{std::make_shared<InterruptLine>()};
    InterruptLineDriver irq_direct_{irq_line_};
    InterruptLineDriver firq_direct_{firq_line_};
    InterruptLineDriver nmi_direct_{nmi_line_};
    uint64_t nmi_edges_consumed_{};
};

} // namespace microlind
