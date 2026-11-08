#pragma once

// Private CPU helper set shared by cpu.cpp and cpu_micro_ops.cpp (the
// micro-op engine, the only CPU execution engine). Each part header includes the one before it, so
// including the last part gives the whole set in its original order:
//   cpu_alu.hpp             flags and ALU primitives
//   cpu_decode.hpp          opcode classification and operand decode
//   cpu_cycles.hpp          mode-dependent cycle counts
//   cpu_execute.hpp         branch conditions and operation semantics
//   cpu_stack_interrupt.hpp stack and interrupt frames, register writes
//   cpu_bus_cycles.hpp      micro-op bus cycle constructors

#include "cpu_bus_cycles.hpp"
