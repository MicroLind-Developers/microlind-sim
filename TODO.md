# TODO

## GUI Debugger

- Implement unified GUI runtime handling.
  - Follow `docs/gui-runtime-threading-plan.md`.
  - Done: added the single-threaded `GuiRuntime` facade.
  - Done: converted panel display reads to runtime snapshots/range requests.
  - Done: moved True Run to a worker thread with queued runtime commands.
  - Done: unified normal debugger run modes behind `GuiRuntime` state.
  - Done: routed GUI panel mutations through runtime APIs instead of direct `SimSession` access.
  - Future option: move debug Run/Run Until to a worker if long operations need cancellation/responsiveness improvements.

- Polish the Memory window.
  - Add copy/paste for byte ranges.
  - Add fill range.
  - Consider save/load binary slice actions.

- Improve session and layout persistence.
  - Consider moving ImGui layout data out of the main session file into a sidecar `.imgui.ini` file.
  - Keep support for inline `LAYOUT_HEX` if useful for portable single-file sessions.
  - Persist any future GUI state such as trace filters/options as those controls are added.

- Improve breakpoint and watchpoint UX.
  - Consider separate instruction-fetch breakpoints.

- Continue disassembler coverage.
  - Add more HD6309 indexed-mode tests as edge cases appear.

- Update documentation.
  - Document the session file format.
  - Add a short debugger workflow section.

## CPU Specification Compliance

- Keep the CPU engine covered.
  - The micro-op engine is the only execution engine: Run, Micro-Run and
    `Cpu::tick()` all drive it. `tests/test_engine_parity.cpp` sweeps every
    opcode in MC6809, HD6309 emulation and HD6309 native mode against digests
    recorded from the former per-instruction handler engine; regenerate them
    only for an intended behaviour change.
  - Add focused tests when instructions or timing change.

- Continue CPU implementation cleanup.
  - Done: split the private `cpu_detail.hpp` helper set into ordered part headers (`cpu_alu.hpp`, `cpu_decode.hpp`, `cpu_cycles.hpp`, `cpu_execute.hpp`, `cpu_stack_interrupt.hpp`, `cpu_bus_cycles.hpp`), and removed the ALU/mode helpers duplicated in `cpu_instructions.cpp`.
  - Done: one CPU engine. The per-instruction handler engine (`cpu_instructions.cpp`) and the replay of its bus cycles were removed; HD6309 native timing drops the earliest dead cycles of each micro-op layout.
  - `cpu_micro_ops.cpp` is large (~4k lines): each kind repeats its step layout in `micro_op_signals()` and `apply_micro_step()`. Consider describing layouts once (addressing-mode cycle templates plus an operation).

- Improve cycle accuracy.
  - Continue auditing implemented 6809 and HD6309 cycle counts against `docs/hd6309ref.txt`.
  - Account for remaining MD native/emulation timing where the HD6309 differs.
  - Add more representative cycle-count tests as instruction coverage expands.
  - Done: corrected and covered documented `JSR` direct/indexed/extended timing.
  - Done: HD6309 native-mode fixed timing comes from one table (`src/cpu_timing.hpp`) generated from `docs/hd6309ref.txt`, checked for every entry in both execution engines.
  - Done: short branches take 3 cycles taken or not; `LDY #imm` is 4 cycles in both modes.
  - Done: HD6309 illegal-instruction and divide-by-zero traps stack the entire frame (W too in native mode), set E/I/F, and vector through `$FFF0`; TFM accepts D; LEAX/LEAY set only Z and LEAS/LEAU no flags.
  - Trap timing after detection follows SWI (18 emulation / 20 native cycles); confirm against hardware when possible.

- Complete interrupt execution.
  - Compare `CWAI`/`SYNC` wake-up timing against hardware traces when available.
  - Disarm NMI after reset until S is first loaded (6809 behavior), once NMI is wired to a board source.
  - FIRQ and NMI are `InterruptLine`s with no board driver yet; wire them from `hw.cfg` when hardware uses them.

- Improve TFM execution accuracy.
  - Consider modeling interruptible transfer behavior.
  - Be careful with memory-mapped I/O reads that may be repeated after an interrupt.

## Device Models

- Add deeper Serial/XR88C92 behavior as software needs it.
  - Model more channel B behavior if used.
  - Audit interrupt/status register details against the datasheet.

- Add device modules for remaining board peripherals.
  - Sound stubs.

- Deepen W65C22 parallel I/O behavior as software needs it.
  - Audit port handshaking, CA/CB control lines, shift-register behavior, and
    timer edge cases against the datasheet.
  - Add GUI controls or test hooks for external port input pins when needed.

- Deepen MOS 8563/8568 VDC behavior as software needs it.
  - Done: implement the VDC block fill command.
  - Done: render text and attributes from VDC character-generator RAM.
  - Done: implement the VDC block copy command.
  - Done: text geometry from registers ($01 columns, $06 rows, $1B row stride, 16/32-byte glyphs).
  - Done: raster timing from a 16 MHz dot clock: vertical blank status, busy during block fill/copy, C128 status layout.
  - Done: 16/64 KiB VRAM (`VRAM_SIZE`) with `$1C` bit 4 address remapping; 50 Hz reset timing; unused register bits read as 1.
  - Done: smooth scrolling, double width, semigraphics, displayed-width rule, display gating ($22/$23), interlace (fields and bitmap layout), field-counted blink.
  - Raster-time register changes (split screens) need a scan-line renderer.
  - Light pen, horizontal blank and per-access busy time are not modelled.
