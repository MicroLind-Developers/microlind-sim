# microlind-sim MCP server

`microlind-sim-mcp` lets Claude, or any other
[MCP](https://modelcontextprotocol.io) client, load, run and inspect the
simulated microLind computer. It is meant for developing the BIOS and MLOS: edit
the assembly, assemble it, run it in the simulator and look at what happened.

It is a third front end beside the CLI and the GUI and uses the same
`SimSession` class. It opens no window and does not connect to a running GUI;
each server process has its own machine.

## Build

It needs libpng (`libpng-dev` on Debian, Ubuntu and Mint), like the GUI.
nlohmann/json is fetched by CMake if it is not installed.

```
cmake -S . -B build -DMICROLIND_BUILD_MCP=ON
cmake --build build --target microlind-sim-mcp
```

The server is then `build/mcp/microlind-sim-mcp`.

## Connect it to Claude

The client starts the server and talks to it over stdin and stdout. Replace
`/path/to` with the folder that holds your checkouts. With `--root` set to that
folder, one server reaches both `microlind-sim` and `microlind-sw`.

Claude Code:

```
claude mcp add --scope user microlind-sim -- \
  /path/to/microlind-sim/build/mcp/microlind-sim-mcp \
  --root /path/to --config microlind-sim/examples/hw.cfg
```

Claude Desktop: open Settings > Developer > Edit Config, add the server, then
restart the app.

```json
{
  "mcpServers": {
    "microlind-sim": {
      "command": "/path/to/microlind-sim/build/mcp/microlind-sim-mcp",
      "args": ["--root", "/path/to", "--config", "microlind-sim/examples/hw.cfg"]
    }
  }
}
```

Options:

- `--root <dir>`: directory that relative paths are resolved from. Default: the
  directory the client starts the server in.
- `--config <hw.cfg>`: hardware config used when `load` is given none.

## Tools

| Tool | What it does |
|---|---|
| `load` | Builds the machine from a hardware config and one or more program images. Without arguments it reloads the same files. |
| `reset` | Resets the CPU from the reset vector |
| `run` | Runs until an address, serial text, breakpoint, watchpoint, halt or limit |
| `step` | Executes single instructions, optionally stepping over subroutines |
| `registers` | Shows or changes the CPU registers |
| `memory_read`, `memory_write` | Hex dump, and writes over the bus |
| `disassemble` | Disassembles memory |
| `breakpoints`, `watchpoints` | Lists, adds, removes and clears them |
| `trace` | Shows the last executed instructions, at most 256 |
| `serial` | Shows serial output and types text into the serial port |
| `screen` | Shows the VDC display as text or as an image |
| `devices` | Shows the memory mapper, CompactFlash, serial, parallel and VDC state |

Addresses can be written as `"0x8000"` or `"$8000"`. Plain digits are decimal.

## Example: running MLOS

1. `load` with `images` set to `microlind-sw/bios/build/bios.ihex` and
   `microlind-sw/mlos/build/mlos.ihex`.
2. `run` with `until_serial` set to `>`. The BIOS maps the RAM banks on its way to
   the prompt, so `$8000` does not show the loaded MLOS image before that.
3. `registers` with `set` set to `{"pc": "0x8000"}`.
4. `run`. MLOS prints its banner and the run stops at the `bra MLOS_HALT` loop.
5. After reassembling, `load` without arguments and repeat from step 2.

## Good to know

- The CompactFlash image named in the hardware config is copied to a temporary
  file, so the simulated machine cannot change yours. Pass `cf_write_through` to
  `load` to let it.
- Address decoding defaults to `bus_mode` `range`, whatever the hardware config
  says, because decoding every access through the PLD logic is many times
  slower. Pass `bus_mode` `route` to test against the PLD logic.
- `run` stops after 5,000,000 instructions or 10 seconds unless told otherwise.
- The server can read any file your user account can read.

## Tests

With `MICROLIND_BUILD_MCP=ON`, `ctest` also runs the tests in `mcp/tests`.
