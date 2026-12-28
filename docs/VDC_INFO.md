# MOS 8563 VDC
The VDC chip has 2 registers that can be read or written to. All communication takes place thru those 2 registers. Write to the first register is called Control and a read from it is Status. The second register is Data.

## Video memory
The VDC has its own memory (VRAM), 16 KiB (two 4416 DRAMs) or 64 KiB (two 4464 DRAMs), that is not on the system bus; the CPU reaches it only through the two registers. `VRAM_SIZE` in the `[VIDEO]` section of `hw.cfg` selects the fitted size (see `hardware-config.md`). To set where in the video memory the framebuffer is, the following routine is used:
``` asm
VDC_CONTROLL EQU $F440
VDC_DATA     EQU $F441

; write to a register in vdc.
; A = register to write to
; B = value to write to A
vdc_write:
    sta VDC_CONTROL
vdc_write_wait:
     tst VDC_CONTROL     ; copies bit 7 into the N flag
     bpl vdc_write_wait   ; loop while bit 7 is clear
     stb VDC_DATA

; read from a register in vdc.
; A = register to read from
; B = returns value in register
vdc_read:
    sta VDC_CONTROL
vdc_read_wait:
     tst VDC_CONTROL     ; copies bit 7 into the N flag
     bpl vdc_read_wait   ; loop while bit 7 is clear
     ldb VDC_DATA
```

## VDC Status flags
Reading the VDC status register returns a set of bit flags:


| Bit | Name | Description |
|---|---|---|
| 7 | Ready | 0 = VDC is busy, 1 = VDC is ready to receive or send data. |
| 6 | L Pen | 1 = a new light pen position has been latched. |
| 5 | V Blank | 0 = active display, 1 = vertical blanking period. |
| 4-3 | — | Unused. |
| 2-0 | Version | Chip version: 0 = 8563 R7/R8, 1 = 8563 R9, 2 = 8568. |

This follows the Commodore 128 Programmer's Reference Guide, chapter 10, with
the version field width from `vdc-registers-oxyron.md` and C64-Wiki. The
simulator reports version 2 (MOS 8568) and never latches a light pen position.

### VRAM size and addressing mode

Bit 4 of `$1C` tells the chip which DRAMs to address: 0 = 16 KiB (4416),
1 = 64 KiB (4464). It does not detect the fitted size. When the bit matches
the fitted VRAM, chip addresses are used as is (16 KiB wraps at 14 bits). When
it does not, the row/column multiplexing moves address bits, the behaviour
VICE models in `vdc-mem.c`:

- 16 KiB addressing on 64 KiB VRAM: A8-A13 land on A9-A14 and A8 is repeated,
  so the chip uses a scattered quarter of the memory.
- 64 KiB addressing on 16 KiB VRAM: A9-A14 land on A8-A13; A8 and A15 are
  lost, so addresses alias.

The mapping applies to CPU accesses, block operations and the display alike.
At reset the simulator sets bit 4 to match the configured `VRAM_SIZE`.

## Timing

The simulator runs the VDC from a 16 MHz dot clock (as in the C128), converted
from the CPU clock in `[CPU] CLOCK_HZ`.

- A character clock is `($16 >> 4) + 1` dots, or `2 * ($16 >> 4)` dots with
  double-width pixels (`$19` bit 4).
- A scan line is `$00 + 1` character clocks.
- A frame is `($04 + 1) * (($09 & $1F) + 1) + ($05 & $1F)` scan lines.
- Vertical blank (status bit 5) is set on the scan lines after the `$06`
  displayed character rows.
- With interlace (`$08 & 3 = 3`) the frame is split into two fields; the first
  takes the odd line when the total is odd. Each field shows half of the
  displayed lines, and vertical blank follows the field. Interlace sync
  (`$08 & 3 = 2`) is timed as non-interlaced: its half-line offset is ignored.
- Every field end counts one vertical sync. Cursor and character blink count
  these, so they follow emulated time.

The registers reset to the C128 KERNAL's PAL set-up, because the microLind
board runs at 50 Hz: `$00 = $7F` (128 character clocks of 8 dots, 15625 Hz)
and `$04 = $26` with 8-line cells (312 lines, 50.08 Hz). The real chip's
power-on contents are undefined, so firmware should program them. The BIOS
does not touch the VDC, so these defaults are what the VDC window shows after
boot: an unscrolled 80x25 text screen.

Block fill keeps the ready bit clear for one character clock per byte
(0.5 us per byte with 8-dot characters); block copy for two, since it reads and
writes every byte (VICE estimates copies at about 1.8 times fills). Single
`$1F` accesses do not set busy. Horizontal blanking and the light pen are not
modelled.


## VDC register map
These are the registers available in the VDC. Bits marked — read back as 1
(the simulator sets them on reads through the data port).
| Register | Mnemonic | Bit 7 | Bit 6 | Bit 5 | Bit 4 | Bit 3 | Bit 2 | Bit 1 | Bit 0 | Description |
|---|---|---|---|---|---|---|---|---|---|---|
| $00 | H_TOT | HT7 | HT6 | HT5 | HT4 | HT3 | HT2 | HT1 | HT0 | Horizontal Total |
| $01 | H_DISP | HD7 | HD6 | HD5 | HD4 | HD3 | HD2 | HD1 | HD0 | Horizontal Displayed |
| $02 | HS_POS | HP7 | HP6 | HP5 | HP4 | HP3 | HP2 | HP1 | HP0 | Horizontal Sync Position |
| $03 | S_WIDTH | VW3 | VW2 | VW1 | VW0 | HW3 | HW2 | HW1 | HW0 | Vertical/Horizontal Sync Width |
| $04 | V_TOT | VT7 | VT6 | VT5 | VT4 | VT3 | VT2 | VT1 | VT0 | Vertical Total |
| $05 | V_ADJ | — | — | — | VA4 | VA3 | VA2 | VA1 | VA0 | Vertical Adjust |
| $06 | V_DISP | VD7 | VD6 | VD5 | VD4 | VD3 | VD2 | VD1 | VD0 | Vertical Displayed |
| $07 | VS_POS | VP7 | VP6 | VP5 | VP4 | VP3 | VP2 | VP1 | VP0 | Vertical Sync Position |
| $08 | IM | — | — | — | — | — | — | IM1 | IM0 | Interlace Mode |
| $09 | C_TOT_V | — | — | — | — | CTV4 | CTV3 | CTV2 | CTV1 | Character Total Vertical |
| $0A | CU_START | — | CM1 | CM0 | CS4 | CS3 | CS2 | CS1 | CS0 | Cursor Mode, Start Scan |
| $0B | CU_END | — | — | — | CE4 | CE3 | CE2 | CE1 | CE0 | Cursor End Scan Line |
| $0C | DISP_START_H | DS15 | DS14 | DS13 | DS12 | DS11 | DS10 | DS9 | DS8 | Display Start Address High Byte |
| $0D | DISP_START_L | DS7 | DS6 | DS5 | DS4 | DS3 | DS2 | DS1 | DS0 | Display Start Address Low Byte |
| $0E | C_POS_H | CP15 | CP14 | CP13 | CP12 | CP11 | CP10 | CP9 | CP8 | Cursor Position High Byte |
| $0F | C_POT_L | CP7 | CP6 | CP5 | CP4 | CP3 | CP2 | CP1 | CP0 | Cursor Position Low Byte |
| $10 | LP_V_POS | LPV7 | LPV6 | LPV5 | LPV4 | LPV3 | LPV2 | LPV1 | LPV0 | Light Pen Vertical Position |
| $11 | LP_H_POS | LPH7 | LPH6 | LPH5 | LPH4 | LPH3 | LPH2 | LPH1 | LPH0 | Light Pen Horizontal Position |
| $12 | U_ADDR_H | UA15 | UA14 | UA13 | UA12 | UA11 | UA10 | UA9 | UA8 | Update Address High Byte |
| $13 | U_ADDR_L | UA7 | UA6 | UA5 | UA4 | UA3 | UA2 | UA1 | UA0 | Update Address Low Byte |
| $14 | ATTR_START_H | AA15 | AA14 | AA13 | AA12 | AA11 | AA10 | AA9 | AA8 | Attribute Start Address High Byte |
| $15 | ATTR_START_L | AA7 | AA6 | AA5 | AA4 | AA3 | AA2 | AA1 | AA0 | Attribute Start Address Low Byte |
| $16 | CH_TOT_H | CTH3 | CTH2 | CTH1 | CTH0 | CDH3 | CDH2 | CDH1 | CDH0 | Character Total Horizontal, Character Display Horizontal |
| $17 | CH_TOT_V | — | — | — | CDV4 | CDV3 | CDV2 | CDV1 | CDV0 | Character Display Vertical |
| $18 | V_SCROLL | COPY | RVS | CBRATE | VSS4 | VSS3 | VSS2 | VSS1 | VSS0 | Vertical Smooth Scrolling |
| $19 | H_SCROLL | TEXT | ATR | SEMI | DBL | HSS3 | HSS2 | HSS1 | HSS0 | Horizontal Smooth Scrolling |
| $1A | COLOR | FG3 | FG2 | FG1 | FG0 | BG3 | BG2 | BG1 | BG0 | Foreground/Background color |
| $1B | ADD_INC | AI7 | AI6 | AI5 | AI4 | AI3 | AI2 | AI1 | AI0 | Address Increment per Row |
| $1C | CH_BASE | CB15 | CB14 | CB13 | RAM | — | — | — | — | Character Base Address |
| $1D | UL_SCAN | — | — | — | UL4 | UL3 | UL2 | UL1 | UL0 | Underline Scan Line |
| $1E | WC | WC7 | WC6 | WC5 | WC4 | WC3 | WC2 | WC1 | WC0 | Word Count |
| $1F | D_REG | DA7 | DA6 | DA5 | DA4 | DA3 | DA2 | DA1 | DA0 | Data Register |
| $20 | BL_START_H | BA15 | BA14 | BA13 | BA12 | BA11 | BA10 | BA9 | BA8 | Block Start Address High Byte |
| $21 | BL_START_L | BA7 | BA6 | BA5 | BA4 | BA3 | BA2 | BA1 | BA0 | Block Start Address Low Byte |
| $22 | DISP_EN_START | DEB7 | DEB6 | DEB5 | DEB4 | DEB3 | DEB2 | DEB1 | DEB0 | Display Enable Begin |
| $23 | DISP_EN_END | DEE7 | DEE6 | DEE5 | DEE4 | DEE3 | DEE2 | DEE1 | DEE0 | Display Enable End |
| $24 | REF_RATE | — | — | — | — | DRR3 | DRR2 | DRR1 | DRR0 | DRAM Refresh Rate |
| $25 | SYNC_POL | HSYNC | VSYNC | — | — | — | — | — | — | Sync polarity (8568 only) |

`vdc-registers-oxyron.md` has a field-by-field description of every register
with the C128 defaults.

## Block fill

Clear bit 7 of register `$18` to select block fill mode. Write the fill byte to
register `$1F`, then write the number of additional bytes to register `$1E` to
start the fill. A value of zero in `$1E` means 256 bytes. Both the normal `$1F`
write and the block fill advance the update address in registers `$12/$13`, so
firmware commonly writes `total_length - 1` to `$1E`.

## Block copy

Set bit 7 of register `$18` to select block copy mode. Set the source address in
`$20/$21` and the destination update address in `$12/$13`, then write the byte
count to `$1E` to start copying. A count of zero means 256 bytes. Unlike fill,
copy does not need an initial write to `$1F`.

Bytes are copied forwards, advancing both addresses by one per byte and wrapping
at 64 KiB. Both address pairs finish pointing just past their respective blocks,
so another write to `$1E` continues the copy. Overlapping ranges observe earlier
writes: copying to a higher overlapping address can repeat source bytes.
Afterwards `$1F` holds the last byte copied. The simulator changes VRAM
immediately and reports busy as described under Timing.

The register sequence is described in the [Commodore 128 Programmer's Reference
Guide](https://www.pagetable.com/docs/Commodore%20128%20Programmer%27s%20Reference%20Guide.pdf),
under “Block Copy” on page 313.

## Text geometry

Text mode shows `$01` columns by `$06` rows of character cells. Each row starts
`$01 + $1B` bytes after the previous one, in both screen memory (`$0C/$0D`) and
attribute memory (`$14/$15`); all addresses wrap at 64 KiB. A cell is
`($16 >> 4) + 1` dots wide (see Display rendering for double width) and
`($09 & $1F) + 1` scan lines high. Glyph lines `0` to `$17 & $1F` are shown;
lines below that are blank. The cursor (`$0E/$0F`) is a VRAM address and
appears on the cell fetched from it.

The character set holds 512 glyphs (attribute bit 7 selects the upper 256).
Glyphs are 16 bytes when `$09 & $1F` is 15 or less, so the set is 8 KiB at
`($1C & $E0) << 8`. Taller cells use 32-byte glyphs: the set is 16 KiB at
`($1C & $C0) << 8` (VICE's 8563 model and the C128 Programmer's Reference
Guide, chapter 10; to be confirmed on the microLind card).

Reset values give the 80x25, 8x8-cell screen at `$0000` with attributes at
`$0800`.

## Display rendering

The simulator renders from a copy of VRAM as the chip sees it, fetching screen,
attribute, character and bitmap bytes the way the chip does. The rules below
follow VICE's VDC emulation and `vdc-registers-oxyron.md`; the simulator does
not reuse VICE code.

### Character width

`$16` holds the cell width (high nibble) and the displayed width (low nibble).
How many of a pattern byte's 8 pixels are shown follows a rule measured on
hardware: with `T = $16 >> 4` and `D = $16 & $0F`,

| Cell | `D < T` (T ≤ 7) or `D < 7` (T ≥ 8) | `D = T` (T ≤ 7) or `D = 7` (T ≥ 8) | otherwise |
|---|---|---|---|
| T ≤ 7 (no gap) | D + 1 | 0 | T + 1 |
| T ≥ 8 (gap of T - 7 dots) | min(D + T - 6, 8) | 0 | D - 7 if D ≤ T, else 8 |

So `$78` shows 8 pixels in an 8-dot cell, and `$95` shows 8 pixels in a 10-dot
cell with a 2-dot gap. Gap dots show the background unless underline,
semigraphics or reverse fill them.

### Double width

`$19` bit 4 doubles every pixel. A cell is then `$16 >> 4` double pixels
(C128 40-column mode uses `$16 = $89`), and the width rule above uses
`T - 1` when `D < 8`. With equal nibbles the chip behaves as if semigraphics
were on, with a displayed width of one pixel when `D ≤ 8`.

### Semigraphics

`$19` bit 5: when the last displayed pixel of a pattern byte is set, it is
extended to the right edge of the pattern, and through the gap when the width
rule above did not saturate at 8 pixels. A displayed width of 0 counts as 8.

### Smooth scrolling

- Vertical (`$18 & $1F`): the first displayed row starts at that line of its
  cells, so the picture moves up and the row after the last one shows at the
  bottom.
- Horizontal (`$19 & $0F`), 8568 and 8563 R9 behaviour: the cell width minus
  one is the unscrolled position (7 for 8-dot cells, as the C128 KERNAL sets
  with `$19 = $47`); smaller values move the picture left, and the chip
  fetches one extra cell per row to fill the right edge. A value larger than
  the cell width minus one blanks the line. The 8563 R7/R8 behaved
  differently (its border moved too) and is not modelled.

### Display enable

`$22`/`$23` are the character positions, from the start of a line, where the
display enable output rises and falls. The simulator blanks the whole picture
(black) in the two cases VICE identifies: `$22 > $00` with `$23 ≤ $00`, and
`$22 = $23 ≤ $00`. Other combinations show the full picture.

### Attributes, cursor and blink

In text mode with attributes on (`$19` bit 6), each attribute byte gives the
foreground colour; the background is always `$1A & $0F`. Without attributes,
`$1A` gives both. For each pattern line the chip applies, in order: glyph
lines beyond `$17`, underline (a full line including the gap on scan line
`$1D`, regardless of `$17`), blink, semigraphics, reverse attribute, cursor
and `$18` bit 6 (reverse screen). The cursor and reverse invert the pattern,
gap included.

- Cursor mode (`$0A` bits 6-5): 0 steady, 1 off, 2 blink every 16 fields, 3
  every 32 fields.
- Cursor lines: from `$0A & $1F` up to but not including `$0B & $1F`; equal
  values give one line; a start greater than the end wraps (an inverted
  cursor); an end beyond the cell runs to the bottom; a start beyond the cell
  hides the cursor.
- Character blink (attribute bit 4): every 16 fields, or every 32 with `$18`
  bit 5.

## Bitmap graphics

Set bit 7 of `$19` to render bitmap data from the display base in `$0C/$0D`.
Each byte contains eight pixels, most significant bit first. `$01` sets byte
columns; `$06` sets rows; `($09 & $1F) + 1` sets scan lines per row. The
bitmap scan-line stride is `$01 + $1B`, including skipped bytes, and all
addresses wrap at 64 KiB. For 640x200, program `$01 = 80`, `$06 = 25`,
`$09 = 7`, `$16 = $78`, `$19 = $87` (unscrolled), and `$1B = 0`.

With bit 6 of `$19` clear, `$1A` selects the global foreground (high nibble)
and background (low nibble). With bit 6 set, fetch colors from `$14/$15`:
each byte selects foreground in its low nibble and background in its high
nibble for one byte column across a row. Color rows have the same `$01 + $1B`
stride, advancing once per row instead of once per scan line. All eight
color-byte bits are RGBI color bits; text underline, blink, reverse, cursor and
alternate-character flags do not apply. The width rule, semigraphics, smooth
scrolling, double width and `$18` bit 6 (reverse) apply as in text mode.

With interlace (`$08 & 3 = 3`) the bitmap is stored one field after the other:
the scan lines of the first field (frame lines 0, 2, 4, ...), then those of the
second (1, 3, 5, ...), each half the displayed height (VICE's model). The VDC
window shows both fields as one frame and does not double its lines with CRT
aspect.

Frames up to 2048x1024 pixels are rendered (at most 8 MiB of RGBA data).
Snapshots copy all of VRAM; taking one does not change register selection or
the update address. The live display refreshes at 25 Hz.

### Firmware example

`examples/vdc_bitmap.asm` initializes all relevant registers, clears with block
fill, draws byte/scan-line boundary patterns, copies one scan line with block
copy, then demonstrates color attributes and returning to text.

```sh
lwasm --format=srec --output=build/vdc_bitmap.srec examples/vdc_bitmap.asm
cmake -S . -B build -DMICROLIND_BUILD_GUI=ON -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build build --target microlind-sim-gui
./build/microlind-sim-gui
```

Load `examples/hw.cfg` and the generated S-record in the GUI, reset, and run.
The ROM starts at `$F800`. Initially the image uses global white/black colors.
Pause, change RAM `$0000` to 1, and resume to enable per-cell colors. Change it
to 2 and resume to return to text with a custom glyph. Fit, zoom, CRT aspect,
and Save PNG work in both modes; PNGs retain native pixel dimensions.

## Attribute RAM
In the attribute ram each byte corresponds to a byte on the screen. This byte defines the characteristics of that character.

| Bit | Mnem | Descr. |
|---|---|---|
| 7 | ALT | Alternative character table |
| 6 | RVS | Inverted  (Colored background) |
| 5 | UL | Underligned (Cursor) |
| 4 | FLASH | Flashing character |
| 3 | Red | Red bit |
| 2 | Green | Green bit |
| 1 | Blue | Blue bit |
| 0 | Int | Light bit |
