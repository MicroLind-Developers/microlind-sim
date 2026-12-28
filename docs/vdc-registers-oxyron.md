# VDC register reference (oxyron.de and C64-Wiki)

Source: Graham, "VDC (Video Display Controller) reference",
<https://www.oxyron.de/html/registers_vdc.html> (© 2010-2012 Graham).

This file restates the register map and notes from that page in our own words
for offline use. It is not a verbatim copy; check the original page if
something here looks wrong. Addresses are the C128's ($D600/$D601); on the
microLind card the same two ports are mapped as described in `VDC_INFO.md`.

## Access ports

| Port | Name | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
|---|---|---|---|---|---|---|---|---|---|
| $D600 (R) | SR | UR | LRF | VRT | — | — | Version (2-0) | | |
| $D600 (W) | CR | — | — | Register select (5-0) | | | | | |
| $D601 (R/W) | DR | Register data (7-0) | | | | | | | |

Status bits:

| Bit | Name | Meaning |
|---|---|---|
| 7 | UR, update ready | Set once a memory update has finished |
| 6 | LRF, light pen register full | Cleared by reading LPV or LPH |
| 5 | VRT, vertical retrace | Set while the vertical blanking or retrace area is drawn |
| 2-0 | Version | 1 = 8563, 2 = 8568 |

## Register set

"—" marks unused bits. Unused bits marked ¹ read back as 1.

| Reg | Name | Bits | Field |
|---|---|---|---|
| $00 | HT | 7-0 | Horizontal total: character clocks per raster line − 1 |
| $01 | HD | 7-0 | Horizontal displayed: visible character columns |
| $02 | HP | 7-0 | Horizontal sync position |
| $03 | VW/HW | 7-4 | Vertical sync width (raster lines) |
| | | 3-0 | Horizontal sync width (characters + 1) |
| $04 | VT | 7-0 | Vertical total: character rows per frame − 1 |
| $05 | VA | 7-5 | —¹ |
| | | 4-0 | Vertical total adjust: extra raster lines |
| $06 | VD | 7-0 | Vertical displayed: visible character rows |
| $07 | VP | 7-0 | Vertical sync position |
| $08 | IM | 7-2 | —¹ |
| | | 1-0 | Interlace mode |
| $09 | CTV | 7-5 | —¹ |
| | | 4-0 | Raster lines per character row − 1 |
| $0A | CM/CS | 7 | —¹ |
| | | 6-5 | Cursor mode |
| | | 4-0 | Cursor start line |
| $0B | CE | 7-5 | —¹ |
| | | 4-0 | Cursor end line |
| $0C/$0D | DS | 7-0 | Display start address, high/low |
| $0E/$0F | CP | 7-0 | Cursor address, high/low |
| $10 | LPV | 7-0 | Light pen vertical position |
| $11 | LPH | 7-0 | Light pen horizontal position |
| $12/$13 | UA | 7-0 | Memory update address, high/low |
| $14/$15 | AA | 7-0 | Attribute start address, high/low |
| $16 | CTH/CDH | 7-4 | Character width including gap (pixels − 1) |
| | | 3-0 | Character width (pixels) |
| $17 | CDV | 7-5 | —¹ |
| | | 4-0 | Character height (raster lines − 1) |
| $18 | VSS | 7 | Block mode: 0 = fill, 1 = copy |
| | | 6 | Reverse screen |
| | | 5 | Blink frequency |
| | | 4-0 | Vertical smooth scroll |
| $19 | HSS | 7 | Bitmap mode |
| | | 6 | Attributes enable |
| | | 5 | Gap fill (semigraphics) |
| | | 4 | Pixel clock (double width) |
| | | 3-0 | Horizontal smooth scroll ³ |
| $1A | FG/BG | 7-4 | Foreground colour |
| | | 3-0 | Background colour |
| $1B | AI | 7-0 | Address increment per row |
| $1C | CB | 7-5 | Character base address (A15-A13) |
| | | 4 | RAM type |
| | | 3-0 | —¹ |
| $1D | UL | 7-5 | —¹ |
| | | 4-0 | Underline scan line |
| $1E | WC | 7-0 | Block copy/fill word count |
| $1F | DA | 7-0 | Data register |
| $20/$21 | BA | 7-0 | Block copy source address, high/low |
| $22 | DEB | 7-0 | Display enable begin |
| $23 | DEE | 7-0 | Display enable end |
| $24 | DRR | 7-4 | —¹ |
| | | 3-0 | DRAM refresh cycles per raster line |
| $25 | — | 7 | HSYNC ² |
| | | 6 | VSYNC ² |
| | | 5-0 | —¹ |

¹ Unused bits read back as 1.
² 8568 only.
³ Behaves differently on the 8568.

## Attribute byte

| Mode | 7 | 6 | 5 | 4 | 3-0 |
|---|---|---|---|---|---|
| Text | Alternate character set | Reverse | Underline | Blink | Foreground colour |
| Bitmap | Background colour (7-4) | | | | Foreground colour |

## Colour palette

Colours 0-$F are RGBI. The source page shows the palette only as an image
(`pics/vdcpalette.png`); see `VDC_INFO.md` for the RGB values the simulator
uses.

## Light pen

Reading LPV or LPH clears status bit 6.

## Changing the character height

CTV ($09) allows cells from 2 to 32 raster lines high. Changing it also means
recomputing VT, VA and VP, and usually VD and CDV. With:

- `char_height`: 2 to 32
- `rlines`: 312 (50 Hz) or 262 (60 Hz)
- `rows`: visible character rows, less than `rlines / char_height`
- `hcycles`: 127 (15750 Hz) or 128 (15625 Hz)
- `columns`: visible character columns, less than `hcycles`

the page gives these settings (integer division):

```
VD  = rows
VT  = rlines / char_height - 1
VA  = rlines mod char_height
VP  = (rlines / char_height + rows) / 2

HT  = hcycles - 1
HD  = columns
HP  = (hcycles + columns) / 2 - 2
DEB = ((hcycles + columns) / 2 + 21) mod hcycles
DEE = (hcycles + columns) / 2 - 4
```

## Cursor

The text-mode cursor appears in the cell whose character address equals CP,
on the raster lines from CS ($0A) to CE ($0B):

- CE is the line where the cursor stops, so CS = 1, CE = 5 gives a cursor four
  lines high starting on the second line of the cell.
- CDV does not affect cursor height.
- A CS or CE value above CTV is ignored: if only CE is too large, the cursor
  never ends and fills the rest of the cell; if only CS is too large, the
  cursor never starts and is not shown.
- CS = CE shows a one-line cursor, the same as CE = CS + 1.
- Because CE must not exceed CTV, a cursor covering the last line of the cell
  needs the "never ends" case above.
- CS > CE gives an inverted cursor.

## Underline

An underlined character shows a solid line ($FF pattern) on the scan line set
by UL ($1D). The underline acts like ordinary glyph pixels, so reverse and
blink apply to it, but it is not clipped by CDV or CDH.

## Additional notes from C64-Wiki

Source: C64-Wiki (German), "VDC", <https://www.c64-wiki.de/wiki/VDC>.
Summarised and translated in our own words; facts only.

### General

- The 8563 has 36 registers ($00-$24); the 8568 has 37 (adds $25).
- VRAM is 16 KiB (2× 4416) or 64 KiB (2× 4464). $1C bit 4 tells the chip
  which one is fitted; there is no automatic detection.
- The chip runs from its own 16 MHz dot clock, asynchronous to the CPU.
- Access sequence: write the register number to the select port, wait for
  status bit 7, then read or write the data port. VRAM is reached the same way.

### Register semantics and C128 defaults

Defaults are the values the C128 KERNAL programs (ROM from 1986 on).

| Reg | Default | Notes |
|---|---|---|
| $00 HT | $7E NTSC / $7F PAL | Should give a character count divisible by 8. Line rate = 16 MHz / ((HT + 1) × 8) |
| $01 HD | $50 | Any value below HT |
| $02 HP | $66 | Must be above HD; lowering it moves the picture right |
| $03 VW/HW | $49 | Vertical sync width in raster lines, 0 means 16. Horizontal width in characters + 1; 0 can't be programmed |
| $04 VT | $20 NTSC / $26 PAL | Character rows − 1, including vertical retrace |
| $05 VA | $19 (as listed) | Bits 7-5 always read 1; bits 4-0 fine-tune VT |
| $06 VD | $19 | Cannot exceed VT |
| $07 VP | $20 | Larger value moves the first row down |
| $08 IM | $20 | Bits 7-2 read 1. Mode 00/01: non-interlaced; 10: interlace sync; 11: interlace with doubled vertical resolution (flickers) |
| $09 CTV | $E7 | Bits 7-5 read 1; cell height − 1 |
| $0A CM/CS | $A0 | Bit 7 reads 1. Cursor mode 00: steady; 01: off; 10: fast blink; 11: normal blink |
| $0B CE | $E7 | Bits 7-5 read 1; cursor end is "last line + 1" |
| $0C/$0D DS | $0000 | Screen start |
| $0E/$0F CP | $0000 | Cursor address |
| $10 LPV | — | Light pen row, in character rows + 1 |
| $11 LPH | — | Light pen column, in characters + 8 |
| $12/$13 UA | — | Accessing $1F increments UA |
| $14/$15 AA | $0800 | Attribute start |
| $16 CTH/CDH | $78 | High nibble: cell width − 1 including gap; low nibble: displayed width − 1 (without gap) |
| $17 CDV | $E8 | Bits 7-5 read 1; displayed glyph height − 1, should be ≤ CTV |
| $18 VSS | $20 | Bit 7: 0 fill, 1 copy. Bit 6: invert whole screen. Bit 5: character blink at 1/16 (0) or 1/32 (1) of the frame rate. Bits 4-0: raster lines the display is shifted up |
| $19 HSS | $40 | Bit 7: bitmap mode. Bit 6: attributes on. Bit 5 (semigraphics): 0 fills the gap with the background colour, 1 with the colour of the last character pixel. Bit 4: double pixel width. Bits 3-0: pixels the display is shifted left |
| $1A FG/BG | $F0 | Foreground used when attributes are off; background is also the border colour |
| $1B AI | $00 | Added to the screen and attribute pointers at the end of every row |
| $1C CB | $2F | Bits 7-5: character generator base in 8 KiB steps. Bit 4: 0 = 16 KiB, 1 = 64 KiB VRAM |
| $1D UL | $E7 | Bits 7-5 read 1; underline scan line |
| $1E WC | — | Writing starts the fill or copy. 0 means 256 bytes. Status bit 7 stays low while it runs. Afterwards UA (and BA for a copy) point past the block, and $1F holds the last byte written |
| $1F DA | — | Reads/writes VRAM at UA, then increments UA |
| $20/$21 BA | — | Block copy source |
| $22 DEB | $7D | Characters from the start of the displayed line to the rising edge of DISPEN |
| $23 DEE | $40 | Characters from the start of the displayed line to the falling edge of DISPEN |
| $24 DRR | $F5 | Bits 7-4 read 1; DRAM refresh cycles per raster line |

### Frame timing

- Line rate: 16 MHz / ((HT + 1) × 8). PAL 15625 Hz, NTSC 15748 Hz.
- Raster lines: (VT + 1) × (CTV + 1). (The wiki leaves out VA here.)
- Frame rate: line rate / raster lines. PAL 50.08 Hz, NTSC 59.65 Hz.

### Text attributes and colours

Text attribute byte: bit 7 alternate character set, 6 reverse, 5 underline,
4 blink, 3 red, 2 green, 1 blue, 0 intensity. Colour codes use the same RGBI
order (bit 3 R … bit 0 I):

| Code | Colour | Code | Colour |
|---|---|---|---|
| 0 | black | 8 | dark red |
| 1 | dark grey | 9 | light red |
| 2 | dark blue | 10 | dark purple |
| 3 | light blue | 11 | light purple |
| 4 | green | 12 | dark yellow (brown on many CGA monitors) |
| 5 | light green | 13 | yellow |
| 6 | dark cyan | 14 | light grey |
| 7 | light cyan | 15 | white |

### C128 character set

The C128's VDC font uses the uppercase/graphics screen codes; codes ≥ 128 are
the reversed glyphs. Setting the alternate-set attribute bit selects the
lowercase/uppercase set for that cell.

### Pins (8563)

CCLK character clock, DCLK dot clock, HSYNC/VSYNC, CS, RS (selects the
register-select or data port), R/W, D0-D7, DISPEN display enable, INIT (low
clears internal control latches), RES, TEST, LPEN, R/G/B/I outputs, and the
VRAM side: DR/W, DA0-DA7 (multiplexed RAS/CAS address), DD0-DD7, RAS, CAS.
