# Order Files

Made from `../mcxn_fc.kicad_pcb`.

## Board

Upload `mcxn_fc_gerbers.zip`: four copper layers, paste, silkscreen and mask for both sides, the outline, and separate drill files for plated and non-plated holes.

| Order-form field | Value |
|---|---|
| Layers | 4 |
| Dimensions | 40 x 40 mm, single board |
| Thickness | 1.0 mm |
| Stackup the rules were written for | JLCPCB JLC04101H-7628 |
| Layer order, top to bottom | F.Cu, In1.Cu (ground plane), In2.Cu (+3.3 V plane), B.Cu |
| Smallest track / clearance | 0.150 / 0.127 mm |
| Vias (pad / hole) | 0.45 / 0.20, 0.50 / 0.25, 0.60 / 0.30, 0.80 / 0.40 mm, 207 in all |
| Not fixed here | surface finish, mask colour, quantity, via covering |

Check with the manufacturer: inside the USB-C receptacle's footprint, the two 0.65 mm non-plated locating holes are 0.19 mm from the nearest pads (see the Checks section of `../README.md`).

## Assembly

| File | What it is |
|---|---|
| `BOM_JLC.csv`, `CPL_JLC.csv` | Parts and placements for JLCPCB: 101 parts on 40 lines, 22 on the top side and 79 on the bottom. Parts on both sides need the Standard assembly service |
| `BOM_full.csv` | Every part with manufacturer part number, specification and the reason for each substitute |
| `BUY_ELSEWHERE.csv` | The MCXN947VKLT (U301) and the BNO086 (U601): left out of the assembly files, bought separately and soldered by hand. Both have pads under the body |
| `assembly_bottom_only/` | Alternative: the assembly house places the bottom side only (79 parts on 27 lines) and the top side is soldered by hand |

Stock was checked when the files were made, not since. Rotations in the placement file are KiCad's: check every polarised part, IC and connector in the manufacturer's placement preview.
