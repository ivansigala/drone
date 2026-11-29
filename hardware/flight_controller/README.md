# MCXN947 Flight Controller Board (4 Layers, 4-in-1 ESC)

A 40 × 40 mm flight controller built around the NXP MCXN947, the same microcontroller as the FRDM-MCXN947 development board the firmware in this repository runs on. It is meant to replace the development board on the drone: the IMU is on the board, and the ESC, GPS, receiver and video transmitter plug in.

**Status:** designed and checked, not ordered yet. The firmware still targets the FRDM-MCXN947 and has not been ported to this board's pin map.

![Top side](docs/pcb_top.png)

![Bottom side](docs/pcb_bottom.png)

Schematic: [`docs/schematic.pdf`](docs/schematic.pdf). Copper layers: [`docs/layers.pdf`](docs/layers.pdf).

## What Is on the Board

| Block | Parts |
|-------|-------|
| Microcontroller | NXP MCXN947VKLT (HLQFP100), 24 MHz crystal, core supplied by its internal LDO |
| IMU | CEVA BNO086 over SPI, with its own 32.768 kHz crystal, on the top side next to the microcontroller |
| Power | Battery 2S to 6S from the ESC connector, TVS diode, LMR36015 buck to 5 V (1.5 A), AP7361C LDO to 3.3 V. USB can power the board alone; two Schottky diodes combine the supplies |
| Measurements | Battery voltage through a divider, and the ESC's current signal, on two ADC inputs |
| Debug and flashing | USB-C, 10-pin 1.27 mm SWD header, RESET and ISP buttons, three status LEDs, test pads |

### Connectors

| Ref | Connector | For | Pins |
|-----|-----------|-----|------|
| J401 | JST SH 8-pin | 4-in-1 ESC (T-Motor F60A Mini order) | BAT-, BAT+, M1, M2, M3, M4, current, telemetry |
| J501 | JST GH 10-pin | GPS module with compass (Pixhawk GPS1 order) | 5 V, TX, RX, SCL, SDA, switch, LED, 3.3 V, NC, GND |
| J502 | JST SH 4-pin | RC receiver | 5 V, GND, RX, TX |
| J503 | JST SH 3-pin | Video transmitter control | TX, RX, GND |
| J701 | USB-C | Flashing, logs, power on the bench | |
| J301 | 2 × 5, 1.27 mm | SWD | |

All board-edge connectors are side entry. Mounting: four M3 holes on the 30.5 × 30.5 mm pattern.

## Pin Map

| Function | Peripheral | Pins (package pin) |
|----------|------------|--------------------|
| Motors 1 to 4 (DShot) | eFlexPWM1 A0 to A3 | P2_6 (20), P2_4 (18), P2_2 (16), P2_0 (14) |
| ESC telemetry | LP_FLEXCOMM7 RX | P3_8 (70) |
| RC receiver | LP_FLEXCOMM1 UART | RX P0_20 (88), TX P0_21 (89) |
| GPS | LP_FLEXCOMM4 UART | RX P1_8 (1), TX P1_9 (2) |
| Compass (in the GPS module) | LP_FLEXCOMM0 I2C | SDA P0_16 (84), SCL P0_17 (85) |
| IMU | LP_FLEXCOMM8 SPI | MOSI P3_14 (63), SCK P3_15 (62), MISO P3_16 (61), CS P3_17 (60) |
| IMU control | GPIO | BOOT P3_9 (69), WAKE P3_10 (68), RST P3_11 (67), INT P3_12 (65) |
| Video transmitter | LP_FLEXCOMM6 UART | TX P3_6 (72), RX P3_1 (74) |
| Spare UART (test pads) | LP_FLEXCOMM5 | RX P1_4 (97), TX P1_5 (98) |
| Battery voltage, ESC current | ADC1 B10, B11 | P5_2 (50), P5_3 (51) |
| LEDs | GPIO | RUN P0_4 (80), FAULT P4_4 (26) |
| GPS safety switch and LED | GPIO | P0_22 (90), P0_23 (91) |
| ISP button | GPIO | P0_6 (82) |
| USB | USB0 | pins 45, 46; VBUS detect P4_12 (35) |
| SWD | | P0_0, P0_1, P0_2 (76, 77, 78) |

The receiver stays on LP_FLEXCOMM1, where the firmware already reads it. The rest of the firmware has to be moved to this pin map before it runs on the board.

## Stackup

JLCPCB `JLC04101H-7628`, 1.0 mm, four copper layers:

| Layer | Use |
|-------|-----|
| F.Cu | Signals, MCU, IMU, crystals, connectors |
| In1 | Ground plane |
| In2 | +3.3 V plane, no tracks |
| B.Cu | Signals, power stage, SWD header, most passives |

117 parts on both sides. 1209 track segments, 207 vias, about 1.2 m of track. No signal track crosses a gap in its reference plane.

## Checks

Run on the files in this folder with KiCad 10.0.7:

| Check | Result |
|-------|--------|
| Design rules, every severity, with schematic parity (`kicad-cli pcb drc`) | 0 errors, 0 warnings, 0 unconnected, 0 parity issues |
| Electrical rules (`kicad-cli sch erc`) | 0 errors, 0 warnings |
| Connectivity after a zone fill | 0 open connections |
| Pad nets against the schematic netlist | 132 nets, 399 pins, 0 mismatches |
| Solder mask and paste | 403 surface-mount pads, all with a mask opening and paste |
| Gerbers | 4 copper layers, none empty |
| Fabrication limits (JLCPCB) | Smallest track 0.15 mm, smallest drill 0.20 mm, smallest annular ring 0.125 mm, aspect ratio 5:1, copper to edge 0.3 mm: within limits. **One finding**, below |

**The finding.** Inside the footprint of the USB-C receptacle (GCT USB4105, KiCad's stock footprint), the two 0.65 mm non-plated locating holes are 0.19 mm from four of the connector's pads and 0.26 mm from four more, under the 0.28 mm the check applies to holes that are not vias. This is the connector's own land pattern, not routing; it is listed here so it is checked with the manufacturer when the board is ordered.

## Ordering

`fab/` holds the Gerber and drill files as one zip and the assembly files for JLCPCB, with notes in `fab/README.md`. The assembly house places 101 parts; the MCXN947 and the BNO086 are bought separately and soldered by hand.

## Files

The schematic and the placement were generated from a description of the circuit in Python, and the routing was finished with scripts and by hand. Those scripts are not part of this repository; the KiCad files here are their result and open on their own.

```
.
├── mcxn_fc.kicad_pro, .kicad_sch, .kicad_pcb   # KiCad 10 project, schematic, board
├── mcxn_fc.kicad_dru                           # Design rules of the layout
├── lib/                                        # Project symbols and footprints
├── fab/                                        # Gerbers, BOM and placement files
└── docs/                                       # Renders, schematic and layer PDFs
```
