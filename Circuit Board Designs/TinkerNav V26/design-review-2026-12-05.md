# TinkerNav V26 design review, 2026-12-05

V26 is V25 with U2 moved to the 1.8 mm PX1105R land (TinkerRocket PR #1930). The review
is of the board as saved at 16:26 and its schematic. Numbers come from KiCad 10.0.3's own
pcbnew Python API and kicad-cli DRC/ERC on the V26 files; ESP32 dimensions from the
ESP32-S3-MINI-1 datasheet v1.7, Figures 10-1 and 11-1.

## Status (fixes applied later on 2026-12-05)

The board and schematic before the fixes are in
`TinkerNav V26-backups/TinkerNav V26-2026-12-05_before-review-fixes.zip`.

| item | status |
|---|---|
| H1, H2 | **Fixed.** U3 is now `TinkerRocket:ESP32-S3-MINI-1`, a new footprint for the repo library with 1:1 mask, full paste, an F.Fab outline and an antenna keep-out. Copper and pad positions match the old footprint exactly, and every pad kept its net. Closest GND fill to a U3 signal-pad opening is now 0.127 mm (was 0.026 mm). |
| H3 | **Fixed.** D- and D+ vias are 0.18 and 0.20 mm from the pad 23/24 openings. The GND via at pad 63 is **removed**. No spot within 1.5 mm cleared both pad 63 and the 0.5 mm hole-to-hole rule against the SCL and SDA vias. It was a stitching via in the pour, so GND pour area is unchanged, and 39 other GND vias remain within 12 mm of U3. The nearest is at (47.15, 80.45). |
| M1 | **Fixed.** The J7 footprint in the personal library now has the stock HRO geometry, 1:1 mask and full paste, with no pad "1" and stacked B1/B4/B9/B12 pads. The schematic's J7 symbol had a custom GND pin "1" for that pad. The pin, its GND symbol (#PWR0145) and the stub wire are removed. |
| M2 | **Fixed.** Nets are renamed IO34 -> IO4 and IO33 -> IO5 on the schematic labels and the PCB. |
| M3 RSTN | Open (layout). |
| M4 CR1 | Footprint nickname fixed (`Footprints:SMFSeries_LTF`). The DNP mismatch is open: decide whether CR1 is fitted. |
| M5 EN RC | Open (layout). |
| WS2812B at 3.3 V | **Resolved:** the user reports the LED colors work on these boards. |
| Courtyard overlaps FID1/J7, J5/L1 | Open. |

DRC after the fixes: the only errors are the two old courtyard overlaps. There are 0
unconnected items and 1 parity warning (CR1 DNP). One new silk warning: U3's pin-1 dot
is partly clipped by H1's mask (cosmetic). ERC went from 244 to 240.

The fixed footprints were backed up and replaced in the personal library
(`~/Documents/KiCad/Libraries/footprint-backups-2026-12-05/`). The new
`ESP32-S3-MINI-1.kicad_mod` is staged, not committed, in the local
TinkerRocket-Hardware checkout. It is on TinkerRocket main via PR #1931 (merged 2026-12-05, 3e828087).

## Verdict

The ESP32 **copper** is right: pad for pad it is Espressif's recommended land and KiCad's
stock MINI-1 footprint. What is wrong is what the imported footprint
(`Footprints:XCVR_ESP32-S3-MINI-1-N8`, personal library) does to the **mask and paste**
around that copper. Two of its settings are plausible causes of both failure types seen
on ESP32 joints:

- **H1 (bridges to GND):** only 0.026 mm of mask between every U3 signal pad's opening
  and the GND pour fingers between the pads.
- **H2 (opens):** paste cut to 64 % of pad area on an LGA module.

Neither shows on inspection: the joints are under the module.

The new PX1105R land is placed cleanly: DRC has no clearance errors and no unconnected
items.

## High

### H1. U3 mask openings almost touch the GND pour (all signal pads)

- Every U3 pad carries a 0.102 mm mask expansion. The F.Cu pours clear pads by 0.127 mm.
- Measured on D- (pad 23), D+ (24), EN (45), GPS_TX (30), GPS_RX (27), GPS_RXD2 (20),
  SDA (5), IO8 (12), NEOPIX (26) and IO0 (4, +3V3 pour): pour 0.128 mm from the pad
  copper, so **0.026 mm** of mask outside the opening. Forty-one U3 pads are under
  JLC's 0.09 mm opening-to-copper minimum.
- The pour runs as 0.20 mm GND fingers into each 0.45 mm gap between perimeter pads.
  A mask shift above about 0.03 mm exposes a finger inside a pad opening. Then either
  solder bridges the pad to GND, or it wicks onto the finger and starves the joint.
  Both are invisible under an LGA.
- This is the issue `gnss-px1105r-18mm-hv/design-review-2026-10-12.md` raised for the
  PX1105R there, with the same fix.
- **Board 4 of this batch fits it:** 3.3 V and the receiver run, the USB-C port sees CC and
  powers VBUS, but the ESP32 never connects. D+ shorted to GND, or EN shorted to GND,
  gives exactly that. An unpowered ohmmeter check of D+ (CR2 pin 3) and EN (C12) to GND
  on board 4 tells.
- **Fix:** set U3's pad mask margin to 0 (1:1 openings, as Espressif's drawing and
  KiCad's stock footprint have). That leaves 0.127 mm of mask to every finger.

### H2. U3 paste cut to 64 % (footprint-level ratio -0.1)

- `solder_paste_margin_ratio -0.1` on the footprint shrinks every aperture to 80 % per
  axis: 0.32 x 0.64 mm on the 0.4 x 0.8 mm pads and 0.96 mm on the 1.2 mm center pads.
  The pin-1 center pad's drawn paste is not reduced.
- At the 100 µm house foil, standoff is about 32 µm against about 50 µm at full
  coverage. SOLDER-PASTE-CONVENTION section 2 is explicit: do not cut paste on heavy LGA
  modules, because it costs standoff against warpage.
- The same -0.1 came in with the PX1105R import, the part whose dry joints started this
  footprint work, and it is also on J7.
- **Fix:** remove the ratio. Full apertures are AR 1.33 on the 0.4 x 0.8 mm pads at
  100 µm.

### H3. Vias at U3's pad toes

| via | net | copper to pad 23/24/63 opening now | after the H1 fix |
|---|---|---|---|
| (51.74, 80.17) | ESP32 D- | 0.078 mm (pad 23) | 0.180 mm |
| (52.54, 80.19) | ESP32 D+ | 0.098 mm (pad 24) | 0.200 mm |
| (44.20, 79.92) | GND | overlaps pad 63's opening; part of the hole is inside it | ring touches pad 63's copper; hole edge 0.072 mm from it |

- Vias are tented but not plugged. An exposed barrel next to an LGA pad drains the joint.
- **Fix:** with H1 fixed, D- and D+ pass. Move the GND via at pad 63 at least 0.4 mm away.

## Medium

### M1. J7 (USB-C) footprint differs from the stock HRO footprint in three ways

The copper geometry is identical to KiCad's `USB_C_Receptacle_HRO_TYPE-C-31-M-12`, but:

- **Extra pad "1":** 4 x 3 mm, GND, **with paste** (3.2 x 2.4 mm aperture), under the
  connector body. The stock footprint has no pad there, and I don't believe the part has
  a bottom terminal; check HRO's drawing. If the body there is plastic, the reflowed
  paste is a bump that can lift the 0.3 mm D+/D- leads off their pads.
- **Negative mask margins:** -0.05 mm on the 0.3 mm signal pads (0.2 mm mask-defined
  openings) and -0.1 mm on the power pads. Stock uses 1:1.
- **-0.1 paste ratio** as on U3.
- **Fix:** swap J7 to the stock footprint. That also clears the four parity warnings
  (pins B1/B4/B9/B12 have pads in the stock footprint).

### M2. Net labels "IO34" and "IO33" are on GPIO4 and GPIO5

- U3 pin 8 is IO4 and pin 9 is IO5 (datasheet pin table and the symbol agree), but their
  nets, and J1 pins 5/6, are named IO34/IO33.
- The real GPIO33/GPIO34 are L_RXEN and L_MISO. Firmware written from the labels drives
  the wrong pins.
- **Fix:** rename the nets to IO4/IO5.

### M3. PX1105R RSTN (U2 pin 9) floats

The sibling PX1105R board pulls it up with 10k. Add a 10k pull-up, or route it to a free
GPIO (IO21 or IO42) so firmware can reset the receiver.

### M4. CR1 (SMF9.0A, battery TVS) is DNP on the PCB but not in the schematic

- A PCB-generated BOM/CPL leaves it off. Decide which is intended.
- Its schematic footprint field is `SMFSeries_LTF` with no library nickname (ERC
  footprint_link_issues).

### M5. EN RC far from the module

R1 (5.11k) and C12 (1 µF) sit about 15 mm from U3's EN pad, so the high-impedance EN
trace runs the length of the board. Move C12 (at least) next to pad 45. Espressif's
typical values are 10k / 1 µF; 5.11k is fine.

## Low / notes

- **No thermal vias under U3's center ground array.** Espressif draws them in the gaps
  between the 1.2 mm pads, but there they cannot meet the 0.09 mm mask rule on a 4-layer
  board without via-in-pad, so this is consistent with the no-via-in-pad rule. The center
  pads reach GND through the F.Cu pour.
- **WS2812B-2020 (L1) on +3V3.** As far as I know Worldsemi rates it from 3.7 V; this
  review did not check that. At 3.3 V the blue die can be dim, which would make the
  passthrough's purple (red + blue) and cyan (green + blue) look red and green. Check on a
  board before relying on those colors.
- **No reset button,** only BOOT (SW1 on IO0). With a battery on J29, a hung board needs
  the battery unplugged. Consider an EN button or test pad.
- **No series resistors on D+/D-.** Espressif suggests reserving 22-33 ohm parts near
  the chip. Optional; four of five boards enumerate fine.
- **30 µF on VCC behind D4.** USB 2.0 asks for at most 10 µF at attach. Hosts usually
  tolerate it.
- **DRC courtyard errors:** FID1 overlaps J7 (a fiducial needs its clear area); J5 overlaps
  L1.
- **Housekeeping:** 37 lib_footprint_mismatch warnings (KiCad 10 library drift on
  passives and connectors), missing PWR_FLAGs in ERC, and silk overlaps.

## Checked and fine

- **U3 copper:** 60 pads of 0.4 x 0.8 mm at 0.85 mm pitch on a 14 mm ring, 4 corner
  pads of 0.8 x 0.8 mm, and a 3 x 3 array of 1.2 mm pads at 1.65 mm pitch. The pads stop
  0.3 mm inside the module edge, and the pad ring's center is 7.7 mm from the module's
  bottom edge. All of this matches Espressif Figures 10-1 and 11-1.
- **WiFi antenna:** 0.24 mm inside the board edge. No copper under it or beside it on any
  layer; GND stops at its boundary.
- **U3 decoupling:** C21 (22 µF) is 3.2 mm and C22 (100 nF) 4.4 mm from the 3V3 pin.
- **U3 symbol pin names** match the datasheet pin table. IO26 is usable on the N8.
- **Straps:** IO0 has the BOOT button; IO3, IO45 and IO46 are left floating.
- **TPS63070:** output 3.307 V (0.8 V x (1 + 470k/150k)), 1.5 µH inductor, VAUX 100 nF.
  PS/SYNC is tied to EN, so the converter always runs in forced PWM (lower noise, higher
  light-load current).
- **USB-C:** CC1/CC2 each have 5.11k to GND. CR2 is on D+/D-.
- **PX1105R RF_IN** goes straight to J2. The module supplies 3.3 V active-antenna bias on
  RF_IN (PX1105R datasheet p6, as quoted in the sibling review), and VCC_RF is unused
  there too.
- **Battery sense:** V_BAT divider (220k/100k) to IO8, an ADC1 channel: 2.63 V at 8.4 V.
- **New PX1105R land:** no DRC clearance errors.

## Follow-up for the library

The TinkerRocket repo library has no ESP32-S3-MINI-1 footprint. Adding one (KiCad stock
geometry, 1:1 mask, full paste, an F.Fab outline and an antenna keep-out) and switching
V26's U3 to it fixes H1 and H2 for every future board. That's the same route the PX1105R
land took.
