# Glasgow GAL Adapter Board — 24-pin ZIF Socket Wiring

## Device Alignment

20-pin GALs (16V8) sit **top-aligned** in the 24-pin ZIF:
ZIF 1–10 = DIP 1–10, ZIF 11–14 = gap, ZIF 15–24 = DIP 11–20.

24-pin GALs (20V8, 22V10) fill the socket 1:1.

## Unified ZIF Pin Map

| ZIF | 16V8      | 20V8      | 22V10     |
|-----|-----------|-----------|-----------|
|  1  | VIL       | VIL       | VIL       |
|  2  | **VPP**   | **VPP**   | **VPP**   |
|  3  | RA1       | RA1       | P/V       |
|  4  | RA2       | RA2       | RA0       |
|  5  | RA3       | RA3       | RA1       |
|  6  | RA4       | VIL       | RA2       |
|  7  | RA5       | VIL       | RA3       |
|  8  | SCLK      | RA4       | RA4       |
|  9  | SDIN      | RA5       | RA5       |
| 10  | **GND**   | SCLK      | SCLK      |
| 11  | (gap)     | SDIN      | SDIN      |
| 12  | (gap)     | **GND**   | **GND**   |
| 13  | (gap)     | /STB      | /STB      |
| 14  | (gap)     | VIL       | SDOUT     |
| 15  | /STB      | SDOUT     | VIL       |
| 16  | SDOUT     | VIL       | VIL       |
| 17  | VIL       | VIL       | VIL       |
| 18  | VIL       | VIL       | VIL       |
| 19  | VIL       | VIL       | VIL       |
| 20  | VIL       | VIL       | VIL       |
| 21  | VIL       | RA0       | VIL       |
| 22  | RA0       | P/V       | VIL       |
| 23  | P/V       | VIL       | VIL       |
| 24  | **VCC**   | **VCC**   | **VCC**   |

## Glasgow Pin Assignment

Each GPIO connects to exactly one ZIF pin. No parallel wiring.

Glasgow provides 33Ω series resistors and configurable 10k pull-up or
pull-down on every GPIO — no external resistors needed on GPIO lines.
The applet gateware configures each pin's pull direction at init and
remaps logical signals per GAL type.

| Glasgow | ZIF | 16V8          | 20V8          | 22V10          | Pull |
|---------|-----|---------------|---------------|----------------|------|
| A0      |  3  | RA1           | RA1           | P/V            | ↓    |
| A1      |  4  | RA2           | RA2           | RA0            | ↓    |
| A2      |  5  | RA3           | RA3           | RA1            | ↓    |
| A3      |  6  | RA4           | VIL (tristate)| RA2            | ↓    |
| A4      |  7  | RA5           | VIL (tristate)| RA3            | ↓    |
| A5      |  8  | SCLK          | RA4           | RA4            | ↓    |
| A6      |  9  | SDIN          | RA5           | RA5            | ↓    |
| A7      | 11  | (gap — NC)    | SDIN          | SDIN           | ↓    |
| B0      | 13  | (gap — NC)    | /STB          | /STB           | ↓    |
| B1      | 14  | (gap — NC)    | VIL           | SDOUT          | ↓    |
| B2      | 16  | SDOUT         | VIL           | VIL            | ↓    |
| B3      | 21  | VIL (tristate)| RA0           | VIL (tristate) | ↓    |
| B4      | 22  | RA0           | P/V           | VIL (tristate) | ↓    |
| B5      | 23  | P/V           | VIL (tristate)| VIL (tristate) | ↓    |
| B6      | 10  | (jumper→GND)  | SCLK          | SCLK           | ↓    |
| B7      | 15  | /STB          | SDOUT (input) | VIL            | ↑    |

**16 GPIOs, 0 remaining.** ↑/↓ = Glasgow internal pull direction.

## Conflict Resolution

### ZIF 10: GND (16V8) vs. SCLK (20V8/22V10) — jumper

1×3 pin header, user-selected:
- Position A: ZIF 10 → GND. For 16V8 (pin 10 = chip ground).
- Position B: ZIF 10 → B6 GPIO. For 20V8/22V10 (SCLK).

In 16V8 mode B6 is tristated with internal pull-down — the jumper
dead-ends at an undriven GPIO, which is harmless.

### ZIF 12: open (16V8 gap) vs. GND (20V8/22V10) — hardwired

Hardwire to GND. The 16V8's pins don't reach ZIF 12 (physical gap).
For 24-pin GALs it IS GND. Correct for all cases.

### ZIF 15: /STB (16V8) vs. SDOUT (20V8) vs. VIL (22V10) — GPIO B7

This pin changes direction between GAL types: output (/STB) for 16V8,
input (SDOUT) for 20V8. Glasgow's internal 10k pull-up (configured in
gateware) keeps /STB idle HIGH during normal operation.

**Optional external protection** (recommended): 10k pull-up to GAL VCC +
100k pull-down to GND. This covers the FPGA bitstream loading window
(~100ms after USB plug-in) when all GPIOs are tristated with no
pull configured. The 10k to VCC keeps /STB HIGH as long as the GAL is
powered, regardless of FPGA state. The 100k to GND drains the pin
when VCC is absent, preventing floating-pin glitches during power
transitions. If you always boot Glasgow before flipping the VCC switch,
the external network is unnecessary.

## Hardwired Connections (no GPIO)

| ZIF | Connection |
|-----|-----------|
|  1  | GND (direct) |
|  2  | External VPP supply, 100k bleed resistor to GND |
| 10  | Jumper: GND or B6 GPIO |
| 12  | GND (direct) |
| 17  | GND (direct) |
| 18  | GND (direct) |
| 19  | GND (direct) |
| 20  | GND (direct) |
| 24  | +5V via toggle switch, 100nF + 10µF decoupling |

## BOM

| Part | Qty | Purpose |
|------|-----|---------|
| 24-pin ZIF socket       | 1 | IC socket |
| 1×3 pin header + jumper | 1 | ZIF 10 (GND / SCLK select) |
| Toggle switch            | 1 | VCC power control |
| 100k resistor            | 1 | VPP bleed (ZIF 2 to GND) |
| 100nF ceramic cap        | 1 | VCC decoupling |
| 10µF electrolytic cap    | 1 | VCC bulk decoupling |
| 2×8 pin header           | 2 | Glasgow port A + B connection |
| *Optional:* 10k resistor | 1 | ZIF 15 pull-up to VCC |
| *Optional:* 100k resistor| 1 | ZIF 15 pull-down to GND |

## VPP

VPP requires 12–16.5V, beyond Glasgow's range. Options:
- External bench supply with manual adjustment (simplest)
- MT3608 boost module with digital pot (like Afterburner)
- Fixed 12V for read-only operations

The applet prompts the user at each voltage transition.
