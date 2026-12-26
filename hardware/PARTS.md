# Parts

Written by `scripts/parts_list.py` from the schematic; do not edit. Enough for one module.
Prices and stock come from a copy of LCSC's catalogue on 2026-12-26: check them in the cart. Prices exclude shipping and
import tax. "Buy" includes spares. LCSC sells small parts in fixed multiples, often 10, 50 or 100.

**Do not order the PCB before steps 7 to 15 of `breadboard_tests.pdf` pass.** A change there can still change values here.

## Chips

| Part | Used | Buy | LCSC | Price | Note | Where |
|---|---|---|---|---|---|---|
| STM32F103CBT6 or STM32F103C8T6, LQFP-48 | 1 | 2 | [C8734](https://www.lcsc.com/product-detail/C8734.html) | $1.53 | The number is the C8T6: the firmware fits it (it needs less than 64 KB). The CBT6 (C8304) was nearly sold out | U201 |
| MCP4728T-E/UN, MSOP-10 | 1 | 2 | [C478093](https://www.lcsc.com/product-detail/C478093.html) | $2.64 | The bare chip, not the breakout board | U301 |
| MCP6004T-I/SL, SOIC-14 | 2 | 3 | [C7378](https://www.lcsc.com/product-detail/C7378.html) | $0.49 | The DIP ones on hand do not fit the PCB | U401, U402 |
| TL074HIDR, SOIC-14, Texas Instruments | 3 | 4 | [C2878713](https://www.lcsc.com/product-detail/C2878713.html) | $0.26 | Must be genuine (guide step 7). Same part as in the mixer | U501, U601, U701 |
| 74HC4051D, SOIC-16, Nexperia | 1 | 2 | [C9386](https://www.lcsc.com/product-detail/C9386.html) | $0.22 | For the breadboard buy one in DIP-16 as well | U302 |
| L7805CDT-TR, TO-252 (DPAK), ST | 1 | 2 | [C310413](https://www.lcsc.com/product-detail/C310413.html) | $0.38 |  | U101 |
| LP5907MFX-3.3, SOT-23-5, Texas Instruments | 1 | 2 | - |  | Already bought. Otherwise LCSC C80670 | U102 |

## Other semiconductors, crystal, ferrite

| Part | Used | Buy | LCSC | Price | Note | Where |
|---|---|---|---|---|---|---|
| MMBT3904, SOT-23 | 3 | 5 | [C20526](https://www.lcsc.com/product-detail/C20526.html) | $0.012 | Breadboard: 2N3904 | Q401, Q501, Q601 |
| SS14 Schottky diode, SMA | 2 | 4 | [C2480](https://www.lcsc.com/product-detail/C2480.html) | $0.019 |  | D101, D102 |
| 1N4148W, SOD-123 | 1 | 3 | [C81598](https://www.lcsc.com/product-detail/C81598.html) | $0.012 | Breadboard: 1N4148 | D401 |
| Crystal 8 MHz, 20 pF, HC-49S-SMD | 1 | 3 | [C12674](https://www.lcsc.com/product-detail/C12674.html) | $0.1 | C208 and C209 are chosen for 20 pF | Y201 |
| Ferrite bead GZ2012D601TF, 600 ohm, 0805 | 1 | 3 | [C1017](https://www.lcsc.com/product-detail/C1017.html) | $0.02 |  | FB101 |
| 3 mm LED | 1 | 3 | - |  | Any colour | D201 |

## Capacitors

| Part | Used | Buy | LCSC | Price | Note | Where |
|---|---|---|---|---|---|---|
| 47 uF 25 V electrolytic, SMD 6.3 x 5.4 mm | 2 | 4 | [C7469965](https://www.lcsc.com/product-detail/C7469965.html) | $0.04 |  | C101, C102 |
| 2.2 nF C0G 5 %, 50 V, 0805 | 2 | 4 | [C28260](https://www.lcsc.com/product-detail/C28260.html) | $0.036 | Ramp capacitors: never X7R | C501, C601 |
| 2.2 nF X7R, 50 V, 0805 | 6 | 8 | [C107146](https://www.lcsc.com/product-detail/C107146.html) | $0.008 | C0G is fine too | C401, C402, C403, C404, C409, C410 |
| 33 pF C0G, 50 V, 0805 | 2 | 4 | [C107115](https://www.lcsc.com/product-detail/C107115.html) | $0.007 |  | C208, C209 |
| 100 nF X7R, 50 V, 0805 | 31 | 37 | [C49678](https://www.lcsc.com/product-detail/C49678.html) | $0.019 |  | C103, C104, C106, C110, C201, C202, C203, C204, C206, C210, C301, C303, C304, C305, C306, C307, C308, C309, C310, C311, C405, C406, C407, C408, C411, C502, C503, C602, C603, C701, C702 |
| 330 nF X7R, 50 V, 0805 | 1 | 3 | [C107132](https://www.lcsc.com/product-detail/C107132.html) | $0.029 |  | C105 |
| 1 uF X7R, 50 V, 0805 | 4 | 6 | [C28323](https://www.lcsc.com/product-detail/C28323.html) | $0.051 | The 3.3 V rail may not have more than 10 uF in total | C108, C109, C207, C302 |
| 4.7 uF X5R, 25 V, 0805 | 1 | 3 | [C1779](https://www.lcsc.com/product-detail/C1779.html) | $0.035 |  | C205 |
| 10 uF X5R, 25 V, 0805 | 1 | 3 | [C15850](https://www.lcsc.com/product-detail/C15850.html) | $0.069 |  | C107 |

## Resistors, 1 %

| Part | Used | Buy | LCSC | Price | Note | Where |
|---|---|---|---|---|---|---|
| 10, 1206 | 2 | 4 | any |  |  | R101, R102 |
| 1k, 0805 | 10 | 12 | any |  |  | R203, R505, R510, R514, R518, R605, R610, R614, R618, R704 |
| 4.7k, 0805 | 2 | 4 | any |  |  | R301, R302 |
| 10k, 0805 | 13 | 16 | any |  |  | R201, R202, R419, R501, R506, R507, R511, R515, R601, R606, R607, R611, R615 |
| 12k, 0805 | 3 | 5 | any |  |  | R409, R412, R425 |
| 18k, 0805 | 2 | 4 | any |  |  | R504, R604 |
| 20k, 0805 | 7 | 9 | any |  |  | R410, R411, R424, R503, R508, R603, R608 |
| 22k, 0805 | 2 | 4 | any |  |  | R413, R415 |
| 30k, 0805 | 4 | 6 | any |  |  | R512, R516, R612, R616 |
| 33k, 0805 | 6 | 8 | any |  |  | R406, R408, R414, R416, R421, R423 |
| 39k, 0805 | 2 | 4 | any |  |  | R402, R404 |
| 47k, 0805 | 4 | 6 | any |  |  | R418, R509, R609, R703 |
| 75k, 0805 | 4 | 6 | any |  |  | R513, R517, R613, R617 |
| 100k, 0805 | 9 | 11 | any |  |  | R401, R403, R405, R407, R417, R420, R422, R701, R702 |

## Panel and connectors

| Part | Used | Buy | LCSC | Price | Note | Where |
|---|---|---|---|---|---|---|
| RK097N vertical pot, B10K | 8 | 8 | any |  | On hand: check that there are enough, the mixer uses the same ones | RV301, RV302, RV303, RV304, RV305, RV306, RV307, RV308 |
| Sub-miniature toggle, 3 pins (SPDT, ON-ON), pins 2.54 mm apart | 1 | 1 | any |  | To find. Candidate: LCSC C1788487, body 8.3 x 5.2 mm; check its pin spacing and lever height first | SW301 |
| 2x5 shrouded header, 2.54 mm | 1 | 1 | any |  |  | J101 |
| 1x3 pin header, 2.54 mm | 1 | 1 | any |  |  | J202 |
| 1x5 pin header, 2.54 mm | 1 | 1 | any |  |  | J201 |
| PJ398SM mono jack (Thonkiconn) | 14 | 14 | any |  | On hand: check that there are enough | J401, J402, J403, J404, J405, J406, J407, J501, J502, J503, J601, J602, J603, J701 |

The "Buy" quantities of the parts with a price add up to about $14.
Not listed: PCB, panel, knobs, screws, power cable.
