# Required GCDU renderer integration — r136

`gcdu.c` was not supplied in either archive, so there is no pretend replacement for it. The following API is fully implemented in the replacement `n2_state.c/.h`; integrate these call sites in your private renderer. No new C compilation unit is needed. Keep the current fonts, HDMI and drawing primitives.

## 1. Snapshot once per render

```c
#include "n2_state.h"
/* At start of frame, in task context: */
n2_display_t d;
char temperature[16];
n2_display_get(&d);
n2_display_temperature(&d, temperature);
const char *mode_text = n2_display_mode(&d);
```

Use `temperature` and `mode_text` with the existing text renderer. `temperature` contains the unit C already; don't append another unit. It is `--.- C` when unavailable, including before the first STATE, bit7 clear, sentinel -32768 even if bit7 set, or STATE age >=500 ms. Valid negative readings are formatted correctly (e.g. -0.5 C). Do not fall back to raw `temp_x10`, zero, or demo temperature. A valid thermal measurement can remain displayed when flight observations are invalid.

## 2. Gate every numerical instrument

Replace the old demo/stale fallback with the following logic in the current drawing functions:

- `d.instruments_valid`: render IAS, altitude, true heading, GS, VS, target altitude, pitch, roll, RPM and flap from `d.state` using the existing scales. Otherwise hide numeric values and moving tape/attitude pointers, show `---`/invalid placeholders; never keep old measurements animated. `d.state_fresh` distinguishes missing/expired STATE (500 ms) from a valid packet containing invalid observations (flags b0/b2).
- `d.mission_fresh`: only then use `d.mission` for authority and phase. The snapshot supplies INHIBIT/WARNING/UNKNOWN if stale or malformed. Render `mode_text` rather than inferring active flight from STATE b1 (transport only). Stale MISSION threshold 150 ms, not 500 ms.
- `d.preview_fresh`: only then use B5. `d.straight_preview` and `d.diversion_preview` are explicitly non-actuating diagnostic indications. Do not label them as engaged autopilot or an actual return flight. No preview data if B5 age >=150 ms or b0 clear.
- `d.state_fresh && (d.state.flags & 8u)`: thermal limit warning; show cooling fault separately from actual flight mode. If STATE stale, show thermal status unavailable. Do NOT infer that diversion is active merely because cooling fault b3 is set. No N4 fan-running inference. Remove old unconditional cooling-fault -> destination/RTB-active mapping; display actual mission or preview label instead.
- Heading field is true heading. Label HDG TRUE or °T. `d.state.hdg_x10` /10 only when instruments valid. Do not apply magnetic variation a second time.

## 3. Acceptance checklist (actual GCDU target)

| Input | Required display |
|---|---|
| No STATE yet | Invalid instruments; --.- C; N2 LINK LOST |
| Fresh STATE b0/b2 set, b7 clear, temp -32768 | Valid flight readings; --.- C |
| Fresh STATE b7 set, temp -32768 | --.- C (defensive rejection) |
| Fresh STATE b7 set, temp 481 or -5 | 48.1 C or -0.5 C |
| Fresh STATE b0/b2 clear but b7 set | Invalid flight instruments; valid temperature |
| STATE age >=500 ms | Invalid instruments and temperature; N2 LINK LOST |
| MISSION age >=150 ms | INHIBIT/WARNING, MISSION STALE / INHIBIT |
| Fresh valid active straight B5 and non-ACTIVE MISSION | STRAIGHT PREVIEW |
| Same + B5 b5 | DIVERSION PREVIEW, never actual RTB |
| B5 stale | No preview text/old numeric preview values |
| Cooling fault alone | Thermal warning, not active diversion |

Native tests exercise the helper API; they do not validate actual screen rendering. Send `gcdu.c` for a literal source patch, or implement these call sites locally before the first integrated display test.
