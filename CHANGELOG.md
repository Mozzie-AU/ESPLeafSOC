# Changelog

This summarizes the ESP32 fork's history at a project level, across both display branches. Every change here was also logged in detail in the relevant `ESPLeafSOC.ino` file's own header comment as it happened — this file is a condensed, reader-friendly version of that for anyone landing on the repo without opening the source. If you want the blow-by-blow (exact line numbers, bug symptoms, why a particular decision was made), the `.ino` header on each branch is the primary record.

This does **not** cover Paul Kennett's original Arduino Nano project, which has its own long history — see [`Changelog`](./Changelog) and [`changelog.h`](./changelog.h) in this repo for that.

---

## `master` branch — OLED display (128×64, SH1106/SSD1306)

**v01–v09 — Initial ESP32 port**
Ported from Paul Kennett's Arduino Nano + MCP2515 version to the ESP32/T-CAN485 platform: native TWAI CAN controller, hardware SPI OLED (dual SH1106/SSD1306 support), WiFi web portal replacing the HVAC-button settings UI, NVS-based settings storage, runtime display rotation, and a multi-page display layout rebuilt from scratch against the real hardware (fixing overlap and alignment issues page by page).

**v10–v14 — SOC% accuracy**
Live testing on a CAN-bridged aftermarket battery pack exposed a real problem: the original GIDS-based SOC% estimate couldn't account for actual battery State of Health, since it relied on a fixed pack-size assumption. Over several versions this was progressively simplified and then replaced outright — SOC% is now read directly from the vehicle's own BMS (CAN `0x55B`), which already accounts for real pack health. Pack-type selection, MaxGIDS overrides, and the old GIDS-based percentage were all removed once the BMS-based approach proved out. kWh and range remain GIDS-based, since GIDS still gives finer resolution for those two figures.

**v15 — Runtime OLED driver selection**
SH1106/SSD1306 driver chip now selectable from the web portal instead of a recompile, via a base-class pointer selected in `setup()` from the saved NVS setting (changing it triggers a restart, since the driver object can't be swapped live).

**v16 — LED behaviour rework**
Status LED simplified to a single continuous state: a smooth sine pulse blending green→red based on how stale the CAN data is, plus a fading white pulse on settings save.

**v17 — Tabbed web portal**
Settings portal restructured into "Setup" and "Diags" tabs, with the Diags tab polling a JSON endpoint every second for live figures without a manual page refresh. The on-OLED diagnostics page was removed in favour of this, freeing up a physical display page.

**v18–v19 — Page 1 battery icon fix**
Switched to a solid battery icon graphic; fixed a follow-up bug where the SOC% text became invisible (white-on-white) until `setDrawColor(0)` was added to "cut out" the text from the icon.

**v20 — Battery State of Health (SoH%) decoded**
Found that SoH is broadcast in the same CAN message already being read for GIDS (`0x5BC`) — no second CAN bus or extra hardware needed after all. Now shown on the Diags tab as a live figure.

**v21–v23 — Cleanup and release prep**
Removed a debug investigation into SoH's decimal precision (didn't pan out), removed stale TODOs made obsolete by v20's discovery, and general cleanup ahead of the first public release.

**v1.0 — First public release**
Functionally identical to v23 — this version marks the end of the development series and the first release considered stable for general use.

**v1.1 — Captive portal**
Connecting to the `ESPLeafSOC` WiFi network now automatically prompts a "Sign in to network" popup and opens the setup page, the same way a café or hotel WiFi login works. Ported from the `round-full-colour-TFT-display` branch (see below) — no longer depends on mDNS, which was unreliable on some Android phones.

---

## `round-full-colour-TFT-display` branch — round colour TFT (240×240, GC9A01)

A newer, parallel display option using a 1.28" round colour TFT instead of the OLED — same underlying CAN/WiFi/settings code as `master`, but a completely different physical display and layout.

**Initial build**
Replaced all OLED/rectangular-TFT display code with a LovyanGFX-driven GC9A01 panel. Single always-on gauge layout: large centred range figure, kWh above, SOC% below, and a 20-segment colour ring around the perimeter (7 o'clock to 5 o'clock sweep) that fills and grades colour (red→orange→yellow→blue→green→white) with SOC%. Backlight brightness is PWM-controlled and adjustable from the web portal. Display rotation extended to all four 90° steps (the OLED branch only supports 0°/180°).

**Layout refinement**
Added a small vector-drawn fuel-pump icon and a stacked vertical "km" label alongside the range figure to save horizontal space; splash screen reworked to a smaller font across more lines so nothing gets clipped by the round bezel (and to keep crediting Paul Kennett's original project on-screen); range figure enlarged 20%.

**Bug fixes from real-world testing**
Several issues only surfaced once the display was actually in the car:
- The display would only redraw when the GIDS figure changed, not when SOC% changed alone — occasionally leaving stale/incorrect data on screen. Fixed by tracking both.
- The splash screen's on-screen hold time was tied to how long WiFi/CAN initialisation happened to take that boot, making it inconsistent (and occasionally appearing to hang). Fixed with a backlight-after-content-drawn sequence and a fixed minimum hold time.
- Redrawing directly to the panel over SPI was visible as a flash on every update. Fixed by compositing each frame into an off-screen sprite first, then pushing the whole frame in one transfer — with a safe fallback to the old direct-drawing method if the sprite fails to allocate, rather than risking a crash.
- The 7-segment numeral font has no glyph for `-`, so a "no data yet" placeholder was silently rendering blank and collapsing the layout width. Replaced with a graphical dash-bar placeholder in a fixed-width slot.
- The splash screen could get stuck on screen indefinitely if no CAN data arrived (the main loop only ever redrew on a data change) — fixed by forcing one gauge draw right after the splash, showing the "waiting for data" state instead of hanging.

**Colour scheme**
Range figure and pump icon went through a few iterations — initially gradient-tinted to match the ring, briefly plain white, and settled on a static aqua-blue for better contrast/legibility, independent of the ring's own SOC%-based colour gradient.

**SD card debug logging**
Added optional logging to the T-CAN485's onboard microSD slot (own SPI bus, no contention with the display), toggled from the web portal. Logs one row per second (GIDS, SOC%, kWh, range, CAN age, free heap, and internal render-path status) to a new timestamped-by-sequence file each session, so long-drive behaviour can be reviewed after the fact without a laptop connected under the dash.

**Captive portal**
Same captive-portal WiFi setup described above under `master` v1.1 — implemented here first, then ported back to the OLED branch.
