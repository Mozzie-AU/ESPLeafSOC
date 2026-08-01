**ESPLeafSOC**  
A battery state-of-charge and range display for early Nissan Leaf (ZE0, 2011-2012) vehicles, which have no factory SOC% display on the dash.  
This is an ESP32 refactor of [Paul Kennett's LeafSOCdisplay, ported from an Arduino Nano + MCP2515 CAN module to a ](https://github.com/PaulKennett/LeafSOCdisplay "https://github.com/PaulKennett/LeafSOCdisplay")[LilyGo T-CAN485 board. Configuration is done through a phone or laptop browser instead of HVAC button combinations, and the displayed battery percentage is read directly from the vehicle's own Battery Management System rather than estimated.](https://lilygo.cc/products/t-can485 "https://lilygo.cc/products/t-can485")  
This build also supports ZE0s that have been retrofitted with larger aftermarket battery packs (30/40/62kWh) via community CAN-bridge adapters.  
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANUlEQVR4nO3OMQ2AABAAsSNBCkLfE07YGfHAiAU2QtIq6DIzW7UHAMBfnGt1V8fXEwAAXrse4eQF6VhvmPsAAAAASUVORK5CYII=)  
**Display options — two branches, two different screens**  
This repo now has two display options, on separate branches. Both run on the same T-CAN485 hardware and read the same CAN data — the only difference is the physical display module and how it's laid out.  
| | | |  
|-|-|-|  
| **Branch** | **Display** | **Best for** |   
| [master](https://github.com/Mozzie-AU/ESPLeafSOC "https://github.com/Mozzie-AU/ESPLeafSOC") | 1.3" 128×64 monochrome OLED (SH1106/SSD1306), 4 pages cycled by the web portal | Compact, low-power, drop-in replacement for Paul Kennett's original OLED-based install |   
| [round-full-colour-TFT-display](https://github.com/Mozzie-AU/ESPLeafSOC/tree/round-full-colour-TFT-display "https://github.com/Mozzie-AU/ESPLeafSOC/tree/round-full-colour-TFT-display") | 1.28" 240×240 round colour TFT (GC9A01), single always-on gauge layout | A single-glance colour gauge — 20-segment colour ring (SOC%), large range figure, kWh and SOC% readouts. |   
   
The rest of this README documents the master/OLED branch, since that's the original, more established display option. If you have the round GC9A01 panel instead, switch to the round-full-colour-TFT-display branch — wiring, setup, and the web portal are broadly the same (same WiFi captive portal, same km/kWh and rotation settings), but the display pin-out, layout, and a couple of branch-only features (SD card debug logging, an aqua-blue gauge colour scheme) are specific to that branch. See [CHANGELOG.md for the history of both.](./CHANGELOG.md "./CHANGELOG.md")  
   
 *The * *round-full-colour-TFT-display* * branch's gauge, dash-mounted — 20-segment colour ring, range figure with fuel-pump icon, kWh above, SOC% below.*  
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANUlEQVR4nO3OMQ2AABAAsSNhwgJWEPcbJpnRgQU2QtIq6DIze3UGAMBf3Gu1VcfXEwAAXrseaIkEMIPgIvAAAAAASUVORK5CYII=)  
**What's different from Paul's original**  
- **ESP32 instead of Arduino Nano** — native CAN controller, WiFi and Bluetooth built in, far more memory and processing headroom  
- **WiFi setup portal instead of HVAC button combos** — no more accidentally changing display mode by turning on your demister  
- **SOC% read directly from the BMS** (CAN message 0x55B) instead of estimated from battery GIDS — this automatically tracks real battery health/degradation with no manual calibration needed  
- **Battery State of Health (SoH%)** available as a diagnostic figure, decoded from the same CAN message used for GIDS (0x5BC) — credit to [dalathegreat for documenting this](https://github.com/dalathegreat/leaf_can_bus_messages "https://github.com/dalathegreat/leaf_can_bus_messages")  
- **OLED driver chip (SH1106/SSD1306) selectable from the web portal** — no recompiling to support a different display module  
- **A status LED** that pulses blue while booting/configuring, smoothly shifts green→red based on how fresh the CAN data is, and flashes white when you save a setting  
- **Captive portal WiFi setup** — connecting to the ESPLeafSOC network auto-prompts a "Sign in to network" popup on your phone or laptop, so the setup page opens automatically without needing to know the URL or rely on mDNS (which is unreliable on some Android phones)  
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANklEQVR4nO3OMQ2AABAAsSNBCkJfFSqwwIgHRiywEZJWQZeZ2ao9AAD+4lyruzq+ngAA8Nr1AOH8BeZxN/IIAAAAAElFTkSuQmCC)  
**Hardware required**  
| | |  
|-|-|  
| **Part** | **Notes** |   
| [LilyGo T-CAN485](https://lilygo.cc/products/t-can485 "https://lilygo.cc/products/t-can485") | ESP32 with onboard CAN transceiver and WiFi |   
| 1.3" 128×64 OLED, SPI interface | SH1106 driver (e.g. Keyestudio KS0056) or SSD1306 (e.g. Seeedstudio) — both supported |   
| OBD2 plug (male) | To tap into the Leaf's EV-CAN bus |   
| Wire for the OLED connection | ~500mm tested and working |   
| A case/enclosure | See [/hardware/ for 3D-printable housing options](./hardware/ "./hardware/") |   
   
You do **not** need a separate MCP2515 CAN module, buck converter, or 5V regulator — the T-CAN485 has an onboard CAN transceiver and accepts the Leaf's switched 12V directly.  
**Upgrading an existing Paul Kennett LeafSOCdisplay install**  
If you already have one of Paul's original Arduino-based units installed, the OLED's physical wiring pin order is different on the T-CAN485 to what his carrier PCB used. Rather than rewiring the ribbon cable, you can **optionally** use the  **ESPLeafSOC OLED Adapter** — a small PCB that plugs into the existing OLED ribbon cable and remaps the pins to the T-CAN485's IO header layout. Gerber files are in [/hardware/oled-adapter/ in this repo.](./hardware/oled-adapter/ "./hardware/oled-adapter/")  
This adapter is entirely optional — it just saves you re-pinning or re-soldering the ribbon cable on an existing install, and makes the pinout order simpler for the IDC ribbon cable to the display module. Anyone happy to wire the OLED directly, can skip it and follow the pin table below instead. Note the 12 pin female header and the 10 pin male RA keyed connector mount on the same side of the PCB opposite the ESPLeafSOC screen printing.  
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANklEQVR4nO3OMQ2AABAAsSNhRAF6EPYDLhGADSywEZJWQZeZ2aszAAD+4l6rrTq+ngAA8Nr1AIWsBDYDm5cLAAAAAElFTkSuQmCC)  
**Wiring**  
**OBD2 connector (power and EV-CAN)**  
| | | |  
|-|-|-|  
| **OBD2 pin** | **Connects to** | **Purpose** |   
| 4 | T-CAN485 GND | Ground |   
| 8 | T-CAN485 VIN | Switched 12V (only powered when the car is on) |   
| 12 | T-CAN485 CAN L | EV-CAN low |   
| 13 | T-CAN485 CAN H | EV-CAN high |   
   
Note: pin 8 on the Leaf's OBD2 connector is switched +12V — the device only powers up when the car is turned on. The standard OBD2 pin 16 (constant +12V) is deliberately *not* used, so there's no risk of accidentally leaving something powered 24/7 and draining the 12V battery.  
**OLED display (SPI)**  
The T-CAN485's 12-pin IO header, viewed from the top (component side):  
IO25    GND  
 IO33    IO32  
 IO12    IO05  
 IO35    IO34  
 VDD     IO18  
 VDD     GND  
   
| | | |  
|-|-|-|  
| **OLED pin** | **T-CAN485 pin** | **Notes** |   
| VCC | VDD | **3.3V only — do not connect to 5V** |   
| GND | GND |   |   
| CLK | IO33 | SPI clock |   
| MOSI | IO32 | SPI data |   
| RES | IO05 | Reset (note: not IO35 — that pin is input-only on the ESP32 and won't work here) |   
| DC | IO18 | Data/command select |   
| CS | IO25 | SPI chip select |   
   
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANUlEQVR4nO3OMQ2AUBBAsUfyRTCh9VRgEBGsWGAjJK2CbjNzVGcAAPzFtapV7V9PAAB47X4AEWgEMAY9+pUAAAAASUVORK5CYII=)  
**Arduino IDE setup**  
1. Install the ESP32 board package (Espressif), **version 2.x** — not 3.x, which has breaking changes to the CAN driver this project uses.  
  - File → Preferences → Additional Board Manager URLs, add: https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json  
  - Tools → Board → Board Manager → search "esp32" → install the Espressif package, 2.x branch  
2. Board settings (Tools menu):  
  - Board: **ESP32 Dev Module**  
  - Upload Speed: 921600  
  - Flash Size: 4MB (32Mb)  
  - Partition Scheme: Default 4MB with spiffs  
3. Install these libraries via Library Manager:  
  - **U8g2** (display)  
  - **ESPAsyncWebServer** and  **AsyncTCP** (web portal)  
  - **FastLED** (status LED)  
4. Open ESPLeafSOC.ino, select the right driver constructor for your OLED if needed (this can now also be changed later from the web portal — see below), compile and upload.  
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANklEQVR4nO3OMQ2AABAAsSNBCkJfFEIwwIgHRiywEZJWQZeZ2ao9AAD+4lyruzq+ngAA8Nr1AOHsBegrsOrIAAAAAElFTkSuQmCC)  
**First boot and setup**  
1. Power up the device (plug into the Leaf's OBD2 port, or use USB-C on the bench for testing).  
2. The OLED will show a splash screen, then settle on whichever display page was last selected.  
3. On your phone or laptop, connect to the WiFi network **ESPLeafSOC**.  
4. Your device should automatically prompt you to "Sign in to network" and open the setup page for you (this is the captive portal — same mechanism as a café or hotel WiFi login page). If it doesn't pop up, open a browser to **http://192.168.4.1** directly, or try  **http://espleafsoc.local**.  
5. You'll see two tabs: **Setup** and  **Diags**.  
The WiFi portal stays open for 60 seconds after you last interact with it, then switches off automatically to save power. It reopens every time the device boots.  
**Setup tab**  
| | |  
|-|-|  
| **Setting** | **What it does** |   
| Display Page | Which of the 4 OLED pages to show during normal driving |   
| km per kWh | Your average efficiency — used to calculate the range estimate |   
| Display Rotation | 0° or 180° — match however you've physically mounted the OLED |   
| OLED Driver Chip | SH1106 or SSD1306 — match your actual display module. Changing this restarts the device. |   
   
**Diags tab**  
Live readouts, refreshing once a second:  
- **rawGids** — raw battery capacity reading from CAN  
- **rawSoc** — raw SOC value from the BMS  
- **SOC (BMS)** — the percentage actually shown on the main display  
- **Battery SOH** — the BMS's own State of Health estimate (whole percent)  
- **kWh** — estimated energy remaining  
- **Range** — estimated range in km  
- **CAN age** — how long since the last CAN message was received (a few seconds or more usually means something's wrong with the connection)  
There are also **Next Page** and  **Exit Test** buttons here, which let you cycle the OLED through its display pages without needing to drive the car or wait for real data — handy for checking the display looks right after any changes.  
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAAMUlEQVR4nO3WAQkAIBAEsBPMYs4PZhMDWMAA5njYUmxU1UqyAwBAF2cmeZE4AIBO7gentgXapSWpbgAAAABJRU5ErkJggg==)  
**Display pages**  
| | |  
|-|-|  
| **Page** | **Shows** |   
| 1 | Range (large) + battery icon + SOC% + kWh |   
| 2 | Large battery graphic with SOC% inside + kWh below |   
| 3 | Range only, large |   
| 4 | Version, credits, and project links |   
   
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANUlEQVR4nO3OMQ2AABAAsSNBCUpfEJ5YGBDBgAU2QtIq6DIzW7UHAMBfHGt1V+fXEwAAXrseHDYF+yOk59sAAAAASUVORK5CYII=)  
**How the SOC% figure works**  
Early versions of this project calculated the displayed percentage from the battery's GIDS reading (a coarse internal capacity unit), using a pack-size lookup table to know what "100%" should be. Live testing on a CAN-bridged 40kWh pack showed this didn't work well — the bridged pack's actual capacity didn't match any nameplate assumption, since the pack's State of Health (we measured 81.2% via LeafSpy) meant its real maximum capacity was well below any factory figure.  
The fix: this project now reads the SOC% **directly from the vehicle's own BMS** (CAN message 0x55B), which already accounts for the battery's actual current health. There's no pack-size setting to configure and nothing to calibrate — whatever the car's own dash logic would show (if early Leafs had a dash SOC% display) is what you get here.  
Energy remaining (kWh) and range are still calculated from GIDS, since that figure updates with finer resolution than the BMS's 0.1% SOC steps.  
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANUlEQVR4nO3OQQmAABRAsSd40A5GMORPYEt7WMGbCFuCLTNzVFcAAPzFvVZbdX49AQDgtf0BSrIDUgOg4eAAAAAASUVORK5CYII=)  
**Hardware files in this repo**  
All physical design files (PCBs and 3D-printable parts) live under [/hardware/:](./hardware/ "./hardware/")  
hardware/  
 ├── oled-adapter/     Gerber files for the optional ESPLeafSOC OLED Adapter PCB  
 └── case/             3D-printable housing/case STL files  
   
Full parts list, including the OLED adapter's connectors, is in [BOM.md.](./hardware/BOM.md "./hardware/BOM.md")  
The case STL files are being redesigned to suit the T-CAN485 board and the OLED adapter — check this folder for the latest version rather than relying on a fixed file name, as it may change between releases.  
Assembly:  
The Lilygo:  
For the OBD cable, I purchased an OBD accessory plug online, and used 4 core alarm cable to wire it to the Lilygo module. The T-Can485 module is mounted into the 3d printed housing after the OBD cable has been threaded into the side of the housing and connected to each end of the module as per the photo. The display adaptor board is plugged into the Lilygo header. (you will need to solder the header into the PCB).   
The Display:  
The Display module is directly soldered to a 7 or 8 core IDC ribbon cable with the Gnd pin to the stripe wire for pin 1. There isn’t any room in the eyebrow dash display for a connector. The ribbon cable should be cut to between 60cm and 1 meter to allow threading behind the dash and down to the Lilygo module.   
Mount the display module to the eyebrow display directly over the tree logo using double sided automotive mounting tape. In the case of the OLED display, this is fitted to the 3d printed frame and the frame is attached to the display surface. The masking escutcheon and cover is then trimmed to allow the display to fit and the cable exit with a slot.   
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANElEQVR4nO3OQQmAABRAsSdYxKY/jMFMIZ7ECt5E2BJsmZmt2gMA4C+Otbqr8+sJAACvXQ85QgYXd/O+eQAAAABJRU5ErkJggg==)  
**Credits**  
- [**Paul Kennett** — original project, hardware design, and years of refinement on the Arduino Nano platform. This project wouldn't exist without his work.](https://github.com/PaulKennett/LeafSOCdisplay "https://github.com/PaulKennett/LeafSOCdisplay")  
- [**dalathegreat** — extensive open-source documentation of Nissan Leaf CAN bus messages, which made the Battery State of Health decode possible without needing a second CAN bus.](https://github.com/dalathegreat/leaf_can_bus_messages "https://github.com/dalathegreat/leaf_can_bus_messages")  
- **Claude (Anthropic)** — ESP32 refactor, code architecture, and web portal development assistance.  
- **Ray (Mozzie-AU)** — hardware build, testing, and project direction for this fork.  
![](data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAnEAAAACCAYAAAA3pIp+AAAABmJLR0QA/wD/AP+gvaeTAAAACXBIWXMAAA7EAAAOxAGVKw4bAAAANUlEQVR4nO3OQQmAABRAsSd40A5GMORPYEt7WMGbCFuCLTNzVFcAAPzFvVZbdX49AQDgtf0BSrIDUgOg4eAAAAAASUVORK5CYII=)  
**License**  
Same license terms as the original [LeafSOCdisplay project.](https://github.com/PaulKennett/LeafSOCdisplay "https://github.com/PaulKennett/LeafSOCdisplay")  
