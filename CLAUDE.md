# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

ESP32-S3-SuperMini + 3DMIC-291 three-mic array + **MS60-1211S80M 60GHz mmWave radar** + 1-channel PWM servo. Goal: combine the existing acoustic sound-source localization (DOA + servo tracking) with the radar's multi-target motion sensing — 声源定位与多目标运动状态探测.

**Current status: SuperMini milestone closed at `v0.3.0-supermini-final` (2026-10-26, earlier tags `v0.1.0-radar-fusion` / `v0.2.0-visualizer`). CAM+EPD phase 2026-10-27: M1 board migration done except 3DMic (radar/WiFi/MQTT/servo/16MB flash verified; this board is greywolf 小灰灰's neck, `arthur139/greywolf` tree, DHCP+mDNS `anban-neck-greywolf.local`, device 3B61AI, MQTT identity guard vs wrong-creds flashes). **M2+M3 EPD COMPLETE: the neck displays the lunar calendar** (render stack ported from ArtInk58: u8g2 fonts + lunar calc; daily re-render at date rollover; bench tri-color card via REST `/api/epd/test`; diagnostics `/api/epd/{wiring,recover,status,sweep}`). Hardware: 4.2" panel + the ArtInk58 driver board (v1.4/v1.5, 6 signals: SCK/DIN/DC/BUSY/CS/RST on 4/5/6/7/15/16, no BS wire, VCI 3.3V). The ORIGINAL GYSDISPLAY adapter died from the 5V overvolt (panel was never dead — see wiring lessons); ArtInk58's timing (15 s busy-assert window, 120 s refresh cap) was the missing piece. Dual-panel drivers live in epd.c (4.2 SSD1683 default, EPD_PANEL_5IN83 for 5.83 UC8179). Known polish: calendar render+refresh ≈ 147 s (tri-color full refresh + generous engage window); mDNS occasionally flaky while IP stays reachable. 3DMic array-side socket contact fault (M0/M2 link dead, press-reproduced) parked — solder pending, then sound-tracking regression.** **Fourth neck provisioned 2026-11-04: anan (安安) — the AnBan project's first full-function robot (docs/75 persona), new GOOUUU board + 5.83" tri-color, `arthur139_anan_neck` / `arthur139/anan` tree / `anban-neck-anan.local` / device MENGOR — now the ACTIVE creds block and the current bench board (greywolf's board is shelved with its last 4.2 flash). Bench verified: WiFi/MQTT/servo/radar (a SECOND radar module — the first died silent, suspected TX-TX-contestion UART damage during a wiring mixup; always verify TX/RX before powering) / 3DMIC functional-but-marginal (3-mic 54%, socket contact). **PSRAM enabled 2026-11-04** (sdkconfig.defaults: octal 80MHz + USE_MALLOC): without it the 5.83 dual framebuffers (2×38880B) drove internal heap min to 120 B (suspect behind mDNS flakiness + httpd stalls); heap now 8.4MB steady. **5.83 EPD NOT lit — parked (evening update below: neck now runs a 4.2")**: panel is a HINK-E0583A01 (Hanshow ESL-tag salvage, GD7965, 648×480; ref wiki joshfornow/My-e-Paper-Wiki screens/583/BWR/HINK-E0583A01); on the ArtInk58 v1.4 driver board the data path is clean (an earlier adapter was the banding culprit) but the COG firmware's command sequence diverges from every standard reference (GoodDisplay/Waveshare/GxEPD2_583c_Z83 — aligned byte-for-byte across 8 calibration rounds); resume with Hanshow-original-sequence research. P2 code done pending panel: todo-table columns scale by width, month day-numbers 2x on large panels (sq 52 synced between epd_calendar.c and apply_month_decor). Provisioning steps: `tasks/neck-provisioning-sop.md`.** **2026-11-04 evening: anan's neck is now FULL-FUNCTIONAL on a newly bought 4.2" P420016-MF1-A (also ESL salvage) — variant `EPD_PANEL_42_V2` in board_config.h. Three measured truths vs every standard reference (driver ported from Admin-233/displayDrivers epd4in2b_V2, first-hand record xfox.fun/archives/1750): (1) SSD1683-style command set but BUSY polarity INVERTED (HIGH=busy) and NO 0x01, plus 0x21←0x80 0x80; (2) red plane on 0x26 is 0=red wire semantics — invert before send; (3) the COG never re-homes its write pointer after refreshes (0x24 does not reset the counter) — every frame must run a full panel_reinit() (reset+SWRESET+window) first, else the image lands wrap-shifted. Tri-color card verified perfect; calendar verified correct at boot and across re-renders.** **2026-12-14 docs/100 P0 shipped (firmware `2026121401`, third-party-reviewed plan at `../Hermes_ESP32_MQTT/docs/100`): fall false-positive root fixes + 3DMIC acoustic-impact observability. F-1 removed a cm/mm unit bug in the lying gate (`radar.c` used `mh_cm-150` as mm → -8) and unified the low-range lying threshold at `LYING_RANGE_MM=500`; F-2 fixed the `lying_suspect` payload field swap (it carried `range_mm=90/az_deg=0` → guardian turned the neck to 0° and photographed the wrong wall — pre-2026-12-14 KinCal lying rows have unreliable `range_band`/az) — now latches a normalized fall anchor az/range (reset on CLEAR) + trailing `duration_s`; F-3 dropped the R25-disproven `ang_std` OR entry from `qualify`; F-4 added `audio_impact.c/.h` — raw pre-emphasis PCM scan over the full 2400-sample DMA window (the DOA path's 0.97 pre-emphasis kills 50–300 Hz thuds, 1024-sample truncation drops 57% of audio, and the 3-frame median erases transient TDOA), 10 s 200-slot ring, asymmetric-EMA noise floor, ≤300 ms transient pulse detection with single-frame raw 3-mic DOA matched ±60° against radar az, servo/session masking; `fall_suspect`/`lying_suspect` carry trailing `aud_imp_db/aud_crest/aud_ago_ms/aud_az/aud_match/aud_speech/aud_sess` (MQTT payload 224→384 B). P0 is observe-only — audio never gates an alert. Companion guardian `r100` (G-1 lying↔prior-`suppress_no_person` suppression with intervening guard, G-2 async Burst-3 second-frame VLM retry / 28 s budget, G-3 audio fields to ledgers). greywolf + anan OTA'd to `2026121401` the same day.** **2026-12-14: fifth neck — redwolf (红太狼) re-boarded (SuperMini retired): new GOOUUU S3-CAM, NEW device ID `X6FTYO` (user decision — old `4T1VMF` not reused), identity injected via `/api/identity_config` (`arthur139_redwolf_neck` / `arthur139/redwolf` / `epd_panel=1`), DHCP+mDNS `anban-neck-redwolf.local` (.130); broker `redwolf_neck` ACL upgraded from the 09-08 single write-only line to the 10-line anan-style block. **Tenant note (user decision 2026-12-14, option A2 executed same day): redwolf belongs to a DIFFERENT KinCal tenant — family `user01family` (owner `user01@kincal.cn`), MQTT prefix migrated to `user01family/redwolf`, broker user `user01family_redwolf_neck` (10-line neck ACL), guardian `households.yml` has a minimal `user01family` household (role neck / screen off / mount_height desk / no notify — so fall alerts stay log-only until the deployment height is configured). The neck's NVS identity carries the new prefix (the `mqtt_creds.h` INACTIVE block is just a backup). The old `arthur139/redwolf` tree is retired (its broker user/ACL kept, cleanup pending). Onboarding lesson: a KinCal household without the matching guardian household renders `unknown family` on the settings page — create both.** Bench: servo/3DMIC/radar 16/16/4.2" P420016-MF1-A24 on the v1.4 driver board (3Ω) all live. EXB expansion-board assembly pitfalls (now in the SOP): the board has TWO core-board sockets — a 1-pin-offset insert into P3/P4 kills servo+3DMIC and the USBC1 port won't enumerate; jumper caps P7/P8 sit on GPIO1/GPIO2 and must be removed (3DMIC CLK1/DAT1); v1.4 driver board `CS1→GPIO15 / RST→GPIO16` swapped = `busy_pullup=0` + `UPDATE_ENGAGED=0`; FPC contacts forward (flipped mirrors GND onto BUSY → `busy_idle=0`).** **2026-12-18: sixth neck in bring-up — doctor (博士), new GOOUUU board, tenant `user01family` (same household as redwolf; broker user will be `user01family_doctor_neck`), on the **first 7.5" panel**: FPC `HINK-E075A07-A0`, 880×528 B/W/R, **SSD1677** (GoodDisplay GDEH075Z90 class; ESPHome lists this exact FPC), ArtInk58 v1.5 driver board. The firmware now carries THREE runtime panels — `epd_geom.c` table 1=4.2 / 2=5.83 / **3=7.5**, `EPD_BUF_MAX` 38880→58080 (no static users; framebuffers are `heap_caps_malloc(epd_buf_size())`), inject with `"epd_panel":3` (`rest_api.c` + `identity.c` accept 3). The `epd.c` `_75` group is a port of the GoodDisplay A32-GDEH075Z90R demo (ESP32 port: palaniraja gist ad95c518, lit on this very FPC; `GxEPD2_750c_Z90` runs the same sequence): STOCK SSD16xx init (0x01 MUX 527 / 0x0C soft-start / 0x46+0x47 OTP auto-load / init-time 0x22←0xB1 waveform load), BUSY HIGH=busy like the 4.2", planes 0x24/0x26 with the STOCK red polarity (**wire 1=red** — the demo's clean frame writes 0x00 to 0x26; the 4.2" COG's inverted wire does NOT apply), update 0x22←0xF7+0x20 with the two-phase wait, per-frame reinit, sleep 0x10←0x01. Build 0x17dce0 (50% free). **First light pending** (board USB would not enumerate at time of writing). If it comes up wrong: red plane swapped ⇒ send `~red` on 0x26; image vertically flipped ⇒ 0x45 window 0→527 + 0x11←0x00. This panel is the first real-hardware execution of the `large` layout branch (`epd_height()>=400`, written for 648×480, never lit) — expect calendar/todo/weather/dash polish at 880×528. `mqtt_creds.h` ACTIVE block is now a doctor PAIRING PLACEHOLDER (user/pass/expect are dummies): an empty-NVS board derives its mDNS name from the compile-time prefix (`wifi.c mdns_start`), so leaving anan ACTIVE would have made the new board impersonate `anban-neck-anan.local` on the LAN (11-21⑥ 实案). **Flip anan back to ACTIVE before any anan build.** Cloud side still two-tier (guardian `display_panel: anban42|anban58`, KinCal device types) — add the third tier after first light.** The mic-array + servo + REST-API stack was imported from the base project's working tree into `main/`; this project added: `radar.c` (5Hz 0x30 poll driver with offline auto-recovery + baud self-heal, stillness alarm, **fall-suspect detector** — bimodal range-oscillation signature, see protocol notes §11, and the config-request mailbox), `fusion.c` (sound↔target association + the optional association gate that blocks robot-speaker capture), `events.c` (scene-event ring), tracking sub-modes + OOR policy in `mode_manager`/`tracker`, the embedded visualization page (`main/index.html` served at `/`, EMBED_FILES — PPI scope, controls, radar config panel, experimental multi-target tracking, lying-posture badge), and REST endpoints (`/api/events`, `/api/radar(+/reset)`, extended `/api/status` + `/api/mode`). Pending: T9 regression, T10 24h soak, T5 physical OOR test, bed-zone suppression for bedside fall deployment (protocol notes §11 — lying-on-bed and lying-on-floor range clusters overlap). Read `ArthurReadMe.md` (requirements) first, then `tasks/prd-radar-audio-fusion.md` (PRD), `tasks/radar-protocol-notes.md` (measured facts and detector constants) and `tasks/visualizer-design.md` (page design).

**Bench workflow**: `tools/capture.py [秒] [正则]` — countdown banner + per-second timer + regex-filtered live tail over the USB serial; full log lands in `/tmp/capture_last.log`. Synchronized captures (user acts while the tool runs) are the standard way to validate detector changes.

**Cross-repo project**: 雷达人感触发免唤醒词对话（presence-triggered wake）→ single source of truth at `../Hermes_ESP32_MQTT/docs/48-radar-presence-trigger.md`. **This repo owns Tier 1** (MQTT publisher + Zone presence state machine on the radar neck; deployed robots: heizai (黑崽) IP .113, greywolf (小灰灰) neck board shelved 2026-11-04; **this repo's CAM bench board is anan (安安)'s neck, provisioned 2026-11-04 — the 4th neck, first with a 5.83" panel** (`arthur139_anan_neck`, write-only `arthur139/anan/neck/#` + cfg_set/display/status channels, DHCP+mDNS `anban-neck-anan.local` — currently the ACTIVE creds block); **2026-12-14: redwolf (红太狼) is the 5th neck — new GOOUUU board, device `X6FTYO`, `anban-neck-redwolf.local`, identity in NVS (no creds-block flip needed; `mqtt_creds.h` still holds the inactive 09-08 redwolf block with the same broker user)**; per-robot identity switches live in the gitignored `main/wifi_creds.h` + `main/mqtt_creds.h` ACTIVE/INACTIVE blocks; wifi_creds.h is dual-slot — slot 0 home+static IP, slot 1 phone-hotspot+DHCP with failover rotation, design/tuning/test record in `tasks/wifi-dual-network.md`). Update that doc's §12/§15 after each task.

## Base project (source of existing code)

The inherited stack comes from `~/PycharmProjects/ESP32_S3_CAM_Mic3_PMW1` (GitHub: `art-jin/ESP32_S3_CAM_Mic3_PMW1`), copied here as a fresh repo (no shared git history). The import captured the base project's **uncommitted v2.6 working-tree state**: `BOARD_ESP32_S3_SUPERMINI` + `SERVO_MODEL_MG90S_DIRECT_DRIVE` already enabled in `main/board_config.h`, and the EPD scaffold files removed.

**`CLAUDE_BASE.md`** (frozen copy of the base project's CLAUDE.md, v2.6; local-only, gitignored — the equivalent lives in the upstream repo on GitHub) is the authoritative doc for the inherited stack: DOA pipeline (GCC-PHAT, sextant calibration, sign conventions), tracker (feed-forward, boot grace period), servo driver, REST API, evlog/coredump diagnostics, build/flash procedure, and the 9 documented pitfalls. Do not duplicate that content here; read it before touching inherited code. If the base project evolves further upstream, diff against the sibling directory.

Relevant base-project config for this build (already supported there via compile-time switches in `main/board_config.h`):
- `BOARD_ESP32_S3_SUPERMINI` — this project's board
- `SERVO_MODEL_*` — servo selection (board and servo are orthogonal switches)
- `MIC_ARRAY_MOUNTED_ON_SERVO` — array-rotating vs fixed-array tracker math

## Hardware wiring

Radar ↔ ESP32-S3-SuperMini (from `ArthurReadMe.md`):

| Radar pin | ESP32-S3 GPIO | Role |
|---|---|---|
| OUT1 | GPIO 11 | radar digital output |
| RX | GPIO 8 | ESP32 TX → radar RX (UART) |
| TX | GPIO 9 | radar TX → ESP32 RX (UART) |

Mic array / servo / LED GPIO map for SuperMini (from base project's CLAUDE.md; no conflicts with radar pins 8/9/11): CLK0=3, DAT0=4, CLK1=5, DAT1=6, servo=7, LED=48.

Bench wire colors (recorded 2026-10-19 re-wiring, TX/RX corrected same day after silent-radar debug): 3DMIC — CLK0/GPIO3=green, DAT0/GPIO4=blue, CLK1/GPIO5=purple, DAT1/GPIO6=gray, 3V3=red, GND=brown; servo signal (GPIO7)=orange/yellow. Radar — VCC=red, GND=black (both connectors), TX→GPIO9=white, RX→GPIO8=gray, OUT→GPIO10=orange/yellow (unused by firmware; docs table says GPIO11). Colors repeat across harnesses: gray = DAT1 & radar RX; orange/yellow = servo & radar OUT.

**CAM-phase bench wiring (GOOUUU ESP32-S3-CAM, recorded 2026-10-26, supersedes the above for the CAM bench)** — prerequisites: camera FPC **detached** (EPD + radar pins sit in the camera zone 4–18), TF slot **never loaded** (servo GPIO38 shares the SD_CMD net with a 10K pull-up, base-project-proven). **EPD lessons (2026-10-27, panel died — see status): VCI must be 3.3V (adapter has its own LDO; 5V overvolts the panel — a 5V render worked once, then the panel wedged permanently, BUSY pinned LOW, survives all resets/power cycles); never hot-switch VCI voltage; FPC contacts face the adapter's latch side (a reversed FPC mirrors the pinout — GND lands on the BUSY/BS wires and the panel goes silent).**

| Signal (harness color) | GPIO | Note |
|---|---|---|
| Mic CLK0 (blue) | 41 | |
| Mic DAT0 (green) | 42 | |
| Mic CLK1 (yellow) | 2 | |
| Mic DAT1 (orange) | 1 | |
| Servo | 38 | SD_CMD net; TF card forbidden |
| Radar TX (orange) → ESP RX | 9 | same as SuperMini RAD_RX_GPIO |
| Radar RX (yellow) ← ESP TX | 10 | was GPIO8 on SuperMini |
| EPD SCK (brown) | 4 | camera zone |
| EPD SDO/DIN (black) | 5 | camera zone |
| EPD D/C (white) | 6 | camera zone |
| EPD BUSY (gray) | 7 | camera zone |
| EPD CS (green) | 15 | camera zone |
| EPD RES (blue) | 16 | camera zone |
| EPD BS (purple) | 17 | camera zone |

Radar OUT1 stays unwired. Strapping pins (0/45/46) and the octal-PSRAM risk zone (35–37) stay unused; onboard LED is dropped (48 freed). Firmware deltas vs the SuperMini block: `RAD_TX_GPIO` 8→10, `RAD_RX_GPIO` stays 9, mic pins per table, LED disabled.

**SuperMini pitfalls** (details in base CLAUDE.md):
- Silkscreen numbers are offset +2 from actual GPIO numbers (silkscreen "N" = GPIO N+2)
- Servo GND must be common-grounded with 3DMIC GND and the board, or PWM has no return path

## Radar module (MS60-1211S80M)

Vendor: 深圳觅感科技 (MoreSense); SoC: AT6010 (AIR Touch 隔空科技). 1T2R FMCW at 60GHz, 12.0×11.0×2.0 mm, 3.0–5.5 V, ~80 mA average.

Capabilities (product manual §1.2): multi-target motion detection outputting per-target distance / velocity / angle; micro-motion (breathing) presence detection for stationary people; multi-target localization with target IDs.

### Reference documents (`reference/`)

- `产品手册.pdf` — product manual: specs, dimensions, pin definitions, output parameters, installation (horizontal / tilted / ceiling), app notes
- `雷达通信协议.pdf` — AT6010 HCI protocol: frame formats, all commands (basic, radar config, ULP, active reporting, debug), UART/IIC interfaces

Both PDFs are text-based Chinese; extract with `pdftotext` (available on this machine).

### Protocol essentials (from 雷达通信协议.pdf)

- UART: **115200 8N1 measured** (2026-09-02 Phase 0 — the AT6010 doc's 921600 default does NOT apply to this module's MoreSense firmware); IIC also available (§4.2)
- Host→radar frame: `Head 0x58` + payload (CMD Group 3 bits + CMD 5 bits, Parameter Length, params) + `Check Code` = **u16 little-endian sum** of all preceding bytes
- Key command groups: 3.1 basic (reset, version, save settings), 3.2 radar config (motion/micro-motion/breath detection distances & sensitivities), 3.4 active reporting — **NOT functional on this firmware** (never streams; poll command 3.2.6/0x30 instead)
- Active report TYPE=0 struct = same `fmcw_det_info_t` returned by the 0x30 poll: `is_detected`, `det_result` (0x04 运动 / 0x10 呼吸 / 0 = no target), `range_val` (u16, mm), `angle_val` (s16, 1° units), `velo_val` (s16, always 0), `rb_conf` (u8, 0–16; **range_val may be wrong when < 12**)
- Report types also exist for altimeter, occupancy, motion-presence, breath/heart-rate, and zone detection (3.4.1–3.4.6)

The radar's range+angle output is the intended fusion input for the mic-array DOA (radar gives coarse azimuth + range + motion state for ONE aggregated target via 5 Hz polling of command 0x30; the 3-mic array gives precise azimuth for the sounding source). Phase 0 measured findings live in `tasks/radar-protocol-notes.md`; the radar probe firmware (compile-time `RADAR_PROBE_MODE` in `main/radar_probe.c`) replaces normal startup for protocol sniffing.

## Toolchain & build (inherited from base project)

ESP-IDF v6.0.1 at `/Users/arthurjin/.espressif/v6.0.1/esp-idf`; target `esp32s3`; CMake + Ninja.

```bash
. /Users/arthurjin/.espressif/v6.0.1/esp-idf/export.sh   # before any idf.py command
idf.py build
idf.py -p <port> flash
idf.py -p <port> monitor    # Ctrl-] to exit
idf.py -p <port> coredump-info   # panic backtrace after reboot
```

Verify the serial port for this SuperMini board before flashing (the base project's S3-CAM used `/dev/cu.usbmodem21201`; SuperMini enumerates on native USB-CDC and the name will differ — check `ls /dev/cu.usbmodem*`).

## GitHub delivery

Published at `art-jin/ESP32_S3_CAM_Mic3_RD60_PMW1` (public, `main`). Pushes go through a local proxy at 127.0.0.1:7001 — when it is down, direct pushes fail; wait for the user to bring it up (the user manages it) rather than reconfiguring git.
