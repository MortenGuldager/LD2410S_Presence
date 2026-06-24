# LD2410S_Presence

Portable presence detection for the **HLK-LD2410S** 24 GHz radar — a calibration-free
PIR replacement. It owns the radar UART protocol, the radar's own auto-threshold
calibration, standard-mode per-gate-energy frame parsing, and a continuous MCU-side
**adaptive per-gate baseline algorithm**: every range gate learns its own empty-scene
floor and fires relative to it, so one firmware fits non-identical units and varied
mounts with no per-install step. The learned floors + armed-gate mask persist to NVS
(survives reboot and OTA).

**There is no networking here.** The host application owns transport and presentation:
poll `present()` / `snapshot()` and push it however it likes. On the WeAct ESP32-C3
demo that is WiFi + HTTP; on the Walter (ESP32-S3 + Sequans) product it is the cellular
stack — the library is identical on both.

## Install (PlatformIO)

```ini
lib_deps = https://github.com/MortenGuldager/LD2410S_Presence.git#v0.1.0
```

During local development the library also works as a `lib/LD2410S_Presence/` folder via
PlatformIO's library auto-discovery (no `lib_deps` entry needed).

Requires the `arduino` framework on `espressif32` (uses `HardwareSerial` + `Preferences`).

## Quick start

```cpp
#include <LD2410S_Presence.h>
LD2410S_Presence radar;

void setup() {
  Serial.begin(115200);
  radar.setLogger([](const char* l){ Serial.println(l); });   // optional
  radar.begin(Serial1, /*rx*/5, /*tx*/4, /*ot2*/10);          // pins are board-specific
}

void loop() {
  radar.loop();                       // non-blocking: parse + algorithm + watchdog
  if (radar.present()) { /* drive an LED, queue an uplink, ... */ }
}
```

`begin()` drives `HardwareSerial::begin()/end()` itself (it must, for watchdog
re-init) — pass a port the host has **not** already begun.

## Integrating into a product (e.g. Walter)

The library carries only radar-derived values; the host adds its own fields and
serializes however it wants. `snapshot()` resets the since-last-report window when asked:

```cpp
LD2410S_Snapshot s;
radar.snapshot(s, /*resetWindow*/ true);
// s.present, s.state, s.distCm, s.gateMax[16], s.baseline[16], s.adaptThr[16], ...
// build your own payload (JSON / CBOR / binary) and send it over the modem.
```

Control surface for a remote command channel:

- `armedMask()` / `setArmedMask()` / `setArmedRange(lo,hi)` — which gates drive the
  decision (persisted to NVS immediately)
- `startCalibration(factor, retention, secs)` / `calibrating()` — the radar's own scan
- `setTuning()` / `tuning()` — runtime `LD2410S_Tuning` (K, guard, taus, frame counts …)
- `saveState()` / `loadState()` — NVS persistence (called automatically; expose for an
  explicit "save before reboot")
- `onPresenceChange(cb)` — edge callback when the filtered decision flips

## Tuning

`LD2410S_Tuning` (passed to `begin()` or `setTuning()`) holds every per-install knob with
validated defaults. The single fleet-wide specificity knob is `adaptK` (fire margin in
floor-jitter units). The adaptation is asymmetric by design — slow rise, fast fall,
slow-while-firing — see the comments in `LD2410S_Presence.cpp`.

## License

MIT — see `LICENSE`.
