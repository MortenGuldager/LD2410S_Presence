// LD2410S_Presence — LD2410S per-gate adaptive presence detection.
//
// This is the portable core extracted from the radar-test demo firmware: the
// LD2410S UART protocol, the radar's own auto-threshold calibration, standard-
// mode per-gate-energy frame parsing, and the continuous MCU-side adaptive
// per-gate baseline algorithm ("auto-calibration") that turns the raw radar into
// a calibration-free PIR replacement. NVS persistence of the learned floors +
// armed mask is included (ESP32 Preferences) so commissioning survives reboot/OTA.
//
// There is NO networking here. The host application owns transport: poll
// present()/snapshot() and push it however it likes (HTTP on the WeAct C3 demo,
// the Sequans cellular stack on the Walter target). All log output is routed to a
// caller-supplied sink so the library never assumes a serving mechanism.
//
// Typical use:
//   LD2410S_Presence radar;
//   void setup() {
//     radar.setLogger([](const char* l){ Serial.println(l); });
//     radar.begin(Serial1, /*rx*/5, /*tx*/4, /*ot2*/10);   // pins are board-specific
//   }
//   void loop() {
//     radar.loop();                    // non-blocking: parse + algorithm + watchdog
//     if (radar.present()) { /* drive LED / send uplink */ }
//   }

#pragma once
#include <Arduino.h>
#include <Preferences.h>

// All per-install / runtime-tunable knobs, with the demo's validated defaults.
// (Protocol framing, the van-occupancy radar config and NVS layout are NOT here —
// they are structural constants inside the .cpp.) See the long-form rationale in
// LD2410S_Presence.cpp next to each field's use.
struct LD2410S_Tuning {
  uint16_t maxValidCm   = 280;     // reject state/dist detections beyond this (legacy arm)
  uint8_t  enterFrames  = 3;       // consecutive valid frames to assert present (debounced path)
  uint8_t  multiGateFast = 2;      // >= this many ARMED gates crossing in ONE frame => assert now
  uint32_t leaveMs      = 500;     // hold present this long after the last valid hit
  uint32_t nearEnergyHit = 8000;   // near-gate (g2-4) energy that also counts as a valid hit (legacy arm)

  uint8_t  gateLo = 2;             // DEFAULT armed-set start (cold boot, no NVS); tracking runs on all 16
  uint8_t  gateHi = 8;             // DEFAULT armed-set end

  float    adaptK     = 6.0f;      // fire margin in floor-jitter units (fleet-wide specificity knob)
  float    adaptGuard = 1500.0f;   // absolute floor on the margin (gates whose jitter ~= 0)
  float    tauRise    = 1800.0f;   // s, baseline rising sub-threshold (slow; slow-intruder guard)
  float    tauFall    = 120.0f;    // s, baseline falling (fast; safe sensitivity recovery)
  float    tauFire    = 7200.0f;   // s, baseline rising while a gate fires (slow demote of parked machines)
  float    tauNoise   = 1800.0f;   // s, floor-jitter EMA (slow; updated only when not firing)
  float    tauFast    = 10.0f;     // s, warmup seeding time constant
  uint32_t warmupMs   = 120000;    // post-settle: seed fast + suppress firing (auto-commission)

  uint32_t gateEnergyMax = 100000; // any gate above this => whole frame is corrupt, drop its energies
  uint32_t settleMs      = 10000;  // suppress reporting after boot / re-init while the radar settles
  uint32_t watchdogMs    = 5000;   // no well-formed frame for this long => re-init the radar

  bool     adaptAuthoritative = true;  // true: adaptive arm IS the decision; false: legacy state/dist+near-energy arm
};

// A complete radar-side reading for telemetry. Carries ONLY radar-derived values;
// host fields (temperature, RSSI, heap, uptime, firmware id) are added by the app
// when it serializes. snapshot() fills this and optionally resets the window.
struct LD2410S_Snapshot {
  bool     present;                 // the MCU-side filtered presence decision
  uint8_t  state;                   // raw radar state (0 none / 1 stationary / 2 moving / 3 both)
  uint16_t distCm;                  // raw radar distance
  int      ot2;                     // raw OT2 presence pin

  bool     anySince;                // raw OT2/state asserted anywhere in the window
  uint16_t maxDistSince;            // max raw distance over the window
  uint32_t eventsSince;             // raw OT2/state transitions counted in the window

  bool     filtSince;               // filtered presence true anywhere in the window
  uint16_t filtDistSince;           // max distance while filtered-present in the window
  uint32_t resets;                  // radar watchdog re-inits since boot

  uint16_t framesSince;             // well-formed sane frames in the window
  uint16_t droppedSince;            // insane frames dropped (gateEnergyMax) in the window

  bool     adaptPresent;            // debounced adaptive-arm presence (parallel to present)
  bool     adaptSince;              // adaptive presence true anywhere in the window
  int      adaptGate;              // gate that last drove the adaptive hit (-1 = none)
  bool     adaptWarm;               // adaptive warmup/commission window still active
  int      adaptActiveMask;         // bit i set => gate i is ARMED for the decision

  uint32_t gateMax[16];             // per-gate energy envelope over the window (sane frames)
  uint32_t gateMean[16];            // per-gate mean (sum/frames)
  uint32_t gateMin[16];             // per-gate min
  long     baseline[16];            // per-gate learned floor (rounded)
  long     adaptThr[16];            // per-gate current fire threshold (rounded)
};

class LD2410S_Presence {
public:
  typedef void (*LogSink)(const char* line);
  typedef void (*PresenceCb)(bool present);

  // Bind the radar UART + pins and run the boot sequence (radar config, standard
  // output mode, NVS restore, settle/warmup arming). Pass a HardwareSerial the
  // host has not begun — LD2410S_Presence drives begin()/end() on it itself (it must,
  // for watchdog re-init). Pins are board-specific (C3 demo: 5/4/10).
  void begin(HardwareSerial& uart, int rxPin, int txPin, int ot2Pin,
             const LD2410S_Tuning& cfg = LD2410S_Tuning());

  void setLogger(LogSink sink) { _log = sink; }            // optional; default: silent
  void onPresenceChange(PresenceCb cb) { _presenceCb = cb; } // optional edge callback

  void loop();                      // call every iteration; non-blocking

  // --- state accessors ---
  bool     present()    const { return _filtPresent; }
  uint8_t  state()      const { return _curState; }
  uint16_t distanceCm() const { return _curDist; }
  int      ot2()        const { return _curOt2; }
  bool     settled()    const { return (int32_t)(_settleUntilMs - millis()) <= 0; }

  // --- telemetry ---
  void snapshot(LD2410S_Snapshot& out, bool resetWindow);

  // --- control surface (host HTTP/command handlers call these) ---
  bool startCalibration(uint16_t factor, uint16_t retention, uint16_t secs);
  bool calibrating() const { return _calRunning; }

  uint16_t armedMask() const;
  bool     restored()  const { return _adaptRestored; }
  bool     setArmedMask(uint16_t mask);          // set armed bitmask + persist; returns true (changed)
  bool     setArmedRange(int lo, int hi);        // arm contiguous [lo,hi] + persist; returns true
  void     gateInfo(int g, bool& armed, long& base, long& thr) const;

  void        setTuning(const LD2410S_Tuning& cfg) { _cfg = cfg; }
  LD2410S_Tuning tuning() const { return _cfg; }

  void saveState();                 // persist learned floors + armed mask to NVS
  bool loadState();                 // restore from NVS; true only if compatible+complete

private:
  // --- radar UART protocol ---
  void sendCmd(uint16_t cmd, const uint8_t* val, uint16_t vlen);
  int  readAck(uint16_t cmd, uint8_t* out, int outMax, uint32_t timeoutMs);
  bool configureRadar();
  bool setOutputMode(bool standard);
  void reinitRadar();
  void pollCalibration();
  void log_(const char* fmt, ...);

  LD2410S_Tuning      _cfg;
  HardwareSerial*  _uart = nullptr;
  int              _rxPin = -1, _txPin = -1, _ot2Pin = -1;
  LogSink          _log = nullptr;
  PresenceCb       _presenceCb = nullptr;

  // instantaneous + since-window aggregate
  uint8_t  _curState = 0;
  uint16_t _curDist  = 0;
  int      _curOt2   = 0;
  bool     _aggAny       = false;
  uint16_t _aggMaxDist   = 0;
  uint32_t _aggEvents    = 0;
  uint32_t _gateMax[16]  = {0};
  uint32_t _gateSum[16]  = {0};
  uint32_t _gateMin[16];
  uint16_t _frameCount   = 0;
  uint16_t _droppedCount = 0;

  // legacy MCU-side presence layer
  bool     _filtPresent  = false;
  uint8_t  _hitStreak    = 0;
  uint32_t _lastValidMs  = 0;
  bool     _filtSince    = false;
  uint16_t _aggFiltMaxDist = 0;

  // adaptive per-gate baseline
  float    _gateBase[16];
  float    _gateNoise[16];
  bool     _gateActive[16];
  bool     _adaptSeeded  = false;
  uint32_t _adaptWarmUntilMs = 0;
  uint32_t _lastAdaptMs  = 0;
  bool     _adaptPresent = false;
  uint8_t  _adaptStreak  = 0;
  uint32_t _adaptLastHitMs = 0;
  int8_t   _adaptGate    = -1;
  bool     _adaptSince   = false;

  // NVS persistence
  Preferences _prefs;
  bool     _adaptRestored = false;
  uint32_t _lastSaveMs   = 0;

  // watchdog
  uint32_t _lastFrameMs  = 0;
  uint32_t _radarResets  = 0;

  // settle gate
  uint32_t _settleUntilMs = 0;

  // auto-threshold calibration
  bool     _calRunning   = false;
  uint32_t _calStartMs   = 0;
  uint16_t _calScanSecs  = 0;
  uint16_t _calLastPct   = 0xFFFF;
  int      _calRawN      = 0;
  int      _calRawLen    = 0;
  char     _calRawBuf[72];

  // parser carry-over state (were function-static in the monolith)
  uint8_t  _fb[96];      int _fn = 0;          // standard-mode frame assembler
  uint8_t  _calB[13];    int _calFill = 0;     // calibration progress-frame assembler
  int      _lastOt2 = -1; uint8_t _lastState = 255;  // transition logging
  bool     _warmWasOn = true;                  // detect warmup->done edge (NVS save)
  bool     _settleCleared = false;             // detect settle-end edge (window clear)
};
