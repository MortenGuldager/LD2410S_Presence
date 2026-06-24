// LD2410S_Presence implementation. See LD2410S_Presence.h for the public contract.
//
// This is a near-mechanical extraction of the radar + adaptive-baseline core from
// the radar-test demo's main.cpp; the long-form design rationale lives in the
// comments below (they are the accumulated tuning knowledge — kept verbatim).

#include "LD2410S_Presence.h"
#include <stdarg.h>

// ---- LD2410S config-frame framing (structural — not user-tunable) ----------
static const uint8_t HDR[4]  = {0xFD, 0xFC, 0xFB, 0xFA};
static const uint8_t TAIL[4] = {0x04, 0x03, 0x02, 0x01};

// Auto-threshold (cmd 0x0009) progress is reported in a DIFFERENT framing than
// both the config-ACK envelope and the data frame: a 13-byte report
// F4 F3 F2 F1 | len=0x0003 | 0x03 (type) | progress*100 (LE) | F8 F7 F6 F5.
static const uint16_t CMD_AUTO_THRESHOLD = 0x0009;
static const uint8_t  RPT_HDR[4]  = {0xF4, 0xF3, 0xF2, 0xF1};
static const uint8_t  RPT_TAIL[4] = {0xF8, 0xF7, 0xF6, 0xF5};

// Van-occupancy config: farthest_gate 8 (~2.8 m at ~0.35 m/gate — matches van
// cargo depth and keeps the radar from seeing through walls/ceiling into the rest
// of the building), nearest_gate 0, unmanned_delay 10 s (the hardware floor; we do
// our own hold in the MCU), Fast response (10), 8 Hz status (80).
struct ParamKV { uint16_t word; uint32_t value; };
static const ParamKV VAN_CONFIG[] = {
  {0x0005, 8}, {0x000A, 0}, {0x0006, 10}, {0x000B, 10}, {0x0002, 80},
};

// ---- NVS persistence layout (structural) -----------------------------------
static const char    *ADAPT_NVS_NS      = "radar";   // namespace
static const uint16_t ADAPT_NVS_VERSION = 1;         // bump on any persisted-state semantics change
static const uint32_t ADAPT_SAVE_MS     = 1800000;   // periodic save cadence (~30 min)

void LD2410S_Presence::log_(const char* fmt, ...) {
  if (!_log) return;
  char line[128];
  va_list ap; va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  _log(line);
}

// ---------------------------------------------------------------------------
void LD2410S_Presence::sendCmd(uint16_t cmd, const uint8_t *val, uint16_t vlen) {
  uint16_t len = 2 + vlen;
  _uart->write(HDR, 4);
  _uart->write((uint8_t)(len & 0xFF)); _uart->write((uint8_t)(len >> 8));
  _uart->write((uint8_t)(cmd & 0xFF)); _uart->write((uint8_t)(cmd >> 8));
  if (vlen) _uart->write(val, vlen);
  _uart->write(TAIL, 4); _uart->flush();
}

int LD2410S_Presence::readAck(uint16_t cmd, uint8_t *out, int outMax, uint32_t timeoutMs) {
  uint8_t buf[128]; int n = 0;
  uint32_t deadline = millis() + timeoutMs;
  uint16_t wantCmd = cmd | 0x0100;
  while ((int32_t)(deadline - millis()) > 0) {
    while (_uart->available() && n < (int)sizeof(buf)) buf[n++] = _uart->read();
    for (int s = 0; s + 6 <= n; s++) {
      if (memcmp(buf + s, HDR, 4) != 0) continue;
      uint16_t plen = buf[s + 4] | (buf[s + 5] << 8);
      int end = s + 6 + plen + 4;
      if (end > n) break;
      if (memcmp(buf + end - 4, TAIL, 4) != 0) continue;
      uint16_t ackCmd = buf[s + 6] | (buf[s + 7] << 8);
      if (ackCmd == wantCmd) {
        int payLen = plen - 2; if (payLen > outMax) payLen = outMax;
        if (payLen > 0) memcpy(out, buf + s + 8, payLen);
        return payLen;
      }
      memmove(buf, buf + end, n - end); n -= end; s = -1;
    }
    if (n > (int)sizeof(buf) - 8) { memmove(buf, buf + n - 8, 8); n = 8; }
    delay(2);
  }
  return -1;
}

bool LD2410S_Presence::configureRadar() {
  uint8_t pay[64];
  const uint8_t enableVal[2] = {0x01, 0x00};
  sendCmd(0x00FF, enableVal, 2);
  if (readAck(0x00FF, pay, sizeof(pay), 1000) < 0) {
    log_("[radar] enter config: NO ACK"); return false;
  }
  uint8_t body[sizeof(VAN_CONFIG) / sizeof(ParamKV) * 6]; int bi = 0;
  for (auto &kv : VAN_CONFIG) {
    body[bi++] = kv.word & 0xFF;  body[bi++] = kv.word >> 8;
    body[bi++] = kv.value & 0xFF; body[bi++] = (kv.value >> 8) & 0xFF;
    body[bi++] = (kv.value >> 16) & 0xFF; body[bi++] = (kv.value >> 24) & 0xFF;
  }
  sendCmd(0x0070, body, bi);
  int r = readAck(0x0070, pay, sizeof(pay), 1000);
  bool ok = (r >= 2 && (pay[0] | (pay[1] << 8)) == 0);
  sendCmd(0x00FE, nullptr, 0);
  readAck(0x00FE, pay, sizeof(pay), 1000);
  log_("[radar] van config applied: %s", ok ? "OK" : "FAILED");
  return ok;
}

// Switch report format. Standard mode (cmd 0x007A) makes the radar stream the
// 80-byte per-gate-energy frame (F4F3F2F1 .. F8F7F6F5); minimal mode returns to
// the single-distance frame. Wrapped in enable/exit-config like every command.
bool LD2410S_Presence::setOutputMode(bool standard) {
  uint8_t pay[64];
  const uint8_t enableVal[2] = {0x01, 0x00};
  sendCmd(0x00FF, enableVal, 2);
  if (readAck(0x00FF, pay, sizeof(pay), 1000) < 0) {
    log_("[radar] enter config (mode): NO ACK"); return false;
  }
  // PDF frame example (authoritative over its own table): standard = value
  // 00 00 01 00 00 00 (byte[2]=0x01), minimal = all zeros.
  uint8_t val[6] = {0, 0, (uint8_t)(standard ? 0x01 : 0x00), 0, 0, 0};
  sendCmd(0x007A, val, 6);
  int r = readAck(0x007A, pay, sizeof(pay), 1000);
  bool ok = (r >= 2 && (pay[0] | (pay[1] << 8)) == 0);
  sendCmd(0x00FE, nullptr, 0);
  readAck(0x00FE, pay, sizeof(pay), 1000);
  log_("[radar] output mode -> %s: %s", standard ? "STANDARD" : "minimal",
       ok ? "OK" : "FAILED");
  return ok;
}

// Watchdog recovery: the radar stopped streaming. Cycle the UART peripheral and
// re-run the boot config (with retries) to kick it back into standard mode. Can't
// power-cycle the radar, so this UART re-init is the only in-firmware lever.
void LD2410S_Presence::reinitRadar() {
  _radarResets++;
  log_("[radar] WATCHDOG: no frames for %lus, re-init #%lu",
       (unsigned long)(_cfg.watchdogMs / 1000), (unsigned long)_radarResets);
  _uart->end();
  delay(50);
  _uart->begin(115200, SERIAL_8N1, _rxPin, _txPin);
  delay(200);
  for (int attempt = 1; attempt <= 2; attempt++) {
    if (configureRadar()) break;
    delay(300);
  }
  for (int attempt = 1; attempt <= 3; attempt++) {   // restore standard output too
    while (_uart->available()) _uart->read();
    if (setOutputMode(true)) break;
    delay(300);
  }
  _lastFrameMs = millis();   // give it a fresh window before judging again
  _settleUntilMs = millis() + _cfg.settleMs;   // suppress reporting while the re-inited radar settles
}

// ---- auto-threshold calibration (cmd 0x0009) -------------------------------
// Kicks the radar's self-calibration: it watches the scene for `secs` seconds,
// measures the per-gate noise floor, and sets every gate's trigger threshold to
// (noise * factor) and hold threshold to (noise * retention). MUST run with the
// detection area EMPTY and STILL. Returns false if the radar won't enter config
// mode; otherwise flips calRunning and loop() drives it to completion.
bool LD2410S_Presence::startCalibration(uint16_t factor, uint16_t retention, uint16_t secs) {
  uint8_t pay[64];
  const uint8_t enableVal[2] = {0x01, 0x00};
  sendCmd(0x00FF, enableVal, 2);
  if (readAck(0x00FF, pay, sizeof(pay), 1000) < 0) {
    log_("[cal] enter config: NO ACK"); return false;
  }
  uint8_t val[6] = {
    (uint8_t)(factor & 0xFF),    (uint8_t)(factor >> 8),
    (uint8_t)(retention & 0xFF), (uint8_t)(retention >> 8),
    (uint8_t)(secs & 0xFF),      (uint8_t)(secs >> 8),
  };
  sendCmd(CMD_AUTO_THRESHOLD, val, 6);
  // Best-effort ack read: the real success signal is progress reaching 100%.
  int r = readAck(CMD_AUTO_THRESHOLD, pay, sizeof(pay), 1500);
  // Leave config mode so the radar streams the progress report format.
  sendCmd(0x00FE, nullptr, 0);
  readAck(0x00FE, pay, sizeof(pay), 1000);
  log_("[cal] start factor=%u retention=%u scan=%us (ack=%d) — keep area EMPTY+STILL",
       factor, retention, secs, r);
  _calRunning = true; _calStartMs = millis(); _calScanSecs = secs; _calLastPct = 0xFFFF;
  _calRawN = 0; _calRawLen = 0;
  return true;
}

// Called from loop() while calRunning: drains progress frames, logs each new
// percent, and on 100% (or a safety timeout) exits config mode and resumes
// normal detection with the freshly-written thresholds.
void LD2410S_Presence::pollCalibration() {
  while (_uart->available()) {
    uint8_t c = _uart->read();
    if (_calRawN < 24) {                            // one-shot raw sample -> log
      _calRawLen += snprintf(_calRawBuf + _calRawLen, sizeof(_calRawBuf) - _calRawLen, "%02X ", c);
      if (++_calRawN == 24) log_("[cal] raw: %s", _calRawBuf);
    }
    if (_calFill == 0 && c != RPT_HDR[0]) continue;
    _calB[_calFill++] = c;
    if (_calFill <= 4 && c != RPT_HDR[_calFill - 1]) {     // header byte mismatch -> resync
      if (c == RPT_HDR[0]) { _calB[0] = c; _calFill = 1; } else _calFill = 0;
      continue;
    }
    if (_calFill == 13) {
      _calFill = 0;
      if (memcmp(_calB + 9, RPT_TAIL, 4) == 0 && _calB[6] == 0x03) {
        uint16_t pct = (uint16_t)((_calB[7] | (_calB[8] << 8)) / 100);  // value is pct*100
        if (pct != _calLastPct) { _calLastPct = pct; log_("[cal] progress %u%%", pct); }
      }
    }
  }
  bool done    = (_calLastPct != 0xFFFF && _calLastPct >= 100);
  bool timeout = (millis() - _calStartMs > (uint32_t)(_calScanSecs + 90) * 1000);
  if (done || timeout) {
    uint8_t pay[32];
    sendCmd(0x00FE, nullptr, 0);                   // safety: force a known (non-config) state
    readAck(0x00FE, pay, sizeof(pay), 1000);
    if (done)
      log_("[cal] DONE 100%% — thresholds updated, resuming detection");
    else
      log_("[cal] TIMEOUT at %u%% — area not empty/still? resuming detection",
           _calLastPct == 0xFFFF ? 0 : _calLastPct);
    _calRunning = false;
  }
}

// ---- adaptive state persistence (NVS) --------------------------------------
void LD2410S_Presence::saveState() {
  uint16_t mask = 0;
  for (int i = 0; i < 16; i++) if (_gateActive[i]) mask |= (1 << i);
  if (!_prefs.begin(ADAPT_NVS_NS, false)) { log_("[nvs] save: begin failed"); return; }
  _prefs.putUShort("ver",   ADAPT_NVS_VERSION);
  _prefs.putUShort("mask",  mask);
  _prefs.putBool  ("seeded", _adaptSeeded);
  _prefs.putBytes ("base",  _gateBase,  sizeof(_gateBase));    // 16 floats (64 B)
  _prefs.putBytes ("noise", _gateNoise, sizeof(_gateNoise));   // 16 floats (64 B)
  _prefs.end();
  _lastSaveMs = millis();
  log_("[nvs] saved mask=0x%03X seeded=%d", mask, _adaptSeeded ? 1 : 0);
}

// Restore on boot. Returns true only if a COMPATIBLE, complete state was loaded
// (version match + full blobs + seeded). NVS survives OTA, so this is what carries
// commissioning across firmware updates — gated on ADAPT_NVS_VERSION.
bool LD2410S_Presence::loadState() {
  if (!_prefs.begin(ADAPT_NVS_NS, true)) return false;       // namespace absent (first ever boot)
  uint16_t ver = _prefs.getUShort("ver", 0);
  if (ver != ADAPT_NVS_VERSION) {
    _prefs.end();
    log_("[nvs] no/incompatible state (ver=%u want %u) — fresh commission", ver, ADAPT_NVS_VERSION);
    return false;
  }
  uint16_t mask = _prefs.getUShort("mask", 0);
  bool   seeded = _prefs.getBool("seeded", false);
  size_t nb = _prefs.getBytes("base",  _gateBase,  sizeof(_gateBase));
  size_t nn = _prefs.getBytes("noise", _gateNoise, sizeof(_gateNoise));
  _prefs.end();
  if (nb != sizeof(_gateBase) || nn != sizeof(_gateNoise) || !seeded) {
    log_("[nvs] state incomplete — fresh commission");
    return false;
  }
  for (int i = 0; i < 16; i++) _gateActive[i] = (mask >> i) & 1;
  _adaptSeeded = true;     // keep the restored floor; don't re-seed from the first frame
  log_("[nvs] restored mask=0x%03X + 16-gate floors", mask);
  return true;
}

// ---------------------------------------------------------------------------
void LD2410S_Presence::begin(HardwareSerial& uart, int rxPin, int txPin, int ot2Pin,
                          const LD2410S_Tuning& cfg) {
  _cfg = cfg;
  _uart = &uart;
  _rxPin = rxPin; _txPin = txPin; _ot2Pin = ot2Pin;

  pinMode(_ot2Pin, INPUT);
  _uart->begin(115200, SERIAL_8N1, _rxPin, _txPin);
  delay(200);

  // On a warm reboot the radar is already streaming, which can make it miss the
  // config handshake. Retry a few times so the boot config is reliable.
  for (int attempt = 1; attempt <= 3; attempt++) {
    if (configureRadar()) break;
    log_("[radar] config attempt %d failed, retrying", attempt);
    delay(300);
  }
  // Standard output: per-gate energy + state + distance in one frame. Warm radar
  // can eat the ACK, so retry with an RX flush each attempt.
  for (int attempt = 1; attempt <= 5; attempt++) {
    while (_uart->available()) _uart->read();
    if (setOutputMode(true)) break;
    delay(300);
  }
  _lastFrameMs = millis();                    // arm the watchdog with a fresh window
  _settleUntilMs = millis() + _cfg.settleMs;  // suppress reporting until the radar has settled
  for (int i = 0; i < 16; i++) _gateMin[i] = 0xFFFFFFFFUL;   // empty-window sentinel
  // Restore the armed mask + learned floors from NVS (survives reboot + OTA). If
  // none/incompatible, arm the default window and commission fresh on first frames.
  _adaptRestored = loadState();
  if (!_adaptRestored)
    for (int i = 0; i < 16; i++) _gateActive[i] = (i >= _cfg.gateLo && i <= _cfg.gateHi);
  _adaptWarmUntilMs = millis() + (_adaptRestored ? 0 : _cfg.warmupMs);  // restored floor needs no re-commission
  _lastAdaptMs = millis();   // sane base for the rate-independent EMA (esp. the restored path)
  _lastSaveMs  = millis();
}

void LD2410S_Presence::loop() {
  // While calibrating, the radar speaks the progress-frame protocol, not data
  // frames — hand the UART to the calibration poller and pause normal work.
  if (_calRunning) { pollCalibration(); return; }

  bool prevPresent = _filtPresent;

  // ---- parse radar STANDARD-mode frames -> state/distance + per-gate energy ----
  // F4 F3 F2 F1 | len=0x0046(70) | type(1) state(1) dist(2,LE) reserved(2) |
  // 16 × u32-LE energy | F8 F7 F6 F5  (80 bytes).
  while (_uart->available()) {
    uint8_t c = _uart->read();
    if (_fn < 4) {                                    // sync on F4 F3 F2 F1
      if (c == RPT_HDR[_fn]) _fb[_fn++] = c;
      else { _fn = 0; if (c == RPT_HDR[0]) _fb[_fn++] = c; }
      continue;
    }
    _fb[_fn++] = c;
    if (_fn == 6 && (_fb[4] | (_fb[5] << 8)) != 70) { _fn = 0; continue; }   // want len 70
    if (_fn == 80) {
      if (memcmp(_fb + 76, RPT_TAIL, 4) == 0) {
        _curState = _fb[7]; _curDist = _fb[8] | (_fb[9] << 8);
        _lastFrameMs = millis();   // radar is alive; feed the watchdog
        // Decode all 16 gate energies first; if ANY exceeds the sanity ceiling
        // the frame is corrupt/saturated — drop its energies wholesale.
        uint32_t g[16]; bool frameSane = true;
        for (int i = 0; i < 16; i++) {
          const uint8_t *p = _fb + 12 + i * 4;
          g[i] = p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
          if (g[i] > _cfg.gateEnergyMax) frameSane = false;
        }
        if (frameSane) {
          _frameCount++;
          for (int i = 0; i < 16; i++) {
            if (g[i] > _gateMax[i]) _gateMax[i] = g[i];
            if (g[i] < _gateMin[i]) _gateMin[i] = g[i];
            _gateSum[i] += g[i];                 // mean = gateSum/frameCount at serialize time
          }
        } else {
          _droppedCount++;
          uint32_t worst = 0;
          for (int i = 0; i < 16; i++) if (g[i] > worst) worst = g[i];
          log_("[radar] dropped insane frame: max gate=%lu > %lu",
               (unsigned long)worst, (unsigned long)_cfg.gateEnergyMax);
        }
        // ---- adaptive per-gate baseline arm ("auto-calibration") ----
        // Each in-range gate is judged against its OWN learned floor, so this needs
        // no per-install threshold. Computed every sane frame; whether it drives the
        // alarm depends on adaptAuthoritative.
        bool adaptHit = false; int firedGate = -1;
        int  firedCountArmed = 0;   // how many ARMED gates cross threshold this frame
        bool deadZoneFire = false;  // did g0/g1 (always-0 near-field dead zone) cross? => broadband glitch
        if (frameSane) {
          uint32_t now = millis();
          if (!_adaptSeeded) {                    // first sane frame of a (re)warm: seed to the scene
            for (int i = 0; i < 16; i++) { _gateBase[i] = (float)g[i]; _gateNoise[i] = _cfg.adaptGuard; }
            _adaptSeeded = true; _lastAdaptMs = now;
          }
          bool  warming = (int32_t)(_adaptWarmUntilMs - now) > 0;
          float dt      = (now >= _lastAdaptMs) ? (now - _lastAdaptMs) / 1000.0f : 0.0f;
          _lastAdaptMs  = now;
          for (int i = 0; i < 16; i++) {            // TRACK every gate so all floors stay pre-warmed
            float dev = (float)g[i] - _gateBase[i];
            float thr = _gateBase[i] + _cfg.adaptK * _gateNoise[i] + _cfg.adaptGuard;
            bool  fires = (float)g[i] > thr;
            // DECIDE only on armed gates; the regime/adaptation below runs the same
            // on all gates, so an inactive gate is already settled if/when armed.
            if (fires && _gateActive[i]) { adaptHit = true; firedCountArmed++; if (firedGate < 0) firedGate = i; }
            if (fires && i <= 1) deadZoneFire = true;   // g0/g1 can't carry a real return; a fire there = glitch
            // Asymmetric, regime-dependent baseline time constant (see LD2410S_Tuning):
            // warmup seeds fast; a firing gate adapts UP slowly; falling tracks DOWN
            // fast (safe recovery); rising sub-threshold is slow (slow-intruder guard).
            float tau = warming   ? _cfg.tauFast
                      : fires     ? _cfg.tauFire
                      : (dev < 0) ? _cfg.tauFall
                                  : _cfg.tauRise;
            float a = dt / tau; if (a > 0.5f) a = 0.5f;       // EMA weight from real elapsed time
            _gateBase[i] += a * dev;
            // Floor jitter is measured only when NOT firing, on a slow constant, so a
            // real target's deviation can't inflate the threshold.
            if (!fires) {
              float an = dt / _cfg.tauNoise; if (an > 0.5f) an = 0.5f;
              _gateNoise[i] += an * (fabsf(dev) - _gateNoise[i]);
            }
          }
          if (warming) { adaptHit = false; firedGate = -1; firedCountArmed = 0; }  // commissioning: seed only
        }
        // Multi-gate fast-path: >=2 armed gates crossing in ONE frame is a strong
        // real-target signature and is FP-safe to fire immediately; a g0/g1 dead-
        // zone fire vetoes it as a broadband glitch.
        bool multiGateFast = (firedCountArmed >= _cfg.multiGateFast) && !deadZoneFire;
        // Debounce the adaptive arm (enterFrames/leaveMs), with the fast-path.
        if (adaptHit) {
          if (multiGateFast) _adaptStreak = _cfg.enterFrames;          // multi-gate: assert now
          else if (_adaptStreak < _cfg.enterFrames) _adaptStreak++;    // single gate: normal debounce
          _adaptLastHitMs = millis();
          if (_adaptStreak >= _cfg.enterFrames) { _adaptPresent = true; _adaptGate = firedGate; }
        } else {
          _adaptStreak = 0;
        }

        // MCU-side presence: a valid hit is a real state at a plausible distance,
        // OR strong near-gate energy (the dist field fails right under the sensor).
        // The energy arm only looks at NEAR gates (2-4) from SANE frames.
        uint32_t nearEnergy = 0;
        if (frameSane) {
          nearEnergy = g[2];
          if (g[3] > nearEnergy) nearEnergy = g[3];
          if (g[4] > nearEnergy) nearEnergy = g[4];
        }
        bool validHit = ((_curState > 0) && (_curDist >= 1) && (_curDist <= _cfg.maxValidCm))
                        || (nearEnergy > _cfg.nearEnergyHit);
        if (_cfg.adaptAuthoritative)
          validHit = adaptHit;   // adaptive arm IS the decision — replaces the legacy arm
        if (validHit) {
          if (multiGateFast) _hitStreak = _cfg.enterFrames;           // multi-gate coincidence: assert now
          else if (_hitStreak < _cfg.enterFrames) _hitStreak++;
          _lastValidMs = millis();
          if (_hitStreak >= _cfg.enterFrames) {
            _filtPresent = true;
            if (_curDist > _aggFiltMaxDist) _aggFiltMaxDist = _curDist;  // distance of the filtered presence
          }
        } else {
          _hitStreak = 0;
        }
      }
      _fn = 0;
    }
  }

  // Radar watchdog: no well-formed frame for too long => it hung; try to recover.
  if (millis() - _lastFrameMs > _cfg.watchdogMs) reinitRadar();

  // Exit: drop presence once no valid hit has arrived for leaveMs (software hold).
  if (_filtPresent && (millis() - _lastValidMs > _cfg.leaveMs)) _filtPresent = false;
  if (_filtPresent) _filtSince = true;

  // Adaptive arm: same software exit hold, tracked in parallel for offline scoring.
  if (_adaptPresent && (millis() - _adaptLastHitMs > _cfg.leaveMs)) _adaptPresent = false;
  if (_adaptPresent) _adaptSince = true;

  _curOt2 = digitalRead(_ot2Pin);

  // Persist the adaptive floor to NVS: once when the cold-boot commission warmup
  // finishes (capture the just-learned floor), then periodically for slow drift.
  bool warmNow = (int32_t)(_adaptWarmUntilMs - millis()) > 0;
  if (_warmWasOn && !warmNow && !_adaptRestored) saveState();
  _warmWasOn = warmNow;
  if (millis() - _lastSaveMs >= ADAPT_SAVE_MS) saveState();

  // ---- maintain since-last-poll aggregate + log every transition ----
  if (_curOt2 != _lastOt2 || _curState != _lastState) {
    _aggEvents++;
    if (_lastOt2 != -1) {   // skip the first-frame "transition" from the init values
      const char *st = _curState==0?"none":_curState==1?"stationary":_curState==2?"moving":"both";
      log_("[radar] ot2=%d state=%s dist=%ucm", _curOt2, st, _curDist);
    }
    _lastOt2 = _curOt2; _lastState = _curState;
  }
  if (_curOt2 || _curState > 0) {
    _aggAny = true;
    if (_curDist > _aggMaxDist) _aggMaxDist = _curDist;
  }

  // ---- settle handling: drop boot/re-init garbage, (re)arm the warmup ----
  // gateMax is zeroed when settle ends so the first real report is a clean window.
  if ((int32_t)(_settleUntilMs - millis()) > 0) {
    _settleCleared = false;
  } else if (!_settleCleared) {                   // settle just ended: drop any garbage gathered during it
    for (int i = 0; i < 16; i++) { _gateMax[i] = 0; _gateSum[i] = 0; _gateMin[i] = 0xFFFFFFFFUL; }
    _frameCount = 0; _droppedCount = 0;
    _aggAny = false; _aggMaxDist = 0;
    // Re-arm the adaptive warmup so we don't fire on post-settle radar garbage. We
    // do NOT wipe the floor: a freshly-seeded (cold boot) or NVS-restored floor is
    // kept — re-seeding would throw away the commission.
    _adaptWarmUntilMs = millis() + (_adaptRestored ? 0 : _cfg.warmupMs);
    _adaptStreak = 0; _adaptPresent = false;
    _settleCleared = true;
  }

  if (_presenceCb && _filtPresent != prevPresent) _presenceCb(_filtPresent);
}

// ---------------------------------------------------------------------------
void LD2410S_Presence::snapshot(LD2410S_Snapshot& s, bool resetWindow) {
  int activeMask = 0;
  for (int i = 0; i < 16; i++) if (_gateActive[i]) activeMask |= (1 << i);

  s.present       = _filtPresent;
  s.state         = _curState;
  s.distCm        = _curDist;
  s.ot2           = _curOt2;
  s.anySince      = _aggAny;
  s.maxDistSince  = _aggMaxDist;
  s.eventsSince   = _aggEvents;
  s.filtSince     = _filtSince;
  s.filtDistSince = _aggFiltMaxDist;
  s.resets        = _radarResets;
  s.framesSince   = _frameCount;
  s.droppedSince  = _droppedCount;
  s.adaptPresent  = _adaptPresent;
  s.adaptSince    = _adaptSince;
  s.adaptGate     = (int)_adaptGate;
  s.adaptWarm     = ((int32_t)(_adaptWarmUntilMs - millis()) > 0);
  s.adaptActiveMask = activeMask;

  for (int i = 0; i < 16; i++) {
    s.gateMax[i]  = _gateMax[i];
    s.gateMean[i] = _frameCount ? _gateSum[i] / _frameCount : 0;
    s.gateMin[i]  = _frameCount ? _gateMin[i] : 0;   // gateMin sits at UINT32_MAX when no sane frame arrived
    s.baseline[i] = (long)(_gateBase[i] + 0.5f);
    s.adaptThr[i] = (long)(_gateBase[i] + _cfg.adaptK * _gateNoise[i] + _cfg.adaptGuard + 0.5f);
  }

  if (resetWindow) {
    _aggAny = false; _aggMaxDist = 0; _aggEvents = 0;
    _filtSince = _filtPresent; _aggFiltMaxDist = _filtPresent ? _curDist : 0;
    _adaptSince = _adaptPresent;   // carry a still-active adaptive presence into the next window
    for (int i = 0; i < 16; i++) { _gateMax[i] = 0; _gateSum[i] = 0; _gateMin[i] = 0xFFFFFFFFUL; }
    _frameCount = 0; _droppedCount = 0;
  }
}

// ---------------------------------------------------------------------------
uint16_t LD2410S_Presence::armedMask() const {
  uint16_t mask = 0;
  for (int i = 0; i < 16; i++) if (_gateActive[i]) mask |= (1 << i);
  return mask;
}

bool LD2410S_Presence::setArmedMask(uint16_t mask) {
  for (int i = 0; i < 16; i++) _gateActive[i] = (mask >> i) & 1;
  saveState();   // persist immediately so the change survives reboot/OTA
  return true;
}

bool LD2410S_Presence::setArmedRange(int lo, int hi) {
  lo = constrain(lo, 0, 15);
  hi = constrain(hi, 0, 15);
  for (int i = 0; i < 16; i++) _gateActive[i] = (i >= lo && i <= hi);
  saveState();
  return true;
}

void LD2410S_Presence::gateInfo(int g, bool& armed, long& base, long& thr) const {
  armed = _gateActive[g];
  base  = (long)(_gateBase[g] + 0.5f);
  thr   = (long)(_gateBase[g] + _cfg.adaptK * _gateNoise[g] + _cfg.adaptGuard + 0.5f);
}
