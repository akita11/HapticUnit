/*
 * AFT_I2C_Test.ino
 * I2C test tool for the AFT haptic driver (STC8G1K08A + HT8693)
 * Host: Arduino UNO R3 (ATmega328P, 5V)
 *
 * Open the Serial Monitor at 115200 bps, line ending "LF" (or "Both NL & CR"),
 * and type "help".  Numbers are decimal or 0x-prefixed hex.
 *
 * Wiring:
 *   UNO A4 (SDA) / A5 (SCL) --[5V<->3.3V I2C level shifter]-- driver J1 SDA / SCL
 *   UNO GND                 -- driver GND
 *   external 3.3V supply    -- driver +3V3 (AFT draws up to ~0.4A peak;
 *                              the UNO 3.3V pin cannot supply this)
 * The UNO R3 I2C pins are 5V logic. Do not connect them directly to the
 * 3.3V driver: use a level shifter (PCA9306, BSS138 module, ...).
 * The ATmega328P internal pull-ups (to 5V) are disabled below; the level
 * shifter module (or R7/R8 on the driver, 3.3V side) provides the pull-ups.
 */
#include <Wire.h>

#define I2CBUS Wire
#define DISABLE_INTERNAL_PULLUPS 1  // 1: turn off the 5V internal pull-ups on A4/A5

const uint32_t I2C_CLOCK = 100000;
uint8_t devAddr = 0x5D;

// ---- driver registers ----
enum : uint8_t {
  R_CMD = 0x00, R_AMP1 = 0x01, R_AMP2 = 0x02, R_PHASE = 0x03,
  R_F1L = 0x04, R_F1H = 0x05, R_RAMP = 0x06, R_DUR = 0x07,
  R_STATUS = 0x08, R_I2CADDR = 0x09, R_FWVER = 0x0E, R_DEVID = 0x0F
};
enum : uint8_t {
  ST_PLAYING = 0x01, ST_AMP_ON = 0x02, ST_AMP_READY = 0x04, ST_PENDING = 0x08
};
enum : uint8_t {
  CMD_STOP = 0x00, CMD_PLAY = 0x01, CMD_PLAY_BURST = 0x02, CMD_PRESET = 0x10,
  CMD_AMP_SHUTDOWN = 0x5A, CMD_AMP_ON = 0xA5, CMD_SAVE = 0xE0, CMD_DEFAULTS = 0xE1
};
const uint8_t DEVICE_ID = 0xA7;
const uint8_t NPRESET = 5;

// ======================= I2C helpers =======================
bool regWrite(uint8_t reg, const uint8_t *d, uint8_t n, bool quiet = false) {
  I2CBUS.beginTransmission(devAddr);
  I2CBUS.write(reg);
  if (n) I2CBUS.write(d, n);
  uint8_t e = I2CBUS.endTransmission();
  if (e && !quiet) { Serial.print(F("  ! I2C write error ")); Serial.println(e); }
  return e == 0;
}

bool regWrite1(uint8_t reg, uint8_t v) { return regWrite(reg, &v, 1); }

bool regRead(uint8_t reg, uint8_t *d, uint8_t n, bool quiet = false) {
  I2CBUS.beginTransmission(devAddr);
  I2CBUS.write(reg);
  uint8_t e = I2CBUS.endTransmission(false);      // repeated START
  if (e) {
    if (!quiet) { Serial.print(F("  ! I2C addr/reg error ")); Serial.println(e); }
    return false;
  }
  uint8_t got = I2CBUS.requestFrom(devAddr, n);
  if (got != n) {
    if (!quiet) { Serial.print(F("  ! I2C read short ")); Serial.println(got); }
    while (I2CBUS.available()) I2CBUS.read();
    return false;
  }
  for (uint8_t i = 0; i < n; i++) d[i] = I2CBUS.read();
  return true;
}

bool sendCmd(uint8_t c) { return regWrite1(R_CMD, c); }

bool readStatus(uint8_t &st) { return regRead(R_STATUS, &st, 1); }

// wait until (status & mask) == value; returns elapsed ms or -1 on timeout
long waitStatus(uint8_t mask, uint8_t value, uint32_t timeout_ms) {
  uint32_t t0 = millis();
  uint8_t st;
  while (millis() - t0 < timeout_ms) {
    if (readStatus(st) && (st & mask) == value) return (long)(millis() - t0);
    delay(2);
  }
  return -1;
}

// ======================= printing =======================
void printHex(uint8_t v) {
  if (v < 0x10) Serial.print('0');
  Serial.print(v, HEX);
}

void printStatus(uint8_t st) {
  Serial.print(F("STATUS=0x")); printHex(st);
  Serial.print(F("  PLAYING=")); Serial.print((st & ST_PLAYING) ? 1 : 0);
  Serial.print(F(" AMP_ON=")); Serial.print((st & ST_AMP_ON) ? 1 : 0);
  Serial.print(F(" AMP_READY=")); Serial.print((st & ST_AMP_READY) ? 1 : 0);
  Serial.print(F(" PENDING=")); Serial.println((st & ST_PENDING) ? 1 : 0);
}

void dumpRegs() {
  uint8_t r[16];
  if (!regRead(0x00, r, 16)) return;
  Serial.println(F("     00 01 02 03 04 05 06 07 08 09 0A 0B 0C 0D 0E 0F"));
  Serial.print(F("00: "));
  for (uint8_t i = 0; i < 16; i++) { printHex(r[i]); Serial.print(' '); }
  Serial.println();
  Serial.print(F("  AMP1=")); Serial.print(r[R_AMP1]);
  Serial.print(F(" AMP2=")); Serial.print(r[R_AMP2]);
  Serial.print(F(" PHASE=")); Serial.print(r[R_PHASE]);
  Serial.print(F(" ("));  Serial.print(r[R_PHASE] * 360.0 / 256.0, 1); Serial.print(F("deg)"));
  uint16_t f = r[R_F1L] | (r[R_F1H] << 8);
  Serial.print(F(" F1=")); Serial.print(f / 10.0, 1); Serial.print(F("Hz"));
  Serial.print(F(" RAMP=")); Serial.print(r[R_RAMP]); Serial.print(F("ms"));
  Serial.print(F(" DUR=")); Serial.print(r[R_DUR]); Serial.println(F("ms"));
  Serial.print(F("  ")); printStatus(r[R_STATUS]);
  Serial.print(F("  I2CADDR=0x")); printHex(r[R_I2CADDR]);
  Serial.print(F(" FW_VER=0x")); printHex(r[R_FWVER]);
  Serial.print(F(" DEV_ID=0x")); printHex(r[R_DEVID]); Serial.println();
}

void help() {
  Serial.println(F(
    "Commands (numbers: decimal or 0x..):\n"
    "  help                  this text\n"
    "  scan                  scan I2C bus\n"
    "  addr <a>              set target address (now 0x5D by default)\n"
    "  info / dump           dump registers 0x00-0x0F\n"
    "  st                    read STATUS\n"
    "  r <reg> [n]           read n bytes\n"
    "  w <reg> <b0> [b1..]   write bytes (one transaction)\n"
    "  on                    AMP_ON (0xA5) and wait AMP_READY\n"
    "  sd                    AMP_SHUTDOWN (0x5A)\n"
    "  play [a1 a2 ph]       continuous play (optionally set params)\n"
    "  stop                  STOP\n"
    "  burst <ms> [a1 a2 ph] PLAY_BURST\n"
    "  preset <n>            preset 0-4 (CMD 0x10+n)\n"
    "  set <a1> <a2> <ph>    set amplitudes/phase (live)\n"
    "  f <hz>                base frequency, e.g. f 160.5\n"
    "  ramp <ms>             attack/release time\n"
    "  sweep [ms]            play and sweep phase 0-360deg (any key stops)\n"
    "  mix [ms]              play and sweep AMP1:AMP2 ratio (any key stops)\n"
    "  save                  CMD_SAVE (I2CADDR/F1/RAMP -> EEPROM)\n"
    "  default               CMD_DEFAULTS\n"
    "  test                  automatic test sequence"));
}

// ======================= commands =======================
void cmdScan() {
  uint8_t n = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    I2CBUS.beginTransmission(a);
    if (I2CBUS.endTransmission() == 0) {
      Serial.print(F("  found 0x")); printHex(a); Serial.println();
      n++;
    }
  }
  if (!n) Serial.println(F("  no device (check wiring / pull-ups / power)"));
}

void cmdOn() {
  if (!sendCmd(CMD_AMP_ON)) return;
  long t = waitStatus(ST_AMP_READY, ST_AMP_READY, 1000);
  if (t < 0) Serial.println(F("  AMP_READY timeout"));
  else { Serial.print(F("  AMP_READY after ")); Serial.print(t); Serial.println(F(" ms")); }
}

void cmdShutdown() {
  if (!sendCmd(CMD_AMP_SHUTDOWN)) return;
  long t = waitStatus(ST_AMP_ON, 0, 2000);
  if (t < 0) Serial.println(F("  AMP still on (timeout)"));
  else { Serial.print(F("  amp shut down after ")); Serial.print(t); Serial.println(F(" ms")); }
}

// write CMD with up to 3 params (AMP1, AMP2, PHASE) in one transaction
void cmdWithParams(uint8_t c, int na, long *a) {
  uint8_t b[4] = { c, 0, 0, 0 };
  if (na >= 3) {
    b[1] = constrain(a[0], 0, 255);
    b[2] = constrain(a[1], 0, 255);
    b[3] = constrain(a[2], 0, 255);
    regWrite(R_CMD, b, 4);
  } else {
    regWrite(R_CMD, b, 1);
  }
}

void setFreq(float hz) {
  long v = lround(hz * 10.0);
  v = constrain(v, 500, 6000);
  uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
  if (regWrite(R_F1L, b, 2)) {
    Serial.print(F("  F1 = ")); Serial.print(v / 10.0, 1);
    Serial.print(F(" Hz, F2 = ")); Serial.print(v / 5.0, 1); Serial.println(F(" Hz"));
  }
}

bool keyPressed() {
  if (Serial.available()) { while (Serial.available()) Serial.read(); return true; }
  return false;
}

void cmdSweep(long stepMs) {
  Serial.println(F("  phase sweep (any key to stop)"));
  uint8_t b[4] = { CMD_PLAY, 128, 127, 0 };
  regWrite(R_CMD, b, 4);
  for (uint16_t ph = 0; !keyPressed(); ph = (ph + 8) & 0xFF) {
    regWrite1(R_PHASE, (uint8_t)ph);
    Serial.print(F("  phase ")); Serial.print(ph * 360.0 / 256.0, 1); Serial.println(F(" deg"));
    delay(stepMs);
  }
  sendCmd(CMD_STOP);
}

void cmdMix(long stepMs) {
  Serial.println(F("  AMP1:AMP2 sweep (any key to stop)"));
  uint8_t b[4] = { CMD_PLAY, 255, 0, 0 };
  regWrite(R_CMD, b, 4);
  int k = 0, dir = 16;
  while (!keyPressed()) {
    uint8_t a[2] = { (uint8_t)(255 - k), (uint8_t)k };
    regWrite(R_AMP1, a, 2);
    Serial.print(F("  AMP1=")); Serial.print(a[0]); Serial.print(F(" AMP2=")); Serial.println(a[1]);
    k += dir;
    if (k >= 255) { k = 255; dir = -dir; }
    if (k <= 0)   { k = 0;   dir = -dir; }
    delay(stepMs);
  }
  sendCmd(CMD_STOP);
}

// ======================= automatic test =======================
uint8_t nPass, nFail;

void result(const __FlashStringHelper *name, bool ok, const char *detail = nullptr) {
  Serial.print(ok ? F("[PASS] ") : F("[FAIL] "));
  Serial.print(name);
  if (detail) { Serial.print(F("  ")); Serial.print(detail); }
  Serial.println();
  if (ok) nPass++; else nFail++;
}

void runTest() {
  char buf[48];
  uint8_t r[8], st;
  long t;
  nPass = nFail = 0;
  Serial.print(F("=== test start (addr 0x")); printHex(devAddr); Serial.println(F(") ==="));

  // 1. ACK
  I2CBUS.beginTransmission(devAddr);
  bool ack = (I2CBUS.endTransmission() == 0);
  result(F("1 address ACK"), ack);
  if (!ack) { Serial.println(F("=== abort ===")); return; }

  // 2. ID / version
  bool ok = regRead(R_FWVER, r, 2);
  snprintf(buf, sizeof(buf), "FW_VER=0x%02X DEV_ID=0x%02X", r[0], r[1]);
  result(F("2 DEV_ID"), ok && r[1] == DEVICE_ID, buf);

  // start from a known state
  sendCmd(CMD_STOP);
  delay(20);

  // 3. write / read-back of parameter registers (one transaction each way)
  const uint8_t pat[7] = { 0x12, 0x34, 0x56, 0x40, 0x06, 0x05, 0x21 };  // F1=0x0640=160.0Hz
  ok = regWrite(R_AMP1, pat, 7);
  delay(5);
  ok = ok && regRead(R_AMP1, r, 7);
  bool same = ok;
  for (uint8_t i = 0; i < 7 && ok; i++) if (r[i] != pat[i]) same = false;
  snprintf(buf, sizeof(buf), "%02X %02X %02X %02X %02X %02X %02X",
           r[0], r[1], r[2], r[3], r[4], r[5], r[6]);
  result(F("3 register write/read-back"), same, buf);

  // 4. single-byte random access
  ok = regWrite1(R_PHASE, 0xA5) && regRead(R_PHASE, r, 1);
  result(F("4 single register access"), ok && r[0] == 0xA5);

  // 5. read-only register is not writable
  regRead(R_DEVID, r, 1);
  regWrite1(R_DEVID, 0x00);
  ok = regRead(R_DEVID, r + 1, 1);
  result(F("5 DEV_ID read-only"), ok && r[1] == DEVICE_ID);

  // 6. amplifier start-up
  sendCmd(CMD_AMP_SHUTDOWN);
  waitStatus(ST_AMP_ON, 0, 1000);
  sendCmd(CMD_AMP_ON);
  t = waitStatus(ST_AMP_READY, ST_AMP_READY, 1000);
  snprintf(buf, sizeof(buf), "ready after %ld ms (expect ~300)", t);
  result(F("6 AMP_ON -> AMP_READY"), t >= 200 && t <= 600, buf);

  // 7. burst: 160Hz only, 100 ms
  { uint8_t b[] = { 200, 0, 0 }; regWrite(R_AMP1, b, 3); }
  regWrite1(R_RAMP, 2);
  regWrite1(R_DUR, 100);
  sendCmd(CMD_PLAY_BURST);
  t = waitStatus(ST_PLAYING, ST_PLAYING, 50);
  long t2 = waitStatus(ST_PLAYING, 0, 500);
  snprintf(buf, sizeof(buf), "start %ld ms, end after %ld ms (expect ~100)", t, t2);
  result(F("7 PLAY_BURST 100ms (160Hz)"), t >= 0 && t2 >= 80 && t2 <= 150, buf);
  delay(300);

  // 8. burst: 320Hz only
  { uint8_t b[] = { 0, 200, 0 }; regWrite(R_AMP1, b, 3); }
  sendCmd(CMD_PLAY_BURST);
  t2 = waitStatus(ST_PLAYING, 0, 500);
  snprintf(buf, sizeof(buf), "end after %ld ms", t2);
  result(F("8 PLAY_BURST 100ms (320Hz)"), t2 >= 80 && t2 <= 150, buf);
  delay(300);

  // 9. presets
  for (uint8_t n = 0; n < NPRESET; n++) {
    sendCmd(CMD_PRESET + n);
    delay(3);
    t2 = waitStatus(ST_PLAYING, 0, 1000);
    snprintf(buf, sizeof(buf), "preset %u: done after %ld ms", n, t2);
    result(F("9 preset"), t2 >= 0, buf);
    delay(400);
  }

  // 10. continuous play with live parameter changes, then STOP
  Serial.println(F("  continuous play 2s: ratio and phase change (feel it)"));
  { uint8_t b[] = { CMD_PLAY, 170, 85, 0 }; regWrite(R_CMD, b, 4); }
  regWrite1(R_RAMP, 5);
  for (int i = 0; i < 8; i++) { regWrite1(R_PHASE, i * 32); delay(250); }
  ok = readStatus(st) && (st & ST_PLAYING);
  sendCmd(CMD_STOP);
  t2 = waitStatus(ST_PLAYING, 0, 200);
  snprintf(buf, sizeof(buf), "stopped after %ld ms", t2);
  result(F("10 PLAY / STOP"), ok && t2 >= 0, buf);

  // 11. play while amp is off -> auto start
  sendCmd(CMD_AMP_SHUTDOWN);
  waitStatus(ST_AMP_ON, 0, 1000);
  regWrite1(R_DUR, 60);
  sendCmd(CMD_PLAY_BURST);
  delay(20);
  bool pend = readStatus(st) && (st & ST_PENDING);
  t = waitStatus(ST_PLAYING, ST_PLAYING, 1000);
  t2 = waitStatus(ST_PLAYING, 0, 500);
  snprintf(buf, sizeof(buf), "pending=%d, play started +%ld ms", pend, t + 20);
  result(F("11 auto AMP_ON on play"), pend && t >= 0 && t2 >= 0, buf);

  // 12. shutdown
  sendCmd(CMD_AMP_SHUTDOWN);
  t = waitStatus(ST_AMP_ON, 0, 1000);
  snprintf(buf, sizeof(buf), "AMP_ON cleared after %ld ms", t);
  result(F("12 AMP_SHUTDOWN (0x5A)"), t >= 0, buf);

  // restore defaults
  sendCmd(CMD_DEFAULTS);
  delay(10);

  Serial.print(F("=== result: ")); Serial.print(nPass); Serial.print(F(" pass, "));
  Serial.print(nFail); Serial.println(F(" fail ==="));
}

// ======================= serial command line =======================
char line[96];
uint8_t lineLen = 0;

long num(const char *s) { return strtol(s, nullptr, 0); }

void execLine(char *s) {
  char *argv[20];
  int argc = 0;
  for (char *t = strtok(s, " \t,"); t && argc < 20; t = strtok(nullptr, " \t,")) argv[argc++] = t;
  if (!argc) return;
  const char *c = argv[0];
  long a[16];
  int na = 0;
  for (int i = 1; i < argc && na < 16; i++) a[na++] = num(argv[i]);

  if (!strcmp(c, "help") || !strcmp(c, "?")) help();
  else if (!strcmp(c, "scan")) cmdScan();
  else if (!strcmp(c, "addr")) {
    if (na) devAddr = a[0] & 0x7F;
    Serial.print(F("  target 0x")); printHex(devAddr); Serial.println();
  }
  else if (!strcmp(c, "info") || !strcmp(c, "dump")) dumpRegs();
  else if (!strcmp(c, "st")) { uint8_t st; if (readStatus(st)) { Serial.print(F("  ")); printStatus(st); } }
  else if (!strcmp(c, "r") && na >= 1) {
    uint8_t n = (na >= 2) ? constrain(a[1], 1, 16) : 1, d[16];
    if (regRead(a[0], d, n)) {
      Serial.print(F("  "));
      for (uint8_t i = 0; i < n; i++) { printHex(d[i]); Serial.print(' '); }
      Serial.println();
    }
  }
  else if (!strcmp(c, "w") && na >= 2) {
    uint8_t d[15];
    for (int i = 1; i < na; i++) d[i - 1] = (uint8_t)a[i];
    if (regWrite(a[0], d, na - 1)) Serial.println(F("  ok"));
  }
  else if (!strcmp(c, "on")) cmdOn();
  else if (!strcmp(c, "sd") || !strcmp(c, "shutdown")) cmdShutdown();
  else if (!strcmp(c, "play")) cmdWithParams(CMD_PLAY, na, a);
  else if (!strcmp(c, "stop")) sendCmd(CMD_STOP);
  else if (!strcmp(c, "burst") && na >= 1) {
    regWrite1(R_DUR, constrain(a[0], 1, 255));
    cmdWithParams(CMD_PLAY_BURST, na - 1, a + 1);
  }
  else if (!strcmp(c, "preset") && na >= 1) {
    if (a[0] >= 0 && a[0] < 16) sendCmd(CMD_PRESET + a[0]);
  }
  else if (!strcmp(c, "set") && na >= 3) {
    uint8_t b[3] = { (uint8_t)constrain(a[0], 0, 255), (uint8_t)constrain(a[1], 0, 255),
                     (uint8_t)constrain(a[2], 0, 255) };
    regWrite(R_AMP1, b, 3);
  }
  else if (!strcmp(c, "f") && argc >= 2) setFreq(atof(argv[1]));
  else if (!strcmp(c, "ramp") && na >= 1) regWrite1(R_RAMP, constrain(a[0], 0, 255));
  else if (!strcmp(c, "sweep")) cmdSweep(na ? a[0] : 150);
  else if (!strcmp(c, "mix")) cmdMix(na ? a[0] : 150);
  else if (!strcmp(c, "save")) { sendCmd(CMD_SAVE); delay(50); Serial.println(F("  saved")); }
  else if (!strcmp(c, "default")) sendCmd(CMD_DEFAULTS);
  else if (!strcmp(c, "test")) runTest();
  else Serial.println(F("  ? unknown command (type help)"));
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}
  I2CBUS.begin();
#if DISABLE_INTERNAL_PULLUPS
  digitalWrite(SDA, LOW);           // Wire.begin() enables pull-ups to 5V; turn them off
  digitalWrite(SCL, LOW);
#endif
  I2CBUS.setClock(I2C_CLOCK);
#if defined(WIRE_HAS_TIMEOUT)
  I2CBUS.setWireTimeout(25000, true);   // avoid hanging if the bus gets stuck
#endif
  Serial.println(F("\nAFT haptic driver I2C test (UNO R3)"));
  Serial.println(F("bus: Wire (A4/A5, 5V) - use a level shifter to the 3.3V driver"));
  help();
  Serial.print(F("> "));
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (lineLen) {
        line[lineLen] = 0;
        Serial.println(line);
        execLine(line);
        lineLen = 0;
        Serial.print(F("> "));
      }
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = ch;
    }
  }
}
