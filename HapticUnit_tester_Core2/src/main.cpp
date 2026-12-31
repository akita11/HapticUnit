/*
 * HapticUnit_tester
 * HapticUNIT（STC8G1K08A + HT8693、AFT14A903A駆動基板）のテスト用FW / M5Stack Core2
 *
 *  - スライダ2本で 160Hz / 320Hz の振幅を個別に設定
 *  - 画面のボタンを押している間だけ出力（離すと停止）。押したままスライダも動かせる
 *
 * 接続：Core2 PORT A (G32=SDA, G33=SCL, 5V, GND) -- HapticUNIT CN2
 */
#include <Arduino.h>
#include <M5Unified.h>
#include <Wire.h>

// ======================= 設定 =======================
#ifndef DRV_VDD
#define DRV_VDD 5.0f    // HapticUNITの電源電圧 [V]
#endif
#ifndef VPEAK_MAX
#define VPEAK_MAX 3.0f  // 出力振幅の上限 [Vpeak]（AFT14A903Aの駆動電圧 3V）
#endif

constexpr uint8_t  DRV_ADDR = 0x5D;
constexpr uint32_t I2C_FREQ = 50000;  // 基板側は割り込みで応答するので余裕を持たせる
constexpr uint16_t F1_X10   = 1600;  // 160.0Hz（320Hz側は常にこの2倍）
constexpr uint8_t  RAMP_MS  = 2;

// AMP=255のときの出力 [Vpeak]（計算値）：PWM(±506/1024) → 1/11分圧 → HT8693(約20.5倍)
constexpr float VPEAK_FS = DRV_VDD * 506.0f / 1024.0f / 11.0f * 20.5f;
// AMP1+AMP2 の上限（FW側は合計255まで）
constexpr int AMP_MAX = (VPEAK_MAX >= VPEAK_FS) ? 255 : (int)(255.0f * VPEAK_MAX / VPEAK_FS);

// ======================= HapticUNIT レジスタ =======================
enum : uint8_t { R_CMD = 0x00, R_STATUS = 0x08, R_FWVER = 0x0E };
enum : uint8_t { CMD_STOP = 0x00, CMD_PLAY = 0x01, CMD_AMP_ON = 0xA5 };
enum : uint8_t { ST_AMP_READY = 0x04 };
constexpr uint8_t DEVICE_ID = 0xA7;

// ======================= I2C (PORT A) =======================
// PORT Aは Wire (I2C0) だけで扱い、M5.Ex_I2C は使わない（どちらも同じI2C0なので混在させない）。
// 画面・タッチ・電源ICの内部I2Cは、M5Unifiedが別のI2C1 (G21/G22) を使うので干渉しない。
static bool busBegin() {
  // 開始済みだとWire.begin()の引数は無視されるので、必ずend()してから開始する
  Wire.end();
  return Wire.begin(M5.getPin(m5::pin_name_t::port_a_sda), M5.getPin(m5::pin_name_t::port_a_scl), I2C_FREQ);
}
static bool regWrite(uint8_t reg, const uint8_t* d, size_t n) {
  Wire.beginTransmission(DRV_ADDR);
  Wire.write(reg);
  Wire.write(d, n);
  return Wire.endTransmission() == 0;
}
static bool regRead(uint8_t reg, uint8_t* d, size_t n) {
  // 連続読み出しの2バイト目以降は基板側FW 0x01では間に合わないことがあるので、1バイトずつ読む。
  // 基板側FWはSTOP後もレジスタ番号を保持するので、リピーテッドスタートは使わず2回に分ける
  for (size_t i = 0; i < n; i++) {
    Wire.beginTransmission(DRV_ADDR);
    Wire.write((uint8_t)(reg + i));
    if (Wire.endTransmission() != 0) return false;
    if (Wire.requestFrom(DRV_ADDR, (size_t)1) != 1) return false;
    d[i] = Wire.read();
  }
  return true;
}
// 基板が見つからないときの切り分け用：信号線の電圧レベルとバス上のアドレスを表示
static void busDiag() {
  const int sda = M5.getPin(m5::pin_name_t::port_a_sda), scl = M5.getPin(m5::pin_name_t::port_a_scl);
  Wire.end();
  pinMode(sda, INPUT);  // 内蔵プルアップなしで読む（基板のプルアップが見えればHIGH）
  pinMode(scl, INPUT);
  delay(2);
  const int lsda = digitalRead(sda), lscl = digitalRead(scl);
  Serial.printf("[I2C] G%d(SDA)=%s G%d(SCL)=%s", sda, lsda ? "H" : "L", scl, lscl ? "H" : "L");
  if (!lsda || !lscl) {
    Serial.printf(" : bus not idle (check cable / 5V / pull-ups)\n");
    return;
  }
  busBegin();
  Serial.printf(" scan:");
  int found = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      found++;
    }
  }
  Serial.printf(found ? " (expected 0x%02X)\n" : " none (expected 0x%02X)\n", DRV_ADDR);
}
// ハードウェアI2Cを使わず、GPIOで1ビットずつ読み出しを行い、どこで失敗するかを表示する
namespace bb {
static int      sda, scl;
static uint32_t stretch;  // SCLが基板側に引き延ばされた最大時間 [us]
static void wait() { delayMicroseconds(5); }
static void sclHigh() {
  digitalWrite(scl, HIGH);
  uint32_t t0 = micros();
  while (!digitalRead(scl) && micros() - t0 < 2000) {}
  stretch = max<uint32_t>(stretch, micros() - t0);
  wait();
}
static void sclLow() { digitalWrite(scl, LOW); wait(); }
static void start() {  // リピーテッドスタート兼用
  digitalWrite(sda, HIGH); wait(); sclHigh();
  digitalWrite(sda, LOW);  wait(); sclLow();
}
static void stop() {
  digitalWrite(sda, LOW);  wait(); sclHigh();
  digitalWrite(sda, HIGH); wait();
}
static bool xbit(bool v) {  // 1ビット送出し、SCL=Hの間のSDAを返す
  digitalWrite(sda, v); wait(); sclHigh();
  bool r = digitalRead(sda);
  sclLow();
  return r;
}
static bool write(uint8_t d) {  // 戻り値：ACKならtrue
  for (int i = 7; i >= 0; i--) xbit((d >> i) & 1);
  return !xbit(1);
}
static uint8_t read(bool ack) {
  uint8_t d = 0;
  for (int i = 0; i < 8; i++) d = (d << 1) | (xbit(1) ? 1 : 0);
  xbit(!ack);
  return d;
}
static void test(const char* name, bool restart, uint32_t gapMs) {
  stretch = 0;
  start();
  bool w = write(DRV_ADDR << 1), r = write(R_FWVER);
  if (!restart) { stop(); delay(gapMs); }
  start();
  bool a = write(DRV_ADDR << 1 | 1);
  uint8_t d0 = read(true), d1 = read(false);  // NACKでも読んでみる
  stop();
  Serial.printf("[BB] %-8s addr+W=%s reg=%s addr+R=%s data=%02X %02X stretch=%uus\n", name, w ? "ACK" : "NACK",
                r ? "ACK" : "NACK", a ? "ACK" : "NACK", d0, d1, (unsigned)stretch);
  delay(5);
}
static void run() {
  sda = M5.getPin(m5::pin_name_t::port_a_sda);
  scl = M5.getPin(m5::pin_name_t::port_a_scl);
  Wire.end();
  pinMode(sda, INPUT_PULLUP);  // 先にGPIOにしてから出力値をHにする
  pinMode(scl, INPUT_PULLUP);
  digitalWrite(sda, HIGH);
  digitalWrite(scl, HIGH);
  pinMode(sda, OUTPUT_OPEN_DRAIN);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda, HIGH);
  digitalWrite(scl, HIGH);
  delay(1);
  Serial.println("[BB] expected: data=01 A7");
  test("stop", false, 0);
  test("stop+2ms", false, 2);
  test("restart", true, 0);
}
}  // namespace bb

// ======================= 状態 =======================
struct Rect {
  int x, y, w, h;
  bool contains(int px, int py) const { return px >= x && px < x + w && py >= y && py < y + h; }
};
struct Slider {
  const char* label;
  uint16_t    color;
  Rect        area;   // 表示・タッチ範囲
  int         value;  // 0..AMP_MAX
};

constexpr int  TRACK_X = 20, TRACK_W = 280, KNOB_R = 13;
constexpr Rect HEADER = {0, 0, 320, 26};
constexpr Rect BUTTON = {10, 160, 300, 74};

static Slider sliders[2] = {
    {"160Hz", TFT_ORANGE, {0, 28, 320, 62}, AMP_MAX * 3 / 10},
    {"320Hz", TFT_CYAN,   {0, 92, 320, 62}, AMP_MAX * 3 / 10},
};

static bool    connected = false;
static bool    pressed   = false;  // ボタンが押されているか
static bool    playing   = false;  // PLAYを送信済みか
static bool    canRead   = false;  // 基板からの読み出しができるか（できなくても出力の操作は可能）
static bool    ready     = false;  // アンプの準備完了（読み出せないときは経過時間で判断）
static uint8_t sentAmp[2];
static M5Canvas canvas(&M5.Display);

// 実際に送る振幅。合計がAMP_MAXを超えたら比率を保って縮小
static bool outputAmp(uint8_t out[2]) {
  int sum = sliders[0].value + sliders[1].value;
  bool limited = sum > AMP_MAX;
  for (int i = 0; i < 2; i++) {
    out[i] = limited ? sliders[i].value * AMP_MAX / sum : sliders[i].value;
  }
  return limited;
}

// ======================= HapticUNIT 制御 =======================
// 操作に必要なのは書き込みだけなので、読み出しができなくても動作する
static bool writeAll(uint8_t cmd, const uint8_t amp[2]) {
  // CMD, AMP1, AMP2, PHASE, F1_L, F1_H, RAMP（基板側がリセットされていても1回で復帰する）
  const uint8_t d[] = {cmd, amp[0], amp[1], 0, (uint8_t)(F1_X10 & 0xFF), (uint8_t)(F1_X10 >> 8), RAMP_MS};
  return regWrite(R_CMD, d, sizeof(d));
}

static bool driverInit() {
  if (!busBegin()) return false;  // 毎回開き直し、抜き差し後などの異常状態も解消する
  const uint8_t zero[2] = {0, 0};
  if (!writeAll(CMD_STOP, zero)) return false;
  delay(5);
  uint8_t id[2] = {0, 0};
  canRead = regRead(R_FWVER, id, 2) && id[1] == DEVICE_ID;
  if (canRead) {
    Serial.printf("HapticUNIT found: FW_VER=0x%02X\n", id[0]);
    if (id[0] < 0x02) Serial.println("  FW 0x01 has a PWM bug (vibrates whenever the amp is on). Update the board FW to 0x02.");
  } else {
    Serial.printf("HapticUNIT found (0x%02X), but read failed (%02X %02X) -> write-only mode\n", DRV_ADDR, id[0], id[1]);
    static int nDiag = 0;
    if (nDiag < 3) { nDiag++; bb::run(); }
    if (!busBegin()) return false;
    if (!writeAll(CMD_STOP, zero)) return false;
    delay(5);
  }
  // アンプは起動に約300msかかるので、先にオンにしておく
  const uint8_t on = CMD_AMP_ON;
  return regWrite(R_CMD, &on, 1);
}

static void driverTask() {
  static uint32_t tPoll = 0, tAmp = 0, tConnect = 0;
  uint32_t now = millis();

  if (!connected) {
    playing = ready = false;
    if (now - tPoll < 500) return;
    tPoll     = now;
    connected = driverInit();
    static uint32_t nFail = 0;
    if (connected) { nFail = 0; tConnect = tPoll = millis(); }
    else if (nFail++ % 10 == 1) busDiag();  // 1秒後、以後は約5秒ごと
    return;
  }

  bool ok = true;
  if (pressed) {
    uint8_t amp[2];
    outputAmp(amp);
    bool changed = amp[0] != sentAmp[0] || amp[1] != sentAmp[1];
    // 押し始め、振幅の変更時、および500msごと（基板側リセットからの復帰と接続確認）に送る
    if (!playing || (changed && now - tAmp >= 20) || now - tAmp >= 500) {
      ok = writeAll(CMD_PLAY, amp);
      if (ok) {
        if (!playing || changed) Serial.printf("PLAY AMP1=%u AMP2=%u\n", amp[0], amp[1]);
        playing    = true;
        sentAmp[0] = amp[0];
        sentAmp[1] = amp[1];
        tAmp = tPoll = now;
      }
    }
  } else if (playing) {
    const uint8_t stop = CMD_STOP;
    ok = regWrite(R_CMD, &stop, 1);
    for (int i = 0; i < 5 && !ok; i++) {  // 停止は確実に届ける
      delay(2);
      ok = regWrite(R_CMD, &stop, 1);
    }
    if (ok) {
      playing = false;
      tPoll   = now;
      Serial.println("STOP");
    }
  } else if (now - tPoll >= 500) {
    // 待機中：接続確認を兼ねて STOP と AMP_ON を交互に送る
    static bool flip = false;
    flip = !flip;
    const uint8_t c = flip ? CMD_STOP : CMD_AMP_ON;
    ok    = regWrite(R_CMD, &c, 1);
    tPoll = now;
  }

  if (ok && !ready) {
    uint32_t dt = now - tConnect;
    if (!canRead) {
      ready = dt >= 400 && dt < 0x80000000u;
    } else if (dt >= 300 && dt < 0x80000000u) {
      uint8_t st = 0;
      ok    = regRead(R_STATUS, &st, 1);
      ready = st & ST_AMP_READY;
    }
  }
  if (!ok) {
    Serial.println("HapticUNIT: communication lost, retrying");
    connected = false;  // 次の接続時に driverInit() がSTOPを送る
    tPoll     = now - 500;
  }
}

// ======================= 表示 =======================
static void drawHeader() {
  canvas.createSprite(HEADER.w, HEADER.h);
  canvas.fillScreen(TFT_BLACK);
  canvas.setFont(&fonts::FreeSansBold9pt7b);
  canvas.setTextDatum(middle_left);
  uint8_t amp[2];
  bool limited = outputAmp(amp);
  canvas.setTextColor(limited ? TFT_YELLOW : TFT_WHITE);
  canvas.drawString(limited ? "LIMIT" : "OUT", 6, 13);
  canvas.setFont(&fonts::FreeSans9pt7b);
  char s[32];
  snprintf(s, sizeof(s), "%.2f + %.2f Vpk", amp[0] * VPEAK_FS / 255, amp[1] * VPEAK_FS / 255);
  canvas.drawString(s, 70, 13);
  canvas.setTextDatum(middle_right);
  const char* st = !connected ? "NO UNIT" : ready ? "READY" : "WAIT";
  canvas.setTextColor(!connected ? TFT_RED : ready ? TFT_GREEN : TFT_YELLOW);
  canvas.drawString(st, 314, 13);
  canvas.pushSprite(HEADER.x, HEADER.y);
  canvas.deleteSprite();
}

static void drawSlider(const Slider& s) {
  canvas.createSprite(s.area.w, s.area.h);
  canvas.fillScreen(TFT_BLACK);
  canvas.setTextColor(s.color);
  canvas.setFont(&fonts::FreeSansBold12pt7b);
  canvas.setTextDatum(top_left);
  canvas.drawString(s.label, 8, 2);
  canvas.setTextDatum(top_right);
  canvas.setTextColor(TFT_WHITE);
  char t[32];
  snprintf(t, sizeof(t), "%d%%  (%d)", (s.value * 100 + AMP_MAX / 2) / AMP_MAX, s.value);
  canvas.drawString(t, 312, 2);
  const int y  = 44;
  const int kx = TRACK_X + s.value * TRACK_W / AMP_MAX;
  canvas.fillRoundRect(TRACK_X, y - 4, TRACK_W, 8, 4, TFT_DARKGREY);
  if (kx - TRACK_X >= 8) canvas.fillRoundRect(TRACK_X, y - 4, kx - TRACK_X, 8, 4, s.color);
  canvas.fillCircle(kx, y, KNOB_R, TFT_WHITE);
  canvas.fillCircle(kx, y, KNOB_R - 3, s.color);
  canvas.pushSprite(s.area.x, s.area.y);
  canvas.deleteSprite();
}

static void drawButton() {
  const bool on  = pressed && playing;
  uint16_t   col = !connected ? TFT_DARKGREY : on ? TFT_RED : TFT_NAVY;
  M5.Display.fillRoundRect(BUTTON.x, BUTTON.y, BUTTON.w, BUTTON.h, 12, col);
  M5.Display.drawRoundRect(BUTTON.x, BUTTON.y, BUTTON.w, BUTTON.h, 12, TFT_WHITE);
  M5.Display.setFont(&fonts::FreeSansBold18pt7b);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.drawString(on ? "ON" : "PUSH", BUTTON.x + BUTTON.w / 2, BUTTON.y + BUTTON.h / 2);
}

// 変化した部分だけ描き直す
static void updateDisplay() {
  static int pv[2] = {-1, -1};
  static int pHeader = -1, pButton = -1;
  bool moved = false;
  for (int i = 0; i < 2; i++) {
    if (pv[i] == sliders[i].value) continue;
    pv[i] = sliders[i].value;
    drawSlider(sliders[i]);
    moved = true;
  }
  int h = connected | (ready ? 2 : 0);
  if (moved || h != pHeader) { pHeader = h; drawHeader(); }
  int b = connected | ((pressed && playing) ? 2 : 0);
  if (b != pButton) { pButton = b; drawButton(); }
}

// ======================= タッチ =======================
// 触れ始めた位置（base）で操作対象を決めるので、指が多少ずれても操作が続く
static void readTouch() {
  bool btn = false;
  int  n   = M5.Touch.getCount();
  for (int i = 0; i < n; i++) {
    auto t = M5.Touch.getDetail(i);
    if (!t.isPressed()) continue;
    if (BUTTON.contains(t.base_x, t.base_y)) btn = true;
    for (auto& s : sliders) {
      if (!s.area.contains(t.base_x, t.base_y)) continue;
      int v   = ((t.x - TRACK_X) * AMP_MAX + TRACK_W / 2) / TRACK_W;
      s.value = constrain(v, 0, AMP_MAX);
    }
  }
  pressed = btn;
}

// ======================= main =======================
void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;
  cfg.output_power    = true;   // PORT Aの5Vを出力（HapticUNITへ給電）
  cfg.internal_spk    = false;
  cfg.internal_mic    = false;
  cfg.internal_imu    = false;
  M5.begin(cfg);
  // 既定の向き（Core2は横長 320x240）をそのまま使う。縦長になる場合だけ90度回す
  if (M5.Display.width() < M5.Display.height()) {
    M5.Display.setRotation(M5.Display.getRotation() ^ 1);
  }
  M5.Display.fillScreen(TFT_BLACK);
  Serial.printf("HapticUnit_tester: VDD=%.1fV full-scale=%.2fVpk AMP_MAX=%d\n", DRV_VDD, VPEAK_FS, AMP_MAX);
}

void loop() {
  M5.update();
  readTouch();
  driverTask();
  updateDisplay();
  delay(2);
}
