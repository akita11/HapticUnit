# HapticUNIT

ALPS ALPINE の振動素子 HAPTIC™ Reactor **AFT14A903A** を駆動する I2C 接続の小型基板です。
AFT14A903A は水平方向 160Hz・垂直方向 320Hz に共振点を持ち、この2つの周波数の正弦波を
**振幅と位相を独立に制御して合成**することで、クリック・ノック・ざらつきなどの多様な触覚を提示できます。

```
y(t) = A1·sin(θ) + A2·sin(2θ + φ)      θ = 2π·f1·t（f1 既定 160.0Hz、2倍波 = 320Hz）
```

ホストは I2C でパラメータとコマンドを書き込むだけで、波形生成（DDS）・エンベロープ・
アンプの電源制御は基板上のマイコン（STC8G1K08A）が行います。

```
Host ──I2C──▶ STC8G1K08A ──PWM 10bit──▶ RC LPF/分圧 ──▶ HT8693 (Class D) ──▶ AFT14A903A
  (CN2)        DDS 16.2kHz   (P5.5)                        ▲  BTL出力 (J1)
                    └───────── P3.1 (CTRL: 動作 / シャットダウン) ─┘
```

## リポジトリ構成

```
HapticUnit/
├── PCB/                         基板データ（KiCad 9）
│   ├── HapticUNIT.kicad_sch     回路図
│   ├── HapticUNIT.kicad_pcb     基板
│   ├── HapticUNIT.kicad_pro
│   └── HapticUNIT_sch.pdf       回路図（PDF）
├── FW/                          基板側ファームウェア（STC8G1K08A、SDCC）
│   ├── Makefile
│   ├── src/main.c               ファームウェア本体（FW_VER 0x02）
│   ├── src/stc8g.h              SFR 定義
│   ├── src/main_fw01_backup.c   旧版（FW_VER 0x01、参考用）
│   └── test/AFT_I2C_Test/       Arduino UNO R3 用 I2C テストスケッチ
└── HapticUnit_tester_Core2/     M5Stack Core2 用テスト FW（PlatformIO + M5Unified）
```

---

## 1. ハードウェア仕様

### 1.1 基板

| 項目 | 内容 |
|---|---|
| 外形 | 22.6 × 28.0 mm、2層、t = 1.6 mm |
| 実装 | 表面に全 SMD 部品と CN2・J1、裏面に CN1 |
| 電源 | **+5V**（CN2 または CN1 の 3番ピン）、U1・U2 共通 |
| ホスト I/F | I2C スレーブ（7bit アドレス 0x5D）、Grove コネクタ |
| 出力 | HT8693 BTL 出力（D級）、AFT14A903A（8Ω）を直結 |

### 1.2 部品表

| Ref | 値 / 型番 | フットプリント | 用途 |
|---|---|---|---|
| U1 | STC8G1K08A | DFN-8 3×3mm（0.5mm ピッチ） | 1T 8051 マイコン。DDS・PWM・I2C スレーブ |
| U2 | HT8693 | SOP-8-EP | D/AB 級モノラルアンプ（D級固定で使用） |
| CN1 | Grove（縦型、裏面） | CON_GROVE_V | 書き込み用（UART） |
| CN2 | Grove（横型） | CON_GROVE_H | ホスト接続（I2C＋電源） |
| J1 | 1×2 ピンソケット 2.54mm | — | AFT14A903A 接続 |
| R6 | 10kΩ | 0603 | PWM → 分圧＋LPF |
| R7 | 1kΩ | 0603 | 分圧の下側 |
| C5 | 0.1µF | 0603 | LPF（fc ≈ 1.7kHz） |
| C3, C4 | 0.1µF | 0603 | HT8693 入力結合（CIN） |
| R3, R4 | 56kΩ | 0603 | HT8693 入力抵抗（RIN） |
| R5 | 100kΩ | 0603 | CTRL プルダウン |
| R1, R2 | 4.7kΩ（**未実装**） | 0603 | I2C プルアップ（通常は STC8G の内蔵プルアップを使用） |
| C1 / C2 | 10µF / 0.1µF | 1206 / 0603 | 電源パスコン |

### 1.3 コネクタ

**CN2：ホスト接続（I2C）**

| ピン | 信号 |
|---|---|
| 1 | SCL |
| 2 | SDA |
| 3 | +5V |
| 4 | GND |

**CN1：書き込み用（UART）**

| ピン | 信号 | USB シリアル側 |
|---|---|---|
| 1 | RXD（U1 P3.0） | TX |
| 2 | TXD（U1 P3.1、アンプ CTRL と共用） | RX |
| 3 | +5V | 5V |
| 4 | GND | GND |

**J1：AFT14A903A**

| ピン | 信号 |
|---|---|
| 2 | OUT+ |
| 1 | OUT− |

### 1.4 マイコン（U1）のピン割り当て

| ピン | ポート | 機能 | モード |
|---|---|---|---|
| 1 | P5.4 | 未使用（RST のまま） | — |
| 2 | VCC | +5V | — |
| 3 | P5.5 | PWM 出力（PCA CCP2_3、10bit） | プッシュプル |
| 4 | GND | GND | — |
| 5 | P3.0 | ISP RxD | 準双方向 |
| 6 | P3.1 | HT8693 CTRL（1 = 動作・ACF Off / 0 = シャットダウン）／ ISP TxD | プッシュプル |
| 7 | P3.2 | I2C SCL | オープンドレイン＋内蔵プルアップ |
| 8 | P3.3 | I2C SDA | オープンドレイン＋内蔵プルアップ |

- PWM は CCP_S=10 で CCP2 を P5.5 に出しています。このとき CCP0/CCP1 も P3.2/P3.3 に割り当てられますが、
  チャンネル0/1 は無効にしているので I2C には影響しません。
- CTRL は ISP の TxD と共用です。書き込み中や電源投入直後はアンプがオンになることがありますが、
  アンプ入力は R7（1kΩ）で GND に保たれているので鳴りません。FW 起動後すぐにシャットダウンします。

### 1.5 アナログ部

| 項目 | 値 |
|---|---|
| PWM | 10bit、キャリア ≈ 32.4kHz（FOSC 33.1776MHz / 1024） |
| 分圧比 | R7 / (R6 + R7) = 1/11 |
| LPF | 約 0.91kΩ × C5 0.1µF → fc ≈ 1.7kHz |
| 入力 HPF | RIN 56kΩ × CIN 0.1µF → fc ≈ 28Hz |
| HT8693 ゲイン（D級） | ≈ 1150kΩ / RIN ≈ 20.5倍（26dB） |
| フルスケール出力（VDD = 5V） | AMP1 + AMP2 = 255 で **約 4.6Vpeak** |

- HT8693 は ABD = High（D級固定）、CTRL = High（5V）で ACF Off にしています。
- ゲインはデータシートの「約」の値による計算値です。正確な振幅が必要な場合は実測してください。

### 1.6 出力振幅の上限（重要）

5V 動作では、フルスケール（AMP1 + AMP2 = 255）の出力が約 4.6Vpeak になり、
AFT14A903A の駆動電圧 3V を超えます。**ファームウェアは振幅を制限しないので、ホスト側で
AMP1 + AMP2 ≤ 166（約 3.0Vpeak）に抑えてください。**

| AMP1 + AMP2 | 出力（計算値） |
|---|---|
| 255 | 約 4.6 Vpeak |
| 166 | 約 3.0 Vpeak |
| 100 | 約 1.8 Vpeak |

AFT14A903A の 3V はカタログ上「矩形波 3パルス」の条件での値で、連続駆動の定格は記載がありません。
大きな振幅で長時間連続駆動しないでください。3Vpeak・8Ω でのピーク電流は約 0.38A です。

### 1.7 I2C のプルアップ

- SCL/SDA は STC8G の内蔵プルアップ（約 4.1kΩ、**5V** へ）で引き上げています。R1/R2 は未実装です。
- FW 起動前（電源投入直後・書き込み中）はプルアップされません。
- ホストが **3.3V 系**（ESP32、M5Stack など）の場合、バスが 5V に引き上げられるので、
  厳密にはレベル変換が必要です（ESP32 の I/O の規格外）。

---

## 2. ファームウェア仕様

### 2.1 概要

| 項目 | 内容 |
|---|---|
| マイコン | STC8G1K08A、内蔵 IRC 33.1776MHz |
| コンパイラ | SDCC 4.x（mcs51、small model） |
| 波形生成 | Timer0 割り込み 16.2kHz（PWM 周期のちょうど2倍で位相固定）で DDS → PCA 10bit PWM |
| 位相 | 16bit 位相アキュムレータ1本。320Hz 側は `2θ + φ` で求め、2成分の位相関係を固定 |
| 正弦テーブル | 1/4 波 65点（振幅127）。乗算は 8×8 の `MUL AB` のみで、割り込み内にライブラリ呼び出しなし |
| 出力 | 10bit：`PWM = 512 + (A1·sin + A2·sin) >> 6`（±506）／8bit：`128 + … >> 8`（±126）。クリップなし |
| PWM 更新 | 割り込みの先頭で前回計算した値を書き込み、PWM 周期の先頭付近に更新タイミングを固定 |
| 制御周期 | 1ms（エンベロープ、バースト時間、アンプ起動待ち） |
| 割り込み優先度 | I2C を最優先（連続読み出しの応答を間に合わせるため）。PCA の PWM 比較値はバッファされるので Timer0 は待たせてよい |
| 不揮発設定 | EEPROM（IAP）先頭セクタに I2C アドレス・f1・RAMP を保存（マジック＋チェックサム付き。不正なら既定値で起動） |
| コードサイズ | 約 2.4KB / 8KB |
| 版数 | **FW_VER 0x02**（0x01 は振幅0でも約400Hzで振動し続ける不具合あり） |

### 2.2 I2C 通信

- 7bit アドレス：**0x5D**（EEPROM に保存した値が優先）
- 書き込み：`S | 0x5D+W | reg | data0 | data1 … | P`（アドレス自動インクリメント）
- 読み出し：`S | 0x5D+W | reg | Sr | 0x5D+R | data0 … | NAK | P`
- 1回のトランザクションで書いた値は **STOP で一括反映**されます（パラメータ → CMD の順）。
- クロックは 100kHz 以下を推奨します（テスト FW は 50kHz）。

### 2.3 レジスタマップ

| アドレス | 名前 | R/W | 内容 | 既定値 |
|---|---|---|---|---|
| 0x00 | CMD | W | コマンド（2.4）。STOP で実行 | — |
| 0x01 | AMP1 | RW | 160Hz 成分の振幅 0–255 | 200 |
| 0x02 | AMP2 | RW | 320Hz 成分の振幅 0–255（AMP1+AMP2 > 255 は比率を保って縮小） | 0 |
| 0x03 | PHASE | RW | 320Hz 成分の位相 φ、0–255 = 0–360° | 0 |
| 0x04 | F1_L | RW | 基本周波数 f1 [0.1Hz] 下位バイト | 1600 |
| 0x05 | F1_H | RW | 同 上位バイト（50.0–600.0Hz、2倍波は常に 2×f1） | |
| 0x06 | RAMP | RW | 立ち上がり／立ち下がり時間 [ms]、0 = 即時 | 2 |
| 0x07 | DUR | RW | PLAY_BURST の持続時間 [ms] 1–255 | 20 |
| 0x08 | STATUS | R | b0 PLAYING / b1 AMP_ON / b2 AMP_READY / b3 PLAY_PENDING | |
| 0x09 | I2CADDR | RW | 新しい I2C アドレス（CMD_SAVE で反映・保存、0x08–0x77） | 0x5D |
| 0x0E | FW_VER | R | ファームウェア版数 | 0x02 |
| 0x0F | DEV_ID | R | デバイス ID | 0xA7 |

AMP1・AMP2・PHASE・F1 は再生中に書き換えると、次の 1ms ティックから反映されます。
既定値の AMP1 = 200 は 5V 動作で約 3.6Vpeak になるので、使用前に必ず書き換えてください。

### 2.4 コマンド（0x00 に書き込み）

| 値 | 名前 | 動作 |
|---|---|---|
| 0x00 | STOP | RAMP で減衰して停止（アンプは動作のまま） |
| 0x01 | PLAY | 連続再生（STOP まで） |
| 0x02 | PLAY_BURST | DUR [ms] 再生して減衰 |
| 0x10–0x14 | PRESET n | プリセットをレジスタに読み込んでバースト再生（下表） |
| 0x5A | AMP_SHUTDOWN | 減衰・停止後に HT8693 をシャットダウン |
| 0xA5 | AMP_ON | HT8693 を起動。約 300ms 後に AMP_READY |
| 0xE0 | SAVE | I2CADDR・F1・RAMP を EEPROM に保存し、アドレスを即時変更（停止中のみ） |
| 0xE1 | DEFAULTS | レジスタを既定値に戻す（EEPROM は変更しない） |

- アンプは**起動時シャットダウン**です。停止中に PLAY 系コマンドを受けると自動で起動し、
  準備ができてから再生します（その間 STATUS b3 = 1）。
- HT8693 は起動に約 280ms かかります。応答を速くしたい場合は使い始めに AMP_ON し、
  長く使わないときだけ AMP_SHUTDOWN してください。

**プリセット**（振幅は 5V 動作では大きめです。PRESET の振幅は上限処理されません）

| CMD | 名称 | AMP1 | AMP2 | PHASE | RAMP | DUR |
|---|---|---|---|---|---|---|
| 0x10 | 鋭いクリック | 0 | 255 | 0 | 0 | 8 |
| 0x11 | 軽いティック | 0 | 120 | 0 | 0 | 5 |
| 0x12 | 柔らかいバンプ | 255 | 0 | 0 | 2 | 30 |
| 0x13 | 重いノック | 170 | 85 | 0 | 1 | 40 |
| 0x14 | ざらついたバズ | 128 | 127 | 64 | 10 | 200 |

### 2.5 使用例

```
# アンプ起動（約300ms後に READY）
write [0x00] 0xA5

# 160Hz:320Hz = 2:1（合計 150 ≒ 2.7Vpeak）、位相 90° で連続再生
write [0x00] 0x01, 100, 50, 64      ← CMD, AMP1, AMP2, PHASE を1トランザクションで

# 停止
write [0x00] 0x00

# 30ms のバースト（320Hz のみ）
write [0x01] 0, 120, 0              ← AMP1, AMP2, PHASE
write [0x07] 30                     ← DUR
write [0x00] 0x02

# 共振周波数を 163.5Hz に補正して保存
write [0x04] 0x63, 0x06             ← 1635 = 0x0663
write [0x00] 0xE0

# アンプをシャットダウン
write [0x00] 0x5A
```

Arduino（Wire）での例：

```cpp
void hapticWrite(uint8_t reg, const uint8_t* d, uint8_t n) {
  Wire.beginTransmission(0x5D);
  Wire.write(reg);
  Wire.write(d, n);
  Wire.endTransmission();
}

uint8_t on[] = {0xA5};
hapticWrite(0x00, on, 1);            // アンプ起動
delay(300);
uint8_t play[] = {0x01, 100, 50, 64};
hapticWrite(0x00, play, 4);          // 連続再生
```

---

## 3. ファームウェアのビルドと書き込み

必要なツール：SDCC（`sdcc`、`packihx`）、書き込みに stcgal（`pip install stcgal`）。
macOS では `brew install sdcc` で入ります。

```sh
cd FW
make                                   # build/STC8G1K08A/aftdrv.hex
make flash PORT=/dev/cu.usbserial-xxxx # stcgal で書き込み（IRC を 33.1776MHz に設定）
make size                              # メモリ使用量
```

- USB シリアル（5V または 3.3V）を **CN1** につなぎ、書き込みコマンドを実行してから基板の電源を入れ直すと書き込みが始まります。
- `FOSC`（既定 33177600）は書き込み時の IRC 周波数と一致させてください。STC-ISP を使う場合も 33.1776MHz に設定します。
- EEPROM の割り当てを設定する型番では、STC-ISP で 1セクタ（512B）以上を EEPROM に割り当ててください。割り当てがないと SAVE が効かず、毎回既定値で起動します。
- Makefile の変数：

| 変数 | 既定値 | 内容 |
|---|---|---|
| `MCU` | STC8G1K08A | `STC8G2K32S4` / `STC8G2K64S4` で評価ボード用のテストビルド（3.1節） |
| `FOSC` | 33177600 | IRC 周波数 [Hz] |
| `I2C_ADDR` | 0x5D | 既定の I2C アドレス（EEPROM の保存値が優先） |
| `PWM_BITS` | 10 | 10（キャリア 32.4kHz）または 8（キャリア ≈ 130kHz、STC8G1K08A のみ） |
| `PORT` | /dev/ttyUSB0 | 書き込みに使うシリアルポート |
| `STCGAL_PROTO` | auto | stcgal のプロトコル（うまくいかない場合は `stc8g` など） |

  内蔵プルアップを無効にする場合は `src/main.c` の `I2C_PULLUP` を 0 にします。
- macOS で `make` が Xcode のエラーになる場合は、`sudo xcode-select --switch /Library/Developer/CommandLineTools` で Command Line Tools を使うよう切り替えてください。

### 3.1 テスト用ビルド（STC8G2K32S4）

`make MCU=STC8G2K32S4`（STC8G2K64S4 も可）で、STC8G2K シリーズの評価ボードで試せる版をビルドできます。
出力は `build/<MCU名>/aftdrv.hex` です。I2C・ISP のピンは本番と同じですが、STC8G2K シリーズには
P5.5 がないため、PWM と CTRL のピンが異なります。

| 機能 | STC8G1K08A（本番） | STC8G2K32S4（テスト） |
|---|---|---|
| I2C SCL / SDA | P3.2 / P3.3（I2C_S=00） | P3.2 / P3.3（SCL_4/SDA_4、I2C_S=11） |
| PWM 出力 | P5.5：PCA CCP2_3、10bit | P3.1：15bit 拡張 PWM の PWM31（周期 1024 = 32.4kHz） |
| HT8693 CTRL | P3.1（ISP TxD と共用） | P3.4 |
| ISP | P3.0 / P3.1 | P3.0 / P3.1 |

- 拡張 PWM は比較値（T1）がバッファされないため、Timer0 の周期を PWM 周期のちょうど2倍にして位相を固定し、
  PWM カウンタが 0 に戻った直後に T1 を書き込みます。書き込み時刻（カウンタ ≈ 50）より T1 が小さくならないよう、
  出力範囲を 117〜1003 にしています（フルスケールが本番の約 0.88 倍、約 −1.2dB）。
- この版のみ Timer0 の割り込みを最優先にしています。
- `PWM_BITS=8` は STC8G1K08A 用のみです。STC8G2K32S4 の EEPROM は 32KB 固定で、SAVE はそのまま使えます。

---

## 4. テスト用プログラム

### 4.1 M5Stack Core2 用テスト FW（HapticUnit_tester_Core2）

タッチパネルのスライダで 160Hz / 320Hz の振幅を変えながら、触覚を確かめるための FW です。
詳細は [HapticUnit_tester_Core2/README.md](HapticUnit_tester_Core2/README.md) を参照してください。

**接続**：Core2 の PORT A（赤）と HapticUNIT の **CN2** を Grove ケーブルでつなぎます。
電源も PORT A の 5V から供給します。CN1 は書き込み用なのでつなぎません。

| Core2 PORT A | HapticUNIT CN2 |
|---|---|
| G33 | 1: SCL |
| G32 | 2: SDA |
| 5V | 3: +5V |
| GND | 4: GND |

**ビルドと書き込み**

```sh
cd HapticUnit_tester_Core2
pio run -t upload
pio device monitor      # 115200bps、接続時に FW 版数や診断情報を表示
```

**操作**

- スライダ：160Hz / 320Hz の振幅（100% で約 3.0Vpeak の計算値）
- PUSH：押している間だけ出力。押したままスライダも動かせます（2点タッチ）
- 上段表示：実際の出力振幅（計算値）と基板の状態
  - `NO UNIT` 基板が見つからない / `WAIT` アンプ起動待ち / `READY` 準備完了
  - `LIMIT` 合計が上限を超えたため、比率を保って縮小して出力中

AMP1 + AMP2 は 166（約 3.0Vpeak）までに制限しています。`platformio.ini` の `build_flags` で
`DRV_VDD`（基板の電源電圧）と `VPEAK_MAX`（上限）を変えられます。
platform は Arduino-ESP32 3.3.9 / ESP-IDF 5.5.4 に固定しています（4.0.0 では M5Unified がビルドできないため）。

### 4.2 Arduino UNO R3 用 I2C テストスケッチ（FW/test/AFT_I2C_Test）

PC のシリアルモニタからコマンドで基板を操作・試験するスケッチです。

**接続**：UNO R3 も HapticUNIT も 5V 系なので直結できます。

| UNO R3 | HapticUNIT CN2 |
|---|---|
| A5 (SCL) | 1: SCL |
| A4 (SDA) | 2: SDA |
| 5V | 3: +5V |
| GND | 4: GND |

- スケッチ先頭のコメントには 3.3V 版基板の頃の接続（レベル変換）が書かれていますが、現在の 5V 版では不要です。
- `Wire.begin()` が有効にする ATmega328P の内部プルアップは、スケッチ内で無効にしています。
  プルアップは基板側（STC8G の内蔵プルアップ）で足ります。

**使い方**：シリアルモニタを 115200bps・改行コード LF で開き、`help` でコマンド一覧を表示します。
数値は10進または 0x 付き16進で入力します。

| 種類 | コマンド |
|---|---|
| バス・レジスタ | `scan` `info` `st` `r <reg> [n]` `w <reg> <b0> …` `addr <a>` |
| アンプ | `on`（起動して READY までの時間を表示）、`sd`（シャットダウン） |
| 再生 | `play [a1 a2 ph]` `stop` `burst <ms> [a1 a2 ph]` `preset <n>` |
| パラメータ | `set <a1> <a2> <ph>` `f <Hz>` `ramp <ms>` |
| 体感確認 | `sweep [ms]`（位相を一周）、`mix [ms]`（振幅比を変化）。キー入力で停止 |
| 自動試験 | `test`（ID・レジスタ読み書き・アンプ起動時間・バースト・プリセット・自動起動・シャットダウンの12項目） |
| 保存 | `save` `default` |

> 注意：`test`、`sweep`、`mix`、`preset` は AMP1 + AMP2 が 166 を超える振幅（最大 255 ≒ 4.6Vpeak）を使います。
> 5V 版で使う場合は短時間にとどめるか、スケッチの振幅を小さくしてください。

---

## 5. 注意事項

- **出力振幅**：5V 動作ではフルスケールが AFT14A903A の駆動電圧を超えます。ホスト側で AMP1 + AMP2 ≤ 166 に制限してください（1.6節）。
- **I2C のレベル**：バスは 5V にプルアップされます。3.3V 系のホストはレベル変換を入れるのが安全です。
- **FW の版**：FW_VER 0x02 以降を使ってください（DEV_ID 0xA7、FW_VER は 0x0E 番地で確認できます）。
- **アンプの起動時間**：シャットダウンからの起動に約 280ms かかります。

## 6. 変更履歴

- **FW_VER 0x02**
  - 10bit PWM の更新時に `PCA_PWM2` の XCCAP2L（現在の比較値の上位2bit）を 0 で上書きしていたのを修正。
    アンプがオンの間、振幅0でも約400Hzの振動が出続ける原因だった。
  - Timer0 の周期を PWM 周期のちょうど2倍（2048クロック）にし、PWM レジスタの書き込みを周期の先頭付近に固定。
  - I2C 割り込みを最優先に変更。連続読み出しの2バイト目以降が 100kHz で間に合わないことがあったため。
- **FW_VER 0x01**：初版（`FW/src/main_fw01_backup.c`）。

## ライセンス

MIT License（[LICENSE](LICENSE)）
