# HapticUnit_tester

HapticUNIT（STC8G1K08A＋HT8693、AFT14A903A 駆動基板）のテスト用FW。
M5Stack Core2、PlatformIO＋M5Unified。

## 接続

Core2 の PORT A（赤）と HapticUNIT の CN2 を Grove ケーブルで接続（給電も PORT A の 5V から）。
CN1 は書き込み用（RXD/TXD）なので接続しない。

| Core2 PORT A | HapticUNIT CN2 |
|---|---|
| G33 | 1: SCL |
| G32 | 2: SDA |
| 5V | 3: +5V |
| GND | 4: GND |

**注意**：HapticUNIT の I2C は 5V プルアップ（R1/R2、およびSTC8Gの内蔵プルアップ）で、
Core2（ESP32）の IO は 3.3V 系。直結は ESP32 の規格外なので、レベル変換を入れるのが安全。

## 使い方

- スライダ：160Hz / 320Hz の振幅。100% で約 3.0Vpeak（計算値）。カッコ内は AMP レジスタの値
- PUSH：押している間だけ出力、離すと停止。押したままスライダも動かせる（2点タッチ）
- 上段：実際に出力する振幅（160Hz + 320Hz、計算値）と基板の状態
  - `NO UNIT` 基板が見つからない / `WAIT` アンプ起動待ち（約0.3秒） / `READY` 準備完了
  - `LIMIT` 合計が上限を超えたため、比率を保って縮小して出力中

## 振幅の上限

基板は 5V 動作なので、AMP1+AMP2=255 では約 4.6Vpeak になり、AFT14A903A の駆動電圧 3V を超える。
このため AMP1+AMP2 を 166（約 3.0Vpeak）までに制限している。
`platformio.ini` の `build_flags` で `DRV_VDD`（電源電圧）と `VPEAK_MAX`（上限）を変更できる。

3V はカタログでは「矩形波 3パルス」の条件での値で、連続駆動の定格は記載がない。
大きい振幅で長時間押し続けないこと。

## 基板側FWの版

基板側FWは **FW_VER 0x02 以降**を使うこと。0x01 はアンプがオンの間、振幅0でも約400Hzで振動し続ける。
版は接続時にシリアルモニタへ表示される。

## ビルド

```sh
pio run -t upload
pio device monitor
```

## I2C の実装

- PORT A は `Wire`（I2C0）だけで扱う。`M5.begin()` の後に `Wire.end()` → `Wire.begin(M5.getPin(port_a_sda), M5.getPin(port_a_scl), 50000)`（M5Stack 公式サンプルと同じ方式）
- `M5.Ex_I2C` は同じ I2C0 を使うので、`Wire` と混在させない
- 画面・タッチ・電源ICは M5Unified が I2C1（G21/G22）で扱うので干渉しない

`NO UNIT` のときは、シリアルモニタ（115200bps）に切り分け用の情報が約5秒ごとに出る。

| 表示 | 考えられる原因 |
|---|---|
| `G32(SDA)=L` または `G33(SCL)=L` | 5V が来ていない、ケーブル、CN1/CN2 の挿し間違い、基板側FWが未書き込み |
| `scan: none` | 基板側FWが動いていない、SDA/SCL の入れ違い |
| `scan: 0xXX`（0x5D 以外） | 基板のI2Cアドレスが変更されている（EEPROM の保存値） |

### 読み出しができない場合（write-only mode）

出力の操作は書き込みだけで行うので、基板からの読み出しに失敗しても動作する。
その場合は `[BB]` で始まる診断（GPIO で1ビットずつ読み出した結果）を接続時に表示する。
正常なら `addr+R=ACK data=01 A7`。
