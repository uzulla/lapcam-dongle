# lapcam-dongle

[lapcam](https://github.com/uzulla/lapcam) に車と RaceBox の情報を送り込むインフォメーションコレクタ。
[MeatPi WiCAN OBD](https://docs.meatpi.com/wican-obd/) (ESP32-C3) に書き込む自作ファームウェアで、OBD-II ポートに挿した 1 台が次の 2 つを Wi-Fi の UDP ブロードキャスト (1 データグラム 1 JSON) で流す。

```
車の ECU  --CAN (OBD-II)--┐
                          ├─ WiCAN OBD (このファームウェア) --Wi-Fi UDP--> lapcam の osd-feed
RaceBox Mini --BLE--------┘
```

| 送るもの | ポート | 中身 |
|---|---|---|
| RaceBox | 5005 | `type: "racebox"` (GPS・速度・G・ジャイロ、最大 25 件/秒) と `type: "status"` (1 秒ごと)。[esp32-racebox-bridge](https://github.com/uzulla/esp32-racebox-bridge) と同じ形式なので、lapcam 側は今の設定のまま受けられる |
| OBD | 5006 | `type: "obd"` (回転数・スロットル開度・アクセル開度など)。ポーリング 1 周ごとに 1 件 |

RaceBox / Wi-Fi / BLE 設定の部分は esp32-racebox-bridge から持ってきたもの (表示と SD ログは無い)。

## 状態

- 実機 (WiCAN OBD v3.00) で起動し、RaceBox Mini に BLE で繋がって 25 件/秒を受けるところまで確認済み
- **OBD は車に繋いで試していない**。確認できているのはホスト上のユニットテスト (ECU を模したもの) と、車に繋がない時に `no_answer` になることだけ
- Wi-Fi に繋いで UDP が lapcam に届くところも未確認
- **エンジンを切った車に挿しっぱなしにしない**。省電力 (電圧を見て眠る) をまだ入れていないので、Wi-Fi と BLE が動き続けてバッテリーを減らす

## OBD のデータグラム

```json
{"type":"obd","seq":7,"proto":"can11/500","ecu":"7E8","rpm":3250,"throttle_pct":45.1,"pedal_pct":100.0,
 "speed_kmh":123,"load_pct":50.2,"coolant_c":90,"intake_c":-10,"ecu_v":13.85,"batt_v":13.8}
```

- 値は ECU が対応している PID だけが入る (対応は起動時に ECU に尋ねる)。20 秒以上答えの無い値は外す
- `batt_v` は OBD コネクタの電源電圧 (WiCAN の ADC)。`proto` は ID の長さとビットレート (kbit/s)、`ecu` は答えている ECU の CAN ID
- ECU が答えなくなる (イグニッション OFF) とデータグラム自体が止まる。受ける側は途切れで判断する

| メンバー | PID | 頻度 | |
|---|---|---|---|
| `rpm` | 0C | 毎周 | 回転数 |
| `throttle_pct` | 11 | 毎周 | スロットルバルブの開度 |
| `pedal_pct` | 49 | 毎周 | アクセルペダルの位置 (D) |
| `speed_kmh` `load_pct` `map_kpa` | 0D 04 0B | 交代で | 車速、エンジン負荷、吸気圧 |
| `coolant_c` `intake_c` `oil_c` `timing_deg` `maf_gps` `fuel_pct` `baro_kpa` `ecu_v` `ambient_c` | 05 0F 5C 0E 10 2F 33 42 46 | ゆっくり交代で | 水温、吸気温、油温、点火時期、吸入空気量、燃料残量、大気圧、ECU の電圧、外気温 |

1 周は「毎周の PID 全部 + それ以外から 1 つ (3 回に対して 1 回がゆっくりの組)」。1 回の問い合わせに ECU が何 ms で答えるかで周期が決まる (車で未計測)。PID の表は `firmware/components/obd/obd.cpp` の `kPids`。

### 車のバスに対する振る舞い

- 送る前にまず 300 ms、何も送らずに (ACK も返さずに) 聞く。別のビットレートで通信が流れていたら送信しない (`wrong_bitrate`)
- 送るのはサービス 01 (現在値の読み出し) の問い合わせだけ。最初の 1 回は全 ECU 宛て (11 bit の `7DF`、答えが無ければ 29 bit の `18DB33F1`)、以後は最初に答えた中で ID のいちばん小さい ECU だけに送る
- 誰も答えない間は、問い合わせの間隔を 1 秒から 8 秒まで延ばす
- ビットレートは 500 kbit/s 固定 (`idf.py menuconfig` の "lapcam-dongle" で変えられる)

## lapcam 側の設定

RaceBox の分は SD カードの `osd-feed.json` に最初から入っている `racebox` の source がそのまま受ける。OBD を出すには source を足してテンプレートから参照する:

```json
"sources": {
  "obd": { "type": "udp", "listen": ":5006", "match": { "type": "obd" }, "stale_ms": 1000 }
},
"slots": {
  "textfile2": { "template": "{{if .obd.ok}}{{lpad 5 .obd.rpm}} rpm  TH {{bar 10 .obd.throttle_pct}}{{else}}OBD --{{end}}" }
}
```

## ビルドと書き込み

ESP-IDF v6.1。[mise](https://mise.jdx.dev) のタスクは、ESP-IDF と WiCAN (USB) のあるホスト (既定は `wvx`) に ssh して実行する。

```sh
mise run fw:test       # ユニットテスト (RaceBox のパーサ、OBD のポーリング)
mise run fw:flash      # ビルドして書き込む
mise run fw:log        # シリアルコンソールを 10 秒
mise run wifi:set      # Wi-Fi の SSID とパスワードを USB 経由で保存 (NVS。ソースにもイメージにも入らない)
mise run ble:status    # 起動後 60 秒の間、BLE で状態を読む (RaceBox / OBD / Wi-Fi)
mise run fw:ap         # 自前の AP (LAPCAMDG-XXXXXX) の SSID とパスワード。ビルドごとに変わる
```

手で行う場合:

```sh
. ~/esp/esp-idf-v6.1/export.sh
cd firmware
idf.py set-target esp32c3 && idf.py build
idf.py -p /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_*-if00 flash
```

- **最初の書き込みの前に純正ファームウェアを丸ごと退避する** (`esptool --port <port> read-flash 0 0x400000 wican.bin`。戻す時は `write-flash 0x0 wican.bin`)。純正とはパーティションの並びが違うので、初回は `idf.py erase-flash` してから書く
- 書き込み後にダウンロードモードのまま戻らない時は `esptool --port <port> --before no-reset --after watchdog-reset read-mac`
- Wi-Fi は AP + STA。STA が設定したネットワークに入り、AP にはルーターの無い場所でスマホや PC を直接繋げる (192.168.4.1)

## WiCAN OBD のピン

MeatPi の [wican-fw](https://github.com/meatpiHQ/wican-fw) の `hw_config.h` から。

| | GPIO |
|---|---|
| CAN TX / RX | 0 / 3 |
| CAN トランシーバのスタンバイ (low で動作) | 6 |
| 電源電圧 (ADC1 ch4、116/16 倍) | 4 |
| LED: 電源 (high で点灯) | 7 |
| LED: CONNECTED (low で点灯。Wi-Fi で送り先がある) | 8 |
| LED: ACTIVE (low で点灯。ECU をポーリング中) | 9 |
