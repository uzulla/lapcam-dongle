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
| 車 | 5006 | `type: "obd"` (回転数・アクセル開度・燃料噴射量など)。取り方は車ごとに 2 通り ([車ごとの違い](#車ごとの違い)) |

**スマホで様子を見られる**: Android の Chrome か iPhone の Bluefy で https://uzulla.github.io/lapcam-dongle/ を開くと、
BLE で繋いで、取れている値 (車・RaceBox)・状態の表示、車種の選択、Wi-Fi の登録ができる ([スマホのページ](#スマホのページ-web-bluetooth))。

RaceBox / Wi-Fi / BLE 設定の部分は esp32-racebox-bridge から持ってきたもの (表示と SD ログは無い)。

## 状態

- 実機 (WiCAN OBD v3.00) で起動し、RaceBox Mini に BLE で繋がって 25 件/秒を受けるところまで確認済み
- **車に繋いで試していない** (OBD-II のポーリングも、NC のプロファイルも)。確認できているのはホスト上のユニットテスト (ECU やフレームを模したもの) と、車に繋がない時の状態 (`no_answer` / `listening`) だけ
- Wi-Fi に繋いで UDP が lapcam に届くところも未確認
- スマホのページは、機体側の BLE (通知・コマンド) を PC から確かめ、ページは機体なしのデモ表示 (`?demo`) で確かめたところまで。
  **スマホのブラウザから実機に繋ぐところは未確認**
- **エンジンを切った車に挿しっぱなしにしない**。省電力 (電圧を見て眠る) をまだ入れていないので、Wi-Fi と BLE が動き続けてバッテリーを減らす

## 車ごとの違い

車の値の取り方は 2 通りあり、`car-set` で選ぶ (NVS に保存され、再起動しても残る)。どちらでも JSON のメンバー名は揃えてあるので
(`rpm`、`pedal_pct`、`speed_kmh` など)、lapcam のテンプレートは車を替えても同じものが使える。

| | 車種プロファイル (`car-set <名前>`) | OBD-II のポーリング (`car-clear`、既定) |
|---|---|---|
| 取り方 | 車が自分で流している CAN フレームを聞いて切り出す | ECU に 1 つずつ問い合わせる (サービス 01) |
| 送信 | 基本はしない。車が流していない値がプロファイルにある時だけ、その分を問い合わせる (下記) | 問い合わせを送る |
| 速さ | 車が流す速さ (NC は主な値が毎秒 100 回)。25 件/秒で送る | ECU の応答の速さで決まる (1 周で数個) |
| 取れる値 | その車が流しているものと、メーカー独自の問い合わせで取れるもの | 標準の PID だけ |
| 車ごとの用意 | フレームの定義 (プロファイル) が要る | 要らない (ECU が持つ PID を尋ねて自動で合わせる) |

OBD ポートに車内の CAN がそのまま出ている車 (NC など) はプロファイルが向く。ゲートウェイがあって何も流れてこない車は
ポーリングで取る。2008 年頃より前の CAN でない車 (K-Line など) は WiCAN のハードが対応しない。

### プロファイル

| 名前 | 車 | 値 |
|---|---|---|
| `mazda-nc` | マツダ ロードスター / MX-5 NC (2005-2015) | 流れているもの: `rpm` `speed_kmh` `pedal_pct` `load_pct` `coolant_c` `intake_c`。問い合わせるもの: `inj_ms` `maf_gps` `lambda` (と、計算で出す `fuel_lph`)。計算で出すもの: `gear` (5MT) |
| `vw-golf7-gti` | VW ゴルフ 7 / 7.5 GTI (MQB、2013-2020) | 流れているもの: なし (下記)。問い合わせるもの: `rpm` `pedal_raw_pct` (と `pedal_pct`) `throttle_pct` `speed_kmh` `map_kpa` `baro_kpa` (と `boost_kpa`) `maf_gps` `lambda` `fuel_lph_ecu` `coolant_c` `oil_c` `intake_c` (と、`fuel_lph` と積算・平均燃費)。計算で出すもの: `gear` (6 速 DSG) |

```json
{"type":"obd","seq":3,"proto":"can11/500","car":"mazda-nc","rpm":3650,"speed_kmh":123.4,"pedal_pct":45.5,
 "load_pct":50.2,"coolant_c":90,"intake_c":25,"inj_ms":4.00,"maf_gps":20.00,"lambda":1.000,"gear":"5","fuel_lph_raw":6.57,"fuel_src":"maf","fuel_lph":6.52,
 "fuel_l":0.260,"fuel_l_1m":0.060,"fuel_l_1h":0.260,"trip_km":2.60,"km_per_l":10.0,"batt_v":14.1}
```

- 0.5 秒以上流れてこない値は外す (問い合わせる値は 1.5 秒)。何も流れてこなくなる (イグニッション OFF) とデータグラムが止まる
- NC の定義は RaceChrono 用のコミュニティの資料
  ([mazda_mx5_nc.md](https://github.com/timurrrr/RaceChronoDiyBleDevice/blob/master/can_db/mazda_mx5_nc.md)) から。
  **実車で未確認**。特に `pedal_pct` は資料の式が 2 通りあり、合わせ直しが要る見込み。同じ資料にはスロットルバルブ (`0x215`)、
  ブレーキ (`0x085`)、舵角 (`0x081`)、各輪の車速 (`0x4B0`) もあるが、使わないので入れていない (ブレーキと舵角は DSC 付きの車にしか流れない)
- **燃料 (NC)**: 噴射量は車が流していないので、エンジンの ECU (`7E0`) に問い合わせる。**ここだけは dongle が送信する**
  | メンバー | 問い合わせ | 間隔 | |
  |---|---|---|---|
  | `inj_ms` | サービス 22 の `1410` | 100 ms | インジェクタの噴射パルス幅 (ms。1 カウント 0.008 ms) |
  | `maf_gps` | サービス 01 の `10` | 100 ms | 吸入空気量 (g/s) |
  | `lambda` | サービス 01 の `34` | 200 ms | 実測の空燃比 λ (A/F センサー) |
  | `fuel_lph_raw` | (計算) | — | 燃料流量 (L/h) = `maf_gps` ÷ (14.7 × `lambda`) × 3600 ÷ 745。その瞬間の値。空気の量から求めた推定値で、ガソリンの密度を 0.745 kg/L としている |
  | `fuel_lph` | (計算) | — | 表示用: `fuel_lph_raw` の直近 0.1 秒の平均 (40 ms ごとの 3 回分) |
  | `fuel_l` | (積算) | — | 使った燃料 (L)。`fuel_lph_raw` を 40 ms ごとに足し込んだもの。電源を入れてから、または `fuel-reset` (スマホのページのボタン) から |
  | `trip_km` | (積算) | — | 走った距離 (km)。`speed_kmh` を同じように足し込んだもの |
  | `km_per_l` | (計算) | — | 平均燃費 (km/L) = `trip_km` ÷ その間の燃料。リセットしてからの通算 |
  | `fuel_l_1m` | (積算) | — | 直近 1 分 (60 秒) に使った燃料 (L)。つまり 1 分平均の消費量 (L/min) |
  | `fuel_l_1h` | (積算) | — | 直近 1 時間 (60 分) に使った燃料 (L)。つまり 1 時間平均の消費量 (L/h) |

  - **lapcam など受け側で計算し直せるように、元の値はそのまま送っている**: `maf_gps`、`lambda`、`inj_ms`、`speed_kmh` と、平滑化していない `fuel_lph_raw`
  - 積算は dongle のメモリにあるだけで、電源を切ると 0 に戻る。車の値が 0.25 秒以上途切れた間は足さない (エンジン停止中など)
  - `fuel_l_1m` / `fuel_l_1h` は、走り始めてその時間が経つまでは、それまでに使った分だけの値 (ペースより小さい)
  - 平均燃費は、使った燃料が 1 mL に満たない間は出さない。上限は 999.9 (燃料カットで惰行している時など)。止まったままなら 0

  - 定義はコミュニティの PID 一覧 ([NC_MX5_OBD_PIDS_REV_160602A](https://docs.google.com/spreadsheets/d/1zh_cRuvN_xctq6TnAiIRWuEuGqjH27R7DWy7d7ai0YE/pubhtml?gid=921117598&single=true)) から。**実車で未確認**
  - 問い合わせは 1 つずつで、合わせて毎秒 25 回ほど。車のフレームを受信できている間だけ送る (受信できるまでは送信できない状態で CAN を開き、
    2 秒途切れたらその状態に戻す。眠っている車や、ビットレートの違うバスには何も送らない)
  - ECU が断る・答えない値は 3 回で見切りをつけ、以後は 5 秒に 1 回だけ試す
- **ゴルフ 7 / 7.5 GTI**: OBD の口はゲートウェイの後ろにあり、車が自分で流すフレームは 1 つも出てこない。聞くだけでは何も取れないので、
  **全部をエンジンの ECU (`7E0`) に問い合わせる**。使うのは標準の OBD-II (サービス 01) の PID だけで、換算は規格どおり
  | メンバー | PID | 間隔 | |
  |---|---|---|---|
  | `rpm` | `0C` | 50 ms | 回転数 |
  | `pedal_raw_pct` | `49` | 50 ms | アクセルペダル (D) の生の値。この車では離して 14.9 %、全開で 80 % (ゴルフ 7.5 GTI で確認) |
  | `pedal_pct` | (計算) | — | アクセル開度 (0〜100)。`pedal_raw_pct` の 15 以下を 0、80 以上を 100 として引き伸ばしたもの。相対アクセル位置 (PID `5A`) はこの車では 0 のまま動かなかったので使っていない |
  | `throttle_pct` | `11` | 200 ms | スロットルバルブ |
  | `speed_kmh` | `0D` | 200 ms | 車速 (1 km/h 刻み) |
  | `map_kpa` | `0B` | 100 ms | 吸気管の絶対圧。この PID は 255 kPa が上限 |
  | `baro_kpa` | `33` | 2 秒 | 大気圧 |
  | `boost_kpa` | (計算) | — | ブースト圧 = `map_kpa` − `baro_kpa`。負圧の間は負の値。上限は約 150 (`map_kpa` の上限のため) |
  | `maf_gps` / `lambda` | `10` / `34` | 100 / 200 ms | 吸入空気量、実測の空燃比 |
  | `fuel_lph_ecu` | `5E` | 500 ms | ECU が出す燃料流量 (L/h)。この車では燃料の値が動かなかったので、参考に出しているだけ |
  | `coolant_c` / `oil_c` / `intake_c` | `05` / `5C` / `0F` | 1〜2 秒 | 水温、油温、吸気温 |

  - `fuel_lph` (と積算・平均燃費) の元になる燃料流量は、次の順で、0 より大きい値が出る最初のものを使う。どれを使ったかは `fuel_src` に出る
    1. `"maf"`: `maf_gps` と `lambda` から計算 (NC と同じ式)
    2. `"ecu"`: `fuel_lph_ecu`
    3. `"map"`: `map_kpa`・`rpm`・`intake_c` から吸入空気量を推定して (排気量 1984 cc、充填効率 90 % と置く) `lambda` で割る。**粗い推定** (吸気温はインタークーラーの後ろの温度ではなく、充填効率も回転数で変わる)
  - ゴルフ 7.5 GTI で値が取れることは確認済み。ただし、どの PID に答えているかの一覧はまだ取っていない。答えない PID は JSON から抜けるだけで、3 回で見切って以後は 5 秒に 1 回だけ試す
  - 問い合わせは合わせて毎秒 75 回ほどで、ECU 1 つが答えられる量の目安。遅ければ、いちばん待たされている値から順に聞く
  - 聞くだけの NC と違い、**この車種では dongle が送信し続ける**。答えが 3 秒無ければ止めて、1〜8 秒おきに 1 回だけ試す形に下がる
    (車種を選ばない OBD-II のポーリングと同じ)。それでも、止めた車に挿しっぱなしにするとバッテリーを減らすことがある
  - 標準の PID だけなので、MQB の他のガソリン車 (ゴルフ 7 R、アウディ S3 など) でも動く見込み
- **ギア (`gear`)**: 回転数と車速から決めた今のギア。`"1"` `"2"` … か `"N"` (文字列)。ギア比の表を持つプロファイルにだけ出る (OBD-II のポーリングには出ない)
  - 決め方: エンジンの回転数 ÷ 駆動輪の回転数 (= `rpm` × タイヤ 1 回転で進む距離 × 60 ÷ (`speed_kmh` × 1000)) を、各ギアの総減速比 (変速比 × 最終減速比) と比べる。
    隣のギアとの差の 4 割以内に入っていればそのギア、どのギアにも入らなければ `N`。1 速だけは上側を 25 % まで取る (半クラッチの終わりや、加速中の車速の遅れのため)
  - `N` になるのは: クラッチを切っている・滑っている (発進、変速の途中)、3 km/h 未満、300 rpm 未満、回転数か車速が届いていない時
  - 表示が変わるのは、同じ判定が 0.12 秒続いてから (回転数が別のギアの比を一瞬通り過ぎても変わらない)
  - **リバースは見分けない**。近い比の前進ギア (1 速あたり) か `N` になる
  - クラッチを切って惰行している時に、回転数がたまたま別のギアの比に合えば、そのギアが出る
  | | 変速比 | 最終減速比 | タイヤ (1 回転で進む距離) |
  |---|---|---|---|
  | `mazda-nc` (5MT) | 3.136 / 1.888 / 1.330 / 1.000 / 0.814 | 4.100 | 205/50R16 (1870 mm。205/45R17 も 1 % 以内) |
  | `vw-golf7-gti` (6 速 DSG、DQ250) | 2.923 / 1.791 / 1.142 / 0.777 / 0.800 / 0.638 | 1〜4 速 4.769、5・6 速 3.444 | 225/45R17・225/40R18 (1940 mm) |

  - 変速比はカタログの諸元から。タイヤの距離は外径からの計算値 (外周の 97 %) で、**実車では未確認**。5 % ずれても判定は変わらない。
    合わせ直す時は、あるギアで一定速で走った時の `rpm` と `speed_kmh` を見る (NC の 5 速は 100 km/h で約 2975 rpm、ゴルフの 6 速は約 1890 rpm になる計算)
  - 6MT の NC、7 速 DSG や 6MT のゴルフでは合わない (表は `signals.cpp` の `kMazdaNc5mtGears` / `kVwGolf7Gti6dsgGears`)
  - ゴルフは車速が 1 km/h 刻み・毎秒 5 回なので、低い速度で強く加速している間は `N` が混じることがある
- プロファイルを足す: `firmware/components/obd/signals.cpp` に表 (フレームの ID、バイト位置、倍率。問い合わせる値があればその表も) を足して `kProfiles` に載せる

### 新しい車を調べる

```sh
mise run car:list              # このファームウェアが知っているプロファイル
mise run car:set mazda-nc   # プロファイルを選ぶ (mise run car:clear で OBD-II のポーリングに戻す)
mise run can:survey            # 3 秒聞いて、流れている CAN ID と頻度と最新のバイト列を出す (送信しない)
```

`can:survey` で何も出なければその車はポーリングで取る。ポーリングで ECU が見つかると、対応している PID の一覧 (01〜60 のビット列) が
ログに出る。

## lapcam の OSD に出す

lapcam の `osd-feed.json` (SD カード) に、車の値を受ける source と、それを使うテキスト枠を足す ([osd-feed の文書](https://github.com/uzulla/lapcam/blob/main/docs/osd-feed.md))。
RaceBox の値は lapcam に最初から入っている `racebox` の source (`:5005`) がそのまま受ける。

```json
"sources": {
  "obd": { "type": "udp", "listen": ":5006", "match": { "type": "obd" }, "stale_ms": 1000, "interval_ms": 100 }
},
"slots": {
  "textfile2": {
    "template": "{{if .obd.ok}}ACC {{bar 22 .obd.pedal_pct}} {{lpad 5 .obd.pedal_pct}}%\nRPM {{bar 22 (mul .obd.rpm 0.0133334)}} {{lpad 5 .obd.rpm}}\nFUEL {{lpad 5 .obd.fuel_lph}} L/h  WATER {{lpad 3 .obd.coolant_c}} C\nUSED {{trunc 5 (lpad 6 .obd.fuel_l)}}L  {{lpad 5 .obd.fuel_l_1m}}L/min  AVG {{lpad 5 .obd.km_per_l}}km/L{{else}}CAN OFFLINE{{end}}"
  }
}
```

```text
ACC [#######-------------]  37.1%
RPM [##############------]  5340
FUEL 17.28 L/h  WATER  90 C
USED  0.06L  0.068L/min  AVG   7.1km/L
```

- テキスト枠 (`textfile2`) は lapcam の OSD タブで有効にして、38 桁 × 4 行にする。テンプレートも OSD タブで書き換えられる
- バーは 20 段階 (`bar 22` = 括弧 2 文字 + 20 段)。回転数は 7500 rpm で右端 (`mul .obd.rpm 0.0133334` で 0〜100 にしている。右端を変えるなら 100 ÷ 回転数)
- `USED` は使った燃料 (L) を小数 2 桁で切り捨てて出す (`trunc 5 (lpad 6 .obd.fuel_l)`: 3 桁で届く値を右寄せして、最後の 1 桁を落とす)。その右は直近 1 分の消費 (L/min) と通算の平均燃費
- 車の値が 1 秒届かないと `CAN OFFLINE` とだけ出す (`stale_ms`。車に挿していない、エンジンが止まっている、dongle が Wi-Fi に居ない)
- ギアは `{{.obd.gear}}` で出せる (`N`・`1`・`2`…。例: `GEAR {{.obd.gear}}`)
- 使える値は 5006 番の JSON のメンバーそのまま (`.obd.rpm`、`.obd.pedal_pct`、`.obd.inj_ms`、`.obd.fuel_lph` など)。届いていない値は空になる
- 車が無くても試せる: `python3 tools/fake-obd.py <lapcam のアドレス> 30` が作り物の値を送る

## lapcam を見つける・操作する

dongle は lapcam の [beacon](https://github.com/uzulla/lapcam/blob/main/docs/beacon.md) と Web API を使う。lapcam 側に設定は要らない
(見つける・反転するだけならパスワードも要らない)。

- **見つける**: lapcam が数秒ごとに LAN へ流す知らせ (UDP 47474 のブロードキャスト) を dongle が受け、そのままスマホのページに渡す (BLE の live、種類 `c`)。
  dongle と lapcam が同じ Wi-Fi に居ればよく、IP を入れる必要は無い
- **映像の反転**: ページのボタンで `cam-image <IP> <vflip|hflip>=<true|false|toggle>` を dongle に送ると、dongle が lapcam の指令
  (UDP 47475) として送り、返事をページに渡す。返事が無ければ 0.7 秒おきに 3 回まで送り直す (同じ指令が 2 度効くことは無い)
- 反転は **lapcam が SD カードに保存する** (`prudynt-osd.json` の `image`。lapcam の画面の反転ボタンと同じ場所)。カメラを再起動しても残る。
  保存できなかった時 (返事の `saved` が `false`) はページにそう出る。保存に対応する前の lapcam (beacon) では、その場だけの変更で、再起動すると元に戻る
- **今の画面を見る**: ページの「画面を見る」で `cam-shot <IP>` を送ると、dongle が lapcam の Web API にサインインして静止画
  (`/api/snapshot.jpg`、1280×720、約 80 KB) を取り、受け取りながら 1/8 (160×90、グレー、約 14 KB) に縮めて、1 行ずつスマホに渡す
  (BLE の live、種類 `p`)。2 秒ほどで出る。カメラがどこを向いているか、上下が合っているかを見るためのもの
  - これと下の録画・配信には **lapcam のパスワード**が要る (ページの欄か `cam-pass<TAB>パスワード` で dongle の NVS に保存。`cam-pass-clear` で消す)。
    見つける・反転するだけなら要らない
  - パスワードはスマホから dongle へ BLE で送る。この BLE は暗号化していないので、Wi-Fi のパスフレーズと同じく、登録は人の居ない所で行う
  - 縮小は ESP32-C3 の ROM に入っている JPEG デコーダ (TJpgDec) で行う。元の画像を溜める場所は要らない
- **録画と YouTube 配信**: ページのボタンで、SD カードへの録画と YouTube への配信を始める・止める、カメラの起動時に自動で始めるかを変える。
  dongle が lapcam の Web API (静止画と同じサインイン) に頼み、その後の状態を聞いてページに渡す。**実機では未確認**

  | dongle への指令 | lapcam の API | lapcam の画面でいうと |
  |---|---|---|
  | `cam-set <IP> rec=<on\|off>` | `POST /api/record` (`start` / `stop`) | Camera タブの Record / Stop recording |
  | `cam-set <IP> rec-auto=<on\|off>` | `POST /api/recordings/settings` (`autostart`) | Recordings タブの「起動時に録画を始める」 |
  | `cam-set <IP> live=<on\|off>` | `POST /api/relay` (`start` / `stop`) | Camera タブの Go live / Stop |
  | `cam-set <IP> live-auto=<on\|off>` | `POST /api/relay` (`enable` / `disable`) | Stream タブの「起動時に配信を始める」 |
  | `cam-state <IP>` | `GET /api/status`、`GET /api/recordings` | (状態を聞くだけ) |

  - 状態は dongle が作る JSON でページに届く (BLE の live、種類 `c`): `{"type":"dongle-cam-state","ip":"192.168.11.112","rec":false,"rec_auto":false,"sd":true,"live":true,"live_auto":true,"live_configured":true}`。
    分からなかった項目は入らない。続けて `OK camera state` / `OK camera set` の行、うまくいかなかった時は `ERR cam-ctl: ...` の行 (lapcam が断った時は `ERR cam-ctl: camera: <lapcam の言葉>`。`cam-ctl:` は、ページが他の指令の `ERR` と見分けるため)
  - ページは、カメラを見つけた時に 1 度だけ自動で状態を聞く (パスワードが未登録ならそう出る)。止める操作は 2 回押し
  - `live` は lapcam の Go live と同じで、配信の見張り役 (`youtube-relay`) が動いているか。YouTube に出ているかは一覧の「配信中」(beacon の `stream.state`) で見る。
    ストリームキーが未設定 (`live_configured` が `false`) だと始められない。配信を止めるのは ffmpeg の終了を待つので 15 秒ほど、長いと 1 分近くかかる (dongle は 70 秒待つ)
  - `rec=on` の後に録画が始まらなかった時 (SD カードが無い、など) は `ERR cam-ctl: the recording did not start`
  - `GET /api/recordings` が答えない時は、「起動時に録画」だけ分からないまま (ページでは「？」)、他の状態は届く
  - 「起動時に録画」は `GET /api/recordings` (カードの録画の一覧) の答えにしか入っていないので、`cam-state` はその答えを読み流して拾う。録画が多いと数秒かかる
  - 操作は 1 つずつ (前の返事が来るまでは `ERR cam-ctl: busy with the camera`)。「画面を見る」とも同時には動かない
  - **パスワードを dongle に保存してある間は、BLE の届く範囲にいる誰でも、パスワードを知らなくても録画・配信を操作できる**
    (配信を始める・止める、録画を止める、起動時の設定を変える。dongle の BLE は暗号化も認証もしない: [BLE のサービス](#ble-のサービス))。
    困る場所では `cam-pass-clear` (ページの「消す」) で消しておく。消すと「画面を見る」も使えない
- dongle が lapcam に送るのは、反転の指令と、静止画の取得、録画・配信の操作と状態の取得 (どれもサインインを含む) だけ

## スマホのページ (Web Bluetooth)

`web/index.html` 1 枚。作りは [m5camera-ble-wifi](https://github.com/uzulla/m5camera-ble-wifi) のページと同じ。

- **状態**: RaceBox との接続、車の値が取れているか、Wi-Fi と IP、電源電圧
- **車**: 回転数・車速・ギアと、アクセル・スロットル・噴射パルス幅・燃料流量のバー、届いているその他の値すべて (1 秒に 5 回)。バーの右端は噴射パルス幅が 20 ms、燃料流量が 50 L/h
- **RaceBox**: 測位、速度、位置、G、ジャイロ (1 秒に 2 回)
- **車種**: プロファイルの選択、流れている CAN の調査 (`can-survey` の結果を表で)
- **lapcam (カメラ)**: 同じ Wi-Fi に居る lapcam の一覧 (名前、IP、配信の状態、電波)、今の画面 (小さい静止画)、映像の上下・左右の反転、録画と YouTube 配信の開始・停止と、起動時に自動で始めるかの設定
- **Wi-Fi**: 接続先の登録・削除・優先順位の並べ替え (8 件まで)、どれに繋がっているか

| 端末 | ブラウザ | |
|---|---|---|
| Android | Chrome | ページを開くだけ |
| iPhone / iPad | Bluefy (App Store の、Web Bluetooth 対応のブラウザアプリ) | Bluefy でページを開く |
| iPhone / iPad | Safari、Chrome など | 動かない (iOS のブラウザは Web Bluetooth を実装していない) |

Web Bluetooth は HTTPS のページでしか動かないので、GitHub Pages (`gh-pages` ブランチに `web/` の中身) で公開している。
ページを変えたら `main` に push した後で `mise run web:publish` (`git subtree push --prefix web origin gh-pages`)。
ページに入っているのは UUID と UI だけで、機体への接続はスマホの BLE で行う。`?demo` を付けて開くと、機体なしでそれらしい値を流して画面を確かめられる。

### BLE のサービス

広告名は `Lapcam-Dongle-XXXX`、サービスは `9b3c0001-4e5f-4a2b-8c6d-2f1e0a7b5c3d`。常に広告していて、同時に繋げるのは 1 台。

| 特性 | UUID | |
|---|---|---|
| status | `9b3c0002-…` | read: `{"racebox":"connected","racebox_device":"…","obd":"running","wifi_ssid":"…","wifi_connected":true,"ip":"…"}` |
| wifi | `9b3c0003-…` | write: `<ssid>\t<password>`。接続先に足して (同じ SSID があればパスフレーズを替えて) 繋ぎ直す。一覧・並べ替え・名指し・削除は command の `wifi-list` / `wifi-up<TAB>ssid` / `wifi-use<TAB>ssid`・`wifi-auto` / `wifi-del<TAB>ssid` |
| live | `9b3c0004-…` | notify: UDP に流しているものを間引いたものと、コマンドの返事。1 つの通知は `[種類][番号 \| 最後なら 0x80][中身]` で、種類は `o` (obd)・`r` (racebox)・`s` (status) が JSON、`l` がコンソールの 1 行。MTU に入らないものは番号順の複数の通知に分かれる |
| command | `9b3c0005-…` | write: コンソールのコマンド 1 行 (`car-list`、`car-set <名前>`、`car-clear`、`can-survey`、`wifi-list`、`wifi-del<TAB>ssid` など)。返事は live の `l` |

**暗号化もペアリングもしていない** (m5camera-ble-wifi と同じ)。BLE の届く範囲にいる人は、値を読むことも Wi-Fi の接続先を書き換えることもでき、
lapcam のパスワードを保存してあれば、lapcam の画面を見ることも、録画・配信を操作することもできる。
Wi-Fi のパスフレーズは登録の時に平文で飛ぶ。esp32-racebox-bridge は「起動後 60 秒だけ・暗号化あり」だったが、走行中にスマホからいつでも繋げることを優先して変えた
(ペアリングを保存しない暗号化は、繋ぐたびにスマホが確認を出し、ブラウザからは扱いにくい)。

## OBD-II のポーリングのデータグラム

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

## ビルドと書き込み

ESP-IDF v6.1。[mise](https://mise.jdx.dev) のタスクは、ESP-IDF と WiCAN (USB) のあるホスト (既定は `wvx`) に ssh して実行する。

```sh
mise run fw:test       # ユニットテスト (RaceBox のパーサ、OBD のポーリング、lapcam の API の答えの読み取り)
mise run fw:flash      # ビルドして書き込む
mise run fw:log        # シリアルコンソールを 10 秒
mise run wifi:set      # Wi-Fi の接続先を USB 経由で足す (NVS。ソースにもイメージにも入らない)。スマホのページからもできる
mise run car:set mazda-nc   # 車種プロファイルを選ぶ (上の「車ごとの違い」)
mise run ble:status    # PC から BLE で状態を読む (RaceBox / OBD / Wi-Fi)
mise run web:publish   # スマホのページ (web/) を GitHub Pages に公開する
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
- Wi-Fi は AP + STA。AP にはルーターの無い場所でスマホや PC を直接繋げる (192.168.4.1)
- **STA の接続先は 8 件まで覚える** (自宅とサーキットなど)。**並び順が優先順位**で、電波の強さでは選ばない
  - 繋がっていない時: スキャンして、見つかった中で一覧のいちばん上のものに繋ぐ。入れなかったもの (パスフレーズ違いなど) は飛ばして次へ進み、
    見つかったものを一巡したら最初からやり直す。どれも見つからなければ 10 秒ごとに探し直す
  - **繋がったら切れるまでそのまま**: 優先の高いものが後から見つかっても、一覧を並べ替えても、乗り換えない
  - 新しく登録したものは一覧の最後に入る。順番はスマホのページの「↑」か `wifi-up<TAB>ssid` で変える
  - SSID を隠しているネットワークは見つけられない
  - **接続先を名指しする**: スマホのページの「ここに接続」(`wifi-use<TAB>ssid`) で、今の接続をやめて、その接続先だけを使う (順位も、見つかったかどうかも見ない。
    SSID を隠しているネットワークにもこれで繋げる)。繋がらなくても他には回らない。「固定を解除」(`wifi-auto`) か電源の入れ直しで、優先順位で選ぶ動きに戻る

## 接続する RaceBox を決める

何もしなければ、最初に見つかった RaceBox に繋ぐ。RaceBox が何台もある場所では、スマホのページの「接続する RaceBox」で 1 台に固定できる。

- **固定する**: 一覧の「これに固定」(`rb-use<TAB>名前`)。名前はシリアル番号入りの BLE の名前 (`RaceBox Mini 1254301304` の形)。
  以後はその RaceBox にだけ繋ぐ (見つかるまで待ち続け、他には繋がない)。別の RaceBox に繋がっていたら、その場で切って探し直す。NVS に保存するので、電源を切っても覚えている
- **固定を解除する**: 「固定を解除」(`rb-auto`)。どの RaceBox でもよい動きに戻る。今の接続はそのまま
- **一覧** (`rb-list`): 直近 1 分に見えた RaceBox (電波の強さ付き) と、接続中のもの、固定中のもの。RaceBox に繋がっている間はスキャンをしないので、
  他の RaceBox を見るには「まわりの RaceBox を探す」(`rb-scan`) を押す。接続を切って 4 秒間は聞くだけにし、そのあと繋ぎ直す
- 状態の JSON の `racebox_pin` に、固定中の名前が出る (固定なしは空)

## LED

| LED | 消灯 | 点滅 (1 秒周期) | 点灯 |
|---|---|---|---|
| 電源 (PWR) | 電源が入っていない | 電源が入っている | 車の値が取れている (CAN の通信ができている) |
| CONNECTED | Wi-Fi に繋がっていない | Wi-Fi に繋がった | lapcam も見つかっている (20 秒以内に beacon が届いた) |
| ACTIVE | RaceBox のデータが来ていない | — | RaceBox のデータが来ている (1 秒以内) |

3 つとも点灯していれば、車・lapcam・RaceBox が揃っている。

## WiCAN OBD のピン

MeatPi の [wican-fw](https://github.com/meatpiHQ/wican-fw) の `hw_config.h` から。

| | GPIO |
|---|---|
| CAN TX / RX | 0 / 3 |
| CAN トランシーバのスタンバイ (low で動作) | 6 |
| 電源電圧 (ADC1 ch4、116/16 倍) | 4 |
| LED: 電源 (high で点灯) | 7 |
| LED: CONNECTED (low で点灯) | 8 |
| LED: ACTIVE (low で点灯) | 9 |
