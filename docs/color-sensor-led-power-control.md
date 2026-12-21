# SPIKE PrimeカラーセンサのLED電源独立制御：調査結果と授業環境への導入設計

- 対象リポジトリ: `temesotejam/spike-rt-web-toolkit`
- 対象ブランチ: `feature/color-sensor-led-power-control`
- 基準: `main` の `4c5793774ef6661793e109754ce8fa7fd7284d12`
- SPIKE-RT: `v0.2.0`
- 状態: **設計・公開ソース調査段階。授業用ファームウェアへの実装・実機検証は未実施。**
- 目的: RGB_Iモードを維持したままカラーセンサ45605の照明LEDだけをON/OFFし、既存の授業・Web書き込み環境への変更を最小化する。

---

## 1. 結論

SPIKE Primeカラーセンサ45605では、RGB_I測定モードを維持したまま、HubポートのHブリッジ出力をCoastにしてLEDへの電力供給を止める方式が有力である。

独自Hubファームウェア `springyworks/spike-rtic` には、カラーセンサのLEDを消す際にHブリッジをCoastにし、センサのLUMP/UARTデータ受信ループを継続する実装がある。RGB_Iモードを扱うデモコードも公開されている。これは今回の方式を裏付ける強い先行実装である。

ただし、次の区別を維持する。

- **公開コードで確認できること:** RGB_Iモードを扱うこと、カラーセンサ接続ポートのHブリッジをCoastにすること、センサのデータ受信処理を継続する構成。
- **公開資料から十分には確定できないこと:** LED消灯中のRGB値の光学的な正確さ、点灯時と消灯時の差分精度、授業用SPIKE-RT v0.2.0での安全な実装方法、B/D両センサでの同期・安定性。
- **まだ行っていないこと:** この実験ブランチへのSPIKE-RT改造、ビルド、Hub実機試験。

したがって、次の段階は「まいまい式の補正アルゴリズム」を作ることではなく、既存SPIKE-RTにポート電源制御を安全に追加し、まず片側センサでRGBデータ受信が継続するかを検証することである。

## 2. 授業環境の現状

### 2.1 Web Toolkit

授業用の基盤は [spike-rt-web-toolkit](https://github.com/temesotejam/spike-rt-web-toolkit) である。

READMEとGitHub Actionsワークフローから確認した構成:

- SPIKE-RTの参照バージョンは `v0.2.0` に固定。
- GitHub ActionsがSPIKE-RTを読み取り専用でcheckoutし、アプリをビルドする。
- Cアプリは `apps/` および `apps/assignments/` に配置。
- ビルド済み `asp.bin` をGitHub Pagesに配置。
- ブラウザからWebUSB/DFUでHubへ書き込む。
- Web Serialは115200bpsで実行中ログを表示する。
- Pagesの選択UI、DFU書き込み、Windows初回WinUSB設定、ログ表示を備える。

ワークフローは `.github/workflows/build-and-deploy.yml`。SPIKE-RT v0.2.0のcheckout後、`.github/scripts/enable-spike-rt-port-f.py` によってPort Fを有効化するローカルパッチを適用している。したがって、共通ドライバ改造をビルド時パッチとして追加する方式は既存のビルド構造に適合する。

### 2.2 既存機体のポート割り当て

現在の `PID_Line_Tracer_V2.c` で確認した割り当て:

| ポート | 接続機器 | 今回の扱い |
|---|---|---|
| A | 右駆動モーター | 変更対象外 |
| B | 左カラーセンサ | LED電源制御の対象候補 |
| C | 開始・停止用Forceセンサ | 変更対象外 |
| D | 右カラーセンサ | LED電源制御の対象候補 |
| E | 左駆動モーター | 変更対象外 |

Port Fは現在の授業構成で有効化されているが、今回の機能はB/Dのカラーセンサに限定する。A/EのモーターAPIやCのForceセンサAPIは変更しない。

### 2.3 現行ライントレースプログラム

`apps/assignments/PID_Line_Tracer_V2/PID_Line_Tracer_V2.c` を確認した。

- B/Dのカラーセンサを `pup_color_sensor_get_device()` で取得。
- A/Eのモーターを `pup_motor_get_device()` で取得。
- CのForceセンサを開始・停止入力として使用。
- 制御周期は10ms（100Hz）。
- `read_color_sample()` は `pup_color_sensor_rgb()` を1回呼び、RGBから反射量を計算。
- 同じRGB値から色特徴も計算する。
- コメントにも「2回目のモード読み出しやモード切替をしない」とある。
- 反射量には黒白校正、フィルタ、ライン状態判定、PID制御が適用される。

これは今回の方式に適している。RGB取得関数を変えず、別APIでLED電源だけを制御する構成なら、既存のセンサ取得処理をほぼ維持できる。

ただしLED消灯時は測定値のスケール・分布が変わるため、既存の黒白校正値、閾値、色分類、フィルタ設定がそのまま有効とは限らない。電源制御の検証と認識アルゴリズムの調整は別段階にする。

## 3. カラーセンサの電源・通信構造

45605のLPF2接続では、UART通信線とポートのピン1/2間のHブリッジ電源経路が別に扱われる。

PybricksのLUMP仕様では、センサの能力フラグ `LUMP_MODE_FLAGS0_NEEDS_SUPPLY_PIN1` は、ピン1を正、ピン2を負として電源供給する要求を表す。これはモーターを反時計回りに駆動する向きと同じ、とソースコメントに明記されている。

関連ソース:

- [LUMP mode flags](https://github.com/pybricks/pybricks-micropython/blob/922d142e85f946dbff0a08a6d2bb91095bfe7662/lib/lego/lego/lump.h)
- [LUMP power requirement detection](https://github.com/pybricks/pybricks-micropython/blob/922d142e85f946dbff0a08a6d2bb91095bfe7662/lib/pbio/src/port_lump/protocol.c)
- [Port power application](https://github.com/pybricks/pybricks-micropython/blob/922d142e85f946dbff0a08a6d2bb91095bfe7662/lib/pbio/src/port.c)

`pbio_port_p1p2_set_power()` は、電源要求に応じてHブリッジのデューティを正負最大にするか、電源要求なしならCoastにする。

重要な注意: 「Hブリッジのデューティ0」と「Coast」は同じではない。PybricksのHブリッジドライバではデューティ0はBrake側の処理であり、Coastは別関数である。今回LED電源を遮断するには、明示的なCoast処理を使う必要がある。

関連ソース:

- [H-bridge PWM driver](https://github.com/pybricks/pybricks-micropython/blob/922d142e85f946dbff0a08a6d2bb91095bfe7662/lib/pbio/drv/motor_driver/motor_driver_hbridge_pwm.c)
- [SPIKE-RT v0.2.0 pup_device.c](https://github.com/spike-rt/spike-rt/blob/v0.2.0/drivers/spike/pup/pup_device.c)

## 4. SPIKE-RT v0.2.0の既存カラーセンサAPI

調査したファイル:

- [colorsensor.c](https://github.com/spike-rt/spike-rt/blob/v0.2.0/drivers/spike/pup/colorsensor.c)
- [colorsensor.h](https://github.com/spike-rt/spike-rt/blob/v0.2.0/drivers/include/spike/pup/colorsensor.h)
- [pup_device.c](https://github.com/spike-rt/spike-rt/blob/v0.2.0/drivers/spike/pup/pup_device.c)

主なAPIと動作:

| API | 現行実装 |
|---|---|
| `pup_color_sensor_rgb()` | RGB_Iモードを要求し、RGBの先頭3値を返す |
| `pup_color_sensor_reflection()` | RGB_IモードからRGB合計を使って反射量を算出 |
| `pup_color_sensor_ambient()` | SHSVモードを要求し、V相当値を返す |
| `pup_color_sensor_hsv(sensor, true)` | RGB_IからRGBを取得してHSV変換 |
| `pup_color_sensor_hsv(sensor, false)` | SHSVモードからHSVを取得 |
| `pup_color_sensor_light_set()` | LIGHTモードへ切り替え、3つの輝度値を書き込む |
| `pup_color_sensor_light_off()` | LIGHTモードを使ったLED制御 |

今回の電源遮断方式では、`pup_color_sensor_light_off()` を代用にしてはいけない。これはHブリッジをCoastにするAPIではなく、センサのLIGHTモードを使うため、RGB_Iを維持する目的に合わない。

また、`pup_device_get_values()` は要求モードが現在のモードと同じならモード切替処理を行わない。RGB_Iを維持し続けられれば、RGB取得のたびにSHSV等への切替待ちを発生させずに済む。

SPIKE-RT v0.2.0の `get_mode_switch_delay()` はSPIKEカラーセンサに30msを設定している。これはモード切替時の追加待ちであり、RGB_Iを維持する方式では通常のRGB読み取りごとにこのモード切替待ちが追加されるわけではない。

## 5. 先行実装：springyworks/spike-rtic

[Repository](https://github.com/springyworks/spike-rtic)

この独自Hubファームウェアには、今回の方式に直接関係する実装がある。

### 5.1 センサ電源をCoastにする処理

[src/main.rs](https://github.com/springyworks/spike-rtic/blob/e6060b0beef16d3635b9d63f2ac829f5519be7d8/src/main.rs) のセンサ同期処理後、カラーセンサに対してモーターピン電源を切る処理がある。コメントでは、Mode 5 (RGB_I) はモーターピンに電源が供給されるとLEDを自動点灯するため、電源を切ると説明されている。

### 5.2 LED電源のON/OFF

[src/sensor.rs](https://github.com/springyworks/spike-rtic/blob/e6060b0beef16d3635b9d63f2ac829f5519be7d8/src/sensor.rs) には、カラーセンサ用のlight write処理がある。

- RGB値が全て0なら、HブリッジをCoastにしてLED電源を遮断。
- 0以外なら、センサ能力フラグに応じた極性でHブリッジへ電源を供給。
- コメントでは、Mode 5のLEDをモード切替なしで消す確実な方法としてHブリッジCoastを説明。

### 5.3 RGB_Iモードのデータ取得

[examples/hub-ram-demos/examples/color_seeker.rs](https://github.com/springyworks/spike-rtic/blob/e6060b0beef16d3635b9d63f2ac829f5519be7d8/examples/hub-ram-demos/examples/color_seeker.rs) はモード5を選択してRGBIデータを読み取るデモである。開発記録にはRGBI検出の50Hzデモについて動作確認の記述がある。

これらは方式の有力な先行実装だが、独自ファームウェアであり、SPIKE-RT v0.2.0へそのまま移植できることを意味しない。また、消灯時のRGB精度やまいまい式としての補正精度を保証する資料ではない。

## 6. 既存機能への干渉分析

### 6.1 A/E駆動モーター

B/DのHブリッジだけを操作する設計なら、A/Eのモーター制御APIを直接呼ぶ必要はない。ポートごとにHブリッジがあるため、直接的な機能干渉は限定的と見込まれる。

ただし、Hub全体の電源変動・ノイズ・負荷変化は実機で確認する。A/Eのモーター制御やエンコーダ処理を変更しないことを設計条件とする。

### 6.2 B/Dカラーセンサ通信

ピン1/2のHブリッジ電源とUARTの通信経路は別であるため、設計上はHブリッジをCoastにしても3.3Vロジック電源とUARTを維持できる。spike-rticはこの構成を採用している。

ただし授業用SPIKE-RT v0.2.0で、Coast中も新しいRGBデータが継続更新されることは実機確認が必要。通信バイトを受信できること、センサ値が更新されていること、光学測定として意味のある値であることを分けて検証する。

### 6.3 自動電源管理との競合

最大のソフトウェア課題。

LUMPセンサの同期・再同期後、ポート管理層はセンサの能力フラグから電源要求を取得し、Hブリッジに電源を再供給する。アプリが一度Coastにしても、センサ再接続・再同期で自動電源供給が復帰する可能性がある。

したがって、単にアプリから一回Coastにするだけでは不十分。ユーザー指定状態をポート単位で保持し、再同期後にも再適用する仕組みが必要。

### 6.4 CポートForceセンサ

Cポートは今回の対象外。Forceセンサ取得・開始停止判定は変更しない。

### 6.5 Hub IMU、LCD、スピーカー、USB Serial、WebUSB/DFU

B/DのHブリッジ制御に限定する限り、これらの機能を変更する必要はない。既存のUSB書き込み方式・DFUアドレス・Web Serial設定は維持する。

### 6.6 モーターAPIとの誤用

B/Dはセンサポートであり、モーターとして初期化しない。学生向けの一般モーターAPIをカラーセンサポートへ適用する設計は避ける。内部のHブリッジ低レベル操作を、カラーセンサ電源制御の専用経路として実装する。

### 6.7 センサのLIGHT API

`pup_color_sensor_light_off()` は今回のLED電源遮断APIの代わりにならない。LIGHTモードへの変更を伴うためRGB_Iを維持できない。新APIはLIGHTモードを使わず、ポートのHブリッジのみ操作する。

## 7. 授業環境を崩さない設計案

### 7.1 基本方針

- SPIKE-RT v0.2.0をベースにする。
- 既存の標準カラーセンサAPIの挙動を変更しない。
- 新しいカラーセンサLED電源制御APIを追加する。
- 初期状態はAUTOとし、既存プログラムは従来動作。
- B/Dなど、カラーセンサとして認識されたポートにだけ許可する。
- A/Eの駆動モーターとCのForceセンサには影響させない。
- RGB_Iモードを維持し、HブリッジCoast/電源供給でLEDだけを制御する。
- 再同期後にユーザー指定状態を復元する。
- 既存WebUSB/Pagesの書き込み方法を維持する。

### 7.2 API案

以下は設計案であり、現在存在するAPIではない。

```c
typedef enum {
    PUP_COLOR_LED_AUTO = 0,
    PUP_COLOR_LED_ON,
    PUP_COLOR_LED_OFF
} pup_color_led_power_t;

pbio_error_t pup_color_sensor_led_power_set(
    pup_device_t *sensor,
    pup_color_led_power_t state
);
```

意味:

- AUTO: 既存のセンサ自動電源管理に任せる。
- ON: センサの必要な極性でHブリッジから電源供給。
- OFF: Hブリッジを明示的にCoast。

AUTOが初期状態。既存プログラムはこのAPIを呼ばないため、既存動作を維持する。

実装上は、センサのデバイス種別・ポートID・LUMP能力フラグを確認してから操作する。汎用ポートやモーターへ誤適用しない。ON時の極性は固定値を決め打ちせず、センサが通知する `NEEDS_SUPPLY_PIN1/2` に従う。

### 7.3 状態管理

ポートごとに次の状態を保持する。

| 状態 | 意味 | Hブリッジ |
|---|---|---|
| AUTO | 既存管理に任せる | センサ要求に従う |
| LED_ON | ユーザーが点灯を指定 | センサ要求に応じた電源供給 |
| LED_OFF | ユーザーが消灯を指定 | Coast |

再同期時はAUTOなら既存動作、LED_ON/OFFならユーザー指定を再適用する。状態を更新する場所はポート管理の所有者と整合させ、アプリタスクとポート管理タスクがHブリッジを同時に直接操作しないようにする。

## 8. GitHub Actionsとビルドキャッシュの注意

現行ワークフロー:

- SPIKE-RT ref: `v0.2.0`
- checkout後にPort Fパッチを適用
- `apps/**` をビルド
- GitHub Pagesへファームウェアを配置
- 変更のないアプリはキャッシュ済みasp.binを再利用

`.github/scripts/incremental-firmware.py` のfingerprint処理は、SPIKE-RT ref、Dockerイメージ、`.github/workflows/build-and-deploy.yml` と各アプリのソースをハッシュする。一方、カーネルパッチスクリプト自体はfingerprintへ直接含まれていない。

そのため、LED電源制御のパッチを追加するときは、**パッチファイル自体をfingerprintへ含める**必要がある。含めない場合、カーネル変更後も既存のasp.binが再利用される危険がある。

推奨:
- 新規パッチを `.github/scripts/` に分離。
- fingerprintにパッチファイルの内容を追加。
- SPIKE-RTのバージョン・ビルド設定・パッチ内容が変わった場合は全アプリの再ビルドを強制。
- GitHub Actionsの実行ログにパッチ適用結果を出す。
- PagesのmanifestにSPIKE-RT refとビルド識別情報を残す。

また、現在のworkflowはmainと特定featureブランチをpushトリガーにしている。今回の `feature/color-sensor-led-power-control` を自動ビルドするには、workflowのpush branchesにこのブランチを追加するか、workflow_dispatchを利用する必要がある。既存のmain用Pages deployを誤って変更しないよう、実験ブランチではビルド・artifact生成までに制限する設計が望ましい。

## 9. シミュレーションへの影響

既存のホスト側シミュレーション・モックにはカラーセンサAPIのスタブがある。新APIを追加する場合、モックにも同じ関数を追加する。少なくともAUTO/ON/OFF状態の遷移、無効ポートの拒否、既存APIを呼ばない場合の既定AUTOをテストする。

シミュレーションで確認できるのはAPI状態・制御フロー・既存プログラムのビルド互換性まで。Hブリッジ電圧、LEDの物理消灯、UART継続、光学測定値は実機で検証する。

## 10. 検証計画

### Phase 0: 現状保存

- 現行mainのビルドが通ることを確認。
- 実験ブランチのベースコミットを固定。
- mainには変更を入れない。
- 既存の主要アプリがビルドできることを確認。

### Phase 1: SPIKE-RT内部の実装箇所を確定

- `pbio_port_p1p2_set_power()` のSPIKE-RT v0.2.0での実体と可視性を確認。
- HブリッジCoastを呼ぶ正式な低レベル経路を特定。
- LUMP再同期・接続維持・電源再適用の処理順を追跡。
- ポート管理タスクとアプリタスクの競合を避ける設計を決定。
- まだHブリッジの強制OFFは行わない。

### Phase 2: Bポート単独の最小実験

- Bにカラーセンサ45605を接続。
- センサを認識させ、RGB_Iモードにする。
- LED_ON状態でRGB値とUART受信カウンタを記録。
- LED_OFFでHブリッジをCoast。
- UART受信が続くか確認。
- RGB値が変化・更新しているか確認。
- LED_ONへ戻して値と発光を確認。
- 切断・再接続してLED_OFF状態の復元を確認。

この段階では走行させず、白・黒・赤・青など静止ターゲットで試験する。

### Phase 3: Dポート、左右同時制御

- B/DそれぞれのON/OFFを独立制御。
- 両方OFF、両方ON、片側OFF/片側ONを試す。
- 左右の更新タイミングと受信エラーを記録。
- 連続ON/OFFでHubリセットや通信切断が起きないことを確認。

### Phase 4: 既存機能回帰試験

- A/Eモーターの速度・ブレーキ・エンコーダ。
- C Forceセンサ。
- Hub IMU、LCD、スピーカー。
- USB Serialログ。
- WebUSB書き込み。
- 既存カラーセンサ課題。
- LED制御APIを使わない既存プログラムの挙動。

### Phase 5: まいまい式の周期試験

- 10Hz、25Hz、50Hzなど段階的に点滅。
- LEDの電気的なON/OFFタイミングを測定。
- UART受信時刻とRGBデータの変化を記録。
- 点灯/消灯サンプルを対応付ける。
- 左右センサの位相ずれを確認。
- 10ms制御周期に影響がないか測定。

### Phase 6: ライントレースへの適用

- `PID_Line_Tracer_V2` を直接改変せず、実験用コピーを作る。
- LED点灯時・消灯時のRGBを別々に記録。
- 外乱光の変化に対する補正効果を評価。
- 黒白校正値を別条件で取得。
- 既存制御ロジックの変更は、センサ値の評価後に限定して行う。

## 11. 合格基準

最低限、以下を満たすまで授業全体へ展開しない。

1. LED_OFF中もRGB_Iモードが維持される。
2. UART通信が継続し、受信値が更新される。
3. LED_ONへ戻すと正常に点灯する。
4. センサ再接続後も指定状態が正しく復元される。
5. A/EのモーターとCのForceセンサが従来どおり動く。
6. LED制御APIを使用しない既存アプリが従来どおりビルド・動作する。
7. WebUSB/DFUとWeb Serialの既存フローが壊れない。
8. 10ms周期の制御処理に許容できない遅延が生じない。
9. 連続点滅中にHubのリセット、通信切断、異常発熱がない。

## 12. リスクと未確定事項

| 項目 | 現状 | 対応 |
|---|---|---|
| HブリッジCoastでLED消灯 | 先行実装あり | Bポート実機確認 |
| RGB_Iを維持したデータ受信 | 先行コードに構成あり | SPIKE-RT v0.2.0で確認 |
| 消灯中のRGB値の有効性 | 定量データ未確認 | 静止ターゲット測定 |
| 再同期による自動電源復帰 | 既存設計上の可能性 | 状態保持・復元 |
| ON/OFFの電気的遅延 | 未測定 | オシロスコープ等で測定 |
| B/D同時制御 | 未確認 | 2センサ試験 |
| 既存SPIKE-RT APIとの競合 | 実装箇所の詳細調査が必要 | ポート管理側に制御を集約 |
| キャッシュ誤再利用 | 現行fingerprintにパッチ内容が未包含 | fingerprintを修正 |
| 実機での長時間安定性 | 未確認 | 連続試験 |

## 13. 次に実施する作業

1. SPIKE-RT v0.2.0のポート管理・LUMP同期・Hブリッジ制御のソースをブランチ内で追跡する。
2. HブリッジCoastを安全に呼ぶ最小パッチの設計を作る。
3. ポートごとのAUTO/ON/OFF状態を管理する方法を決める。
4. ビルドキャッシュfingerprintにパッチを含める。
5. 実験ブランチだけでビルドできるようActionsを整える。
6. Bポート単独のLED_OFF/RGB取得テストアプリを追加する。
7. 実機確認後にD、両側、点滅周期、ライントレースへ進む。

---

## 参考ソース

### 授業用リポジトリ
- [spike-rt-web-toolkit](https://github.com/temesotejam/spike-rt-web-toolkit)
- [PID_Line_Tracer_V2.c](https://github.com/temesotejam/spike-rt-web-toolkit/blob/main/apps/assignments/PID_Line_Tracer_V2/PID_Line_Tracer_V2.c)
- [build-and-deploy.yml](https://github.com/temesotejam/spike-rt-web-toolkit/blob/main/.github/workflows/build-and-deploy.yml)
- [incremental-firmware.py](https://github.com/temesotejam/spike-rt-web-toolkit/blob/main/.github/scripts/incremental-firmware.py)

### SPIKE-RT v0.2.0
- [colorsensor.c](https://github.com/spike-rt/spike-rt/blob/v0.2.0/drivers/spike/pup/colorsensor.c)
- [colorsensor.h](https://github.com/spike-rt/spike-rt/blob/v0.2.0/drivers/include/spike/pup/colorsensor.h)
- [pup_device.c](https://github.com/spike-rt/spike-rt/blob/v0.2.0/drivers/spike/pup/pup_device.c)
- [SPIKE-RT v0.2.0](https://github.com/spike-rt/spike-rt/tree/v0.2.0)

### Hブリッジ・LUMP仕様
- [Pybricks port.c](https://github.com/pybricks/pybricks-micropython/blob/922d142e85f946dbff0a08a6d2bb91095bfe7662/lib/pbio/src/port.c)
- [Pybricks LUMP protocol.c](https://github.com/pybricks/pybricks-micropython/blob/922d142e85f946dbff0a08a6d2bb91095bfe7662/lib/pbio/src/port_lump/protocol.c)
- [Pybricks H-bridge driver](https://github.com/pybricks/pybricks-micropython/blob/922d142e85f946dbff0a08a6d2bb91095bfe7662/lib/pbio/drv/motor_driver/motor_driver_hbridge_pwm.c)
- [LUMP flags](https://github.com/pybricks/pybricks-micropython/blob/922d142e85f946dbff0a08a6d2bb91095bfe7662/lib/lego/lego/lump.h)

### 先行実装
- [springyworks/spike-rtic](https://github.com/springyworks/spike-rtic)
- [spike-rtic sensor.rs](https://github.com/springyworks/spike-rtic/blob/e6060b0beef16d3635b9d63f2ac829f5519be7d8/src/sensor.rs)
- [spike-rtic main.rs](https://github.com/springyworks/spike-rtic/blob/e6060b0beef16d3635b9d63f2ac829f5519be7d8/src/main.rs)
- [spike-rtic color_seeker.rs](https://github.com/springyworks/spike-rtic/blob/e6060b0beef16d3635b9d63f2ac829f5519be7d8/examples/hub-ram-demos/examples/color_seeker.rs)

---

**運用上の注意:** この文書は公開ソースの調査と設計整理であり、授業用SPIKE-RT v0.2.0に改造を適用した結果や実機試験結果ではない。未確認事項を確認済みとして扱わず、Phaseごとに記録を更新する。


## 14. 必須要件の追加：B/DカラーセンサLEDの同期点滅

**今回の方式では、BポートとDポートのLEDを基本的に同時にON/OFFできることを必須要件とする。**

左右センサを片側ずつ順番に点灯・消灯するだけでは、左右のサンプルが異なる時刻・異なる照明条件で取得される。走行中はその間に機体が移動するため、左右のライン位置や反射量を公平に比較できず、まいまい式の外乱光補正・左右差分の意味が弱くなる。したがって、B/Dの同期点滅は任意の追加機能ではなく、実用成立条件として扱う。

### 14.1 必須の動作

- B/D両方をRGB_Iモードに維持する。
- B/DのLED電源を同じ切替イベントでOFFにする。
- B/DのLED電源を同じ切替イベントでONにする。
- 左右のRGBデータを継続取得し、各サンプルに時刻情報を付ける。
- B/DのON/OFF状態と切替時刻をログに残す。
- 一方のポートだけ失敗した場合、左右の状態が不一致のまま通常走行を継続しない。安全な共通状態（原則AUTOまたは両方ON）へ戻すか、実験を停止する。

### 14.2 「同じタイミングでAPIを呼ぶ」だけでは不十分

BとDは独立したHブリッジである。通常のソフトウェアAPIを順番に呼ぶ場合、命令発行時刻は必ずしも同一ではない。関数呼び出し間隔、割り込み、タスクスケジューリング、低レベルドライバの処理時間により、電気的な切替時刻に差が生じる可能性がある。

そのため、以下を区別して設計・測定する。

1. **指令同期:** B/DへのON/OFF要求を同じ制御周期・同じイベントで発行する。
2. **電気的同期:** Hブリッジ出力電圧が実際に変化する時刻の差。
3. **光学的同期:** 左右LEDの発光・消灯が実際に変化する時刻の差。
4. **データ同期:** 左右RGB値がそれぞれどの測定区間・時刻を表しているか。

授業用の最初の実装では、B/D両方の要求を一つの専用APIで受け取り、同一タスク内で連続して低レベル出力を更新する方式を検討する。これで十分な同期精度が得られるかは実測で判定する。

より厳密な同期が必要な場合は、B/DのPWM/GPIO更新を共通タイマーや同一タイマーイベントに揃える方法を調査する。ただし、Hubのハードウェア構成・PWMチャネル割り当て・既存ポートドライバとの競合を確認せずに、レジスタを直接書き換えてはならない。

### 14.3 推奨API設計

単一ポートAPIだけでなく、B/Dのペアを一度に指定できるAPIを用意する。

設計案（未実装）:

```c
typedef enum {
    PUP_COLOR_LED_AUTO = 0,
    PUP_COLOR_LED_ON,
    PUP_COLOR_LED_OFF
} pup_color_led_power_t;

pbio_error_t pup_color_sensor_led_pair_set(
    pup_device_t *sensor_b,
    pup_device_t *sensor_d,
    pup_color_led_power_t state
);
```

このAPIは左右ペアを一つの操作として扱い、両方のデバイス種別・ポートID・電源要求極性を事前確認してから更新する。片側だけが不正な場合は、可能な限り出力を変更する前にエラーとして返す。既存の単一ポートAPIを残す場合も、同期点滅の授業課題ではペアAPIを使用する。

なお、B/Dそれぞれに異なる状態を指定する診断機能は残してもよいが、通常のまいまい式動作では同期ペアAPIを標準とする。

### 14.4 同期検証項目

| 試験 | 測定対象 | 合格判断 |
|---|---|---|
| B/D同時OFF | Hブリッジ出力の変化時刻 | 左右の差が測定・記録され、許容値以内 |
| B/D同時ON | Hブリッジ出力の変化時刻 | 左右の差が測定・記録され、許容値以内 |
| LED光学応答 | 左右LEDの実発光・消灯時刻 | 電気的同期との差を把握 |
| RGB取得 | 左右の受信時刻・値更新 | 両方とも更新が継続 |
| 連続点滅 | 反復周期・ジッタ | 欠落・周期逸脱・左右位相ずれを記録 |
| 片側エラー | 一方の通信切断・再同期 | 不一致状態を検出し安全側へ遷移 |

最初はオシロスコープまたはロジックアナライザでB/DのHブリッジ出力変化を測る。LED光学応答はフォトダイオード等で別に測定できれば望ましい。ソフトウェアログだけでは、電気的・光学的な同時性を証明できない。

### 14.5 検証順序の変更

従来のPhase 2（Bポート単独）を通信・電源遮断の安全性確認として残す。ただし、実用方式の成立判定はB/D両側を接続した同期試験で行う。

- Phase 2A: B単独でCoast中のUART/RGBデータ受信を確認。
- Phase 2B: D単独でも同じ確認。
- Phase 3A: B/DペアAPIによる同時OFF/ONを確認。
- Phase 3B: 電気的・光学的切替時刻差を測定。
- Phase 3C: 左右RGBのデータ更新時刻とサンプル対応関係を評価。
- Phase 3D: 同期状態を維持したまま10Hz、25Hz、50Hz等の点滅試験へ進む。

**B/Dの同期点滅が安定して成立しない場合、左右カラーセンサを用いた今回のまいまい式方式は採用しない。** 片側だけの動作成功をもって方式全体の成功とは判定しない。


## 15. 走行方針：補正周期は変更せず、補正機能をON/OFFする

**設計方針として、走行速度に応じて補正値の更新周期を動的に変更する方式は採用しない。補正を使うか使わないかの2状態に分ける。**

ユーザーの意図は、速度が高い区間では補正を行わずRGBの連続取得・応答性を優先し、低速で確実性が必要な区間では固定周期のまいまい式補正を有効にすること。補正ON中の点滅周期・補正値更新周期は一定に保つ。

### 15.1 2つの動作モード

| 項目 | 補正ON | 補正OFF |
|---|---|---|
| LED | B/D同期点滅 | B/Dとも常時点灯 |
| RGB_Iモード | 維持 | 維持 |
| RGB取得 | ON/OFFの両状態で取得 | 通常RGBを連続取得 |
| 補正演算 | ON/OFFペアから補正値を計算 | 行わない |
| 更新周期 | 固定 | 補正周期なし。通常RGB取得 |
| 主な用途 | 低速・確実性重視 | 高速・応答性重視 |

補正ON時の基本周期は、センサ公称100Hz（10msごとの測定更新）を前提とした理論目標として、LED ONサンプルとLED OFFサンプルを各10msで取得し、1ペア20ms、補正値50Hzを検討する。ただし、これは達成済みの実測性能ではない。LEDの電気的・光学的応答、実際のRGB更新時刻、左右同期、サンプルの有効性を実機で確認して確定する。

**一度補正ONを採用した区間では、更新周期を速度に応じて変更しない。** 目標周期を満たせない場合は、周期を走行中に変えるのではなく、実測に基づいて補正ONの固定周期を設計段階で決定する。

### 15.2 走行区間での使い分け

補正ON/OFFは走行区間・走行戦略に基づいて選択する。

例:

- 高速直線: 補正OFF。常時点灯RGBで高速応答を優先。
- 低速カーブ・小半径カーブ: 補正ONを候補とする。
- 分岐・色判定・外乱光の影響が大きい区間: 補正ONを候補とする。
- スタート直後や最終区間: コース特性と必要な確実性に応じて選択。

これは初期案であり、区間ごとのON/OFFは実機走行で比較して決定する。高速時に補正OFFが必ず優れる、また低速時に補正ONが必ず必要とは断定しない。

### 15.3 モード切り替え時の処理

補正ON/OFFを切り替えるときは、B/Dを必ず同期して遷移させる。

**補正OFF → 補正ON**
1. B/DのLED電源を同時にOFF/ONする固定周期制御へ移行する。
2. RGB_Iモードを維持する。
3. 最初の有効なON/OFFペアが左右とも揃うまで、古い補正値を使用しない。
4. 左右両方のペアが有効になってから補正演算を開始する。

**補正ON → 補正OFF**
1. B/Dの点滅を同時に終了する。
2. B/DのLED電源を常時ON状態にする。
3. 補正値・ペア履歴を無効化する。
4. 以降は通常RGB値をそのまま使い、古い補正値を適用しない。

片側だけ遷移に失敗した場合は、左右で異なる測定方式のまま走行を続けない。エラーを検出して両側を共通の安全状態へ戻すか、走行を停止する。

### 15.4 制御周期との関係

既存ライントレースの100Hz制御周期は維持する。補正ON時は固定周期で更新された最新の有効補正値を、各制御周期で参照する。補正値が更新されない制御周期では直近の値を保持する。補正OFF時は補正値を参照せず、通常RGB値から反射量・色特徴を計算する。

この構成により、走行制御周期と補正更新周期を独立させつつ、補正周期自体を走行中に変更しない。

### 15.5 検証・比較方針

同じコース・同じ区間・同じ目標速度で、補正ONと補正OFFを比較する。

記録項目:
- 左右の生RGB値
- 補正ON/OFF状態
- ON/OFFサンプルの取得時刻
- 補正値と補正値の有効/無効フラグ
- 左右センサの同期誤差
- ライントレース誤差・ライン見失い回数
- 走行速度・区間タイム
- 制御周期の実測値・オーバーラン
- LED切替時の通信エラー・異常値

評価は速度だけでなく、完走率、ライン逸脱、復帰回数、区間時間、外乱光変化への耐性を含める。

### 15.6 設計上の決定事項

- 補正更新周期を走行中に動的変更しない。
- 補正ON/OFFの2モードを基本とする。
- 補正ON時はB/D同期点滅・固定周期。
- 補正OFF時はB/D常時点灯・通常RGB連続取得。
- 既存100Hzライントレース制御は維持する。
- 高速直線では補正OFF、低速で確実性が必要な区間では補正ONを初期仮説とする。
- 最終的な区間選択は実機比較で決める。

**目的は補正を常時行うことではない。必要な区間だけ補正を使い、不要な区間ではRGB取得の応答性を優先することである。**


## 16. 採用するポート配置：カラーセンサC/D、ForceセンサB

ユーザー判断により、実験機体のポート配置は次を第一候補として採用する。従来のB/Dカラーセンサ配置は同期制御の観点から変更する。

| ポート | 接続機器 | 用途 |
|---|---|---|
| A | 右駆動モーター | 変更なし |
| B | Forceセンサ | 従来Cから移動 |
| C | 左カラーセンサ | 従来Bから移動 |
| D | 右カラーセンサ | 維持 |
| E | 左駆動モーター | 変更なし |

### 16.1 採用理由

SPIKE Prime HubのHブリッジ割り当ては、SPIKE-RTが参照するPybricksの `prime_hub_spike-rt/platform.c` で次のように定義されている。

- Port B: GPIOE、TIM1
- Port C: GPIOB、TIM4
- Port D: GPIOB、TIM4
- Port E: GPIOC、TIM3

C/Dは同じTIM4に加え、HブリッジGPIOが同じGPIOBに配置されている。B/Dの組み合わせより、C/Dの方が共通タイマー・同一GPIOポートを利用した同期更新を検討しやすい。

特にCoast状態への遷移は各ポートのHブリッジ両出力をLOWにする処理である。C/DのGPIOピンがGPIOBにまとまっているため、STM32のGPIOB BSRRを使った一括ビット更新が実装可能か調査する価値がある。これが可能なら、左右のCoast切り替えを単一レジスタ書き込みで実行でき、ソフトウェア逐次呼び出しより出力タイミング差を抑えられる可能性がある。

ON状態の電源供給では、TIM4の異なるPWMチャネルを使う構成となる。共通タイマーを使うことはタイマー基準の同期に有利だが、チャネルごとのGPIO Alternate Function、PWM出力、極性、Hブリッジの状態遷移を正しく構成する必要がある。**同一タイマーであることだけで完全同期が保証されるわけではない。**

### 16.2 配線変更

物理的な変更はカラーセンサとForceセンサの差し替えを基本とする。

- 左カラーセンサ: B → C
- Forceセンサ: C → B
- 右カラーセンサ: Dのまま
- 駆動モーター: A/Eのまま

### 16.3 ソフトウェアで必ず更新する箇所

ポート変更は配線だけで完了しない。次を確認・更新する。

1. `PID_Line_Tracer_V2.c` の左右カラーセンサポート定義をC/Dにする。
2. Forceセンサポート定義をBにする。
3. 既存のセンサ取得・初期化・切断時処理が新しい割り当てに追従するか確認する。
4. すべての授業課題・サンプルでB/C/Dの固定割り当てを検索し、影響範囲を整理する。
5. 実験用アプリではカラーセンサC/DのペアAPIだけを同期LED制御対象にする。
6. C/Dがカラーセンサとして認識されていることを実行時に確認し、誤接続時はHブリッジを操作しない。
7. ForceセンサBの開始・停止判定が従来どおり動作することを確認する。

既存授業の全課題で同じポート配置が前提になっているとは限らないため、共通のポート定義を一括変更する前に、課題ごとの前提を棚卸しする。既存課題を壊さないため、最初は実験用アプリまたは実験用コピーでC/Dカラー、B Forceの構成を試す。

### 16.4 同期制御の実装方針

C/DペアのON/OFF制御は、通常の個別モーターAPIを2回呼ぶだけでなく、共通の低レベル処理を設計する。

- OFF: GPIOB上のC/D両Hブリッジ出力をLOWへ一括更新できるか調査する。
- ON: TIM4の該当PWMチャネルを適切な極性・出力状態にし、C/D両ポートへ電源供給する。
- 切り替え時: PWM停止、GPIOモード切り替え、出力設定の順序で短絡や意図しない過渡状態が起きないようにする。
- BSRRの一括書き込みは、該当ピンの所有権がHブリッジドライバにあることを確認し、他のGPIO機能と競合しない場合だけ採用する。
- タイマー設定は既存TIM4利用機能との競合を調査する。PWM周波数・ARR/PSCを変更して他の機能を壊さない。
- ON/OFF両方の実際の出力電圧・光学応答時刻を測定する。

### 16.5 この配置を前提とした検証

- C/Dカラーセンサを接続し、RGB_I取得が両方で成立すること。
- B Forceセンサの取得・開始停止判定が成立すること。
- C/DのHブリッジ出力がGPIOB上で想定どおりであること。
- C/DのCoast切り替えを一括更新した場合の左右出力差を測定すること。
- C/DのON電源供給がTIM4のPWMチャネルで安全に成立すること。
- A/Eモーター制御が従来どおり動作すること。
- 既存課題のうちポート配置が固定されているものを洗い出し、必要なら実験用構成と従来構成を分離すること。

### 16.6 採用判断

**今後の実験設計では、C/Dを左右カラーセンサ、BをForceセンサ、A/Eを駆動モーターとする配置を第一候補とする。**

この配置は同期制御に有利なハードウェア割り当てを活用するための設計判断であり、GPIO一括更新・TIM4同期PWMの実装成立や実機同期精度は未検証である。配線を変更しただけで既存授業の全プログラムがそのまま動くとは仮定せず、実験用アプリから段階的に確認する。


## 16. 実装着手：C/D専用LEDペア制御APIと初期テストアプリ

### 16.1 実験ブランチに追加したもの

ブランチ `feature/color-sensor-led-power-control` に、以下を追加した。

- `.github/scripts/patch-color-sensor-led-power.py`
  - ActionsがcheckoutしたSPIKE-RT v0.2.0の作業コピーへ、カラーセンサ用ペアAPIをパッチする。
  - upstreamのSPIKE-RTリポジトリは変更しない。
- `apps/assignments/Color_Sensor_LED_Pair_Test/`
  - C/Dにカラーセンサを接続してLEDペア制御とRGB取得を試す初期テストアプリ。
- `.github/workflows/build-and-deploy.yml`
  - 実験ブランチをpushビルド対象に追加。
  - Port F有効化パッチの後にカラーセンサLED制御パッチを適用。
  - Pagesへの公開は従来どおりmain限定。
- `.github/scripts/incremental-firmware.py`
  - カーネルパッチファイルの内容を全アプリのビルドfingerprintへ含める。
  - cache versionをv2へ更新し、以前のバイナリを誤再利用しないようにする。

### 16.2 追加API

`drivers/include/spike/pup/colorsensor.h` に、次の専用APIを追加するパッチを用意した。

```c
pbio_error_t pup_color_sensor_led_pair_set(
    pup_device_t *sensor_c,
    pup_device_t *sensor_d,
    bool led_on
);
```

仕様:

- PrimeHubのCポートに接続されたSPIKEカラーセンサと、Dポートに接続されたSPIKEカラーセンサのペア専用。
- 両方のデバイス種別がSPIKEカラーセンサであり、ポートがC/Dの正しい組み合わせであることを検査する。
- `led_on == true`: C/DそれぞれのHブリッジをPin1-positive方向に駆動する。実装は `pbdrv_motor_driver_set_duty_cycle(..., -PBDRV_MOTOR_DRIVER_MAX_DUTY)` を使用。
- `led_on == false`: C/DそれぞれのHブリッジを `pbdrv_motor_driver_coast()` でCoastにする。
- センサのLUMPモードは変更しない。呼び出し側はRGB_Iを維持し、通常の `pup_color_sensor_rgb()` で取得する。
- 汎用モーターAPIやLIGHTモードAPIを使用しない。
- C/Dの両デバイスとHブリッジハンドルを事前検査してから出力変更する。
- 片側の出力設定が失敗した場合、反対側もCoastへ戻すbest-effort rollbackを行う。

実装は `drivers/spike/pup/pup_device.c` 内で行う。ここでは `pup_device_t` の内部にある `pbio_iodev_t` とポートIDへアクセスできる。HブリッジのデバイスIDはPrimeHubのA..F配列に対応し、C=2、D=3。

### 16.3 同期性に関する重要な制限

この最初のAPIは「ペアを一つの関数呼び出しで扱う」ものだが、CとDの低レベル関数は順番に呼ばれる。したがって、電気的な完全同時切り替えを保証するAPIではない。

C/Dは同じTIM4を共有し、CのHブリッジはTIM4 CH1/CH2、DはCH3/CH4を使用する。同じタイマーを使うためPWM位相を揃えやすいが、GPIOモード変更・CCR設定の書き込み時刻差は残る。

初期実装ではこの方式で安全性・機能成立を確認し、実測した左右切り替え時刻差が要求を満たさない場合に限り、TIM4の共通イベントやGPIOB BSRRによる一括出力更新を検討する。タイマー/GPIOレジスタの直接操作は、現在のドライバ状態との整合性を確認するまで導入しない。

### 16.4 初期テストアプリ

`apps/assignments/Color_Sensor_LED_Pair_Test/` を追加した。

- C: 左カラーセンサ
- D: 右カラーセンサ
- 既存のB Forceセンサ、A/Eモーターは使用しない。
- 起動時に両センサをRGB_Iで読み、初期モードを確立する。
- ペアAPIでLED ON/OFFを500msごとに切り替える。
- 各状態で10ms間隔を目標に左右RGBを取得する。
- 100msごとに状態番号・状態経過時刻・左右RGBをsyslogへ出力する。

これは最初の低速機能試験であり、50HzのLED点滅試験ではない。RGB取得APIがブロッキングする可能性があるため、10msは待機要求であって、実際の取得周期を保証しない。ログの時刻と実測周期を確認する。

### 16.5 初期テストの接続

| Hubポート | 接続 |
|---|---|
| A | 右駆動モーター（テストアプリでは未使用） |
| B | Forceセンサ（テストアプリでは未使用） |
| C | 左カラーセンサ45605 |
| D | 右カラーセンサ45605 |
| E | 左駆動モーター（テストアプリでは未使用） |

### 16.6 ビルド・実機確認の状態

この変更をpushした結果、実験ブランチでGitHub Actionsのビルドが起動した。起動確認時点ではrun `50771686123` はqueued/pendingであり、ビルド成功・失敗はまだ確認していない。

したがって、次の段階は:
1. Actionsでパッチ適用・Cアプリのコンパイルが成功するか確認。
2. 失敗した場合はログを見て修正。
3. ビルド成功後、実験用ファームウェアをWebUSBでHubへ書き込む。
4. C/Dカラーセンサ接続で、LED ON/OFF・RGB値・UART継続を実機確認。
5. その後に左右の電気的・光学的同期誤差を測る。

**この時点では、APIとテストアプリのソースを実験ブランチに追加した段階であり、実機でLEDが消灯することやRGB取得が継続することは未確認。**


### 16.7 テストアプリをON/OFFペア取得方式へ更新

初期の500msごとの単純点滅テストから、1回の関数呼び出しでON/OFFの左右RGBを取得する方式へ更新した。

アプリ内の `acquire_color_pair()` が次を一括実行する。

1. C/D LEDペアをON。
2. 10ms待機。
3. C/DのRGB_I値を取得。
4. C/D LEDペアをOFF。
5. 10ms待機。
6. C/DのRGB_I値を取得。
7. 左右それぞれの `RGB_ON - RGB_OFF` を符号付き差分として計算。
8. 次のペア取得に備えてC/D LEDペアをONへ戻す。

差分は診断段階では負値も保持する。負値を0へ丸めると、ノイズ・古いサンプル・照明変化の兆候を見落とす可能性があるため。

各ペアの実際の処理時間を `fch_hrt()` で測定し、5ペアごとにUSBシリアルログへ出力するようにした。これにより、理論上の20ms/ペア（50Hz）に対して、実際の関数実行時間がどの程度かを確認できる。

注意:
- 10ms待機は100Hz公称更新レートを参考にした初期値であり、新しい測定値の到着を保証するデータレディ同期ではない。
- 左右のRGB取得APIは順番に呼び出すため、左右のサンプル時刻は完全同時ではない。
- `fch_hrt()` の測定値は関数全体の所要時間であり、LEDの電気的/光学的切替時刻差そのものではない。
- 50Hzが得られるか、サンプルが新鮮か、補正値が有効かは実機ログで判定する。


## 17. シミュレーション結果の確認と光学モデル改良

### 17.1 2026-12-21 run 376 の結果

GitHub Actions run [50777016285](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50777016285) はファームウェアビルド・シミュレーションとも成功した。成果物 `color-sensor-led-pair-line-trace-simulation` の `comparison.json` で確認した結果:

| Route | Disturbance | Correction OFF | Correction ON |
|---|---|---:|---:|
| L | nominal | 152.27s / PASS | 158.54s / PASS |
| L | compound | 179.27s / PASS | 164.02s / PASS |
| R | nominal | 156.47s / PASS | 155.64s / PASS |
| R | compound | 158.62s / PASS | 158.43s / PASS |

全8ケースが完走した。Correction ONはnominal Lで6.27s遅く、compound Lで15.25s速く、nominal Rで0.83s速く、compound Rで0.19s速かった。現段階ではケース数が少なく、補正の一般的優位性は結論できない。最大ライン距離はOFF 16mm、ON 12.65～16mm、復帰回数はOFF 0～2、ONは全ケース1回だった。

### 17.2 初期モデルの限界を確認

最初のモデルではLED-OFFサンプルをLED-ON路面信号の15%と仮定し、ON-OFF差分を0.85で割っていた。これは簡易的なスケール整合であり、LED照明成分と環境光成分を独立に表現していなかった。

このモデルでは外乱光オフセットとゲインの扱いが物理的に曖昧であり、補正効果の評価に使うには不十分と判断した。

### 17.3 改良モデル

`host_spike_lr_optical.c` の補正ONモデルを次のように変更した。

- LED-ON: 路面反射によるLED由来信号 + 環境光由来信号
- LED-OFF: 環境光由来信号のみ
- ONとOFFの間隔: 10ms
- 補正値: ON - OFF（追加の0.85正規化なし）
- 環境光オフセット・色かぶり・ゲイン・ノイズはON/OFF両サンプルへ別時刻で反映
- 環境光がペア中に一定なら差分で除去され、ペア間に変化した分は残差となる

これは前モデルより原理に沿うが、まだ仮定モデルである。LEDスペクトル、センサ分光感度、実際の室内照明波形、LED消灯時のADC更新挙動を測定したモデルではない。外乱ゲインの物理的解釈やノイズ統計も実測で校正する必要がある。

### 17.4 次のシミュレーション

新モデルで同じL/R・nominal/compoundを再実行し、前runとの単純な勝敗だけでなく、次を確認する。

- 8ケースすべての完走
- 区間時間と復帰回数
- ライン誤差と軌跡
- ON/OFFペア中の環境光変化残差
- 補正ONが通常条件を悪化させないか
- compound条件で一貫した改善があるか

このシミュレーションは制御アルゴリズムの比較用であり、SPIKE Prime 45605の実機動作やLED切替タイミングを証明するものではない。


### 17.5 改良モデルのコンパイル修正

改良モデル初回実行では、C言語の構造体代入に型付き複合リテラルが必要な箇所でコンパイルエラーとなった。`pair_cache[idx]={...};` を `pair_cache[idx]=(pup_color_rgb_t){...};` に修正した。修正コミット `f6a047e`。その後の最新ブランチpushでActions run `50777791703` を起動し、再実行を確認中。

### 17.6 旧モデルの結果の扱い

run `50777016285` の全8ケース完走結果は、旧モデル（LED-OFFをLED-ON路面値の15%とし、0.85で正規化）に対する結果である。改良モデル（ON=LED反射+環境光、OFF=環境光のみ、ON-OFF差分）による結果ではない。旧モデルのA/B結果を改良モデルの性能証拠として流用しない。改良モデルの新しい成果物が得られたら、別結果として記録する。


## 18. 改良光学モデルでのL/R走行比較（run 379）

GitHub Actions [run 50777791703](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50777791703) は、SPIKE-RTビルドとシミュレーションの両方が成功した。成果物 `color-sensor-led-pair-line-trace-simulation` の `comparison.json` を確認した。

| コース | 条件 | 補正OFF | 補正ON | ONの時間差 |
|---|---|---:|---:|---:|
| L | nominal | 152.27s | 158.31s | +6.04s (+3.97%) |
| L | compound | 179.27s | 176.74s | -2.53s (-1.41%) |
| R | nominal | 156.47s | 155.60s | -0.87s (-0.56%) |
| R | compound | 158.62s | 150.69s | -7.93s (-5.00%) |

8ケース全て完走。最大ライン距離は全ケース16.0mm。復帰回数はOFFが0/2/1/1、ONが1/2/1/0（L nominal/L compound/R nominal/R compound）。R compoundでは補正ONにより復帰が1回から0回、走行時間が約5%短縮した。一方、L nominalでは約4%遅くなり復帰が0回から1回へ増えた。

### 18.1 評価

- 補正ONは全条件で一律に速くなるわけではない。
- 複合外乱条件ではL/RともONの方が少し速い結果だが、Lでは差が小さく復帰回数は変わらない。Rでは改善が比較的大きい。
- 通常条件ではLでONが遅く、Rではほぼ同等。
- したがって現時点では、補正を常時ONにする根拠はない。ユーザーの方針どおり、必要な区間だけ補正ON、速度・応答性を優先する区間はOFFという仮説を維持する。

### 18.2 解釈上の制限

これは仮定した光学・照明モデルと既存のホスト側ライントレースプログラムでの結果である。LED点灯スペクトル、センサADCの変換周期、LUMP UARTの実データ更新タイミング、LEDの実際の光学応答、左右C/D切替同期誤差はモデルで実測再現されていない。照明条件もnominal/compound各1条件のみである。結果から実機での補正効果や勝率を断定しない。

### 18.3 次の検証

1. 照明外乱の開始時刻・強度・色成分を複数seedで振り、同じL/R条件を複数回試行する。
2. 補正ONが効く区間と効かない区間をログの時系列で特定する。
3. LED OFF測定を10ms後の同一点サンプルとして扱う現在の簡略化を見直し、走行中のセンサ位置移動とペア時刻差をモデルに入れる。
4. 実機のC/DセンサでLED ON/OFFとRGB更新の時刻を測り、光学モデルの係数を同定する。

成果物: [Actions run 379](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50777791703)。


## 19. 複数seed・照明フリッカ周波数の追加検証

単一のnominal/compound条件だけでは補正ON/OFFの再現性を判断できないため、独立したシミュレーションworkflowを拡張した。

### 19.1 追加した条件

- 既存の `real_a`～`real_f`: 固定seedを持つ車輪差、ジャイロドリフト/ノイズ、左右センサ周期・遅延差、スリップ等を含む仮説ストレス条件。
- `flicker50`, `flicker60`, `flicker100`, `flicker120`: LED ON/OFFの10ms間隔に対して、環境照明の50/60/100/120Hz周期変動を与える仮説条件。

これらの振幅・頻度・seedは実際の教室照明を測った値ではなく、感度を見るための仮定である。特に50Hz/60Hzでは10msのON/OFF間隔により照明位相が大きく変わるため、差分補正に残差が生じる可能性を確認する。100Hzでは10msが1周期に相当するため、理想正弦波なら同位相となるが、実機のサンプル時刻ジッタや波形歪みで結果は変わり得る。

### 19.2 実行方法

独立workflow `.github/workflows/led-correction-simulation.yml` は、補正OFF/ONそれぞれについてL/R、nominal/compound/inverse/postlight、real_a-f、flicker50/60/100/120を実行し、比較表と軌跡画像をartifactへ保存する。合計は2モード×2コース×14条件=56ケースを想定。

### 19.3 追加で注意するモデル仮定

- LED-OFFサンプルはONから10ms後に同じ路面位置を見たものとして扱う。走行中のセンサ移動・姿勢変化による空間差はまだ完全にはモデル化していない。
- 環境光のノイズは各サンプルで独立に生成する簡易モデル。
- フリッカは正弦波であり、PWM調光や整流リップルの実波形ではない。
- LED/受光素子の応答遅延、UARTの実サンプル保持・更新タイミング、左右の実際の切替位相差は未同定。

### 19.4 解釈方針

複数条件で補正ONの勝率だけを見るのではなく、照明フリッカ周波数ごとのON-OFF補正残差、完走率、走行時間差、復帰回数、最大ライン誤差を比較する。特定の仮定条件だけで改善した場合は、その条件に限った結果として扱い、授業環境一般へ外挿しない。


### 19.5 追加シナリオ実行時の条件漏れを検出・修正

最初の拡張run `50780658677` の成果物を確認したところ、OFF側にはflicker50/60/100/120が含まれる一方、ON側のworkflow引数にこれら4条件が入っていないことを発見した。そのためflicker条件のON/OFFペア比較は成立していない。比較表のON側がnullとなる行があることから検出できた。

workflowのON側引数にも同じ14条件を指定する修正を行い、run `50780851905` を起動した。修正版runの成果物で、OFF/ON双方に同じ56条件（各モード28ケース）が存在することを確認してから比較する。旧runのflicker条件はOFF側の単独ストレス結果としてのみ扱い、A/B比較には使わない。


## 20. 28組のペア比較結果（run 7）

GitHub Actions [run 50780851905](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50780851905) のartifact `led-correction-standalone-simulation` を取得し、`comparison.json` を直接解析した。OFF/ONの同一条件が28組あり、両方完走は28/28組。

集計:
- 補正ONの走行時間が短い: 19/28組
- 補正ONの走行時間が長い: 9/28組
- 走行時間差（ON-OFF）の平均: -0.86秒、中央値: -1.33秒
- 復帰回数合計: OFF 62回、ON 64回（ONが2回多い）
- 最大ライン誤差は全ケース16.0mm（この指標では差が出ていない）

条件別の平均時間差（ON-OFF）:

| 条件 | L | R | 2コース平均 |
|---|---:|---:|---:|
| compound | -2.53s | -7.93s | -5.23s |
| inverse | -7.32s | -14.73s | -11.03s |
| postlight | -13.91s | +5.72s | -4.09s |
| real_a | +7.13s | +7.77s | +7.45s |
| real_b | -5.53s | +15.72s | +5.09s |
| real_c | -1.34s | -21.06s | -11.20s |
| real_d | +4.72s | -12.33s | -3.80s |
| real_e | -7.05s | +23.92s | +8.44s |
| real_f | -7.17s | -0.64s | -3.91s |
| flicker50 | +13.88s | -1.96s | +5.96s |
| flicker60 | -7.16s | -0.92s | -4.04s |
| flicker100 | -1.31s | -1.52s | -1.42s |
| flicker120 | +7.27s | -1.02s | +3.12s |
| nominal | +6.04s | -0.87s | +2.58s |

プラスは補正ONで遅くなったことを示す。各条件は固定された仮説シナリオ1回ずつであり、統計的再現性や現実の発生確率を示さない。全体平均-0.86秒はコース・シナリオの異なるケースを単純平均した値で、一般性能の代表値として解釈しない。

### 20.1 判断

- 補正ONは28組中19組で時間短縮したが、復帰回数合計はOFFより2回多い。時間短縮と走行安定性が一致していない。
- 50HzフリッカではLが13.88秒悪化し、Rは1.96秒改善。60Hzは両コースで改善。100Hzも両コースで小幅改善。120HzはLで悪化、Rで小幅改善。
- 同じ照明周波数でもコース方向で結果が異なるため、単純に「50Hzなら補正ON」と決めることはできない。
- real_a/eは両コース平均で悪化。real_cは改善が大きい。仮説条件の内容に依存している可能性が高い。

したがって、現段階で補正ONを使う区間を周波数だけで決める根拠はない。ユーザーの方針である補正周期固定・補正ON/OFF選択制を維持し、実機ログで外乱の影響が確認できた区間に限定してONを評価する。

## 21. 追加拡張試験 run 8

再現性の確認を広げるため、`real_a`～`real_x` の24仮説シナリオすべてをL/R両コース・補正OFF/ONで走らせるようworkflowを拡張した。既存のnominal、compound、inverse、postlight、flicker50/60/100/120も維持する。これにより各モード32条件、L/Rを含む合計64ケース/モード（128走行）を予定する。

実行run: [50782160001](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50782160001)。記録時点では補正OFF側の走行中で、結果未確定。完了後、同じ条件がON/OFF双方にそろっていることを確認してから集計する。


## 22. 64組の拡張A/B結果（run 7）

GitHub Actions [run 50782160001](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50782160001) のartifact `led-correction-standalone-simulation` を取得・解析した。OFF/ONの同一条件64組、合計128走行で、両方完走は64/64組。

全体:
- ONの走行時間が短い: 35/64組
- ONの走行時間が長い: 29/64組
- ON-OFF時間差の平均: -0.16秒、中央値: -0.97秒
- 復帰回数合計: OFF 211回、ON 211回
- 最大ライン誤差: 多くが16mm上限。飽和しており比較指標として識別力が低い。

条件群別:

| 条件群 | 組数 | ONが速い | ONが遅い | 平均時間差 ON-OFF | 復帰回数差 ON-OFF |
|---|---:|---:|---:|---:|---:|
| nominal/compound/inverse/postlight | 8 | 6 | 2 | -4.44s | -2 |
| flicker50/60/100/120 | 8 | 6 | 2 | +0.91s | +1 |
| real_a～real_x | 48 | 23 | 25 | +0.38s | +1 |

コース別:
- L: 32組中ONが速い17、遅い15、平均時間差+1.41秒、復帰回数差+5。
- R: 32組中ONが速い18、遅い14、平均時間差-1.72秒、復帰回数差-5。

### 22.1 重要な解釈

- 全体平均の改善は0.16秒にすぎず、補正ONに明確な一般的優位性は見られない。
- flicker群の平均はONが0.91秒遅い。50/60/100/120Hzという周波数だけで補正効果を決められない。
- real仮説群はONが23勝25敗でほぼ拮抗。特定シナリオで大幅改善する一方、real_l/real_i/real_j等では20～31秒悪化した。
- L/Rで傾向が異なる。C/Dセンサの左右配置・コース方向・補正モデルの左右非対称性が影響している可能性がある。
- 復帰回数合計は同じ。現モデルでは補正ONによる安定性向上を確認できていない。

このため、補正を常時ONにする方針は採らない。補正ON/OFFを選択する設計は維持するが、現時点で低速区間をONにするというルールも確定しない。実機の照明変動・センサ値に基づく区間判断が必要。

### 22.2 次の比較：走行速度依存性

補正周期は固定50Hzのまま、センサ前後位置・走行条件を35mm/sと55mm/sで比較するよう独立workflowを拡張した。各速度でL/R×32条件×ON/OFFを実行するため、合計256走行（128ペア）を予定する。比較表は `forward` をキーに含め、速度間で集計が混ざらないようにした。

実行run: [50782477296](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50782477296)。


## 23. 速度比較のパラメータ訂正と実際の速度スケール試験

前節22.2で記載したrun `50782160001` は、`--forward 35 55` を使用していた。しかしソースを再確認した結果、`--forward` は車速ではなくカラーセンサの前後取付位置（sensor_forward mm）であることが分かった。したがって、このrunはセンサ取付位置の比較であり、低速/高速走行の比較として解釈してはならない。前節の「速度依存性」説明を訂正する。

実際の走行速度を比較するため、`run.py` に `--speed-scales` を追加した。これはファームウェアCソースの `BASE_SPEED_STRAIGHT`、`BASE_SPEED_TURN`、`MAX_WHEEL_SPEED` を指定倍率でスケールしてから、各条件のホスト実行バイナリを個別にコンパイルする。今回の試験は0.75倍と1.0倍を比較する。LED補正周期は両方とも固定50Hz、ライントレース制御は100Hzのままとする。

workflowではOFF/ONの双方に同じspeed scale 0.75/1.0を設定し、比較キーにもspeed_scaleを含める。センサ前後位置は従来どおり55mmで固定する。

注意: 速度倍率は直線・旋回の基準速度と最大車輪速度を変えるが、リカバリ時などの個別固定速度定数すべてを一括倍率化するものではない。従って「機体全体の実測速度が厳密に0.75倍」とは言わず、ファームウェアの基準速度設定を0.75倍にした比較として扱う。実際の平均/ピーク速度は各走行ログの速度列から集計する。

実行run: [50782788490](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50782788490)。


## 24. 速度スケール試験の不具合発見と修正

run `50782788490` の成果物を解析したところ、speed_scale=0.75と1.0の全128比較行が完全に同じ走行時間・復帰回数になっていた。run.pyではソース文字列の#defineを正規表現で書き換えていたが、実際のコンパイル時に速度倍率が確実に反映されたことを保証できていなかった。従って、このrunは低速/通常速度比較として無効であり、速度依存性の証拠として使わない。

修正として、コンパイル時に `-DBASE_SPEED_STRAIGHT`、`-DBASE_SPEED_TURN`、`-DMAX_WHEEL_SPEED` を明示的に渡す方式へ変更した。0.75倍では185/100/225から139/75/169、1.0倍では185/100/225となる。ソース側の正規表現書き換えだけに依存しない。

修正版run [50783745754](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50783745754) を起動した。結果ではまずspeed_scale間で平均実測速度・走行時間が異なることを確認し、その後ON/OFFを比較する。同一結果なら速度倍率適用失敗として試験を無効扱いにする。


## 25. 修正後の速度スケールA/B結果（run 12）

GitHub Actions [run 50783745754](https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/50783745754) のartifact `led-correction-standalone-simulation` を取得し、OFF/ON両方の`summary.json`とCSV軌跡を解析した。各モード128ケース、同一条件128ペアを生成。比較表では走行時間が有効なペアが低速設定61組、通常設定64組。

速度倍率が走行へ反映されたことの確認として、L/nominal/OFFのCSVから正の左右車輪角速度の平均を計算した。0.75設定は平均99.4 deg/s、ピーク383.7 deg/s、1.0設定は平均125.7 deg/s、ピーク569.1 deg/sで、走行時間も異なる。よって前回の「速度倍率が反映されない」問題は解消したと判断する。ただし速度倍率は3つの基準マクロのみを変更し、他のリカバリ速度定数は固定なので、全区間の速度が一律0.75倍という意味ではない。

| 指標 | 0.75設定 | 1.0設定 |
|---|---:|---:|
| 有効なON/OFFペア | 61/64 | 64/64 |
| ONが速い | 33 | 35 |
| ONが遅い | 28 | 29 |
| ON-OFF時間差平均 | -0.48s | -0.16s |
| ON-OFF時間差中央値 | -0.36s | -0.97s |
| 完走数 OFF / ON | 57 / 60 | 64 / 64 |
| 復帰回数 OFF / ON | 227 / 218 | 211 / 211 |

条件群別のON-OFF平均時間差:

| 群 | 0.75設定 | 1.0設定 |
|---|---:|---:|
| nominal/compound/inverse/postlight | -2.34s | -4.44s |
| flicker50/60/100/120 | +10.13s | +0.91s |
| real仮説群 | -2.04s | +0.38s |

低速設定のflicker群では補正ONが平均10.13秒遅く、8組中3組のみ短縮。通常設定では平均0.91秒遅く、8組中6組短縮だが効果は小さい。real仮説群では低速設定で補正ONが少し有利、通常設定ではほぼ同等。条件数と仮定モデルの制約から速度依存の一般則とは結論できない。

### 25.1 結論

- 速度倍率の反映は確認できた。
- 低速だから補正ONが有利、高速だからOFFが有利という単純な傾向は出ていない。
- フリッカ群ではむしろ低速設定で補正ONの悪化が大きい。ON/OFF間10msの間に環境光位相が変わること、サンプル時刻・センサ移動のモデル仮定が影響している可能性がある。
- 補正ON/OFFの選択制を維持するが、速度だけを切替条件にする根拠は不足。実機の外乱検知・区間ごとの比較が必要。

このrunのシミュレーションworkflowは成功したが、同じコミットの別workflowであるSPIKE-RTビルドは失敗している。速度比較モデルの結果は得られたが、実験用ファームウェアのビルド成功と混同しない。
