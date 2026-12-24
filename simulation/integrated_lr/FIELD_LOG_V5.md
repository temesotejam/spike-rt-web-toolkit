# 実走行データ反映・分岐監査 v5（2026-12-24）

## 方針

- v4 の統合シミュレーションを起点に、実測に近いモデルと制御候補をホスト上で比較する。
- **main、実機用課題、Web書込の対象は未変更。** Cの候補は一時ディレクトリのみで変換・コンパイルする。
- 前半C blob `4d83b17e7ec6fd0e8b0c676e409d6e78122bda61`、後半C blob `326a456602e2f591a01257e61f01a2be57d2b9ae`。
- 完走判定（前半マーカー順、イベント1〜8、周回、線からの距離、音、後半格子4+3、外形内包、接触、時間）は緩和しない。真値はプラントと合否評価だけに使用する。
- L/Rの実機完走保証はしない。今回は後半格子の実走行ログなし。モデル・候補とも未確定。

## 実測の整理

| 項目 | L | R |
|---|---|---|
| 実機報告 | ライントレース経路は正しいが遅い | 2回目90度後、端切り替え動作は発生したが分岐先に進まず赤丸まで直進。赤丸到達時に本人が停止 |
| 校正 B 白/黒（0–100） | 81.6 / 23.5 | 85.4 / 26.1 |
| 校正 D 白/黒（0–100） | 73.9 / 20.1 | 77.1 / 22.1 |
| 走行中の反射の代表値 | B白80 B黒5、D白76 D黒4 | 最初の0.0–0.7 sのみ：B黒4、D白69–72 |
| 記録 | 約129.7 s、オドメトリ13.34 m、平均約103 mm/s | ヘッダ62.820 s、629件、FORCE_SENSOR、crossings_confirmed=2、mask=3。CSV行は8件 |
| IMU/encoder | 走行末の差約-42.6度、線形残差傾き約-0.321 deg/s | bias valid、0.72 deg/s。分岐周辺の時系列は取得できず |

USBが止まったのは走行中でなくDメニューのログ転送中。同期的なUSB CDC出力で待ち続ける可能性をコードから確認したが原因未確定。現状の629件がRAMにあればリセットで失われる可能性あり。ログを小分け・タイムアウト付きで出力する変更は別の実機修正として保留。

## 光学・運動モデル

- 校正時の黒白と動的な反射値を区別。各々の校正を初期値に使用し、動的な暗部フロア、白部、左右RGB比を走行データの代表値に合わせた候補を作成。
- LのRGB比をRへ適用する部分、Rの未取得黒白領域、10%までの位置依存ゲイン、モータ周期リップル3.5–5.5%、光学形状は仮説。
- `field-soft` は走行暗部フロア14/13、ゲイン変動5%、`field-observed` は上表の代表値、10%変動。現行v4の非同期センサ、線幅20 mm、24 mm中心間距離、光学面積、タイヤ径88 mm/幅144 mm設定も維持。
- 残差-0.321 deg/sは推定器間の差であって真のジャイロドリフトの同定値ではない。その値を残差仮説として採用し、反対符号 `field-inverse`、ノイズ候補3.5/7 deg/sを試験。
- `field-noise` は停止中にも7 deg/sの一様振幅のノイズを与えるため、5 deg/s以下の連続400サンプル校正が成立しない。実測では校正有効なので、この条件を実測と同じとはみなさない。走行振動のみ強い別仮説 `field-vibration` を追加（停止時は振幅5%）。
- `field-low-noise` は1.5 deg/s＋色かぶり0.25の別解釈。両係数を変えるため、結果を単一要因の効果とは解釈しない。
- `field-distance` は車輪有効進行率と有効トレッドを0.8倍にした距離差感度。実機の車輪寸法変更ではない。オドメトリ13 m程度は再現できても走行時間103–109秒で、L実測129.7秒とはまだ一致しない。
- `field-branch-slip` / `field-branch-slip-inverse` はRの分岐付近を中心に最大23%の片輪進行率低下、半径136 mmの仮想滑り領域を設定。符号両方を比較。実機で滑りが発生したと断定するためのモデルではない。光学・配置・制御遅れも別原因たり得る。位置はホストの物理外乱にのみ使用し、制御には提供しない。

## 分岐の判定と制御候補

現行Cの `edge_cross_update_gap` は左右の目標端に合った反射値の3回連続で取得完了となる。イベント2の青→黒とヘディング窓にも条件があるが、窓切れ時は色条件へ戻り、元の直線の端でも取得完了してしまう可能性が残る。R実測の2回確認済みと周回未遂は両立する。ログ欠落のため原因の特定ではない。

一時候補 `field-guard*`：
- Rのみ、イベント2の時点からの相対ヨーとエンコーダヨーを独立に記録。
- 段階1：90 mm以上かつ融合ヨー12度以上・encoder 8度以上・新しい端を安定追従。380 mmで達成できなければ停止。
- 段階2：250 mm以上・融合ヨー27度以上・encoder 20度以上・新しい端を安定追従。730 mmまたは11秒を上限にする。段階2まで次の青トリガを認めない。
- 未完了の赤を3連続検出した場合も成功ではなく停止。自動逆走・盲目的な再進入はしない。
- 端変更前後だけ輪指令上限150/190/230 deg/sを試験。旋回比を保ち、復帰での停止/後退を妨げない。観測時刻を基準とする。数値は未同定であり試験値。

一時候補 `field-260/300/340`：先頭・中間・最終直線の目印起点の短い窓に限定し、左右反射コントラスト及び誤差・操舵、ローカルIMU/encoderレートの一致・持続で追加の速度を決定。復帰や色、急角速度、見失い・不確かさでは直ちに追加速度を解除し、既存制御はそのまま。上限は輪指令deg/s（車体mm/sではない）。`field-guard150-l300` と `field-guard-l300` はこの追加加速をLのみとし、Rの分岐付近を保守的にする。

## 試験結果（走行時に観測できる情報のみで制御）

| 比較 | ケース数 | 主な結果 |
|---|---:|---|
| 速度候補、校正・光学・距離・ノイズ感度 | 100 | 旧モデルoffは全20件前半・全区間成功。field-observedは全20件前半成功、全区間はfield-300の1件のみ。強い停止時ノイズfield-noiseは全20件handoff失敗 |
| R分岐確認と高速化併用 | 54 | firmware 18/18前半、guard 18/18、guard-300 17/18。全区間はいずれも旧モデルの6件のみ。guard-300はfield-distance R real_dで逆方向の旋回を検出し停止 |
| 局所滑り、センサ前方35/55/65 mm | 36 | firmware 16/18前半、guard190 14/18。55 mmのRでは5/6→6/6、短い/長い取付では悪化例あり |
| R分岐上限・確認のみ比較 | 72 | v3、guard-check、guard150、guard230各16/18前半。guard150で55/65 mm計12/12、35 mmで4/6。全体成功はv3 1/18、guard150 3/18。候補選択に使ったデータであって独立検証ではない |
| Lのみ追加速度+R guard190 | 36 | 前半30/36（強い停止時ノイズ6件は無効校正でhandoff停止）、全区間9/36 |
| 停止時と走行時のノイズ区別・低色かぶり感度 | 48 | firmware / guard150+L300 は各前半24/24、各全区間13/24。Lの前半はfield-vibration 88.87→84.93秒、field-low-noise 84.23→80.77秒。格子で条件別の成功/失敗の入れ替わりもあり、全区間の安定性向上とは判断しない |

**実機報告に近い分岐失敗も再現**：局所滑り仮説の R 55 mm real_a で、firmware はイベント1,2の端変更を確認して音を出した後、マーカー3で順序が止まり、周回量0・赤円中心からレンズ中心最短約3.9 mmまで到達。guard190は同一物理条件で1〜8、9マーカー、周回量1.198を達成し赤到達。一方 R 35 mm nominal では同様の直進誤進入をguard190で検出し、赤丸より前（レンズ中心から赤円中心約716.5 mm）で停止。正常完走への回復ではない。成功例だけを抽出して評価しない。

L追加速度について、field-observed（3条件）で現行前半平均85.40 s→L 300上限候補83.73 s、約2%短縮。Rは現行85.90 s、guard190 86.17 s。field-distance Lは108.03→104.47 s。実機の129.7 sを再現できていないため、この短縮量を実機の予測とはしない。

## 今後

- 実機Rのイベント1、2周辺のRGB/左右端/ヨー/encoder/モータ指令の一連の記録が必要。復帰時と青→黒時の挙動を区別する。
- 実機のカラーセンサ前方距離、回転時の左右輪の滑り、停止時/走行時のIMUのノイズ、赤円/格子の色付き交点を測定する。後半のcolored_crossing/retry_limitが多発するため、格子までの安定性を宣言しない。
- ログ出力停止はUSBタイムアウト・分割出力・メニュー復帰、デバッグ出力別チャネルを別途検討する。Rの完全ログは不可欠だが、再取得不能ならまず短いログで転送を検証。
- 実機Cはこのブランチでも変更していない。新候補は書込対象にしない。選択は実測と追加検証の後。

## 再現

```bash
cd simulation/integrated_lr
python run_field_suite.py --output /tmp/field-speed --profiles off field-soft field-observed field-noise field-distance --candidates firmware v3 field-260 field-300 field-340 --disturbances nominal real_a --jobs 8
python run_field_suite.py --output /tmp/field-slip --profiles field-branch-slip field-branch-slip-inverse --routes R --disturbances nominal real_a real_d --forwards 35 55 65 --candidates firmware field-guard --jobs 8
python run_field_suite.py --output /tmp/field-sweep --profiles field-branch-slip field-branch-slip-inverse --routes R --disturbances nominal real_a real_d --forwards 35 55 65 --candidates v3 field-guard-check field-guard-150 field-guard-230 --jobs 8
python run_field_suite.py --output /tmp/field-motion --candidates firmware field-guard150-l300 --profiles off field-observed field-vibration field-low-noise --disturbances nominal real_a real_d --jobs 8
python run_field_suite.py --output /tmp/field-hybrid --candidates field-guard-l300 --profiles off field-soft field-observed field-inverse field-noise field-distance --disturbances nominal real_a real_d --jobs 8
```

CSVは同じシミュレーション条件の実行結果、ログ全量・実測CSV本体の転載ではない。失敗時のfront_tは停止までの値で、完走時間との平均比較に使わない。
