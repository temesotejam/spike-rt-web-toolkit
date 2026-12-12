# SPIKE-RT PID_Line_Tracer_V2 開発引継ぎ資料

- 作成日: 2026-12-12
- 対象: `temesotejam/spike-rt-web-toolkit`
- 作業ブランチ: `simulation`
- 正式版ブランチ: `main`（ユーザーの明示的了承なしに変更しない）
- この資料は、2026-12-11〜2026-12-12の長い開発チャットを新しいチャットから参照するための永続的な索引・引継ぎである。

## 0. 新しいチャットからこの会話を参照する方法

この会話の直接URL/会話IDは、現在のアシスタント実行環境から取得できていない。URLを推測してはならない。代わりに、次の2つを永続的な参照先として用意した。

1. GitHub上の本資料: `simulation/DEVELOPMENT_HANDOVER_2026-12-12.md`
2. ChatGPT Library上の同名Markdownファイル（この会話から保存）

新しいチャットの最初に、次を指示する。

> 前のチャット「SPIKE-RT PID_Line_Tracer_V2」の2026-12-11〜2026-12-12の開発を引き継いでください。まずLibraryで `SPIKE_RT_PID_Line_Tracer_V2_Handover_2026-12-12.md` を検索して全文を読み、GitHubの `temesotejam/spike-rt-web-toolkit` の `simulation/DEVELOPMENT_HANDOVER_2026-12-12.md` も取得して照合してください。必要なら過去チャット検索で「SENSOR_SWEEP」「9fcd91b」「左右のセンサからわかる値の目標値を連続して変える」などの語句を検索し、この会話の経緯を参照してください。引継ぎ資料だけを根拠に未確認事項を完了扱いせず、最新のGitHub状態を読み直してから作業してください。

※Libraryファイルは新しいチャットで `files.search` を使って検索できる。GitHub側の資料は公開/アクセス可能なリポジトリ上の永続参照。会話そのものの直接リンクではないが、会話の経緯・決定・未完了事項を失わずに再開するための参照点である。

## 1. プロジェクトの目的・進め方

SPIKE-RT上の `PID_Line_Tracer_V2` を、実機が使えない期間もGitHub Actions上のホストシミュレーターで改善する。最終的には競技2のコースを走行させるが、まず基本ライントレースを実用レベルにする。

ユーザーの作業方針:
- 小さな作業でよいので、必ず一つずつ実行する。
- 説明・方針だけで終わらず、可能な限り実際のファイル確認、変更、コミット、CI実行、ログ/成果物取得まで行う。
- 未実行・未確認の作業を完了扱いしない。
- エラーがあれば具体的なエラーを取得し、代替手段を試す。同じ失敗報告を繰り返さない。
- GitHubを開発・検証の中心にする。ローカルは補助としてよい。
- `main` はユーザーの明示的了承なしに変更しない。作業は `simulation`。
- シミュレーション成功を実機検証済みと表現しない。

## 2. GitHubリポジトリと主要パス

リポジトリ: `https://github.com/temesotejam/spike-rt-web-toolkit`

主要ファイル:
- `apps/assignments/PID_Line_Tracer_V2/PID_Line_Tracer_V2.c` — 実機用制御プログラム
- `simulation/host/host_spike.c` — ホスト側SPIKE API実装、仮想機体・センサー
- `simulation/host/host_spike.h` — ホスト用API宣言
- `simulation/host/compile_check.py` — 実機Cコードのホストコンパイル・実行・競技区間試験の起動
- `simulation/host/reconstruct_course.py` — 数値輪郭データからコース画像を再構築
- `simulation/host/prepare_course.py` — PNGをPPMに変換
- `simulation/host/extract_fixtures.py` — 競技コースの短区間fixtureを生成
- `simulation/host/run_fixtures.py` — fixture走行・CSV/log/overlay/metrics出力
- `simulation/host/sensor_sweep.py` — 横方向センサー出力スイープ
- `simulation/course_regions.json` — 競技コースの数値輪郭データ
- `simulation/competition_course_reference.py` — 過去に抽出した経路座標の参照（暫定縮尺）
- `.github/workflows/line-simulation.yml` — GitHub Actions

## 3. 実機ハードウェア・制御仕様

| 項目 | 内容 |
|---|---|
| 機体 | LEGO SPIKE Prime |
| RTOS | SPIKE-RT / TOPPERS ASP3 |
| 右モーター | A |
| 左モーター | E |
| 左カラーセンサー | B |
| 右カラーセンサー | D |
| フォースセンサー | C |
| IMU | ハブ内蔵 |
| 車輪直径 | 88 mm |
| 車輪間隔 | 144 mm |
| 制御周期 | 10 ms（100 Hz） |
| IMUサンプル | 2.5 ms（400 Hz相当） |
| ログ | 10 Hz、最大180秒/1800サンプル |

Cフォースセンサー操作:
- 短押し: 走行開始/停止
- 5秒長押し: メニューからプログラム終了

ユーザーの重要要件:
- 異常時にプログラム自体を勝手に終了させない。
- 走行を止めることはよいが、メニューへ戻っても走行ログを保持する。
- 異常時に追加サンプルを特別に記録する処理は不要。ログが途絶えた時点で原因を推測できるため、複雑化させない。
- 次の走行開始時に前回ログを消去してよい。

## 4. 重大不具合の背景

当初、ラインを大きく外れた後に走行が終わり、全ライトが消える/電源が落ちたように見える問題があった。ユーザーは「ライン認識が悪くなった」という説明は推測であり、原因として決めつけないよう指示している。ユーザーは電圧異常・センサー異常よりプログラム側を疑っているが、原因はログで切り分ける。

ログ上で区別すべきもの:
- `LINE_LOST` / `BOUNDARY recovery limit` による走行終了
- Cフォースセンサー操作による手動停止
- `LED all_off` などの表示状態
- メニュー復帰
- `ext_tsk` 等によるプログラム終了
- 実際のハブ電源断

LED消灯だけで電源断と断定しない。LINE_LOST終了とFORCE_SENSOR終了を混同しない。

過去の調査で、TOPPERS syslogに浮動小数点書式（例 `%.1f`）を含むフォーマットを渡した際、後続の可変長引数解釈が崩れる可能性があるため整数表現へ変更した経緯がある。これは原因候補/修正履歴であり、実機で根本原因と確定したわけではない。

## 5. Goal Hunterの扱い

Goal Hunterという名称は、将来、ライントレースに続く競技動作も統合できる段階で競技プログラム全体の名称として使う。現状は基本ライントレースが実用レベルに達していないため、旧Goal Hunterをメインから外して複雑化を避ける。現段階で復活させない。

競技後半の将来要件として過去に確認されたもの:
- 青色ライン/分岐の識別と進路選択
- 赤色ゴール認識後に少し前進
- 点数カウント不要
- 前方フォースセンサーによる接触検出不要

## 6. ホストシミュレーター

実機用Cコードをそのままホストコンパイルし、SPIKE APIをホストアダプターで置き換える方式。Python制御器を実機制御器の代用にする方式ではない。

実装済みの構成:
- モーター一次遅れモデル（時定数約110.773 ms）
- エンコーダ積分
- 差動二輪モデル（88 mm車輪、144 mmトレッド）
- 仮想カラーセンサー
- 仮想IMUの400 Hz相当協調呼び出し
- フォースセンサー/メニュー操作のスクリプト
- 走行CSVと軌跡画像出力

制約:
- TOPPERS実機のタスクスケジューリング/割込みを完全再現していない。
- IMU・床面・センサー光学モデルは近似。
- シミュレーション成功は実機性能の証明ではない。

## 7. 競技コース数値化

元画像は1058×719 px。画像ファイルそのもののGitHub転送で停滞したため、白背景と黒・青・赤の3色ラインに分類し、輪郭座標をJSONに格納する方針に切り替えた。

採用代表色（過去の抽出処理で使用）:
- 黒: RGB (0,0,0) `#000000`
- 青: RGB (21,112,184) `#1570B8`
- 赤: RGB (217,56,53) `#D93835`
- 白背景: RGB (255,255,255) `#FFFFFF`

数値データ:
- `simulation/course_regions.json`
- JSONサイズ: 28,490 bytes（当初格納時）
- `width=1058`, `height=719`, `palette`, `regions.black/blue/red`
- 各regionは輪郭`points`と`parent`を持つ。

GitHub格納コミット:
- `39379a99b6eb74091e360b39ea8f535471c4971d`

再構築スクリプト:
- `simulation/host/reconstruct_course.py`
- コミット `4e42796c5f44b6469179fb86b978db8b14fc9a98`
- CI接続コミット `7b68eee38ec503154eab12c77bec8f71a163f580`

以前、ローカル生成画像と4色分類画像の一致画素数0と報告された。ただし、輪郭の穴/parent処理を含む現在のGitHubスクリプトの実際の再構築結果をCIで再確認する。

暫定縮尺は4 mm/px。実際のコース寸法で校正済みではない。

## 8. 区間回帰テスト

実際のコース画像から次の6種類を切り出すfixtureを用意し、L/R各6区間、合計12区間をテストする。
1. 直線
2. 外周コーナー
3. 大円曲線
4. 小円曲線
5. 外周の青色分岐
6. 内側の青色接続部

主要スクリプト:
- `simulation/host/extract_fixtures.py`
- `simulation/host/run_fixtures.py`
- `simulation/host/compile_check.py`

各区間の初期位置、姿勢、checkpoint、制限時間は暫定値。checkpointは評価専用で、制御器に渡さない。

出力:
- 各区間CSV
- 各区間log
- `*_overlay.png`
- `competition_metrics.json`

重ね合わせ表示の色: 緑=軌跡、橙=checkpoint、紫=停止位置。

## 9. 区間テストの既知結果

初回の全区間試験（Actions run #62、run ID `48762742901`）:
- 12/12実行、通過0/12、LINE_LOST 12、ホストプロセス異常終了なし。

初期位置を調整した試験（run #63、run ID `48763726589`）:
- 通過4/12。
- 直線L/R成功、L外周コーナー/L小円成功。

仮想センサー中心間距離を40 mmから24 mmへ変更した試験（run #64、run ID `48775257364`）:
- 通過8/12。
- R: 直線成功、外周コーナー成功、大円時間超過、小円成功、外周青色分岐LINE_LOST、内側青色接続時間超過。
- L: 直線成功、外周コーナー成功、大円成功、小円成功、外周青色分岐LINE_LOST、内側青色接続成功。
- この変更は仮想モデルの変更であり、実機で24 mmが実測されたわけではない。

## 10. センサー配置に関するユーザーの重要な説明

ユーザーが実機について明示した内容:
- SPIKE RTのカラーセンサー2個は筐体がぴったり隣り合うように取り付けられている。
- センサー2個が黒ラインにすっぽり収まるわけではない。
- 正常にライントレースできていれば必ずどちらかのセンサーにラインが映る。
- 両方白判定なら必ずラインから外れている。
- 両方黒だけを根拠に逸脱とはしない。

重要: センサー筐体の外形寸法、光学的な測定領域、受光中心間距離は同一ではない。筐体が接しているという事実だけから、受光中心間距離やFOVを確定しない。

過去に調査で仮定した24 mm中心間隔、12×12 mmの測定領域は暫定値。実機の光学仕様やユーザーの実測に基づく確定値ではない。

## 11. 連続的な追従位置制御に関するユーザー要求

ユーザーは左端と右端を滑らかにライントレースしながら行き来したい。左/中央/右を離散モードで切り替えるより、左右2センサーから得られる値の目標値を連続的に変更するだけではないか、という考えを示している。

現行ファームウェアの確認結果:
- `PID_Line_Tracer_V2.c` の境界追従偏差は、現状 `sign * ((normalized_left + normalized_right) - 100) * 0.5` のように左右値の和を使用する。
- 左右境界選択は `right_boundary` のboolで離散選択。
- 操舵量自体は連続値だが、左/中央/右の追従目標を任意に連続変更する独立の目標値パラメータは現行コードで確認できなかった。
- mainとsimulationの該当Cコードを比較したが、同様の構成だった。
- 過去コミットで連続目標機能が存在したかは未調査。ユーザーは以前実装していた記憶があるため、履歴を調べる価値がある。

考えられる簡易方式:
- 左右正規化反射値をL,R（黒0/白100）とする。
- D=L-Rを使い、目標差D_refを連続変更する。
- e=D-D_refをPIDに入れる。

ただし、これはまだ設計案。センサー配置・ライン幅・FOVによってDと横位置が一対一または単調になるとは限らない。まず測定データを検証する。DだけでなくL+Rや個別値も使ってライン有無を判定する。

## 12. 最新の横方向センサースイープ: 実際に取得済み

追加ファイル:
- `simulation/host/sensor_sweep.py`
- コミット `1820481cea3e22f7cb2cf648ed78794fa60dbc10`
- CI接続コミット `9fcd91b16e7d8fc39ff3f07e0a8ff2e3a71f0a39`

最新コミットの実行結果を今回の引継ぎ作成時に実際に取得した。

GitHub Actions:
- Run #66
- Run ID `48930708682`
- 結果: `success`
- Job ID `150492008172`
- Artifact ID `16598041211`
- Artifact URL: `https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/48930708682/artifacts/16598041211`
- Actions URL: `https://github.com/temesotejam/spike-rt-web-toolkit/actions/runs/48930708682`

CIのstep結果:
- コースJSONからの画像再構築: success
- sensor_sweep: success
- 実機Cコードのホストコンパイル/実行: success
- LINE_LOST単体テスト: 4 tests success
- baseline.py: success
- sensor_trial.py: success
- artifact upload: success
- 競技fixtureは12区間実行。成果物の`competition_metrics.json`を取得済み。

成果物ZIPを実際にダウンロードし、`sensor_sweep.csv` の97点すべてを確認した。

`SENSOR_SWEEP` の代表値（横offset mm, L, R, D=L-R, S=L+R）:

| offset | L | R | D | S |
|---:|---:|---:|---:|---:|
| -48〜-31 | 100 | 100 | 0 | 200 |
| -30〜-27 | 66.7 | 100 | -33.3 | 166.7 |
| -26〜-23 | 33.3 | 100 | -66.7 | 133.3 |
| -22〜-11 | 0 | 100 | -100 | 100 |
| -10〜-7 | 33.3 | 100 | -66.7 | 133.3 |
| -6〜-3 | 66.7 | 66.7 | 0 | 133.3 |
| -2〜+1 | 100 | 33.3 | +66.7 | 133.3 |
| +2〜+13 | 100 | 0 | +100 | 100 |
| +14〜+17 | 100 | 33.3 | +66.7 | 133.3 |
| +18〜+21 | 100 | 66.7 | +33.3 | 166.7 |
| +22〜+48 | 100 | 100 | 0 | 200 |

重要な解釈と制約:
- このスイープではoffsetの外側で両センサーが白（L=R=100）になる。これはユーザーの「両方白なら逸脱」という説明と整合する方向の結果だが、実機を測定したものではなく仮想ラスタモデルの結果。
- D=L-Rは全範囲で単調ではない。外側でD=0、ラインに近い中間領域でもD=0となる区間があり、D単独では位置を一意に識別できない。
- Dはライン横断に沿って概ね負側から正側へ移る区間があるが、飽和 plateau と折り返しがある。
- S=L+Rは両白（200）とラインがセンサーに掛かっている領域（概ね100〜166.7）を区別する補助量になる可能性がある。
- この表はCSVから抽出した正確な値であり、CIログの4 mm間隔表示よりCSVを優先する。

**非常に重要なモデル上の限界:** `sensor_sweep.py` は実際のSPIKEセンサーAPIを使わず、元の再構築ラスタ画像の3×3ピクセル（4 mm/px仮定）を平均RGB輝度に変換している。式は各3×3画素のRGB総和を `6885` で割って100倍。これは実機センサーの光学FOV、照明、反射率応答、距離、センサー内部処理を再現したものではない。また、1 mm刻みでも画素座標は丸められるため量子化される。よってこの結果だけで実機制御式を確定しない。

成果物ZIPは `/mnt/data/files/line-simulation-run66.zip` に一時展開済み（次チャットではLibraryのhand-over資料とGitHub artifactから再取得可能）。ZIPには97点の `sensor_sweep.csv`、各区間のCSV/log/overlay、`competition_metrics.json` が含まれる。

## 13. 最新コード上のセンサー仮想モデル

現行 `simulation/host/host_spike.c` を確認した:
- `sensor_half_spacing_mm=12.0`（中心間隔24 mmの半分）
- sensor positionは `d->port==1 ? +12 : -12`
- 前方位置35 mm
- raster座標変換は4 mm/px
- 3×3 pixel RGBを平均
- ポートごとにblack/white値を仮設定してRGB値を返す
- モーター時定数0.110773 s
- wheel diameter 88 mm、track 144 mm

`simulation/host/sensor_sweep.py` と `host_spike.c` のセンサー出力モデルは同じ処理ではない。スイープ側は単純なRGB平均輝度で、ホストC側はポート別のblack/white calibrationを使ってRGBを生成する。次の作業でこの不一致を解消し、共通関数/共通仕様を使うべき。

## 14. 現在のCI

`.github/workflows/line-simulation.yml` はsimulationブランチpush時に実行:
1. Python 3.11 setup
2. `matplotlib pillow opencv-python-headless` install
3. `reconstruct_course.py` でPNG再構築
4. `sensor_sweep.py` で97点CSV生成
5. `compile_check.py`（ホストC compile/link/実行とfixture走行）
6. `test_line_loss_terminal.py`
7. `baseline.py`
8. `sensor_trial.py`
9. 旧visualize.pyはコースPNGがある場合skip
10. `simulation/output/`をartifact upload

## 15. 主要コミット履歴

| 内容 | コミット |
|---|---|
| syslog浮動小数点フォーマット関連修正（過去main/正式系の履歴） | `cc8e0059b3bcffd4c8adc8c418f83cf53dd4275d` |
| Goal Hunter旧版除去/ビルド整理 | `0f86b4628641046723e2e079e42da53cbaa6cb6a` |
| 復帰方向符号修正 | `0179c932e1c64f8aff1d206256753ff20fbaf534` |
| 競技コース数値データ格納 | `39379a99b6eb74091e360b39ea8f535471c4971d` |
| 数値データ再構築コード | `4e42796c5f44b6469179fb86b978db8b14fc9a98` |
| CI再構築追加 | `7b68eee38ec503154eab12c77bec8f71a163f580` |
| 初期位置補正 | `0be8d3df68a7ea348aa92ea1dbcdbafb1e76c09f` |
| センサー間隔を仮24 mmへ | `b174e3ab8eb22616df4255641ef4a566fb374986` |
| センサー横スイープ | `1820481cea3e22f7cb2cf648ed78794fa60dbc10` |
| スイープをCIに接続（最新確認コミット） | `9fcd91b16e7d8fc39ff3f07e0a8ff2e3a71f0a39` |

この資料作成時点で最新確認したsimulation側コミットは `9fcd91b...`。新規hand-overドキュメント作成により、その後のコミットが追加される。

## 16. 次に行うべき作業（優先順位）

### 最優先1: 今回取得したスイープ結果の正しい解釈とモデル不整合の修正
1. Run #66のartifactを再取得できることを確認。
2. `sensor_sweep.py` と `host_spike.c` のセンサー値生成式の不一致を解消する。
3. 3×3 px / 4 mm/pxという仮定を実機の光学測定範囲と混同しない。
4. 画像から算出したライン幅・横位置を測定し、センサー中心位置とFOVをパラメータ化する。
5. offsetを左右両方向に走査し、L、R、D、Sをグラフ化。
6. 「正常追従領域では必ず片方以上が黒」「両方白なら逸脱」というユーザー仕様が仮想モデルでも成立するようモデルを調整。ただし実機で未確認であることを明記。

### 優先2: 連続追従目標値制御
- 過去コミットで同機能が存在したかGit履歴を検索。
- 現行制御の和ベース偏差と、新しい差ベース偏差の両方を比較。
- 目標D_refを滑らかに変えるテスト。
- まず直線区間で左→右、右→左の横移動。
- D単独で一意に位置推定できない領域ではSや状態分類も使う。
- いきなり複雑な状態推定器やMPCを導入しない。

### 優先3: 青色分岐と曲線
- 外周青色分岐はL/RともLINE_LOSTが残っている。
- 大円・内側接続の時間超過はfixture初期姿勢・checkpoint条件も再点検。
- 左右鏡像コースで境界追従方向が対称になっているか比較する。

### 優先4: 異常終了の実機検証
- LINE_LOSTとFORCE_SENSORを区別。
- プログラムを終了させず走行停止・ログ保持。
- 実機での電源断に見える現象の原因は未確定。

## 17. 新しいチャットでの最初の具体的な一手

まずLibraryで本ファイルを読み、GitHubの以下を最新状態で取得:
- `simulation/host/sensor_sweep.py`
- `simulation/host/host_spike.c`
- `simulation/host/compile_check.py`
- `.github/workflows/line-simulation.yml`

その後、Run #66 artifact (`16598041211`) の `sensor_sweep.csv` と `competition_metrics.json` を確認。既に上記に結果があるが、必要なら実データを再取得し、ソースコードと照合する。

**最初からPIDゲインを変更しない。** まずセンサーモデルの不一致と、横方向位置に対するL/R応答を理解する。

## 18. 誤って断定しないこと

- 24 mmは実機で測定済みの受光中心間距離ではなく仮定値。
- 12×12 mmの光学FOVも仮定値。
- 4 mm/pxも実寸校正済みではない。
- Run #64の8/12はホストシミュレーション結果で、実機の成功率ではない。
- Run #66のsensor sweepは単純な画像サンプリングで、実機センサー応答ではない。
- 両方白=逸脱はユーザーが説明した実機上の仕様であり、実機で再確認するまではシミュレーターでの実現状態と区別する。
- 現行Cコードで連続目標値制御がないことは現行ソース比較の結果。過去に実装されていたかは未調査。
- GitHub Actionsのworkflow successと、区間走行のcheckpoint成功は別の判定。

---

この資料は、2026-12-11〜2026-12-12の会話を次のチャットへ引き継ぐための参照資料である。新しいチャットでは本資料とGitHubの現状を両方確認し、古い情報をそのまま信じず最新状態に更新してから作業すること。