# Stage 3 ゲート G2 判定レポート

## 状態

| 項目 | 値 |
|---|---|
| ステータス | G2 合格（絶対基準、2026-12-11） |
| 対象 Issue | #10・#11 |
| 対象モデル | `matlab_ws/simulink/tachikoma_multibody_closed_loop.slx` |
| 正本パラメータ | `tachikomaControllerParams('multibody')` |

## 1. 判定方針

制約付き MIL 基準は seed 1〜5 すべてで成立しなかった。したがって、再計画 D2 に従い、G2 は絶対基準で判定する。

- seed 1〜5 で FINISH へ到達する
- first-center crossing clearance が front/rear とも 0.051 m 以上
- 全区間の段差側壁水平力 `wallPeakX` が実質 0 N（flight 区間の `wallPeakFlightX` は診断値として併記する）
- 推定器・制御器へ plant truth を結線しない

`wallPeakZ` / `wallPeakFlightZ` は段差上面へ接地したときの法線成分を含むため、側壁衝突の判定には水平 X 成分を使う。

## 2. production variant による seed 1〜5 結果

実行条件は次のとおり。

- variant: `multibody`
- override: なし
- tEnd: 6.0 s
- step: x = 3.0 m・height = 0.40 m
- Sensor/Estimator/Controller: 1 kHz 離散、Plant: Simscape 連続系

| seed | FINISH | modeEnd | min clearance [m] | front clearance [m] | rear clearance [m] | flight wall X [N] | peak joint power [W] | 判定 |
|---:|:---:|:---:|:---:|---:|---:|---:|---:|:---:|
| 1 | yes | 6 | 0.199 | 0.211 | 0.199 | 0 | 1991 | 合格 |
| 2 | yes | 6 | 0.119 | 0.208 | 0.119 | 0 | 1939 | 合格 |
| 3 | yes | 6 | 0.203 | 0.203 | 0.237 | 0 | 2013 | 合格 |
| 4 | yes | 6 | 0.088 | 0.088 | 0.128 | 0 | 1510 | 合格 |
| 5 | yes | 6 | 0.168 | 0.210 | 0.168 | 0 | 1969 | 合格 |

全 seed で FINISH・clearance 0.051 m 以上・側壁水平力 0 N（flight 区間・全区間とも）を満たした。最小余裕は seed 4 front clearance の 0.088 m で、要求に対し +0.037 m である。したがって D2 fallback の絶対基準による G2 判定は合格である。

## 3. liftoff / landing 状態

| seed | liftoff x [m] | vx [m/s] | vz [m/s] | theta [rad] | omega [rad/s] | landing theta [rad] | landing omega [rad/s] |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 2.54 | 1.11 | 3.61 | +0.07 | -0.84 | -0.35 | +0.01 |
| 2 | 2.54 | 1.02 | 3.60 | +0.08 | -0.95 | -0.34 | -0.03 |
| 3 | 2.55 | 1.23 | 3.67 | +0.06 | -0.04 | -0.29 | +0.11 |
| 4 | 2.57 | 1.45 | 2.98 | +0.01 | +0.58 | +0.16 | +0.86 |
| 5 | 2.54 | 1.07 | 3.60 | +0.07 | -0.88 | -0.34 | +0.04 |

seed 1〜3・5 は負の liftoff omega を残すが、flight 中の脚運動で着陸時には小さな角速度へ戻る。seed 4 は高速・短滞空で nose-up 側へ進入するが、前輪単独接地 backoff が nose-up 増幅を抑える。

## 4. 制約付き MIL 基準

`run_constrained_mil_baseline` に次の Multibody 側制約を与えて平面縮約 MIL を実行した。

| 項目 | 値 |
|---|---:|
| `vDrive` | 1.15 m/s |
| `vJump` | 1.10 m/s |
| `triggerDist` | 0.50 m |
| `wheelKp` | 40 N/(m/s) |
| `wheelForceTotalMax` | 80 N |
| `jumpWheelForceMax` | 37 N |

| seed | success | modeEnd | clearance margin [m] | wall peak [N] | max vz [m/s] |
|---:|:---:|:---:|:---:|---:|---:|
| 1 | no | 7 | 0.020 | 844 | 3.297 |
| 2 | no | 7 | 0.000 | 691 | 3.295 |
| 3 | no | 7 | 0.000 | 688 | 3.300 |
| 4 | no | 7 | 0.014 | 742 | 3.304 |
| 5 | no | 7 | 0.008 | 719 | 3.297 |

縮約 MIL は段差側壁へ接触して FAULT となり、比較基準として成立しなかった。これは Multibody が縮約 MIL より悪いという意味ではなく、縮約モデルには脚リンク慣性・脚 swing・前後脚の独立した clearance 調整がないためである。そこで D2 の fallback に従い、絶対基準で判定した。

## 5. 乖離要因の分離

| 要因 | 観測と対応 |
|---|---|
| 前提変更 | 車輪アクチュエータの実効速度へ合わせ、進入速度を 1.8/1.55 m/s から 1.15/1.10 m/s へ下げた。triggerDist は 0.50 m とした |
| リンク慣性・離地時刻差 | boost 終端の片脚キックが離陸 omega を作る。`boostLenSyncKp/Kd` で伸展終了を揃え、角速度結合した水平脚力で整形した |
| 接触モデル | 前輪単独接地では鉛直力が nose-up を増幅する。nose-up 側限定の `singleFrontKp/Kd` backoff を入れた |
| 関節空間包絡線 | flight 前半で脚を引き込み、0.44 s までに着地脚長へ戻す。後脚 swing は 0.20 m として rear crossing を上昇側へ残した |
| センサ・推定 | step sensor を 50 Hz sparse 化し、脚先の段差判定は絶対 x ではなく sensor-relative 距離で行う。制御は truth z を受け取らない |

## 6. 信号分離監査

`audit_multibody_signal_separation` の対象は次のとおり。

- `updateFrameController`・`updateFrameEstimator` に truth 参照トークンがないこと
- plant model reference の truth `z` が evaluation logging port だけへ接続されること
- estimator/controller が packed measurement vector だけを受け取ること

監査は合格した（違反 0 件）。

## 7. フェーズ別ベンチ

### 7.1 離陸ベンチ

`run_multibody_takeoff_bench` は production 統合結果の CROUCH→BOOST 遷移状態から独立に初期化し、controller を BOOST として開始する。段差は liftoff の因果的未来にしか存在しないため、この区間は平地 CROUCH→BOOST→FLIGHT ベンチと等価である。初期状態には実フィルタ状態・脚/車輪速度・アクチュエータ遅れに相当するトルク状態を含める。

| seed | liftoff x [m] | vx [m/s] | vz [m/s] | theta [rad] | omega [rad/s] | rigid central spec | wall X [N] |
|---:|---:|---:|---:|---:|---:|:---:|---:|
| 1 | 2.544 | 1.188 | 3.701 | +0.065 | +0.069 | 合格 | 0 |
| 2 | 2.541 | 1.025 | 3.580 | +0.075 | -0.848 | omega 超過 | 0 |
| 3 | 2.550 | 1.261 | 3.481 | +0.057 | +1.177 | vx/omega 超過 | 0 |
| 4 | 2.574 | 1.448 | 2.952 | +0.011 | +0.577 | vx/vz/omega 超過 | 0 |
| 5 | 2.540 | 1.074 | 3.579 | +0.069 | -0.776 | omega 超過 | 0 |

seed 1 は剛体中央仕様を満たす。一方、seed 2〜5 の omega・vx は剛体中央仕様を外れる。これは離陸制御の単独失敗ではなく、剛体仕様が脚リンクとの角運動量交換と landing backoff を含まないことを示す。実際、landing ベンチと統合評価では同じ liftoff 族から FINISH・clearance・wall 0 が得られる。したがって本レポートでは剛体中央仕様を診断基準、Multibody の絶対基準を最終判定基準として扱う。

### 7.2 着地ベンチ

`run_multibody_landing_bench` は production 統合結果の liftoff 状態から独立に初期化し、controller を FLIGHT として開始する。推定器は理想化した zero-error 状態ではなく、同時刻の実フィルタ状態 `estVector` を使う。これにより、センサ遅延・脚長フィルタ・接触デバウンスを含む production 閉ループの着地制御を評価できる。

| case | vx0 [m/s] | vz0 [m/s] | theta0 [rad] | omega0 [rad/s] | FINISH | modeEnd | min clearance [m] | flight wall X [N] | landing theta/omega [rad, rad/s] |
|---|---:|---:|---:|---:|:---:|:---:|:---:|---:|---|
| center_neutral | 1.234 | 3.675 | +0.058 | -0.042 | yes | 6 | 0.204 | 0 | -0.299 / +0.046 |
| low_speed_nose_down | 1.110 | 3.610 | +0.066 | -0.837 | yes | 6 | 0.199 | 0 | -0.368 / -0.123 |
| high_speed_nose_up | 1.450 | 2.980 | +0.011 | +0.580 | yes | 6 | 0.091 | 0 | +0.169 / +0.911 |

全初期状態で側壁接触なしに FINISH へ到達した。特に low-speed 端点では front-first 接地後の nose-down 増幅を抑え、high-speed 端点では nose-up 側限定の front-only backoff が有効だった。

## 8. 検証実行

代表動作の Multibody Explorer 動画を [stage3_g2_seed4_multibody_explorer.mp4](assets/stage3_g2_seed4_multibody_explorer.mp4) に出力した。これは production harness から plant reference を subsystem へ展開した可視化専用コピーを seed 4・tEnd 5.5 s で実行し、平面モデルに合わせた Y-up/front 表示で記録したものである。`matlab_ws/evaluation/export_multibody_explorer_video.m` で再生成できる。`smwritevideo` の MPEG-4 finalize は非同期なので、export 関数は write 開始後に返り、completion timer が読み取り可能になった時点で duration/frame count を表示する。

補助図として [stage3_g2_seed4_replay.gif](assets/stage3_g2_seed4_replay.gif) も残す。こちらは seed 4 の production 統合結果から評価専用 truth を使って描画した平面 replay であり、Multibody Explorer capture ではない。いずれの可視化も制御・推定へは入力していない。

- [x] production seed 1〜5 の最終コード再実行（`tmp/stage3_batch/finalprod_s*.mat`、全件 `absoluteSuccess=true`）
- [x] takeoff bench（5/5 liftoff 記録、wall 0。剛体中央仕様との乖離を分類）
- [x] landing bench（3/3 case FINISH・wall 0）
- [x] `multibodyClosedLoopHarnessTest`（2/2 合格）
- [x] `stage1RegressionTest`（4/4 合格。縮約 MIL / frame 回帰の非退化を確認）
- [x] 信号分離監査（harness test 内で合格）
- [x] MATLAB 静的解析（`STATIC_ISSUE_COUNT=0`）
- [x] 代表動作の可視化成果物（Multibody Explorer MP4・平面 replay GIF）

## 9. G2 判定

**G2 は合格と判定する。** 制約付き MIL 基準は縮約モデル側の制約で成立しなかったため、再計画 D2 の fallback に従って絶対基準を適用した。production variant `multibody` は override なしで seed 1〜5 すべて FINISH・両脚 clearance 0.051 m 以上・flight 側壁水平力 0 N を達成し、信号分離監査・回帰テスト・静的解析・フェーズ別ベンチも完了した。

## 10. 残課題

- 車輪周速は FR-01 の 2 m/s を満たさない。G2 とは独立に、車輪径・減速比・モータ選定の見直しが必要である
- peak joint power は衝撃・伸展ピークを含む瞬時値であり、連続電力・熱設計へ直接使わない
- estimator の絶対 x は IMU 積分誤差を含む。現設計では step/foot 判定を sensor-relative 距離へ分離しているが、長時間走行では追加の位置観測が必要である
