# FR-01 脚先車輪走行要求仕様

## 状態

| 項目 | 値 |
|---|---|
| ステータス | Stage 1 個別仕様 |
| 最終更新日 | 2026-12-19 |
| 対応 Issue | #47 |
| 親要求 | FR-01 脚先車輪による走行ができる |
| 親計画 | [../../plan/16_walking_driving_mode_plan.md](../../plan/16_walking_driving_mode_plan.md) B0-1・B0-2 |

## 1. 目的と適用範囲

FR-01 を、4WD スキッドステアによる走行と、脚姿勢による車両形状制御へ分解して定める。本仕様は Stage 4 の走行制御 Issue #57 と Stage 5 の走行統合 Issue #62 の設計入力とする。Stage 6 までに確認済みの平地 2 m/s 直進と 10° 登坂・停止保持は回帰対象として維持する。

本仕様が対象とするのは走行モードである。車輪をロックした crawl/trot は FR-02、段差跳躍は FR-04/B5 系統に置く。

## 2. 走行原理と再現範囲

本機の走行原理は次のとおりとする。

1. 4 つの脚先車輪をすべて駆動輪として使う。
2. 左右輪の速度差でヨーモーメントを作り、スキッドステアで旋回する。
3. 脚の股ピッチ・膝で接地点の前後位置と重心高を変え、股ロールで輪距を変える。
4. 低速では短いホイールベースと広い輪距で小回り性を確保し、高速では長いホイールベースと低い重心で安定性を確保する。

現ハードには操舵軸と股ヨー軸がないため、車輪ステア、トーイン/トーアウト、キャスター制御、脚ヨーによる無スキッド旋回、ヨーを伴わない純粋な横移動は要求しない。これらは FR-01 の適合範囲外として明示する。

## 3. 個別要求

| ID | 要求 | 数値基準 |
|---|---|---|
| FR-01.1 | 平地を直進できる | 2 m/s 級。Stage 6 の平地 4WD 回帰を維持する |
| FR-01.2 | 登坂できる | 10° 斜面で 1 m/s 級の登坂と停止保持。Stage 6 の 4WD 回帰を維持する。10° で 2 m/s を同時に出す要求は現時点で課さない |
| FR-01.3 | 4WD スキッドステアで旋回できる | 速度 0〜2 m/s、ヨーレート指令 ±1.5 rad/s の範囲を設計対象とする。その場旋回と有限半径旋回の両方を扱う |
| FR-01.4 | 脚姿勢で車両形状を変えられる | `tachikomaDrivingShapeSchedule` に従い、ホイールベース・輪距・重心高を速度とヨーレートに応じて変える |
| FR-01.5 | 低速形状は小回り性を優先する | 0 m/s・yaw 1.5 rad/s の形状で L 0.280 m・W 0.512 m・体高 0.313 m、保守 steerability 1.95 を設計値とする |
| FR-01.6 | 高速形状は安定性を優先する | 2 m/s・yaw 0 の形状で L 0.420 m・W 0.414 m・体高 0.299 m、横転限界横加速度 7.40 m/s² を設計値とする |
| FR-01.7 | 股ロール幅拡大でスキッドを低減する | 同じ脚長 D=0.31 m・前後オフセット 0 の比較で、外向き股ロール 20° は輪距 0.472 m・steerability 1.38 とし、phi=0 の 0.76 から改善する |
| FR-01.8 | 形状制御は関節余裕を残す | スケジュールの外向き股ロールは 24°以下とし、±45°の股ロール範囲に少なくとも 21°残す |
| FR-01.9 | 走行制御は摩擦・トルク包絡を尊重する | 静摩擦 0.84・動摩擦 0.80、車輪無負荷周速 3.61 m/s、連続転がり方向力 20 N/車輪を Stage 1 設計値とする |

FR-01.5/FR-01.6 の数値は Stage 1 の解析設計値であり、Stage 4/5 で追従誤差と安定余裕を検証する目標形状である。すでに実機成立を保証する値ではない。

## 4. 形状スケジュール

正本は `matlab_ws/evaluation/driving/tachikomaDrivingShapeSchedule.m` と [stage1_driving_shape_schedule.csv](../../../output/validation/stage1_driving_shape_schedule.csv) とする。

| speed [m/s] | yaw rate [rad/s] | D [m] | xf [m] | xr [m] | phi [deg] | L [m] | W [m] | 体高 [m] | steerability |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.0 | 0.0 | 0.310 | -0.060 | -0.020 | 18 | 0.280 | 0.452 | 0.325 | 1.72 |
| 0.0 | 1.5 | 0.310 | -0.060 | -0.020 | 24 | 0.280 | 0.512 | 0.313 | 1.95 |
| 2.0 | 0.0 | 0.280 | -0.060 | +0.120 | 16 | 0.420 | 0.414 | 0.299 | 1.22 |
| 2.0 | 1.5 | 0.280 | -0.060 | +0.120 | 22 | 0.420 | 0.470 | 0.290 | 1.38 |

既存制御器への写像は次のとおりとする。

- `driveHeight` → `cp.driveHeight`
- `driveFootOffsetFront` → `cp.driveFootOffsetFront`
- `driveFootOffsetRear` → `cp.driveFootOffsetRear`。形状パラメータ `xr` とは符号が逆になる
- `hipRollAngleRef` → `[+phi; -phi; +phi; -phi]`。左右で逆符号にしなければ輪距は変わらない

## 5. 車両特性マップの使い方

正本は [stage1_driving_characteristic_map.csv](../../../output/validation/stage1_driving_characteristic_map.csv) とする。詳細な式と代表値は [../control/tachikoma-driving-characteristics.md](../control/tachikoma-driving-characteristics.md) に置く。

- `turnResistanceMomentNm` は点接触の横摩擦が全面飽和した保守的上限である。形状間比較には使うが、実機損失の予測値としては使わない。
- `steerabilityRatio` は低速スキッドの保守指標である。1 以上は全面飽和モデルでも旋回始動できることを意味する。
- `minTurnRadius*M` は横転限界と車輪無負荷周速から求めた動的安定性の下限である。実現半径は Stage 4/5 の閉ループで評価する。
- `lateralAccelerationLimitMps2` は水平地面・重心中央の静的横転限界である。斜面・加減速・荷重移動がある場合は別途余裕を取る。

## 6. Stage 4/5 ゲートへの入力

| ゲート | FR-01 からの入力 | 合格判定で確認する量 |
|---|---|---|
| GB1 平地走行 | 2 m/s 直進回帰、形状スケジュール、旋回設計域 ±1.5 rad/s | 速度・ヨーレート追従誤差、車両形状切替、LTR/横転余裕、その場旋回と有限半径旋回 |
| GB2 軽い不整地走行 | 形状・重心高と摩擦設計値 | ランダム高さ場での姿勢変動、吸収振幅、摩擦/接触剛性掃引 |
| GB3 回避走行 | 最小半径の設計下限と形状応答 | seed 1〜5 の衝突なし完走、回避時の形状遷移 |

GB1〜GB3 の完走時間・誤差統計は #57/#62 のシナリオ仕様で定める。本書は形状と物理限界の正本を与える。

## 7. 検証

- `matlab_ws/tests/tachikomaDrivingCharacteristicTest.m`
  - 公称形状と骨格正本の一致
  - 旋回抵抗・利用ヨーモーメント・steerability の基準値
  - 股ロール幅拡大の効果
  - 股ピッチ上限による前方配置制約
  - 形状スケジュールの関節成立性と制御器符号写像
  - 証跡 artifact 生成
- テスト結果: 6/6 pass（2026-12-19）
- 計算 artifact
  - [stage1_driving_characteristic_map.csv](../../../output/validation/stage1_driving_characteristic_map.csv)
  - [stage1_driving_characteristic_map.md](../../../output/validation/stage1_driving_characteristic_map.md)
  - [stage1_driving_shape_schedule.csv](../../../output/validation/stage1_driving_shape_schedule.csv)
  - [stage1_driving_characteristic_map.mat](../../../output/validation/stage1_driving_characteristic_map.mat)

## 8. 未確定事項

- 実際の最小旋回半径、速度/ヨーレート追従誤差、LTR は #57/#62 の閉ループ評価で定める。本仕様の半径列は動的安定性の下限である。
- 円筒車輪の接触幅・ゴム変形・旋回半径依存のせん断応答は未同定である。Stage 4 で旋回抵抗係数を測定し、車両特性マップを校正する。
- 2 m/s 超の速度域、10° 登坂と 2 m/s の同時達成は現時点の要求に含めない。車輪駆動の熱・トルク包絡評価後に再検討する。
- 高速旋回時のリーン制御は B1-3/#57 の対象である。本仕様はその形状入力だけを定める。
