# 車輪ロック成立性・接地力真値分離仕様

## 状態

| 項目 | 値 |
|---|---|
| ステータス | Stage 1 実装仕様 |
| 最終更新日 | 2026-12-19 |
| 対応 Issue | #45 |
| 親計画 | [../../plan/16_walking_driving_mode_plan.md](../../plan/16_walking_driving_mode_plan.md) A0-3 |

## 1. 目的

歩行時の脚先車輪を、アクチュエータの通電位置保持によってロックできるかを Stage 1 の境界モデルで判定する。あわせて、脚先接地力の法線・接線真値を評価ログへ出し、制御器・推定器がその真値へ到達しないことを監査する。本仕様の結論は歩行力分配 QP と Stage 3 以降の支持剛性設計へ入力する。

## 2. アクチュエータ容量

正本は `qddActuatorParams('RepeatMax24-27Hub')`、車輪半径は骨格正本の 0.030 m とする。

| 項目 | 値 | 根拠 |
|---|---:|---|
| 連続トルク | 0.60 N m | Repeat Max 2006 + 27:1 hub の出力側連続値 |
| ピークトルク | 1.50 N m | 出力側短時間値 |
| Coulomb 摩擦 | 0.095 N m | 減速機損失モデル。保持助けの上限として別評価する |
| 連続転がり方向力 | 20.0 N/車輪 | 0.60 / 0.030 |
| ピーク転がり方向力 | 50.0 N/車輪 | 1.50 / 0.030 |
| 摩擦込み連続保持力の上限 | 23.17 N/車輪 | (0.60 + 0.095) / 0.030 |

QP へ入れる設計上限は摩擦を助けに数えない 20.0 N/車輪とする。これにより、Coulomb 摩擦は成立した場合の余裕として扱える。

## 3. 4 接触静止姿勢の力分配

実装: `computeTachikomaWheelLockStaticPosture`

1. 4 輪の接地点を公称股位置の前後 ±0.18 m・左右 ±0.13 m に置く。
2. 胴体中心高さ 0.34 m、全質量 7.92 kg、静止摩擦係数 0.84 を使う。
3. 姿勢 roll/pitch に対し、重心投影偏移を `bodyHeight*sin(angle)` で保守的に見込む。
4. 各脚の地面反力 `[fx fy fz]` を決定変数とし、力・モーメント平衡、非負法線力、線形化摩擦錐、転がり方向力 ±20 N を課す。
5. 最小ノルム解を求め、車輪ロックへ頼らなくてよい力分配が存在するかを確認する。

roll/pitch −10°・0°・+10° の 9 組合せすべてで解が成立した。最小ノルム解の転がり方向力は数値誤差以内で 0 N であり、最小法線力は組合せ worst で 4.23 N であった。したがって、理想化した静止姿勢では車輪ロックを大きな接線力へ依存させずに 4 接触を保持できる。

一方で、歩行遷移・荷重移動・力配分誤差は Stage 1 の最小解だけでは覆えない。そこで本仕様は、±10°姿勢の全接線重力成分 `M*g*sin(10°)=13.49 N` が 1 車輪に集中する保守条件を成立性判定に使う。

## 4. 位置保持ドリフトモデル

実装: `simulateTachikomaWheelLockHold`

独立車輪の出力側回転モデルとして次を使う。

```text
J θ¨ = τdist + τmotor + τfriction
τmotor˙ ≈ (sat(τcmd) - τmotor) / responseTime
τcmd = Kp(0-θ) - Kd θ˙ + Ki ∫(0-θ)dt
```

- `J`: `rotorInertiaOutput = 1.5e-2 kg m²`
- `responseTime`: 0.005 s
- `Kp`: 2.0 N m/rad
- `Kd`: 0.05 N m s/rad
- `Ki`: 6.0 N m/(rad s)、積分トルク上限 0.12 N m
- 摩擦: Coulomb 0.095 N m と粘性 1.9e-3 N m s/rad を運動抵抗として入れる
- ドリフト: `wheelRadius*|θ|`。車輪が滑らずに回ったときの接地点基準の移動量に対応する

このモデルは全身閉ループではなく、力分配結果を外乱として受ける境界モデルである。全身制御がまだ存在しない Stage 1 で、車輪アクチュエータ単体の位置保持容量を先に判定するために使う。

## 5. 発熱評価

Repeat Max 2006 の巻線抵抗・熱抵抗は公開値として確認できないため、温度推定を断定値にはしない。2100 KV からロータトルク定数を求め、27:1 減速比と効率 0.80 から出力トルク相当電流へ換算し、巻線抵抗 50 mΩ 中心・30〜80 mΩ の感度で銅損を評価する。

連続トルク定格内にあることを熱成立性の主根拠とし、銅損は ESC/巻線設計へ渡す一次見積もりとする。この扱いで、停止保持時に機械出力が 0 W であっても電流による銅損が残ることを評価できる。

## 6. QP 制約

実装: `generateTachikomaContactForceQp`

12 変数接触力 QP に、各脚の転がり方向力 `fx` について

```text
fx <= 20 N
-fx <= 20 N
```

を追加した。不等式制約数は脚あたり 6 から 8、合計 24 から 32 へ増えた。active-set/quadprog の一致と 500 Hz 実行余裕は [stage1_qp_solver_benchmark.md](../../../output/validation/stage1_qp_solver_benchmark.md) で確認する。

## 7. 成立性結果

証跡: [stage1_wheel_lock_evaluation.md](../../../output/validation/stage1_wheel_lock_evaluation.md)  
表: [stage1_wheel_lock_cases.csv](../../../output/validation/stage1_wheel_lock_cases.csv)、[stage1_wheel_lock_posture_matrix.csv](../../../output/validation/stage1_wheel_lock_posture_matrix.csv)

| case | 転がり方向力 [N] | 必要トルク [N m] | 最大ドリフト [m] | 定常銅損推定 [W] | 判定 |
|---|---:|---:|---:|---:|:---:|
| ±10°・4 輪等分配 | 3.37 | 0.101 | 0.0005 | 0.10 | pass |
| ±10°・1 車輪集中 | 13.49 | 0.405 | 0.0067 | 0.98 | pass |
| QP 連続境界 | 20.00 | 0.600 | 0.0112 | 1.78 | pass |

- 平地停止保持ドリフト目標 0.012 m に対し、1 車輪集中の保守条件でも 0.0067 m。
- QP 連続境界 20 N でも最大ドリフト 0.0112 m で、10°傾斜目標 0.016 m 以内。
- 1 車輪集中の必要トルク 0.405 N m は連続定格の 67.4 %。Coulomb 摩擦を保持助けとして数える場合の出力側負担は最大 0.310 N m まで下がる。
- roll/pitch ±10° の 9 姿勢すべてで、20 N 制約付き 4 接触力分配が成立する。

## 8. 機械式ブレーキ判定

通電位置保持を前提とする範囲では、機械式ブレーキは不要と判定する。質量余裕 0.060 kg を消費してまで常設する根拠は、現時点の保持トルク・ドリフト・発熱結果にはない。

この判定は無給電パーキングを意味しない。転倒防止・搬送・電源喪失時の姿勢保持を要求する場合は、ブレーキまたは機構的ロックを安全機構として別途検討する。

## 9. 接地力真値の分離

3D プラントの `TachikomaTruthBus` は次を evaluation-only で出力する。

- `contactNormalForce [4×1]`: 支持法線力スカラー
- `contactTangentForce [4×3]`: 接線摩擦力ベクトル
- `wallContactForce [4×3]`: 段差側面/上面の法線力ベクトル

測定変換 `multibody3DMeasurement` は、法線荷重センサとして扱うスカラーだけを `footNormalForce` へ変換し、接線力ベクトル `lowerF/stepF` や wall/contact truth を measurement bus へ出さない。推定器・制御器は packed measurement vector のみを受け取る。

監査: `audit_3d_signal_separation`

1. estimator/controller/力分配/トルク変換ソースに truth token がないことを確認する。
2. measurement conversion が接線力チャネルを読まないことを確認する。
3. closed-loop harness 内で plant `sens` が measurement conversion と sens ログだけへ行くことを確認する。
4. truth `z` が root `z` ログだけへ行くことを確認する。

## 10. 検証

- `matlab_ws/tests/tachikomaWheelLockTest.m`
  - 20 N/車輪の力換算
  - 4 接触静止姿勢とドリフト成立性
  - QP への転がり方向力制約
  - truth packing の法線/接線出力
  - 信号分離監査
  - 証跡生成
- `matlab_ws/tests/stage1ModeInterfaceTest.m`
  - QP active-set/quadprog 一致と 500 Hz 実行余裕
