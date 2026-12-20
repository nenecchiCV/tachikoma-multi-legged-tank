# モード管理・指令/下位 I/F・QP ソルバ仕様

## 状態

| 項目 | 値 |
|---|---|
| ステータス | Stage 1 実装仕様 |
| 最終更新日 | 2026-12-19 |
| 対応 Issue | #43 |
| 親計画 | [../../plan/16_walking_driving_mode_plan.md](../../plan/16_walking_driving_mode_plan.md) P-4・P-5・P-6 |

## 1. 目的

歩行・走行・跳躍を一つの制御器で扱うための上位モード、指令 Bus、アクチュエータ下位 I/F、QP 実行レートを定義する。既存の 0.40 m 段差跳躍制御は DRIVE/JUMP 系統の下位動作として維持し、まず既存 MIL 回帰を崩さない形で新しい I/F へ乗せる。

## 2. モード体系

実装: `matlab_ws/control/mode/`

| モード | 数値 | 意味 |
|---|---:|---|
| STAND | 1 | 静止立脚。体高・姿勢を保持する |
| WALK_STANDING | 10 | 歩行系で静止。足場確認と重心初期化を行う |
| WALK_WALKING | 11 | 歩行系で速度追従する |
| WALK_GAIT_BLEND | 12 | 歩行パラメータまたはゲイトを連続合成する |
| DRIVE_CRUISE | 20 | 車輪走行する |
| DRIVE_JUMP | 21 | 車輪走行から段差跳躍シーケンスへ入る |
| TRANSITION | 30 | モード族間の姿勢・ゲイン移行 |
| ESTOP | 90 | 全アクチュエータを即時 zero effort にする |
| RECOVERY | 91 | ESTOP 解除後に安全姿勢へ復帰する |

既存の跳躍内部状態機械 `DRIVE/CROUCH/BOOST/FLIGHT/LAND/FINISH/FAULT` は変更せず、上位では DRIVE_CRUISE / DRIVE_JUMP に収める。上位モードは動作の許可・禁止と zero effort を決め、連続軌道は下位の既存制御器が生成する。

### 遷移規則

1. ESTOP は全モードから受け付け、`torqueEnable=false`・`zeroEffort=true` とする。
2. ESTOP は解除だけでは復帰せず、`recoveryRequest` で RECOVERY へ入る。
3. RECOVERY は姿勢安定または復帰完了で STAND へ戻る。
4. STAND から WALK へは直接遷移し、DRIVE へは TRANSITION を通る。
5. WALK と DRIVE のモード族変更は TRANSITION を通る。
6. DRIVE_CRUISE は jumpRequest をラッチして DRIVE_JUMP へ入る。
7. DRIVE_JUMP は jumpComplete で DRIVE_CRUISE、jumpFault で RECOVERY へ戻る。

現在の実装は MATLAB 関数 `initTachikomaModeManager` / `updateTachikomaModeManager` を正本とする。Stateflow チャート化は、この状態機械と入出力を一致させる移行作業として扱う。現行 MATLAB セッションでは Stateflow ライセンスを checkout できないため、Stage 1 ではユーザー承認済みの代替実装として MATLAB 正本を採用する。

## 3. 上位指令 Bus

正本: `matlab_ws/simulink/defineTachikomaBuses.m` の `TachikomaSupervisoryCommandBus`

| 要素 | 次元 | 内容 |
|---|---|---|
| `bodyVelocityCommand` | 3×1 | vx, vy [m/s], yaw rate [rad/s] |
| `poseCommand` | 3×1 | roll, pitch [rad], body height [m] |
| `modeRequest` | 1 | 0 none / 1 STAND / 2 WALK / 3 DRIVE |
| `jumpRequest` | 1 | DRIVE_JUMP 要求 |
| `estop` | 1 | 即時 zero effort 要求 |
| `recoveryRequest` | 1 | ESTOP 後の復帰要求 |

速度・姿勢指令はモード固有コントローラへ渡し、モード要求だけを上位モード管理が解釈する。ESTOP は経路計画や姿勢目標より優先する。

## 4. 下位 I/F Bus

### 4.1 関節

正本: `TachikomaJointMitCommandBus`

| 要素 | 次元 | 内容 |
|---|---|---|
| `qDes` | 4×3 | 脚 x hipRoll/hipPitch/knee の目標角度 [rad] |
| `qdDes` | 4×3 | 目標角速度 [rad/s] |
| `kp` | 4×3 | MIT モード位置ゲイン [N m/rad] |
| `kd` | 4×3 | MIT モード減衰ゲイン [N m s/rad] |
| `tauFF` | 4×3 | 前馈トルク [N m] |

評価式は `tau = kp.*(qDes-q) + kd.*(qdDes-qd) + tauFF` とする。

### 4.2 車輪

正本: `TachikomaWheelCommandBus`

| 要素 | 次元 | 内容 |
|---|---|---|
| `wheelSpeedCmd` | 4×1 | 車輪速度指令 [rad/s] |
| `wheelSpeedKp` | 4×1 | 速度フィードバックゲイン |
| `wheelTorqueFF` | 4×1 | 前馈トルク [N m] |

評価式は `tauWheel = wheelSpeedKp.*(wheelSpeedCmd-wheelSpeed) + wheelTorqueFF` とする。現行プラントはトルク入力プラントであるため、この小さな評価層をトルク生成境界に置く。

### 4.3 既存純トルク経路の写像

実装: `tachikomaTorqueCommandToMitBus` / `tachikomaMitBusToTorqueCommand`

既存の `J^T F` 出力は、`qDes=q`、`qdDes=qd`、`kp=kd=0`、`tauFF=tau` として表現する。この写像では PD 項が厳密に 0 となり、既存純トルクと一致する。車輪も `wheelSpeedKp=0` とすれば既存トルクと一致する。将来の RL/モデルベース制御は同じ Bus のまま、非 zero の `kp/kd` や車輪速度ゲインを使える。

## 5. マルチレート構成

| レイヤ | 採用レート | 役割 |
|---|---:|---|
| 上位計画 | 50 Hz | 体速度・姿勢・モード要求の更新。20〜100 Hz の要求範囲内 |
| QP / 全身力分配 | 500 Hz | 12 変数接触力 QP、摩擦・法線力制約の更新 |
| 関節トルク生成 | 1 kHz | MIT モード評価、跳躍状態機械、トルク保持 |
| プラント積分 | variable-step、最大 0.5 ms | 既存 3D Simscape 閉ループ |

QP は 500 Hz を採用する。車輪ロックの転がり方向連続上限 20 N/車輪を加えた 12 変数・32 不等式制約問題について、`tachikomaActiveSetQP` の 100 ケース測定は cold median 162.2 µs・P95 831.3 µs、warm median 170.4 µs・P95 800.1 µs である。計測値は MATLAB セッション依存だが P95 は 2 ms 周期内に収まるため 500 Hz を基準レートとする。`quadprog` は参照解として一致を確認するが、median 1891.8 µs・P95 8155.3 µs であり 1 kHz 実行には採用しない。

証跡: [stage1_qp_solver_benchmark.md](../../../output/validation/stage1_qp_solver_benchmark.md)

## 6. 回帰状態

0.40 m 段差跳躍の 3D Simscape MIL は、上位モード状態と MIT モード下位 I/F を通る構成で seed 1〜5 すべて FINISH を記録した。seed 2 は FINISH するが、既存の厳密ゲートでは段差縁接触が残る。この失敗因は Issue #48 の対象であり、モード I/F 回帰の FINISH 条件とは分ける。

証跡: [stage1_jump_seed_regression.csv](../../../output/validation/stage1_jump_seed_regression.csv)

## 7. 検証

- `matlab_ws/tests/stage1ModeInterfaceTest.m`
  - 全モードから ESTOP へ遷移できる
  - 純トルク写像が MIT モード経由で一致する
  - Bus 定義が読み込める
  - 12 変数 QP が参照解と一致する
- `matlab_ws/tests/frameController4LegTest.m`
  - 既存 4 脚制御の単位検証が維持される
- 3D 閉ループ seed 1〜5
  - 上位モード 20/21 と内部跳躍状態を通り FINISH に到達する
