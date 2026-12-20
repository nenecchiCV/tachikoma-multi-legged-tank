# 4脚 3D Multibody プラント仕様

## 目的

Stage 4 の 4 脚 3D プラントは、平面 Multibody の脚サブシステムを 4 脚へ展開し、胴体 6 自由度・4 脚独立接地のダイナミクスを表現する。ロール・ヨー応答と片脚先行接地を含む斜め着地を評価でき、Stage 5 の 3D 閉ループ検証にそのまま接続できる信号境界をもつ。

## 要求

### FR-P3D-01 胴体 6 自由度

胴体を 6-DOF Joint で世界座標へ接続する。初期姿勢は水平・公称脚長の静置姿勢とし、開ループ試験では関節初期ターゲットを変更して斜め落下条件を作る。

### FR-P3D-02 独立 4 脚

脚順 `[frontLeft frontRight rearLeft rearRight]` で #2 の股位置に配置する。各脚は股 roll・股 pitch・膝（理想並列駆動の絶対角座標）・車輪の 4 チャネルを独立アクチュエートする。股 roll/pitch は Universal Joint の 2 プリミティブで表現し、正の股 pitch は脚先を前方へ、正の股 roll は脚先を体左方向へ振る。

### FR-P3D-03 膝絶対角駆動の物理配置

膝アクチュエータ座標は平面モデルと同じ理想並列駆動（絶対角 `kneeAbsolute`）とする。Universal Joint の pitch プリミティブには `tauHip + tauKnee`、膝の相対 revolute には `tauKnee` を入力し、速度フィードバックは `q2dot = q1dot + qrelDot` とする。

### FR-P3D-04 再ライブラリ化

脚サブシステムは前方脚・後方脚の 2 種を `tachikoma_3d_leg_library.slx` にライブラリ化し、4 インスタンスをプラントへ配置する。ライブラリとプラントは `build_tachikoma_3d_leg_library.m` / `build_tachikoma_3d_multibody.m` から再生成できることを正本とする。

### FR-P3D-05 4 輪独立 3D 接触

各車輪は慣性・外観を円柱で、接触 geometry を車輪半径の質量なし球（`wheel contact sphere`）で表し、球が下床と段差ブロックへ独立した Spatial Contact Force をもつ。接触形状は平面モデルと同じ球とする。円柱リム縁と平面の接触では、股 roll による微小な車輪傾きで接触点が左右のリム縁間を跳び、接触力が不連続となってソルバーが停止するため（4 脚同時伸展で t = 0.031 s に Newton 反復非収束を確認）、球接触で連続な接触力を得る。法線ばね・減衰は `tachikomaContactParams.m` の 1 車輪値をそのまま使い（平面モデルの 2 倍換算を解く）、摩擦は SmoothStickSlip で前後・横方向を同時に表現する。段差側壁と上面は同一ブロック geometry とする。

### FR-P3D-06 信号境界

入力 `u` は `TachikomaCommandBus`、出力は生センサベクトル `sens`（181 要素）と truth bus `z` とする。`sens` から `y` への変換は sensor model 層（`multibody3DMeasurement.m`）に閉じ込め、推定器・制御器は truth を参照しない。監査は `audit_3d_signal_separation.m` がソース境界を検査する。 Transform Sensor の並進加速度は world 座標の自由ベクトルとして扱い、sensor model で重力を加えた specific force を body 座標へ変換する。

### FR-P3D-07 開ループ試験

`run_tachikoma_3d_open_loop.m` は静置・4 脚同時伸展・片側 2 脚伸展・斜め落下の 4 ケースを実行し、truth 由来の評価指標（上昇量・ロール/ピッチ履歴・接地荷重時系列）を返す。

## 座標系

シミュレーション内部は平面モデルと同じく x 前方・y 上・z 右である。外部 truth と測定変換はロボット仕様の x 前方・y 左・z 上へ写す。写像は真 rotation であり `S = [1 0 0; 0 0 -1; 0 1 0]`、位置と自由ベクトルには `S`、姿勢行列には `S R S.'` を適用する（`simToRobotVector3D.m` / `simToRobotRotation3D.m`）。股軸の再配向は脚内部の Rigid Transform で行い、roll は x 軸回り、pitch/膝/車輪は横軸回りの正符号を平面モデルと一致させる。

## 質量・重心

総質量は `tachikomaSkeletonParams.massFrame`（7.12 kg）に一致し、静置時の接地荷重総和の時間平均が総重量と 5 % 以内で一致することを検証する。左右・前後の荷重配分は骨格正本の重心位置（原点）を反映し、対称配分とする。

## 静的トルク入力

`tachikoma3DStaticInput.m` は接地脚の静的釣り合い `tau = J.' * F + dU/dq` を与える。`F` は各脚の接地力で総質量の重量の 1/4（脚セグメント重量を含む）、`dU/dq` は thigh/shin/wheel セグメントの重力保持トルク（`legGravityTorque3D.m`、ポテンシャルエネルギー勾配の有限差分）である。この入力で接地荷重総和の時間平均は総重量と 0.7 % 以内で一致する。開ループ保持は不安定系であるため、検証は過渡窓（0.15 s 級）で行う。

## 検証

`threeDMultibodyModelTest` が以下を確認する。

- 初期運動学（関節エンコーダ値・脚先位置）と truth bus 次元・初期クォータニオン
- 静置: 4 脚正の支持荷重・高さ保持・左右対称性
- 質量・重心: 荷重総和の時間平均が骨格質量の重量と 5 % 以内、左右/前後配分が 6 % 以内
- 測定変換: エンコーダ順運動学・IMU 重力整合・車輪絶対回転・段差センサ無効化
- 4 脚同時最大伸展: 上昇 0.3〜1.5 m、0.05 s 以降の接地喪失
- 4 脚同時伸展と平面モデルの跳躍高さ一致（左右対称条件、15 % 以内）
- 片側 2 脚伸展: 正ロール方向の復元的に意味のある応答と左右荷重非対称
- 斜め落下: 右側先行接地とロール/ヨー truth 出力
- 信号分離監査の合格

## 実装対応

| 実装 | 役割 |
|---|---|
| `matlab_ws/plant/multibody/build_tachikoma_3d_multibody.m` | プラント生成 |
| `matlab_ws/plant/multibody/build_tachikoma_3d_leg_library.m` | 脚ライブラリ生成 |
| `matlab_ws/simulink/multibody/tachikoma_3d_mb_plant.slx` | 生成済みプラント |
| `matlab_ws/simulink/multibody/tachikoma_3d_leg_library.slx` | 生成済み脚ライブラリ |
| `matlab_ws/plant/multibody/multibody3DMeasurement.m` | 生信号から測定 bus への sensor model 変換 |
| `matlab_ws/simulink/run_tachikoma_3d_mb.m` | 4脚3D 閉ループ実行 |
| `matlab_ws/evaluation/validate_3d_seed_gate.m` | seed 別 FINISH・clearance・wall・姿勢判定 |
| `matlab_ws/evaluation/run_stage5_g3_validation.m` | G3 証跡生成 |
| `matlab_ws/evaluation/export_3d_explorer_video.m` | 代表動作の Multibody Explorer 動画出力 |
| `matlab_ws/plant/multibody/slPack3DTruthVector.m` | truth bus 要素への再配置 |
| `matlab_ws/plant/multibody/run_tachikoma_3d_open_loop.m` | 開ループ試験ランナ |
| `matlab_ws/plant/multibody/tachikoma3DStaticInput.m` | 重力補償つき静的入力 |
| `matlab_ws/control/legGravityTorque3D.m` | 脚セグメント重力保持トルク（`+dU/dq`） |
| `matlab_ws/control/legCommandToJointTorque3D.m` | 等効脚力から関節トルクへの変換（ヤコビアン転置） |
| `matlab_ws/estimation/jointToLeg3D.m` | 3D 脚順運動学 |

## 現段階の近似

- 車輪は均質円柱の慣性をもち、接触は車輪半径の球による点接触剛体モデルでタイヤ変形と幅方向の接地を持たない。
- 段差検出センサは前方限定のスパース計測であり、横方向の地形認識は行わない。
- ヨーはジャイロ積分のみでドリフトを許容する（推定器仕様側で監視）。
- 開ループ静的入力は不安定系のため長時間の水平保持を保証しない。閉ループ評価は Stage 5 で実施済みであり、production seed 1〜5 で FINISH 5/5・側壁水平力 0 N・着地後 roll/yaw 最大 1.55/3.13 deg を記録した。詳細は `docs/plan/15_stage5_g3_evaluation.md`。
