# 4脚 Multibody プラント I/F・バス定義

## 境界原則

- `u` は actuator command、`w` は外乱・地形入力、`y` はセンサ測定、`z` は評価専用 truth とする。
- truth は plant と sensor model のみが消費する。estimator/controller は `y` と既知コマンドだけを使う。
- 平面脚対モデルは同じ信号意味を保ち、左右脚を front/rear pair に束ねる。

バス生成関数は `matlab_ws/simulink/defineTachikomaBuses.m`。脚順は `[frontLeft frontRight rearLeft rearRight]`、関節列順は `[hipRoll hipPitch knee]` とする。

## 3D 4脚バス

### TachikomaCommandBus (`u`)

| 信号 | 次元 | 単位 | 意味 |
|---|---:|---|---|
| hipRollTorqueCmd | 4×1 | N m | 第1股関節 roll トルク指令 |
| hipPitchTorqueCmd | 4×1 | N m | 股 pitch トルク指令 |
| kneeTorqueCmd | 4×1 | N m | 膝並列駆動トルク指令 |
| wheelTorqueCmd | 4×1 | N m | 車輪トルク指令 |

### TachikomaDisturbanceBus (`w`)

地形段差位置・高さ、摩擦スケール、胴体外力/外力トルクを含む。

### TachikomaMeasurementBus (`y`)

IMU 加速度・角速度、関節エンコーダ位置/速度、車輪速度、接地荷重、接地フラグ、前方段差距離/高さ/有効フラグを含む。IMU・段差センサのノイズと遅延は sensor model に閉じ込める。

### TachikomaTruthBus (`z`)

胴体6自由度位置/速度/姿勢、脚先位置/速度、床・段差接触力、アクチュエータ実トルク、飽和量、機械パワーを含む。評価・可視化・回帰比較専用であり、制御器や推定器に接続しない。

## 平面脚対バス

平面モデルでは front/rear pair について伸展力、水平脚力、車輪力を `TachikomaPlanarCommandBus` に入れる。測定は planar IMU、脚長/角度/伸展速度、車輪速度、接地荷重、段差センサを `TachikomaPlanarMeasurementBus` に入れる。4脚バスとの対応は左右平均であり、信号意味と単位を変えない。

## 関連仕様

- [planar-multibody-system-spec.md](planar-multibody-system-spec.md): 平面 Multibody プラント（Stage 2/3）
- [3d-multibody-system-spec.md](3d-multibody-system-spec.md): 4脚3D Multibody プラント（Stage 4）

## 信号監査

`matlab_ws/evaluation/audit_signal_separation.m` は controller/estimator のソース参照と `tachikoma_frame_closed_loop.slx` の truth fanout を検査する。回帰テスト `stage1RegressionTest` で継続確認する。
