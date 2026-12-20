# 平面 Multibody プラント仕様

## 目的

Stage 2 の平面マルチボディプラントは、Stage 1 の低次元等価脚モデルが内蔵していた脚先運動学を、実リンク寸法をもつ thigh-shin-wheel の剛体連鎖へ置き換える。推定器・制御器は関節エンコーダから再構成した等効脚状態だけを見るため、制御アルゴリズム本体を変更せずにプラント詳細度を上げられる。

## 要求

### FR-PM-01 矢状面剛体連鎖

胴体、前脚対、後脚対を矢状面内で運動する剛体として表現する。脚対は左右 2 脚を 1 本の有効脚へ束ね、リンク質量・車輪ユニット質量・アクチュエータトルク容量を 2 倍とする。股 roll は平面外自由度として省略する。

### FR-PM-02 実リンク幾何

大腿・下腿は `tachikomaSkeletonParams.m` の 0.20 m を使う。股位置は胴体中心から x=±0.18 m、車輪半径は 0.03 m とする。前方脚対は肘を前方、後方脚対は肘を後方へ向ける骨格正本の組付けを初期姿勢に反映する。

### FR-PM-03 膝絶対角駆動

膝アクチュエータ座標は RV-04 の理想並列駆動として、下腿絶対角 `kneeAbsolute` とする。物理 revolute joint は相対角 `qrel=q2-q1` をもつため、関節トルクは仮想仕事が保存されるように次式で配分する。

```text
tauHipPhysical  = tauHipAbsolute + tauKneeAbsolute
tauKneePhysical = tauKneeAbsolute
```

速度フィードバックは `q2dot=q1dot+qrelDot` とする。

### FR-PM-04 QDD トルク包絡

各股 pitch・膝・車輪駆動は Stage 1 の QDD アクチュエータライブラリを通す。1 実アクチュエータの応答・摩擦・速度依存トルク包絡を計算し、左右対を剛結合した平面脚対ではトルクと機械パワーを 2 倍する。

### FR-PM-05 床・段差接触

床と段差は `Spatial Contact Force` で表現する。法線ばね・減衰・摩擦係数は `tachikomaContactParams.m` の 1 車輪値を脚対へ 2 倍して使う。段差側壁と上面は同一の段差ブロック geometry とし、接触力はベクトルで truth に記録する。

### FR-PM-06 信号境界

入力 `u` は `TachikomaCommandBus`、評価出力 `z` は `TachikomaTruthBus` とする。`z` は評価・可視化専用で、推定器・制御器へ接続しない。推定器へ渡す信号は、IMU 相当量、関節エンコーダ、車輪エンコーダ、接地荷重、段差センサから生成する。

### FR-PM-07 等効脚変換

関節エンコーダ `[hipPitch kneeAbsolute]` は `jointToEquivalentLeg.m` で脚長・脚角・脚長速度・脚角速度へ変換する。等効脚力 `[P T Fw]` は `legCommandToJointTorque.m` でヤコビアン転置により関節トルクへ変換する。完全伸展特異姿勢でも逆ヤコビアンを使わない。

### FR-PM-08 クローズドループ接続

平面低次元制御器の出力 `[Pf Pr Tf Tr Fwf Fwr]` は `planarForceCommandToJointBus.m` で 4 脚コマンドバスへ変換する。`tachikoma_multibody_closed_loop.slx` はこの変換層、センサ測定変換、既存 estimator/controller を接続する検証ハーネスとする。

### NFR-PM-01 再現性

モデルは `build_tachikoma_planar_multibody.m` から再生成できる。生成済み `.slx` は利便性のため配置するが、仕様の正本はビルドスクリプトとパラメータ関数とする。

### NFR-PM-02 数値積分

接触を含むため variable-step `ode23t` を既定とし、Stage 1 の接触ベンチと同じ maxStep 5e-4 s・RelTol 1e-5 を基準とする。長時間回帰では許容誤差を明示した上で速度と精度のバランスを評価する。

## 実装対応

| 実装 | 役割 |
|---|---|
| `matlab_ws/plant/multibody/build_tachikoma_planar_multibody.m` | Simscape Multibody プラント生成 |
| `matlab_ws/plant/multibody/slPackPlanarTruthVector.m` | truth bus 要素への再配置 |
| `matlab_ws/plant/multibody/planarMultibodyMeasurement.m` | エンコーダ・IMU・接触荷重から測定形式へ変換 |
| `matlab_ws/estimation/jointToEquivalentLeg.m` | 関節角から等効脚状態への順運動学 |
| `matlab_ws/control/legCommandToJointTorque.m` | 等効脚力から関節トルクへの変換 |
| `matlab_ws/control/planarForceCommandToJointBus.m` | 低次元制御出力から command bus への変換 |
| `matlab_ws/simulink/build_tachikoma_multibody_closed_loop.m` | sensor-only クローズドループハーネス生成 |
| `matlab_ws/evaluation/run_multibody_step_regression.m` | planar MIL との G2 回帰比較 |

## 座標系

Simscape 内部では Planar Joint の運動面を利用するため、シミュレーション x を前方、シミュレーション y を上向きとする。外部 truth bus ではロボット仕様の `[x forward, y left, z up]` へ写し、横方向成分は 0 とする。平面回転は実機 pitch 軸と符号が反対に見えるため、truth の角速度・クォータニオンでは y 成分へ負符号で写す。

## 検証

- `planarMultibodyModelTest`: 初期姿勢、脚長不変式、truth bus 次元、静的トルクによる正の支持荷重、エンコーダ順運動学を確認する。
- `multibodyClosedLoopHarnessTest`: モデル参照クローズドループがコンパイルされ、初期保持姿勢で胴体高さと pitch を維持することを確認する。
- `legConversionTest`: ヤコビアン転置の仮想仕事、IK/FK 往復、車輪トルク、特異姿勢の有限性、4脚バス化を確認する。

## 現段階の近似

- 大腿・下腿は角柱近似、車輪接触 geometry は球近似である。車輪幅方向の接触分布は扱わない。
- `contactTangentForce` は Spatial Contact Force の摩擦ベクトル sensing をまだ接続していないため 0 で出力する。法線力と段差ブロック力ベクトルは記録している。
- 左右脚対は完全に同期した剛体として束ねるため、左右差による roll/yaw 効果は Stage 3 の 4脚3Dモデルで扱う。
