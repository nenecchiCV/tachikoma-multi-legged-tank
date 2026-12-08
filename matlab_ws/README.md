# matlab_ws: Tachikoma フレーム部の段差ジャンプ MIL

## 目的

外装を除くフレーム部について、車輪による床走行から 0.40 m 段差への跳躍・着地までを閉ループで再現する。制御器はセンサ測定値から推定した状態だけを使い、プラント真値は評価と可視化だけに使う。

## 実行方法

MATLAB でリポジトリルートをカレントフォルダにして実行する。

```matlab
addpath('matlab_ws/scenarios');
result = run_step_jump_scenario(1, 6.0, true, true);
```

出力:

- `matlab_ws/results/step_jump_result.mat`: 全ログ
- `matlab_ws/results/step_jump_summary.png`: 代表シードの概要図
- コマンドライン要約: 成功可否・クリアランス・壁接触力ピーク

Simulink ハーネスで実行:

```matlab
addpath('matlab_ws/simulink');
result = run_tachikoma_frame_closed_loop(1, 6.0, true, true);
```

`matlab_ws/simulink/tachikoma_frame_closed_loop.slx` は fixed-step discrete solver による閉ループ MIL モデルである。Plant/Sensor/Estimator/Controller の各ブロックは、スクリプト MIL と同じ MATLAB 関数を共有する。

複数シード検証:

```matlab
summary = run_step_jump_validation(1:5, 6.0);
```

出力に `matlab_ws/results/step_jump_seed_summary.csv` が追加される。

回帰テスト:

```matlab
runtests('matlab_ws/tests/test_step_jump_scenario.m')
```

## Stage 1 追加成果物

- `plant/tachikomaSkeletonParams.m`: 骨格寸法・剛体質量/慣性・関節範囲・駆動輪構成の正本
- `simulink/defineTachikomaBuses.m`: 4脚3D/平面脚対で共有する `u/w/y/z` バス定義
- `plant/actuator/`: GIM8108-8/GIM6010-8 の QDD トルク-速度包絡線、摩擦、一次遅れ、Simulink ライブラリ
- `plant/contact/`: 単輪落下・段差側壁ベンチ、Spatial Contact Force モデル、接触パラメータ正本
- `evaluation/normalize_step_jump_result.m`、`compare_model_results.m`、`audit_signal_separation.m`: モデル間回帰比較と信号境界監査
- `docs/specs/plant-models/tachikoma-frame/skeleton-dimensions-and-mass.md` ほか、Stage 1 根拠資料

## 構成

| フォルダ | 役割 |
|---|---|
| `plant/` | 平面フレーム力学、地面・段差接触、車輪摩擦、センサ生成 |
| `estimation/` | IMU・脚長・車輪速度・接地・段差センサからの状態推定 |
| `control/` | DRIVE/CROUCH/BOOST/FLIGHT/LAND/FINISH/FAULT のモード制御 |
| `scenarios/` | シナリオ実行と複数シード検証 |
| `simulink/` | Simulink 閉ループ MIL、信号パッキング、モデル生成・実行 |
| `evaluation/` | 成功判定と概要図生成 |
| `tests/` | MATLAB 回帰テスト |
| `results/` | 生成済みログ・図・CSV。リポジトリ管理対象から除外してよい |

## 信号分離

```text
truth state -> frameSensorModel -> measurement
measurement -> updateFrameEstimator -> estimated state
estimated state + user command -> updateFrameController -> actuator command
truth state + evaluation logs -> evaluate_step_jump / plot_step_jump_result
```

`updateFrameController.m` と `updateFrameEstimator.m` はプラント真値構造体を受け取らない。回帰テストでは、この境界に加えて制御器がプラント微分関数へ直接アクセスしないことを確認する。

## 現在の検証結果

2026-12-08 時点の設定で、ノイズ乱数シード 1〜5 の 5 件すべてが成功した。

| 指標 | 結果 |
|---|---:|
| 成功率 | 5/5 |
| 最小脚先クリアランス | 0.051 m |
| 最大段差側壁接触力 | 0.0 N |
| 高さ推定 RMSE | 0.0069〜0.0124 m |
| 脚対ピークパワー | 505〜509 W |
| 離地時刻 | 約 2.32 s |
| 着地時刻 | 約 2.79〜2.80 s |
| FINISH 到達時刻 | 約 3.59〜3.60 s |

脚対ピークパワー 509 W は、1 脚換算で約 255 W である。設定しているピーク包絡線 560 W/脚対（280 W/脚級）以内に収まる。seed 1 では Simulink ハーネスとスクリプト MIL の最初の 6.0 s における状態・入力の最大差が 0.000e+00 であり、両実装が同じ離散時間実行を再現している。

## モデル範囲

本実装は、跳躍制御の成立条件を早期に固定するための平面縮約モデルである。

- 前後 2 輪・前後 2 脚対による矢状面モデル
- フレーム質量 7.12 kg、外装込み 7.92 kg 級（正本は `tachikomaSkeletonParams.m`）
- 脚長 0.22〜0.39 m、段差高さ 0.40 m
- 床・段差上面・段差側壁の接触をばねダンパで近似
- モータ力応答と力-速度包絡線を等效脚力へ適用
- 外装・マニピュレータ・横方向力学・4 脚独立接地は対象外

## 次の拡張

1. Stage 1 で定義した骨格・バス・接触・アクチュエータ正本を使って、平面縮約プラントを Simscape Multibody モデルへ置き換える。
2. 4 脚独立の接触と脚軌道へ拡張し、横倒し・ねじれ・片脚打滑を評価する。
3. QDD アクチュエータを関節空間プラントへ組み込み、48 V 電源電流と熱制限を追加する。
4. 段差高さ・初速・摩擦係数・質量を変えた Monte Carlo 検証へ拡張する。
5. 実機相当のセンサレート・遅延・量子化を入れて推定器を再調整する。
6. Interpreted MATLAB Function ベースの MIL ブロックを、コード生成可能な Simulink ブロックへ段階的に置き換える。
