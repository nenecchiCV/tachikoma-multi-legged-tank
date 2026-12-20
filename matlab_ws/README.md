# matlab_ws: Tachikoma フレーム部の段差ジャンプ MIL / 3D Multibody

## 目的

外装を除くフレーム部について、車輪による床走行から 0.40 m 段差への跳躍・着地までを閉ループで再現する。制御器はセンサ測定値から推定した状態だけを使い、プラント真値は評価と可視化だけに使う。

## 実行方法

MATLAB でリポジトリルートをカレントフォルダにして実行する。Stage 5 の正本検証は 4脚3D Multibody 閉ループである。

```matlab
addpath('matlab_ws/evaluation');
artifacts = run_stage5_g3_validation(1:5, 6.0);
% artifacts.passed が全体合否、artifacts.gateTable が seed 別表
```

出力:

- `docs/plan/assets/stage5_g3_seed_gate.csv`: seed 別ゲート表
- `docs/plan/assets/stage5_g3_actuator_envelope.png`: A-4/A-2 包絡線と関節動作点
- `docs/plan/assets/stage5_g3_signal_audit.txt`: 信号分離監査証跡
- `matlab_ws/results/stage5_g3/stage5_g3_results.mat`: 位相指標・アクチュエータ記録（大容量のためリポジトリ管理外）

代表動画は desktop MATLAB で次を実行する。

```matlab
export_3d_explorer_video(1, 'docs/plan/assets/stage5_g3_seed1_multibody_explorer.mp4', 5.5, 1.5);
```

平面縮約 MIL の従来シナリオは次で実行する。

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
- `evaluation/walking/`: 歩行可到達域・feasible region・地形限界表、FR-02 ゲート数値の根拠
- `docs/specs/plant-models/tachikoma-frame/skeleton-dimensions-and-mass.md` ほか、Stage 1 根拠資料

## 構成

| フォルダ | 役割 |
|---|---|
| `plant/` | 平面/3D Multibody 力学、地面・段差接触、車輪摩擦、アクチュエータ、センサ生成 |
| `estimation/` | IMU・脚長・車輪速度・接地・段差センサからの状態推定 |
| `control/` | DRIVE/CROUCH/BOOST/FLIGHT/LAND/FINISH/FAULT のモード制御 |
| `scenarios/` | シナリオ実行と複数シード検証 |
| `simulink/` | Simulink 閉ループ MIL、信号パッキング、モデル生成・実行 |
| `evaluation/` | 成功判定、seed ゲート、フェーズベンチ、アクチュエータ包絡線評価、概要図生成 |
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

2026-12-16 時点の 4脚3D Multibody 閉ループで、production パラメータ・override なしのノイズシード 1〜5 がすべて FINISH に到達した。

| 指標 | 結果 |
|---|---:|
| FINISH | 5/5 |
| 最小脚先クリアランス | 0.0168 m |
| 最大段差側壁水平接触力 | 0.0 N |
| 着地後 roll/yaw 最大 | 1.55 deg / 3.13 deg |
| 全身ピーク機械パワー | 1994〜2038 W |
| FINISH 到達時刻 | 4.334〜4.429 s |

この結果で Stage 5 ゲート G3 は合格と判定した。判定根拠・平面モデルとの比較・A-4/A-2 包絡線評価は `docs/plan/15_stage5_g3_evaluation.md` に整理する。

従来の平面縮約 MIL でも 2026-12-08 時点で seed 1〜5 が 5/5 成功し、最小脚先クリアランス 0.051 m・段差側壁接触力 0.0 N・脚対ピークパワー 505〜509 W を記録した。平面 Multibody は seed 1〜5 で 5/5 成功し、最小クリアランス 0.088 m・側壁接触力 0.0 N でゲート G2 を合格とした。

## モデル範囲

現行の主検証モデルは 4脚3D Simscape Multibody 閉ループである。

- 胴体 6 自由度・4 脚独立接地・股 roll/pitch・膝・車輪の関節空間アクチュエータ
- フレーム質量 7.12 kg、外装込み 7.92 kg 級（正本は `tachikomaSkeletonParams.m`）
- 脚長 0.22〜0.39 m、段差高さ 0.40 m
- Sensor/Estimator/Controller 1 kHz、Simscape 連続プラント
- 推定器・制御器は測定 bus と推定状態だけを使い、truth は評価・可視化専用
- 外装・マニピュレータは対象外

従来の平面縮約モデルと平面 Multibody は比較基準として残す。平面縮約モデルは前後脚対の矢状面モデルであり、横方向力学・4脚独立接地・脚リンク慣性を持たない。

## 次の拡張

1. P0 関節単体評価で A-4/A-2 の実測包絡線・ドライバ電流制限・短時間過負荷を確認し、NFR-02 を確定する。
2. 48 V 電源電流・配線抵抗・熱制限をプラントへ追加し、跳躍ピーク時の電源設計を閉じる。
3. 車輪アクチュエータを実測し、GIM6010-8 継続かハブモータ相当モデル化かを確定する。
4. FINISH 後の段差上走行・方向転換へ制御を拡張する。
5. 段差高さ・初速・摩擦係数・質量を変えた Monte Carlo 検証へ拡張する。
6. 実機相当のセンサレート・遅延・量子化を入れて推定器を再調整する。
7. Interpreted MATLAB Function ベースの MIL ブロックを、コード生成可能な Simulink ブロックへ段階的に置き換える。
