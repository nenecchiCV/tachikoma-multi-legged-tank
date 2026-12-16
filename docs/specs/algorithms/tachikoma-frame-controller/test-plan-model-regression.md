# モデル間回帰比較テスト計画

## 共通構造

`normalize_step_jump_result.m` は planar MIL、平面 Multibody、4脚3D Multibody のアダプタ出力を共通形式に揃える。共通形式は時刻、推定、truth、コマンド、モード、接触力、信号数を持つ。`evaluate_step_jump.m` は共通形式入力を受け付ける。

## 指標

- 成功/失敗
- 最小脚先クリアランス
- 段差側壁力ピーク
- 高さ推定 RMSE
- 脚対/関節ピークパワー
- 離地・着地・FINISH 時刻
- 最大胴体高さ

## 許容誤差

`step_jump_regression_tolerances.m` に集約する。`compare_model_results.m` は先頭の結果を基準として各指標を許容誤差と照合し、`checks` 表と総合判定 `passed` を返す。`stage1RegressionTest` は script/Simulink 比較で `passed` を確認する。

| 項目 | 初期許容誤差 | 理由 |
|---|---:|---|
| 離地/着地/FINISH 時刻 | ±0.05 s | イベント検出と制御モード切替の離散差 |
| 最大胴体高さ | ±10 % | 目標クリアランス余裕に対し十分小さい |
| クリアランス | 基準値から低下させない。絶対差 0.010 m | 成功判定閾値と一致 |
| 側壁力ピーク | 150 N 以下の差 | 壁荷重設計画面の初期マージン |
| ピークパワー | ±15 % | 接触・アクチュエータ離散化差 |
| 高さ RMSE | 0.05 m 以下 | 既存推定品質要求 |
| 同一 MIL 実装間 | 1e-12 以下 | script/Simulink はほぼ bit 一致を目標 |

初期値は寛容すぎる誤差を見逃さない上限であり、比較データが増えたら段階的に厳しくする。

## 実行手順

```matlab
addpath('matlab_ws/scenarios','matlab_ws/simulink','matlab_ws/evaluation');
scriptResult = run_step_jump_scenario(1, 6.0, false, false);
slResult = run_tachikoma_frame_closed_loop(1, 6.0, false, false);
cmp = compare_model_results({scriptResult, slResult}, ["script", "simulink"], ...
    'matlab_ws/results/step-jump/model-comparison');
```

CSV・Markdown・重ね合わせ図を出力する。seed 1〜5 の固定基準は `export_mil_baselines.m` が生成し、差分は seed 一致でのみ比較する。

## 信号境界監査

`audit_signal_separation.m` と 4脚3D 用の `audit_3d_signal_separation.m` を CI 相当テストに含め、controller/estimator が truth や plant 微分内部を参照しないこと、Simulink の truth delay / truth z fanout が plant入力・sensor入力・評価 outport 以外へ直接接続されないことを確認する。Stage 5 では `threeDClosedLoopHarnessTest` が compile に加えてこの監査を実行する。
