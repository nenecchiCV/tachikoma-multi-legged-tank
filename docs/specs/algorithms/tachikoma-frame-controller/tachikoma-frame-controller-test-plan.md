# tachikoma-frame-controller test plan

## 状態

| 項目 | 値 |
|---|---|
| ステータス | Stage 5 G3 検証済み |
| 最終更新日 | 2026-12-16 |

## 検証ステージ

| ステージ | 内容 | 合格条件 |
|---|---|---|
| S1 要素開ループ | 地面へ置いた初期状態で静止させる | 高さ 0.31 m 級へ収束し発散しない |
| S2 走行開ループ相当 | 段差が遠い状態で車輪走行する | 1.5 m/s 級へ収束しピッチが小さい |
| S3 統合シナリオ | 段差検出・屈み・跳躍・着地を連続実行する | 0.40 m 段差上で FINISH に到達 |
| S4 推定分離 | 制御器呼び出し引数と配線を監査する | 真値信号が制御器・推定器へ入らない |
| S5 ロバストネス | センサノイズの乱数シードを変える | seed 1〜5 で FINISH・側壁非接触・着地後姿勢を記録 |

## 統合シナリオ評価指標

| 指標 | 合格条件 |
|---|---|
| `success` | true |
| 段差側壁への衝突 | 壁接触力ピークが小さい、または実質接触なし |
| 脚先クリアランス | 段差縁通過時に両脚先が段差上面より上 |
| 着地位置 | 前後脚とも段差上面へ着地 |
| 推定誤差 | 高さ誤差・速度誤差を記録し制御異常の有無を確認 |
| アクチュエータ飽和 | ピーク力とパワーが設定包絡線内 |

## 実施方法

Stage 5 の正本評価は `matlab_ws/evaluation/run_stage5_g3_validation.m` が実行し、seed 別ゲート CSV・A-4/A-2 包絡線図・信号分離監査テキスト・位相指標 MAT を出力する。高速なアルゴリズム回帰は `frameController4LegTest`・`frameEstimator3DTest`、ハーネス compile/信号境界は `threeDClosedLoopHarnessTest` が担う。

従来の平面縮約 MIL は `matlab_ws/scenarios/run_step_jump_scenario.m`、Simulink ハーネスは `matlab_ws/simulink/run_tachikoma_frame_closed_loop.m` が実行する。平面 Multibody との比較手順は `docs/plan/12_stage3_g2_evaluation.md` に記録する。

## 2026-12-16 の Stage 5 実施結果

| 項目 | 結果 |
|---|---:|
| production seed 1〜5 の FINISH | 5/5 |
| 最小脚先クリアランス | 0.0168 m |
| 最大段差側壁水平接触力 | 0.0 N |
| 着地後 roll/yaw 最大 | 1.55 deg / 3.13 deg |
| FINISH 到達時刻 | 4.334〜4.429 s |
| `frameController4LegTest` | 13/13 合格 |
| `frameEstimator3DTest` | 8/8 合格 |
| `threeDClosedLoopHarnessTest` | 2/2 合格（信号分離監査を含む） |

S3〜S5 は 4脚3D production 実行で合格とする。詳細な判定表・平面比較・アクチュエータ包絡線評価は `docs/plan/15_stage5_g3_evaluation.md` を正本とする。

## 2026-12-08 の平面縮約 MIL 実施結果

| 項目 | 結果 |
|---|---:|
| ノイズシード 1〜5 の成功数 | 5/5 |
| 最小脚先クリアランス | 0.051 m |
| 最大段差側壁接触力 | 0.0 N |
| 高さ推定 RMSE | 0.0069〜0.0124 m |
| 脚対ピークパワー | 505〜509 W |
| FINISH 到達時刻 | 3.594〜3.601 s |
| Simulink ハーネス seed 1 | success、clearance 0.062 m、wallPeak 0.0 N |
| script/Simulink 最大状態差 | 0.000e+00（最初の 6.0 s 比較） |

平面縮約 MIL の S3・S4・S5 はこの結果で合格とする。S1・S2 は統合シナリオ前半で同じ制御経路を通過しているが、単独試験としての分離は今後の課題とする。
