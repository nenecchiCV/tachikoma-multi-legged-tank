# タチコマ型多脚戦車 開発計画

## 状態

| 項目 | 値 |
|---|---|
| ステータス | 調査完了・レビュー反映済み・段差ジャンプ MIL 初版検証済み |
| 最終更新日 | 2026-12-08 |
| スコープ | 機体高さ 40〜50 cm 級（初代 SAC 基準 1/5〜1/4）のタチコマ型多脚戦車（つくばチャレンジ機体より小型） |
| 要求仕様ドラフト | [04_requirements_draft.md](04_requirements_draft.md) |

## 計画概要

『攻殻機動隊』シリーズの多脚思考戦車「タチコマ」を 1/4〜1/8 スケールで実用水準の運動性能を持つロボットとして構築する。車輪走行・多脚歩行に加え、自機高さ級の段差を跳躍または脚運びで乗り越える踏破性を目標とする。

## ドキュメントマップ

| ファイル | 内容 |
|---|---|
| [01_prior_art.md](01_prior_art.md) | 先行研究・先行機体調査。跳躍四脚・車輪脚・タチコマ再現機・アクチュエータの実績データ |
| [02_feasibility.md](02_feasibility.md) | 実現可能性検討。スケーリング則・跳躍力学・静的踏破トルク・質量予算の定量解析 |
| [03_hardware_concept.md](03_hardware_concept.md) | ハード構成案。アクチュエータ選定・電装・計算機・センサの候補比較と推奨構成 |
| [04_requirements_draft.md](04_requirements_draft.md) | 要求仕様ドラフト。参照リポジトリ形式の FR/NFR 一覧 |
| [05_appearance_fidelity.md](05_appearance_fidelity.md) | 外観忠実性制約の影響評価。「見た目ほぼタチコマ」制約下での両立条件 |
| [06_review.md](06_review.md) | 01〜05 のレビュー記録。指摘事項と修正内容の一覧 |
| [07_mil_step_jump_next_steps.md](07_mil_step_jump_next_steps.md) | 段差ジャンプ MIL の結果を起点とした次段階計画。モデル忠実度向上・P0/P1・ロバストネス検証のゲート |
| [08_stage3_g2_replan.md](08_stage3_g2_replan.md) | Stage 3（G2）の再計画。平面 Multibody 閉ループの詰まり要因と、離陸状態仕様・フェーズ別ベンチによる作業分解 |
| [09_stage3_s3_progress.md](09_stage3_s3_progress.md) | Stage 3 S3 調整の作業ログ。探索結果・失敗分岐・確定過程の記録 |
| [10_stage3_takeoff_ballistic_spec.md](10_stage3_takeoff_ballistic_spec.md) | 離陸状態仕様。剛体弾道解析・姿勢感度・production liftoff 状態との関係 |
| [11_stage3_s3_parameter_inventory.md](11_stage3_s3_parameter_inventory.md) | Stage 3 パラメータ棚卸し。variant 構成・baseline・確定設計値と採用根拠 |
| [12_stage3_g2_evaluation.md](12_stage3_g2_evaluation.md) | G2 判定レポート。seed 1〜5 の絶対基準・制約付き MIL・フェーズベンチ・検証結果 |
| [13_stage4_3d_components.md](13_stage4_3d_components.md) | Stage 4 の 4脚3D プラント・推定器・制御器の構築結果。開ループ検証・平面一致・単体テストの証跡 |
| [14_stage5_g3_replan.md](14_stage5_g3_replan.md) | Stage 5（G3）の再計画。走行中ピッチ発散の原因分析（車輪摩擦による牽引停滞・モーメントアーム劣化）とフェーズ分割による作業分解 |

## 調査結論サマリ

- 自機高さ級の段差踏破は、**跳躍を主経路とすれば実現可能**と判断する。Stanford Doggo（5 kg）が垂直跳躍敏捷性で従来最良ロボットを 22 % 上回り、MIT Mini Cheetah（9 kg）がバックフリップ、Ascento（10.4 kg）が 0.4 m 跳躍を達成しており、本機と同スケールでの実績がある。
- 跳躍性能を左右するのは**アクチュエータのトルク-速度包絡線（ピークパワー）**であり、8 kg・40 cm 級では屈み開始時の 14 Nm 級トルクと離地時の 200〜350 rpm（膝並列駆動時）を両方覆う必要がある。低減速比（6:1〜9:1）の準直接駆動（QDD）ブラシレスアクチュエータが必須で、11〜22 Nm 級が適合域となる。高減速比のロボットアーム用統合アクチュエータは速度不足、9 Nm 以下の小型 QDD はトルク不足となる。
- **脚運びのみによる自機高さ級（脚長比 1.0）の静的踏破は現行技術の最高水準を超える**ため、第一の踏破手段とするのは困難と判断する。脚長の 50〜60 % 級の段差を静的に、それ以上を跳躍で踏破する運用分担を要求仕様に反映する。
- 車輪脚ハイブリッド（脚先車輪による高速走行）は Ascento・TITA・Diablo 等で実証済みであり、小型化しても成立する。
- アクチュエータの本線候補は Steadywin GIM8108-8（A-4）と GIM6010-8（A-2）とし、P0 関節単体評価の実測包絡線と臀部収納検討で確定する（[03_hardware_concept.md](03_hardware_concept.md)）。
- 「関節等を除き見た目ほぼタチコマ」の制約は**条件付きで併用可能**と判断する。条件はスケールの 40〜50 cm 級への固定・膝リンク駆動による臀部アクチュエータ集約・骨格先行の協調設計であり、重心上昇 10〜13 % 減の質量コストを引く（[05_appearance_fidelity.md](05_appearance_fidelity.md)）。膝リンク駆動は跳躍の必要角速度を半減させる点で性能上も有利に働く。

## MIL 現状サマリ

フレーム部の平面縮約 MIL で、床走行から 0.40 m 段差への跳躍・着地までをセンサ推定状態のみで成功させた。ノイズシード 1〜5 で 5/5 成功、最小脚先クリアランス 0.051 m、段差側壁接触力 0.0 N、脚対ピークパワー 505〜509 W。Simulink ハーネスとスクリプト MIL の seed 1 比較では状態・入力の最大差が 0 であり、以後のモデル更新に使う回帰基準を確立した。次段階は [07_mil_step_jump_next_steps.md](07_mil_step_jump_next_steps.md) に整理する。

## 参照リポジトリ

本計画のドキュメント形式は [nenecchiCV/ball-balancing-omni-rover](https://github.com/nenecchiCV/ball-balancing-omni-rover) に準拠する。日本語・positive-first の記述、ID 付き要求管理、状態テーブル、根拠の明示を共通ルールとする。
