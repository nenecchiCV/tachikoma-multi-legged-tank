# タチコマ型多脚戦車 開発計画

## 状態

| 項目 | 値 |
|---|---|
| ステータス | 調査完了・G2/G3 シミュレーション検証済み・Stage 6 3D シナリオ検証完了 |
| 最終更新日 | 2026-12-18 |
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
| [15_stage5_g3_evaluation.md](15_stage5_g3_evaluation.md) | G3 判定レポート。4脚3D 閉ループ seed 1〜5・roll/yaw 許容・平面比較・アクチュエータ包絡線評価 |
| [16_walking_driving_mode_plan.md](16_walking_driving_mode_plan.md) | 歩行モード・走行モード実現計画（Epic #35）。Epic #22 完了時点のレビュー所見を反映。指定姿勢での crawl/trot 歩行、脚で車両特性を変える走行、跳躍の汎用化。タスクごとのモデルベース/RL 比較と採用理由 |
| [17_stage6_scenario_verification.md](17_stage6_scenario_verification.md) | Stage 6 3D シナリオ検証レポート。走行マトリクス（平地 2 m/s・10° 登坂・4WD/後2WD 比較）・非対称/外乱の成否境界・パラメータ掃引・車輪駆動系再仕様・後続 Epic への引き継ぎ |
| [18_stage6_issue48_jump_robustness.md](18_stage6_issue48_jump_robustness.md) | Issue #48 跳躍頑健化の作業記録。質量/摩擦のオンライン推定・適応補償の実装と局所評価、摩擦 ×0.5 の機構切り分け、boostAzMax 適応の成功寸前結果と残課題 |
| [19_stage3_issue53_walking_evaluation.md](19_stage3_issue53_walking_evaluation.md) | Issue #53 歩行統合 GA1・GA2 評価レポート。歩行統合スタック（プランナ・力配分 QP・車輪ロック）の構築、GA1 合格 15/15、GA2 検証マトリクス（0/20）と、保存ログの再解析に基づく原因分析（起動ゲート・床幅・評価器・停止処理・スイング着地不足） |

## 調査結論サマリ

- 自機高さ級の段差踏破は、**跳躍を主経路とすれば実現可能**と判断する。Stanford Doggo（5 kg）が垂直跳躍敏捷性で従来最良ロボットを 22 % 上回り、MIT Mini Cheetah（9 kg）がバックフリップ、Ascento（10.4 kg）が 0.4 m 跳躍を達成しており、本機と同スケールでの実績がある。
- 跳躍性能を左右するのは**アクチュエータのトルク-速度包絡線（ピークパワー）**であり、8 kg・40 cm 級では屈み開始時の 14 Nm 級トルクと離地時の 200〜350 rpm（膝並列駆動時）を両方覆う必要がある。低減速比（6:1〜9:1）の準直接駆動（QDD）ブラシレスアクチュエータが必須で、11〜22 Nm 級が適合域となる。高減速比のロボットアーム用統合アクチュエータは速度不足、9 Nm 以下の小型 QDD はトルク不足となる。
- **脚運びのみによる自機高さ級（脚長比 1.0）の静的踏破は現行技術の最高水準を超える**ため、第一の踏破手段とするのは困難と判断する。脚長の 50〜60 % 級の段差を静的に、それ以上を跳躍で踏破する運用分担を要求仕様に反映する。
- 車輪脚ハイブリッド（脚先車輪による高速走行）は Ascento・TITA・Diablo 等で実証済みであり、小型化しても成立する。
- アクチュエータの本線候補は Steadywin GIM8108-8（A-4）と GIM6010-8（A-2）とし、P0 関節単体評価の実測包絡線と臀部収納検討で確定する（[03_hardware_concept.md](03_hardware_concept.md)）。
- 「関節等を除き見た目ほぼタチコマ」の制約は**条件付きで併用可能**と判断する。条件はスケールの 40〜50 cm 級への固定・膝リンク駆動による臀部アクチュエータ集約・骨格先行の協調設計であり、重心上昇 10〜13 % 減の質量コストを引く（[05_appearance_fidelity.md](05_appearance_fidelity.md)）。膝リンク駆動は跳躍の必要角速度を半減させる点で性能上も有利に働く。

## MIL 現状サマリ

4脚 3D Multibody 閉ループで、床走行から 0.40 m 段差への跳躍・着地までをセンサ推定状態のみで成功させた。ノイズシード 1〜5 で 5/5 FINISH、最小脚先クリアランス 0.0168 m、段差側壁水平接触力 0.0 N、着地後 roll/yaw は最大 1.55 deg/3.13 deg で、G3 を合格と判定した。証跡は [15_stage5_g3_evaluation.md](15_stage5_g3_evaluation.md) に整理する。

Stage 6 では同じプラントで走行・外乱・パラメータ掃引を検証した。平地 2 m/s 級走行は 4WD で 5/5（巡航ピッチ 0.63 deg 以下）、10° 登坂は 1 m/s 級で 5/5、後 2WD は機構的ウィリー境界により不適合と判定した。跳躍のノイズシード 1〜20 厳密成功率は 12/20 で、段差縁接触が主失敗である。非対称条件の成否境界（斜め 5〜10°・重心偏り 5〜10 mm・横押し 1〜2 N）とパラメータ弱点（質量不一致・アクチュエータ摩擦・A-2 不適合）を定量化し、Monte Carlo・歩行・SIL・実機 Epic への引き継ぎ項目を [17_stage6_scenario_verification.md](17_stage6_scenario_verification.md) に整理した。

先行する平面縮約 MIL と平面 Multibody でも同じ 0.40 m 段差を検証済みである。平面 Multibody は seed 1〜5 で 5/5 成功・最小クリアランス 0.088 m・側壁接触力 0.0 N で G2 を合格とした（[12_stage3_g2_evaluation.md](12_stage3_g2_evaluation.md)）。3D 化に伴う車輪摩擦総量・実モーメントアーム・非対称接地の差は G3 レポートで比較する。

## 参照リポジトリ

本計画のドキュメント形式は [nenecchiCV/ball-balancing-omni-rover](https://github.com/nenecchiCV/ball-balancing-omni-rover) に準拠する。日本語・positive-first の記述、ID 付き要求管理、状態テーブル、根拠の明示を共通ルールとする。
