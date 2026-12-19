# Stage 6 跳躍頑健化（Issue #48）作業記録

## 状態

| 項目 | 値 |
|---|---|
| ステータス | 作業中。質量 ×0.9・摩擦 ×2.0 は改善済み、摩擦 ×0.5 と質量 ×1.1 が未解決 |
| 対象 Issue | #48「[1-7] 0.40 m 段差跳躍の頑健化」（Epic #36 Stage 1） |
| 対象モデル | `matlab_ws/simulink/tachikoma_3d_mb_closed_loop.slx` |
| 正本制御パラメータ | `tachikomaController4LegParams('multibody')` |
| 検証種別 | MIL シナリオ検証。実機適合の証明ではない |

## 1. 目的と受入条件

Stage 6（[17_stage6_scenario_verification.md](17_stage6_scenario_verification.md)）で特定された跳躍のロバスト性弱点を、モデルベース制御の改善で解消する。受入条件は次のとおりである。

- ノイズシード 1〜20 の厳密跳躍成功率が Stage 6 基線 12/20 を上回ること
- 質量 ±10 %（×0.9・×1.1）が Stage 6 基線（×0.9 で 0/5）から改善すること
- アクチュエータ摩擦 ×0.5・×2.0 が Stage 6 基線（いずれも 0/5）から改善すること
- 回帰としてシード 1〜5 の FINISH を維持すること
- モデルベース制御のみで達成すること

## 2. 実装した改善

### 2.1 シナリオ制御ベクトルの拡張と伝搬欠陥の修正

制御パラメータのシナリオベクトルを 80 → 101 要素へ拡張した。過程で `boostRearSwingFF`・boost 系スイングゲイン・飛翔/着地パラメータがベクトルへ載っておらず、override が Simulink へ伝わらない欠陥を修正した。これより前の「無効果」だった ablation 結果は伝搬欠陥の artifact であり、本記録ではそれらを根拠に使わない。変更対象は `packScenarioControllerVector.m`・`applyScenarioControllerVector.m`・`slController4LegVector.m`（入力度 241）・`tachikomaScenarioDefaults.m` で、モデル再ビルド後のベクトル幅整合は検証済みである。

### 2.2 非対称デッドゾーン付き質量補償

`controllerMassScale` による連続デッドゾーン補償を `stanceLegForces`・`boostLegForces` の両方へ適用した。|偏差| ≤ 0.05 で補償なし、それを超えた分だけゲイン比例、クランプ [0.80, 1.20]。軽量方向（質量 < 公称）と重量方向で独立ゲインを持ち、production は軽量 1.0/1.0（鉛直力/ピッチ）・**重量 0.0/0.0（現状は無効化）**・デッドバンド 0.05 である。

### 2.3 車輪摩擦のオンライン推定と適応

走行巡航中の車輪力と加速度収支から摩擦スケールを推定し、駆動フィードフォワードと接地ピッチモーメント補償へ適用する。加速中は基準加速度による慣性力を差し引く補正を入れ、推定開始を tMode 0.5 s へ前倒しした。推定ゲートは速度誤差 0.25 m/s 未満・車速 0.5 m/s 超、低域通過時定数 0.15 s、クランプ [0.40, 2.50]。適用はデッドバンド 0.05 のスムースステップで、公称近傍では不活性となる。

推定精度は良好で、跳躍トリガ時点の推定スケールは公称 1.00・×0.5 で 0.50・×2.0 で 2.04 だった。質量推定も独立に正しく、×1.1 で 1.084・公称/摩擦条件で約 1.0 へ収束する（摩擦との混同はない）。

## 3. 測定結果

### 3.1 現行 production（適応有効）の局所評価

| 条件 | 結果 | 備考 |
|---|---|---|
| 公称シード 1〜3 | **3/3 成功** | clearance 0.025〜0.069 m、着地後 roll 1° 未満 |
| 質量 ×0.9 シード 1〜2 | **2/2 成功** | Stage 6 は 0/5。大幅改善 |
| 摩擦 ×2.0 シード 1 | **成功** | Stage 6 は 0/5。適応の効果 |
| 摩擦 ×0.5 シード 1〜3 | **0/3** | 系統的な離地垂直速度不足（後述） |
| 質量 ×1.1 シード 2 | 失敗 | liftoff vz 2.21 m/s と大幅不足。重量方向補償が無効のため |

証跡は [stage6_issue48_friction_earlyadapt_local.csv](assets/stage6_issue48_friction_earlyadapt_local.csv) などで、時系列メトリクスは [stage6_issue48_friction_adaptation_session.mat](assets/stage6_issue48_friction_adaptation_session.mat) に保存した。

### 3.2 摩擦 ×0.5 の系統的失敗

×0.5 では全シードで liftoff vz が 2.64〜2.69 m/s に留まり（公称は 2.83〜2.94）、前脚クリアランスが 0〜3 mm と公称の 25〜56 mm を大きく下回る。ノイズではなく系統的な不足である。離地時のピッチレートが −1.6〜−2.1 rad/s（ノーズダウン）へ跳ねることが直接的な特徴で、回転へエネルギを奪われ脚力方向も前へ倒れる。

### 3.3 機構切り分け実験（×0.5・シード 1）

| 実験 | 結果 | 解釈 |
|---|---|---|
| `jumpWheelForceMax` 半減/ゼロ | 出力が完全一致/悪化。ω は −2.1 のまま | ブースト中の車輪牽引はノーズダウンの原因ではない。公称は車輪力なしでも成功（clearance 0.010） |
| `boostPitchKd` 2 倍 | ほぼ不変（ω −1.93） | 脚力ピッチフィードバックでは抑えられない |
| `boostRearSwingFF` 半減 | ω が +1.86 へ反転・vz 3.45 へ急増するが vx 1.25 へ崩壊し失敗 | 水平スイング FF が回転の支配要因。ただし −95/−80 でも同じ崩壊になり非線形の崖がある |
| `vLiftTarget` 増加 | 出力完全一致 | ブーストは飽和しており速度目標は効かない |
| `boostAzMax` 140/160 | **離地問題が解消**（ω ≈ 0、clearance 0.07〜0.11 m）するが着地で転倒 | 垂直推力不足が根本原因。ただしエネルギ過剰で着地が破綻 |
| `boostAzMax` 115 | liftoff vz 3.02・ω −0.68・clearanceF 0.082・FINISH 到達・roll 3.5°。**wallX 22.6 N のみで失敗** | 成功寸前。あとわずかな縁接触対策で成功圏 |

証跡は [stage6_issue48_af050_mechanism_local.csv](assets/stage6_issue48_af050_mechanism_local.csv)・[stage6_issue48_af050_azsweep_local.csv](assets/stage6_issue48_af050_azsweep_local.csv)・[stage6_issue48_af050_azsweep2_local.csv](assets/stage6_issue48_af050_azsweep2_local.csv)・[stage6_issue48_wheelboost_zero_local.csv](assets/stage6_issue48_wheelboost_zero_local.csv)・[stage6_issue48_af050_rswsweep_local.csv](assets/stage6_issue48_af050_rswsweep_local.csv) に保存した。

### 3.4 知見の整理

- 摩擦推定は正しく収束しており、×0.5 の失敗は推定問題ではなく補償経路の問題である。
- ×0.5 では脚アクチュエータ損失も半減するため、同じ力指令への応答が速く強くなる。ブーストが短く violent になり、回転が発達する前にフィードバックが間に合わない。
- `boostAzMax` 109 は公称摩擦のアクチュエータ包絡に合わせたキャップであり、低摩擦では包絡が実質拡大する。推定スケールに応じてキャップを適応させる方向は物理的に正当で、115 付近で成功寸前まで到達した。
- az125 以上では着地エネルギ過剰で転倒するため、キャップ適応は狭い窓（概ね 110〜120）に収める必要がある。着地吸収系の余裕も同時に見る必要がある。

## 4. 実験上の注意

`stage6_issue48_seedspread_local.csv` の `afric050-s2/s3` 行は、ケース構成の列取り違いにより実際には**質量 ×0.5**（摩擦は公称）の結果である。摩擦 ×0.5 の正しいシード 2/3 は [stage6_issue48_af050_corrected_local.csv](assets/stage6_issue48_af050_corrected_local.csv) を参照。質量 ×0.5 という極端条件でも 1/2 が縁接触のみの marginal 失敗だったことは、軽量方向補償の別証拠として利用できる。

## 5. 未解決課題と次の手順

1. **摩擦 ×0.5**: `boostAzMax` を摩擦推定スケールで適応させる整形（例: スケール 0.5 で 115 程度へ）を実装し、縁接触の残差を詰める。az115 は wallX 22.6 N のみの失敗で、トリガ位置・前進速度・飛翔脚先タイミングの微調整が候補。公称（az109 相当）と ×2.0 の回帰確認が必須。
2. **質量 ×1.1**: 重量方向補償ゲイン（現状 0.0/0.0）の有効化が未検証のレバー。質量推定は 1.084 と正しく収束するため、補償を有効化すれば liftoff vz 2.21 の不足を改善できる可能性がある。ただしアクチュエータ出力上限との兼ね合いを確認する。
3. **ノイズシード 1〜20 の検証**: ユーザー承認後に実施する（広域 sweep は事前確認済みのものだけに限定する）。
4. **回帰シード 1〜5 FINISH** と `tachikomaJumpRobustnessTest` の再確認。

## 6. 制約メモ

- parsim の広域 sweep はユーザー指示により保留。1 バッチ 2〜8 ケースの targeted 評価に限定する（3 ケースで約 120 s）。
- MATLAB 実行はすべて MATLAB MCP サーバ経由（AGENTS.md 準拠）。
