# 歩行コンポーネントアーキテクチャ

Stage 2（issue #37）で実装した歩行コンポーネントの構成と相互作用を定義する。

## 全体構成

```
コマンド (vx, vy, ωz)
       │
       ▼
┌─────────────────┐     ┌──────────────────┐
│ 歩行プランナ     │────▶│ 立脚力配分 QP     │
│ (#50)           │     │ + 遊脚制御 (#51)  │
│                 │     │                  │
│ ・歩容スケジューラ│     │ ・ stance QP     │
│ ・足場選択       │     │ ・ swing Bézier  │
│ ・CoM 軌道      │     │ ・重力 FF        │
└─────────────────┘     └────────┬─────────┘
                                 │
       ┌─────────────────────────┘
       ▼
┌─────────────────┐     ┌──────────────────┐
│ 歩行推定器       │────▶│ RL ポリシー       │
│ (#49)           │     │ インタフェース    │
│                 │     │ (#52)            │
│ ・Bloesch EKF   │     │                  │
│ ・接地確率融合   │     │ ・MLP 推論       │
│ ・地形平面推定   │     │ ・安全層         │
└─────────────────┘     └──────────────────┘
```

## #50 歩行プランナ

### 歩容スケジューラ

位相ベースのコンタクトスケジュール。共有サイクル位相に脚ごとの位相オフセットを加算し、duty factor でスイング/スタンスを決定する。crawl では duty 0.90・サイクル 0.8 s で静的安定性を確保し、trot では duty 0.50・サイクル 0.4 s で動的歩行を行う。歩容ブレンドは位相連続性を保持したまま遷移する。

### 足場選択

Raibert 型の足場配置。標準位置から速度に比例した前進オフセットを加え、ハイトマップが利用可能な場合は footability を考慮して着地位置を調整する。ハイトマップなしの場合は平地仮定で動作する。

### CoM 軌道プランナ

支持多角形内の安定余裕を最大化する身体参照軌道を生成する。最小シフト射影で縮退支持多角形内に目標を設定し、準静的歩容（duty ≥ 0.75）では安定性補正を適用する。動的歩容（trot）では補正を無効化し、速度追従を優先する。

**検証済み性能**: 全指令速度範囲（vx 0.05–0.15 m/s・横移動・旋回）で支持多角形余裕が全時刻で正。ハイトフィールド・ブロック地形でもハイトマップ利用時に正余裕を維持。

## #49 歩行推定器

### Bloesch 型 EKF

IMU ストラップダウンと脚運動学を融合する誤差状態 EKF。状態は身体位置・速度・姿勢誤差小角・4 脚の足先世界座標（21 次元）。立脚足先は接触確率に応じたプロセスノイズで世界に固定され、身体姿勢の観測性を外部参照なしに確保する。

**検証済み性能**（ノイズあり歩行時）:
- 位置誤差 RMS: 0.5–2.7 mm
- 姿勢誤差 RMS: roll 0.3°・pitch 0.3°・yaw 0.01°
- 静止時誤差: sub-mm・0.05° 以下

### 接地確率融合

対数オッズ型ベイズフィルタで接触仮説を更新する。接触荷重のガウス尤度比を主チャネルとし、歩容位相に応じた事前確率で正則化する。早期接触・遅延接触のイベントを出力し、遊脚制御の着地適応に使用する。

**検証済み性能**:
- 検出精度: 98.5%
- 着地検出遅延: 5 ms（平均・最大とも）
- 離地検出遅延: 10 ms
- 誤検出: 0 件

### 地形平面推定

立脚足先の世界座標に接触確率で重み付けした最小二乗平面フィット。3 脚以上の立脚で有効。trot の対角 2 脚では平面を一意に決定できないため、レベル平面にフォールバックする。

## #51 立脚力配分 QP と遊脚制御

### 立脚力配分 QP

重心力学に基づく最適力配分。既存の active-set QP ソルバ（`tachikomaActiveSetQP`）を使用し、摩擦錐・法線力制限・転がり力制限（20 N）を制約として課す。QP が収束しない場合は制約安全なフォールバック配分を行う。

**検証済み性能**:
- 姿勢ステップ追従: roll +3°・pitch −2° で整定時間 0.03–0.11 s（制限 2.0 s）
- 高さ保持: 正確
- 最小法線力: 7.63 N
- 最大トルク: 12.54 Nm
- QP 呼出し: 0.26 ms/call

### 遊脚制御

Bézier 曲線によるスイング軌道生成。 Apex 高さ・終点精度・x 単調性を保証する。IK ラウンドトリップ精度 5.6e-17 m。

## #52 RL sim-to-sim インタフェース

PyTorch MLP 重みを JSON にエクスポートし MATLAB で直接推論する。推論一致は数値精度レベル（誤差 < 1e-6）。観測は推定器出力のみで構成し、信号分離を遵守する。安全層で関節リミット・レート制限・姿勢監視・ESTOP を実施する。

立位ポリシーの Simscape MIL 閉ループハーネス（`tachikoma_rl_closed_loop.slx`）は、3D マルチボディプラント・計測変換（センサモデル）・歩行推定器（2 kHz）・RL 立位コントローラ（ポリシー 50 Hz・PD トルク 200 Hz）をユニット遅延介在で結合した構成。5 s 立位シミュレーションで転倒なし・ESTOP なしを確認し、同一シードでビット一致の再現性を持つ。Isaac Lab との応答差は `output/validation/stage2_simtosim_comparison.md` に記録し、位置・関節は許容内・姿勢 yaw はわずかに許容超過（シード 1 で RMS 2.28°・許容 2.0°）である。シード 1〜4 の yaw RMS は 2.00〜2.28° に揃い、計測ノイズの実現値によらない系統差である。ポリシーの観測に yaw は含まれないため、方位は接触とアクチュエータの応答で決まる。次期学習へのフィードバックを記録済み。

詳細は [tachikoma-rl-observation-action-interface.md](tachikoma-rl-observation-action-interface.md) を参照。

## 信号分離

全コンポーネントで推定器出力とプラント真値の分離を遵守する。制御器・推定器のソースコードに `result.truth`・`framePlantDeriv` 等の真値参照がないことを監査で確認済み。

## ファイル構成

```
matlab_ws/
  control/walking/          # #50 プランナ + #51 実行層
    tachikomaGaitParams.m
    initGaitScheduler.m / updateGaitScheduler.m
    selectTachikomaFoothold.m
    initWalkingPlanner.m / updateWalkingPlanner.m
    projectIntoShrunkPolygon.m / supportPolygonTarget.m
    initWalkingForceController.m / updateWalkingForceController.m
    allocateWalkingStanceForces.m
    bezierSwingTrajectory.m
    simulateWalkingPlanReplay.m / simulateWalkingStanceBench.m
  estimation/walking/       # #49 推定器
    initWalkingOdometerEKF.m / updateWalkingOdometerEKF.m
    initContactProbability.m / updateContactProbability.m
    initWalkingEstimator.m / updateWalkingEstimator.m
    estimateLocalTerrainPlane.m
  rl/                       # #52 RL インタフェース
    loadStandingPolicyMLP.m / inferStandingPolicyMLP.m
    buildStandingObservation.m
    applyWalkingSafetyLayer.m
    jointOrderingIsaacLab.m
    compareSimToSimResponse.m
    initStandingRlController.m / updateStandingRlController.m
    runSimToSimComparison.m
  simulink/                 # MIL ハーネス
    build_tachikoma_rl_closed_loop.m / tachikoma_rl_closed_loop.slx
    run_tachikoma_rl_standing.m
    slPackWalkingEstimator.m / slUnpackWalkingEstimator.m / slWalkingEstimatorVector.m
    slPackStandingRlController.m / slUnpackStandingRlController.m / slStandingRlControllerVector.m
  evaluation/walking/       # ベンチ・証跡エクスポート
    simulateWalkingEstimatorBench.m / simulateWalkingContactBench.m
    simulateWalkingSwingBench.m / walkingBenchIk.m
    exportStage2WalkingEvidence.m
    generateWalkingPlanArtifacts.m
  evaluation/
    audit_rl_signal_separation.m  # RL ハーネスの信号分離監査
  tests/
    walkingPlannerTest.m          # 14 tests
    walkingForceControllerTest.m  # 13 tests
    walkingEstimatorTest.m        # 8 tests
    walkingRlInterfaceTest.m      # 14 tests
    walkingRlClosedLoopTest.m     # 4 tests(閉ループ回帰)
```
