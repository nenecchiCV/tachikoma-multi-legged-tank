# Stage 3 S3 進捗メモ（作業中）

## 実装済み
- `tachikomaControllerParams` を整理し、`multibody_baseline`（対症療法OFF）と `multibody_wip`（従来WIP保存）を分離。`triggerDist` 重複は解消。
- 実験用 override store `tachikomaControllerParamOverrides.m` と variant selector `tachikomaMultibodyControllerVariant.m` を追加。`slMultibodyControllerVector` は selector 経由。
- `evaluate_multibody_phase_metrics.m` を追加。可変ステップ plant log と固定レート controller/estimator log を時間補間で揃え、DRIVE/CROUCH/BOOST/FLIGHT/LAND/FINISH/FAULT、前後脚離地時刻差、liftoff vx/vz/theta/omega、clearance、wall force、landing state を自動記録。`run_tachikoma_multibody_closed_loop` が `result.phaseMetrics` を返し BOOST-exit omega を表示。
- `run_multibody_param_case.m` / `multibody_param_summary_table.m` で並列 parameter sweep 可能。
- 制御追加: `wheelStaticFF`、BOOST 伸長同期 `boostLenSyncKp/Kd`、前後独立 foot-back `jumpFootBackFront/Rear`、BOOST 水平脚力による角運動量 feedback `boostFront/RearSwingOmegaK`、`drivePitchTarget`（ただし非ゼロ target は不安定で不採用方向）。

## 重要な実験知見（seed 1）
- baseline: liftoff 付近 vx 約0.2, vz 約2.5, theta 約0.45, omega 約-3.8。DRIVEはCROUCHへ到達するが姿勢が大きく偏る。
- `jumpFootBack` を後ろへ増やすと vx は大きく改善するが、後脚のモーメントアーム増大で負角運動量が悪化。
- `wheelPitchMomentFF=1.2` は駆動時ピッチ偏りを大きく改善し、liftoff theta を約0.1まで低下、vx/vz/clearanceを改善。必須級の知見。
- BOOST 水平脚力 feedback（正の `boostRearSwingOmegaK`、場合により負の front gain）は角運動量を改善できるが、並進速度・壁接触と強く結合。
- MATLAB/Simulink はモデル/関数を一度開くと編集済み .m を cache することがある。パラメータ sweep 前に pool 再启动または `close_system; clear functions` が必要。並列 worker 起動後に controller を編集した結果は信用しない。
- seed 1 sequential で一度 FINISH 到達を確認したパラメータ（`ov17`）:
  `vLiftTarget=4.37, boostAzMax=109, boostLenSyncKp=808, boostLenSyncKd=162, jumpFootBackFront=-0.073, jumpFootBackRear=-0.108, boostMaxImbalance=0.8, boostPitchKp=0, boostPitchKd=0, boostRearSwingOmegaK=201, boostFrontSwingOmegaK=-167, jumpWheelForceMax=37, crouchPitchTarget=-0.13, wheelPitchMomentFF=1.2`
  結果: modeEnd=6 FINISH, liftoff vx1.17 vz3.38 theta0.07 omega+1.51, crossing clearance 0.054, window clearance -0.013, wallPeak 205.6, landing t5.00 theta-0.19 omega+0.19。つまり FINISH するが side-wall contact があり G2 絶対基準未達。
- wall peak は t4.628、front foot x2.970 z0.326（bottom は段差上面より -0.104 m）で発生。わずかに早く横方向へ入りすぎている。vx低下・vz上昇・脚引き込み/足先 swing timing の改善が必要。
- `wheelPeakX` は段差上面での摩擦まで混ざる可能性があり、G2 判定には crossing window 中の側壁法線だけへ位相限定する必要がある。

## 直近の課題
1. ov17 を中心に、vxを1.0〜1.1へわずかに下げ、vzを3.4〜3.6へ上げ、window clearance>=0.051 かつ wall≈0 で FINISH を seed1で再現。
2. その後 seed1〜5。角速度/姿勢の seed頑健性が未検証。
3. S3-0 parameter inventory doc、S3-1 ballistic spec、S3-2 constrained MIL baseline は未実装。takeoff/landing bench関数も未実装。
4. 統合評価は wall を位相限定した指標へ修正する。

## 2026-12-11 統合シード検証メモ（wall 対策途中）

### seed 1 での絶対基準相当

`ov_ff175` 系へ、flight 開始時の足先目標を boost 時の後方位置から連続的に 0 へ戻す平滑化と、`landPitchKd=4` を組み合わせた条件で、seed 1 は次を確認した。

- FINISH 到達
- first-center crossing clearance 0.060 m
- flight 中 wall force 0 N
- liftoff vx 1.20 m/s, vz 3.65 m/s, theta 0.10 rad, omega -0.52 rad/s

### triggerDist = 0.40 m の効果

同条件で `triggerDist` を 0.35 m から 0.40 m へ増やすと、seed 1 は clearance 0.073 m・wall 0 N・FINISH を維持した。seed 1〜5 の初回結果では seed 1〜3・5 について flight 中 wall force が 0 N となり、seed 3 の wall 接触は除去できた。seed 4 のみ riser へ強く接触する。

| seed | mode | liftoff x | vx | vz | theta | omega | clearance | wall flight | 結果 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 1 | FINISH | 2.639 | 1.20 | 3.66 | 0.10 | -0.63 | 0.073 | 0.0 | 絶対基準相当 |
| 2 | LAND | 2.641 | 1.10 | 3.50 | 0.12 | -2.21 | 0.017 | 0.0 | 着地姿勢不足 |
| 3 | LAND | 2.648 | 1.26 | 3.34 | 0.09 | +1.35 | 0.099 | 0.0 | 着地姿勢不足 |
| 4 | FAULT | 2.675 | 0.98 | 2.76 | -0.01 | -2.24 | 0.017 | 455.6 | 上昇不足・wall |
| 5 | FINISH | 2.640 | 1.12 | 3.54 | 0.11 | -1.57 | 0.049 | 0.0 | clearance 2 mm 不足 |

### seed 4 の観察

seed 4 は crouch 終了時点で前脚長が後脚長より短く、boost 初期の伸展位相が seed 1 と逆になる。sync 制御は速度差へ反応して後脚へ大きく力を配分するが、後脚は既に伸展端へ近く、垂直速度 2.8 m/s 程度しか得られない。したがって wall 接触の主因は trigger 距離だけでなく、crouch 終了時の前後脚伸展位相と roll/pitch 状態のばらつきである。

### gyro filter 試行

`est.omega` の一次遅れを 10 ms から 4 ms へ短縮すると、seed 4 は一度 FINISH へ届いたが、seed 1/2/5 では負角速度が増幅して着地失敗となった。水平脚力 feedback を半減すると clearance は 0.17〜0.20 m と大きくなる一方、flight 中の負回転を止められず全 seed で転倒した。10 ms へ戻して本線とする。角速度 feedback は遅れ補償だけでなく、flight 中の脚運動と強く結合することが分かる。

### 次の検証候補

1. `boostPitchKd` 負値（伸展終了タイミングを変える非線形効果）と half swing feedback、`triggerDist=0.40` の組合せ。
2. 前後 foot-back 量の同期（front/rear をほぼ同一にし、crouch 終了時の伸展位相差を減らす）。
3. LAND の pitch target を微小正値へ変更し、mode LAND 止まりの negative pitch drift を抑える。

---

## 2026-12-11 18:40 シャットダウン前メモ

### 現在地

`ov_hb_tr525.mat` が現時点の最良候補である。これは `ov_landaz16` 系へ次を重ねたものである。

- `boostLenSyncKp=1200`, `boostLenSyncKd=240`
- boost 水平脚力ゲインを従来値の 1.1 倍: `boostFrontSwingOmegaK=-96.25`, `boostRearSwingOmegaK=110.55`, `boostRearSwingFF=-110`
- `triggerDist=0.525`
- 共通部分: `azMaxLand=16`, `boostAzMax=109`, `boostPitchKd=-15`, `crouchPitchTarget=-0.13`, `flightRetractLen=0.20`, `flightRetractTime=0.20`, `flightExtendEndTime=0.44`, `flightFootForwardRear=0.17`, `flightFront/RearSwingOmegaK=-5`, `jumpFootBackFront=-0.073`, `jumpFootBackRear=-0.095`, `jumpWheelForceMax=37`, `landPitchKp=20`, `landPitchKd=6`, `singleRearKp=4`, `singleRearKd=1`, `vLand=0`, `vLiftTarget=4.37`, `wheelPitchMomentFF=1.2`

seed 4 はこの条件で初めて G2 絶対基準相当を通過した。

| seed | fin | mode | clrF | clrR | wall flight | abs | liftoff vx/vz/omega | landing theta/omega |
|---:|---:|---:|---:|---:|---:|---:|---|---|
| 1 | 0 | 7 | 0.201 | NaN | 0 | 0 | 1.14 / 3.67 / -1.33 | -0.54 / -0.51 |
| 2 | 0 | 7 | 0.198 | 0.001 | 0 | 0 | 1.05 / 3.67 / -1.24 | -0.49 / -0.37 |
| 3 | 0 | 7 | 0.202 | 0.179 | 0 | 0 | 1.29 / 3.74 / -0.55 | -0.49 / -0.44 |
| 4 | 1 | 6 | 0.072 | 0.099 | 0 | 1 | 1.51 / 2.96 / +0.39 | -0.18 / -0.23 |
| 5 | 0 | 7 | 0.186 | NaN | 0 | 0 | 1.10 / 3.67 / -1.38 | -0.54 / -0.59 |

### 主要な解釈

1. seeds 1/2/3/5 は高 vz（3.67〜3.74）・長滞空時間（約0.5 s）で揃って nose-down 側へ発展し、front-first 着地後に負方向へ転倒する。seed 4 は vx が高く vz が低いため短滞空（約0.38 s）となり、姿勢が浅いうちに upper step へ着地して成功する。問題は seed 4 単独ではなく「長滞空 flight の姿勢遷移と front-first 着地」へ変わった。
2. `full_ht525_s1.mat` の観察では、flight 中に theta が +0.04 から -0.53 へ単調低下する。front 接触後 `pf=168 N`（`azMaxLand=16` 相当）に張り付くが、omega は一旦 -0.17 まで戻った後 -1.9 へ再悪化し、pitch 制限で FAULT になる。
3. 同 trace では着地直前に truth z 0.85 に対し est z 0.62、truth x 3.07 に対し est x 2.80 だった。高さ誤差は contact constraint 以前に flight 中の IMU 積分誤差として蓄積している。車輪 odometry は脚 articulation を含み、x/vx も低位になりやすい。
4. 着地時 terrain 判定は絶対 x ではなく、`stepDist + stepSensorX - footRelX` で脚先と段差を相対比較する方がよい。この方針を `updateFrameEstimator.m` へ入れた。あわせて `stepDist` の負側 clamp を外した。ただし直近 `relfix1/relfix4` の compact metrics は従来結果と完全一致であり、現状の失敗分岐へは効いていない。実装意図と効果を次回検証すること。
5. 車輪 odometry articulation 補正は依然未採用。実験版は `tmp/updateFrameEstimatorGatedExact.m` に保存してある。これを適用すると trigger/crouch/boost が大きく変わり、`ex_v00_s1/s4` では vz が低下して wall 接触したため、現行 best には入っていない。
6. flight 水平脚力 omega feedback は符号・ゲインを変えても landing omega を直接はあまり変えなかった。むしろ脚 schedule・boost 同期・垂直/水平速度の滞空時間差が dominant に見える。

### 次回の最優先手順

1. まず `git diff` で `updateFrameEstimator.m`, `slPlanarMultibodyMeasurementVector.m`, `updateFrameController.m`, `tachikomaControllerParams.m` の現状態を確認する。今回のセッション末尾には検証途中の estimator/controller 変更が複数入っている。
2. `ht525` seed 1 full trace をさらに詳しく見て、front-first 着地で負角速度へ戻る原因を (a) 垂直力不足、(b) front wheel slip/rolling resistance、(c) z 推定誤差による過剰/不足力、(d) relX landing blend の4つへ分ける。
3. 既に作ってある未実行候補: `ov_ht_sync1000.mat`, `ov_ht_rff20.mat`, `ov_ht_az24.mat`, `ov_ht_abs25.mat`, `ov_ht_bs140.mat`, `ov_ht_e36/e40/e48.mat`。seed 1/4 だけ先に比較し、seed 4 の abs=1 を壊さないことを確認する。
4. 有望なら seed 1/4 の両方を通る条件で seeds 2/3/5 を並列評価する。
5. 長期的には、flight leg schedule を固定時間ではなく、step までの相対距離・推定滞空時間に適応させることを検討する。長滞空 seeds と短滞空 seed 4 の分裂が大きいため。

### 実行環境メモ

- `tachikoma_multibody_closed_loop.slx` 内の planar multibody plant Model block は Normal mode へ保存した。それでも Home license では Model block accelerator warning が出るが、多くの場合実行は継続する。
- 8並列では .mat 出力が遅れて見えることがある。プロセスが消えた直後でも数秒待って再確認すること。
- MATLAB プロセスはシミュレーション完了済み。シャットダウン前に大きな batch は残っていない。

---

## 2026-12-11 最終結果

production variant `multibody` は override なしで seed 1〜5 すべて G2 絶対基準を通過した。最終判定表・制約付き MIL・フェーズ別ベンチ・回帰テストは [12_stage3_g2_evaluation.md](12_stage3_g2_evaluation.md) に集約した。

| seed | modeEnd | clearance front/rear [m] | flight wall X [N] | 判定 |
|---:|:---:|---|---:|:---:|
| 1 | 6 | 0.211 / 0.199 | 0 | 合格 |
| 2 | 6 | 0.208 / 0.119 | 0 | 合格 |
| 3 | 6 | 0.203 / 0.237 | 0 | 合格 |
| 4 | 6 | 0.088 / 0.128 | 0 | 合格 |
| 5 | 6 | 0.210 / 0.168 | 0 | 合格 |

最終的に効いた設計は次の組合せだった。

1. `triggerDist=0.50` と伸展同期 `boostLenSyncKp/Kd=1000/200` により、低速 seed の後脚 crossing を上昇側へ残す。
2. 後脚 flight forward target を 0.20 m とし、seed 2 の rear clearance を確保する。
3. 前輪単独接地 backoff の rate 項を nose-up 姿勢付近だけへ限定し、seed 4 の nose-up 転倒を抑えつつ、低速 seed の nose-down 回復を阻害しない。
4. landing 専用 `landPitchKp/Kd=20/6`・`azMaxLand=16`・`vLand=0` で着地後の pitch 復帰と traction 外乱抑制を両立する。
5. 着地ベンチでは、理想化した真値 estimator ではなく production の実フィルタ状態を初期値へ使う必要があった。zero-error 初期化は flight/landing の脚力配分を変え、再現性のない転倒を生じた。

剛体弾道中央仕様は診断基準として有効だが、Multibody の最終成功は脚リンクとの角運動量交換を含む vz-rich/speed-rich の 2 枝へ分かれた。この扱いは [10_stage3_takeoff_ballistic_spec.md](10_stage3_takeoff_ballistic_spec.md) に記録した。

---

## 2026-12-11 22:10 シャットダウン前メモ（PR / Explorer 動画）

### Git 状態

- Stage 3 本体・検証・レポートは commit 済みで、branch `feat/stage3-multibody-g2-issue-10` は `origin` と同期している（`ahead/behind=0/0`）。
- 最新 commit は `66e91f7 docs: Stage 3 G2 判定レポートと検証証跡を追加 #10 #11`。
- PR はまだ作成していない。
- 未追跡ファイル `matlab_ws/evaluation/export_multibody_explorer_video.m` は Explorer 動画 export 自動化のドラフトであり、まだ end-to-end 検証していない。静的解析は 0 件だが、内部 callback 方式だけでは view 設定できないことが判明しているため、そのまま成果物扱いしないこと。

### Multibody Explorer 動画の未完了状態

- production harness は Model reference を使うため、そのままでは Multibody Explorer 可視化できない。`tmp/tachikoma_multibody_visualization.slx` は plant reference を subsystem へ展開した可視化専用コピーで、seed 4・tEnd 5.5 s の simulation 完了済みだった。
- 既定の Z-up では平面 x-y モデルが edge-on になり、最初の MP4 は実質使えない。GUI 上で Y-up / Front / Fit を選択すると、段差と機体を側面から正しく表示できることを確認した。
- ただし `simmechanics.sli.internal.explorer.MechanicsExplorerContext()` に `ModelName` を設定しても `ExplorerId` が空のため、`setViewConvention` は “Multibody Explorer is not open” を返す。内部 callback を再現する方式は現状不完全である。
- GUI で Save を押した後に取得した Explorer 設定 XML は `tmp/me_settings.txt` に保存した。先頭は `<ExplorerConfiguration><canonicalview>planar_xy</canonicalview>...` で、camera は `Position/Center/Up/XLim/YLim` を持つ単純 XML である。jump 領域へ寄せた編集案は `tmp/me_settings_zoom.xml`（center x=3.0,y=0.35, XLim=1.6, YLim=0.9）。
- 次回はこの XML を `set_param(mdl,'InternalSimMechanicsExplorerSettings',...)` で開放前に適用するか、開放後に適用して Explorer の Restore を押す方式を優先すること。内部 callback の reverse engineering より確実な見通しがある。
- frame 座標軸 overlay が多く、画が混雑している。Frame toggle の GUI click は試したが、意図どおり消えているか未確認である。必要なら Frame overlay の状態を確認してから export する。
- 現時点で最終 `stage3_g2_seed4_multibody_explorer.mp4` は生成されていない。commit 済みの `docs/plan/assets/stage3_g2_seed4_replay.gif` は平面 truth replay であり、Explorer capture ではない。

### GUI automation メモ

- Python user 環境へ `pywinauto` / `pywin32` を install した。
- `tmp/send_matlab.ps1` と ad hoc Python で MATLAB / Explorer window へ入力できた。Explorer window の座標は session 依存なので、再利用時は screenshot で確認すること。
- 今回確認したクリック手順: view convention dropdown → `Y up (XY Front)` → `Front` → `Fit`。dropdown を開いた後に focus を変えると popup が閉じるため、同一 script 内で連続 click する必要がある。
- live MATLAB session の simulation 結果はシャットダウンで失われる。次回は visualization copy を再 simulation する必要がある（GUI 描画ありで数分）。

### 再開時の最短手順

1. `git status` と `git log --oneline -3` を確認する。本体は push 済みなので、残りは基本的に Explorer 動画・レポート更新・PR 作成だけである。
2. MP4 を必須化する場合は、`tmp/export_me_seed4.m` か `matlab_ws/evaluation/export_multibody_explorer_video.m` を XML settings 方式へ修正し、visualization copy を再 simulation して export する。
3. MP4 が得られたら `docs/plan/12_stage3_g2_evaluation.md` section 8 へ planar GIF と区別してリンクし、`export_multibody_explorer_video.m` を検証済みにして commit/push する。
4. 動画を割り切る場合は、planar GIF が truth replay である旨を明示したまま PR を作成できる。ただし Issue #11 の “Multibody Explorer 動画/GIF” 要件には MP4 がある方が確実である。


---

## 2026-12-12 03:55 再開後メモ（Explorer 動画）

既存 MATLAB セッションへ MATLAB MCP 経由で接続し、Multibody Explorer 動画を生成した。生成物は `docs/plan/assets/stage3_g2_seed4_multibody_explorer.mp4` で、56 frames・15 fps・3.733 s・1200x678 である。OpenCV と MATLAB `VideoReader` の両方で読み取りを確認した。

重要な technical finding は次の通りである。

1. production harness は Model reference なので Simscape 設定 component を持たない。plant reference を subsystem へ展開しただけでは `SimMechanicsOpenEditorOnUpdate` が存在しない。
2. 対策として、flatten 後に `attachConfigSetCopy` で `tachikoma_planar_multibody` の active config set をコピーし、visualization copy 側で active 化する。この後に explorer 設定 XML を適用すると、Y-up/front のカメラで Multibody Explorer を開ける。
3. `InternalSimMechanicsExplorerSettings` は XML 文字列であり、`canonicalview` を `planar_xy`、camera center を x=3.0 m/y=0.35 m、orthographic limit を x=1.6 m/y=0.9 m とした。frame overlay のない正面図が得られた。
4. `smwritevideo` の MPEG-4 write/finalize は MATLAB が idle へ戻った後に進行する。同じ MATLAB 実行内で `pause`・`drawnow`・`uiwait` による blocking wait をしても finalize は進まず、timeout 直後にファイルが完成する。したがって export 関数は write 開始後に返り、root application data で参照保持した timer が `VideoReader` で duration/frame count を確認する設計とした。
5. 上記を `matlab_ws/evaluation/export_multibody_explorer_video.m` へ整理した。最終版は短時間 case（tEnd=0.2 s）で end-to-end に検証し、3 frames の MPEG-4 が生成され、completion timer が正常終了後に cleanup されることを確認した。正式 artifact は同じ flatten/simulation/smwritevideo 手順の 5.5 s case から生成した 56 frames の MP4 である。
