# 歩行 RL 観測・行動インタフェース仕様

issue #52 の sim-to-sim ゲートに必要な観測・行動インタフェースを定義する。Isaac Lab で学習したポリシーが Simscape MIL 上で同一の入出力で動作するための契約。

## 観測ベクトル（45 次元）

ポリシー入力は 45 次元の実数ベクトル。構成は Isaac Lab の standing task と同一で、以下の順序で連結する。

| 区間 | 次元 | 観測項 | 内容 | 取得源 |
|------|------|--------|------|--------|
| 1–3 | 3 | baseLinVelBody | 機体並進速度（機体フレーム） | 推定器出力の速度を推定姿勢で機体フレームに変換 |
| 4–6 | 3 | baseAngVelBody | 機体角速度（機体フレーム） | IMU ジャイロ（推定器インタフェース経由） |
| 7–9 | 3 | projectedGravity | 重力単位ベクトルの機体フレーム射影 | 推定姿勢から `R^T * [0;0;-1]` で計算 |
| 10–21 | 12 | jointPosRel | 関節角度のデフォルト姿勢からの偏差 | エンコーダ値 − デフォルト関節角度 |
| 22–33 | 12 | jointVelRel | 関節角速度 | エンコーダ速度 |
| 34–45 | 12 | lastAction | 前ステップのポリシー出力 | ポリシー内部状態 |

### 信号分離の制約

観測の全要素は推定器出力または推定器インタフェースのセンサ信号（IMU・エンコーダ・接触荷重）から構成する。プラント真値（シミュレーション内部状態）は一切使用しない。これは信号分離監査の必須条件。

## 関節順序

Isaac Lab の関節解決順序は関節タイプ優先のグループ化である：

```
[FL_roll, FR_roll, RL_roll, RR_roll,
 FL_pitch, FR_pitch, RL_pitch, RR_pitch,
 FL_knee, FR_knee, RL_knee, RR_knee]
```

脚番号は FL=1, FR=2, RL=3, RR=4。MATLAB の 4×3 行優先（脚ごとに [roll, pitch, knee]）とは異なるため、`jointOrderingIsaacLab` の置換行列で変換する。

### 膝角度の表現

- Isaac Lab の関節角度は相対角（`q_rel`、大腿基準）
- Simscape MIT モードの指令は絶対角（`q_abs`、鉛直基準）
- 変換: `q_abs = q_pitch + q_rel`
- アクションオフセットの計算には絶対角デフォルトを使用し、アクチュエータ層で変換する

## 行動ベクトル（12 次元）

ポリシー出力は 12 次元の関節位置オフセット。最終的な関節目標は：

```
target = default + action × scale
```

- `scale = 0.15` rad（学習時と同一）
- `default` はデフォルト関節角度（Isaac Lab の `use_default_offset=True` に対応）
- 行動は MIT モード形式（#43）に準拠し、安全層を通してから実行層に渡す
- ポリシーは 50 Hz、MIT モードの PD トルクは 200 Hz（Isaac Lab の物理ステップ 5 ms と同一）で更新する。Isaac 側アクチュエータモデルの更新間隔 `update_dt` は環境設定が `sim.dt` から設定する

## 安全層

ポリシー出力は以下の安全層で囲んでから実行する：

1. **関節リミットクランプ**: 股ロール ±45°・股ピッチ −75〜+45°・膝は大腿基準の屈曲角 `q_rel` の大きさで 25〜115°（前脚は負、後脚は正の向き）
2. **速度レート制限**: 関節速度の上限を超える変化を禁止
3. **姿勢監視**: 推定姿勢の roll/pitch が閾値（51.6°）を超えた場合に ESTOP
4. **ESTOP 時**: 位置目標を現在の計測関節角（関節リミット内へクランプ）に保持し、`zeroEffort` フラグで実行層に MIT モードの剛性・フィードフォワードを落とさせる。行動は関節位置目標なので、ゼロ指令は「関節角 0 rad への駆動」（膝は可動域外）となる点に注意する。ESTOP はラッチし、コントローラの再初期化まで zero effort を維持する
5. **レート制限の起点**: 前回指令を関節リミット内へクランプしてからレート制限を掛け、出力が常に関節リミット内に収まるようにする

## 推論アーキテクチャ

MLP 構成（rsl_rl の actor ネットワーク）:

```
input(45) → Linear(45,128) → ELU → Linear(128,128) → ELU → Linear(128,12) → output(12)
```

PyTorch チェックポイントから重みを JSON にエクスポートし、MATLAB で直接推論する。ONNX 変換サポートパッケージは使用しない。MATLAB と PyTorch の推論一致は数値精度レベル（誤差 < 1e-6）で検証済み。

## ドメインランダム化対応

学習時のドメインランダム化範囲は 07 W4 の掃引範囲（質量 ±10 %・摩擦・遅延・地形）に揃える：

- 質量 ±10 %（`scale_total_mass` で全リンクの質量・慣性へ環境ごとに共通の倍率 0.9–1.1 を適用し、総質量を ±10 % 変動させる）
- 接触摩擦（`randomize_rigid_body_material` を車輪ボディへ適用し、静摩擦 0.7–1.3・動摩擦 0.6–1.1。地面材質との乗算で MIL の摩擦不確かさを覆う）
- アクチュエータゲイン ±15 %（`randomize_actuator_gains` で stiffness/damping を scale 0.85–1.15。QDD アクチュエータのゲイン・遅延クラス不確かさを覆う）
- 関節初期位置 ±10 %（`reset_joints_by_scale` で 0.9–1.1 倍）
- 観測ノイズ（`AdditiveUniformNoise` で速度 ±0.05・角速度 ±0.1・関節 ±0.005 rad）

制御・計測遅延については、Simscape MIL ハーネスが推定器状態・制御器状態・トルク指令の各ユニット遅延を介した構成で応答差評価を行い、位置・関節応答が許容内に収まることを確認済みである（`output/validation/stage2_simtosim_comparison.md`）。地形ばらつきは立位スモーク課題の対象外であり、歩行課題（#48）の学習環境で高さ ±2 cm 級の地形ランダム化として扱う。

## sim-to-sim 応答差の記録

issue #52 のゲート証跡は `output/validation/` に記録する：

- `stage2_simtosim_comparison.md` / `.json` / `.png`: 同一ポリシー・同一初期状態の 5 s 立位応答差。位置 RMS・姿勢 RMS・関節 RMS・発散時間の計測値と次段階学習へのフィードバック
- `stage2_simtosim_isaac_trace.json`: Isaac Lab 側の正規化トレース（`rl_ws/scripts/isaac/eval_tachikoma_standing.py` で再現）
- `stage2_simtosim_simscape_trace.json`: Simscape MIL 側の正規化トレース（`run_tachikoma_rl_standing` で再現）

比較は `runSimToSimComparison` が行い、脚列は脚優先 12 次元・膝は絶対角・姿勢は roll/pitch/yaw の共通規約へ両側を変換してから RMS を計算する。
