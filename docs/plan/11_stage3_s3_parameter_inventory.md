# Stage 3 S3-0 パラメータ棚卸し

## 状態

| 項目 | 値 |
|---|---|
| ステータス | 確定版 |
| 最終更新日 | 2026-12-11 |
| 親ドキュメント | [08_stage3_g2_replan.md](08_stage3_g2_replan.md) |

## 1. variant 構成

`tachikomaControllerParams` は次の 4 系統へ整理した。

| variant | 用途 |
|---|---|
| `frame` | Stage 1 の平面縮約 MIL 向け nominal 値 |
| `multibody` | Stage 3 の正本。物理制約・baseline・Stage 3 設計値をこの順に適用する |
| `multibody_baseline` | S3-0 の reset point。物理制約のみ残し、離陸・飛行・着陸の対症療法を無効値へ戻したもの |
| `multibody_wip` | 再計画前 WIP の保存。比較専用 |

実験用 override は `tachikomaControllerParamOverrides` に分離した。これにより、掃引中だけ値を差し替え、正本 variant は `applyMultibodyStage3Design()` で一意に管理できる。

## 2. 物理制約由来

| パラメータ | baseline 値 | 分類理由 |
|---|---:|---|
| `vDrive` | 1.15 | 車輪アクチュエータの実効速度上限に合わせる |
| `wheelKp` / `wheelForceTotalMax` | 40 / 80 | 低速域の静的損失を補いつつ、駆動力の上限を物理量へ合わせる |
| `jumpWheelForceMax` | 15 | crouch/boost で後輪へ荷重が偏ったときの traction を制限する |
| `wheelPitchMomentFF` / `wheelPitchFFMax` | 0.6 / 5 | 地面での traction が重心まわりへ入るモーメントを脚力配分へ前置補償する |
| `pitchKd` | 3.0 | Multibody のリンク慣性を含む姿勢応答へ合わせる |

## 3. 離陸パラメータ

| 群 | 主なパラメータ | baseline での扱い |
|---|---|---|
| 進入・trigger | `vJump`, `triggerDist` | `vJump=1.10`, `triggerDist=0.35` |
| crouch | `zCrouch`, `crouchTime`, `crouchTimeout`, `crouchPitchTarget` | 対症療法なし。`crouchPitchTarget=0` |
| boost 力 | `vLiftTarget`, `boostKv`, `boostAzMin/Max` | `vLiftTarget=3.40`, `boostAzMax=45` |
| 姿勢・同期 | `boostPitchKp/Kd`, `boostLenSyncKp/Kd`, `boostSyncMaxFrac` | 角運動量・同期の対症療法なし |
| 足先位置 | `jumpFootBackFront/Rear` | 0 |

## 4. 飛行パラメータ

| 群 | 主なパラメータ | baseline での扱い |
|---|---|---|
| 脚長 schedule | `flightRetractLen`, `flightRetractTime`, `flightExtendEndTime`, `flightLandLen` | 縮約 MIL 由来の初期値 |
| 足先 swing | `flightFootForward`, `flightFootForwardRear` | 前後同一 0.085 m |
| 角運動量結合 | `flightFront/RearSwingOmegaK`, `flightFront/RearSwingThetaK` | 0。統合結果を見て導入する |

## 5. 着陸パラメータ

| 群 | 主なパラメータ | baseline での扱い |
|---|---|---|
| 吸収・復帰 | `landAbsorbTime`, `landAbsorbLen`, `landSettleTime` | 縮約 MIL 由来の初期値 |
| 姿勢 | `landPitchTarget`, `landPitchKd` | `landPitchKd=1` |
| 単独接地 | `singleFrontKp/Kd`, `singleRearKp/Kd` | 0。対症療法なし |
| 着地後速度 | `vLand` | 縮約 MIL 由来 0.7 m/s |

## 6. 自動記録する指標

`evaluate_multibody_phase_metrics` は次を出力する。

- DRIVE/CROUCH/BOOST/FLIGHT/LAND/FINISH/FAULT の到達時刻
- 前後脚それぞれの離地時刻と離地時刻差
- liftoff / boost exit / landing の `x,z,vx,vz,theta,omega`
- first-center crossing clearance（front/rear）
- crossing window 内の最小クリアランス
- wall force peak（全 phase と flight 限定）
- FINISH 到達、G2 絶対基準相当フラグ、関節出力合計のピーク

`wallPeakFlightX` は flight 開始から landing までへ限定した側壁力である。G2 判定にはこちらを使い、段差上面での法線・摩擦成分と分離する。

## 7. Stage 3 確定設計値（2026-12-11）

`applyMultibodyStage3Design()` へ移植した正本値は次のとおり。分類は「物理制約由来」「離陸角運動量の成形」「飛行中の脚運動」「着陸復帰」で管理する。

| 分類 | パラメータ | 値 | 採用根拠 |
|---|---|---:|---|
| 進入 | `triggerDist` | 0.50 m | 低速 seed の後脚 crossing を上昇側へ残しつつ、高速 seed の front clearance 0.051 m を確保する |
| 進入姿勢 | `crouchPitchTarget` | -0.13 rad | crouch 終了まで前輪荷重を残し、後脚単独キックを抑える |
| 脚配置 | `jumpFootBackFront` / `jumpFootBackRear` | -0.073 / -0.095 m | 離陸方向を前上へ向け、後脚側の角運動量注入を調整する |
| boost 高さ | `vLiftTarget` / `boostAzMax` | 4.37 m/s / 109 m/s² | 0.40 m 段差へ必要な vz を確保する |
| boost 同期 | `boostLenSyncKp` / `boostLenSyncKd` | 1000 N/m / 200 N s/m | 前後脚の伸展終了時刻を揃え、片脚だけの終端キックを減らす |
| boost 姿勢 | `boostPitchKp` / `boostPitchKd` | 0 / -15 | 等効脚力の姿勢配分を弱め、伸展同期と脚振り角運動量制御を主経路にする |
| boost 配分 | `boostMaxImbalance` | 0.8 | 同期補正を残しながら過大な前後偏りを防ぐ |
| boost 脚振り | `boostFrontSwingOmegaK` / `boostRearSwingOmegaK` | -96.25 / 110.55 N/(rad/s) | 推定角速度へ水平脚力を結合し、離陸角運動量を成形する |
| boost 脚振り FF | `boostFrontSwingFF` / `boostRearSwingFF` | 0 / -110 N | 後脚 swing の反作用で nose-up キックを相殺する |
| boost 脚振り上限 | `boostSwingOmegaForceMax` | 1000 N | 本設計では飽和させず、実アクチュエータ包絡へ任せる |
| boost 車輪 | `jumpWheelForceMax` / `wheelPitchMomentFF` | 37 N / 1.2 | 後輪 traction の前進効果を残しつつ、ピッチモーメントを配分へ前置補償する |
| 飛行脚長 | `flightRetractLen` / `flightRetractTime` / `flightExtendEndTime` | 0.20 m / 0.20 s / 0.44 s | riser 通過中は脚を引き込み、着地直前までに伸展する |
| 飛行脚振り | `flightFootForwardRear` | 0.20 m | 低速 seed で後脚 center crossing を早め、下降側の clearance 低下を防ぐ |
| 飛行角結合 | `flightFrontSwingOmegaK` / `flightRearSwingOmegaK` | -5 / -5 N/(rad/s) | flight 中の角速度変化を緩和する |
| 着陸高さ | `azMaxLand` | 16 m/s² | 吸収時の脚力を現実的な加速度範囲へ制限する |
| 着陸姿勢 | `landPitchKp` / `landPitchKd` | 20 / 6 | 両脚接地後の姿勢復帰を速める |
| 前輪単独接地 | `singleFrontKp` / `singleFrontKd` | 2 / 0.5 | nose-up 付近で前輪力が nose-up を増幅するのを抑える。rate 項は姿勢が nose-up 側へ近い場合だけ有効 |
| 後輪単独接地 | `singleRearKp` / `singleRearKd` | 4 / 1 | nose-down 付近で後輪力が nose-down を増幅するのを抑える |
| 着地後速度 | `vLand` | 0 m/s | 着地直後の traction による pitch 外乱を避ける |

### 調整で残した制限

- 離陸 vx は seed 4 で 1.45 m/s まで上がる。剛体弾道仕様の中央域ではないが、Multibody では脚運動との角運動量交換を含めて FINISH・clearance・wall 0 を満たすことを優先した。
- seed 1〜3・5 は離陸 omega が負側へ残る。flight 中の脚振りで着陸時 omega を ±0.1 rad/s 付近まで戻す設計とした。
- 前輪単独接地の rate backoff は符号なしで適用すると、nose-down からの回復方向の正 omega まで抑制して転倒させる。確定実装では `theta - thetaRef > -0.02 rad` の場合だけ rate 項を有効にしている。
