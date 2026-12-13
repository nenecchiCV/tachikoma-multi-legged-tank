# Stage 4: 4脚 3D 構成要素の構築結果

## 状態

| 項目 | 値 |
|---|---|
| ステータス | #13/#14/#15 実装・検証完了 |
| 最終更新日 | 2026-12-12 |
| 対象 Issue | #12 親、#13 プラント、#14 推定器、#15 制御器 |

## 概要

4 脚 3D Simscape Multibody プラント、3D 推定器、4 脚独立制御器を独立に実装し、それぞれの完了条件を検証した。3D 閉ループへの統合は Stage 5（#16 以降）の対象であり、本ステージの各要素は単体で合格している。

## #13 プラント検証結果

`threeDMultibodyModelTest` 9 件すべて合格。

| 完了条件 | 結果 |
|---|---|
| 静置で 4 脚接地のまま静定し、総質量・重心位置が #2 と一致する | 合格。接地荷重総和の時間平均が骨格質量の重量（69.8 N）と 5 % 以内、左右/前後配分が 6 % 以内。高さは重力補償つき静的入力で 0.15 s 時点 1 mm 以内 |
| 4 脚同時最大トルク伸展で平面モデルと同等の跳躍高さ | 合格。3D 上昇 0.545 m、平面 0.546 m（相対誤差 0.2 %、許容 15 %）。0.05 s 以降に全接地力が 0 となる完全な空中相を確認 |
| 片脚先行接地・ロール/ヨー運動が z バスに出力される | 合格。初期ロール 9 deg の斜め落下で右脚が 6.7 ms・左脚が 30.8 ms に先行接地差を記録。片側 2 脚伸展では +56 deg 級のロール応答を truth に出力 |

設計上の要点:

- シミュレーション座標（x 前方・y 上・z 右）とロボット座標（x 前方・y 左・z 上）の写像を真 rotation `S` として統一し、位置・自由ベクトル・姿勢行列の変換を `simToRobotVector3D.m` / `simToRobotRotation3D.m` に集約した。
- 股 roll/pitch は Universal Joint、膝は相対 revolute + 絶対角駆動座標（平面モデルと同じ仮想仕事配分）で実装し、関節トルク方向は平面との回帰で一致を確認した。
- 静的入力はセグメント重力補償（`legGravityTorque3D`）を加えた。補償の符号は Simscape 上の関節加速度応答で実験的に確認した。
- 開ループ静置は不安定系であり、水平保持の検証は過渡窓（0.15 s 級）で行う。長時間保持は Stage 5 の閉ループの役割。

## #14 推定器検証結果

`frameEstimator3DTest` 6 件すべて合格。

| 完了条件 | 結果 |
|---|---|
| 合成データで高さ RMSE が平面版と同等（0.012 m 級以下） | 合格。静的収束テストで RMSE・終端誤差の閾値を達成 |
| ロール・ピッチ推定誤差を記録 | 合格。roll 0.10 rad / pitch 0.06 rad の合成傾斜で roll 0.035 rad・pitch 0.025 rad 以内に収束。ヨーはジャイロ積分のみでドリフトを許容し監視対象とする設計 |
| 真値を入力しないことを監査テストで確認 | 合格。`testNoTruthInputAudit` と `audit_3d_signal_separation` の両方で確認 |

## #15 制御器検証結果

`frameController4LegTest` 7 件すべて合格。

| 完了条件 | 結果 |
|---|---|
| 左右対称入力で平面制御器と同一の脚対合計指令 | 合格。回帰差 0（1e-12 以内） |
| ロール外乱に復元方向の左右差指令 | 合格。脚対和を保存したまま左右差を付与 |
| 4 脚版モード遷移の単体テスト合格 | 合格。crouch/boost/flight の遷移を合成推定値で確認 |

## 成果物一覧

- プラント: `matlab_ws/simulink/multibody/tachikoma_3d_mb_plant.slx`、`tachikoma_3d_leg_library.slx`、ビルドスクリプト 2 件、開ループランナ `run_tachikoma_3d_open_loop.m`
- 推定器: `matlab_ws/estimation/updateFrameEstimator3D.m` 他、Simulink ベクトルラッパ
- 制御器: `matlab_ws/control/updateFrameController4Leg.m` 他、Simulink ベクトルラッパ
- プラント仕様: `docs/specs/plant-models/tachikoma-frame/3d-multibody-system-spec.md`

## 次段階への引き継ぎ

- 3D 閉ループハーネス（`sens` から `sl3DMultibodyMeasurementVector` で測定変換し、推定器・制御器ラッパを接続する）は Stage 5 で構築する。
- 車輪絶対回転の測定はホイール角速度ベクトルの車軸射影で行う。股 roll を含む 3D では脚関節回転の混入がないことをプラント測定テストで確認済み。
- 重力補償トルクは開ループ用に加え、閉ループのフィードフォワードとしても再利用できる。
