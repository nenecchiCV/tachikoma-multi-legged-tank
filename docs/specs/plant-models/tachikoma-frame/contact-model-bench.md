# 車輪-床・段差接触ベンチ

## パラメータ

`matlab_ws/plant/contact/tachikomaContactParams.m` を正本とする。平面 MIL の値は前後脚対あたりなので、1車輪では半分に換算する。

| 項目 | 1車輪値 | MIL脚対値 |
|---|---:|---:|
| 床法線ばね | 9000 N/m | 18000 N/m |
| 床法線減衰 | 130 N s/m | 260 N s/m |
| 段差側壁ばね | 6000 N/m | 12000 N/m |
| 段差側壁減衰 | 60 N s/m | 120 N s/m |
| 遷移幅 | 0.2 mm | 同等 |
| 静止/動摩擦係数 | 0.84 / 0.80 | 0.8 級 |

0.08 kg 車輪の静的床沈み込みは約 0.087 mm で、MIL 想定の 0.05〜0.2 mm 帯に入る。

## ベンチ

- `run_contact_drop_bench.m`: 単輪 12 cm 落下、法線力・沈み込み・残存振動・実行速度を評価する。
- `run_contact_wall_bench.m`: 0.7 m/s の水平進入で段差側壁衝突力を評価する。
- `build_contact_benches.m`: Spatial Contact Force を使う `tachikoma_wheel_drop_bench.slx` と `tachikoma_wheel_wall_bench.slx` を生成する。

Simscape ベンチの構造テンプレートは MathWorks `sm_contact_ball` 例に由来し、BSD ライセンス本文を `MATHWORKS_SPATIAL_CONTACT_EXAMPLE_LICENSE.md` に保存した。寸法・質量・接触・初期条件・ソルバは本プロジェクト値へ置き換えている。

## ソルバ選定

推奨は **ode23t variable-step、maxStep 5e-4 s、RelTol 1e-5**。接触剛性が高く、法線速度不連続を含むため、固定ステップだけに依存しない。daessc および固定ステップ local solver は今後の速度比較対象として残す。MATLAB 数値ベンチは 1e-5 s 刻みで実行時間比を記録し、Simscape ベンチの妥当性確認に使う。

## 接触法線の確認

Spatial Contact Force の法線は接触フレーム z 方向、摩擦は接平面の相対運動に抗する方向である。側壁ベンチは薄い直方体を垂直壁として配置し、車輪中心に x 方向初期速度を与えて横方向衝突を再現する。実装時は床ベンチと側壁ベンチでブロック寸法と初期条件を分け、法線が反転していないことを確認する。

## 転がり・横滑り

現段階では点車輪近似の平滑化摩擦を採用する。転がり抵抗は平面 MIL の 1.2 N s/m を維持し、Multibody では車輪回転慣性とトルクを導入した後に再同定する。横滑りは Stage 2 の4脚3Dモデルで接平面2方向へ拡張する。
