# 地形生成・環境認識模擬・地形前処理仕様

## 状態

| 項目 | 値 |
|---|---|
| ステータス | Stage 1 実装仕様 |
| 最終更新日 | 2026-12-19 |
| 対応 Issue | #42 |
| 親計画 | [../../plan/16_walking_driving_mode_plan.md](../../plan/16_walking_driving_mode_plan.md) P-1・P-2・P-3 |

## 1. 目的

歩行・走行・跳躍が共通で使う地形基盤を、真値→センサ→推定の信号分離を保ったまま提供する。同じ地形正本から、Simscape 接触形状、真値高さマップ、ロボット中心の確率的高さマップ、地形前処理レイヤ、Isaac Lab 用データを生成する。

## 2. 座標系と信号分離

| 名前 | 座標系 / 経路 | 用途 |
|---|---|---|
| 地形真値 | robot frame: x 前方・y 左・z 上 | 接触形状生成と評価のみ |
| Simscape 形状 | simulation frame: x 前方・y 上・z 右 | Multibody 接触 |
| 高さマップ | ロボット中心・yaw 整列・重力基準の 2.5D マップ | 認識計測値。制御器が使ってよいのは前処理後の推定情報のみ |
| 前処理レイヤ | 高さマップと同じセル格子 | 足場選択・通行計画・跳躍判断 |

`sampleTachikomaTerrainHeight` は真値参照関数であり、制御器から直接参照しない。`simulateTachikomaHeightMap` が真値にノイズ・不確かさ・遅延・有限範囲を加えた測定値を生成する。信号分離監査 `audit_3d_signal_separation` は、推定器・制御器系ソースに真値地形トークンが入らないことを確認する。

## 3. 地形生成器

実装: `matlab_ws/plant/terrain/generateTachikomaTerrain.m`

### 3.1 入力

| パラメータ | 既定値 | 意味 |
|---|---:|---|
| `xRange`, `yRange` | `[-2 6]`, `[-1.5 1.5]` m | 生成範囲 |
| `gridResolution` | 0.02 m | 真値参照格子。認識格子と同じ 2 cm 級 |
| `baseHeight`, `slopeAngleDeg` | 0 m, 0 deg | 基準平面 |
| `noiseAmplitude` | 0 m | 帯域制限ノイズの片側振幅 |
| `noiseWavelength` | 0.35 m | ノイズ中心波長。実際のモードは 0.75〜1.5 倍に分布 |
| `noiseSeed` | 1 | 高さ場シード |
| `blockHeight` | 0 m または範囲 | 離散ブロック高さ |
| `blockSize` | `[0.12 0.12]` m | ブロック平面寸法 |
| `blockDensity` | 0 個/m² | 配置密度 |
| `blockSeed` | 101 | ブロック配置シード |
| `blockAreaX`, `blockAreaY` | `[0.4 5.5]`, `[-1.0 1.0]` m | ブロック配置領域 |

### 3.2 出力

| 出力 | 内容 |
|---|---|
| `heightMap.z` | ノイズ + ブロックを合成した真値高さ。行が y、列が x |
| `heightMap.baseWithoutBlocks` | Grid Surface 対応の滑らかな基盤高さ場 |
| `blocks` | 中心・寸法・下面・上面を持つ Brick Solid 正本 |
| `simscape.gridSurface` | Simscape Grid Surface へ渡す滑らかな高さ場データ |
| `simscape.bricks` | Simscape Brick Solid へ渡す離散ブロックデータ |
| `isaacLab` | heightfield + box primitive 形式の学習環境用データ |

シードが同じなら、連続ノイズモード・格子・ブロック・Simscape 形状・Isaac Lab 出力は完全一致する。ノイズは有限個の正弦モードで生成し、生成格子で平均 0・指定片側振幅へ正規化する。連続真値評価でも同じモードと平均オフセットを使うため、表示格子と接触真値が分離しない。

## 4. 高さマップ模擬

実装: `matlab_ws/perception/simulateTachikomaHeightMap.m`

| 項目 | 既定値 / 形式 |
|---|---|
| 格子 | ロボット中心・yaw 整列・半径 1.5 m・2 cm 格子 |
| 更新 | 30 Hz（20〜50 Hz の範囲で設定可能） |
| 遅延 | 25 ms。更新時刻へ量子化した遅延姿勢を使用 |
| 高さノイズ | `rangeNoiseStd` に加え、距離比例項と姿勢ドリフト比例項を分散合成 |
| 出力 | `height`, `variance`, `sigma`, `lower`, `upper`, `valid` |
| 範囲 | `maxRange` 外は invalid |

不確かさモデルは Fankhauser 2018 のロボット中心確率的高さマップを簡略化したもので、セル高さと上下信頼区間を同時に保持する。遅延評価用に `robotPose` は関数ハンドルも受け付け、遅延後時刻の姿勢で地図中心を決められる。

## 5. 地形前処理

実装: `matlab_ws/perception/preprocessTachikomaHeightMap.m`

| 出力 | 定義 |
|---|---|
| `slopeDeg` | 高さ勾配から求めた局所傾斜 |
| `roughness` | 100 mm 窓の局所標準偏差 |
| `edgeMask`, `edgeDistance` | 3 セル近傍の高低差が閾値を超える縁と、その距離 |
| `footability` | 傾斜・粗さ・縁距離・高さ不確かさの積。0〜1 |
| `traversability` | 走行用に傾斜・粗さ条件を緩めた通行可能度。0〜1 |
| `planeLabels` | footability が十分高いセルの連結成分 |
| `obstacleMask` | invalid・急傾斜・縁・高不確かさの合成マスク |

`plotTachikomaTerrainProducts` は高さ、sigma、傾斜、粗さ、footability、traversability を 1 枚に可視化する。段差縁・ブロック縁では縁距離スコアが下がり、footability が局所的に低下する。代表例を [stage1_terrain_preprocessing.png](../../plan/assets/stage1_terrain_preprocessing.png) に保存する。

## 6. 検証

回帰テスト:

- `matlab_ws/tests/tachikomaTerrainGenerationTest.m`
- `matlab_ws/tests/tachikomaHeightMapPerceptionTest.m`

合格条件:

1. 同一シードで高さ場・ブロック・接触形状が一致する。
2. ノイズなし設定で高さマップが真値と一致し、上下信頼区間が測定値を囲む。
3. 設定したノイズ分散に対し、正規化誤差の標準偏差が統計許容内で 1 になる。
4. 遅延・更新レートで量子化した時刻のロボット姿勢が選ばれる。
5. ブロック縁で footability が中心部より低下する。
6. `audit_3d_signal_separation` に高さマップ真値経路の禁止トークンが登録されている。

## 7. 今後の統合

現行の Stage 6 モデルは平地・段差・傾斜の Brick 地形を使う。次段階でランダム高さ場を閉ループに入れる際は、`heightMap.baseWithoutBlocks` を Grid Surface、`blocks` を Brick Solid として同一生成器からインスタンス化する。認識側は接触形状を参照せず、必ず `simulateTachikomaHeightMap` を通す。
