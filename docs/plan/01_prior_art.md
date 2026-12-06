# 先行研究調査

## 状態

| 項目 | 値 |
|---|---|
| ステータス | 調査完了（2026-12-07 レビュー反映） |
| 最終更新日 | 2026-12-07 |
| 親ドキュメント | [開発計画 README](README.md) |
| レビュー記録 | [06_review.md](06_review.md) |

本ファイルはタチコマ型多脚戦車の実現可能性判断に用いた先行機体・先行研究の調査結果をまとめる。数値は各出典の公表値であり、測定条件は出典間で統一されていない。

## 1. タチコマ原作設定とスケール検討の基準

| 項目 | 値 | 出典 |
|---|---|---|
| SAC_2045 版タチコマ | 高さ 1.3 m・幅 2.0 m・奥行 2.2 m | [V-STORAGE 設定画](https://v-storage.jp/anime/koukaku/135737/) |
| 初代 SAC 版タチコマ（推定） | 高さ約 2.0 m 級（Cerevo 1/8 製品の 8 倍換算で 2.8×3.1×2.0 m） | [Cerevo 1/8タチコマ](https://cerevo.com/ja/products-archive/tachikoma/index.html) |
| つくばチャレンジ規格 | 全長 1.2 m 以下・全幅 0.7 m 以下・全高 0.6〜1.8 m・125 kg 以下 | [つくばチャレンジ2026 ロボット仕様条件](https://tsukubachallenge.jp/2026/regulations/specs) |

スケール換算（SAC_2045 高さ 1.3 m 基準では 1/4 = 32.5 cm・1/8 = 16.3 cm、初代 SAC 高さ 2.0 m 級基準では 1/4 = 50 cm・1/8 = 25 cm）。いずれの基準でもつくばチャレンジ最小全高 0.6 m を下回り、「つくチャレ機体より小さい」という条件を満たす。調査段階では**機体高さ 25〜50 cm 級**を検討範囲とし、外観忠実性制約の評価（[05_appearance_fidelity.md](05_appearance_fidelity.md)）を経て **40〜50 cm 級に固定**した。初代 SAC 版の高さは Cerevo 製品からの逆算による推定値であり、設定資料での確認を残課題とする。

## 2. タチコマ再現・ファン制作プロジェクト

| プロジェクト | 構成 | 運動性能 | 出典 |
|---|---|---|---|
| Cerevo「うごく、しゃべる、並列化する。1/8タチコマ」 | 352×391×249 mm・1.5 kg・モータ 21 個・脚先車輪走行・音声対話 | 車輪走行と姿勢ポーズ再現。歩行・踏破は非対応の玩具グレード | [製品ページ](https://cerevo.com/ja/products-archive/tachikoma/index.html) |
| hapx2yuki/Tachikoma | 全長約 38 cm・12 サーボ（DS3218 系 20 kgf·cm 級）四脚 + 2 腕・ESP32 制御 | 歩行を目標とする構成。位置決めサーボのため跳躍・高負荷踏破は非対応。組立歩行は未検証と作者が明示 | [GitHub](https://github.com/hapx2yuki/Tachikoma) |

既存のタチコマ再現例はいずれも外観・ギミック再現が主目的で、実用的な踏破性能を持つ例は確認できなかった。本計画の「実用多脚戦車」という立ち位置は先行例のない領域となる。

## 3. 跳躍可能な小型四脚ロボット（最重要先行）

| 機体 | 質量・サイズ | アクチュエーション | 跳躍実績 | 出典 |
|---|---|---|---|---|
| Stanford Doggo | 5 kg・胴体 42×20×14 cm・脚伸展 8〜25 cm | T-Motor MN5212 + 3:1 ベルト（QDD）・ピーク 4.8 Nm・連続 840 W・8 関節 | 重心上昇 1.14 m（脚長の約 4.5 倍。本文値・要再確認）・**垂直跳躍敏捷性（平均鉛直速度の指標）で最良の動物と同等、従来最良ロボットを 22 % 上回る**（abstract 記載） | [arXiv:1905.04254](https://arxiv.org/abs/1905.04254) |
| MIT Mini Cheetah | 9 kg・体高約 0.3 m | カスタム QDD モジュール（市販モータ + 低減速）・ピーク約 17 Nm・12 関節 | **360° バックフリップ**・トロット 2.45 m/s | [ICRA2019](https://doi.org/10.1109/icra.2019.8793865) |
| Solo12（Open Dynamic Robot Initiative） | 2.2〜2.5 kg・胴体 45×30 cm | 自作ベルト 2 段 9:1 モジュール 150 g・ピーク 2.7 Nm/12 A・12 関節 | 腰の高さへの跳躍・障害物 15 cm 跳躍踏破の制御実証 | [ODRI hardware](https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware)・[跳躍制御論文](https://etd.adm.unipi.it/theses/available/etd-02062023-220728) |
| Stanford Pupper v3 | 3 kg・25×22×20 cm（屈姿） | Steadywin GIM4305（10:1）ピーク約 3.5 Nm・12 関節・BOM 約 $1000 | 歩行・トロット主体。RL 歩行ポリシー同梱。跳躍性能は限定的 | [tech spec](https://pupper-v3-documentation.readthedocs.io/en/latest/_sources/learn_more/tech_specs.rst.txt) |

小型四脚で自機高さを超える跳躍が達成されている事実は、本計画の跳躍踏破経路の成立根拠となる。一方で跳躍実績のある機体はすべて**低減速比 QDD ブラシレス駆動**であり、位置決めサーボや高減速比統合アクチュエータでは同性能に達しない点が共通構造として読み取れる。

## 4. 段差・階段踏破の実績値（脚運び・静的踏破）

| 機体 | 踏破高さ | 脚長比（step-to-leg） | 方式 | 出典 |
|---|---|---|---|---|
| ANYmal | 16.8 cm | 0.27 | 知覚ベース歩行計画 | [Robust Rough-Terrain Locomotion](https://www.research-collection.ethz.ch/server/api/core/bitstreams/3e37a431-d6b9-458f-aad4-9348891eb498/content) |
| Unitree A1 | 15 cm | 0.38 | RL 盲歩行 | [Barrier-based style rewards](https://arxiv.org/abs/2409.15780)（Nahrendra et al. の引用値） |
| Unitree Go1 | 25 cm | 0.59 | RL 盲歩行 | 同上（Wu et al. の引用値） |
| HOUND2（KAIST） | **67 cm** | **0.96**（脚の最大伸展長比） | RL（barrier-based style reward） | 同上（HOUND は 58 cm） |
| Aliengo + Carpal-Claw | 40 cm 降下 | 0.80（降下） | 受動/能動爪機構による準静的降下。登坂の実績値とは区別する | [ICRA2024](https://iit-dlslab.github.io/papers/barasuol24icra.pdf) |
| SDUQuad-48 | 16 cm 階段 | 要再確認（脚長未確認） | 局所知覚階段踏破 | [IOPscience](https://doi.org/10.1088/2631-8695/adf27b) |

脚運びによる登坂高さは**脚長比で 0.3〜0.6 が一般的実用域**であり、強化学習の最新成果でも 0.96 が上限域となる（脚長比は出典ごとに脚長の定義が異なる点に留意する）。本計画の要求「自機高さ級の段差」は脚長比おおむね 1.0 に相当し、脚運びのみでは現行最高水準と同等かそれを超える。よって静的踏破は補助手段・跳躍を主手段とする分担が妥当と判断する。

## 5. 車輪脚ハイブリッドロボット（タチコマ機構の中核）

| 機体 | 構成 | 踏破・跳躍性能 | 出典 |
|---|---|---|---|
| Ascento（ETH Zürich） | 2 脚 2 輪・10.4 kg・脚 3 節リンクで重心通過の直線跳躍軌道・全高 31〜66 cm 可変 | **最大跳躍高さ 0.4 m**（論文 Table II）・10 cm 段差への跳び乗り・ホッピングによる階段登攀。学生 9 名が 1 年で開発・MATLAB/Simulink 使用 | [arXiv:2005.11435「Ascento: A Two-Wheeled Jumping Robot」](https://arxiv.org/abs/2005.11435)・[MathWorks 事例](https://www.mathworks.com/company/mathworks-stories/eth-zurich-students-design-and-build-jumping-robot.html) |
| DirectDriveTech TITA | 8 DOF 車輪脚・24.1 kg・準直接駆動 120 Nm 関節 | 垂直跳躍 30 cm・前方跳躍 20 cm | [DDT store](https://shop.directdrive.com/collections/robots) |
| DirectDriveTech Diablo | 2 脚 2 輪バランス・22.9 kg・直接駆動 6 関節 | 跳躍約 8 cm・障害物 8 cm | 同上 |
| DirectDriveTech D1 | モジュール式車輪脚（2 脚/4 脚） | **最大障害物 70 cm**（推奨運用 50 cm） | 同上 |
| MuShibo/Micro-Wheeled_leg-Robot | デスクトップ級 2 輪脚・ESP32 + SimpleFOC・シリアルサーボ脚 | バランス走行。跳躍なし | [GitHub](https://github.com/MuShibo/Micro-Wheeled_leg-Robot) |
| SingularityWatch/wheelbot-w1 | 4 脚全輪足・1.5 kg・BOM $120・3D プリント | 車輪ロック機構付き脚歩行 + 車輪走行の玩具級実装 | [GitHub](https://github.com/SingularityWatch/wheelbot-w1) |

車輪脚ハイブリッドで跳躍と階段踏破を両立した実績（Ascento・TITA 系）が存在し、タチコマの「脚先車輪 + 踏破性」というコンセプト自体は実証済みの領域と言える。ただし実績機は 10〜25 kg 級であり、本計画の 3〜8 kg 級への縮小適用は本計画固有の設計課題となる。

## 6. 跳躍制御の確立した方法論

| 手法 | 内容 | 実績 |
|---|---|---|
| オフライン非線形軌道最適化 + 再生 | 跳躍・バックフリップの関節トルク列を最適化で事前生成し、実機でフィードバック付き再生 | MIT Mini Cheetah バックフリップが初回実機試行で成功（[BuildIts 記事](https://build-its-inprogress.blogspot.com/2019/03/hello-there-mini-cheetah.html)） |
| Convex MPC（重心ダイナミクス） | 歩行・トロットのオンライン接触力計画 | Mini Cheetah・Solo12 で実装実績（[Solo12 reactive walking](https://laas.hal.science/hal-03052451v2/file/leziart2021_Reactive_Walking_Controller_Solo12.pdf)） |
| 強化学習 sim-to-real | Isaac Gym 系で訓練したポリシーを実機移植 | Pupper v3 が RL 歩行ポリシーを標準同梱。HOUND 系の高段差踏破も RL |
| 反復学習制御（ILC） | 近似モデルと実機のギャップを反復で補償 | Solo12 の前方跳躍フレームワーク（[Pisa 論文](https://etd.adm.unipi.it/theses/available/etd-02062023-220728)） |

Ascento が学生プロジェクトとして MATLAB/Simulink で開発された経緯があり、モデルベース開発（MBD）による跳躍ロボット構築は本計画の参照リポジトリ（Simulink MBD + STM32 + アプリ構成）と親和性が高い。

## 7. アクチュエータ候補の実勢データ

[actuatorlist.com](https://actuatorlist.com/)（2026-11-30 更新）およびメーカー公表値から、本計画のスケール帯で利用可能な候補を抽出する。速度は跳躍適性の判定に使用する。

### 準直接駆動（QDD）系 — 跳躍適性あり

| 型番 | ピーク/定格トルク | 無負荷速度 | 質量 | 参考価格 | 備考 |
|---|---|---|---|---|---|
| CubeMars AK60-6 (V3.0) | 9 / 3 Nm | 320〜640 rpm（24/48 V） | 380 g | $230〜427 | 6:1。跳躍向き高速域 |
| CubeMars AK80-6 | 12 / 6 Nm | 600 rpm | 485 g | $470 | 6:1 |
| CubeMars AK70-10 | 24.8 / 8.3 Nm | 240〜480 rpm | 621 g | $399〜499 | 10:1。Mini Cheetah 系ビルドで定番 |
| Xiaomi CyberGear | 12 / 4 Nm | 296 rpm | 317 g | $179 | 7.75:1・24 V |
| Steadywin GIM6010-8 | 11 / 5 Nm | 420 rpm | 388 g | $94 | 8:1・低価格 |
| Steadywin GIM8108-8 | 22 / 7.5 Nm | 320 rpm（48 V 公称・最大値） | 375 g | $129 | 8:1・トルク密度 58.7 Nm/kg。actuatorlist 上は「要リビジョン確認」扱い |
| Steadywin GIM4305-10 | 約 3.5 / 1.0 Nm | 約 300 rpm（30 rad/s） | 約 200 g 級 | $110 級 | Pupper v3 採用・小型 |
| Unitree GO-M8010-6 | 23.7 / — Nm | 286 rpm | 530 g | $369 | 6.33:1・RS-485 |
| mjbots qdd100 | 16 / 3.3 Nm | 383 rpm | 507 g | $879 | CAN-FD・高信頼性 |
| ODRI 自作モジュール | 2.7 / 約 1.5 Nm | 約 400 rpm 級 | **150 g** | 約 $100 級（部品代） | 2 段ベルト 9:1・完全オープン・製作技術が必要 |

### 高減速比統合関節系 — 静的踏破には強いが跳躍には速度不足

| 型番 | ピーク/定格トルク | 無負荷速度 | 質量 | 備考 |
|---|---|---|---|---|
| Damiao DM4310 | 7 / 3 Nm | 200 rpm | 300 g | 10:1・$125〜140・CAN MIT モード |
| Damiao DM4340P | 27 / 9 Nm | 52 rpm | 362 g | 40:1。跳躍不可・静的保持向き |
| CubeMars AK45-10 | 7 / 2.5 Nm | 150〜180 rpm | 262 g | 10:1 |

### 位置決めサーボ（参考・腕部用）

| 型番 | 保持トルク | 備考 |
|---|---|---|
| Feetech STS3215 | 30 kgf·cm（約 2.9 Nm） | 12 V・腕など非踏破関節の低コスト選択肢 |
| Dynamixel XM430/XC430 系 | 3〜4 Nm 級 | 高信頼だが高価 |

## 8. 調査から得た設計指針

1. 跳躍踏破の実績機はすべて低減速比 QDD（3:1〜9:1）であり、高い出力速度とピークトルクを両立した包絡線（＝ピークパワー）を確保していることが共通条件となっている。速度とトルクのどちらが律速するかは機体質量と脚幾何で変わる（[02_feasibility.md](02_feasibility.md) 第 3 節）。
2. アクチュエータ質量の機体質量に占める比率は、動的性能機で 50〜70 % 超（Solo12 は 12 個 × 150 g = 1.8 kg / 2.5 kg 総質量で約 72 %）と大きい。タチコマ形態（腕・車輪・ポッド外装）はこの比率を悪化させる方向に働くため、質量設計が成否を分ける。
3. 脚運びによる踏破は脚長比 0.5〜0.6 が実用域の上限であり、それ以上は跳躍との組合せが必要となる。
4. 跳躍制御は「オフライン軌道最適化 + 実機再生」が最も確立した手法であり、MBD ワークフローに載せやすい。
