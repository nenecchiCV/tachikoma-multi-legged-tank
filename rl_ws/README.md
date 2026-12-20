# Tachikoma RL / Isaac Lab ワークスペース

このディレクトリは、MATLAB/Simulink を設計正本とする強化学習検証環境を保持する。Stage 1 では Isaac Sim / Isaac Lab を pip 構成で固定し、URDF の正本化、アクチュエータ移植、平地起立サンプル学習の 3 点を確認する。

## 固定バージョン

| 項目 | 固定値 |
| --- | --- |
| OS | Windows 11 ネイティブ |
| Python | 3.11.x |
| Isaac Sim | 5.1.0.0 |
| Isaac Lab | v2.3.2 |
| PyTorch | 2.7.0+cu128 |
| torchvision | 0.22.0+cu128 |
| RL ライブラリ | rsl-rl-lib 3.1.2 |
| TensorDict | 0.14.3 |

Isaac Sim 5.1.0 と Isaac Lab 2.3.x の組合せは、本プロジェクトで利用する Python 3.11 系の安定した対応である。Isaac Lab 3.0 系は Isaac Sim 6.x / Python 3.12 へ移行中であり、Stage 1 では採用しない。 TensorDict は PyTorch 2.7 と import 時 API が整合する 0.14.3 に固定する。

## セットアップ

PowerShell から次を実行する。

```powershell
cd <repository>
rl_ws\scripts\isaac\install_isaaclab_env.ps1
```

スクリプトは以下を実施する。

1. `%USERPROFILE%\ilab` に Python 3.11 の uv 環境を作成する。
2. CUDA 12.8 版 PyTorch を先に導入し、その後に Isaac Sim 5.1.0.0 を導入する。
3. Isaac Lab v2.3.2 を `rl_ws/external/IsaacLab` に shallow clone する。
4. Isaac Lab の editable パッケージと `tachikoma_rl` を導入する。
5. CUDA 版 PyTorch を確認する。

Isaac Sim の拡張キャッシュを含むダウンロードは数 GB になる。`UV_HTTP_TIMEOUT=600` をスクリプト内で設定し、大容量 wheel の取得に対応する。

## EULA 同意

NVIDIA Omniverse EULA は、環境変数で非対話に同意できる。

```powershell
$env:OMNI_KIT_ACCEPT_EULA = "YES"
```

インストールスクリプトと検証手順ではこの値を設定する。EULA 本文は Isaac Sim 初回起動時にも表示される。

## 検証とサンプル学習

環境構築後、URDF 変換・質量確認・物理ステップを実行する。

```powershell
cd <repository>
$env:OMNI_KIT_ACCEPT_EULA = "YES"
& "$env:USERPROFILE\ilab\Scripts\python.exe" rl_ws\scripts\isaac\validate_tachikoma_isaac.py `
  --headless --kit_args=--/app/vulkan=false
```

580 系より新しい NVIDIA ドライバでは、Isaac Sim 5.1 の Vulkan 初期化が `rtx.scenedb` で失敗する既知問題がある。Windows では `--/app/vulkan=false` により D3D12 バックエンドを使用する。検証済み環境のドライバ 610.88 ではこの指定で起動する。

平地起立のスモーク学習は次で実行する。

```powershell
& "$env:USERPROFILE\ilab\Scripts\python.exe" rl_ws\scripts\isaac\train_tachikoma.py `
  --task Tachikoma-Standing-v0 --headless --num_envs 64 --max_iterations 5 `
  --kit_args=--/app/vulkan=false
```

本検証用の短時間実行では少数 iteration でも、設定・観測・行動・アクチュエータ・学習器の接続を確認できる。性能評価に使う場合は `--num_envs` と `--max_iterations` を引き上げる。

## 正本と生成物

- URDF 正本生成: `matlab_ws/rl/generateTachikomaUrdf.m`
- URDF 出力: `rl_ws/assets/urdf/tachikoma.urdf`
- アクチュエータ参照: `rl_ws/assets/actuator/qdd_reference.csv`
- Python アクチュエータ: `rl_ws/python/tachikoma_rl/qdd_actuator.py`
- Isaac Lab アクチュエータ接続: `rl_ws/python/tachikoma_rl/isaac_actuator.py`
- 平地起立タスク: `rl_ws/python/tachikoma_rl/tasks/standing/`

`rl_ws/external/`、`rl_ws/logs/`、`rl_ws/assets/usd/` はローカル生成物であり、git にはコミットしない。既定の Python 環境 `%USERPROFILE%\ilab` もリポジトリ外のローカル生成物である。URDF は MATLAB 側生成スクリプトから再生成できる決定的成果物としてコミットする。

## 膝並列駆動の座標約束

URDF の膝関節は `qRel` として保持する。制御インターフェースは MATLAB/Simulink と同じく膝絶対角 `qAbs` を使い、関係は `qRel = qAbs - qHip` である。Isaac Lab 側では `TachikomaLogicalJointPositionAction` が指令を膝絶対角で受け、`TachikomaLegQddActuator` が実測 `qHip + qRel` との偏差で MIT-mode トルクを計算する。膝アクチュエータ出力トルクは並列駆動として股ピッチと膝相対関節の双方へ写像する。
