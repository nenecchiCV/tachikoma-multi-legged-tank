# Stage 1 Isaac Lab 学習スモーク証跡

- 実行日: 2026-12-19
- task: `Tachikoma-Standing-v0`
- runner: RSL-RL `OnPolicyRunner`
- 環境数: 64
- 反復: 5 iteration 指定で exit code 0
- 学習時間: 15.61 s
- 最終表示 iteration の総 timestep: 7680
- 最終表示 iteration: mean reward 0.54、mean episode length 81.77

実行コマンド:

```powershell
& "$env:USERPROFILE\ilab\Scripts\python.exe" rl_ws\scripts\isaac\train_tachikoma.py `
  --task Tachikoma-Standing-v0 --headless --num_envs 64 --max_iterations 5 `
  --kit_args=--/app/vulkan=false
```

固定バージョン: Isaac Sim 5.1.0.0、Isaac Lab v2.3.2/0.54.2、torch 2.7.0+cu128、torchvision 0.22.0+cu128、rsl-rl-lib 3.1.2、tensordict 0.14.3。

このスモークは短時間の学習収束性を主張するものではなく、手順書どおりにカスタム環境・RSL-RL runner・GPU 実行が接続されることの確認である。Windows/Kit 107 では tensordict native extension を Omniverse native module より先に読む必要があるため、学習スクリプトは `rsl_rl` を `isaaclab.app` より先に import する。
