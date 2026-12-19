#requires -Version 5.1
param(
    [string]$VenvRoot = (Join-Path $env:USERPROFILE "ilab"),
    [switch]$SkipIsaacSimDownload,
    [switch]$SkipLearningFrameworks
)

$ErrorActionPreference = "Stop"

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..\..")).Path
$RlRoot = Join-Path $RepoRoot "rl_ws"
$PythonExe = Join-Path $VenvRoot "Scripts\python.exe"
$LogRoot = Join-Path $RlRoot "logs"
$IsaacLabRoot = Join-Path $RlRoot "external\IsaacLab"
$IsaacLabTag = "v2.3.2"

New-Item -ItemType Directory -Force -Path $LogRoot | Out-Null
# Isaac Sim の拡張キャッシュには長いパスが含まれる。Windows の長パス無効環境でも
# 260 文字制限を避けられるよう、既定ではリポジトリ外の短い場所へ作る。
$env:UV_HTTP_TIMEOUT = "600"
$env:OMNI_KIT_ACCEPT_EULA = "YES"

$uv = Get-Command uv -ErrorAction SilentlyContinue
if ($null -eq $uv) {
    $uv = Join-Path $env:USERPROFILE ".local\bin\uv.exe"
}
else {
    $uv = $uv.Source
}
if (-not (Test-Path $uv)) {
    throw "uv が見つかりません。https://docs.astral.sh/uv/ に従ってインストールしてください。"
}

if (-not (Test-Path $PythonExe)) {
    & $uv venv --python 3.11 $VenvRoot
}

if (-not $SkipIsaacSimDownload) {
    # CUDA 版 PyTorch を先に入れる。Isaac Sim の依存解決で CPU 版が優先されることを防ぐ。
    & $uv pip install --python $PythonExe torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128
    & $uv pip install --python $PythonExe "isaacsim[all,extscache]==5.1.0.0" --extra-index-url https://pypi.nvidia.com
    & $uv pip install --python $PythonExe --reinstall torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128
}

if (-not (Test-Path (Join-Path $IsaacLabRoot ".git"))) {
    New-Item -ItemType Directory -Force -Path (Split-Path $IsaacLabRoot) | Out-Null
    git clone --depth 1 --branch $IsaacLabTag https://github.com/isaac-sim/IsaacLab.git $IsaacLabRoot
}

$extensions = @(
    "isaaclab",
    "isaaclab_assets",
    "isaaclab_contrib",
    "isaaclab_mimic",
    "isaaclab_tasks"
)
$BuildConstraints = Join-Path $RlRoot "requirements\build-constraints.txt"
foreach ($extension in $extensions) {
    & $uv pip install --python $PythonExe --build-constraints $BuildConstraints --editable (Join-Path $IsaacLabRoot "source\$extension")
}

if (-not $SkipLearningFrameworks) {
    & $uv pip install --python $PythonExe --editable (Join-Path $IsaacLabRoot "source\isaaclab_rl")
    # rsl-rl の torch 依存は下限指定のみのため、依存解決で最新版へ押し上げない。
    & $uv pip install --python $PythonExe --no-deps "rsl-rl-lib==3.1.2"
    & $uv pip install --python $PythonExe "tensordict==0.14.3" "GitPython" "onnx" "onnxscript>=0.5"
    & $uv pip install --python $PythonExe --reinstall torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128
}
else {
    & $uv pip install --python $PythonExe --editable (Join-Path $IsaacLabRoot "source\isaaclab_rl")
}

& $uv pip install --python $PythonExe --editable (Join-Path $RlRoot "python")

& $PythonExe -c "import torch; print(f'torch={torch.__version__}, cuda={torch.version.cuda}, cuda_available={torch.cuda.is_available()}'); raise SystemExit(1 if torch.version.cuda is None else 0)"
if ($LASTEXITCODE -ne 0) {
    throw "CUDA 版 PyTorch がインストールされていません"
}

Write-Host "Isaac Lab 環境の構築が完了しました。検証は validate_tachikoma_isaac.py を実行してください。"
