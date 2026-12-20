param([switch]$WorkBuddy)
$ErrorActionPreference = "Stop"
Set-Location -LiteralPath $PSScriptRoot
$envs = @(Get-ChildItem -Path "$HOME/Documents/Codex/2026-12-16/*/outputs/EC66-adapter/.venv/Scripts/python.exe" -File)
if ($envs.Count -ne 1) { throw "Expected a unique EC66 development environment" }
if ($WorkBuddy) {
    & $envs[0].FullName -B rua.py --video --workbuddy
} else {
    & $envs[0].FullName -B flash.py --replay
}
if ($LASTEXITCODE -ne 0) { throw "MuJoCo failed" }

