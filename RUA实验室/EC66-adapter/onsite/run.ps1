$ErrorActionPreference = "Stop"
Set-Location -LiteralPath $PSScriptRoot
$envs = @(Get-ChildItem -Path "$HOME/Documents/Codex/2026-12-16/*/outputs/EC66-adapter/.venv/Scripts/python.exe" -File)
if ($envs.Count -ne 1) { throw "Expected a unique EC66 development environment" }
& $envs[0].FullName -B report.py
if ($LASTEXITCODE -ne 0) { throw "Offline preview failed" }
