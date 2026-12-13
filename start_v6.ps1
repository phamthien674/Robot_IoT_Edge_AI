$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$python = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
if (-not (Test-Path $python)) { throw 'Create .venv and install requirements.txt first (see README.md).' }
if (-not $env:IOT_TOKEN -or $env:IOT_TOKEN.Length -lt 16) { throw 'Set IOT_TOKEN to the same new token as secrets.h (>=16 chars).' }
& $python app_ml_v6.py --host 0.0.0.0 --port 8765
