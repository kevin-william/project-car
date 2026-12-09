param(
    [string]$Camera = 'http://esp32cam.local',
    [string]$Bind = '127.0.0.1',
    [int]$Port = 8080
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$python = Join-Path $root '.venv/Scripts/python.exe'
if (-not (Test-Path -LiteralPath $python)) { throw 'Crie o ambiente Python conforme README.md.' }
& $python (Join-Path $PSScriptRoot 'video_service.py') --camera $Camera --bind $Bind --port $Port
exit $LASTEXITCODE
