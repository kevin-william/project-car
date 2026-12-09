param(
    [string]$ArduinoCli = '',
    [string]$ArduinoData = '',
    [switch]$ExampleConfig,
    [string]$Port = ''
)
$ErrorActionPreference = 'Stop'
$firmwareRoot = Split-Path -Parent $PSScriptRoot
$workspaceRoot = Split-Path -Parent (Split-Path -Parent $firmwareRoot)
if (-not $ArduinoCli) {
    $ArduinoCli = Join-Path $workspaceRoot '.tools/arduino-cli/arduino-cli.exe'
    if (-not (Test-Path -LiteralPath $ArduinoCli)) {
        $ArduinoCli = (Get-Command arduino-cli -ErrorAction Stop).Source
    }
}
if ($ExampleConfig -and $Port) { throw 'Nao grave a configuracao de exemplo.' }
$config = Join-Path $firmwareRoot 'include/gimbal_config.h'
if ($ExampleConfig) { $config = Join-Path $firmwareRoot 'examples/gimbal_config.h.example' }
if (-not (Test-Path -LiteralPath $config)) {
    throw 'Crie include/gimbal_config.h a partir do exemplo, ou use -ExampleConfig para compilar.'
}
$driveConfig = Join-Path $firmwareRoot 'include/drive_config.h'
if ($ExampleConfig) { $driveConfig = Join-Path $firmwareRoot 'examples/drive_config.h.example' }
if (-not (Test-Path -LiteralPath $driveConfig)) {
    throw 'Crie include/drive_config.h a partir do exemplo, ou use -ExampleConfig.'
}
if (-not $ArduinoData) {
    $candidates = @(
        $env:ARDUINO_DIRECTORIES_DATA,
        (Join-Path $env:USERPROFILE 'AppData/Local/Arduino15'),
        (Join-Path $env:LOCALAPPDATA 'Arduino15')
    )
    $ArduinoData = $candidates | Where-Object {
        $_ -and (Test-Path -LiteralPath (Join-Path $_ 'packages/esp32/hardware/esp32/3.3.5'))
    } | Select-Object -First 1
}
if (-not $ArduinoData) { throw 'Informe -ArduinoData com a pasta Arduino15 que contem o core ESP32 3.3.5.' }
$outputRoot = Join-Path $workspaceRoot 'artifacts/control'
$sketch = Join-Path $outputRoot 'sketch/control'
$build = Join-Path $outputRoot 'build'
New-Item -ItemType Directory -Path $sketch -Force | Out-Null
Set-Content -LiteralPath (Join-Path $sketch 'control.ino') -Value '// Implementacao em main.cpp' -Encoding utf8
Copy-Item -LiteralPath (Join-Path $firmwareRoot 'src/main.cpp') -Destination $sketch
Copy-Item -LiteralPath (Join-Path $firmwareRoot 'include/gimbal.h') -Destination $sketch
Copy-Item -LiteralPath (Join-Path $firmwareRoot 'include/bench_protocol.h') -Destination $sketch
Copy-Item -LiteralPath (Join-Path $firmwareRoot 'include/drive.h') -Destination $sketch
Copy-Item -LiteralPath (Join-Path $firmwareRoot 'include/link_policy.h') -Destination $sketch
Copy-Item -LiteralPath (Join-Path $workspaceRoot 'firmware/shared/control_protocol.h') -Destination $sketch
Copy-Item -LiteralPath $driveConfig -Destination (Join-Path $sketch 'drive_config.h')
Copy-Item -LiteralPath $config -Destination (Join-Path $sketch 'gimbal_config.h')
$reserveConfig = Join-Path $firmwareRoot 'include/reserve_wifi_config.h'
$stagedReserveConfig = Join-Path $sketch 'reserve_wifi_config.h'
if ((-not $ExampleConfig) -and (Test-Path -LiteralPath $reserveConfig)) {
    Copy-Item -LiteralPath $reserveConfig -Destination $stagedReserveConfig
} elseif (Test-Path -LiteralPath $stagedReserveConfig) {
    Remove-Item -LiteralPath $stagedReserveConfig
}

# An explicit config avoids the app sandbox's empty Arduino15 directory.
$cliConfig = Join-Path $outputRoot 'arduino-cli.yaml'
$dataPath = (Resolve-Path -LiteralPath $ArduinoData).Path.Replace('\', '/')
$userPath = (Join-Path $outputRoot 'arduino-user').Replace('\', '/')
$downloadPath = (Join-Path $outputRoot 'downloads').Replace('\', '/')
$yaml = "directories:`n  data: '$($dataPath.Replace("'", "''"))'`n  user: '$($userPath.Replace("'", "''"))'`n  downloads: '$($downloadPath.Replace("'", "''"))'"
Set-Content -LiteralPath $cliConfig -Value $yaml -Encoding utf8
& $ArduinoCli --config-file $cliConfig compile --fqbn esp32:esp32:esp32 --build-path $build $sketch
if ($LASTEXITCODE -ne 0) { throw "Compilacao falhou: $LASTEXITCODE" }
if ($Port) {
    & $ArduinoCli --config-file $cliConfig upload --fqbn esp32:esp32:esp32 --port $Port --input-dir $build $sketch
    if ($LASTEXITCODE -ne 0) { throw "Gravacao falhou: $LASTEXITCODE" }
}
