param(
    [string]$ArduinoCli = '',
    [string]$ArduinoData = '',
    [switch]$ExampleWifi,
    [string]$Port = '',
    [ValidateSet('standard', 'reused')]
    [string]$Variant = 'standard'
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
if ($ExampleWifi -and $Port) { throw 'Nao grave um firmware com credenciais de exemplo.' }
$config = Join-Path $firmwareRoot 'include/wifi_config.h'
if ($ExampleWifi) { $config = Join-Path $firmwareRoot 'examples/wifi_config.h.example' }
if (-not (Test-Path -LiteralPath $config)) {
    throw 'Configure firmware/esp32cam/include/wifi_config.h ou use -ExampleWifi apenas para compilar.'
}
$outputRoot = Join-Path $workspaceRoot 'artifacts/esp32cam'
$source = Join-Path $firmwareRoot 'src/main.cpp'
if ($Variant -eq 'reused') {
    $outputRoot = Join-Path $outputRoot 'reused'
    $source = Join-Path $firmwareRoot 'variants/reused.cpp'
}
$sketch = Join-Path $outputRoot 'sketch/esp32cam'
$build = Join-Path $outputRoot 'build'
New-Item -ItemType Directory -Path $sketch -Force | Out-Null
Set-Content -LiteralPath (Join-Path $sketch 'esp32cam.ino') -Value '// Implementacao em main.cpp' -Encoding utf8
Copy-Item -LiteralPath $source -Destination (Join-Path $sketch 'main.cpp')
Copy-Item -LiteralPath (Join-Path $firmwareRoot 'include/camera_pins.h') -Destination $sketch
Copy-Item -LiteralPath $config -Destination (Join-Path $sketch 'wifi_config.h')
Copy-Item -LiteralPath (Join-Path $firmwareRoot 'include/controller_bridge.h') -Destination $sketch
Copy-Item -LiteralPath (Join-Path $workspaceRoot 'firmware/shared/control_protocol.h') -Destination $sketch
if (-not $ArduinoData) {
    $ArduinoData = @($env:ARDUINO_DIRECTORIES_DATA, (Join-Path $env:USERPROFILE 'AppData/Local/Arduino15'), (Join-Path $env:LOCALAPPDATA 'Arduino15')) |
        Where-Object { $_ -and (Test-Path -LiteralPath (Join-Path $_ 'packages/esp32/hardware/esp32/3.3.5')) } | Select-Object -First 1
}
if (-not $ArduinoData) { throw 'Informe -ArduinoData com a pasta Arduino15 do core ESP32 3.3.5.' }
$cliConfig = Join-Path $outputRoot 'arduino-cli.yaml'
$dataPath = (Resolve-Path -LiteralPath $ArduinoData).Path.Replace('\', '/')
$userPath = (Join-Path $outputRoot 'arduino-user').Replace('\', '/')
$downloadPath = (Join-Path $outputRoot 'downloads').Replace('\', '/')
$yaml = "directories:`n  data: '$($dataPath.Replace("'", "''"))'`n  user: '$($userPath.Replace("'", "''"))'`n  downloads: '$($downloadPath.Replace("'", "''"))'"
Set-Content -LiteralPath $cliConfig -Value $yaml -Encoding utf8
& $ArduinoCli --config-file $cliConfig compile --fqbn esp32:esp32:esp32cam --build-path $build $sketch
if ($LASTEXITCODE -ne 0) { throw "Compilacao falhou: $LASTEXITCODE" }
if ($Port) {
    & $ArduinoCli --config-file $cliConfig upload --fqbn esp32:esp32:esp32cam --port $Port --input-dir $build $sketch
    if ($LASTEXITCODE -ne 0) { throw "Gravacao falhou: $LASTEXITCODE" }
}
