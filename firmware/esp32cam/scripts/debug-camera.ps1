param(
    [string]$Port = 'COM6',
    [string]$CameraUrl = '',
    [switch]$UploadProbe
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$output = Join-Path $root ("artifacts/esp32cam/debug-" + (Get-Date -Format 'yyyyMMdd-HHmmss'))
New-Item -ItemType Directory -Path $output | Out-Null
if ($CameraUrl) {
    foreach ($path in @('status','capture')) {
        curl.exe -sS --max-time 8 -D "$output/$path.headers" -o "$output/$path.body" "${CameraUrl}/$path"
    }
    $stream = [UriBuilder]$CameraUrl
    $stream.Port = 81
    $stream.Path = '/stream'
    curl.exe -sS --max-time 8 -D "$output/stream.headers" -o "$output/stream.body" $stream.Uri.AbsoluteUri
}
if ($UploadProbe) {
    $cli = Join-Path $root '.tools/arduino-cli/arduino-cli.exe'
    $cfg = Join-Path $root 'artifacts/esp32cam/arduino-cli.yaml'
    $sketch = Join-Path $root 'firmware/esp32cam/diagnostics/frame_probe'
    $build = Join-Path $root 'artifacts/esp32cam/frame-probe-build'
    & $cli --config-file $cfg compile --fqbn esp32:esp32:esp32cam:DebugLevel=verbose --build-path $build $sketch
    if ($LASTEXITCODE) { throw "Compilação falhou: $LASTEXITCODE" }
    & $cli --config-file $cfg upload --fqbn esp32:esp32:esp32cam --port $Port --input-dir $build
    if ($LASTEXITCODE) { throw "Gravação falhou: $LASTEXITCODE" }
}
$serial = [IO.Ports.SerialPort]::new($Port, 115200)
$log = [IO.StreamWriter]::new((Join-Path $output 'serial.log'), $false)
$log.AutoFlush = $true
try {
    $serial.Open()
    $serial.DtrEnable = $false
    $serial.RtsEnable = $true
    Start-Sleep -Milliseconds 150
    $serial.RtsEnable = $false
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $tail = ''
    while ($clock.Elapsed.TotalSeconds -lt 55) {
        $chunk = $serial.ReadExisting()
        if ($chunk) {
            $log.Write($chunk)
            [Console]::Write($chunk)
            $tail += $chunk
            if ($tail.Contains('FRAME_PROBE_END')) { break }
            if ($tail.Length -gt 256) { $tail = $tail.Substring($tail.Length - 256) }
        }
        Start-Sleep -Milliseconds 50
    }
} finally {
    $log.Dispose()
    $serial.Dispose()
}
Write-Output "Relatórios: $output"
