<#
.SYNOPSIS
    Compila, grava e coleta o diagnóstico isolado da câmera (cam_diag).

.DESCRIPTION
    Executa uma rodada reproduzível do diagnóstico da ESP32-CAM:
      1. lê a identidade do chip com esptool (flash-id);
      2. compila firmware/esp32cam/diagnostics/cam_diag;
      3. grava na porta;
      4. (opcional) reinicia a placa e coleta a saída serial;
      5. salva o log bruto, um resumo por rodada em CSV e o JPEG, se houver.

    Todas as linhas "S ..." do log viram uma linha do CSV. As linhas "F ..."
    viram o log de quadros. As demais linhas ficam no log bruto.

.EXAMPLE
    ./cam-diag.ps1 -Port COM6
    ./cam-diag.ps1 -Port COM6 -Round 3 -Label reset-3
#>
param(
    [string]$Port = 'COM6',
    [int]$Round = -1,
    [string]$Label = '',
    [switch]$NoUpload,
    [switch]$NoReset,
    [switch]$PowerCycle,
    [int]$CaptureSeconds = 300,
    [int]$SccbReads = 0,
    [int]$FbAttempts = 0
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$cli = Join-Path $root '.tools/arduino-cli/arduino-cli.exe'
$cfg = Join-Path $root 'artifacts/esp32cam/arduino-cli.yaml'
$sketch = Join-Path $root 'firmware/esp32cam/diagnostics/cam_diag'
$build = Join-Path $root 'artifacts/esp32cam/cam-diag-build'
$stamp = (Get-Date -Format 'yyyyMMdd-HHmmss')
if ($Label) { $stamp = "$stamp-$Label" }
$output = Join-Path $root "artifacts/esp32cam/diag-$stamp"
New-Item -ItemType Directory -Path $output -Force | Out-Null
Write-Output "Saida: $output"

# --- identidade do chip -----------------------------------------------------
$esptool = Join-Path $env:LOCALAPPDATA 'Arduino15/packages/esp32/tools/esptool_py/5.1.0/esptool.exe'
if (Test-Path -LiteralPath $esptool) {
    & $esptool --chip esp32 --port $Port flash-id 2>&1 |
        Tee-Object -FilePath (Join-Path $output 'esptool-flash-id.log') | Out-Null
}

# --- compila ----------------------------------------------------------------
$props = @()
$defines = @()
if ($Round -ge 0) { $defines += "-DDIAG_ONLY_ROUND=$Round" }
if ($SccbReads -gt 0) { $defines += "-DDIAG_SCCB_READS=$SccbReads" }
if ($FbAttempts -gt 0) { $defines += "-DDIAG_FB_ATTEMPTS=$FbAttempts" }
if ($defines.Count -gt 0) { $props += "compiler.cpp.extra_flags=" + ($defines -join ' ') }
$buildArgs = @('--config-file', $cfg, 'compile', '--fqbn', 'esp32:esp32:esp32cam', '--build-path', $build)
foreach ($p in $props) { $buildArgs += @('--build-property', $p) }
$buildArgs += $sketch
& $cli @buildArgs
if ($LASTEXITCODE) { throw "Compilacao falhou: $LASTEXITCODE" }

# --- grava ------------------------------------------------------------------
if (-not $NoUpload) {
    & $cli --config-file $cfg upload --fqbn esp32:esp32:esp32cam --port $Port --input-dir $build
    if ($LASTEXITCODE) { throw "Gravacao falhou: $LASTEXITCODE" }
}

# --- coleta serial ----------------------------------------------------------
if ($PowerCycle) {
    Write-Output 'Desligue e religue a placa e pressione Enter para continuar.'
    Read-Host | Out-Null
}
$latin1 = [Text.Encoding]::GetEncoding(28591)
$serial = [IO.Ports.SerialPort]::new($Port, 115200)
# Latin-1 faz a leitura serial devolver cada byte como um caractere, para que
# o JPEG bruto possa ser extraido sem perda.
$serial.Encoding = $latin1
$serial.ReadBufferSize = 262144
$serial.WriteBufferSize = 4096
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$buffer = New-Object System.IO.MemoryStream
try {
    $serial.Open()
    if (-not $NoReset -and -not $PowerCycle) {
        # pulso de reset: RTS -> EN na placa ESP32-CAM-MB
        $serial.RtsEnable = $true
        Start-Sleep -Milliseconds 120
        $serial.RtsEnable = $false
    }
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $tail = $latin1.GetString($buffer.ToArray())
    while ($clock.Elapsed.TotalSeconds -lt $CaptureSeconds) {
        $chunk = $serial.ReadExisting()
        if ($chunk) {
            $bytes = $latin1.GetBytes($chunk)
            $buffer.Write($bytes, 0, $bytes.Length)
            $tail = $tail + $chunk
            if ($tail.Length -gt 4096) { $tail = $tail.Substring($tail.Length - 4096) }
            if ($tail.Contains('DIAG_END')) { break }
        }
        Start-Sleep -Milliseconds 10
    }
} finally {
    $serial.Dispose()
}
$raw = $buffer.ToArray()
[IO.File]::WriteAllBytes((Join-Path $output 'serial.log'), $raw)
$text = $latin1.GetString($raw)
Set-Content -LiteralPath (Join-Path $output 'serial.txt') -Value $text -Encoding utf8

# --- extrai JPEG(s) ---------------------------------------------------------
$frames = @()
$pos = 0
while ($true) {
    $start = $text.IndexOf("JDG1 ", $pos)
    if ($start -lt 0) { break }
    $eol = $text.IndexOf("`n", $start)
    if ($eol -lt 0) { break }
    $header = $text.Substring($start + 5, $eol - $start - 5).Trim()
    $parts = $header -split '\s+'
    if ($parts.Count -lt 3) { $pos = $eol; continue }
    $len = [int]$parts[0]
    $width = [int]$parts[1]
    $height = [int]$parts[2]
    $dataStart = $eol + 1
    $dataEnd = $dataStart + $len
    if ($dataEnd -gt $raw.Length) { break }
    $name = "frame-{0:D2}.jpg" -f $frames.Count
    [IO.File]::WriteAllBytes((Join-Path $output $name), $raw[$dataStart..($dataEnd - 1)])
    $frames += [pscustomobject]@{ file = $name; bytes = $len; width = $width; height = $height }
    $pos = $dataEnd
}
if ($frames.Count -gt 0) { $frames | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $output 'frames.json') -Encoding utf8 }

# --- resumo por rodada ------------------------------------------------------
$summary = New-Object System.Collections.Generic.List[object]
$keys = New-Object System.Collections.Generic.List[string]
foreach ($line in ($text -split "`r?`n")) {
    if (-not $line.StartsWith('S ')) { continue }
    $pairs = @{}
    foreach ($token in ($line.Substring(2) -split '\s+')) {
        if ($token -match '^([A-Za-z0-9_]+)=(.*)$') {
            $pairs[$matches[1]] = $matches[2]
            if (-not $keys.Contains($matches[1])) { $keys.Add($matches[1]) }
        }
    }
    $summary.Add([pscustomobject]$pairs)
}
if ($summary.Count -gt 0) {
    $csv = Join-Path $output 'summary.csv'
    $header = ($keys -join ',')
    Set-Content -LiteralPath $csv -Value $header -Encoding utf8
    $rows = foreach ($row in $summary) {
        (($keys | ForEach-Object { $v = $row.$_; if ($null -eq $v) { '' } else { $v } }) -join ',')
    }
    Add-Content -LiteralPath $csv -Value $rows -Encoding utf8
}
$frameLines = ($text -split "`r?`n") | Where-Object { $_ -like 'F *' -or $_ -like 'D round=*' }
if ($frameLines) { Set-Content -LiteralPath (Join-Path $output 'events.log') -Value $frameLines -Encoding utf8 }

Write-Output "Rodadas: $($summary.Count)  Quadros: $($frames.Count)  Log: $(Join-Path $output 'serial.log')"
