param(
    [Parameter(Mandatory = $true)][string]$Port,
    [ValidateRange(1, 3600)][int]$Seconds = 120,
    [string]$Command = "diag status",
    [string]$OutputPath,
    [switch]$Quiet
)

$ErrorActionPreference = "Stop"
if ([string]::IsNullOrWhiteSpace($OutputPath)) {
    $captureDirectory = Join-Path (Split-Path -Parent $PSScriptRoot) "captures"
    if (-not (Test-Path -LiteralPath $captureDirectory)) {
        New-Item -ItemType Directory -Path $captureDirectory | Out-Null
    }
    $captureName = "stm32-diag-" + (Get-Date -Format "yyyyMMdd-HHmmss-fff") + ".log"
    $OutputPath = Join-Path $captureDirectory $captureName
}
$OutputPath = [System.IO.Path]::GetFullPath($OutputPath)
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200,
    [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.ReadBufferSize = 65536
$serial.WriteTimeout = 1000
$serial.NewLine = "`r`n"
$stream = $null
$writer = $null
try {
    # CreateNew prevents accidental replacement of an existing capture.
    $stream = [System.IO.File]::Open($OutputPath, [System.IO.FileMode]::CreateNew,
        [System.IO.FileAccess]::Write, [System.IO.FileShare]::Read)
    $writer = [System.IO.StreamWriter]::new($stream, [System.Text.UTF8Encoding]::new($false))
    $serial.Open()
    Write-Host "Capturing $Port for $Seconds seconds -> $OutputPath"
    $serial.WriteLine("diag trace on")
    if (-not [string]::IsNullOrWhiteSpace($Command)) { $serial.WriteLine($Command) }
    $captureClock = [System.Diagnostics.Stopwatch]::StartNew()
    while ($captureClock.Elapsed.TotalSeconds -lt $Seconds) {
        $chunk = $serial.ReadExisting()
        if ($chunk.Length -gt 0) {
            $writer.Write($chunk)
            $writer.Flush()
            if (-not $Quiet) { [Console]::Write($chunk) }
        }
        Start-Sleep -Milliseconds 20
    }
}
finally {
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
    if ($null -ne $writer) { $writer.Dispose() }
    elseif ($null -ne $stream) { $stream.Dispose() }
}
