param(
    [string]$Port = 'COM8',
    [ValidateSet('once', 'p', 'pd')][string]$Mode = 'pd',
    [ValidateRange(100, 1000)][int]$RunMs = 1000,
    [ValidateRange(0.001, 10)][double]$Kp = 4.0,
    [ValidateRange(0, 1)][double]$Kd = 0.20,
    [ValidateRange(-1, 1)][double]$RollTarget = 0.5,
    [ValidateRange(-1, 1)][double]$PitchTarget = 0.0,
    [string]$OutputPath,
    [switch]$Execute
)

# One explicit finite trial only. No port, log file or movement without -Execute.
# Targets are degree offsets from the stationary calibrated body reference.
$ErrorActionPreference = 'Stop'
$trialMs = if ($Mode -eq 'once') { 100 } else { $RunMs }
$culture = [System.Globalization.CultureInfo]::InvariantCulture
$gainCommand = 'diag feedback gains ' + $Kp.ToString('0.###', $culture) +
    ' ' + $Kd.ToString('0.###', $culture)
$targetCommand = 'diag feedback target ' + $RollTarget.ToString('0.###', $culture) +
    ' ' + $PitchTarget.ToString('0.###', $culture)
if (-not $Execute) {
    $pulseCount = if ($Mode -eq 'once') { 1 } else { 2 }
    Write-Host "$Port v5/v6 TTL plan: $Mode, $trialMs ms active window, max $pulseCount x 20..100 ms pulses at +/-40%."
    Write-Host $gainCommand
    Write-Host $targetCommand
    Write-Host "No auto-calibration/repeat. Add -Execute only after upload, calibration and physical readiness."
    return
}

if ([string]::IsNullOrWhiteSpace($OutputPath)) {
    $captureDirectory = Join-Path (Split-Path -Parent $PSScriptRoot) 'captures'
    New-Item -ItemType Directory -Path $captureDirectory -Force | Out-Null
    $OutputPath = Join-Path $captureDirectory (
        'body-pd-trial-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.log')
}
$OutputPath = [System.IO.Path]::GetFullPath($OutputPath)
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200,
    [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.ReadBufferSize = 65536
$serial.WriteTimeout = 1000
$serial.NewLine = "`r`n"
$script:feedbackTail = ''
$script:feedbackLines = [System.Collections.Generic.Queue[string]]::new()
$writer = $null
$stream = $null

function Receive-FeedbackLines {
    $chunk = $serial.ReadExisting()
    if ($chunk.Length -eq 0) { return }
    $script:feedbackTail += $chunk
    while (($end = $script:feedbackTail.IndexOf("`n")) -ge 0) {
        $line = $script:feedbackTail.Substring(0, $end).TrimEnd([char]13)
        $script:feedbackTail = $script:feedbackTail.Substring($end + 1)
        $writer.WriteLine($line)
        $script:feedbackLines.Enqueue($line)
    }
    $writer.Flush()
}

function Send-FeedbackCommand([string]$Command) {
    Receive-FeedbackLines
    $script:feedbackLines.Clear()
    $writer.WriteLine('#HOST,command=' + $Command)
    $writer.Flush()
    $serial.WriteLine($Command)
}

function Wait-FeedbackLine([string]$Pattern, [int]$TimeoutMs = 8000) {
    $waitClock = [System.Diagnostics.Stopwatch]::StartNew()
    while ($waitClock.ElapsedMilliseconds -lt $TimeoutMs) {
        Receive-FeedbackLines
        while ($script:feedbackLines.Count -gt 0) {
            $line = $script:feedbackLines.Dequeue()
            if ($line.StartsWith('ERR ') -or
                $line -match '^#DIAG,(aborted|stopped|abort_reason=)' -or
                $line -match '^#FEEDBACK,stopped,') {
                throw "Firmware rejected/stopped the trial: $line"
            }
            if ($line -match $Pattern) { return $line }
        }
        Start-Sleep -Milliseconds 10
    }
    throw "TTL reply timeout: $Pattern"
}

function Get-FeedbackFields([string]$Line) {
    $fields = @{}
    foreach ($part in $Line.Split(',')) {
        $pair = $part.Split('=', 2)
        if ($pair.Length -eq 2) { $fields[$pair[0]] = $pair[1] }
    }
    return $fields
}

function Assert-FeedbackOff {
    Send-FeedbackCommand 'diag feedback status'
    $status = Get-FeedbackFields (Wait-FeedbackLine '^#FEEDBACK,status,version=[56],')
    if ($status.enabled -ne '1' -or $status.ready -ne '1' -or
        $status.window -ne '0' -or $status.outputs_off -ne '1' -or
        $status.max_motors -ne '2' -or $status.max_percent -ne '40' -or
        [int]$status.runtime_max_percent -lt 40 -or [int]$status.runtime_max_percent -gt 50 -or $status.max_pulses -ne '2' -or
        $status.max_on_ms -ne '200' -or [int]$status.max_run_ms -lt $trialMs) {
        throw 'Need v5/v6 TTL feedback ready, calibration, ACTIVE OFF, fixed 40% test cap and runtime cap 40..50%.'
    }
    return $status
}

try {
    $stream = [System.IO.File]::Open($OutputPath, [System.IO.FileMode]::CreateNew,
        [System.IO.FileAccess]::Write, [System.IO.FileShare]::Read)
    $writer = [System.IO.StreamWriter]::new($stream, [System.Text.UTF8Encoding]::new($false))
    $serial.Open()
    Write-Host "Logging $Port -> $OutputPath"
    $null = Assert-FeedbackOff
    Send-FeedbackCommand $gainCommand
    $null = Wait-FeedbackLine '^#FEEDBACK,configured=gains,'
    Send-FeedbackCommand $targetCommand
    $null = Wait-FeedbackLine '^#FEEDBACK,configured=target,'
    $configured = Assert-FeedbackOff
    Send-FeedbackCommand 'diag trace on'
    $null = Wait-FeedbackLine '^#DIAG,trace=1'
    Send-FeedbackCommand 'diag feedback arm'
    $null = Wait-FeedbackLine '^#FEEDBACK,permit=ONE_COMMAND_WITHIN_5s,'
    Send-FeedbackCommand "diag feedback $Mode $trialMs"
    $request = Get-FeedbackFields (Wait-FeedbackLine '^#FEEDBACK,begin,run=')
    $expectedMode = @{ once = 0; p = 1; pd = 2 }[$Mode]
    if ($request.mode -ne [string]$expectedMode -or $request.run_ms -ne [string]$trialMs -or
        $request.kp_milli -ne $configured.kp_milli -or $request.kd_milli -ne $configured.kd_milli -or
        $request.target_roll_mdeg -ne $configured.target_roll_mdeg -or
        $request.target_pitch_mdeg -ne $configured.target_pitch_mdeg -or
        $request.cal_id -ne $configured.cal_id) {
        throw 'Firmware trial request disagrees with the confirmed configuration.'
    }
    $run = [int]$request.run
    $complete = Wait-FeedbackLine "^#FEEDBACK,complete,run=$run,"
    $null = Assert-FeedbackOff
    Send-FeedbackCommand 'diag trace off'
    $null = Wait-FeedbackLine '^#DIAG,trace=0'
    Send-FeedbackCommand 'diag dump'
    $null = Wait-FeedbackLine "^#DIAG,dump_complete,run=$run," 15000
    $writer.WriteLine("#HOST,trial_saved,run=$run,outputs=OFF,no_repeat")
    $writer.Flush()
    Write-Host $complete
    Write-Host 'One trial saved; outputs OFF. Inspect B/R and raw D/E/C/S before choosing the next gains.'
}
finally {
    if ($serial.IsOpen) {
        try {
            $serial.WriteLine('diag stop')
            $serial.WriteLine('diag trace on')
        } catch { Write-Warning "Final stop could not be sent: $_" }
        $serial.Close()
    }
    $serial.Dispose()
    if ($null -ne $writer -and $script:feedbackTail.Length -gt 0) {
        $writer.WriteLine($script:feedbackTail)
    }
    if ($null -ne $writer) { $writer.Dispose() }
    elseif ($null -ne $stream) { $stream.Dispose() }
}
