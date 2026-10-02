param(
    [string]$Port = 'COM8',
    [ValidateRange(1, 3)][int]$Cycles = 3,
    [ValidateRange(20, 250)][int]$PulseMs = 100,
    [string]$OutputPath,
    [switch]$Execute
)

# Without -Execute this only displays the finite plan; it never opens a port.
$ErrorActionPreference = 'Stop'
$sets = @(
    @{ Name = 'fl'; Mask = 1 }, @{ Name = 'fr'; Mask = 2 },
    @{ Name = 'rl'; Mask = 4 }, @{ Name = 'rr'; Mask = 8 },
    @{ Name = 'flrr'; Mask = 9 }, @{ Name = 'frrl'; Mask = 6 }
)
$plan = @(for ($cycle = 1; $cycle -le $Cycles; $cycle++) {
    foreach ($set in $sets) {
        foreach ($duty in @(40, -40)) {
            [pscustomobject]@{ Cycle = $cycle; Set = $set.Name; Mask = $set.Mask;
                Duty = $duty; PulseMs = $PulseMs }
        }
    }
})
if (-not $Execute) {
    $plan | Format-Table -AutoSize
    Write-Host "Plan: $($plan.Count) pulses. Add -Execute to run after v4/v5/v6 upload/calibration."
    return
}

if ([string]::IsNullOrWhiteSpace($OutputPath)) {
    $captureDirectory = Join-Path (Split-Path -Parent $PSScriptRoot) 'captures'
    New-Item -ItemType Directory -Path $captureDirectory -Force | Out-Null
    $OutputPath = Join-Path $captureDirectory (
        'motor-response-batch-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.log')
}
$OutputPath = [System.IO.Path]::GetFullPath($OutputPath)
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200,
    [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.ReadBufferSize = 65536
$serial.WriteTimeout = 1000
$serial.NewLine = "`r`n"
$script:batchTail = ''
$script:batchLines = [System.Collections.Generic.Queue[string]]::new()
$writer = $null
$stream = $null

function Receive-BatchLines {
    $chunk = $serial.ReadExisting()
    if ($chunk.Length -eq 0) { return }
    $script:batchTail += $chunk
    while (($end = $script:batchTail.IndexOf("`n")) -ge 0) {
        $line = $script:batchTail.Substring(0, $end).TrimEnd([char]13)
        $script:batchTail = $script:batchTail.Substring($end + 1)
        $writer.WriteLine($line)
        $script:batchLines.Enqueue($line)
    }
    $writer.Flush()
}

function Send-BatchCommand([string]$Command) {
    Receive-BatchLines
    $script:batchLines.Clear() # Retain all bytes in the log; consume only new replies.
    $writer.WriteLine('#HOST,command=' + $Command)
    $writer.Flush()
    $serial.WriteLine($Command)
}

function Wait-BatchLine([string]$Pattern, [int]$TimeoutMs = 10000) {
    $waitClock = [System.Diagnostics.Stopwatch]::StartNew()
    while ($waitClock.ElapsedMilliseconds -lt $TimeoutMs) {
        Receive-BatchLines
        while ($script:batchLines.Count -gt 0) {
            $line = $script:batchLines.Dequeue()
            if ($line.StartsWith('ERR ') -or
                $line -match '^#DIAG,(aborted|stopped|abort_reason=)') {
                throw "Firmware stopped/rejected the test: $line"
            }
            if ($line -match $Pattern) { return $line }
        }
        Start-Sleep -Milliseconds 10
    }
    throw "TTL reply timeout: $Pattern"
}

function Get-BatchFields([string]$Line) {
    $fields = @{}
    foreach ($part in $Line.Split(',')) {
        $pair = $part.Split('=', 2)
        if ($pair.Length -eq 2) { $fields[$pair[0]] = $pair[1] }
    }
    return $fields
}

function Assert-BatchOff {
    Send-BatchCommand 'diag response status'
    $status = Get-BatchFields (Wait-BatchLine '^#RESPONSE,version=[456],mode=')
    if ($status.mode -ne '1' -or $status.lease -ne '0' -or
        $status.outputs_off -ne '1' -or $status.blocking_fault -ne '0x00000000' -or
        $status.max_motors -ne '2' -or $status.max_percent -ne '40' -or
        [int]$status.runtime_max_percent -lt 40 -or [int]$status.runtime_max_percent -gt 50 -or
        [int]$status.max_ms -lt $PulseMs) {
        throw 'Expected v4/v5/v6, output OFF, no blocking fault, fixed 40% response cap and runtime cap 40..50%.'
    }
}

try {
    $stream = [System.IO.File]::Open($OutputPath, [System.IO.FileMode]::CreateNew,
        [System.IO.FileAccess]::Write, [System.IO.FileShare]::Read)
    $writer = [System.IO.StreamWriter]::new($stream, [System.Text.UTF8Encoding]::new($false))
    $serial.Open()
    Write-Host "Logging $Port -> $OutputPath"
    Assert-BatchOff
    $writer.WriteLine("#BATCH,begin,cycles=$Cycles,pulses=$($plan.Count),percent=40,pulse_ms=$PulseMs")
    $completed = 0
    foreach ($trial in $plan) {
        Send-BatchCommand 'diag trace on'
        Send-BatchCommand 'diag response arm'
        $null = Wait-BatchLine '^#RESPONSE,permit=ONE_COMMAND_WITHIN_5s,'
        Send-BatchCommand "diag response $($trial.Set) $($trial.Duty) $PulseMs"
        $request = Get-BatchFields (Wait-BatchLine '^#RESPONSE,run=\d+,mask=')
        if ($request.mask -ne [string]$trial.Mask -or
            [int]$request.requested_permille -ne ($trial.Duty * 10) -or
            [int]$request.pulse_ms -ne $PulseMs) {
            throw 'Firmware request disagrees with the batch plan.'
        }
        $run = [int]$request.run
        $null = Wait-BatchLine "^#DIAG,response_complete,run=$run,"
        Assert-BatchOff
        # Save the complete 100 Hz raw ring before the next run replaces it.
        Send-BatchCommand 'diag trace off'
        Send-BatchCommand 'diag dump'
        $null = Wait-BatchLine "^#DIAG,dump_complete,run=$run," 15000
        $completed++
        $writer.WriteLine("#BATCH,trial_complete,run=$run,cycle=$($trial.Cycle),set=$($trial.Set),duty=$($trial.Duty)")
        $writer.Flush()
        Write-Host "$completed/$($plan.Count): cycle $($trial.Cycle), $($trial.Set), $($trial.Duty)% x $PulseMs ms"
    }
    $writer.WriteLine("#BATCH,complete,pulses=$completed,outputs=OFF")
    Write-Host "Completed $completed pulses; all outputs OFF. Analyze the saved log."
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
    if ($null -ne $writer -and $script:batchTail.Length -gt 0) {
        $writer.WriteLine($script:batchTail)
    }
    if ($null -ne $writer) { $writer.Dispose() }
    elseif ($null -ne $stream) { $stream.Dispose() }
}
