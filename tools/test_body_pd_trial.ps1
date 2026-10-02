# Host-only parser/receiver checks. Never constructs or opens a SerialPort.
$ErrorActionPreference = 'Stop'
$taskTokens = $null
$taskErrors = $null
$taskAst = [System.Management.Automation.Language.Parser]::ParseFile(
    (Join-Path $PSScriptRoot 'run_body_pd_trial.ps1'), [ref]$taskTokens, [ref]$taskErrors)
if ($taskErrors.Count -ne 0) { throw ($taskErrors | Out-String) }
$taskFunctions = $taskAst.FindAll({ param($n)
    $n -is [System.Management.Automation.Language.FunctionDefinitionAst]
}, $true)
foreach ($taskFunction in $taskFunctions) {
    . ([scriptblock]::Create($taskFunction.Extent.Text))
}
$script:feedbackTail = ''
$script:feedbackLines = [System.Collections.Generic.Queue[string]]::new()
$script:testFeedbackChunks = [System.Collections.Generic.Queue[string]]::new()
$script:testFeedbackCommands = [System.Collections.Generic.List[string]]::new()
$serial = [pscustomobject]@{}
$serial | Add-Member ScriptMethod ReadExisting {
    if ($script:testFeedbackChunks.Count -gt 0) { return $script:testFeedbackChunks.Dequeue() }
    return ''
}
$serial | Add-Member ScriptMethod WriteLine { param($line)
    $script:testFeedbackCommands.Add($line)
}
$writer = [System.IO.StringWriter]::new()
try {
    $script:testFeedbackChunks.Enqueue('B,1,0,')
    Receive-FeedbackLines
    if ($script:feedbackLines.Count -ne 0) { throw 'Partial serial row was emitted.' }
    $script:testFeedbackChunks.Enqueue("100`r`n#FEEDBACK,permit=ONE_COMMAND_WITHIN_5s,outputs_off=1`r`n")
    $reply = Wait-FeedbackLine '^#FEEDBACK,permit=' 100
    if ($reply -notmatch 'ONE_COMMAND' -or $writer.ToString() -notmatch 'B,1,0,100') {
        throw 'Fragmented serial rows were not restored and recorded.'
    }
    $fields = Get-FeedbackFields '#FEEDBACK,status,version=5,ready=1,outputs_off=1'
    if ($fields.version -ne '5' -or $fields.outputs_off -ne '1') { throw 'Status parse failed.' }
    foreach ($rejected in @('ERR feedback not ready', '#FEEDBACK,stopped,run=1', '#DIAG,aborted,run=1')) {
        $script:feedbackLines.Enqueue($rejected)
        $caught = $false
        try { $null = Wait-FeedbackLine '^#FEEDBACK,complete' 100 }
        catch { $caught = $_.Exception.Message.StartsWith('Firmware rejected/stopped') }
        if (-not $caught) { throw "Failure not propagated: $rejected" }
    }
    $script:feedbackLines.Enqueue('old_reply')
    Send-FeedbackCommand 'diag feedback status'
    if ($script:feedbackLines.Count -ne 0 -or $script:testFeedbackCommands.Count -ne 1 -or
        $script:testFeedbackCommands[0] -ne 'diag feedback status') { throw 'Command boundary failed.' }
    Write-Host 'Body PD script AST/mock receiver tests passed; no hardware/file access.'
}
finally { $writer.Dispose() }
