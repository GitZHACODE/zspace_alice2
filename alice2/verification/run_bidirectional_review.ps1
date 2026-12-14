param(
    [string]$InputUsd = '\\zaha-hadid.com\Data\Projects\4163_Carbcomn\4163_Codex\shared-assets\slicer_inputs\example_facetags_3-6.usda',
    [string]$BuildDirectory = (Join-Path $PSScriptRoot '../build_bidirectional'),
    [string]$Python = 'python',
    [int]$Runs = 3,
    [double]$CorrectionMilliseconds = 10000,
    [int]$Threads = 20
)

$ErrorActionPreference = 'Stop'
$build = (Resolve-Path -LiteralPath $BuildDirectory).Path
$runtime = Join-Path $build 'bin/Release'
$review = Join-Path $build 'review'
$inputFile = (Resolve-Path -LiteralPath $InputUsd).ProviderPath
$runner = Join-Path $runtime 'alice2_bidirectional_review.exe'
if (-not (Test-Path -LiteralPath $runner)) { throw "Build the native review runner first: $runner" }
if ($Runs -lt 1 -or $Threads -lt 1 -or $CorrectionMilliseconds -le 0) { throw 'Runs, threads and correction budget must be positive.' }
New-Item -ItemType Directory -Path $review -Force | Out-Null
Write-Output "Actual input SHA256: $((Get-FileHash -LiteralPath $inputFile -Algorithm SHA256).Hash)"

# Run the same executable serially. Diagnostic auditing follows all timed runs.
Push-Location -LiteralPath $runtime
try {
    foreach ($mode in @('baseline', 'joint', 'lagged')) {
        $prefix = Join-Path $review "actual-$mode-final"
        $startedUtc = [DateTime]::UtcNow
        & $runner $inputFile $prefix $mode $Runs $CorrectionMilliseconds $Threads *> "$prefix.log"
        $nativeExit = $LASTEXITCODE
        if (-not (Test-Path -LiteralPath "$prefix-runs.json")) { throw "$mode produced no measurement record; inspect $prefix.log" }
        if ((Get-Item -LiteralPath "$prefix-runs.json").LastWriteTimeUtc -lt $startedUtc.AddSeconds(-1)) { throw "$mode did not refresh its measurement record." }
        $record = Get-Content -LiteralPath "$prefix-runs.json" -Raw | ConvertFrom-Json
        if ($record.runs.Count -ne $Runs) { throw "$mode produced an incomplete measurement record." }
        $times = @($record.runs | ForEach-Object { [math]::Round($_.pipelineMs / 1000, 3) }) -join ', '
        Write-Output "$mode native exit=$nativeExit; pipeline seconds=$times; stageSuccess=$($record.runs.success -join ', ')"
        # Exit 1 with complete geometry records is an explicit failed height experiment.
        if ($nativeExit -ne 0 -and $nativeExit -ne 1) { throw "$mode exited unexpectedly: $nativeExit" }
    }
    foreach ($mode in @('baseline', 'joint', 'lagged')) {
        $prefix = Join-Path $review "actual-$mode-final"
        & $Python (Join-Path $PSScriptRoot 'bidirectional_independent_audit.py') "$prefix-run0.json" "$prefix-audit.json" --baseline (Join-Path $review 'actual-baseline-final-run0.json') *> "$prefix-audit.log"
        if ($LASTEXITCODE -ne 0) { throw "$mode independent audit failed; inspect $prefix-audit.log" }
        Write-Output "$mode independent target/chord audit saved."
    }
} finally { Pop-Location }
Write-Output "Evidence directory: $review"
