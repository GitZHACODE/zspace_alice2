#requires -Version 7.0
# Re-run the same native assembly without any aligned ring metadata.
# Reference must be a Harmonic run made with ALICE_DUMP_TARGETS=1.
param(
    [Parameter(Mandatory)][string]$Alice,
    [Parameter(Mandatory)][string]$Project,
    [Parameter(Mandatory)][string]$Reference,
    [Parameter(Mandatory)][string]$Output
)
$ErrorActionPreference = 'Stop'
$Alice = (Resolve-Path -LiteralPath $Alice).Path
$Project = (Resolve-Path -LiteralPath $Project).Path
$Reference = (Resolve-Path -LiteralPath $Reference).Path
if (Test-Path -LiteralPath $Output) { throw "Choose a new output directory" }
$job = Get-Content -LiteralPath "$Project/job.json" -Raw | ConvertFrom-Json
$blocks = $job.parts.id | Sort-Object -Unique
if (!$blocks) { throw "Missing parts" }
foreach ($part in $job.parts) {
    if (!$part.guides) { throw "Missing physical boundary guides for block $($part.id)" }
    $part.PSObject.Properties.Remove('rim')
    $part.PSObject.Properties.Remove('rows')
}
$Output = (New-Item -ItemType Directory -Path $Output).FullName
$job | ConvertTo-Json -Depth 80 -Compress | Set-Content -LiteralPath "$Output/job.json" -Encoding utf8NoBOM
foreach ($id in $blocks) {
    $block = 'B{0:D3}' -f $id
    $target = New-Item -ItemType Directory -Path "$Output/solver/$block"
    Copy-Item -LiteralPath "$Project/solver/$block/input.usda" -Destination $target.FullName
}
$previous = $env:ALICE_DUMP_TARGETS
try {
    $env:ALICE_DUMP_TARGETS = '1'
    & $Alice --slice-assembly run $Output "$Output/Harmonic" Harmonic
    if ($LASTEXITCODE -ne 0) { throw "Assembly failed with exit code $LASTEXITCODE" }
} finally {
    $env:ALICE_DUMP_TARGETS = $previous
}
$files = @('joints.csv')
foreach ($id in $blocks) {
    $files += 'B{0:D3}.bin' -f $id
    $files += 'B{0:D3}.layers' -f $id
}
foreach ($file in $files) {
    if ((Get-FileHash -LiteralPath "$Output/Harmonic/$file").Hash -ne
        (Get-FileHash -LiteralPath "$Reference/$file").Hash) {
        throw "Harmonic output changed for $file"
    }
}
Write-Output "Matched $($files.Count) files across $($blocks.Count) blocks without rim or rows"
