param(
    [int]$Repeat = 1,
    [string[]]$Cases = @('no-cap', 'cap80', 'bandTopK-d70'),
    [string]$OutputRoot = 'dist\experiments',
    [string[]]$ReferencePly = @(),
    [switch]$Build,
    [string]$ExePath = 'dist\bin\Release\SlamSample.exe'
)

$ErrorActionPreference = 'Stop'

function Set-CaseEnvironment {
    param([string]$Case)

    $env:SLAM_DIRECT_CENTER_DIFF_THR = '30'
    $env:SLAM_DIRECT_ANGLE_DIFF_THR = '60'
    Remove-Item Env:\SLAM_PAIR_DISTANCE_CAP -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_BAND_TOPK_POLICY -ErrorAction SilentlyContinue

    switch ($Case) {
        'no-cap' { }
        'cap80' { $env:SLAM_PAIR_DISTANCE_CAP = '80' }
        'bandTopK-d70' { $env:SLAM_PAIR_BAND_TOPK_POLICY = 'd70_all_d80_k5' }
        default { throw "Unknown case '$Case'. Supported cases: no-cap, cap80, bandTopK-d70" }
    }
}

$Cases = @(
    $Cases |
        ForEach-Object { $_ -split ',' } |
        ForEach-Object { $_.Trim() } |
        Where-Object { $_ }
)
$supportedCases = @('no-cap', 'cap80', 'bandTopK-d70')
foreach ($case in $Cases) {
    if ($supportedCases -notcontains $case) {
        throw "Unknown case '$case'. Supported cases: $($supportedCases -join ', ')"
    }
}

function Copy-IfExists {
    param(
        [string]$Path,
        [string]$Destination
    )

    if (Test-Path -LiteralPath $Path) {
        Copy-Item -LiteralPath $Path -Destination $Destination -Force
    }
}

$repo = (Resolve-Path '.').Path
$exe = Resolve-Path $ExePath
$runStamp = Get-Date -Format 'yyyyMMdd_HHmmss'
$runRoot = Join-Path (Join-Path $repo $OutputRoot) $runStamp
New-Item -ItemType Directory -Force -Path $runRoot | Out-Null

if ($Build) {
    cmake --build dist/build/x64 --config Release --target SlamSample
}

$records = @()

for ($round = 1; $round -le $Repeat; ++$round) {
    foreach ($case in $Cases) {
        Set-CaseEnvironment -Case $case
        $caseDir = Join-Path $runRoot ("{0:D2}_{1}" -f $round, $case)
        New-Item -ItemType Directory -Force -Path $caseDir | Out-Null
        $consolePath = Join-Path $caseDir 'console.log'
        $before = Get-Date

        Write-Host "=== RUN round=$round case=$case started $($before.ToString('yyyy-MM-dd HH:mm:ss')) ==="
        Push-Location $repo
        try {
            & $exe *> $consolePath
            $exitCode = $LASTEXITCODE
        } finally {
            Pop-Location
        }
        $after = Get-Date

        $log = Get-ChildItem -Path $repo -Filter 'log_*.log' |
            Where-Object { $_.LastWriteTime -ge $before.AddSeconds(-2) } |
            Sort-Object LastWriteTime -Descending |
            Select-Object -First 1

        if ($null -ne $log) {
            Copy-Item -LiteralPath $log.FullName -Destination (Join-Path $caseDir $log.Name) -Force
        }
        Copy-IfExists -Path (Join-Path $repo 'AftOptFront.ply') -Destination (Join-Path $caseDir 'AftOptFront.ply')
        Copy-IfExists -Path (Join-Path $repo 'AftOptBack.ply') -Destination (Join-Path $caseDir 'AftOptBack.ply')
        Copy-IfExists -Path (Join-Path $repo 'Paused.ply') -Destination (Join-Path $caseDir 'Paused.ply')
        Copy-IfExists -Path (Join-Path $repo 'PausedBfOpt.ply') -Destination (Join-Path $caseDir 'PausedBfOpt.ply')

        $record = [pscustomobject]@{
            Round = $round
            Case = $case
            ExitCode = $exitCode
            DurationSeconds = [int](($after - $before).TotalSeconds)
            Directory = $caseDir
            Log = if ($null -ne $log) { Join-Path $caseDir $log.Name } else { '' }
        }
        $records += $record

        if ($ReferencePly.Count -gt 0 -and (Test-Path -LiteralPath (Join-Path $caseDir 'AftOptFront.ply'))) {
            $compareCsv = Join-Path $caseDir 'ply_compare.csv'
            python (Join-Path $repo 'tools\compare_ply_to_reference.py') `
                --source (Join-Path $caseDir 'AftOptFront.ply') `
                --reference $ReferencePly `
                --format csv > $compareCsv
        }

        Write-Host "=== RUN round=$round case=$case finished exit=$exitCode duration=$([int](($after-$before).TotalSeconds))s dir=$caseDir ==="
    }
}

$records | Export-Csv -Path (Join-Path $runRoot 'runs.csv') -NoTypeInformation -Encoding UTF8

$logs = Get-ChildItem -Path $runRoot -Recurse -Filter 'log_*.log' | ForEach-Object { $_.FullName }
if ($logs.Count -gt 0) {
    & (Join-Path $repo 'tools\summarize_slam_logs.ps1') -Path $logs |
        Set-Content -Path (Join-Path $runRoot 'log_summary.md') -Encoding UTF8
    & (Join-Path $repo 'tools\summarize_slam_logs.ps1') -Path $logs -Format csv |
        Set-Content -Path (Join-Path $runRoot 'log_summary.csv') -Encoding UTF8
    & (Join-Path $repo 'tools\summarize_slam_logs.ps1') -Path $logs -SummaryByConfig |
        Set-Content -Path (Join-Path $runRoot 'log_summary_by_config_all.md') -Encoding UTF8
    & (Join-Path $repo 'tools\summarize_slam_logs.ps1') -Path $logs -IncludeClass valid -SummaryByConfig |
        Set-Content -Path (Join-Path $runRoot 'log_summary_by_config_valid.md') -Encoding UTF8
}

& (Join-Path $repo 'tools\generate_experiment_report.ps1') -ExperimentDir $runRoot

Write-Host "Experiment artifacts: $runRoot"
