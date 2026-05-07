param(
    [Parameter(Mandatory = $true)]
    [string]$ExperimentDir,

    [string[]]$AcceptedClass = @('valid')
)

$ErrorActionPreference = 'Stop'

function Add-Section {
    param(
        [System.Collections.Generic.List[string]]$Lines,
        [string]$Title
    )
    $Lines.Add("")
    $Lines.Add("## $Title")
    $Lines.Add("")
}

function Add-Lines {
    param(
        [System.Collections.Generic.List[string]]$Target,
        [object[]]$Lines
    )
    foreach ($line in $Lines) {
        $Target.Add([string]$line)
    }
}

function Invoke-LogSummary {
    param(
        [string[]]$Logs,
        [string[]]$IncludeClass,
        [switch]$SummaryByConfig
    )

    $repo = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
    $script = Join-Path $repo 'tools\summarize_slam_logs.ps1'
    if ($SummaryByConfig) {
        return & $script -Path $Logs -IncludeClass $IncludeClass -SummaryByConfig
    }
    return & $script -Path $Logs -IncludeClass $IncludeClass
}

function Get-Average {
    param(
        [object[]]$Rows,
        [string]$Property
    )
    $values = @(
        $Rows |
            ForEach-Object { $_.$Property } |
            Where-Object { $null -ne $_ -and -not ($_ -is [string] -and $_ -eq '') } |
            ForEach-Object { [double]$_ }
    )
    if ($values.Count -eq 0) {
        return $null
    }
    return ($values | Measure-Object -Average).Average
}

function Get-PlyAggregateRows {
    param([string]$Root)

    $allRows = @()
    foreach ($csv in Get-ChildItem -Path $Root -Recurse -Filter 'ply_compare.csv') {
        $caseName = $csv.Directory.Name
        if ($caseName -match '^\d+_(.+)$') {
            $caseName = $Matches[1]
        }
        foreach ($row in Import-Csv -LiteralPath $csv.FullName) {
            $row | Add-Member -NotePropertyName Case -NotePropertyValue $caseName -Force
            $row | Add-Member -NotePropertyName ReferenceName -NotePropertyValue ([System.IO.Path]::GetFileName($row.reference)) -Force
            $allRows += $row
        }
    }

    foreach ($group in ($allRows | Group-Object Case, ReferenceName | Sort-Object Name)) {
        $items = @($group.Group)
        $first = $items[0]
        [pscustomobject][ordered]@{
            Case = $first.Case
            Reference = $first.ReferenceName
            Samples = $items.Count
            AlignMode = $first.align_mode
            Sigma = $first.sigma_threshold
            AvgScale = Get-Average -Rows $items -Property transform_scale
            AvgIcpInlier = Get-Average -Rows $items -Property icp_inlier_fraction
            AvgS2RRawRMSE = Get-Average -Rows $items -Property source_to_ref_raw_rmse
            AvgS2RKeep = Get-Average -Rows $items -Property source_to_ref_sigma_kept_fraction
            AvgS2RMean = Get-Average -Rows $items -Property source_to_ref_mean
            AvgS2RRMSE = Get-Average -Rows $items -Property source_to_ref_rmse
            AvgS2RP95 = Get-Average -Rows $items -Property source_to_ref_p95
            AvgS2RP99 = Get-Average -Rows $items -Property source_to_ref_p99
            AvgS2RWithin020 = Get-Average -Rows $items -Property source_to_ref_within_0_20
            AvgR2SRawRMSE = Get-Average -Rows $items -Property ref_to_source_raw_rmse
            AvgR2SKeep = Get-Average -Rows $items -Property ref_to_source_sigma_kept_fraction
            AvgR2SMean = Get-Average -Rows $items -Property ref_to_source_mean
            AvgR2SRMSE = Get-Average -Rows $items -Property ref_to_source_rmse
            AvgR2SP95 = Get-Average -Rows $items -Property ref_to_source_p95
            AvgR2SWithin020 = Get-Average -Rows $items -Property ref_to_source_within_0_20
            AvgIcpRMSE = Get-Average -Rows $items -Property icp_rmse
        }
    }
}

function ConvertTo-MarkdownTable {
    param(
        [object[]]$Rows,
        [string[]]$Headers
    )

    $lines = New-Object System.Collections.Generic.List[string]
    $lines.Add("| $($Headers -join ' | ') |")
    $lines.Add("|$((($Headers | ForEach-Object { '---' }) -join '|'))|")
    foreach ($row in $Rows) {
        $values = foreach ($header in $Headers) {
            $value = $row.$header
            if ($null -eq $value) {
                ''
            } elseif ($value -is [double]) {
                '{0:N6}' -f $value
            } else {
                "$value"
            }
        }
        $lines.Add("| $($values -join ' | ') |")
    }
    return $lines
}

$root = (Resolve-Path $ExperimentDir).Path
$logs = @(Get-ChildItem -Path $root -Recurse -Filter 'log_*.log' | ForEach-Object { $_.FullName })
$report = New-Object System.Collections.Generic.List[string]
$report.Add("# SLAM Grouping Experiment Report")
$report.Add("")
$report.Add("- Generated: $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')")
$report.Add("- ExperimentDir: $root")
$report.Add("- AcceptedClass: $($AcceptedClass -join ', ')")

Add-Section -Lines $report -Title 'Run Inventory'
if (Test-Path -LiteralPath (Join-Path $root 'runs.csv')) {
    $runs = Import-Csv -LiteralPath (Join-Path $root 'runs.csv')
    Add-Lines -Target $report -Lines (ConvertTo-MarkdownTable -Rows $runs -Headers @('Round', 'Case', 'ExitCode', 'DurationSeconds', 'Directory', 'Log'))
} else {
    $report.Add("No runs.csv found.")
}

Add-Section -Lines $report -Title 'Log Summary'
if ($logs.Count -gt 0) {
    Add-Lines -Target $report -Lines (Invoke-LogSummary -Logs $logs -IncludeClass @('valid', 'borderline', 'invalid', 'unknown'))
} else {
    $report.Add("No log files found.")
}

Add-Section -Lines $report -Title 'All Samples By Config'
if ($logs.Count -gt 0) {
    Add-Lines -Target $report -Lines (Invoke-LogSummary -Logs $logs -IncludeClass @('valid', 'borderline', 'invalid', 'unknown') -SummaryByConfig)
} else {
    $report.Add("No log files found.")
}

Add-Section -Lines $report -Title 'Accepted Samples By Config'
if ($logs.Count -gt 0) {
    Add-Lines -Target $report -Lines (Invoke-LogSummary -Logs $logs -IncludeClass $AcceptedClass -SummaryByConfig)
} else {
    $report.Add("No log files found.")
}

Add-Section -Lines $report -Title 'PLY Reference Comparison'
$plyRows = @(Get-PlyAggregateRows -Root $root)
if ($plyRows.Count -gt 0) {
    Add-Lines -Target $report -Lines (ConvertTo-MarkdownTable -Rows $plyRows -Headers @('Case', 'Reference', 'Samples', 'AlignMode', 'Sigma', 'AvgScale', 'AvgIcpInlier', 'AvgS2RKeep', 'AvgS2RRawRMSE', 'AvgS2RMean', 'AvgS2RRMSE', 'AvgS2RP95', 'AvgS2RP99', 'AvgS2RWithin020', 'AvgR2SKeep', 'AvgR2SRawRMSE', 'AvgR2SMean', 'AvgR2SRMSE', 'AvgR2SP95', 'AvgR2SWithin020', 'AvgIcpRMSE'))
} else {
    $report.Add("No ply_compare.csv files found. Provide -ReferencePly to run_slam_experiments.ps1 to enable geometry comparison.")
}

Add-Section -Lines $report -Title 'Interpretation Checklist'
$report.Add("- Precision improvement requires lower PLY RMSE/p95/p99 against the high-precision references on accepted samples.")
$report.Add("- Lower selectedPairs alone is not a precision win; it is only cost/noise reduction unless geometry metrics improve.")
$report.Add("- Internal consistency requires connected group-pair graphs, high validGroupCoverage, retained long-range valid weight, and non-worsening errPerWeight.")
$report.Add("- Stability requires low standard deviation/variance for finalError, ICP successRate, and relocFailure across repeated runs.")
$report.Add("- If a strategy improves geometry but creates invalid/borderline tracking logs, treat it as unstable until repeated valid samples confirm it.")
$report.Add("- Compare rankings across all reference PLYs; a strategy that only wins on one reference is not yet robust.")

$reportPath = Join-Path $root 'report.md'
$report | Set-Content -LiteralPath $reportPath -Encoding UTF8
Write-Host "Report written: $reportPath"
