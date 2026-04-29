param(
    [string[]]$Path,

    [ValidateSet('markdown', 'csv')]
    [string]$Format = 'markdown',

    [ValidateSet('valid', 'borderline', 'invalid', 'unknown')]
    [string[]]$IncludeClass = @('valid', 'borderline', 'invalid', 'unknown'),

    [switch]$SummaryByConfig
)

$ErrorActionPreference = 'Stop'

function Get-RunClass {
    param(
        [Nullable[double]]$FinalError,
        [Nullable[double]]$IcpSuccessRate,
        [Nullable[int]]$RelocFailure
    )

    if ($null -eq $FinalError -or $null -eq $IcpSuccessRate) {
        return 'unknown'
    }
    if ($FinalError -ge 0.01 -or $IcpSuccessRate -lt 85.0) {
        return 'invalid'
    }
    if ($IcpSuccessRate -lt 88.0 -or ($null -ne $RelocFailure -and $RelocFailure -ge 10)) {
        return 'borderline'
    }
    return 'valid'
}

function Get-ConfigLabel {
    param([string[]]$Lines)

    $hasBandTopK = $false
    $hasCap80 = $false
    $hasCap70 = $false

    foreach ($line in $Lines) {
        if ($line -match 'band-topk applied: policy=([^,\s]+)') {
            $hasBandTopK = $true
            return "bandTopK=$($Matches[1])"
        }
        if ($line -match 'distance-cap applied: cap=80\b') {
            $hasCap80 = $true
        }
        if ($line -match 'distance-cap applied: cap=70\b') {
            $hasCap70 = $true
        }
    }

    if ($hasCap80) { return 'cap80' }
    if ($hasCap70) { return 'cap70' }
    return 'no-cap'
}

function Summarize-Log {
    param([System.IO.FileInfo]$File)

    $lines = Get-Content -LiteralPath $File.FullName
    $summaryLines = $lines | Where-Object { $_ -match 'OnePerGroupPair::update summary:' }
    $pairDiagLines = $lines | Where-Object { $_ -match 'PairDiagnostics summary:' }
    $iterLines = $lines | Where-Object { $_ -match 'iter \d+:\s+\terror:' }
    $globalLine = $lines | Where-Object { $_ -match 'Global optimization completed:' } | Select-Object -Last 1
    $poseLine = $lines | Where-Object { $_ -match 'Meaningful pose deltas =' } | Select-Object -Last 1
    $poseDeltaLine = $lines | Where-Object { $_ -match 'PoseDeltaDiagnostics' } | Select-Object -Last 1
    $coverageLine = $lines | Where-Object { $_ -match 'PairDiagnostics group-pair coverage:' } | Select-Object -Last 1
    $graphLine = $lines | Where-Object { $_ -match 'PairDiagnostics constraint graph:' } | Select-Object -Last 1
    $degreeLine = $lines | Where-Object { $_ -match 'PairDiagnostics constraint graph degree:' } | Select-Object -Last 1
    $groupPairSummaryLine = $lines | Where-Object { $_ -match 'PairDiagnostics group-pair summary:' } | Select-Object -Last 1
    $qualityBucketLines = $lines | Where-Object { $_ -match 'PairDiagnostics quality bucket' }
    $refusionLine = $lines | Where-Object { $_ -match 'Clean re-fusion finished in' } | Select-Object -Last 1
    $icpLine = $lines | Where-Object { $_ -match 'ICP_SUMMARY' } | Select-Object -Last 1
    $capLine = $lines | Where-Object { $_ -match 'distance-cap applied:' } | Select-Object -Last 1
    $bandLine = $lines | Where-Object { $_ -match 'band-topk applied:' } | Select-Object -Last 1

    $firstSummary = $summaryLines | Select-Object -First 1
    $lastSummary = $summaryLines | Select-Object -Last 1
    $diagForMetrics = $pairDiagLines | Select-Object -Skip 1 -First 1
    if ($null -eq $diagForMetrics) {
        $diagForMetrics = $pairDiagLines | Select-Object -First 1
    }
    $lastIter = $iterLines | Select-Object -Last 1

    $result = [ordered]@{
        Log = $File.Name
        Config = Get-ConfigLabel -Lines $lines
        Class = 'unknown'
        Frames = $null
        GroupPairs = $null
        RawSelected = $null
        KeptSelected = $null
        DroppedSelected = 0
        ValidPairs = $null
        ValidRatio = $null
        ValidWeight = $null
        PairErrPerWeight = $null
        ValidGroupPairs = $null
        NoValidGroupPairs = $null
        LongRangeSelected = 0
        LongRangeValid = 0
        LongRangeValidWeight = 0
        LongRangeValidGroupPairs = 0
        LongRangeErrPerWeight = $null
        Over80Selected = 0
        Over80Valid = 0
        Over80ValidWeight = 0
        FinalError = $null
        PoseChanged = $null
        PoseTransP95 = $null
        PoseRotP95 = $null
        ValidGroupCoverage = $null
        GraphComponents = $null
        GraphLargestPct = $null
        GraphDegreeAvg = $null
        GraphDegreeP95 = $null
        GraphDegreeMax = $null
        RefusionMs = $null
        IcpSuccessRate = $null
        RelocFailure = $null
    }

    if ($firstSummary -match 'groupPairs=(\d+).+rawSelectedPairs=(\d+), selectedPairs=(\d+)') {
        $result.GroupPairs = [int]$Matches[1]
        $result.RawSelected = [int]$Matches[2]
        $result.KeptSelected = [int]$Matches[3]
    }
    if ($capLine -match 'droppedSelectedPairs=(\d+)') {
        $result.DroppedSelected = [int]$Matches[1]
    }
    if ($bandLine -match 'droppedSelectedPairs=(\d+)') {
        $result.DroppedSelected = [int]$Matches[1]
    }
    if ($lastSummary -match 'rawSelectedPairs=(\d+), selectedPairs=(\d+)') {
        $result.RawSelected = [int]$Matches[1]
        $result.KeptSelected = [int]$Matches[2]
    }
    if ($diagForMetrics -match 'validPairs=(\d+), validRatio=([0-9.]+)%.+weight=([0-9.]+), errPerWeight=([0-9.eE+-]+)') {
        $result.ValidPairs = [int]$Matches[1]
        $result.ValidRatio = [double]$Matches[2]
        $result.ValidWeight = [double]$Matches[3]
        $result.PairErrPerWeight = [double]$Matches[4]
    }
    if ($groupPairSummaryLine -match 'validGroupPairs=(\d+), noValidGroupPairs=(\d+)') {
        $result.ValidGroupPairs = [int]$Matches[1]
        $result.NoValidGroupPairs = [int]$Matches[2]
    }
    $longRangeErr = 0.0
    foreach ($line in $qualityBucketLines) {
        if ($line -match 'quality bucket ([^:]+): selected=(\d+), valid=(\d+), validRatio=([0-9.]+)%, validWeight=([0-9.eE+-]+), errPerWeight=([0-9.eE+-]+), validGroupPairs=(\d+)') {
            $label = $Matches[1]
            $selected = [int]$Matches[2]
            $valid = [int]$Matches[3]
            $weight = [double]$Matches[5]
            $errPerWeight = [double]$Matches[6]
            $validGroupPairs = [int]$Matches[7]
            if ($label -eq 'd60_80' -or $label -eq 'd80_inf') {
                $result.LongRangeSelected += $selected
                $result.LongRangeValid += $valid
                $result.LongRangeValidWeight += $weight
                $result.LongRangeValidGroupPairs += $validGroupPairs
                $longRangeErr += $errPerWeight * $weight
            }
            if ($label -eq 'd80_inf') {
                $result.Over80Selected = $selected
                $result.Over80Valid = $valid
                $result.Over80ValidWeight = $weight
            }
        }
    }
    if ($result.LongRangeValidWeight -gt 0) {
        $result.LongRangeErrPerWeight = $longRangeErr / $result.LongRangeValidWeight
    }
    if ($lastIter -match 'error:\s+([0-9.]+)') {
        $result.FinalError = [double]$Matches[1]
    }
    if ($globalLine -match 'Global optimization completed: (\d+) frames optimized') {
        $result.Frames = [int]$Matches[1]
    }
    if ($poseLine -match 'Meaningful pose deltas = (\d+) / (\d+)') {
        $result.PoseChanged = "$($Matches[1])/$($Matches[2])"
    }
    if ($poseDeltaLine -match 'translationMm\[count=\d+, min=[^,]+, avg=[^,]+, p50=[^,]+, p95=([^,]+), p99=[^,]+, max=[^\]]+\], rotationDeg\[count=\d+, min=[^,]+, avg=[^,]+, p50=[^,]+, p95=([^,]+),') {
        $result.PoseTransP95 = [double]$Matches[1]
        $result.PoseRotP95 = [double]$Matches[2]
    }
    if ($coverageLine -match 'validGroupCoverage=([0-9.]+)%') {
        $result.ValidGroupCoverage = [double]$Matches[1]
    }
    if ($graphLine -match 'components=(\d+), largestComponentGroups=\d+, largestComponentPct=([0-9.]+)%') {
        $result.GraphComponents = [int]$Matches[1]
        $result.GraphLargestPct = [double]$Matches[2]
    }
    if ($degreeLine -match 'activeGroups=\d+, min=[^,]+, avg=([^,]+), p95=([^,]+), max=([^,]+),') {
        $result.GraphDegreeAvg = [double]$Matches[1]
        $result.GraphDegreeP95 = [double]$Matches[2]
        $result.GraphDegreeMax = [double]$Matches[3]
    }
    if ($refusionLine -match 'Clean re-fusion finished in (\d+) ms') {
        $result.RefusionMs = [int]$Matches[1]
    }
    if ($icpLine -match 'successRate=([0-9.]+)%') {
        $result.IcpSuccessRate = [double]$Matches[1]
    }
    if ($icpLine -match 'relocFailure=(\d+)') {
        $result.RelocFailure = [int]$Matches[1]
    }

    $result.Class = Get-RunClass -FinalError $result.FinalError -IcpSuccessRate $result.IcpSuccessRate -RelocFailure $result.RelocFailure
    [pscustomobject]$result
}

function Get-Average {
    param(
        [object[]]$Rows,
        [string]$Property
    )

    $values = @(Get-NumericValues -Rows $Rows -Property $Property)
    if ($values.Count -eq 0) {
        return $null
    }
    return ($values | Measure-Object -Average).Average
}

function Get-NumericValues {
    param(
        [object[]]$Rows,
        [string]$Property
    )

    @(
        $Rows |
            ForEach-Object { $_.$Property } |
            Where-Object { $null -ne $_ -and -not ($_ -is [string] -and $_ -eq '') } |
            ForEach-Object { [double]$_ }
    )
}

function Get-SampleVariance {
    param(
        [object[]]$Rows,
        [string]$Property
    )

    $values = @(Get-NumericValues -Rows $Rows -Property $Property)
    if ($values.Count -lt 2) {
        return $null
    }

    $avg = ($values | Measure-Object -Average).Average
    $sumSquares = 0.0
    foreach ($value in $values) {
        $delta = $value - $avg
        $sumSquares += $delta * $delta
    }
    return $sumSquares / ($values.Count - 1)
}

function Get-SampleStdDev {
    param(
        [object[]]$Rows,
        [string]$Property
    )

    $variance = Get-SampleVariance -Rows $Rows -Property $Property
    if ($null -eq $variance) {
        return $null
    }
    return [Math]::Sqrt($variance)
}

function Get-SummaryByConfig {
    param([object[]]$Rows)

    foreach ($group in ($Rows | Group-Object Config | Sort-Object Name)) {
        $items = @($group.Group)
        [pscustomobject][ordered]@{
            Config = $group.Name
            Samples = $items.Count
            Valid = @($items | Where-Object { $_.Class -eq 'valid' }).Count
            Borderline = @($items | Where-Object { $_.Class -eq 'borderline' }).Count
            Invalid = @($items | Where-Object { $_.Class -eq 'invalid' }).Count
            AvgRawSelected = Get-Average -Rows $items -Property RawSelected
            AvgKeptSelected = Get-Average -Rows $items -Property KeptSelected
            AvgDroppedSelected = Get-Average -Rows $items -Property DroppedSelected
            AvgValidPairs = Get-Average -Rows $items -Property ValidPairs
            StdDevValidPairs = Get-SampleStdDev -Rows $items -Property ValidPairs
            AvgValidRatio = Get-Average -Rows $items -Property ValidRatio
            AvgValidWeight = Get-Average -Rows $items -Property ValidWeight
            StdDevValidWeight = Get-SampleStdDev -Rows $items -Property ValidWeight
            AvgPairErrPerWeight = Get-Average -Rows $items -Property PairErrPerWeight
            StdDevPairErrPerWeight = Get-SampleStdDev -Rows $items -Property PairErrPerWeight
            AvgValidGroupPairs = Get-Average -Rows $items -Property ValidGroupPairs
            AvgLongRangeValid = Get-Average -Rows $items -Property LongRangeValid
            AvgLongRangeValidWeight = Get-Average -Rows $items -Property LongRangeValidWeight
            AvgLongRangeErrPerWeight = Get-Average -Rows $items -Property LongRangeErrPerWeight
            AvgOver80Valid = Get-Average -Rows $items -Property Over80Valid
            AvgOver80ValidWeight = Get-Average -Rows $items -Property Over80ValidWeight
            AvgFinalError = Get-Average -Rows $items -Property FinalError
            StdDevFinalError = Get-SampleStdDev -Rows $items -Property FinalError
            VarFinalError = Get-SampleVariance -Rows $items -Property FinalError
            AvgIcpSuccessRate = Get-Average -Rows $items -Property IcpSuccessRate
            StdDevIcpSuccessRate = Get-SampleStdDev -Rows $items -Property IcpSuccessRate
            VarIcpSuccessRate = Get-SampleVariance -Rows $items -Property IcpSuccessRate
            AvgRelocFailure = Get-Average -Rows $items -Property RelocFailure
            StdDevRelocFailure = Get-SampleStdDev -Rows $items -Property RelocFailure
            VarRelocFailure = Get-SampleVariance -Rows $items -Property RelocFailure
            AvgPoseTransP95 = Get-Average -Rows $items -Property PoseTransP95
            StdDevPoseTransP95 = Get-SampleStdDev -Rows $items -Property PoseTransP95
            AvgPoseRotP95 = Get-Average -Rows $items -Property PoseRotP95
            StdDevPoseRotP95 = Get-SampleStdDev -Rows $items -Property PoseRotP95
            AvgValidGroupCoverage = Get-Average -Rows $items -Property ValidGroupCoverage
            StdDevValidGroupCoverage = Get-SampleStdDev -Rows $items -Property ValidGroupCoverage
            AvgGraphLargestPct = Get-Average -Rows $items -Property GraphLargestPct
            StdDevGraphLargestPct = Get-SampleStdDev -Rows $items -Property GraphLargestPct
            AvgGraphDegreeAvg = Get-Average -Rows $items -Property GraphDegreeAvg
            AvgGraphDegreeP95 = Get-Average -Rows $items -Property GraphDegreeP95
            AvgGraphDegreeMax = Get-Average -Rows $items -Property GraphDegreeMax
        }
    }
}

if (-not $Path -or $Path.Count -eq 0) {
    $Path = @('log_*.log')
}

$files = foreach ($item in $Path) {
    Get-ChildItem -Path $item | Where-Object { -not $_.PSIsContainer } | Sort-Object Name
}

$rows = foreach ($file in $files) {
    Summarize-Log -File $file
}

$rows = @($rows | Where-Object { $IncludeClass -contains $_.Class })

if ($SummaryByConfig) {
    $rows = @(Get-SummaryByConfig -Rows $rows)
}

if ($Format -eq 'csv') {
    $rows | ConvertTo-Csv -NoTypeInformation
    exit 0
}

if ($SummaryByConfig) {
    $headers = @(
        'Config', 'Samples', 'Valid', 'Borderline', 'Invalid',
        'AvgRawSelected', 'AvgKeptSelected', 'AvgDroppedSelected',
        'AvgValidPairs', 'StdDevValidPairs', 'AvgValidRatio',
        'AvgValidWeight', 'StdDevValidWeight',
        'AvgPairErrPerWeight', 'StdDevPairErrPerWeight',
        'AvgValidGroupPairs',
        'AvgLongRangeValid', 'AvgLongRangeValidWeight', 'AvgLongRangeErrPerWeight',
        'AvgOver80Valid', 'AvgOver80ValidWeight',
        'AvgFinalError', 'StdDevFinalError', 'VarFinalError',
        'AvgIcpSuccessRate', 'StdDevIcpSuccessRate', 'VarIcpSuccessRate',
        'AvgRelocFailure', 'StdDevRelocFailure', 'VarRelocFailure',
        'AvgPoseTransP95', 'StdDevPoseTransP95',
        'AvgPoseRotP95', 'StdDevPoseRotP95',
        'AvgValidGroupCoverage', 'StdDevValidGroupCoverage',
        'AvgGraphLargestPct', 'StdDevGraphLargestPct',
        'AvgGraphDegreeAvg', 'AvgGraphDegreeP95', 'AvgGraphDegreeMax'
    )
} else {
    $headers = @(
        'Log', 'Config', 'Class', 'Frames', 'GroupPairs',
        'RawSelected', 'KeptSelected', 'DroppedSelected',
        'ValidPairs', 'ValidRatio', 'ValidWeight', 'PairErrPerWeight',
        'ValidGroupPairs', 'NoValidGroupPairs',
        'LongRangeSelected', 'LongRangeValid', 'LongRangeValidWeight', 'LongRangeValidGroupPairs', 'LongRangeErrPerWeight',
        'Over80Selected', 'Over80Valid', 'Over80ValidWeight',
        'FinalError', 'PoseTransP95', 'PoseRotP95',
        'ValidGroupCoverage', 'GraphComponents', 'GraphLargestPct',
        'GraphDegreeAvg', 'GraphDegreeP95', 'GraphDegreeMax',
        'IcpSuccessRate', 'RelocFailure'
    )
}
"| $($headers -join ' | ') |"
"|$((($headers | ForEach-Object { '---' }) -join '|'))|"
foreach ($row in $rows) {
    $values = foreach ($header in $headers) {
        $value = $row.$header
        if ($null -eq $value) { '' } else { "$value" }
    }
    "| $($values -join ' | ') |"
}
