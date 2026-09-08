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

function Get-Percentile {
    param(
        [double[]]$Values,
        [double]$Percentile
    )

    if ($null -eq $Values -or $Values.Count -eq 0) {
        return $null
    }

    $sorted = @($Values | Sort-Object)
    if ($sorted.Count -eq 1) {
        return $sorted[0]
    }

    $rank = ($Percentile / 100.0) * ($sorted.Count - 1)
    $lowerIndex = [Math]::Floor($rank)
    $upperIndex = [Math]::Ceiling($rank)
    if ($lowerIndex -eq $upperIndex) {
        return $sorted[$lowerIndex]
    }

    $weight = $rank - $lowerIndex
    return $sorted[$lowerIndex] * (1.0 - $weight) + $sorted[$upperIndex] * $weight
}

function Get-RangeSummary {
    param([double[]]$Values)

    if ($null -eq $Values -or $Values.Count -eq 0) {
        return ''
    }

    $min = ($Values | Measure-Object -Minimum).Minimum
    $max = ($Values | Measure-Object -Maximum).Maximum
    $avg = ($Values | Measure-Object -Average).Average
    return ('avg:{0:F3},min:{1:F3},max:{2:F3}' -f $avg, $min, $max)
}

function Get-IntegerDistributionSummary {
    param([int[]]$Values)

    if ($null -eq $Values -or $Values.Count -eq 0) {
        return ''
    }

    return (($Values | Group-Object | Sort-Object { [int]$_.Name } | ForEach-Object { "{0}:{1}" -f $_.Name, $_.Count }) -join ',')
}

function Get-ConfigLabel {
    param(
        [string[]]$Lines,
        [string]$FilePath = ''
    )

    # First try to extract case label from directory name if path is provided
    if ($FilePath) {
        $dir = Split-Path -Parent $FilePath
        $dirName = Split-Path -Leaf $dir
        # Match patterns like "01_particle-baseline", "01_particle-dense-1500", etc.
        if ($dirName -match '^(\d+_)?(.+)$') {
            $caseName = $Matches[2]
            # Only use case name if it looks like a particle config
            if ($caseName -and $caseName.StartsWith('particle')) {
                return $caseName
            }
        }
    }

    $hasBandTopK = $false
    $hasCap80 = $false
    $hasCap70 = $false
    $hasLongRangeReserve = $false
    $hasRuntimeQualityFilter = $false
    $hasRuntimeQualityDownweight = $false
    $hasRuntimeStableDownweight = $false
    $hasRuntimeLongRangeAwareDownweight = $false
    $hasRuntimeRoleAwareDownweight = $false
    $hasRuntimeRecoveryDownweight = $false
    $runtimeDownweightMaxPairs = ''
    $qualityPolicy = ''
    $pairPreset = ''

    foreach ($line in $Lines) {
        if ($line -match 'particleTrackPtAfterSample\s*=\s*(\d+)') {
            $samplePoints = [int]$Matches[1]
            continue
        }
        if ($line -match 'PARTICLE_TRACK_METRIC .+samplePoints=(\d+)') {
            $samplePoints = [int]$Matches[1]
        }
        if ($line -match 'particleCubeDistribution\s*=\s*(\d+)\s+(\d+)\s+(\d+)') {
            $particleCube = @([int]$Matches[1], [int]$Matches[2], [int]$Matches[3])
            continue
        }
        if ($line -match 'PARTICLE_TRACK_METRIC .+particleCube=\((\d+),\s*(\d+),\s*(\d+)\)') {
            $particleCube = @([int]$Matches[1], [int]$Matches[2], [int]$Matches[3])
        }
        if ($line -match 'particleDis\s*=\s*([0-9.]+)\s+([0-9.]+)\s+([0-9.]+)') {
            $particleDis = @([double]$Matches[1], [double]$Matches[2], [double]$Matches[3])
            continue
        }
        if ($line -match 'PARTICLE_TRACK_METRIC .+particleDis=\(([0-9.]+),\s*([0-9.]+),\s*([0-9.]+)\)') {
            $particleDis = @([double]$Matches[1], [double]$Matches[2], [double]$Matches[3])
        }
        if ($line -match "PairStrategyConfig: applied from JSON preset='([^']+)'") {
            $pairPreset = $Matches[1]
            continue
        }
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
        if ($line -match 'long-range reserve:') {
            $hasLongRangeReserve = $true
        }
        if ($line -match 'runtime quality filter (learned|applied|active): policy=([^,\s]+)') {
            $hasRuntimeQualityFilter = $true
        }
        if ($line -match 'runtime quality downweight (learned|applied|active): policy=([^,\s]+)') {
            $hasRuntimeQualityDownweight = $true
            if ($Matches[2] -match 'stable') {
                $hasRuntimeStableDownweight = $true
            }
            if ($Matches[2] -match 'longrange|long_range') {
                $hasRuntimeStableDownweight = $true
                $hasRuntimeLongRangeAwareDownweight = $true
            }
            if ($Matches[2] -match 'role_aware') {
                $hasRuntimeStableDownweight = $true
                $hasRuntimeRoleAwareDownweight = $true
            }
            if ($Matches[2] -match 'recovery') {
                $hasRuntimeStableDownweight = $true
                $hasRuntimeRecoveryDownweight = $true
            }
        }
        if ($line -match 'runtime quality downweight learned:.+maxDownweightedGroupPairs=(\d+)') {
            $runtimeDownweightMaxPairs = $Matches[1]
        }
        if ($line -match 'quality-policy applied: policy=([^,\s]+)') {
            $qualityPolicy = $Matches[1]
        }
    }

    if ($samplePoints -eq 1500 -and ($particleCube -join ',') -eq '7,7,3' -and ($particleDis -join ',') -eq '2,2,0.1') { return 'particle-baseline' }
    if ($samplePoints -eq 2000 -and ($particleCube -join ',') -eq '9,9,3' -and ($particleDis -join ',') -eq '1,1,0.05') { return 'particle-dense' }
    if ($samplePoints -eq 1500 -and ($particleCube -join ',') -eq '9,9,3' -and ($particleDis -join ',') -eq '1,1,0.05') { return 'particle-dense-1500' }
    if ($samplePoints -eq 2000 -and ($particleCube -join ',') -eq '7,7,3' -and ($particleDis -join ',') -eq '1,1,0.05') { return 'particle-dense-7cube-2000' }
    if ($samplePoints -eq 1800 -and ($particleCube -join ',') -eq '9,9,3' -and ($particleDis -join ',') -eq '1.5,1.5,0.075') { return 'particle-mid' }

    switch ($pairPreset) {
        'cap80' { return 'cap80' }
        'no-cap' { return 'no-cap' }
        'downweight8' { return 'quality=distance_rank_v1+runtimeDownweight8' }
        'stable8LR' { return 'quality=distance_rank_v1+runtimeDownweightStable8LR' }
        'quality-v1' { return 'quality=distance_rank_v1' }
        '' { }
        default { return $pairPreset }
    }

    if ($qualityPolicy -and $hasRuntimeRoleAwareDownweight -and $runtimeDownweightMaxPairs) { return "quality=$qualityPolicy+runtimeDownweightRoleAware$runtimeDownweightMaxPairs" }
    if ($qualityPolicy -and $hasRuntimeRecoveryDownweight -and $runtimeDownweightMaxPairs) { return "quality=$qualityPolicy+runtimeDownweightRecovery$runtimeDownweightMaxPairs" }
    if ($qualityPolicy -and $hasRuntimeLongRangeAwareDownweight -and $runtimeDownweightMaxPairs) { return "quality=$qualityPolicy+runtimeDownweightStable${runtimeDownweightMaxPairs}LR" }
    if ($qualityPolicy -and $hasRuntimeStableDownweight -and $runtimeDownweightMaxPairs) { return "quality=$qualityPolicy+runtimeDownweightStable$runtimeDownweightMaxPairs" }
    if ($qualityPolicy -and $hasRuntimeQualityDownweight -and $runtimeDownweightMaxPairs) { return "quality=$qualityPolicy+runtimeDownweight$runtimeDownweightMaxPairs" }
    if ($qualityPolicy -and $hasRuntimeQualityDownweight) { return "quality=$qualityPolicy+runtimeDownweight" }
    if ($qualityPolicy -and $hasRuntimeQualityFilter) { return "quality=$qualityPolicy+runtimeFilter" }
    if ($hasCap80 -and $hasLongRangeReserve) { return 'cap80-longrange' }
    if ($qualityPolicy -eq 'distance_weight_floor_v1') { return 'weight-floor-v1' }
    if ($qualityPolicy) { return "quality=$qualityPolicy" }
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
    $effectiveGroupLine = $lines | Where-Object { $_ -match 'PairDiagnostics effective group quality:' } | Select-Object -Last 1
    $effectiveGroupPairLine = $lines | Where-Object { $_ -match 'PairDiagnostics effective group-pair quality:' } | Select-Object -Last 1
    $roleLocalLine = $lines | Where-Object { $_ -match 'PairDiagnostics role quality local_support:' } | Select-Object -Last 1
    $roleMidLine = $lines | Where-Object { $_ -match 'PairDiagnostics role quality mid_range:' } | Select-Object -Last 1
    $roleLongLine = $lines | Where-Object { $_ -match 'PairDiagnostics role quality long_range:' } | Select-Object -Last 1
    $grouperLine = $lines | Where-Object { $_ -match 'TeethScanGrouperDiagnostics:' } | Select-Object -Last 1
    $groupPairSummaryLine = $lines | Where-Object { $_ -match 'PairDiagnostics group-pair summary:' } | Select-Object -Last 1
    $qualityBucketLines = $lines | Where-Object { $_ -match 'PairDiagnostics quality bucket' }
    $refusionLine = $lines | Where-Object { $_ -match 'Clean re-fusion finished in' } | Select-Object -Last 1
    $icpLine = $lines | Where-Object { $_ -match 'ICP_SUMMARY' } | Select-Object -Last 1
    $icpMetricLines = $lines | Where-Object { $_ -match 'ICP_METRIC' }
    $relocMetricLines = $lines | Where-Object { $_ -match 'RELOC_METRIC' }
    $relocAttemptLines = $lines | Where-Object { $_ -match 'RELOC_ATTEMPT' }
    $relocFeatureResultLines = $lines | Where-Object { $_ -match 'RELOC_FEATURE_RESULT' }
    $relocRaycastResultLines = $lines | Where-Object { $_ -match 'RELOC_RAYCAST_RESULT' }
    $relocPrecheckLines = $lines | Where-Object { $_ -match 'RELOC_PRECHECK' }
    $relocFineInputLines = $lines | Where-Object { $_ -match 'RELOC_FINE_INPUT' }
    $relocFineResultLines = $lines | Where-Object { $_ -match 'RELOC_FINE_RESULT' }
    $capLine = $lines | Where-Object { $_ -match 'distance-cap applied:' } | Select-Object -Last 1
    $bandLine = $lines | Where-Object { $_ -match 'band-topk applied:' } | Select-Object -Last 1
    $qualityLine = $lines | Where-Object { $_ -match 'quality-policy applied:' } | Select-Object -Last 1
    $qualityLowDegreeLine = $lines | Where-Object { $_ -match 'quality-policy low-degree reserve:' } | Select-Object -Last 1
    $runtimeFilterLearnedLine = $lines | Where-Object { $_ -match 'runtime quality filter learned:' } | Select-Object -Last 1
    $runtimeFilterAppliedLines = $lines | Where-Object { $_ -match 'runtime quality filter applied:' }
    $runtimeDownweightLearnedLine = $lines | Where-Object { $_ -match 'runtime quality downweight learned:' } | Select-Object -Last 1
    $runtimeDownweightAppliedLines = $lines | Where-Object { $_ -match 'runtime quality downweight applied:' }
    $longRangeReserveLine = $lines | Where-Object { $_ -match 'long-range reserve:' } | Select-Object -Last 1
    $graphProtectLine = $lines | Where-Object { $_ -match 'graph-protect:' } | Select-Object -Last 1

    $firstSummary = $summaryLines | Select-Object -First 1
    $lastSummary = $summaryLines | Select-Object -Last 1
    $diagForMetrics = $pairDiagLines | Select-Object -Skip 1 -First 1
    if ($null -eq $diagForMetrics) {
        $diagForMetrics = $pairDiagLines | Select-Object -First 1
    }
    $lastIter = $iterLines | Select-Object -Last 1

    $result = [ordered]@{
        Log = $File.Name
        Config = Get-ConfigLabel -Lines $lines -FilePath $File.FullName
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
        GrouperFinalGroups = $null
        GrouperAvgGroupSize = $null
        GrouperSplitCenterDiff = $null
        LongRangeSelected = 0
        LongRangeValid = 0
        LongRangeValidWeight = 0
        LongRangeValidGroupPairs = 0
        LongRangeErrPerWeight = $null
        LongRangeReserveRestored = $null
        QualityLowDegreeRestored = $null
        GraphProtectBeforeComponents = $null
        GraphProtectAfterComponents = $null
        GraphProtectRestored = $null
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
        EffectiveLowDegreeGroups = $null
        EffectiveLowWeightGroups = $null
        EffectiveHighErrGroups = $null
        EffectiveGroupWeightAvg = $null
        EffectiveGroupWeightP95 = $null
        EffectiveGroupErrAvg = $null
        EffectiveGroupErrP95 = $null
        EffectiveLowWeightGroupPairs = $null
        EffectiveHighErrGroupPairs = $null
        EffectiveGroupPairWeightAvg = $null
        EffectiveGroupPairWeightP95 = $null
        EffectiveGroupPairErrAvg = $null
        EffectiveGroupPairErrP95 = $null
        RoleLocalValidGroupPairs = $null
        RoleLocalBridgeGroupPairs = $null
        RoleLocalValidWeight = $null
        RoleLocalErrPerWeight = $null
        RoleMidValidGroupPairs = $null
        RoleMidBridgeGroupPairs = $null
        RoleMidValidWeight = $null
        RoleMidErrPerWeight = $null
        RoleLongValidGroupPairs = $null
        RoleLongBridgeGroupPairs = $null
        RoleLongValidWeight = $null
        RoleLongErrPerWeight = $null
        RuntimeFilterBlockedGroupPairs = $null
        RuntimeFilterSkippedPairs = 0
        RuntimeDownweightGroupPairs = $null
        RuntimeDownweightProtectedLongRange = $null
        RuntimeDownweightProtectedBridge = $null
        RuntimeDownweightProtectedRole = $null
        RuntimeDownweightRecoveredGroupPairs = $null
        RuntimeDownweightAppliedPairs = 0
        RuntimeDownweightCoef = $null
        RefusionMs = $null
        IcpSuccessRate = $null
        RelocFailure = $null
        IcpMetricSuccessCount = 0
        IcpMetricFailureCount = 0
        IcpMetricFirstFailureFrame = $null
        IcpMetricLastFailureFrame = $null
        IcpMetricMaxConsecutiveFailures = 0
        IcpMetricAvgFailureResidual = $null
        IcpMetricAvgFailureOverlapFix = $null
        IcpMetricAvgFailureOverlapMove = $null
        IcpMetricFailureRet7 = 0
        IcpFailureReasonSummary = ''
        IcpFailureInitSourceSummary = ''
        RelocMetricTriggered = 0
        RelocMetricSuccess = 0
        RelocMetricFailure = 0
        RelocMetricSuccessRate = $null
        RelocMetricFirstFailureFrame = $null
        RelocMetricLastFailureFrame = $null
        RelocMetricMaxConsecutiveFailures = 0
        RelocMetricTriggeredFrames = ''
        RelocFailureReasonSummary = ''
        RelocCandidateCountSummary = ''
        RelocSelectedDeltaP50 = $null
        RelocSelectedDeltaP95 = $null
        RelocSelectedDeltaMax = $null
        RelocFineInputReferValidAvg = $null
        RelocFineInputCurrValidAvg = $null
        RelocFineFailureCorrCountAvg = $null
        RelocFineFailureOverlapFixAvg = $null
        RelocFineFailureOverlapMoveAvg = $null
        RelocAttemptCount = 0
        RelocAttemptFramePointsSummary = ''
        RelocFeatureResultCount = 0
        RelocRaycastResultCount = 0
        RelocPrecheckCount = 0
        RelocPrecheckModeSummary = ''
        RelocPrecheckActionSummary = ''
        RelocPrecheckReasonSummary = ''
        RelocPrecheckPassDeltaGate = 0
        RelocPrecheckPassReferGate = 0
        RelocFineInputCount = 0
        RelocFineResultCount = 0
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
    if ($qualityLine -match 'droppedSelectedPairs=(\d+)') {
        $result.DroppedSelected = [int]$Matches[1]
    }
    if ($grouperLine -match 'finalGroups=(\d+), groupSize\[min=\d+, avg=([0-9.eE+-]+), p95=\d+, max=\d+\].+splits\[pairNum=\d+, meanDis=\d+, centerDiff=(\d+), angleDiff=\d+\]') {
        $result.GrouperFinalGroups = [int]$Matches[1]
        $result.GrouperAvgGroupSize = [double]$Matches[2]
        $result.GrouperSplitCenterDiff = [int]$Matches[3]
    }
    if ($longRangeReserveLine -match 'restoredPairs=(\d+)') {
        $result.LongRangeReserveRestored = [int]$Matches[1]
    }
    if ($qualityLowDegreeLine -match 'restoredPairs=(\d+)') {
        $result.QualityLowDegreeRestored = [int]$Matches[1]
    }
    if ($graphProtectLine -match 'before\[activeGroups=\d+, edges=\d+, components=(\d+), largestComponentPct=[0-9.eE+-]+%, isolatedActiveGroups=\d+\], after\[edges=\d+, components=(\d+), largestComponentPct=[0-9.eE+-]+%, isolatedActiveGroups=\d+\], restoredPairs=(\d+)') {
        $result.GraphProtectBeforeComponents = [int]$Matches[1]
        $result.GraphProtectAfterComponents = [int]$Matches[2]
        $result.GraphProtectRestored = [int]$Matches[3]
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
    if ($effectiveGroupLine -match 'lowDegreeGroups=(\d+), lowWeightGroups=(\d+), highErrGroups=(\d+), validWeight\[min=[^,]+, avg=([^,]+), p95=([^,]+), max=[^\]]+\], errPerWeight\[min=[^,]+, avg=([^,]+), p95=([^,]+),') {
        $result.EffectiveLowDegreeGroups = [int]$Matches[1]
        $result.EffectiveLowWeightGroups = [int]$Matches[2]
        $result.EffectiveHighErrGroups = [int]$Matches[3]
        $result.EffectiveGroupWeightAvg = [double]$Matches[4]
        $result.EffectiveGroupWeightP95 = [double]$Matches[5]
        $result.EffectiveGroupErrAvg = [double]$Matches[6]
        $result.EffectiveGroupErrP95 = [double]$Matches[7]
    }
    if ($effectiveGroupPairLine -match 'lowWeightGroupPairs=(\d+), highErrGroupPairs=(\d+), validWeight\[min=[^,]+, avg=([^,]+), p95=([^,]+), max=[^\]]+\], errPerWeight\[min=[^,]+, avg=([^,]+), p95=([^,]+),') {
        $result.EffectiveLowWeightGroupPairs = [int]$Matches[1]
        $result.EffectiveHighErrGroupPairs = [int]$Matches[2]
        $result.EffectiveGroupPairWeightAvg = [double]$Matches[3]
        $result.EffectiveGroupPairWeightP95 = [double]$Matches[4]
        $result.EffectiveGroupPairErrAvg = [double]$Matches[5]
        $result.EffectiveGroupPairErrP95 = [double]$Matches[6]
    }
    if ($roleLocalLine -match 'validGroupPairs=(\d+), bridgeGroupPairs=(\d+), validPairs=\d+, validWeight=([0-9.eE+-]+), errPerWeight=([0-9.eE+-]+)') {
        $result.RoleLocalValidGroupPairs = [int]$Matches[1]
        $result.RoleLocalBridgeGroupPairs = [int]$Matches[2]
        $result.RoleLocalValidWeight = [double]$Matches[3]
        $result.RoleLocalErrPerWeight = [double]$Matches[4]
    }
    if ($roleMidLine -match 'validGroupPairs=(\d+), bridgeGroupPairs=(\d+), validPairs=\d+, validWeight=([0-9.eE+-]+), errPerWeight=([0-9.eE+-]+)') {
        $result.RoleMidValidGroupPairs = [int]$Matches[1]
        $result.RoleMidBridgeGroupPairs = [int]$Matches[2]
        $result.RoleMidValidWeight = [double]$Matches[3]
        $result.RoleMidErrPerWeight = [double]$Matches[4]
    }
    if ($roleLongLine -match 'validGroupPairs=(\d+), bridgeGroupPairs=(\d+), validPairs=\d+, validWeight=([0-9.eE+-]+), errPerWeight=([0-9.eE+-]+)') {
        $result.RoleLongValidGroupPairs = [int]$Matches[1]
        $result.RoleLongBridgeGroupPairs = [int]$Matches[2]
        $result.RoleLongValidWeight = [double]$Matches[3]
        $result.RoleLongErrPerWeight = [double]$Matches[4]
    }
    if ($runtimeFilterLearnedLine -match 'blockedGroupPairs=(\d+)') {
        $result.RuntimeFilterBlockedGroupPairs = [int]$Matches[1]
    }
    foreach ($line in $runtimeFilterAppliedLines) {
        if ($line -match 'skippedPairs=(\d+)') {
            $result.RuntimeFilterSkippedPairs += [int]$Matches[1]
        }
    }
    if ($runtimeDownweightLearnedLine -match 'downweightedGroupPairs=(\d+)') {
        $result.RuntimeDownweightGroupPairs = [int]$Matches[1]
    }
    if ($runtimeDownweightLearnedLine -match 'protectedByLongRange=(\d+)') {
        $result.RuntimeDownweightProtectedLongRange = [int]$Matches[1]
    }
    if ($runtimeDownweightLearnedLine -match 'protectedByBridge=(\d+)') {
        $result.RuntimeDownweightProtectedBridge = [int]$Matches[1]
    }
    if ($runtimeDownweightLearnedLine -match 'protectedByRole=(\d+)') {
        $result.RuntimeDownweightProtectedRole = [int]$Matches[1]
    }
    if ($runtimeDownweightLearnedLine -match 'recoveredGroupPairs=(\d+)') {
        $result.RuntimeDownweightRecoveredGroupPairs = [int]$Matches[1]
    }
    if ($runtimeDownweightLearnedLine -match 'coef=([0-9.eE+-]+)') {
        $result.RuntimeDownweightCoef = [double]$Matches[1]
    }
    foreach ($line in $runtimeDownweightAppliedLines) {
        if ($line -match 'appliedPairs=(\d+)') {
            $result.RuntimeDownweightAppliedPairs += [int]$Matches[1]
        }
        if ($line -match 'coef=([0-9.eE+-]+)') {
            $result.RuntimeDownweightCoef = [double]$Matches[1]
        }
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
    $failureFrames = @()
    $failureResidualSum = 0.0
    $failureOverlapFixSum = 0.0
    $failureOverlapMoveSum = 0.0
    $failureRet7 = 0
    $failureReasonCounts = @{}
    $failureInitSourceCounts = @{}
    foreach ($line in $icpMetricLines) {
        if ($line -match 'frameId=(\d+) success=(true|false)(?: reason=([^ ]+))?(?: initSource=([^ ]+))?.+?icpRet=(-?\d+).+?residual=([0-9.eE+-]+).+?overlapFix=([0-9.eE+-]+) overlapMove=([0-9.eE+-]+)') {
            $frameId = [int]$Matches[1]
            $success = $Matches[2]
            $reason = if ($Matches[3]) { $Matches[3] } else { 'unknown' }
            $initSource = if ($Matches[4]) { $Matches[4] } else { 'unknown' }
            $icpRet = [int]$Matches[5]
            if ($success -eq 'false') {
                $failureFrames += $frameId
                $failureResidualSum += [double]$Matches[6]
                $failureOverlapFixSum += [double]$Matches[7]
                $failureOverlapMoveSum += [double]$Matches[8]
                if (-not $failureReasonCounts.ContainsKey($reason)) {
                    $failureReasonCounts[$reason] = 0
                }
                $failureReasonCounts[$reason]++
                if (-not $failureInitSourceCounts.ContainsKey($initSource)) {
                    $failureInitSourceCounts[$initSource] = 0
                }
                $failureInitSourceCounts[$initSource]++
                if ($icpRet -eq 7) {
                    ++$failureRet7
                }
            } else {
                $result.IcpMetricSuccessCount++
            }
        }
    }
    if ($failureFrames.Count -gt 0) {
        $sortedFailureFrames = @($failureFrames | Sort-Object)
        $result.IcpMetricFailureCount = $sortedFailureFrames.Count
        $result.IcpMetricFirstFailureFrame = $sortedFailureFrames[0]
        $result.IcpMetricLastFailureFrame = $sortedFailureFrames[$sortedFailureFrames.Count - 1]
        $result.IcpMetricAvgFailureResidual = $failureResidualSum / $sortedFailureFrames.Count
        $result.IcpMetricAvgFailureOverlapFix = $failureOverlapFixSum / $sortedFailureFrames.Count
        $result.IcpMetricAvgFailureOverlapMove = $failureOverlapMoveSum / $sortedFailureFrames.Count
        $result.IcpMetricFailureRet7 = $failureRet7

        $maxRun = 1
        $currentRun = 1
        for ($i = 1; $i -lt $sortedFailureFrames.Count; ++$i) {
            if ($sortedFailureFrames[$i] -eq $sortedFailureFrames[$i - 1] + 1) {
                ++$currentRun
            } else {
                $maxRun = [Math]::Max($maxRun, $currentRun)
                $currentRun = 1
            }
        }
        $result.IcpMetricMaxConsecutiveFailures = [Math]::Max($maxRun, $currentRun)
    }
    if ($failureReasonCounts.Count -gt 0) {
        $result.IcpFailureReasonSummary = (($failureReasonCounts.GetEnumerator() | Sort-Object Name | ForEach-Object { "{0}:{1}" -f $_.Key, $_.Value }) -join ',')
    }
    if ($failureInitSourceCounts.Count -gt 0) {
        $result.IcpFailureInitSourceSummary = (($failureInitSourceCounts.GetEnumerator() | Sort-Object Name | ForEach-Object { "{0}:{1}" -f $_.Key, $_.Value }) -join ',')
    }

    $relocFailureFrames = @()
    $relocTriggeredFrames = @()
    $relocFailureReasonCounts = @{}
    $relocCandidateCounts = @()
    $relocSelectedDeltas = @()
    foreach ($line in $relocMetricLines) {
        if ($line -match 'frameId=(\d+) triggered=(true|false) success=(true|false) reason=([^ ]+)') {
            $frameId = [int]$Matches[1]
            $triggered = $Matches[2]
            $success = $Matches[3]
            $reason = $Matches[4]
            if ($triggered -eq 'true') {
                $result.RelocMetricTriggered++
                $relocTriggeredFrames += $frameId
            }
            if ($success -eq 'true') {
                $result.RelocMetricSuccess++
            } elseif ($triggered -eq 'true') {
                $result.RelocMetricFailure++
                $relocFailureFrames += $frameId
                if (-not $relocFailureReasonCounts.ContainsKey($reason)) {
                    $relocFailureReasonCounts[$reason] = 0
                }
                $relocFailureReasonCounts[$reason]++
            }
        }
        if ($line -match 'candidateCount=(-?\d+)') {
            $relocCandidateCounts += [int]$Matches[1]
        }
        if ($line -match 'selectedDelta=([0-9.eE+-]+)') {
            $delta = [double]$Matches[1]
            if ($delta -ge 0) {
                $relocSelectedDeltas += $delta
            }
        }
    }
    if ($result.RelocMetricTriggered -gt 0) {
        $result.RelocMetricSuccessRate = [Math]::Round(100.0 * $result.RelocMetricSuccess / $result.RelocMetricTriggered, 3)
        $result.RelocMetricTriggeredFrames = (($relocTriggeredFrames | Sort-Object -Unique) -join ',')
    }
    if ($relocFailureFrames.Count -gt 0) {
        $sortedRelocFailureFrames = @($relocFailureFrames | Sort-Object)
        $result.RelocMetricFirstFailureFrame = $sortedRelocFailureFrames[0]
        $result.RelocMetricLastFailureFrame = $sortedRelocFailureFrames[$sortedRelocFailureFrames.Count - 1]
        $maxRun = 1
        $currentRun = 1
        for ($i = 1; $i -lt $sortedRelocFailureFrames.Count; ++$i) {
            if ($sortedRelocFailureFrames[$i] -eq $sortedRelocFailureFrames[$i - 1] + 1) {
                ++$currentRun
            } else {
                $maxRun = [Math]::Max($maxRun, $currentRun)
                $currentRun = 1
            }
        }
        $result.RelocMetricMaxConsecutiveFailures = [Math]::Max($maxRun, $currentRun)
    }
    if ($relocFailureReasonCounts.Count -gt 0) {
        $result.RelocFailureReasonSummary = (($relocFailureReasonCounts.GetEnumerator() | Sort-Object Name | ForEach-Object { "{0}:{1}" -f $_.Key, $_.Value }) -join ',')
    }
    if ($relocCandidateCounts.Count -gt 0) {
        $result.RelocCandidateCountSummary = Get-IntegerDistributionSummary -Values $relocCandidateCounts
    }
    if ($relocSelectedDeltas.Count -gt 0) {
        $result.RelocSelectedDeltaP50 = [Math]::Round((Get-Percentile -Values $relocSelectedDeltas -Percentile 50), 3)
        $result.RelocSelectedDeltaP95 = [Math]::Round((Get-Percentile -Values $relocSelectedDeltas -Percentile 95), 3)
        $result.RelocSelectedDeltaMax = [Math]::Round((($relocSelectedDeltas | Measure-Object -Maximum).Maximum), 3)
    }

    $relocAttemptFramePoints = @()
    foreach ($line in $relocAttemptLines) {
        if ($line -match 'framePoints=(\d+)') {
            $relocAttemptFramePoints += [double]$Matches[1]
        }
    }
    $result.RelocAttemptCount = $relocAttemptLines.Count
    $result.RelocAttemptFramePointsSummary = Get-RangeSummary -Values $relocAttemptFramePoints
    $result.RelocFeatureResultCount = $relocFeatureResultLines.Count
    $result.RelocRaycastResultCount = $relocRaycastResultLines.Count
    $result.RelocPrecheckCount = $relocPrecheckLines.Count
    $result.RelocFineInputCount = $relocFineInputLines.Count
    $result.RelocFineResultCount = $relocFineResultLines.Count

    $relocPrecheckModes = @()
    $relocPrecheckActions = @{}
    $relocPrecheckReasons = @{}
    foreach ($line in $relocPrecheckLines) {
        if ($line -match 'mode=(-?\d+)') {
            $relocPrecheckModes += [int]$Matches[1]
        }
        if ($line -match 'action=([^ ]+)') {
            $action = $Matches[1]
            if (-not $relocPrecheckActions.ContainsKey($action)) { $relocPrecheckActions[$action] = 0 }
            $relocPrecheckActions[$action]++
        }
        if ($line -match 'reason=([^ ]+)') {
            $reason = $Matches[1]
            if (-not $relocPrecheckReasons.ContainsKey($reason)) { $relocPrecheckReasons[$reason] = 0 }
            $relocPrecheckReasons[$reason]++
        }
        if ($line -match 'passDeltaGate=true') {
            $result.RelocPrecheckPassDeltaGate++
        }
        if ($line -match 'passReferGate=true') {
            $result.RelocPrecheckPassReferGate++
        }
    }
    if ($relocPrecheckModes.Count -gt 0) {
        $result.RelocPrecheckModeSummary = Get-IntegerDistributionSummary -Values $relocPrecheckModes
    }
    if ($relocPrecheckActions.Count -gt 0) {
        $result.RelocPrecheckActionSummary = (($relocPrecheckActions.GetEnumerator() | Sort-Object Name | ForEach-Object { "{0}:{1}" -f $_.Key, $_.Value }) -join ',')
    }
    if ($relocPrecheckReasons.Count -gt 0) {
        $result.RelocPrecheckReasonSummary = (($relocPrecheckReasons.GetEnumerator() | Sort-Object Name | ForEach-Object { "{0}:{1}" -f $_.Key, $_.Value }) -join ',')
    }

    $relocFineInputReferValid = @()
    $relocFineInputCurrValid = @()
    foreach ($line in $relocFineInputLines) {
        if ($line -match 'referValid=(\d+)') {
            $relocFineInputReferValid += [double]$Matches[1]
        }
        if ($line -match 'currValid=(\d+)') {
            $relocFineInputCurrValid += [double]$Matches[1]
        }
    }
    if ($relocFineInputReferValid.Count -gt 0) {
        $result.RelocFineInputReferValidAvg = [Math]::Round((($relocFineInputReferValid | Measure-Object -Average).Average), 3)
    }
    if ($relocFineInputCurrValid.Count -gt 0) {
        $result.RelocFineInputCurrValidAvg = [Math]::Round((($relocFineInputCurrValid | Measure-Object -Average).Average), 3)
    }

    $relocFineFailureCorrCounts = @()
    $relocFineFailureOverlapFix = @()
    $relocFineFailureOverlapMove = @()
    foreach ($line in $relocFineResultLines) {
        if ($line -notmatch 'success=false') {
            continue
        }
        if ($line -match 'corrCount=([0-9.eE+-]+)') {
            $relocFineFailureCorrCounts += [double]$Matches[1]
        }
        if ($line -match 'overlapFix=([0-9.eE+-]+)') {
            $relocFineFailureOverlapFix += [double]$Matches[1]
        }
        if ($line -match 'overlapMove=([0-9.eE+-]+)') {
            $relocFineFailureOverlapMove += [double]$Matches[1]
        }
    }
    if ($relocFineFailureCorrCounts.Count -gt 0) {
        $result.RelocFineFailureCorrCountAvg = [Math]::Round((($relocFineFailureCorrCounts | Measure-Object -Average).Average), 3)
    }
    if ($relocFineFailureOverlapFix.Count -gt 0) {
        $result.RelocFineFailureOverlapFixAvg = [Math]::Round((($relocFineFailureOverlapFix | Measure-Object -Average).Average), 6)
    }
    if ($relocFineFailureOverlapMove.Count -gt 0) {
        $result.RelocFineFailureOverlapMoveAvg = [Math]::Round((($relocFineFailureOverlapMove | Measure-Object -Average).Average), 6)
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
            AvgGrouperFinalGroups = Get-Average -Rows $items -Property GrouperFinalGroups
            AvgGrouperAvgGroupSize = Get-Average -Rows $items -Property GrouperAvgGroupSize
            AvgLongRangeValid = Get-Average -Rows $items -Property LongRangeValid
            AvgLongRangeValidWeight = Get-Average -Rows $items -Property LongRangeValidWeight
            AvgLongRangeErrPerWeight = Get-Average -Rows $items -Property LongRangeErrPerWeight
            AvgLongRangeReserveRestored = Get-Average -Rows $items -Property LongRangeReserveRestored
            AvgQualityLowDegreeRestored = Get-Average -Rows $items -Property QualityLowDegreeRestored
            AvgGraphProtectRestored = Get-Average -Rows $items -Property GraphProtectRestored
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
            AvgEffectiveLowDegreeGroups = Get-Average -Rows $items -Property EffectiveLowDegreeGroups
            AvgEffectiveLowWeightGroups = Get-Average -Rows $items -Property EffectiveLowWeightGroups
            AvgEffectiveHighErrGroups = Get-Average -Rows $items -Property EffectiveHighErrGroups
            AvgEffectiveGroupWeightAvg = Get-Average -Rows $items -Property EffectiveGroupWeightAvg
            AvgEffectiveGroupErrAvg = Get-Average -Rows $items -Property EffectiveGroupErrAvg
            AvgEffectiveLowWeightGroupPairs = Get-Average -Rows $items -Property EffectiveLowWeightGroupPairs
            AvgEffectiveHighErrGroupPairs = Get-Average -Rows $items -Property EffectiveHighErrGroupPairs
            AvgEffectiveGroupPairWeightAvg = Get-Average -Rows $items -Property EffectiveGroupPairWeightAvg
            AvgEffectiveGroupPairErrAvg = Get-Average -Rows $items -Property EffectiveGroupPairErrAvg
            AvgRoleLocalValidGroupPairs = Get-Average -Rows $items -Property RoleLocalValidGroupPairs
            AvgRoleLocalBridgeGroupPairs = Get-Average -Rows $items -Property RoleLocalBridgeGroupPairs
            AvgRoleLocalValidWeight = Get-Average -Rows $items -Property RoleLocalValidWeight
            AvgRoleLocalErrPerWeight = Get-Average -Rows $items -Property RoleLocalErrPerWeight
            AvgRoleMidValidGroupPairs = Get-Average -Rows $items -Property RoleMidValidGroupPairs
            AvgRoleMidBridgeGroupPairs = Get-Average -Rows $items -Property RoleMidBridgeGroupPairs
            AvgRoleMidValidWeight = Get-Average -Rows $items -Property RoleMidValidWeight
            AvgRoleMidErrPerWeight = Get-Average -Rows $items -Property RoleMidErrPerWeight
            AvgRoleLongValidGroupPairs = Get-Average -Rows $items -Property RoleLongValidGroupPairs
            AvgRoleLongBridgeGroupPairs = Get-Average -Rows $items -Property RoleLongBridgeGroupPairs
            AvgRoleLongValidWeight = Get-Average -Rows $items -Property RoleLongValidWeight
            AvgRoleLongErrPerWeight = Get-Average -Rows $items -Property RoleLongErrPerWeight
            AvgRuntimeFilterBlockedGroupPairs = Get-Average -Rows $items -Property RuntimeFilterBlockedGroupPairs
            AvgRuntimeFilterSkippedPairs = Get-Average -Rows $items -Property RuntimeFilterSkippedPairs
            AvgRuntimeDownweightGroupPairs = Get-Average -Rows $items -Property RuntimeDownweightGroupPairs
            AvgRuntimeDownweightProtectedLongRange = Get-Average -Rows $items -Property RuntimeDownweightProtectedLongRange
            AvgRuntimeDownweightProtectedBridge = Get-Average -Rows $items -Property RuntimeDownweightProtectedBridge
            AvgRuntimeDownweightProtectedRole = Get-Average -Rows $items -Property RuntimeDownweightProtectedRole
            AvgRuntimeDownweightRecoveredGroupPairs = Get-Average -Rows $items -Property RuntimeDownweightRecoveredGroupPairs
            AvgRuntimeDownweightAppliedPairs = Get-Average -Rows $items -Property RuntimeDownweightAppliedPairs
            AvgRuntimeDownweightCoef = Get-Average -Rows $items -Property RuntimeDownweightCoef
            AvgIcpMetricSuccessCount = Get-Average -Rows $items -Property IcpMetricSuccessCount
            AvgIcpMetricFailureCount = Get-Average -Rows $items -Property IcpMetricFailureCount
            AvgIcpMetricMaxConsecutiveFailures = Get-Average -Rows $items -Property IcpMetricMaxConsecutiveFailures
            AvgIcpMetricFailureRet7 = Get-Average -Rows $items -Property IcpMetricFailureRet7
            AvgIcpMetricFailureOverlapFix = Get-Average -Rows $items -Property IcpMetricAvgFailureOverlapFix
            AvgIcpMetricFailureOverlapMove = Get-Average -Rows $items -Property IcpMetricAvgFailureOverlapMove
            AvgRelocMetricTriggered = Get-Average -Rows $items -Property RelocMetricTriggered
            AvgRelocMetricSuccess = Get-Average -Rows $items -Property RelocMetricSuccess
            AvgRelocMetricFailure = Get-Average -Rows $items -Property RelocMetricFailure
            AvgRelocMetricSuccessRate = Get-Average -Rows $items -Property RelocMetricSuccessRate
            AvgRelocMetricMaxConsecutiveFailures = Get-Average -Rows $items -Property RelocMetricMaxConsecutiveFailures
            AvgRelocSelectedDeltaP50 = Get-Average -Rows $items -Property RelocSelectedDeltaP50
            AvgRelocSelectedDeltaP95 = Get-Average -Rows $items -Property RelocSelectedDeltaP95
            AvgRelocSelectedDeltaMax = Get-Average -Rows $items -Property RelocSelectedDeltaMax
            AvgRelocFineInputReferValid = Get-Average -Rows $items -Property RelocFineInputReferValidAvg
            AvgRelocFineInputCurrValid = Get-Average -Rows $items -Property RelocFineInputCurrValidAvg
            AvgRelocFineFailureCorrCount = Get-Average -Rows $items -Property RelocFineFailureCorrCountAvg
            AvgRelocFineFailureOverlapFix = Get-Average -Rows $items -Property RelocFineFailureOverlapFixAvg
            AvgRelocFineFailureOverlapMove = Get-Average -Rows $items -Property RelocFineFailureOverlapMoveAvg
            AvgRelocAttemptCount = Get-Average -Rows $items -Property RelocAttemptCount
            AvgRelocFeatureResultCount = Get-Average -Rows $items -Property RelocFeatureResultCount
            AvgRelocRaycastResultCount = Get-Average -Rows $items -Property RelocRaycastResultCount
            AvgRelocPrecheckCount = Get-Average -Rows $items -Property RelocPrecheckCount
            AvgRelocPrecheckPassDeltaGate = Get-Average -Rows $items -Property RelocPrecheckPassDeltaGate
            AvgRelocPrecheckPassReferGate = Get-Average -Rows $items -Property RelocPrecheckPassReferGate
            AvgRelocFineInputCount = Get-Average -Rows $items -Property RelocFineInputCount
            AvgRelocFineResultCount = Get-Average -Rows $items -Property RelocFineResultCount
        }
    }
}

if (-not $Path -or $Path.Count -eq 0) {
    $Path = @('log_*.log')
}

$files = foreach ($item in $Path) {
    Get-ChildItem -Path $item -Filter '*.log' -Recurse | Where-Object { -not $_.PSIsContainer } | Where-Object { $_.Name -match '^log_\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}\.log$' } | Sort-Object Name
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
        'AvgGrouperFinalGroups', 'AvgGrouperAvgGroupSize',
        'AvgLongRangeValid', 'AvgLongRangeValidWeight', 'AvgLongRangeErrPerWeight',
        'AvgLongRangeReserveRestored', 'AvgQualityLowDegreeRestored', 'AvgGraphProtectRestored',
        'AvgOver80Valid', 'AvgOver80ValidWeight',
        'AvgFinalError', 'StdDevFinalError', 'VarFinalError',
        'AvgIcpSuccessRate', 'StdDevIcpSuccessRate', 'VarIcpSuccessRate',
        'AvgRelocFailure', 'StdDevRelocFailure', 'VarRelocFailure',
        'AvgPoseTransP95', 'StdDevPoseTransP95',
        'AvgPoseRotP95', 'StdDevPoseRotP95',
        'AvgValidGroupCoverage', 'StdDevValidGroupCoverage',
        'AvgGraphLargestPct', 'StdDevGraphLargestPct',
        'AvgGraphDegreeAvg', 'AvgGraphDegreeP95', 'AvgGraphDegreeMax',
        'AvgEffectiveLowDegreeGroups', 'AvgEffectiveLowWeightGroups', 'AvgEffectiveHighErrGroups',
        'AvgEffectiveGroupWeightAvg', 'AvgEffectiveGroupErrAvg',
        'AvgEffectiveLowWeightGroupPairs', 'AvgEffectiveHighErrGroupPairs',
        'AvgEffectiveGroupPairWeightAvg', 'AvgEffectiveGroupPairErrAvg',
        'AvgRoleLocalValidGroupPairs', 'AvgRoleLocalBridgeGroupPairs', 'AvgRoleLocalValidWeight', 'AvgRoleLocalErrPerWeight',
        'AvgRoleMidValidGroupPairs', 'AvgRoleMidBridgeGroupPairs', 'AvgRoleMidValidWeight', 'AvgRoleMidErrPerWeight',
        'AvgRoleLongValidGroupPairs', 'AvgRoleLongBridgeGroupPairs', 'AvgRoleLongValidWeight', 'AvgRoleLongErrPerWeight',
        'AvgRuntimeFilterBlockedGroupPairs', 'AvgRuntimeFilterSkippedPairs',
        'AvgRuntimeDownweightGroupPairs', 'AvgRuntimeDownweightProtectedLongRange',
        'AvgRuntimeDownweightProtectedBridge', 'AvgRuntimeDownweightProtectedRole',
        'AvgRuntimeDownweightRecoveredGroupPairs',
        'AvgRuntimeDownweightAppliedPairs', 'AvgRuntimeDownweightCoef',
        'AvgIcpMetricSuccessCount', 'AvgIcpMetricFailureCount', 'AvgIcpMetricMaxConsecutiveFailures', 'AvgIcpMetricFailureRet7',
        'AvgIcpMetricFailureOverlapFix', 'AvgIcpMetricFailureOverlapMove',
        'AvgRelocMetricTriggered', 'AvgRelocMetricSuccess', 'AvgRelocMetricFailure', 'AvgRelocMetricSuccessRate', 'AvgRelocMetricMaxConsecutiveFailures'
    )
} else {
    $headers = @(
        'Log', 'Config', 'Class', 'Frames', 'GroupPairs',
        'RawSelected', 'KeptSelected', 'DroppedSelected',
        'ValidPairs', 'ValidRatio', 'ValidWeight', 'PairErrPerWeight',
        'ValidGroupPairs', 'NoValidGroupPairs',
        'GrouperFinalGroups', 'GrouperAvgGroupSize', 'GrouperSplitCenterDiff',
        'LongRangeSelected', 'LongRangeValid', 'LongRangeValidWeight', 'LongRangeValidGroupPairs', 'LongRangeErrPerWeight',
        'LongRangeReserveRestored', 'QualityLowDegreeRestored', 'GraphProtectBeforeComponents', 'GraphProtectAfterComponents', 'GraphProtectRestored',
        'Over80Selected', 'Over80Valid', 'Over80ValidWeight',
        'FinalError', 'PoseTransP95', 'PoseRotP95',
        'ValidGroupCoverage', 'GraphComponents', 'GraphLargestPct',
        'GraphDegreeAvg', 'GraphDegreeP95', 'GraphDegreeMax',
        'EffectiveLowDegreeGroups', 'EffectiveLowWeightGroups', 'EffectiveHighErrGroups',
        'EffectiveGroupWeightAvg', 'EffectiveGroupWeightP95', 'EffectiveGroupErrAvg', 'EffectiveGroupErrP95',
        'EffectiveLowWeightGroupPairs', 'EffectiveHighErrGroupPairs',
        'EffectiveGroupPairWeightAvg', 'EffectiveGroupPairWeightP95', 'EffectiveGroupPairErrAvg', 'EffectiveGroupPairErrP95',
        'RoleLocalValidGroupPairs', 'RoleLocalBridgeGroupPairs', 'RoleLocalValidWeight', 'RoleLocalErrPerWeight',
        'RoleMidValidGroupPairs', 'RoleMidBridgeGroupPairs', 'RoleMidValidWeight', 'RoleMidErrPerWeight',
        'RoleLongValidGroupPairs', 'RoleLongBridgeGroupPairs', 'RoleLongValidWeight', 'RoleLongErrPerWeight',
        'RuntimeFilterBlockedGroupPairs', 'RuntimeFilterSkippedPairs',
        'RuntimeDownweightGroupPairs', 'RuntimeDownweightProtectedLongRange',
        'RuntimeDownweightProtectedBridge', 'RuntimeDownweightProtectedRole',
        'RuntimeDownweightRecoveredGroupPairs',
        'RuntimeDownweightAppliedPairs', 'RuntimeDownweightCoef',
        'IcpSuccessRate', 'RelocFailure',
        'IcpMetricSuccessCount',
        'IcpMetricFailureCount', 'IcpMetricFirstFailureFrame', 'IcpMetricLastFailureFrame',
        'IcpMetricMaxConsecutiveFailures', 'IcpMetricAvgFailureResidual',
        'IcpMetricAvgFailureOverlapFix', 'IcpMetricAvgFailureOverlapMove', 'IcpMetricFailureRet7',
        'IcpFailureReasonSummary', 'IcpFailureInitSourceSummary',
        'RelocMetricTriggered', 'RelocMetricSuccess', 'RelocMetricFailure', 'RelocMetricSuccessRate',
        'RelocMetricFirstFailureFrame', 'RelocMetricLastFailureFrame', 'RelocMetricMaxConsecutiveFailures',
        'RelocMetricTriggeredFrames', 'RelocFailureReasonSummary'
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
