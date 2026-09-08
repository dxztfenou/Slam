param(
    [int]$Repeat = 1,
    [string[]]$Cases = @('no-cap', 'cap80', 'bandTopK-d70'),
    [string]$OutputRoot = 'dist\experiments',
    [string[]]$ReferencePly = @(),
    [string]$ReferencePlyDir = '',
    [switch]$PlyAllowScale,
    [switch]$PlyAllowReflection,
    [double]$PlyVoxel = 0.15,
    [int]$PlySamplePoints = 50000,
    [int]$PlyEvalPoints = 100000,
    [double]$PlyTrimFraction = 0.85,
    [double]$PlySigma = 2.0,
    [int]$PlySigmaIterations = 2,
    [int]$PlyMinSourcePoints = 10000,
    [int]$PlyMinReferencePoints = 10000,
    [int]$PlyMinFitPoints = 1000,
    [int]$PlyMinEvalPoints = 5000,
    [int]$PlyMinSigmaPoints = 1000,
    [switch]$Build,
    [string]$ExePath = 'dist\bin\Release\SlamSample.exe',
    [string]$DataPath = 'D:\Data\output260128_CastModel_bareEquip_01\Upper\',
    [int]$StartIdx = 0,
    [int]$EndIdx = 1110,
    [string]$ConfigPath = 'SlamSample\algPara.json',
    [string]$EndMode = 'finish',
    [string]$LogTag = '',
    [int]$FinishTimeoutMs = 60000
)

$ErrorActionPreference = 'Stop'

$PrimaryFusionMeshName = 'FinalFusionFront.ply'
$BackgroundFusionMeshName = 'FinalFusionBack.ply'
$PauseBeforeOptimizationMeshName = 'PauseBeforeOptimizationFront.ply'
$PauseAfterOptimizationMeshName = 'PauseAfterOptimizationFront.ply'
$LegacyMeshArtifactNames = @('AftOptFront.ply', 'AftOptBack.ply', 'Paused.ply', 'PausedBfOpt.ply')
$MeshArtifactNames = @(
    $PrimaryFusionMeshName,
    $BackgroundFusionMeshName,
    $PauseBeforeOptimizationMeshName,
    $PauseAfterOptimizationMeshName
) + $LegacyMeshArtifactNames

function Set-CaseEnvironment {
    param([string]$Case)

    $env:SLAM_DIRECT_CENTER_DIFF_THR = '30'
    $env:SLAM_DIRECT_ANGLE_DIFF_THR = '60'
    Remove-Item Env:\SLAM_PAIR_DISTANCE_CAP -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_BAND_TOPK_POLICY -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_GRAPH_PROTECT -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_LONG_RANGE_RESERVE -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_LONG_RANGE_THRESHOLD -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_LONG_RANGE_PER_GROUP -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_QUALITY_POLICY -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_QUALITY_FILTER -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_LONG_RANGE_PROTECT_THRESHOLD -ErrorAction SilentlyContinue
    Remove-Item Env:\SLAM_PAIR_RUNTIME_LOCAL_SUPPORT_THRESHOLD -ErrorAction SilentlyContinue

    if ($Case -like 'particle-*') {
        return
    }

    switch ($Case) {
        'no-cap' { }
        'cap80' { $env:SLAM_PAIR_DISTANCE_CAP = '80' }
        'bandTopK-d70' { $env:SLAM_PAIR_BAND_TOPK_POLICY = 'd70_all_d80_k5' }
        'cap80-longrange' {
            $env:SLAM_PAIR_DISTANCE_CAP = '80'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
        }
        'quality-v1' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
        }
        'quality-v1-runtime-filter' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
            $env:SLAM_PAIR_RUNTIME_QUALITY_FILTER = 'low_weight_high_err_v1'
            $env:SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO = '0.25'
            $env:SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO = '2.0'
            $env:SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE = '2'
            $env:SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS = '32'
        }
        'quality-v1-runtime-downweight' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
            $env:SLAM_PAIR_RUNTIME_QUALITY_FILTER = 'low_weight_high_err_downweight_v1'
            $env:SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO = '0.25'
            $env:SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO = '2.0'
            $env:SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE = '2'
            $env:SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS = '32'
            $env:SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF = '0.35'
        }
        'quality-v1-runtime-downweight8' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
            $env:SLAM_PAIR_RUNTIME_QUALITY_FILTER = 'low_weight_high_err_downweight_v1'
            $env:SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO = '0.25'
            $env:SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO = '2.0'
            $env:SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE = '4'
            $env:SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS = '8'
            $env:SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF = '0.35'
        }
        'quality-v1-runtime-downweight-stable8' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
            $env:SLAM_PAIR_RUNTIME_QUALITY_FILTER = 'low_weight_high_err_downweight_stable_v1'
            $env:SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO = '0.25'
            $env:SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO = '2.0'
            $env:SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE = '4'
            $env:SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS = '8'
            $env:SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF = '0.35'
            $env:SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS = '2'
        }
        'quality-v1-runtime-downweight-stable8-lrprotect' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
            $env:SLAM_PAIR_RUNTIME_QUALITY_FILTER = 'low_weight_high_err_downweight_longrange_aware_v1'
            $env:SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO = '0.25'
            $env:SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO = '2.0'
            $env:SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE = '4'
            $env:SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS = '8'
            $env:SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF = '0.35'
            $env:SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS = '2'
            $env:SLAM_PAIR_RUNTIME_LONG_RANGE_PROTECT_THRESHOLD = '80'
        }
        'quality-v1-runtime-downweight-roleaware8' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
            $env:SLAM_PAIR_RUNTIME_QUALITY_FILTER = 'low_weight_high_err_downweight_role_aware_v1'
            $env:SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO = '0.25'
            $env:SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO = '2.0'
            $env:SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE = '4'
            $env:SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS = '8'
            $env:SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF = '0.35'
            $env:SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS = '2'
            $env:SLAM_PAIR_RUNTIME_LOCAL_SUPPORT_THRESHOLD = '60'
        }
        'quality-v1-runtime-downweight-recovery8' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
            $env:SLAM_PAIR_RUNTIME_QUALITY_FILTER = 'low_weight_high_err_downweight_recovery_v1'
            $env:SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO = '0.25'
            $env:SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO = '2.0'
            $env:SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE = '4'
            $env:SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS = '8'
            $env:SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF = '0.35'
            $env:SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS = '2'
        }
        'quality-v1-guard' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1_guard'
            $env:SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE = '3'
        }
        'quality-v1-bridge' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v1_bridge'
        }
        'quality-v2' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_rank_v2'
            $env:SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE = '16'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
        }
        'weight-floor-v1' {
            $env:SLAM_PAIR_QUALITY_POLICY = 'distance_weight_floor_v1'
            $env:SLAM_PAIR_LONG_RANGE_RESERVE = '1'
            $env:SLAM_PAIR_LONG_RANGE_THRESHOLD = '80'
            $env:SLAM_PAIR_LONG_RANGE_PER_GROUP = '1'
        }
        default {
            if ($Case -like 'reloc-*') {
                return
            }
            throw "Unknown case '$Case'. Supported cases: no-cap, cap80, bandTopK-d70, cap80-longrange, quality-v1, quality-v1-runtime-filter, quality-v1-runtime-downweight, quality-v1-runtime-downweight8, quality-v1-runtime-downweight-stable8, quality-v1-runtime-downweight-stable8-lrprotect, quality-v1-runtime-downweight-roleaware8, quality-v1-runtime-downweight-recovery8, quality-v1-guard, quality-v1-bridge, quality-v2, weight-floor-v1, particle-baseline, particle-wide, particle-dense, particle-dense-1500, particle-dense-7cube, particle-dense-7cube-2000, particle-mid, reloc-precheck-observe-dense, reloc-gate-delta150-dense, reloc-gate-refer-extra500-dense, reloc-trigger-earlier-dense, reloc-trigger-later-dense"
        }
    }
}

$Cases = @(
    $Cases |
        ForEach-Object { $_ -split ',' } |
        ForEach-Object { $_.Trim() } |
        Where-Object { $_ }
)
$ReferencePly = @(
    $ReferencePly |
        ForEach-Object { $_ -split ',' } |
        ForEach-Object { $_.Trim().Trim("'").Trim('"') } |
        Where-Object { $_ }
)
if ($ReferencePlyDir -ne '') {
    if (-not (Test-Path -LiteralPath $ReferencePlyDir -PathType Container)) {
        throw "ReferencePlyDir does not exist or is not a directory: $ReferencePlyDir"
    }
    $ReferencePly += @(
        Get-ChildItem -LiteralPath $ReferencePlyDir -Filter '*.ply' |
            Sort-Object Name |
            ForEach-Object { $_.FullName }
    )
}
$ReferencePly = @($ReferencePly | Select-Object -Unique)
$supportedCases = @('no-cap', 'cap80', 'bandTopK-d70', 'cap80-longrange', 'quality-v1', 'quality-v1-runtime-filter', 'quality-v1-runtime-downweight', 'quality-v1-runtime-downweight8', 'quality-v1-runtime-downweight-stable8', 'quality-v1-runtime-downweight-stable8-lrprotect', 'quality-v1-runtime-downweight-roleaware8', 'quality-v1-runtime-downweight-recovery8', 'quality-v1-guard', 'quality-v1-bridge', 'quality-v2', 'weight-floor-v1', 'particle-baseline', 'particle-wide', 'particle-dense', 'particle-dense-1500', 'particle-dense-7cube', 'particle-dense-7cube-2000', 'particle-mid', 'reloc-precheck-observe-dense', 'reloc-gate-delta150-dense', 'reloc-gate-refer-extra500-dense', 'reloc-trigger-earlier-dense', 'reloc-trigger-later-dense', 'reloc-expand-raycast-small9-dense', 'reloc-expand-raycast-yaw5-dense', 'reloc-multicandidate-dense', 'reloc-multicandidate-sparse4-dense', 'reloc-multicandidate-prefilter2-sparse4-dense')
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

function Remove-StaleArtifacts {
    param([string]$Repo)

    foreach ($name in $MeshArtifactNames) {
        Remove-Item -LiteralPath (Join-Path $Repo $name) -ErrorAction SilentlyContinue
    }
}

function Get-CasePairStrategy {
    param([string]$Case)

    if ($Case -like 'particle-*' -or $Case -like 'reloc-*') {
        return @{ preset = 'cap80' }
    }

    switch ($Case) {
        'no-cap' { return @{ preset = 'no-cap' } }
        'cap80' { return @{ preset = 'cap80'; distanceCap = 80.0 } }
        'bandTopK-d70' { return @{ preset = 'bandTopK-d70'; bandTopKPolicy = 'd70_all_d80_k5' } }
        'cap80-longrange' {
            return @{
                preset = 'cap80'
                distanceCap = 80.0
                enableLongRangeReserve = $true
                longRangeThreshold = 80.0
                longRangePerGroup = 1
            }
        }
        'quality-v1' { return @{ preset = 'quality-v1' } }
        'quality-v1-runtime-filter' {
            return @{
                preset = 'quality-v1'
                runtimeQualityFilter = 'low_weight_high_err_v1'
                runtimeLowWeightRatio = 0.25
                runtimeHighErrRatio = 2.0
                runtimeMinGroupDegree = 2
                runtimeMaxGroupPairs = 32
            }
        }
        'quality-v1-runtime-downweight' {
            return @{
                preset = 'quality-v1'
                runtimeQualityFilter = 'low_weight_high_err_downweight_v1'
                runtimeLowWeightRatio = 0.25
                runtimeHighErrRatio = 2.0
                runtimeMinGroupDegree = 2
                runtimeMaxGroupPairs = 32
                runtimeDownweightCoef = 0.35
            }
        }
        'quality-v1-runtime-downweight8' { return @{ preset = 'downweight8' } }
        'quality-v1-runtime-downweight-stable8' {
            return @{
                preset = 'quality-v1'
                runtimeQualityFilter = 'low_weight_high_err_downweight_stable_v1'
                runtimeLowWeightRatio = 0.25
                runtimeHighErrRatio = 2.0
                runtimeMinGroupDegree = 4
                runtimeMaxGroupPairs = 8
                runtimeDownweightCoef = 0.35
                runtimeMinEvidenceHits = 2
            }
        }
        'quality-v1-runtime-downweight-stable8-lrprotect' { return @{ preset = 'stable8LR' } }
        'quality-v1-runtime-downweight-roleaware8' {
            return @{
                preset = 'quality-v1'
                runtimeQualityFilter = 'low_weight_high_err_downweight_role_aware_v1'
                runtimeLowWeightRatio = 0.25
                runtimeHighErrRatio = 2.0
                runtimeMinGroupDegree = 4
                runtimeMaxGroupPairs = 8
                runtimeDownweightCoef = 0.35
                runtimeMinEvidenceHits = 2
                runtimeLocalSupportThreshold = 60.0
            }
        }
        'quality-v1-runtime-downweight-recovery8' {
            return @{
                preset = 'quality-v1'
                runtimeQualityFilter = 'low_weight_high_err_downweight_recovery_v1'
                runtimeLowWeightRatio = 0.25
                runtimeHighErrRatio = 2.0
                runtimeMinGroupDegree = 4
                runtimeMaxGroupPairs = 8
                runtimeDownweightCoef = 0.35
                runtimeMinEvidenceHits = 2
            }
        }
        'quality-v1-guard' {
            return @{
                preset = 'custom'
                qualityPolicy = 'distance_rank_v1_guard'
                qualityMinGroupDegree = 3
            }
        }
        'quality-v1-bridge' {
            return @{
                preset = 'custom'
                qualityPolicy = 'distance_rank_v1_bridge'
            }
        }
        'quality-v2' {
            return @{
                preset = 'custom'
                qualityPolicy = 'distance_rank_v2'
                qualityMinGroupDegree = 16
                enableLongRangeReserve = $true
                longRangeThreshold = 80.0
                longRangePerGroup = 1
            }
        }
        'weight-floor-v1' {
            return @{
                preset = 'custom'
                qualityPolicy = 'distance_weight_floor_v1'
                enableLongRangeReserve = $true
                longRangeThreshold = 80.0
                longRangePerGroup = 1
            }
        }
        default { throw "Unknown case '$Case'" }
    }
}

function Get-CaseParticleTrackConfig {
    param([string]$Case)

    switch ($Case) {
        'particle-baseline' {
            return @{
                particleTrackPtAfterSample = 1500
                particleCubeDistribution = @(7, 7, 3)
                particleDis = @(2.0, 2.0, 0.1)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
            }
        }
        'particle-wide' {
            return @{
                particleTrackPtAfterSample = 1500
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(3.0, 3.0, 0.15)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
            }
        }
        'particle-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
            }
        }
        'reloc-precheck-observe-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 1
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = 0
            }
        }
        'reloc-gate-delta150-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 2
                relocSelectedDeltaMax = 150.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = 0
            }
        }
        'reloc-gate-refer-extra500-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 2
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 500
                relocTriggerFailOffset = 0
            }
        }
        'reloc-trigger-earlier-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 1
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = -1
            }
        }
        'reloc-trigger-later-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 1
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = 2
            }
        }
        'reloc-expand-raycast-small9-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 1
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = 0
                relocExternalTrialMode = 1
            }
        }
        'reloc-expand-raycast-yaw5-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 1
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = 0
                relocExternalTrialMode = 2
                relocMultiCandidateEnable = $false
                relocMaxCandidates = 3
            }
        }
'reloc-multicandidate-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 1
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = 0
                relocExternalTrialMode = 0
                relocMultiCandidateEnable = $true
                relocMaxCandidates = 3
            }
        }
        'reloc-multicandidate-sparse4-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 1
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = 0
                relocExternalTrialMode = 0
                relocMultiCandidateEnable = $true
                relocMaxCandidates = 3
                relocCandidateSparseScoreEnable = $true
                relocCandidateSparseScoreStride = 4
                relocCandidateSparseScoreMinValid = 10
                relocCandidateSparseScoreFallbackFull = $true
            }
        }
        'reloc-multicandidate-prefilter2-sparse4-dense' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
                relocPrecheckMode = 2
                relocSelectedDeltaMax = -1.0
                relocReferValidExtraMin = 0
                relocTriggerFailOffset = 0
                relocExternalTrialMode = 0
                relocMultiCandidateEnable = $true
                relocMaxCandidates = 3
                relocCandidateSparseScoreEnable = $true
                relocCandidateSparseScoreStride = 4
                relocCandidateSparseScoreMinValid = 10
                relocCandidateSparseScoreFallbackFull = $true
            }
        }
        'particle-dense-1500' {
            return @{
                particleTrackPtAfterSample = 1500
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
            }
        }
        'particle-dense-7cube-2000' {
            return @{
                particleTrackPtAfterSample = 2000
                particleCubeDistribution = @(7, 7, 3)
                particleDis = @(1.0, 1.0, 0.05)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
            }
        }
        'particle-mid' {
            return @{
                particleTrackPtAfterSample = 1800
                particleCubeDistribution = @(9, 9, 3)
                particleDis = @(1.5, 1.5, 0.075)
                particleEllipsoid = $false
                particleTrackCorrDelRate = 0.5
                particleTrackDiagnostics = $true
            }
        }
        default { return $null }
    }
}

function New-CaseConfig {
    param(
        [string]$BaseConfig,
        [string]$Destination,
        [string]$Case
    )

    $json = Get-Content -LiteralPath $BaseConfig -Raw | ConvertFrom-Json
    if (-not $json.PSObject.Properties['realTimeReg']) {
        $json | Add-Member -MemberType NoteProperty -Name realTimeReg -Value ([pscustomobject]@{})
    }
    $strategy = [pscustomobject](Get-CasePairStrategy -Case $Case)
    $json.realTimeReg | Add-Member -MemberType NoteProperty -Name pairStrategy -Value $strategy -Force
    $particleConfig = Get-CaseParticleTrackConfig -Case $Case
    if ($null -ne $particleConfig) {
        if (-not $json.PSObject.Properties['track']) {
            $json | Add-Member -MemberType NoteProperty -Name track -Value ([pscustomobject]@{})
        }
        foreach ($key in $particleConfig.Keys) {
            $json.track | Add-Member -MemberType NoteProperty -Name $key -Value $particleConfig[$key] -Force
        }
    }
    $json | ConvertTo-Json -Depth 32 | Set-Content -LiteralPath $Destination -Encoding UTF8
}

$repo = (Resolve-Path '.').Path
$exe = Resolve-Path $ExePath
$baseConfig = Resolve-Path $ConfigPath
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
        $env:SLAM_SAMPLE_ENABLE_VTK = '0'
        $env:SLAM_SAMPLE_PRINT_PARAMS = '0'
        if ($ReferencePly.Count -gt 0) {
            $env:SLAM_SAMPLE_EXPORT_MESH = '1'
        } else {
            $env:SLAM_SAMPLE_EXPORT_MESH = '0'
        }
        $caseDir = Join-Path $runRoot ("{0:D2}_{1}" -f $round, $case)
        New-Item -ItemType Directory -Force -Path $caseDir | Out-Null
        $caseConfigPath = Join-Path $caseDir 'algPara.case.json'
        New-CaseConfig -BaseConfig $baseConfig -Destination $caseConfigPath -Case $case
        $consolePath = Join-Path $caseDir 'console.log'
        $before = Get-Date

        Write-Host "=== RUN round=$round case=$case started $($before.ToString('yyyy-MM-dd HH:mm:ss')) ==="
        Remove-StaleArtifacts -Repo $repo
        Push-Location $repo
        try {
            & $exe $DataPath $StartIdx $EndIdx $caseConfigPath $EndMode $LogTag $FinishTimeoutMs *> $consolePath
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
        Copy-IfExists -Path (Join-Path $repo $PrimaryFusionMeshName) -Destination (Join-Path $caseDir $PrimaryFusionMeshName)
        Copy-IfExists -Path (Join-Path $repo $BackgroundFusionMeshName) -Destination (Join-Path $caseDir $BackgroundFusionMeshName)
        Copy-IfExists -Path (Join-Path $repo $PauseBeforeOptimizationMeshName) -Destination (Join-Path $caseDir $PauseBeforeOptimizationMeshName)
        Copy-IfExists -Path (Join-Path $repo $PauseAfterOptimizationMeshName) -Destination (Join-Path $caseDir $PauseAfterOptimizationMeshName)

        $record = [pscustomobject]@{
            Round = $round
            Case = $case
            ExitCode = $exitCode
            DurationSeconds = [int](($after - $before).TotalSeconds)
            Directory = $caseDir
            Log = if ($null -ne $log) { Join-Path $caseDir $log.Name } else { '' }
        }
        $records += $record

        $primaryFusionMeshPath = Join-Path $caseDir $PrimaryFusionMeshName
        if ($ReferencePly.Count -gt 0 -and (Test-Path -LiteralPath $primaryFusionMeshPath)) {
            $compareCsv = Join-Path $caseDir 'ply_compare.csv'
            $compareArgs = @(
                (Join-Path $repo 'tools\compare_ply_to_reference.py'),
                '--source', $primaryFusionMeshPath,
                '--reference'
            )
            $compareArgs += $ReferencePly
            $compareArgs += @(
                '--format', 'csv',
                '--voxel', ([string]$PlyVoxel),
                '--sample-points', ([string]$PlySamplePoints),
                '--eval-points', ([string]$PlyEvalPoints),
                '--trim-fraction', ([string]$PlyTrimFraction),
                '--sigma', ([string]$PlySigma),
                '--sigma-iterations', ([string]$PlySigmaIterations),
                '--min-source-points', ([string]$PlyMinSourcePoints),
                '--min-reference-points', ([string]$PlyMinReferencePoints),
                '--min-fit-points', ([string]$PlyMinFitPoints),
                '--min-eval-points', ([string]$PlyMinEvalPoints),
                '--min-sigma-points', ([string]$PlyMinSigmaPoints),
                '--output', $compareCsv,
                '--transform-json', (Join-Path $caseDir 'ply_transform.json')
            )
            if ($PlyAllowScale) {
                $compareArgs += '--allow-scale'
            }
            if ($PlyAllowReflection) {
                $compareArgs += '--allow-reflection'
            }
            python @compareArgs
            if ($LASTEXITCODE -ne 0) {
                throw "PLY comparison failed for round=$round case=$case source=$PrimaryFusionMeshName. See $compareCsv"
            }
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
