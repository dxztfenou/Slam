<#
.SYNOPSIS
  Backup copy created on 2026-04-28 to freeze the working Phase-1/Phase-2 automation script.
#>
param(
    [string]$DataDir   = 'D:\Data\output260128_CastModel_bareEquip_01',
    [int]$MaxFrames    = 1060,
    [string]$Tag       = 'run-upper-1060',
    [int]$TimeoutSeconds = 300
)

$ErrorActionPreference = 'Stop'

$hostRoot    = 'D:\code\dentalscanserviceinterface'
$buildRel    = 'build\Release'
$exePath     = Join-Path $hostRoot "$buildRel\DentalScanSystem.exe"
$targetIni   = Join-Path $hostRoot "$buildRel\ss_config.ini"
$flagPath    = Join-Path $hostRoot "$buildRel\developer_host_benchmark_upper.flag"
$rootIni     = Join-Path $hostRoot 'ss_config.ini'
$logDir      = Join-Path $env:APPDATA 'Aidite\DentalScanSystem_log'
$calibSource = Join-Path $hostRoot "$buildRel\res\scan\calibParams - 0128.yml"
$calibTarget = Join-Path $hostRoot "$buildRel\res\scan\config\calibParams.yml"

if (-not (Test-Path $exePath))           { throw "Host exe not found: $exePath" }
if (-not (Test-Path $rootIni))           { throw "Root ss_config.ini not found: $rootIni" }
if (-not (Test-Path $calibSource))       { throw "Calibration source not found: $calibSource" }
if (-not (Test-Path (Split-Path -Parent $calibTarget))) { throw "Calibration target directory not found: $(Split-Path -Parent $calibTarget)" }

$iniContent = Get-Content -LiteralPath $rootIni -Encoding UTF8

$normalizedDataDir = $DataDir -replace '\\', '/'
$newLines = [System.Collections.Generic.List[string]]::new()
$inLocalFrame = $false
$addedMaxFrames = $false
$addedStartFrame = $false

foreach ($line in $iniContent) {
    $trimmed = $line.Trim()

    if ($trimmed -match '^\[(.+)\]$') {
        if ($inLocalFrame -and $Matches[1] -ne 'LocalFrame') {
            if (-not $addedMaxFrames)  { $newLines.Add("max_frames=$MaxFrames") }
            if (-not $addedStartFrame) { $newLines.Add("start_frame=0") }
            $newLines.Add('')
        }
        $inLocalFrame = ($Matches[1] -eq 'LocalFrame')
        if ($inLocalFrame) {
            $addedMaxFrames = $false
            $addedStartFrame = $false
        }
        $newLines.Add($line)
        continue
    }

    if ($inLocalFrame -and $trimmed -eq '') {
        continue
    }

    if ($trimmed -match '^imgDir\.Upper\s*=') {
        $newLines.Add("imgDir.Upper=$normalizedDataDir")
        continue
    }
    if ($trimmed -match '^imgDir\.Lower\s*=') {
        $newLines.Add("imgDir.Lower=$normalizedDataDir")
        continue
    }
    if ($trimmed -match '^imgDir\.Occ1\s*=') {
        $newLines.Add("imgDir.Occ1=$normalizedDataDir")
        continue
    }
    if ($trimmed -match '^imgDir\.Occ2\s*=') {
        $newLines.Add("imgDir.Occ2=$normalizedDataDir")
        continue
    }
    if ($trimmed -match '^imgDir\s*=') {
        $newLines.Add("imgDir=$normalizedDataDir")
        continue
    }

    if ($inLocalFrame -and $trimmed -match '^max_frames\s*=') {
        $newLines.Add("max_frames=$MaxFrames")
        $addedMaxFrames = $true
        continue
    }
    if ($inLocalFrame -and $trimmed -match '^start_frame\s*=') {
        $newLines.Add("start_frame=0")
        $addedStartFrame = $true
        continue
    }

    $newLines.Add($line)
}

if ($inLocalFrame) {
    if (-not $addedMaxFrames)  { $newLines.Add("max_frames=$MaxFrames") }
    if (-not $addedStartFrame) { $newLines.Add("start_frame=0") }
}

$utf8NoBom = [System.Text.UTF8Encoding]::new($false)
[System.IO.File]::WriteAllLines($targetIni, $newLines, $utf8NoBom)
Write-Output "[INFO] ss_config.ini written to: $targetIni"

$flagContent = @"
max_frames=$MaxFrames
start_frame=0
auto_exit_after_pause=true
tag=$Tag
"@
Set-Content -LiteralPath $flagPath -Value $flagContent -Encoding ASCII
Write-Output "[INFO] Flag file written to: $flagPath"

Copy-Item -LiteralPath $calibSource -Destination $calibTarget -Force
$calibSourceHashBefore = (Get-FileHash -LiteralPath $calibSource -Algorithm SHA256).Hash
$calibTargetHashBefore = (Get-FileHash -LiteralPath $calibTarget -Algorithm SHA256).Hash
if ($calibSourceHashBefore -ne $calibTargetHashBefore) {
    throw "Calibration restore failed: target hash does not match source. source=$calibSource target=$calibTarget"
}
Write-Output "[INFO] Calibration restored: $calibTarget"

Get-Process -Name 'DentalScanSystem' -ErrorAction SilentlyContinue | Stop-Process -Force
Start-Sleep -Seconds 1

$existingLogs = @()
if (Test-Path $logDir) {
    $existingLogs = Get-ChildItem -LiteralPath $logDir -Filter '*.log' | Select-Object -ExpandProperty FullName
}

Write-Output "[INFO] Launching: $exePath"
$proc = Start-Process -FilePath $exePath -WorkingDirectory (Split-Path -Parent $exePath) -PassThru

$waited = $proc.WaitForExit($TimeoutSeconds * 1000)

if (-not $waited) {
    Write-Output "[WARN] Process did not exit within $TimeoutSeconds seconds. Killing PID=$($proc.Id)"
    Stop-Process -Id $proc.Id -Force -ErrorAction SilentlyContinue
    Start-Sleep -Seconds 2
    Get-Process -Name 'DentalScanSystem' -ErrorAction SilentlyContinue | Stop-Process -Force
} else {
    Write-Output "[INFO] Process exited with code: $($proc.ExitCode)"
}

$calibTargetHashAfter = (Get-FileHash -LiteralPath $calibTarget -Algorithm SHA256).Hash
if ($calibTargetHashAfter -ne $calibSourceHashBefore) {
    Write-Output "[ERROR] Calibration file changed during run: $calibTarget"
    Write-Output "[ERROR] Expected SHA256: $calibSourceHashBefore"
    Write-Output "[ERROR] Actual   SHA256: $calibTargetHashAfter"
    exit 2
}
Write-Output "[INFO] Calibration unchanged after run: $calibTarget"

Start-Sleep -Seconds 1
$allLogs = Get-ChildItem -LiteralPath $logDir -Filter '*.log' | Sort-Object LastWriteTime -Descending
$newLog = $allLogs | Where-Object { $_.FullName -notin $existingLogs } | Select-Object -First 1

if ($newLog) {
    Write-Output "[RESULT] Log file: $($newLog.FullName)"
    $keyLines = Select-String -LiteralPath $newLog.FullName -Pattern 'HostBenchmarkUpper|imgPath=|PauseSlam scanMesh points|reached target frame|Scanner is not Connected' | Select-Object -First 20
    if ($keyLines) {
        Write-Output "`n--- Key log lines ---"
        $keyLines | ForEach-Object { Write-Output $_.Line }
    }
} else {
    Write-Output "[WARN] No new log file found in: $logDir"
}
