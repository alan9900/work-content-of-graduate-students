[CmdletBinding()]
param([string]$MatlabExe = 'matlab.exe', [switch]$Gearbox, [switch]$ColdStart)

$ErrorActionPreference = 'Stop'
$projectDir = (Resolve-Path -LiteralPath $PSScriptRoot).ProviderPath
if ([IO.Path]::GetPathRoot($projectDir) -ieq 'C:\') {
    throw 'Run this project from a non-C drive.'
}
$matlab = (Get-Command -Name $MatlabExe -CommandType Application).Source
$workDir = Join-Path $projectDir '_work'
$tempDir = Join-Path $workDir 'temp'
$prefsDir = Join-Path $workDir 'matlab-prefs'
[IO.Directory]::CreateDirectory($tempDir) | Out-Null
[IO.Directory]::CreateDirectory($prefsDir) | Out-Null
$logFile = Join-Path $workDir 'CLTC-P.log'
if ($Gearbox) { $logFile = Join-Path $workDir 'CLTC-P_gearbox.log' }
if ($ColdStart) { $logFile = Join-Path $workDir 'CLTC-P_cold25.log' }

$runEnvironment = @{
    TEMP = $tempDir
    TMP = $tempDir
    TMPDIR = $tempDir
    MATLAB_PREFDIR = $prefsDir
}
$previousEnvironment = @{}
foreach ($key in $runEnvironment.Keys) {
    $previousEnvironment[$key] = [Environment]::GetEnvironmentVariable($key, 'Process')
    [Environment]::SetEnvironmentVariable($key, $runEnvironment[$key], 'Process')
}

$batch = @(
    'restoredefaultpath;'
    'verify_leaf2012_model();'
    "assert(strcmpi(get_param('traction_leaf2012','FileName'),fullfile(pwd,'traction_leaf2012.slx')), 'Unexpected model path.');"
    'run_leaf2012_cltcp_electrothermal();'
    'plot_leaf2012_cltcp_results();'
) -join ' '
if ($ColdStart) {
    $batch = 'restoredefaultpath; run_leaf2012_cold_start();'
} elseif ($Gearbox) {
    $batch = 'restoredefaultpath; run_leaf2012_gearbox();'
}

try {
    & $matlab -wait -sd $projectDir -logfile $logFile -batch $batch
    if ($LASTEXITCODE -ne 0) {
        throw "MATLAB exited with code $LASTEXITCODE. See $logFile"
    }
    Write-Output (Join-Path $projectDir 'results\LEAF2012')
}
finally {
    foreach ($key in $previousEnvironment.Keys) {
        [Environment]::SetEnvironmentVariable($key, $previousEnvironment[$key], 'Process')
    }
}
