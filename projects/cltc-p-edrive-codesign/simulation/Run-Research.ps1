param([string]$Task = 'run_research')
$ErrorActionPreference = 'Stop'
$projectDir = (Resolve-Path -LiteralPath $PSScriptRoot).Path
if ([IO.Path]::GetPathRoot($projectDir) -ieq 'C:\') { throw 'Use a non-C project directory.' }
$workDir = Join-Path $projectDir '_work'
foreach ($entry in @('temp','prefs','cache','codegen','sdi')) {
    [IO.Directory]::CreateDirectory((Join-Path $workDir $entry)) | Out-Null
}
$old = @{}
$settings = @{ TEMP = "$workDir\temp"; TMP = "$workDir\temp"; TMPDIR = "$workDir\temp"; MATLAB_PREFDIR = "$workDir\prefs" }
try {
    foreach ($key in $settings.Keys) {
        $old[$key] = [Environment]::GetEnvironmentVariable($key,'Process')
        [Environment]::SetEnvironmentVariable($key,$settings[$key],'Process')
    }
    & matlab.exe -wait -sd $projectDir -logfile "$workDir\matlab.log" -batch "research_setup; $Task"
    if ($LASTEXITCODE -ne 0) { throw "MATLAB exit $LASTEXITCODE" }
} finally {
    foreach ($key in $old.Keys) { [Environment]::SetEnvironmentVariable($key,$old[$key],'Process') }
}
