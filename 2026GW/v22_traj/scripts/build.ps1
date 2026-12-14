param([string]$GowinHome='D:\Gowin\Gowin_V1.9.11.03_Education_x64',[switch]$ProjectSettings)
$ErrorActionPreference='Stop'
$Root=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$Exe=Join-Path $GowinHome 'IDE\bin\gw_sh.exe'
if(-not(Test-Path -LiteralPath $Exe)){throw 'gw_sh.exe not found; specify -GowinHome'}
New-Item -ItemType Directory -Force -Path (Join-Path $Root 'impl') | Out-Null
Push-Location $Root
try {
    # Capture native stderr as well; determine success from the process status.
    $ErrorActionPreference='Continue'
    python 'scripts/record_build_inputs.py'
    if($LASTEXITCODE -ne 0){throw 'Build input record failed'}
    $BuildTcl=if($ProjectSettings){'scripts/build_project.tcl'}else{'scripts/build.tcl'}
    $Text=& $Exe $BuildTcl 2>&1
    $Code=$LASTEXITCODE
    $ErrorActionPreference='Stop'
    $Text | Set-Content -LiteralPath (Join-Path $Root 'impl\build.log') -Encoding utf8
    $Text | Write-Output
    if($Code -ne 0){throw "Gowin failed: $Code"}
    Write-Output 'Gowin build finished; run scripts/verify_project.py to check actual pin/timing reports.'
} finally {Pop-Location}
