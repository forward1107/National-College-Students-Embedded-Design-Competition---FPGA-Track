param([string]$ModelSimHome='D:\modelsim',[string[]]$Only=@())
$ErrorActionPreference='Stop'
$Root=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$Bin=Join-Path $ModelSimHome 'win64'
$Build=Join-Path $Root 'sim\build'
New-Item -ItemType Directory -Force -Path $Build | Out-Null
$Work=Join-Path $Build 'work'
$Ini=Join-Path $Build 'modelsim.ini'
if(-not (Test-Path -LiteralPath $Ini)) {
    Copy-Item -LiteralPath (Join-Path $ModelSimHome 'modelsim.ini') -Destination $Ini
    Set-ItemProperty -LiteralPath $Ini -Name IsReadOnly -Value $false
}
$Tests=@('tb_encoder','tb_user_encoder','tb_user_position','tb_bridge','tb_ttl_uart','tb_rotary_calibration','tb_ph_button','tb_ai_packet','tb_motion_reference','tb_ads1115','tb_ads_i2c_fault','tb_l20_async','tb_l20_predict','tb_l20_core','tb_l20_integral','tb_l20_live','tb_l20_observer','tb_l20_link','tb_l20_system','tb_l20_direction','tb_l20_mul','tb_l20_swing','tb_l20_auto','tb_l20_capture','tb_l20_blind','tb_l20_encoder_filter','tb_l20_user_profile','tb_v22_position_hold')
if($Only.Count -gt 0){$Tests=$Only}
Push-Location $Root
try {
    if(-not (Test-Path -LiteralPath (Join-Path $Work '_info'))) {
        & (Join-Path $Bin 'vlib.exe') $Work
        if($LASTEXITCODE -ne 0) {throw 'vlib failed'}
    }
    & (Join-Path $Bin 'vmap.exe') '-modelsimini' $Ini 'work' $Work
    if($LASTEXITCODE -ne 0) {throw 'vmap failed'}
    $Sources=@(Get-ChildItem -LiteralPath (Join-Path $Root 'src') -Filter '*.v' | Select-Object -ExpandProperty FullName)
    $Benches=@(Get-ChildItem -LiteralPath (Join-Path $Root 'sim') -Filter '*.sv' | Select-Object -ExpandProperty FullName)
    & (Join-Path $Bin 'vlog.exe') '-modelsimini' $Ini '-sv' ('+incdir+'+(Join-Path $Root 'src')) '-work' 'work' @Sources @Benches
    if($LASTEXITCODE -ne 0) {throw 'vlog failed'}
    foreach($Test in $Tests) {
        $Text=& (Join-Path $Bin 'vsim.exe') '-modelsimini' 'sim/build/modelsim.ini' '-c' '-lib' 'work' $Test '-wlf' ('sim/build/'+$Test+'.wlf') '-do' 'do scripts/run_sim.do' 2>&1
        $Code=$LASTEXITCODE
        $Text | Set-Content -LiteralPath (Join-Path $Build ($Test+'.log')) -Encoding utf8
        $Text | Write-Output
        if($Code -ne 0 -or -not ($Text -match "PASS $Test") -or ($Text -match "\*\* (Fatal|Error):")) {throw "$Test failed; see sim/build/$Test.log"}
    }
    Write-Output 'PASS ALL V22 RTL TESTS'
} finally {Pop-Location}





