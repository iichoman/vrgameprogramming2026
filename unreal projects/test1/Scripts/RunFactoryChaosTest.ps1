param(
    [ValidateSet('Physics','Cycle','Lifecycle','Cabin','Doors')][string]$Mode='Physics',
    [ValidateRange(0,86400)][int]$TimeoutSeconds=0,
    [ValidateRange(15,240)][double]$ControlHz=120,
    [switch]$SkipBuild,
    [switch]$WheelsOnly,
    [switch]$BakeRoutes,
    [switch]$TwoProducts,
    [ValidateRange(0.1,1.0)][double]$WheelSpeed=1.0,
    [switch]$ContactTrace,
    [switch]$ShowGame,
    [ValidateSet('1','2','3')][string]$CollisionCullCm,
    [ValidateSet(100,500)][int]$CullReferenceCm,
    [ValidateSet('Seat_Front_Row','Seat_Rear_Row','Seat_Front_L','Seat_Front_R','Seat_Rear_Cushion','Seat_Rear_Back_L','Seat_Rear_Back_R','Seat_Rear_Bolster_L','Seat_Rear_Bolster_R','Windshield','RearGlass')]
    [string]$ModuleCase,
    [ValidateSet('Seat_Front_Row','Seat_Rear_Row','Seat_Front_L','Seat_Front_R','Seat_Rear_Cushion','Seat_Rear_Back_L','Seat_Rear_Back_R','Seat_Rear_Bolster_L','Seat_Rear_Bolster_R','Windshield','RearGlass')]
    [string[]]$ModuleCases,
    [ValidateSet('None','ImpulseRecovery','BrokenGrip','ZeroGripSetting')][string]$Disturbance='None',
    [string]$EngineRoot='C:\Program Files\Epic Games\UE_5.8'
)
$ErrorActionPreference='Stop'
if(!$TimeoutSeconds){$TimeoutSeconds=if($Mode -in 'Cycle','Cabin','Doors'){3600}else{600}}
if($ModuleCases){
    if($Mode -ne 'Cabin' -or $ModuleCase -or ($ModuleCases|Select-Object -Unique).Count -ne $ModuleCases.Count){
        throw 'ModuleCases requires -Mode Cabin, unique IDs and no simultaneous -ModuleCase.'
    }
    if(!$PSBoundParameters.ContainsKey('TimeoutSeconds')){$TimeoutSeconds=[Math]::Min(86400,3600*$ModuleCases.Count)}
}
if(!$PSBoundParameters.ContainsKey('ControlHz') -and $Mode -in 'Cycle','Cabin','Doors'){$ControlHz=60}
$project=Split-Path $PSScriptRoot -Parent
$exe=Join-Path $EngineRoot 'Engine/Binaries/Win64/UnrealEditor-Cmd.exe'
if(!$SkipBuild){
    $file=(Get-Item -LiteralPath (Join-Path $project 'test1.uproject')).FullName
    $inUse=Get-CimInstance Win32_Process -Filter "Name='UnrealEditor.exe' OR Name='UnrealEditor-Cmd.exe'" |
        Where-Object {$_.CommandLine -and $_.CommandLine.Replace('/','\').IndexOf($file,[StringComparison]::OrdinalIgnoreCase) -ge 0}
    if($inUse){throw 'Unreal has this project open. To test its existing, already-built DLL use -SkipBuild. To test new native source, close that project and rerun.'}
    & (Join-Path $EngineRoot 'Engine/Build/BatchFiles/Build.bat') test1Editor Win64 Development "-Project=$file" -WaitMutex -NoHotReloadFromIDE -MaxParallelActions=3
    if($LASTEXITCODE -ne 0){throw "UnrealBuildTool failed: $LASTEXITCODE"}
}
$flags=@{Physics='FactoryChaosTest';Cycle='FactoryChaosCycleTest';Lifecycle='FactoryRobotLifecycleTest';Cabin='FactoryModuleStationTest';Doors='FactoryDoorStationTest'}
$reports=@{Physics='FactoryChaosReport.json';Cycle='FactoryChaosCycleReport.json';Lifecycle='FactoryRobotLifecycleReport.json';Cabin='FactoryModuleStationReport.json';Doors='FactoryDoorStationReport.json'}
$arguments=@((Join-Path $project 'test1.uproject'),'/Game/DigitalTwin/Maps/factory_p1','-game',('-'+$flags[$Mode]),"-FactoryChaosHz=$ControlHz",'-unattended','-nosplash','-nosound','-NoSourceControl',('-log=FactoryChaos'+$Mode+'.log'))
$windowStyle='Hidden'
if($ShowGame){
    $exe=Join-Path $EngineRoot 'Engine/Binaries/Win64/UnrealEditor.exe'
    $arguments+=@('-windowed','-ResX=960','-ResY=540')
    $windowStyle='Normal'
}else{$arguments+='-nullrhi'}
if(($WheelsOnly -or $Disturbance -ne 'None') -and $Mode -ne 'Cycle'){throw 'WheelsOnly and Disturbance require -Mode Cycle.'}
if($WheelsOnly){$arguments+='-FactoryChaosWheelsOnly'}
if(($BakeRoutes -or $TwoProducts) -and $Mode -notin 'Cycle','Doors'){throw 'Route baking requires a Cycle or Doors test.'}
if($TwoProducts -and ($WheelsOnly -or $Mode -ne 'Cycle' -or $Disturbance -ne 'None')){throw 'TwoProducts requires a complete production cycle.'}
if($BakeRoutes){$arguments+='-FactoryBakeRoutes'}
if($TwoProducts){$arguments+='-FactoryTwoProducts'}
if($ContactTrace){
    if($Mode -ne 'Cabin'){throw 'ContactTrace requires -Mode Cabin.'}
    $arguments+=@('-FactoryContactTrace','-trace=cpu,frame','-tracetailmb=16','-statnamedevents')
}
$collisionCVars=@()
if($CollisionCullCm){$collisionCVars+="p.Chaos.Solver.Collision.CullDistance=$CollisionCullCm"}
if($CullReferenceCm){
    $inverse=(1.0/$CullReferenceCm).ToString('0.###',[Globalization.CultureInfo]::InvariantCulture)
    $collisionCVars+="p.Chaos.Collision.CullDistanceReferenceSize=$inverse"
}
if($collisionCVars){$arguments+='-ForceDPCVars='+($collisionCVars -join ',')}
if($ModuleCase){
    if($Mode -ne 'Cabin'){throw 'ModuleCase requires -Mode Cabin.'}
    $arguments+="-FactoryModuleCase=$ModuleCase"
    $reports.Cabin="FactoryModuleStationReport_$ModuleCase.json"
}
if($ModuleCases){
    $arguments+='-FactoryModuleCases='+($ModuleCases -join ',')
    $reports.Cabin='FactoryModuleStationReport_batch.json'
}
if($Disturbance -eq 'ImpulseRecovery'){$arguments+='-FactoryChaosRecoveryTest'}
if($Disturbance -eq 'BrokenGrip'){$arguments+='-FactoryChaosBreakGripTest'}
if($Disturbance -eq 'ZeroGripSetting'){$arguments+='-FactoryNoGripTest';$reports.Cycle='FactoryZeroGripReport.json'}
if($PSBoundParameters.ContainsKey('WheelSpeed')){
    if($Mode -ne 'Cycle' -or !$WheelsOnly -or $Disturbance -ne 'None'){throw 'WheelSpeed requires Cycle -WheelsOnly with no disturbance.'}
    $arguments+='-FactoryWheelSpeed='+$WheelSpeed.ToString([Globalization.CultureInfo]::InvariantCulture)
    $reports.Cycle='FactoryWheelSpeedReport.json'
}
$started=[DateTime]::UtcNow
$quoted=@($arguments | ForEach-Object {'"'+$_+'"'})
$process=Start-Process -FilePath $exe -ArgumentList $quoted -WorkingDirectory $project -WindowStyle $windowStyle -PassThru
if(-not $process.WaitForExit($TimeoutSeconds*1000)){
    Stop-Process -Id $process.Id
    throw "Chaos $Mode test timed out; inspect Saved/Logs/FactoryChaos$Mode.log."
}
$process.Refresh()
$report=Join-Path $project ('Saved/'+$reports[$Mode])
if(-not(Test-Path -LiteralPath $report) -or (Get-Item -LiteralPath $report).LastWriteTimeUtc -lt $started){throw 'Missing or stale report. Build the current C++ source before testing.'}
$result=Get-Content -LiteralPath $report -Raw -Encoding UTF8 | ConvertFrom-Json
if($collisionCVars){
    $log=Join-Path $project "Saved/Logs/FactoryChaos$Mode.log"
    foreach($cvar in $collisionCVars){
        $applied='Setting CommandLine Device Profile CVar: [['+$cvar.Replace('=',':')+']]'
        $blocked=[regex]::Escape($cvar.Split('=')[0])+'.*requested priority is too low'
        if(!(Select-String -LiteralPath $log -SimpleMatch $applied -Quiet) -or (Select-String -LiteralPath $log -Pattern $blocked -Quiet)){throw "Chaos override $cvar was not applied. Inspect $log"}
    }
    if($CollisionCullCm){$result | Add-Member -NotePropertyName test_collision_cull_cm -NotePropertyValue ([int]$CollisionCullCm)}
    if($CullReferenceCm){$result | Add-Member -NotePropertyName test_cull_reference_cm -NotePropertyValue $CullReferenceCm}
    $result | Add-Member -NotePropertyName process_wall_seconds -NotePropertyValue (([DateTime]::UtcNow-$started).TotalSeconds)
}
$result | ConvertTo-Json -Depth 8
if($process.ExitCode -ne 0 -or -not $result.success){throw "Chaos $Mode test failed: $report"}
