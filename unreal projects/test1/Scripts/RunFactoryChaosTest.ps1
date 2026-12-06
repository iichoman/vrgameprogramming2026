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
    [switch]$SeatSurvey,
    [switch]$WithUpstreamFixture,
    [string[]]$UpstreamParts,
    [ValidatePattern('^(FactoryModuleStationReport_[A-Za-z0-9_]+|[A-Fa-f0-9]{32})$')][string]$UpstreamReport,
    [switch]$StopOnFailure,
    [ValidateRange(0.1,1.0)][double]$ModuleTravelRatio=1.0,
    [switch]$ShowGame,
    [ValidateSet('1','2','3')][string]$CollisionCullCm,
    [ValidateSet(100,500)][int]$CullReferenceCm,
    [ValidateSet('Seat_Front_Row','Seat_Rear_Row','Seat_Front_L','Seat_Front_R','Seat_Rear_Cushion','Seat_Rear_Back_L','Seat_Rear_Back_R','Seat_Rear_Bolster_L','Seat_Rear_Bolster_R','Windshield','RearGlass')]
    [string]$ModuleCase,
    [string[]]$ModuleCases,
    [ValidatePattern('^[A-Za-z0-9_]{1,32}$')][string]$ReportTag,
    [ValidateSet('None','ImpulseRecovery','BrokenGrip','ZeroGripSetting')][string]$Disturbance='None',
    [string]$EngineRoot='C:\Program Files\Epic Games\UE_5.8'
)
$ErrorActionPreference='Stop'
if($StopOnFailure -and ($Mode -ne 'Cabin' -or !$ModuleCases)){throw 'StopOnFailure requires a Cabin -ModuleCases sequence.'}
if($UpstreamReport -and !$WithUpstreamFixture){throw 'UpstreamReport requires WithUpstreamFixture.'}
if($UpstreamParts -and !$WithUpstreamFixture){throw 'UpstreamParts requires WithUpstreamFixture.'}
if($WithUpstreamFixture){
    if($Mode -ne 'Cabin' -or !$ModuleCase -or $ModuleCases){throw 'WithUpstreamFixture requires a single Cabin -ModuleCase.'}
    if(!$ReportTag){$ReportTag='Upstream'}
}
if(!$TimeoutSeconds){$TimeoutSeconds=if($TwoProducts){7200}elseif($Mode -in 'Cycle','Cabin','Doors'){3600}else{600}}
if($ModuleCases){
    # Windows PowerShell -File supplies comma-delimited native arguments as
    # one string. Also accept a normal array from a PowerShell session.
    $ModuleCases=@($ModuleCases | ForEach-Object { $_.Split(',') } | ForEach-Object { $_.Trim() })
    $supported=($MyInvocation.MyCommand.Parameters['ModuleCase'].Attributes |
        Where-Object { $_ -is [System.Management.Automation.ValidateSetAttribute] }).ValidValues
    if(@($ModuleCases | Where-Object { $_ -notin $supported }).Count){throw 'Unknown cabin module in -ModuleCases.'}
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
$comparisonSuffix=if($PSBoundParameters.ContainsKey('ModuleTravelRatio')){'_travel_'+[Math]::Round(1000*$ModuleTravelRatio,[MidpointRounding]::AwayFromZero)}else{''}
if($ReportTag -and $Mode -ne 'Cabin'){throw 'ReportTag requires -Mode Cabin.'}
$tagSuffix=if($ReportTag){'_'+$ReportTag}else{''}
$logName='FactoryChaos'+$Mode+$(if($ModuleCases){'_batch'}else{''})+$comparisonSuffix+$tagSuffix+'.log'
$arguments=@((Join-Path $project 'test1.uproject'),'/Game/DigitalTwin/Maps/factory_p1','-game',('-'+$flags[$Mode]),"-FactoryChaosHz=$ControlHz",'-unattended','-nosplash','-nosound','-NoSourceControl',('-log='+$logName))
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
if($WithUpstreamFixture){$arguments+='-FactoryUpstreamFixture'}
if($UpstreamParts){
    $selection=@($UpstreamParts | ForEach-Object { $_.Split(',') } | ForEach-Object { $_.Trim() })
    if(@($selection | Where-Object { $_ -notmatch '^(Seat_Front_[LR]|Seat_Rear_(Cushion|Back_[LR]|Bolster_[LR])|Windshield|RearGlass)$' -or $_ -eq $ModuleCase }).Count -or
       @($selection|Select-Object -Unique).Count -ne $selection.Count){throw 'Invalid or repeated upstream fixture part.'}
    $arguments+='-FactoryUpstreamParts='+($selection -join ',')
}
if($UpstreamReport){$arguments+="-FactoryUpstreamReport=$UpstreamReport"}
if($StopOnFailure){$arguments+='-FactoryStopOnModuleFailure'}
if($ContactTrace){
    if($Mode -ne 'Cabin'){throw 'ContactTrace requires -Mode Cabin.'}
    $arguments+=@('-FactoryContactTrace','-trace=cpu,frame','-tracetailmb=16','-statnamedevents')
}
if($SeatSurvey){
    if($Mode -ne 'Cabin'){throw 'SeatSurvey requires -Mode Cabin.'}
    $arguments+='-FactorySeatSurvey'
}
if($PSBoundParameters.ContainsKey('ModuleTravelRatio')){
    if($Mode -ne 'Cabin' -or !$ModuleCase){throw 'ModuleTravelRatio requires one cabin -ModuleCase.'}
    $arguments+='-FactoryModuleTravelRatio='+$ModuleTravelRatio.ToString([Globalization.CultureInfo]::InvariantCulture)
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
    $reports.Cabin="FactoryModuleStationReport_$ModuleCase$comparisonSuffix.json"
}
if($ModuleCases){
    $arguments+='-FactoryModuleCases='+($ModuleCases -join ',')
    $reports.Cabin='FactoryModuleStationReport_batch.json'
}
if($ReportTag){
    $arguments+="-FactoryReportTag=$ReportTag"
    $reports.Cabin=[IO.Path]::GetFileNameWithoutExtension($reports.Cabin)+$tagSuffix+'.json'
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
    throw "Chaos $Mode test timed out; inspect Saved/Logs/$logName."
}
$process.Refresh()
$report=Join-Path $project ('Saved/'+$reports[$Mode])
if(-not(Test-Path -LiteralPath $report) -or (Get-Item -LiteralPath $report).LastWriteTimeUtc -lt $started){throw 'Missing or stale report. Build the current C++ source before testing.'}
$result=Get-Content -LiteralPath $report -Raw -Encoding UTF8 | ConvertFrom-Json
if($TwoProducts -and $result.success){
    $ids=@($result.exited_product_ids)
    if($ids.Count -ne 2 -or $ids[0] -eq $ids[1] -or $result.exited_vehicles -ne 2 -or $result.cycle_interval_s -le 0){
        throw 'Two distinct measured outfeeds are required.'
    }
    $products=foreach($id in $ids){
        if($id -notmatch '^[a-fA-F0-9]{32}$'){throw "Invalid outfeed vehicle ID: $id"}
        $productFile=Get-Item -LiteralPath (Join-Path $project "Saved/FactoryProducts/$id.json")
        $vehicle=Get-Content -LiteralPath $productFile.FullName -Raw -Encoding UTF8 | ConvertFrom-Json
        if($productFile.LastWriteTimeUtc -lt $started -or $vehicle.product_id -ne $id -or !$vehicle.passed -or !$vehicle.final_inspection_passed -or
           $null -eq $vehicle.outfeed_position_error_mm -or $vehicle.outfeed_position_error_mm -ge 2 -or $vehicle.outfeed_stable_s -le .4 -or
           $vehicle.line_stage -ne 'outfeed' -or $vehicle.operations_required -ne 17 -or $vehicle.operations_completed -ne 17 -or
           @($vehicle.operations).Count -ne 17 -or @($vehicle.operations | Where-Object { !$_.mount_retained }).Count -gt 0){
            throw "Incomplete product evidence for vehicle $id."
        }
        $vehicle | Select-Object product_id,operations_completed,final_inspection_at_s,outfeed_position_error_mm,prepare_wall_s,contact_planning_wall_s,transport_s,assembly_and_inspection_s,duration_s,exit_interval_s
    }
    $result | Add-Member -NotePropertyName products -NotePropertyValue @($products)
}
if($collisionCVars){
    $log=Join-Path $project "Saved/Logs/$logName"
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
