param(
    [ValidateSet('Physics','Cycle','Lifecycle','Cabin','Doors','Vision')][string]$Mode='Physics',
    [ValidateRange(0,86400)][int]$TimeoutSeconds=0,
    [ValidateRange(15,240)][double]$ControlHz=120,
    [switch]$SkipBuild,
    [switch]$BuildAlongsideEditor,
    [switch]$WheelsOnly,
    [switch]$SafetyWorker,
    [switch]$DoorLaser,
    [switch]$EditorPIE,
    [Alias('AutomaticPaths')][switch]$AutoWheelCycle,
    [ValidateSet('wheel_fl')][string]$WheelCase,
    [ValidateSet('Auto','Preset')][string]$WheelPathMode='Auto',
    [switch]$StockWheelSupply,
    [switch]$SwitchWheelModeAfterGrip,
    [switch]$BakeRoutes,
    [switch]$TwoProducts,
    [ValidateRange(0.1,1.0)][double]$WheelSpeed=1.0,
    [switch]$ContactTrace,
    [switch]$SeatSurvey,
    [switch]$PlanSeatIngress,
    [switch]$SeatRepeatStart,
    [ValidateRange(0,16)][int]$SeatFixtureRank=0,
    [switch]$WithUpstreamFixture,
    [string[]]$UpstreamParts,
    [ValidatePattern('^(FactoryModuleStationReport_[A-Za-z0-9_]+|[A-Fa-f0-9]{32})$')][string]$UpstreamReport,
    [switch]$StopOnFailure,
    [ValidateRange(0.1,1.0)][double]$ModuleTravelRatio=1.0,
    [switch]$ShowGame,
    [ValidateSet('1','2','3')][string]$CollisionCullCm,
    [ValidateSet(100,500)][int]$CullReferenceCm,
    [ValidateSet('Seat_Front_Row','Seat_Rear_Row','Seat_Folding_Bench','Seat_Front_L','Seat_Front_R','Seat_Rear_Cushion','Seat_Rear_Back_L','Seat_Rear_Back_R','Seat_Rear_Bolster_L','Seat_Rear_Bolster_R','Windshield','RearGlass')]
    [string]$ModuleCase,
    [string[]]$ModuleCases,
    [ValidatePattern('^[A-Za-z0-9_]{1,32}$')][string]$ReportTag,
    [ValidateSet('None','ImpulseRecovery','BrokenGrip','ZeroGripSetting','WeakGripRecovery')][string]$Disturbance='None',
    [string]$EngineRoot='C:\Program Files\Epic Games\UE_5.8',
    [ValidateSet('factory_p1','factory_p2')][string]$Map='factory_p1'
)
$ErrorActionPreference='Stop'
if($SafetyWorker -and ($Mode -ne 'Cycle' -or $TwoProducts -or $WheelCase -or $EditorPIE -or $Disturbance -ne 'None' -or $PSBoundParameters.ContainsKey('WheelSpeed'))){throw 'SafetyWorker runs a single production cycle or its wheel station.'}
if($DoorLaser -and ($Mode -ne 'Doors' -or $ReportTag -or $BakeRoutes)){throw 'DoorLaser requires Doors mode and writes its own scan report.'}
if($Disturbance -eq 'WeakGripRecovery' -and (!$WheelsOnly -or $AutoWheelCycle)){throw 'WeakGripRecovery runs the wheel station using its preset routes.'}
if($EditorPIE -and ($Mode -ne 'Cycle' -or !$WheelsOnly -or $ShowGame -or $Disturbance -ne 'None')){throw 'EditorPIE requires a wheel station Cycle test with no injected disturbance.'}
if(!$WheelCase -and ($PSBoundParameters.ContainsKey('WheelPathMode') -or $StockWheelSupply -or $SwitchWheelModeAfterGrip)){
    throw 'WheelPathMode, StockWheelSupply and SwitchWheelModeAfterGrip require -WheelCase.'
}
if($WheelCase -and ($Mode -ne 'Cycle' -or $WheelsOnly -or $TwoProducts -or $BakeRoutes -or $Disturbance -ne 'None')){
    throw 'WheelCase requires a single Cycle task with an independent empty cache.'
}
if($StopOnFailure -and ($Mode -ne 'Cabin' -or !$ModuleCases)){throw 'StopOnFailure requires a Cabin -ModuleCases sequence.'}
if(($PlanSeatIngress -or $SeatRepeatStart -or $PSBoundParameters.ContainsKey('SeatFixtureRank')) -and
    ($Mode -ne 'Cabin' -or $Map -ne 'factory_p2' -or $ModuleCase -ne 'Seat_Front_L' -or $ModuleCases)){
    throw 'Seat ingress commissioning uses a single factory_p2 Cabin -ModuleCase Seat_Front_L.'
}
if($PSBoundParameters.ContainsKey('SeatFixtureRank') -and !$PlanSeatIngress){throw 'SeatFixtureRank requires PlanSeatIngress.'}
if($UpstreamReport -and !$WithUpstreamFixture){throw 'UpstreamReport requires WithUpstreamFixture.'}
if($UpstreamParts -and !$WithUpstreamFixture){throw 'UpstreamParts requires WithUpstreamFixture.'}
if($WithUpstreamFixture){
    if(!(($Mode -eq 'Cabin' -and ($ModuleCase -or $ModuleCases)) -or ($Mode -eq 'Doors' -and !$UpstreamParts))){throw 'WithUpstreamFixture requires selected Cabin cases or the complete Doors input fixture.'}
    if($Mode -eq 'Cabin' -and !$ReportTag){$ReportTag=if($Map -eq 'factory_p2'){'P2Upstream'}else{'Upstream'}}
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
    if($inUse -and !$BuildAlongsideEditor){throw 'Unreal has this project open. Use -BuildAlongsideEditor for a numbered test DLL, or -SkipBuild to test the existing DLL.'}
    $moduleFlags=@()
    $buildJobs=3
    if($inUse){
        $suffix=Get-Random -Minimum 100000 -Maximum 999999
        $moduleFlags=@("-ModuleWithSuffix=test1,$suffix",'-NoUBA')
        $buildJobs=1
    }
    & (Join-Path $EngineRoot 'Engine/Build/BatchFiles/Build.bat') test1Editor Win64 Development "-Project=$file" @moduleFlags -WaitMutex -NoHotReloadFromIDE "-MaxParallelActions=$buildJobs"
    if($LASTEXITCODE -ne 0){throw "UnrealBuildTool failed: $LASTEXITCODE"}
    if($inUse){
        $manifest=Get-Content -Raw -LiteralPath (Join-Path $project 'Binaries/Win64/UnrealEditor.modules') | ConvertFrom-Json
        if($manifest.Modules.test1 -ne "UnrealEditor-test1-$suffix.dll"){throw 'The headless editor would not load the just-built module.'}
    }
}
if($Mode -eq 'Vision'){
    $target='DigitalTwin.Assembly.WristDepthCamera'
    $report=Join-Path $project ('Saved/FactoryWristCameraTests/'+[Guid]::NewGuid().ToString('N'))
    $argsList=@((Join-Path $project 'test1.uproject'),'-unattended','-nullrhi','-nosound','-NoLiveCoding',
        "-ExecCmds=Automation RunTests $target",'-TestExit=Automation Test Queue Empty',"-ReportExportPath=$report",'-log=FactoryWristCameraTest.log')
    $quoted=@($argsList | ForEach-Object {'"'+$_+'"'})
    $process=Start-Process -FilePath $exe -ArgumentList $quoted -WorkingDirectory $project -WindowStyle Hidden -PassThru
    if(!$process.WaitForExit($TimeoutSeconds*1000)){Stop-Process -Id $process.Id;throw 'Camera automation timed out.'}
    $process.Refresh()
    $result=Get-Content -LiteralPath (Join-Path $report 'index.json') -Raw -Encoding UTF8 | ConvertFrom-Json
    $passed=@($result.tests | Where-Object {$_.fullTestPath -eq $target -and $_.state -eq 'Success'})
    if($process.ExitCode -ne 0 -or $passed.Count -ne 1){throw "Camera automation failed: $report/index.json"}
    Write-Output "Camera registration and occlusion passed: $report/index.json"
    return
}
$flags=@{Physics='FactoryChaosTest';Cycle='FactoryChaosCycleTest';Lifecycle='FactoryRobotLifecycleTest';Cabin='FactoryModuleStationTest';Doors='FactoryDoorStationTest'}
$reports=@{Physics='FactoryChaosReport.json';Cycle='FactoryChaosCycleReport.json';Lifecycle='FactoryRobotLifecycleReport.json';Cabin='FactoryModuleStationReport.json';Doors='FactoryDoorStationReport.json'}
if($Map -eq 'factory_p2'){
    $reports.Physics='FactoryP2StockPhysicsReport.json'
    $reports.Cycle=if($TwoProducts){'FactoryP2PipelineReport.json'}else{'FactoryP2ChaosCycleReport.json'}
    if($Mode -eq 'Cabin' -and !$ReportTag){$ReportTag='P2'}
}
$comparisonSuffix=if($PSBoundParameters.ContainsKey('ModuleTravelRatio')){'_travel_'+[Math]::Round(1000*$ModuleTravelRatio,[MidpointRounding]::AwayFromZero)}else{''}
if($ReportTag -and $Mode -notin 'Cabin','Doors'){throw 'ReportTag requires -Mode Cabin or Doors.'}
$tagSuffix=if($ReportTag){'_'+$ReportTag}else{''}
$wheelSuffix=if($WheelCase){'_'+$WheelCase+$(if($WheelPathMode -eq 'Preset'){'_Preset'})+$(if($StockWheelSupply){'_Stock'})}elseif($WheelsOnly){if($EditorPIE){'_WheelsPIE'}else{'_Wheels'}}else{''}
$mapSuffix=if($Map -eq 'factory_p2' -and $TwoProducts){'_P2Pipeline'}elseif($Map -eq 'factory_p2' -and $Mode -ne 'Cabin'){'_P2'}else{''}
$logName='FactoryChaos'+$Mode+$mapSuffix+$(if($ModuleCases){'_batch'}else{$wheelSuffix})+$comparisonSuffix+$tagSuffix+'.log'
if($SafetyWorker){$logName=$logName.Replace('.log','_SafetyWorker.log')}
if($DoorLaser){$logName=$logName.Replace('.log','_Laser.log')}
if($Disturbance -eq 'WeakGripRecovery'){$logName=$logName.Replace('.log','_WeakGrip.log')}
$arguments=@((Join-Path $project 'test1.uproject'),"/Game/DigitalTwin/Maps/$Map",'-game',('-'+$flags[$Mode]),"-FactoryChaosHz=$ControlHz",'-unattended','-nosplash','-nosound','-NoSourceControl',('-log='+$logName))
$windowStyle='Hidden'
if($WheelCase){
    $arguments+="-FactoryWheelCase=$WheelCase";$reports.Cycle="FactoryWheelCase$wheelSuffix.json"
    if($WheelPathMode -eq 'Preset'){$arguments+='-FactoryPresetWheelPaths'}
    if($StockWheelSupply){$arguments+='-FactoryStockWheelSupply'}
    if($SwitchWheelModeAfterGrip){$arguments+='-FactorySwitchWheelModeAfterGrip'}
}
if($EditorPIE){
    $exe=Join-Path $EngineRoot 'Engine/Binaries/Win64/UnrealEditor.exe'
    $entry=(Join-Path $PSScriptRoot 'run_factory_wheel_pie.py').Replace('\','/')
    $arguments=@($arguments | Where-Object {$_ -ne '-game'})
    $arguments+=@("-ExecutePythonScript=$entry",'-FactoryWheelPIE','-EnablePlugins=PythonScriptPlugin','-RenderOffscreen','-NoLiveCoding','-windowed','-ForceRes','-ResX=960','-ResY=540')
}elseif($ShowGame){
    $exe=Join-Path $EngineRoot 'Engine/Binaries/Win64/UnrealEditor.exe'
    $arguments+=@('-windowed','-ResX=960','-ResY=540')
    $windowStyle='Normal'
}else{$arguments+='-nullrhi'}
if($AutoWheelCycle){
    if($Mode -notin 'Cycle','Cabin','Doors' -or $WheelCase){throw 'AutomaticPaths requires a Cycle, Cabin or Doors test.'}
    $arguments+='-FactoryAutoWheelCycle'
}
if(($WheelsOnly -or $Disturbance -ne 'None') -and $Mode -ne 'Cycle'){throw 'WheelsOnly and Disturbance require -Mode Cycle.'}
if($WheelsOnly){$arguments+='-FactoryChaosWheelsOnly'}
if($DoorLaser){$arguments+='-FactoryDoorLaserTest';$reports.Doors='FactoryDoorLaserReport.json'}
if($SafetyWorker){
    $arguments+='-FactorySafetyWorkerCheck'
    $reports.Cycle=if($WheelsOnly){'FactorySafetyWorkerWheels.json'}else{'FactorySafetyWorkerCycle.json'}
}
if($PlanSeatIngress){$arguments+='-FactoryPlanSeatIngress'}
if($PSBoundParameters.ContainsKey('SeatFixtureRank')){$arguments+="-FactorySeatFixtureRank=$SeatFixtureRank"}
if($SeatRepeatStart){$arguments+='-FactorySeatRepeatStart'}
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
    $reports[$Mode]=[IO.Path]::GetFileNameWithoutExtension($reports[$Mode])+$tagSuffix+'.json'
}
if($Disturbance -eq 'ImpulseRecovery'){$arguments+='-FactoryChaosRecoveryTest'}
if($Disturbance -eq 'BrokenGrip'){$arguments+='-FactoryChaosBreakGripTest'}
if($Disturbance -eq 'WeakGripRecovery'){$arguments+='-FactoryWeakGripRecovery';$reports.Cycle='FactoryWeakGripReplacement.json'}
if($Disturbance -eq 'ZeroGripSetting'){$arguments+='-FactoryNoGripTest';$reports.Cycle='FactoryZeroGripReport.json'}
if($PSBoundParameters.ContainsKey('WheelSpeed')){
    if($Mode -ne 'Cycle' -or !$WheelsOnly -or $Disturbance -ne 'None'){throw 'WheelSpeed requires Cycle -WheelsOnly with no disturbance.'}
    $arguments+='-FactoryWheelSpeed='+$WheelSpeed.ToString([Globalization.CultureInfo]::InvariantCulture)
    $reports.Cycle='FactoryWheelSpeedReport.json'
}
if($EditorPIE){$reports.Cycle=if($Map -eq 'factory_p2'){'FactoryP2WheelsPIE.json'}else{'FactoryWheelsPIE.json'}}
$started=[DateTime]::UtcNow
$rank=0
$attempts=@()
do {
    $attemptStarted=[DateTime]::UtcNow
    $runArguments=@($arguments)
    if($WheelCase -and $WheelPathMode -eq 'Auto'){$runArguments+="-FactoryWheelCandidateRank=$rank"}
    $quoted=@($runArguments | ForEach-Object {'"'+$_+'"'})
    $remaining=[Math]::Max(1,$TimeoutSeconds-($attemptStarted-$started).TotalSeconds)
    $process=Start-Process -FilePath $exe -ArgumentList $quoted -WorkingDirectory $project -WindowStyle $windowStyle -PassThru
    if(-not $process.WaitForExit([int]($remaining*1000))){
        Stop-Process -Id $process.Id
        throw "Chaos $Mode test timed out; inspect Saved/Logs/$logName."
    }
    $process.Refresh()
    $report=Join-Path $project ('Saved/'+$reports[$Mode])
    if(-not(Test-Path -LiteralPath $report) -or (Get-Item -LiteralPath $report).LastWriteTimeUtc -lt $attemptStarted){throw 'Missing or stale report. Build the current C++ source before testing.'}
    $result=Get-Content -LiteralPath $report -Raw -Encoding UTF8 | ConvertFrom-Json
    $retry=$false
    if($WheelCase -and $result.product_id){
        $runId=([Guid]$result.product_id).ToString('N').ToUpperInvariant()
        $runDir=Join-Path $project "Saved/FactoryWheelCases/$runId"
        [IO.Directory]::CreateDirectory($runDir) | Out-Null
        Copy-Item -LiteralPath $report -Destination (Join-Path $runDir 'result.json') -Force
        Copy-Item -LiteralPath (Join-Path $project "Saved/Logs/$logName") -Destination (Join-Path $runDir 'run.log') -Force
        $attempts+=@([pscustomobject]@{rank=$rank+1; product=$runId; success=$result.success; requested_utc=$result.assembly.plan_requested_utc; report=(Join-Path $runDir 'result.json')})
        # Reset the isolated test world before evaluating the next geometric candidate.
        # A production arm stops on a contact, lost grip or a failed mount.
        $rank++
        $retry=($WheelPathMode -eq 'Auto' -and !$result.success -and $result.assembly.qualified -gt $rank -and $result.assembly.first_chaos_pass_wall_s -lt 0)
    }
} while($retry)
if($EditorPIE -and $result.success){
    if($result.test_case -ne 'four_wheels' -or $result.wheel_tasks_completed -ne 4 -or
       $result.physics_settings.planner_scheduling -ne 'interactive_frame_budget'){throw "Incomplete editor wheel test: $report"}
    foreach($id in 'part_wheel_fl','part_wheel_rl','part_wheel_fr','part_wheel_rr'){
        $part=@($result.parts | Where-Object id -eq $id)
        if($part.Count -ne 1 -or $part[0].automatic_path_enabled -ne $AutoWheelCycle.IsPresent -or
           !$part[0].home_confirmed -or !$part[0].wrist_pickup.registered -or
           $part[0].grip_observed_at_s -lt 0 -or $part[0].mounted_observed_at_s -le $part[0].grip_observed_at_s -or
           $part[0].max_displacement_while_held_cm -le 0){throw "Missing pickup, transport, attachment or return evidence for $id in $report"}
    }
}
if($WheelCase -and $attempts.Count){
    $result | Add-Member -NotePropertyName physical_trials -NotePropertyValue $attempts
    $result | Add-Member -NotePropertyName process_wall_s -NotePropertyValue (([DateTime]::UtcNow-$started).TotalSeconds)
    if($result.success -and $WheelPathMode -eq 'Auto'){
        $wait=([DateTimeOffset]$result.assembly.physical_pass_utc-[DateTimeOffset]$attempts[0].requested_utc).TotalSeconds
        $result | Add-Member -NotePropertyName first_pass_wait_all_trials_wall_s -NotePropertyValue $wait
    }
    $result | ConvertTo-Json -Depth 8 | Set-Content -LiteralPath $report -Encoding UTF8
    Copy-Item -LiteralPath $report -Destination (Join-Path $runDir 'result.json') -Force
}
if($TwoProducts -and $result.success){
    $expectedOperations=if($Map -eq 'factory_p2'){13}else{17}
    $ids=@($result.exited_product_ids)
    if($ids.Count -ne 2 -or $ids[0] -eq $ids[1] -or $result.exited_vehicles -ne 2 -or $result.cycle_interval_s -le 0){
        throw 'Two distinct measured outfeeds are required.'
    }
    $lineRecords=@()
    $products=foreach($id in $ids){
        if($id -notmatch '^[a-fA-F0-9]{32}$'){throw "Invalid outfeed vehicle ID: $id"}
        $productFile=Get-Item -LiteralPath (Join-Path $project "Saved/FactoryProducts/$id.json")
        $vehicle=Get-Content -LiteralPath $productFile.FullName -Raw -Encoding UTF8 | ConvertFrom-Json
        if($productFile.LastWriteTimeUtc -lt $started -or $vehicle.product_id -ne $id -or !$vehicle.passed -or !$vehicle.final_inspection_passed -or
           $null -eq $vehicle.outfeed_position_error_mm -or $vehicle.outfeed_position_error_mm -ge 2 -or $vehicle.outfeed_stable_s -le .4 -or
           $vehicle.line_stage -ne 'outfeed' -or $vehicle.operations_required -ne $expectedOperations -or $vehicle.operations_completed -ne $expectedOperations -or
           @($vehicle.operations).Count -ne $expectedOperations -or @($vehicle.operations | Where-Object { !$_.mount_retained }).Count -gt 0){
            throw "Incomplete product evidence for vehicle $id."
        }
        $lineRecords+=@($vehicle)
        $vehicle | Select-Object product_id,operations_completed,final_inspection_at_s,outfeed_position_error_mm,prepare_wall_s,contact_planning_wall_s,transport_s,assembly_and_inspection_s,duration_s,exit_interval_s
    }
    if($Map -eq 'factory_p2'){
        $lead,$following=$lineRecords
        foreach($car in $lineRecords){
            $doorStations=@($car.operations | Where-Object { $_.task -like 'door_*' } | Select-Object -ExpandProperty equipment -Unique)
            if(!$doorStations.Count -or $car.door_arms_parked -ne $doorStations.Count){throw "Door robots not parked after vehicle $($car.product_id)."}
        }
        if($result.peak_vehicles_on_line -lt 2 -or $result.simultaneous_grip_s -le 0 -or $result.min_measured_pitch_cm -lt $result.reserved_pitch_cm-2 -or
           $following.infeed_line_s -ge $lead.outfeed_line_s -or $following.outfeed_line_s -le $lead.outfeed_line_s){
            throw 'Missing simultaneous production, spacing or infeed/outfeed evidence.'
        }
        $overlappingTasks=@(foreach($previous in $lead.operations){foreach($next in $following.operations){
            $begin=[Math]::Max($lead.infeed_line_s+$previous.grip_observed_at_s,$following.infeed_line_s+$next.grip_observed_at_s)
            $end=[Math]::Min($lead.infeed_line_s+$previous.mounted_observed_at_s,$following.infeed_line_s+$next.mounted_observed_at_s)
            if($end-$begin -gt 0.05){
                if($previous.equipment -eq $next.equipment){throw "Equipment assigned to both products: $($next.equipment)"}
                [pscustomobject]@{first=$previous.task;second=$next.task;overlap_s=[Math]::Round($end-$begin,3)}
            }
        }})
        if(!$overlappingTasks.Count){throw 'Two distinct robots must hold loads on different vehicles at the same time.'}
        foreach($part in 'module:Seat_Front_L','module:Seat_Front_R','module:Seat_Folding_Bench','module:Windshield','module:RearGlass'){
            $before=$lead.operations | Where-Object part -eq $part
            $after=$following.operations | Where-Object part -eq $part
            if(!$before.wrist_instance -or $before.wrist_instance -ne $after.wrist_instance){throw "Station wrist changed between vehicles: $part"}
        }
        $result | Add-Member -NotePropertyName overlapping_tasks -NotePropertyValue $overlappingTasks
    }
    $result | Add-Member -NotePropertyName products -NotePropertyValue @($products)
    if($Map -eq 'factory_p2'){
        $result | ConvertTo-Json -Depth 8 | Set-Content -LiteralPath $report -Encoding UTF8
    }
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
