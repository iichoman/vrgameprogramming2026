[CmdletBinding()]
param(
    [Parameter(Mandatory=$true)][string]$WindowsDirectory,
    [Parameter(Mandatory=$true)][string]$RunDirectory,
    [ValidateSet('Preset','Auto')][string]$PathMode='Preset',
    [switch]$Fast,[switch]$CallWorker,[switch]$EditRobot,[switch]$PauseLoadedFollower,[switch]$RenderView,
    [ValidateRange(15,120)][int]$ControlHz=15,
    [ValidateRange(2,3)][int]$VehicleCount=2,
    [switch]$Realtime,[switch]$RenderFollowerSeat,
    [ValidateSet(1,2,4)][int]$PlaybackRate=1
)
$ErrorActionPreference='Stop'
$windows=(Resolve-Path -LiteralPath $WindowsDirectory).ProviderPath
$exe=Join-Path $windows 'test1/Binaries/Win64/test1.exe'
if(Test-Path -LiteralPath $RunDirectory){throw "Choose a fresh run directory: $RunDirectory"}
$run=(New-Item -ItemType Directory $RunDirectory).FullName
$user=Join-Path $run 'user'
$null=New-Item -ItemType Directory $user
$log=Join-Path $run 'production.log'
$argsList=@('-RenderOffscreen','-noraytracing','-windowed','-ForceRes','-ResX=320','-ResY=180','-nosound','-unattended','-nosplash','-novsync',
  '-FactoryChaosCycleTest','-FactoryTwoProducts',("-FactoryChaosHz=$ControlHz"),('-UserDir="'+$user+'"'),('-abslog="'+$log+'"'),
  '-ExecCmds="t.MaxFPS 0,r.ScreenPercentage 50,r.DynamicGlobalIlluminationMethod 0,r.ShadowQuality 0,r.ReflectionMethod 0,r.VolumetricFog 0"')
$argsList+=("-FactoryBatchCount=$VehicleCount")
if($Realtime){$argsList+='-FactoryRealtimeLine'}
if($RenderFollowerSeat){$argsList+='-FactoryRenderFollowerSeat'}
if($PlaybackRate -gt 1){$argsList+=("-FactoryBatchPlayback=$PlaybackRate")}
$argsList+=if($PathMode -eq 'Auto'){'-FactoryAutoWheelCycle'}else{'-FactoryBatchPreset'}
if(!$RenderView){$argsList+='-FactoryNoView'}
if($PauseLoadedFollower){$argsList+='-FactoryPauseLoadedFollower'}
if($Fast){$argsList+='-FactoryBatchFast'}
if($CallWorker){$argsList+='-FactorySafetyWorkerCheck'}
if($EditRobot){$argsList+='-FactoryBatchRobotEdit'}
$watch=[Diagnostics.Stopwatch]::StartNew()
$proc=Start-Process -FilePath $exe -ArgumentList $argsList -WorkingDirectory $windows -WindowStyle Hidden -PassThru -Wait
$reportPath=Join-Path $user 'Saved/FactoryP2PipelineReport.json'
if(!(Test-Path -LiteralPath $reportPath)){throw "Missing pipeline report, see $log"}
$batch=Get-Content $reportPath -Raw -Encoding utf8 | ConvertFrom-Json
if($proc.ExitCode -ne 0 -or !$batch.success -or $batch.exited_vehicles -ne $VehicleCount -or $batch.peak_vehicles_on_line -lt $VehicleCount){throw "Production run failed. $($batch.status). See $log"}
$ids=@($batch.exited_product_ids)
if($ids.Count -ne $VehicleCount -or @($ids|Select-Object -Unique).Count -ne $VehicleCount -or $batch.simultaneous_grip_s -le 0 -or $batch.cycle_interval_s -le 0){throw 'Expected distinct cars to overlap and leave the line in order'}
if($batch.min_measured_pitch_cm -lt $batch.reserved_pitch_cm){throw 'Measured spacing fell below the reserved distance'}
$expected=@('wheel_fl','wheel_fr','wheel_rl','wheel_rr','module:Seat_Front_L','module:Seat_Front_R','module:Seat_Folding_Bench','module:Windshield','module:RearGlass','door_fl','door_fr','door_rl','door_rr')
if($PlaybackRate -gt 1 -and !$batch.follower_seat_at_1x){throw 'Missing normal-speed second-car seat operation'}
$rows=@();$edited=0;$moved=0;$replays=0;$skipped=0;$worker=@{}
foreach($id in $ids){
    $product=Get-Content -LiteralPath (Join-Path $user "Saved/FactoryProducts/$id.json") -Raw -Encoding utf8|ConvertFrom-Json
    if(!$product.passed -or !$product.final_inspection_passed -or $product.operations_completed -ne 13 -or $product.operations.Count -ne 13){throw "Incomplete car $id"}
    if($product.product_id -ne $id -or $product.line_number -ne ($rows.Count+1)){throw "Wrong product identity or outfeed order: $id"}
    $missing=Compare-Object -ReferenceObject $expected -DifferenceObject @($product.operations|ForEach-Object {$_.task})
    if($missing -or $product.operations_required -ne $expected.Count){throw "Unexpected, duplicate, or missing operation on car $id"}
    foreach($op in $product.operations){
        if(!$op.mount_retained -or !$op.home_confirmed -or $op.max_displacement_while_held_cm -le 5 -or $op.mounted_observed_at_s -lt 0){throw "Unverified installation for $id / $($op.part)"}
        if($op.automatic_path_enabled -ne ($PathMode -eq 'Auto') -or $op.fast_mode_requested -ne $Fast.IsPresent){throw "Wrong mode for $id / $($op.part)"}
        if($op.safety_stops -gt 0){
            if($op.safety_resumes -ne $op.safety_stops -or $op.safety_hold_s -le 0){throw "Worker did not resume $($op.part)"}
            $kind=switch -Wildcard ($op.part){'part_wheel_*'{'wheel'} 'part_door_*'{'door'} 'module:Seat*'{'seat'} default{'glass'}}
            $worker[$kind]=$true
        }
        if($op.task -eq 'wheel_fl' -and [Math]::Abs($op.robot_settings.travel_speed_ratio-.85) -lt 1.e-6){$edited++}
        $replays+=$op.verified_motion_replays
        $skipped+=$op.duplicate_link_checks_skipped
        $moved++
    }
    $rows+=[ordered]@{product_id=$id;operations=$product.operations_completed;duration_s=$product.duration_s;planning_wait_sum_s=$product.robot_planner_wait_sum_s}
}
if($Fast -and $replays -eq 0){throw 'Fast mode was requested but no verified stroke was replayed for either car'}
if($EditRobot -and ($edited -ne $VehicleCount -or $batch.edited_travel -ne .85)){throw 'Robot edit did not reach every product'}
if($PauseLoadedFollower -and !$batch.loaded_follower_resumed){throw 'Second car never resumed with a loaded wheel'}
if($CallWorker -and $worker.Count -ne 4){throw "Worker coverage: $($worker.Keys -join ',')"}
$result=[ordered]@{pass=$true;automatic=($PathMode -eq 'Auto');fast=$Fast.IsPresent;realtime=$Realtime.IsPresent;control_hz=$(if(!$Realtime){$ControlHz});vehicles=$VehicleCount;playback_rate=$PlaybackRate;worker_stations=@($worker.Keys);loaded_follower_resumed=$batch.loaded_follower_resumed;edited_cars=$edited;verified_replay_legs=$replays;duplicate_link_checks_skipped=$skipped;verified_installations=$moved;overlap_s=$batch.simultaneous_grip_s;interval_s=$batch.cycle_interval_s;wall_s=$watch.Elapsed.TotalSeconds;products=$rows}
$result|ConvertTo-Json -Depth 5|Set-Content -LiteralPath (Join-Path $run 'acceptance.json') -Encoding utf8
$result|ConvertTo-Json -Compress -Depth 5

