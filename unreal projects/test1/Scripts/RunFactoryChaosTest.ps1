param(
    [ValidateSet('Physics','Cycle','Lifecycle')][string]$Mode='Physics',
    [int]$TimeoutSeconds=600,
    [ValidateRange(15,240)][double]$ControlHz=120,
    [switch]$WheelsOnly,
    [ValidateSet('None','ImpulseRecovery','BrokenGrip')][string]$Disturbance='None',
    [string]$EngineRoot='C:\Program Files\Epic Games\UE_5.8'
)
$ErrorActionPreference='Stop'
$project=Split-Path $PSScriptRoot -Parent
$exe=Join-Path $EngineRoot 'Engine/Binaries/Win64/UnrealEditor-Cmd.exe'
$flags=@{Physics='FactoryChaosTest';Cycle='FactoryChaosCycleTest';Lifecycle='FactoryRobotLifecycleTest'}
$reports=@{Physics='FactoryChaosReport.json';Cycle='FactoryChaosCycleReport.json';Lifecycle='FactoryRobotLifecycleReport.json'}
$arguments=@((Join-Path $project 'test1.uproject'),'/Game/DigitalTwin/Maps/factory_p1','-game',('-'+$flags[$Mode]),"-FactoryChaosHz=$ControlHz",'-nullrhi','-unattended','-nosplash','-nosound','-NoSourceControl',('-log=FactoryChaos'+$Mode+'.log'))
if(($WheelsOnly -or $Disturbance -ne 'None') -and $Mode -ne 'Cycle'){throw 'WheelsOnly and Disturbance require -Mode Cycle.'}
if($WheelsOnly){$arguments+='-FactoryChaosWheelsOnly'}
if($Disturbance -eq 'ImpulseRecovery'){$arguments+='-FactoryChaosRecoveryTest'}
if($Disturbance -eq 'BrokenGrip'){$arguments+='-FactoryChaosBreakGripTest'}
$started=[DateTime]::UtcNow
$quoted=@($arguments | ForEach-Object {'"'+$_+'"'})
$process=Start-Process -FilePath $exe -ArgumentList $quoted -WorkingDirectory $project -WindowStyle Hidden -PassThru
if(-not $process.WaitForExit($TimeoutSeconds*1000)){
    Stop-Process -Id $process.Id
    throw "Chaos $Mode test timed out; inspect Saved/Logs/FactoryChaos$Mode.log."
}
$process.Refresh()
$report=Join-Path $project ('Saved/'+$reports[$Mode])
if(-not(Test-Path -LiteralPath $report) -or (Get-Item -LiteralPath $report).LastWriteTimeUtc -lt $started){throw 'Missing or stale report. Build the current C++ source before testing.'}
$result=Get-Content -LiteralPath $report -Raw -Encoding UTF8 | ConvertFrom-Json
$result | ConvertTo-Json -Depth 8
if($process.ExitCode -ne 0 -or -not $result.success){throw "Chaos $Mode test failed: $report"}
