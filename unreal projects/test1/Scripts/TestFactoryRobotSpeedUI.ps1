param([int]$TimeoutSeconds=600,
      [ValidateSet('factory_p1','factory_p2')][string]$Map='factory_p1')
$ErrorActionPreference='Stop'
$robotProject=Split-Path $PSScriptRoot -Parent
$robotExe='C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor.exe'
$robotArgs=@((Join-Path $robotProject 'test1.uproject'),"/Game/DigitalTwin/Maps/$Map",'-game','-FactoryRobotSpeedCapture','-RenderOffscreen','-windowed','-ForceRes','-ResX=1600','-ResY=900','-unattended','-nosplash','-nosound','-NoSourceControl','-log=FactoryRobotSpeedUI.log','-ini:Engine:[/Script/Engine.RendererSettings]:r.GenerateMeshDistanceFields=False','-ini:Engine:[/Script/Engine.RendererSettings]:r.RayTracing=False','-ExecCmds=r.ScreenPercentage 100,r.AntiAliasingMethod 1')
$robotStarted=[DateTime]::UtcNow
$robotQuoted=@($robotArgs | ForEach-Object {'"'+$_+'"'})
$robotProcess=Start-Process -FilePath $robotExe -ArgumentList $robotQuoted -WorkingDirectory $robotProject -WindowStyle Hidden -PassThru
if(-not $robotProcess.WaitForExit($TimeoutSeconds*1000)){Stop-Process -Id $robotProcess.Id;throw 'Robot speed UI capture timed out.'}
$robotProcess.Refresh()
foreach($robotName in @('01_RobotSettings.png','02_RobotSpeedLive.png','report.json')){
    $robotFile=Join-Path $robotProject ('Saved/FactoryRobotSpeedPreview/'+$robotName)
    if(!(Test-Path -LiteralPath $robotFile) -or (Get-Item -LiteralPath $robotFile).LastWriteTimeUtc -lt $robotStarted){throw "Missing or stale robot speed capture: $robotName"}
}
$robotReport=Get-Content (Join-Path $robotProject 'Saved/FactoryRobotSpeedPreview/report.json') -Raw -Encoding UTF8 | ConvertFrom-Json
if($robotProcess.ExitCode -ne 0 -or !$robotReport.success){throw 'Robot speed UI telemetry validation failed.'}
$robotReport | ConvertTo-Json -Depth 5
