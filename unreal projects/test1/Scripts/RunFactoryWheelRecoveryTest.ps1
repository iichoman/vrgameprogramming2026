param([ValidateRange(60,900)][int]$TimeoutSeconds=240,
      [ValidateSet('factory_p1','factory_p2')][string]$Map='factory_p1')
$ErrorActionPreference='Stop'
$recoveryProject=Split-Path -Parent $PSScriptRoot
$recoveryReport=Join-Path $recoveryProject 'Saved/FactoryWheelRecoveryReport.json'
$recoveryArgs=@(('"'+(Join-Path $recoveryProject 'test1.uproject')+'"'),
    "/Game/DigitalTwin/Maps/$Map",'-game','-FactoryWheelRecoveryTest','-FactoryChaosHz=60',
    '-nullrhi','-unattended','-nosplash','-nosound','-NoSourceControl','-log=FactoryWheelRecoveryTest.log')
$recoveryStarted=[DateTime]::UtcNow
$recoveryProcess=Start-Process 'C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor-Cmd.exe' `
    -ArgumentList $recoveryArgs -WorkingDirectory $recoveryProject -WindowStyle Hidden -PassThru
if(!$recoveryProcess.WaitForExit($TimeoutSeconds*1000)){
    Stop-Process -Id $recoveryProcess.Id
    throw 'Wheel recovery check timed out; inspect Saved/Logs/FactoryWheelRecoveryTest.log.'
}
$recoveryProcess.Refresh()
if(!(Test-Path -LiteralPath $recoveryReport) -or (Get-Item -LiteralPath $recoveryReport).LastWriteTimeUtc -lt $recoveryStarted){
    throw 'Missing or stale wheel recovery report.'
}
$recoveryResult=Get-Content -LiteralPath $recoveryReport -Raw -Encoding UTF8 | ConvertFrom-Json
$recoveryResult | ConvertTo-Json -Depth 4
if(!$recoveryResult.success){throw 'Wheel recovery check failed.'}
