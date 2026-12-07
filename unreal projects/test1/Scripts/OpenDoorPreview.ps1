param([string]$EngineRoot='C:\Program Files\Epic Games\UE_5.8')
$ErrorActionPreference='Stop'
$project=Split-Path -Parent $PSScriptRoot
$file=Join-Path $project 'test1.uproject'
$editor=Join-Path $EngineRoot 'Engine\Binaries\Win64\UnrealEditor.exe'
if(!(Test-Path -LiteralPath $editor)){throw "Editor not found: $editor"}
Start-Process -FilePath $editor -ArgumentList @(('"'+$file+'"'),'/Game/DigitalTwin/Maps/factory_door_preview') -WindowStyle Hidden
