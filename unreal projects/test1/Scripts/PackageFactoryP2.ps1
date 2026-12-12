[CmdletBinding()]
param(
    [Parameter(Mandatory=$true)][string]$OutputDirectory,
    [string]$EngineRoot='C:\Program Files\Epic Games\UE_5.8'
)
$ErrorActionPreference='Stop'
$project=Split-Path -Parent $PSScriptRoot
$output=[IO.Path]::GetFullPath($OutputDirectory)
if(Test-Path -LiteralPath (Join-Path $output 'Windows')){throw "Choose a new output directory. Windows already exists under $output"}
$workName='FactoryP2Cook-'+[guid]::NewGuid().ToString('N')
$parent=[IO.Path]::GetFullPath([IO.Path]::GetTempPath()).TrimEnd('\')
$work=(New-Item -ItemType Directory -Path (Join-Path $parent $workName)).FullName
$engine=Join-Path $EngineRoot 'Engine'
$projectFile=Join-Path $work 'test1.uproject'
Copy-Item -LiteralPath (Join-Path $project 'test1.uproject') -Destination $projectFile
$null=New-Item -ItemType File -Path (Join-Path $work '.factory-p2-cook')
foreach($folder in @('Config','Source','Build','Plugins','Content')){
    $source=Join-Path $project $folder
    if(!(Test-Path -LiteralPath $source)){continue}
    $options=@('/E','/R:1','/W:1','/NFL','/NDL','/NJH','/NJS','/NP')
    if($folder -eq 'Content'){
        $options+=@('/XF','*.umap','/XD',(Join-Path $source 'DigitalTwin/Physics'))
    }
    & robocopy $source (Join-Path $work $folder) @options
    if($LASTEXITCODE -ge 8){throw "Copy of $folder failed in $work"}
}
$level='Content/DigitalTwin/Maps/factory_p2.umap'
Copy-Item -LiteralPath (Join-Path $project $level) -Destination (Join-Path $work $level)
$onlyMap=@(Get-ChildItem -LiteralPath (Join-Path $work 'Content') -Recurse -Filter '*.umap' -File)
if($onlyMap.Count -ne 1 -or $onlyMap[0].BaseName -cne 'factory_p2'){throw 'Expected exactly the P2 project map'}
$ini=Join-Path $work 'Config/DefaultEngine.ini'
$settings=[IO.File]::ReadAllText($ini)
$mapSetting='GameDefaultMap=/Game/DigitalTwin/Maps/factory_p2.factory_p2'
if(![regex]::IsMatch($settings,'(?m)^GameDefaultMap=.*$')){throw 'Missing project map settings'}
[IO.File]::WriteAllText($ini,[regex]::Replace($settings,'(?m)^GameDefaultMap=[^\r\n]*',$mapSetting),[Text.UTF8Encoding]::new($false))
$packaging=Join-Path $work 'Config/DefaultGame.ini'
$rules=@('','[/Script/UnrealEd.ProjectPackagingSettings]','!MapsToCook=ClearArray','+MapsToCook=(FilePath="/Game/DigitalTwin/Maps/factory_p2")',
    '+DirectoriesToAlwaysCook=(Path="/Game/DigitalTwin")','+DirectoriesToAlwaysCook=(Path="/Game/Robot")',
    '+DirectoriesToAlwaysCook=(Path="/Engine/BasicShapes")','+DirectoriesToAlwaysCook=(Path="/Engine/VREditor/LaserPointer")')
Add-Content -LiteralPath $packaging -Value $rules -Encoding utf8
$build=Join-Path $engine 'Build/BatchFiles/Build.bat'
& $build test1Editor Win64 Development "-Project=$projectFile" -WaitMutex -NoHotReloadFromIDE
if($LASTEXITCODE -ne 0){throw "Editor build failed in $work"}
$editor=Join-Path $engine 'Binaries/Win64/UnrealEditor-Cmd.exe'
# Use the authored LOD and package identity before enabling cooked CPU copies.
& (Join-Path $PSScriptRoot 'BakeFactoryP2.ps1') -ProjectDirectory $work -EditorExecutable $editor
$prepare=Join-Path $PSScriptRoot 'prepare_factory_p2_package.py'
$arguments=@(('"'+$projectFile+'"'),'-run=pythonscript',('-script="'+$prepare+'"'),'-unattended','-nosplash','-nosound','-NoSourceControl')
$proc=Start-Process -FilePath $editor -WorkingDirectory $work -ArgumentList $arguments -WindowStyle Hidden -PassThru -Wait
if($proc.ExitCode -ne 0 -or !(Test-Path -LiteralPath (Join-Path $work '.factory-p2-cpu-ready'))){throw "Geometry preparation failed in $work"}
& (Join-Path $engine 'Build/BatchFiles/RunUAT.bat') BuildCookRun "-project=$projectFile" -noP4 -platform=Win64 -clientconfig=Development -map=/Game/DigitalTwin/Maps/factory_p2 -build -cook -stage -pak -iostore -prereqs -archive "-archivedirectory=$output" -unattended -utf8output
if($LASTEXITCODE -ne 0){throw "Cook or archive failed in $work"}
& (Join-Path $PSScriptRoot 'BakeFactoryP2.ps1') -WindowsDirectory (Join-Path $output 'Windows') -AuthoringPhysicsDirectory (Join-Path $work 'Content/DigitalTwin/Physics') -PublishToProject
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'FactoryP2_Fast.cmd') -Destination (Join-Path $output 'Windows/FactoryP2_Fast.cmd')
$resolved=(Resolve-Path -LiteralPath $work).ProviderPath
if([IO.Path]::GetDirectoryName($resolved) -eq $parent -and [IO.Path]::GetFileName($resolved) -ceq $workName -and (Test-Path -LiteralPath (Join-Path $resolved '.factory-p2-cook'))){
    Remove-Item -LiteralPath $resolved -Recurse -Force
}

