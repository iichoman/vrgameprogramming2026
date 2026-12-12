[CmdletBinding(DefaultParameterSetName='Package')]
param(
    [Parameter(Mandatory=$true,ParameterSetName='Package')][string]$WindowsDirectory,
    [Parameter(Mandatory=$true,ParameterSetName='Editor')][string]$EditorExecutable,
    [string]$ProjectDirectory=(Split-Path -Parent $PSScriptRoot),
    [string]$WorkDirectory=(Join-Path ([IO.Path]::GetTempPath()) ('FactoryP2Bake-'+[guid]::NewGuid().ToString('N'))),
    [Parameter(ParameterSetName='Package')][string]$AuthoringPhysicsDirectory,
    [Parameter(ParameterSetName='Package')][switch]$PublishToProject
)
$ErrorActionPreference='Stop'
$project=(Resolve-Path -LiteralPath $ProjectDirectory).ProviderPath
$projectData=Join-Path $project 'Content/DigitalTwin/Physics'
if($PSCmdlet.ParameterSetName -eq 'Editor'){
    $exe=(Resolve-Path -LiteralPath $EditorExecutable).ProviderPath
    $workingDirectory=$project
    $prefix=@(('"'+(Join-Path $project 'test1.uproject')+'"'),'/Game/DigitalTwin/Maps/factory_p2','-game','-NoSourceControl')
    $prefix+='-FactoryExportMeshRevisions'
    $installDirectory=$projectData
} else {
    $workingDirectory=(Resolve-Path -LiteralPath $WindowsDirectory).ProviderPath
    $exe=Join-Path $workingDirectory 'test1/Binaries/Win64/test1.exe'
    $profile=Join-Path $workingDirectory 'test1/Config/RobotMotionReference.json'
    if(!(Test-Path -LiteralPath $exe) -or !(Test-Path -LiteralPath $profile)){throw 'The staged Win64 game or its robot calibration is missing.'}
    $prefix=@()
    $installDirectory=Join-Path $workingDirectory 'test1/Content/DigitalTwin/Physics'
    $manifest=Join-Path $installDirectory 'MeshRevisions.tsv'
    if(!(Test-Path -LiteralPath $manifest)){
        $null=New-Item -ItemType Directory -Force -Path $installDirectory
        Copy-Item -LiteralPath (Join-Path $projectData 'MeshRevisions.tsv') -Destination $manifest
    }
}
$work=New-Item -ItemType Directory -Path $WorkDirectory -Force
function Invoke-StockCheck([string]$Name,[string[]]$Mode) {
    $user=Join-Path $work.FullName $Name
    if(Test-Path -LiteralPath $user){throw "Stock check requires a fresh user directory: $user"}
    New-Item -ItemType Directory -Path $user | Out-Null
    $log=Join-Path $work.FullName ($Name+'.log')
    $argsList=$prefix+@('-FactoryNoView','-RenderOffscreen','-noraytracing','-windowed','-ResX=320','-ResY=180','-nosound','-unattended','-nosplash','-FactoryChaosTest','-FactoryStockOnly','-FactoryChaosHz=15',
        ('-UserDir="'+$user+'"'),('-abslog="'+$log+'"'))+$Mode
    $proc=Start-Process -FilePath $exe -WorkingDirectory $workingDirectory -ArgumentList $argsList -WindowStyle Hidden -PassThru -Wait
    $reportPath=Join-Path $user 'Saved/FactoryP2StockPhysicsReport.json'
    if($proc.ExitCode -ne 0 -or !(Test-Path -LiteralPath $reportPath)){throw "P2 stock initialization failed. See $log"}
    $report=Get-Content -LiteralPath $reportPath -Raw -Encoding UTF8 | ConvertFrom-Json
    if(!$report.success -or (Select-String -LiteralPath $log -Pattern 'FACTORY_(COLLISION|OPTICAL)_BAKE_FAILED' -Quiet)){throw "P2 stock initialization or bake failed. See $log"}
    return $report
}
function Install-PhysicsFiles($files,[string]$destination){
    $installed=New-Item -ItemType Directory -Force -Path $destination
    foreach($file in $files){
        $target=Join-Path $installed.FullName $file.Name
        if($file.FullName -ne $target){Copy-Item -LiteralPath $file.FullName -Destination $target -Force}
    }
}
$generated=Join-Path $work.FullName 'bake/Saved/FactoryBake/Collision'
if($AuthoringPhysicsDirectory){
    $authored=(Resolve-Path -LiteralPath $AuthoringPhysicsDirectory).ProviderPath
    $manifest=Get-Item -LiteralPath (Join-Path $authored 'MeshRevisions.tsv')
    $shapes=@(Get-ChildItem -LiteralPath $authored -Filter '*.fcol' -File)
    if(!$shapes){throw 'Missing authored collision files'}
    Install-PhysicsFiles ($shapes+@($manifest)) $installDirectory
    # Derive the native optical points directly from the installed, qualified shapes.
    $bake=Invoke-StockCheck 'bake' @('-FactoryBakeOptics','-FactoryRequireBaked')
    $files=$shapes+@($manifest)+@(Get-ChildItem -LiteralPath $generated -Filter '*.opt1' -File)
} else {
    $bake=Invoke-StockCheck 'bake' @('-FactoryBakeCollision')
    $files=@(Get-ChildItem -LiteralPath $generated -File | Where-Object { $_.Extension -in @('.fcol','.opt1') -or $_.Name -eq 'MeshRevisions.tsv' })
}
if(!($files | Where-Object Extension -eq '.fcol') -or !($files | Where-Object Extension -eq '.opt1')){throw 'Collision shapes or camera landmarks missing from bake'}
Install-PhysicsFiles $files $installDirectory
$cold=Invoke-StockCheck 'cold' '-FactoryRequireBaked'
if($cold.measurements.collision_runtime_cooks -ne 0 -or $cold.measurements.collision_native_loads -lt 1){throw 'Cold startup rebuilt a physics hull'}
# A shape-repair revision also changes its survey key. A partial fallback would be invisible to the native hull counters.
$optical=@(Select-String -LiteralPath (Join-Path $work.FullName 'cold.log') -Pattern 'FACTORY_OPTICAL_LOADED part=(\S+)' | ForEach-Object {$_.Matches[0].Groups[1].Value} | Sort-Object -Unique)
if($optical.Count -ne 1+$cold.measurements.staged_supply_count){throw "Cold startup preloaded only $($optical.Count) optical models. See $($work.FullName)"}
if($PublishToProject){Install-PhysicsFiles $files $projectData}
[pscustomobject]@{Shapes=(@($files|Where-Object Extension -eq '.fcol')).Count;OpticalModels=$optical.Count;ColdLoads=$cold.measurements.collision_native_loads;ColdCooks=$cold.measurements.collision_runtime_cooks;OfflineSeconds=$bake.measurements.stock_preparation_before_order_wall_s;ColdSeconds=$cold.measurements.stock_preparation_before_order_wall_s;Reports=$work.FullName}

