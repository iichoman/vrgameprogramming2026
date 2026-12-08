param([int]$TimeoutSeconds=240,[switch]$UIOnly,[switch]$BakeStock,[ValidateSet('factory_p1','factory_p2')][string]$Map='factory_p1')
$ErrorActionPreference='Stop'
$factoryProject=Split-Path $PSScriptRoot -Parent
$factoryExe='C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor.exe'
if($BakeStock){
    if($Map -ne 'factory_p2'){throw 'Stock baking is for factory_p2.'}
    $factoryCmd=Join-Path (Split-Path $factoryExe) 'UnrealEditor-Cmd.exe'
    $stockScript=(Join-Path $PSScriptRoot 'bake_factory_p2_stock.py').Replace('\','/')
    $stockReport=Join-Path $factoryProject 'Saved/FactoryP2EditorStockReport.json'
    foreach($writeMap in @($true,$false)){
        $stockArgs=@((Join-Path $factoryProject 'test1.uproject'),'-run=pythonscript',"-script=$stockScript",
            '-EnablePlugins=PythonScriptPlugin,EditorScriptingUtilities','-nullrhi','-unattended','-nosound','-NoSourceControl')
        $logName=if($writeMap){'FactoryP2StockBake.log'}else{'FactoryP2StockColdLoad.log'}
        if($writeMap){$stockArgs+='-BakeFactoryStock'}
        $stockArgs+="-log=$logName"
        $startedStock=[DateTime]::UtcNow
        $quoted=@($stockArgs | ForEach-Object {'"'+$_+'"'})
        $proc=Start-Process -FilePath $factoryCmd -ArgumentList $quoted -WorkingDirectory $factoryProject -WindowStyle Hidden -PassThru
        if(!$proc.WaitForExit($TimeoutSeconds*1000)){Stop-Process -Id $proc.Id;throw "Stock editor timed out: $logName"}
        $proc.Refresh()
        if($proc.ExitCode -ne 0 -or !(Test-Path -LiteralPath $stockReport) -or (Get-Item $stockReport).LastWriteTimeUtc -lt $startedStock){
            throw "Stock editor check failed: Saved/Logs/$logName"
        }
        $stock=Get-Content -Raw -LiteralPath $stockReport | ConvertFrom-Json
        if(!$stock.success -or $stock.baked_this_run -ne $writeMap){throw "Incorrect stock report: $logName"}
    }
}
$factoryArgs=@((Join-Path $factoryProject 'test1.uproject'),"/Game/DigitalTwin/Maps/$Map",'-game','-FactoryRuntimeCapture','-RenderOffscreen','-windowed','-ForceRes','-ResX=1600','-ResY=900','-unattended','-nosplash','-nosound','-NoSourceControl','-log=FactoryEditorRender.log','-ini:Engine:[/Script/Engine.RendererSettings]:r.GenerateMeshDistanceFields=False','-ini:Engine:[/Script/Engine.RendererSettings]:r.RayTracing=False','-ExecCmds=r.ScreenPercentage 100,r.AntiAliasingMethod 1')
if($UIOnly){$factoryArgs+='-FactoryUIOnly'}
$factoryQuoted=@($factoryArgs | ForEach-Object { '"'+$_+'"' })
$factoryStarted=[DateTime]::UtcNow
$factoryProcess=Start-Process -FilePath $factoryExe -ArgumentList $factoryQuoted -WorkingDirectory $factoryProject -WindowStyle Hidden -PassThru
if(-not $factoryProcess.WaitForExit($TimeoutSeconds*1000)){Stop-Process -Id $factoryProcess.Id;throw 'Factory capture timed out.'}
$factoryProcess.Refresh()
$factoryReports=@(if($Map -eq 'factory_p2'){'FactoryEditorUIReport_P2.json'}else{'FactoryEditorUIReport.json'})
if(!$UIOnly){$factoryReports+='FactoryRuntimePreview/report.json'}
foreach($factoryName in $factoryReports) {
 $factoryReport=Join-Path $factoryProject ('Saved/'+$factoryName)
 if(-not (Test-Path -LiteralPath $factoryReport)){throw "Missing report: $factoryName"}
 if((Get-Item -LiteralPath $factoryReport).LastWriteTimeUtc -lt $factoryStarted){throw "Stale report: $factoryName"}
 $factoryData=Get-Content -LiteralPath $factoryReport -Raw -Encoding UTF8 | ConvertFrom-Json
 if(-not $factoryData.success){throw "Failed report: $factoryName"}
}
if($factoryProcess.ExitCode -ne 0){throw "Factory capture exited with code $($factoryProcess.ExitCode)."}
if($UIOnly){Write-Output 'Factory rendered UI checks passed.'}
else {Write-Output 'Factory rendered UI checks and wheel cycle passed.'}
