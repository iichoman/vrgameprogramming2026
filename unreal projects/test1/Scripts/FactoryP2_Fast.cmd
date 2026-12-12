@echo off
setlocal
if not exist "%~dp0test1.exe" (
  echo Copy FactoryP2_Fast.cmd next to Windows\test1.exe before running.
  pause
  exit /b 1
)
start "" /D "%~dp0." "%~dp0test1.exe" /Game/DigitalTwin/Maps/factory_p2 -FactoryP2Performance -noraytracing -windowed -ResX=1280 -ResY=720 -novsync -ExecCmds="t.MaxFPS 60,r.DynamicGlobalIlluminationMethod 0,r.ShadowQuality 0,r.ReflectionMethod 0,r.VolumetricFog 0,r.MotionBlurQuality 0,r.ScreenPercentage 80"
