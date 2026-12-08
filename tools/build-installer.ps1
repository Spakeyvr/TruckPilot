# Builds dist\TruckPilot-Setup.exe: the game plugin, then TruckPilot as one self-contained exe (no .NET install needed
# on the player's computer) that carries the plugin. Started under the name TruckPilot-Setup.exe it installs itself.
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$dotnet = (Get-Command dotnet -ErrorAction SilentlyContinue).Source
if (-not $dotnet) { $dotnet = 'C:\Program Files\dotnet\dotnet.exe' }
$cmake = (Get-Command cmake -ErrorAction SilentlyContinue).Source
if (-not $cmake) { $cmake = 'C:\Program Files\CMake\bin\cmake.exe' }

Write-Host 'Building the game plugin' -ForegroundColor Cyan
$pluginSrc = Join-Path $root 'plugin'
$pluginBuild = Join-Path $root 'plugin\build'
& $cmake -S $pluginSrc -B $pluginBuild -A x64
if ($LASTEXITCODE -ne 0) { throw 'plugin configure failed' }
& $cmake --build $pluginBuild --config Release
if ($LASTEXITCODE -ne 0) { throw 'plugin build failed' }

Write-Host 'Publishing TruckPilot' -ForegroundColor Cyan
$out = Join-Path $root 'dist\publish'
if (Test-Path $out) { Remove-Item -Recurse -Force $out }
& $dotnet publish (Join-Path $root 'app\TruckPilot.App\TruckPilot.App.csproj') -c Release -r win-x64 --self-contained true `
    -p:PublishSingleFile=true -p:IncludeNativeLibrariesForSelfExtract=true -p:EnableCompressionInSingleFile=true `
    -p:DebugType=none -o $out
if ($LASTEXITCODE -ne 0) { throw 'publish failed' }

$setup = Join-Path $root 'dist\TruckPilot-Setup.exe'
Copy-Item (Join-Path $out 'TruckPilot.exe') $setup -Force
Remove-Item -Recurse -Force $out
$size = [math]::Round((Get-Item $setup).Length / 1MB, 1)
Write-Host "Done: $setup ($size MB)" -ForegroundColor Green
