# Builds TruckPilot (the 3D driving view with lane keeping) and starts it from a private copy of the build.
# Running from a copy means the build output is never locked by an open TruckPilot window.
#
#   powershell -ExecutionPolicy Bypass -File tools\drive.ps1

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$project = Join-Path $root 'app\TruckPilot.App'
$build = Join-Path $project 'bin\Release\net10.0-windows'

$dotnet = (Get-Command dotnet -ErrorAction SilentlyContinue).Source
if (-not $dotnet) { $dotnet = 'C:\Program Files\dotnet\dotnet.exe' }
if (-not (Test-Path $dotnet)) { Write-Host 'The .NET SDK was not found. Install .NET 10 SDK first.'; exit 1 }

& $dotnet build $project -c Release -nologo -v q
if ($LASTEXITCODE -ne 0) { Write-Host 'Build failed.' -ForegroundColor Yellow; exit 1 }

$runRoot = Join-Path $env:LOCALAPPDATA 'TruckPilot\run'
New-Item -ItemType Directory -Force $runRoot | Out-Null

# Remove earlier copies that are no longer running.
Get-ChildItem $runRoot -Directory -Filter 'app-*' | ForEach-Object {
    $exe = Join-Path $_.FullName 'TruckPilot.exe'
    try {
        if (Test-Path $exe) { [IO.File]::Open($exe, 'Open', 'ReadWrite', 'None').Close() }
        Remove-Item $_.FullName -Recurse -Force
    } catch { }
}

$run = Join-Path $runRoot ('app-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
Copy-Item $build $run -Recurse
Start-Process (Join-Path $run 'TruckPilot.exe') -WorkingDirectory $run
Write-Host "TruckPilot started from $run"
