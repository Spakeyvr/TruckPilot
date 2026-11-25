# Builds the map tool and starts the live map from a private copy of the build.
# Running from a copy means the build output is never locked by an open live map window,
# so the tool can be rebuilt while you keep driving with the old window open.
#
#   powershell -ExecutionPolicy Bypass -File tools\live-map.ps1
#
# Extra arguments are passed on to the tool (for example: lanes-check, drive-stats).

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$project = Join-Path $root 'tools\TruckPilot.MapTool'
$build = Join-Path $project 'bin\Release\net10.0-windows'

$dotnet = (Get-Command dotnet -ErrorAction SilentlyContinue).Source
if (-not $dotnet) { $dotnet = 'C:\Program Files\dotnet\dotnet.exe' }
if (-not (Test-Path $dotnet)) { Write-Host 'The .NET SDK was not found. Install .NET 10 SDK first.'; exit 1 }

& $dotnet build $project -c Release -nologo -v q
if ($LASTEXITCODE -ne 0) {
    Write-Host ''
    Write-Host 'Build failed. If it says a file is in use: close any live map window that was started' -ForegroundColor Yellow
    Write-Host 'directly from tools\TruckPilot.MapTool\bin (not through this script), then run this again.' -ForegroundColor Yellow
    exit 1
}

$runRoot = Join-Path $env:LOCALAPPDATA 'TruckPilot\run'
New-Item -ItemType Directory -Force $runRoot | Out-Null

# Remove earlier copies that are no longer running.
Get-ChildItem $runRoot -Directory -Filter 'maptool-*' | ForEach-Object {
    $exe = Join-Path $_.FullName 'TruckPilot.MapTool.exe'
    try {
        if (Test-Path $exe) { [IO.File]::Open($exe, 'Open', 'ReadWrite', 'None').Close() }
        Remove-Item $_.FullName -Recurse -Force
    } catch { }
}

$run = Join-Path $runRoot ('maptool-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
Copy-Item $build $run -Recurse
$exe = Join-Path $run 'TruckPilot.MapTool.exe'
if ($args.Count -gt 0) { & $exe @args; exit $LASTEXITCODE }
Start-Process $exe -WorkingDirectory $run
Write-Host "Live map started from $run"
