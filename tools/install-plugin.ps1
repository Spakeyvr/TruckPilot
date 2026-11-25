# Copies the latest built truckpilot.dll into ETS2's plugins folder. Quit ETS2 first (the DLL is locked while it runs).
$ErrorActionPreference = 'Stop'
$src = Join-Path $PSScriptRoot '..\plugin\build\Release\truckpilot.dll'
$dst = 'C:\Program Files (x86)\Steam\steamapps\common\Euro Truck Simulator 2\bin\win_x64\plugins'
if (Get-Process eurotrucks2 -ErrorAction SilentlyContinue) { Write-Host 'ETS2 is running. Quit the game first, then run this again.' -ForegroundColor Yellow; exit 1 }
New-Item -ItemType Directory -Force $dst | Out-Null
Copy-Item $src $dst -Force
$ok = (Get-FileHash $src).Hash -eq (Get-FileHash (Join-Path $dst 'truckpilot.dll')).Hash
if ($ok) { Write-Host "Installed truckpilot.dll ($((Get-Item $src).LastWriteTime))" -ForegroundColor Green } else { Write-Host 'Copy verification failed' -ForegroundColor Red; exit 1 }
