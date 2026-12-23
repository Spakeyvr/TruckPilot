# Builds dist\TruckPilot-Setup.exe: the game plugin, then TruckPilot as one self-contained exe (no .NET install needed
# on the player's computer) that carries the plugin. Started under the name TruckPilot-Setup.exe it installs itself.
param([ValidateNotNullOrEmpty()][string]$ReleaseTag)

$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$project = Join-Path $root 'app\TruckPilot.App\TruckPilot.App.csproj'
$version = ([xml](Get-Content -LiteralPath $project -Raw)).Project.PropertyGroup.Version
if ($ReleaseTag) {
    if ($ReleaseTag -cne "v$version") { throw "Release tag $ReleaseTag does not match app version $version in $project." }
    $readme = Get-Content -LiteralPath (Join-Path $root 'README.md') -Raw -Encoding UTF8
    foreach ($link in @("download/$ReleaseTag/TruckPilot-Setup.exe", "tag/$ReleaseTag")) {
        if (!$readme.Contains("/releases/$link)")) { throw "Update the README release links for $ReleaseTag before building." }
    }
}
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
& $dotnet publish $project -c Release -r win-x64 --self-contained true `
    -p:PublishSingleFile=true -p:IncludeNativeLibrariesForSelfExtract=true -p:EnableCompressionInSingleFile=true `
    -p:DebugType=none -o $out
if ($LASTEXITCODE -ne 0) { throw 'publish failed' }

$published = Get-Item -LiteralPath (Join-Path $out 'TruckPilot.exe')
$info = $published.VersionInfo
if ($info.ProductVersion.Split('+')[0] -cne $version -or $info.FileVersion -ne "$version.0") {
    throw "Expected $version, got product $($info.ProductVersion) and file $($info.FileVersion). Keeping the previous installer."
}
$setup = Join-Path $root 'dist\TruckPilot-Setup.exe'
Copy-Item -LiteralPath $published.FullName -Destination $setup -Force
Remove-Item -Recurse -Force $out
$size = [math]::Round((Get-Item $setup).Length / 1MB, 1)
Write-Host "Built $setup ($size MiB) $($info.ProductVersion)" -ForegroundColor Green
Write-Host "SHA-256 $((Get-FileHash -LiteralPath $setup -Algorithm SHA256).Hash)"
