<#
.SYNOPSIS
    Packs mod/ (with Bundle's output and KSAStarbase.dll in it) and LICENSE into one KSAStarship/ folder in a zip, as
    tools/release.ps1 does.
#>
param(
    [Parameter(Mandatory = $true)]
    [string]$Zip
)

$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$mod = (Resolve-Path (Join-Path $repo 'mod')).Path
$files = @(Get-ChildItem -LiteralPath $mod -Recurse -File | Where-Object { $_.Extension -ne '.pdb' })
$dlls = @($files | Where-Object { $_.Extension -eq '.dll' } | ForEach-Object Name)
if ($dlls.Count -ne 1 -or $dlls[0] -ne 'KSAStarbase.dll') {
    throw "mod/ should hold KSAStarbase.dll and no other DLL; it holds: $($dlls -join ', ')"
}
foreach ($needed in 'KSAStarshipAssets.xml', 'KSAStarbaseAssets.xml', 'Meshes', 'Textures') {
    if (-not (Test-Path -LiteralPath (Join-Path $mod $needed))) { throw "mod/$needed is missing: fetch the model build first (build/ci/fetch-model.ps1)." }
}

$Zip = [IO.Path]::GetFullPath($Zip)
New-Item -ItemType Directory -Force -Path (Split-Path -Parent $Zip) | Out-Null
if (Test-Path -LiteralPath $Zip) { Remove-Item -LiteralPath $Zip -Force }
Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem
$archive = [IO.Compression.ZipFile]::Open($Zip, [IO.Compression.ZipArchiveMode]::Create)
try {
    # Entries one by one with "/" separators, so every system unzips them as folders.
    foreach ($file in $files) {
        $entry = 'KSAStarship/' + $file.FullName.Substring($mod.Length + 1).Replace('\', '/')
        [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive, $file.FullName, $entry, [IO.Compression.CompressionLevel]::Optimal) | Out-Null
    }
    [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive, (Join-Path $repo 'LICENSE'), 'KSAStarship/LICENSE', [IO.Compression.CompressionLevel]::Optimal) | Out-Null
}
finally { $archive.Dispose() }
'{0}: {1} files, {2:N1} MB' -f $Zip, ($files.Count + 1), ((Get-Item -LiteralPath $Zip).Length / 1MB)
