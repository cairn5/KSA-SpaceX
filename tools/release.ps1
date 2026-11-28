<#
.SYNOPSIS
Builds the full mod from the current commit on this machine, packs it, and makes a draft GitHub Release.

.DESCRIPTION
The mod's meshes, asset XML and textures are not in git: they come from the .blend files through Blender
and KSA's own part converter, which needs the installed game (CI has only reference assemblies, which
cannot run). So a release is built here:

  1. A clean checkout of HEAD (a git worktree under artifacts/release), with model/textures copied in from
     this checkout: the texture sets are Blender bakes and are not in git either.
  2. tools/Bundle (exports model/KSAStarship.blend headless, then bundles), tools/Bundle -- starbase,
     src/KSAStarbase in Release, src/KSAStarbase.Tests, tools/Bundle -- check and -- merge.
     No game is launched and nothing is deployed to a game profile.
  3. The build must leave every tracked file as committed (mod/KSAStarbaseTowers.toml is written by
     Bundle and tracked): if it does not, commit the regenerated file and run again.
  4. artifacts/release/KSA-SpaceX-<version>.zip: one folder, KSAStarship/, holding the built mod/ folder
     and LICENSE. The only DLL in it is KSAStarbase.dll.
  5. Unless -NoPublish: tags HEAD v<version>, pushes the tag (CI builds and tests it) and creates a
     draft release with the zip. Publish the draft by hand on GitHub.

Blender is $env:BLENDER, else the newest under Program Files\Blender Foundation (as tools/Bundle finds it).
The game is $env:KSA_DIR / -p:KsaDir, else its default install folder.

.EXAMPLE
./tools/release.ps1 -Version 0.1.0 -NoPublish    # build and pack only
./tools/release.ps1 -Version 0.1.0               # build, pack, tag, push the tag, draft release
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$Version,

    # Build and pack only: no tag, no push, no release.
    [switch]$NoPublish
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

if ($Version -notmatch '^\d+\.\d+\.\d+(-[0-9A-Za-z.-]+)?$') {
    throw "Version '$Version' is not semantic (e.g. 0.1.0 or 0.2.0-beta.1)."
}
$tag = "v$Version"
$repo = Split-Path -Parent $PSScriptRoot
$out = Join-Path $repo "artifacts/release"
$tree = Join-Path $out "build-$tag"
$zip = Join-Path $out "KSA-SpaceX-$Version.zip"

function Invoke-Step([string]$Name, [scriptblock]$Command) {
    Write-Host "== $Name"
    # Windows PowerShell turns a native tool's stderr into errors under "Stop"; the exit code decides here.
    $ErrorActionPreference = "Continue"
    & $Command
    if ($LASTEXITCODE -ne 0) {
        throw "$Name failed (exit $LASTEXITCODE)."
    }
}

Push-Location $repo
try {
    if (-not $NoPublish) {
        # git diff compares content; git status can flag a file Bundle rewrote with LF line endings
        # (core.autocrlf) although nothing in it changed.
        if (git diff --name-only HEAD) {
            throw "Tracked files have uncommitted changes. A release is built from HEAD, so commit them first (or pass -NoPublish)."
        }
        git rev-parse -q --verify "refs/tags/$tag" | Out-Null
        if ($LASTEXITCODE -eq 0) {
            throw "Tag $tag already exists."
        }
    }
    $commit = (git rev-parse HEAD).Trim()

    $textures = Join-Path $repo "model/textures"
    if (-not (Test-Path -LiteralPath $textures)) {
        throw "model/textures is missing: bake the texture sets first (README, Building from source)."
    }

    New-Item -ItemType Directory -Force -Path $out | Out-Null
    if (Test-Path -LiteralPath $tree) {
        git worktree remove --force $tree
        if (Test-Path -LiteralPath $tree) { Remove-Item -LiteralPath $tree -Recurse -Force }
    }
    Invoke-Step "Check out $($commit.Substring(0, 8)) into $tree" { git worktree add --detach $tree $commit }
}
finally {
    Pop-Location
}

Push-Location $tree
try {
    Copy-Item -LiteralPath $textures -Destination (Join-Path $tree "model/textures") -Recurse
    $env:DOTNET_CLI_TELEMETRY_OPTOUT = "1"
    $env:DOTNET_NOLOGO = "1"

    Invoke-Step "Bundle the ship (Blender export + KSA's converter)" { dotnet run --project tools/Bundle -c Release }
    Invoke-Step "Bundle the Starbase" { dotnet run --project tools/Bundle -c Release -- starbase }
    Invoke-Step "Build KSAStarbase.dll" { dotnet build src/KSAStarbase -c Release }
    Invoke-Step "KSAStarbase.Tests" { dotnet run --project src/KSAStarbase.Tests -c Release }
    Invoke-Step "Bundle check" { dotnet run --project tools/Bundle -c Release -- check }
    Invoke-Step "Bundle merge" { dotnet run --project tools/Bundle -c Release -- merge }

    $changed = git diff --name-only HEAD
    if ($changed) {
        $changed | Write-Host
        throw "The build changed tracked files (above), so the release would not match $tag. Commit the regenerated files in your checkout and run again."
    }

    $mod = Join-Path $tree "mod"
    $dlls = @(Get-ChildItem -LiteralPath $mod -Recurse -Filter "*.dll" | ForEach-Object Name)
    if ($dlls.Count -ne 1 -or $dlls[0] -ne "KSAStarbase.dll") {
        throw "mod/ should hold KSAStarbase.dll and no other DLL; it holds: $($dlls -join ', ')"
    }

    # The zip holds one folder named as mod.toml names the mod.
    $stage = Join-Path $out "stage-$tag"
    if (Test-Path -LiteralPath $stage) { Remove-Item -LiteralPath $stage -Recurse -Force }
    $folder = Join-Path $stage "KSAStarship"
    New-Item -ItemType Directory -Force -Path $folder | Out-Null
    Copy-Item -Path (Join-Path $mod "*") -Destination $folder -Recurse
    Copy-Item -LiteralPath (Join-Path $tree "LICENSE") -Destination $folder
    Get-ChildItem -LiteralPath $folder -Recurse -Filter "*.pdb" | Remove-Item -Force
    if (Test-Path -LiteralPath $zip) { Remove-Item -LiteralPath $zip -Force }
    # Entries are written one by one with "/" separators: Windows PowerShell's CreateFromDirectory
    # writes "\", which other systems unzip as file names with backslashes in them.
    Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem
    $archive = [IO.Compression.ZipFile]::Open($zip, [IO.Compression.ZipArchiveMode]::Create)
    try {
        foreach ($file in Get-ChildItem -LiteralPath $folder -Recurse -File) {
            $entry = "KSAStarship/" + $file.FullName.Substring($folder.Length + 1).Replace('\', '/')
            [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive, $file.FullName, $entry, [IO.Compression.CompressionLevel]::Optimal) | Out-Null
        }
    }
    finally {
        $archive.Dispose()
    }
    Remove-Item -LiteralPath $stage -Recurse -Force
    $size = "{0:N1} MB" -f ((Get-Item -LiteralPath $zip).Length / 1MB)
    Write-Host "Packed $zip ($size) from $($commit.Substring(0, 8))."
}
finally {
    Pop-Location
}

Push-Location $repo
try {
    git worktree remove --force $tree
    if ($NoPublish) {
        Write-Host "-NoPublish: no tag, no push, no release."
        return
    }
    Invoke-Step "Tag $tag" { git tag -a $tag $commit -m "KSA-SpaceX $Version" }
    Invoke-Step "Push $tag" { git push origin $tag }
    Invoke-Step "Draft release $tag" {
        gh release create $tag $zip --draft --verify-tag --title "KSA-SpaceX $Version" --generate-notes
    }
    Write-Host "Draft release $tag created with $(Split-Path -Leaf $zip). Publish it on GitHub when ready."
}
finally {
    Pop-Location
}
