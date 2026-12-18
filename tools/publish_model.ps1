<#
.SYNOPSIS
Builds what tools/Bundle writes into mod/ (meshes, textures, asset XML) on this machine, uploads it as a GitHub
pre-release and pins it in tools/model.json, so CI can build the mod release.
.DESCRIPTION
Bundle runs Blender and KSA's own part converter, which needs the installed game; CI has only reference assemblies,
which cannot run. So, like the texture bakes, Bundle runs here, and CI packs its output with the KSAStarbase.dll it
builds (build/ci/fetch-model.ps1, build/ci/pack-mod.ps1, .github/workflows/nightly.yml):
  1. A clean checkout of HEAD (a git worktree under artifacts/), with model/textures copied in from this checkout.
  2. tools/Bundle (the ship), tools/Bundle -- starbase, src/KSAStarbase, tools/Bundle -- check and -- merge.
  3. Every tracked file must be left as committed (Bundle also writes the tracked KSAStarbaseTowers.toml and
     KSAStarshipDoors.toml): if one changed, commit it and run again.
  4. Bundle's untracked output in mod/ (Meshes/, Textures/, *Assets.xml, KSAStarshipRcsWiring.xml) goes into
     KSA-SpaceX-model-<yyyyMMdd>.zip, on a pre-release tagged model-<yyyyMMdd>.
  5. tools/model.json names the release, the zip's SHA-256, and the git trees it was built from (model/,
     tools/blender/, tools/Bundle/). CI refuses to pack when any of them has changed since: run this again then,
     and commit tools/model.json with the change.
The tag never starts with "v", and the Borea listing has tag_prefix = "v", so it is never taken for a mod version.

-FromZip takes the output from a release zip already built from -SourceCommit instead of running Bundle (used once,
to pin the output of v0.7.0).
.EXAMPLE
./tools/publish_model.ps1                 # bundle HEAD, upload, pin
./tools/publish_model.ps1 -NoUpload       # bundle and pack only
#>
[CmdletBinding()]
param(
    [string]$Tag = "",
    [switch]$NoUpload,
    [string]$FromZip = "",
    [string]$SourceCommit = "HEAD"
)
Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"
$slug = "cairn5/KSA-SpaceX"
$repo = Split-Path -Parent $PSScriptRoot
$out = Join-Path $repo "artifacts/model"
$pin = Join-Path $repo "tools/model.json"
# The trees whose change changes Bundle's output. The texture bakes are not in git: rerun this after rebaking.
$sourcePaths = @("model", "tools/blender", "tools/Bundle")
# Bundle's output in mod/ that git does not hold (.gitignore).
function Test-Output([string]$Relative) {
    return $Relative -like "Meshes/*" -or $Relative -like "Textures/*" -or
        ($Relative -notlike "*/*" -and ($Relative -like "*Assets.xml" -or $Relative -eq "KSAStarshipRcsWiring.xml"))
}

function Invoke-Step([string]$Name, [scriptblock]$Command) {
    Write-Host "== $Name"
    # Windows PowerShell turns a native tool's stderr into errors under "Stop"; the exit code decides here.
    $ErrorActionPreference = "Continue"
    & $Command
    if ($LASTEXITCODE -ne 0) { throw "$Name failed (exit $LASTEXITCODE)." }
}
function Test-TagTaken([string]$Name) {
    $ErrorActionPreference = "Continue"
    & gh api "repos/$slug/git/ref/tags/$Name" --silent 2>$null
    if ($LASTEXITCODE -eq 0) { return $true }
    & gh release view $Name --repo $slug --json tagName 2>$null | Out-Null
    return $LASTEXITCODE -eq 0
}

Push-Location $repo
try {
    $commit = (git rev-parse "$SourceCommit^{commit}").Trim()
    $sources = [ordered]@{}
    foreach ($p in $sourcePaths) { $sources[$p] = (git rev-parse "${commit}:$p").Trim() }
}
finally { Pop-Location }

if (-not $Tag) {
    $base = "model-" + (Get-Date -Format "yyyyMMdd")
    $Tag = $base
    for ($n = 2; -not $NoUpload -and (Test-TagTaken $Tag); $n++) { $Tag = "$base-$n" }
}
elseif (-not $NoUpload -and (Test-TagTaken $Tag)) { throw "$Tag is taken. A model release is never replaced: use a new tag." }
if ($Tag -like "v*") { throw "A model tag must not start with 'v', or Borea reads it as a version of the mod." }

New-Item -ItemType Directory -Force -Path $out | Out-Null
$asset = "KSA-SpaceX-$Tag.zip"
$zip = Join-Path $out $asset
if (Test-Path -LiteralPath $zip) { Remove-Item -LiteralPath $zip -Force }
Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem
$archive = [IO.Compression.ZipFile]::Open($zip, [IO.Compression.ZipArchiveMode]::Create)
try {
    if ($FromZip) {
        # Entries KSAStarship/<path> of a release zip.
        $release = [IO.Compression.ZipFile]::OpenRead((Resolve-Path -LiteralPath $FromZip).Path)
        try {
            foreach ($e in $release.Entries) {
                if (-not $e.Name -or -not $e.FullName.StartsWith("KSAStarship/")) { continue }
                $relative = $e.FullName.Substring("KSAStarship/".Length)
                if (-not (Test-Output $relative)) { continue }
                $target = $archive.CreateEntry($relative, [IO.Compression.CompressionLevel]::Optimal)
                $target.LastWriteTime = $e.LastWriteTime
                $from = $e.Open(); $to = $target.Open()
                try { $from.CopyTo($to) } finally { $to.Dispose(); $from.Dispose() }
            }
        }
        finally { $release.Dispose() }
    }
    else {
        $textures = Join-Path $repo "model/textures"
        if (-not (Test-Path -LiteralPath $textures)) { throw "model/textures is missing: bake the texture sets first." }
        $tree = Join-Path $out "build"
        Push-Location $repo
        try {
            if (Test-Path -LiteralPath $tree) {
                git worktree remove --force $tree
                if (Test-Path -LiteralPath $tree) { Remove-Item -LiteralPath $tree -Recurse -Force }
            }
            Invoke-Step "Check out $($commit.Substring(0, 8)) into $tree" { git worktree add --detach $tree $commit }
        }
        finally { Pop-Location }
        Push-Location $tree
        try {
            Copy-Item -LiteralPath $textures -Destination (Join-Path $tree "model/textures") -Recurse
            $env:DOTNET_CLI_TELEMETRY_OPTOUT = "1"; $env:DOTNET_NOLOGO = "1"
            Invoke-Step "Bundle the ship (Blender export + KSA's converter)" { dotnet run --project tools/Bundle -c Release }
            Invoke-Step "Bundle the Starbase" { dotnet run --project tools/Bundle -c Release -- starbase }
            Invoke-Step "Build KSAStarbase.dll" { dotnet build src/KSAStarbase -c Release }
            Invoke-Step "Bundle check" { dotnet run --project tools/Bundle -c Release -- check }
            Invoke-Step "Bundle merge" { dotnet run --project tools/Bundle -c Release -- merge }
            $changed = git diff --name-only HEAD
            if ($changed) {
                $changed | Write-Host
                throw "Bundle changed tracked files (above). Commit the regenerated files in your checkout and run again."
            }
            $mod = (Resolve-Path (Join-Path $tree "mod")).Path
            foreach ($file in Get-ChildItem -LiteralPath $mod -Recurse -File) {
                $relative = $file.FullName.Substring($mod.Length + 1).Replace('\', '/')
                if (Test-Output $relative) {
                    [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive, $file.FullName, $relative,
                        [IO.Compression.CompressionLevel]::Optimal) | Out-Null
                }
            }
        }
        finally { Pop-Location }
        Push-Location $repo
        try { git worktree remove --force $tree } finally { Pop-Location }
    }
}
finally { $archive.Dispose() }

$check = [IO.Compression.ZipFile]::OpenRead($zip)
try { $names = @($check.Entries | ForEach-Object FullName) } finally { $check.Dispose() }
foreach ($needed in "KSAStarshipAssets.xml", "KSAStarbaseAssets.xml", "KSAStarshipRcsWiring.xml") {
    if ($names -notcontains $needed) { throw "$asset has no $needed." }
}
$sha = (Get-FileHash -LiteralPath $zip -Algorithm SHA256).Hash.ToLowerInvariant()
Write-Host ("{0}: {1} files, {2:N1} MB, SHA-256 {3}, from {4}" -f $asset, $names.Count, ((Get-Item $zip).Length / 1MB), $sha, $commit.Substring(0, 8))
if ($NoUpload) { return }

$notes = @"
What tools/Bundle writes into mod/ (meshes, textures and asset XML), built at $commit. CI packs it with the
KSAStarbase.dll it builds into the mod release. Not a release of the mod: install KSA-SpaceX from a v* release.

SHA-256 of ${asset}: ``$sha``
"@
Invoke-Step "Pre-release $Tag" {
    gh release create $Tag $zip --repo $slug --target $commit --title "Model build $Tag" --notes $notes --prerelease --latest=false
}
[ordered]@{ tag = $Tag; asset = $asset; sha256 = $sha; commit = $commit; sources = $sources } |
    ConvertTo-Json | Set-Content -LiteralPath $pin -Encoding ascii
Write-Host "Pinned $Tag in tools/model.json. Commit it with the change it was built from."
