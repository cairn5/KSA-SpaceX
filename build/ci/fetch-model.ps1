<#
.SYNOPSIS
    Puts the Bundle output that tools/model.json pins into mod/: downloads it, checks its SHA-256, and refuses when
    the model, the Blender scripts or tools/Bundle changed after it was built.

.DESCRIPTION
    tools/publish_model.ps1 makes the pinned zip on a PC with the game and Blender. Needs git, gh and GH_TOKEN with
    read access to the repository's releases.
#>
param(
    [string]$Repository = $env:GITHUB_REPOSITORY
)

$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$pin = Get-Content -LiteralPath (Join-Path $repo 'tools/model.json') -Raw | ConvertFrom-Json
if (-not $pin.tag -or -not $pin.asset -or $pin.sha256 -notmatch '^[0-9a-f]{64}$') { throw 'tools/model.json is incomplete.' }
if (-not $Repository) { $Repository = 'cairn5/KSA-SpaceX' }

$stale = @()
foreach ($p in $pin.sources.PSObject.Properties) {
    $now = (& git -C $repo rev-parse "HEAD:$($p.Name)").Trim()
    if ($now -ne $p.Value) { $stale += $p.Name }
}
if ($stale) {
    throw ("{0} changed since {1} was built, so its meshes and asset XML may not match this commit. " +
        "Run tools/publish_model.ps1 on a PC with the game and Blender, and commit the new tools/model.json.") -f ($stale -join ', '), $pin.tag
}

$download = Join-Path ([IO.Path]::GetTempPath()) 'model-download'
New-Item -ItemType Directory -Force -Path $download | Out-Null
& gh release download $pin.tag --repo $Repository --pattern $pin.asset --dir $download --clobber
if ($LASTEXITCODE) { throw "Downloading $($pin.asset) from $($pin.tag) failed." }
$zip = Join-Path $download $pin.asset
$sha = (Get-FileHash -LiteralPath $zip -Algorithm SHA256).Hash.ToLowerInvariant()
if ($sha -ne $pin.sha256) { throw "$($pin.asset) has SHA-256 $sha, but tools/model.json pins $($pin.sha256)." }

Expand-Archive -LiteralPath $zip -DestinationPath (Join-Path $repo 'mod') -Force
Remove-Item -LiteralPath $zip -Force
"Model build $($pin.tag) ($sha) unpacked into mod/."
