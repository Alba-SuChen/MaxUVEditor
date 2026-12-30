param(
    [ValidateSet("none", "patch", "minor", "major")]
    [string]$Bump = "patch",
    [string]$ZipName = "",
    [switch]$SkipSelfTest,
    [switch]$SkipBuild,
    [switch]$DryRun
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
$VersionFile = Join-Path $Root "VERSION"
if (-not (Test-Path -LiteralPath $VersionFile -PathType Leaf)) {
    throw "Missing VERSION file: $VersionFile"
}
$RawVersion = (Get-Content -LiteralPath $VersionFile -Raw).Trim()
if ($RawVersion -notmatch '^(\d+)\.(\d+)\.(\d+)$') {
    throw "Invalid VERSION format: $RawVersion"
}
$Major = [int]$Matches[1]
$Minor = [int]$Matches[2]
$Patch = [int]$Matches[3]
switch ($Bump) {
    "patch" { $Patch++ }
    "minor" { $Minor++; $Patch = 0 }
    "major" { $Major++; $Minor = 0; $Patch = 0 }
    "none"  { }
}
$NewVersion = "$Major.$Minor.$Patch"
if (-not $ZipName) {
    $ZipName = "MaxUVEditor_v${NewVersion}_Max2020_Pure.zip"
}
$BaseName = [System.IO.Path]::GetFileNameWithoutExtension($ZipName)
$DistDir = Join-Path $Root "dist"
$StageDir = Join-Path $DistDir $BaseName
$DistZip = Join-Path $DistDir $ZipName
$DesktopDir = [Environment]::GetFolderPath("Desktop")
$DesktopZip = if ($DesktopDir -and (Test-Path -LiteralPath $DesktopDir -PathType Container)) {
    Join-Path $DesktopDir $ZipName
} else {
    ""
}

if (Test-Path -LiteralPath $StageDir) { Remove-Item -LiteralPath $StageDir -Recurse -Force }
if (Test-Path -LiteralPath $DistZip) { Remove-Item -LiteralPath $DistZip -Force }
New-Item -ItemType Directory -Path $StageDir -Force | Out-Null

$InstallerDir = Join-Path $Root "installer"
$BatFile = Get-ChildItem -LiteralPath $InstallerDir -Filter "*.bat" -File | Select-Object -First 1
$DocFileName = "MaxUVEditor_" + [char]0x4F7F + [char]0x7528 + [char]0x8BF4 + [char]0x660E + ".html"
if (-not $BatFile) { throw "Missing .bat launcher in $InstallerDir" }

$Items = @(
    @{ Src = Join-Path $Root "build\bin\maxplugin\Release\MaxUVEditor.gup"; Dst = "MaxUVEditor.gup" },
    @{ Src = Join-Path $Root "assets\icons\MaxUVEditor_icon.png"; Dst = "MaxUVEditor_icon.png" },
    @{ Src = Join-Path $Root "assets\icons\MaxUVEditor_icon.ico"; Dst = "MaxUVEditor_icon.ico" },
    @{ Src = Join-Path $InstallerDir "MaxUVEditor_Installer.ps1"; Dst = "MaxUVEditor_Installer.ps1" },
    @{ Src = $BatFile.FullName; Dst = $BatFile.Name },
    @{ Src = Join-Path $Root $DocFileName; Dst = $DocFileName }
)

if ($DryRun) {
    foreach ($it in $Items) {
        if (-not (Test-Path -LiteralPath $it.Src -PathType Leaf)) {
            throw "Missing required file: $($it.Src)"
        }
    }
    $InstText = [System.IO.File]::ReadAllText((Join-Path $InstallerDir "MaxUVEditor_Installer.ps1"), [System.Text.Encoding]::UTF8)
    if ($InstText -notmatch '\$AppVersion\s*=\s*"v[^"]*"') {
        throw "Installer missing `$AppVersion assignment"
    }
    Write-Output "DRYRUN=1"
    Write-Output "OLD_VERSION=$RawVersion"
    Write-Output "VERSION=$NewVersion"
    Write-Output "BUMP=$Bump"
    Write-Output "ZIP_NAME=$ZipName"
    Write-Output "DIST_ZIP=$DistZip"
    Write-Output "INSTALLER_SYNC=OK"
    exit 0
}

$BuildScript = Join-Path $PSScriptRoot "build.bat"
if ($Bump -ne "none" -and -not $SkipBuild -and (Test-Path -LiteralPath $BuildScript -PathType Leaf)) {
    [System.IO.File]::WriteAllText($VersionFile, "$NewVersion`n", [System.Text.Encoding]::ASCII)
    try {
        & cmd.exe /c "`"$BuildScript`""
        if ($LASTEXITCODE -ne 0) {
            throw "build.bat failed with exit code $LASTEXITCODE"
        }
    } catch {
        [System.IO.File]::WriteAllText($VersionFile, "$RawVersion`n", [System.Text.Encoding]::ASCII)
        throw
    }
}

foreach ($it in $Items) {
    if (-not (Test-Path -LiteralPath $it.Src -PathType Leaf)) {
        throw "Missing required file: $($it.Src)"
    }
    $DstPath = Join-Path $StageDir $it.Dst
    if ($it.Dst -eq "MaxUVEditor_Installer.ps1") {
        $txt = [System.IO.File]::ReadAllText($it.Src, [System.Text.Encoding]::UTF8)
        $txt = [regex]::Replace($txt, '\$AppVersion\s*=\s*"v[^"]*"', "`$AppVersion = `"v$NewVersion`"", 1)
        [System.IO.File]::WriteAllText($DstPath, $txt, (New-Object System.Text.UTF8Encoding($true)))
    } elseif ($it.Dst -eq $DocFileName) {
        $txt = [System.IO.File]::ReadAllText($it.Src, [System.Text.Encoding]::UTF8)
        $txt = [regex]::Replace($txt, 'v\d+\.\d+\.\d+', "v$NewVersion")
        [System.IO.File]::WriteAllText($DstPath, $txt, (New-Object System.Text.UTF8Encoding($true)))
    } else {
        Copy-Item -LiteralPath $it.Src -Destination $DstPath -Force
    }
}

Compress-Archive -Path (Join-Path $StageDir "*") -DestinationPath $DistZip -CompressionLevel Optimal -Force

if ($DesktopZip) {
    Copy-Item -LiteralPath $DistZip -Destination $DesktopZip -Force
}

if ($Bump -ne "none") {
    [System.IO.File]::WriteAllText($VersionFile, "$NewVersion`n", [System.Text.Encoding]::ASCII)
}

$GupHash = (Get-FileHash -LiteralPath (Join-Path $StageDir "MaxUVEditor.gup") -Algorithm SHA256).Hash.ToLower()
$ZipHash = (Get-FileHash -LiteralPath $DistZip -Algorithm SHA256).Hash.ToLower()
$ZipSize = (Get-Item -LiteralPath $DistZip).Length

Write-Output "VERSION=$NewVersion"
Write-Output "DIST_ZIP=$DistZip"
if ($DesktopZip) { Write-Output "DESKTOP_ZIP=$DesktopZip" }
Write-Output "ZIP_SIZE=$ZipSize"
Write-Output "GUP_SHA256=$GupHash"
Write-Output "ZIP_SHA256=$ZipHash"
Get-ChildItem -LiteralPath $StageDir | ForEach-Object {
    Write-Output ("FILE={0} ({1} bytes)" -f $_.Name, $_.Length)
}

if (-not $SkipSelfTest) {
    $TmpRoot = Join-Path $env:TEMP ("muv_pure_selftest_" + [guid]::NewGuid().ToString("N"))
    $UnpackDir = Join-Path $TmpRoot "unpack"
    $MockPlugins = Join-Path $TmpRoot "mock_plugins"
    try {
        New-Item -ItemType Directory -Path $UnpackDir, $MockPlugins -Force | Out-Null
        Expand-Archive -LiteralPath $DistZip -DestinationPath $UnpackDir -Force
        $unpacked = @(Get-ChildItem -LiteralPath $UnpackDir -Recurse)
        if ($unpacked.Count -ne 6) {
            throw "Expected 6 files in zip, got $($unpacked.Count)"
        }
        foreach ($f in $unpacked) {
            if ($f.Name -match '\.(pdb|log|cpp|hpp|h|c|md|txt)$' -or $f.Name -like 'MaxUVDock*') {
                throw "Unexpected file in zip: $($f.Name)"
            }
        }

        [System.IO.File]::WriteAllText((Join-Path $MockPlugins "MaxUVDock.gup"), "old")
        [System.IO.File]::WriteAllText((Join-Path $MockPlugins "MaxUVDock_icon.png"), "old")

        $InstPs1 = Join-Path $UnpackDir "MaxUVEditor_Installer.ps1"
        & powershell.exe -NoProfile -ExecutionPolicy Bypass -File $InstPs1 -SilentInstall -TargetDir $MockPlugins
        if ($LASTEXITCODE -ne 0) { throw "SilentInstall failed with exit code $LASTEXITCODE" }

        if (Test-Path -LiteralPath (Join-Path $MockPlugins "MaxUVDock.gup")) { throw "Old MaxUVDock.gup was not removed" }
        $InstHash = (Get-FileHash -LiteralPath (Join-Path $MockPlugins "MaxUVEditor.gup") -Algorithm SHA256).Hash.ToLower()
        if ($InstHash -ne $GupHash) { throw "Installed GUP SHA-256 mismatch: $InstHash != $GupHash" }

        & powershell.exe -NoProfile -ExecutionPolicy Bypass -File $InstPs1 -SilentUninstall -TargetDir $MockPlugins
        if ($LASTEXITCODE -ne 0) { throw "SilentUninstall failed with exit code $LASTEXITCODE" }
        $leftovers = @(Get-ChildItem -LiteralPath $MockPlugins)
        if ($leftovers.Count -ne 0) { throw "Uninstall left $($leftovers.Count) file(s)" }

        Write-Output "SELFTEST=PASS (6 files, old-cleanup ok, SHA-256 match, uninstall zero-leftover)"
    } finally {
        if (Test-Path -LiteralPath $TmpRoot) {
            Remove-Item -LiteralPath $TmpRoot -Recurse -Force -ErrorAction SilentlyContinue
        }
    }
}
