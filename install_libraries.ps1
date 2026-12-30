# Install / update the Arduino libraries needed by the MediBrick firmware.
# Libraries are cloned with git into the Arduino sketchbook's libraries folder: the IDE's configured
# sketchbook if set, else <Documents>\Arduino\libraries (follows OneDrive redirection).
# Override with $env:ARDUINO_LIBS.
#
# For each library:
#   not installed          -> clone it
#   installed, up to date  -> nothing to do
#   installed, behind      -> fast-forward update
#   local changes/diverged -> skipped with a warning
#   not a git checkout     -> skipped (use -Force to replace it)
#
# Usage: powershell -ExecutionPolicy Bypass -File install_libraries.ps1 [-Force] [-Check] [-NimBLEOnly]
#   -Force  replace non-git installs and mismatched fixed-commit installs (creates a backup)
#   -Check  only report status, change nothing
#   -NimBLEOnly  limit the operation to NimBLE-Arduino

param(
    [switch]$Force,
    [switch]$Check,
    [switch]$NimBLEOnly
)

if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
    Write-Error "git is required but not installed."
    exit 1
}

# Libraries folder, in order of preference:
#   1. $env:ARDUINO_LIBS
#   2. sketchbook configured in the Arduino IDE (arduino-cli.yaml "user:" or preferences.txt "sketchbook.path")
#   3. <Documents>\Arduino (Documents may be redirected to OneDrive)
function Get-ArduinoLibDir {
    if ($env:ARDUINO_LIBS) { return $env:ARDUINO_LIBS }

    $sketchbook = $null
    $dataDir = Join-Path $env:LOCALAPPDATA "Arduino15"

    $cliYaml = Join-Path $dataDir "arduino-cli.yaml"
    if (Test-Path $cliYaml) {
        # Look for "user:" inside the "directories:" block
        $inDirs = $false
        foreach ($line in Get-Content $cliYaml) {
            if ($line -match '^directories:') { $inDirs = $true; continue }
            if ($inDirs -and $line -match '^\S') { break }
            if ($inDirs -and $line -match '^\s+user:\s*(.+?)\s*$') {
                $sketchbook = $Matches[1].Trim('"', "'"); break
            }
        }
    }

    if (-not $sketchbook) {
        $prefs = Join-Path $dataDir "preferences.txt"
        if (Test-Path $prefs) {
            $m = Select-String -Path $prefs -Pattern '^sketchbook\.path=(.+)$' | Select-Object -First 1
            if ($m) { $sketchbook = $m.Matches[0].Groups[1].Value.Trim() }
        }
    }

    if (-not $sketchbook) {
        $docs = [Environment]::GetFolderPath('MyDocuments')
        if (-not $docs) { $docs = Join-Path $HOME "Documents" }
        $sketchbook = Join-Path $docs "Arduino"
    }
    return (Join-Path $sketchbook "libraries")
}

$LibDir = Get-ArduinoLibDir

# Keep in sync with README.md (duplicates removed).
# Entries are "url" (folder = repository name), "url|folder", "url|folder|tag", "url|folder||branch",
# or "url|folder|qualified-version|branch|commit" for an exact source pin.
# With a tag the library is pinned: that release or a newer release of the same major version is accepted (it is never
# replaced by an older one), a clone or an update goes to the tag. This also accepts a copy from the Arduino Library
# Manager (not a git checkout, possibly under an old folder name, see $Legacy).
# Use latest-release in place of a tag to follow the newest stable version tag. NimBLE uses an exact
# fork commit to make the ESP32-C5 shutdown patch mandatory.
# Libraries developed by Urs Utzinger are installed as UUtzinger_<name>.
$Repos = @(
    "https://github.com/uutzinger/NimBLE-Arduino|NimBLE-Arduino|2.6.1|medibrick-2.6.1-c5|8e522705859c71e151db8eab592ef45c01fa2161",
    "https://github.com/uutzinger/Arduino_BLESerial|UUtzinger_BLESerial|latest-release",
    "https://github.com/uutzinger/Arduino_RingBuffer|UUtzinger_RingBuffer",
    "https://github.com/uutzinger/SavitzkyGolayFilter|UUtzinger_SavitzkyGolayFilter",
    "https://github.com/uutzinger/logger|UUtzinger_logger",
    "https://github.com/adafruit/Adafruit_SSD1306",
    "https://github.com/adafruit/Adafruit-GFX-Library|Adafruit_GFX_Library",
    "https://github.com/adafruit/Adafruit_BusIO",
    "https://github.com/sparkfun/SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library",
    "https://github.com/adafruit/Adafruit_LC709203F",
    "https://github.com/uutzinger/Arduino_MAX30001G|UUtzinger_MAX30001G",
    "https://github.com/Sensirion/arduino-i2c-sfm3505",
    "https://github.com/uutzinger/arduino-i2c-sfm3000",
    "https://github.com/uutzinger/UUtzinger_ELVH",
    "https://github.com/uutzinger/Arduino_AFE44XX|UUtzinger_AFE44XX",
    "https://github.com/pschatzmann/arduino-audio-tools",
    "https://github.com/uutzinger/Arduino_AudioDriver|arduino-audio-driver||fix/es8388-standby",
    "https://github.com/uutzinger/Arduino_MPR|UUtzinger_MPR",
    "https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary",
    "https://github.com/uutzinger/Arduino_BMP581|SparkFun_BMP581_Arduino_Library",
    "https://github.com/uutzinger/UUtzinger_BMI323",
    "https://github.com/uutzinger/UUtzinger_BMM350",
    "https://github.com/uutzinger/UUtzinger_Fusion",
    "https://github.com/nhz2/XYZgeomag|XYZgeomag|v2.1.0",
    "https://github.com/sparkfun/SparkFun_u-blox_MAX-M10S",
    "https://github.com/sparkfun/SparkFun_u-blox_GNSS_Arduino_Library",
    "https://github.com/sparkfun/SparkFun_u-blox_GNSS_v3",
    "https://github.com/adafruit/Adafruit_NeoPixel",
    "https://github.com/Sensirion/arduino-core",
    "https://github.com/Sensirion/arduino-i2c-sen5x",
    "https://github.com/Sensirion/arduino-i2c-scd4x",
    "https://github.com/sensirion/arduino-sht",
    "https://github.com/Sensirion/arduino-i2c-sgp41",
    "https://github.com/Sensirion/gas-index-algorithm",
    "https://github.com/eNBeWe/MiCS6814-I2C-Library",
    "https://github.com/uutzinger/Arduino_DRV8704|UUtzinger_DRV8704"
)

# Old folder names -> current folder names. A git checkout under an old name is renamed;
# anything else (e.g. Library Manager copies) is only reported as a duplicate, never deleted.
$Legacy = @(
    "Arduino_AFE44XX:UUtzinger_AFE44XX",
    "Arduino_BLESerial:UUtzinger_BLESerial",
    "Arduino_DRV8704:UUtzinger_DRV8704",
    "Arduino_MAX30001G:UUtzinger_MAX30001G",
    "Arduino_MPR:UUtzinger_MPR",
    "Arduino_RingBuffer:UUtzinger_RingBuffer",
    "SavitzkyGolayFilter:UUtzinger_SavitzkyGolayFilter",
    "logger:UUtzinger_logger",
    "BLE_Serial_-_NUS:UUtzinger_BLESerial",
    "MAX30001:UUtzinger_MAX30001G"
)

$new = 0; $ok = 0; $upd = 0; $skip = 0; $fail = 0

# Run git quietly, return stdout (trimmed) and set $script:GitOk
function Invoke-Git {
    $out = & git @args 2>$null
    $script:GitOk = ($LASTEXITCODE -eq 0)
    if ($out) { return ($out -join "`n").Trim() } else { return "" }
}

function Get-LatestStableTag($url) {
    $refs = Invoke-Git -c http.lowSpeedLimit=1 -c http.lowSpeedTime=10 ls-remote --refs --tags $url
    if (-not $script:GitOk) { return '' }
    $tag = ''
    $latestVersion = [version]'0.0.0'
    foreach ($line in $refs -split '\r?\n') {
        if ($line -cmatch '^[0-9a-fA-F]+\s+refs/tags/(v?([0-9]+\.[0-9]+\.[0-9]+))$') {
            $releaseTag = $Matches[1]
            $releaseVersion = [version]$Matches[2]
            if ($releaseVersion -gt $latestVersion -or ($releaseVersion -eq $latestVersion -and $releaseTag -cgt $tag)) {
                $tag = $releaseTag
                $latestVersion = $releaseVersion
            }
        }
    }
    return $tag
}

# Version of an installed library (library.properties), $null if there is none.
function Get-LibVersion($dir) {
    $m = Select-String -Path (Join-Path $dir "library.properties") -Pattern '^version=(.+)$' -ErrorAction SilentlyContinue | Select-Object -First 1
    if (-not $m) { return $null }
    try { return [version]($m.Matches[0].Groups[1].Value.Trim()) } catch { return $null }
}

function Install-Clone($url, $dir, $ref) {
    if ($ref) { Invoke-Git clone --quiet --depth 1 --branch $ref $url $dir | Out-Null }
    else      { Invoke-Git clone --quiet --depth 1 $url $dir | Out-Null }
    if ($script:GitOk) { $script:new++ } else { Write-Host "           clone failed"; $script:fail++ }
}

function Install-FixedCommit($url, $name, $branch, $commit) {
    $dir = Join-Path $LibDir $name
    if (Test-Path -LiteralPath (Join-Path $dir '.git')) {
        $installed = Invoke-Git -C $dir rev-parse HEAD
        $origin = (Invoke-Git -C $dir remote get-url origin) -replace '\.git$', ''
        $changes = Invoke-Git -C $dir status --porcelain
        if ($script:GitOk -and -not $changes -and $installed -eq $commit -and $origin -eq $url) {
            Write-Host "[OK]       $name at patched commit $commit"; $script:ok++; return
        }
    }
    $exists = Test-Path -LiteralPath $dir
    if ($Check -or ($exists -and -not $Force)) {
        if ($exists) {
            Write-Host "[OUTDATED] $name needs $commit from $url. Use -Force to back up and replace the current copy."
            $script:fail++
        } else {
            Write-Host "[MISSING]  $name at patched commit $commit"; $script:new++
        }
        return
    }

    # Stage and verify the download before replacing anything. Keep backups outside Arduino's library search path.
    $parent = (Get-Item -LiteralPath $LibDir).Parent.FullName
    $staging = Join-Path $parent "$name-$([guid]::NewGuid().ToString('N'))"
    $candidate = Join-Path $staging 'candidate'
    $backup = Join-Path $staging 'previous'
    try {
        New-Item -ItemType Directory -Path $staging -ErrorAction Stop | Out-Null
    } catch {
        Write-Host "[FAIL]     $name could not create a staging directory: $_"; $script:fail++; return
    }
    Invoke-Git clone --quiet --single-branch --branch $branch $url $candidate | Out-Null
    if ($script:GitOk) { Invoke-Git -C $candidate checkout --quiet --detach $commit | Out-Null }
    if (-not $script:GitOk -or (Invoke-Git -C $candidate rev-parse HEAD) -ne $commit) {
        Write-Host "[FAIL]     $name could not install pinned commit $commit"
        Remove-Item -LiteralPath $staging -Recurse -Force
        $script:fail++; return
    }
    try {
        if ($exists) { Move-Item -LiteralPath $dir -Destination $backup -ErrorAction Stop }
        Move-Item -LiteralPath $candidate -Destination $dir -ErrorAction Stop
    } catch {
        if ((Test-Path -LiteralPath $backup) -and -not (Test-Path -LiteralPath $dir)) {
            Move-Item -LiteralPath $backup -Destination $dir
        }
        Write-Host "[FAIL]     $name could not replace the installation: $_"
        if (Test-Path -LiteralPath $backup) { Write-Host "[BACKUP]   Previous $name is at $backup" }
        $script:fail++; return
    }
    if ($exists) {
        Write-Host "[BACKUP]   Previous $name saved at $backup"; $script:upd++
    } else {
        Remove-Item -LiteralPath $staging
        $script:new++
    }
    Write-Host "[INSTALL]  $name at patched commit $commit"
}

if (-not $Check) { New-Item -ItemType Directory -Force -Path $LibDir | Out-Null }
Write-Host "Arduino libraries folder: $LibDir"
if ($Check) { Write-Host "(check only, no changes will be made)" }
Write-Host ""

if (-not $Check -and -not $NimBLEOnly) {
    foreach ($pair in $Legacy) {
        $old, $newName = $pair.Split(':')
        if ((Test-Path (Join-Path $LibDir "$old\.git")) -and -not (Test-Path (Join-Path $LibDir $newName))) {
            Write-Host "[RENAME]   $old -> $newName"
            Move-Item (Join-Path $LibDir $old) (Join-Path $LibDir $newName)
        }
    }
}

foreach ($entry in $Repos) {
    $f    = $entry.Split('|')
    $url  = $f[0]
    $name = if ($f.Count -gt 1) { $f[1] } else { $url.TrimEnd('/').Split('/')[-1] }
    if ($NimBLEOnly -and $name -ne 'NimBLE-Arduino') { continue }
    $tag  = if ($f.Count -gt 2) { $f[2] } else { "" }
    $branch = if ($f.Count -gt 3) { $f[3] } else { "" }
    $commit = if ($f.Count -gt 4) { $f[4] } else { "" }
    if ($commit) {
        if ($name -eq 'NimBLE-Arduino') {
            $upstreamTag = Get-LatestStableTag 'https://github.com/h2zero/NimBLE-Arduino'
            if (-not $upstreamTag) {
                Write-Host "[NOTICE]   $name could not check upstream releases. Using the configured $tag pin."
            } elseif ([version]($upstreamTag -creplace '^v', '') -gt [version]$tag) {
                Write-Host "[NOTICE]   $name $upstreamTag is available upstream. Upgrade skipped until the installer pin is updated after ESP32-C5 testing (currently $tag)."
            }
        }
        Install-FixedCommit $url $name $branch $commit
        continue
    }
    $latestRelease = $tag -eq 'latest-release'
    $tagSource = 'origin'
    if ($latestRelease) {
        $tagSource = $url
        $tag = Get-LatestStableTag $url
        if (-not $tag) {
            Write-Host "[FAIL]     $name could not find a stable version tag at $url"; $fail++; continue
        }
        Write-Host "[RELEASE]  $name latest stable tag is $tag"
    }
    $ref = if ($tag) { $tag } else { $branch }
    $dir  = Join-Path $LibDir $name

    # Pinned library: already installed at the tag or newer (this folder or an old folder name of the same library)?
    if ($tag) {
        $requiredVersion = [version]($tag -replace '^v', '')
        $found = $null
        $aliases = @($name) + @($Legacy | Where-Object { $_.Split(':')[1] -eq $name } | ForEach-Object { $_.Split(':')[0] })
        foreach ($cand in $aliases) {
            $v = Get-LibVersion (Join-Path $LibDir $cand)
            if ($v -and ($latestRelease -or $v.Major -eq $requiredVersion.Major) -and $v -ge $requiredVersion) {
                $found = "$cand $v"; break
            }
        }
        if ($found) {
            Write-Host "[OK]       $name is installed as $found"; $ok++
            continue
        }
    }

    if (-not (Test-Path $dir)) {
        if ($Check) { Write-Host "[MISSING]  $name"; $new++; continue }
        Write-Host "[INSTALL]  $name"
        Install-Clone $url $dir $ref
        continue
    }

    if (-not (Test-Path (Join-Path $dir ".git"))) {
        if ($Force -and -not $Check) {
            Write-Host "[REPLACE]  $name (not a git checkout, old copy moved to $name.bak)"
            if (Test-Path "$dir.bak") { Remove-Item -Recurse -Force "$dir.bak" }
            Move-Item $dir "$dir.bak"
            Install-Clone $url $dir $ref
        } else {
            Write-Host "[SKIP]     $name installed but not a git checkout (use -Force to replace)"
            $skip++
        }
        continue
    }

    # These forks share an Arduino library with upstream. Migrate existing checkouts in place.
    $upstreamRepo = switch ($name) {
        'SparkFun_BMP581_Arduino_Library' { 'sparkfun/SparkFun_BMP581_Arduino_Library' }
        'arduino-i2c-sfm3000' { 'Sensirion/arduino-i2c-sfm3000' }
        'arduino-audio-driver' { 'pschatzmann/arduino-audio-driver' }
    }
    $migrate = $false
    if ($upstreamRepo) {
        $forkRepo = $url -replace '^https://github\.com/', ''
        $installedOrigin = (Invoke-Git -C $dir config --get remote.origin.url) -replace '\.git$', ''
        $githubPrefix = '^(https://github\.com/|git@github\.com:|ssh://git@github\.com/)'
        $migrate = $installedOrigin -match ($githubPrefix + [regex]::Escape($upstreamRepo) + '$')
        if ($migrate -and -not $branch) {
            $changes = Invoke-Git -C $dir status --porcelain
            if (-not $script:GitOk -or $changes -or (Invoke-Git -C $dir branch --show-current) -cne 'main') {
                Write-Host "[SKIP]     $name needs a clean main branch to switch to the MediBrick fork"
                $skip++
                continue
            }
            if ($Check) {
                Write-Host "[OUTDATED] $name still uses $upstreamRepo as origin. Run the installer to switch to the MediBrick fork."
                $upd++
                continue
            }
            Invoke-Git -C $dir fetch --quiet $url refs/heads/main | Out-Null
            $forkRev = if ($script:GitOk) { Invoke-Git -C $dir rev-parse --verify 'FETCH_HEAD^{commit}' }
            if (-not $forkRev) {
                Write-Host "[FAIL]     $name could not fetch the MediBrick fork"
                $fail++
                continue
            }
            Invoke-Git -C $dir merge-base --is-ancestor HEAD $forkRev | Out-Null
            if (-not $script:GitOk) {
                Write-Host "[SKIP]     $name cannot fast-forward to the MediBrick fork"
                $skip++
                continue
            }
            Write-Host "[UPDATE]   $name -> MediBrick fork"
            Invoke-Git -C $dir merge --quiet --ff-only $forkRev | Out-Null
            if ($script:GitOk) { Invoke-Git -C $dir update-ref refs/remotes/origin/main $forkRev | Out-Null }
            if ($script:GitOk) { Invoke-Git -C $dir remote set-url origin $url | Out-Null }
            if ($script:GitOk) { $upd++ } else { Write-Host "[FAIL]     $name could not switch to the MediBrick fork"; $fail++ }
            continue
        }
        if (-not $migrate -and $installedOrigin -notmatch ($githubPrefix + [regex]::Escape($forkRepo) + '$')) {
            Write-Host "[SKIP]     $name has a different origin. Expected $url"
            $skip++
            continue
        }
    }

    # Track an explicit branch when the required fix is awaiting an upstream merge.
    if ($branch) {
        $current = Invoke-Git -C $dir branch --show-current
        $branchRef = "refs/heads/$branch"
        $remoteRef = "refs/remotes/origin/$branch"
        if ($Check) {
            $remoteHead = Invoke-Git -C $dir ls-remote --exit-code $url $branchRef
            if (-not $script:GitOk) {
                Write-Host "[FAIL]     $name could not check $branch"; $fail++
            } elseif (-not $migrate -and $current -ceq $branch -and ($remoteHead -split '\s+')[0] -eq (Invoke-Git -C $dir rev-parse HEAD)) {
                Write-Host "[OK]       $name is current on $branch"; $ok++
            } else {
                Write-Host "[OUTDATED] $name needs the MediBrick fork's $branch branch"; $upd++
            }
            continue
        }
        $changes = Invoke-Git -C $dir status --porcelain
        if (-not $script:GitOk -or $changes -or ($current -cne 'main' -and $current -cne $branch)) {
            Write-Host "[SKIP]     $name needs a clean main or $branch branch"; $skip++; continue
        }
        Invoke-Git -C $dir fetch --quiet $url $branchRef | Out-Null
        $forkRev = if ($script:GitOk) { Invoke-Git -C $dir rev-parse --verify 'FETCH_HEAD^{commit}' }
        if (-not $forkRev) {
            Write-Host "[FAIL]     $name could not fetch $branch"; $fail++; continue
        }
        Invoke-Git -C $dir merge-base --is-ancestor HEAD $forkRev | Out-Null
        if (-not $script:GitOk) {
            Write-Host "[SKIP]     $name has local commits outside $branch"; $skip++; continue
        }
        Invoke-Git -C $dir show-ref --verify --quiet $branchRef | Out-Null
        $branchExists = $script:GitOk
        if ($branchExists) {
            Invoke-Git -C $dir merge-base --is-ancestor $branchRef $forkRev | Out-Null
            if (-not $script:GitOk) {
                Write-Host "[SKIP]     $name has local commits outside $branch"; $skip++; continue
            }
        }
        if (-not $migrate -and $current -ceq $branch -and (Invoke-Git -C $dir rev-parse HEAD) -eq $forkRev -and
            (Invoke-Git -C $dir rev-parse --symbolic-full-name '@{u}') -eq $remoteRef) {
            Write-Host "[OK]       $name is current on $branch"; $ok++; continue
        }
        Write-Host "[UPDATE]   $name -> MediBrick fork ($branch)"
        if ($branchExists) { Invoke-Git -C $dir switch --quiet $branch | Out-Null }
        else { Invoke-Git -C $dir switch --quiet --no-track -c $branch $forkRev | Out-Null }
        if ($script:GitOk) { Invoke-Git -C $dir merge --quiet --ff-only $forkRev | Out-Null }
        if ($script:GitOk -and $migrate) { Invoke-Git -C $dir remote set-url origin $url | Out-Null }
        if ($script:GitOk) { Invoke-Git -C $dir update-ref $remoteRef $forkRev | Out-Null }
        if ($script:GitOk -and (Invoke-Git -C $dir rev-parse --symbolic-full-name '@{u}') -ne $remoteRef) {
            Invoke-Git -C $dir remote set-branches --add origin $branch | Out-Null
            if ($script:GitOk) { Invoke-Git -C $dir branch "--set-upstream-to=origin/$branch" | Out-Null }
        }
        if ($script:GitOk) { $upd++ }
        else { Write-Host "[FAIL]     $name could not switch to $branch"; $fail++ }
        continue
    }

    # Pinned library: must be at the tag's commit, whatever branch or release it was cloned from.
    if ($tag) {
        $tagRev = Invoke-Git -C $dir rev-parse -q --verify "refs/tags/$tag^{commit}"
        if ($tagRev -and $tagRev -eq (Invoke-Git -C $dir rev-parse HEAD)) {
            Write-Host "[OK]       $name is at $tag"; $ok++
        } elseif ($Check) {
            Write-Host "[OUTDATED] $name is not at $tag"; $upd++
        } else {
            $changes = Invoke-Git -C $dir status --porcelain
            if (-not $script:GitOk -or $changes) {
                Write-Host "[SKIP]     $name is not at $tag but has local changes or unreadable status"; $skip++; continue
            }
            if ($latestRelease -and -not (Invoke-Git -C $dir symbolic-ref -q HEAD) -and
                -not (Invoke-Git -C $dir tag --points-at HEAD)) {
                Write-Host "[SKIP]     $name has an untagged detached HEAD"; $skip++; continue
            }
            Write-Host "[UPDATE]   $name -> $tag"
            Invoke-Git -C $dir fetch --quiet --depth 1 $tagSource "refs/tags/${tag}:refs/tags/${tag}" | Out-Null
            if ($script:GitOk) { Invoke-Git -C $dir checkout --quiet --detach "refs/tags/$tag" | Out-Null }
            if ($script:GitOk) { $upd++ } else { Write-Host "           update failed"; $fail++ }
        }
        continue
    }

    # Existing git checkout: compare with the remote's default branch.
    Invoke-Git -C $dir fetch --quiet origin | Out-Null
    if (-not $script:GitOk) { Write-Host "[FAIL]     $name could not fetch from origin"; $fail++; continue }
    Invoke-Git -C $dir remote set-head origin --auto | Out-Null
    $upstream = Invoke-Git -C $dir rev-parse --verify --quiet '@{u}'
    if (-not $upstream) { $upstream = Invoke-Git -C $dir rev-parse --verify --quiet origin/HEAD }
    $localRev = Invoke-Git -C $dir rev-parse HEAD

    if (-not $upstream -or -not $localRev) {
        Write-Host "[SKIP]     $name cannot determine remote revision"; $skip++; continue
    }

    if ($localRev -eq $upstream) {
        Write-Host "[OK]       $name is current"; $ok++
        continue
    }

    Invoke-Git -C $dir merge-base --is-ancestor $localRev $upstream | Out-Null
    if ($script:GitOk) {
        if ($Check) { Write-Host "[OUTDATED] $name"; $upd++ }
        elseif (Invoke-Git -C $dir status --porcelain) {
            Write-Host "[SKIP]     $name is outdated but has local changes"; $skip++
        } else {
            Write-Host "[UPDATE]   $name"
            Invoke-Git -C $dir merge --quiet --ff-only $upstream | Out-Null
            if ($script:GitOk) { $upd++ } else { Write-Host "           update failed"; $fail++ }
        }
    } else {
        Write-Host "[SKIP]     $name has local commits not in remote (diverged)"; $skip++
    }
}

if (-not $NimBLEOnly) {
    foreach ($pair in $Legacy) {
        $old, $newName = $pair.Split(':')
        if ((Test-Path (Join-Path $LibDir $old)) -and (Test-Path (Join-Path $LibDir $newName))) {
            Write-Host "[DUPLICATE] $old duplicates $newName, remove one of them (Arduino finds both)"
            $skip++
        }
    }
}

Write-Host ""
Write-Host "Installed/missing: $new  Current: $ok  Updated/outdated: $upd  Skipped: $skip  Failed: $fail"
Write-Host ""
if ($fail -gt 0) { exit 1 }
