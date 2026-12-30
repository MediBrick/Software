#!/usr/bin/env bash
# Install / update the Arduino libraries needed by the MediBrick firmware.
# Libraries are cloned with git into ~/Arduino/libraries (override with ARDUINO_LIBS).
#
# For each library:
#   not installed          -> clone it
#   installed, up to date  -> nothing to do
#   installed, behind      -> fast-forward update
#   local changes/diverged -> skipped with a warning
#   not a git checkout     -> skipped (use --force to replace it)
#
# Usage: ./install_libraries.sh [--force] [--check] [--nimble-only]
#   --force  replace non-git installs and mismatched fixed-commit installs (creates a backup)
#   --check  only report status, change nothing
#   --nimble-only  limit the operation to NimBLE-Arduino

set -u
export GIT_TERMINAL_PROMPT=0          # never wait for credentials
FETCH_TIMEOUT="${FETCH_TIMEOUT:-300}" # seconds allowed per fetch attempt (override via environment)
command -v timeout >/dev/null 2>&1 || timeout() { shift; "$@"; }

LIBDIR="${ARDUINO_LIBS:-$HOME/Arduino/libraries}"
FORCE=0
CHECK=0
NIMBLE_ONLY=0
for arg in "$@"; do
    case "$arg" in
        --force) FORCE=1 ;;
        --check) CHECK=1 ;;
        --nimble-only) NIMBLE_ONLY=1 ;;
        -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
        *) echo "Unknown option: $arg" >&2; exit 2 ;;
    esac
done

command -v git >/dev/null 2>&1 || { echo "git is required but not installed." >&2; exit 1; }

fetch_with_retry() {
    local name="$1" attempt status
    shift
    for attempt in 1 2 3; do
        if timeout "$FETCH_TIMEOUT" git "$@"; then
            return 0
        else
            status=$?
        fi
        if [ "$attempt" -lt 3 ]; then
            printf '[RETRY]    %s fetch attempt %s/3 failed (exit %s). Retrying in %ss.\n' \
                "$name" "$attempt" "$status" "$attempt" >&2
            sleep "$attempt"
        fi
    done
    return "$status"
}

# Keep in sync with README.md (duplicates removed).
# Entries are "url" (folder = repository name), "url|folder", "url|folder|tag", "url|folder||branch",
# or "url|folder|qualified-version|branch|commit" for an exact source pin.
# With a tag the library is pinned: that release or a newer release of the same major version is accepted (it is never
# replaced by an older one), a clone or an update goes to the tag. This also accepts a copy from the Arduino Library
# Manager (not a git checkout, possibly under an old folder name, see LEGACY).
# Use latest-release in place of a tag to follow the newest stable version tag. NimBLE uses an exact
# fork commit to make the ESP32-C5 shutdown patch mandatory.
# Libraries developed by Urs Utzinger are installed as UUtzinger_<name>.
REPOS=(
    "https://github.com/uutzinger/NimBLE-Arduino|NimBLE-Arduino|2.6.1|medibrick-2.6.1-c5|8e522705859c71e151db8eab592ef45c01fa2161"
    "https://github.com/uutzinger/Arduino_BLESerial|UUtzinger_BLESerial|latest-release"
    "https://github.com/uutzinger/Arduino_RingBuffer|UUtzinger_RingBuffer"
    "https://github.com/uutzinger/SavitzkyGolayFilter|UUtzinger_SavitzkyGolayFilter"
    "https://github.com/uutzinger/logger|UUtzinger_logger"
    https://github.com/adafruit/Adafruit_SSD1306
    "https://github.com/adafruit/Adafruit-GFX-Library|Adafruit_GFX_Library"
    https://github.com/adafruit/Adafruit_BusIO
    https://github.com/sparkfun/SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library
    https://github.com/adafruit/Adafruit_LC709203F
    "https://github.com/uutzinger/Arduino_MAX30001G|UUtzinger_MAX30001G"
    https://github.com/Sensirion/arduino-i2c-sfm3505
    https://github.com/uutzinger/arduino-i2c-sfm3000
    https://github.com/uutzinger/UUtzinger_ELVH
    "https://github.com/uutzinger/Arduino_AFE44XX|UUtzinger_AFE44XX"
    https://github.com/pschatzmann/arduino-audio-tools
    "https://github.com/uutzinger/Arduino_AudioDriver|arduino-audio-driver||fix/es8388-standby"
    "https://github.com/uutzinger/Arduino_MPR|UUtzinger_MPR"
    https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary
    "https://github.com/uutzinger/Arduino_BMP581|SparkFun_BMP581_Arduino_Library"
    https://github.com/uutzinger/UUtzinger_BMI323
    https://github.com/uutzinger/UUtzinger_BMM350
    https://github.com/uutzinger/UUtzinger_Fusion
    "https://github.com/nhz2/XYZgeomag|XYZgeomag|v2.1.0"
    https://github.com/sparkfun/SparkFun_u-blox_MAX-M10S
    https://github.com/sparkfun/SparkFun_u-blox_GNSS_Arduino_Library
    https://github.com/sparkfun/SparkFun_u-blox_GNSS_v3
    https://github.com/adafruit/Adafruit_NeoPixel
    https://github.com/Sensirion/arduino-core
    https://github.com/Sensirion/arduino-i2c-sen5x
    https://github.com/Sensirion/arduino-i2c-scd4x
    https://github.com/sensirion/arduino-sht
    https://github.com/Sensirion/arduino-i2c-sgp41
    https://github.com/Sensirion/gas-index-algorithm
    https://github.com/eNBeWe/MiCS6814-I2C-Library
    "https://github.com/uutzinger/Arduino_DRV8704|UUtzinger_DRV8704"
)

# Old folder names -> current folder names. A git checkout under an old name is renamed;
# anything else (e.g. Library Manager copies) is only reported as a duplicate, never deleted.
LEGACY=(
    Arduino_AFE44XX:UUtzinger_AFE44XX
    Arduino_BLESerial:UUtzinger_BLESerial
    Arduino_DRV8704:UUtzinger_DRV8704
    Arduino_MAX30001G:UUtzinger_MAX30001G
    Arduino_MPR:UUtzinger_MPR
    Arduino_RingBuffer:UUtzinger_RingBuffer
    SavitzkyGolayFilter:UUtzinger_SavitzkyGolayFilter
    logger:UUtzinger_logger
    BLE_Serial_-_NUS:UUtzinger_BLESerial
    MAX30001:UUtzinger_MAX30001G
)

# Version of an installed library (library.properties), empty if there is none.
lib_version() { sed -n 's/^version=//p' "$1/library.properties" 2>/dev/null | tr -d '\r ' | head -n 1; }
# True if version $1 is $2 or newer and has the same major version.
version_ok() { [ -n "$1" ] && [ "${1%%.*}" = "${2%%.*}" ] && [ "$(printf '%s\n%s\n' "$2" "$1" | sort -V | head -n 1)" = "$2" ]; }

latest_stable_tag() {
    local refs tag
    refs="$(timeout 30 git ls-remote --refs --tags "$1")" || return 1
    # Sort by numeric version after stripping the optional v prefix, keeping the original tag.
    tag="$(printf '%s\n' "$refs" |
        sed -nE 's/^[[:xdigit:]]+[[:space:]]+refs\/tags\/(v?([0-9]+\.[0-9]+\.[0-9]+))$/\2 \1/p' |
        sort -k1,1V -k2,2 | tail -n 1 | cut -d ' ' -f2)"
    [ -n "$tag" ] || return 2
    printf '%s\n' "$tag"
}

n_new=0; n_ok=0; n_upd=0; n_skip=0; n_fail=0

install_fixed_commit() {
    local url="$1" name="$2" branch="$3" commit="$4" dir="$LIBDIR/$2"
    local installed origin changes staging
    if [ -d "$dir/.git" ]; then
        installed="$(git -C "$dir" rev-parse HEAD 2>/dev/null)"
        origin="$(git -C "$dir" remote get-url origin 2>/dev/null)"
        if changes="$(git -C "$dir" status --porcelain)" && [ -z "$changes" ] &&
           [ "$installed" = "$commit" ] && [ "${origin%.git}" = "$url" ]; then
            echo "[OK]       $name at patched commit $commit"
            n_ok=$((n_ok+1)); return
        fi
    fi
    if [ "$CHECK" -eq 1 ] || { [ -e "$dir" ] && [ "$FORCE" -eq 0 ]; }; then
        if [ -e "$dir" ]; then
            echo "[OUTDATED] $name needs $commit from $url. Use --force to back up and replace the current copy."
            n_fail=$((n_fail+1))
        else
            echo "[MISSING]  $name at patched commit $commit"
            n_new=$((n_new+1))
        fi
        return
    fi

    # Stage and verify the download before replacing anything. Keep backups outside Arduino's library search path.
    if ! staging="$(mktemp -d "$(dirname "$LIBDIR")/$name-XXXXXX")"; then
        n_fail=$((n_fail+1)); return
    fi
    if ! git clone --quiet --single-branch --branch "$branch" "$url" "$staging/candidate" ||
       ! git -C "$staging/candidate" checkout --quiet --detach "$commit" ||
       [ "$(git -C "$staging/candidate" rev-parse HEAD)" != "$commit" ]; then
        echo "[FAIL]     $name could not install pinned commit $commit"
        rm -rf -- "$staging"
        n_fail=$((n_fail+1)); return
    fi
    if [ -e "$dir" ] && ! mv -- "$dir" "$staging/previous"; then
        rm -rf -- "$staging"
        n_fail=$((n_fail+1)); return
    fi
    if ! mv -- "$staging/candidate" "$dir"; then
        if [ -e "$staging/previous" ]; then
            mv -- "$staging/previous" "$dir" || echo "[BACKUP]   Previous $name is at $staging/previous"
        fi
        n_fail=$((n_fail+1)); return
    fi
    if [ -e "$staging/previous" ]; then
        echo "[BACKUP]   Previous $name saved at $staging/previous"
        n_upd=$((n_upd+1))
    else
        rmdir -- "$staging"
        n_new=$((n_new+1))
    fi
    echo "[INSTALL]  $name at patched commit $commit"
}

if [ "$CHECK" -eq 0 ]; then
    mkdir -p "$LIBDIR" || { echo "Cannot create $LIBDIR" >&2; exit 1; }
fi
echo "Arduino libraries folder: $LIBDIR"
[ "$CHECK" -eq 1 ] && echo "(check only, no changes will be made)"
echo

if [ "$CHECK" -eq 0 ] && [ "$NIMBLE_ONLY" -eq 0 ]; then
    for pair in "${LEGACY[@]}"; do
        old="${pair%%:*}"; new="${pair##*:}"
        if [ -d "$LIBDIR/$old/.git" ] && [ ! -e "$LIBDIR/$new" ]; then
            echo "[RENAME]   $old -> $new"
            mv "$LIBDIR/$old" "$LIBDIR/$new"
        fi
    done
fi

for entry in "${REPOS[@]}"; do
    IFS='|' read -r url name tag branch commit <<< "$entry"
    [ -n "$name" ] || name="$(basename "$url")"
    if [ "$NIMBLE_ONLY" -eq 1 ] && [ "$name" != NimBLE-Arduino ]; then continue; fi
    if [ -n "$commit" ]; then
        if [ "$name" = NimBLE-Arduino ]; then
            if upstream_tag="$(latest_stable_tag https://github.com/h2zero/NimBLE-Arduino 2>/dev/null)"; then
                upstream_version="${upstream_tag#v}"
                if [ "$upstream_version" != "$tag" ] &&
                   [ "$(printf '%s\n%s\n' "$tag" "$upstream_version" | sort -V | tail -n 1)" = "$upstream_version" ]; then
                    echo "[NOTICE]   $name $upstream_tag is available upstream. Upgrade skipped until the installer pin is updated after ESP32-C5 testing (currently $tag)."
                fi
            else
                echo "[NOTICE]   $name could not check upstream releases. Using the configured $tag pin."
            fi
        fi
        install_fixed_commit "$url" "$name" "$branch" "$commit"
        continue
    fi
    dir="$LIBDIR/$name"
    latest_release=0
    tag_source=origin
    if [ "$tag" = latest-release ]; then
        latest_release=1
        tag_source="$url"
        if ! tag="$(latest_stable_tag "$url")"; then
            echo "[FAIL]     $name could not find a stable version tag at $url"; n_fail=$((n_fail+1)); continue
        fi
        echo "[RELEASE]  $name latest stable tag is $tag"
    fi
    ref="${tag:-$branch}"
    cl=(--depth 1); [ -n "$ref" ] && cl+=(--branch "$ref")

    # Pinned library: already installed at the tag or newer (this folder or an old folder name of the same library)?
    if [ -n "$tag" ]; then
        required_version=${tag#v}
        found=""
        for cand in "$name" $(for pair in "${LEGACY[@]}"; do [ "${pair##*:}" = "$name" ] && echo "${pair%%:*}"; done); do
            v="$(lib_version "$LIBDIR/$cand")"
            if [ "$latest_release" -eq 1 ]; then
                if [[ "$v" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] &&
                   [ "$(printf '%s\n%s\n' "$required_version" "$v" | sort -V | head -n 1)" = "$required_version" ]; then
                    found="$cand $v"; break
                fi
            elif version_ok "$v" "$required_version"; then
                found="$cand $v"; break
            fi
        done
        if [ -n "$found" ]; then
            echo "[OK]       $name is installed as $found"; n_ok=$((n_ok+1)); continue
        fi
    fi

    if [ ! -e "$dir" ]; then
        if [ "$CHECK" -eq 1 ]; then
            echo "[MISSING]  $name"; n_new=$((n_new+1)); continue
        fi
        echo "[INSTALL]  $name"
        if git clone --quiet "${cl[@]}" "$url" "$dir"; then n_new=$((n_new+1)); else echo "           clone failed"; n_fail=$((n_fail+1)); fi
        continue
    fi

    if [ ! -d "$dir/.git" ]; then
        if [ "$FORCE" -eq 1 ] && [ "$CHECK" -eq 0 ]; then
            echo "[REPLACE]  $name (not a git checkout, old copy moved to $name.bak)"
            rm -rf "$dir.bak"
            mv "$dir" "$dir.bak" || { n_fail=$((n_fail+1)); continue; }
            if git clone --quiet "${cl[@]}" "$url" "$dir"; then n_new=$((n_new+1)); else echo "           clone failed"; n_fail=$((n_fail+1)); fi
        else
            echo "[SKIP]     $name installed but not a git checkout (use --force to replace)"
            n_skip=$((n_skip+1))
        fi
        continue
    fi

    # These forks share an Arduino library with upstream. Migrate existing checkouts in place.
    case "$name" in
        SparkFun_BMP581_Arduino_Library)
            upstream_repo=sparkfun/SparkFun_BMP581_Arduino_Library ;;
        arduino-i2c-sfm3000)
            upstream_repo=Sensirion/arduino-i2c-sfm3000 ;;
        arduino-audio-driver)
            upstream_repo=pschatzmann/arduino-audio-driver ;;
        *) upstream_repo="" ;;
    esac
    migrate=0
    if [ -n "$upstream_repo" ]; then
        fork_repo="${url#https://github.com/}"
        installed_origin="$(git -C "$dir" config --get remote.origin.url 2>/dev/null)"
        case "${installed_origin%.git}" in
            "https://github.com/$upstream_repo"|"git@github.com:$upstream_repo"|"ssh://git@github.com/$upstream_repo")
                migrate=1
                if [ -z "$branch" ]; then
                    if ! changes="$(git -C "$dir" status --porcelain)" || [ -n "$changes" ] || [ "$(git -C "$dir" branch --show-current)" != main ]; then
                        echo "[SKIP]     $name needs a clean main branch to switch to the MediBrick fork"
                        n_skip=$((n_skip+1)); continue
                    fi
                    if [ "$CHECK" -eq 1 ]; then
                        echo "[OUTDATED] $name still uses $upstream_repo as origin. Run the installer to switch to the MediBrick fork."
                        n_upd=$((n_upd+1)); continue
                    fi
                    if ! fetch_with_retry "$name" -C "$dir" fetch --quiet "$url" refs/heads/main ||
                       ! fork_rev="$(git -C "$dir" rev-parse --verify 'FETCH_HEAD^{commit}')"; then
                        echo "[FAIL]     $name could not fetch the MediBrick fork"
                        n_fail=$((n_fail+1)); continue
                    fi
                    if ! git -C "$dir" merge-base --is-ancestor HEAD "$fork_rev"; then
                        echo "[SKIP]     $name cannot fast-forward to the MediBrick fork"
                        n_skip=$((n_skip+1)); continue
                    fi
                    echo "[UPDATE]   $name -> MediBrick fork"
                    if git -C "$dir" merge --quiet --ff-only "$fork_rev" &&
                       git -C "$dir" update-ref refs/remotes/origin/main "$fork_rev" &&
                       git -C "$dir" remote set-url origin "$url"; then
                        n_upd=$((n_upd+1))
                    else
                        echo "[FAIL]     $name could not switch to the MediBrick fork"
                        n_fail=$((n_fail+1))
                    fi
                    continue
                fi
                ;;
            "$url"|"git@github.com:$fork_repo"|"ssh://git@github.com/$fork_repo") ;;
            *) echo "[SKIP]     $name has a different origin. Expected $url"
               n_skip=$((n_skip+1)); continue ;;
        esac
    fi

    # Track an explicit branch when the required fix is awaiting an upstream merge.
    if [ -n "$branch" ]; then
        current="$(git -C "$dir" branch --show-current)"
        branch_ref="refs/heads/$branch"
        remote_ref="refs/remotes/origin/$branch"
        if [ "$CHECK" -eq 1 ]; then
            if ! remote_head="$(timeout 30 git -C "$dir" ls-remote --exit-code "$url" "$branch_ref")"; then
                echo "[FAIL]     $name could not check $branch"; n_fail=$((n_fail+1))
            elif [ "$migrate" -eq 0 ] && [ "$current" = "$branch" ] &&
                 [ "${remote_head%%[[:space:]]*}" = "$(git -C "$dir" rev-parse HEAD)" ]; then
                echo "[OK]       $name is current on $branch"; n_ok=$((n_ok+1))
            else
                echo "[OUTDATED] $name needs the MediBrick fork's $branch branch"; n_upd=$((n_upd+1))
            fi
            continue
        fi
        if { [ "$current" != main ] && [ "$current" != "$branch" ]; } ||
           ! changes="$(git -C "$dir" status --porcelain)" || [ -n "$changes" ]; then
            echo "[SKIP]     $name needs a clean main or $branch branch"; n_skip=$((n_skip+1)); continue
        fi
        if ! fetch_with_retry "$name" -C "$dir" fetch --quiet "$url" "$branch_ref" ||
           ! fork_rev="$(git -C "$dir" rev-parse --verify 'FETCH_HEAD^{commit}')"; then
            echo "[FAIL]     $name could not fetch $branch"; n_fail=$((n_fail+1)); continue
        fi
        if ! git -C "$dir" merge-base --is-ancestor HEAD "$fork_rev" ||
           { git -C "$dir" show-ref --verify --quiet "$branch_ref" &&
             ! git -C "$dir" merge-base --is-ancestor "$branch_ref" "$fork_rev"; }; then
            echo "[SKIP]     $name has local commits outside $branch"; n_skip=$((n_skip+1)); continue
        fi
        if [ "$migrate" -eq 0 ] && [ "$current" = "$branch" ] &&
           [ "$(git -C "$dir" rev-parse HEAD)" = "$fork_rev" ] &&
           [ "$(git -C "$dir" rev-parse --symbolic-full-name '@{u}' 2>/dev/null)" = "$remote_ref" ]; then
            echo "[OK]       $name is current on $branch"; n_ok=$((n_ok+1)); continue
        fi
        echo "[UPDATE]   $name -> MediBrick fork ($branch)"
        if { if git -C "$dir" show-ref --verify --quiet "$branch_ref"; then
                 git -C "$dir" switch --quiet "$branch"
             else
                 git -C "$dir" switch --quiet --no-track -c "$branch" "$fork_rev"
             fi } &&
           git -C "$dir" merge --quiet --ff-only "$fork_rev" &&
           { [ "$migrate" -eq 0 ] || git -C "$dir" remote set-url origin "$url"; } &&
           git -C "$dir" update-ref "$remote_ref" "$fork_rev" &&
           { [ "$(git -C "$dir" rev-parse --symbolic-full-name '@{u}' 2>/dev/null)" = "$remote_ref" ] ||
             { git -C "$dir" remote set-branches --add origin "$branch" &&
               git -C "$dir" branch --set-upstream-to="origin/$branch" >/dev/null; }; }; then
            n_upd=$((n_upd+1))
        else
            echo "[FAIL]     $name could not switch to $branch"; n_fail=$((n_fail+1))
        fi
        continue
    fi

    # Pinned library: must be at the tag's commit, whatever branch or release it was cloned from.
    if [ -n "$tag" ]; then
        if [ "$(git -C "$dir" rev-parse -q --verify "refs/tags/$tag^{commit}" 2>/dev/null)" = "$(git -C "$dir" rev-parse HEAD 2>/dev/null)" ]; then
            echo "[OK]       $name is at $tag"; n_ok=$((n_ok+1))
        elif [ "$CHECK" -eq 1 ]; then
            echo "[OUTDATED] $name is not at $tag"; n_upd=$((n_upd+1))
        elif ! changes="$(git -C "$dir" status --porcelain)" || [ -n "$changes" ]; then
            echo "[SKIP]     $name is not at $tag but has local changes or unreadable status"; n_skip=$((n_skip+1))
        elif [ "$latest_release" -eq 1 ] && ! git -C "$dir" symbolic-ref -q HEAD >/dev/null &&
             [ -z "$(git -C "$dir" tag --points-at HEAD)" ]; then
            echo "[SKIP]     $name has an untagged detached HEAD"; n_skip=$((n_skip+1))
        else
            echo "[UPDATE]   $name -> $tag"
            if fetch_with_retry "$name" -C "$dir" fetch --quiet --depth 1 "$tag_source" "refs/tags/$tag:refs/tags/$tag" &&
               git -C "$dir" checkout --quiet --detach "refs/tags/$tag" 2>/dev/null; then
                n_upd=$((n_upd+1))
            else
                echo "           update failed"; n_fail=$((n_fail+1))
            fi
        fi
        continue
    fi

    # Existing git checkout: compare with the remote's default branch.
    # Quick check first: ls-remote is cheap, a fetch of a large history can take minutes.
    remote_head="$(timeout 30 git -C "$dir" ls-remote origin HEAD 2>/dev/null | cut -f1)"
    if [ -n "$remote_head" ] && [ "$remote_head" = "$(git -C "$dir" rev-parse HEAD 2>/dev/null)" ]; then
        echo "[OK]       $name is current"; n_ok=$((n_ok+1)); continue
    fi
    if [ "$CHECK" -eq 1 ] && [ -n "$remote_head" ] && ! git -C "$dir" cat-file -e "$remote_head" 2>/dev/null; then
        echo "[OUTDATED] $name"; n_upd=$((n_upd+1)); continue
    fi
    echo "[FETCH]    $name (timeout ${FETCH_TIMEOUT}s per attempt)"
    if ! fetch_with_retry "$name" -C "$dir" fetch --quiet origin; then
        echo "[FAIL]     $name could not fetch from origin after 3 attempts; try: git -C \"$dir\" fetch"; n_fail=$((n_fail+1)); continue
    fi
    git -C "$dir" remote set-head origin --auto >/dev/null 2>&1
    upstream="$(git -C "$dir" rev-parse --verify --quiet '@{u}' 2>/dev/null || git -C "$dir" rev-parse --verify --quiet origin/HEAD 2>/dev/null)"
    local_rev="$(git -C "$dir" rev-parse HEAD 2>/dev/null)"

    if [ -z "$upstream" ] || [ -z "$local_rev" ]; then
        echo "[SKIP]     $name cannot determine remote revision"; n_skip=$((n_skip+1)); continue
    fi

    if [ "$local_rev" = "$upstream" ]; then
        echo "[OK]       $name is current"; n_ok=$((n_ok+1))
    elif git -C "$dir" merge-base --is-ancestor "$local_rev" "$upstream" 2>/dev/null; then
        if [ "$CHECK" -eq 1 ]; then
            echo "[OUTDATED] $name"; n_upd=$((n_upd+1))
        elif [ -n "$(git -C "$dir" status --porcelain)" ]; then
            echo "[SKIP]     $name is outdated but has local changes"; n_skip=$((n_skip+1))
        else
            echo "[UPDATE]   $name"
            if git -C "$dir" merge --quiet --ff-only "$upstream"; then n_upd=$((n_upd+1)); else echo "           update failed"; n_fail=$((n_fail+1)); fi
        fi
    else
        echo "[SKIP]     $name has local commits not in remote (diverged)"; n_skip=$((n_skip+1))
    fi
done

if [ "$NIMBLE_ONLY" -eq 0 ]; then
    for pair in "${LEGACY[@]}"; do
        old="${pair%%:*}"; new="${pair##*:}"
        if [ -e "$LIBDIR/$old" ] && [ -e "$LIBDIR/$new" ]; then
            echo "[DUPLICATE] $old duplicates $new, remove one of them (Arduino finds both)"
            n_skip=$((n_skip+1))
        fi
    done
fi

echo
echo "Installed/missing: $n_new  Current: $n_ok  Updated/outdated: $n_upd  Skipped: $n_skip  Failed: $n_fail"
echo
[ "$n_fail" -eq 0 ]
