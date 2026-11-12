#!/bin/bash
# Pre-upload gate for one fs upstream branch.
# Usage: [TARGET=apps] test-pr.sh <branch> <outdir> [CONFIG_X ...]
# Run from the upstream work dir holding nuttx/ and apps/, or set NX/APPS.
# <branch> lives in nuttx/ (default) or in apps/ with TARGET=apps.
# Runs checkpatch on code and commit messages, a sim:nsh make build with the
# given options, ostest and a CMake build.  <outdir>/summary.txt records the
# tested head commit and ends with "RESULT: PASS" only if every step passed.
set -u

NX=$(realpath "${NX:-$PWD/nuttx}")
APPS=$(realpath "${APPS:-$PWD/apps}")
TARGET=${TARGET:-nuttx}
BR=$1
OUT=$(realpath -m "$2")
shift 2
OPTS="$*"

mkdir -p "$OUT"
S=$OUT/summary.txt
: > "$S"
log() { echo "$*" | tee -a "$S"; }

# Options: CONFIG_X (enable), CONFIG_X=123 (value), CONFIG_X=".str" (string)
apply_opts() {
  for o in $OPTS; do
    case "$o" in
      *=\"*\") v=${o#*=}; v=${v#\"}; v=${v%\"}
               kconfig-tweak --file "$1" --set-str "${o%%=*}" "$v" ;;
      *=*)     kconfig-tweak --file "$1" --set-val "${o%%=*}" "${o#*=}" ;;
      *)       kconfig-tweak --file "$1" --enable "$o" ;;
    esac
  done
}
check_opts() {
  for o in $OPTS; do
    case "$o" in
      *=*) grep -qxF "$o" "$1" || { log "WARNING: $o not set in $1"; optbad=1; } ;;
      *)   grep -q "^$o=y" "$1" || { log "WARNING: $o not enabled in $1"; optbad=1; } ;;
    esac
  done
}

case "$TARGET" in
  nuttx) R=$NX; REMOTE=upstream ;;
  apps)  R=$APPS; REMOTE=origin ;;
  *)     echo "TARGET must be nuttx or apps"; exit 1 ;;
esac

for d in "$NX" "$APPS"; do
  if [ -n "$(git -C "$d" status --porcelain --untracked-files=no)" ]; then
    log "ABORT: tracked changes in $d"
    exit 1
  fi
done

git -C "$NX" fetch -q upstream master
git -C "$APPS" fetch -q origin master
if [ "$TARGET" = nuttx ]; then
  git -C "$NX" switch -q "$BR" || { log "ABORT: no branch $BR in $NX"; exit 1; }
  git -C "$APPS" checkout -q --detach origin/master
else
  git -C "$APPS" switch -q "$BR" || { log "ABORT: no branch $BR in $APPS"; exit 1; }
  git -C "$NX" checkout -q --detach upstream/master
fi

BASE=$(git -C "$R" merge-base "$REMOTE/master" HEAD)
optbad=0

log "target   : $TARGET"
log "branch   : $BR"
log "head     : $(git -C "$R" rev-parse HEAD)"
log "subject  : $(git -C "$R" log -1 --format=%s)"
log "commits  : $(git -C "$R" rev-list --count "$BASE..HEAD")"
log "base     : $(git -C "$R" rev-parse --short=10 "$BASE") (merge-base with $REMOTE/master)"
log "behind   : $(git -C "$R" rev-list --count "HEAD..$REMOTE/master") commits of $REMOTE/master"
log "nuttx    : $(git -C "$NX" rev-parse --short=10 HEAD)"
log "apps     : $(git -C "$APPS" rev-parse --short=10 HEAD)"
log "options  : ${OPTS:-none}"
log "host     : $(uname -sm), $(gcc --version | head -1)"

# -m also checks each commit message: subject, description, Signed-off-by,
# no Change-Id / internal ticket ids.
(cd "$R" && "$NX/tools/checkpatch.sh" -m -g "$BASE..HEAD") > "$OUT/checkpatch.log" 2>&1
rc_cp=$?
log "checkpatch: rc=$rc_cp"

# Whoever pushes adds their own sign-off to every commit.
ME=$(git -C "$R" config user.email)
log "signer   : $(git -C "$R" config user.name) <${ME:-unset}>"
nsob=0
for c in $(git -C "$R" rev-list "$BASE..HEAD"); do
  git -C "$R" show -s --format=%B "$c" | grep '^Signed-off-by: ' |
    grep -qiF "<$ME>" || nsob=$((nsob + 1))
done
[ -n "$ME" ] || nsob=-1
log "commits missing your Signed-off-by: $nsob"

cd "$NX"
make distclean > /dev/null 2>&1
# A CMake build unpacks libmetal/open-amp into the source tree and
# distclean leaves them, so make would re-apply patches and fail.
git clean -fdXq openamp/libmetal openamp/open-amp
./tools/configure.sh -l -a "$(realpath --relative-to="$NX" "$APPS")" sim:nsh > "$OUT/configure.log" 2>&1
apply_opts .config
make olddefconfig > /dev/null 2>&1
check_opts .config
cp .config "$OUT/make.config"
make -j"$(nproc)" > "$OUT/make.log" 2>&1
rc_make=$?
log "make build: rc=$rc_make"
nwarn=$(git -C "$R" diff --name-only "$BASE..HEAD" -- '*.c' '*.h' |
  xargs -r -I{} sh -c "sed 's/\x1b\[[0-9;]*[A-Za-z]/\n/g' '$OUT/make.log' | grep -c '{}.*warning'" |
  awk '{s+=$1} END {print s+0}')
log "warnings in changed files: $nwarn"

ostest="not run"
if [ $rc_make -eq 0 ]; then
  printf 'ostest\npoweroff\n' | timeout 600 ./nuttx > "$OUT/ostest.log" 2>&1
  ostest=$(sed 's/\x1b\[[0-9;]*[A-Za-z]//g' "$OUT/ostest.log" |
           grep -ao 'Exiting with status [0-9-]*' | tail -1)
fi
log "ostest: ${ostest:-no exit status}"

# CMake refuses to configure while make artifacts remain in the source tree.
make distclean > /dev/null 2>&1

B=$OUT/cmake-build
rm -rf "$B"
rc_cmake=1
cmake -S . -B "$B" -G Ninja -DBOARD_CONFIG=sim:nsh -DNUTTX_APPS_DIR="$APPS" > "$OUT/cmake-config.log" 2>&1
if [ -f "$B/.config" ]; then
  apply_opts "$B/.config"
  (env KCONFIG_CONFIG="$B/.config" APPSDIR="$APPS" DRIVERS_PLATFORM_DIR=dummy \
       APPSBINDIR="$B/apps" BINDIR="$B" EXTERNALDIR=dummy olddefconfig Kconfig) > /dev/null 2>&1
  check_opts "$B/.config"
  # Re-run configure so CMake picks up the tweaked options.
  cmake "$B" >> "$OUT/cmake-config.log" 2>&1
  log "cmake reconfigure: rc=$?"
  rm -f "$B/include/nuttx/config.h"
  cmake --build "$B" -j"$(nproc)" > "$OUT/cmake-build.log" 2>&1
  rc_cmake=$?
else
  log "cmake configure: no .config, see cmake-config.log"
fi
log "cmake build: rc=$rc_cmake"
[ -n "${KEEP_CMAKE:-}" ] || rm -rf "$B"

make distclean > /dev/null 2>&1
left=$(( $(git -C "$NX" status --porcelain --untracked-files=no | wc -l) +
         $(git -C "$APPS" status --porcelain --untracked-files=no | wc -l) ))
log "worktree tracked changes after: $left"

if [ $rc_cp -eq 0 ] && [ $nsob -eq 0 ] && [ $rc_make -eq 0 ] && [ "$nwarn" -eq 0 ] &&
   [ "$ostest" = "Exiting with status 0" ] && [ $rc_cmake -eq 0 ] &&
   [ $optbad -eq 0 ] && [ "$left" -eq 0 ]; then
  log "RESULT: PASS"
else
  log "RESULT: FAIL"
  exit 1
fi
