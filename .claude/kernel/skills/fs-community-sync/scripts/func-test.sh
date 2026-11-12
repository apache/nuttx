#!/bin/bash
# Functional check of one revision: build sim:nsh with the given options and
# run an NSH script.  Used to compare upstream/master with a branch.
# Usage: [KEEP_OBJ=name.o] func-test.sh <rev> <outdir> <nsh-script> [CONFIG_X ...]
set -u

# Run from the upstream work dir holding nuttx/ and apps/, or set NX/APPS.
NX=$(realpath "${NX:-$PWD/nuttx}")
APPS=$(realpath "${APPS:-$PWD/apps}")
REV=$1
OUT=$(realpath -m "$2")
SCRIPT=$(realpath "$3")
shift 3

mkdir -p "$OUT"
cd "$NX"
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
  echo "ABORT: tracked changes in $NX"
  exit 1
fi

ORIG=$(git branch --show-current)
git switch -q --detach "$REV" || exit 1

make distclean > /dev/null 2>&1
./tools/configure.sh -l -a "$(realpath --relative-to="$NX" "$APPS")" ${BOARD:-sim:nsh} > "$OUT/configure.log" 2>&1
# Options: CONFIG_X (enable), CONFIG_X=123 (value), CONFIG_X=".str" (string)
for o in "$@"; do
  case "$o" in
    *=\"*\") v=${o#*=}; v=${v#\"}; v=${v%\"}
             kconfig-tweak --file .config --set-str "${o%%=*}" "$v" ;;
    *=n)     kconfig-tweak --file .config --disable "${o%%=*}" ;;
    *=*)     kconfig-tweak --file .config --set-val "${o%%=*}" "${o#*=}" ;;
    *)       kconfig-tweak --file .config --enable "$o" ;;
  esac
done
make olddefconfig > /dev/null 2>&1
for o in "$@"; do
  case "$o" in
    *=n) grep -q "^${o%%=*}=" .config && echo "WARNING: $o still set after olddefconfig" ;;
    *=*) grep -qxF "$o" .config || echo "WARNING: $o not set after olddefconfig" ;;
    *)   grep -q "^$o=y" .config || echo "WARNING: $o not enabled after olddefconfig" ;;
  esac
done
cp .config "$OUT/config"

make -j"$(nproc)" > "$OUT/make.log" 2>&1
rc=$?
echo "rev $(git log -1 --format='%h %s') build rc=$rc"

if [ $rc -eq 0 ]; then
  if [ -n "${KEEP_OBJ:-}" ]; then
    cp "$(find . -name "$KEEP_OBJ" | head -1)" "$OUT/"
  fi
  timeout 120 ${SIM_PREFIX:-} ./nuttx < "$SCRIPT" 2>&1 | head -c 4000000 |
    sed 's/\x1b\[[0-9;]*[A-Za-z]//g' | grep -av '^\s*$' > "$OUT/run.log"
  echo "run rc=${PIPESTATUS[0]} log=$OUT/run.log"
fi

make distclean > /dev/null 2>&1
git switch -q "$ORIG"
