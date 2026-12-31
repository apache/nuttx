#!/usr/bin/env bash
# tools/refresh.sh
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.  The
# ASF licenses this file to you under the Apache License, Version 2.0 (the
# "License"); you may not use this file except in compliance with the
# License.  You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations
# under the License.
#

WD=$(cd "$(dirname "$0")" && pwd) || exit 1
CWD=`pwd`

USAGE="USAGE: $0 [options] (<board>:<config>|<path/to/config/folder>)+"
ADVICE="Try '$0 --help' for more information"

unset CONFIGS
diff=0
debug=n
defaults=n
prompt=y
nocopy=n
cmake=n
jobs=1

while [ ! -z "$1" ]; do
  case $1 in
  --debug )
    debug=y
    ;;
  --silent )
    defaults=y
    prompt=n
    ;;
  --prompt )
    prompt=y
    ;;
  --defaults )
    defaults=y
    ;;
  --nocopy )
    nocopy=y
    ;;
  --cmake )
    cmake=y
    ;;
  --jobs )
    if ! [[ $2 =~ ^[1-9][0-9]*$ ]] || ! [ "$2" -ge 1 ] 2>/dev/null; then
      echo "ERROR: --jobs needs a positive integer" >&2
      exit 1
    fi
    jobs=$2
    shift
    ;;
  --help )
    echo "$0 is a tool for refreshing board configurations"
    echo ""
    echo "$USAGE"
    echo ""
    echo "Where [options] include:"
    echo "  --debug"
    echo "     Enable script debug"
    echo "  --silent"
    echo "     Update board configuration without interaction.  Implies --defaults."
    echo "     Assumes no prompt for save.  Use --silent --prompt to prompt before saving."
    echo "  --prompt"
    echo "     Prompt before updating and overwriting the defconfig file.  Default is to"
    echo "     prompt unless --silent"
    echo "  --defaults"
    echo "     Do not prompt for new default selections; accept all recommended default values"
    echo "  --nocopy"
    echo "     Do not copy defconfig from nuttx/boards/<board>/configs to nuttx/.config"
    echo "  --cmake"
    echo "     Use CMake refresh target instead of make refresh to refresh the defconfig"
    echo "  --jobs N"
    echo "     Refresh up to N CMake configurations at once (default: 1)"
    echo "  --help"
    echo "     Show this help message and exit"
    echo "  <board>"
    echo "     The board directory under nuttx/boards/arch/chip/"
    echo "  <config>"
    echo "     The board configuration directory under nuttx/boards/arch/chip/<board>/configs"
    echo "  <archname>"
    echo "     The architecture directory under nuttx/boards/"
    echo "  <chipname>"
    echo "     The chip family directory under nuttx/boards/<arch>/"
    echo "  <path/to/config/folder>"
    echo "     Relative or absolute path to the configuration subdirectory"
    echo ""
    echo "  Note1: all configurations are refreshed if <board>:<config> is replaced with \"all\" keyword" 
    echo "  Note2: all configurations of arch XYZ are refreshed if \"arch:<namearch>\" is passed"
    echo "  Note3: all configurations of chip XYZ are refreshed if \"chip:<chipname>\" is passed"
    echo "  Note4: all configurations of board XYZ are refreshed if \"board:<boardname>\" is passed"
    exit 0
    ;;
  * )
    CONFIGS=( "$@" )
    break
    ;;
  esac
  shift
done

# Where are we

MYNAME=$(basename "$0")

cd "$WD" || exit 1
if [ -x ./${MYNAME} ] ; then
  cd .. || { echo "ERROR: cd .. failed" ; exit 1 ; }
fi

if [ ! -x tools/${MYNAME} ] ; then
  echo "ERROR:  This file must be executed from the top-level NuttX directory: $PWD"
  exit 1
fi

# Get the board configuration

if [ -z "${CONFIGS}" ]; then
  echo "ERROR: No configuration provided"
  echo $USAGE
  echo $ADVICE
  exit 1
fi

if [ "X${CONFIGS}" == "Xall" ]; then
  echo "Normalizing all boards!"
  CONFIGS=(`find boards -name defconfig | cut -d'/' -f4,6`)
else
  if [[ "X${CONFIGS}" == "Xarch:"* ]]; then
    IFS=: read -r atype archname <<< "${CONFIGS}"
    ARCH=$archname
    echo "Normalizing all boards in arch: ${ARCH} !"
    CONFIGS=(`find boards/${ARCH} -name defconfig | cut -d'/' -f4,6`)
  else
    if [[ "X${CONFIGS}" == "Xchip:"* ]]; then
      IFS=: read -r atype chipname <<< "${CONFIGS}"
      CHIP=$chipname
      echo "Normalizing all boards in chip: ${CHIP} !"
      CONFIGS=(`find boards/*/${CHIP} -name defconfig | cut -d'/' -f4,6`)
    else
      if [[ "X${CONFIGS}" == "Xboard:"* ]]; then
        IFS=: read -r atype boardname <<< "${CONFIGS}"
        BOARD=$boardname
        echo "Normalizing all configs in board: ${BOARD} !"
	# ATTENTION: It assumes we don't have a board with same name in other arch or chip
        CONFIGS=(`find boards/*/*/${boardname} -name defconfig | cut -d'/' -f4,6`)
      fi
    fi
  fi
fi

save_config()
{
  if diff "$1" "$2"; then
    return 0
  elif [ "$?" -ne 1 ]; then
    exit 1
  fi

  diff=1

  if [ "$prompt" = y ]; then
    read -p "Save the new configuration (y/N)?" -n 1 -r
    echo
    [[ $REPLY =~ ^[Yy]$ ]] || return 0
  fi

  echo "Saving the new configuration file"
  if [ "$cmake" = y ]; then
    # TMPDIR may be on another filesystem.  Rename next to the destination.
    pending=$(mktemp "$1.XXXXXXXX") || exit 1
    cp "$2" "$pending" && chmod 644 "$pending" && mv "$pending" "$1" || exit 1
    pending=
  else
    mv "$2" "$1" && chmod 644 "$1" || exit 1
  fi
}

# CMake jobs only write to private build directories.  Compare and publish
# the results in input order, keeping prompts in the parent shell.

cleanup()
{
  # Let CMake reap Ninja and its children before removing their directories.
  trap '' HUP INT TERM
  wait
  if [ -n "$pending" ]; then
    rm -f -- "$pending"
  fi
  rm -rf -- "$workdir"
}

refresh_batch()
{
  local phase j dir failed

  for phase in configure build; do
    for j in "${!configs[@]}"; do
      dir="$workdir/$j"
      if [ "$phase" = configure ]; then
        cmake -B "$dir" -DBOARD_CONFIG="${configs[$j]}" -GNinja >"$dir.log" 2>&1 &
      else
        cmake --build "$dir" -t refreshsilent >>"$dir.log" 2>&1 &
      fi
      pids[$j]=$!
    done

    failed=n
    for j in "${!configs[@]}"; do
      if ! wait "${pids[$j]}"; then
        cat "$workdir/$j.log" >&2
        echo "Error: CMake $phase failed for ${configs[$j]}" >&2
        failed=y
      fi
      unset 'pids[j]'
    done

    [ "$failed" = n ] || exit 1
  done

  for j in "${!configs[@]}"; do
    cat "$workdir/$j.log"
    save_config "${targets[$j]}" "$workdir/$j/defconfig"
    rm -rf -- "$workdir/$j"
  done

  configs=()
  targets=()
}

configs=()
targets=()
pids=()
pending=
if [ "$cmake" = y ]; then
  workdir=$(mktemp -d "${TMPDIR:-/tmp}/nuttx-refresh.XXXXXXXX") || exit 1
  trap cleanup EXIT
  trap 'exit 1' HUP INT TERM
elif [ "$jobs" != 1 ]; then
  echo "ERROR: --jobs requires --cmake" >&2
  exit 1
fi

for i in ${!CONFIGS[@]}; do
  echo "  [$((${i} + 1))/${#CONFIGS[@]}] Normalize ${CONFIGS[$i]}"

  # Set up the environment

  config=${CONFIGS[$i]}
  if [ -d "$config" ] || [ -d "$CWD/$config" ]; then
    if [ ! -d "$config" ]; then
      config="$CWD/$config"
    fi
    config=$(cd "$config" && pwd -P) || exit 1
    CONFIGSUBDIR=${config##*/}
    BOARDDIR=${config%/*/*}
  else
    case "$config" in
      *:*) BOARDSUBDIR=${config%%:*}; CONFIGSUBDIR=${config#*:} ;;
      */*) BOARDSUBDIR=${config%%/*}; CONFIGSUBDIR=${config#*/} ;;
      *) echo "ERROR: Malformed configuration: $config" >&2; exit 1 ;;
    esac

    matches=(boards/*/*/"$BOARDSUBDIR")
    if [ "${#matches[@]}" -gt 1 ]; then
      echo "ERROR: Ambiguous board: $BOARDSUBDIR" >&2
      exit 1
    fi
    BOARDDIR=${matches[0]}
  fi

  SCRIPTSDIR=$BOARDDIR/scripts
  MAKEDEFS1=$SCRIPTSDIR/Make.defs

  CONFIGDIR=$BOARDDIR/configs/$CONFIGSUBDIR
  DEFCONFIG=$CONFIGDIR/defconfig
  MAKEDEFS2=$CONFIGDIR/Make.defs

  SCRIPTSDIR2=$BOARDDIR/../common/scripts
  MAKEDEFS3=$SCRIPTSDIR2/Make.defs

  # Check the board configuration directory

  if [ ! -d "$BOARDDIR" ]; then
    echo "No board directory found at $BOARDDIR"
    exit 1
  fi

  if [ ! -d "$CONFIGDIR" ]; then
    echo "No configuration directory found at $CONFIGDIR"
    exit 1
  fi

  if [ ! -r "$DEFCONFIG" ]; then
    echo "No readable defconfig file at $DEFCONFIG"
    exit 1
  fi

  # skip refresh if defconfig contains `#include`
  if grep -q "#include" "$DEFCONFIG"; then
    echo "Note: skipping refresh for debug defconfig."
    continue
  fi

  # do CMake refresh check
  if [ "$cmake" = y ]; then
    DEFCONFIG=$(cd "$CONFIGDIR" && pwd -P)/defconfig || exit 1
    for target in "${targets[@]}"; do
      if [ "$target" = "$DEFCONFIG" ]; then
        continue 2
      fi
    done

    configs+=("$config")
    targets+=("$DEFCONFIG")
    if [ "${#configs[@]}" -eq "$jobs" ]; then
      refresh_batch
    fi
    continue
  else

    if [ -r $MAKEDEFS2 ]; then
      MAKEDEFS=$MAKEDEFS2
    else
      if [ -r $MAKEDEFS1 ]; then
        MAKEDEFS=$MAKEDEFS1
      else
        if [ -r $MAKEDEFS3 ]; then
          MAKEDEFS=$MAKEDEFS3
        else
          echo "No readable Make.defs file at $MAKEDEFS1 or $MAKEDEFS2 or $MAKEDEFS3"
          exit 1
        fi
      fi
    fi

    # Copy the .config and Make.defs to the toplevel directory

    rm -f SAVEconfig
    rm -f SAVEMake.defs

    if [ "X${nocopy}" != "Xy" ]; then
      if [ -e .config ]; then
        mv .config SAVEconfig || \
          { echo "ERROR: Failed to move .config to SAVEconfig"; exit 1; }
      fi

      cp -a $DEFCONFIG .config || \
        { echo "ERROR: Failed to copy $DEFCONFIG to .config"; exit 1; }

      if [ -e Make.defs ]; then
        mv Make.defs SAVEMake.defs || \
          { echo "ERROR: Failed to move Make.defs to SAVEMake.defs"; exit 1; }
      fi

      cp -a $MAKEDEFS Make.defs || \
        { echo "ERROR: Failed to copy $MAKEDEFS to Make.defs"; exit 1; }

      # Then run oldconfig or oldefconfig

      if [ "X${defaults}" == "Xy" ]; then
        if [ "X${debug}" == "Xy" ]; then
          make olddefconfig V=1
        else
          make olddefconfig 1>/dev/null
        fi
      else
        if [ "X${debug}" == "Xy" ]; then
          make oldconfig V=1
        else
          make oldconfig
        fi
      fi
    fi

    # Run savedefconfig to create the new defconfig file

    if [ "X${debug}" == "Xy" ]; then
      make savedefconfig V=1
    else
      make savedefconfig 1>/dev/null
    fi
  fi

  save_config "$DEFCONFIG" defconfig

  # Restore any previous .config and Make.defs files

  if [ -e SAVEMake.defs ]; then
    mv SAVEMake.defs Make.defs || \
      { echo "ERROR: Failed to move SAVEMake.defs to Make.defs"; exit 1; }
  fi

  if [ -e SAVEconfig ]; then
    mv SAVEconfig .config || \
      { echo "ERROR: Failed to move SAVEconfig to .config"; exit 1; }

    if [ "X${debug}" == "Xy" ]; then
      ./tools/sethost.sh V=1
    else
      ./tools/sethost.sh 1>/dev/null
    fi
  fi
done

if [ "${#configs[@]}" -gt 0 ]; then
  refresh_batch
fi

exit $diff
