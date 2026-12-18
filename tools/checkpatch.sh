#!/usr/bin/env bash
# tools/checkpatch.sh
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.
# The ASF licenses this file to you under the Apache License, Version 2.0
# (the "License"); you may not use this file except in compliance with
# the License.  You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#

TOOLDIR=$(dirname $0)

case "$OSTYPE" in
  *bsd*) MAKECMD=gmake;;
  *) MAKECMD=make;;
esac

check=check_patch
fail=0
range=0
spell=0
encoding=0
message=0
breaking_change=0
cmake_parity=1

# CMake
cmake_warning_once=0

# Python
black_warning_once=0
flake8_warning_once=0
isort_warning_once=0

cvt2utf_warning_once=0
codespell_config_file_location_was_shown_once=0
spdx_warning_once=0

# links
COMMIT_URL="https://github.com/apache/nuttx/blob/master/CONTRIBUTING.md"

usage() {
  echo "USAGE: ${0} [options] [list|-]"
  echo ""
  echo "Options:"
  echo "-h"
  echo "-c spell check with codespell (install with: pip install codespell)"
  echo "-u encoding check with cvt2utf (install with: pip install cvt2utf)"
  echo "-r range check only (coupled with -p or -g)"
  echo "-p <patch file names> (default)"
  echo "-m Check commit message (coupled with -g)"
  echo "-b Enforce breaking change format when checking commit message (requires -m -g; use when PR has breaking change label)"
  echo "-k Check Make/CMake build parity (enabled by default with -g)"
  echo "-K Disable Make/CMake build parity check"
  echo "-g <commit list>"
  echo "  Use --stdin as the only argument with -m -g to read commit message from stdin (message-only check, no patch/diff)."
  echo "  Use --stdin with -p to read patch content from stdin."
  echo "-f <file list>"
  echo "-x format supported files (only .py, requires: pip install black)"
  echo "Each C, C++, make, script, and similar source file is also checked"
  echo "for SPDX-License-Identifier and the license in clear text."
  echo "-  read standard input mainly used by git pre-commit hook as below:"
  echo "   git diff --cached | ./tools/checkpatch.sh -"
  echo "Where a <commit list> is any syntax supported by git for specifying git revision, see GITREVISIONS(7)"
  echo "Where a <patch file names> is a space separated list of patch file names or wildcard. or *.patch"

  exit $@
}

is_rust_file() {
  file_ext=${@##*.}
  file_ext_r=${file_ext/R/r}
  file_ext_rs=${file_ext_r/S/s}

  if [ "$file_ext_rs" == "rs" ]; then
    echo 1
  else
    echo 0
  fi
}

is_python_file() {
  if [[ ${@##*.} == 'py' ]]; then
    echo 1
  else
    echo 0
  fi
}

is_cmake_file() {
  file_name=$(basename $@)
  if [ "$file_name" == "CMakeLists.txt" ] || [[ "$file_name" =~ \.cmake$ ]]; then
    echo 1
  else
    echo 0
  fi
}

format_file() {
  if [ "$(is_python_file $@)" == "1" ]; then
    if command -v black >/dev/null; then
      echo "Auto-formatting Python file with black: $@"
      setupcfg="${TOOLDIR}/../.github/linters/setup.cfg"
      isort --settings-path "${setupcfg}" "$@"
      black $@
    else
      echo "$@: error: black not found. Please install with: pip install black"
      fail=1
    fi
  else
    # TODO: extend for other file types in the future
    echo "$@: error: format files type not implemented"
    fail=1
  fi
}

check_file() {
  if [ -x $@ ]; then
    case $@ in
    *.bat | *.sh | *.py)
      ;;
    *)
      echo "$@: error: execute permissions detected!"
      fail=1
      ;;
    esac
  fi

  if [ "$(is_python_file $@)" == "1" ]; then
    setupcfg="${TOOLDIR}/../.github/linters/setup.cfg"
    if ! command -v black &> /dev/null; then
      if [ $black_warning_once == 0 ]; then
        echo -e "\nblack not found, run following command to install:"
        echo "  $ pip install black"
        black_warning_once=1
      fi
      fail=1
    elif ! black --check $@ 2>&1; then
      if [ $black_warning_once == 0 ]; then
        echo -e "\nblack check failed, run following command to update the style:"
        echo -e "  $ black <src>\n"
        black_warning_once=1
      fi
      fail=1
    fi
    if ! command -v flake8 &> /dev/null; then
      if [ $flake8_warning_once == 0 ]; then
        echo -e "\nflake8 not found, run following command to install:"
        echo "  $ pip install flake8"
        flake8_warning_once=1
      fi
      fail=1
    elif ! flake8 --config "${setupcfg}" "$@" 2>&1; then
      if [ $flake8_warning_once == 0 ]; then
        echo -e "\nflake8 check failed !!!"
        flake8_warning_once=1
      fi
      fail=1
    fi
    if ! command -v isort &> /dev/null; then
      if [ $isort_warning_once == 0 ]; then
        echo -e "\nisort not found, run following command to install:"
        echo "  $ pip install isort"
        isort_warning_once=1
      fi
      fail=1
    elif ! isort --diff --check-only --settings-path "${setupcfg}" "$@" 2>&1; then
      if [ $isort_warning_once == 0 ]; then
        isort --settings-path "${setupcfg}" "$@"
        isort_warning_once=1
      fi
      fail=1
    fi
  elif [ "$(is_rust_file $@)" == "1" ]; then
    if ! command -v rustfmt &> /dev/null; then
      echo -e "\nrustfmt not found, run following command to install:"
      echo "  $ rustup component add rustfmt"
      fail=1
    elif ! rustfmt --edition 2021 --check $@ 2>&1; then
      fail=1
    fi
  elif [ "$(is_cmake_file $@)" == "1" ]; then
    if ! command -v cmake-format &> /dev/null; then
      if [ $cmake_warning_once == 0 ]; then
        echo -e "\ncmake-format not found, run following command to install:"
        echo "  $ pip install cmake-format"
        cmake_warning_once=1
      fi
      fail=1
    elif ! cmake-format --check $@ 2>&1; then
      if [ $cmake_warning_once == 0 ]; then
        echo -e "\ncmake-format check failed, run following command to update the style:"
        echo -e "  $ cmake-format <src> -o <dst>\n"
        cmake-format --check $@ 2>&1
        cmake_warning_once=1
      fi
      fail=1
    fi
  elif ! $TOOLDIR/nxstyle $@ 2>&1; then
    fail=1
  fi

  if [ $spell != 0 ]; then
    if ! command -v codespell &> /dev/null; then
      if [ $codespell_config_file_location_was_shown_once == 0 ]; then
        echo -e "\ncodespell not found, run following command to install:"
        echo "  $ pip install codespell"
        codespell_config_file_location_was_shown_once=1
      fi
      fail=1
    else
      if [ $codespell_config_file_location_was_shown_once != 1 ]; then
        # show the configuration file location just once during (not for each input file)
        codespell_args="-q 7"
        codespell_config_file_location_was_shown_once=1
      else
        codespell_args=""
      fi
      if ! codespell $codespell_args ${@: -1}; then
        fail=1
      fi
    fi
  fi

  if [ $encoding != 0 ]; then
    if ! command -v cvt2utf &> /dev/null; then
      if [ $cvt2utf_warning_once == 0 ]; then
        echo -e "\ncvt2utf not found, run following command to install:"
        echo "  $ pip install cvt2utf"
        cvt2utf_warning_once=1
      fi
      fail=1
    else
      md5="$(md5sum $@)"
      cvt2utf convert --nobak "$@" &> /dev/null
      if [ "$md5" != "$(md5sum $@)" ]; then
        if [ $cvt2utf_warning_once == 0 ]; then
            echo "$@: error: Non-UTF8 characters detected!"
            cvt2utf_warning_once=1
        fi
        fail=1
      fi
    fi
  fi

  if ! command -v python3 &> /dev/null; then
    if [ $spdx_warning_once == 0 ]; then
      echo -e "\npython3 not found, required for SPDX license check"
      spdx_warning_once=1
    fi
    fail=1
  elif ! python3 "$TOOLDIR/checkspdx.py" "${@: -1}"; then
    fail=1
  fi
}

check_ranges() {
  while read; do
    if [[ $REPLY =~ ^(\+\+\+\ (b/)?([^[:blank:]]+).*)$ ]]; then
      if [ "$ranges" != "" ]; then
        if [ $range != 0 ]; then
          check_file $ranges $path
        else
          check_file $path
        fi
      fi
      path=$(realpath "${BASH_REMATCH[3]}")
      ranges=""
    elif [[ $REPLY =~ @@\ -[0-9]+(,[0-9]+)?\ \+([0-9]+,[0-9]+)?\ @@.* ]]; then
      ranges+="-r ${BASH_REMATCH[2]} "
    fi
  done
  if [ "$ranges" != "" ]; then
    if [ $range != 0 ]; then
      check_file $ranges $path
    else
      check_file $path
    fi
  fi
}

check_patch() {
  if ! git apply --check $1; then
    fail=1
  else
    git apply $1
    diffs=`cat $1`
    check_ranges <<< "$diffs"
    if [ $cmake_parity != 0 ]; then
      files=$(git apply --numstat "$1" 2>/dev/null | awk '{print $3}')
      if [ -z "$files" ]; then
        files=$(sed -n 's|^+++ b/||p' "$1")
      fi
      check_cmake_parity_files "$files" 0 ""
    fi
    git apply -R $1
  fi
}

check_msg() {
  signedoffby_found=0
  num_lines=0
  # Commit subject line length limit (50/72 are common; NuttX uses 80)
  max_line_len=80
  min_num_lines=5
  breaking_change_found=0

  first=$(head -n1 <<< "$msg")

  # check for Merge line and remove from parsed string
  if [[ $first == *Merge* ]]; then
      msg="$(echo "$msg" | tail -n +2)"
      first=$(head -n1 <<< "$msg")
  fi

  while IFS= read -r REPLY; do
    if [[ $REPLY =~  ^Change-Id ]]; then
      echo "❌ Remove Gerrit Change-ID's before submitting upstream"
      fail=1
    fi

    if [[ $REPLY =~  ^VELAPLATO ]]; then
      echo "❌ Remove VELAPLATO before submitting upstream"
      fail=1
    fi

    if [[ $REPLY =~  ^[Ww][Ii][Pp]: ]]; then
      echo "❌ Remove WIP before submitting upstream"
      fail=1
    fi

    if [[ $REPLY =~  ^BREAKING\ CHANGE: ]]; then
      breaking_change_found=1
    fi

    if [[ $REPLY =~  ^Signed-off-by ]]; then
      if [ $breaking_change != 0 ] && [ $breaking_change_found == 0 ]; then
        echo "❌ BREAKING CHANGE: must appear in the commit body before Signed-off-by (see CONTRIBUTING.md 1.13)"
        fail=1
      fi
      signedoffby_found=1
    fi

    ((num_lines++))
  done <<< "$msg"

  if ! [[ $first =~  : ]]; then
    echo "❌ Commit subject missing colon (e.g. 'subsystem: msg')"
    fail=1
  fi

  if (( ${#first} > $max_line_len )); then
    echo "❌ Commit subject too long > $max_line_len"
    fail=1
  fi

  second=$(echo "$msg" | sed -n '2p')
  if [ $num_lines -ge 2 ] && ! [[ "$second" =~ ^[[:space:]]*$ ]]; then
    echo "❌ Commit subject must be followed by a blank line"
    fail=1
  fi

  if [ $breaking_change != 0 ]; then
    if [[ "${first:0:1}" != "!" ]]; then
      echo "❌ Breaking change commit subject must start with '!' (e.g. '!subsystem: description')"
      fail=1
    fi
    if [ $breaking_change_found == 0 ]; then
      echo "❌ Breaking change commit must contain 'BREAKING CHANGE:' in the body before Signed-off-by (see CONTRIBUTING.md 1.13)"
      fail=1
    fi
  fi

  if ! [ $signedoffby_found == 1 ]; then
    echo "❌ Missing Signed-off-by"
    fail=1
  fi

  if (( $num_lines < $min_num_lines && $signedoffby_found == 1 )); then
    echo "❌ Missing git commit message"
    fail=1
  fi
}

file_exists() {
  local target_file="$1"
  local target_commit="$2"

  if [ -n "$target_commit" ]; then
    git cat-file -e "${target_commit}:${target_file}" 2>/dev/null
  else
    [ -f "$target_file" ]
  fi
}

check_cmake_parity_files() {
  local files="$1"
  local bypass="$2"
  local commit="$3"

  if [ "$bypass" = "1" ]; then
    return 0
  fi

  for file in $files; do
    local fname
    fname=$(basename "$file")

    if [ "$fname" = "Makefile" ] || [ "$fname" = "Make.defs" ] || [[ "$fname" =~ \.mk$ ]]; then
      local dir
      dir=$(dirname "$file")
      if [ "$dir" = "." ] || [[ "$dir" =~ ^tools(/|$) ]] || [[ "$dir" =~ ^Documentation(/|$) ]]; then
        continue
      fi

      local cmake_file="$dir/CMakeLists.txt"
      if ! file_exists "$cmake_file" "$commit"; then
        local parent_dir
        parent_dir=$(dirname "$dir")
        # Board linker script selection may live in src/CMakeLists.txt.
        if [[ "$file" =~ ^boards/[^/]+/[^/]+/[^/]+/scripts/Make\.defs$ ]] &&
           echo "$files" | grep -Fqx -- "$parent_dir/src/CMakeLists.txt"; then
          continue
        fi

        local parent_cmake
        if [ "$parent_dir" = "." ]; then
          parent_cmake="CMakeLists.txt"
        else
          parent_cmake="$parent_dir/CMakeLists.txt"
        fi

        if file_exists "$parent_cmake" "$commit"; then
          cmake_file="$parent_cmake"
        fi
      fi

      # If the CMake file was also touched in this change (paired update/deletion), all good
      if echo "$files" | grep -Fqx -- "$cmake_file"; then
        continue
      fi

      if file_exists "$cmake_file" "$commit"; then
        echo "$file: error: Makefile modified but $cmake_file was not updated."
        echo "Please maintain build-system parity between Make and CMake."
        echo "If this is a Make-only change, include '[skip-cmake-parity]' in the commit message."
        fail=1
      else
        echo "$file: error: Makefile created/modified but no corresponding CMakeLists.txt exists."
        echo "Please add CMake build support for build-system parity."
        echo "If this is a Make-only change, include '[skip-cmake-parity]' in the commit message."
        fail=1
      fi
    fi
  done
}

check_cmake_parity_single_commit() {
  local commit="$1"
  local msg
  local bypass=0

  msg=$(git show -s --format=%B "$commit" 2>/dev/null)
  if echo "$msg" | grep -qiE '\[skip-cmake-check\]|\[skip-cmake-parity\]|ci:make-only'; then
    bypass=1
  fi

  local files
  files=$(git diff-tree --no-commit-id --name-only -r "$commit" 2>/dev/null)
  check_cmake_parity_files "$files" "$bypass" "$commit"
}

check_cmake_parity_commit() {
  local range="$1"

  if [[ $range =~ \.\.HEAD ]] || [[ $range =~ \.\. ]]; then
    for commit in $(git rev-list --no-merges $range); do
      check_cmake_parity_single_commit "$commit"
    done
  else
    check_cmake_parity_single_commit "$range"
  fi
}

check_commit() {
  if [ $message != 0 ]; then
    # check each commit format separately if this is a series of commits
    if [[ $1 =~  ..HEAD ]]; then
      for commit in $(git rev-list --no-merges $1); do
        msg=`git show -s --format=%B $commit`
        check_msg <<< "$msg"
      done
    else
      msg=`git show -s --format=%B $1`
      check_msg <<< "$msg"
    fi
  fi
  diffs=`git diff $1`
  check_ranges <<< "$diffs"
  if [ $cmake_parity != 0 ]; then
    check_cmake_parity_commit "$1"
  fi
}

$MAKECMD -C $TOOLDIR -f Makefile.host nxstyle 1>/dev/null

if [ -z "$1" ]; then
  usage
  exit 0
fi

while [ ! -z "$1" ]; do
  case "$1" in
  - )
    check_ranges
    ;;
  -c )
    spell=1
    ;;
  -u )
    encoding=1
    ;;
  -x )
    check=format_file
    ;;
  -f )
    check=check_file
    ;;
  -m )
    message=1
    ;;
  -b )
    breaking_change=1
    ;;
  -k )
    cmake_parity=1
    ;;
  -K )
    cmake_parity=0
    ;;
  -g )
    check=check_commit
    ;;
  -h )
    usage 0
    ;;
  --stdin )
    break
    ;;
  -p )
    check=check_patch
    ;;
  -r )
    range=1
    ;;
  -* )
    usage 1
    ;;
  * )
    break
    ;;
  esac
  shift
done

for arg in $@; do
  if [ "$arg" = "--stdin" ]; then
    case "$check" in
    check_commit)
      msg=$(cat)
      check_msg <<< "$msg"
      ;;
    check_patch)
      tmp=$(mktemp)
      trap "rm -f $tmp" EXIT
      cat > "$tmp"
      check_patch "$tmp"
      rm -f "$tmp"
      trap - EXIT
      ;;
    check_file|format_file)
      echo "❌ --stdin is only supported with -g (commit message) or -p (patch)"
      fail=1
      ;;
    esac
  else
    $check $arg
  fi
done

if [ $fail == 1 ]; then
    echo "Some checks failed. For contributing guidelines, see:"
    echo "  $COMMIT_URL"
else
    echo "✔️ All checks pass."
fi

exit $fail
