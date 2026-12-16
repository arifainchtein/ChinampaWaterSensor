#!/bin/bash
# Keeps Version.h's FIRMWARE_VERSION equal to the number the factory gives the NEXT export.
# ProjectWallLabelMaker numbers a release "last GitHub release + 1" and commits it here as "Release v<N>"; this runs
# after every commit (.git/hooks/post-commit calls it) and, when the commit is a release, writes N + 1 into Version.h,
# so the next "Export compiled binary" carries the release number GetFirmware will then answer.
# Run by hand with a number to set it:  tools/next_version.sh 6
cd "$(dirname "$0")/.." || exit 0
if [ -n "$1" ]; then next="$1"
else
  n=$(git log -1 --format=%s | sed -n 's/^Release v\([0-9][0-9]*\)$/\1/p')
  [ -z "$n" ] && exit 0
  next=$((n + 1))
fi
cat > Version.h <<H
// Written by tools/next_version.sh (git post-commit hook): the factory release number of the next export.
// Do not edit by hand - run tools/next_version.sh <n> if it ever needs setting.
#pragma once
#define FIRMWARE_VERSION $next
H
echo "Version.h: FIRMWARE_VERSION $next"
