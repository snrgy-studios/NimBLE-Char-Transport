#!/usr/bin/env bash
# Host-side tests for the framework-independent parts of the library: the
# command ring buffer's index arithmetic and the /get_chunk_data bounds logic.
# Both compile the real headers from src/ against the shims in shim/ — no target
# hardware, no Arduino, no NimBLE.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
src="$here/../../src"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT

CXX="${CXX:-g++}"
flags=(-std=gnu++11 -Wall -Wextra -Wshadow -Werror -g
       -fsanitize=address,undefined -fno-omit-frame-pointer
       -I"$here" -I"$here/shim" -I"$src")

status=0
for test in "$here"/test_*.cpp; do
  name="$(basename "$test" .cpp)"
  "$CXX" "${flags[@]}" -o "$out/$name" "$test"
  "$out/$name" || status=1
done

if [ "$status" -eq 0 ]; then
  echo "OK"
else
  echo "FAILURES"
fi
exit "$status"
