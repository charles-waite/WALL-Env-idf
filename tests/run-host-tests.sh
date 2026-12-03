#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
scratch="$(mktemp -d)"
trap 'rm -rf -- "${scratch:?}"' EXIT

for source in "${root}"/tests/*_test.cpp; do
  name="$(basename "${source}" .cpp)"
  "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -I "${root}/main" "${source}" -o "${scratch}/${name}"
  "${scratch}/${name}"
  echo "PASS ${name}"
done

cd "${root}"
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -p 'test_*.py'
