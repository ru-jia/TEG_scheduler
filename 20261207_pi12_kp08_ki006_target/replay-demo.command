#!/bin/zsh
set -eu
cd -- "$(dirname -- "$0")"
exec /usr/bin/python3 preview.py --open --runs ../20261207_pi12_kp08_ki006/runs
