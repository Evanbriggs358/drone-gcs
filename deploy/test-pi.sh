#!/bin/bash
# Run every test on the Pi, in four parts at once, and keep the evidence if Python
# itself crashes. Results of a part that fails are kept in ~/crash-logs.
#
#   bash deploy/test-pi.sh
#
# Never touches the serial port or the flight controller.
set -u
cd "$(dirname "$0")/.."
KEEP=${CRASH_LOGS:-$HOME/crash-logs}
WORK=$(mktemp -d /dev/shm/drone-tests.XXXXXX)
export TMPDIR=$WORK
export PYTHONFAULTHANDLER=1   # still active while Python shuts down, unlike pytest's own
ulimit -c unlimited           # keep the memory of a crashed process, for gdb

mapfile -t FILES < <(ls -S tests/test_*.py)
part() {
    local n=$1 files=() i code
    for i in "${!FILES[@]}"; do [ $((i % 4)) = "$n" ] && files+=("${FILES[$i]}"); done
    .venv/bin/python -m pytest -p no:cacheprovider --basetemp="$WORK/t$n" "${files[@]}" \
        > "$WORK/part$n.txt" 2>&1
    code=$?
    echo "part $n: exit $code, $(grep -E '[0-9]+ (passed|failed)' "$WORK/part$n.txt" | tail -1)"
    [ $code = 0 ] && return 0
    mkdir -p "$KEEP"
    { echo "exit $code"; echo "files: ${files[*]}"; git log --oneline -1; .venv/bin/python -VV
      cat "$WORK/part$n.txt"; } > "$KEEP/tests-$STAMP-part$n.txt"
    return 1
}
STAMP=$(date +%Y-%m-%d_%H%M%S)
pids=(); bad=0
for n in 0 1 2 3; do part $n & pids+=($!); done
for p in "${pids[@]}"; do wait "$p" || bad=1; done
for core in core core.*; do
    [ -f "$core" ] && mkdir -p "$KEEP" && mv "$core" "$KEEP/$STAMP-$core"
done
rm -rf "$WORK"
[ $bad = 0 ] && echo "All passed" || echo "Details kept in $KEEP"
exit $bad
