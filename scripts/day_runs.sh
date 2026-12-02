#!/bin/sh
# 24 simulated hours of botsim under the traffic rules, on another PC, started by hand
# (Linux, POSIX sh).
#
# Usage: day_runs.sh dry-run             check and show the plan; changes nothing
#        day_runs.sh start [N]           build, then run detached, N at a time (default 4)
#        day_runs.sh status              progress
#        day_runs.sh stop                stop all runs of this script
#
# Run it from a clean clone of botsim: scripts/day_runs.sh. Needs Rust 1.88 or later,
# git, setsid, nohup, nice, awk, sed, sha256sum. The build uses scripts/day_runs.Cargo.lock
# (botsim does not track Cargo.lock; this copy has the dependency versions of the
# measured build, sha256 starts a4b0dff21cc154b8). The clone is only read;
# everything else goes to ../botsim_day_runs, beside the clone (WORK=/path changes it).
#
# `start` builds in that folder (the first build needs the network), then goes on
# detached: the terminal can be closed. A finished run is not run again, so `start`
# can be used again after a stop or a reboot. A run that was cut off starts from its
# beginning. A sleeping PC does not compute.
#
# Each run is a copy of a scenario with duration = 86400.0 (24 hours), policy =
# "traffic", claim_horizon = 3 and the given seed; nothing else is changed. A run writes
# results/<name>.out (botsim's summary), <name>.err (errors and the real time) and
# <name>.time (seconds). No recordings.
set -eu

# The runs: scenario file, seed. Edit freely; empty lines and # lines are skipped.
RUNS='
m1.toml 1
m1_short.toml 1
m1_long.toml 1
m1.toml 2
m1_short.toml 2
m1_long.toml 2
warehouse4.toml 29
'
# The code the measurements of this step were made with. A clone with other code in
# crates/ is refused (the scripts folder may differ).
MEASURED_COMMIT=10b841c
LOW_MEMORY_MB=4096

here=$(cd "$(dirname "$0")" && pwd)
botsim=$(cd "$here/.." && pwd)
lock="$here/day_runs.Cargo.lock"
work=${WORK:-$botsim/../botsim_day_runs}
log="$work/log.txt"
bin="$work/target/release/botsim"

say() { echo "$(date '+%F %T') $*"; }
list() { printf '%s\n' "$RUNS" | awk 'NF && $1 !~ /^#/'; }
name() { echo "${1%.toml}_seed$2"; }

check_needs() {
    missing=0
    lack() { echo "missing: $*" >&2; missing=1; }
    for c in git cargo rustc setsid nohup nice awk sed sha256sum tar; do
        command -v "$c" > /dev/null 2>&1 || lack "the program $c"
    done
    [ -f "$lock" ] || lack "scripts/day_runs.Cargo.lock"
    if [ -f "$lock" ]; then
        case "$(sha256sum "$lock" | cut -c1-16)" in
            a4b0dff21cc154b8) ;;
            *) lack "scripts/day_runs.Cargo.lock unchanged (sha256 a4b0dff21cc154b8...)" ;;
        esac
    fi
    [ -f "$botsim/Cargo.toml" ] || lack "the botsim clone ($botsim)"
    if [ -e "$botsim/.git" ]; then
        [ -z "$(git -C "$botsim" status --short 2> /dev/null)" ] || lack "a clean botsim tree"
        if git -C "$botsim" cat-file -e "$MEASURED_COMMIT^{commit}" 2> /dev/null; then
            git -C "$botsim" diff --quiet "$MEASURED_COMMIT" HEAD -- crates scenarios Cargo.toml ||
                lack "the code of commit $MEASURED_COMMIT in crates/ and scenarios/ (this clone differs)"
        else
            lack "commit $MEASURED_COMMIT in this clone (git fetch)"
        fi
    fi
    while read -r scenario seed more; do
        [ -f "$botsim/scenarios/$scenario" ] || lack "scenarios/$scenario in botsim"
        case "$seed" in '' | *[!0-9]*) lack "a number as seed for $scenario" ;; esac
        [ -z "$more" ] || lack "two words only in the run: $scenario $seed $more"
    done << EOF
$(list)
EOF
    [ "$missing" -eq 0 ]
}

available_mb() { awk '/^MemAvailable/ {print int($2 / 1024)}' /proc/meminfo; }

# the copy of a scenario for one run: the lines duration, seed, policy, claim_horizon
make_copy() {
    scn="$work/scenarios"
    out="$scn/$(name "$1" "$2").toml"
    awk -v seed="$2" '
        /^seed[ \t]*=/ && !s { print "seed = " seed; s = 1; next }
        /^duration[ \t]*=/ && !d { print "duration = 86400.0"; d = 1; next }
        /^policy[ \t]*=/ && !p { print "policy = \"traffic\""; p = 1; next }
        /^claim_horizon[ \t]*=/ && !c { print "claim_horizon = 3"; c = 1; next }
        { print }
        END { if (!(s && d && p && c)) exit 3 }
    ' "$scn/$1" > "$out" || { echo "cannot make the copy for $1: a line is missing" >&2; return 1; }
}

one_run() {
    n=$(name "$1" "$2")
    start=$(date +%s)
    ( cd "$work/scenarios" && nice -n 19 "$bin" "$n.toml" ) > "$work/results/$n.out.part" 2> "$work/results/$n.err" &&
        mv "$work/results/$n.out.part" "$work/results/$n.out"
    status=$?
    echo $(( $(date +%s) - start )) > "$work/results/$n.time"
    return $status
}

worker() {
    n=$1
    cd "$here"
    echo $$ > "$work/pid"
    mkdir -p "$work/running" "$work/results"
    rm -f "$work/running"/*
    say "started: $n at a time, botsim $(git -C "$botsim" rev-parse --short HEAD 2> /dev/null || echo unknown), $(rustc --version), binary $(sha256sum "$bin" | cut -c1-16)"
    list | {
      while read -r scenario seed; do
        nm=$(name "$scenario" "$seed")
        if [ -f "$work/results/$nm.out" ]; then
            say "$nm: already finished"
            continue
        fi
        while [ "$(ls "$work/running" | wc -l)" -ge "$n" ]; do sleep 20; done
        if [ "$(available_mb)" -lt "$LOW_MEMORY_MB" ]; then
            while [ "$(ls "$work/running" | wc -l)" -ge 1 ]; do sleep 20; done
        fi
        make_copy "$scenario" "$seed" || continue
        : > "$work/running/$nm"
        (
            say "$nm: start"
            if one_run "$scenario" "$seed"; then say "$nm: done in $(cat "$work/results/$nm.time") s"
            else say "$nm: FAILED, see results/$nm.err"; fi
            rm -f "$work/running/$nm"
        ) >> "$log" 2>&1 &
      done
      wait
    }
    say "all runs finished"
}

cmd=${1:-}
case "$cmd" in
    dry-run)
        check_needs || exit 1
        echo "botsim: $botsim"
        echo "work folder: $work"
        echo "runs (24 simulated hours, traffic rules, claim_horizon 3):"
        list | while read -r s d; do echo "  $(name "$s" "$d")"; done
        echo "memory available: $(available_mb) MB; nothing was changed"
        ;;
    start)
        check_needs || exit 1
        n=${2:-4}
        case "$n" in '' | *[!0-9]* | 0) echo "N must be a number above 0" >&2; exit 2 ;; esac
        mkdir -p "$work" "$work/scenarios"
        cp -R "$botsim/scenarios/." "$work/scenarios/"
        cp "$lock" "$work/Cargo.lock.used"
        if [ ! -x "$bin" ]; then
            say "building (outside the clone; copy of the sources in $work/src)"
            rm -rf "$work/src"
            mkdir -p "$work/src"
            git -C "$botsim" archive HEAD | tar -x -C "$work/src"
            cp "$lock" "$work/src/Cargo.lock"
            ( cd "$work/src" && CARGO_TARGET_DIR="$work/target" cargo build --release --locked -p botsim ) ||
                { echo "the build failed" >&2; exit 1; }
        fi
        [ -x "$bin" ] || { echo "no program at $bin" >&2; exit 1; }
        say "go on detached; log: $log"
        setsid nohup sh "$here/$(basename "$0")" worker "$n" >> "$log" 2>&1 < /dev/null &
        echo "started; look with: $0 status"
        ;;
    worker)
        worker "${2:-4}"
        ;;
    status)
        [ -d "$work" ] || { echo "nothing started"; exit 0; }
        echo "finished: $(ls "$work/results" 2> /dev/null | grep -c '\.out$') of $(list | wc -l)"
        echo "running: $(ls "$work/running" 2> /dev/null | tr '\n' ' ')"
        tail -n 12 "$log" 2> /dev/null
        ;;
    stop)
        [ -f "$work/pid" ] || { echo "nothing to stop"; exit 0; }
        group=$(cat "$work/pid")
        case "$group" in '' | 0 | 1 | *[!0-9]*) echo "bad pid file" >&2; exit 1 ;; esac
        pkill -g "$group" || true
        rm -f "$work/running"/*
        say "stopped" >> "$log"
        ;;
    *)
        echo "usage: $0 dry-run | start [N] | status | stop" >&2
        exit 2
        ;;
esac
