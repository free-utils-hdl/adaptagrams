#!/usr/bin/env bash

# Runs the disabled tests of a build (the DISABLED_ tests, which ctest lists
# as "Disabled" and doesn't run) and checks that each one still fails for the
# reason it documents: a disabled test waits for the fix of a known bug, so a
# test that passes means the bug may be fixed, while a test that still fails
# for a different reason no longer guards its bug.  Then check the issue the
# test names, and enable or fix the test.
#
# Usage:
#   tools/run-disabled-tests.sh [options] BUILD_DIR
#   tools/run-disabled-tests.sh --update [options] BUILD_DIR
#
#   BUILD_DIR  A build configured with -DBUILD_TESTING=ON and built.
#
# The tests are those ctest registers as disabled, run with the command ctest
# would use (gtest_discover_tests adds --gtest_also_run_disabled_tests to it),
# each in its own process: a test that crashes doesn't stop the others.
#
# Each test is reported as:
#   FAIL       it fails, as expected;
#   CRASH      it was killed by a signal (segfault, failed assertion);
#   SANITIZER  a sanitizer reported an error (use after free, leak);
#   TIMEOUT    it ran longer than its time limit;
#   PASS       it passes: the bug it waits for may be fixed;
#   ERROR(N)   it couldn't be run, or exited with another status N.
#
# Besides the status, the failure's signature is compared with the expected
# signatures in cola/libavoid/tests/disabled-tests.txt: the source file and
# failing expression of gtest assertions, the function and condition of a
# failed assertion, or the sanitizer error kind and function (without line
# numbers, addresses or scene values, which change on unrelated edits).
# A test whose status or signature differs from the expected file is reported
# with both signatures and makes the script fail.  A disabled test missing
# from the file (or an expected line for a test no longer disabled) also
# fails until the file is updated with --update.  Signatures depend on the
# build configuration: write the file from a Debug sanitizer build
# (ADAPTAGRAMS_SANITIZE=ON, AVOID_PROFILE=ON), as CI does.
#
# Options:
#   -C CONFIG  The configuration, for multi-config generators (as ctest -C).
#   -j N       Run N tests at once (default: the number of CPUs).
#   -l DIR     Keep the output of each test in DIR/<test name>.log.
#   -t SEC     Time limit of a test without a TIMEOUT property (default 1500,
#              as ctest's).
#   --update   Write the current signatures to the expected signatures file
#              instead of checking them (e.g. after a test is added, renamed,
#              enabled or its failure output changed on purpose).
#
# Exit status: 0 if every disabled test still fails with its expected
# signature, 1 if a test passes or a signature differs, 2 if one couldn't be
# run or on another error.
# Needs ctest, jq, python3 and GNU timeout.

set -euo pipefail

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
expected_file="$script_dir/../cola/libavoid/tests/disabled-tests.txt"
signature_tool="$script_dir/disabled-test-signature.py"

usage() { sed -n '2,/^$/s/^# \\{0,1\\}//p' "$0" >&2; exit 2; }

update=0
args=()
for arg in "$@"; do
    if [ "$arg" = "--update" ]; then
        update=1
    else
        args+=("$arg")
    fi
done
set -- "${args[@]}"

config=()
jobs=$(nproc 2>/dev/null || echo 2)
logdir=
default_timeout=1500
while getopts "C:j:l:t:h" opt; do
    case $opt in
        C) config=(-C "$OPTARG") ;;
        j) jobs=$OPTARG ;;
        l) logdir=$OPTARG ;;
        t) default_timeout=$OPTARG ;;
        *) usage ;;
    esac
done
shift $((OPTIND - 1))
[ $# -eq 1 ] || usage
build=$1
[ -f "$build/CTestTestfile.cmake" ] || {
    echo "$build is not a build with tests (no CTestTestfile.cmake)" >&2
    exit 2
}

if [ -n "$logdir" ]; then
    mkdir -p "$logdir"
else
    logdir=$(mktemp -d)
    trap 'rm -rf "$logdir"' EXIT
fi

# One line per disabled test, its fields separated by the unit separator
# (\x1f): name, working directory, time limit, environment (';'-separated, as
# ctest stores it), command (a JSON array). Not tabs: read merges adjacent
# whitespace separators, so an empty field would shift the next ones.
sep=$'\x1f'
tests=$(cd "$build" && ctest "${config[@]}" --show-only=json-v1 | jq -r '
    .tests[]
    | (.properties // [] | map({(.name): .value}) | add // {}) as $p
    | select($p.DISABLED == true)
    | [.name, ($p.WORKING_DIRECTORY // ""), ($p.TIMEOUT // 0 | tostring),
       ($p.ENVIRONMENT // [] | join(";")), (.command | tojson)]
    | join("\u001f")')

if [ -z "$tests" ]; then
    echo "No disabled tests in $build."
    if [ "$update" = 1 ]; then
        cat > "$expected_file" <<'EOF'
# Signatures of disabled GoogleTest tests (used by tools/run-disabled-tests.sh).
# Generated from a Debug sanitizer build (ADAPTAGRAMS_SANITIZE=ON,
# AVOID_PROFILE=ON) with: tools/run-disabled-tests.sh --update BUILD_DIR
# Format (tab-separated): test name<TAB>status<TAB>signature
EOF
        echo "Wrote empty $expected_file."
    fi
    exit 0
fi

# Runs one test and prints "<status>\t<name>\t<signature>".
run_one() {
    local name=$1 wd=$2 limit=$3 envs=$4 command=$5
    local log="$logdir/${name//\//_}.log"
    local -a cmd env_args=()
    mapfile -t cmd < <(jq -r '.[]' <<<"$command")
    [ "$limit" = 0 ] && limit=$default_timeout
    if [ -n "$envs" ]; then
        IFS=';' read -ra env_args <<<"$envs"
    fi
    local rc=0
    # The outer redirection hides the shell's own report of a crash
    # ("Segmentation fault"): the table reports it.
    { (cd "${wd:-$build}" &&
        env "${env_args[@]}" timeout "$limit" "${cmd[@]}") >"$log" 2>&1; } \
        2>/dev/null || rc=$?
    local status
    if [ $rc -eq 0 ]; then
        status=PASS
    elif [ $rc -eq 124 ]; then
        status=TIMEOUT
    elif grep -qE '^(==[0-9]+==ERROR: [A-Za-z]+Sanitizer|.*: runtime error: )' "$log"; then
        status=SANITIZER
    elif [ $rc -gt 128 ]; then
        status=CRASH
    elif [ $rc -eq 1 ]; then
        # The exit status of a gtest test that fails.
        status=FAIL
    else
        status="ERROR($rc)"
    fi
    local signal=
    if [ "$status" = CRASH ]; then
        signal=$((rc - 128))
    fi
    local signature
    signature=$(python3 "$signature_tool" "$status" "$log" "$signal" 2>/dev/null || true)
    # Signatures are stored on one tab-separated line.
    signature=${signature//$'\t'/ }
    signature=${signature//$'\n'/ }
    printf '%s\t%s\t%s\n' "$status" "$name" "$signature"
}

results=$(
    while IFS=$sep read -r name wd limit envs command; do
        while [ "$(jobs -rp | wc -l)" -ge "$jobs" ]; do wait -n; done
        run_one "$name" "$wd" "$limit" "$envs" "$command" &
    done <<<"$tests"
    wait
)
results=$(sort -t$'\t' -k2 <<<"$results")

printf '%-10s %s\n' STATUS TEST
while IFS=$'\t' read -r status name signature; do
    printf '%-10s %s\n' "$status" "$name"
done <<<"$results"

passed=$(awk -F'\t' '$1 == "PASS" {n++} END {print n + 0}' <<<"$results")
errors=$(awk -F'\t' '$1 ~ /^ERROR/ {n++} END {print n + 0}' <<<"$results")
total=$(wc -l <<<"$results")

if [ "$update" = 1 ]; then
    {
        echo "# Signatures of disabled GoogleTest tests (used by tools/run-disabled-tests.sh)."
        echo "# Generated from a Debug sanitizer build (ADAPTAGRAMS_SANITIZE=ON,"
        echo "# AVOID_PROFILE=ON) with: tools/run-disabled-tests.sh --update BUILD_DIR"
        echo "# Format (tab-separated): test name<TAB>status<TAB>signature"
        while IFS=$'\t' read -r status name signature; do
            printf '%s\t%s\t%s\n' "$name" "$status" "$signature"
        done <<<"$results"
    } > "$expected_file"
    echo
    echo "Wrote $total disabled test signatures to $expected_file."
    exit 0
fi

if [ ! -f "$expected_file" ]; then
    echo "Missing expected signatures file: $expected_file" >&2
    echo "Create it from a Debug sanitizer build with: $0 --update BUILD_DIR" >&2
    exit 2
fi

declare -A expected_status expected_signature
while IFS=$'\t' read -r name status signature; do
    [ -z "${name:-}" ] && continue
    case "$name" in \#*) continue ;; esac
    expected_status["$name"]=$status
    expected_signature["$name"]=${signature:-}
done < "$expected_file"

declare -A seen=()
mismatches=0
while IFS=$'\t' read -r status name signature; do
    seen["$name"]=1
    if [ -z "${expected_status[$name]+present}" ]; then
        echo
        echo "$name: no expected signature in $expected_file (run with --update)."
        mismatches=$((mismatches + 1))
        continue
    fi
    if [ "$status" != "${expected_status[$name]}" ] || \
            [ "$signature" != "${expected_signature[$name]:-}" ]; then
        echo
        echo "$name: failure changed."
        echo "  expected: ${expected_status[$name]} ${expected_signature[$name]:-}"
        echo "  actual:   $status $signature"
        mismatches=$((mismatches + 1))
    fi
done <<<"$results"
while IFS=$'\t' read -r name status signature; do
    [ -z "${name:-}" ] && continue
    case "$name" in \#*) continue ;; esac
    if [ -z "${seen[$name]+present}" ]; then
        echo
        echo "$name: listed in $expected_file but not a disabled test now (run with --update)."
        mismatches=$((mismatches + 1))
    fi
done < "$expected_file"

echo
if [ "$passed" -gt 0 ]; then
    echo "$passed of $total disabled tests pass: the bugs they wait for may"
    echo "be fixed. Check their issues and enable the tests."
fi
if [ "$errors" -gt 0 ]; then
    echo "$errors of $total disabled tests couldn't be run (ERROR); see"
    echo "their output with -l."
    exit 2
fi
if [ "$mismatches" -gt 0 ]; then
    echo "$mismatches failure signature(s) differ from $expected_file."
    exit 1
fi
[ "$passed" -eq 0 ] || exit 1
echo "All $total disabled tests still fail with their expected signatures."
