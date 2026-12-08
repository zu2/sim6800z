#!/bin/sh
set -eu

sim=$1
shift
fail_fast=false
if [ "${1-}" = --fail-fast ]; then
    fail_fast=true
    shift
fi

test_dir=$(dirname "$0")
if [ "$#" -eq 0 ]; then
    set -- "$test_dir"/*.bin
fi

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' 0

check_trace()
{
    if [ "$2" = insn ]; then
        "$sim" "$1" > "$tmp/actual.trace" || return 1
    else
        "$sim" --trace="$2" "$1" > "$tmp/actual.trace" || return 1
    fi
    diff -u "$3" "$tmp/actual.trace"
}

passed=0
failed=0
for rom do
    found=false
    for mode in insn phases events; do
        expected=${rom%.bin}.$mode.trace
        if [ ! -f "$expected" ]; then
            continue
        fi
        found=true

        if check_trace "$rom" "$mode" "$expected"; then
            passed=$((passed + 1))
            printf 'PASS %s\n' "${expected##*/}"
        else
            failed=$((failed + 1))
            printf 'FAIL %s\n' "${expected##*/}"
            if "$fail_fast"; then
                break 2
            fi
        fi
    done

    if ! "$found"; then
        failed=$((failed + 1))
        printf 'FAIL %s: no expected trace\n' "${rom##*/}"
        if "$fail_fast"; then
            break
        fi
    fi
done

printf '%s passed, %s failed\n' "$passed" "$failed"
test "$failed" -eq 0
