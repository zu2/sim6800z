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
    set -- "$test_dir"/*.s19
fi

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' 0

mkfifo "$tmp/pipe"

check_trace()
{
    case $2 in
        default|level[1-4])
            status=0
            if [ "$2" = default ]; then
                (
                    rom=$1
                    set --
                    case ${rom##*/} in
                        *-pia-stop.s19) set -- --memio --pia-base=0x80 --cpu-clock=6000 ;;
                        *-no-memio.s19) set -- --no-memio ;;
                    esac
                    if [ -f "${rom%.s19}.stdin" ]; then
                        exec < "${rom%.s19}.stdin"
                    fi
                    "$sim" "$@" "$rom"
                ) > "$tmp/stdout" 2> "$tmp/stderr" || status=$?
            else
                "$sim" --level="${2#level}" "$1" > "$tmp/stdout" 2> "$tmp/stderr" || status=$?
            fi
            { echo "$status"; cat "$tmp/stderr"; } > "$tmp/actual.trace"
            ;;
        *)
            lines=$(wc -l < "$3")
            limit=$((lines + 10))
            if [ -f "${1%.s19}.stdin" ]; then
                "$sim" --memio --acia-base=0x8000 --cpu-clock=750000 --acia-clock=750000 \
                    --level=4 --trace="$2" "$1" < "${1%.s19}.stdin" > "$tmp/stdout" 2> "$tmp/pipe" &
            else
                cpu=
                level=4
                case ${1##*/} in
                    *-mb8861-*.s19) cpu=--cpu=mb8861; level=1 ;;
                esac
                "$sim" ${cpu:+"$cpu"} --level="$level" --trace="$2" "$1" > "$tmp/stdout" 2> "$tmp/pipe" &
            fi
            pid=$!
            head -n "$limit" < "$tmp/pipe" > "$tmp/output"
            if [ "$(wc -l < "$tmp/output")" -eq "$limit" ]; then
                kill "$pid" 2>/dev/null || :
                wait "$pid" 2>/dev/null || :
            elif ! wait "$pid"; then
                cat "$tmp/output" >&2
                return 1
            fi
            head -n "$lines" "$tmp/output" > "$tmp/actual.trace"
            ;;
    esac
    if [ -f "${1%.s19}.stdout" ]; then
        cmp "${1%.s19}.stdout" "$tmp/stdout" || return 1
    elif [ -s "$tmp/stdout" ]; then
        cat "$tmp/stdout" >&2
        return 1
    fi
    diff -u "$3" "$tmp/actual.trace"
}

passed=0
failed=0
for rom do
    found=false
    for mode in insn phases events default level1 level2 level3 level4; do
        expected=${rom%.s19}.$mode.trace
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
