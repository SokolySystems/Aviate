#!/usr/bin/env bash
#
# Run TLC model checks against Aviate TLA+ specifications.
#
# Usage:
#   scripts/verify_tla.sh               # Verify FIXED models pass cleanly
#   scripts/verify_tla.sh --check-buggy # Also verify BUGGY baselines fail with counterexamples

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
TLA_DIR="$REPO_ROOT/formal/tla"

CHECK_BUGGY=0
for arg in "$@"; do
    case "$arg" in
        --check-buggy) CHECK_BUGGY=1 ;;
        -h|--help)
            sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *)
            echo "Unknown argument: $arg" >&2
            exit 2
            ;;
    esac
done

JAVA_BIN="${JAVA_BIN:-}"
if [[ -z "$JAVA_BIN" ]]; then
    if [[ -x "/opt/homebrew/opt/openjdk/bin/java" ]]; then
        JAVA_BIN="/opt/homebrew/opt/openjdk/bin/java"
    elif command -v java >/dev/null 2>&1 && java -version >/dev/null 2>&1; then
        JAVA_BIN="$(command -v java)"
    else
        echo "ERROR: No working Java runtime found. Install openjdk or set JAVA_BIN." >&2
        exit 1
    fi
fi

TLA2TOOLS_JAR="${TLA2TOOLS_JAR:-/tmp/tla/tla2tools.jar}"
if [[ ! -f "$TLA2TOOLS_JAR" ]]; then
    echo "ERROR: tla2tools.jar not found at $TLA2TOOLS_JAR (set TLA2TOOLS_JAR)." >&2
    exit 1
fi

SPECS=(
    "AviateKernelLifecycle"
    "AviateRuntimeIngress"
    "AviateSecurityGateway"
    "AviateBootloader"
)

WORK_META="$(mktemp -d /tmp/tlc-meta-XXXXXX)"
trap 'rm -rf "$WORK_META"' EXIT

run_tlc() {
    local spec="$1"
    local cfg="$2"
    local expect_fail="$3"
    local metadir="$WORK_META/${spec}_${cfg%.cfg}"
    mkdir -p "$metadir"

    set +e
    local out
    out="$("$JAVA_BIN" -XX:+UseParallelGC -cp "$TLA2TOOLS_JAR" tlc2.TLC \
        -workers auto \
        -metadir "$metadir" \
        -config "$TLA_DIR/$cfg" \
        "$TLA_DIR/${spec}.tla" 2>&1)"
    local rc=$?
    set -e

    if [[ "$expect_fail" -eq 0 ]]; then
        if [[ "$rc" -ne 0 ]] || ! echo "$out" | grep -q "Model checking completed. No error has been found."; then
            echo "FAIL: $spec ($cfg) did not pass clean model check (rc=$rc):" >&2
            echo "$out" >&2
            return 1
        fi
        local summary
        summary="$(echo "$out" | grep -E "states generated|Finished in" | tr '\n' ' ')"
        echo "PASS [FIXED]: $spec ($cfg) — $summary"
    else
        if [[ "$rc" -eq 0 ]]; then
            echo "FAIL: $spec ($cfg) unexpectedly passed without finding any BUGGY counterexample!" >&2
            echo "$out" >&2
            return 1
        fi
        local violated
        violated="$(echo "$out" | grep -E "Error: Invariant .* is violated\.|Error: Deadlock reached\." | head -n 1 || true)"
        if [[ -z "$violated" ]]; then
            echo "FAIL: $spec ($cfg) failed with unexpected TLC error rather than invariant/deadlock:" >&2
            echo "$out" >&2
            return 1
        fi
        echo "PASS [BUGGY counterexample confirmed]: $spec ($cfg) — $violated"
    fi
}

for spec in "${SPECS[@]}"; do
    run_tlc "$spec" "${spec}.cfg" 0
done

if [[ "$CHECK_BUGGY" -eq 1 ]]; then
    for spec in "${SPECS[@]}"; do
        run_tlc "$spec" "${spec}_Buggy.cfg" 1
    done
fi

echo "TLA+ verification: OK"
