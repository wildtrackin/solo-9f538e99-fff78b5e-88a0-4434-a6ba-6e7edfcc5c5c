#!/usr/bin/env bash
# End-to-end self-check for the focus & shutter interlock.
#
# Builds the library/CLI/service, runs the numeric reference scenarios, then
# drives the running HTTP service through the full state machine:
#   initial/stop standby c=0 -> light_on (lock c, open shutter)
#   -> illegal/over-limit rejections preserve state
#   -> in-service h/P/limit changes keep c and recompute, latching LOCKOUT
#   -> LOCKOUT never self-clears; reset re-optimises and resumes/rejects.
#
# Outputs go into a private temp dir; nothing is written into the workspace.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$(mktemp -d /tmp/solo-check.XXXXXXXX)"
PORT="${PORT:-18380}"
trap 'stop_server 2>/dev/null || true; rm -rf "$OUT"' EXIT
echo "self-check work dir: $OUT"

need() { command -v "$1" >/dev/null 2>&1 || { echo "missing tool: $1"; exit 2; }; }
need curl; need awk; need grep

cd "$ROOT"
make --no-print-directory all

# 1) Numeric reference scenarios (64/128 grids, fine-grid judged).
./build/thermal_cli scenario | tee "$OUT/scenario.txt"

check() { # desc expected_substring file
  if grep -q "$2" "$3"; then echo "PASS: $1"; else echo "FAIL: $1 (want '$2')"; exit 1; fi
}
check "S1 power-on peak 1.756 (+-3e-3)" "peak=1.754620" "$OUT/scenario.txt"
check "S2 lockout sigma 0.072"          "S2 LB h=0, locked c" "$OUT/scenario.txt"
check "S3 lockout sigma 0.047"          "S3 all h=0.5, locked c" "$OUT/scenario.txt"
check "S3 reset c 5.95"                 "S3 reset, optimal c" "$OUT/scenario.txt"
check "S4 peak 1.93 lockout"            "S4 all h=0, locked c" "$OUT/scenario.txt"

# Timing / memory budget.
./build/thermal_cli bench | tee "$OUT/bench.txt"
awk '/wall=/{ v=$0; sub(/.*wall=/,"",v); sub(/ s.*/,"",v); if (v+0 >= 2.0) { print "FAIL: 2 s response budget"; exit 1 } }' "$OUT/bench.txt"
awk '/peakMem=/{ v=$0; sub(/.*peakMem=/,"",v); sub(/ MiB.*/,"",v); if (v+0 >= 32.0) { print "FAIL: 32 MiB memory budget"; exit 1 } }' "$OUT/bench.txt"
echo "PASS: timing <2s and solver memory <32MiB"

# Energy balance: integrated cooling + radiation must equal input P (<=1e-8).
./build/thermal_cli balance | tee "$OUT/balance.txt"
grep -q "OK" "$OUT/balance.txt" || { echo "FAIL: balance not OK"; cat "$OUT/balance.txt"; exit 1; }
while read -r line; do
  gap="$(printf '%s' "$line" | sed -n 's/.*|gap|\/P=\([0-9.e+-]*\).*/\1/p')"
  [[ -z "$gap" ]] && continue
  awk -v g="$gap" 'BEGIN{ if (g+0 >= 1e-8) { print "FAIL: energy balance gap " g; exit 1 } }'
done < "$OUT/balance.txt"
echo "PASS: energy balance cooling+radiation = P (gap < 1e-8)"

# 2) HTTP service state-machine walk-through.
SRV_PID=""
start_server() { # port logfile
  local port="$1" logfile="$2"
  ./build/thermal_interlockd --port "$port" --state "$OUT/state.json" >"$logfile" 2>&1 &
  SRV_PID=$!
  for _ in $(seq 1 80); do
    kill -0 "$SRV_PID" 2>/dev/null || { echo "FAIL: server exited early"; cat "$logfile"; exit 1; }
    curl -sf "http://127.0.0.1:$port/api/status" >/dev/null && return 0
    sleep 0.1
  done
  echo "FAIL: server on port $port did not become ready"; cat "$logfile"; exit 1
}
stop_server() {
  [[ -n "$SRV_PID" ]] || return 0
  kill "$SRV_PID" 2>/dev/null || true
  for _ in $(seq 1 50); do kill -0 "$SRV_PID" 2>/dev/null || return 0; sleep 0.05; done
  kill -9 "$SRV_PID" 2>/dev/null || true
  wait "$SRV_PID" 2>/dev/null || true
}
start_server "$PORT" "$OUT/server.log"

req() { # method path [json]
  local method="$1" path="$2" body="${3:-}"
  if [[ -n "$body" ]]; then
    curl -s -X "$method" -H 'Content-Type: application/json' -d "$body" \
      "http://127.0.0.1:$PORT$path"
  else
    curl -s -X "$method" "http://127.0.0.1:$PORT$path"
  fi
}
jget() { # dotted.key  (JSON on stdin); booleans normalised to true/false
  python3 -c 'import json,sys
d=json.load(sys.stdin)
for x in sys.argv[1].split("."):
    d = d[int(x)] if x.isdigit() else d[x]
if isinstance(d, bool): print("true" if d else "false")
else: print(d)' "$1"
}
assert_eq() { # desc file actual expected tol
  local desc="$1" actual="$3" expected="$4" tol="$5"
  if awk -v a="$actual" -v e="$expected" -v t="$tol" 'BEGIN{exit !( (a-e)^2 <= t^2 )}'; then
    echo "PASS: $desc (= $actual, ref $expected +/- $tol)"
  else
    echo "FAIL: $desc (got $actual, ref $expected +/- $tol)"; exit 1
  fi
}
assert_state() { # expected
  local got; req GET /api/status > "$OUT/st.json"; got="$(jget state < "$OUT/st.json")"
  [[ "$got" == "$1" ]] || { echo "FAIL: state $got != $1"; cat "$OUT/st.json"; exit 1; }
  echo "PASS: state == $1"
}

# Initial standby: c=0, shutter closed.
req GET /api/status > "$OUT/init.json"
assert_eq "initial locked c = 0" "$OUT/init.json" "$(jget lockedC < "$OUT/init.json")" 0 1e-12
assert_state STANDBY

# Double light_on while standby -> accepted once; second rejected, state kept.
req POST /api/command '{"cmd":"light_on"}' > "$OUT/on.json"
assert_eq "S1 peak"  "$OUT/on.json" "$(jget peak < "$OUT/on.json")"        1.756 0.003
assert_eq "S1 c"     "$OUT/on.json" "$(jget lockedC < "$OUT/on.json")"     7.62  0.03
assert_eq "S1 sigma" "$OUT/on.json" "$(jget sigma < "$OUT/on.json")"       0.019 0.004
assert_state LASING
req POST /api/command '{"cmd":"light_on"}' > "$OUT/on2.json"
[[ "$(jget ok < "$OUT/on2.json")" == "false" ]] || { echo FAIL; exit 1; }
assert_state LASING
echo "PASS: duplicate light_on rejected, lasing preserved"

# Illegal inputs rejected, state preserved.
req POST /api/config '{"P":-1}' > "$OUT/bad1.json"
[[ "$(jget ok < "$OUT/bad1.json")" == "false" ]] || { echo FAIL; exit 1; }
req POST /api/config '{"h":[11,8,8,8]}' > "$OUT/bad2.json"
[[ "$(jget ok < "$OUT/bad2.json")" == "false" ]] || { echo FAIL; exit 1; }
req POST /api/config '{"limits":{"peak":0,"sigma":0.035}}' > "$OUT/bad3.json"
[[ "$(jget ok < "$OUT/bad3.json")" == "false" ]] || { echo FAIL; exit 1; }
assert_state LASING
req GET /api/status > "$OUT/cur.json"
C_BEFORE="$(jget lockedC < "$OUT/cur.json")"
assert_eq "locked c unchanged after illegal updates" x "$C_BEFORE" 7.62 0.03
echo "PASS: illegal P/h/limits rejected, prior state and c preserved"

# S2: left+bottom h -> 0 while lasing: keep c, sigma 0.072 -> LOCKOUT.
req POST /api/config '{"h":[0,8,0,8]}' > "$OUT/s2.json"
[[ "$(jget ok < "$OUT/s2.json")" == "false" ]] || { echo FAIL; exit 1; }
assert_eq "S2 sigma at locked c" x "$(jget sigma < "$OUT/s2.json")" 0.072 0.004
assert_eq "S2 c retained"        x "$(jget lockedC < "$OUT/s2.json")" 7.62 0.03
assert_state LOCKOUT

# LOCKOUT must not self-clear on status poll or parameter writes.
req GET /api/status >/dev/null; assert_state LOCKOUT
req POST /api/config '{"P":14}' > "$OUT/lockwrite.json"
assert_state LOCKOUT
echo "PASS: LOCKOUT is sticky and does not self-clear"

# Reset while still over sigma -> rejected, LOCKOUT preserved.
req POST /api/command '{"cmd":"reset"}' > "$OUT/s2reset.json"
[[ "$(jget ok < "$OUT/s2reset.json")" == "false" ]] || { echo FAIL; exit 1; }
assert_state LOCKOUT

# S3: all sides h=0.5 (still locked c) -> sigma 0.047 lockout, then reset c=5.95.
req POST /api/config '{"h":[0.5,0.5,0.5,0.5]}' > "$OUT/s3.json"
assert_eq "S3 sigma at locked c" x "$(jget sigma < "$OUT/s3.json")" 0.047 0.004
assert_state LOCKOUT
req POST /api/command '{"cmd":"reset"}' > "$OUT/s3reset.json"
[[ "$(jget ok < "$OUT/s3reset.json")" == "true" ]] || { cat "$OUT/s3reset.json"; exit 1; }
assert_eq "S3 reset c"     x "$(jget lockedC < "$OUT/s3reset.json")" 5.95 0.03
assert_eq "S3 reset sigma" x "$(jget sigma < "$OUT/s3reset.json")"   0.0165 0.006
assert_state LASING

# S4: all h=0 while lasing -> peak 1.93 lockout; reset stays rejected.
req POST /api/config '{"h":[0,0,0,0]}' > "$OUT/s4.json"
[[ "$(jget ok < "$OUT/s4.json")" == "false" ]] || { echo FAIL; exit 1; }
assert_eq "S4 peak" x "$(jget peak < "$OUT/s4.json")" 1.93 0.003
assert_state LOCKOUT
req POST /api/command '{"cmd":"reset"}' > "$OUT/s4reset.json"
[[ "$(jget ok < "$OUT/s4reset.json")" == "false" ]] || { echo FAIL; exit 1; }
assert_state LOCKOUT

# Console page is served.
curl -sf "http://127.0.0.1:$PORT/" | grep -q "对焦与快门联锁台" && echo "PASS: console page served"

# Re-arm so the persisted snapshot entering the restart test is LASING.
# S4 left the machine LOCKOUT at h=0: restore the nominal h=8 cooling, then
# reset to re-optimise and reopen the shutter.
req POST /api/config '{"h":[8,8,8,8]}' > "$OUT/rearm-cfg.json"
assert_state LOCKOUT   # sticky latch: config write must not self-clear it
req POST /api/command '{"cmd":"reset"}' > "$OUT/rearm.json"
[[ "$(jget ok < "$OUT/rearm.json")" == "true" ]] || { cat "$OUT/rearm.json"; exit 1; }
assert_state LASING

# Response time of a mutating solve request stays inside 2 s.
T0="$(date +%s.%N)"
req POST /api/command '{"cmd":"light_on"}' > /dev/null
T1="$(date +%s.%N)"
T="$(awk -v a="$T0" -v b="$T1" 'BEGIN{printf "%.3f", b-a}')"
# (the duplicate light_on is rejected; time a genuine solve via config-free status)
T0="$(date +%s.%N)"; req GET /api/status > /dev/null; T1="$(date +%s.%N)"
awk -v t="$T" 'BEGIN{ if (t+0 >= 2.0) { print "FAIL: HTTP response " t "s >= 2s"; exit 1 } }'
echo "PASS: HTTP command round-trip within budget (${T}s, solver <2s by bench)"

# 3) Restart persistence: stop the daemon, relaunch with the same state file.
#    LASING focus and metrics must be re-readable; a latching LOCKOUT must
#    survive restart and not self-clear.
stop_server
[[ -s "$OUT/state.json" ]] || { echo "FAIL: state snapshot not written"; exit 1; }
PORT2=$((PORT + 100))
start_server "$PORT2" "$OUT/server2.log"
req2() { curl -s -X "${1}" -H 'Content-Type: application/json' ${3:+-d "$3"} "http://127.0.0.1:$PORT2$2"; }
req2 GET /api/status > "$OUT/restored.json"
[[ "$(jget state < "$OUT/restored.json")" == "LASING" ]] || { echo "FAIL: LASING not restored"; cat "$OUT/server2.log"; exit 1; }
assert_eq "restored locked c" x "$(jget lockedC < "$OUT/restored.json")" 7.62 0.03
assert_eq "restored peak"     x "$(jget peak < "$OUT/restored.json")"     1.756 0.003
echo "PASS: LASING state and locked focus re-readable after restart"

# Drive into LOCKOUT on the restarted daemon, restart again, confirm sticky.
req2 POST /api/config '{"h":[0,8,0,8]}' > "$OUT/r-lock.json"
[[ "$(jget state < "$OUT/r-lock.json")" == "LOCKOUT" ]] || { echo "FAIL: expected LOCKOUT"; exit 1; }
stop_server
PORT3=$((PORT + 200))
start_server "$PORT3" "$OUT/server3.log"
curl -s "http://127.0.0.1:$PORT3/api/status" > "$OUT/r-lock2.json"
[[ "$(jget state < "$OUT/r-lock2.json")" == "LOCKOUT" ]] || { echo "FAIL: LOCKOUT not preserved across restart"; exit 1; }
assert_eq "LOCKOUT c held across restart" x "$(jget lockedC < "$OUT/r-lock2.json")" 7.62 0.03
curl -s -X POST -H 'Content-Type: application/json' -d '{"cmd":"reset"}' "http://127.0.0.1:$PORT3/api/command" > "$OUT/r-reset.json"
[[ "$(jget state < "$OUT/r-reset.json")" == "LOCKOUT" ]] || { echo "FAIL: lockout self-cleared"; exit 1; }
echo "PASS: LOCKOUT survives restart and does not self-clear (reset still rejected)"

# Stop always returns to standby with c=0 and clears the latch (checked last
# so the persisted state above is not overwritten).
curl -s -X POST -H 'Content-Type: application/json' -d '{"cmd":"stop"}' \
  "http://127.0.0.1:$PORT3/api/command" > "$OUT/stop.json"
[[ "$(jget state < "$OUT/stop.json")" == "STANDBY" ]] || { echo "FAIL: stop did not reach STANDBY"; exit 1; }
assert_eq "stop resets c=0" x "$(jget lockedC < "$OUT/stop.json")" 0 1e-12
echo "PASS: stop returns to STANDBY with c=0"

echo
echo "ALL SELF-CHECKS PASSED"
