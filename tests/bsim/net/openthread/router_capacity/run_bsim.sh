#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build & run: 1 router + N MTDs on BabbleSim, MTDs joining every STAGGER_S.
# Run inside a Linux env with BabbleSim (e.g. ghcr.io/zephyrproject-rtos/ci).
#
#   BACKEND=nvs|zms  CACHE_SIZE=0|8|16|24|32|64  N_MTD=32  STAGGER_S=3  SCALE=100  ./run_bsim.sh
#
# Requires: ZEPHYR_BASE, BSIM_OUT_PATH, BSIM_COMPONENTS_PATH, west on PATH.
set -euo pipefail

APP_DIR="$(cd "$(dirname "$0")" && pwd)"
# Default board for modern Zephyr bsim targets: nrf52_bsim/native (or nrf52_bsim)
BOARD="${BOARD:-nrf52_bsim/native}"
BACKEND="${BACKEND:-nvs}"
CACHE_SIZE="${CACHE_SIZE:-0}"
N_MTD="${N_MTD:-32}"
STAGGER_S="${STAGGER_S:-3}"
SCALE="${SCALE:-100}"
SIM_ID="ot_cap_${BACKEND}_c${CACHE_SIZE}_$$"
SIM_LEN_S=$(( 20 + N_MTD * STAGGER_S + 60 ))
OUT="${OUT:-${APP_DIR}/out/${BACKEND}_c${CACHE_SIZE}_s${SCALE}}"
EXTRA_ARGS="${EXTRA_ARGS:-}"

if [[ "$CACHE_SIZE" -gt 0 ]]; then
  if [[ "$BACKEND" == "nvs" ]]; then
    EXTRA_ARGS="$EXTRA_ARGS -DCONFIG_SETTINGS_NVS_NAME_CACHE=y"
    EXTRA_ARGS="$EXTRA_ARGS -DCONFIG_SETTINGS_NVS_NAME_CACHE_SIZE=$CACHE_SIZE"
  elif [[ "$BACKEND" == "zms" ]]; then
    EXTRA_ARGS="$EXTRA_ARGS -DCONFIG_SETTINGS_ZMS_LL_CACHE=y"
    EXTRA_ARGS="$EXTRA_ARGS -DCONFIG_SETTINGS_ZMS_LL_CACHE_SIZE=$CACHE_SIZE"
  fi
fi

: "${BSIM_OUT_PATH:?}" "${BSIM_COMPONENTS_PATH:?}" "${ZEPHYR_BASE:?}"
mkdir -p "$OUT"

west build -p -b "$BOARD" -d "$OUT/build_router" "$APP_DIR" -- \
  -DEXTRA_CONF_FILE="overlay-router.conf;overlay-${BACKEND}.conf" \
  -DEXTRA_DTC_OVERLAY_FILE=boards/timed_flash.overlay \
  -DCONFIG_APP_TIMED_FLASH_SCALE_PCT="$SCALE" $EXTRA_ARGS
west build -p -b "$BOARD" -d "$OUT/build_mtd" "$APP_DIR" -- \
  -DEXTRA_CONF_FILE="overlay-mtd.conf" \
  -DCONFIG_APP_JOIN_DELAY_MS=10000 \
  -DCONFIG_APP_JOIN_STAGGER_MS=$(( STAGGER_S * 1000 ))

ROUTER_EXE=$(find "$OUT/build_router/zephyr" -maxdepth 1 \
  -name "zephyr.exe" -o -name "zephyr.elf" -o -name "bs_${BOARD//\//_}*" \
  2>/dev/null | head -n 1)
MTD_EXE=$(find "$OUT/build_mtd/zephyr" -maxdepth 1 \
  -name "zephyr.exe" -o -name "zephyr.elf" -o -name "bs_${BOARD//\//_}*" \
  2>/dev/null | head -n 1)
ROUTER_EXE="${ROUTER_EXE:-$OUT/build_router/zephyr/zephyr.exe}"
MTD_EXE="${MTD_EXE:-$OUT/build_mtd/zephyr/zephyr.exe}"
PHY="$BSIM_OUT_PATH/bin/bs_2G4_phy_v1"

pids=()
cd "$BSIM_OUT_PATH/bin"
"$PHY" -s="$SIM_ID" -D=$(( N_MTD + 1 )) -sim_length=$(( SIM_LEN_S * 1000000 )) \
  > "$OUT/phy.log" 2>&1 & pids+=($!)

"$ROUTER_EXE" -s="$SIM_ID" -d=0 -rs=1 > "$OUT/router.log" 2>&1 & pids+=($!)

for i in $(seq 1 "$N_MTD"); do
  # Each MTD delays its own start by its device number (see APP_JOIN_*).
  "$MTD_EXE" -s="$SIM_ID" -d="$i" -rs=$(( 100 + i )) \
    > "$OUT/mtd_$i.log" 2>&1 & pids+=($!)
done

# Wait for phy or all devices to exit, or handle termination
wait "${pids[@]}" 2>/dev/null || true

echo "=== $BACKEND (scale ${SCALE}%, ${N_MTD} MTDs, stagger ${STAGGER_S}s) ==="
{ grep -h "RESULT router" "$OUT/router.log" || true; } | sed 's/.*RESULT //' | tail -n 5
{ grep -h "STATS" "$OUT/router.log" || true; } | tail -n 4 | sed 's/.*STATS /  /'
ok=0; fail=0; first_fail=""
for i in $(seq 1 "$N_MTD"); do
  if grep -q "RESULT mtd attached" "$OUT/mtd_$i.log"; then
    ok=$((ok + 1))
  else
    fail=$((fail + 1)); first_fail="${first_fail:-$i}"
  fi
done
echo "MTDs attached: $ok / $N_MTD  (first failure: ${first_fail:-none})"
[[ $fail -eq 0 ]]
