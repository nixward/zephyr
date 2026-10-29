# OpenThread router child-capacity vs settings backend

Shows that an OpenThread FTD built on Zephyr starts failing to accept children
once settings (NVS/ZMS) operations become slow. MTDs join the router one at a
time until one of them can't attach.

## Pieces
- `src/timed_flash.c` + `boards/timed_flash.overlay`: a RAM-backed flash device with
  busy-wait read/write/erase delays. The defaults are nRF52840 NVMC figures. Interrupts
  can be locked during the delay to mimic the CPU stall. `CONFIG_APP_TIMED_FLASH_SCALE_PCT`
  scales every delay. It works on bsim, native_sim and real boards.
- `src/settings_probe.c`: uses `-Wl,--wrap` to time every `otPlatSettings{Get,Set,Add,Delete}`
  call. It logs `SLOW ...` for individual slow ops and `STATS ...` each time the child count changes.
- `src/main.c`: the router prints `RESULT router children=N`. Each MTD prints
  `RESULT mtd attached ms=` or `RESULT mtd timeout`.
- `run_bsim.sh`: 1 router + N MTDs on BabbleSim. The MTDs are staggered with `-start_offset`.

## Run (Linux / Docker with BabbleSim)
```sh
cd $ZEPHYR_BASE/tests/bsim/net/openthread/router_capacity
BACKEND=nvs N_MTD=40 STAGGER_S=2 ./run_bsim.sh
BACKEND=zms N_MTD=40 STAGGER_S=2 ./run_bsim.sh
SCALE=300 BACKEND=nvs ./run_bsim.sh        # exaggerate delays
```

## Real hardware
The router build also works on, for example, `nrf52840dk/nrf52840`. Use the same
overlays. The timed flash then adds its delays on top of real behaviour.
