Settings Backend Benchmark
##########################

This benchmark times the settings subsystem on ZMS, NVS, and other settings backends with a mixed
workload of named entries under ``bench/item/<rand32>`` (5% subtree scans, 20% reads, 25% updates,
50% adds/deletes) in a pseudo-random order. It reports per-operation latency percentiles (excluding
sector switches and garbage collections), the duration of operations that triggered a sector switch
or garbage collection, a full ``settings_load()`` duration, and flash I/O counters when
``CONFIG_FLASH_SIMULATOR_STATS`` is enabled.

Unlike :ref:`ztest_benchmarking` suites that isolate and repeat a single stateless call, or
``tests/subsys/settings/performance`` (which tests burst saves with optional Bluetooth scanning),
this benchmark runs a stateful, interleaved trace on a shared store.

Quick start
***********

Run both cached backend scenarios on ``native_sim`` and inspect the recorded ``SUMMARY`` metrics:

.. code-block:: console

   west twister -p native_sim -T tests/benchmarks/settings
   cat twister-out/*/*/tests/benchmarks/settings/*/recording.csv

On a hardware board:

.. code-block:: console

   west twister -p nrf52840dk/nrf52840 -T tests/benchmarks/settings \
      --device-testing --device-serial /dev/ttyACM0

``native_sim`` uses the host wall clock and ``flash_simulator`` has no flash erase or program
latency unless ``CONFIG_FLASH_SIMULATOR_SIMULATE_TIMING=y`` is set, so ``native_sim`` timing only
reflects host-CPU software overhead. Use the ``FLASH_IO`` line on ``native_sim`` for deterministic,
hardware-independent comparisons of flash read/write calls, bytes transferred, and erase counts.

Common overrides (append to ``west twister``):

.. code-block:: console

   # Uncached ZMS / NVS
   -s benchmark.settings.zms -x CONFIG_ZMS_LOOKUP_CACHE=n -x CONFIG_SETTINGS_ZMS_LL_CACHE=n
   -s benchmark.settings.nvs -x CONFIG_NVS_LOOKUP_CACHE=n -x CONFIG_SETTINGS_NVS_NAME_CACHE=n

   # Fresh factory-new baseline / per-operation CSV trace
   -x CONFIG_SETTINGS_BENCH_WARMUP_FRESH=y
   -x CONFIG_SETTINGS_BENCH_VERBOSE=y

To build directly, ``prj.conf`` defaults to uncached ZMS; pass an overlay for cached runs:

.. code-block:: console

   west build -b nrf52840dk/nrf52840 tests/benchmarks/settings -- \
      -DEXTRA_CONF_FILE=overlay-nvs.conf -DCONFIG_SETTINGS_BENCH_ENTRIES=128

Other settings backends such as ``CONFIG_SETTINGS_FCB`` or ``CONFIG_SETTINGS_FILE`` can also be
built via ``-DEXTRA_CONF_FILE=...``; for non-ZMS/NVS backends, ``sectors`` and ``sector_size`` are
reported as ``0`` and ``STEADY`` warm-up runs ``4 * CONFIG_SETTINGS_BENCH_ENTRIES`` mixed writes.

Configuration
*************

Both overlays pin the backend to 8 sectors and match cache *slot counts* (512 lookup slots and
128 settings cache slots), rather than cache RAM budgets (see ``cache_bytes`` in ``CONFIG``):

* ``overlay-zms.conf``: ZMS with lookup and linked-list caches (5120 B cache RAM).
* ``overlay-nvs.conf``: NVS with lookup and name caches (2560 B cache RAM).

.. list-table::
   :header-rows: 1

   * - Option
     - Default
     - Meaning
   * - ``CONFIG_SETTINGS_BENCH_ENTRIES``
     - 64
     - Number of named entries kept in settings.
   * - ``CONFIG_SETTINGS_BENCH_WARMUP_STEADY`` / ``_FRESH``
     - ``STEADY``
     - Store state before timing: ``STEADY`` (mixed warm-up until at least two closed-sector GCs
       complete on ZMS/NVS, or ``4 * CONFIG_SETTINGS_BENCH_ENTRIES`` writes on other backends) or
       ``FRESH`` (initial entries only on an erased store).
   * - ``CONFIG_SETTINGS_BENCH_VALUE_SIZE``
     - 16
     - Value size in bytes.
   * - ``CONFIG_SETTINGS_BENCH_OPS``
     - 300
     - Number of timed operations.
   * - ``CONFIG_SETTINGS_BENCH_SEED``
     - 0x5eed1234
     - PRNG seed for reproducible keys, values, and operations.
   * - ``CONFIG_SETTINGS_BENCH_VERBOSE``
     - n
     - Print ``CSV_HEADER`` and one ``CSV`` line (``seq,op,entries,ns,gc``) per timed operation.

The benchmark clears the settings partition at start (for flash-mapped backends) and runs
``settings_load()`` at the end of warm-up so caches are populated before timing begins.

Test intent
***********

* **Workload**: A stateful 5% subtree scan, 20% read, 25% update, 25% add, 25% delete trace at a
  fixed entry count models persistent peer, session, or child records where stale ATEs and
  tombstones accumulate over time (unlike stateless burst-write benchmarks).
* **Warm-up modes**:

  * ``STEADY`` (default): Aged store past wraparound, measuring steady-state non-GC latency
    alongside real closed-sector ``gc_op`` latency and GC frequency.
  * ``FRESH``: Factory-new baseline (1--2 sectors touched, no closed-sector GC; not representative
    of an aged device).

* **Metrics**:

  * ``add`` / ``update`` / ``delete`` / ``read``: Direct API calls (``settings_save_one()``,
    ``settings_delete()``, ``settings_load_one()``), excluding sector switches and GC.
  * ``scan``: Full subtree enumeration via ``settings_load_subtree_direct()``, reading every entry
    in the subtree (excluding sector switches and GC).
  * ``switch_op`` / ``gc_op``: Total duration of operations that triggered a clean sector switch or
    closed-sector live-entry migration plus erase. Metrics with ``count=0`` are omitted.
  * ``load_all``: Full ``settings_load()`` on the populated store with warm caches (does not include
    cold mount/cache-rebuild time in ``settings_subsys_init()``).
  * ``FLASH_IO`` (when ``CONFIG_FLASH_SIMULATOR_STATS=y``): Deterministic flash read/write/erase
    counts and byte totals across the combined 5-operation timed loop.

Output
******

Times are in nanoseconds (per-operation samples saturate at ``UINT32_MAX`` ns, ~4.29 s).

* ``CONFIG``: board, backend, configuration, ``lookup_cache_size``, ``settings_cache_size``,
  ``cache_bytes``, and geometry.
* ``MEASURE_START``: warm-up writes, sector switches, and garbage collections.
* ``CSV_HEADER`` / ``CSV`` (when ``CONFIG_SETTINGS_BENCH_VERBOSE=y``):
  ``seq,op,entries,ns,gc`` where ``gc`` is 1 on a clean switch or 2 on a closed-sector collection.
* ``FLASH_IO`` (when ``CONFIG_FLASH_SIMULATOR_STATS=y``): ``read_calls``, ``bytes_read``,
  ``write_calls``, ``bytes_written``, and ``erase_calls`` during the timed loop.
* ``SUMMARY``: ``add``, ``update``, ``delete``, ``read``, ``scan`` (excluding sector switches and
  GC), ``switch_op`` / ``gc_op`` (when count > 0), and ``load_all``.
* ``GC``: cumulative sector switches and garbage collections.

Reading the results
*******************

.. note::

   Do not choose a backend on latency alone: also consider memory technology, ATE size, and cache
   RAM (see "ZMS and other storage systems in Zephyr" in ``doc/services/storage/zms/zms.rst``).

* Compare ``p50_ns`` and ``p95_ns`` alongside ``FLASH_IO`` counters on ``native_sim`` (and
  ``gc_op`` count/latency on flash hardware) to evaluate both typical speed and write amplification.
* Vary ``CONFIG_SETTINGS_BENCH_SEED`` to verify results are not tied to one key hash distribution.

Sample output
*************

``benchmark.settings.zms`` on ``native_sim/native/64``:

.. code-block:: console

   CONFIG,board=native_sim/native/64,backend=zms,entries=64,value_size=16,warmup=steady,ops=300,seed=0x5eed1234,lookup_cache_size=512,settings_cache_size=128,cache_bytes=5120,sectors=8,sector_size=4096
   MEASURE_START,warm_up_writes=423,switches=8,gc=2
   FLASH_IO,read_calls=723167,bytes_read=11582554,write_calls=1053,bytes_written=17106,erase_calls=4
   SUMMARY,add,count=73,min_ns=1352,p50_ns=9137,p95_ns=13785,max_ns=15449,mean_ns=7742
   SUMMARY,update,count=79,min_ns=811,p50_ns=872,p95_ns=9488,max_ns=11652,mean_ns=2324
   SUMMARY,delete,count=77,min_ns=2084,p50_ns=3426,p95_ns=14387,max_ns=17613,mean_ns=5390
   SUMMARY,read,count=51,min_ns=901,p50_ns=932,p95_ns=19988,max_ns=24336,mean_ns=3688
   SUMMARY,scan,count=16,min_ns=231634,p50_ns=285043,p95_ns=313737,max_ns=313737,mean_ns=280327
   SUMMARY,gc_op,count=4,min_ns=525013,p50_ns=597389,p95_ns=632443,max_ns=632443,mean_ns=590653
   GC,switches=12,gc=6
   SUMMARY,load_all,count=1,min_ns=258304,p50_ns=258304,p95_ns=258304,max_ns=258304,mean_ns=258304
   PROJECT EXECUTION SUCCESSFUL
