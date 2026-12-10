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

Run both cached backend scenarios on ``native_sim`` and inspect the recorded ``SUMMARY``,
``FLASH_IO``, and ``GC`` metrics:

.. code-block:: console

   west twister -p native_sim -T tests/benchmarks/settings
   cat twister-out/*/*/tests/benchmarks/settings/*/recording.csv

On a hardware board (slow NOR flash or uncached ``STEADY`` runs may need ``--timeout-multiplier 2``
or ``3``):

.. code-block:: console

   west twister -p nrf52840dk/nrf52840 -T tests/benchmarks/settings \
      --device-testing --device-serial /dev/ttyACM0 --timeout-multiplier 2

``native_sim`` uses the host wall clock and ``flash_simulator`` has no hardware flash erase or
program latency, so ``native_sim`` timing reflects host-CPU software overhead only. Use the
``FLASH_IO`` line on ``native_sim`` for deterministic, hardware-independent comparisons of flash
read/write calls, bytes transferred, and erase counts, and run on flash hardware for real latency.

Common overrides (append to ``west twister``):

.. code-block:: console

   # Uncached ZMS / NVS
   -s benchmark.settings.zms -x CONFIG_ZMS_LOOKUP_CACHE=n -x CONFIG_SETTINGS_ZMS_LL_CACHE=n
   -s benchmark.settings.nvs -x CONFIG_NVS_LOOKUP_CACHE=n -x CONFIG_SETTINGS_NVS_NAME_CACHE=n

   # Fresh factory-new baseline / per-operation CSV trace
   -x CONFIG_TEST_SETTINGS_BENCH_WARMUP_FRESH=y
   -x CONFIG_TEST_SETTINGS_BENCH_VERBOSE=y

Disabling cache booleans via ``-x`` on top of ``overlay-zms.conf`` or ``overlay-nvs.conf`` leaves
the overlay's ``*_CACHE_SIZE`` and ``CONFIG_ZMS_LOOKUP_CACHE_FOR_SETTINGS=y`` settings active,
producing harmless Kconfig unmet-dependency warnings (avoid ``-W`` / ``--warnings-as-errors``, or
use a custom overlay instead).

To build directly, ``prj.conf`` defaults to uncached ZMS; pass an overlay for cached runs:

.. code-block:: console

   west build -b nrf52840dk/nrf52840 tests/benchmarks/settings -- \
      -DEXTRA_CONF_FILE=overlay-nvs.conf -DCONFIG_TEST_SETTINGS_BENCH_ENTRIES=128

Other settings backends such as ``CONFIG_SETTINGS_FCB`` or ``CONFIG_SETTINGS_FILE`` can also be
built via ``-DEXTRA_CONF_FILE=...`` with ``CONFIG_ZMS=n`` (since ``prj.conf`` enables ZMS). For
non-ZMS/NVS backends, ``sectors`` and ``sector_size`` are reported as ``0`` and ``STEADY`` warm-up
runs ``4 * CONFIG_TEST_SETTINGS_BENCH_ENTRIES`` mixed writes. ``CONFIG_SETTINGS_FILE`` also
requires a mounted filesystem (for example via fstab automount) and is not wiped by
``erase_storage()``, so clear the settings file between runs.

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
   * - ``CONFIG_TEST_SETTINGS_BENCH_ENTRIES``
     - 64
     - Number of named entries kept in settings.
   * - ``CONFIG_TEST_SETTINGS_BENCH_WARMUP_STEADY`` / ``_FRESH``
     - ``STEADY``
     - Store state before timing: ``STEADY`` (mixed warm-up until at least two closed-sector GCs
       complete on ZMS/NVS, or ``4 * CONFIG_TEST_SETTINGS_BENCH_ENTRIES`` writes on other
       backends) or ``FRESH`` (initial entries only on an erased store).
   * - ``CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE``
     - 16
     - Value size in bytes.
   * - ``CONFIG_TEST_SETTINGS_BENCH_OPS``
     - 300
     - Number of timed operations.
   * - ``CONFIG_TEST_SETTINGS_BENCH_SEED``
     - 0x5eed1234
     - PRNG seed for reproducible keys, values, and operations.
   * - ``CONFIG_TEST_SETTINGS_BENCH_VERBOSE``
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
  * ``load_all``: Full ``settings_load()`` on the populated store. An untimed ``settings_load()``
    runs immediately beforehand so backend caches (such as ZMS ``ll_cache``) are warm consistently
    regardless of the preceding random operations. Cold mount and cache-rebuild time in
    ``settings_subsys_init()`` is not included.
  * ``FLASH_IO`` (when ``CONFIG_FLASH_SIMULATOR_STATS=y``): Deterministic flash read/write/erase
    counts and byte totals across the combined 5-operation timed loop.

Output
******

Times are in nanoseconds (per-operation samples saturate at ``UINT32_MAX`` ns, ~4.29 s).

* ``CONFIG``: board, backend, configuration, ``lookup_cache_size``, ``settings_cache_size``,
  ``cache_bytes``, and geometry.
* ``MEASURE_START``: warm-up writes, sector switches, and garbage collections.
* ``CSV_HEADER`` / ``CSV`` (when ``CONFIG_TEST_SETTINGS_BENCH_VERBOSE=y``):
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
* Overlays match cache slot counts (5120 B ZMS vs. 2560 B NVS). To compare at equal cache RAM,
  set ``CONFIG_NVS_LOOKUP_CACHE_SIZE=1024`` and ``CONFIG_SETTINGS_NVS_NAME_CACHE_SIZE=256`` (or
  halve the ZMS cache sizes).
* Account for backend-specific workload interactions: ``settings_nvs`` does not implement
  ``csi_load_one``, so ``read`` falls back to ``settings_nvs_load()`` (a full scan that also
  refreshes ``name_cache``; write-heavy workloads without reads or scans can overflow
  ``name_cache``). On ZMS, every ``delete`` marks ``ll_cache`` dirty, so ``scan`` includes
  linked-list cache rebuilds after deletions.
* Vary ``CONFIG_TEST_SETTINGS_BENCH_SEED`` to verify results are not tied to one key hash
  distribution.

Sample output
*************

``benchmark.settings.zms`` on ``native_sim/native/64``:

.. code-block:: console

   CONFIG,board=native_sim/native/64,backend=zms,entries=64,value_size=16,warmup=steady,ops=300,seed=0x5eed1234,lookup_cache_size=512,settings_cache_size=128,cache_bytes=5120,sectors=8,sector_size=4096
   MEASURE_START,warm_up_writes=423,switches=8,gc=2
   FLASH_IO,read_calls=723167,bytes_read=11582554,write_calls=1053,bytes_written=17106,erase_calls=4
   SUMMARY,add,count=73,min_ns=1343,p50_ns=8937,p95_ns=13155,max_ns=13445,mean_ns=7575
   SUMMARY,update,count=79,min_ns=791,p50_ns=872,p95_ns=9368,max_ns=11421,mean_ns=2260
   SUMMARY,delete,count=77,min_ns=2044,p50_ns=3436,p95_ns=14277,max_ns=17482,mean_ns=5397
   SUMMARY,read,count=51,min_ns=871,p50_ns=902,p95_ns=19717,max_ns=24025,mean_ns=3625
   SUMMARY,scan,count=16,min_ns=230822,p50_ns=283080,p95_ns=310862,max_ns=310862,mean_ns=280100
   SUMMARY,gc_op,count=4,min_ns=519673,p50_ns=585687,p95_ns=624449,max_ns=624449,mean_ns=587357
   GC,switches=12,gc=6
   SUMMARY,load_all,count=1,min_ns=193272,p50_ns=193272,p95_ns=193272,max_ns=193272,mean_ns=193272
   PROJECT EXECUTION SUCCESSFUL
