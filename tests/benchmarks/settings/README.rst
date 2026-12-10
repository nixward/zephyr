Settings Backend Benchmark
##########################

This benchmark times the settings subsystem on the ZMS and NVS backends with a mixed workload of
named entries under ``bench/item/<rand32>`` (25% reads, 25% updates, 50% adds/deletes) in a
pseudo-random order. It reports per-operation percentiles (excluding sector switches and garbage
collections), sector-switch and garbage-collection delays, and a full ``settings_load()``
duration.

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
latency, so ``native_sim`` numbers only reflect host-CPU software overhead.

Common overrides (append to ``west twister``):

.. code-block:: console

   # Uncached ZMS / NVS
   -s benchmark.settings.zms -x CONFIG_ZMS_LOOKUP_CACHE=n -x CONFIG_SETTINGS_ZMS_LL_CACHE=n
   -s benchmark.settings.nvs -x CONFIG_NVS_LOOKUP_CACHE=n -x CONFIG_SETTINGS_NVS_NAME_CACHE=n

   # Pre-GC worst-case non-GC window / steady-state GC / subtree-walk access
   -x CONFIG_SETTINGS_BENCH_WARMUP_PRE_GC=y -x CONFIG_SETTINGS_BENCH_OPS=40
   -x CONFIG_SETTINGS_BENCH_WARMUP_STEADY=y
   -x CONFIG_SETTINGS_BENCH_ACCESS_INDEX_WALK=y

To build directly, ``prj.conf`` defaults to uncached ZMS; pass an overlay for cached runs:

.. code-block:: console

   west build -b nrf52840dk/nrf52840 tests/benchmarks/settings -- \
      -DEXTRA_CONF_FILE=overlay-nvs.conf -DCONFIG_SETTINGS_BENCH_ENTRIES=128

Configuration
*************

Both overlays pin the backend to 8 sectors so comparisons use the same sector count on larger
partitions:

* ``overlay-zms.conf``: ZMS with lookup and linked-list caches (5 KiB cache RAM).
* ``overlay-nvs.conf``: NVS with lookup and name caches (2.5 KiB cache RAM).

.. list-table::
   :header-rows: 1

   * - Option
     - Default
     - Meaning
   * - ``CONFIG_SETTINGS_BENCH_ENTRIES``
     - 64
     - Number of named entries kept in settings.
   * - ``CONFIG_SETTINGS_BENCH_WARMUP_FRESH`` / ``_PRE_GC`` / ``_STEADY``
     - ``FRESH``
     - Store state before timing: ``FRESH`` (initial entries only), ``PRE_GC`` (mixed warm-up
       until ``sector_count - 2`` prior sectors are closed, right before the first GC), or
       ``STEADY`` (mixed warm-up until at least two closed-sector GCs have completed).
   * - ``CONFIG_SETTINGS_BENCH_VALUE_SIZE``
     - 16
     - Value size in bytes.
   * - ``CONFIG_SETTINGS_BENCH_ACCESS_DIRECT``
     - y
     - Use ``settings_load_one()``, ``settings_get_val_len()``, and ``settings_delete()`` by name;
       ``CONFIG_SETTINGS_BENCH_ACCESS_INDEX_WALK`` walks the subtree instead.
   * - ``CONFIG_SETTINGS_BENCH_OPS``
     - 300
     - Number of timed operations.
   * - ``CONFIG_SETTINGS_BENCH_SEED``
     - 0x5eed1234
     - PRNG seed for reproducible keys, values, and operations.
   * - ``CONFIG_SETTINGS_BENCH_VERBOSE``
     - n
     - Print ``CSV_HEADER`` and one ``CSV`` line per timed operation.

The benchmark clears (flattens) the settings partition at start and runs ``settings_load()`` at the
end of warm-up so both backends enter steady-state cached operation before timing begins.

Test intent
***********

* **Workload**: A stateful 25% read, 25% update, 50% add/delete trace at a fixed entry count models
  persistent peer, session, or child records where stale ATEs and tombstones accumulate over time
  (unlike stateless burst-write benchmarks).
* **Warm-up modes**:

  * ``FRESH``: Factory-new / fast CI baseline (1–2 sectors touched, no closed-sector GC; not
    representative of an aged device).
  * ``PRE_GC``: Worst-case non-GC latency on a loaded ATE ring with un-scrubbed tombstones right
    before the first GC. Pair with a bounded ``CONFIG_SETTINGS_BENCH_OPS`` (for example, ``40`` on
    4 KiB sectors with ``write-block-size <= 4``) that fits inside ``active_free`` for a strictly
    0-GC run.
  * ``STEADY``: Primary field-comparison mode — aged device past wraparound, measuring steady-state
    non-GC latency alongside real closed-sector ``gc_delay`` and GC frequency.

* **Metric pairs**:

  * ``add`` / ``delete`` vs. ``save_call`` / ``delete_call``: ``add`` and ``delete`` include the
    name-existence check or subtree walk; ``*_call`` isolates the backend write or delete call.
  * ``switch_delay`` vs. ``gc_delay``: Clean erase-only sector switch vs. closed-sector live-entry
    migration plus erase. Inspect both ``count`` and ``p50_ns`` to capture write amplification as
    well as worst-case blocking stalls.
  * ``load_all``: Boot-time full ``settings_load()`` duration.

* **Additional worst-case regimes**: Raise ``CONFIG_SETTINGS_BENCH_ENTRIES`` or
  ``CONFIG_SETTINGS_BENCH_VALUE_SIZE`` for high live-data occupancy (worst case for ``gc_delay``
  and write amplification), or set ``CONFIG_SETTINGS_BENCH_ENTRIES > 128`` to overflow the default
  overlay caches.

Board and partition notes
*************************

* ``PRE_GC`` works automatically on partitions with ``sector_count >= 3`` (closes
  ``sector_count - 2`` prior sectors) and on ``sector_count == 2`` (fills the single usable sector
  to at most half free), provided ``(sector_count - 1) * sector_size`` can hold the initial
  ``CONFIG_SETTINGS_BENCH_ENTRIES`` (~6.4 KiB for ZMS and ~4.1 KiB for NVS at defaults, or more
  with a larger ``write-block-size``).
* On small sectors (1–2 KiB) or large ``write-block-size`` (16–32 B), ``active_free`` is smaller,
  so fewer timed operations fit before GC triggers; verify ``active_free`` in ``MEASURE_START`` and
  ``gc`` in ``GC``.
* On large partitions built without an overlay (where ``CONFIG_SETTINGS_ZMS_CUSTOM_SECTOR_COUNT``
  is unset), pin the sector count (e.g. ``8``) to avoid long warm-up times.

Output
******

Times are in nanoseconds (per-operation samples saturate at ``UINT32_MAX`` ns, ~4.29 s).

* ``CONFIG``: configuration, backend, ``lookup_cache_size``, ``settings_cache_size``, and geometry.
* ``MEASURE_START``: warm-up writes, remaining ``active_free`` bytes in the active sector, sector
  switches, and garbage collections.
* ``CSV_HEADER`` / ``CSV`` (when ``CONFIG_SETTINGS_BENCH_VERBOSE=y``):
  ``seq,op,index,entries,total_ns,call_ns,gc`` where ``gc`` is 1 on a clean switch or 2 on a
  closed-sector collection.
* ``SUMMARY``: ``add``, ``update``, ``delete``, ``read``, ``save_call``, ``delete_call`` (each
  excluding sector switches and garbage collections), ``switch_delay`` (clean sector switch; still
  erases the spare sector on NOR flash), ``gc_delay`` (sector switch that migrates live entries
  from a closed sector before erasing it), and ``load_all`` (one ``settings_load()`` at the end).
* ``GC``: total sector switches and garbage collections over the run.

Reading the results
*******************

.. note::

   Do not choose a backend on latency alone — also consider memory technology and cache RAM.
   **ZMS** targets memories that do not require an erase (RRAM/MRAM, where NVS emulates erases),
   large ``write-block-size`` or sectors > 64 KiB, and > 16K settings entries. **NVS** targets
   erase-before-write NOR flash, where smaller ATEs (8 vs. 16 B) and caches (4 vs. 8 B/slot) save
   flash and RAM. See "ZMS and other storage systems in Zephyr" in
   ``doc/services/storage/zms/zms.rst``.

* Compare ``p50_ns`` and ``p95_ns``; per-operation summaries exclude sector switches and GC.
* Use ``CONFIG_SETTINGS_BENCH_WARMUP_PRE_GC=y`` for a loaded store with ~1 sector of GC-free
  headroom, or ``CONFIG_SETTINGS_BENCH_WARMUP_STEADY=y`` to measure steady-state garbage collection.
* Vary ``CONFIG_SETTINGS_BENCH_SEED`` to verify results are not tied to one key hash distribution.

Sample output
*************

``benchmark.settings.zms`` on ``native_sim/native/64``:

.. code-block:: console

   CONFIG,board=native_sim/native/64,backend=zms,entries=64,value_size=16,warmup=fresh,access=direct,ops=300,seed=0x5eed1234,lookup_cache_size=512,settings_cache_size=128,sectors=8,sector_size=4096
   MEASURE_START,warm_up_writes=64,active_free=1688,switches=1,gc=0
   SUMMARY,add,count=77,min_ns=1302,p50_ns=2504,p95_ns=12543,max_ns=16451,mean_ns=4598
   SUMMARY,update,count=71,min_ns=561,p50_ns=601,p95_ns=4088,max_ns=6613,mean_ns=1110
   SUMMARY,delete,count=78,min_ns=1252,p50_ns=2404,p95_ns=8055,max_ns=16160,mean_ns=3567
   SUMMARY,read,count=70,min_ns=621,p50_ns=662,p95_ns=10650,max_ns=16611,mean_ns=2899
   SUMMARY,save_call,count=77,min_ns=962,p50_ns=1533,p95_ns=6512,max_ns=7324,mean_ns=2574
   SUMMARY,delete_call,count=78,min_ns=1252,p50_ns=2404,p95_ns=8055,max_ns=16160,mean_ns=3567
   SUMMARY,switch_delay,count=4,min_ns=1653,p50_ns=2084,p95_ns=2324,max_ns=2324,mean_ns=2071
   SUMMARY,gc_delay,count=0,min_ns=0,p50_ns=0,p95_ns=0,max_ns=0,mean_ns=0
   GC,switches=5,gc=0
   SUMMARY,load_all,count=1,min_ns=251641,p50_ns=251641,p95_ns=251641,max_ns=251641,mean_ns=251641
   PROJECT EXECUTION SUCCESSFUL
