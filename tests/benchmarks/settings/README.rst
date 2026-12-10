Settings Backend Benchmark
##########################

This benchmark times the settings subsystem on the ZMS and NVS backends with a workload modeled on
OpenThread child info records: named entries under ``ot/5/<rand32>`` that are added, deleted and
read in a pseudo-random order. It reports the time of each operation, the median, 95th percentile
and maximum per operation type, the delay added when the backend moves to a new sector or garbage
collects one, and the time of a full ``settings_load()``.

Use it to compare backends, cache options and Zephyr versions on your own board and access
pattern. To choose between the backends, see also "ZMS and other storage systems in Zephyr" in
``doc/services/storage/zms/zms.rst``.

Quick start
***********

Run every scenario on ``native_sim`` and read the summary table that twister writes for each:

.. code-block:: console

   west twister -p native_sim -T tests/benchmarks/settings
   cat twister-out/*/*/tests/benchmarks/settings/*/recording.csv

On a board, run the same scenarios with the board connected:

.. code-block:: console

   west twister -p nrf52840dk/nrf52840 -T tests/benchmarks/settings \
      --device-testing --device-serial /dev/ttyACM0

``native_sim`` times are host times: compare them with each other, not with a board.

To build one configuration by hand, pass a backend overlay:

.. code-block:: console

   west build -b nrf52840dk/nrf52840 tests/benchmarks/settings -- \
      -DEXTRA_CONF_FILE=overlay-nvs.conf -DCONFIG_TEST_SETTINGS_ENTRIES=128

Configuration
*************

Backend overlays, passed with ``EXTRA_CONF_FILE`` (one is required):

* ``overlay-zms.conf``: ZMS with its lookup cache and the settings linked list cache.
* ``overlay-zms-no-cache.conf``: ZMS without caches.
* ``overlay-nvs.conf``: NVS with its lookup cache and the settings name cache.
* ``overlay-nvs-no-cache.conf``: NVS without caches.

Workload options:

.. list-table::
   :header-rows: 1

   * - Option
     - Default
     - Meaning
   * - ``CONFIG_TEST_SETTINGS_ENTRIES``
     - 64
     - Number of named entries kept in settings.
   * - ``CONFIG_TEST_SETTINGS_FILL_PERCENT``
     - 0
     - Bytes to save before timing (names and values), in percent of the settings storage size.
       0 times a fresh store, 75 a store three quarters through its first pass, 150 or more a
       store that has been garbage collected. Record overhead differs per backend, so the same
       value leaves ZMS and NVS at different points of their storage.
   * - ``CONFIG_TEST_SETTINGS_VALUE_SIZE``
     - 17
     - Size of each value in bytes (17 is an OpenThread child info record).
   * - ``CONFIG_TEST_SETTINGS_READ_PERCENT``
     - 33
     - Share of reads. The other operations add and delete entries, keeping their number close
       to ``CONFIG_TEST_SETTINGS_ENTRIES``.
   * - ``CONFIG_TEST_SETTINGS_ACCESS_INDEX_WALK``
     - y
     - Read and delete the n-th entry by walking the subtree with
       ``settings_load_subtree_direct()``, as OpenThread does.
       ``CONFIG_TEST_SETTINGS_ACCESS_DIRECT`` uses ``settings_load_one()``,
       ``settings_get_val_len()`` and ``settings_delete()`` on the name of each entry instead.
   * - ``CONFIG_TEST_SETTINGS_OPS``
     - 300
     - Number of timed operations.
   * - ``CONFIG_TEST_SETTINGS_SEED``
     - 0x5eed1234
     - Seed of the names, values and operations. Every build runs the same sequence.

Every add first checks that the new name does not exist, then calls ``settings_save_one()``.
The benchmark erases the settings partition at start.

Output
******

Every line starts with its type, followed by comma-separated fields. Times are in nanoseconds.

``CONFIG``
   The configuration, the backend and its storage geometry.

``MEASURE_START``
   Writes, bytes saved, sector switches and garbage collections before timing.

``CSV_HEADER`` and ``CSV``
   One line per timed operation: ``seq,op,index,entries,total_ns,call_ns,gc``. ``call_ns`` is the
   ``settings_save_one()`` or ``settings_delete()`` call alone. ``gc`` is 1 when the
   operation moved the backend to a new sector and 2 when that also garbage collected a written
   sector. Extract these lines to graph the run over time.

``SUMMARY``
   ``SUMMARY,<metric>,count=,p50_ns=,p95_ns=,max_ns=,mean_ns=`` for:

   * ``add``, ``delete``, ``read``: whole operations.
   * ``save_call``, ``delete_call``: the backend calls alone.
   * ``switch_delay``, ``gc_delay``: for each operation that moved to a new sector (or also
     garbage collected one), its time minus the median of the same operation type without a
     sector switch.
   * ``load_all``: one ``settings_load()`` of every entry at the end, as at boot. The backend
     RAM caches are already filled; the first load after a reset fills them too.

   twister saves these lines in ``recording.csv``.

``GC``
   Sector switches and garbage collections during the whole run.

The run ends with ``PROJECT EXECUTION SUCCESSFUL``, or with ``ERR`` lines and
``PROJECT EXECUTION FAILED``.

Reading the results
*******************

* Compare medians and 95th percentiles. Maximums and means include sector erases, which take tens
  of milliseconds on flash and happen at different times for different backends.
* Use ``*.filled`` scenarios, or a larger ``CONFIG_TEST_SETTINGS_FILL_PERCENT``, to measure
  a store that has been garbage collected.
* One seed gives one pattern of names. Change ``CONFIG_TEST_SETTINGS_SEED`` to check that a
  difference does not depend on it.
* To compare two Zephyr versions, run the same scenario on both trees.

Sample output
*************

ZMS with caches on ``nrf52840dk/nrf52840``, without the ``CSV`` lines:

.. code-block:: console

   CONFIG,board=nrf52840dk/nrf52840,backend=zms,entries=64,value_size=17,...,sector_size=4096
   MEASURE_START,warm_up_writes=64,bytes_saved=1920,switches=1,gc=0
   CSV_HEADER,seq,op,index,entries,total_ns,call_ns,gc
   SUMMARY,add,count=98,p50_ns=21018890,p95_ns=36635156,max_ns=107823234,mean_ns=23012415
   SUMMARY,delete,count=98,p50_ns=13830828,p95_ns=29712218,max_ns=106787250,mean_ns=14844592
   SUMMARY,read,count=104,p50_ns=12898078,p95_ns=29708187,max_ns=34795437,mean_ns=13521626
   SUMMARY,save_call,count=98,p50_ns=1195390,p95_ns=4327687,max_ns=91075921,mean_ns=4142625
   SUMMARY,delete_call,count=98,p50_ns=1103625,p95_ns=3770703,max_ns=90171250,mean_ns=2296277
   SUMMARY,switch_delay,count=4,p50_ns=80538516,p95_ns=92956422,max_ns=92956422,mean_ns=84826715
   SUMMARY,gc_delay,count=0,p50_ns=0,p95_ns=0,max_ns=0,mean_ns=0
   GC,switches=5,gc=0
   SUMMARY,load_all,count=1,p50_ns=20910203,p95_ns=20910203,max_ns=20910203,mean_ns=20910203
   PROJECT EXECUTION SUCCESSFUL
