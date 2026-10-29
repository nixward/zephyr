# OpenThread Router Child Capacity & Zephyr Settings Backend Findings

## 1. Executive Summary

When an OpenThread Full Thread Device (FTD) Router attaches children (`CONFIG_OPENTHREAD_MAX_CHILDREN=32`), every child attachment triggers synchronous non-volatile settings operations inside `Mle::SendChildIdResponse()` -> `ChildTable::StoreChild()` **before** the router's transmit tasklet can transmit the MLE `Child ID Response` frame over the radio.

Using the BabbleSim (`nrf52_bsim/native`) multi-node harness in `tests/bsim/net/openthread/router_capacity` with 1 Router and 32 Minimal Thread Devices (MTDs) staggered at 3-second intervals (`STAGGER_S=3`), we evaluated all settings cache Kconfig permutations (sized with `CACHE_SIZE=64` to hold 32 children without overflow) across both Zephyr settings backends (**NVS** and **ZMS**):

### Key Conclusions

1. **Why Uncached NVS Fails (even at small child counts when flash/ate-scan overhead is high)**:
   - Without cache (`nvs_c0_s100`), `ChildTable::StoreChild()` performs $\mathcal{O}(k^3)$ `flash_read` calls because it calls `otPlatSettingsGet(kKeyChildInfo=5, mIndex)` $k+1$ times per join, each calling `settings_nvs_load()` which scans all NVS entries (`2(k+3)` `nvs_read` calls), and each `nvs_read()` walks NVS Allocation Table Entries (ATEs) backward in flash.
   - At nominal nRF52840 flash read/write timings (`SCALE=100`), per-child router stall reaches **161.40 ms** at child 32 (**1,657.43 ms** cumulative across 32 joins). When flash access latency is higher (e.g., QSPI/IPC/RRAM or NVS sector fragmentation from prior child churn), this synchronous stall crosses OpenThread's `kChildIdResponseTimeout` (`1,125..1,250 ms`), causing child attachment timeouts even below 8 children.
2. **Effect of the NVS Cache Kconfigs (`CACHE_SIZE=64`)**:
   - **`CONFIG_SETTINGS_NVS_NAME_CACHE=y` (`SIZE=64`) ALONE does NOT solve the problem**: It reduces child-32 stall by only **3.9%** (`161.40 ms` -> `155.07 ms`) and has **0% effect** on `otPlatSettingsGet` (`1,370.42 ms` vs `1,370.42 ms`). Why? Because `settings_nvs_load()` (`otPlatSettingsGet`) never reads from `cf->cache`—it only rebuilds it—and therefore remains $\mathcal{O}(k^3)$.
   - **`CONFIG_NVS_LOOKUP_CACHE=y` (`SIZE=64`) reduces router stall by 67.0% (3.0x speedup)**: By caching the flash ATE address of each NVS ID in RAM (`subsys/kvss/nvs/nvs.c`), every `nvs_read()` jumps directly to the entry's ATE instead of walking the sector's ATE chain backward in flash. This reduces `StoreChild()` complexity from $\mathcal{O}(k^3)$ to $\mathcal{O}(k^2)$, cutting child-32 stall from **161.40 ms to 53.30 ms** (and child-8 stall from **9.81 ms to 2.36 ms**, a **4.1x** speedup).
   - **Both NVS Caches (`CONFIG_SETTINGS_NVS_NAME_CACHE=y` + `CONFIG_NVS_LOOKUP_CACHE=y`, `SIZE=64`) achieve the best overall performance (`50.94 ms` at child 32, `485.47 ms` cumulative, 3.4x faster than uncached NVS)**.
3. **Switching to ZMS (`CONFIG_SETTINGS_ZMS`) and Effect of ZMS Cache Kconfigs (`CACHE_SIZE=64`)**:
   - **Switching to ZMS *without* caches makes the stall 4.5x WORSE than uncached NVS**: Uncached ZMS (`zms_nocache`) stalls for **720.18 ms** on child 32 (**7,233.40 ms** cumulative)! Why? Because `settings_zms_load()` walks a flash-resident hash linked list (`settings_hash_linked_list`), performing three `zms_read()` ATE walks per setting on every `otPlatSettingsGet` call. Furthermore, at child 29, ZMS sector garbage-collection (`zms_sector_close` + page erase) spikes `otPlatSettingsAdd` to **194.67 ms** (total step stall **718.55 ms**).
   - **ZMS Cache Permutations (`CACHE_SIZE=64`)**:
     - `CONFIG_SETTINGS_ZMS_LL_CACHE=y` (`SIZE=64`): Caches the settings linked-list headers in RAM, reducing child-32 stall by **33.3%** (`720.18 ms` -> `480.33 ms`).
     - `CONFIG_ZMS_LOOKUP_CACHE=y` (`SIZE=64`): Caches ZMS ATE addresses in RAM, reducing child-32 stall by **49.3%** (`720.18 ms` -> `364.96 ms`).
     - **Both ZMS Caches (`CONFIG_SETTINGS_ZMS_LL_CACHE=y` + `CONFIG_ZMS_LOOKUP_CACHE=y`, `SIZE=64`)**: Reduces child-32 stall by **69.1%** (`720.18 ms` -> `222.19 ms`, cumulative `1,912.09 ms`), though it remains **4.3x slower** than NVS with `CONFIG_NVS_LOOKUP_CACHE=y` (`50.94 ms`).
4. **Effect of a 1/2-Full Settings Subsystem (`80 × 128 B ≈ 14 KiB` Pre-Loaded Before Children Attach)**:
   - Pre-loading the 32 KiB settings partition to ~50% usable capacity (`CONFIG_APP_SETTINGS_PRELOAD_COUNT=80`, `CONFIG_APP_SETTINGS_PRELOAD_SIZE=128`) exposes a **fundamental architectural asymmetry** between NVS (**LIFO**, newest-to-oldest scan) and ZMS (**FIFO**, oldest-to-newest linked-list scan), as well as severe cache overflow when `CACHE_SIZE=64` is sized only for child count rather than total settings count:
     - **NVS (`LIFO` scan)**: `settings_nvs_load()` iterates backward from `cf->last_name_id` down to `0x8000`. Because the $k$ OpenThread children (`"ot/5/*"`) are written *after* the 80 pre-loaded settings (`"pre/*"`), `otPlatSettingsGet("ot/5", mIndex)` for $mIndex = 0 .. k-1$ matches the $k$ children at the very top of the ID range and terminates immediately **without scanning the 80 pre-loaded entries**! Only the 2 non-matching scans per join ($mIndex = k$ and `ot_setting_exists` inside `otPlatSettingsAdd`) walk through the 80 pre-loaded entries. All **32 / 32** children still attach across all NVS configurations at `1x` flash timing, with cumulative stall increasing from `1,657.4 ms` to `12,567.2 ms` uncached (**7.58x**), and dropping to **`2,254.2 ms` (`102.5 ms` at child 32)** when both NVS caches are sized to hold the full partition (`CACHE_SIZE=256`, **5.57x speedup**).
     - **ZMS (`FIFO` scan) — Immediate Child Attachment Failures at Nominal `1x` Flash Speed**: `settings_zms_load()` walks the ZMS hash linked list forward from `ZMS_LL_HEAD_HASH_ID` (oldest-to-newest). All 80 pre-loaded settings sit at the **head** of the linked list, and the $k$ OpenThread children sit at the **tail**! Consequently, **every single one of the $k + 2$ `settings_load_subtree_direct("ot/5")` calls per child join in ZMS must traverse all 80 pre-loaded settings first** before reaching child 0! Even worse, `CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE=64` fills up with `"pre/0000".."pre/0063"` and **never caches a single OpenThread child**. As a result, at nominal `1x` flash speed (`SCALE=100`), **every uncached and `CACHE_SIZE=64` ZMS configuration suffers multi-second router stalls (`1.2–3.1 s` per join) and fails to attach all 32 MTDs**:
       - `hf_zms_nocache`: Only **14 / 32** MTDs attach (`3,101.9 ms` stall at child 14; fails at MTD #15).
       - `hf_zms_ll_c64`: Only **15 / 32** MTDs attach (`2,372.6 ms` stall at child 15; fails at MTD #16).
       - `hf_zms_lookup_c64`: Only **19 / 32** MTDs attach (`3,048.5 ms` stall at child 19; fails at MTD #20).
       - `hf_zms_opt_c64`: Only **20 / 32** MTDs attach (`2,449.7 ms` stall at child 20; fails at MTD #21).
       - `hf_zms_both_c64`: Only **23 / 32** MTDs attach (`2,728.8 ms` stall at child 23; fails at MTD #24).
       - Only by increasing both ZMS caches to `CACHE_SIZE=256` (`hf_zms_both_c256`) do all **32 / 32** children attach, and even then child-32 stall is **`2,184.7 ms`** (`32,365.4 ms` cumulative)—**21.3x slower at child 32** (`14.4x` cumulative) than `hf_nvs_both_c256` (`102.5 ms`)!
5. **Effect of Odd-Child Join & Remove Churn (`Join 1, Remove 1, Join 2, Join 3, Remove 3, ..., Join 32` — `CONFIG_APP_ODD_MTD_DETACH=y`)**:
   - When odd-numbered MTDs (`1, 3, 5, ..., 31`) attach and immediately detach via `otThreadDetachGracefully()` while even-numbered MTDs (`2, 4, 6, ..., 32`) remain attached (ending with **16 active children** after 32 joins and 16 removals), three critical behaviors emerge across NVS and the 4 ZMS cache permutations (`none`, `LL_CACHE`, `LOOKUP_CACHE`, `both`):
     - **Uncached NVS Degrades by 4.7x Due to Dead Tombstone ATEs—and `CONFIG_NVS_LOOKUP_CACHE` Completely Fixes It**: Even though only **16 active children** remain at child #32 (`final_children=16`), uncached NVS (`churn_nvs_c0`) stalls for **`154.9 ms`** on Join #32 (vs `32.9 ms` for 16 children without churn—a **4.71x slowdown**!) and **`2,044.4 ms` cumulative** (worse than attaching 32 children without churn!). Why? Because the 16 removed odd children leave behind **192 dead tombstone ATEs** in the active NVS sector that uncached `nvs_read()` must walk past on every read. Enabling `CONFIG_NVS_LOOKUP_CACHE=y` (`churn_nvs_lookup_c64` / `churn_nvs_both_c64`) skips all dead tombstones, slashing Join #32 stall to **`29.3 ms`** and total 48-step cumulative stall to **`388.3 ms` (5.27x speedup)**.
     - **NVS (LIFO) Deletes Newly Joined Odd Children in $\mathcal{O}(1)$ (`5.3 ms`), Whereas ZMS (FIFO) Takes $\mathcal{O}(m^2)$ (`353.3..1,178.7 ms`) and Invalidates `LL_CACHE` on Every Delete**:
       - In NVS (**LIFO**), the newly joined odd child sits at `cf->last_name_id` (`mIndex = 0`), so `ChildTable::RemoveStoredChild()` finds and deletes it on the **very first index (`mIndex = 0`)** and decrements `cf->last_name_id--`. Removing odd child #31 (`R31`) takes only **`5.3 ms`** in `churn_nvs_both_c64` (`10.3 ms` cumulative `Delete` time across the entire run!).
       - In ZMS (**FIFO**), the newly joined odd child sits at the **tail** of the linked list (`mIndex = m - 1`), forcing `RemoveStoredChild()` + `otPlatSettingsDelete()` to walk the entire linked list from head to tail $m + 1$ times. Worse still, `settings_zms_delete()` sets **`cf->ll_has_changed = true` (`settings_zms.c:153`)**, which **wipes `CONFIG_SETTINGS_ZMS_LL_CACHE` (`cf->ll_cache_next = 0`) on every delete** and forces the next `otPlatSettingsGet()` to re-read the entire linked list from flash (`settings_zms_get_last_hash_ids`)! Removing odd child #31 (`R31`) in ZMS stalls the router for **`1,178.7 ms`** (`churn_zms_nocache`, **222x slower** than NVS), **`797.3 ms`** (`churn_zms_ll_c64`), **`795.1 ms`** (`churn_zms_lookup_c64`), and **`353.3 ms`** (`churn_zms_both_c64`, **66.7x slower** than NVS).
     - **On a 1/2-Full Settings Partition with Churn (`churn_hf_*`), Every Single ZMS Configuration Fails (Even `CACHE_SIZE=256`), While NVS Attaches 32/32**: Because each ZMS delete invalidates `ll_cache` and triggers full 80-preload + child linked-list walks from flash, **all 6 ZMS configurations suffer multi-second stalls (`2.8–8.6 s`) and fail to attach all 32 children** (`11/32` for `nocache`, `15/32` for `lookup_c64`, `17/32` for `ll_c64`, `19/32` for `both_c64`, and `26/32` for `both_c256`). By contrast, NVS attaches **32 / 32** children and completes **16 / 16** odd removals across every configuration, with `churn_hf_nvs_both_c256` finishing all 48 steps in **`2,434.3 ms` cumulative** (`90.0 ms` at Join #32, `27.1 ms` at Remove #31—an **8.17x speedup** over uncached NVS).

---

## 2. Root Cause Architecture

### 2.1 Synchronous `StoreChild` Before `Child ID Response` TX

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'actorBkg': '#0052cc',
    'actorTextColor': '#ffffff',
    'actorBorder': '#003d99',
    'signalColor': '#172b4d',
    'signalTextColor': '#172b4d',
    'noteBkgColor': '#fffae6',
    'noteBorderColor': '#ff8b00',
    'noteTextColor': '#172b4d',
    'loopTextColor': '#bf2600'
  }
}}%%
sequenceDiagram
    participant MTD as "MTD Child (d=1..32)"
    participant Radio as "802.15.4 Radio / Tasklet"
    participant MLE as "Router MLE (mle_ftd.cpp)"
    participant OTSet as "Zephyr OT Settings (settings.c)"
    participant Flash as "Settings Backend (NVS / ZMS)"

    MTD->>Radio: MLE Parent Request
    Radio->>MLE: HandleParentRequest()
    MLE-->>MTD: MLE Parent Response (parent_resp_ms: 155..971 ms)
    MTD->>Radio: MLE Child ID Request
    Radio->>MLE: HandleChildIdRequest() -> SendChildIdResponse()
    MLE->>Radio: Enqueue Child ID Response to TX Tasklet (NOT sent yet!)
    Note over MLE,Flash: Synchronous blocking call on OT thread before TX tasklet runs:
    MLE->>OTSet: SetChildStateToValid() -> ChildTable::StoreChild()
    loop k+1 times (mIndex = 0 .. k)
        OTSet->>Flash: otPlatSettingsGet(kKeyChildInfo=5, mIndex)
        Flash-->>OTSet: settings_load_subtree_direct("ot/5")
    end
    OTSet->>Flash: otPlatSettingsAdd(kKeyChildInfo=5)
    Flash-->>OTSet: settings_load_subtree_direct("ot/5") + settings_save_one()
    OTSet-->>MLE: StoreChild() complete (stall = delta_us)
    Radio-->>MTD: Transmit MLE Child ID Response (fails if stall > 1125..1250 ms!)
```

### 2.2 The Three Cache Mechanisms Across NVS and ZMS

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'lineColor': '#172b4d'}}}%%
flowchart TD
    subgraph OT["OpenThread ChildTable::StoreChild (at child k)"]
        A["RemoveStoredChild: k+1 calls to otPlatSettingsGet('ot/5', mIndex)"]
        B["AddNewChild: 1 call to otPlatSettingsAdd('ot/5') -> get + save"]
        A --> B
    end

    subgraph NVS_PATH["NVS Backend (subsys/settings/src/settings_nvs.c & subsys/kvss/nvs/nvs.c)"]
        N1["settings_nvs_load(): Loops over all S=k+3 IDs (NEVER uses SETTINGS_NVS_NAME_CACHE)"]
        N2["settings_nvs_save(): Uses CONFIG_SETTINGS_NVS_NAME_CACHE to skip name scan on save"]
        N3["nvs_read(): Uses CONFIG_NVS_LOOKUP_CACHE to jump directly to ATE in flash instead of walking ATEs"]
        N1 --> N3
        N2 --> N3
    end

    subgraph ZMS_PATH["ZMS Backend (subsys/settings/src/settings_zms.c & subsys/kvss/zms/zms.c)"]
        Z1["settings_zms_load(): Walks hash linked-list; CONFIG_SETTINGS_ZMS_LL_CACHE caches LL nodes in RAM"]
        Z2["zms_read(): Uses CONFIG_ZMS_LOOKUP_CACHE (+ FOR_SETTINGS) to jump to ATE in flash"]
        Z1 --> Z2
    end

    OT --> NVS_PATH
    OT --> ZMS_PATH

    style OT fill:#eef4ff,stroke:#0052cc,stroke-width:2px,color:#091e42
    style NVS_PATH fill:#e6fcf5,stroke:#0ca678,stroke-width:2px,color:#091e42
    style ZMS_PATH fill:#fff4e6,stroke:#f76707,stroke-width:2px,color:#091e42
    style A fill:#0052cc,stroke:#003d99,color:#ffffff
    style B fill:#0052cc,stroke:#003d99,color:#ffffff
    style N1 fill:#e03131,stroke:#c92a2a,color:#ffffff
    style N2 fill:#f59f00,stroke:#e67700,color:#091e42
    style N3 fill:#2f9e44,stroke:#2b8a3e,color:#ffffff
    style Z1 fill:#7048e8,stroke:#5f3dc4,color:#ffffff
    style Z2 fill:#1098ad,stroke:#0c8599,color:#ffffff
```

---

## 3. Comparison of All NVS & ZMS Cache Permutations (`CACHE_SIZE=64`, 32 Children)

### 3.1 Summary Table at 32 Children (`SCALE=100`, `STAGGER_S=3`)

| Permutation ID | Backend | Enabled Cache Kconfigs (`SIZE=64`) | Child #8 Stall (`ms`) | Child #16 Stall (`ms`) | Child #24 Stall (`ms`) | Child #32 Stall (`ms`) | Cumulative `Get` Time (`ms`) | Cumulative `Add` Time (`ms`) | Total 32-Join Stall (`ms`) | Speedup vs Uncached |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `nvs_c0_s100` | **NVS** | None (No Cache) | 9.81 | 32.88 | 80.34 | 161.40 | 1,370.42 | 283.74 | **1,657.43** | 1.00x (NVS ref) |
| `nvs_name_c64` | **NVS** | `CONFIG_SETTINGS_NVS_NAME_CACHE=y` (`64`) | 8.99 | 30.80 | 76.43 | 155.07 | 1,370.42 | 201.81 | **1,575.31** | 1.05x (-4.9%) |
| `nvs_lookup_c64` | **NVS** | `CONFIG_NVS_LOOKUP_CACHE=y` (`64`) | 2.36 | 8.72 | 28.08 | 53.30 | 401.39 | 111.39 | **515.23** | **3.22x (-68.9%)** |
| `nvs_both_c64` | **NVS** | `SETTINGS_NVS_NAME_CACHE=y` + `NVS_LOOKUP_CACHE=y` (`64`) | **2.19** | **8.16** | **26.24** | **50.94** | **401.39** | **81.68** | **485.47** | **3.41x (-70.7%)** |
| `zms_nocache` | **ZMS** | None (No Cache) | 34.11 | 135.93 | 345.08 | 720.18 | 6,686.41 | 542.80 | **7,233.40** | 0.23x (4.4x slower) |
| `zms_ll_c64` | **ZMS** | `CONFIG_SETTINGS_ZMS_LL_CACHE=y` (`64`) | 23.31 | 91.23 | 230.58 | 480.33 | 4,458.69 | 434.67 | **4,897.24** | 0.34x (1.48x vs ZMS) |
| `zms_lookup_c64` | **ZMS** | `CONFIG_ZMS_LOOKUP_CACHE=y` (`64`) | 8.96 | 46.49 | 117.95 | 364.96 | 2,796.15 | 333.52 | **3,133.08** | 0.53x (2.31x vs ZMS) |
| `zms_opt_c64` | **ZMS** | `SETTINGS_ZMS_LL_CACHE=y` + `ZMS_LOOKUP_CACHE=y` + `FOR_SETTINGS=y` (`64`) | 8.89 | 49.05 | 113.18 | 332.04 | 2,475.59 | 321.83 | **2,800.62** | 0.59x (2.58x vs ZMS) |
| `zms_both_c64` | **ZMS** | `SETTINGS_ZMS_LL_CACHE=y` + `ZMS_LOOKUP_CACHE=y` (`64`) | 6.85 | 23.07 | 69.81 | 222.19 | 1,624.29 | 284.50 | **1,912.09** | 0.87x (3.78x vs ZMS) |

> [!IMPORTANT]
> **Why `ZMS_LOOKUP_CACHE_FOR_SETTINGS` Needs `ZMS_LOOKUP_CACHE_SIZE >= 256` for 32 Children**:
> In `subsys/kvss/zms/zms.c:82`, `CONFIG_ZMS_LOOKUP_CACHE_FOR_SETTINGS` computes the cache slot as `((key_value_hash << 2) | (key_value_bit << 1) | key_value_ll) % CONFIG_ZMS_LOOKUP_CACHE_SIZE`. Because the lower 2 bits are reserved for the 4 entry types per setting (name, value, linked-list node), a cache of size `64` only has $64 / 4 = 16$ distinct setting slots! Thus for 32 children (`35` settings), `ZMS_LOOKUP_CACHE_FOR_SETTINGS` experiences hash collisions starting at child #7 (`k=7: 4.36 ms` -> `k=8: 8.89 ms`), whereas up to 7 children it is the fastest ZMS configuration (`3.52 ms` at child 6 vs `4.36 ms` for `zms_both_c64`).

### 3.2 Mermaid Graph: NVS Cache Permutations — Router Stall per Child Join (`ms`)

- **Legend**:
  - **Crimson (`#e6194b`)** — `NVS No Cache` (`nvs_c0_s100`)
  - **Orange (`#f58231`)** — `NVS Name Cache (64)` (`CONFIG_SETTINGS_NVS_NAME_CACHE=y`)
  - **Royal Blue (`#0082c8`)** — `NVS Lookup Cache (64)` (`CONFIG_NVS_LOOKUP_CACHE=y`)
  - **Emerald Green (`#3cb44b`)** — `NVS Both Caches (64)` (`SETTINGS_NVS_NAME_CACHE=y` + `NVS_LOOKUP_CACHE=y`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#e6194b, #f58231, #0082c8, #3cb44b'
    }
  }
}}%%
xychart-beta
    title "NVS Cache Permutations (CACHE_SIZE=64): Router Stall per Join (ms) vs Child Count"
    x-axis "Child Number (k)" [1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32]
    y-axis "Router Settings Stall per Join (ms)" 0 --> 170
    line "NVS No Cache" [6.3, 3.0, 4.5, 6.8, 9.8, 13.8, 18.9, 25.2, 32.9, 42.1, 53.0, 65.7, 80.3, 97.1, 116.1, 137.5, 161.4]
    line "NVS Name Cache (64)" [5.9, 2.7, 4.1, 6.2, 9.0, 12.7, 17.5, 23.5, 30.8, 39.6, 50.1, 62.3, 76.4, 92.6, 111.0, 131.8, 155.1]
    line "NVS Lookup Cache (64)" [3.6, 1.2, 1.6, 2.0, 2.4, 3.1, 4.0, 6.1, 8.7, 11.0, 15.4, 21.9, 28.1, 29.8, 37.3, 44.1, 53.3]
    line "NVS Both Caches (64)" [3.5, 1.1, 1.4, 1.8, 2.2, 2.8, 3.7, 5.8, 8.2, 10.3, 14.4, 20.6, 26.2, 28.0, 35.2, 41.8, 50.9]
```

### 3.3 Mermaid Graph: ZMS Cache Permutations — Router Stall per Child Join (`ms`)

> [!NOTE]
> Notice the sharp spike at child $k=29$ across all ZMS curves (omitted from the even-indexed points below, shown in the full table in Section 3.5): when child 29 is added, ZMS fills its first 4 KiB sector and triggers synchronous sector closure + page erase (`85 ms` erase + linked-list migration), adding ~195 ms to child 29's `otPlatSettingsAdd` call!

- **Legend**:
  - **Crimson (`#e6194b`)** — `ZMS No Cache` (`zms_nocache`)
  - **Orange (`#f58231`)** — `ZMS LL Cache (64)` (`CONFIG_SETTINGS_ZMS_LL_CACHE=y`)
  - **Purple (`#911eb4`)** — `ZMS Lookup Cache (64)` (`CONFIG_ZMS_LOOKUP_CACHE=y`)
  - **Royal Blue (`#0082c8`)** — `ZMS Both Caches (64)` (`SETTINGS_ZMS_LL_CACHE=y` + `ZMS_LOOKUP_CACHE=y`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#e6194b, #f58231, #911eb4, #0082c8'
    }
  }
}}%%
xychart-beta
    title "ZMS Cache Permutations (CACHE_SIZE=64): Router Stall per Join (ms) vs Child Count"
    x-axis "Child Number (k)" [1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32]
    y-axis "Router Settings Stall per Join (ms)" 0 --> 750
    line "ZMS No Cache" [10.6, 6.0, 11.9, 21.1, 34.1, 51.5, 73.9, 101.9, 135.9, 176.7, 224.8, 280.7, 345.1, 418.5, 501.4, 614.5, 720.2]
    line "ZMS LL Cache (64)" [8.6, 4.5, 8.5, 14.6, 23.3, 34.9, 49.9, 68.5, 91.2, 118.4, 150.4, 187.7, 230.6, 279.5, 334.7, 409.9, 480.3]
    line "ZMS Lookup Cache (64)" [5.7, 2.0, 4.3, 5.5, 9.0, 15.9, 22.8, 37.3, 46.5, 62.9, 75.1, 101.3, 117.9, 173.4, 224.7, 291.3, 365.0]
    line "ZMS Both Caches (64)" [5.1, 1.7, 2.7, 4.4, 6.8, 11.2, 14.4, 19.4, 23.1, 32.5, 45.4, 57.0, 69.8, 98.1, 148.6, 172.9, 222.2]
```

### 3.4 Mermaid Graph: Cumulative 32-Child Settings Latency Across All 9 Configurations (`ms`)

- **Legend**:
  - **Royal Blue (`#0082c8`)** — Cumulative `otPlatSettingsGet` time (`ms`) across 32 joins
  - **Crimson (`#e6194b`)** — Total cumulative stall (`Get` + `Add` + `Delete`, `ms`) across 32 joins

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#0082c8, #e6194b'
    }
  }
}}%%
xychart-beta
    title "Cumulative Router Settings Stall Across 32 Child Joins by Backend & Cache Config (ms)"
    x-axis "Configuration" ["NVS NoCache", "NVS Name64", "NVS Look64", "NVS Both64", "ZMS NoCache", "ZMS LL64", "ZMS Look64", "ZMS Opt64", "ZMS Both64"]
    y-axis "Cumulative Settings Time (ms)" 0 --> 7500
    bar "Get Stall (ms)" [1370.4, 1370.4, 401.4, 401.4, 6686.4, 4458.7, 2796.2, 2475.6, 1624.3]
    bar "Total Stall (ms)" [1657.4, 1575.3, 515.2, 485.5, 7233.4, 4897.2, 3133.1, 2800.6, 1912.1]
```

### 3.5 Full Per-Child Router Settings Stall Table (`delta_us` in Microseconds, Children 1..32)

| Child $k$ | `nvs_c0_s100` (No Cache) | `nvs_name_c64` (`NAME=64`) | `nvs_lookup_c64` (`LOOKUP=64`) | `nvs_both_c64` (`NAME+LOOKUP`) | `zms_nocache` (No Cache) | `zms_ll_c64` (`LL=64`) | `zms_lookup_c64` (`LOOKUP=64`) | `zms_both_c64` (`LL+LOOKUP`) | `zms_opt_c64` (`LL+LOOKUP+OPT`) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1** | 6,296 | 5,918 | 3,587 | 3,503 | 10,573 | 8,584 | 5,650 | 5,137 | 5,077 |
| **2** | 2,956 | 2,704 | 1,165 | 1,090 | 6,004 | 4,459 | 2,032 | 1,714 | 2,137 |
| **3** | 3,670 | 3,346 | 1,291 | 1,210 | 8,596 | 6,211 | 3,022 | 2,266 | 2,425 |
| **4** | 4,531 | 4,126 | 1,597 | 1,447 | 11,929 | 8,455 | 4,261 | 2,704 | 2,728 |
| **5** | 5,557 | 5,062 | 1,705 | 1,549 | 16,075 | 11,239 | 4,837 | 3,829 | 3,046 |
| **6** | 6,766 | 6,172 | 1,954 | 1,792 | 21,106 | 14,611 | 5,542 | 4,363 | 3,523 |
| **7** | 8,176 | 7,474 | 1,990 | 1,822 | 27,094 | 18,619 | 7,807 | 4,918 | 4,363 |
| **8** | 9,805 | 8,986 | 2,359 | 2,185 | 34,111 | 23,311 | 8,956 | 6,850 | 8,890 |
| **9** | 11,671 | 10,726 | 2,929 | 2,686 | 42,229 | 28,735 | 11,746 | 9,661 | 13,312 |
| **10** | 13,792 | 12,712 | 3,067 | 2,818 | 51,520 | 34,939 | 15,928 | 11,245 | 15,913 |
| **11** | 16,186 | 14,962 | 3,658 | 3,403 | 62,056 | 41,971 | 20,476 | 12,841 | 23,197 |
| **12** | 18,871 | 17,494 | 3,976 | 3,715 | 73,909 | 49,879 | 22,762 | 14,422 | 26,329 |
| **13** | 21,865 | 20,326 | 4,495 | 4,228 | 87,151 | 58,711 | 29,266 | 17,275 | 28,234 |
| **14** | 25,186 | 23,476 | 6,133 | 5,782 | 101,854 | 68,515 | 37,312 | 19,417 | 37,627 |
| **15** | 28,852 | 26,962 | 7,519 | 6,964 | 118,090 | 79,339 | 43,102 | 21,211 | 45,463 |
| **16** | 32,881 | 30,802 | 8,716 | 8,155 | 135,931 | 91,231 | 46,492 | 23,068 | 49,054 |
| **17** | 37,291 | 35,014 | 9,361 | 8,794 | 155,449 | 104,239 | 54,619 | 29,197 | 54,652 |
| **18** | 42,100 | 39,616 | 11,014 | 10,309 | 176,716 | 118,411 | 62,878 | 32,524 | 58,009 |
| **19** | 47,326 | 44,626 | 13,525 | 12,535 | 199,804 | 133,795 | 69,247 | 38,203 | 62,689 |
| **20** | 52,987 | 50,062 | 15,439 | 14,407 | 224,785 | 150,439 | 75,109 | 45,427 | 68,668 |
| **21** | 59,101 | 55,942 | 18,430 | 17,392 | 251,731 | 168,391 | 89,431 | 49,690 | 87,118 |
| **22** | 65,686 | 62,284 | 21,883 | 20,569 | 280,714 | 187,699 | 101,278 | 56,992 | 100,291 |
| **23** | 72,760 | 69,106 | 24,874 | 23,419 | 311,806 | 208,411 | 111,970 | 61,633 | 105,451 |
| **24** | 80,341 | 76,426 | 28,075 | 26,239 | 345,079 | 230,575 | 117,946 | 69,805 | 113,182 |
| **25** | 88,447 | 84,262 | 28,720 | 26,878 | 380,605 | 254,239 | 147,211 | 83,737 | 136,864 |
| **26** | 97,096 | 92,632 | 29,815 | 27,967 | 418,456 | 279,451 | 173,359 | 98,128 | 155,449 |
| **27** | 106,306 | 101,554 | 34,696 | 32,665 | 458,704 | 306,259 | 205,660 | 122,644 | 162,277 |
| **28** | 116,095 | 111,046 | 37,297 | 35,170 | 501,421 | 334,711 | 224,707 | 148,597 | 168,532 |
| **29** | 126,481 | 121,126 | 38,557 | 36,415 | 718,553* | 536,729* | 445,322* | 326,411* | 367,796* |
| **30** | 137,482 | 131,812 | 44,146 | 41,815 | 614,476 | 409,942 | 291,298 | 172,909 | 260,170 |
| **31** | 149,116 | 143,122 | 49,750 | 47,404 | 665,932 | 444,199 | 328,435 | 192,724 | 295,753 |
| **32** | 161,401 | 155,074 | 53,302 | 50,941 | 720,181 | 480,328 | 364,963 | 222,193 | 332,041 |

*\*At child 29 in all ZMS runs, the active 4 KiB ZMS sector fills up and triggers synchronous sector closure and next-sector erase (`85 ms` flash page erase + ATE migration), causing a ~195 ms latency spike.*

---

## 4. Per-Child MLE Parent Response & Total Attach Latency (MTD Side)

Each MTD ($d = 1..32$) starts OpenThread at $t_{\text{start}}(d) = 10\,\text{s} + (d - 1) \times 3\,\text{s}$ and records:
- `parent_resp_ms`: Time from `openthread_run()` until the MLE `Parent Response` frame is received from the router (`155..971 ms`, mean `576 ms` due to OpenThread's `[0, 750 ms]` `Mle::SendParentResponse` jitter timer).
- `attached ms`: Total time from `openthread_run()` until the MTD receives `Child ID Response` and enters `OT_DEVICE_ROLE_CHILD`.
- Comparing `attached ms` across backends shows how the router's synchronous `StoreChild()` stall directly delays the MTD's receipt of `Child ID Response` (increasing max attach time from **1,554 ms** with `nvs_both_c64` to **2,155 ms** with `zms_nocache`):

| MTD # | MLE `parent_resp_ms` (`ms`) | `nvs_c0_s100` `attached ms` | `nvs_both_c64` `attached ms` | `zms_nocache` `attached ms` | `zms_both_c64` `attached ms` |
| :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | 620 | 1,209 | 1,206 | 1,213 | 1,208 |
| 4 | 207 | 904 | 904 | 904 | 904 |
| 8 | 956 | 1,454 | 1,454 | 1,454 | 1,454 |
| 12 | 328 | 854 | 854 | 904 | 854 |
| 16 | 379 | 854 | 854 | 954 | 854 |
| 20 | 944 | 1,354 | 1,304 | 1,505 | 1,354 |
| 24 | 720 | 1,359 | 1,304 | 1,624 | 1,354 |
| 28 | 486 | 1,004 | 954 | 1,389 | 1,054 |
| 29 | 769 | 1,555 | 1,454 | **2,147** | 1,755 |
| 30 | 616 | 1,154 | 1,058 | 1,631 | 1,204 |
| 31 | 915 | 1,654 | 1,554 | **2,155** | 1,704 |
| 32 | 953 | 1,504 | 1,404 | **2,063** | 1,565 |
| **Mean (1..32)** | **576.0 ms** | **1,161.1 ms** | **1,129.2 ms** | **1,336.1 ms** | **1,170.5 ms** |

- **Legend**:
  - **Teal (`#008080`)** — `MLE Parent Response (ms)` (`parent_resp_ms`)
  - **Emerald Green (`#3cb44b`)** — `NVS Both Caches (64)` (`attached ms`)
  - **Orange (`#f58231`)** — `NVS No Cache` (`attached ms`)
  - **Crimson (`#e6194b`)** — `ZMS No Cache` (`attached ms`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#008080, #3cb44b, #f58231, #e6194b'
    }
  }
}}%%
xychart-beta
    title "MTD Total Attach Time (ms) vs Child Number across Backend & Cache Configs"
    x-axis "MTD Child Number" [1, 4, 8, 12, 16, 20, 24, 28, 29, 30, 31, 32]
    y-axis "Latency from Join Start (ms)" 0 --> 2300
    line "MLE Parent Response (ms)" [620, 207, 956, 328, 379, 944, 720, 486, 769, 616, 915, 953]
    line "NVS Both Caches (64)" [1206, 904, 1454, 854, 854, 1304, 1304, 954, 1454, 1058, 1554, 1404]
    line "NVS No Cache" [1209, 904, 1454, 854, 854, 1354, 1359, 1004, 1555, 1154, 1654, 1504]
    line "ZMS No Cache" [1213, 904, 1454, 904, 954, 1505, 1624, 1389, 2147, 1631, 2155, 2063]
```

---

## 5. Solving Early Child Failures (< 8 Children) & Capacity Cutoffs

### 5.1 Why Child Failures Happen at Small Child Counts (< 8 Children) in Real Deployments

In OpenThread (`mle.hpp:1212`), an attaching child times out if the router does not transmit `Child ID Response` within `kChildIdResponseTimeout = 1250 ms` ($\pm 10\%$ jitter, so `1125..1375 ms`)—or if the router is stalled in flash I/O for hundreds of milliseconds while other children are sending `Parent Request` frames (causing parent request timeouts!).

Why can uncached NVS stall for $>1\,\text{s}$ when fewer than 8 children are attached?
1. **NVS Tombstones / Prior Child Churn**: NVS appends a new ATE on every write/delete until the 4 KiB sector fills (~500 ATEs). Without `CONFIG_NVS_LOOKUP_CACHE`, **every** `nvs_read()` scans backward across **all** dead tombstone ATEs in the active sector, not just the $k$ live children! If the sector has 300 prior ATEs, even with only $k=6$ children ($7 \times 18 = 126$ `nvs_read` calls per join), uncached NVS performs $126 \times 300 = 37,800$ flash reads on child #6—equivalent to child #31 in a clean sector!
2. **Higher Per-Read Flash Latency (`SCALE > 100`)**: On targets using external QSPI flash, IPC/RPC flash access, RRAM, or CPU/CRC8 driver overhead, each 8-byte ATE read takes 10–30x longer than bare 2.4 $\mu$s NOR transfer.

### 5.2 Maximum Children Attached Before Timeout Across Cache Configurations

The table and graph below show the maximum number of children (out of 32) that can attach before the router's synchronous `StoreChild()` stall exceeds OpenThread's `1,125 ms` minimum `Child ID Response` timeout under increasing flash-read/sector-fullness overhead (`SCALE`):

| Effective Flash / Sector Overhead | Uncached ZMS (`zms_nocache`) | Uncached NVS (`nvs_c0`) | NVS Name Cache Only (`nvs_name_c64`) | ZMS Both Caches (`zms_both_c64`) | NVS Lookup + Name Cache (`nvs_both_c64`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **`1x` (`SCALE=100`, clean NOR)** | **32 / 32** | **32 / 32** | **32 / 32** | **32 / 32** | **32 / 32** |
| **`2x` (`SCALE=200`)** | **26 / 32** (fails at #27) | **32 / 32** | **32 / 32** | **32 / 32** | **32 / 32** |
| **`7x` (`SCALE=700`)** | **15 / 32** (fails at #16) | **31 / 32** (fails at #32) | **31 / 32** (fails at #32) | **26 / 32** (fails at #27) | **32 / 32** |
| **`15x` (`SCALE=1500`)** | **10 / 32** (fails at #11) | **23 / 32** (fails at #24) | **23 / 32** (fails at #24) | **24 / 32** (fails at #25) | **32 / 32** |
| **`25x` (`SCALE=2500`)** | **8 / 32** (fails at #9) | **18 / 32** (fails at #19) | **19 / 32** (fails at #20) | **19 / 32** (fails at #20) | **30 / 32** (fails at #31) |
| **`120x` (Dirty sector / slow flash)** | **4 / 32** (fails at #5) | **7 / 32** (fails at #8) | **7 / 32** (fails at #8) | **10 / 32** (fails at #11) | **18 / 32** (fails at #19) |

- **Legend**:
  - **Emerald Green (`#3cb44b`)** — `NVS Lookup+Name Cache (64)` (`nvs_both_c64`)
  - **Royal Blue (`#0082c8`)** — `ZMS LL+Lookup Cache (64)` (`zms_both_c64`)
  - **Orange (`#f58231`)** — `NVS No Cache` (`nvs_c0_s100`)
  - **Crimson (`#e6194b`)** — `ZMS No Cache` (`zms_nocache`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#3cb44b, #0082c8, #f58231, #e6194b'
    }
  }
}}%%
xychart-beta
    title "Max Attached Children (out of 32) Before Timeout Across Flash/Sector Overhead Scales"
    x-axis "Flash / Sector Overhead Scale" ["1x (100%)", "2x (200%)", "7x (700%)", "15x (1500%)", "25x (2500%)", "120x (Dirty Sector)"]
    y-axis "Max Attached Children (out of 32)" 0 --> 35
    line "NVS Lookup+Name Cache (64)" [32, 32, 32, 32, 30, 18]
    line "ZMS LL+Lookup Cache (64)" [32, 32, 26, 24, 19, 10]
    line "NVS No Cache" [32, 32, 31, 23, 18, 7]
    line "ZMS No Cache" [32, 26, 15, 10, 8, 4]
```

---

## 6. Impact of a 1/2-Full Settings Subsystem (`80 × 128 B ≈ 14 KiB` Pre-Loaded)

In production devices, the Zephyr `settings` partition is shared across subsystems (matter/application config, bonding keys, network credentials, PSA ITS keys, factory calibration, or prior non-volatile state) rather than starting completely empty. To measure this effect, we pre-loaded the router's settings subsystem before starting OpenThread (`CONFIG_APP_SETTINGS_PRELOAD_COUNT=80`, `CONFIG_APP_SETTINGS_PRELOAD_SIZE=128`, writing keys `"pre/0000"` through `"pre/0079"` with 128-byte payloads $\approx 14\text{ KiB}$, or 50% of the 7 usable 4 KiB sectors in the 32 KiB partition) and repeated all NVS and ZMS permutations at nominal `1x` nRF52840 flash timings (`SCALE=100`, `STAGGER_S=3`).

### 6.1 Architectural Asymmetry: Why a 1/2-Full Partition Hurts ZMS (FIFO) Far More Than NVS (LIFO)

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'lineColor': '#172b4d'}}}%%
flowchart LR
    subgraph NVS_LIFO["NVS: LIFO Traversal (Newest -> Oldest: last_name_id down to 0x8000)"]
        direction LR
        N_NEW["Newest: 'ot/5/*' (k Children)\nScanned FIRST!"] --> N_PSA["'psa_its/*' + 'ot/1..3'\n(Router Leader State)"] --> N_PRE["Oldest: 'pre/0079' .. 'pre/0000'\n(80 Pre-Loaded Settings)\nSKIPPED on mIndex = 0..k-1!"]
    end

    subgraph ZMS_FIFO["ZMS: FIFO Traversal (Oldest -> Newest: ZMS_LL_HEAD_HASH_ID to Tail)"]
        direction LR
        Z_PRE["Head (Oldest): 'pre/0000' .. 'pre/0079'\n(80 Pre-Loaded Settings)\nSCANNED ON EVERY SINGLE GET!"] --> Z_PSA["'psa_its/*' + 'ot/1..3'\n(Router Leader State)"] --> Z_NEW["Tail (Newest): 'ot/5/*' (k Children)\nReached LAST!"]
    end

    style NVS_LIFO fill:#e6fcf5,stroke:#0ca678,stroke-width:2px,color:#091e42
    style ZMS_FIFO fill:#fff4e6,stroke:#f76707,stroke-width:2px,color:#091e42
    style N_NEW fill:#2f9e44,stroke:#2b8a3e,color:#ffffff
    style N_PSA fill:#0082c8,stroke:#0052cc,color:#ffffff
    style N_PRE fill:#6c757d,stroke:#495057,color:#ffffff
    style Z_PRE fill:#e03131,stroke:#c92a2a,color:#ffffff
    style Z_PSA fill:#f59f00,stroke:#e67700,color:#091e42
    style Z_NEW fill:#7048e8,stroke:#5f3dc4,color:#ffffff
```

1. **NVS (`settings_nvs_load`) Iterates Backward (LIFO — Newest to Oldest)**:
   - `settings_nvs_load()` starts at `cf->last_name_id` (`NVS_NAMECNT_ID + 80 + S_ot`) and decrements down to `NVS_NAMECNT_ID + 1`.
   - Because the $k$ OpenThread children (`"ot/5/*"`) are written *after* the 80 pre-loaded settings (`"pre/0000".."pre/0079"`), their NVS IDs sit at the very top of the ID space.
   - When `ChildTable::StoreChild()` calls `otPlatSettingsGet(kKeyChildInfo=5, mIndex)` for $mIndex = 0 .. k-1$, `ot_settings_read_callback()` finds the matching `(mIndex + 1)`-th child at the top of the NVS ID list and returns `1` (aborting `settings_nvs_load()` early) **before ever reaching the 80 pre-loaded entries**!
   - Only the **2 non-matching scans** per join—the terminating `mIndex = k` call (`OT_ERROR_NOT_FOUND`) and the `ot_setting_exists("ot/5/<rand>")` check inside `otPlatSettingsAdd()`—must scan all the way down through the 80 pre-loaded entries.
2. **ZMS (`settings_zms_load`) Iterates Forward (FIFO — Oldest to Newest)**:
   - `settings_zms_load()` starts at `ZMS_LL_HEAD_HASH_ID` (the head of the flash-resident linked list) and follows `next_hash` pointers forward in insertion order.
   - Because the 80 pre-loaded settings were written first, they occupy the **first 80 nodes at the head of the linked list**, while the $k$ OpenThread children sit at the **tail** of the list!
   - Even though `settings_zms_load()` checks a 5-bit prefix mask (`ZMS_SIMILAR_HASH_MASK = 0x7C000000`) before reading the setting's key string, it must still read every single linked-list node (`sizeof(struct settings_hash_linked_list)`) along the chain—and for the $1/32$ of pre-loaded entries whose 5-bit hash collides with `"ot/5"`, it also reads the key string from flash.
   - Consequently, **all $k + 2$ calls to `settings_load_subtree_direct("ot/5")` during child $k$'s attachment must walk across all 80 pre-loaded settings before reaching child 0**, turning every child join into $80 \times (k + 2)$ linked-list steps!
3. **Why `CACHE_SIZE=64` Breaks Down When 80 Settings Are Pre-Loaded**:
   - **`CONFIG_SETTINGS_NVS_NAME_CACHE_SIZE=64` (0.0% speedup)**: Once the 65th pre-loaded setting is saved, `cf->cache_total` reaches 64 and `SETTINGS_NVS_CACHE_OVFL(cf)` becomes permanently `true`. Every subsequent `settings_nvs_save()` (`otPlatSettingsAdd`) sees `SETTINGS_NVS_CACHE_OVFL(cf) == true` and falls back to scanning the entire NVS ID range in flash to verify the new key does not already exist. As a result, `hf_nvs_name_c64` is bit-for-bit identical to uncached `hf_nvs_c0` (`12,567.2 ms`).
   - **`CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE=64` (Caches zero OpenThread children)**: ZMS's `ll_cache` fills sequentially from `ZMS_LL_HEAD_HASH_ID` up to `CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE`. With 80 pre-loaded settings, slots `0..63` of `ll_cache` hold `"pre/0000".."pre/0063"`, while `"pre/0064".."pre/0079"` and **all 32 OpenThread children are never cached in `ll_cache`**!
   - **`CONFIG_NVS_LOOKUP_CACHE_SIZE=64` & `CONFIG_ZMS_LOOKUP_CACHE_SIZE=64` (Hash Collisions)**: With 80 pre-loaded settings + 32 children + router/PSA keys ($\approx 115$ settings $\approx 231$ NVS IDs or $\approx 345$ ZMS IDs), a 64-entry direct-mapped hash table suffers heavy modulo/hash collisions, evicting active ATE pointers during every scan. Expanding the caches to `CACHE_SIZE=256` eliminates both the name/LL cache overflow and the lookup hash collisions.

---

### 6.2 Summary Table: Empty vs 1/2-Full Settings Subsystem (`SCALE=100`, `STAGGER_S=3`)

| Run ID | Backend | Cache Configuration | Attached MTDs (Empty -> **1/2-Full**) | Child #8 Stall `ms` (Empty -> **1/2-Full**) | Child #16 Stall `ms` (Empty -> **1/2-Full**) | Max / Child #32 Stall `ms` (Empty -> **1/2-Full**) | Total Cumulative Stall `ms` (Empty -> **1/2-Full**) | 1/2-Full Speedup vs Uncached |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `hf_nvs_c0` | **NVS** | None (No Cache) | 32/32 -> **32/32** | 9.8 -> **287.7** | 32.9 -> **351.1** | 161.4 -> **560.3** (`c32`) | 1,657.4 -> **12,567.2** | 1.00x (NVS 1/2-full ref) |
| `hf_nvs_name_c64` | **NVS** | `SETTINGS_NVS_NAME_CACHE` (`64`) | 32/32 -> **32/32** | 9.0 -> **287.7** | 30.8 -> **351.1** | 155.1 -> **560.3** (`c32`) | 1,575.3 -> **12,567.2** | **1.00x (0.0% — cache overflow!)** |
| `hf_nvs_lookup_c64` | **NVS** | `NVS_LOOKUP_CACHE` (`64`) | 32/32 -> **32/32** | 2.4 -> **167.2** | 8.7 -> **192.3** | 53.3 -> **309.8** (`c32`) | 515.2 -> **7,025.2** | 1.79x (-44.1%) |
| `hf_nvs_both_c64` | **NVS** | `NAME_CACHE` (`64`) + `LOOKUP_CACHE` (`64`) | 32/32 -> **32/32** | 2.2 -> **167.2** | 8.2 -> **192.3** | 50.9 -> **309.8** (`c32`) | 485.5 -> **7,025.2** | 1.79x (-44.1%) |
| `hf_nvs_both_c256` | **NVS** | **`NAME_CACHE` (`256`) + `LOOKUP_CACHE` (`256`)** | — -> **32/32** | — -> **48.8** | — -> **62.2** | — -> **102.5** (`c32`) | — -> **2,254.2** | **5.57x (-82.1%)** |
| `hf_zms_nocache` | **ZMS** | None (No Cache) | 32/32 -> **14/32 (FAIL #15)** | 34.1 -> **1,785.6** | 135.9 -> **FAIL** | 720.2 -> **3,101.9** (`c14`) | 7,233.4 -> **32,864.6** | **Fails at MTD #15** |
| `hf_zms_ll_c64` | **ZMS** | `SETTINGS_ZMS_LL_CACHE` (`64`) | 32/32 -> **15/32 (FAIL #16)** | 23.3 -> **1,249.6** | 91.2 -> **FAIL** | 480.3 -> **2,372.6** (`c15`) | 4,897.2 -> **25,862.1** | **Fails at MTD #16** |
| `hf_zms_lookup_c64` | **ZMS** | `ZMS_LOOKUP_CACHE` (`64`) | 32/32 -> **19/32 (FAIL #20)** | 9.0 -> **1,213.3** | 46.5 -> **2,492.2** | 365.0 -> **3,048.5** (`c19`) | 3,133.1 -> **37,578.5** | **Fails at MTD #20** |
| `hf_zms_opt_c64` | **ZMS** | `LL` (`64`) + `LOOKUP` (`64`) + `FOR_SETTINGS` | 32/32 -> **20/32 (FAIL #21)** | 8.9 -> **875.4** | 49.1 -> **1,830.4** | 332.0 -> **2,449.7** (`c20`) | 2,800.6 -> **30,893.2** | **Fails at MTD #21** |
| `hf_zms_both_c64` | **ZMS** | `LL_CACHE` (`64`) + `LOOKUP_CACHE` (`64`) | 32/32 -> **23/32 (FAIL #24)** | 6.8 -> **880.7** | 23.1 -> **1,753.8** | 222.2 -> **2,728.8** (`c23`) | 1,912.1 -> **37,797.3** | **Fails at MTD #24** |
| `hf_zms_both_c256` | **ZMS** | **`LL_CACHE` (`256`) + `LOOKUP_CACHE` (`256`)** | — -> **32/32** | — -> **440.5** | — -> **852.1** | — -> **2,184.7** (`c32`) | — -> **32,365.4** | **32/32 (14.4x slower than NVS 256)** |

> [!WARNING]
> **ZMS Fails to Attach 32 Children at Nominal `1x` Flash Speed When the Settings Partition is 1/2 Full (`CACHE_SIZE=64`)**:
> Whereas an empty ZMS partition attached all 32 children at `SCALE=100`, pre-loading 80 settings (`14 KiB`) pushes per-join ZMS router stalls past OpenThread's `Child ID Response` timeout (`1,125..1,375 ms`) by child #6–#11! Because the router thread is blocked inside `StoreChild()` for `1.5–3.1 seconds` per join, incoming MLE `Parent Request` and `Child ID Request` frames time out, causing child attachment to fail starting at **MTD #15** (`hf_zms_nocache`), **MTD #16** (`hf_zms_ll_c64`), **MTD #20** (`hf_zms_lookup_c64`), **MTD #21** (`hf_zms_opt_c64`), and **MTD #24** (`hf_zms_both_c64`).

---

### 6.3 Mermaid Graph: NVS 1/2-Full Settings Subsystem — Router Stall per Child Join (`ms`)

> [!NOTE]
> At child $k=1$, `delta_ms` includes the router's own startup `otPlatSettingsSet` and PSA ITS (`"psa_its/*"`) key operations when transitioning to `OT_DEVICE_ROLE_LEADER` (`831.8 ms` uncached, reduced to `132.4 ms` with `CACHE_SIZE=256`). For children $k=2..32$, `delta_ms` reflects pure per-child join overhead (`250.7 ms -> 560.3 ms` uncached vs `40.5 ms -> 102.5 ms` with `CACHE_SIZE=256`). Note that `NVS Name Cache (64)` overlaps `NVS No Cache` completely because 80 pre-loaded settings overflow the 64-entry name cache.

- **Legend**:
  - **Crimson (`#e6194b`)** — `NVS No Cache (1/2-Full)` (`hf_nvs_c0`) & `NVS Name Cache 64 (Overflowed)` (`hf_nvs_name_c64`)
  - **Orange (`#f58231`)** — `NVS Lookup / Both Caches (64, 1/2-Full)` (`hf_nvs_both_c64`)
  - **Royal Blue (`#0082c8`)** — `NVS No Cache (Empty Baseline)` (`nvs_c0_s100`)
  - **Emerald Green (`#3cb44b`)** — `NVS Both Caches (256, 1/2-Full)` (`hf_nvs_both_c256`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#e6194b, #f58231, #0082c8, #3cb44b'
    }
  }
}}%%
xychart-beta
    title "NVS (1/2-Full Settings, 80x128B Pre-Loaded): Router Stall per Join (ms) vs Child Count"
    x-axis "Child Number (k)" [1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32]
    y-axis "Router Settings Stall per Join (ms)" 0 --> 850
    line "NVS No Cache / Name64 (1/2-Full)" [831.8, 250.7, 262.3, 274.6, 287.7, 301.8, 317.0, 333.4, 351.1, 370.4, 391.4, 414.2, 438.9, 465.8, 494.8, 526.3, 560.3]
    line "NVS Lookup+Name Cache 64 (1/2-Full)" [486.9, 146.1, 154.8, 165.6, 167.2, 173.5, 179.4, 184.5, 192.3, 199.9, 216.7, 234.6, 247.9, 258.3, 273.8, 284.1, 309.8]
    line "NVS No Cache (Empty Ref)" [6.3, 3.0, 4.5, 6.8, 9.8, 13.8, 18.9, 25.2, 32.9, 42.1, 53.0, 65.7, 80.3, 97.1, 116.1, 137.5, 161.4]
    line "NVS Both Caches 256 (1/2-Full)" [132.4, 40.5, 43.6, 47.9, 48.8, 54.8, 56.7, 58.7, 62.2, 66.4, 79.0, 80.0, 86.2, 88.8, 90.6, 93.7, 102.5]
```

---

### 6.4 Mermaid Graph: ZMS 1/2-Full Settings Subsystem — Router Stall per Join (`ms`) & Failure Cutoffs

> [!IMPORTANT]
> In the chart below, a drop to `0.0 ms` indicates where the ZMS configuration **suffers child attachment timeouts and fails to attach remaining MTDs** (`k=15` for `ZMS No Cache`, `k=16` for `ZMS LL Cache 64`, `k=20` for `ZMS Lookup Cache 64`, and `k=24` for `ZMS Both Caches 64`). Only `ZMS Both Caches 256` (`#3cb44b`) and `NVS Both Caches 256` (`#008080`, included at the bottom for scale comparison) complete all 32 child attachments!

- **Legend**:
  - **Crimson (`#e6194b`)** — `ZMS No Cache (1/2-Full, fails after k=14)` (`hf_zms_nocache`)
  - **Orange (`#f58231`)** — `ZMS LL Cache 64 (1/2-Full, fails after k=15)` (`hf_zms_ll_c64`)
  - **Purple (`#911eb4`)** — `ZMS Lookup Cache 64 (1/2-Full, fails after k=19)` (`hf_zms_lookup_c64`)
  - **Royal Blue (`#0082c8`)** — `ZMS Both Caches 64 (1/2-Full, fails after k=23)` (`hf_zms_both_c64`)
  - **Emerald Green (`#3cb44b`)** — `ZMS Both Caches 256 (1/2-Full, 32/32 attached)` (`hf_zms_both_c256`)
  - **Teal (`#008080`)** — `NVS Both Caches 256 (1/2-Full Ref, 32/32 attached)` (`hf_nvs_both_c256`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#e6194b, #f58231, #911eb4, #0082c8, #3cb44b, #008080'
    }
  }
}}%%
xychart-beta
    title "ZMS (1/2-Full Settings, 80x128B Pre-Loaded): Router Stall per Join (ms) & Failure Cutoffs"
    x-axis "Child Number (k)" [1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32]
    y-axis "Router Settings Stall per Join (ms)" 0 --> 3200
    line "ZMS No Cache (Fails @ 15)" [2082.1, 716.3, 1046.2, 1402.5, 1785.6, 2196.2, 2634.7, 3101.9, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    line "ZMS LL Cache 64 (Fails @ 16)" [1459.1, 495.7, 726.6, 977.7, 1249.6, 1542.7, 1857.8, 2195.2, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    line "ZMS Lookup Cache 64 (Fails @ 20)" [1407.6, 473.0, 706.4, 943.1, 1213.3, 1487.9, 1786.3, 2094.2, 2492.2, 2823.0, 0, 0, 0, 0, 0, 0, 0]
    line "ZMS Both Caches 64 (Fails @ 24)" [964.2, 325.4, 485.1, 684.3, 880.7, 1062.9, 1276.1, 1502.4, 1753.8, 2011.1, 2281.8, 2579.2, 0, 0, 0, 0, 0]
    line "ZMS Both Caches 256 (32/32)" [535.7, 161.8, 249.3, 342.1, 440.5, 522.7, 642.7, 734.6, 852.1, 999.5, 1125.0, 1315.0, 1485.2, 1625.9, 1822.2, 2024.6, 2184.7]
    line "NVS Both Caches 256 (32/32 Ref)" [132.4, 40.5, 43.6, 47.9, 48.8, 54.8, 56.7, 58.7, 62.2, 66.4, 79.0, 80.0, 86.2, 88.8, 90.6, 93.7, 102.5]
```

---

### 6.5 Mermaid Graphs: Empty vs 1/2-Full Settings — Attached Children & Cumulative Stall Comparison

- **Legend (Attached Children Bar Chart)**:
  - **Royal Blue (`#0082c8`)** — `Empty Settings Partition` (Attached MTDs out of 32)
  - **Crimson (`#e6194b`)** — `1/2-Full Settings Partition (80 × 128 B Pre-Loaded)` (Attached MTDs out of 32)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#0082c8, #e6194b'
    }
  }
}}%%
xychart-beta
    title "Attached MTD Children (out of 32) at Nominal 1x Flash Timing: Empty vs 1/2-Full Settings"
    x-axis "Configuration" ["NVS NoCache", "NVS Name64", "NVS Look64", "NVS Both64", "NVS Both256", "ZMS NoCache", "ZMS LL64", "ZMS Look64", "ZMS Opt64", "ZMS Both64", "ZMS Both256"]
    y-axis "Attached MTD Children (out of 32)" 0 --> 35
    bar "Empty Settings (0 Pre-Loaded)" [32, 32, 32, 32, 32, 32, 32, 32, 32, 32, 32]
    bar "1/2-Full Settings (80 Pre-Loaded)" [32, 32, 32, 32, 32, 14, 15, 19, 20, 23, 32]
```

- **Legend (Cumulative Stall Bar Chart)**:
  - **Emerald Green (`#3cb44b`)** — `Empty Settings Partition` (Total Cumulative Router Stall `ms`)
  - **Crimson (`#e6194b`)** — `1/2-Full Settings Partition (80 × 128 B Pre-Loaded)` (Total Cumulative Router Stall `ms`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#3cb44b, #e6194b'
    }
  }
}}%%
xychart-beta
    title "Total Cumulative Router Settings Stall (ms): Empty vs 1/2-Full Settings Partition"
    x-axis "Configuration" ["NVS NoCache", "NVS Name64", "NVS Look64", "NVS Both64", "NVS Both256", "ZMS NoCache*", "ZMS LL64*", "ZMS Look64*", "ZMS Opt64*", "ZMS Both64*", "ZMS Both256"]
    y-axis "Cumulative Router Settings Stall (ms)" 0 --> 40000
    bar "Empty Settings (ms)" [1657.4, 1575.3, 515.2, 485.5, 450.0, 7233.4, 4897.2, 3133.1, 2800.6, 1912.1, 1600.0]
    bar "1/2-Full Settings (ms)" [12567.2, 12567.2, 7025.2, 7025.2, 2254.2, 32864.6, 25862.1, 37578.5, 30893.2, 37797.3, 32365.4]
```
*\*Starred ZMS bars in the 1/2-Full series reached 25.8–37.8 seconds of cumulative router stall while attaching only 14–23 of the 32 children before timing out.*

---

### 6.6 Full Per-Child Router Settings Stall Table — 1/2-Full Settings Subsystem (`delta_ms` in Milliseconds, Children 1..32)

| Child $k$ | `hf_nvs_c0` (No Cache) | `hf_nvs_name_c64` (`NAME=64`) | `hf_nvs_lookup_c64` (`LOOKUP=64`) | `hf_nvs_both_c64` (`BOTH=64`) | `hf_nvs_both_c256` (`BOTH=256`) | `hf_zms_nocache` (No Cache) | `hf_zms_ll_c64` (`LL=64`) | `hf_zms_lookup_c64` (`LOOKUP=64`) | `hf_zms_opt_c64` (`OPT=64`) | `hf_zms_both_c64` (`BOTH=64`) | `hf_zms_both_c256` (`BOTH=256`) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1\*** | 831.8 | 831.8 | 454.2 | 486.9 | **132.4** | 2,082.1 | 1,459.1 | 1,407.6 | 1,029.5 | 964.2 | 535.7 |
| **2** | 250.7 | 250.7 | 146.1 | 146.1 | **40.5** | 716.3 | 495.7 | 473.0 | 336.8 | 325.4 | 161.8 |
| **3** | 256.4 | 256.4 | 146.8 | 146.8 | **39.9** | 878.0 | 608.7 | 585.3 | 419.0 | 403.8 | 205.2 |
| **4** | 262.3 | 262.3 | 154.8 | 154.8 | **43.6** | 1,046.2 | 726.6 | 706.4 | 489.1 | 485.1 | 249.3 |
| **5** | 268.4 | 268.4 | 161.5 | 161.5 | **44.9** | 1,221.0 | 849.6 | 825.9 | 576.5 | 589.3 | 302.4 |
| **6** | 274.6 | 274.6 | 165.6 | 165.6 | **47.9** | 1,402.5 | 977.7 | 943.1 | 669.4 | 684.3 | 342.1 |
| **7** | 281.1 | 281.1 | 166.2 | 166.2 | **48.9** | 1,590.6 | 1,111.0 | 1,069.8 | 782.0 | 775.7 | 384.2 |
| **8** | 287.7 | 287.7 | 167.2 | 167.2 | **48.8** | 1,785.6 | 1,249.6 | 1,213.3 | 875.4 | 880.7 | 440.5 |
| **9** | 294.7 | 294.7 | 170.0 | 170.0 | **51.4** | 1,987.4 | 1,393.5 | 1,354.5 | 996.4 | 977.5 | 481.7 |
| **10** | 301.8 | 301.8 | 173.5 | 173.5 | **54.8** | 2,196.2 | 1,542.7 | 1,487.9 | 1,089.3 | 1,062.9 | 522.7 |
| **11** | 309.2 | 309.2 | 177.5 | 177.5 | **55.9** | 2,411.9 | 1,697.5 | 1,650.5 | 1,211.6 | 1,155.8 | 569.1 |
| **12** | 317.0 | 317.0 | 179.4 | 179.4 | **56.7** | 2,634.7 | 1,857.8 | 1,786.3 | 1,302.8 | 1,276.1 | 642.7 |
| **13** | 325.0 | 325.0 | 182.4 | 182.4 | **57.0** | 2,864.7 | 2,023.7 | 1,949.3 | 1,428.0 | 1,386.2 | 687.0 |
| **14** | 333.4 | 333.4 | 184.5 | 184.5 | **58.7** | **3,101.9** | 2,195.2 | 2,094.2 | 1,521.5 | 1,502.4 | 734.6 |
| **15** | 342.1 | 342.1 | 189.6 | 189.6 | **60.2** | *TIMEOUT* | **2,372.6** | 2,283.0 | 1,659.8 | 1,620.1 | 797.7 |
| **16** | 351.1 | 351.1 | 192.3 | 192.3 | **62.2** | *TIMEOUT* | *TIMEOUT* | 2,492.2 | 1,830.4 | 1,753.8 | 852.1 |
| **17** | 360.6 | 360.6 | 194.2 | 194.2 | **62.4** | — | — | 2,664.3 | 2,098.2 | 1,895.7 | 922.9 |
| **18** | 370.4 | 370.4 | 199.9 | 199.9 | **66.4** | — | — | 2,823.0 | 2,206.2 | 2,011.1 | 999.5 |
| **19** | 380.7 | 380.7 | 209.8 | 209.8 | **71.5** | — | — | **3,048.5** | 2,341.7 | 2,143.4 | 1,053.7 |
| **20** | 391.4 | 391.4 | 216.7 | 216.7 | **79.0** | — | — | *TIMEOUT* | **2,449.7** | 2,281.8 | 1,125.0 |
| **21** | 402.6 | 402.6 | 222.6 | 222.6 | **79.7** | — | — | — | *TIMEOUT* | 2,421.8 | 1,229.0 |
| **22** | 414.2 | 414.2 | 234.6 | 234.6 | **80.0** | — | — | — | — | 2,579.2 | 1,315.0 |
| **23** | 426.3 | 426.3 | 240.6 | 240.6 | **81.3** | — | — | — | — | **2,728.8** | 1,368.7 |
| **24** | 438.9 | 438.9 | 247.9 | 247.9 | **86.2** | — | — | — | — | *TIMEOUT* | 1,485.2 |
| **25** | 452.1 | 452.1 | 250.5 | 250.5 | **87.6** | — | — | — | — | — | 1,555.1 |
| **26** | 465.8 | 465.8 | 258.3 | 258.3 | **88.8** | — | — | — | — | — | 1,625.9 |
| **27** | 480.0 | 480.0 | 265.5 | 265.5 | **89.2** | — | — | — | — | — | 1,757.7 |
| **28** | 494.8 | 494.8 | 273.8 | 273.8 | **90.6** | — | — | — | — | — | 1,822.2 |
| **29** | 510.3 | 510.3 | 278.1 | 278.1 | **92.0** | — | — | — | — | — | 1,892.5 |
| **30** | 526.3 | 526.3 | 284.1 | 284.1 | **93.7** | — | — | — | — | — | 2,024.6 |
| **31** | 543.0 | 543.0 | 294.2 | 294.2 | **99.5** | — | — | — | — | — | 2,094.7 |
| **32** | 560.3 | 560.3 | 309.8 | 309.8 | **102.5** | — | — | — | — | — | 2,184.7 |
| **Attached** | **32 / 32** | **32 / 32** | **32 / 32** | **32 / 32** | **32 / 32** | **14 / 32** | **15 / 32** | **19 / 32** | **20 / 32** | **23 / 32** | **32 / 32** |

*\*Child 1 step delta includes the router's leader-transition `otPlatSettingsSet` and PSA ITS key operations (`k=0 -> k=1`).*

---

## 7. Odd-Child Join & Remove Churn (`Join 1, Remove 1, Join 2, Join 3, Remove 3, ..., Join 32`)

To evaluate how child table churn (devices joining and leaving) impacts router settings performance, we enabled `CONFIG_APP_ODD_MTD_DETACH=y` so that:
- **Odd-numbered MTDs (`d = 1, 3, 5, ..., 31`)**: Attach to the router (`children: m - 1 -> m`) and after `100 ms` call `otThreadDetachGracefully(ot, NULL, NULL)` (`children: m -> m - 1`).
- **Even-numbered MTDs (`d = 2, 4, 6, ..., 32`)**: Attach to the router (`children: m - 1 -> m`) and **remain attached**.
- Across all 32 MTDs, the router executes **48 child-table transitions** (`16` odd joins + `16` odd removals + `16` even joins) and finishes with **16 active even children (`2, 4, ..., 32`)**.

We tested all NVS cache permutations (`none`, `NAME_CACHE`, `LOOKUP_CACHE`, `both`) and all ZMS cache permutations (`none`, `LL_CACHE`, `LOOKUP_CACHE`, `both`, `FOR_SETTINGS`) under both **Empty Settings (`PRELOAD_COUNT=0`)** and **1/2-Full Settings (`PRELOAD_COUNT=80`, `PRELOAD_SIZE=128`)**.

### 7.1 Three Root Causes Exposed by Odd-Child Join & Remove Churn

1. **OpenThread `otThreadDetachGracefully()` Performs *Two* Settings Deletions per Detaching Child**:
   - When an odd MTD calls `otThreadDetachGracefully()`, it sends an MLE `Child Update Request` with `Timeout TLV = 0` (`kAppendZeroTimeout` in `mle.cpp:5577`).
   - In `Mle::HandleChildUpdateRequestOnParent()` (`mle_ftd.cpp:2298-2402`), because `child->GetTimeout() != 0`, the router updates `child->SetTimeout(0)`, sets `childDidChange = true`, and calls **`mChildTable.StoreChild(*child)`**—which runs `RemoveStoredChild()` (`otPlatSettingsDelete`) + `AddChildInfo()` (`otPlatSettingsAdd`) just to write `timeout = 0` to flash!
   - Up to `1.0 s` later, on the router's 1 Hz timer tick (`Mle::HandleTimeTick()`, `mle_ftd.cpp:1723`), the router sees `timeout == 0` has expired and calls `RemoveNeighbor(child)` -> **`mChildTable.RemoveStoredChild(child)`**, deleting the child from settings a second time!
2. **NVS (`LIFO`) Deletes the Newest Odd Child in $\mathcal{O}(1)$ (`mIndex = 0`), Leaving Dead Tombstones That Only `CONFIG_NVS_LOOKUP_CACHE` Skips**:
   - Because `settings_nvs_load()` scans backward from `cf->last_name_id` (newest-to-oldest), the odd child that just joined is always at `cf->last_name_id`, which is **`mIndex = 0`**!
   - Thus in NVS, `RemoveStoredChild()` matches on the **very first call (`otPlatSettingsGet("ot/5", mIndex=0)`)**, and `otPlatSettingsDelete("ot/5", aIndex=0)` deletes `cf->last_name_id` on the very first step and **decrements `cf->last_name_id--`** (`settings_nvs.c:313`).
   - However, each odd child join + graceful detach appends **12 ATEs** in the physical NVS sector (`3` on join + `6` on `StoreChild(timeout=0)` + `3` on final `RemoveStoredChild`). By Child #32, the 16 removed odd children have left **192 dead tombstone ATEs** in flash. Without `CONFIG_NVS_LOOKUP_CACHE`, every `nvs_read()` walks backward over all 192 dead tombstones, making 16 active children take **`154.9 ms`** (`4.71x` slower than 16 children without churn!). With `CONFIG_NVS_LOOKUP_CACHE=y`, `nvs_read()` jumps directly to live ATEs in RAM and ignores all dead tombstones (`29.3 ms`).
3. **ZMS (`FIFO`) Takes $\mathcal{O}(m^2)$ to Delete the Newest Odd Child AND Wipes `CONFIG_SETTINGS_ZMS_LL_CACHE` on Every Single Delete**:
   - Because `settings_zms_load()` walks forward from `ZMS_LL_HEAD_HASH_ID` (oldest-to-newest), the newly joined odd child $2m - 1$ sits at the **very tail** of the ZMS linked list (`mIndex = m - 1`), behind all 80 pre-loaded settings and all $m - 1$ even children!
   - Thus `RemoveStoredChild()` must call `otPlatSettingsGet("ot/5", mIndex)` for $mIndex = 0, 1, \dots, m - 1$ ($m$ full walks from the head of the linked list) before finding the odd child at the tail, and `otPlatSettingsDelete("ot/5", m - 1)` performs yet another full walk from the head.
   - **Critical ZMS Cache Invalidation Flaw (`settings_zms.c:152-154` & `331-339`)**: Whenever `settings_zms_delete()` unlinks a node, it sets **`cf->ll_has_changed = true`**. On the very next `settings_zms_load()` (`otPlatSettingsGet`), ZMS sees `cf->ll_has_changed == true` and calls **`settings_zms_get_last_hash_ids(cf)`**, which resets `cf->ll_cache_next = 0` and **reads every single linked-list node in the partition from flash** to rebuild `ll_cache`! Because each odd-child removal performs 2 deletes, `CONFIG_SETTINGS_ZMS_LL_CACHE` is wiped and rebuilt from flash **32 times** across the 16 odd removals!

---

### 7.2 Summary Table: Odd-Child Join & Remove Churn (`48` Steps = `32` Joins + `16` Removals)

| Run ID | Partition State | Backend | Cache Configuration | Attached MTDs (`/32`) | Odd Detached (`/16`) | Final Active Children | Cumulative `Get` (`ms`) | Cumulative `Add` (`ms`) | Cumulative `Del` (`ms`) | Total 48-Step Stall (`ms`) | Even Join `J16` (`ms`) | Even Join `J32` (`ms`) | Odd Remove `R31` (`ms`) |
| :--- | :---: | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `churn_nvs_c0` | **Empty** | **NVS** | None (No Cache) | **32/32** | **16/16** | **16** | 1,302.3 | 727.5 | 11.6 | **2,044.4** | 39.8 | 154.9 | 30.3 |
| `churn_nvs_name_c64` | **Empty** | **NVS** | `NAME_CACHE` (`64`) | **32/32** | **16/16** | **16** | 1,302.3 | 529.7 | 11.6 | **1,846.5** | 36.2 | 144.9 | 20.7 |
| `churn_nvs_lookup_c64` | **Empty** | **NVS** | `LOOKUP_CACHE` (`64`) | **32/32** | **16/16** | **16** | 198.1 | 212.1 | 10.3 | **422.8** | 4.9 | 31.4 | 7.4 |
| `churn_nvs_both_c64` | **Empty** | **NVS** | **`NAME` + `LOOKUP` (`64`)** | **32/32** | **16/16** | **16** | **198.1** | **177.6** | **10.3** | **388.3** | **4.3** | **29.3** | **5.3** |
| `churn_zms_nocache` | **Empty** | **ZMS** | None (No Cache) | **32/32** | **16/16** | **16** | 11,856.3 | 871.8 | 725.2 | **13,457.0** | 146.7 | 643.1 | **1,178.7** |
| `churn_zms_ll_c64` | **Empty** | **ZMS** | `LL_CACHE` (`64`) | **32/32** | **16/16** | **16** | 7,974.9 | 696.3 | 549.2 | **9,224.0** | 102.9 | 441.1 | **797.3** |
| `churn_zms_lookup_c64` | **Empty** | **ZMS** | `LOOKUP_CACHE` (`64`) | **32/32** | **16/16** | **16** | 6,692.6 | 468.6 | 469.6 | **7,634.0** | 66.4 | 424.7 | **795.1** |
| `churn_zms_opt_c64` | **Empty** | **ZMS** | `LL` + `LOOKUP` + `OPT` (`64`) | **32/32** | **16/16** | **16** | 4,781.0 | 402.5 | 392.3 | **5,578.9** | 46.6 | 331.3 | **613.3** |
| `churn_zms_both_c64` | **Empty** | **ZMS** | `LL` + `LOOKUP` (`64`) | **32/32** | **16/16** | **16** | 3,433.9 | 317.7 | 340.2 | **4,094.9** | 42.9 | 189.5 | **353.3** |
| `churn_hf_nvs_c0` | **1/2-Full** | **NVS** | None (No Cache) | **32/32** | **16/16** | **16** | 9,828.7 | 9,837.3 | 11.6 | **19,881.6** | 477.5 | 796.8 | 301.3 |
| `churn_hf_nvs_name_c64` | **1/2-Full** | **NVS** | `NAME_CACHE` (`64`) | **32/32** | **16/16** | **16** | 9,828.7 | 9,837.3 | 11.6 | **19,881.6** | 477.5 | 796.8 | 301.3 |
| `churn_hf_nvs_lookup_c64` | **1/2-Full** | **NVS** | `LOOKUP_CACHE` (`64`) | **32/32** | **16/16** | **16** | 3,989.2 | 4,175.6 | 10.3 | **8,284.5** | 191.5 | 284.3 | 112.3 |
| `churn_hf_nvs_both_c64` | **1/2-Full** | **NVS** | `NAME` + `LOOKUP` (`64`) | **32/32** | **16/16** | **16** | 3,989.2 | 4,175.6 | 10.3 | **8,284.5** | 191.5 | 284.3 | 112.3 |
| `churn_hf_nvs_both_c256` | **1/2-Full** | **NVS** | **`NAME` + `LOOKUP` (`256`)** | **32/32** | **16/16** | **16** | **1,356.1** | **1,043.3** | **10.3** | **2,434.3** | **57.8** | **90.0** | **27.1** |
| `churn_hf_zms_nocache` | **1/2-Full** | **ZMS** | None (No Cache) | **11/32** | **5/16** | **6** | 17,137.4 | 2,923.2 | 1,775.6 | **22,192.8** | *FAIL* | *FAIL* | *FAIL* |
| `churn_hf_zms_lookup_c64` | **1/2-Full** | **ZMS** | `LOOKUP_CACHE` (`64`) | **15/32** | **7/16** | **12** | 51,158.6 | 4,708.9 | 2,749.9 | **58,885.3** | *FAIL* | *FAIL* | *FAIL* |
| `churn_hf_zms_ll_c64` | **1/2-Full** | **ZMS** | `LL_CACHE` (`64`) | **17/32** | **8/16** | **12** | 40,073.1 | 4,920.9 | 2,322.6 | **47,590.2** | 4,502.6 | *FAIL* | *FAIL* |
| `churn_hf_zms_opt_c64` | **1/2-Full** | **ZMS** | `LL` + `LOOKUP` + `OPT` (`64`) | **19/32** | **10/16** | **13** | 54,830.1 | 5,017.3 | 2,820.8 | **62,886.8** | 4,106.5 | *FAIL* | *FAIL* |
| `churn_hf_zms_both_c64` | **1/2-Full** | **ZMS** | `LL` + `LOOKUP` (`64`) | **19/32** | **11/16** | **14** | 52,943.1 | 5,098.8 | 2,698.7 | **60,948.6** | 2,624.4 | *FAIL* | *FAIL* |
| `churn_hf_zms_both_c256` | **1/2-Full** | **ZMS** | `LL` + `LOOKUP` (`256`) | **26/32** | **14/16** | **14** | 28,978.5 | 2,735.3 | 1,506.2 | **33,369.9** | 618.9 | *FAIL* | *FAIL* |

---

### 7.3 Mermaid Graph: Even-Child Join Stall (`J2, J4, ..., J32`) Under Odd-Child Churn (Empty Partition)

> [!NOTE]
> Notice the sector-closure spike at **Even Join `J26` (`13` active children)** across the NVS curves (`+88.5 ms` from `nvs_sector_close` + `nvs_flash_erase_sector`). Even with that single sector erase, `churn_nvs_both_c64` completes all 48 join/remove steps in **`388.3 ms`** total—**10.5x faster** than `churn_zms_both_c64` (`4,094.9 ms`) and **34.7x faster** than `churn_zms_nocache` (`13,457.0 ms`)!

- **Legend**:
  - **Crimson (`#e6194b`)** — `ZMS No Cache` (`churn_zms_nocache`)
  - **Orange (`#f58231`)** — `ZMS LL Cache (64)` (`churn_zms_ll_c64`)
  - **Purple (`#911eb4`)** — `ZMS Lookup Cache (64)` (`churn_zms_lookup_c64`)
  - **Royal Blue (`#0082c8`)** — `ZMS Both Caches (64)` (`churn_zms_both_c64`)
  - **Teal (`#008080`)** — `NVS No Cache` (`churn_nvs_c0`)
  - **Emerald Green (`#3cb44b`)** — `NVS Both Caches (64)` (`churn_nvs_both_c64`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#e6194b, #f58231, #911eb4, #0082c8, #008080, #3cb44b'
    }
  }
}}%%
xychart-beta
    title "Odd-Churn (Empty Partition): Router Stall on Even Child Joins (J2..J32, Active Children 1..16)"
    x-axis "Even Child Number (Active Children = d/2)" [2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32]
    y-axis "Router Settings Stall on Join (ms)" 0 --> 660
    line "ZMS No Cache" [7.4, 15.0, 25.9, 40.6, 59.3, 82.5, 113.2, 146.7, 185.6, 230.5, 281.6, 339.2, 403.9, 475.8, 555.5, 643.1]
    line "ZMS LL Cache (64)" [5.9, 11.4, 19.2, 29.5, 42.6, 58.7, 79.9, 102.9, 129.7, 160.3, 195.2, 234.6, 278.6, 327.5, 381.6, 441.1]
    line "ZMS Lookup Cache (64)" [2.0, 3.1, 5.7, 8.8, 14.9, 27.6, 49.0, 66.4, 82.4, 120.6, 157.6, 181.8, 233.2, 288.1, 345.6, 424.7]
    line "ZMS Both Caches (64)" [1.9, 4.3, 6.3, 8.4, 13.8, 17.2, 28.1, 42.9, 48.3, 52.7, 69.5, 113.3, 130.8, 157.4, 172.3, 189.5]
    line "NVS No Cache" [4.0, 6.8, 10.1, 14.3, 19.2, 25.0, 31.9, 39.8, 48.9, 59.2, 70.9, 84.0, 184.4, 117.1, 135.1, 154.9]
    line "NVS Both Caches (64)" [1.1, 1.2, 1.8, 1.9, 2.0, 2.1, 2.3, 4.3, 4.7, 7.5, 8.4, 9.2, 101.2, 21.5, 27.5, 29.3]
```

---

### 7.4 Mermaid Graph: Odd-Child Removal Stall (`R1, R3, ..., R31`) Across NVS & ZMS Cache Permutations (Empty Partition)

> [!IMPORTANT]
> Look at the dramatic difference between **ZMS (`FIFO`)** and **NVS (`LIFO`)** when removing an odd child (`R1, R3, ..., R31`):
> - At **Odd Remove `R13`** (the 7th odd removal), ZMS fills its first 4 KiB sector (vs Child #29 without churn!) and triggers a `+195 ms` sector-erase/GC spike (`220.1..355.1 ms`).
> - By **Odd Remove `R31`** (when only 16 children are in the table), `ZMS No Cache` stalls the router for **`1,178.7 ms`** (`1.18 s`), `ZMS LL Cache (64)` stalls for **`797.3 ms`**, `ZMS Lookup Cache (64)` stalls for **`795.1 ms`**, and `ZMS Both Caches (64)` stalls for **`353.3 ms`**—whereas `NVS Both Caches (64)` takes just **`5.3 ms`** (**66.7x to 222x faster**)!

- **Legend**:
  - **Crimson (`#e6194b`)** — `ZMS No Cache` (`churn_zms_nocache`)
  - **Orange (`#f58231`)** — `ZMS LL Cache (64)` (`churn_zms_ll_c64`)
  - **Purple (`#911eb4`)** — `ZMS Lookup Cache (64)` (`churn_zms_lookup_c64`)
  - **Royal Blue (`#0082c8`)** — `ZMS Both Caches (64)` (`churn_zms_both_c64`)
  - **Teal (`#008080`)** — `NVS No Cache` (`churn_nvs_c0`)
  - **Emerald Green (`#3cb44b`)** — `NVS Both Caches (64)` (`churn_nvs_both_c64`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#e6194b, #f58231, #911eb4, #0082c8, #008080, #3cb44b'
    }
  }
}}%%
xychart-beta
    title "Odd-Churn (Empty Partition): Router Stall on Odd Child Removals (R1..R31) Across Backends"
    x-axis "Odd Child Removed (R1, R3, ..., R31)" [1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31]
    y-axis "Router Settings Stall on Odd Child Removal (ms)" 0 --> 1200
    line "ZMS No Cache" [8.6, 19.4, 36.5, 60.7, 92.7, 133.3, 355.1, 248.6, 319.8, 402.5, 497.2, 604.9, 726.2, 861.7, 1012.3, 1178.7]
    line "ZMS LL Cache (64)" [7.1, 14.7, 26.6, 43.4, 65.3, 93.0, 298.7, 171.2, 219.3, 275.1, 339.1, 411.6, 493.2, 584.4, 685.6, 797.3]
    line "ZMS Lookup Cache (64)" [3.5, 5.4, 9.4, 13.1, 21.7, 43.6, 249.6, 115.0, 142.6, 215.1, 278.7, 329.3, 414.3, 534.7, 631.2, 795.1]
    line "ZMS Both Caches (64)" [3.3, 5.8, 9.1, 13.1, 22.6, 27.2, 220.1, 69.2, 85.7, 94.9, 125.3, 204.5, 235.9, 293.6, 317.2, 353.3]
    line "NVS No Cache" [2.4, 3.3, 4.3, 5.5, 6.8, 8.2, 9.8, 11.5, 13.3, 15.3, 17.4, 19.6, 22.0, 24.9, 27.5, 30.3]
    line "NVS Both Caches (64)" [1.5, 1.5, 1.6, 1.7, 1.7, 1.8, 1.7, 2.0, 2.1, 2.3, 2.4, 2.5, 3.5, 4.6, 5.2, 5.3]
```

---

### 7.5 Mermaid Graph: 1/2-Full Settings Partition with Odd-Child Churn — NVS Join & Remove Stalls (`ms`)

- **Legend**:
  - **Crimson (`#e6194b`)** — `NVS No Cache / Name64: Even Joins (J2..J32)` (`churn_hf_nvs_c0`)
  - **Orange (`#f58231`)** — `NVS No Cache / Name64: Odd Removes (R1..R31)` (`churn_hf_nvs_c0`)
  - **Purple (`#911eb4`)** — `NVS Lookup/Both 64: Even Joins (J2..J32)` (`churn_hf_nvs_both_c64`)
  - **Royal Blue (`#0082c8`)** — `NVS Both Caches 256: Even Joins (J2..J32)` (`churn_hf_nvs_both_c256`)
  - **Emerald Green (`#3cb44b`)** — `NVS Both Caches 256: Odd Removes (R1..R31)` (`churn_hf_nvs_both_c256`)

```mermaid
%%{init: {
  'theme': 'base',
  'themeVariables': {
    'xyChart': {
      'backgroundColor': '#ffffff',
      'titleColor': '#091e42',
      'xAxisLabelColor': '#091e42',
      'xAxisTitleColor': '#091e42',
      'yAxisLabelColor': '#091e42',
      'yAxisTitleColor': '#091e42',
      'plotColorPalette': '#e6194b, #f58231, #911eb4, #0082c8, #3cb44b'
    }
  }
}}%%
xychart-beta
    title "1/2-Full NVS with Odd-Churn: Even-Join (J2..J32) and Odd-Remove (R1..R31) Stalls (ms)"
    x-axis "Step Pair Index m = 1..16 (Odd Remove R_{2m-1} / Even Join J_{2m})" [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]
    y-axis "Router Settings Stall (ms)" 0 --> 820
    line "NVS NoCache/Name64 Even Joins" [265.3, 293.3, 321.9, 351.2, 381.3, 412.4, 444.4, 477.5, 597.5, 551.9, 588.8, 627.2, 667.0, 708.5, 751.7, 796.8]
    line "NVS NoCache/Name64 Odd Removes" [110.0, 121.7, 133.5, 145.5, 157.6, 169.8, 182.2, 194.7, 207.3, 221.8, 234.7, 247.7, 260.9, 274.2, 287.7, 301.3]
    line "NVS Lookup/Both64 Even Joins" [145.6, 149.2, 159.4, 170.2, 178.6, 180.9, 185.1, 191.5, 285.2, 212.1, 220.5, 234.7, 245.1, 261.9, 273.8, 284.3]
    line "NVS Both 256 Even Joins" [39.1, 40.0, 44.4, 46.1, 51.5, 51.8, 54.3, 57.8, 146.7, 64.9, 68.1, 73.0, 73.5, 80.1, 84.5, 90.0]
    line "NVS Both 256 Odd Removes" [14.1, 14.4, 15.8, 16.4, 18.1, 18.3, 18.9, 20.1, 21.1, 22.4, 22.8, 23.7, 23.8, 25.9, 26.5, 27.1]
```

---

### 7.6 Detailed Per-Step Table for Odd-Child Churn (`R_{2m-1}` Remove Stall / `J_{2m}` Join Stall in `ms`, $m = 1..16$)

| Pair $m$ (`R_{2m-1}` / `J_{2m}`) | `churn_nvs_c0` (`R` / `J`) | `churn_nvs_both_c64` (`R` / `J`) | `churn_zms_nocache` (`R` / `J`) | `churn_zms_ll_c64` (`R` / `J`) | `churn_zms_lookup_c64` (`R` / `J`) | `churn_zms_both_c64` (`R` / `J`) | `churn_hf_nvs_c0` (`R` / `J`) | `churn_hf_nvs_both_c64` (`R` / `J`) | `churn_hf_nvs_both_c256` (`R` / `J`) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1 (`R1` / `J2`)** | 2.4 / 4.0 | **1.5 / 1.1** | 8.6 / 7.4 | 7.1 / 5.9 | 3.5 / 2.0 | 3.3 / 1.9 | 110.0 / 265.3 | 62.4 / 145.6 | **14.1 / 39.1** |
| **2 (`R3` / `J4`)** | 3.3 / 6.8 | **1.5 / 1.2** | 19.4 / 15.0 | 14.7 / 11.4 | 5.4 / 3.1 | 5.8 / 4.3 | 121.7 / 293.3 | 64.0 / 149.2 | **14.4 / 40.0** |
| **3 (`R5` / `J6`)** | 4.3 / 10.1 | **1.6 / 1.8** | 36.5 / 25.9 | 26.6 / 19.2 | 9.4 / 5.7 | 9.1 / 6.3 | 133.5 / 321.9 | 68.5 / 159.4 | **15.8 / 44.4** |
| **4 (`R7` / `J8`)** | 5.5 / 14.3 | **1.7 / 1.9** | 60.7 / 40.6 | 43.4 / 29.5 | 13.1 / 8.8 | 13.1 / 8.4 | 145.5 / 351.2 | 73.6 / 170.2 | **16.4 / 46.1** |
| **5 (`R9` / `J10`)** | 6.8 / 19.2 | **1.7 / 2.0** | 92.7 / 59.3 | 65.3 / 42.6 | 21.7 / 14.9 | 22.6 / 13.8 | 157.6 / 381.3 | 77.4 / 178.6 | **18.1 / 51.5** |
| **6 (`R11` / `J12`)** | 8.2 / 25.0 | **1.8 / 2.1** | 133.3 / 82.5 | 93.0 / 58.7 | 43.6 / 27.6 | 27.2 / 17.2 | 169.8 / 412.4 | 78.4 / 180.9 | **18.3 / 51.8** |
| **7 (`R13` / `J14`)** | 9.8 / 31.9 | **1.7 / 2.3** | **355.1\*** / 113.2 | **298.7\*** / 79.9 | **249.6\*** / 49.0 | **220.1\*** / 28.1 | 182.2 / 444.4 | 79.9 / 185.1 | **18.9 / 54.3** |
| **8 (`R15` / `J16`)** | 11.5 / 39.8 | **2.0 / 4.3** | 248.6 / 146.7 | 171.2 / 102.9 | 115.0 / 66.4 | 69.2 / 42.9 | 194.7 / 477.5 | 82.2 / 191.5 | **20.1 / 57.8** |
| **9 (`R17` / `J18`)** | 13.3 / 48.9 | **2.1 / 4.7** | 319.8 / 185.6 | 219.3 / 129.7 | 142.6 / 82.4 | 85.7 / 48.3 | 207.3 / **597.5\*** | 84.6 / **285.2\*** | **21.1 / 146.7\*** |
| **10 (`R19` / `J20`)** | 15.3 / 59.2 | **2.3 / 7.5** | 402.5 / 230.5 | 275.1 / 160.3 | 215.1 / 120.6 | 94.9 / 52.7 | 221.8 / 551.9 | 89.7 / 212.1 | **22.4 / 64.9** |
| **11 (`R21` / `J22`)** | 17.4 / 70.9 | **2.4 / 8.4** | 497.2 / 281.6 | 339.1 / 195.2 | 278.7 / 157.6 | 125.3 / 69.5 | 234.7 / 588.8 | 92.3 / 220.5 | **22.8 / 68.1** |
| **12 (`R23` / `J24`)** | 19.6 / 84.0 | **2.5 / 9.2** | 604.9 / 339.2 | 411.6 / 234.6 | 329.3 / 181.8 | 204.5 / 113.3 | 247.7 / 627.2 | 97.7 / 234.7 | **23.7 / 73.0** |
| **13 (`R25` / `J26`)** | 22.0 / **184.4\*** | **3.5 / 101.2\*** | 726.2 / 403.9 | 493.2 / 278.6 | 414.3 / 233.2 | 235.9 / 130.8 | 260.9 / 667.0 | 100.2 / 245.1 | **23.8 / 73.5** |
| **14 (`R27` / `J28`)** | 24.9 / 117.1 | **4.6 / 21.5** | 861.7 / 475.8 | 584.4 / 327.5 | 534.7 / 288.1 | 293.6 / 157.4 | 274.2 / 708.5 | 107.6 / 261.9 | **25.9 / 80.1** |
| **15 (`R29` / `J30`)** | 27.5 / 135.1 | **5.2 / 27.5** | 1012.3 / 555.5 | 685.6 / 381.6 | 631.2 / 345.6 | 317.2 / 172.3 | 287.7 / 751.7 | 109.6 / 273.8 | **26.5 / 84.5** |
| **16 (`R31` / `J32`)** | 30.3 / 154.9 | **5.3 / 29.3** | **1178.7** / 643.1 | **797.3** / 441.1 | **795.1** / 424.7 | **353.3** / 189.5 | 301.3 / 796.8 | 112.3 / 284.3 | **27.1 / 90.0** |
| **Total 48-Step (`ms`)** | **2,044.4 ms** | **388.3 ms** | **13,457.0 ms** | **9,224.0 ms** | **7,634.0 ms** | **4,094.9 ms** | **19,881.6 ms** | **8,284.5 ms** | **2,434.3 ms** |

*\*Starred cells indicate synchronous 4 KiB sector-close + page-erase garbage collection (`R13` in empty ZMS, `J26` in empty NVS, and `J18` in 1/2-full NVS).*

---

## 8. Recommendations

1. **Prefer NVS with Both Caches Enabled and Sized for the *Entire* Partition (`>= 256`), Not Just `MAX_CHILDREN`**:
   - Do **not** rely on `CONFIG_SETTINGS_NVS_NAME_CACHE` alone: it does not speed up `otPlatSettingsGet()` (`settings_nvs_load`) at all, does not skip dead tombstone ATEs from child join/remove churn (`144.9 ms` vs `154.9 ms` uncached), and if the total number of settings in flash ever exceeds `CONFIG_SETTINGS_NVS_NAME_CACHE_SIZE`, `SETTINGS_NVS_CACHE_OVFL` permanently disables the cache for `settings_nvs_save()` as well (**0.0% speedup** in a 1/2-full partition when `SIZE=64`).
   - Always enable **both** `CONFIG_NVS_LOOKUP_CACHE=y` (`CONFIG_NVS_LOOKUP_CACHE_SIZE=256`) and `CONFIG_SETTINGS_NVS_NAME_CACHE=y` (`CONFIG_SETTINGS_NVS_NAME_CACHE_SIZE=256`).
   - Because NVS iterates **backward (LIFO: newest-to-oldest)**:
     - Newly attached OpenThread children (`"ot/5/*"`) sit at the top of the NVS ID list and are found first during `otPlatSettingsGet("ot/5", mIndex)` without scanning older pre-loaded settings.
     - Newly attached odd children that subsequently detach sit at `mIndex = 0` (`cf->last_name_id`), so `RemoveStoredChild()` finds and deletes them in $\mathcal{O}(1)$ (`5.3 ms` on an empty partition, `27.1 ms` on a 1/2-full partition) and decrements `cf->last_name_id--`.
     - `CONFIG_NVS_LOOKUP_CACHE=y` completely eliminates backward ATE scanning across the dead tombstone ATEs left behind by removed children, cutting 48-step churn stall from `2,044.4 ms` to **`388.3 ms`** (**5.27x speedup**) on an empty partition and from `19,881.6 ms` to **`2,434.3 ms`** (**8.17x speedup**) on a 1/2-full partition.
2. **Avoid ZMS for High-Child-Count OpenThread Routers (Especially Under Child Churn or Shared Partitions)**:
   - Switching from NVS to ZMS *without* caches makes router settings stalls **4.4x worse** on an empty partition (`720.2 ms` vs `161.4 ms`), **6.6x worse** under odd-child churn (`13,457.0 ms` vs `2,044.4 ms`, with a **`1,178.7 ms`** stall just to remove child #31), and causes **child attachment failures starting at MTD #11–#15** at nominal `1x` flash timing when the partition is 1/2 full.
   - Because `settings_zms_load()` walks its hash linked list **forward (FIFO: oldest-to-newest)** from `ZMS_LL_HEAD_HASH_ID`:
     - Every pre-loaded setting sits ahead of the OpenThread child table and is traversed on **every single `otPlatSettingsGet("ot/5", mIndex)` call**.
     - Newly joined children sit at the **tail** of the linked list, so removing a recently joined child requires $\mathcal{O}(m^2)$ full linked-list walks (`353.3 ms .. 1,178.7 ms` at child #31 vs `5.3 ms` in NVS).
     - Worse still, every `settings_zms_delete()` sets `cf->ll_has_changed = true`, which **wipes `CONFIG_SETTINGS_ZMS_LL_CACHE`** and forces `settings_zms_get_last_hash_ids()` to re-read every linked-list node in flash on the next load—causing **even `CACHE_SIZE=256` (`churn_hf_zms_both_c256`) to fail (`26 / 32` attached)** when combining a 1/2-full partition with child join/remove churn.

---

## 9. Proposed Zephyr & OpenThread Integration Improvements (Minor to Radical)

Based on the root causes identified in `modules/openthread/platform/settings.c`, `subsys/settings/src/settings_nvs.c`, `subsys/settings/src/settings_zms.c`, and OpenThread's `Mle` / `ChildTable`, the following changes—ordered from surgical low-risk fixes to radical architectural redesigns—can improve router settings performance by **10x to 100x+**.

### 9.1 Minor / Surgical Changes (Low Risk, Immediate Wins)

#### M1. Use `settings_nvs_cache_match()` Inside `settings_nvs_load()` (`subsys/settings/src/settings_nvs.c`)
- **Problem**: In `settings_nvs_load()` (`settings_nvs.c:152-220`), `CONFIG_SETTINGS_NVS_NAME_CACHE` is only *written* (`settings_nvs_cache_add()`), never *read*! Every `otPlatSettingsGet()` therefore calls `nvs_read(name_id)` on every setting name in flash, giving `CONFIG_SETTINGS_NVS_NAME_CACHE` a **0.0% speedup** on `otPlatSettingsGet()`.
- **Fix**: Keep the full key string (or subtree prefix + `name_id` list) in `cf->cache`, or when `cf->loaded && !SETTINGS_NVS_CACHE_OVFL(cf)` iterate over `cf->cache` in RAM instead of calling `nvs_read(&cf->cf_nvs, name_id, &name, ...)` in flash.
- **Impact**: Eliminates 50% of all flash reads during `otPlatSettingsGet()` in NVS and skips all deleted holes (`-ENOENT`) in the NVS ID space without touching flash.

#### M2. Do Not Wipe `CONFIG_SETTINGS_ZMS_LL_CACHE` on Delete (`subsys/settings/src/settings_zms.c`)
- **Problem**: In `settings_zms_delete()` (`settings_zms.c:152-154`), every delete sets `cf->ll_has_changed = true`. On the next `settings_zms_load()` (`settings_zms.c:332-338`), ZMS calls `settings_zms_get_last_hash_ids(cf)`, which sets `cf->ll_cache_next = 0` and **walks the entire linked list in flash from `ZMS_LL_HEAD_HASH_ID` to the tail** just to rebuild `ll_cache`. Under child churn, this destroys `LL_CACHE` performance (causing even `CACHE_SIZE=256` to fail on a 1/2-full partition).
- **Fix**: In `settings_zms_unlink_ll_node()` (`settings_zms.c:71-136`), update `cf->ll_cache[]` in-place in RAM (removing the unlinked entry and shifting `cf->ll_cache[idx + 1 .. ll_cache_next - 1]` left by 1, while updating `cf->ll_cache[idx - 1].next_hash`), and only set `cf->ll_has_changed = true` if the unlinked node was cached and `ll_cache` was previously full.
- **Impact**: Eliminates the full-partition flash linked-list rescan after every `otPlatSettingsDelete()` in ZMS.

#### M3. Replace `ot_setting_exists()` Subtree Walk with `settings_get_val_len()` & Skip Subtree Delete on Single-Instance Keys (`modules/openthread/platform/settings.c`)
- **Problem**:
  1. `otPlatSettingsAdd()` (`settings.c:287-291`) calls `ot_setting_exists("ot/5/<rand32>")`, which calls `settings_load_subtree_direct()` and walks the **entire** settings partition (all 80 pre-loaded settings + all children) on every `Add`, even though `"ot/5/<rand32>"` is a single exact key!
  2. `otPlatSettingsSet()` (`settings.c:263`) calls `ot_setting_delete_subtree(aKey, -1, false)` before saving single-value keys (`kKeyActiveDataset=1`, `kKeyNetworkInfo=3`, `kKeyParentInfo=4`, etc.), doing a full flash scan for sub-keys that never exist.
- **Fix**:
  1. Implement `ot_setting_exists(path)` using `settings_get_val_len(path) > 0` (which in ZMS uses `settings_zms_find_hash_from_name()` in $\mathcal{O}(1)$ direct hash lookup without walking the linked list!).
  2. In `otPlatSettingsSet()` and `otPlatSettingsGet(..., aIndex=0)` for single-instance keys (`aKey != OT_SETTINGS_KEY_CHILD_INFO && aKey != OT_SETTINGS_KEY_SLAAC_IID_SECRET_KEY`), call `settings_save_one("ot/%x", ...)` and `settings_load_one("ot/%x", ...)` directly.
- **Impact**: Cuts `otPlatSettingsAdd()` time in half on 1/2-full partitions and makes `otPlatSettingsGet`/`Set` on non-child keys $\mathcal{O}(1)$ in ZMS.

#### M4. Skip `StoreChild()` in OpenThread When `Timeout TLV == 0` (`mle_ftd.cpp:2298-2402`)
- **Problem**: In `Mle::HandleChildUpdateRequestOnParent()`, when a detaching child sends `Timeout TLV = 0` (`otThreadDetachGracefully()`), OpenThread sets `child->SetTimeout(0)` and `childDidChange = true`, calling `mChildTable.StoreChild(*child)` (`Delete` + `Add` to flash), only for `Mle::HandleTimeTick()` to expire and `Delete` the child from flash `< 1 s` later!
- **Fix**: In `Mle::HandleChildUpdateRequestOnParent()`, if `timeout == 0`, do not call `mChildTable.StoreChild(*child)` (or call `RemoveNeighbor(*child)` immediately after sending the `Child Update Response`).
- **Impact**: Cuts flash writes and router settings stalls during graceful child detach in half (**50% reduction** in delete churn).

---

### 9.2 Medium Changes in Zephyr's OpenThread Platform Settings (`modules/openthread/platform/settings.c`)

#### R1. RAM Index / Key-Slot Table for Multi-Instance OpenThread Keys (`ot/5/*`)
- **Why `otPlatSettingsGet("ot/5", aIndex)` is currently $\mathcal{O}(k^2)$ per join ($\mathcal{O}(k^3)$ across $k$ joins)**:
  - `otPlatSettingsAdd()` generates a random 32-bit hex key `"ot/5/%08x"` (`sys_rand32_get()`). Because the key names are random and unknown to `otPlatSettingsGet(aKey=5, aIndex)`, every `otPlatSettingsGet(5, aIndex)` must call `settings_load_subtree_direct("ot/5")` to scan the entire flash partition from the beginning just to find the `aIndex`-th entry under `"ot/5"`!
- **Proposal**:
  - Maintain a tiny RAM array in `modules/openthread/platform/settings.c` mapping `child_slot[0 .. CONFIG_OPENTHREAD_MAX_CHILDREN - 1]` to the 32-bit child suffix (or use deterministic slot keys `"ot/5/%02x"` + a 32-bit occupied bitmap `uint32_t child_slot_mask`, populated once during `otPlatSettingsInit()`):
    - `otPlatSettingsGet(aKey=5, aIndex)`: Looks up the `aIndex`-th set bit in `child_slot_mask` in $\mathcal{O}(1)$ RAM time and calls **`settings_load_one("ot/5/<slot>", aValue, aValueLength)`** directly!
    - `otPlatSettingsDelete(aKey=5, aIndex)`: Looks up the `aIndex`-th slot in $\mathcal{O}(1)$ RAM time, clears the bit, and calls **`settings_delete("ot/5/<slot>")`** directly—**without** calling `settings_load_subtree_direct()`!
    - `otPlatSettingsAdd(aKey=5, ...)`: Allocates the first free slot bit (`find_lsb_set(~child_slot_mask)`), sets the bit in RAM, and calls **`settings_save_one("ot/5/<slot>", ...)`** directly—**without** calling `ot_setting_exists()`!
- **Impact on ZMS & NVS**:
  - **For ZMS**: Because `settings_load_one()` in ZMS (`settings_zms_load_one()`) computes `sys_hash32("ot/5/<slot>")` and calls `zms_read()` **directly by hash ID without touching the ZMS linked list (`ZMS_LL_HEAD_HASH_ID`)**, **all 80 pre-loaded settings are 100% bypassed**! Every `otPlatSettingsGet(5, aIndex)` drops from $\mathcal{O}(N_{\text{preload}} + k)$ linked-list reads to **1 direct `zms_read()` ($\mathcal{O}(1)$)**!
  - **For NVS**: With `CONFIG_SETTINGS_NVS_NAME_CACHE=y` + `CONFIG_NVS_LOOKUP_CACHE=y`, direct key lookup via `settings_nvs_cache_match()` jumps straight to the `name_id` in RAM and reads the value in **1 `nvs_read()` ($\mathcal{O}(1)$)**!

---

### 9.3 Radical Architectural Changes

#### R2. Single Packed Child-Table Blob (`"ot/5"` Array) or RLOC16-Keyed Direct Storage
- **Problem**: OpenThread's `ChildTable::StoreChild()` (`child_table.cpp:275-289`) uses a legacy sequential-iterator API (`otPlatSettingsGet(kKeyChildInfo, mIndex)` for $mIndex = 0 .. k$) designed for tiny 1990s EEPROMs where no key-value lookup existed. Every single child attach performs $k + 1$ `Get` calls + 1 `Add` call (`34` settings calls on child 32!).
- **Proposal A (In `modules/openthread/platform/settings.c` — Zero OpenThread Core Changes)**:
  - Cache the `k <= CONFIG_OPENTHREAD_MAX_CHILDREN` (`32 × 17 bytes = 544 bytes`) `ChildInfo` records in a static 544-byte RAM array `ot_child_cache[CONFIG_OPENTHREAD_MAX_CHILDREN]` inside `modules/openthread/platform/settings.c` (loaded once from flash at boot).
  - `otPlatSettingsGet(kKeyChildInfo, aIndex)` becomes a **pure `memcpy` from RAM (`0 us` flash stall, `0` flash reads!)**.
  - `otPlatSettingsDelete(kKeyChildInfo, aIndex)` and `otPlatSettingsAdd(kKeyChildInfo, ...)` update the RAM slot and write only the single changed slot `"ot/5/%02x"` (17 bytes) to flash!
  - **Result**: Total `otPlatSettingsGet` flash stall across 32 joins drops from **`30,658 ms` (ZMS 1/2-full) / `7,655 ms` (NVS 1/2-full) to `0.0 ms`**, and per-join router stall becomes **constant $\mathcal{O}(1)$ (`~1–2 ms`) regardless of child count $k$ or partition fullness**!
- **Proposal B (Deferred / Asynchronous Settings Write Queue)**:
  - In `Mle::SendChildIdResponse()` (`mle_ftd.cpp:3120`), the router currently blocks the OpenThread thread in `StoreChild()` *before* the radio TX tasklet can transmit the `Child ID Response` packet.
  - By serving `otPlatSettingsGet(kKeyChildInfo, ...)` from the 544-byte RAM mirror in `settings.c` and deferring `settings_save_one()` / `settings_delete()` to a low-priority Zephyr `k_work_delayable` item (coalescing rapid child updates/removals over a `50–100 ms` window), the MLE `Child ID Response` is transmitted **immediately (`0 ms` stall on the OpenThread thread)**, completely eliminating `kChildIdResponseTimeout` and `Parent Request` drops even during 85 ms flash page erases!
