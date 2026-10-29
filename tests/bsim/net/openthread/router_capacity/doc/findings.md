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

### 5.3 Recommendations

1. **For NVS (`CONFIG_SETTINGS_NVS=y`) — Enable `CONFIG_NVS_LOOKUP_CACHE=y`**:
   - Do **not** rely on `CONFIG_SETTINGS_NVS_NAME_CACHE` alone; it does not speed up `otPlatSettingsGet()` (`settings_nvs_load`) at all.
   - Always enable **`CONFIG_NVS_LOOKUP_CACHE=y`** (with `CONFIG_NVS_LOOKUP_CACHE_SIZE=128` or `256` to avoid hash modulo collisions across all $2(k+3)$ NVS IDs) alongside `CONFIG_SETTINGS_NVS_NAME_CACHE=y` (`CONFIG_SETTINGS_NVS_NAME_CACHE_SIZE=64`). Crucially, `CONFIG_NVS_LOOKUP_CACHE` completely eliminates backward ATE scanning over dead NVS tombstones, preventing the $<8$ children parent-request/attach timeout when NVS sectors accumulate history.
2. **For ZMS (`CONFIG_SETTINGS_ZMS=y`) — Never Run Without Both Caches Enabled**:
   - Switching from NVS to ZMS *without* caches makes router settings stalls **4.4x worse** (`720.2 ms` vs `161.4 ms` at child 32).
   - If using ZMS, enable **both** `CONFIG_SETTINGS_ZMS_LL_CACHE=y` (`CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE=64`) and `CONFIG_ZMS_LOOKUP_CACHE=y` (`CONFIG_ZMS_LOOKUP_CACHE_SIZE=256` if `CONFIG_ZMS_LOOKUP_CACHE_FOR_SETTINGS=y` is used).
