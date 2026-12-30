# HW1：雙計數器交替控制系統（Dual Alternating Counter — `twocount`）

## 1. 設計概要與規格目標（Overview & Specification）

本模組實作一組由有限狀態機（FSM）統籌調度的**雙計數器交替運作系統**。系統透過單一控制狀態訊號切換兩組獨立計數器（4-bit 上數計數器與 8-bit 下數計數器）之致能權，確保任一時間點僅有一組計數器進行計數，另一組則維持於初始待機值。

### 核心規格摘要

| 項目 | 規格說明 |
| :--- | :--- |
| **頂層模組名稱** | `twocount` |
| **架構形式** | Control Path（2-Always Moore FSM）+ Data Path（Dual Synchronous Counters） |
| **時脈域（Clock Domain）** | 單一時脈域 `clk`（正緣觸發 `posedge clk`） |
| **重置機制（Reset Strategy）** | 非同步低電位重置（Asynchronous Active-Low Reset，`negedge rst`） |
| **Counter 1 運作範圍** | 上數計數：`0` → `9`（4-bit 無號數，待機值為 `0`） |
| **Counter 2 運作範圍** | 下數計數：`253` → `17`（8-bit 無號數，待機值為 `253` / `8'hFD`） |
| **完整循環週期** | `247` 個 Clock Cycles（Counter 1 佔 `10` cycles，Counter 2 佔 `237` cycles） |
| **時間尺度（Timescale）** | `1ns / 1ps` |

---

## 2. 系統架構與模組階層（System Architecture & Hierarchy）

頂層模組 `twocount` 採用結構化階層設計（Structural Design），僅負責子模組例化（Instantiation）與內部訊號線連接，將控制邏輯（`fsm_ctrl`）與運算路徑（`counter1`、`counter2`）完全解耦。

### 模組階層清單

```text
twocount (Top Module)
├── u_fsm  (fsm_ctrl)  ── 狀態控制器，依計數邊界條件切換致能狀態
├── u_cnt1 (counter1)  ── 4-bit 上數計數器 (0 → 9)
└── u_cnt2 (counter2)  ── 8-bit 下數計數器 (253 → 17)
```

### 系統方塊圖（Block Diagram）

```mermaid
flowchart LR
    CLK(["clk / rst"]) --> FSM["u_fsm (fsm_ctrl)"]
    CLK --> CNT1["u_cnt1 (counter1)"]
    CLK --> CNT2["u_cnt2 (counter2)"]
    FSM -- "state_wire [0:0]" --> CNT1
    FSM -- "state_wire [0:0]" --> CNT2
    CNT1 -- "count1_out [3:0]" --> OUT1(["count1_out [3:0]"])
    CNT2 -- "count2_out [7:0]" --> OUT2(["count2_out [7:0]"])
    CNT1 -- "feedback count1_out [3:0]" --> FSM
    CNT2 -- "feedback count2_out [7:0]" --> FSM
```

---

## 3. 頂層介面定義（Top-Level Interface Definition）

| 訊號名稱 | 方向 | 位元寬度 | 有效電位 / 觸發緣 | 時脈域 | 重置預設值 | 功能說明 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `clk` | Input | 1-bit | Rising Edge | `clk` | - | 系統主時脈輸入 |
| `rst` | Input | 1-bit | Active-Low（Async） | Async | - | 系統非同步重置訊號，拉低時所有暫存器回到初始狀態 |
| `count1_out` | Output | 4-bit | - | `clk` | `4'd0` (`4'h0`) | Counter 1 計數值輸出（範圍 `0`～`9`） |
| `count2_out` | Output | 8-bit | - | `clk` | `8'd253` (`8'hFD`) | Counter 2 計數值輸出（範圍 `253`～`17`） |

### 內部連接訊號（Internal Nets）

| 訊號名稱 | 位元寬度 | 驅動端（Source） | 接收端（Destination） | 功能說明 |
| :--- | :---: | :--- | :--- | :--- |
| `state_wire` | 1-bit | `u_fsm.state_out` | `u_cnt1.state_in`、`u_cnt2.state_in` | 廣播目前系統狀態，決定由哪一組計數器執行計數 |

---

## 4. 子模組微架構與功能說明（Sub-Module Micro-Architecture）

### 4.1 狀態控制器：`fsm_ctrl`（例化名稱：`u_fsm`）

* **核心功用**：監控兩組計數器目前的輸出數值，依據終止條件產生狀態切換訊號 `state_out`，協調兩組計數器依序交替運作。
* **設計架構**：採用標準 **2-Always Moore FSM** 寫法（獨立的循序邏輯狀態暫存器 + 組合邏輯次態解碼器），並在組合邏輯區塊開頭加入預設指派 `next_state = state_out` 以避免合成出非預期栓鎖器（Latch）。

#### 介面定義

| 訊號名稱 | 方向 | 位元寬度 | 說明 |
| :--- | :---: | :---: | :--- |
| `clk` | Input | 1-bit | 系統主時脈 |
| `rst` | Input | 1-bit | 非同步低電位重置 |
| `count1` | Input | 4-bit | 接收來自 `u_cnt1` 的當前計數值 |
| `count2` | Input | 8-bit | 接收來自 `u_cnt2` 的當前計數值 |
| `state_out` | Output (`reg`) | 1-bit | 當前 FSM 狀態輸出（重置預設為 `ST_RUN_COUNT1`） |

#### 狀態編碼與轉移表（State Encoding & Transition Table）

| 狀態名稱（`localparam`） | 編碼值 | 轉移條件（Condition） | 次態（`next_state`） | 系統行為 |
| :--- | :---: | :--- | :---: | :--- |
| `ST_RUN_COUNT1` | `1'b0` | `count1 < 4'd9` | `ST_RUN_COUNT1` | Counter 1 持續上數，Counter 2 維持 `253` |
| `ST_RUN_COUNT1` | `1'b0` | `count1 >= 4'd9` | `ST_RUN_COUNT2` | 下個時脈正緣切換至 Counter 2 運作 |
| `ST_RUN_COUNT2` | `1'b1` | `count2 > 8'd17` | `ST_RUN_COUNT2` | Counter 2 持續下數，Counter 1 維持 `0` |
| `ST_RUN_COUNT2` | `1'b1` | `count2 <= 8'd17` | `ST_RUN_COUNT1` | 下個時脈正緣切換回 Counter 1 運作 |

#### 狀態轉移圖（State Transition Diagram）

```mermaid
stateDiagram-v2
    [*] --> ST_RUN_COUNT1 : rst = 0 (Async Reset)
    ST_RUN_COUNT1 --> ST_RUN_COUNT1 : count1 < 9
    ST_RUN_COUNT1 --> ST_RUN_COUNT2 : count1 >= 9
    ST_RUN_COUNT2 --> ST_RUN_COUNT2 : count2 > 17
    ST_RUN_COUNT2 --> ST_RUN_COUNT1 : count2 <= 17
```

---

### 4.2 上數計數器：`counter1`（例化名稱：`u_cnt1`）

* **核心功用**：在系統處於 `ST_RUN_COUNT1` 狀態時，執行 `0` 至 `9` 的逐拍上數；非致能期間或計數達上限時自動歸零待機。
* **內部參數**：`localparam state = 1'b0`（對應本模組之致能狀態編碼）。

#### 介面定義

| 訊號名稱 | 方向 | 位元寬度 | 說明 |
| :--- | :---: | :---: | :--- |
| `clk` | Input | 1-bit | 系統主時脈 |
| `rst` | Input | 1-bit | 非同步低電位重置，重置值為 `4'd0` |
| `state_in` | Input | 1-bit | 來自 `u_fsm` 的狀態致能訊號 |
| `count1` | Output (`reg`) | 4-bit | 4-bit 計數暫存器輸出 |

#### 運作邏輯
1. **重置狀態（`!rst`）**：輸出強制清零為 `4'd0`。
2. **致能計數（`state_in == 1'b0`）**：
   * 若 `count1 < 4'd9`，每個 `posedge clk` 遞增 `1`（`count1 <= count1 + 4'd1`）。
   * 若 `count1 == 4'd9`，下個時脈正緣歸零為 `4'd0`。
3. **非致能待機（`state_in == 1'b1`）**：輸出鎖定於 `4'd0` 不變。

---

### 4.3 下數計數器：`counter2`（例化名稱：`u_cnt2`）

* **核心功用**：在系統處於 `ST_RUN_COUNT2` 狀態時，執行 `253` 至 `17` 的逐拍下數；非致能期間或計數達下限時自動重載為 `253` 待機。
* **內部參數**：`localparam state = 1'b1`（對應本模組之致能狀態編碼）。

#### 介面定義

| 訊號名稱 | 方向 | 位元寬度 | 說明 |
| :--- | :---: | :---: | :--- |
| `clk` | Input | 1-bit | 系統主時脈 |
| `rst` | Input | 1-bit | 非同步低電位重置，重置值為 `8'b11111101`（十進位 `253`） |
| `state_in` | Input | 1-bit | 來自 `u_fsm` 的狀態致能訊號 |
| `count2` | Output (`reg`) | 8-bit | 8-bit 計數暫存器輸出 |

#### 運作邏輯
1. **重置狀態（`!rst`）**：輸出強制載入初始值 `8'b11111101`（`253`）。
2. **致能計數（`state_in == 1'b1`）**：
   * 若 `count2 > 8'd17`，每個 `posedge clk` 遞減 `1`（`count2 <= count2 - 8'd1`）。
   * 若 `count2 == 8'd17`，下個時脈正緣重載為 `8'b11111101`（`253`）。
3. **非致能待機（`state_in == 1'b0`）**：輸出鎖定於 `8'b11111101`（`253`）不變。

---

## 5. 時序分析與運作行為（Timing & Operational Analysis）

### 週期計算（Cycle Count Breakdown）
* **Phase 1（`ST_RUN_COUNT1`）**：`count1` 依序輸出 `0, 1, 2, ..., 9`，共歷時 **`10` 個 Clock Cycles**；期間 `count2` 恆定為 `253`。
* **Phase 2（`ST_RUN_COUNT2`）**：`count2` 依序輸出 `253, 252, ..., 17`，共歷時 **`237` 個 Clock Cycles**（`253 - 17 + 1`）；期間 `count1` 恆定為 `0`。
* **完整週期**：`10 + 237 = 247` 個 Clock Cycles（若以模擬時脈 `100 MHz` / 週期 `10 ns` 計算，單次完整循環為 `2,470 ns`）。

### 狀態切換交接拍（Handover Cycle）說明
由於 `u_fsm` 輸出為暫存器型（Registered Moore Output），狀態切換與計數器歸零／重載會發生在**同一個時脈正緣**，因此每次切換都會自然呈現 1 個週期的起始基準值，無跳號問題：
1. **Counter 1 → Counter 2 交接**：當 `count1 == 9` 的下一個 `posedge clk`，`count1` 歸零為 `0` 且 `state_out` 翻轉為 `1`；該拍 `u_cnt2` 讀到的仍是舊狀態 `0`，故輸出維持起始值 `253` 一拍，並於再下一個正緣開始下數為 `252`。
2. **Counter 2 → Counter 1 交接**：當 `count2 == 17` 的下一個 `posedge clk`，`count2` 重載為 `253` 且 `state_out` 翻轉為 `0`；該拍 `u_cnt1` 讀到的仍是舊狀態 `1`，故輸出維持起始值 `0` 一拍，並於再下一個正緣開始上數為 `1`。

---

## 6. 功能驗證與模擬結果（Verification & Simulation Results）

### 測試環境條件
* **模擬工具**：Xilinx Vivado Simulator
* **測試時脈（`clk`）**：週期 `10 ns`（`100 MHz`，50% Duty Cycle）
* **重置設定（`rst`）**：正常運作期間維持 `1'b1`

### 驗證檢查點 1：Counter 1 數至 `9` 切換至 Counter 2 下數

* **觀察區間**：`7,495 ns` ～ `7,585 ns`
* **驗證結果**：
  * `count1_out` 依序遞增 `6 → 7 → 8 → 9`，期間 `count2_out` 穩定停留在 `253`。
  * 於 `7,535 ns` 時脈正緣，`count1_out` 準確歸零為 `0` 並保持不變；`count2_out` 維持 `253` 一拍後，於 `7,545 ns` 開始依序遞減 `252 → 251 → 250 → 249 → 248`，符合預期規格。

![Count1 to Count2 Transition](./images/sim_cnt1_to_cnt2.png)

### 驗證檢查點 2：Counter 2 數至 `17` 切換回 Counter 1 上數

* **觀察區間**：`7,380 ns` ～ `7,470 ns`
* **驗證結果**：
  * `count2_out` 依序遞減 `22 → 21 → 20 → 19 → 18 → 17`，期間 `count1_out` 穩定停留在 `0`。
  * 於 `7,435 ns` 時脈正緣，`count2_out` 準確重載為 `253` 並保持不變；`count1_out` 維持 `0` 一拍後，於 `7,445 ns` 開始依序遞增 `1 → 2 → 3`，且與檢查點 1 之切換時間差精準為 `100 ns`（`10` 個時脈週期），驗證通過。

![Count2 to Count1 Transition](./images/sim_cnt2_to_cnt1.png)

---

## 7. 設計規範與合成檢查（RTL Design & Synthesis Checklist）

* **無 Latch 設計**：`fsm_ctrl` 組合邏輯區段開頭具備預設指派（`next_state = state_out`），確保狀態解碼覆蓋完整。
* **明確位元寬度**：所有常數運算與比較皆明確指定位元寬度（如 `4'd9`、`8'd17`、`8'b11111101`），避免隱性位元截斷或寬度不匹配警告。
* **指派語法規範**：循序邏輯全面使用非阻塞指派（`<=`），組合邏輯全面使用阻塞指派（`=`），確保 RTL 模擬與合成後閘級網表（Gate-Level Netlist）行為一致。
* **安全邊界防護**：狀態轉移判斷採用 `>=` 與 `<=`（而非僅 `==`），避免異常狀態跳變造成計數器卡死（Deadlock）。
