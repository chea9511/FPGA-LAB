# HW2：RGB 三色呼吸燈與同步 VGA 顯示引擎（Simulation — `test`）

## 1. 設計概要與規格目標（Overview & Specification）

本模組為**純模擬階段（未上板）**之多功能控制系統，整合**參數化 RGB 呼吸燈引擎**與 **640×480 VGA 顯示控制器**。系統透過除頻計時、三角波責任週期（Duty Cycle）調變、色彩輪播狀態機與 PWM 比較器，使 RGB LED 依序呈現「紅 → 綠 → 藍」平滑漸亮與漸暗效果；同時將即時 PWM 訊號同步餵入 VGA 顯示引擎，使虛擬螢幕畫面在有效顯示區內與實體 LED 同步切換色彩。

### 核心規格摘要

| 項目 | 規格說明 |
| :--- | :--- |
| **頂層模組名稱** | `test` |
| **驗證階段** | RTL 行為級模擬（Behavioral Simulation，尚未綁定實體開發板腳位） |
| **架構形式** | 純結構化頂層設計（Structural Top），包含 4 組呼吸燈子模組 + 1 組 VGA 顯示子模組 |
| **時脈域（Clock Domain）** | 單一時脈域 `clk`（建議配合 VGA 像素時脈 `25 MHz` 進行模擬） |
| **重置機制（Reset Strategy）** | 頂層為非同步高電位重置（Active-High `rst`），內部自動反相（`~rst`）供給低電位重置之呼吸燈子模組 |
| **PWM 調光解析度** | 參數化設計，預設 `PWM_RESOLUTION = 8`（256 階解析度，範圍 `0`～`255`） |
| **色彩輪播順序** | `Red (紅)` → `Green (綠)` → `Blue (藍)` 無限循環 |
| **VGA 輸出規格** | 640×480 標準掃描時序（總掃描週期 `800 × 525`），RGB444（12-bit 色彩輸出） |
| **時間尺度（Timescale）** | `1ns / 1ps` |

---

## 2. 系統架構與模組階層（System Architecture & Hierarchy）

頂層模組 `test` 僅保留參數宣告、內部訊號線（Wire）宣告與子模組例化（Instantiation），將「時序節拍產生」、「亮度曲線控制」、「色彩輪播排程」、「PWM 調變」與「VGA 影像掃描」五大功能完全模組化拆解。

### 模組階層清單

```text
test (Master Top Module)
├── u_delta_t   (delta_t_gen)               ── 時間節拍除頻器，產生亮度步進致能訊號 step_en
├── u_duty_ctrl (duty_cycle_ctrl)           ── 呼吸曲線控制器，產生 0→255→0 三角波責任週期與單色完成脈衝
├── u_color_seq (breathing_color_sequencer) ── 色彩輪播 FSM，依 cycle_done 依序切換 R → G → B 權重
├── u_pwm_gen   (pwm_color_gen)             ── 多通道 PWM 產生器，依責任週期與色彩權重輸出 led_r/g/b
└── u_vga       (VGA)                       ── 640×480 VGA 時序與色彩輸出引擎，同步顯示 LED 狀態
```

### 系統方塊圖（Block Diagram）

```mermaid
flowchart LR
    CLK(["clk / rst"]) --> DT["u_delta_t<br/>(delta_t_gen)"]
    CLK --> DC["u_duty_ctrl<br/>(duty_cycle_ctrl)"]
    CLK --> CS["u_color_seq<br/>(breathing_color_sequencer)"]
    CLK --> PWM["u_pwm_gen<br/>(pwm_color_gen)"]
    CLK --> VGA["u_vga<br/>(VGA)"]

    DT -- "step_en" --> DC
    DC -- "cycle_done" --> CS
    DC -- "current_duty [N-1:0]" --> PWM
    CS -- "max_r / max_g / max_b [N-1:0]" --> PWM

    PWM -- "led_r / led_g / led_b" --> LED_OUT(["RGB LED Outputs"])
    PWM -- "{led_r, led_b, led_g}" --> VGA
    VGA -- "vga_r/g/b [3:0], hsync, vsync" --> VGA_OUT(["VGA Outputs"])
```

---

## 3. 頂層參數與介面定義（Parameters & Top-Level Interface）

### 參數定義（Parameters）

| 參數名稱 | 預設值 | 模擬測試建議值 | 功能說明 |
| :--- | :---: | :---: | :--- |
| `PWM_RESOLUTION` | `8` | `8` | 決定 PWM 計數器與亮度調變位元寬度（$2^N$ 階） |
| `T_STEP_TICKS` | `100000` | `10` (`0x0A`) | 決定亮度每變化 1 階所需等待的時脈數（$\Delta t$）；模擬時調小以縮短波形觀察時間 |

### 頂層 I/O 介面（Ports）

| 訊號名稱 | 方向 | 位元寬度 | 有效電位 / 觸發緣 | 時脈域 | 重置預設值 | 功能說明 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `clk` | Input | 1-bit | Rising Edge | `clk` | - | 系統主時脈輸入 |
| `rst` | Input | 1-bit | Active-High（Async） | Async | - | 系統非同步高電位重置（內部以 `~rst` 轉供 `rst_n` 子模組） |
| `led_r` | Output | 1-bit | Active-High | `clk` | `1'b0` | 紅色 LED PWM 驅動訊號 |
| `led_g` | Output | 1-bit | Active-High | `clk` | `1'b0` | 綠色 LED PWM 驅動訊號 |
| `led_b` | Output | 1-bit | Active-High | `clk` | `1'b0` | 藍色 LED PWM 驅動訊號 |
| `vga_r` | Output | 4-bit | - | `clk` | `4'h0` | VGA 紅色通道輸出（4-bit DAC 權重） |
| `vga_g` | Output | 4-bit | - | `clk` | `4'h0` | VGA 綠色通道輸出（4-bit DAC 權重） |
| `vga_b` | Output | 4-bit | - | `clk` | `4'h0` | VGA 藍色通道輸出（4-bit DAC 權重） |
| `hsync` | Output | 1-bit | Active-High（詳見 4.5 節） | `clk` | `1'b1` | VGA 水平同步訊號 |
| `vsync` | Output | 1-bit | Active-High（詳見 4.5 節） | `clk` | `1'b1` | VGA 垂直同步訊號 |

### 內部連接訊號（Internal Nets）

| 訊號名稱 | 位元寬度 | 驅動端（Source） | 接收端（Destination） | 功能說明 |
| :--- | :---: | :--- | :--- | :--- |
| `step_en` | 1-bit | `u_delta_t.step_en` | `u_duty_ctrl.step_en` | 單週期步進致能脈衝，觸發亮度加減 1 階 |
| `cycle_done` | 1-bit | `u_duty_ctrl.cycle_done` | `u_color_seq.cycle_done` | 單週期完成脈衝，代表當前顏色完成一次「暗→亮→暗」循環 |
| `current_duty` | `PWM_RESOLUTION` | `u_duty_ctrl.duty_cycle` | `u_pwm_gen.duty_cycle` | 當前總體亮度責任週期（`0`～`255`） |
| `max_r` / `max_g` / `max_b` | 各 `PWM_RESOLUTION` | `u_color_seq.max_*` | `u_pwm_gen.max_*` | 三原色各自的最大亮度上限權重 |

---

## 4. 子模組微架構與功能說明（Sub-Module Micro-Architecture）

### 4.1 時間步進產生器：`delta_t_gen`（例化名稱：`u_delta_t`）

* **核心功用**：作為呼吸速度的除頻基準，每累計滿 `T_STEP_TICKS` 個系統時脈，即產生一個持續 1 個時脈週期的致能脈衝 `step_en`，控制呼吸燈明暗變化的節奏。
* **介面定義**：輸入 `clk`、`rst_n`（Active-Low）；輸出 `step_en`（Combinational `wire`）。
* **運作邏輯**：
  * 內部維護 32-bit 計數器 `delta_t_cnt`，從 `0` 遞增至 `T_STEP_TICKS - 1` 後歸零。
  * 當 `delta_t_cnt == T_STEP_TICKS - 1` 時，透過組合邏輯拉高 `step_en = 1'b1`。

---

### 4.2 責任週期控制器：`duty_cycle_ctrl`（例化名稱：`u_duty_ctrl`）

* **核心功用**：依據 `step_en` 產生對稱的三角波亮度數值 `duty_cycle`（由暗至亮再由亮至暗），並在每次完整呼吸循環結束時送出 `cycle_done` 觸發換色。
* **介面定義**：輸入 `clk`、`rst_n`、`step_en`；輸出 `duty_cycle [PWM_RESOLUTION-1:0]`、`cycle_done`。
* **運作邏輯**：
  * 內部旗標 `fade_dir` 控制方向：`1'b0` 為漸亮（遞增），`1'b1` 為漸暗（遞減）。
  * `cycle_done` 預設每拍自動清零，確保僅在換色瞬間維持 1 個 Clock Cycle。
  * **漸亮階段（`fade_dir == 0`）**：每次 `step_en` 使 `duty_cycle + 1`；當 `duty_cycle == 254`（最大值減 1）時預先翻轉 `fade_dir <= 1`，使下拍到達峰值 `255` 後即轉為遞減。
  * **漸暗階段（`fade_dir == 1`）**：每次 `step_en` 使 `duty_cycle - 1`；當 `duty_cycle == 1` 時翻轉 `fade_dir <= 0` 並拉高 `cycle_done <= 1`，使下拍回到 `0` 的同時通知換色。
  * **單次呼吸總步數**：上數 `255` 步 + 下數 `255` 步 = **`510` 步**（通式：$2 \times (2^{\text{PWM\_RESOLUTION}} - 1)$）。

---

### 4.3 色彩自動輪播機：`breathing_color_sequencer`（例化名稱：`u_color_seq`）

* **核心功用**：以有限狀態機（FSM）管理三原色輪播順序，每當收到 `cycle_done` 訊號即切換至下一個顏色通道，將目標顏色的上限權重設為全 `1`（`8'hFF`），其餘通道設為 `0`。
* **介面定義**：輸入 `clk`、`rst_n`、`cycle_done`；輸出 `max_r`、`max_g`、`max_b`（各 `PWM_RESOLUTION`-bit）。

#### 狀態編碼與輸出對照表

| 狀態名稱（`localparam`） | 編碼 | `max_r` | `max_g` | `max_b` | `cycle_done == 1` 時的次態 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `S_RED`（重置預設） | `2'd0` | `8'hFF` | `8'h00` | `8'h00` | `S_GREEN` |
| `S_GREEN` | `2'd1` | `8'h00` | `8'hFF` | `8'h00` | `S_BLUE` |
| `S_BLUE` | `2'd2` | `8'h00` | `8'h00` | `8'hFF` | `S_RED` |

#### 狀態轉移圖（State Transition Diagram）

```mermaid
stateDiagram-v2
    [*] --> S_RED : rst_n = 0 (Reset)
    S_RED --> S_GREEN : cycle_done == 1
    S_GREEN --> S_BLUE : cycle_done == 1
    S_BLUE --> S_RED : cycle_done == 1
```

---

### 4.4 多通道 PWM 色彩產生器：`pwm_color_gen`（例化名稱：`u_pwm_gen`）

* **核心功用**：將總體呼吸亮度 `duty_cycle` 與各色最大權重 `max_r / g / b` 進行定點數比例縮放，再透過高速自由計數器比較，輸出三通道獨立之 PWM 方波。
* **介面定義**：輸入 `clk`、`rst_n`、`duty_cycle`、`max_r`、`max_g`、`max_b`；輸出 `led_r`、`led_g`、`led_b`。
* **運作邏輯**：
  1. **亮度權重縮放（Fixed-Point Scaling）**：將 `duty_cycle` 與 `max_*` 相乘得到 `2 * PWM_RESOLUTION` 位元乘積，並截取高半部 `[2N-1 : N]` 作為實際比較門檻 `target_*`（等同於除以 $2^N$）：
     $$\text{target}_c = \left\lfloor \frac{\text{duty\_cycle} \times \text{max}_c}{2^{\text{PWM\_RESOLUTION}}} \right\rfloor \quad (c \in \{r, g, b\})$$
  2. **載波比較輸出**：內部 `pwm_cnt` 每個 `posedge clk` 自由遞增（`0`～`255` 循環）；當 `pwm_cnt < target_c` 時輸出 `1'b1`，否則輸出 `1'b0`。

---

### 4.5 VGA 顯示引擎：`VGA`（例化名稱：`u_vga`）

* **核心功用**：產生標準 640×480 解析度所需之水平與垂直掃描計數器及同步訊號（`hsync`、`vsync`），並在有效畫面區域（Active Video Region）即時解碼來自呼吸燈的 PWM 訊號，將整個畫面同步點亮為對應顏色。
* **介面定義**：輸入 `clk`、`rst`（Active-High）、`led [2:0]`；輸出 `vga_r[3:0]`、`vga_g[3:0]`、`vga_b[3:0]`、`hsync`、`vsync`。

#### 640×480 掃描時序參數表

| 掃描方向 | Sync Pulse | Back Porch | Active Video | Front Porch | 總週期（Period） | 有效區間（`valid_flag`） |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **水平（Horizontal）** | `96` | `48` | `640` | `16` | **`800` pixels** | `h_counter` $\in [144, 784]$ |
| **垂直（Vertical）** | `2` | `33` | `480` | `10` | **`525` lines** | `v_counter` $\in [35, 515]$ |

#### LED 匯流排接線與色彩解碼表

頂層例化時將三組 PWM 訊號以 **`.led({led_r, led_b, led_g})`** 的位元順序接入，對應 `VGA` 內部 `case(led)` 解碼如下：

| `led[2:0]` (`{led_r, led_b, led_g}`) | `vga_r[3:0]` | `vga_g[3:0]` | `vga_b[3:0]` | 螢幕顯示顏色 |
| :---: | :---: | :---: | :---: | :---: |
| `3'b100` | `4'hF` | `4'h0` | `4'h0` | 純紅（Red） |
| `3'b010` | `4'h0` | `4'h0` | `4'hF` | 純藍（Blue） |
| `3'b001` | `4'h0` | `4'hF` | `4'h0` | 純綠（Green） |
| 其他值或非 `valid_flag` 區間 | `4'h0` | `4'h0` | `4'h0` | 黑色／消隱區（Blanking） |

---

## 5. 時序與週期分析（Timing & Period Analysis）

以標準 VGA 640×480@60Hz 像素時脈 **`25 MHz`（週期 $T_{clk} = 40\text{ ns}$）** 為基準推算：

* **單色完整呼吸週期（$T_{\text{color}}$）**：
  $$T_{\text{color}} = 2 \times (2^{\text{PWM\_RESOLUTION}} - 1) \times \text{T\_STEP\_TICKS} \times T_{clk}$$
  * **硬體預設參數（`T_STEP_TICKS = 100,000`）**：$510 \times 100,000 \times 40\text{ ns} = \mathbf{2.04\text{ s}}$（紅→綠→藍完整三色輪播約 `6.12 s`）。
  * **模擬加速參數（`SIM_T_TICKS = 10` / `0x0A`）**：$510 \times 10 \times 40\text{ ns} = \mathbf{204,000\text{ ns}}$（`204 µs` / 色，完整三色輪播約 `612 µs`）。
* **PWM 載波週期**：$2^8 \times 40\text{ ns} = \mathbf{10.24\text{ µs}}$（載波頻率約 `97.66 kHz`，遠高於人眼視覺暫留門檻）。
* **VGA 掃描週期**：
  * 水平掃描線週期（Line Time）：$800 \times 40\text{ ns} = \mathbf{32\text{ µs}}$（水平頻率 `31.25 kHz`）。
  * 單張完整畫面週期（Frame Time）：$800 \times 525 \times 40\text{ ns} = \mathbf{16.8\text{ ms}}$（更新率約 `59.52 Hz`）。

---

## 6. 功能驗證與模擬結果（Verification & Simulation Results）

### 模擬參數與測試環境
* **模擬工具**：Xilinx Vivado Simulator
* **測試參數覆寫**：`PWM_RES = 32'h00000008`（`8`）、`SIM_T_TICKS = 32'h0000000a`（`10`）
* **控制條件**：`rst = 1'b0`（正常運作狀態）
* **觀察時間區間**：`3,150,000 ns` ～ `4,250,000 ns`（總跨度約 `1.1 ms`）

### 波形驗證檢查點
1. **三色呼吸 PWM 調變正常**：`led_r` → `led_g` → `led_b` → `led_r` → `led_g` → `led_b` 依序交替啟動；每個顏色區間內可見 PWM 脈衝寬度由窄漸寬、再由寬漸窄，且單色週期精準對應約 `204,000 ns`，驗證 `delta_t_gen`、`duty_cycle_ctrl`、`breathing_color_sequencer` 與 `pwm_color_gen` 協作正確。
2. **VGA 色彩與實體 LED 完全同步**：`vga_r[3:0]`、`vga_g[3:0]`、`vga_b[3:0]` 僅於對應 `led_*` 作用期間輸出非零數值，其餘時間恆定輸出 `0`，證實 `.led({led_r, led_b, led_g})` 匯流排對應與純藍修正邏輯無誤。
3. **VGA 水平同步與消隱區運作正常**：`hsync` 每隔約 `32,000 ns` 穩定輸出同步脈衝，且 `vga_r/g/b` 在水平消隱期間（Blanking Interval）皆確實歸零；因單幀掃描週期為 `16.8 ms`，此 `1.1 ms` 視窗位於有效垂直掃描區間內，故 `vsync` 穩定維持低電位。

![HW2 Breathing Light and VGA Simulation Waveform](../images/hw2_sim_breathlight_vga.png)

---

## 7. 設計規範與後續上板注意事項（RTL Checklist & Porting Notes）

* **重置極性統一轉換**：頂層 `rst` 採用 Active-High，並於例化時以 `.rst_n(~rst)` 轉換給四組呼吸燈子模組；未來若移植至實體開發板，建議全系統統一重置極性，避免反相器在非同步重置路徑上引發時序分析（STA）或毛刺（Glitch）問題。
* **VGA 同步訊號極性**：本模擬版本之 `hsync` 與 `vsync` 採高電位脈衝（Active-High），依 VESA 640×480@60Hz 標準規格，未來實際接上實體 VGA 螢幕時需改為**負極性脈衝（Active-Low）**，即計數期間輸出 `1'b0`、其餘時間輸出 `1'b1`。
* **有效顯示區邊界微調**：`VGA` 模組中 `valid_flag` 之上限判斷使用 `<=`（涵蓋 `641 × 481` 像素），後續上板實作時建議改為嚴格小於 `<`（即 `h_counter < 144 + 640` 與 `v_counter < 35 + 480`），以精確對應 `640 × 480` 像素邊界。
* **無上板除頻提醒**：模擬時因覆寫 `T_STEP_TICKS` 為 `10` 而加速運作，實際燒錄至 FPGA 開發板（如 `100 MHz` 系統時脈）時，須搭配 Clocking Wizard 產生 `25 MHz` 像素時脈給 VGA，並依肉眼舒適度調整 `T_STEP_TICKS`。
