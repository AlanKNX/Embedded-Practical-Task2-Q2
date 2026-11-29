# Practical Task 2 — Question 2: Pre-Emptive Priority Scheduling (Water-Tank Station Calculation Jobs)

FreeRTOS pre-emptive priority scheduling implementation on the **Seeed Studio XIAO ESP32-C3** using ESP-IDF. Five independent calculation jobs are created in ascending priority order (**A → B → C → D → E**) while `app_main()` temporarily holds Priority `6`, ensuring all five tasks enter the **Ready** state simultaneously and execute strictly in descending priority order (**E → D → C → B → A**).

---

## Task Priorities & Computation Specifications

| Task | Priority | Creation Order | Completion Order | Real-World Job | Formula | Expected |
| :--- | :---: | :---: | :---: | :--- | :--- | :---: |
| **Task E** | `5` (Highest) | 5th | **1st** | Overflow safety water-surface area | $E = \pi r^2 + 2\pi r^2 \ (r = 1.5\text{ m})$ | `21.206` |
| **Task D** | `4` | 4th | **2nd** | Pump reliability (Poisson $k = 0..2$) | $D = 1 + 4/1! + 4^2/2!$ | `13` |
| **Task C** | `3` | 3rd | **3rd** | Load index of five pump lines | $C = \sum_{n=1}^{5} (n+3)/n$ | `11.85` |
| **Task B** | `2` | 2nd | **4th** | Sensor-drift compensation ($e^2 - 1$) | $B = \sum_{m=1}^{5} 2^m/m!$ | `6.2667` |
| **Task A** | `1` (Lowest) | 1st | **5th** | End-of-shift flow totaliser ($x = 0..20$) | $A = \sum_{x=0}^{20} [x + (x+5)]$ | `525` |

---

## Scheduling Architecture & Synchronization

* **Atomic Task Creation (`PRIO_CREATOR = 6`):** `app_main()` raises its own priority above Task E (`5`) before calling `xTaskCreate()` for Tasks A, B, C, D, and E in order. This prevents Task B (`2`) from pre-empting `app_main()` mid-creation and guarantees all five tasks become **Ready** at the exact same instant.
* **Strict Priority Execution:** Because each task has a unique priority (`1`–`5`) and performs non-blocking arithmetic without `vTaskDelay()`, the single-core FreeRTOS scheduler runs each task to completion (`vTaskDelete(NULL)`) strictly in descending priority order (**E → D → C → B → A**).
* **Completion Sync & Verification (`s_done_sem`):** `app_main()` blocks on a counting semaphore (`xSemaphoreCreateCounting(5, 0)`) until all five tasks finish, then prints a formatted **Expected vs. Printed Verification Table** over UART, updates the OLED with `ORDER: E>D>C>B>A`, and turns on all three status LEDs.

---

## Hardware Pinout

| Signal / Peripheral | XIAO ESP32-C3 Pin | Connection / Notes |
| :--- | :--- | :--- |
| **Red LED** | `GPIO3` (D1) | 220 Ω–330 Ω series resistor to GND (all-jobs-complete indicator) |
| **Green LED** | `GPIO4` (D2) | 220 Ω–330 Ω series resistor to GND (all-jobs-complete indicator) |
| **Yellow LED** | `GPIO5` (D3) | 220 Ω–330 Ω series resistor to GND (all-jobs-complete indicator) |
| **OLED SDA** | `GPIO6` (D4) | SSD1306 128×32 I2C (`0x3C`) — displays `ALL 5 JOBS DONE` & `ORDER: E>D>C>B>A` |
| **OLED SCL** | `GPIO7` (D5) | SSD1306 128×32 I2C (`0x3C`) |
| **USB Serial** | USB-C | 115200 baud console output (iteration partial sums & verification table) |

---

## Repository Structure

```text
├── CMakeLists.txt          # Top-level ESP-IDF project configuration
├── sdkconfig               # Saved FreeRTOS configuration (CONFIG_FREERTOS_HZ=100)
└── main/
    ├── CMakeLists.txt      # Component dependencies (esp_driver_gpio, esp_driver_i2c, esp_timer)
    └── main.c              # Tasks A–E, priority-guarded creation, OLED & verification table
