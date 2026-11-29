/**
 * EGB 4143 - Real-Time Embedded Systems
 * Practical Task #2 - Question 2: Pre-Emptive Priority Scheduling
 * Water-Tank Station Calculation Jobs
 *
 * Board : Seeed Studio XIAO ESP32-C3
 * OLED  : 0.91" SSD1306 128x32 I2C (SDA = GPIO6, SCL = GPIO7, Addr = 0x3C)
 * LEDs  : Red = GPIO3, Green = GPIO4, Yellow = GPIO5
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* -------------------- Hardware Pin Definitions -------------------- */
#define LED_RED_GPIO            GPIO_NUM_3   /* D1 */
#define LED_GREEN_GPIO          GPIO_NUM_4   /* D2 */
#define LED_YELLOW_GPIO         GPIO_NUM_5   /* D3 */

#define I2C_SDA_GPIO            GPIO_NUM_6   /* D4 */
#define I2C_SCL_GPIO            GPIO_NUM_7   /* D5 */
#define I2C_PORT_NUM            I2C_NUM_0
#define I2C_CLOCK_HZ            400000
#define OLED_I2C_ADDR           0x3C

/* -------------------- Task Priorities (R1) -------------------- */
#define PRIO_TASK_A             1            /* Lowest: End-of-shift totaliser */
#define PRIO_TASK_B             2            /* Sensor-drift compensation */
#define PRIO_TASK_C             3            /* Load index of 5 pump lines */
#define PRIO_TASK_D             4            /* Pump reliability (Poisson) */
#define PRIO_TASK_E             5            /* Highest: Overflow safety */
#define PRIO_CREATOR            6            /* Temporary priority for atomic creation */

#define TASK_STACK_SIZE         3072
#define TOTAL_JOBS              5

/* -------------------- Problem Constants -------------------- */
#define TANK_RADIUS_M           1.5          /* r = 1.5 m for Task E */
#define NUM_TANKS               3            /* 1 main + 2 identical reserve tanks */
#define POISSON_LAMBDA          4.0          /* 4 trips per hour for Task D */
#define POISSON_MAX_K           2            /* k = 0, 1, 2 */
#define PUMP_LINES              5            /* n = 1 to 5 for Task C */
#define DRIFT_TERMS             5            /* m = 1 to 5 for Task B */
#define SHIFT_HOURS_MAX         20           /* x = 0 to 20 for Task A */

/* -------------------- Result Table Data Structure -------------------- */
typedef struct {
    char task_id;
    uint8_t priority;
    uint8_t finish_order;
    const char *job_desc;
    const char *expected_str;
    char computed_str[16];
    bool is_match;
} job_result_t;

static job_result_t s_results[TOTAL_JOBS];
static uint8_t s_finish_count = 0;
static portMUX_TYPE s_result_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_done_sem = NULL;
static i2c_master_dev_handle_t s_oled_dev = NULL;

/* Minimal 5x7 uppercase font for OLED summary */
typedef struct {
    char ch;
    uint8_t col[5];
} glyph_t;

static const glyph_t FONT_5X7[] = {
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00}},
    {':', {0x00, 0x36, 0x36, 0x00, 0x00}},
    {'-', {0x08, 0x08, 0x08, 0x08, 0x08}},
    {'>', {0x41, 0x22, 0x14, 0x08, 0x00}},
    {'A', {0x7E, 0x11, 0x11, 0x11, 0x7E}},
    {'B', {0x7F, 0x49, 0x49, 0x49, 0x36}},
    {'C', {0x3E, 0x41, 0x41, 0x41, 0x22}},
    {'D', {0x7F, 0x41, 0x41, 0x22, 0x1C}},
    {'E', {0x7F, 0x49, 0x49, 0x49, 0x41}},
    {'I', {0x00, 0x41, 0x7F, 0x41, 0x00}},
    {'J', {0x20, 0x40, 0x41, 0x3F, 0x01}},
    {'L', {0x7F, 0x40, 0x40, 0x40, 0x40}},
    {'M', {0x7F, 0x02, 0x0C, 0x02, 0x7F}},
    {'N', {0x7F, 0x04, 0x08, 0x10, 0x7F}},
    {'O', {0x3E, 0x41, 0x41, 0x41, 0x3E}},
    {'P', {0x7F, 0x09, 0x09, 0x09, 0x06}},
    {'Q', {0x3E, 0x41, 0x51, 0x21, 0x5E}},
    {'R', {0x7F, 0x09, 0x19, 0x29, 0x46}},
    {'S', {0x46, 0x49, 0x49, 0x49, 0x31}},
    {'T', {0x01, 0x01, 0x7F, 0x01, 0x01}},
    {'U', {0x3F, 0x40, 0x40, 0x40, 0x3F}},
    {'.', {0x00, 0x60, 0x60, 0x00, 0x00}},
    {'2', {0x42, 0x61, 0x51, 0x49, 0x46}},
    {'5', {0x27, 0x45, 0x45, 0x45, 0x39}},
};

/* -------------------- OLED Helper Functions (128x32) -------------------- */
static esp_err_t oled_send_cmds(const uint8_t *cmds, size_t len)
{
    uint8_t buf[32];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = 0x00;
    memcpy(&buf[1], cmds, len);
    return i2c_master_transmit(s_oled_dev, buf, len + 1, 100);
}

static void oled_clear_page(uint8_t page)
{
    uint8_t pos[] = {(uint8_t)(0xB0 | (page & 0x03)), 0x00, 0x10};
    uint8_t zeros[129];
    zeros[0] = 0x40;
    memset(&zeros[1], 0x00, 128);
    oled_send_cmds(pos, sizeof(pos));
    i2c_master_transmit(s_oled_dev, zeros, sizeof(zeros), 100);
}

static void oled_print_line(uint8_t page, const char *text)
{
    oled_clear_page(page);
    uint8_t pos[] = {(uint8_t)(0xB0 | (page & 0x03)), 0x00, 0x10};
    oled_send_cmds(pos, sizeof(pos));

    uint8_t line_buf[129];
    line_buf[0] = 0x40;
    memset(&line_buf[1], 0x00, 128);

    size_t col = 0;
    for (size_t i = 0; text[i] != '\0' && (col + 6) <= 128; i++) {
        const uint8_t *glyph = FONT_5X7[0].col;
        for (size_t g = 0; g < sizeof(FONT_5X7) / sizeof(FONT_5X7[0]); g++) {
            if (FONT_5X7[g].ch == text[i]) {
                glyph = FONT_5X7[g].col;
                break;
            }
        }
        memcpy(&line_buf[1 + col], glyph, 5);
        col += 6;
    }
    i2c_master_transmit(s_oled_dev, line_buf, sizeof(line_buf), 100);
}

static void oled_init_128x32(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT_NUM,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_I2C_ADDR,
        .scl_speed_hz = I2C_CLOCK_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &s_oled_dev));

    const uint8_t init_seq[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x02,
        0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    oled_send_cmds(init_seq, sizeof(init_seq));
    for (uint8_t p = 0; p < 4; p++) {
        oled_clear_page(p);
    }
}

/* Store each completed task's result in finish order for the final table */
static void record_job_result(char task_id,
                              uint8_t priority,
                              const char *job_desc,
                              const char *expected_str,
                              const char *computed_str)
{
    portENTER_CRITICAL(&s_result_mux);
    if (s_finish_count < TOTAL_JOBS) {
        job_result_t *entry = &s_results[s_finish_count];
        entry->task_id = task_id;
        entry->priority = priority;
        entry->finish_order = s_finish_count + 1;
        entry->job_desc = job_desc;
        entry->expected_str = expected_str;
        strncpy(entry->computed_str, computed_str, sizeof(entry->computed_str) - 1);
        entry->computed_str[sizeof(entry->computed_str) - 1] = '\0';
        entry->is_match = (strcmp(expected_str, entry->computed_str) == 0);
        s_finish_count++;
    }
    portEXIT_CRITICAL(&s_result_mux);
}

/* ============================================================================
 * Task A (Priority 1 - Lowest): End-of-Shift Flow Totaliser
 * Formula: A = sum_{x=0}^{20} [ x + (x + 5) ]   | Expected = 525
 * ============================================================================ */
static void task_A_totaliser(void *pvParameters)
{
    (void)pvParameters;
    int partial_sum = 0;
    char final_str[16];

    printf("\n[Task A | Prio %d] START: End-of-shift flow totaliser\n", PRIO_TASK_A);
    for (int x = 0; x <= SHIFT_HOURS_MAX; x++) {
        partial_sum += (x + (x + 5));
        printf("[Task A] Iter x=%2d -> partial sum = %d\n", x, partial_sum);
    }
    snprintf(final_str, sizeof(final_str), "%d", partial_sum);
    printf("[Task A] FINAL SUM = %s (Expected: 525) -> DONE\n", final_str);

    record_job_result('A', PRIO_TASK_A, "End-of-shift totaliser", "525", final_str);
    xSemaphoreGive(s_done_sem);
    vTaskDelete(NULL);
}

/* ============================================================================
 * Task B (Priority 2): Sensor-Drift Compensation (Truncated Series for e^2 - 1)
 * Formula: B = sum_{m=1}^{5} (2^m / m!)         | Expected = 6.2667
 * ============================================================================ */
static void task_B_drift(void *pvParameters)
{
    (void)pvParameters;
    double partial_sum = 0.0;
    double numerator = 1.0;
    double factorial = 1.0;
    char final_str[16];

    printf("\n[Task B | Prio %d] START: Sensor-drift compensation\n", PRIO_TASK_B);
    for (int m = 1; m <= DRIFT_TERMS; m++) {
        numerator *= 2.0;
        factorial *= (double)m;
        partial_sum += (numerator / factorial);
        printf("[Task B] Iter m=%d  -> partial sum = %.4f\n", m, partial_sum);
    }
    snprintf(final_str, sizeof(final_str), "%.4f", partial_sum);
    printf("[Task B] FINAL SUM = %s (Expected: 6.2667) -> DONE\n", final_str);

    record_job_result('B', PRIO_TASK_B, "Sensor-drift comp.", "6.2667", final_str);
    xSemaphoreGive(s_done_sem);
    vTaskDelete(NULL);
}

/* ============================================================================
 * Task C (Priority 3): Load Index of Five Pump Lines
 * Formula: C = sum_{n=1}^{5} (n + 3) / n        | Expected = 11.85
 * ============================================================================ */
static void task_C_load(void *pvParameters)
{
    (void)pvParameters;
    double partial_sum = 0.0;
    char final_str[16];

    printf("\n[Task C | Prio %d] START: Load index of five pump lines\n", PRIO_TASK_C);
    for (int n = 1; n <= PUMP_LINES; n++) {
        partial_sum += (double)(n + 3) / (double)n;
        printf("[Task C] Iter n=%d  -> partial sum = %.2f\n", n, partial_sum);
    }
    snprintf(final_str, sizeof(final_str), "%.2f", partial_sum);
    printf("[Task C] FINAL SUM = %s (Expected: 11.85) -> DONE\n", final_str);

    record_job_result('C', PRIO_TASK_C, "Pump-line load index", "11.85", final_str);
    xSemaphoreGive(s_done_sem);
    vTaskDelete(NULL);
}

/* ============================================================================
 * Task D (Priority 4): Pump Reliability (Poisson Terms for k = 0, 1, 2)
 * Formula: D = 1 + 4/1! + 4^2/2!                | Expected = 13
 * ============================================================================ */
static void task_D_reliability(void *pvParameters)
{
    (void)pvParameters;
    double partial_sum = 0.0;
    double power_term = 1.0;
    double factorial = 1.0;
    char final_str[16];

    printf("\n[Task D | Prio %d] START: Pump reliability (Poisson k=0..2)\n", PRIO_TASK_D);
    for (int k = 0; k <= POISSON_MAX_K; k++) {
        if (k > 0) {
            power_term *= POISSON_LAMBDA;
            factorial *= (double)k;
        }
        partial_sum += (power_term / factorial);
        printf("[Task D] Iter k=%d  -> partial sum = %.0f\n", k, partial_sum);
    }
    snprintf(final_str, sizeof(final_str), "%.0f", partial_sum);
    printf("[Task D] FINAL SUM = %s (Expected: 13) -> DONE\n", final_str);

    record_job_result('D', PRIO_TASK_D, "Pump reliability", "13", final_str);
    xSemaphoreGive(s_done_sem);
    vTaskDelete(NULL);
}

/* ============================================================================
 * Task E (Priority 5 - Highest): Overflow Safety Water-Surface Area
 * Formula: E = pi*r^2 + 2*pi*r^2, r = 1.5 m     | Expected = 21.206
 * ============================================================================ */
static void task_E_overflow(void *pvParameters)
{
    (void)pvParameters;
    double partial_sum = 0.0;
    const double single_tank_area = M_PI * TANK_RADIUS_M * TANK_RADIUS_M;
    char final_str[16];

    printf("\n[Task E | Prio %d] START: Overflow safety surface area (r=%.1fm)\n",
           PRIO_TASK_E, TANK_RADIUS_M);
    for (int tank = 1; tank <= NUM_TANKS; tank++) {
        partial_sum += single_tank_area;
        printf("[Task E] Iter tank=%d -> partial sum = %.3f\n", tank, partial_sum);
    }
    snprintf(final_str, sizeof(final_str), "%.3f", partial_sum);
    printf("[Task E] FINAL SUM = %s (Expected: 21.206) -> DONE\n", final_str);

    record_job_result('E', PRIO_TASK_E, "Overflow safety area", "21.206", final_str);
    xSemaphoreGive(s_done_sem);
    vTaskDelete(NULL);
}

/* Print the final verification table comparing expected vs computed values */
static void print_final_summary_table(void)
{
    printf("\n+------+----------+-------+------------------------+----------+----------+--------+\n");
    printf("| Task | Priority | Order | Real-World Job         | Expected | Printed  | Status |\n");
    printf("+------+----------+-------+------------------------+----------+----------+--------+\n");
    for (uint8_t i = 0; i < TOTAL_JOBS; i++) {
        printf("|  %c   |    %u     |  #%u   | %-22s | %8s | %8s | %-6s |\n",
               s_results[i].task_id,
               s_results[i].priority,
               s_results[i].finish_order,
               s_results[i].job_desc,
               s_results[i].expected_str,
               s_results[i].computed_str,
               s_results[i].is_match ? "MATCH" : "FAIL");
    }
    printf("+------+----------+-------+------------------------+----------+----------+--------+\n");
    printf("Completion Sequence: %c -> %c -> %c -> %c -> %c\n\n",
           s_results[0].task_id, s_results[1].task_id, s_results[2].task_id,
           s_results[3].task_id, s_results[4].task_id);
}

/* ============================================================================
 * Main Entry Point
 * ============================================================================ */
void app_main(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_RED_GPIO) |
                        (1ULL << LED_GREEN_GPIO) |
                        (1ULL << LED_YELLOW_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(LED_RED_GPIO, 0);
    gpio_set_level(LED_GREEN_GPIO, 0);
    gpio_set_level(LED_YELLOW_GPIO, 0);

    oled_init_128x32();
    oled_print_line(0, "Q2: PRE-EMPTION");
    oled_print_line(2, "RUNNING JOBS...");

    s_done_sem = xSemaphoreCreateCounting(TOTAL_JOBS, 0);
    configASSERT(s_done_sem != NULL);

    printf("\n========================================================\n");
    printf("Q2: Pre-Emptive Priority Scheduling - Water-Tank Station\n");
    printf("Creating tasks in order: A(1), B(2), C(3), D(4), E(5)\n");
    printf("========================================================\n");

    /* Raise app_main above Task E (5) so A..E become Ready simultaneously (R3) */
    vTaskPrioritySet(NULL, PRIO_CREATOR);

    xTaskCreate(task_A_totaliser,   "Task_A", TASK_STACK_SIZE, NULL, PRIO_TASK_A, NULL);
    xTaskCreate(task_B_drift,       "Task_B", TASK_STACK_SIZE, NULL, PRIO_TASK_B, NULL);
    xTaskCreate(task_C_load,        "Task_C", TASK_STACK_SIZE, NULL, PRIO_TASK_C, NULL);
    xTaskCreate(task_D_reliability, "Task_D", TASK_STACK_SIZE, NULL, PRIO_TASK_D, NULL);
    xTaskCreate(task_E_overflow,    "Task_E", TASK_STACK_SIZE, NULL, PRIO_TASK_E, NULL);

    /* Block here so E -> D -> C -> B -> A execute in strict priority order */
    for (uint8_t i = 0; i < TOTAL_JOBS; i++) {
        xSemaphoreTake(s_done_sem, portMAX_DELAY);
    }

    print_final_summary_table();

    char oled_order[24];
    snprintf(oled_order, sizeof(oled_order), "ORDER: %c>%c>%c>%c>%c",
             s_results[0].task_id, s_results[1].task_id, s_results[2].task_id,
             s_results[3].task_id, s_results[4].task_id);
    oled_print_line(0, "ALL 5 JOBS DONE");
    oled_print_line(2, oled_order);

    gpio_set_level(LED_RED_GPIO, 1);
    gpio_set_level(LED_GREEN_GPIO, 1);
    gpio_set_level(LED_YELLOW_GPIO, 1);
}