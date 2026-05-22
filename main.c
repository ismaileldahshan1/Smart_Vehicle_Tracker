

#include "main.h"
#include "cmsis_os.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define PC_UART     (&huart2)
#define GPS_UART    (&huart2)
#define COMM_UART   (&huart1)

#define OWNER_NUMBER               "+201000022479"
#define SPEED_THEFT_THRESHOLD_KMH  5
#define GPS_READ_WINDOW_MS         5000

#define MUX1_PORT  GPIOB
#define MUX1_PIN   GPIO_PIN_0
#define MUX1_TO_BT()   HAL_GPIO_WritePin(MUX1_PORT, MUX1_PIN, GPIO_PIN_RESET)
#define MUX1_TO_SIM()  HAL_GPIO_WritePin(MUX1_PORT, MUX1_PIN, GPIO_PIN_SET)

#define STATUS_LED_PORT  GPIOB
#define STATUS_LED_PIN   GPIO_PIN_3

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

osMutexId_t     uart1MtxHandle;
osMutexId_t     gpsMtxHandle;
osSemaphoreId_t theftSemHandle;

typedef enum { MODE_SAFE = 0, MODE_ALERT = 1 } system_mode_t;

static volatile system_mode_t g_mode        = MODE_SAFE;
static volatile int           g_alert_fired = 0;

/* Store GPS as scaled integers (lat * 1e5, lng * 1e5) to avoid float printf */
static int32_t g_gps_lat_i  = 0;
static int32_t g_gps_lng_i  = 0;
static int     g_gps_valid  = 0;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);

void MainTask(void *argument);
void AlertTask(void *argument);
void SmsTask(void *argument);

static void uart2_rx_to_pc(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_3; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_15; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF3_USART2;
    HAL_GPIO_Init(GPIOA, &g);
}

static void uart2_rx_to_gps(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_15; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_3; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);
}

static void print_msg(const char *m)
{
    HAL_UART_Transmit(PC_UART, (uint8_t *)m, strlen(m), HAL_MAX_DELAY);
}

int __io_putchar(int ch)
{
    HAL_UART_Transmit(PC_UART, (uint8_t *)&ch, 1, 100);
    return ch;
}

static void comm_tx(const char *s)
{
    HAL_UART_Transmit(COMM_UART, (uint8_t *)s, strlen(s), 1000);
}

static void comm_flush_rx(void)
{
    uint8_t b;
    while (HAL_UART_Receive(COMM_UART, &b, 1, 50) == HAL_OK) { }
}

static int comm_read(uint8_t *buf, int sz, uint32_t timeout_ms, int stop_on_prompt)
{
    memset(buf, 0, sz);
    uint32_t start = osKernelGetTickCount();
    int n = 0;
    uint8_t b;
    while ((osKernelGetTickCount() - start) < timeout_ms && n < sz - 1)
    {
        if (HAL_UART_Receive(COMM_UART, &b, 1, 50) == HAL_OK)
        {
            buf[n++] = b;
            if (stop_on_prompt && b == '>') break;
        }
    }
    buf[n] = '\0';
    return n;
}

static void gps_flush_rx(void)
{
    uint8_t b;
    while (HAL_UART_Receive(GPS_UART, &b, 1, 5) == HAL_OK) { }
    __HAL_UART_CLEAR_OREFLAG(&huart2);
}

/* Parse NMEA DDMM.MMMM coord into an int scaled by 1e5 (degrees * 100000).
 * Avoids floating point. */
static int32_t nmea_to_scaled_i(const char *s, char hemi)
{
    if (!s || !*s) return 0;
    /* Find the decimal point */
    const char *dot = strchr(s, '.');
    if (!dot) return 0;
    int int_len = (int)(dot - s);
    if (int_len < 3) return 0;

    /* deg = int part up to last 2 digits before dot */
    int deg = 0;
    for (int i = 0; i < int_len - 2; i++) deg = deg * 10 + (s[i] - '0');

    /* min_int = last 2 digits before dot */
    int min_int = (s[int_len - 2] - '0') * 10 + (s[int_len - 1] - '0');

    /* min_frac = up to 5 digits after dot, padded */
    int min_frac = 0; int n = 0;
    for (const char *p = dot + 1; *p && n < 5; p++, n++) min_frac = min_frac * 10 + (*p - '0');
    while (n < 5) { min_frac *= 10; n++; }

    /* minutes_x100000 = min_int * 100000 + min_frac */
    int32_t min_x1e5 = (int32_t)min_int * 100000 + min_frac;
    /* degrees scaled = deg * 1e5 + min_x1e5 / 60 */
    int32_t dec = (int32_t)deg * 100000 + min_x1e5 / 60;
    if (hemi == 'S' || hemi == 'W') dec = -dec;
    return dec;
}

static int parse_nmea_line(char *line, int32_t *out_lat, int32_t *out_lng)
{
    if (line[0] != '$') return 0;
    if (strncmp(line, "$GPRMC", 6) != 0 && strncmp(line, "$GNRMC", 6) != 0) return 0;
    char *f[13] = {0};
    int n = 0;
    f[n++] = line;
    for (char *p = line; *p && n < 13; p++)
    {
        if (*p == ',') { *p = '\0'; f[n++] = p + 1; }
    }
    if (n < 7) return 0;
    if (!f[2] || f[2][0] != 'A') return 0;
    if (!f[3] || !f[3][0] || !f[4] || !f[4][0]) return 0;
    if (!f[5] || !f[5][0] || !f[6] || !f[6][0]) return 0;
    *out_lat = nmea_to_scaled_i(f[3], f[4][0]);
    *out_lng = nmea_to_scaled_i(f[5], f[6][0]);
    return 1;
}

static int gps_capture_fix(uint32_t window_ms)
{
    static char line[128];
    int idx = 0;
    uint8_t b;
    uint32_t start = osKernelGetTickCount();
    gps_flush_rx();
    while ((osKernelGetTickCount() - start) < window_ms)
    {
        if (HAL_UART_Receive(GPS_UART, &b, 1, 100) != HAL_OK) continue;
        if (b == '\r' || b == '\n')
        {
            if (idx > 0)
            {
                line[idx] = '\0';
                int32_t lat, lng;
                if (parse_nmea_line(line, &lat, &lng))
                {
                    osMutexAcquire(gpsMtxHandle, osWaitForever);
                    g_gps_lat_i = lat;
                    g_gps_lng_i = lng;
                    g_gps_valid = 1;
                    osMutexRelease(gpsMtxHandle);
                    return 1;
                }
                idx = 0;
            }
        }
        else if (idx < (int)sizeof line - 1)
        {
            line[idx++] = (char)b;
        }
        else
        {
            idx = 0;
        }
    }
    return 0;
}

static uint8_t obd_rxbuf[160];

static int elm_send_check(const char *cmd, const char *expect, uint32_t timeout_ms)
{
    comm_flush_rx();
    comm_tx(cmd);
    int n = comm_read(obd_rxbuf, sizeof obd_rxbuf, timeout_ms, 1);
    if (!expect) return (n > 0);
    return (strstr((char *)obd_rxbuf, expect) != NULL);
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static int parse_speed_from_obd(void)
{
    char clean[80];
    int j = 0;
    for (int i = 0; obd_rxbuf[i] && j < (int)sizeof clean - 1; i++)
    {
        char c = obd_rxbuf[i];
        if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'))
            clean[j++] = c;
    }
    clean[j] = '\0';
    char *p = strstr(clean, "410D");
    if (!p) return -1;
    p += 4;
    if (strlen(p) < 2) return -1;
    int h = hex_val(p[0]), l = hex_val(p[1]);
    if (h < 0 || l < 0) return -1;
    return (h << 4) | l;
}

static uint8_t sim_rxbuf[256];

static int sim_cmd(const char *cmd, const char *expect, uint32_t timeout_ms)
{
    comm_flush_rx();
    comm_tx(cmd);
    int n = comm_read(sim_rxbuf, sizeof sim_rxbuf, timeout_ms, 0);
    if (!expect) return (n > 0);
    return (strstr((char *)sim_rxbuf, expect) != NULL);
}

static int sms_send(const char *number, const char *body)
{
    char buf[80];
    if (!sim_cmd("AT+CMGF=1\r\n", "OK", 2000)) return 0;
    sim_cmd("AT+CSCS=\"GSM\"\r\n", "OK", 2000);
    snprintf(buf, sizeof buf, "AT+CMGS=\"%s\"\r\n", number);
    comm_flush_rx();
    comm_tx(buf);
    osDelay(1000);
    comm_tx(body);
    uint8_t ctrlz = 0x1A;
    HAL_UART_Transmit(COMM_UART, &ctrlz, 1, 1000);
    comm_read(sim_rxbuf, sizeof sim_rxbuf, 30000, 0);
    if (strstr((char *)sim_rxbuf, "+CMGS")) { print_msg("SMS sent\r\n"); return 1; }
    print_msg("SMS fail\r\n");
    return 0;
}

/* Format scaled lat/lng (int32 * 1e5) as decimal string into buf.
 * Example: 376049530 -> "37.60495"  (NO float printf) */
static void format_coord(char *buf, int sz, int32_t val)
{
    int negative = (val < 0);
    if (negative) val = -val;
    int whole = val / 100000;
    int frac  = val % 100000;
    snprintf(buf, sz, "%s%d.%05d", negative ? "-" : "", whole, frac);
}

/* ===== Tasks ===== */

void MainTask(void *argument)
{
    print_msg("[MainTask] running\r\n");
    MUX1_TO_BT();
    uart2_rx_to_pc();

    for (;;)
    {
        uint8_t kb;
        if (HAL_UART_Receive(PC_UART, &kb, 1, 0) == HAL_OK)
        {
            if (kb == 'a' || kb == 'A')
            {
                if (g_mode != MODE_ALERT) { g_mode = MODE_ALERT; g_alert_fired = 0; print_msg(">> ALERT\r\n"); }
            }
            else if (kb == 's' || kb == 'S')
            {
                if (g_mode != MODE_SAFE) { g_mode = MODE_SAFE; g_alert_fired = 0; print_msg(">> SAFE\r\n"); }
            }
            else if (kb == 't' || kb == 'T')
            {
                if (g_mode == MODE_SAFE)
{
    print_msg(">> SMS test\r\n");
    uart2_rx_to_gps();
    osDelay(5);
    gps_capture_fix(GPS_READ_WINDOW_MS);
    uart2_rx_to_pc();
    osSemaphoreRelease(theftSemHandle);
}
       }
else if (kb == 'g' || kb == 'G')
            {
                int32_t la, ln; int v;
                osMutexAcquire(gpsMtxHandle, osWaitForever);
                la = g_gps_lat_i; ln = g_gps_lng_i; v = g_gps_valid;
                osMutexRelease(gpsMtxHandle);
                if (v)
                {
                    char la_s[16], ln_s[16];
                    format_coord(la_s, sizeof la_s, la);
                    format_coord(ln_s, sizeof ln_s, ln);
                    print_msg("GPS "); print_msg(la_s); print_msg(","); print_msg(ln_s); print_msg("\r\n");
                }
                else print_msg("GPS none\r\n");
            }
        }
        HAL_GPIO_TogglePin(STATUS_LED_PORT, STATUS_LED_PIN);
        osDelay(g_mode == MODE_ALERT ? 100 : 500);
    }
}

void AlertTask(void *argument)
{
    int fail_count = 0;
    osDelay(2000);
    print_msg("[AlertTask] running\r\n");

    osMutexAcquire(uart1MtxHandle, osWaitForever);
    MUX1_TO_BT();
    osDelay(1000);
    elm_send_check("ATZ\r",   "ELM327", 5000); osDelay(500);
    elm_send_check("ATE0\r",  "OK", 2000);
    elm_send_check("ATL0\r",  "OK", 2000);
    elm_send_check("ATS0\r",  "OK", 2000);
    elm_send_check("ATH0\r",  "OK", 2000);
    elm_send_check("ATSP6\r", "OK", 2000);
    elm_send_check("0100\r",  "4100", 8000);
    osMutexRelease(uart1MtxHandle);
    print_msg("[OBD] init done\r\n");

    for (;;)
    {
        if (g_mode != MODE_ALERT) { osDelay(200); continue; }

        osMutexAcquire(uart1MtxHandle, osWaitForever);
        MUX1_TO_BT();
        comm_flush_rx();
        comm_tx("010D\r");
        int n = comm_read(obd_rxbuf, sizeof obd_rxbuf, 2000, 1);
        int theft_now = 0;
        if (n <= 0) { fail_count++; }
        else
        {
            int speed = parse_speed_from_obd();
            if (speed >= 0)
            {
                fail_count = 0;
                if (speed > SPEED_THEFT_THRESHOLD_KMH && !g_alert_fired)
                { theft_now = 1; g_alert_fired = 1; }
            }
        }
        if (fail_count >= 10) { fail_count = 0; }
        osMutexRelease(uart1MtxHandle);

        if (theft_now)
        {
            print_msg("*** THEFT ***\r\n");
            uart2_rx_to_gps();
            osDelay(5);
            gps_capture_fix(GPS_READ_WINDOW_MS);
            uart2_rx_to_pc();
            osSemaphoreRelease(theftSemHandle);
        }
        osDelay(500);
    }
}

void SmsTask(void *argument)
{
    osDelay(500);
    print_msg("[SmsTask] running\r\n");
    osDelay(10000);

    for (;;)
    {
        osSemaphoreAcquire(theftSemHandle, osWaitForever);

        int32_t la, ln; int v;
        osMutexAcquire(gpsMtxHandle, osWaitForever);
        la = g_gps_lat_i; ln = g_gps_lng_i; v = g_gps_valid;
        osMutexRelease(gpsMtxHandle);

        char body[120];
        if (v)
        {
            char la_s[16], ln_s[16];
            format_coord(la_s, sizeof la_s, la);
            format_coord(ln_s, sizeof ln_s, ln);
            snprintf(body, sizeof body, "THEFT! %s,%s", la_s, ln_s);
        }
        else
        {
            snprintf(body, sizeof body, "THEFT! (no GPS)");
        }

       print_msg("[SMS] taking mux\r\n");
osMutexAcquire(uart1MtxHandle, osWaitForever);
MUX1_TO_SIM();
print_msg("[SMS] mux->SIM, waiting 500ms\r\n");
osDelay(500);
comm_flush_rx();

print_msg("[SMS] try AT\r\n");
int r1 = sim_cmd("AT\r\n", "OK", 2000);
print_msg(r1 ? "[SMS] AT ok\r\n" : "[SMS] AT NO REPLY\r\n");

if (r1) {
    print_msg("[SMS] try ATE0\r\n");
    sim_cmd("ATE0\r\n", "OK", 2000);
    print_msg("[SMS] sending message...\r\n");
    sms_send(OWNER_NUMBER, body);
}

MUX1_TO_BT();
osDelay(200);
osMutexRelease(uart1MtxHandle);
print_msg("[SMS] released mux\r\n");

    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();

    print_msg("\r\nBoot...\r\n");

    osKernelInitialize();
    print_msg("[1] kernel\r\n");

    const osMutexAttr_t a1 = { .name = "u1" };
    uart1MtxHandle = osMutexNew(&a1);
    print_msg(uart1MtxHandle ? "[2] mtx1 ok\r\n" : "[2] mtx1 FAIL\r\n");

    const osMutexAttr_t a2 = { .name = "g" };
    gpsMtxHandle = osMutexNew(&a2);
    print_msg(gpsMtxHandle ? "[3] mtx2 ok\r\n" : "[3] mtx2 FAIL\r\n");

    const osSemaphoreAttr_t a3 = { .name = "t" };
    theftSemHandle = osSemaphoreNew(1, 0, &a3);
    print_msg(theftSemHandle ? "[4] sem ok\r\n" : "[4] sem FAIL\r\n");

    const osThreadAttr_t d = { .name = "defaultTask", .stack_size = 1024, .priority = osPriorityNormal };
    osThreadId_t t1 = osThreadNew(MainTask, NULL, &d);
    print_msg(t1 ? "[5] t1 ok\r\n" : "[5] t1 FAIL\r\n");

    const osThreadAttr_t al = { .name = "alertTask", .stack_size = 1024, .priority = osPriorityNormal };
    osThreadId_t t2 = osThreadNew(AlertTask, NULL, &al);
    print_msg(t2 ? "[6] t2 ok\r\n" : "[6] t2 FAIL\r\n");

    const osThreadAttr_t sm = { .name = "smsTask", .stack_size = 1024, .priority = osPriorityNormal };
    osThreadId_t t3 = osThreadNew(SmsTask, NULL, &sm);
    print_msg(t3 ? "[7] t3 ok\r\n" : "[7] t3 FAIL\r\n");

    print_msg("[8] kernel start\r\n");
    osKernelStart();

    print_msg("[9] returned!\r\n");
    while (1) { }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
        Error_Handler();

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_MSI;
    RCC_OscInitStruct.MSIState            = RCC_MSI_ON;
    RCC_OscInitStruct.MSICalibrationValue = 0;
    RCC_OscInitStruct.MSIClockRange       = RCC_MSIRANGE_6;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_MSI;
    RCC_OscInitStruct.PLL.PLLM            = 1;
    RCC_OscInitStruct.PLL.PLLN            = 40;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV7;
    RCC_OscInitStruct.PLL.PLLQ            = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR            = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) Error_Handler();
}

static void MX_USART1_UART_Init(void)
{
    huart1.Instance                    = USART1;
    huart1.Init.BaudRate               = 38400;
    huart1.Init.WordLength             = UART_WORDLENGTH_8B;
    huart1.Init.StopBits               = UART_STOPBITS_1;
    huart1.Init.Parity                 = UART_PARITY_NONE;
    huart1.Init.Mode                   = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling           = UART_OVERSAMPLING_16;
    huart1.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

static void MX_USART2_UART_Init(void)
{
    huart2.Instance                    = USART2;
    huart2.Init.BaudRate               = 9600;
    huart2.Init.WordLength             = UART_WORDLENGTH_8B;
    huart2.Init.StopBits               = UART_STOPBITS_1;
    huart2.Init.Parity                 = UART_PARITY_NONE;
    huart2.Init.Mode                   = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling           = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXOVERRUNDISABLE_INIT;
    huart2.AdvancedInit.OverrunDisable = UART_ADVFEATURE_OVERRUN_DISABLE;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin   = STATUS_LED_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(STATUS_LED_PORT, &GPIO_InitStruct);

    HAL_GPIO_WritePin(MUX1_PORT, MUX1_PIN, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin   = MUX1_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MUX1_PORT, &GPIO_InitStruct);

    GPIO_InitStruct.Pin   = GPIO_PIN_3;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) HAL_IncTick();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
        HAL_GPIO_TogglePin(STATUS_LED_PORT, STATUS_LED_PIN);
        HAL_Delay(200);
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { }
#endif