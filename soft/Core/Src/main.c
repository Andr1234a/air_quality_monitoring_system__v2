/* USER CODE BEGIN Header */
/* USER CODE END Header */
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
/* USER CODE END Includes */

I2C_HandleTypeDef hi2c1;   /* I2C1: LCD */
I2C_HandleTypeDef hi2c2;   /* I2C2: HTU21D */

TIM_HandleTypeDef htim1;   /* TIM1: buzzer PWM */
TIM_HandleTypeDef htim2;   /* TIM2: encoder */

/* USER CODE BEGIN PD */

/* ---------- HTU21D ---------- */
#define HTU21D_ADDR             (0x40U << 1) /* Sensor address for HAL */
#define HTU21D_CMD_TEMP_NOHOLD  0xF3U        /* Start temperature measurement */
#define HTU21D_CMD_HUM_NOHOLD   0xF5U        /* Start humidity measurement */
#define HTU21D_CMD_SOFT_RESET   0xFEU        /* Soft reset */
#define HTU21D_TEMP_WAIT_MS     70U          /* Max temperature conversion time */
#define HTU21D_HUM_WAIT_MS      30U          /* Max humidity conversion time */
#define HTU21D_FAIL_LIMIT       3U           /* Failures in a row -> "Sensor error" */
#define MEASURE_PERIOD_MS       1000U        /* Measurement period */

/* Sensor state machine states */
#define HTU_IDLE                0            /* Waiting for next period */
#define HTU_WAIT_TEMP           1            /* Temperature is converting */
#define HTU_WAIT_HUM            2            /* Humidity is converting */

/* ---------- LCD1602 ---------- */
#define LCD_ADDR                (0x27U << 1) /* PCF8574 address */
#define LCD_BL                  0x08U        /* Backlight bit */
#define LCD_EN                  0x04U        /* Enable bit */
#define LCD_RS                  0x01U        /* Register select bit (1 = data) */
#define LCD_COLS                16U          /* Characters per line */

/* ---------- Button ---------- */
#define BTN_DEBOUNCE_MS         40U          /* Debounce time */
#define BTN_DOUBLE_MS           350U         /* Max gap for a double click */
#define BTN_NONE                0            /* No click event */
#define BTN_SINGLE              1            /* Single click event */
#define BTN_DOUBLE              2            /* Double click event */

/* ---------- Encoder ---------- */
#define ENCODER_COUNTS_PER_DETENT  4         /* Timer counts per detent (4 or 2) */
#define ENCODER_INVERT             0         /* 1 = reverse direction */

/* ---------- Buzzer ---------- */
#define BUZZER_DUTY             250U         /* 50% duty (ARR = 499, 2 kHz) */
#define BEEP_MS                 300U         /* Beep / pause length */

/* ---------- Thresholds ---------- */
#define DEF_TEMP_MAX            30           /* Default max temperature, C */
#define DEF_HUM_MAX             70           /* Default max humidity, % */
#define TEMP_LIM_MIN            (-20)        /* Min allowed temperature threshold */
#define TEMP_LIM_MAX            80           /* Max allowed temperature threshold */
#define HUM_LIM_MIN             0            /* Min allowed humidity threshold */
#define HUM_LIM_MAX             100          /* Max allowed humidity threshold */

/* ---------- Flash (EEPROM emulation, last 1 KB page) ---------- */
#define SETTINGS_PAGE_ADDR      0x0800FC00UL /* Settings page address */
#define SETTINGS_MAGIC          0xA55AU      /* Valid data marker */

/* ---------- UI states ---------- */
#define ST_MONITOR              0            /* Main screen */
#define ST_SET_TEMP             1            /* Editing temperature threshold */
#define ST_SET_HUM              2            /* Editing humidity threshold */

/* USER CODE END PD */

/* USER CODE BEGIN PV */

/* Thresholds: active values and values being edited in the menu */
static int16_t temp_max  = DEF_TEMP_MAX;
static int16_t hum_max   = DEF_HUM_MAX;
static int16_t edit_temp = DEF_TEMP_MAX;
static int16_t edit_hum  = DEF_HUM_MAX;

/* Application state */
static uint8_t state        = ST_MONITOR;
static uint8_t alarm_active = 0;   /* 1 = threshold exceeded */
static uint8_t alarm_muted  = 0;   /* 1 = siren switched off by button */

/* Sensor */
static uint8_t  htu_state = HTU_IDLE;
static uint32_t htu_tick  = 0;     /* Time when conversion started */
static uint32_t htu_cycle = 0;     /* Time when measurement cycle started */
static uint8_t  htu_fail  = 0;     /* Failures in a row */
static uint8_t  sensor_ok = 0;     /* 1 = data is valid */
static int16_t  temp_x10  = 0;     /* Temperature * 10 */
static int16_t  hum_x10   = 0;     /* Humidity * 10 */

/* Button */
static uint8_t  btn_level  = 1;    /* Stable level: 1 = released, 0 = pressed */
static uint8_t  btn_clicks = 0;    /* Presses counted in current sequence */
static uint32_t btn_last_change = 0; /* Last accepted level change (debounce) */
static uint32_t btn_last_click  = 0; /* Last press time */

/* Encoder */
static uint16_t enc_last  = 0;     /* Previous counter value */
static int16_t  enc_accum = 0;     /* Counts not yet converted to detents */

/* LCD cache: a line is re-sent only if its text changed */
static char lcd_cache[2][LCD_COLS + 1];

/* USER CODE END PV */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);

/* USER CODE BEGIN 0 */

/* =========================================================================
 *  LCD1602 via PCF8574 (4-bit mode)
 *  PCF8574 pins: P0=RS, P1=RW, P2=EN, P3=BL, P4..P7=D4..D7
 * ========================================================================= */

/* Send one nibble (used only in init) */
static void Lcd_WriteNibbleRaw(uint8_t nibble)
{
    uint8_t d = (uint8_t)((nibble << 4) | LCD_BL);
    uint8_t buf[2] = { (uint8_t)(d | LCD_EN), d };
    HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDR, buf, 2, 20);
}

/* Send a byte: rs = 0 for command, LCD_RS for data */
static void Lcd_WriteByte(uint8_t data, uint8_t rs)
{
    uint8_t hi = (uint8_t)((data & 0xF0U) | LCD_BL | rs);
    uint8_t lo = (uint8_t)(((data << 4) & 0xF0U) | LCD_BL | rs);
    uint8_t buf[4] = { (uint8_t)(hi | LCD_EN), hi, (uint8_t)(lo | LCD_EN), lo };
    HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDR, buf, 4, 20);
}

/* Send a command (clear / home need extra time) */
static void Lcd_Cmd(uint8_t cmd)
{
    Lcd_WriteByte(cmd, 0);
    if (cmd == 0x01U || cmd == 0x02U) {
        HAL_Delay(2);
    }
}

/* Standard init sequence into 4-bit mode */
static void Lcd_Init(void)
{
    HAL_Delay(50);
    Lcd_WriteNibbleRaw(0x03); HAL_Delay(5);
    Lcd_WriteNibbleRaw(0x03); HAL_Delay(1);
    Lcd_WriteNibbleRaw(0x03); HAL_Delay(1);
    Lcd_WriteNibbleRaw(0x02); HAL_Delay(1);

    Lcd_Cmd(0x28);   /* 4-bit, 2 lines, 5x8 */
    Lcd_Cmd(0x0C);   /* Display on, cursor off */
    Lcd_Cmd(0x01);   /* Clear */
    Lcd_Cmd(0x06);   /* Auto increment */

    memset(lcd_cache, 0, sizeof(lcd_cache));
}

/* Print a line padded with spaces; skip if unchanged */
static void Lcd_PrintLine(uint8_t row, const char *text)
{
    char line[LCD_COLS + 1];
    uint8_t i = 0;

    while (i < LCD_COLS && text[i] != '\0') {
        line[i] = text[i];
        i++;
    }
    while (i < LCD_COLS) {
        line[i++] = ' ';
    }
    line[LCD_COLS] = '\0';

    if (memcmp(line, lcd_cache[row], LCD_COLS) == 0) {
        return;
    }
    memcpy(lcd_cache[row], line, LCD_COLS + 1);

    Lcd_Cmd((uint8_t)(0x80U | (row ? 0x40U : 0x00U)));
    for (i = 0; i < LCD_COLS; i++) {
        Lcd_WriteByte((uint8_t)line[i], LCD_RS);
    }
}

/* =========================================================================
 *  HTU21D on I2C2 (non-blocking)
 * ========================================================================= */

/* Send a command to the sensor, 1 = OK */
static int Htu_SendCmd(uint8_t cmd)
{
    return (HAL_I2C_Master_Transmit(&hi2c2, HTU21D_ADDR, &cmd, 1, 20) == HAL_OK);
}

/* Read a result (CRC byte is read but not checked).
 * Status bit1 must be 0 for temperature and 1 for humidity. 1 = OK */
static int Htu_ReadRaw(uint16_t *raw, uint8_t expect_hum)
{
    uint8_t b[3];

    if (HAL_I2C_Master_Receive(&hi2c2, HTU21D_ADDR, b, 3, 20) != HAL_OK) {
        return 0;
    }
    if (((b[1] >> 1) & 0x01U) != expect_hum) {
        return 0;
    }
    *raw = (uint16_t)((((uint16_t)b[0] << 8) | b[1]) & 0xFFFCU);
    return 1;
}

/* Count a failure, reset the I2C2 bus and restart the cycle */
static void Htu_Fail(void)
{
    if (htu_fail < 255U) {
        htu_fail++;
    }
    if (htu_fail >= HTU21D_FAIL_LIMIT) {
        sensor_ok = 0;
    }
    __HAL_RCC_I2C2_FORCE_RESET();
    __HAL_RCC_I2C2_RELEASE_RESET();
    HAL_I2C_DeInit(&hi2c2);
    HAL_I2C_Init(&hi2c2);

    htu_state = HTU_IDLE;
    htu_cycle = HAL_GetTick();
}

/* Soft reset the sensor, first measurement starts right away */
static void Htu_Init(void)
{
    HAL_Delay(30);
    if (!Htu_SendCmd(HTU21D_CMD_SOFT_RESET)) {
        Htu_Fail();
    }
    HAL_Delay(30);
    htu_state = HTU_IDLE;
    htu_cycle = HAL_GetTick() - MEASURE_PERIOD_MS;
}

/* Measurement state machine: temperature, then humidity */
static void Htu_Process(void)
{
    uint32_t now = HAL_GetTick();
    uint16_t raw;

    if (htu_state == HTU_IDLE) {
        if ((now - htu_cycle) >= MEASURE_PERIOD_MS) {
            htu_cycle = now;
            if (Htu_SendCmd(HTU21D_CMD_TEMP_NOHOLD)) {
                htu_tick  = now;
                htu_state = HTU_WAIT_TEMP;
            } else {
                Htu_Fail();
            }
        }
    }
    else if (htu_state == HTU_WAIT_TEMP) {
        if ((now - htu_tick) >= HTU21D_TEMP_WAIT_MS) {
            if (Htu_ReadRaw(&raw, 0U)) {
                float t = (-46.85f + 175.72f * ((float)raw / 65536.0f)) * 10.0f;
                temp_x10 = (int16_t)(t + ((t >= 0.0f) ? 0.5f : -0.5f));

                if (Htu_SendCmd(HTU21D_CMD_HUM_NOHOLD)) {
                    htu_tick  = now;
                    htu_state = HTU_WAIT_HUM;
                } else {
                    Htu_Fail();
                }
            } else {
                Htu_Fail();
            }
        }
    }
    else if (htu_state == HTU_WAIT_HUM) {
        if ((now - htu_tick) >= HTU21D_HUM_WAIT_MS) {
            if (Htu_ReadRaw(&raw, 1U)) {
                float h = (-6.0f + 125.0f * ((float)raw / 65536.0f)) * 10.0f;
                int16_t hv = (int16_t)(h + ((h >= 0.0f) ? 0.5f : -0.5f));
                if (hv < 0)    { hv = 0; }
                if (hv > 1000) { hv = 1000; }
                hum_x10   = hv;
                sensor_ok = 1;
                htu_fail  = 0;
                htu_state = HTU_IDLE;
            } else {
                Htu_Fail();
            }
        }
    }
    else {
        htu_state = HTU_IDLE;
    }
}

/* =========================================================================
 *  Encoder button (PA2, polling)
 * ========================================================================= */

/* Poll and debounce the button, return BTN_NONE / BTN_SINGLE / BTN_DOUBLE.
 * A single click is reported after the double-click window expires. */
static uint8_t Button_Get(void)
{
    uint8_t  lvl = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) ? 1U : 0U;
    uint32_t now = HAL_GetTick();

    if ((lvl != btn_level) && ((now - btn_last_change) >= BTN_DEBOUNCE_MS)) {
        btn_level       = lvl;
        btn_last_change = now;
        if (lvl == 0U) {                 /* Pressed */
            btn_last_click = now;
            if (btn_clicks < 2U) {
                btn_clicks++;
            }
        }
    }

    if (btn_clicks >= 2U) {
        btn_clicks = 0;
        return BTN_DOUBLE;
    }
    if ((btn_clicks == 1U) && ((now - btn_last_click) >= BTN_DOUBLE_MS)) {
        btn_clicks = 0;
        return BTN_SINGLE;
    }
    return BTN_NONE;
}

/* =========================================================================
 *  Encoder (TIM2)
 * ========================================================================= */

/* Return detents turned since last call (sign = direction) */
static int16_t Encoder_GetSteps(void)
{
    uint16_t cur = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    enc_accum = (int16_t)(enc_accum + (int16_t)(cur - enc_last));
    enc_last  = cur;

    int16_t steps = (int16_t)(enc_accum / ENCODER_COUNTS_PER_DETENT);
    enc_accum = (int16_t)(enc_accum - steps * ENCODER_COUNTS_PER_DETENT);

#if ENCODER_INVERT
    steps = (int16_t)(-steps);
#endif
    return steps;
}

/* =========================================================================
 *  Buzzer (TIM1 CH1, PA8)
 * ========================================================================= */

/* Intermittent beep while alarm is active, not muted and on main screen */
static void Buzzer_Process(void)
{
    if (alarm_active && !alarm_muted && (state == ST_MONITOR) &&
        ((HAL_GetTick() % (2U * BEEP_MS)) < BEEP_MS)) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, BUZZER_DUTY);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    }
}

/* =========================================================================
 *  Settings in Flash
 * ========================================================================= */

/* Save thresholds: {magic, temp, hum, checksum}. 1 = OK */
static int Settings_Save(void)
{
    uint16_t w[4];
    w[0] = SETTINGS_MAGIC;
    w[1] = (uint16_t)temp_max;
    w[2] = (uint16_t)hum_max;
    w[3] = (uint16_t)(w[0] ^ w[1] ^ w[2] ^ 0x5AA5U);

    FLASH_EraseInitTypeDef er = {0};
    uint32_t page_err = 0;
    er.TypeErase   = FLASH_TYPEERASE_PAGES;
    er.PageAddress = SETTINGS_PAGE_ADDR;
    er.NbPages     = 1;

    if (HAL_FLASH_Unlock() != HAL_OK) {
        return 0;
    }
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&er, &page_err);
    for (uint8_t i = 0; (i < 4U) && (st == HAL_OK); i++) {
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
                               SETTINGS_PAGE_ADDR + 2U * i, w[i]);
    }
    HAL_FLASH_Lock();
    if (st != HAL_OK) {
        return 0;
    }

    /* Verify what was written */
    const uint16_t *p = (const uint16_t *)SETTINGS_PAGE_ADDR;
    for (uint8_t i = 0; i < 4U; i++) {
        if (p[i] != w[i]) {
            return 0;
        }
    }
    return 1;
}

/* Load thresholds; if data is invalid use defaults and store them */
static void Settings_Load(void)
{
    const uint16_t *p = (const uint16_t *)SETTINGS_PAGE_ADDR;

    if ((p[0] == SETTINGS_MAGIC) &&
        (p[3] == (uint16_t)(p[0] ^ p[1] ^ p[2] ^ 0x5AA5U))) {
        int16_t t = (int16_t)p[1];
        int16_t h = (int16_t)p[2];
        if ((t >= TEMP_LIM_MIN) && (t <= TEMP_LIM_MAX) &&
            (h >= HUM_LIM_MIN)  && (h <= HUM_LIM_MAX)) {
            temp_max = t;
            hum_max  = h;
            return;
        }
    }
    temp_max = DEF_TEMP_MAX;
    hum_max  = DEF_HUM_MAX;
    Settings_Save();
}

/* =========================================================================
 *  Display
 * ========================================================================= */

/* Draw the screen for the current state */
static void Ui_Process(void)
{
    char l0[24];
    char l1[24];

    if (state == ST_MONITOR) {
        if (!sensor_ok) {
            if (htu_fail >= HTU21D_FAIL_LIMIT) {
                snprintf(l0, sizeof(l0), "Sensor error");
            } else {
                snprintf(l0, sizeof(l0), "Measuring...");
            }
            l1[0] = '\0';
        } else {
            int16_t t = temp_x10;
            char sign = ' ';
            if (t < 0) { sign = '-'; t = (int16_t)(-t); }

            /* Alarm icon in the top right corner: '!' = sounding, 'x' = muted */
            char ind = ' ';
            if (alarm_active) {
                ind = alarm_muted ? 'x' : '!';
            }

            snprintf(l0, sizeof(l0), "Temp:%c%2d.%d\337C   %c",
                     sign, t / 10, t % 10, ind);
            snprintf(l1, sizeof(l1), "Hum:%3d.%d%%", hum_x10 / 10, hum_x10 % 10);
        }
    }
    else if (state == ST_SET_TEMP) {
        snprintf(l0, sizeof(l0), "Set temp max 1/2");
        snprintf(l1, sizeof(l1), "Value: %3d\337C", edit_temp);
    }
    else {
        snprintf(l0, sizeof(l0), "Set hum max  2/2");
        snprintf(l1, sizeof(l1), "Value: %3d%%", edit_hum);
    }

    Lcd_PrintLine(0, l0);
    Lcd_PrintLine(1, l1);
}

/* =========================================================================
 *  Application
 * ========================================================================= */

/* Apply edited thresholds, save to Flash, show result, go to main screen */
static void App_SaveAndExit(void)
{
    temp_max = edit_temp;
    hum_max  = edit_hum;

    if (Settings_Save()) {
        Lcd_PrintLine(0, "Settings saved");
    } else {
        Lcd_PrintLine(0, "Flash save error");
    }
    Lcd_PrintLine(1, "");
    HAL_Delay(800);

    Encoder_GetSteps();          /* Drop steps made during the delay */
    state = ST_MONITOR;
}

/* Start peripherals, show startup screen, load settings */
static void App_Init(void)
{
    /* Encoder */
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    enc_last  = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    enc_accum = 0;

    /* Buzzer PWM (silent at start) */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    Lcd_Init();
    Htu_Init();

    Lcd_PrintLine(0, "Climate monitor");
    Lcd_PrintLine(1, "STM32F103C8T6");

    /* Buzzer self-test: short beep */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, BUZZER_DUTY);
    HAL_Delay(200);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    HAL_Delay(800);

    Settings_Load();
}

/* One main loop iteration */
static void App_Process(void)
{
    uint8_t ev    = Button_Get();
    int16_t steps = Encoder_GetSteps();

    Htu_Process();

    /* Alarm if a saved threshold is exceeded */
    alarm_active = (uint8_t)(sensor_ok &&
                   ((temp_x10 > (int16_t)(temp_max * 10)) ||
                    (hum_x10  > (int16_t)(hum_max  * 10))));
    if (!alarm_active) {
        alarm_muted = 0;         /* Next alarm will sound again */
    }

    if (state == ST_MONITOR) {
        if (ev == BTN_DOUBLE) {          /* Double click: open settings */
            edit_temp = temp_max;
            edit_hum  = hum_max;
            state = ST_SET_TEMP;
        } else if (ev == BTN_SINGLE) {   /* Single click: toggle siren on/off */
            alarm_muted = !alarm_muted;
        }
    }
    else if (state == ST_SET_TEMP) {
        edit_temp = (int16_t)(edit_temp + steps);
        if (edit_temp < TEMP_LIM_MIN) { edit_temp = TEMP_LIM_MIN; }
        if (edit_temp > TEMP_LIM_MAX) { edit_temp = TEMP_LIM_MAX; }

        if (ev == BTN_SINGLE) {          /* Next parameter */
            state = ST_SET_HUM;
        } else if (ev == BTN_DOUBLE) {   /* Save and exit */
            App_SaveAndExit();
        }
    }
    else if (state == ST_SET_HUM) {
        edit_hum = (int16_t)(edit_hum + steps);
        if (edit_hum < HUM_LIM_MIN) { edit_hum = HUM_LIM_MIN; }
        if (edit_hum > HUM_LIM_MAX) { edit_hum = HUM_LIM_MAX; }

        if (ev == BTN_SINGLE) {          /* Previous parameter */
            state = ST_SET_TEMP;
        } else if (ev == BTN_DOUBLE) {   /* Save and exit */
            App_SaveAndExit();
        }
    }
    else {
        state = ST_MONITOR;
    }

    Buzzer_Process();
    Ui_Process();
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  */
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_I2C2_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();

    /* USER CODE BEGIN 2 */
    App_Init();
    /* USER CODE END 2 */

    while (1)
    {
        /* USER CODE BEGIN 3 */
        App_Process();
    }
    /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration (HSE 8 MHz -> SYSCLK 72 MHz)
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

/* I2C1: 100 kHz, LCD */
static void MX_I2C1_Init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 100000;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        Error_Handler();
    }
}

/* I2C2: 100 kHz, HTU21D */
static void MX_I2C2_Init(void)
{
    hi2c2.Instance             = I2C2;
    hi2c2.Init.ClockSpeed      = 100000;
    hi2c2.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c2.Init.OwnAddress1     = 0;
    hi2c2.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2     = 0;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
        Error_Handler();
    }
}

/* TIM1: buzzer PWM. 72 MHz / (71+1) = 1 MHz; ARR = 499 -> 2 kHz */
static void MX_TIM1_Init(void)
{
    TIM_ClockConfigTypeDef         sClockSourceConfig   = {0};
    TIM_MasterConfigTypeDef        sMasterConfig        = {0};
    TIM_OC_InitTypeDef             sConfigOC            = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    /* Enable TIM1 clock explicitly (generated msp file may not do it) */
    __HAL_RCC_TIM1_CLK_ENABLE();

    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 71;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = 499;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
    sConfigOC.OCMode       = TIM_OCMODE_PWM1;
    sConfigOC.Pulse        = 0;
    sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    sBreakDeadTimeConfig.OffStateRunMode  = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel        = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime         = 0;
    sBreakDeadTimeConfig.BreakState       = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) {
        Error_Handler();
    }
    HAL_TIM_MspPostInit(&htim1);
}

/* TIM2: encoder interface (TI1 & TI2) */
static void MX_TIM2_Init(void)
{
    TIM_Encoder_InitTypeDef sConfig       = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 0;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 65535;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;
    sConfig.IC1Polarity  = TIM_ICPOLARITY_RISING;
    sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC1Filter    = 10;
    sConfig.IC2Polarity  = TIM_ICPOLARITY_RISING;
    sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC2Filter    = 10;
    if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK) {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
}

/* GPIO: port clocks and PA2 (encoder button, pull-up) */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Pin  = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  */
void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}
