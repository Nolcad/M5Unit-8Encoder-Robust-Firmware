/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : M5 Unit 8Encoder application — reworked for robustness.
  ******************************************************************************
  * Copyright (c) 2022 STMicroelectronics. Licensed AS-IS (see LICENSE).
  *
  * ── What changed vs. the stock M5 firmware ──────────────────────────────────
  * The stock firmware decoded the encoders inside HAL_GPIO_EXTI_Callback, where
  * it busy-waited a ~150-iteration debounce with ALL EXTI disabled — so edges on
  * other channels during that window were dropped, and the 0x60 switch read
  * busy-waited ~1500 iterations while clock-stretching the I2C bus.
  *
  * This rework removes the encoder EXTI path entirely and samples all 8 channels
  * from a TIM14 update interrupt at 5 kHz, decoding each with a 4-state Gray-code
  * quadrature table (invalid/bounce transitions count as 0 — inherent debounce,
  * no global IRQ disable, channels fully independent). Buttons + the K9 switch are
  * debounced (counter-based) in the main loop and CACHED, so the I2C handlers for
  * 0x50/0x60/0x61/0x62 just return bytes with no busy-wait and no clock-stretch.
  *
  * The I2C register map / protocol (FW v2) is preserved byte-for-byte.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
#include "i2c_ex.h"
#include "ws2812.h"
#include "flash.h"
#include <string.h>

/* Private define ------------------------------------------------------------*/
/* Firmware build version reported at register 0xFE. 3 = this reworked firmware;
 * M5's stock firmware reports 2. The I2C register map / protocol is unchanged (v2). */
#define FIRMWARE_VERSION    3
#define I2C_ADDRESS         0x41

/* Encoder sampling / decoding */
#define ENC_DIR             (+1)   /* flip to -1 if CW decreases the counter */

/* Button / switch debounce (main-loop, non-blocking) */
#define BTN_SCAN_MS         5      /* sample cadence */
#define BTN_DEBOUNCE        3      /* consecutive equal samples to commit (~15 ms) */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim3;            /* WS2812 PWM-DMA */
TIM_HandleTypeDef htim14;          /* 5 kHz encoder sampler */
DMA_HandleTypeDef hdma_tim3_ch3;

/* Per-channel A/B pin masks. Channels 2 and 3 live on GPIOB, the rest on GPIOA
 * (this matches the stock board pin map). */
static const uint16_t enc_a_pin[8] = {
    EN_S1_A_Pin, EN_S2_A_Pin, EN_S3_A_Pin, EN_S4_A_Pin,
    EN_S5_A_Pin, EN_S6_A_Pin, EN_S7_A_Pin, EN_S8_A_Pin,
};
static const uint16_t enc_b_pin[8] = {
    EN_S1_B_Pin, EN_S2_B_Pin, EN_S3_B_Pin, EN_S4_B_Pin,
    EN_S5_B_Pin, EN_S6_B_Pin, EN_S7_B_Pin, EN_S8_B_Pin,
};

/* Quadrature transition table: index = (prev_state << 2) | new_state, where
 * state = (A << 1) | B. Valid single steps yield +/-1; illegal (bounce) jumps
 * yield 0. */
static const int8_t QDEC[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0,
};

uint8_t  i2c_buff[4]    = {0};
int32_t  g_counter[8]   = {0};     /* absolute count (signed; wire is LE bytes) */
int32_t  g_inc_counter[8] = {0};   /* delta since last 0x20+ read (clears on read) */
static uint8_t enc_prev[8] = {0};  /* last 2-bit (A,B) state per channel */

uint8_t  i2c_address[1] = {0};
volatile uint8_t fm_version      = FIRMWARE_VERSION;
volatile uint8_t g_changed       = 0;   /* 0x61: bit i set when ch i moved (clears on read) */
volatile uint8_t g_one_button    = 0;   /* 0x62: bit i = button i state (1 = not pressed) */
volatile uint8_t g_switch_status = 1;   /* 0x60: cached K9 level */

/* Per-button debounced state (1 = not pressed), toggle counts, debounce work. */
uint8_t g_button_status_set[8]         = {1,1,1,1,1,1,1,1};
uint8_t g_button_status_set_counter[8] = {0};
static uint8_t btn_candidate[9]        = {1,1,1,1,1,1,1,1,1}; /* [0..7]=K1..K8, [8]=K9 */
static uint8_t btn_count[9]            = {0};

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM14_Init(void);
void encoder_init(void);
void encoder_timer_tick(void);     /* called from TIM14_IRQHandler */
static void buttons_task(void);

/* Private user code ---------------------------------------------------------*/

void user_i2c_init(void)
{
    hi2c2.Instance              = I2C2;
    hi2c2.Init.Timing           = 0x20303E5D;
    hi2c2.Init.OwnAddress1      = i2c_address[0] << 1;
    hi2c2.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2      = 0;
    hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c2.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK) {
        Error_Handler();
    }
    /* Digital filter (2 I2Cclk periods) — rejects short spikes on long Grove
     * cables. Stock firmware left this at 0. */
    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 2) != HAL_OK) {
        Error_Handler();
    }
}

void i2c_address_write_to_flash(void)
{
    writeMessageToFlash(i2c_address, 1);
}

void i2c_address_read_from_flash(void)
{
    if (!(readPackedMessageFromFlash(i2c_address, 1))) {
        i2c_address[0] = I2C_ADDRESS;
        i2c_address_write_to_flash();
    }
}

/* ── Encoder: timer-sampled quadrature decoder ──────────────────────────────
 * Seed each channel's previous state so the first tick reports no movement. */
void encoder_init(void)
{
    uint32_t a = GPIOA->IDR;
    uint32_t b = GPIOB->IDR;
    for (uint8_t i = 0; i < 8; i++) {
        uint32_t idr = (i == 2 || i == 3) ? b : a;
        uint8_t  st  = ((idr & enc_a_pin[i]) ? 2 : 0) | ((idr & enc_b_pin[i]) ? 1 : 0);
        enc_prev[i]  = st;
    }
}

/* Runs in the TIM14 update IRQ at 5 kHz. Reads both ports once, decodes all 8
 * channels. Same NVIC priority as I2C2, so the increment read-and-clear in the
 * I2C callback is atomic with respect to these updates. */
void encoder_timer_tick(void)
{
    uint32_t a = GPIOA->IDR;
    uint32_t b = GPIOB->IDR;
    for (uint8_t i = 0; i < 8; i++) {
        uint32_t idr = (i == 2 || i == 3) ? b : a;
        uint8_t  cur = ((idr & enc_a_pin[i]) ? 2 : 0) | ((idr & enc_b_pin[i]) ? 1 : 0);
        int8_t   d   = QDEC[(enc_prev[i] << 2) | cur];
        if (d) {
            d *= ENC_DIR;
            g_counter[i]     += d;
            g_inc_counter[i] += d;
            g_changed        |= (uint8_t)(1u << i);
        }
        enc_prev[i] = cur;
    }
}

/* ── Buttons + slide switch: non-blocking, cached ───────────────────────────
 * K1..K8 = PB2..PB9, K9 = PB1. 0 = pressed (external pull-ups). Counter-based
 * debounce; commits a level only after BTN_DEBOUNCE equal samples. */
static void buttons_task(void)
{
    static uint32_t last = 0;
    uint32_t now = HAL_GetTick();
    if ((now - last) < BTN_SCAN_MS) {
        return;
    }
    last = now;

    uint32_t idr = GPIOB->IDR;

    /* index 0..7 = buttons (PB2..PB9), index 8 = switch K9 (PB1) */
    for (uint8_t k = 0; k < 9; k++) {
        uint8_t raw = (k < 8) ? (uint8_t)((idr >> (2 + k)) & 1u)
                              : (uint8_t)((idr >> 1) & 1u);
        if (raw == btn_candidate[k]) {
            if (btn_count[k] < BTN_DEBOUNCE) {
                btn_count[k]++;
            }
        } else {
            btn_candidate[k] = raw;
            btn_count[k]     = 0;
        }
        if (btn_count[k] < BTN_DEBOUNCE) {
            continue;   /* not stable yet */
        }
        if (k < 8) {
            if (g_button_status_set[k] != btn_candidate[k]) {
                /* toggle count increments on release (pressed 0 -> not-pressed) */
                if (g_button_status_set[k] == 0) {
                    g_button_status_set_counter[k]++;
                }
                g_button_status_set[k] = btn_candidate[k];
            }
        } else {
            g_switch_status = btn_candidate[8];
        }
    }

    uint8_t ob = 0;
    for (uint8_t i = 0; i < 8; i++) {
        ob |= (uint8_t)((!!g_button_status_set[i]) << i);
    }
    g_one_button = ob;
}

/* ── I2C register dispatch (FW v2 protocol; unchanged register map) ──────────
 * Runs in I2C IRQ context. All reads return cached state — no busy-wait. */
void i2c2_receive_callback(uint8_t *rx_data, uint16_t len)
{
    uint8_t tx_buf[16];

    if (len > 1 && (rx_data[0] <= 0x1F))
    {
        /* Write absolute counter(s), 4 bytes/ch. */
        if ((len - 1) % 4 == 0) {
            for (int i = 0; i < (len - 1) / 4; i++) {
                g_counter[(rx_data[0] + i * 4) / 4] =
                    (int32_t)((uint32_t)rx_data[1 + i * 4]        |
                              ((uint32_t)rx_data[2 + i * 4] << 8) |
                              ((uint32_t)rx_data[3 + i * 4] << 16)|
                              ((uint32_t)rx_data[4 + i * 4] << 24));
            }
        }
    }
    else if (len == 1 && (rx_data[0] <= 0x1F))
    {
        i2c2_set_send_data((uint8_t *)&g_counter[(rx_data[0]) / 4], 4);
    }
    else if (len == 1 && ((rx_data[0] >= 0x20) & (rx_data[0] <= 0x3F)))
    {
        /* Read-and-clear increment. Atomic vs. TIM14 (equal NVIC priority). */
        uint8_t ch = (rx_data[0] - 0x20) / 4;
        i2c2_set_send_data((uint8_t *)&g_inc_counter[ch], 4);
        g_inc_counter[ch] = 0;
    }
    else if (len > 1 && ((rx_data[0] >= 0x40) & (rx_data[0] <= 0x47)))
    {
        for (int i = 0; i < len - 1; i++) {
            if (rx_data[1 + i]) {
                g_counter[(rx_data[0] + i - 0x40)] = 0;
            }
        }
    }
    else if (len == 1 && ((rx_data[0] >= 0x50) & (rx_data[0] <= 0x5F)))
    {
        memcpy(tx_buf, g_button_status_set, 8);
        memcpy(tx_buf + 8, g_button_status_set_counter, 8);
        i2c2_set_send_data((uint8_t *)&tx_buf[rx_data[0] - 0x50], 0x5F - rx_data[0] + 1);
        if (rx_data[0] >= 0x58) {
            g_button_status_set_counter[rx_data[0] - 0x58] = 0;
        }
    }
    else if (len > 1 && ((rx_data[0] >= 0x58) & (rx_data[0] <= 0x5F)))
    {
        for (int i = 0; i < len - 1; i++) {
            g_button_status_set_counter[rx_data[0] - 0x58 + i] = rx_data[1 + i];
        }
    }
    else if (len == 1 && (rx_data[0] == 0x60))
    {
        i2c2_set_send_data((uint8_t *)&g_switch_status, 1);   /* cached — no busy-wait */
    }
    else if (len == 1 && (rx_data[0] == 0x61))
    {
        i2c2_set_send_data((uint8_t *)&g_changed, 1);
        g_changed = 0;
    }
    else if (len == 1 && (rx_data[0] == 0x62))
    {
        i2c2_set_send_data((uint8_t *)&g_one_button, 1);
    }
    else if (len > 1 && ((rx_data[0] >= 0x70) & (rx_data[0] <= 0x8A)))
    {
        if ((len - 1) % 3 == 0) {
            for (int i = 0; i < (len - 1) / 3; i++) {
                uint8_t led = (rx_data[0] + i * 3 - 0x70) / 3;
                if (led < PIXEL_MAX) {   /* bounds guard (stock firmware had none) */
                    neopixel_set_color(led, ((uint32_t)rx_data[1 + i * 3] << 16) |
                                            ((uint32_t)rx_data[2 + i * 3] << 8)  |
                                            ((uint32_t)rx_data[3 + i * 3]));
                }
            }
            ws2812_show();
        }
    }
    else if (len == 1 && ((rx_data[0] >= 0x70) & (rx_data[0] <= 0x8A)))
    {
        uint8_t led = (rx_data[0] - 0x70) / 3;
        if (led < PIXEL_MAX) {
            i2c_buff[0] = (color_buf[led] >> 16) & 0xff;
            i2c_buff[1] = (color_buf[led] >> 8) & 0xff;
            i2c_buff[2] = (color_buf[led]) & 0xff;
            i2c2_set_send_data(i2c_buff, 3);
        }
    }
    else if (len == 1 && (rx_data[0] == 0xFE))
    {
        i2c2_set_send_data((uint8_t *)&fm_version, 1);
    }
    else if (len > 1 && (rx_data[0] == 0xFF))
    {
        if (len == 2) {
            if (rx_data[1] < 128) {
                i2c_address[0] = rx_data[1];
                i2c_address_write_to_flash();
                user_i2c_init();
            }
        }
    }
    else if (len == 1 && (rx_data[0] == 0xFF))
    {
        i2c2_set_send_data(i2c_address, 1);
    }
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_3);
}

/**
  * @brief  The application entry point.
  */
int main(void)
{
    /* Standalone boot: vector table is at the flash base (0x08000000), so the
     * core fetches it natively at reset — no vector remap needed. */
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM3_Init();
    MX_TIM14_Init();

    encoder_init();
    i2c_address_read_from_flash();
    user_i2c_init();
    HAL_I2C_EnableListen_IT(&hi2c2);

    sk6812_init(PIXEL_MAX);
    ws2812_show();                    /* blank the LEDs to a clean off state */

    HAL_TIM_Base_Start_IT(&htim14);   /* start 5 kHz encoder sampling */

    while (1)
    {
        /* Non-blocking I2C listen watchdog: if a transfer stalls, re-arm listen
         * and NACK. (Stock firmware blocked here with HAL_Delay(500).) */
        if (trans_state) {
            if (i2c_timeout_delay < HAL_GetTick()) {
                i2c_timeout_delay = HAL_GetTick() + 505;
                trans_timeout_state += 1;
                if (trans_timeout_state >= 2) {
                    HAL_I2C_EnableListen_IT(&hi2c2);
                    __HAL_I2C_GENERATE_NACK(&hi2c2);
                }
            }
        }

        buttons_task();
    }
}

/**
  * @brief System Clock Configuration — HSI -> PLL x12 = 48 MHz SYSCLK.
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLL_MUL12;
    RCC_OscInitStruct.PLL.PREDIV          = RCC_PREDIV_DIV1;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) {
        Error_Handler();
    }
}

/**
  * @brief TIM3 — WS2812 bit-stream via PWM + DMA (unchanged).
  */
static void MX_TIM3_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim3.Instance               = TIM3;
    htim3.Init.Prescaler         = 0;
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = 60 - 1;
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim3) != HAL_OK) {
        Error_Handler();
    }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
    sConfigOC.OCMode     = TIM_OCMODE_PWM1;
    sConfigOC.Pulse      = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) {
        Error_Handler();
    }
    HAL_TIM_MspPostInit(&htim3);
}

/**
  * @brief TIM14 — 5 kHz encoder sampling tick. APB1 = 48 MHz; /48 -> 1 MHz; /200 -> 5 kHz.
  */
static void MX_TIM14_Init(void)
{
    __HAL_RCC_TIM14_CLK_ENABLE();

    htim14.Instance               = TIM14;
    htim14.Init.Prescaler         = 48 - 1;
    htim14.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim14.Init.Period            = 200 - 1;
    htim14.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim14) != HAL_OK) {
        Error_Handler();
    }
    /* Same priority as I2C2 (0) — Cortex-M0 has no same-priority nesting, so the
     * increment read-and-clear in the I2C callback is atomic vs. these ticks. */
    HAL_NVIC_SetPriority(TIM14_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM14_IRQn);
}

/**
  * Enable DMA controller clock (TIM3_CH3 -> DMA1_Channel2).
  */
static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
}

/**
  * @brief GPIO init — encoder A/B + buttons + switch are plain inputs (polled);
  *        no EXTI. PB0 (TIM3_CH3) is configured by HAL_TIM_MspPostInit.
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Encoder phase pins on GPIOA: S8/S7/S6/S5/S2/S1 (A+B). */
    GPIO_InitStruct.Pin = EN_S8_A_Pin | EN_S8_B_Pin | EN_S7_A_Pin | EN_S7_B_Pin
                        | EN_S6_A_Pin | EN_S6_B_Pin | EN_S5_A_Pin | EN_S5_B_Pin
                        | EN_S2_A_Pin | EN_S2_B_Pin | EN_S1_A_Pin | EN_S1_B_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Buttons K1..K8 (PB2..PB9) + slide switch K9 (PB1). */
    GPIO_InitStruct.Pin = SW_K9_Pin | SW_K1_Pin | SW_K2_Pin | SW_K3_Pin
                        | SW_K4_Pin | SW_K5_Pin | SW_K6_Pin | SW_K7_Pin | SW_K8_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Encoder phase pins on GPIOB: S4/S3 (A+B). */
    GPIO_InitStruct.Pin = EN_S4_A_Pin | EN_S4_B_Pin | EN_S3_A_Pin | EN_S3_B_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/**
  * @brief  Error handler.
  */
void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
