/* USER CODE BEGIN Header */
/**
******************************************************************************
* @file           : main.c
* @brief          : Main program body
******************************************************************************
* @attention
*
* Copyright (c) 2025 STMicroelectronics.
* All rights reserved.
*
* This software is licensed under terms that can be found in the LICENSE file
* in the root directory of this software component.
* If no LICENSE file comes with this software, it is provided AS-IS.
*
******************************************************************************
*/
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "i2s.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "usbd_cdc_if.h"
#include "cs43l22.h"
#include "math.h"

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Operating mode for LED_BLINK (PD12) */
typedef enum
{
  LED_MODE_PWM = 0,
  LED_MODE_MANUAL
} led_mode_t;

/* Command table entry mapping serial command strings to handler functions */
typedef struct
{
  const char *name;
  void (*handler)(void);
} serial_command_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

/* TIM10 software PWM tick frequency: 168 MHz / (16799 + 1) = 10 kHz */
#define TIM10_TICK_HZ          10000U

/* Debounce window (ms) for USER_BTN toggle in manual LED mode */
#define BTN_DEBOUNCE_MS        50U

/* Number of preset PWM frequencies and duty cycles */
#define NUM_PWM_FREQS          3U
#define NUM_PWM_DUTIES         3U

// macros to define the sine signal
#define FAST_SIN_FREQ 1000
#define SLOW_SIN_FREQ 500

#define SAMPLING_RATE 48000
#define AUDIO_BUFFER_LENGTH SAMPLING_RATE / SLOW_SIN_FREQ

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 11 Period elapsed
const uint8_t ISR_FLAG_BTN   = 0x08;  // USER_BTN EXTI interrupt

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;

/* Latched USER_BTN pin level captured inside EXTI0 ISR */
static volatile GPIO_PinState btn_exti_state = GPIO_PIN_RESET;

// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main

/* Persistent TX buffer for asynchronous USB CDC messages */
static char usb_tx_buf[128];

/* Preset software PWM frequencies (Hz) and duty cycles (%) */
static const float pwm_freq_presets[NUM_PWM_FREQS] = { 0.5f, 1.0f, 2.0f };
static const uint8_t pwm_duty_presets[NUM_PWM_DUTIES] = { 25U, 50U, 75U };

/* Current software PWM state (LED_BLINK on PD12 driven by TIM10) */
static uint8_t pwm_freq_idx = 0U;
static uint8_t pwm_duty_idx = 1U;
static float current_pwm_freq_hz = 0.5f;
static uint8_t current_pwm_duty_pct = 50U;
static uint16_t pwm_arr_high = 9999U;
static uint16_t pwm_arr_low = 9999U;
static uint8_t pwm_phase_high = 1U;

/* LED_BLINK operating mode and cached manual state */
static led_mode_t led_mode = LED_MODE_PWM;
static GPIO_PinState manual_led_state = GPIO_PIN_RESET;

/* Debounce timestamps (ms) for USER_BTN toggle in manual LED mode */
static uint32_t last_btn_press_tick = 0U;
static uint32_t last_btn_release_tick = 0U;

// Audio buffer
int16_t buffer_audio[2 * AUDIO_BUFFER_LENGTH];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Interrupt / flag handlers
void handle_new_line(void);
static void handle_tim10_pwm(void);
static void handle_user_btn(void);

// USB feedback helper
static void usb_send_str(const char *msg);

// Software PWM helpers
static void pwm_recompute_arr(void);
static void pwm_start_or_restart(void);

// Serial command handlers (all 13 Table 1 commands)
static void cmd_stop(void);
static void cmd_standby(void);
static void cmd_change_freq(void);
static void cmd_change_duty(void);
static void cmd_pwmman(void);
static void cmd_ledpwm(void);
static void cmd_ledman(void);
static void cmd_ledon(void);
static void cmd_ledoff(void);
static void cmd_accon(void);
static void cmd_accoff(void);
static void cmd_mute(void);
static void cmd_unmute(void);

// Low power & audio helpers
void go_to_stop(void);
void init_codec_and_play(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */
  /* Compute initial TIM10 reload values and start LED_BLINK software PWM */
  pwm_recompute_arr();
  pwm_start_or_restart();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // We check if that there are NO interrupts pending before going into sleep
    if (isr_flags == 0)
    {
      // Go to sleep, waiting for interrupt (WFI).
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON,PWR_SLEEPENTRY_WFI);
    }

    // Handle completed serial command line received via USB CDC
    if (isr_flags & ISR_FLAG_RX)
    {
      isr_flags &= ~ISR_FLAG_RX;
      handle_new_line();
    }

    // Handle TIM10 period elapsed for LED_BLINK software PWM
    if (isr_flags & ISR_FLAG_TIM10)
    {
      isr_flags &= ~ISR_FLAG_TIM10;
      handle_tim10_pwm();
    }

    // Handle USER_BTN EXTI edge (manual LED toggle in ledman mode)
    if (isr_flags & ISR_FLAG_BTN)
    {
      isr_flags &= ~ISR_FLAG_BTN;
      handle_user_btn();
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// All of this is used to manage commands from serial interface
static uint8_t line_buffer[LINE_BUFFER_SIZE];
static uint32_t line_len = 0;
void CDC_ReceiveCallBack(uint8_t *buf, uint32_t len)
{
  // Prevent overflow, does not handle the command
  if (line_len + len >= LINE_BUFFER_SIZE)
  {
    line_len = 0;
    return;
  }

  // Append received chunk
  memcpy(&line_buffer[line_len], buf, len);
  line_len += len;

  // Process all complete lines
  while (1)
  {
    // Look for '\n' or '\r' inside line_buffer
    uint8_t *line_feed = memchr(line_buffer, '\n', line_len);
    if (line_feed == NULL){
      line_feed = memchr(line_buffer, '\r', line_len);
      if (line_feed == NULL)
      break;
    }

    // Replace \n or \r by terminator
    *line_feed = '\0';

    // Remove optional '\r' in case input was \r\n
    if (line_feed > line_buffer && *(line_feed - 1) == '\r')
    *(line_feed - 1) = '\0';

    uint32_t processed = (line_feed + 1) - line_buffer;

    // Signal the main that there is a new line ready to be checked
    memcpy(line_ready_buffer, line_buffer, processed);
    isr_flags |= ISR_FLAG_RX;

    // Move leftover bytes to start
    line_len -= processed;
    memmove(line_buffer, line_buffer + processed, line_len);
  }
}

/* Command dispatch table covering all 13 Lab 2 serial commands */
static const serial_command_t serial_commands[] = {
  { "stop",       cmd_stop },
  { "standby",    cmd_standby },
  { "changefreq", cmd_change_freq },
  { "changedut",  cmd_change_duty },
  { "pwmman",     cmd_pwmman },
  { "ledpwm",     cmd_ledpwm },
  { "ledman",     cmd_ledman },
  { "ledon",      cmd_ledon },
  { "ledoff",     cmd_ledoff },
  { "accon",      cmd_accon },
  { "accoff",     cmd_accoff },
  { "mute",       cmd_mute },
  { "unmute",     cmd_unmute }
};

/**
 * @brief  Send a persistent/static null-terminated string over USB CDC.
 * @param  msg Pointer to persistent or static string buffer.
 * @retval None
 */
static void usb_send_str(const char *msg)
{
  CDC_Transmit_FS((uint8_t *)msg, (uint16_t)strlen(msg));
}

/**
 * @brief  Recompute TIM10 HIGH/LOW ARR values from current PWM frequency and duty.
 * @retval None
 */
static void pwm_recompute_arr(void)
{
  /* Total period in 10 kHz ticks (0.1 ms per tick) */
  uint32_t period_ticks = (uint32_t)(((float)TIM10_TICK_HZ / current_pwm_freq_hz) + 0.5f);
  if (period_ticks < 2U)
  {
    period_ticks = 2U;
  }

  /* Split period into HIGH and LOW intervals, clamping each to >= 1 tick */
  uint32_t high_ticks = (period_ticks * (uint32_t)current_pwm_duty_pct) / 100U;
  if (high_ticks < 1U)
  {
    high_ticks = 1U;
  }
  if (high_ticks >= period_ticks)
  {
    high_ticks = period_ticks - 1U;
  }
  uint32_t low_ticks = period_ticks - high_ticks;

  /* Timer reloads after ARR + 1 ticks; clamp to 16-bit TIM10 maximum */
  uint32_t arr_h = high_ticks - 1U;
  uint32_t arr_l = low_ticks - 1U;
  pwm_arr_high = (arr_h > 0xFFFFU) ? 0xFFFFU : (uint16_t)arr_h;
  pwm_arr_low  = (arr_l > 0xFFFFU) ? 0xFFFFU : (uint16_t)arr_l;
}

/**
 * @brief  Reset TIM10 cleanly and start software PWM on LED_BLINK from HIGH phase.
 * @retval None
 */
static void pwm_start_or_restart(void)
{
  /* Stop timer and zero counter before loading new ARR to prevent wraparound */
  HAL_TIM_Base_Stop_IT(&htim10);
  __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
  __HAL_TIM_SET_COUNTER(&htim10, 0U);

  pwm_phase_high = 1U;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_AUTORELOAD(&htim10, pwm_arr_high);

  HAL_TIM_Base_Start_IT(&htim10);
}

/**
 * @brief  TIM10 period elapsed handler: alternates HIGH and LOW PWM phases on LED_BLINK.
 * @retval None
 */
static void handle_tim10_pwm(void)
{
  if (led_mode != LED_MODE_PWM)
  {
    return;
  }

  if (pwm_phase_high)
  {
    /* HIGH phase finished -> switch to LOW phase and load LOW duration */
    pwm_phase_high = 0U;
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_AUTORELOAD(&htim10, pwm_arr_low);
  }
  else
  {
    /* LOW phase finished -> switch to HIGH phase and load HIGH duration */
    pwm_phase_high = 1U;
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_AUTORELOAD(&htim10, pwm_arr_high);
  }
}

/**
 * @brief  USER_BTN EXTI handler in main loop: toggles LED_BLINK in manual mode.
 * @retval None
 */
static void handle_user_btn(void)
{
  if (led_mode != LED_MODE_MANUAL)
  {
    return;
  }

  uint32_t now = HAL_GetTick();
  if (btn_exti_state == GPIO_PIN_SET)
  {
    /* Accept press only after debounce window since both last press and last release */
    if ((now - last_btn_press_tick >= BTN_DEBOUNCE_MS) &&
        (now - last_btn_release_tick >= BTN_DEBOUNCE_MS))
    {
      last_btn_press_tick = now;
      manual_led_state = (manual_led_state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
      HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, manual_led_state);
    }
  }
  else
  {
    last_btn_release_tick = now;
  }
}

/**
 * @brief  Handle possible new command via lookup table.
 * @retval None
 */
void handle_new_line(void)
{
  const size_t num_cmds = sizeof(serial_commands) / sizeof(serial_commands[0]);
  for (size_t i = 0; i < num_cmds; i++)
  {
    if (strcmp((const char *)line_ready_buffer, serial_commands[i].name) == 0)
    {
      serial_commands[i].handler();
      return;
    }
  }

  // If we receive an unknown command, we send an error message back to the PC
  usb_send_str("Unknown command\r\n");
}

/* --- Command Handlers --- */

static void cmd_stop(void)
{
  go_to_stop();
}

static void cmd_standby(void)
{
  /* Implemented in Module 5 */
  usb_send_str("standby not implemented yet\r\n");
}

static void cmd_change_freq(void)
{
  /* Cycle through the 3 preset PWM frequencies: 0.5 -> 1.0 -> 2.0 Hz */
  pwm_freq_idx = (uint8_t)((pwm_freq_idx + 1U) % NUM_PWM_FREQS);
  current_pwm_freq_hz = pwm_freq_presets[pwm_freq_idx];
  pwm_recompute_arr();

  if (led_mode == LED_MODE_PWM)
  {
    pwm_start_or_restart();
  }

  /* Format frequency in centi-Hz to avoid float printf support in newlib-nano */
  uint32_t centihz = (uint32_t)(current_pwm_freq_hz * 100.0f + 0.5f);
  snprintf(usb_tx_buf, sizeof(usb_tx_buf),
           "PWM freq: %lu.%02lu Hz\r\n",
           (unsigned long)(centihz / 100U),
           (unsigned long)(centihz % 100U));
  usb_send_str(usb_tx_buf);
}

static void cmd_change_duty(void)
{
  /* Cycle through the 3 preset duty cycles: 25% -> 50% -> 75% */
  pwm_duty_idx = (uint8_t)((pwm_duty_idx + 1U) % NUM_PWM_DUTIES);
  current_pwm_duty_pct = pwm_duty_presets[pwm_duty_idx];
  pwm_recompute_arr();

  if (led_mode == LED_MODE_PWM)
  {
    pwm_start_or_restart();
  }

  snprintf(usb_tx_buf, sizeof(usb_tx_buf),
           "PWM duty: %u%%\r\n",
           (unsigned int)current_pwm_duty_pct);
  usb_send_str(usb_tx_buf);
}

static void cmd_pwmman(void)
{
  /* Implemented in Module 2 */
  usb_send_str("pwmman not implemented yet\r\n");
}

static void cmd_ledpwm(void)
{
  /* Switch LED_BLINK to TIM10 software PWM mode */
  led_mode = LED_MODE_PWM;
  pwm_recompute_arr();
  pwm_start_or_restart();
  usb_send_str("LED_BLINK mode: PWM\r\n");
}

static void cmd_ledman(void)
{
  /* Switch LED_BLINK to manual mode and stop TIM10 PWM */
  led_mode = LED_MODE_MANUAL;
  HAL_TIM_Base_Stop_IT(&htim10);
  isr_flags &= ~ISR_FLAG_TIM10;

  /* Start manual mode with LED_BLINK OFF */
  manual_led_state = GPIO_PIN_RESET;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, manual_led_state);
  usb_send_str("LED_BLINK mode: MANUAL\r\n");
}

static void cmd_ledon(void)
{
  if (led_mode != LED_MODE_MANUAL)
  {
    usb_send_str("LED in PWM mode; send ledman first\r\n");
    return;
  }

  manual_led_state = GPIO_PIN_SET;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, manual_led_state);
  usb_send_str("LED_BLINK: ON\r\n");
}

static void cmd_ledoff(void)
{
  if (led_mode != LED_MODE_MANUAL)
  {
    usb_send_str("LED in PWM mode; send ledman first\r\n");
    return;
  }

  manual_led_state = GPIO_PIN_RESET;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, manual_led_state);
  usb_send_str("LED_BLINK: OFF\r\n");
}

static void cmd_accon(void)
{
  /* Implemented in Module 4 */
  usb_send_str("accon not implemented yet\r\n");
}

static void cmd_accoff(void)
{
  /* Implemented in Module 4 */
  usb_send_str("accoff not implemented yet\r\n");
}

static void cmd_mute(void)
{
  /* Implemented in Module 3 */
  usb_send_str("mute not implemented yet\r\n");
}

static void cmd_unmute(void)
{
  /* Implemented in Module 3 */
  usb_send_str("unmute not implemented yet\r\n");
}

/* --- HAL Interrupt Callbacks (ISR context: keep minimal, set flags only) --- */

/**
 * @brief  HAL Timer period elapsed callback: signals main loop via isr_flags.
 * @param  htim Timer handle that triggered the interrupt.
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM10)
  {
    isr_flags |= ISR_FLAG_TIM10;
  }
  else if (htim->Instance == TIM11)
  {
    isr_flags |= ISR_FLAG_TIM11;
  }
}

/**
 * @brief  HAL GPIO EXTI callback: latches USER_BTN edge level and signals main loop.
 * @param  GPIO_Pin Pin number that triggered the EXTI interrupt.
 * @retval None
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == USER_BTN_Pin)
  {
    btn_exti_state = HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin);
    isr_flags |= ISR_FLAG_BTN;
  }
}

void init_codec_and_play()
{
  cs43l22_init();
  // sine signal
  for(int i = 0; i < AUDIO_BUFFER_LENGTH;i++)
  {
    buffer_audio[2 * i] = 10000 * sin(2 * 3.14 * SLOW_SIN_FREQ * i / SAMPLING_RATE);
    buffer_audio[2 * i + 1] = 10000 * sin(2 * 3.14 * SLOW_SIN_FREQ * i / SAMPLING_RATE);
  }
  cs43l22_play(buffer_audio, 2 * AUDIO_BUFFER_LENGTH);
}

/**
* @brief Go to stop mode
* @retval None
*/
void go_to_stop()
{
  // TODO: Make sure all user LEDS are off
  // To avoid noise during stop mode
  cs43l22_stop();

  // Required otherwise the audio wont work after wakeup
  HAL_I2S_DeInit(&hi2s3);

  // We disable the systick interrupt before going to stop (1ms tick)
  // Otherwise we would be woken up every 1ms
  HAL_SuspendTick();

  HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);

  // We need to reconfigure the system clock after waking up.
  // After exiting from stop mode, the system clock is reset to the default
  // which is not the same we configure in cubeMx, so we do it as done
  // during the init, by calling SystemClock_Config().
  SystemClock_Config();
  HAL_ResumeTick();

  // Required otherwise the audio wont work after wakeup
  MX_I2S3_Init();

  init_codec_and_play();
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
  ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
