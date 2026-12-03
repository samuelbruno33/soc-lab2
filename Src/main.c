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
#include <stdio.h>
#include <string.h>
#include "usbd_cdc_if.h"
#include "cs43l22.h"
#include "math.h"

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// Operating mode for LED_BLINK (PD12)
typedef enum
{
  LED_MODE_PWM = 0, // LED_BLINK driven by TIM10 software PWM
  LED_MODE_MANUAL   // LED_BLINK controlled manually via ledon/ledoff or USER_BTN
} LedMode_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

// macros to define the sine signal
#define FAST_SIN_FREQ 1000
#define SLOW_SIN_FREQ 500

#define SAMPLING_RATE 48000
#define AUDIO_BUFFER_LENGTH SAMPLING_RATE / SLOW_SIN_FREQ

// TIM10 tick rate: 168 MHz / (PSC 16799 + 1) = 10 kHz (0.1 ms/tick)
#define TIM10_TICK_HZ        10000.0f
#define PWM_MIN_TICKS        1U
#define PWM_MAX_ARR          65535U
#define PWM_NUM_FREQ_PRESETS 3U
#define PWM_NUM_DUTY_PRESETS 3U

// Software debounce window for USER_BTN (milliseconds)
#define BTN_DEBOUNCE_MS      50U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 11 Period elapsed
const uint8_t ISR_FLAG_BTN   = 0x08;  // USER_BTN EXTI edge detected

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;

// Commands that we will receive from the PC (all 13 Lab 2 commands)
const uint8_t COMMAND_STOP[]        = "stop";       // Go to stop mode
const uint8_t COMMAND_STANDBY[]     = "standby";    // Go to standby mode
const uint8_t COMMAND_CHANGE_FREQ[] = "changefreq"; // Cycle PWM frequency presets
const uint8_t COMMAND_CHANGE_DUTY[] = "changedut";  // Cycle PWM duty cycle presets
const uint8_t COMMAND_PWM_MAN[]     = "pwmman";     // Enable manual frequency measurement
const uint8_t COMMAND_LED_PWM[]     = "ledpwm";     // Drive LED_BLINK with TIM10 PWM
const uint8_t COMMAND_LED_MAN[]     = "ledman";     // Switch LED_BLINK to manual mode
const uint8_t COMMAND_LED_ON[]      = "ledon";      // Turn LED_BLINK ON in manual mode
const uint8_t COMMAND_LED_OFF[]     = "ledoff";     // Turn LED_BLINK OFF in manual mode
const uint8_t COMMAND_ACC_ON[]      = "accon";      // Enable accelerometer polling
const uint8_t COMMAND_ACC_OFF[]     = "accoff";     // Disable accelerometer polling
const uint8_t COMMAND_MUTE[]        = "mute";       // Mute audio output
const uint8_t COMMAND_UNMUTE[]      = "unmute";     // Unmute audio output

// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main
static char tx_buffer[128];                         // Static USB TX buffer for async CDC transfer

// Audio buffer
int16_t buffer_audio[2 * AUDIO_BUFFER_LENGTH];

// Software PWM presets and runtime state for LED_BLINK (TIM10)
static const float   pwm_freq_presets[PWM_NUM_FREQ_PRESETS] = {0.5f, 1.0f, 2.0f}; // Slow, Medium, Fast (Hz)
static const uint8_t pwm_duty_presets[PWM_NUM_DUTY_PRESETS] = {25U, 50U, 75U};    // 25%, 50%, 75%
static uint8_t       pwm_freq_idx  = 0U;            // Active preset index for frequency (starts at 0.5 Hz)
static uint8_t       pwm_duty_idx  = 1U;            // Active preset index for duty cycle (starts at 50%)
static float         pwm_freq_hz   = 0.5f;          // Active PWM frequency in Hz
static uint8_t       pwm_duty_pct  = 50U;           // Active PWM duty cycle in %
static uint16_t      pwm_arr_high  = 9999U;         // TIM10 ARR value during HIGH phase
static uint16_t      pwm_arr_low   = 9999U;         // TIM10 ARR value during LOW phase
static GPIO_PinState pwm_led_state = GPIO_PIN_RESET;// Current output phase of software PWM
static LedMode_t     led_mode      = LED_MODE_PWM;  // Active LED_BLINK mode

// Software debounce tracking for USER_BTN
static GPIO_PinState btn_last_state = GPIO_PIN_RESET;
static uint32_t      btn_last_tick  = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Interrupt handlers
void handle_new_line(void);
void handle_tim10_tick(void);
void handle_user_btn(void);

// Commands
void go_to_stop(void);
void change_freq(void);
void change_duty(void);
void set_led_mode_pwm(void);
void set_led_mode_manual(void);
void led_manual_set(GPIO_PinState state);

// Helper functions
void init_codec_and_play(void);
void update_pwm_timings(void);
void restart_tim10_pwm(void);
void send_usb_response(const char *msg);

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
  // Initialize software PWM timings and start LED_BLINK blinking on TIM10
  update_pwm_timings();
  restart_tim10_pwm();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // We check if there are NO interrupts pending before going into sleep
    if (isr_flags == 0)
    {
      // Go to sleep, waiting for interrupt (WFI).
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);
    }

    // Handle complete command received over USB CDC
    if (isr_flags & ISR_FLAG_RX)
    {
      __disable_irq();
      isr_flags &= ~ISR_FLAG_RX;
      __enable_irq();
      handle_new_line();
    }

    // Handle TIM10 period elapsed event for software PWM on LED_BLINK
    if (isr_flags & ISR_FLAG_TIM10)
    {
      __disable_irq();
      isr_flags &= ~ISR_FLAG_TIM10;
      __enable_irq();
      handle_tim10_tick();
    }

    // Handle USER_BTN EXTI edge with software debounce
    if (isr_flags & ISR_FLAG_BTN)
    {
      __disable_irq();
      isr_flags &= ~ISR_FLAG_BTN;
      __enable_irq();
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

/**
* @brief  Send a null-terminated string over USB CDC using a persistent static buffer
* @param  msg: null-terminated message string
* @retval None
*/
void send_usb_response(const char *msg)
{
  size_t len = strlen(msg);
  if (len >= sizeof(tx_buffer))
  {
    len = sizeof(tx_buffer) - 1U;
  }
  memcpy(tx_buffer, msg, len);
  tx_buffer[len] = '\0';
  CDC_Transmit_FS((uint8_t *)tx_buffer, (uint16_t)len);
}

/**
* @brief  Timer period elapsed callback (runs in ISR context: set flags only)
* @param  htim: pointer to TIM handle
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
* @brief  GPIO EXTI callback (runs in ISR context: set flags only)
* @param  GPIO_Pin: pin that triggered the interrupt
* @retval None
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == USER_BTN_Pin)
  {
    isr_flags |= ISR_FLAG_BTN;
  }
}

/**
* @brief  Recompute TIM10 ARR values for HIGH and LOW phases from pwm_freq_hz and pwm_duty_pct
* @retval None
*/
void update_pwm_timings(void)
{
  // Clamp minimum frequency so 16-bit TIM10 ARR never overflows
  if (pwm_freq_hz < 0.2f)
  {
    pwm_freq_hz = 0.2f;
  }

  uint32_t period_ticks = (uint32_t)lroundf(TIM10_TICK_HZ / pwm_freq_hz);
  if (period_ticks < 2U)
  {
    period_ticks = 2U;
  }

  uint32_t high_ticks = (period_ticks * (uint32_t)pwm_duty_pct) / 100U;
  if (high_ticks < PWM_MIN_TICKS)
  {
    high_ticks = PWM_MIN_TICKS;
  }
  if (high_ticks >= period_ticks)
  {
    high_ticks = period_ticks - 1U;
  }

  uint32_t low_ticks = period_ticks - high_ticks;
  if (high_ticks > (PWM_MAX_ARR + 1U))
  {
    high_ticks = PWM_MAX_ARR + 1U;
  }
  if (low_ticks > (PWM_MAX_ARR + 1U))
  {
    low_ticks = PWM_MAX_ARR + 1U;
  }

  // TIM10 counts from 0 to ARR inclusive, so ARR = ticks - 1
  pwm_arr_high = (uint16_t)(high_ticks - 1U);
  pwm_arr_low  = (uint16_t)(low_ticks - 1U);
}

/**
* @brief  Restart TIM10 cleanly in software PWM mode starting from the HIGH phase
* @retval None
*/
void restart_tim10_pwm(void)
{
  HAL_TIM_Base_Stop_IT(&htim10);
  __HAL_TIM_SET_COUNTER(&htim10, 0U);
  pwm_led_state = GPIO_PIN_SET;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_AUTORELOAD(&htim10, pwm_arr_high);
  __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim10);
}

/**
* @brief  Advance software PWM state on TIM10 update event
* @retval None
*/
void handle_tim10_tick(void)
{
  if (led_mode != LED_MODE_PWM)
  {
    return;
  }

  // Alternate LED state and load the ARR value for the phase that just started
  if (pwm_led_state == GPIO_PIN_RESET)
  {
    pwm_led_state = GPIO_PIN_SET;
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_AUTORELOAD(&htim10, pwm_arr_high);
  }
  else
  {
    pwm_led_state = GPIO_PIN_RESET;
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_AUTORELOAD(&htim10, pwm_arr_low);
  }
}

/**
* @brief  Handle USER_BTN state change with software debounce
* @retval None
*/
void handle_user_btn(void)
{
  GPIO_PinState current_state = HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin);
  uint32_t now = HAL_GetTick();

  // Ignore bounces occurring within BTN_DEBOUNCE_MS or unchanged states
  if ((current_state == btn_last_state) || ((now - btn_last_tick) < BTN_DEBOUNCE_MS))
  {
    return;
  }

  btn_last_state = current_state;
  btn_last_tick  = now;

  // Toggle LED_BLINK only on button press (rising edge) and only in manual mode
  if ((current_state == GPIO_PIN_SET) && (led_mode == LED_MODE_MANUAL))
  {
    HAL_GPIO_TogglePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin);
  }
}

/**
* @brief  Cycle PWM frequency across presets (0.5 Hz -> 1.0 Hz -> 2.0 Hz)
* @retval None
*/
void change_freq(void)
{
  char msg[64];
  pwm_freq_idx = (pwm_freq_idx + 1U) % PWM_NUM_FREQ_PRESETS;
  pwm_freq_hz  = pwm_freq_presets[pwm_freq_idx];
  update_pwm_timings();

  if (led_mode == LED_MODE_PWM)
  {
    restart_tim10_pwm();
  }

  // Format frequency with integer math to avoid newlib-nano float printf overhead
  uint32_t freq_tenths = (uint32_t)lroundf(pwm_freq_hz * 10.0f);
  snprintf(msg, sizeof(msg), "PWM freq: %lu.%lu Hz\r\n",
           (unsigned long)(freq_tenths / 10U),
           (unsigned long)(freq_tenths % 10U));
  send_usb_response(msg);
}

/**
* @brief  Cycle PWM duty cycle across presets (25% -> 50% -> 75%)
* @retval None
*/
void change_duty(void)
{
  char msg[64];
  pwm_duty_idx = (pwm_duty_idx + 1U) % PWM_NUM_DUTY_PRESETS;
  pwm_duty_pct = pwm_duty_presets[pwm_duty_idx];
  update_pwm_timings();

  if (led_mode == LED_MODE_PWM)
  {
    restart_tim10_pwm();
  }

  snprintf(msg, sizeof(msg), "PWM duty: %u%%\r\n", (unsigned int)pwm_duty_pct);
  send_usb_response(msg);
}

/**
* @brief  Switch LED_BLINK to TIM10 software PWM mode
* @retval None
*/
void set_led_mode_pwm(void)
{
  led_mode = LED_MODE_PWM;
  restart_tim10_pwm();
  send_usb_response("LED mode: PWM\r\n");
}

/**
* @brief  Switch LED_BLINK to manual mode (stops TIM10 PWM)
* @retval None
*/
void set_led_mode_manual(void)
{
  led_mode = LED_MODE_MANUAL;
  HAL_TIM_Base_Stop_IT(&htim10);
  __disable_irq();
  isr_flags &= ~ISR_FLAG_TIM10;
  __enable_irq();
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);
  send_usb_response("LED mode: MANUAL\r\n");
}

/**
* @brief  Set LED_BLINK state manually via serial command
* @param  state: GPIO_PIN_SET (ON) or GPIO_PIN_RESET (OFF)
* @retval None
*/
void led_manual_set(GPIO_PinState state)
{
  if (led_mode != LED_MODE_MANUAL)
  {
    send_usb_response("LED in PWM mode (send ledman first)\r\n");
    return;
  }

  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, state);
  send_usb_response((state == GPIO_PIN_SET) ? "LED ON\r\n" : "LED OFF\r\n");
}

/**
* @brief  Handle possible new command (full 13-command Lab 2 parser)
* @retval None
*/
void handle_new_line(void)
{
  // Ignore empty lines (e.g. standalone CR/LF split across USB packets)
  if (line_ready_buffer[0] == '\0')
  {
    return;
  }

  if (memcmp(line_ready_buffer, COMMAND_CHANGE_FREQ, sizeof(COMMAND_CHANGE_FREQ)) == 0)
  {
    change_freq();
  }
  else if (memcmp(line_ready_buffer, COMMAND_CHANGE_DUTY, sizeof(COMMAND_CHANGE_DUTY)) == 0)
  {
    change_duty();
  }
  else if (memcmp(line_ready_buffer, COMMAND_PWM_MAN, sizeof(COMMAND_PWM_MAN)) == 0)
  {
    send_usb_response("pwmman recognized (pending Module 2)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_PWM, sizeof(COMMAND_LED_PWM)) == 0)
  {
    set_led_mode_pwm();
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_MAN, sizeof(COMMAND_LED_MAN)) == 0)
  {
    set_led_mode_manual();
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_ON, sizeof(COMMAND_LED_ON)) == 0)
  {
    led_manual_set(GPIO_PIN_SET);
  }
  else if (memcmp(line_ready_buffer, COMMAND_LED_OFF, sizeof(COMMAND_LED_OFF)) == 0)
  {
    led_manual_set(GPIO_PIN_RESET);
  }
  else if (memcmp(line_ready_buffer, COMMAND_ACC_ON, sizeof(COMMAND_ACC_ON)) == 0)
  {
    send_usb_response("accon recognized (pending Module 4)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_ACC_OFF, sizeof(COMMAND_ACC_OFF)) == 0)
  {
    send_usb_response("accoff recognized (pending Module 4)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_MUTE, sizeof(COMMAND_MUTE)) == 0)
  {
    send_usb_response("mute recognized (pending Module 3)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_UNMUTE, sizeof(COMMAND_UNMUTE)) == 0)
  {
    send_usb_response("unmute recognized (pending Module 3)\r\n");
  }
  else if (memcmp(line_ready_buffer, COMMAND_STOP, sizeof(COMMAND_STOP)) == 0)
  {
    go_to_stop();
  }
  else if (memcmp(line_ready_buffer, COMMAND_STANDBY, sizeof(COMMAND_STANDBY)) == 0)
  {
    send_usb_response("standby recognized (pending Module 5)\r\n");
  }
  else
  {
    // If we receive an unknown command, we send an error message back to the PC
    send_usb_response("Unknown command\r\n");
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
