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
/* --- [HOMEWORK 1] Modalita' operativa di LED_BLINK (PD12) --- */
typedef enum
{
  LED_MODE_PWM = 0, // LED_BLINK pilotato dal PWM software con TIM10
  LED_MODE_MANUAL   // LED_BLINK controllato manualmente da PC (ledon/ledoff) o USER_BTN
} LedMode_t;

/* --- [HOMEWORK 2] Macchina a stati per misura manuale frequenza con USER_BTN e TIM2 --- */
typedef enum
{
  PWMMAN_IDLE = 0,   // Stato normale: USER_BTN fa toggle LED se siamo in LED_MODE_MANUAL
  PWMMAN_WAIT_PRESS, // Armato da "pwmman": attende fronte di salita di USER_BTN per avviare TIM2
  PWMMAN_MEASURING   // Pulsante tenuto premuto: TIM2 sta contando la durata della pressione
} PwmManState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* --- [HOMEWORK 1] Parser seriale, PWM software TIM10 e antirimbalzo USER_BTN --- */
#define LINE_BUFFER_SIZE     256
#define TIM10_TICK_HZ        10000.0f // TIM10 su APB2 (168 MHz) con PSC=16799 => 10 kHz (0.1 ms/tick)
#define PWM_MIN_TICKS        1U
#define PWM_MAX_ARR          65535U   // Valore massimo ARR a 16 bit di TIM10
#define PWM_NUM_FREQ_PRESETS 3U
#define PWM_NUM_DUTY_PRESETS 3U
#define BTN_DEBOUNCE_MS      50U      // Finestra antirimbalzo software per USER_BTN

/* --- [HOMEWORK 2] Misura manuale frequenza PWM tramite TIM2 --- */
#define TIM2_TICK_HZ         10000.0f // TIM2 su APB1 (84 MHz) con PSC=8399 => 10 kHz (0.1 ms/tick, 32 bit)
#define PWMMAN_MIN_TICKS     500U     // Pressione minima valida: 50 ms (coerente con debounce)
#define PWM_MANUAL_MIN_HZ    0.20f    // Frequenza minima (T=5.0 s): sicura per TIM10 16 bit e banda audio
#define PWM_MANUAL_MAX_HZ    4.00f    // Frequenza massima (T=0.25 s): lampeggio visibile e audio udibile

/* --- [HOMEWORK 3] Sintesi audio sinusoidale CS43L22 (DMA circolare su I2S3) --- */
#define FAST_SIN_FREQ        1000
#define SLOW_SIN_FREQ        500
#define SAMPLING_RATE        48000U   // Frequenza campionamento I2S3 configurata in CubeMX (48 kHz)
#define AUDIO_FREQ_SCALE     1000.0f  // Fattore di scala: 1 Hz PWM -> 1000 Hz audio
#define AUDIO_MIN_FREQ_HZ    200.0f   // Limite inferiore udibile (0.20 Hz * 1000)
#define AUDIO_MAX_FREQ_HZ    4000.0f  // Limite superiore sicuro (4.00 Hz * 1000)
#define AUDIO_AMPLITUDE      10000.0f // Ampiezza della sinusoide 16-bit signed
#define AUDIO_MAX_FRAMES     2400U    // Max 2400 frame stereo (~50 ms a 48 kHz = 9.6 KB RAM)
#define AUDIO_PI             3.14159265358979f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* --- [HOMEWORK 1] Flag condivisi ISR <-> Main loop (bitmask volatile) --- */
const uint8_t ISR_FLAG_RX    = 0x01;  // Nuova riga ricevuta da USB CDC
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Periodo di TIM10 scaduto (PWM LED_BLINK)
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Periodo di TIM11 scaduto (Homework 4: accelerometro 10 ms)
const uint8_t ISR_FLAG_BTN   = 0x08;  // Fronte su USER_BTN (EXTI0)

// Unica variabile modificata sia nelle ISR sia nel main loop: volatile evita ottimizzazioni errate
volatile uint8_t isr_flags = 0;

/* --- [HOMEWORK 1] Tabella stringhe dei 13 comandi seriali (Tabella 1) --- */
const uint8_t COMMAND_STOP[]        = "stop";       // Homework 5: entra in Stop mode
const uint8_t COMMAND_STANDBY[]     = "standby";    // Homework 5: entra in Standby mode
const uint8_t COMMAND_CHANGE_FREQ[] = "changefreq"; // Homework 1: cicla frequenze preset PWM
const uint8_t COMMAND_CHANGE_DUTY[] = "changedut";  // Homework 1: cicla duty cycle preset PWM
const uint8_t COMMAND_PWM_MAN[]     = "pwmman";     // Homework 2: misura manuale frequenza con USER_BTN
const uint8_t COMMAND_LED_PWM[]     = "ledpwm";     // Homework 1: LED_BLINK pilotato da TIM10 PWM
const uint8_t COMMAND_LED_MAN[]     = "ledman";     // Homework 1: LED_BLINK in modalita' manuale
const uint8_t COMMAND_LED_ON[]      = "ledon";      // Homework 1: accende LED_BLINK in manuale
const uint8_t COMMAND_LED_OFF[]     = "ledoff";     // Homework 1: spegne LED_BLINK in manuale
const uint8_t COMMAND_ACC_ON[]      = "accon";      // Homework 4: abilita accelerometro
const uint8_t COMMAND_ACC_OFF[]     = "accoff";     // Homework 4: disabilita accelerometro
const uint8_t COMMAND_MUTE[]        = "mute";       // Homework 3: silenzia codec audio CS43L22
const uint8_t COMMAND_UNMUTE[]      = "unmute";     // Homework 3: riattiva codec audio CS43L22

// Buffer comandi RX e risposta TX persistente per trasmissione asincrona USB CDC
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE];
static char tx_buffer[128];

/* --- [HOMEWORK 3] Buffer e stato codec audio CS43L22 --- */
// Campioni stereo interlacciati (L, R, L, R, ...) per DMA circolare I2S3
int16_t buffer_audio[2U * AUDIO_MAX_FRAMES];
static uint32_t audio_num_frames = 2400U; // Numero di frame stereo attivi nel trasferimento DMA
static uint8_t  audio_muted      = 0U;    // Stato mute persistente (0 = audio attivo, 1 = muto)

/* --- [HOMEWORK 1] Preset e stato del PWM software su LED_BLINK (TIM10) --- */
static const float   pwm_freq_presets[PWM_NUM_FREQ_PRESETS] = {0.5f, 1.0f, 2.0f}; // Slow, Medium, Fast (Hz)
static const uint8_t pwm_duty_presets[PWM_NUM_DUTY_PRESETS] = {25U, 50U, 75U};    // 25%, 50%, 75%
static uint8_t       pwm_freq_idx  = 0U;            // Indice frequenza attiva (parte da 0.5 Hz)
static uint8_t       pwm_duty_idx  = 1U;            // Indice duty cycle attivo (parte da 50%)
static float         pwm_freq_hz   = 0.5f;          // Frequenza PWM attiva in Hz
static uint8_t       pwm_duty_pct  = 50U;           // Duty cycle PWM attivo in %
static uint16_t      pwm_arr_high  = 9999U;         // ARR di TIM10 durante fase LED ON
static uint16_t      pwm_arr_low   = 9999U;         // ARR di TIM10 durante fase LED OFF
static GPIO_PinState pwm_led_state    = GPIO_PIN_RESET;// Fase corrente del PWM software
static GPIO_PinState manual_led_state = GPIO_PIN_RESET;// Ultimo stato manuale di LED_BLINK (ripristinato dopo Stop)
static LedMode_t     led_mode         = LED_MODE_PWM;  // Modalita' attiva di LED_BLINK

/* --- [HOMEWORK 1] Antirimbalzo software per USER_BTN --- */
static GPIO_PinState btn_last_state = GPIO_PIN_RESET;
static uint32_t      btn_last_tick  = 0U;

/* --- [HOMEWORK 2] Stato misura manuale frequenza (TIM2 + USER_BTN) --- */
static PwmManState_t pwm_man_state  = PWMMAN_IDLE;

/* --- [HOMEWORK 4] Stato accelerometro MEMS (TIM11 a 10 ms + BSP) --- */
static uint8_t acc_initialized = 0U; // 1 se BSP_ACCELERO_Init() ha rilevato il sensore SPI
static uint8_t acc_enabled     = 0U; // 1 se campionamento a 10 ms (accon) attivo

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* --- [HOMEWORK 1] Handler eventi nel main loop, comandi LED/PWM e helper USB --- */
void handle_new_line(void);
void handle_tim10_tick(void);
void handle_user_btn(void);
void change_freq(void);
void change_duty(void);
void set_led_mode_pwm(void);
void set_led_mode_manual(void);
void led_manual_set(GPIO_PinState state);
void update_pwm_timings(void);
void restart_tim10_pwm(void);
void send_usb_response(const char *msg);

/* --- [HOMEWORK 2] Misura manuale frequenza PWM (pwmman + TIM2) --- */
void start_pwm_manual_measure(void);

/* --- [HOMEWORK 3] Sintesi sinusoidale e controllo mute/unmute su CS43L22 --- */
float get_scaled_audio_freq(void);
void fill_audio_buffer_from_pwm(void);
void update_audio_stream(void);
void init_codec_and_play(void);
void mute_audio(void);
void unmute_audio(void);

/* --- [HOMEWORK 4] Accelerometro ogni 10 ms (TIM11) e LED assi X/Y/Z --- */
void acc_led_clear_all(void);
void acc_enable(void);
void acc_disable(void);
void handle_tim11_tick(void);

/* --- [HOMEWORK 5] Gestione Low-Power (Stop / Standby / spegnimento LED) --- */
void turn_off_all_user_leds(void);
void go_to_stop(void);
void go_to_standby(void);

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
  /* --- [HOMEWORK 1] Avvio PWM software su LED_BLINK tramite TIM10 (0.5 Hz, 50% duty) --- */
  update_pwm_timings();
  restart_tim10_pwm();

  /* --- [HOMEWORK 3] Avvio codec audio CS43L22 con sinusoide sincronizzata al PWM (500 Hz) --- */
  init_codec_and_play();

  /* --- [HOMEWORK 4] Inizializzazione accelerometro MEMS via SPI1 (TIM11 parte su "accon") --- */
  if (BSP_ACCELERO_Init() == ACCELERO_OK)
  {
    acc_initialized = 1U;
  }
  acc_led_clear_all();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* --- [HOMEWORK 5] Protezione race condition WFI (Appendice A / Listing 3) --- */
    // Disabilita IRQ a livello CPU prima di leggere isr_flags: se arriva un interrupt
    // prima di WFI, resta pending in NVIC e risveglia comunque la CPU subito dopo.
    __disable_irq();
    if (isr_flags == 0U)
    {
      // Sleep mode: CPU ferma, periferiche attive fino al prossimo interrupt
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);
      __enable_irq();
    }
    else
    {
      // Copia e azzera atomicamente i flag pendenti prima di riabilitare gli interrupt
      uint8_t pending_flags = isr_flags;
      isr_flags = 0U;
      __enable_irq();

      // [HOMEWORK 1] Comando ricevuto da USB CDC
      if (pending_flags & ISR_FLAG_RX)
      {
        handle_new_line();
      }

      // [HOMEWORK 1] Overflow TIM10 per PWM software su LED_BLINK
      if (pending_flags & ISR_FLAG_TIM10)
      {
        handle_tim10_tick();
      }

      // [HOMEWORK 4] Overflow TIM11 ogni 10 ms per campionamento accelerometro
      if (pending_flags & ISR_FLAG_TIM11)
      {
        handle_tim11_tick();
      }

      // [HOMEWORK 1+2] Fronte su USER_BTN (toggle manuale o misura TIM2 pwmman)
      if (pending_flags & ISR_FLAG_BTN)
      {
        handle_user_btn();
      }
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

/* ============================================================================
 * [HOMEWORK 1] Helper USB CDC e Callback ISR (alzano solo bit in isr_flags)
 * ============================================================================ */

/**
* @brief  [HOMEWORK 1] Invia una stringa su USB CDC usando il buffer statico tx_buffer
* @param  msg: stringa null-terminated da inviare al PC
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
* @brief  [HOMEWORK 1+4] Callback overflow timer (contesto ISR: imposta solo flag)
* @param  htim: puntatore all'handle del timer scaduto
* @retval None
*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM10)
  {
    isr_flags |= ISR_FLAG_TIM10; // [HOMEWORK 1] Tick PWM software LED_BLINK
  }
  else if (htim->Instance == TIM11)
  {
    isr_flags |= ISR_FLAG_TIM11; // [HOMEWORK 4] Tick 10 ms accelerometro
  }
}

/**
* @brief  [HOMEWORK 1+2] Callback EXTI GPIO (contesto ISR: imposta solo flag)
* @param  GPIO_Pin: pin che ha generato l'interrupt
* @retval None
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == USER_BTN_Pin)
  {
    isr_flags |= ISR_FLAG_BTN; // [HOMEWORK 1+2] Fronte su USER_BTN (toggle o misura pwmman)
  }
}

/* ============================================================================
 * [HOMEWORK 1] Calcolo tempi e aggiornamento PWM software su TIM10 (LED_BLINK)
 * ============================================================================ */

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

/* ============================================================================
 * [HOMEWORK 2 + HOMEWORK 1] Gestione USER_BTN (debounce, TIM2 pwmman, toggle)
 * ============================================================================ */

/**
* @brief  [HOMEWORK 1+2] Gestisce USER_BTN con antirimbalzo, misura TIM2 (pwmman) e toggle manuale
* @retval None
*/
void handle_user_btn(void)
{
  GPIO_PinState current_state = HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin);
  uint32_t now = HAL_GetTick();

  // [HOMEWORK 1] Ignora rimbalzi meccanici entro BTN_DEBOUNCE_MS o stati invariati
  if ((current_state == btn_last_state) || ((now - btn_last_tick) < BTN_DEBOUNCE_MS))
  {
    return;
  }

  btn_last_state = current_state;
  btn_last_tick  = now;

  if (current_state == GPIO_PIN_SET)
  {
    // [HOMEWORK 2] Fronte di salita: se pwmman e' armato, azzera e avvia TIM2
    if (pwm_man_state == PWMMAN_WAIT_PRESS)
    {
      __HAL_TIM_SET_COUNTER(&htim2, 0U);
      HAL_TIM_Base_Start(&htim2);
      pwm_man_state = PWMMAN_MEASURING;
    }
    // [HOMEWORK 1] Altrimenti, se il LED e' in manuale, esegue toggle di LED_BLINK
    else if (led_mode == LED_MODE_MANUAL)
    {
      manual_led_state = (manual_led_state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
      HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, manual_led_state);
    }
  }
  else
  {
    // [HOMEWORK 2] Fronte di discesa: ferma TIM2 e calcola la nuova frequenza PWM
    if (pwm_man_state == PWMMAN_MEASURING)
    {
      char msg[80];
      HAL_TIM_Base_Stop(&htim2);
      uint32_t elapsed_ticks = __HAL_TIM_GET_COUNTER(&htim2);
      pwm_man_state = PWMMAN_IDLE;

      if (elapsed_ticks < PWMMAN_MIN_TICKS)
      {
        elapsed_ticks = PWMMAN_MIN_TICKS;
      }

      // Periodo T = elapsed_ticks / TIM2_TICK_HZ => frequenza f = TIM2_TICK_HZ / elapsed_ticks
      float measured_freq = TIM2_TICK_HZ / (float)elapsed_ticks;
      uint8_t clamped = 0U;
      if (measured_freq < PWM_MANUAL_MIN_HZ)
      {
        measured_freq = PWM_MANUAL_MIN_HZ;
        clamped = 1U;
      }
      else if (measured_freq > PWM_MANUAL_MAX_HZ)
      {
        measured_freq = PWM_MANUAL_MAX_HZ;
        clamped = 1U;
      }

      pwm_freq_hz = measured_freq;
      update_pwm_timings();

      if (led_mode == LED_MODE_PWM)
      {
        restart_tim10_pwm();
      }

      // [HOMEWORK 3] Aggiorna anche la frequenza della sinusoide audio sul CS43L22
      update_audio_stream();

      uint32_t press_ms = elapsed_ticks / 10U;
      uint32_t centihz  = (uint32_t)lroundf(pwm_freq_hz * 100.0f);
      uint32_t audio_hz = (uint32_t)lroundf(get_scaled_audio_freq());
      snprintf(msg, sizeof(msg),
               clamped ? "PWM manual: %lu ms -> %lu.%02lu Hz (clamped) | Audio: %lu Hz\r\n"
                       : "PWM manual: %lu ms -> %lu.%02lu Hz | Audio: %lu Hz\r\n",
               (unsigned long)press_ms,
               (unsigned long)(centihz / 100U),
               (unsigned long)(centihz % 100U),
               (unsigned long)audio_hz);
      send_usb_response(msg);
    }
  }
}

/* ============================================================================
 * [HOMEWORK 2] Comando pwmman
 * ============================================================================ */

/**
* @brief  [HOMEWORK 2] Arma la misura manuale della frequenza PWM con TIM2 e USER_BTN
* @retval None
*/
void start_pwm_manual_measure(void)
{
  HAL_TIM_Base_Stop(&htim2);
  __HAL_TIM_SET_COUNTER(&htim2, 0U);
  pwm_man_state = PWMMAN_WAIT_PRESS;
  send_usb_response("PWM manual: press and hold USER_BTN\r\n");
}

/* ============================================================================
 * [HOMEWORK 1] Comandi PWM e LED_BLINK (changefreq, changedut, ledpwm, ledman, ledon, ledoff)
 * ============================================================================ */

/**
* @brief  [HOMEWORK 1] Cicla la frequenza PWM nei preset (0.5 -> 1.0 -> 2.0 Hz)
* @retval None
*/
void change_freq(void)
{
  char msg[80];

  // [HOMEWORK 2] Annulla eventuale attesa di misura manuale
  if (pwm_man_state != PWMMAN_IDLE)
  {
    HAL_TIM_Base_Stop(&htim2);
    pwm_man_state = PWMMAN_IDLE;
  }

  pwm_freq_idx = (pwm_freq_idx + 1U) % PWM_NUM_FREQ_PRESETS;
  pwm_freq_hz  = pwm_freq_presets[pwm_freq_idx];
  update_pwm_timings();

  if (led_mode == LED_MODE_PWM)
  {
    restart_tim10_pwm();
  }

  // [HOMEWORK 3] Aggiorna la sinusoide audio proporzionale (500 / 1000 / 2000 Hz)
  update_audio_stream();

  // Formatta con interi per evitare float printf di newlib-nano
  uint32_t freq_tenths = (uint32_t)lroundf(pwm_freq_hz * 10.0f);
  uint32_t audio_hz    = (uint32_t)lroundf(get_scaled_audio_freq());
  snprintf(msg, sizeof(msg), "PWM freq: %lu.%lu Hz | Audio: %lu Hz\r\n",
           (unsigned long)(freq_tenths / 10U),
           (unsigned long)(freq_tenths % 10U),
           (unsigned long)audio_hz);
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
  manual_led_state = GPIO_PIN_RESET;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, manual_led_state);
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

  manual_led_state = state;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, manual_led_state);
  send_usb_response((state == GPIO_PIN_SET) ? "LED ON\r\n" : "LED OFF\r\n");
}

/* ============================================================================
 * [HOMEWORK 1] Parser completo dei 13 comandi seriali (Tabella 1)
 * ============================================================================ */

/**
* @brief  [HOMEWORK 1] Decodifica ed esegue il comando ricevuto in line_ready_buffer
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
    start_pwm_manual_measure();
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
    acc_enable();
  }
  else if (memcmp(line_ready_buffer, COMMAND_ACC_OFF, sizeof(COMMAND_ACC_OFF)) == 0)
  {
    acc_disable();
  }
  else if (memcmp(line_ready_buffer, COMMAND_MUTE, sizeof(COMMAND_MUTE)) == 0)
  {
    mute_audio();
  }
  else if (memcmp(line_ready_buffer, COMMAND_UNMUTE, sizeof(COMMAND_UNMUTE)) == 0)
  {
    unmute_audio();
  }
  else if (memcmp(line_ready_buffer, COMMAND_STOP, sizeof(COMMAND_STOP)) == 0)
  {
    go_to_stop();
  }
  else if (memcmp(line_ready_buffer, COMMAND_STANDBY, sizeof(COMMAND_STANDBY)) == 0)
  {
    go_to_standby();
  }
  else
  {
    // If we receive an unknown command, we send an error message back to the PC
    send_usb_response("Unknown command\r\n");
  }
}

/* ============================================================================
 * [HOMEWORK 3] Audio sinusoidale CS43L22 sincronizzato col PWM + mute/unmute
 * ============================================================================ */

/**
* @brief  [HOMEWORK 3] Converte la frequenza PWM in frequenza audio udibile (x1000 con clamp)
* @retval Frequenza audio in Hz dentro [AUDIO_MIN_FREQ_HZ, AUDIO_MAX_FREQ_HZ]
*/
float get_scaled_audio_freq(void)
{
  float audio_freq = pwm_freq_hz * AUDIO_FREQ_SCALE;
  if (audio_freq < AUDIO_MIN_FREQ_HZ)
  {
    audio_freq = AUDIO_MIN_FREQ_HZ;
  }
  else if (audio_freq > AUDIO_MAX_FREQ_HZ)
  {
    audio_freq = AUDIO_MAX_FREQ_HZ;
  }
  return audio_freq;
}

/**
* @brief  [HOMEWORK 3] Riempie buffer_audio con un numero intero di cicli della sinusoide
* @retval None
*/
void fill_audio_buffer_from_pwm(void)
{
  float audio_freq = get_scaled_audio_freq();

  // Sceglie quanti cicli completi entrano in AUDIO_MAX_FRAMES per evitare click al giro del DMA
  uint32_t cycles = (uint32_t)floorf(((float)AUDIO_MAX_FRAMES * audio_freq) / (float)SAMPLING_RATE);
  if (cycles < 1U)
  {
    cycles = 1U;
  }

  uint32_t frames = (uint32_t)lroundf(((float)cycles * (float)SAMPLING_RATE) / audio_freq);
  if (frames < 12U)
  {
    frames = 12U;
  }
  if (frames > AUDIO_MAX_FRAMES)
  {
    frames = AUDIO_MAX_FRAMES;
  }

  audio_num_frames = frames;
  for (uint32_t i = 0U; i < audio_num_frames; i++)
  {
    // La fase chiude esattamente su 2*PI*cycles alla fine del buffer -> zero discontinuita'
    float phase    = (2.0f * AUDIO_PI * (float)cycles * (float)i) / (float)audio_num_frames;
    int16_t sample = (int16_t)lroundf(AUDIO_AMPLITUDE * sinf(phase));
    buffer_audio[2U * i]      = sample; // Canale Sinistro (L)
    buffer_audio[2U * i + 1U] = sample; // Canale Destro (R)
  }
}

/**
* @brief  [HOMEWORK 3] Aggiorna la sinusoide in streaming DMA rispettando lo stato mute/unmute
* @retval None
*/
void update_audio_stream(void)
{
  if (get_cs43l22_state() == PLAY)
  {
    // Ferma solo il DMA I2S3, rigenera i campioni e riavvia il DMA senza toccare I2C/mute
    HAL_I2S_DMAStop(&hi2s3);
    fill_audio_buffer_from_pwm();
    HAL_I2S_Transmit_DMA(&hi2s3, (uint16_t *)buffer_audio, 2U * audio_num_frames);
  }
  else
  {
    init_codec_and_play();
  }
}

/**
* @brief  [HOMEWORK 3] Inizializza CS43L22, genera la sinusoide e avvia DMA circolare
* @retval None
*/
void init_codec_and_play(void)
{
  cs43l22_init();
  fill_audio_buffer_from_pwm();
  cs43l22_play(buffer_audio, 2U * audio_num_frames);

  // Ripristina lo stato mute se l'utente aveva silenziato l'audio in precedenza
  if (audio_muted != 0U)
  {
    cs43l22_mute();
  }
}

/**
* @brief  [HOMEWORK 3] Silenzia il codec audio CS43L22 (comando "mute")
* @retval None
*/
void mute_audio(void)
{
  audio_muted = 1U;
  cs43l22_mute();
  send_usb_response("Audio: MUTED\r\n");
}

/**
* @brief  [HOMEWORK 3] Riattiva il codec audio CS43L22 (comando "unmute")
* @retval None
*/
void unmute_audio(void)
{
  audio_muted = 0U;
  if (get_cs43l22_state() != PLAY)
  {
    init_codec_and_play();
  }
  else
  {
    cs43l22_unmute();
  }
  send_usb_response("Audio: UNMUTED\r\n");
}

/* ============================================================================
 * [HOMEWORK 4] Accelerometro MEMS ogni 10 ms (TIM11 + BSP) e LED assi (PD13/14/15)
 * ============================================================================ */

/**
* @brief  [HOMEWORK 4] Spegne tutti i 3 LED dedicati agli assi dell'accelerometro
* @retval None
*/
void acc_led_clear_all(void)
{
  HAL_GPIO_WritePin(GPIOD, LED_ACC_X_Pin | LED_ACC_Y_Pin | LED_ACC_Z_Pin, GPIO_PIN_RESET);
}

/**
* @brief  [HOMEWORK 4] Abilita la lettura dell'accelerometro ogni 10 ms tramite TIM11
* @retval None
*/
void acc_enable(void)
{
  if (acc_initialized == 0U)
  {
    if (BSP_ACCELERO_Init() == ACCELERO_OK)
    {
      acc_initialized = 1U;
    }
    else
    {
      send_usb_response("Accelerometer init error\r\n");
      return;
    }
  }

  acc_enabled = 1U;
  HAL_TIM_Base_Stop_IT(&htim11);
  __HAL_TIM_SET_COUNTER(&htim11, 0U);
  __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);
  __disable_irq();
  isr_flags &= ~ISR_FLAG_TIM11;
  __enable_irq();
  HAL_TIM_Base_Start_IT(&htim11);
  send_usb_response("Accelerometer: ON (10 ms)\r\n");
}

/**
* @brief  [HOMEWORK 4] Disabilita TIM11 e spegne i 3 LED dell'accelerometro
* @retval None
*/
void acc_disable(void)
{
  acc_enabled = 0U;
  HAL_TIM_Base_Stop_IT(&htim11);
  __disable_irq();
  isr_flags &= ~ISR_FLAG_TIM11;
  __enable_irq();
  acc_led_clear_all();
  send_usb_response("Accelerometer: OFF\r\n");
}

/**
* @brief  [HOMEWORK 4] Legge X/Y/Z via SPI e accende il singolo LED dell'asse dominante
* @retval None
*/
void handle_tim11_tick(void)
{
  if ((acc_enabled == 0U) || (acc_initialized == 0U))
  {
    return;
  }

  int16_t xyz[3] = {0, 0, 0};
  BSP_ACCELERO_GetXYZ(xyz);

  // Calcolo valore assoluto su int32_t per evitare overflow sul minimo int16 (-32768)
  int32_t ax = (xyz[0] < 0) ? -(int32_t)xyz[0] : (int32_t)xyz[0];
  int32_t ay = (xyz[1] < 0) ? -(int32_t)xyz[1] : (int32_t)xyz[1];
  int32_t az = (xyz[2] < 0) ? -(int32_t)xyz[2] : (int32_t)xyz[2];

  // Se tutte le componenti sono nulle spegne tutti e 3 i LED (specifica 1.2.5)
  if ((ax == 0) && (ay == 0) && (az == 0))
  {
    acc_led_clear_all();
    return;
  }

  // Accende solo il LED corrispondente all'asse con modulo massimo
  if ((ax >= ay) && (ax >= az))
  {
    HAL_GPIO_WritePin(LED_ACC_X_GPIO_Port, LED_ACC_X_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOD, LED_ACC_Y_Pin | LED_ACC_Z_Pin, GPIO_PIN_RESET);
  }
  else if ((ay >= ax) && (ay >= az))
  {
    HAL_GPIO_WritePin(LED_ACC_Y_GPIO_Port, LED_ACC_Y_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOD, LED_ACC_X_Pin | LED_ACC_Z_Pin, GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(LED_ACC_Z_GPIO_Port, LED_ACC_Z_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOD, LED_ACC_X_Pin | LED_ACC_Y_Pin, GPIO_PIN_RESET);
  }
}

/* ============================================================================
 * [HOMEWORK 5] Low-Power completo: Stop mode (ripristino stato) e Standby mode
 * ============================================================================ */

/**
* @brief  [HOMEWORK 5] Spegne tutti i 4 LED utente prima di entrare in Stop/Standby
* @retval None
*/
void turn_off_all_user_leds(void)
{
  HAL_GPIO_WritePin(GPIOD,
                    LED_BLINK_Pin | LED_ACC_X_Pin | LED_ACC_Y_Pin | LED_ACC_Z_Pin,
                    GPIO_PIN_RESET);
}

/**
* @brief  [HOMEWORK 5] Entra in Stop mode salvando/ripristinando audio, PWM, LED e accelerometro
* @retval None
*/
void go_to_stop(void)
{
  // Avvisa il PC e attende brevemente il completamento del pacchetto USB prima di spegnere i clock
  send_usb_response("Entering STOP mode (press USER_BTN to wake)\r\n");
  HAL_Delay(20U);

  // Ferma tutti i timer e annulla eventuale misura pwmman in sospeso
  HAL_TIM_Base_Stop_IT(&htim10);
  HAL_TIM_Base_Stop_IT(&htim11);
  HAL_TIM_Base_Stop(&htim2);
  pwm_man_state = PWMMAN_IDLE;

  // Spegne tutti i 4 LED utente per azzerare il consumo dei LED in Stop mode
  turn_off_all_user_leds();

  // Ferma il codec CS43L22 e deinizializza I2S3 (necessario per evitare rumore e ripristinare DMA)
  cs43l22_stop();
  HAL_I2S_DeInit(&hi2s3);

  // Pulisce eventuali flag di timer/pulsante pendenti prima di entrare in Stop
  __disable_irq();
  isr_flags &= (uint8_t)~(ISR_FLAG_TIM10 | ISR_FLAG_TIM11 | ISR_FLAG_BTN);
  __enable_irq();

  // Sospende SysTick (1 ms) altrimenti sveglierebbe la CPU immediatamente
  HAL_SuspendTick();

  // Entra in Stop mode: SRAM e registri preservati, risveglio tramite EXTI0 (USER_BTN)
  HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);

  // Al risveglio il clock di sistema riparte su HSI (16 MHz): ripristina PLL a 168 MHz e SysTick
  SystemClock_Config();
  HAL_ResumeTick();

  // Riallinea il debounce al livello attuale di USER_BTN ed evita che la pressione di wakeup
  // venga interpretata come toggle manuale o fronte spurio
  btn_last_state = HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin);
  btn_last_tick  = HAL_GetTick();
  __disable_irq();
  isr_flags &= (uint8_t)~(ISR_FLAG_TIM10 | ISR_FLAG_TIM11 | ISR_FLAG_BTN);
  __enable_irq();

  // Ripristina I2S3 e audio CS43L22 con la frequenza e stato mute precedenti
  MX_I2S3_Init();
  init_codec_and_play();

  // Ripristina stato di LED_BLINK (PWM TIM10 oppure stato manuale salvato)
  if (led_mode == LED_MODE_PWM)
  {
    update_pwm_timings();
    restart_tim10_pwm();
  }
  else
  {
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, manual_led_state);
  }

  // Ripristina campionamento accelerometro su TIM11 se era attivo prima di Stop
  if (acc_enabled != 0U)
  {
    __HAL_TIM_SET_COUNTER(&htim11, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim11);
  }

  send_usb_response("Woke up from STOP mode\r\n");
}

/**
* @brief  [HOMEWORK 5] Entra in Standby mode (consumo minimo, RAM persa, risveglio solo da RESET)
* @retval None
*/
void go_to_standby(void)
{
  send_usb_response("Entering STANDBY mode (press RESET to wake)\r\n");
  HAL_Delay(20U);

  HAL_TIM_Base_Stop_IT(&htim10);
  HAL_TIM_Base_Stop_IT(&htim11);
  HAL_TIM_Base_Stop(&htim2);
  turn_off_all_user_leds();
  cs43l22_stop();

  // Pulisce il Wakeup flag prima di entrare in Standby (risveglio tramite pulsante RESET)
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
  HAL_PWR_EnterSTANDBYMode();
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
