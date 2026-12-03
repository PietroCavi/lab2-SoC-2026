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
#include "usbd_cdc_if.h"
#include "cs43l22.h"
#include "math.h"

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

// macros to define the sine signal
#define FAST_SIN_FREQ 1000
#define SLOW_SIN_FREQ 500

#define SAMPLING_RATE 48000
#define AUDIO_BUFFER_LENGTH (SAMPLING_RATE / SLOW_SIN_FREQ)
#define AUDIO_N_MAX 1024 // max samples per channel in the new buffer

#define PWM_PERIOD_MIN_TICKS  1000 // 0.1 s
#define PWM_PERIOD_MAX_TICKS  87000 // 8.7 s


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 10 Period elapsed

const uint8_t ISR_FLAG_TIM6  = 0x08;  // Timer 6 period elapsed (accelerometer, 10 ms)
const uint8_t ISR_FLAG_BTN   = 0x10;  // User button edge (EXTI0)

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;

// Commands that we will receive from the PC
const uint8_t COMMAND_STOP[]        = "stop";
const uint8_t COMMAND_STANDBY[]     = "standby";
const uint8_t COMMAND_CHANGE_FREQ[] = "changefreq";
const uint8_t COMMAND_CHANGE_DUT[]  = "changedut";
const uint8_t COMMAND_PWM_MAN[]     = "pwmman";
const uint8_t COMMAND_LED_PWM[]     = "ledpwm";
const uint8_t COMMAND_LED_MAN[]     = "ledman";
const uint8_t COMMAND_LED_ON[]      = "ledon";
const uint8_t COMMAND_LED_OFF[]     = "ledoff";
const uint8_t COMMAND_ACC_ON[]      = "accon";
const uint8_t COMMAND_ACC_OF[]      = "accoff";
const uint8_t COMMAND_MUTE[]        = "mute";
const uint8_t COMMAND_UNMUTE[]      = "unmute";

// LED controls
typedef enum { LED_MODE_PWM, LED_MODE_MANUAL } led_mode_t;
static led_mode_t led_mode = LED_MODE_PWM;

static const uint16_t pwm_period_ticks[3] = {20000, 10000, 5000}; // 0.5 / 1 / 2 Hz at 10 kHz tick
static const char *pwm_freq_names[3]      = {"slow (0.5 Hz)", "medium (1 Hz)", "fast (2 Hz)"};
static const char *pwm_duty_names[3] = {"25%", "50%", "75%"};
static const uint8_t pwm_duty_pct[3]      = {25, 50, 75};
static uint8_t pwm_freq_idx = 1;   // start at medium
static uint8_t pwm_duty_idx = 1;   // start at 50%
static uint8_t pwm_level    = 0;   // 1 = high phase (LED on in PWM mode)

// pwmman
static uint32_t pwm_period_cur = 10000; // default PWM period in ticks, matches the medium default

static uint8_t  pwmman_state = 0; // 0 = idle, 1 = waiting for press, 2 = measuring
static uint32_t pwmman_start = 0;
volatile uint32_t btn_stamp  = 0;

// Button
volatile uint8_t btn_pressed = 0;

// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main

// Audio buffer
int16_t buffer_audio[2 * AUDIO_N_MAX];
static uint8_t audio_muted   = 0;
static uint8_t audio_playing = 0;

// accelerometer
static uint8_t acc_enabled     = 0;
static uint8_t acc_initialized = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Interrupt handlers
void print(char *s);
void handle_new_line();
void handle_timer10();
void handle_timer6();
void handle_button();

// Commands
void go_to_stop();
void go_to_standby();
void go_to_changefreq();
void go_to_changedut();
void go_to_pwmman();
void go_to_ledpwm();
void go_to_ledman();
void go_to_ledon();
void go_to_ledoff();
void go_to_accon();
void go_to_accoff();
void go_to_mute();
void go_to_unmute();

// audio
void audio_update_freq();

// acc
void acc_leds_off();

// Helper functions
void init_codec_and_play();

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
  MX_TIM6_Init();
  MX_TIM10_Init();
  /* USER CODE BEGIN 2 */

  __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim10);
  HAL_TIM_Base_Start(&htim2);
  
  init_codec_and_play();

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

    // This is needed for the UART transmission
    if (isr_flags & ISR_FLAG_RX)
    {
      isr_flags &= ~ISR_FLAG_RX;
      handle_new_line();
    }
    
    if (isr_flags & ISR_FLAG_TIM10){
      isr_flags &= ~ISR_FLAG_TIM10; 
      handle_timer10();
    }
    if (isr_flags & ISR_FLAG_TIM6){
      isr_flags &= ~ISR_FLAG_TIM6;
      handle_timer6();
    }
    if (isr_flags & ISR_FLAG_BTN){
      isr_flags &= ~ISR_FLAG_BTN;
      handle_button();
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

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if (htim->Instance == TIM10){
        isr_flags |= ISR_FLAG_TIM10;
    }
    else if (htim->Instance == TIM6){
        isr_flags |= ISR_FLAG_TIM6;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
    if (GPIO_Pin == USER_BUTTON_Pin){

        static uint32_t last_edge = 0;

        uint32_t now = HAL_GetTick();
        if (now - last_edge < 20) 
            return;          // ignore edges within 20 ms (bounce)
        
        last_edge = now;

        btn_pressed = (HAL_GPIO_ReadPin(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) == GPIO_PIN_SET);
        btn_stamp = __HAL_TIM_GET_COUNTER(&htim2);

        isr_flags |= ISR_FLAG_BTN;
    }
}

void audio_update_freq(){
    float f_audio = FAST_SIN_FREQ * 10000.0f / pwm_period_cur;

    // k whole cycles fit in at most AUDIO_N_MAX samples; n = samples needed for those k cycles
    uint32_t k = (uint32_t)(AUDIO_N_MAX * f_audio / SAMPLING_RATE);
    if(k < 1){
        k = 1;
    }
    uint32_t n = (uint32_t)(k * SAMPLING_RATE / f_audio + 0.5f);
    if(n > AUDIO_N_MAX){
        n = AUDIO_N_MAX;
    }

    if(audio_playing){
        cs43l22_stop();
    }

    for (uint32_t i = 0; i < n; i++){
        int16_t s = (int16_t)(10000.0f * sinf(2.0f * 3.14159265f * k * i / n));
        buffer_audio[2 * i]     = s;
        buffer_audio[2 * i + 1] = s;
    }

    cs43l22_play(buffer_audio, 2 * n);
    audio_playing = 1;

    if(audio_muted){
        cs43l22_mute();
    }
}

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

void print(char* s){
    char* prov = calloc((strlen(s)+3),sizeof(char));
    if(!prov){
        CDC_Transmit_FS((uint8_t*)"error\r\n",7);
        return;
    }

    strcat(prov,s);
    strcat(prov,"\r\n");

    CDC_Transmit_FS((uint8_t*)prov,strlen(prov));

    free(prov);
}

void acc_leds_off(){
    HAL_GPIO_WritePin(LED_ACC_X_GPIO_Port, LED_ACC_X_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_ACC_Y_GPIO_Port, LED_ACC_Y_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_ACC_Z_GPIO_Port, LED_ACC_Z_Pin, GPIO_PIN_RESET);
}

/**
* @brief  Handle possible new command
* @retval None
*/
void handle_new_line()
{
  if(memcmp(line_ready_buffer,COMMAND_STOP,sizeof(COMMAND_STOP)*sizeof(char))==0)
  {
    go_to_stop();
  }
  else if(memcmp(line_ready_buffer,COMMAND_STANDBY,sizeof(COMMAND_STANDBY)*sizeof(char))==0)
  {
    go_to_standby();
  }
  else if(memcmp(line_ready_buffer,COMMAND_CHANGE_FREQ,sizeof(COMMAND_CHANGE_FREQ)*sizeof(char))==0)
  {
    go_to_changefreq();
  }
  else if(memcmp(line_ready_buffer,COMMAND_CHANGE_DUT,sizeof(COMMAND_CHANGE_DUT)*sizeof(char))==0)
  {
    go_to_changedut();
  }
  else if(memcmp(line_ready_buffer,COMMAND_PWM_MAN,sizeof(COMMAND_PWM_MAN)*sizeof(char))==0)
  {
    go_to_pwmman();
  }
  else if(memcmp(line_ready_buffer,COMMAND_LED_PWM,sizeof(COMMAND_LED_PWM)*sizeof(char))==0)
  {
    go_to_ledpwm();
  }
  else if(memcmp(line_ready_buffer,COMMAND_LED_MAN,sizeof(COMMAND_LED_MAN)*sizeof(char))==0)
  {
    go_to_ledman();
  }
  else if(memcmp(line_ready_buffer,COMMAND_LED_ON,sizeof(COMMAND_LED_ON)*sizeof(char))==0)
  {
    go_to_ledon();
  }
  else if(memcmp(line_ready_buffer,COMMAND_LED_OFF,sizeof(COMMAND_LED_OFF)*sizeof(char))==0)
  {
    go_to_ledoff();
  }
  else if(memcmp(line_ready_buffer,COMMAND_ACC_ON,sizeof(COMMAND_ACC_ON)*sizeof(char))==0)
  {
    go_to_accon();
  }
  else if(memcmp(line_ready_buffer,COMMAND_ACC_OF,sizeof(COMMAND_ACC_OF)*sizeof(char))==0)
  {
    go_to_accoff();
  }
  else if(memcmp(line_ready_buffer,COMMAND_MUTE,sizeof(COMMAND_MUTE)*sizeof(char))==0)
  {
    go_to_mute();
  }
  else if(memcmp(line_ready_buffer,COMMAND_UNMUTE,sizeof(COMMAND_UNMUTE)*sizeof(char))==0)
  {
    go_to_unmute();
  }
  else
  {
    // If we receive an unknown command, we send an error message back to the PC
    print("Unknown command");
  }
}

void handle_timer10()
{
  pwm_level = !pwm_level;

  uint32_t period = pwm_period_cur;
  uint32_t high   = period * pwm_duty_pct[pwm_duty_idx] / 100;
  uint32_t ticks  = pwm_level ? high : (period - high);

  // ARR preload is off, so it applies immediately; the counter has just restarted from 0
  __HAL_TIM_SET_AUTORELOAD(&htim10, ticks - 1);

  // The timer always runs (the audio frequency follows it), but only drives the LED in PWM mode
  if (led_mode == LED_MODE_PWM)
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, pwm_level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void handle_timer6(){  
    if(!acc_enabled){
        return;
    }

    int16_t xyz[3];
    BSP_ACCELERO_GetXYZ(xyz);

    int32_t ax = abs(xyz[0]);
    int32_t ay = abs(xyz[1]);
    int32_t az = abs(xyz[2]);

    uint8_t winner = 3; // 3 = none
    if(ax != 0 || ay != 0 || az != 0){
        if(ax >= ay && ax >= az){
            winner = 0;
        }else if(ay >= az){
            winner = 1;
        }else{
            winner = 2;
        }
    }

    HAL_GPIO_WritePin(LED_ACC_X_GPIO_Port, LED_ACC_X_Pin, (winner == 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_ACC_Y_GPIO_Port, LED_ACC_Y_Pin, (winner == 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_ACC_Z_GPIO_Port, LED_ACC_Z_Pin, (winner == 2) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void handle_button(){
    if(pwmman_state == 1 && btn_pressed){
        pwmman_start = btn_stamp; // start measurement
        pwmman_state = 2;
        return;
    }

    if(pwmman_state == 2 && !btn_pressed){ // end measurement
        uint32_t ticks = btn_stamp - pwmman_start;
        uint8_t limited = 0;
        if(ticks < PWM_PERIOD_MIN_TICKS){ 
            ticks = PWM_PERIOD_MIN_TICKS; 
            limited = 1; 
        }
        if(ticks > PWM_PERIOD_MAX_TICKS){ 
            ticks = PWM_PERIOD_MAX_TICKS; 
            limited = 1; 
        }

        pwm_period_cur = ticks;
        audio_update_freq();
        pwmman_state = 0;

        char msg[64];
        snprintf(msg, sizeof(msg), "PWM period set: %lu ms%s",
        (unsigned long)(ticks / 10), limited ? " (limited to allowed range)" : "");
        print(msg);
        return;
    }

    if(pwmman_state != 0){
        return;
    }

    if(led_mode == LED_MODE_MANUAL && btn_pressed){
        HAL_GPIO_TogglePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin);
    }
}

void init_codec_and_play()
{
  audio_playing = 0;
  cs43l22_init();
  audio_update_freq();
}

/**
* @brief Go to stop mode
* @retval None
*/
void go_to_stop()
{
  print("Entering stop mode, press the user button to wake up");
  HAL_Delay(50); // let print finish

  // TODO: Make sure all user LEDS are off
  GPIO_PinState blink_state = HAL_GPIO_ReadPin(LED_BLINK_GPIO_Port, LED_BLINK_Pin);
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);
  acc_leds_off();
  pwmman_state = 0;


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

  // restore the blink LED
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, blink_state);

  // the button shuold not act like in ledman
  isr_flags &= ~ISR_FLAG_BTN;
    
  HAL_Delay(50);
  print("Woke up from stop mode");
}

void go_to_standby(){
    print("Entering standby mode, press the reset button to wake up");
    HAL_Delay(50); // let print finish

    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);
    acc_leds_off();
    cs43l22_stop();

    HAL_PWR_DisableWakeUpPin(PWR_WAKEUP_PIN1);
    __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU); // clear the wake-up flag, otherwise standby can exit immediately
    HAL_PWR_EnterSTANDBYMode(); // never returns: wake-up only on restart
}

void go_to_changefreq(){
    pwm_freq_idx = (pwm_freq_idx + 1) % 3; // takes effect from the next phase
    pwm_period_cur = pwm_period_ticks[pwm_freq_idx];
    audio_update_freq();
    char msg[48] = "PWM frequency: ";
    strcat(msg, pwm_freq_names[pwm_freq_idx]);
    print(msg);
}

void go_to_changedut(){
    pwm_duty_idx = (pwm_duty_idx + 1) % 3;
    char msg[32] = "PWM duty: ";
    strcat(msg, pwm_duty_names[pwm_duty_idx]);
    print(msg);
}

void go_to_pwmman(){
    pwmman_state = 1;
    print("Hold the user button for the desired PWM period, then release it");
}

void go_to_ledpwm(){
    led_mode = LED_MODE_PWM;
    print("LED mode: PWM");
}

void go_to_ledman(){
    led_mode = LED_MODE_MANUAL;
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);  // start from a known state
    print("LED mode: manual");
}

void go_to_ledon(){
    if(led_mode != LED_MODE_MANUAL){ 
        print("Error: not in manual mode (use ledman)"); 
        return; 
    }

    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_SET);
    print("LED on");
}

void go_to_ledoff(){
    if(led_mode != LED_MODE_MANUAL){ 
        print("Error: not in manual mode (use ledman)"); 
        return; 
    }

    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);
    print("LED off");
}

void go_to_accon(){
    if(!acc_initialized){
        if(BSP_ACCELERO_Init() != ACCELERO_OK){
            print("Error: accelerometer init failed");
            return;
        }
        acc_initialized = 1;
    }
    acc_enabled = 1;
    __HAL_TIM_SET_COUNTER(&htim6, 0);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE); // avoid a fake first interrupt
    HAL_TIM_Base_Start_IT(&htim6);
    print("Accelerometer on");
}

void go_to_accoff(){
    HAL_TIM_Base_Stop_IT(&htim6);
    acc_enabled = 0;
    acc_leds_off();
    print("Accelerometer off");
}

void go_to_mute(){
    audio_muted = 1;
    cs43l22_mute();
    print("Audio muted");
}

void go_to_unmute(){
    audio_muted = 0;
    cs43l22_unmute();
    print("Audio unmuted");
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
