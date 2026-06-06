/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct
{
  float Kp;
  float Ki;
  float Ts;

  float integral;
  float out;
  float out_min;
  float out_max;
} PI_ControllerTypedef;

typedef struct
{
  float Last_P;
  float Now_P;
  float out;
  float Kg;
  float Q;
  float R;
} kalman_filter;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/*
 * TIM1 complementary PWM configuration:
 *
 * PSC = 0
 * ARR = 4200 - 1
 * Counter mode = Center Aligned mode 1
 *
 * APB2 timer clock = 168 MHz
 * PWM frequency = 168 MHz / 2 / 4200 = 20 kHz
 */

#define PWM_INIT_DUTY_PERCENT      50.0f
#define PWM_MIN_DUTY_PERCENT       25.0f
#define PWM_MAX_DUTY_PERCENT       75.0f

/*
 * Voltage sampling calibration relationship:
 *
 * voltage_actual = ADC_raw / 21.97 - 2106.97 / 21.97
 *
 * Equivalent form:
 * voltage_actual = (ADC_raw - 2106.97) / 21.97
 *
 * If the voltage sampling circuit is recalibrated later,
 * only these two parameters need to be modified.
 */
#define ADC_VOLTAGE_OFFSET         2106.97f
#define ADC_VOLTAGE_SCALE          21.97f

/*
 * TIM7 control period.
 *
 * If TIM7 interrupt frequency is 1 kHz, then Ts = 0.001 s.
 * If TIM7 is configured to another frequency, modify this value.
 */
#define CONTROL_PERIOD_S           0.001f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/*
 * Only one ADC channel is used.
 * values[0] corresponds to ADC1_IN1.
 */
uint16_t values[1];

volatile float voltage_actual = 0.0f;
volatile float voltage_target = 15.0f;

volatile float pwm_duty_percent = PWM_INIT_DUTY_PERCENT;
volatile uint32_t pwm_ccr = 0;

kalman_filter ADC_kalman0 = {0.02f, 0.0f, 0.0f, 0.0f, 0.001f, 0.1f};

PI_ControllerTypedef PI_Voltage_loop =
{
  .Kp = 0.3f,
  .Ki = 5.0f,
  .Ts = CONTROL_PERIOD_S,

  .integral = 0.0f,
  .out = PWM_INIT_DUTY_PERCENT,
  .out_min = PWM_MIN_DUTY_PERCENT,
  .out_max = PWM_MAX_DUTY_PERCENT
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */

static void TIM1_SetDutyPercent(float duty_percent);
static void TIM1_Complementary_PWM_Start(void);
static float PI_Calculate(PI_ControllerTypedef *pi, float target, float feedback);
static float Kalman_Filter(kalman_filter *filter, float input);
static float Limit_Float(float value, float min, float max);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static float Limit_Float(float value, float min, float max)
{
  if (value > max)
  {
    value = max;
  }
  else if (value < min)
  {
    value = min;
  }

  return value;
}

/**
  * @brief  Set duty ratio for TIM1_CH1 and TIM1_CH1N.
  * @param  duty_percent PWM duty ratio in percent.
  * @note   TIM1_CH1N is the complementary output of TIM1_CH1.
  *         Only CCR1 needs to be modified.
  */
static void TIM1_SetDutyPercent(float duty_percent)
{
  uint32_t arr;
  uint32_t ccr;

  duty_percent = Limit_Float(duty_percent,
                             PWM_MIN_DUTY_PERCENT,
                             PWM_MAX_DUTY_PERCENT);

  arr = __HAL_TIM_GET_AUTORELOAD(&htim1);

  ccr = (uint32_t)(((float)(arr + 1U) * duty_percent) / 100.0f);

  if (ccr > arr)
  {
    ccr = arr;
  }

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);

  pwm_duty_percent = duty_percent;
  pwm_ccr = ccr;
}

/**
  * @brief  Start TIM1_CH1 and TIM1_CH1N complementary PWM output.
  *
  * Typical pins:
  * TIM1_CH1  -> PE9
  * TIM1_CH1N -> PE8
  */
static void TIM1_Complementary_PWM_Start(void)
{
  TIM1_SetDutyPercent(PWM_INIT_DUTY_PERCENT);

  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /*
   * Enable the main output of advanced timer TIM1.
   * This is required for complementary PWM output.
   */
  __HAL_TIM_MOE_ENABLE(&htim1);
}

/**
  * @brief  Simple Kalman filter.
  * @param  filter Pointer to the Kalman filter structure.
  * @param  input  Raw input value.
  * @retval Filtered output value.
  */
static float Kalman_Filter(kalman_filter *filter, float input)
{
  filter->Now_P = filter->Last_P + filter->Q;

  filter->Kg = filter->Now_P / (filter->Now_P + filter->R);

  filter->out = filter->out + filter->Kg * (input - filter->out);

  filter->Last_P = (1.0f - filter->Kg) * filter->Now_P;

  return filter->out;
}

/**
  * @brief  Position PI controller.
  * @param  pi       Pointer to the PI controller structure.
  * @param  target   Reference value.
  * @param  feedback Feedback value.
  * @retval PI controller output.
  *
  * The output is used directly as the PWM duty ratio.
  */
static float PI_Calculate(PI_ControllerTypedef *pi, float target, float feedback)
{
  float error;
  float p_out;
  float i_temp;
  float out_temp;

  error = target - feedback;

  p_out = pi->Kp * error;

  i_temp = pi->integral + pi->Ki * pi->Ts * error;

  out_temp = PWM_INIT_DUTY_PERCENT + p_out + i_temp;

  /*
   * Anti-windup:
   * Update the integral term only when the temporary output
   * is within the output limit range.
   */
  if ((out_temp <= pi->out_max) && (out_temp >= pi->out_min))
  {
    pi->integral = i_temp;
  }

  pi->out = PWM_INIT_DUTY_PERCENT + p_out + pi->integral;

  pi->out = Limit_Float(pi->out, pi->out_min, pi->out_max);

  return pi->out;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /*
   * Reset all peripherals, initialize the Flash interface,
   * and initialize the SysTick timer.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /*
   * Configure the system clock.
   */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /*
   * Initialize all configured peripherals.
   */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_TIM7_Init();

  /* USER CODE BEGIN 2 */

  /*
   * 1. Start TIM1 complementary PWM output.
   */
  TIM1_Complementary_PWM_Start();

  /*
   * 2. Start ADC DMA only once.
   * Do not repeatedly call HAL_ADC_Start_DMA() inside the while loop.
   *
   * Only one ADC channel is used here, so the DMA length is 1.
   */
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)values, 1) != HAL_OK)
  {
    Error_Handler();
  }

  /*
   * 3. Start TIM7 interrupt.
   * The PI controller will be executed periodically
   * in the TIM7 interrupt callback.
   */
  if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /*
     * The main loop can remain empty.
     *
     * Closed-loop control is executed in the TIM7 interrupt callback.
     * ADC sampling values are updated in the DMA conversion complete callback.
     */

    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /*
   * Configure the main internal regulator output voltage.
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /*
   * Initialize the RCC oscillators according to the specified parameters.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /*
   * Initialize the CPU, AHB, APB1 and APB2 bus clocks.
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;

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

/**
  * @brief  ADC DMA conversion complete callback.
  * @param  hadc Pointer to ADC handle.
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  float adc_filtered;

  if (hadc == &hadc1)
  {
    /*
     * Only one ADC channel is used.
     *
     * values[0] corresponds to ADC1_IN1.
     */
    adc_filtered = Kalman_Filter(&ADC_kalman0, (float)values[0]);

    voltage_actual = (adc_filtered - ADC_VOLTAGE_OFFSET) / ADC_VOLTAGE_SCALE;
  }
}

/**
  * @brief  Timer interrupt callback.
  * @param  htim Pointer to TIM handle.
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  float duty;

  if (htim == &htim7)
  {
    /*
     * Voltage closed-loop control:
     *
     * voltage_target : reference voltage
     * voltage_actual : measured feedback voltage
     * duty           : PI controller output duty ratio
     */
    duty = PI_Calculate(&PI_Voltage_loop,
                        voltage_target,
                        voltage_actual);

    TIM1_SetDutyPercent(duty);
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */

  /*
   * User can add custom error reporting here.
   */
  __disable_irq();

  while (1)
  {
  }

  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT

/**
  * @brief  Reports the source file name and line number
  *         where an assert_param error has occurred.
  * @param  file Pointer to the source file name.
  * @param  line Assert error line number.
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

  /*
   * User can add custom assert error reporting here.
   * Example:
   * printf("Wrong parameters value: file %s on line %lu\r\n", file, line);
   */

  /* USER CODE END 6 */
}

#endif /* USE_FULL_ASSERT */