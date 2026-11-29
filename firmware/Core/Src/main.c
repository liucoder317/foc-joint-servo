/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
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
#include "adc.h"
#include "comp.h"
#include "dac.h"
#include "opamp.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// 故障枚举
typedef enum
{
  FAULT_NONE = 0,   // 正常无故障
  FAULT_CALIB_FAIL, // 零点校准异常
  FAULT_OVP,        // 母线过压
  FAULT_UVP,        // 母线欠压
  FAULT_ADC_ERR,    // 母线ADC读取异常
  FAULT_OCP_HW,     // W相硬件过流(comp1 ->TIM1 Break)
  FAULT_OCP_SW,     // 三相软件过流（20KHz  ADC兜底）
} FaultCode_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* LED1 每 500 ms 翻转一次，闪烁周期 1 s。HAL_Delay 按 SysTick 计时，
 * SysTick 来自 SYSCLK，所以周期偏离 1 s 说明 HSE 不是 24 MHz。 */
#define LED_TOGGLE_INTERVAL_MS 500U
#define CALIB_SAMPLES 1024U                                    // 上电校准采多少帧
#define I_PER_LSB (3.3f / (4095.0f * 0.005f * (11.0f / 1.5f))) // 1 个码对应多少安培
#define VBUS_PER_LSB ((3.3f / 4095.0f) * 26.0f)                // 一个码对应多少伏
#define VBUS_OVP_V 32.0f                                       // 过压阈值
#define VBUS_UVP_V 18.0f                                       // 欠压阈值
#define VBUS_FAULT_CNT 5U                                      // 连续超限次数才算真故障，防毛刺误报

#define OCP_HW_A 6.0f // W相硬件过流阈值 （A，越对应DAC3 ≈ 2314）
#define OCP_SW_A 5.0f // 三相双向软件过流阀值（A）
#define OCP_SW_CNT 2U // 软件过流连续超限帧数（2帧 = 100us）
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// [0]=U, [1]=V, [2]=W
volatile uint16_t adc_raw[3];
volatile uint32_t adc_irq_cnt = 0U;

float adc_offset[3] = {2048.0f, 2048.0f, 2048.0f}; // 存校准出来的三相零点
volatile float i_abc[3] = {0.0f};                  // 存换算后的三相电流 单位A
volatile uint16_t vbus_raw = 0U;                   // 存母线电压ADC原始码
volatile float vbus_v = 0.0f;                      // 存滤波后的母线电压，单位V
volatile FaultCode_t g_fault = FAULT_NONE;         // 存当前故障状态

volatile uint8_t calib_done = 0U;    // 1 = 零偏校准完成，允许软件过流判定
volatile uint16_t ocp_dac_code = 0U; // 写入 DAC3_CH1 的硬件过流阀值码
volatile uint32_t brk_irq_cnt = 0U;  // TIM1 Break 中断触发次数

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Motor_EmergencyStop(FaultCode_t fault)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
  if (g_fault == FAULT_NONE)
  {
    g_fault = fault;
  }
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
  if (primask == 0U)
  {
    __enable_irq();
  }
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
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();
  MX_ADC2_Init();
  MX_COMP1_Init();
  MX_DAC3_Init();
  /* USER CODE BEGIN 2 */
  // 启动3路内部运放
  HAL_OPAMP_Start(&hopamp1);
  HAL_OPAMP_Start(&hopamp2);
  HAL_OPAMP_Start(&hopamp3);
  // 双ADC单端自校准
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
  // 启动双ADC注入组待命(先无中断，后带中断)
  HAL_ADCEx_InjectedStart(&hadc2);
  HAL_ADCEx_InjectedStart_IT(&hadc1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  uint32_t sum[3] = {0};
  uint32_t calib_t0 = HAL_GetTick();
  for (uint16_t i = 0; i < CALIB_SAMPLES; i++)
  {
    uint32_t last = adc_irq_cnt;
    while (adc_irq_cnt == last)
    {
      if (HAL_GetTick() - calib_t0 > 200U)
      {
        Motor_EmergencyStop(FAULT_CALIB_FAIL);
        break;
      }
    }
    if (g_fault != FAULT_NONE)
    {
      break;
    }

    sum[0] += adc_raw[0];
    sum[1] += adc_raw[1];
    sum[2] += adc_raw[2];
  }
  if (g_fault == FAULT_NONE)
  {
    adc_offset[0] = sum[0] / 1024.0f;
    adc_offset[1] = sum[1] / 1024.0f;
    adc_offset[2] = sum[2] / 1024.0f;
    if (adc_offset[0] < 1800.0f || adc_offset[0] > 2300.0f)
    {
      Motor_EmergencyStop(FAULT_CALIB_FAIL);
    }
    if (adc_offset[1] < 1800.0f || adc_offset[1] > 2300.0f)
    {
      Motor_EmergencyStop(FAULT_CALIB_FAIL);
    }
    if (adc_offset[2] < 1800.0f || adc_offset[2] > 2300.0f)
    {
      Motor_EmergencyStop(FAULT_CALIB_FAIL);
    }
  }
  if (g_fault == FAULT_NONE)
  {
    calib_done = 1U;
    //  以实测 W 相零偏为基准计算 + 6A 对应的12位
    float dac_f = adc_offset[2] + (OCP_HW_A / I_PER_LSB) + 0.5f;
    ocp_dac_code = (dac_f > 4095.0f) ? 4095U : (uint16_t)dac_f;

    if (HAL_DAC_Start(&hdac3, DAC_CHANNEL_1) != HAL_OK ||
        HAL_DAC_SetValue(&hdac3, DAC_CHANNEL_1, DAC_ALIGN_12B_R, ocp_dac_code) != HAL_OK)
    {
      Error_Handler();
    }
    // 等DAC3 稳定后再开 COMP1，防止开机误触发Break
    HAL_Delay(1U);

    if (HAL_COMP_Start(&hcomp1) != HAL_OK)
    {
      Error_Handler();
    }
    HAL_Delay(1);
    if ((HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH))
    {
      Motor_EmergencyStop(FAULT_OCP_HW);
    }
    else
    {
      __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
      __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);
    }
  }

  if (g_fault == FAULT_NONE)
  {
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1063U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 2125U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 3188U);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  }

  uint32_t tick_led = HAL_GetTick();  // 记上次闪灯时间
  uint32_t tick_vbus = HAL_GetTick(); // 记上次测电压时间
  uint8_t vbus_inited = 0U;           // b标记是不是第一次测到电压
  uint8_t ovp_cnt = 0U;               // 连续过压计数器
  uint8_t uvp_cnt = 0U;               // 连续欠压计数器
  uint8_t vbus_err_cnt = 0U;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (HAL_GetTick() - tick_led >= 500U)
    {
      tick_led = HAL_GetTick();
      HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    }
    if (HAL_GetTick() - tick_vbus >= 1U)
    {
      tick_vbus = HAL_GetTick();
      if (HAL_ADC_Start(&hadc2) == HAL_OK && HAL_ADC_PollForConversion(&hadc2, 2U) == HAL_OK)
      {
        vbus_err_cnt = 0U;
        vbus_raw = HAL_ADC_GetValue(&hadc2);

        float v_now = (float)vbus_raw * VBUS_PER_LSB;
        if (vbus_inited == 0)
        {
          vbus_v = v_now;
          vbus_inited = 1;
        }
        else
        {
          vbus_v += 0.1f * (v_now - vbus_v);
        }

        if (v_now > VBUS_OVP_V)
        {
          if (ovp_cnt < VBUS_FAULT_CNT)
          {
            ovp_cnt++;
          }
        }
        else
        {
          ovp_cnt = 0;
        }

        if (ovp_cnt >= VBUS_FAULT_CNT)
        {
          Motor_EmergencyStop(FAULT_OVP);
        }

        if (v_now < VBUS_UVP_V)
        {
          if (uvp_cnt < VBUS_FAULT_CNT)
          {
            uvp_cnt++;
          }
        }
        else
        {
          uvp_cnt = 0;
        }

        if (uvp_cnt >= VBUS_FAULT_CNT)
        {
          Motor_EmergencyStop(FAULT_UVP);
        }
      }
      else
      {
        if (vbus_err_cnt < VBUS_FAULT_CNT)
        {
          vbus_err_cnt++;
        }
        if (vbus_err_cnt >= VBUS_FAULT_CNT)
        {
          Motor_EmergencyStop(FAULT_ADC_ERR);
        }
      }
    }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == &hadc1)
  {

    static uint8_t ocp_sw_cnt = 0U;

    // 1.拉高调试引脚
    HAL_GPIO_WritePin(DBG_ADC_GPIO_Port, DBG_ADC_Pin, GPIO_PIN_SET);
    // 2.读取三相注入结果  [0]=U, [1]=V, [2]=W
    adc_raw[0] = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    adc_raw[1] = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
    adc_raw[2] = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
    // 3. 换成安培
    i_abc[0] = ((float)adc_raw[0] - adc_offset[0]) * I_PER_LSB;
    i_abc[1] = ((float)adc_raw[1] - adc_offset[1]) * I_PER_LSB;
    i_abc[2] = ((float)adc_raw[2] - adc_offset[2]) * I_PER_LSB;
    // 三相双向软件过流兜底（仅偏零校准完成后生效）
    if (calib_done != 0U)
    {
      if ((i_abc[0] > OCP_SW_A) || (i_abc[0] < -OCP_SW_A) ||
          (i_abc[1] > OCP_SW_A) || (i_abc[1] < -OCP_SW_A) ||
          (i_abc[2] > OCP_SW_A) || (i_abc[2] < -OCP_SW_A))
      {
        if (ocp_sw_cnt < OCP_SW_CNT)
        {
          ocp_sw_cnt++;
        }
        if (ocp_sw_cnt >= OCP_SW_CNT)
        {
          Motor_EmergencyStop(FAULT_OCP_SW);
        }
      }
      else
      {
        ocp_sw_cnt = 0U;
      }
    }

    // 4.中断计数器加1
    adc_irq_cnt++;
    // 4.拉低调试引脚
    HAL_GPIO_WritePin(DBG_ADC_GPIO_Port, DBG_ADC_Pin, GPIO_PIN_RESET);
  }
}

void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    // 防止过流电平持续存在时中断风暴
    __HAL_TIM_DISABLE_IT(htim, TIM_IT_BREAK);
    brk_irq_cnt++;
    Motor_EmergencyStop(FAULT_OCP_HW);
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
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U)
  {
    TIM1->BDTR &= ~TIM_BDTR_MOE;
  }

  /* LED3 常亮表示初始化失败，例如 HSE 起振失败导致 HAL_RCC_OscConfig 出错。
   * 时钟配置失败时 MX_GPIO_Init 还没执行，所以这里重新配置 LED3 引脚。
   * HAL_GPIO_Init 不依赖中断和 SysTick，关中断后调用也可以。 */
  GPIO_InitTypeDef led3 = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  led3.Pin = LED3_Pin;
  led3.Mode = GPIO_MODE_OUTPUT_PP;
  led3.Pull = GPIO_NOPULL;
  led3.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED3_GPIO_Port, &led3);
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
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
