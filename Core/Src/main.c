 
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
 
#include "main.h"
 
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
 
#include "hall_sensor.h"
#include "stm32l4xx_nucleo.h"
/* USER CODE END Includes */
 
/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart2;
 
/* USER CODE BEGIN PV */

// At 10% fatigue drop your muscles are calssifed as exhausted
#define FATIGUE_DROP_PERCENT 10.0
 
// Struct for the button debouncer
typedef struct{
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState raw;
    GPIO_PinState stable;
    uint32_t last_change;
} Button_t;

//States of the STM
enum{
  BTN_SINGLE, BTN_SET, BTN_PROFILING, BTN_NO_FIR, BTN_COUNT 
};
 
static Button_t buttons[BTN_COUNT] = {
    { GPIOB, GPIO_PIN_0,  GPIO_PIN_SET, GPIO_PIN_SET, 0U },
    { GPIOC, GPIO_PIN_1,  GPIO_PIN_SET, GPIO_PIN_SET, 0U },
    { GPIOC, GPIO_PIN_13, GPIO_PIN_SET, GPIO_PIN_SET, 0U },
    { GPIOC, GPIO_PIN_9,  GPIO_PIN_SET, GPIO_PIN_SET, 0U }
};
 
HallSensor_t dev;
 
volatile uint32_t grip_start_ms = 0U;
volatile uint32_t grip_duration_ms = 0U;
 
/* USER CODE END PV */
 
/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM3_Init(void);
 
/* USER CODE BEGIN PFP */
static bool Button_WasPressed(Button_t *b);
static void TIM2_SetPeriod(uint32_t period);
static void ADC_EnterIdleMode(void);
static void SelectMode(HallSensorMode_t mode, bool filter, bool profiling,
                       const char *name);
static void Fatigue_Evaluate(const double values[12]);
static void Profiling_PrintPath(const char *name, uint16_t peak,
                                uint32_t ticks, uint16_t max_ticks);
static void Profiling_Print(void);
/* USER CODE END PFP */
 
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
 
// true once per press, 30 ms debounce, pressed = LOW
static bool Button_WasPressed(Button_t *b){
 
    GPIO_PinState current = HAL_GPIO_ReadPin(b->port, b->pin);
    uint32_t now = HAL_GetTick();
 
    if(current != b->raw){
        b->raw = current;
        b->last_change = now;
    }
 
    if(now - b->last_change >= 30U && current != b->stable){
        b->stable = current;
        return current == GPIO_PIN_RESET;
    }
 
    return false;
}
 
 
// 999 = 1000 Hz, 19999 = 50 Hz
static void TIM2_SetPeriod(uint32_t period){

    __HAL_TIM_SET_AUTORELOAD(&htim2, period);
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
}
 
 
// Only the analog watchdog stays active
static void ADC_EnterIdleMode(void){
 
    __HAL_ADC_DISABLE_IT(&hadc1, ADC_IT_EOC | ADC_IT_OVR);
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_EOC | ADC_FLAG_OVR);
}
 
 
static void SelectMode(HallSensorMode_t mode, bool filter, bool profiling, const char *name){
 
    dev.mode = mode;
    HallSensor_Configure(&dev, filter, profiling);
    printf("\r\nMode selected: %s\r\n", name);
}
 
 
// Compare the average of the first 4 and the last 4 repetitions
static void Fatigue_Evaluate(const double values[12]){
 
    double start = (values[0] + values[1] + values[2] + values[3]) / 4.0;
    double end = (values[8] + values[9] + values[10] + values[11]) / 4.0;
 
    if(start <= 0.0){
        printf("FATIGUE: INCONCLUSIVE\r\n");
        return;
    }
 
    double drop = 100.0 * (start - end) / start;
 
    printf("Force drop: %.1f %%\r\n", drop);
    printf("FATIGUE: %s\r\n",
           drop >= FATIGUE_DROP_PERCENT ? "YES" : "NO");
}
 
 
// 1 tick = 0.1 us, 40 mW = 0.04 W 
static void Profiling_PrintPath(const char *name, uint16_t peak, uint32_t ticks, uint16_t max_ticks){
 
    double time_us = ticks * 0.1;
 
    printf("\r\n%s RESULT:\r\n", name);
    printf("Grip Strength: %.2f kg\r\n", HallSensor_RawToKG(peak));
    printf("%s calls: %lu\r\n", name, (unsigned long)dev.call_count);
    printf("%s total ticks: %lu\r\n", name, (unsigned long)ticks);
    printf("%s max ticks: %u\r\n", name, (unsigned int)max_ticks);
    printf("%s average ticks: %lu\r\n", name, (unsigned long)(ticks/dev.call_count));
    printf("%s algorithm time: %.2f us\r\n", name, time_us);
    printf("%s algorithm energy: %.4f uJ\r\n", name, time_us * 0.04);
}
 
 
static void Profiling_Print(void){
 
    printf("\r\n========== PROFILING FINISHED ==========\r\n");

    Profiling_PrintPath("FIR", dev.peak_raw_fir,
                        dev.fir_total_ticks, dev.fir_max_ticks);
    Profiling_PrintPath("NO-FIR", dev.peak_raw_no_fir,
                        dev.no_fir_total_ticks, dev.no_fir_max_ticks);
 
    printf("\r\n========== COMPARISON ==========\r\n");
    printf("Grip duration: %lu ms\r\n", (unsigned long)grip_duration_ms);
    printf("Whole active energy: %.2f uJ\r\n", 40.0 * grip_duration_ms);
    printf("FIR algorithm energy: %.4f uJ\r\n", dev.fir_total_ticks * 0.1 * 0.04);
    printf("NO-FIR algorithm energy: %.4f uJ\r\n", dev.no_fir_total_ticks * 0.1 * 0.04);
    printf("================================\r\n");
}
 
/* USER CODE END 0 */
 
 
int main(void)
{
    /* USER CODE BEGIN 1 */

    // Initialize Set variables 

    uint8_t set_count = 0U;
    double set_values[12] = {0.0};
 
    /* USER CODE END 1 */
 
    HAL_Init();
 
    SystemClock_Config();
 
    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_TIM2_Init();
    MX_USART2_UART_Init();
    MX_TIM3_Init();
 
    /* USER CODE BEGIN 2 */
 
    HallSensor_Init(&dev, &hadc1, &htim3);
 
    if(HAL_ADC_Start_IT(&hadc1) != HAL_OK ||
       HAL_TIM_Base_Start(&htim2) != HAL_OK ||
       HAL_TIM_Base_Start(&htim3) != HAL_OK){
        Error_Handler();
    }
 
    ADC_EnterIdleMode();
 
    printf("Boot OK\r\n");
    printf("Mode: SINGLE (FIR)\r\n");
    
    // I dont know where these 2 (BSP) come from
    /* USER CODE END 2 */
    
    BSP_LED_Init(LED_GREEN);
    BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);
 
    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1){
 
      bool pressed[BTN_COUNT];
 
      for(int i = 0; i < BTN_COUNT; i++){
        pressed[i] = Button_WasPressed(&buttons[i]);
      }
 
      // Mode selection
      if(!dev.measuring && !dev.measurement_done && set_count == 0U){
 
        if(pressed[BTN_SINGLE]){
          SelectMode(HALL_MODE_SINGLE, true, false, "SINGLE (FIR)");
        }
        else if(pressed[BTN_SET]){
          SelectMode(HALL_MODE_SET, true, false, "SET (12 measurements, FIR)");
        }
        else if(pressed[BTN_NO_FIR]){
          SelectMode(HALL_MODE_SINGLE, false, false, "SINGLE (NO FIR)");
        }
        else if(pressed[BTN_PROFILING]){
          SelectMode(HALL_MODE_SINGLE, true, true, "PROFILING");
          printf("One grip: FIR and NO-FIR processed in parallel.\r\n");
        }
      }
 
      // Handle completed measurement
      if(dev.measurement_done){
 
        double kg = HallSensor_RawToKG(dev.peak_raw);
 
        Fifo_Push(&dev.Last12Measurements, kg);
        dev.measurement_done = false;
 
        if(dev.mode == HALL_MODE_SET){
 
          set_values[set_count++] = kg;
 
          printf("\r\nRepetition %u / 12\r\n", set_count);
          printf("Grip Strength: %.2f kg\r\n", kg);
 
          if(set_count >= 12U){
 
            double sum = 0.0;
 
            for(int i = 0; i < 12; i++){
              sum += set_values[i];
            }
 
            printf("\r\n========== SET FINISHED ==========\r\n");
            printf("Measurements: 12\r\n");
            printf("Average Grip Strength: %.2f kg\r\n", sum / 12.0);
            Fatigue_Evaluate(set_values);
            printf("==================================\r\n");
 
            set_count = 0U;
            SelectMode(HALL_MODE_SINGLE, true, false, "SINGLE (FIR)");
          }
        }
        else if(dev.profiling_enabled){
 
          Profiling_Print();
          HallSensor_Configure(&dev, true, false);
          printf("Profiling completed. Mode: SINGLE (FIR).\r\n");
        }
        else{
 
          printf("\r\nMeasurement finished!\r\n");
          printf("Grip Strength: %.2f kg\r\n", kg);
        }
      }
 
      /* USER CODE END WHILE */
 
      /* USER CODE BEGIN 3 */
 
      bool debouncing = false;
 
      for(int i = 0; i < BTN_COUNT; i++){
        debouncing |= (buttons[i].raw != buttons[i].stable);
      }
 
      __disable_irq();
      
      // We only need systick for btn debouncing and grip duration
      // therefore while sleeping we can suspend it so that it does not 
      // wake the CPU unnecesseary

      if(!dev.measuring && !dev.measurement_done && !debouncing){
        HAL_SuspendTick();
      }
 
      __WFI();           // a pending interrupt still wakes the CPU (important for the watchdog)
      __enable_irq();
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
 
    if(HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK){
        Error_Handler();
    }
 
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 1;
    RCC_OscInitStruct.PLL.PLLN = 10;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
 
    if(HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK){
        Error_Handler();
    }
 
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                  RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 |
                                  RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
 
    if(HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK){
        Error_Handler();
    }
}
 
 
/**
  * @brief ADC1 Initialization Function
  */
static void MX_ADC1_Init(void)
{
    ADC_MultiModeTypeDef multimode = {0};
    ADC_AnalogWDGConfTypeDef AnalogWDGConfig = {0};
    ADC_ChannelConfTypeDef sConfig = {0};
 
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T2_TRGO;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    hadc1.Init.OversamplingMode = DISABLE;
 
    if(HAL_ADC_Init(&hadc1) != HAL_OK){
        Error_Handler();
    }
 
    multimode.Mode = ADC_MODE_INDEPENDENT;
 
    if(HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK){
        Error_Handler();
    }
 
    AnalogWDGConfig.WatchdogNumber = ADC_ANALOGWATCHDOG_1;
    AnalogWDGConfig.WatchdogMode = ADC_ANALOGWATCHDOG_SINGLE_REG;
    AnalogWDGConfig.Channel = ADC_CHANNEL_5;
    AnalogWDGConfig.ITMode = ENABLE;
    AnalogWDGConfig.HighThreshold = 2100;
    AnalogWDGConfig.LowThreshold = 0;
 
    if(HAL_ADC_AnalogWDGConfig(&hadc1, &AnalogWDGConfig) != HAL_OK){
        Error_Handler();
    }
 
    sConfig.Channel = ADC_CHANNEL_5;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_12CYCLES_5;
    sConfig.SingleDiff = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset = 0;
 
    if(HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK){
        Error_Handler();
    }
}
 
 
/**
  * @brief TIM2 Initialization Function
  */
static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
 
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 79;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 19999;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
 
    if(HAL_TIM_Base_Init(&htim2) != HAL_OK){
        Error_Handler();
    }
 
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
 
    if(HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK){
        Error_Handler();
    }
 
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
 
    if(HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK){
        Error_Handler();
    }
}
 
 
/**
  * @brief TIM3 Initialization Function
  */
static void MX_TIM3_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
 
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 7;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 65535;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
 
    if(HAL_TIM_Base_Init(&htim3) != HAL_OK){
        Error_Handler();
    }
 
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
 
    if(HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK){
        Error_Handler();
    }
 
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
 
    if(HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK){
        Error_Handler();
    }
}
 
 
/**
  * @brief USART2 Initialization Function
  */
static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
 
    if(HAL_UART_Init(&huart2) != HAL_OK){
        Error_Handler();
    }
}
 
 
/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
 
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
 
    /* Configure GPIO pins : PC13 PC1 PC9 */
    GPIO_InitStruct.Pin = GPIO_PIN_13 | GPIO_PIN_1 | GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
 
    /* Configure GPIO pin : PB0 */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
 
    /* EXTI interrupt init */
    HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
 
    HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
 
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
 
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}
 
 
/* USER CODE BEGIN 4 */
 
// New ADC value callback
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc){
 
    bool was_measuring = dev.measuring;
 
    HallSensor_ADCUpdate(&dev, (uint16_t)HAL_ADC_GetValue(hadc));
 
    if(was_measuring && !dev.measuring){
        grip_duration_ms = HAL_GetTick() - grip_start_ms;
        TIM2_SetPeriod(19999U);
        ADC_EnterIdleMode();
    }
}
 
 
// Analog watchdog Callback
void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef *hadc){
 
    bool was_measuring = dev.measuring;
 
    HallSensor_WD(&dev);
 
    if(!was_measuring && dev.measuring){
        HAL_ResumeTick();
        grip_start_ms = HAL_GetTick();
 
        __HAL_ADC_CLEAR_FLAG(hadc, ADC_FLAG_EOC | ADC_FLAG_OVR);
        __HAL_ADC_ENABLE_IT(hadc, ADC_IT_EOC);
 
        HAL_GPIO_TogglePin(LED2_GPIO_PORT, LED2_PIN);
        TIM2_SetPeriod(999U);
    }
}
 
 
// Any button: wake up SysTick for debouncing 
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
 
    (void)GPIO_Pin;
    HAL_ResumeTick();
}
 
/* USER CODE END 4 */
 
 
/**
  * @brief This function is executed in case of error occurrence.
  */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
 
    __disable_irq();
 
    while (1)
    {
    }
 
    /* USER CODE END Error_Handler_Debug */
}
 
 
#ifdef USE_FULL_ASSERT
 
/**
  * @brief Reports the name of the source file and the source line number
  */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
 
    /* USER CODE END 6 */
}
 
#endif /* USE_FULL_ASSERT */
 