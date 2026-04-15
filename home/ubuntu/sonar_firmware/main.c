
#include "main.h"
#include "adc_config.h"
#include "dsp_pipeline.h"
#include "cross_correlation.h"
#include "multilateration.h"
#include "parameters.h"
#include <stdio.h>
#include <string.h>

// Global buffers for ADC DMA
// Each buffer is SAMPLE_LENGTH * 2 to accommodate circular DMA with half-complete and full-complete interrupts
uint16_t adc_buffer_h0[SAMPLE_LENGTH * 2];
uint16_t adc_buffer_h1[SAMPLE_LENGTH * 2];
uint16_t adc_buffer_h2[SAMPLE_LENGTH * 2];

// Processed DSP buffers (float32_t)
float32_t dsp_buffer_h0[SAMPLE_LENGTH];
float32_t dsp_buffer_h1[SAMPLE_LENGTH];
float32_t dsp_buffer_h2[SAMPLE_LENGTH];

// Flags for DMA transfer complete events
volatile uint8_t dma_half_cplt_flag = 0;
volatile uint8_t dma_full_cplt_flag = 0;

// UART Handle for debug output
UART_HandleTypeDef huart4; // Assuming UART4 for debug

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_UART4_Init(void);
void Error_Handler(void);

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  // HAL_Init() must be called first
  HAL_Init();

  // Configure the system clock
  SystemClock_Config();

  // Initialize all configured peripherals
  MX_GPIO_Init();
  MX_DMA_Init(); // Initialize DMA first as ADCs link to it
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_TIM_ADC_Trigger_Init();
  MX_UART4_Init();

  // Start ADC conversions on 3 channels simultaneously using DMA in circular mode
  // The DMA will fill adc_buffer_hX with SAMPLE_LENGTH * 2 samples.
  // Half-complete interrupt will be triggered after SAMPLE_LENGTH samples.
  // Full-complete interrupt will be triggered after SAMPLE_LENGTH * 2 samples.
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer_h0, SAMPLE_LENGTH * 2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADC_Start_DMA(&hadc2, (uint32_t*)adc_buffer_h1, SAMPLE_LENGTH * 2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADC_Start_DMA(&hadc3, (uint32_t*)adc_buffer_h2, SAMPLE_LENGTH * 2) != HAL_OK)
  {
    Error_Handler();
  }

  // Start the timer that triggers the ADCs
  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  // Initialize DSP filters (e.g., IIR BPF)
  IIR_BPF_Init();

  // Main loop
  while (1)
  {
    int32_t tdoa_01, tdoa_02;
    float32_t x_pos, y_pos, z_pos;
    char uart_buf[100];
    uint16_t *current_adc_h0_ptr;
    uint16_t *current_adc_h1_ptr;
    uint16_t *current_adc_h2_ptr;

    // Check for DMA half-complete interrupt flag
    if (dma_half_cplt_flag)
    {
      // Process the first half of the DMA buffers
      current_adc_h0_ptr = adc_buffer_h0;
      current_adc_h1_ptr = adc_buffer_h1;
      current_adc_h2_ptr = adc_buffer_h2;

      // Copy raw ADC data to DSP input buffers
      for (uint32_t i = 0; i < SAMPLE_LENGTH; i++) {
          dsp_buffer_h0[i] = (float32_t)current_adc_h0_ptr[i];
          dsp_buffer_h1[i] = (float32_t)current_adc_h1_ptr[i];
          dsp_buffer_h2[i] = (float32_t)current_adc_h2_ptr[i];
      }

      // Run DSP pipeline: DC offset removal and filtering
      run_dsp_pipeline((uint16_t*)dsp_buffer_h0, (uint16_t*)dsp_buffer_h1, (uint16_t*)dsp_buffer_h2, dsp_buffer_h0, dsp_buffer_h1, dsp_buffer_h2, SAMPLE_LENGTH);

      // Compute TDOA values
      compute_all_tdoa(dsp_buffer_h0, dsp_buffer_h1, dsp_buffer_h2, SAMPLE_LENGTH, &tdoa_01, &tdoa_02);

      // Calculate 3D position
      calculate_position(tdoa_01, tdoa_02, &x_pos, &y_pos, &z_pos);

      // Print estimated position over UART
      sprintf(uart_buf, "X: %.2f, Y: %.2f, Z: %.2f\r\n", x_pos, y_pos, z_pos);
      HAL_UART_Transmit(&huart4, (uint8_t*)uart_buf, strlen(uart_buf), HAL_MAX_DELAY);

      dma_half_cplt_flag = 0;
    }

    // Check for DMA full-complete interrupt flag
    if (dma_full_cplt_flag)
    {
      // Process the second half of the DMA buffers
      current_adc_h0_ptr = adc_buffer_h0 + SAMPLE_LENGTH;
      current_adc_h1_ptr = adc_buffer_h1 + SAMPLE_LENGTH;
      current_adc_h2_ptr = adc_buffer_h2 + SAMPLE_LENGTH;

      // Copy raw ADC data to DSP input buffers
      for (uint32_t i = 0; i < SAMPLE_LENGTH; i++) {
          dsp_buffer_h0[i] = (float32_t)current_adc_h0_ptr[i];
          dsp_buffer_h1[i] = (float32_t)current_adc_h1_ptr[i];
          dsp_buffer_h2[i] = (float32_t)current_adc_h2_ptr[i];
      }

      // Run DSP pipeline: DC offset removal and filtering
      run_dsp_pipeline((uint16_t*)dsp_buffer_h0, (uint16_t*)dsp_buffer_h1, (uint16_t*)dsp_buffer_h2, dsp_buffer_h0, dsp_buffer_h1, dsp_buffer_h2, SAMPLE_LENGTH);

      // Compute TDOA values
      compute_all_tdoa(dsp_buffer_h0, dsp_buffer_h1, dsp_buffer_h2, SAMPLE_LENGTH, &tdoa_01, &tdoa_02);

      // Calculate 3D position
      calculate_position(tdoa_01, tdoa_02, &x_pos, &y_pos, &z_pos);

      // Print estimated position over UART
      sprintf(uart_buf, "X: %.2f, Y: %.2f, Z: %.2f\r\n", x_pos, y_pos, z_pos);
      HAL_UART_Transmit(&huart4, (uint8_t*)uart_buf, strlen(uart_buf), HAL_MAX_DELAY);

      dma_full_cplt_flag = 0;
    }
  }
}

/**
  * @brief System Clock Configuration
  *        Configures the main internal regulator output voltage,
  *        and the PLLs for system clock.
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  // Supply configuration update enable
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  // Configure the main internal regulator output voltage
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  // Initializes the RCC Oscillators according to the specified parameters
  // in the RCC_OscInitTypeDef structure.
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1; // Example value, adjust based on actual HSE freq
  RCC_OscInitStruct.PLL.PLLN = 120; // Example value for 480MHz, adjust as needed
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  // Initializes the CPU, AHB and APB buses clocks
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  // GPIO Ports Clock Enable
  __HAL_RCC_GPIOH_CLK_ENABLE(); // For HSE
  __HAL_RCC_GPIOA_CLK_ENABLE(); // Example for ADC pins
  __HAL_RCC_GPIOB_CLK_ENABLE(); // Example for ADC pins
  __HAL_RCC_GPIOC_CLK_ENABLE(); // Example for ADC pins
  __HAL_RCC_GPIOD_CLK_ENABLE(); // Example for UART pins

  // Configure GPIO pins for ADCs (example pins, adjust as per actual hardware)
  // Hydrophone 0 -> ADC1_IN0 (PA0)
  // Hydrophone 1 -> ADC2_IN1 (PA1)
  // Hydrophone 2 -> ADC3_IN2 (PA2)
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // Configure GPIO pins for UART4 (PD0, PD1 for TX, RX)
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.Prescaler = UART_PRESCALER_DIV1;
  huart4.Init.FIFOMode = UART_FIFOMODE_DISABLE;
  huart4.Init.TXFIFOThreshold = UART_TXFIFOEMPTY_1_8;
  huart4.Init.RXFIFOThreshold = UART_RXFIFOEMPTY_1_8;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  // User can add his own implementation to report the HAL error return state
  while (1)
  {
    // Toggle an LED or print error message for debugging
  }
}

// DMA Half-Transfer Complete Callback for ADC1 (assuming all ADCs use same DMA stream for simplicity in callback)
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc)
{
  if(hadc->Instance == ADC1)
  {
    dma_half_cplt_flag = 1;
  }
}

// DMA Full-Transfer Complete Callback for ADC1 (assuming all ADCs use same DMA stream for simplicity in callback)
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
  if(hadc->Instance == ADC1)
  {
    dma_full_cplt_flag = 1;
  }
}

// Note: For a robust implementation, separate DMA streams and callbacks for each ADC
// would be ideal, or a single callback managing flags for all ADCs if they are synchronized.
// The current implementation assumes that all ADCs complete their half/full transfers
// at roughly the same time, which is true if they are triggered simultaneously by the same timer.
