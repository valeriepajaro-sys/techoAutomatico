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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* Librerías estándar de C: entrada/salida, cadenas, conversiones, tipos y matemáticas. */
#include "stdio.h"
#include "string.h"
#include "stdlib.h"
#include "stdbool.h"
#include "math.h"
#include "stdint.h"

/* Gestión de la comunicación serie por UART. */
#include "uart.h"
#include "UARTRX.h"

/* Actuadores: control de servomotores y ventilador por PWM. */
#include "servos.h"
#include "PWMB.h"

/* Sensores y utilidades de temporización. */
#include "delays.h"
#include "BH1750.h"
#include "BME280_STM32.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* Controlador I2C usado por los sensores. */
I2C_HandleTypeDef hi2c2;

/* Controladores de los temporizadores PWM. */
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* Controladores de UART y DMA para recibir datos sin bloquear el programa. */
UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
char buffer[100];                 /* Búfer para formar el texto que se envía por UART. */
float lux, Temperature, Pressure, Humidity; /* Variables de los datos ambientales. */
uint16_t raw_luz = 0;             /* Último valor de iluminación leído. */
uint32_t t_sensores = 0;          /* Marca de tiempo para ejecutar sensores cada segundo. */
#define FACTOR_FUENTE 4.0f       /* Factor reservado para una posible corrección de tensión. */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);        /* Configura los relojes principales del microcontrolador. */
static void MX_GPIO_Init(void);       /* Configura los pines digitales de entrada y salida. */
static void MX_DMA_Init(void);        /* Habilita DMA y sus interrupciones. */
static void MX_TIM1_Init(void);       /* Configura el temporizador TIM1. */
static void MX_TIM2_Init(void);       /* Configura el temporizador TIM2 para los PWM. */
static void MX_USART1_UART_Init(void);/* Configura UART1 a 9600 baudios. */
static void MX_I2C2_Init(void);       /* Configura I2C2 a 100 kHz para los sensores. */
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Extrae un número de una trama como SERVO1=90, limita su rango y lo devuelve. */
static float leer_valor(const char *trama, float min, float max)
{
  const char *p = strchr(trama, '=');
  if (p == NULL) return min;
  float v = atof(p + 1);
  if (v < min) v = min;   /* Evita valores menores que el rango permitido. */
  if (v > max) v = max;   /* Evita valores mayores que el rango permitido. */
  return v;
}

/* Interpreta cada comando recibido y mueve el actuador correspondiente. */
static void procesa_comando(char *cmd)
{
  if      (strstr(cmd, "SERVO1=")) SERVO_ANG(&SERVO1, leer_valor(cmd, 0, 180));
  else if (strstr(cmd, "SERVO2=")) SERVO_ANG(&SERVO2, leer_valor(cmd, 0, 180));
  else if (strstr(cmd, "VENTI="))  PWM_valor_escala(&PWM1, leer_valor(cmd, 0, 100), 100);
}

/* Separa una trama completa por '*', procesa todos los comandos y deja listo el receptor. */
void procesa_rx(void)
{
  char copia[100];
  strncpy(copia, (char*)UARTRX1.trama_rx, sizeof(copia) - 1);
  copia[sizeof(copia) - 1] = '\0';

  char *tok = strtok(copia, "*\r\n");
  while (tok != NULL) {
    procesa_comando(tok);
    tok = strtok(NULL, "*\r\n");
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
  /* Punto reservado para variables o acciones que deban ejecutarse antes de HAL_Init. */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Inicia la biblioteca HAL y los servicios básicos del STM32. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* Configuraciones adicionales previas al reloj pueden colocarse aquí. */
  /* USER CODE END Init */

  /* Configura los osciladores y divide/fija los relojes del sistema. */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* Configuración adicional del sistema antes de inicializar periféricos. */
  /* USER CODE END SysInit */

  /* Inicializa todos los periféricos configurados en el proyecto. */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */

  /* Inicializa los dos servomotores y el PWM del ventilador. */
  SERVO_init(&SERVO1);
  SERVO_init(&SERVO2);
  PWM_init(&PWM1);
  PWM_valor_escala(&PWM1, 0, 100); /* Comienza con el ventilador apagado. */

  /* Activa el receptor UART mediante interrupción con DMA e IDLE. */
  uartRX_it_idle_dma_init(&UARTRX1);

  /* Envía un aviso por UART para confirmar que el programa inició. */
  uartx_write_text(&huart1, "Iniciando el programa\r\n");

  /* Inicia el sensor de luz BH1750 y sus temporizaciones. */
  BH1750_init();

  /* Configura el sensor ambiental BME280 en modo forzado. */
  BME280_Config(OSRS_2, OSRS_16, OSRS_1, MODE_FORCED, T_SB_0p5, IIR_16);
  /* USER CODE END 2 */

  /* Bucle principal: se repite indefinidamente mientras el microcontrolador esté activo. */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 1. Recepción: si llegó una trama UART completa, la procesa. */
    if (UARTRX1.flag_rx == 1)
    {
      uartx_write_text(&huart1, UARTRX1.trama_rx); /* Eco de la trama recibida. */
      procesa_rx();                                /* Convierte la trama en acciones. */
      uartRX_DMA_Re_init(&UARTRX1);                 /* Reinicia DMA para recibir otra trama. */
    }

    /* 2. Sensores: esta sección se ejecuta una vez por segundo. */
    if (HAL_GetTick() - t_sensores >= 1000)
    {
      t_sensores = HAL_GetTick(); /* Actualiza la referencia del siguiente intervalo. */

      /* Enciende el BH1750 y solicita una medición continua de luz. */
      BH1750_write(power_up);
      BH1750_write(continua_auto_res1);
      delay_ms(180); /* Espera el tiempo necesario para que exista una lectura válida. */
      raw_luz = BH1750_Lumen(continua_LO_1);

      /* Despierta el BME280 y fuerza una medición de temperatura/humedad/presión. */
      BME280_WakeUP();
      HAL_Delay(100);
      BME280_Measure();

      /* Construye el reporte con temperatura, humedad y nivel de luz. */
      sprintf(buffer, "Temp: %.2f C | Hum: %.2f %% | Luz: %u lx\r\n",
              Temperature, Humidity, raw_luz);

      /* Envía el reporte por UART al usuario o sistema conectado. */
      uartx_write_text(&huart1, buffer);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Punto reservado dentro de la iteración del bucle principal. */
    /* USER CODE END 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0}; /* Configuración de osciladores. */
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0}; /* Configuración de buses y reloj del sistema. */

  /* Habilita la alimentación interna y configura el regulador de tensión. */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /* Selecciona HSI como oscilador y no usa PLL. */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /* Selecciona HSI como reloj SYSCLK y distribuye los relojes a los buses. */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{
  /* USER CODE BEGIN I2C2_Init 0 */
  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */
  /* USER CODE END I2C2_Init 1 */

  /* Configura I2C2 con reloj estándar de 100 kHz y direccionamiento de 7 bits. */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler(); /* Detiene el arranque si no puede inicializar I2C. */
  }
  /* USER CODE BEGIN I2C2_Init 2 */
  /* USER CODE END I2C2_Init 2 */
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0}; /* Fuente de reloj del temporizador. */
  TIM_MasterConfigTypeDef sMasterConfig = {0};     /* Sincronización maestra/esclava. */
  TIM_OC_InitTypeDef sConfigOC = {0};               /* Canal de salida PWM. */
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0}; /* Protección de salida avanzada. */

  /* Configura TIM1 como contador ascendente con una base de 1 kHz aproximadamente. */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 16-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK) Error_Handler();

  /* Usa el reloj interno y habilita el modo PWM. */
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

  /* Define disparador maestro deshabilitado y configura canal PWM 1. */
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) Error_Handler();

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

  /* Configura las opciones de seguridad y desactiva break/dead-time automático. */
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) Error_Handler();

  HAL_TIM_MspPostInit(&htim1); /* Completa la asignación de pines PWM en MSP. */
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* Configura TIM2 para generar señales de 20 ms usadas por los servomotores. */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 16-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();

  /* Usa reloj interno y habilita modo PWM. */
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) Error_Handler();

  /* Canal 1 y canal 3 generan las señales PWM de los dos servomotores. */
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) Error_Handler();

  HAL_TIM_MspPostInit(&htim2); /* Asigna los canales PWM a sus pines físicos. */
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{
  /* Configura UART1 para comunicación serie a 9600 baudios. */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler(); /* Detiene el programa si falla la inicialización de UART. */
  }
}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{
  /* Habilita el reloj del controlador DMA2 usado por UART1. */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* Configura la prioridad y habilita la interrupción de recepción DMA. */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* Habilita los relojes de los puertos GPIO utilizados por el proyecto. */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* Deshabilita las interrupciones y mantiene el sistema detenido ante un error. */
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
