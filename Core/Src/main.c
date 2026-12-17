/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : BNO085 (6-DoF IMU) SPI + SH-2 ROS2 Uyumlu Veri Toplama Kodu
  ******************************************************************************
  * @note   TEST / VERİ DOĞRULAMA KODU - ROS2 (Jetson / robot_localization)
  *         sensör füzyonu için BNO085'ten ham kalibre 6-DoF verisi toplar.
  *
  * @mcu    STM32F446RE (NUCLEO-F446RE) - SYSCLK 180 MHz
  * @sensor BNO085 (6-DoF, Manyetometresiz) - Resmi CEVA SH-2 (SHTP) kütüphanesi
  *
  * @purpose
  *   - BNO085 sensörünü SPI2 (Mode 3, ~1.4 MHz) ile başlatmak.
  *   - Sadece Accel + Gyro dinamik kalibrasyonunu aktif etmek (MAG kapalı).
  *   - 100 Hz senkron olarak:
  *       * SH2_GAME_ROTATION_VECTOR  -> orientation (x=i, y=j, z=k, w=real)
  *       * SH2_GYROSCOPE_CALIBRATED  -> angular_velocity (rad/s)
  *       * SH2_LINEAR_ACCELERATION   -> linear_acceleration (m/s^2, yerçekimsiz)
  *   - Sıfır kuaterniyon koruması (data_valid) ve 3 rapor tam kare
  *     senkronizasyonu (frame_ready / frame_count) sağlamak.
  *   - Sensör resetlenirse (SH2_RESET) kalibrasyon ve raporları otomatik
  *     yeniden açmak.
  *
  * @pinout
  *   SPI2 : PB10 (SCK), PC1 (MOSI/DI), PC2 (MISO/SDA)
  *   CTRL : PA4 (CS), PA5 (RSTN), PA6 (WK/P0), PA7 (INTN - EXTI7 Falling)
  *   MODE : P1 -> 3.3V (SPI modu için zorunlu)
  *   TIME : TIM2 -> 1 MHz (1 us/tick, SH-2 zaman damgası)
  *
  * @usage
  *   Debug -> Live Expressions'a `bno` ekleyin.
  *   `bno.initialized == 1`, `bno.data_valid == 1` ve `bno.frame_count`
  *   saniyede ~100 artıyorsa ROS2'ye hazır veri akıyordur.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_hal.h"
#include "sh2_SensorValue.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    /* ROS2 sensor_msgs/Imu -> linear_acceleration (m/s^2, yerçekimi çıkarılmış) */
    float accel_x, accel_y, accel_z;

    /* ROS2 sensor_msgs/Imu -> angular_velocity (rad/s) */
    float gyro_x, gyro_y, gyro_z;

    /* ROS2 sensor_msgs/Imu -> orientation (x=i, y=j, z=k, w=real) */
    float quat_i, quat_j, quat_k, quat_real;

    /* Gözlem için Euler Açıları (Derece) */
    float roll_deg;
    float pitch_deg;
    float yaw_deg;

    /* Kalibrasyon doğruluğu (0: güvenilmez, 1: düşük, 2: orta, 3: yüksek) */
    uint8_t accel_status;
    uint8_t gyro_status;
    uint8_t quat_status;

    /* Tam kare (3 rapor senkron) ve geçerlilik durumu */
    uint8_t ready_mask;
    uint8_t frame_ready;
    uint8_t data_valid;
    uint8_t initialized;

    /* Tanı sayaçları */
    uint32_t packet_count;
    uint32_t frame_count;
    uint32_t reset_count;
    int last_error;
} BNO085_Data_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RAD_TO_DEG_F        57.2957795f
#define IMU_REPORT_US       10000U      /* 100 Hz */

#define BNO_MASK_ACCEL      (1U << 0)
#define BNO_MASK_GYRO       (1U << 1)
#define BNO_MASK_QUAT       (1U << 2)
#define BNO_MASK_ALL        (BNO_MASK_ACCEL | BNO_MASK_GYRO | BNO_MASK_QUAT)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
volatile BNO085_Data_t bno = {0};
static volatile uint8_t bno_intn_flag = 0;
static volatile uint8_t bno_reset_occurred = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
static int BNO085_EnableReports(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint32_t bno_hal_getTimeUs(sh2_Hal_t *self)
{
    (void)self;
    return __HAL_TIM_GET_COUNTER(&htim2);
}

static int bno_wait_intn(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    while (HAL_GPIO_ReadPin(BNO_INTN_GPIO_Port, BNO_INTN_Pin) != GPIO_PIN_RESET)
    {
        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return 0;
        }
    }
    return 1;
}

static int bno_hal_open(sh2_Hal_t *self)
{
    (void)self;
    bno_intn_flag = 0;

    /* SPI modu için reset anında CS=HIGH, WK(P0)=HIGH olmalı */
    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BNO_WK_GPIO_Port, BNO_WK_Pin, GPIO_PIN_SET);

    /* Donanımsal reset */
    HAL_GPIO_WritePin(BNO__RSTN_GPIO_Port, BNO__RSTN_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(BNO__RSTN_GPIO_Port, BNO__RSTN_Pin, GPIO_PIN_SET);

    /* BNO085 açılıp INTN düşürene kadar bekle */
    return bno_wait_intn(1000) ? 0 : -1;
}

static void bno_hal_close(sh2_Hal_t *self)
{
    (void)self;
    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BNO__RSTN_GPIO_Port, BNO__RSTN_Pin, GPIO_PIN_RESET);
}

static int bno_hal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us)
{
    (void)self;

    if (HAL_GPIO_ReadPin(BNO_INTN_GPIO_Port, BNO_INTN_Pin) != GPIO_PIN_RESET)
    {
        return 0;
    }

    bno_intn_flag = 0;
    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_RESET);

    /* MOSI hattından 0x00 gitmesi için buffer'ı temizle */
    memset(pBuffer, 0, 4);
    if (HAL_SPI_Receive(&hspi2, pBuffer, 4, 100) != HAL_OK)
    {
        HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
        return 0;
    }

    uint16_t packet_size = (uint16_t)(((uint16_t)pBuffer[1] << 8) | pBuffer[0]);
    packet_size &= (uint16_t)~0x8000;

    if (packet_size == 0 || packet_size == 0x7FFF || packet_size > len)
    {
        HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
        return 0;
    }

    if (packet_size > 4)
    {
        uint16_t rem = (uint16_t)(packet_size - 4);
        memset(pBuffer + 4, 0, rem);
        if (HAL_SPI_Receive(&hspi2, pBuffer + 4, rem, 100) != HAL_OK)
        {
            HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
            return 0;
        }
    }

    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
    *t_us = __HAL_TIM_GET_COUNTER(&htim2);
    return (int)packet_size;
}

static int bno_hal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len)
{
    (void)self;

    /* Sensörü yazma için uyandır */
    HAL_GPIO_WritePin(BNO_WK_GPIO_Port, BNO_WK_Pin, GPIO_PIN_RESET);

    if (!bno_wait_intn(50))
    {
        HAL_GPIO_WritePin(BNO_WK_GPIO_Port, BNO_WK_Pin, GPIO_PIN_SET);
        return 0;
    }

    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(&hspi2, pBuffer, (uint16_t)len, 100);
    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BNO_WK_GPIO_Port, BNO_WK_Pin, GPIO_PIN_SET);

    return (st == HAL_OK) ? (int)len : 0;
}

static sh2_Hal_t bno_hal = {
    .open      = bno_hal_open,
    .close     = bno_hal_close,
    .read      = bno_hal_read,
    .write     = bno_hal_write,
    .getTimeUs = bno_hal_getTimeUs
};

static void bno_update_euler(float qi, float qj, float qk, float qr)
{
    float sinr_cosp = 2.0f * (qr * qi + qj * qk);
    float cosr_cosp = 1.0f - 2.0f * (qi * qi + qj * qj);
    bno.roll_deg = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG_F;

    float sinp = 2.0f * (qr * qj - qk * qi);
    if (sinp > 1.0f)  sinp = 1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    bno.pitch_deg = asinf(sinp) * RAD_TO_DEG_F;

    float siny_cosp = 2.0f * (qr * qk + qi * qj);
    float cosy_cosp = 1.0f - 2.0f * (qj * qj + qk * qk);
    bno.yaw_deg = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG_F;
}

static void bno_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent)
{
    (void)cookie;
    if (pEvent->eventId == SH2_RESET)
    {
        bno_reset_occurred = 1;
    }
}

static void bno_sensor_cb(void *cookie, sh2_SensorEvent_t *pEvent)
{
    (void)cookie;
    sh2_SensorValue_t val;

    if (sh2_decodeSensorEvent(&val, pEvent) != SH2_OK)
    {
        return;
    }

    bno.packet_count++;
    uint8_t acc_status = (uint8_t)(val.status & 0x03U);

    switch (val.sensorId)
    {
        case SH2_LINEAR_ACCELERATION:
            bno.accel_x      = val.un.linearAcceleration.x;
            bno.accel_y      = val.un.linearAcceleration.y;
            bno.accel_z      = val.un.linearAcceleration.z;
            bno.accel_status = acc_status;
            bno.ready_mask  |= BNO_MASK_ACCEL;
            break;

        case SH2_GYROSCOPE_CALIBRATED:
            bno.gyro_x      = val.un.gyroscope.x;
            bno.gyro_y      = val.un.gyroscope.y;
            bno.gyro_z      = val.un.gyroscope.z;
            bno.gyro_status = acc_status;
            bno.ready_mask |= BNO_MASK_GYRO;
            break;

        case SH2_GAME_ROTATION_VECTOR:
        {
            float qi = val.un.gameRotationVector.i;
            float qj = val.un.gameRotationVector.j;
            float qk = val.un.gameRotationVector.k;
            float qr = val.un.gameRotationVector.real;
            float norm_sq = qi * qi + qj * qj + qk * qk + qr * qr;

            if (norm_sq > 0.5f)
            {
                bno.quat_i      = qi;
                bno.quat_j      = qj;
                bno.quat_k      = qk;
                bno.quat_real   = qr;
                bno.quat_status = acc_status;
                bno.data_valid  = 1;
                bno.ready_mask |= BNO_MASK_QUAT;
                bno_update_euler(qi, qj, qk, qr);
            }
            break;
        }

        default:
            break;
    }

    if (bno.data_valid && (bno.ready_mask == BNO_MASK_ALL))
    {
        bno.ready_mask  = 0;
        bno.frame_ready = 1;
        bno.frame_count++;
    }
}

static int BNO085_EnableReports(void)
{
    sh2_SensorConfig_t cfg;
    int status;

    /* Sadece Accel + Gyro dinamik kalibrasyonu (Manyetometre kapalı) */
    status = sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_GYRO);
    if (status != SH2_OK) return status;

    memset(&cfg, 0, sizeof(cfg));
    cfg.reportInterval_us = IMU_REPORT_US; /* 100 Hz */

    status = sh2_setSensorConfig(SH2_LINEAR_ACCELERATION, &cfg);
    if (status != SH2_OK) return status;

    status = sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &cfg);
    if (status != SH2_OK) return status;

    status = sh2_setSensorConfig(SH2_GAME_ROTATION_VECTOR, &cfg);
    return status;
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
  MX_SPI2_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim2);

  bno.last_error = sh2_open(&bno_hal, bno_event_cb, NULL);
  if (bno.last_error != SH2_OK)
  {
      Error_Handler();
  }

  sh2_setSensorCallback(bno_sensor_cb, NULL);

  bno.last_error = BNO085_EnableReports();
  if (bno.last_error != SH2_OK)
  {
      Error_Handler();
  }

  bno.initialized = 1;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      if (bno_reset_occurred)
      {
          bno_reset_occurred = 0;
          bno.ready_mask     = 0;
          bno.frame_ready    = 0;
          bno.data_valid     = 0;
          bno.reset_count++;
          bno.last_error = BNO085_EnableReports();
      }

      sh2_service();

      if (bno.frame_ready)
      {
          bno.frame_ready = 0;
          /* İleride Jetson'a (UART/CAN) tam IMU karesi buradan gönderilecek */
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
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 89;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, BNO_CS_Pin|BNO__RSTN_Pin|BNO_WK_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : BNO_CS_Pin */
  GPIO_InitStruct.Pin = BNO_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(BNO_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BNO__RSTN_Pin */
  GPIO_InitStruct.Pin = BNO__RSTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BNO__RSTN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BNO_WK_Pin */
  GPIO_InitStruct.Pin = BNO_WK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(BNO_WK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BNO_INTN_Pin */
  GPIO_InitStruct.Pin = BNO_INTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BNO_INTN_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BNO_INTN_Pin)
    {
        bno_intn_flag = 1;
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
