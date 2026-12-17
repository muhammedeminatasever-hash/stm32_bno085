#include "bno085_port.h"
#include "sh2.h"
#include "sh2_hal.h"
#include "sh2_SensorValue.h"
#include <math.h>
#include <string.h>

#define RAD_TO_DEG_F        57.2957795f
#define IMU_REPORT_US       10000U

#define BNO_MASK_ACCEL      (1U << 0)
#define BNO_MASK_GYRO       (1U << 1)
#define BNO_MASK_QUAT       (1U << 2)
#define BNO_MASK_ALL        (BNO_MASK_ACCEL | BNO_MASK_GYRO | BNO_MASK_QUAT)

volatile BNO085_Data_t bno = {0};

static SPI_HandleTypeDef *s_hspi = NULL;
static TIM_HandleTypeDef *s_htim = NULL;

static volatile uint8_t s_intn_flag = 0U;
static volatile uint32_t s_intn_ts_us = 0U;
static volatile uint8_t s_reset_occurred = 0U;

/* Stashes an SHTP packet clocked in on MISO during a full-duplex write() */
static uint8_t s_rx_stash[SH2_HAL_MAX_TRANSFER_IN] = {0};
static uint16_t s_rx_stash_len = 0U;
static uint32_t s_rx_stash_ts = 0U;

static uint32_t bno_hal_getTimeUs(sh2_Hal_t *self)
{
    (void)self;
    return (s_htim != NULL) ? __HAL_TIM_GET_COUNTER(s_htim) : 0U;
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
    s_intn_flag = 0U;
    s_rx_stash_len = 0U;

    /* SPI mode selection requires CS=HIGH and WK(P0)=HIGH across reset */
    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BNO_WK_GPIO_Port, BNO_WK_Pin, GPIO_PIN_SET);

    HAL_GPIO_WritePin(BNO__RSTN_GPIO_Port, BNO__RSTN_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(BNO__RSTN_GPIO_Port, BNO__RSTN_Pin, GPIO_PIN_SET);

    return bno_wait_intn(1000U) ? 0 : -1;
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

    if ((pBuffer == NULL) || (t_us == NULL) || (len < 4U) || (s_hspi == NULL) || (s_htim == NULL))
    {
        return 0;
    }

    if (s_rx_stash_len > 0U)
    {
        uint16_t stash_len = s_rx_stash_len;
        s_rx_stash_len = 0U;
        if (stash_len <= len)
        {
            memcpy(pBuffer, s_rx_stash, stash_len);
            *t_us = s_rx_stash_ts;
            return (int)stash_len;
        }
        return 0;
    }

    if (!s_intn_flag && (HAL_GPIO_ReadPin(BNO_INTN_GPIO_Port, BNO_INTN_Pin) != GPIO_PIN_RESET))
    {
        return 0;
    }

    uint32_t ts_us;
    __disable_irq();
    if (s_intn_flag != 0U)
    {
        ts_us = s_intn_ts_us;
        s_intn_flag = 0U;
    }
    else
    {
        ts_us = __HAL_TIM_GET_COUNTER(s_htim);
    }
    __enable_irq();

    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_RESET);

    memset(pBuffer, 0, 4U);
    if (HAL_SPI_Receive(s_hspi, pBuffer, 4U, 100U) != HAL_OK)
    {
        HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
        return 0;
    }

    uint16_t packet_size = (uint16_t)(((uint16_t)pBuffer[1] << 8) | pBuffer[0]);
    packet_size &= (uint16_t)~0x8000U;

    if ((packet_size < 4U) || (packet_size == 0x7FFFU) || (packet_size > len))
    {
        HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
        return 0;
    }

    if (packet_size > 4U)
    {
        uint16_t rem = (uint16_t)(packet_size - 4U);
        memset(pBuffer + 4U, 0, rem);
        if (HAL_SPI_Receive(s_hspi, pBuffer + 4U, rem, 100U) != HAL_OK)
        {
            HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
            return 0;
        }
    }

    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);
    *t_us = ts_us;
    return (int)packet_size;
}

static int bno_hal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len)
{
    (void)self;

    if ((pBuffer == NULL) || (len == 0U) || (len > SH2_HAL_MAX_TRANSFER_OUT) ||
        (s_hspi == NULL) || (s_htim == NULL))
    {
        return SH2_ERR_BAD_PARAM;
    }

    /* Let shtp_service() drain any stashed MISO packet before starting another write */
    if (s_rx_stash_len > 0U)
    {
        return 0;
    }

    HAL_GPIO_WritePin(BNO_WK_GPIO_Port, BNO_WK_Pin, GPIO_PIN_RESET);

    if (!bno_wait_intn(50U))
    {
        HAL_GPIO_WritePin(BNO_WK_GPIO_Port, BNO_WK_Pin, GPIO_PIN_SET);
        return SH2_ERR_IO;
    }

    uint32_t ts_us;
    __disable_irq();
    ts_us = (s_intn_flag != 0U) ? s_intn_ts_us : __HAL_TIM_GET_COUNTER(s_htim);
    s_intn_flag = 0U;
    __enable_irq();

    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_RESET);
    /* De-assert WK while CS is active LOW so CS rising edge does not re-trigger wake */
    HAL_GPIO_WritePin(BNO_WK_GPIO_Port, BNO_WK_Pin, GPIO_PIN_SET);

    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(s_hspi, pBuffer, s_rx_stash, (uint16_t)len, 100U);

    if ((st == HAL_OK) && (len >= 4U))
    {
        uint16_t rx_len = (uint16_t)(((uint16_t)s_rx_stash[1] << 8) | s_rx_stash[0]);
        rx_len &= (uint16_t)~0x8000U;

        if ((rx_len >= 4U) && (rx_len != 0x7FFFU) && (rx_len <= SH2_HAL_MAX_TRANSFER_IN))
        {
            HAL_StatusTypeDef rx_st = HAL_OK;
            if (rx_len > len)
            {
                uint16_t rem = (uint16_t)(rx_len - len);
                memset(s_rx_stash + len, 0, rem);
                rx_st = HAL_SPI_Receive(s_hspi, s_rx_stash + len, rem, 100U);
            }
            if (rx_st == HAL_OK)
            {
                s_rx_stash_len = rx_len;
                s_rx_stash_ts = ts_us;
            }
        }
    }

    HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET);

    return (st == HAL_OK) ? (int)len : SH2_ERR_IO;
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
        s_reset_occurred = 1U;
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
                bno.data_valid  = 1U;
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
        bno.ready_mask  = 0U;
        bno.frame_ready = 1U;
        bno.frame_count++;
    }
}

static int BNO085_EnableReports(void)
{
    sh2_SensorConfig_t cfg;
    int status;

    /* Enable dynamic calibration for Accel + Gyro only (magnetometer disabled) */
    status = sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_GYRO);
    if (status != SH2_OK)
    {
        return status;
    }

    memset(&cfg, 0, sizeof(cfg));
    cfg.reportInterval_us = IMU_REPORT_US;

    status = sh2_setSensorConfig(SH2_LINEAR_ACCELERATION, &cfg);
    if (status != SH2_OK)
    {
        return status;
    }

    status = sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &cfg);
    if (status != SH2_OK)
    {
        return status;
    }

    return sh2_setSensorConfig(SH2_GAME_ROTATION_VECTOR, &cfg);
}

int BNO085_Init(SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim)
{
    if ((hspi == NULL) || (htim == NULL))
    {
        return SH2_ERR_BAD_PARAM;
    }

    s_hspi = hspi;
    s_htim = htim;
    memset((void *)&bno, 0, sizeof(bno));

    if (HAL_TIM_Base_Start(s_htim) != HAL_OK)
    {
        return SH2_ERR;
    }

    bno.last_error = sh2_open(&bno_hal, bno_event_cb, NULL);
    if (bno.last_error != SH2_OK)
    {
        return bno.last_error;
    }

    sh2_setSensorCallback(bno_sensor_cb, NULL);

    bno.last_error = BNO085_EnableReports();
    if (bno.last_error != SH2_OK)
    {
        return bno.last_error;
    }

    bno.initialized = 1U;
    return SH2_OK;
}

void BNO085_Process(void)
{
    if (s_reset_occurred != 0U)
    {
        s_reset_occurred = 0U;
        bno.ready_mask   = 0U;
        bno.frame_ready  = 0U;
        bno.data_valid   = 0U;
        bno.reset_count++;
        bno.last_error = BNO085_EnableReports();
    }

    sh2_service();
}

void BNO085_OnIntnExti(void)
{
    if (s_htim != NULL)
    {
        s_intn_ts_us = __HAL_TIM_GET_COUNTER(s_htim);
    }
    s_intn_flag = 1U;
}
