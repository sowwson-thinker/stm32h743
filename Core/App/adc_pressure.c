#include "adc_pressure.h"
#include "adc.h"
#include "tim.h"
#include "main.h"
#include "stm32h7xx_hal_rcc.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#define ADC_DMA_LEN   2
#define ADC_BUF_STORAGE_LEN 16
#define MEDIAN_WIN    3
#define PRESSURE_SAMPLE_RATE_HZ 4000U

/* ---- ????(????,?????,§5 ????)---- */
#define CAL_RAW_ZERO   0       /* ??? ADC ??? */
#define CAL_RAW_SPAN   3300    /* ????????? */
#define CAL_FORCE_SPAN 1000    /* ????? 1000 mN(???????) */

/* ---- ??????(????)---- */
#define CONTACT_FORCE_mN   20    /* 0.02 N */
#define CONTACT_RELEASE_mN 10
#define CONTACT_SLOPE      50    /* 0.05 N/ms = 50 mN/ms */

volatile PressureData_t g_pressure;

extern osThreadId_t PressureControlHandle;

__attribute__((section(".ARM.__at_0x38000000"), aligned(32)))
static uint16_t s_adcBuf[ADC_BUF_STORAGE_LEN];

static int32_t s_prevForce;   /* ???????,???? */
static uint16_t s_medianSamples[MEDIAN_WIN];
static uint8_t s_medianNext;
static uint8_t s_medianCount;
static uint8_t s_havePrevForce;
static uint8_t s_contactLatched;
static volatile uint8_t s_zeroCalibRequested;
static volatile uint8_t s_zeroCalibStorePending;
static uint32_t s_zeroCalibSum;
static uint32_t s_zeroCalibCount;

#define PRESS_CALIB_MAGIC   0x43414C01UL
#define PRESS_CALIB_VERSION 0x0001U
#define PRESS_CALIB_BASE    (0x38800000UL)
#define PRESS_CALIB_SLOT_A  ((PressureCalibParams_t *)PRESS_CALIB_BASE)
#define PRESS_CALIB_SLOT_B  ((PressureCalibParams_t *)(PRESS_CALIB_BASE + 32U))
#define PRESS_CALIB_ZERO_TOL 5
#define PRESS_CALIB_ZERO_STEP 5

typedef struct {
    uint32_t magic;
    uint16_t seq;
    uint16_t version;
    int32_t  zeroRaw;
    int32_t  scaleQ16;
    int32_t  offset_mN;
    uint32_t valid;
    uint8_t  reserved[4];
    uint32_t crc;
} PressureCalibParams_t;

static PressureCalibParams_t s_calib;

static uint32_t pressure_crc32(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;

    if (data == NULL) {
        return 0U;
    }
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint32_t)p[i];
        for (uint32_t bit = 0U; bit < 8U; bit++) {
            crc = (crc & 1U) ? (crc >> 1U) ^ 0xEDB88320UL : (crc >> 1U);
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

static void pressure_calib_finalize(PressureCalibParams_t *params)
{
    params->magic = PRESS_CALIB_MAGIC;
    params->version = PRESS_CALIB_VERSION;
    params->valid = 1U;
    params->crc = pressure_crc32(params, offsetof(PressureCalibParams_t, crc));
}

static bool pressure_calib_valid(const PressureCalibParams_t *params)
{
    if (params == NULL ||
        params->magic != PRESS_CALIB_MAGIC ||
        params->version != PRESS_CALIB_VERSION ||
        params->valid != 1U ||
        params->crc != pressure_crc32(params, offsetof(PressureCalibParams_t, crc))) {
        return false;
    }
    if (params->zeroRaw < 0 || params->zeroRaw > 4095 ||
        params->scaleQ16 <= 0 || params->scaleQ16 > 65536 ||
        params->offset_mN < -1000000 || params->offset_mN > 1000000) {
        return false;
    }
    return true;
}

static bool pressure_seq_newer(uint16_t a, uint16_t b)
{
    return (uint16_t)(a - b) < 32768U;
}

static void pressure_calib_store(void)
{
    const PressureCalibParams_t *slotA = PRESS_CALIB_SLOT_A;
    const PressureCalibParams_t *slotB = PRESS_CALIB_SLOT_B;
    bool validA = pressure_calib_valid(slotA);
    bool validB = pressure_calib_valid(slotB);

    s_calib.seq = (uint16_t)(s_calib.seq + 1U);
    pressure_calib_finalize(&s_calib);

    if (validA && validB) {
        PressureCalibParams_t *target =
            pressure_seq_newer(slotA->seq, slotB->seq) ? PRESS_CALIB_SLOT_B : PRESS_CALIB_SLOT_A;
        *target = s_calib;
    } else if (validA) {
        *PRESS_CALIB_SLOT_B = s_calib;
    } else {
        *PRESS_CALIB_SLOT_A = s_calib;
    }
    //SCB_CleanDCache_by_Addr((uint32_t *)PRESS_CALIB_BASE, 64U);
}

static void pressure_calib_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_BKPRAMEN;
    HAL_PWR_EnableBkUpAccess();
    (void)HAL_PWREx_EnableBkUpReg();

    const PressureCalibParams_t *slotA = PRESS_CALIB_SLOT_A;
    const PressureCalibParams_t *slotB = PRESS_CALIB_SLOT_B;
    bool validA = pressure_calib_valid(slotA);
    bool validB = pressure_calib_valid(slotB);

    if (validA && validB) {
        s_calib = pressure_seq_newer(slotA->seq, slotB->seq) ? *slotA : *slotB;
    } else if (validA) {
        s_calib = *slotA;
    } else if (validB) {
        s_calib = *slotB;
    } else {
        memset(&s_calib, 0, sizeof(s_calib));
        s_calib.zeroRaw = CAL_RAW_ZERO;
        s_calib.scaleQ16 = (int32_t)((uint64_t)CAL_FORCE_SPAN * 65536U / CAL_RAW_SPAN);
        s_calib.offset_mN = 0;
        s_calib.seq = 0U;
        pressure_calib_finalize(&s_calib);
        pressure_calib_store();
    }
}

static uint16_t median_window(const uint16_t *p)
{
    uint16_t a[MEDIAN_WIN];
    memcpy(a, p, sizeof(a));
    for (int i = 0; i < MEDIAN_WIN-1; i++)
        for (int j = i+1; j < MEDIAN_WIN; j++)
            if (a[j] < a[i]) { uint16_t t=a[i]; a[i]=a[j]; a[j]=t; }
    return a[MEDIAN_WIN/2];
}

static void process_sample(uint16_t raw)
{
    uint16_t med;

    s_medianSamples[s_medianNext] = raw;
    s_medianNext = (uint8_t)((s_medianNext + 1U) % MEDIAN_WIN);
    if (s_medianCount < MEDIAN_WIN) {
        s_medianCount++;
    }

    if (s_medianCount == MEDIAN_WIN) {
        med = median_window(s_medianSamples);
    } else {
        med = raw;
    }

    if (s_zeroCalibRequested) {
        s_zeroCalibSum += med;
        s_zeroCalibCount++;
        if (s_zeroCalibCount >= 64U) {
            s_calib.zeroRaw = (int32_t)(s_zeroCalibSum / s_zeroCalibCount);
            s_zeroCalibSum = 0U;
            s_zeroCalibCount = 0U;
            s_zeroCalibRequested = 0U;
            s_zeroCalibStorePending = 1U;
        }
    }

    int64_t force = ((int64_t)med - s_calib.zeroRaw) *
                    s_calib.scaleQ16 / 65536LL + s_calib.offset_mN;
    if (force < 0) force = 0;
    if (force > INT32_MAX) force = INT32_MAX;

    int64_t slope64 = s_havePrevForce ?
                      ((int64_t)(int32_t)force - s_prevForce) *
                      (PRESSURE_SAMPLE_RATE_HZ / 1000U) : 0;
    if (slope64 > INT32_MAX) slope64 = INT32_MAX;
    if (slope64 < INT32_MIN) slope64 = INT32_MIN;
    int32_t slope = (int32_t)slope64;
    s_prevForce = (int32_t)force;
    s_havePrevForce = 1U;

    uint16_t flags = g_pressure.u16Flags & ~(PRESS_FLAG_CONTACT);
    if (!s_contactLatched) {
        if (force > CONTACT_FORCE_mN && slope > CONTACT_SLOPE) {
            s_contactLatched = 1U;
        }
    } else if (force < CONTACT_RELEASE_mN) {
        s_contactLatched = 0U;
    }

    if (s_contactLatched) {
        flags |= PRESS_FLAG_CONTACT;
    }

    if (med < 10 || med > 4085) flags |= PRESS_FLAG_SENSORFLT;
    else                                  flags &= ~PRESS_FLAG_SENSORFLT;

    g_pressure.i32Pressure_mN = (int32_t)force;
    g_pressure.i32Slope_mN_ms = slope;
    g_pressure.u16Flags       = flags;
    g_pressure.i16CorrUm      = 0;
}

/* ---------- DMA ??:????(ISR ???)---------- */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC3) {
        BaseType_t higherPriorityTaskWoken = pdFALSE;
        //SCB_InvalidateDCache_by_Addr((uint32_t *)s_adcBuf, 32U);
        process_sample(s_adcBuf[0]);
        if (s_zeroCalibStorePending && PressureControlHandle)
            vTaskNotifyGiveFromISR(PressureControlHandle, &higherPriorityTaskWoken);
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
    }
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC3) {
        BaseType_t higherPriorityTaskWoken = pdFALSE;
        //SCB_InvalidateDCache_by_Addr((uint32_t *)s_adcBuf, 32U);
        process_sample(s_adcBuf[1]);
        if (s_zeroCalibStorePending && PressureControlHandle)
            vTaskNotifyGiveFromISR(PressureControlHandle, &higherPriorityTaskWoken);
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
    }
}

void Pressure_Init(void)
{
    HAL_StatusTypeDef st;

    printf("[P1] calib_init...\r\n");
    pressure_calib_init();

    printf("[P2] adc stop...\r\n");
    st = HAL_ADC_Stop(&hadc3);
    printf("[P2] stop st=%d\r\n", (int)st);

    printf("[P3] calib start...\r\n");
    st = HAL_ADCEx_Calibration_Start(&hadc3,
                                     ADC_CALIB_OFFSET_LINEARITY,
                                     ADC_SINGLE_ENDED);
    printf("[P3] calib st=%d\r\n", (int)st);

        printf("[P4a] cache maint...\r\n");
    //SCB_CleanInvalidateDCache_by_Addr((uint32_t *)s_adcBuf, 32U);
    printf("[P4b] buf=0x%08lX dma_hdl=%p\r\n",
           (uint32_t)s_adcBuf, (void *)hadc3.DMA_Handle);
    st = HAL_ADC_Start_DMA(&hadc3, (uint32_t *)s_adcBuf, ADC_DMA_LEN);
    printf("[P4c] dma st=%d\r\n", (int)st);

    printf("[P5] tim3 start...\r\n");
    htim3.Init.Period = 249U;
    __HAL_TIM_SET_AUTORELOAD(&htim3, htim3.Init.Period);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    st = HAL_TIM_Base_Start(&htim3);
    printf("[P5] tim st=%d\r\n", (int)st);

    printf("[P6] Pressure_Init OK\r\n");
}

void Pressure_TaskEntry(void)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (s_zeroCalibStorePending) {
            taskENTER_CRITICAL();
            pressure_calib_store();
            s_zeroCalibStorePending = 0U;
            taskEXIT_CRITICAL();
        }
    }
}

void Pressure_StartZeroCalibration(void)
{
    taskENTER_CRITICAL();
    s_zeroCalibSum = 0U;
    s_zeroCalibCount = 0U;
    s_zeroCalibRequested = 1U;
    taskEXIT_CRITICAL();
}

void Pressure_TrackZero(int32_t rawIdle)
{
    if (!s_calib.valid || rawIdle < 0 || rawIdle > 4095) {
        return;
    }

    int32_t drift = rawIdle - s_calib.zeroRaw;
    if (drift <= PRESS_CALIB_ZERO_TOL && drift >= -PRESS_CALIB_ZERO_TOL) {
        return;
    }
    if (drift > PRESS_CALIB_ZERO_STEP) {
        drift = PRESS_CALIB_ZERO_STEP;
    } else if (drift < -PRESS_CALIB_ZERO_STEP) {
        drift = -PRESS_CALIB_ZERO_STEP;
    }

    taskENTER_CRITICAL();
    s_calib.zeroRaw += drift;
    pressure_calib_store();
    taskEXIT_CRITICAL();
}

bool Pressure_SetCalibration(int32_t zeroRaw, int32_t scaleQ16, int32_t offset_mN)
{
    if (zeroRaw < 0 || zeroRaw > 4095 ||
        scaleQ16 <= 0 || scaleQ16 > 65536 ||
        offset_mN < -1000000 || offset_mN > 1000000) {
        return false;
    }

    taskENTER_CRITICAL();
    s_calib.zeroRaw = zeroRaw;
    s_calib.scaleQ16 = scaleQ16;
    s_calib.offset_mN = offset_mN;
    pressure_calib_store();
    taskEXIT_CRITICAL();
    return true;
}
