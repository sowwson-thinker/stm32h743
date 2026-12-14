#ifndef ADC_PRESSURE_H
#define ADC_PRESSURE_H
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    /* ---- ???????(PressureControlTask ?,ECAT ???)---- */
    int32_t  i32Pressure_mN;   /* ?????,?? 0.001 N ? ???? 0x2001 */
    int16_t  i16CorrUm;        /* ????? ?x,?? �m ? ???? 0x2002(???? 0) */
    uint16_t u16Flags;         /* bit0 ???? bit1 ?? bit2 ????? ? 0x2003 */
    int32_t  i32Slope_mN_ms;   /* ??????,??? */

    /* ---- ??? 0x1610 ??(EcatServiceTask ?,????)---- */
    int16_t  i16TargetForce_mN; /* ????? mN ? ???? 0x2010 */
    uint16_t u16CtrlFlags;      /* bit0 ?????? ? ???? 0x2011 */
} PressureData_t;

extern volatile PressureData_t g_pressure;

void Pressure_Init(void);       /* ?? ADC+DMA,? MX ???????? */
void Pressure_TaskEntry(void);  /* ????,app_task_pressure.c ????? */

/* 零点校准：采集约 64 个有效中值后自动更新并保存零点 */
void Pressure_StartZeroCalibration(void);

/* 运行时零点跟踪：只应在吸嘴空载窗口调用 */
void Pressure_TrackZero(int32_t rawIdle);

/*
 * 设置现场标定参数：
 * zeroRaw 为零点 ADC count，scaleQ16 为 N/count 的 Q16 定标值，
 * offset_mN 为线性拟合偏置，单位 mN。
 * 例如 1000 count 对应 0.5 N：scaleQ16 = 0.0005 * 65536 = 32.
 */
bool Pressure_SetCalibration(int32_t zeroRaw, int32_t scaleQ16, int32_t offset_mN);

/* flags ??? */
#define PRESS_FLAG_CONTACT   0x0001
#define PRESS_FLAG_ESTOP     0x0002
#define PRESS_FLAG_SENSORFLT 0x0004

#endif