/**
  ******************************************************************************
  * @file    calib.h
  * @brief   摇杆标定参数管理：默认值、Flash 掉电保存、恢复出厂、原始值 -> 百分比映射
  *
  * 标定模型（每轴三个基准点）：
  *   min  摇杆推到负方向到底时的 ADC 原始值
  *   mid  松手静止时的 ADC 原始值（中位）
  *   max  摇杆推到正方向到底时的 ADC 原始值
  * 映射公式见 calib.c，输出范围 -1000 ~ +1000（单位 0.1%），死区内归零。
  *
  * 参数存在 Flash 最后一页（0x0800FC00，1KB），带魔数 + CRC 校验，
  * 上电读不到有效数据时自动使用默认值，保证设备永远能开机工作。
  ******************************************************************************
  */

#ifndef __CALIB_H__
#define __CALIB_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ---------------- 默认值（未标定时的出厂参数） ---------------- */
#define CALIB_DEFAULT_MIN       0U      /* 12 位 ADC 满量程下限 */
#define CALIB_DEFAULT_MID       2048U   /* 中位（3.3V/2） */
#define CALIB_DEFAULT_MAX       4095U   /* 满量程上限 */
#define CALIB_DEFAULT_DEADZONE  30U     /* 死区，单位 0.1%，30 = 3% */

/* min/mid、mid/max 之间必须留的最小间距，防止标定成一条直线导致除零 */
#define CALIB_MIN_GAP           50U

/* 返回码：数值与协议状态码保持一致，便于直接填进应答帧 */
#define CALIB_OK                0x00U
#define CALIB_ERR_PARAM         0x03U   /* 参数越界 */
#define CALIB_ERR_FLASH         0x08U   /* Flash 写入/校验失败 */

/* 标定参数 */
typedef struct {
	uint16_t xMin;
	uint16_t xMid;
	uint16_t xMax;
	uint16_t yMin;
	uint16_t yMid;
	uint16_t yMax;
	uint8_t  deadzone;      /* 单位 0.1%，30 = 3% */
} calib_params_t;

/* 上电初始化：从 Flash 读取，读不到有效数据则用默认值 */
void Calib_Init(void);

/* 取当前生效的标定参数（只读） */
const calib_params_t *Calib_Get(void);

/* 当前参数是否来自 Flash 中的有效标定数据（false = 用的是默认值） */
bool Calib_IsValid(void);

/* 把 p 填成出厂默认值（不落 Flash） */
void Calib_SetDefaults(calib_params_t *p);

/* 写入标定参数：先校验区间，再存 Flash。返回 CALIB_xxx */
uint8_t Calib_Set(const calib_params_t *p);

/* 恢复出厂设置：把默认参数写进 Flash 并立即生效。返回 CALIB_xxx */
uint8_t Calib_ResetToDefault(void);

/* 原始 ADC 值 -> -1000~+1000（0.1%），已含限幅与死区 */
int16_t Calib_MapX(uint16_t raw);
int16_t Calib_MapY(uint16_t raw);

#endif /* __CALIB_H__ */
