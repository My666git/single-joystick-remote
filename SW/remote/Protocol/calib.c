/**
  ******************************************************************************
  * @file    calib.c
  * @brief   摇杆标定参数的默认值、Flash 掉电保存、恢复出厂、原始值映射
  *
  * Flash 存储位置：STM32F103C8T6 共 64KB，最后一页 0x0800FC00~0x0800FFFF（1KB）。
  * 本工程代码约 20KB，不会占用该页；如果以后程序变大，务必确认链接脚本里
  * FLASH 长度已避开这一页，否则写标定参数会擦掉代码。
  ******************************************************************************
  */

#include "calib.h"
#include "flash.h"
#include "mb_crc16.h"
#include <string.h>

#define CALIB_FLASH_ADDR     FLASH_LAST_PAGE_ADDR   /* 最后 1KB 页 */
#define CALIB_MAGIC          0x43414C31U   /* "CAL1" */
#define CALIB_VERSION        0x0001U
#define CALIB_CRC_LEN        20U           /* magic+version+6*2+deadzone = 20 字节 */

/* Flash 中的存储布局（22 字节，按半字编程） */
typedef struct {
	uint32_t magic;
	uint16_t version;
	uint16_t xMin;
	uint16_t xMid;
	uint16_t xMax;
	uint16_t yMin;
	uint16_t yMid;
	uint16_t yMax;
	uint16_t deadzone;
	uint16_t crc;
} calib_store_t;

static calib_params_t s_params;
static bool s_valid = false;

/* ===================== 内部工具 ===================== */

static void store_from_params(calib_store_t *st, const calib_params_t *p)
{
	memset(st, 0, sizeof(*st));
	st->magic    = CALIB_MAGIC;
	st->version  = CALIB_VERSION;
	st->xMin     = p->xMin;
	st->xMid     = p->xMid;
	st->xMax     = p->xMax;
	st->yMin     = p->yMin;
	st->yMid     = p->yMid;
	st->yMax     = p->yMax;
	st->deadzone = p->deadzone;
	st->crc      = usMBCRC16((unsigned char *)st, CALIB_CRC_LEN);
}

static void params_from_store(const calib_store_t *st, calib_params_t *p)
{
	p->xMin     = st->xMin;
	p->xMid     = st->xMid;
	p->xMax     = st->xMax;
	p->yMin     = st->yMin;
	p->yMid     = st->yMid;
	p->yMax     = st->yMax;
	p->deadzone = (uint8_t)st->deadzone;
}

/* 校验区间是否合理：min + gap < mid < max - gap */
static bool params_in_range(const calib_params_t *p)
{
	if (p->deadzone > 100U) {
		return false;
	}
	if ((uint32_t)p->xMid <= (uint32_t)p->xMin + CALIB_MIN_GAP) {
		return false;
	}
	if ((uint32_t)p->xMax <= (uint32_t)p->xMid + CALIB_MIN_GAP) {
		return false;
	}
	if ((uint32_t)p->yMid <= (uint32_t)p->yMin + CALIB_MIN_GAP) {
		return false;
	}
	if ((uint32_t)p->yMax <= (uint32_t)p->yMid + CALIB_MIN_GAP) {
		return false;
	}
	if (p->xMax > 4095U || p->yMax > 4095U) {
		return false;
	}
	return true;
}

/* 擦除 + 按半字写入 + 读回校验（底层 Flash 操作见 Driver/flash.c） */
static uint8_t store_write(const calib_params_t *p)
{
	calib_store_t st;
	calib_store_t verify;
	flash_status_t fs;

	store_from_params(&st, p);

	fs = Flash_ErasePage(CALIB_FLASH_ADDR);
	if (fs == FLASH_OK) {
		fs = Flash_Write(CALIB_FLASH_ADDR, &st, (uint16_t)sizeof(st));
	}

	/* 读回校验：只有魔数、版本、CRC 都对上才算写成功 */
	if (fs == FLASH_OK) {
		Flash_Read(CALIB_FLASH_ADDR, &verify, (uint16_t)sizeof(verify));
		if (verify.magic != CALIB_MAGIC || verify.version != CALIB_VERSION ||
		    verify.crc != usMBCRC16((unsigned char *)&verify, CALIB_CRC_LEN)) {
			fs = FLASH_ERR_PROGRAM;
		}
	}

	return (fs == FLASH_OK) ? CALIB_OK : CALIB_ERR_FLASH;
}

/* 单轴映射：raw -> -1000~+1000，含限幅与死区 */
static int16_t map_axis(uint16_t raw, uint16_t min, uint16_t mid, uint16_t max,
                        uint8_t deadzone)
{
	int32_t out;

	if ((uint32_t)mid <= (uint32_t)min + CALIB_MIN_GAP ||
	    (uint32_t)max <= (uint32_t)mid + CALIB_MIN_GAP) {
		return 0;   /* 参数不可用，输出中位，避免乱跳 */
	}

	if (raw >= mid) {
		out = ((int32_t)raw - (int32_t)mid) * 1000L / ((int32_t)max - (int32_t)mid);
	} else {
		out = -(((int32_t)mid - (int32_t)raw) * 1000L / ((int32_t)mid - (int32_t)min));
	}

	if (out > 1000L) {
		out = 1000L;
	} else if (out < -1000L) {
		out = -1000L;
	}

	/* 死区内归零：电位器回中精度有限，抖动直接吃掉 */
	if (out < (int32_t)deadzone && out > -(int32_t)deadzone) {
		out = 0L;
	}

	return (int16_t)out;
}

/* ===================== 对外接口 ===================== */

void Calib_SetDefaults(calib_params_t *p)
{
	p->xMin     = CALIB_DEFAULT_MIN;
	p->xMid     = CALIB_DEFAULT_MID;
	p->xMax     = CALIB_DEFAULT_MAX;
	p->yMin     = CALIB_DEFAULT_MIN;
	p->yMid     = CALIB_DEFAULT_MID;
	p->yMax     = CALIB_DEFAULT_MAX;
	p->deadzone = CALIB_DEFAULT_DEADZONE;
}

void Calib_Init(void)
{
	calib_store_t st;

	Flash_Read(CALIB_FLASH_ADDR, &st, (uint16_t)sizeof(st));

	if (st.magic == CALIB_MAGIC && st.version == CALIB_VERSION &&
	    st.crc == usMBCRC16((unsigned char *)&st, CALIB_CRC_LEN)) {
		params_from_store(&st, &s_params);
		s_valid = true;
	} else {
		Calib_SetDefaults(&s_params);
		s_valid = false;
	}
}

const calib_params_t *Calib_Get(void)
{
	return &s_params;
}

bool Calib_IsValid(void)
{
	return s_valid;
}

uint8_t Calib_Set(const calib_params_t *p)
{
	uint8_t ret;

	if (!params_in_range(p)) {
		return CALIB_ERR_PARAM;
	}

	ret = store_write(p);
	if (ret == CALIB_OK) {
		s_params = *p;
		s_valid  = true;
	}
	return ret;
}

uint8_t Calib_ResetToDefault(void)
{
	calib_params_t def;

	Calib_SetDefaults(&def);

	/* 出厂值本身就是合法值，仍走完整校验，保持行为一致 */
	return Calib_Set(&def);
}

int16_t Calib_MapX(uint16_t raw)
{
	return map_axis(raw, s_params.xMin, s_params.xMid, s_params.xMax, s_params.deadzone);
}

int16_t Calib_MapY(uint16_t raw)
{
	return map_axis(raw, s_params.yMin, s_params.yMid, s_params.yMax, s_params.deadzone);
}
