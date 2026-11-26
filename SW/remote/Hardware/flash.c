/**
  ******************************************************************************
  * @file    flash.c
  * @brief   STM32F103 内部 Flash 读写驱动
  *
  * 注意：擦除一页约 20ms，期间 CPU 会停住，不要把这里的调用放在中断里。
  ******************************************************************************
  */

#include "flash.h"

#include <stdbool.h>
#include <string.h>

/* 检查 addr ~ addr+len 是否完整落在本芯片的 Flash 范围内 */
static bool flash_range_valid(uint32_t addr, uint32_t len)
{
	if (addr < FLASH_BASE_ADDR) {
		return false;
	}
	if (len > FLASH_TOTAL_SIZE) {
		return false;
	}
	return ((addr - FLASH_BASE_ADDR) <= (FLASH_TOTAL_SIZE - len));
}

flash_status_t Flash_ErasePage(uint32_t pageAddr)
{
	FLASH_EraseInitTypeDef erase = {0};
	uint32_t pageError = 0U;
	flash_status_t ret = FLASH_OK;

	if ((pageAddr % FLASH_DRV_PAGE_SIZE) != 0U ||
	    !flash_range_valid(pageAddr, FLASH_DRV_PAGE_SIZE)) {
		return FLASH_ERR_PARAM;
	}

	HAL_FLASH_Unlock();

	erase.TypeErase   = FLASH_TYPEERASE_PAGES;
	erase.Banks       = FLASH_BANK_1;
	erase.PageAddress = pageAddr;
	erase.NbPages     = 1U;
	if (HAL_FLASHEx_Erase(&erase, &pageError) != HAL_OK) {
		ret = FLASH_ERR_ERASE;
	}

	HAL_FLASH_Lock();
	return ret;
}

flash_status_t Flash_Write(uint32_t addr, const void *data, uint16_t len)
{
	const uint8_t *src = (const uint8_t *)data;
	flash_status_t ret = FLASH_OK;
	uint16_t i;

	if (len == 0U) {
		return FLASH_OK;
	}
	if (data == NULL || (addr % 2U) != 0U || !flash_range_valid(addr, len)) {
		return FLASH_ERR_PARAM;
	}

	HAL_FLASH_Unlock();

	for (i = 0U; i < len; i += 2U) {
		uint16_t half = (uint16_t)src[i];

		if ((uint16_t)(i + 1U) < len) {
			half |= (uint16_t)((uint16_t)src[i + 1U] << 8);
		} else {
			half |= 0xFF00U;    /* 奇数长度：末字节补 0xFF，保持擦除态 */
		}

		if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
		                      addr + i, (uint32_t)half) != HAL_OK) {
			ret = FLASH_ERR_PROGRAM;
			break;
		}
	}

	HAL_FLASH_Lock();
	return ret;
}

void Flash_Read(uint32_t addr, void *data, uint16_t len)
{
	if (data == NULL || len == 0U || !flash_range_valid(addr, len)) {
		return;
	}
	memcpy(data, (const void *)addr, len);
}
