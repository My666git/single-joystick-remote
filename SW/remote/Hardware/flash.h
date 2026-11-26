/**
  ******************************************************************************
  * @file    flash.h
  * @brief   STM32F103 内部 Flash 读写驱动：按页擦除 / 半字编程 / 读取
  *
  * 只提供最基础的 Flash 操作，具体存什么数据、怎么校验（魔数 / CRC）
  * 由上层模块（如 Protocol/calib.c）决定。
  ******************************************************************************
  */

#ifndef __FLASH_H__
#define __FLASH_H__

#include "main.h"
#include <stdint.h>

/* STM32F103C8T6：64KB Flash，1KB 一页 */
/* 注意不要叫 FLASH_PAGE_SIZE，HAL 头文件里已经定义了同名宏 */
#define FLASH_DRV_PAGE_SIZE   1024U
#define FLASH_BASE_ADDR       0x08000000U
#define FLASH_TOTAL_SIZE      (64U * 1024U)

/* 最后一页起始地址：0x0800FC00，用来放掉电保存参数 */
#define FLASH_LAST_PAGE_ADDR  (FLASH_BASE_ADDR + FLASH_TOTAL_SIZE - FLASH_DRV_PAGE_SIZE)

/* 返回码 */
typedef enum {
	FLASH_OK = 0,
	FLASH_ERR_PARAM,     /* 地址不对齐 / 超出范围 */
	FLASH_ERR_ERASE,     /* 擦除失败 */
	FLASH_ERR_PROGRAM    /* 编程或读回校验失败 */
} flash_status_t;

/* 擦除一页：pageAddr 必须按页对齐 */
flash_status_t Flash_ErasePage(uint32_t pageAddr);

/* 从 addr 起写入 len 字节：addr 必须半字对齐；len 为奇数时末字节补 0xFF */
flash_status_t Flash_Write(uint32_t addr, const void *data, uint16_t len);

/* 从 addr 起读取 len 字节到 data */
void Flash_Read(uint32_t addr, void *data, uint16_t len);

#endif /* __FLASH_H__ */
