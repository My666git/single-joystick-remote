/**
  ******************************************************************************
  * @file    lora.c
  * @brief   E290-400R20D 模块地址（ID）自动同步实现
  *
  * 一次切换的完整时序（全部阻塞在调用者上下文，约 0.4~0.6 s）：
  *
  *   USART1 115200 ──AT+MODE=2──> 模块进配置模式，模块串口随即变 9600
  *   USART1  9600  ──AT+ADDR=?───> 读回当前地址（顺便确认真的进了配置模式）
  *                  AT+ADDR=id ──> 只在地址不一致时写，写完再读一次校验
  *                  AT+MODE=0 ──> 回传输模式，模块串口恢复 115200
  *   USART1 115200 ──> 协议帧恢复收发
  *
  * 期间无线是停的（配置模式不发不收），所以会丢 3~5 个控制帧，
  * 远小于 AGV 侧 500 ms 的失联判定（协议文档 7.3 节），属于可接受行为。
  *
  * 注意：RS485 自动收发模块会把本机发出的字节原样回显给 MCU，
  *      所以解析回显时用"最后出现的 AT+ADDR=<数字>"，回显的 AT+ADDR=? 会被跳过。
  ******************************************************************************
  */

#include "lora.h"

#include "command.h"
#include "key.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

/* ===================== 时序参数 ===================== */
#define LORA_RSP_SIZE        64U     /* 指令应答缓冲 */
#define LORA_BOOT_WAIT_MS   200U     /* 上电等模块自检（AUX 拉低期间不收指令） */
#define LORA_TMO_ENTER_MS    80U     /* 等 AT+MODE=2 的应答 */
#define LORA_TMO_QUERY_MS   120U     /* 等 AT+ADDR=? 的应答 */
#define LORA_TMO_WRITE_MS   120U     /* 等 AT+ADDR=id 的应答 */
#define LORA_TMO_EXIT_MS     80U     /* 等 AT+MODE=0 的应答 */

/* ===================== 状态 ===================== */
static uint8_t  s_id     = 0xFFU;        /* 模块内已确认的地址，0xFF = 未知 */
static bool     s_ok     = false;        /* 最近一次操作是否成功 */
static uint32_t s_baudWork = LORA_BAUD_WORK;

/* ===================== 串口小工具 ===================== */
/* 改 USART1 波特率：直接改 BRR，不重跑 MspInit，DMA 和引脚都不受影响 */
static void Lora_SetBaud(uint32_t baud)
{
	if (huart1.Init.BaudRate == baud) {
		return;
	}
	__HAL_UART_DISABLE(&huart1);
	huart1.Init.BaudRate = baud;
	huart1.Instance->BRR = UART_BRR_SAMPLING16(HAL_RCC_GetPCLK2Freq(), baud);
	__HAL_UART_ENABLE(&huart1);
}

/* 清空接收：丢掉残留字节 + 清溢出标志，避免上一条指令的回显混进下一条 */
static void Lora_FlushRx(void)
{
	uint16_t guard = 0U;

	while ((__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET) && (guard < 300U)) {
		(void)huart1.Instance->DR;
		guard++;
	}
	__HAL_UART_CLEAR_OREFLAG(&huart1);
}

/* 发一条 ASCII 指令（含 \r\n） */
static void Lora_SendStr(const char *s)
{
	(void)HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 60U);
}

/* 在 tmoMs 时间窗内尽可能多地收字节（配 4 ms 单字节超时轮询） */
static uint16_t Lora_Read(char *out, uint16_t max, uint32_t tmoMs)
{
	uint16_t n = 0U;
	uint32_t t0 = HAL_GetTick();
	uint8_t  b;

	if (max < 2U) {
		return 0U;
	}
	out[0] = '\0';

	while (((HAL_GetTick() - t0) < tmoMs) && (n < (uint16_t)(max - 1U))) {
		if (HAL_UART_Receive(&huart1, &b, 1U, 4U) != HAL_OK) {
			continue;                       /* 4 ms 没新字节，继续等到窗口结束 */
		}
		out[n] = (char)b;
		n++;
		out[n] = '\0';
	}
	return n;
}

/* 从应答里解析地址：找 "AT+ADDR=" 后面紧跟十进制数字的那段，取最后一个
   （本机回显的 "AT+ADDR=?" 以 '?' 结尾，会被跳过） */
static bool Lora_ParseAddr(const char *s, uint16_t *addr)
{
	const char *p = s;
	bool found = false;
	uint32_t v;

	while ((p = strstr(p, "AT+ADDR=")) != NULL) {
		p += 8;                            /* 跳过 "AT+ADDR=" 共 8 个字符 */
		if ((*p < '0') || (*p > '9')) {
			continue;                      /* 回显的查询指令，跳过 */
		}
		v = 0U;
		while ((*p >= '0') && (*p <= '9')) {
			v = (v * 10U) + (uint32_t)(*p - '0');
			if (v > 0xFFFFU) {
				v = 0xFFFFU;
				break;
			}
			p++;
		}
		*addr = (uint16_t)v;
		found = true;
	}
	return found;
}

/* ===================== 进/出配置模式 ===================== */
/* 进配置模式并读回当前地址。两次尝试：先按工作波特率发 AT+MODE=2（手册明确支持），
   没反应就按配置模式的 9600 再发一次（兜住"上次切换失败、模块停在配置模式"的情况） */
static bool Lora_EnterConfig(uint16_t *addrOut)
{
	uint8_t i;
	char buf[LORA_RSP_SIZE];

	for (i = 0U; i < 2U; i++) {
		Lora_SetBaud((i == 0U) ? s_baudWork : LORA_BAUD_CFG);
		Lora_FlushRx();
		Lora_SendStr("AT+MODE=2\r\n");
		(void)Lora_Read(buf, (uint16_t)sizeof(buf), LORA_TMO_ENTER_MS);

		/* 配置模式固定 9600，切过来后先等一下模块内部状态切换 */
		Lora_SetBaud(LORA_BAUD_CFG);
		HAL_Delay(5U);
		Lora_FlushRx();
		Lora_SendStr("AT+ADDR=?\r\n");
		(void)Lora_Read(buf, (uint16_t)sizeof(buf), LORA_TMO_QUERY_MS);
		if (Lora_ParseAddr(buf, addrOut)) {
			return true;                   /* 有地址回来 = 确实在配置模式里了 */
		}
	}
	return false;
}

/* 回传输模式，并把 USART1 恢复到工作波特率 */
static void Lora_ExitConfig(void)
{
	char buf[LORA_RSP_SIZE];

	Lora_SendStr("AT+MODE=0\r\n");
	(void)Lora_Read(buf, (uint16_t)sizeof(buf), LORA_TMO_EXIT_MS);

	HAL_Delay(10U);                        /* 等模块切完模式再改波特率 */
	Lora_SetBaud(s_baudWork);
	Lora_FlushRx();
}

/* 读当前地址（配置模式下用） */
static bool Lora_ReadAddr(uint16_t *addr)
{
	char buf[LORA_RSP_SIZE];

	Lora_FlushRx();
	Lora_SendStr("AT+ADDR=?\r\n");
	(void)Lora_Read(buf, (uint16_t)sizeof(buf), LORA_TMO_QUERY_MS);
	return Lora_ParseAddr(buf, addr);
}

/* 写地址（配置模式下用）：只发 AT+ADDR=id，其它参数一个不动 */
static bool Lora_WriteAddr(uint8_t id)
{
	char cmd[24];
	char buf[LORA_RSP_SIZE];

	(void)snprintf(cmd, sizeof(cmd), "AT+ADDR=%u\r\n", (unsigned int)id);
	Lora_FlushRx();
	Lora_SendStr(cmd);
	(void)Lora_Read(buf, (uint16_t)sizeof(buf), LORA_TMO_WRITE_MS);
	return (strstr(buf, "ERR") == NULL);
}

/* ===================== 对外接口 ===================== */
uint8_t Lora_IdFromDip(uint8_t dip)
{
	uint8_t id = (uint8_t)(dip & 0x3FU);   /* 当前 6 位拨码：bit0~5 */

	if (id < LORA_ID_MIN) {
		id = LORA_ID_MIN;
	}
	return id;
}

void Lora_Init(void)
{
	uint8_t id = Lora_IdFromDip(Key_GetDipRaw());

	s_id = 0xFFU;
	s_ok = false;
	s_baudWork = LORA_BAUD_WORK;

	HAL_Delay(LORA_BOOT_WAIT_MS);          /* 等模块上电自检完成 */
	(void)Lora_SetId(id);
}

bool Lora_SetId(uint8_t id)
{
	uint16_t cur;
	uint8_t  attempt;
	bool     ok = false;

	if (id > LORA_ID_MAX) {
		return false;
	}
	if (s_ok && (s_id == id)) {
		return true;                       /* 地址没变，模块不用动 */
	}

	Command_LoraLock();                    /* 独占串口：停掉协议帧收发和解析 */
	HAL_Delay(5U);

	for (attempt = 0U; (attempt < 2U) && !ok; attempt++) {
		if (!Lora_EnterConfig(&cur)) {
			Lora_ExitConfig();             /* 兜底：万一模块停在配置模式，把它拉回传输模式 */
			continue;
		}

		if (cur == (uint16_t)id) {
			ok = true;                     /* 已经是目标地址，不重复写模块 Flash */
		} else {
			(void)Lora_WriteAddr(id);      /* 先写，再读回校验，不信返回的 OK */
			if (Lora_ReadAddr(&cur) && (cur == (uint16_t)id)) {
				ok = true;
			}
		}

		Lora_ExitConfig();
	}

	s_ok = ok;
	s_id = ok ? id : 0xFFU;

	Command_LoraUnlock();                  /* 归还串口，协议帧重新开始计时发送 */
	return ok;
}

uint8_t Lora_GetId(void)
{
	return s_id;
}

bool Lora_LastOpOk(void)
{
	return s_ok;
}
