/**
  ******************************************************************************
  * @file    command.c
  * @brief   通信协议实现：组帧 / 解析 / 100ms 控制帧 / 应答判定 / 配置模式 / 标定指令
  *
  * 接收链路：USART1 RX DMA（Normal 模式） + 空闲(IDLE)中断
  *   HAL_UARTEx_ReceiveToIdle_DMA() 每次空闲或收满都会回调，
  *   回调里把数据搬进软件 FIFO 后立刻重新挂起接收；
  *   半传输(HT)中断在挂起后立刻关闭，避免收一半就触发回调。
  *   解析在 main 循环里做，不在中断里做（标定要写 Flash，绝不能放中断）。
  *
  * 发送链路：HAL_UART_Transmit 阻塞发送，一帧一次调用。
  *   模块已切到 LoRa 定点传输模式，每帧前加 3 字节：
  *   [目标地址高][目标地址低][目标信道]，目标地址取拨码地址，信道见 LORA_TARGET_CHANNEL。
  ******************************************************************************
  */

#include "command.h"
#include "adc_sample.h"
#include "calib.h"
#include "key.h"
#include "led.h"
#include "mb_crc16.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

#if DEBUG_PRINT_EN
#define PRINT_TICK_MS      500U    /* 串口调试打印周期 */
#endif

/* ===================== 模式 ===================== */
typedef enum {
	PROTO_MODE_NORMAL = 0,   /* 正常：100ms 发控制帧 */
	PROTO_MODE_CONFIG = 1    /* 配置：按指定周期发 ADC 上报帧，停发控制帧 */
} proto_mode_t;

/* ===================== 内部状态 ===================== */
typedef struct {
	proto_mode_t mode;
	uint8_t      localAddr;      /* 本机地址（拨码值，0 按 1） */
	uint8_t      txSeq;          /* 上行帧序号，0~255 循环 */
	uint32_t     txTick;         /* 上一次上行帧发完的时刻 */
	uint32_t     lastDownTick;   /* 最近一次收到下行帧的时刻 */
	uint8_t      pendingAck;     /* 已发出控制帧、正在等应答 */
	uint8_t      pendingSeq;     /* 等应答的那一帧的序号 */
	uint8_t      lostCnt;        /* 连续应答失败次数 */
	uint8_t      recoverCnt;     /* 连续应答成功次数 */
	bool         linkLost;       /* 已判失联 */
	uint8_t      agvMode;        /* AGV 工作模式（来自 0x81 应答） */
	uint16_t     cfgPeriodMs;    /* 配置上报周期 */
} command_state_t;

static command_state_t s_p;

static command_stats_t s_stats;

/* ===================== 缓冲区 ===================== */
static uint8_t  s_rxChunk[PROTO_RX_CHUNK];  /* DMA 直接落地的缓冲 */
static volatile uint8_t  s_fifo[PROTO_FIFO_SIZE];
static volatile uint16_t s_fifoHead = 0U;   /* 中断写 */
static volatile uint16_t s_fifoTail = 0U;   /* 主循环读 */

static uint8_t  s_frameBuf[PROTO_FRAME_MAX];/* 解析中累积的当前帧 */
static uint16_t s_frameLen = 0U;
static uint32_t s_lastByteTick = 0U;

static uint8_t  s_txFrame[LORA_PREFIX_LEN + PROTO_FRAME_MAX]; /* LoRa 定点头 + 协议帧 */
static uint8_t  s_lastTxFrame[PROTO_FRAME_MAX]; /* 上一帧协议内容（不含定点头），用于滤自回显 */
static uint16_t s_lastTxLen = 0U;

#if DEBUG_PRINT_EN
static uint32_t s_printTick = 0U;
static void Print_Report(void);
#endif

/* ===================== 小工具 ===================== */
static void put_u16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xFFU);
	p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void put_i16(uint8_t *p, int16_t v)
{
	put_u16(p, (uint16_t)v);
}

static uint16_t get_u16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 从各驱动模块采集本次上报所需的输入 */
static void Command_BuildInput(command_input_t *in)
{
	in->joyX   = Calib_MapX((uint16_t)Adc_GetFiltX());
	in->joyY   = Calib_MapY((uint16_t)Adc_GetFiltY());
	in->vbatMv = Adc_GetVbatMv();
	in->key    = Key_GetValue();
	in->dip    = Key_GetDip();
	in->rawX   = Adc_GetRawX();
	in->rawY   = Adc_GetRawY();
	in->filtX  = Adc_GetFiltX();
	in->filtY  = Adc_GetFiltY();
}

/* ===================== 接收 ===================== */
/* 启动/重启 USART1 的 DMA + 空闲中断接收，并关闭半传输中断 */
static void Command_StartRx(void)
{
	HAL_StatusTypeDef st;

	st = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rxChunk, PROTO_RX_CHUNK);
	if (st != HAL_OK) {
		/* LoRa AT 配置借用过串口，极端情况下 RxState 可能残留 BUSY；
		   强制中止一次再重新挂起，避免后续配置模式指令永远收不到。 */
		(void)HAL_UART_AbortReceive(&huart1);
		st = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rxChunk, PROTO_RX_CHUNK);
		if (st != HAL_OK) {
			return;
		}
	}
	/* 只关心"收满"和"空闲"两种事件，不要半传输 */
	__HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

static void Command_PushByte(uint8_t b)
{
	uint16_t next = (uint16_t)((s_fifoHead + 1U) & (PROTO_FIFO_SIZE - 1U));

	if (next == s_fifoTail) {
		s_stats.overflowCnt++;     /* FIFO 满，丢弃本字节 */
		return;
	}
	s_fifo[s_fifoHead] = b;
	s_fifoHead = next;
}

/* HAL 回调：空闲或收满都会进来（Size = 本次收到的字节数） */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	uint16_t i;

	if (huart->Instance != USART1) {
		return;
	}

	for (i = 0U; i < Size && i < PROTO_RX_CHUNK; i++) {
		Command_PushByte(s_rxChunk[i]);
	}

	Command_StartRx();   /* 重新挂起，准备下一批 */
}

/* 串口错误（溢出/噪声/帧错）：中止接收后重新挂起，避免死等 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance != USART1) {
		return;
	}

	s_stats.rxErrCnt++;
	(void)HAL_UART_AbortReceive(huart);
	Command_StartRx();
}

/* ===================== 发送 ===================== */
static void Command_Send(uint8_t fc, uint8_t seq, const uint8_t *data, uint8_t dataLen)
{
	uint8_t  len   = (uint8_t)(dataLen + 2U);   /* LEN = 功能码 + SEQ + 数据域 */
	uint16_t total = (uint16_t)(len + 6U);      /* 整帧 = LEN + 6 */
	uint16_t crc;
	uint16_t target = (uint16_t)s_p.localAddr;    /* 目标地址 = 当前拨码地址 */
	uint8_t *f     = &s_txFrame[LORA_PREFIX_LEN]; /* 协议帧放在 LoRa 定点头之后 */

	/* LoRa 定点传输头：目标地址高 + 目标地址低 + 目标信道。
	   目标地址直接取当前拨码地址（s_p.localAddr 已把 0 按 1 处理）。 */
	s_txFrame[0] = (uint8_t)(target >> 8);        /* 地址高字节（拨码 6 位，通常为 0） */
	s_txFrame[1] = (uint8_t)(target & 0xFFU);     /* 地址低字节 */
	s_txFrame[2] = LORA_TARGET_CHANNEL;

	f[0] = PROTO_HEAD0;
	f[1] = PROTO_HEAD1;
	f[2] = s_p.localAddr;
	f[3] = len;
	f[4] = fc;
	f[5] = seq;
	if (dataLen > 0U && data != NULL) {
		memcpy(&f[6], data, dataLen);
	}

	crc = usMBCRC16(f, (unsigned short)(4U + len));
	f[4U + len] = (uint8_t)(crc & 0xFFU);         /* CRC 低字节先发 */
	f[5U + len] = (uint8_t)((crc >> 8) & 0xFFU);

	/* 只记录协议帧（不含定点头）：接收时逐字节比对，滤掉 485 回显 */
	memcpy(s_lastTxFrame, f, total);
	s_lastTxLen = total;

	(void)HAL_UART_Transmit(&huart1, s_txFrame,
	                        (uint16_t)(LORA_PREFIX_LEN + total), 20U);
	s_p.txTick = HAL_GetTick();
	s_stats.txCnt++;
}

/* 通用应答：功能码 = 请求码 | 0x80，数据域只有 1 字节状态 */
static void Command_SendAck(uint8_t reqFc, uint8_t seq, uint8_t status)
{
	Command_Send((uint8_t)(reqFc | PROTO_FC_ACK_MASK), seq, &status, 1U);
}

/* 控制帧：摇杆 + 按键 + 电量(mV)，15 字节 */
static void Command_SendCtrl(const command_input_t *in)
{
	uint8_t d[7];
	uint8_t seq;

	put_i16(&d[0], in->joyX);
	put_i16(&d[2], in->joyY);
	d[4] = in->key;
	put_u16(&d[5], in->vbatMv);

	seq = s_p.txSeq;
	s_p.pendingSeq = seq;
	s_p.pendingAck = 1U;      /* 这一帧要等应答 */

	Command_Send(PROTO_FC_CTRL, seq, d, (uint8_t)sizeof(d));
	s_p.txSeq++;              /* 无论应答是否回来都继续递增，便于统计丢帧 */
}

/* 配置上报帧：原始值 + 滤波值 + 电量 + 按键 + 拨码，20 字节 */
static void Command_SendCfgReport(const command_input_t *in)
{
	uint8_t d[12];

	put_u16(&d[0], in->rawX);
	put_u16(&d[2], in->rawY);
	put_i16(&d[4], in->filtX);
	put_i16(&d[6], in->filtY);
	put_u16(&d[8], in->vbatMv);
	d[10] = in->key;
	d[11] = in->dip;

	Command_Send(PROTO_FC_CFG_REPORT, s_p.txSeq, d, (uint8_t)sizeof(d));
	s_p.txSeq++;
}

/* ===================== AGV 工作模式 ===================== */
/* 记录 AGV 模式：手动模式 LED2 常亮，其余模式熄灭 */
static void Command_SetAgvMode(uint8_t mode)
{
	if (mode < PROTO_AGV_MODE_AUTO || mode > PROTO_AGV_MODE_FIXED) {
		mode = PROTO_AGV_MODE_UNKNOWN;     /* 非法值按未知处理 */
	}
	if (s_p.agvMode == mode) {
		return;
	}

	s_p.agvMode = mode;
	Led_SetAction(LED_2, (mode == PROTO_AGV_MODE_MANUAL) ? ALWAYS_ON : ALWAYS_OFF);
}

/* ===================== 通信状态指示（LED3） ===================== */
/* 判定依据：只要收到一条"地址是本机、CRC 正确"的帧，就认为链路正常；
   正常模式下连续 PROTO_LOST_CNT 次控制帧没等到应答，就认为链路异常。
   只在状态翻转时下发 LED 动作，避免每帧都重置闪烁相位。 */
static bool s_linkOk = false;       /* true: 通信正常(LED3 闪烁)  false: 异常(熄灭) */

static void Link_SetState(bool ok)
{
	if (ok == s_linkOk) {
		return;
	}
	s_linkOk = ok;

	if (ok) {
		Led_SetActionEx(LED_3, FLICKER, PROTO_COMM_BLINK_MS, 0U);
	} else {
		Led_SetAction(LED_3, ALWAYS_OFF);
	}
}

/* ===================== 链路状态 ===================== */
static void Link_OnAckOk(void)
{
	s_stats.ackOkCnt++;
	s_p.lostCnt = 0U;

	if (s_p.recoverCnt < PROTO_RECOVER_CNT) {
		s_p.recoverCnt++;
	}
	if (s_p.linkLost && s_p.recoverCnt >= PROTO_RECOVER_CNT) {
		s_p.linkLost = false;
	}
	Link_SetState(true);      /* LED3 闪烁：链路正常 */
}

static void Link_OnAckFail(void)
{
	s_stats.ackFailCnt++;
	s_p.recoverCnt = 0U;

	if (s_p.lostCnt < 0xFFU) {
		s_p.lostCnt++;
	}
	if (!s_p.linkLost && s_p.lostCnt >= PROTO_LOST_CNT) {
		s_p.linkLost = true;
		/* 失联后 AGV 模式已不可信：回到未知，LED2 熄灭 */
		Command_SetAgvMode(PROTO_AGV_MODE_UNKNOWN);
		Link_SetState(false);  /* LED3 熄灭：通信异常 */
	}
}

/* ===================== 模式切换 ===================== */
static void Command_EnterConfig(uint16_t periodMs)
{
	uint32_t now = HAL_GetTick();

	s_p.mode        = PROTO_MODE_CONFIG;
	s_p.cfgPeriodMs = periodMs;
	s_p.pendingAck  = 0U;      /* 控制帧不再等应答，防止把迟到应答算进来 */
	s_p.lastDownTick = now;
	s_p.txTick      = now;     /* 第一条上报从现在开始计时 */

	/* LED1 不在这里动：它由 main.c 统管（配置模式优先 > 低电提醒 > 常亮），
	   靠 Command_IsConfigMode() 判断，避免两处抢同一个灯 */
}

static void Command_LeaveConfig(void)
{
	s_p.mode       = PROTO_MODE_NORMAL;
	s_p.pendingAck = 0U;
	s_p.lostCnt    = 0U;
	s_p.recoverCnt = 0U;
	s_p.txTick     = HAL_GetTick();   /* 下一个控制帧在 100ms 后发出 */
}

/* ===================== 帧解析 ===================== */
static void Command_Dispatch(void);

/* 逐字节喂入解析状态机 */
static void Command_FrameByte(uint8_t b, uint32_t now)
{
	uint16_t ln;
	uint16_t crcCalc, crcFrame;

	if (s_frameLen == 0U) {
		if (b == PROTO_HEAD0) {
			s_frameBuf[0] = b;
			s_frameLen = 1U;
			s_lastByteTick = now;
		}
		return;
	}

	if (s_frameLen == 1U) {
		if (b == PROTO_HEAD1) {
			s_frameBuf[1] = b;
			s_frameLen = 2U;
			s_lastByteTick = now;
		} else if (b != PROTO_HEAD0) {
			s_frameLen = 0U;    /* 不是帧头，丢 */
		}
		return;
	}

	s_frameBuf[s_frameLen++] = b;
	s_lastByteTick = now;

	if (s_frameLen == 4U) {
		ln = s_frameBuf[3];
		if (ln < 2U || ln > PROTO_MAX_LEN) {
			s_stats.lenErrCnt++;
			s_frameLen = 0U;
			return;
		}
		if (ln + 6U > PROTO_FRAME_MAX) {
			s_frameLen = 0U;
			return;
		}
	}

	if (s_frameLen < 4U || s_frameLen < (uint16_t)(s_frameBuf[3] + 6U)) {
		return;                      /* 还没收齐 */
	}

	/* 收齐一帧：校验 CRC */
	ln = s_frameBuf[3];
	crcCalc  = usMBCRC16(s_frameBuf, (unsigned short)(4U + ln));
	crcFrame = (uint16_t)((uint16_t)s_frameBuf[4U + ln] |
	                      ((uint16_t)s_frameBuf[5U + ln] << 8));

	if (crcCalc == crcFrame) {
		Command_Dispatch();
	} else {
		s_stats.crcErrCnt++;
	}

	s_frameLen = 0U;
}

/* 从 FIFO 取字节解析，并处理帧内超时 */
static void Command_Parse(uint32_t now)
{
	while (s_fifoTail != s_fifoHead) {
		uint8_t b = s_fifo[s_fifoTail];

		s_fifoTail = (uint16_t)((s_fifoTail + 1U) & (PROTO_FIFO_SIZE - 1U));
		Command_FrameByte(b, now);
	}

	if (s_frameLen > 0U && (now - s_lastByteTick) >= PROTO_RX_GAP_MS) {
		s_frameLen = 0U;    /* 半截帧，超时丢弃 */
	}
}

/* 分发已通过 CRC 校验的整帧 */
static void Command_Dispatch(void)
{
	uint8_t  addr = s_frameBuf[2];
	uint8_t  fc   = s_frameBuf[4];
	uint8_t  seq  = s_frameBuf[5];
	uint16_t ln   = s_frameBuf[3];
	uint16_t dataLen = (uint16_t)(ln - 2U);
	const uint8_t *d = &s_frameBuf[6];
	uint32_t now = HAL_GetTick();

	/* 1) 自回显过滤：与刚发出的帧完全一致 → 是本机 RS485 模块的回显 */
	if (s_frameLen == s_lastTxLen &&
	    memcmp(s_frameBuf, s_lastTxFrame, s_frameLen) == 0) {
		s_stats.echoCnt++;
		return;
	}

	/* 2) 地址过滤：只接受本机地址；地址 0(广播) 只对"进入配置"放行 */
	if (addr != s_p.localAddr && !(addr == 0U && fc == PROTO_FC_ENTER_CFG)) {
		s_stats.addrErrCnt++;
		return;
	}

	/* 到这里说明：是本机的帧、地址对、CRC 也对 → 链路是通的，LED3 开始闪（含配置模式） */
	Link_SetState(true);

	/* 3) 应答帧不算下行指令，但要刷新"对端还活着"的时间戳 */
	if (fc >= PROTO_FC_ACK_MASK) {
		s_p.lastDownTick = now;
	}

	switch (fc) {
	case PROTO_FC_CTRL:                               /* 0x01 是上行帧，误收到就静默丢弃 */
	case PROTO_FC_CFG_REPORT:                         /* 0x02 由本机发送（配置模式），收到只可能是回显，忽略 */
		break;

	case PROTO_FC_CTRL | PROTO_FC_ACK_MASK:          /* 0x81 控制应答 */
		/* 数据域：状态(1) + AGV 工作模式(1)。旧设备只有状态时按未知处理。 */
		if (dataLen >= 2U && d[0] == PROTO_ST_OK) {
			Command_SetAgvMode(d[1]);
		}

		if (dataLen >= 1U && s_p.pendingAck && seq == s_p.pendingSeq) {
			s_p.pendingAck = 0U;
			if (d[0] == PROTO_ST_OK) {
				Link_OnAckOk();
			} else {
				Link_OnAckFail();   /* 有应答但状态非成功，同样算本次失败 */
			}
		}
		break;

	case PROTO_FC_ENTER_CFG: {                        /* 0x10 进入配置模式 */
		uint16_t period;

		if (dataLen >= 1U) {
			period = (uint16_t)d[0] * 10U;
			if (period == 0U) {
				period = PROTO_CFG_PERIOD_DEF_MS;
			}
		} else {
			period = PROTO_CFG_PERIOD_DEF_MS;
		}
		if (period < PROTO_CFG_PERIOD_MIN_MS) {
			period = PROTO_CFG_PERIOD_MIN_MS;
		}
		if (period > PROTO_CFG_PERIOD_MAX_MS) {
			period = PROTO_CFG_PERIOD_MAX_MS;
		}

		/* 先应答再切模式，保证上位机一定等得到回复 */
		s_p.lastDownTick = now;
		Command_SendAck(PROTO_FC_ENTER_CFG, seq, PROTO_ST_OK);
		Command_EnterConfig(period);
		break;
	}

	case PROTO_FC_EXIT_CFG:                           /* 0x11 退出配置模式 */
		s_p.lastDownTick = now;
		if (s_p.mode != PROTO_MODE_CONFIG) {
			Command_SendAck(PROTO_FC_EXIT_CFG, seq, PROTO_ST_BAD_MODE);
		} else {
			Command_SendAck(PROTO_FC_EXIT_CFG, seq, PROTO_ST_OK);
			Command_LeaveConfig();
		}
		/* LED1 由 main.c 按当前模式恢复，这里不碰 */
		break;

	case PROTO_FC_WRITE_CALIB: {                      /* 0x20 写标定参数 */
		calib_params_t p;
		uint8_t st;

		s_p.lastDownTick = now;
		if (dataLen != 13U) {
			Command_SendAck(PROTO_FC_WRITE_CALIB, seq, PROTO_ST_BAD_LENGTH);
			break;
		}
		p.xMin     = get_u16(&d[0]);
		p.xMid     = get_u16(&d[2]);
		p.xMax     = get_u16(&d[4]);
		p.yMin     = get_u16(&d[6]);
		p.yMid     = get_u16(&d[8]);
		p.yMax     = get_u16(&d[10]);
		p.deadzone = d[12];

		st = Calib_Set(&p);                           /* 含区间校验 + 写 Flash + 读回校验 */
		Command_SendAck(PROTO_FC_WRITE_CALIB, seq, st);
		break;
	}

	case PROTO_FC_FACTORY_RESET:                      /* 0x21 恢复出厂设置 */
		s_p.lastDownTick = now;
		if (dataLen != 0U) {
			Command_SendAck(PROTO_FC_FACTORY_RESET, seq, PROTO_ST_BAD_LENGTH);
			break;
		}
		/* 擦一页 Flash 约 20ms，期间 CPU 停住、DMA 仍在收，回复会晚一点，属正常 */
		Command_SendAck(PROTO_FC_FACTORY_RESET, seq, Calib_ResetToDefault());
		break;

	case PROTO_FC_READ_CALIB: {                       /* 0x30 读标定参数 */
		const calib_params_t *p = Calib_Get();
		uint8_t d2[15];

		s_p.lastDownTick = now;
		if (dataLen != 0U) {
			Command_SendAck(PROTO_FC_READ_CALIB, seq, PROTO_ST_BAD_LENGTH);
			break;
		}
		d2[0]  = PROTO_ST_OK;
		put_u16(&d2[1],  p->xMin);
		put_u16(&d2[3],  p->xMid);
		put_u16(&d2[5],  p->xMax);
		put_u16(&d2[7],  p->yMin);
		put_u16(&d2[9],  p->yMid);
		put_u16(&d2[11], p->yMax);
		d2[13] = p->deadzone;
		d2[14] = Calib_IsValid() ? 1U : 0U;           /* 0=用的是默认值，未标定 */
		Command_Send((uint8_t)(PROTO_FC_READ_CALIB | PROTO_FC_ACK_MASK), seq, d2,
		             (uint8_t)sizeof(d2));
		break;
	}

	default:
		if (fc < PROTO_FC_ACK_MASK) {                  /* 未知的请求码，回"不支持" */
			s_p.lastDownTick = now;
			Command_SendAck(fc, seq, PROTO_ST_UNSUPPORTED);
		}
		break;
	}
}

/* ===================== 对外接口 ===================== */
void Command_Init(void)
{
	memset(&s_p, 0, sizeof(s_p));
	memset(&s_stats, 0, sizeof(s_stats));
	memset(s_lastTxFrame, 0, sizeof(s_lastTxFrame));

	s_p.mode        = PROTO_MODE_NORMAL;
	s_p.localAddr   = 1U;
	s_p.agvMode     = PROTO_AGV_MODE_UNKNOWN;
	s_p.cfgPeriodMs = PROTO_CFG_PERIOD_DEF_MS;

	s_linkOk = false;
	Led_SetAction(LED_2, ALWAYS_OFF);   /* 未收到 AGV 模式前保持熄灭 */
	Led_SetAction(LED_3, ALWAYS_OFF);   /* 未收到任何合法帧前，通信指示灯熄灭 */

	s_fifoHead = 0U;
	s_fifoTail = 0U;
	s_frameLen = 0U;
	s_lastTxLen = 0U;

	Command_StartRx();

#if DEBUG_PRINT_EN
	printf("\r\n[Remote] boot ok, ADC=3CH/DMA-Circular, print period=%ums\r\n",
	       (unsigned int)PRINT_TICK_MS);
#endif
}

void Command_Poll(void)
{
	command_input_t in;
	uint32_t now = HAL_GetTick();
	uint8_t  a;

	Command_BuildInput(&in);

	/* 地址跟随拨码实时变化：当前 6 位拨码（bit0~5），全 0 时按地址 1 处理 */
	a = (uint8_t)(in.dip & 0x3FU);
	s_p.localAddr = (a == 0U) ? 1U : a;

	Command_Parse(now);

	/* 解析过程中可能发送了 0x90 并进入配置模式，HAL_GetTick() 可能已前进。
	   这里重新取一次时间，避免用旧 now 去减更大的 txTick/lastDownTick，
	   无符号减法下溢后被误判成"配置模式超时"而立即退出配置模式。 */
	now = HAL_GetTick();

#if DEBUG_PRINT_EN
	if ((now - s_printTick) >= PRINT_TICK_MS) {
		s_printTick = now;
		Print_Report();           /* 会与协议帧混线，联调时关掉 */
	}
#endif

	if (s_p.mode == PROTO_MODE_CONFIG) {
		if ((now - s_p.lastDownTick) >= PROTO_CFG_TIMEOUT_MS) {
			Command_LeaveConfig();        /* 60s 无下行帧，自动退回正常模式 */
			return;
		}
		if ((now - s_p.txTick) >= s_p.cfgPeriodMs) {
			Command_SendCfgReport(&in);
		}
		return;
	}

	/* 应答超时判定：发出去 50ms 还没等到同序号的 0x81 就算这次失败 */
	if (s_p.pendingAck && (now - s_p.txTick) >= PROTO_ACK_TIMEOUT_MS) {
		s_p.pendingAck = 0U;
		Link_OnAckFail();
	}

	if ((now - s_p.txTick) >= PROTO_CTRL_PERIOD_MS) {
		Command_SendCtrl(&in);
	}
}

bool Command_IsConfigMode(void)
{
	return (s_p.mode == PROTO_MODE_CONFIG);
}

uint8_t Command_GetAddress(void)
{
	return s_p.localAddr;
}

uint8_t Command_GetAgvMode(void)
{
	return s_p.agvMode;
}

const command_stats_t *Command_GetStats(void)
{
	return &s_stats;
}

/* ===================== 串口借用（LoRa 模块 AT 配置） ===================== */
/* 配置模块地址时串口要跑 ASCII 的 AT 指令，先停掉 DMA 接收和解析，
   避免 AT 应答被当成协议字节塞进 FIFO、也避免我们的帧混进 AT 指令里 */
void Command_LoraLock(void)
{
	(void)HAL_UART_AbortReceive(&huart1);

	s_fifoHead = 0U;
	s_fifoTail = 0U;
	s_frameLen = 0U;
}

/* 配置完归还串口：重新挂接收，并让下一个控制帧从现在重新计时
   （配置期间无线是停的，不能马上补发一帧，否则节拍会错乱） */
void Command_LoraUnlock(void)
{
	s_p.pendingAck = 0U;
	s_p.txTick      = HAL_GetTick();
	s_frameLen      = 0U;
	s_fifoHead      = 0U;     /* 丢掉 AT 配置期间可能混进来的字节 */
	s_fifoTail      = 0U;
	Command_StartRx();
}

/* ===================== 串口打印（调试用，默认关闭） ===================== */
#if DEBUG_PRINT_EN
/* 掩码转 '1'/'0' 字符串，最高位在左，方便对照丝印 */
static void Bits_To_Str(uint8_t mask, uint8_t num, char *out)
{
	uint8_t i;

	for (i = 0U; i < num; i++) {
		out[i] = (char)(((mask & (uint8_t)(1U << (num - 1U - i))) != 0U) ? '1' : '0');
	}
	out[num] = '\0';
}

static void Print_Report(void)
{
	char keyBits[KEY_NUM + 1U];
	char dipBits[DIP_NUM + 1U];

	Bits_To_Str(Key_GetValue(), KEY_NUM, keyBits);
	Bits_To_Str(Key_GetDip(), DIP_NUM, dipBits);

	printf("ADC X=%4d(%4d) Y=%4d(%4d) VBAT=%4d(%4d) %lumV | KEY=0x%02X[%s] | DIP=0x%02X[%s] | CFG=%d\r\n",
	       (int)Adc_GetRawX(), (int)Adc_GetFiltX(),
	       (int)Adc_GetRawY(), (int)Adc_GetFiltY(),
	       (int)Adc_GetRawVbat(), (int)Adc_GetFiltVbat(),
	       (unsigned long)Adc_GetVbatMv(),
	       (unsigned int)Key_GetValue(), keyBits,
	       (unsigned int)Key_GetDip(), dipBits,
	       (int)Command_IsConfigMode());
}
#endif /* DEBUG_PRINT_EN */

/* printf 重定向：syscalls.c 里的 _write() 会逐字节调用 __io_putchar() */
int __io_putchar(int ch)
{
	HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1U, 100U);
	return ch;
}
