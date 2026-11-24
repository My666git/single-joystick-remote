/**
  ******************************************************************************
  * @file    proto.c
  * @brief   协议实现：组帧 / 解析 / 100ms 控制帧 / 应答判定 / 配置模式 / 标定指令
  *
  * 接收链路：USART1 RX DMA（Normal 模式） + 空闲(IDLE)中断
  *   HAL_UARTEx_ReceiveToIdle_DMA() 每次空闲或收满都会回调，
  *   回调里把数据搬进软件 FIFO 后立刻重新挂起接收；
  *   半传输(HT)中断在挂起后立刻关闭，避免收一半就触发回调。
  *   解析在 main 循环里做，不在中断里做（标定要写 Flash，绝不能放中断）。
  *
  * 发送链路：按用户要求直接 HAL_UART_Transmit 阻塞发送，一帧一次调用。
  ******************************************************************************
  */

#include "proto.h"
#include "calib.h"
#include "led.h"
#include "mb_crc16.h"
#include "usart.h"

#include <string.h>

/* ===================== 模式 ===================== */
typedef enum {
	PROTO_MODE_NORMAL = 0,   /* 正常：100ms 发控制帧 */
	PROTO_MODE_CONFIG = 1    /* 配置：按指定周期发 ADC 上报帧，停发控制帧 */
} proto_mode_t;

/* ===================== 内部状态 ===================== */
static struct {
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
	uint16_t     cfgPeriodMs;    /* 配置上报周期 */
} s_p;

static proto_stats_t s_stats;

/* ===================== 缓冲区 ===================== */
static uint8_t  s_rxChunk[PROTO_RX_CHUNK];  /* DMA 直接落地的缓冲 */
static volatile uint8_t  s_fifo[PROTO_FIFO_SIZE];
static volatile uint16_t s_fifoHead = 0U;   /* 中断写 */
static volatile uint16_t s_fifoTail = 0U;   /* 主循环读 */

static uint8_t  s_frameBuf[PROTO_FRAME_MAX];/* 解析中累积的当前帧 */
static uint16_t s_frameLen = 0U;
static uint32_t s_lastByteTick = 0U;

static uint8_t  s_txFrame[PROTO_FRAME_MAX]; /* 组帧缓冲 */
static uint8_t  s_lastTxFrame[PROTO_FRAME_MAX]; /* 上一帧已发出的内容，用于滤自回显 */
static uint16_t s_lastTxLen = 0U;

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

/* ===================== 接收 ===================== */
/* 启动/重启 USART1 的 DMA + 空闲中断接收，并关闭半传输中断 */
static void Proto_StartRx(void)
{
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rxChunk, PROTO_RX_CHUNK) != HAL_OK) {
		return;
	}
	/* 只关心"收满"和"空闲"两种事件，不要半传输 */
	__HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

static void Proto_PushByte(uint8_t b)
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
		Proto_PushByte(s_rxChunk[i]);
	}

	Proto_StartRx();   /* 重新挂起，准备下一批 */
}

/* 串口错误（溢出/噪声/帧错）：中止接收后重新挂起，避免死等 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance != USART1) {
		return;
	}

	s_stats.rxErrCnt++;
	(void)HAL_UART_AbortReceive(huart);
	Proto_StartRx();
}

/* ===================== 发送 ===================== */
static void Proto_Send(uint8_t fc, uint8_t seq, const uint8_t *data, uint8_t dataLen)
{
	uint8_t  len   = (uint8_t)(dataLen + 2U);   /* LEN = 功能码 + SEQ + 数据域 */
	uint16_t total = (uint16_t)(len + 6U);      /* 整帧 = LEN + 6 */
	uint16_t crc;

	s_txFrame[0] = PROTO_HEAD0;
	s_txFrame[1] = PROTO_HEAD1;
	s_txFrame[2] = s_p.localAddr;
	s_txFrame[3] = len;
	s_txFrame[4] = fc;
	s_txFrame[5] = seq;
	if (dataLen > 0U && data != NULL) {
		memcpy(&s_txFrame[6], data, dataLen);
	}

	crc = usMBCRC16(s_txFrame, (unsigned short)(4U + len));
	s_txFrame[4U + len] = (uint8_t)(crc & 0xFFU);         /* CRC 低字节先发 */
	s_txFrame[5U + len] = (uint8_t)((crc >> 8) & 0xFFU);

	/* 记录本帧内容：接收时逐字节比对，滤掉 485 自动收发模块的回显 */
	memcpy(s_lastTxFrame, s_txFrame, total);
	s_lastTxLen = total;

	(void)HAL_UART_Transmit(&huart1, s_txFrame, total, 20U);
	s_p.txTick = HAL_GetTick();
	s_stats.txCnt++;
}

/* 通用应答：功能码 = 请求码 | 0x80，数据域只有 1 字节状态 */
static void Proto_SendAck(uint8_t reqFc, uint8_t seq, uint8_t status)
{
	Proto_Send((uint8_t)(reqFc | PROTO_FC_ACK_MASK), seq, &status, 1U);
}

/* 控制帧：摇杆 + 按键 + 电量(mV)，15 字节 */
static void Proto_SendCtrl(const proto_input_t *in)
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

	Proto_Send(PROTO_FC_CTRL, seq, d, (uint8_t)sizeof(d));
	s_p.txSeq++;              /* 无论应答是否回来都继续递增，便于统计丢帧 */
}

/* 配置上报帧：原始值 + 滤波值 + 电量 + 按键 + 拨码，20 字节 */
static void Proto_SendCfgReport(const proto_input_t *in)
{
	uint8_t d[12];

	put_u16(&d[0], in->rawX);
	put_u16(&d[2], in->rawY);
	put_i16(&d[4], in->filtX);
	put_i16(&d[6], in->filtY);
	put_u16(&d[8], in->vbatMv);
	d[10] = in->key;
	d[11] = in->dip;

	Proto_Send(PROTO_FC_CFG_REPORT, s_p.txSeq, d, (uint8_t)sizeof(d));
	s_p.txSeq++;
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
		Led_On(LED_2);          /* LED2 常亮 = 链路正常 */
	}
	if (!s_p.linkLost) {
		Led_On(LED_2);
	}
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
		Led_SetActionEx(LED_2, FLICKER, 200U, 0U);   /* LED2 快闪 = 失联 */
	}
}

/* ===================== 模式切换 ===================== */
static void Proto_EnterConfig(uint16_t periodMs)
{
	uint32_t now = HAL_GetTick();

	s_p.mode        = PROTO_MODE_CONFIG;
	s_p.cfgPeriodMs = periodMs;
	s_p.pendingAck  = 0U;      /* 控制帧不再等应答，防止把迟到应答算进来 */
	s_p.lastDownTick = now;
	s_p.txTick      = now;     /* 第一条上报从现在开始计时 */

	/* LED1 由 1Hz 变 100ms 快闪，肉眼提示"处于配置模式" */
	Led_SetActionEx(LED_1, FLICKER, 100U, 0U);
}

static void Proto_LeaveConfig(void)
{
	s_p.mode       = PROTO_MODE_NORMAL;
	s_p.pendingAck = 0U;
	s_p.lostCnt    = 0U;
	s_p.recoverCnt = 0U;
	s_p.txTick     = HAL_GetTick();   /* 下一个控制帧在 100ms 后发出 */

	Led_SetAction(LED_1, FLICKER);    /* 恢复运行指示灯 */
}

/* ===================== 帧解析 ===================== */
static void Proto_Dispatch(void);

/* 逐字节喂入解析状态机 */
static void Proto_FrameByte(uint8_t b, uint32_t now)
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
		Proto_Dispatch();
	} else {
		s_stats.crcErrCnt++;
	}

	s_frameLen = 0U;
}

/* 从 FIFO 取字节解析，并处理帧内超时 */
static void Proto_Parse(uint32_t now)
{
	while (s_fifoTail != s_fifoHead) {
		uint8_t b = s_fifo[s_fifoTail];

		s_fifoTail = (uint16_t)((s_fifoTail + 1U) & (PROTO_FIFO_SIZE - 1U));
		Proto_FrameByte(b, now);
	}

	if (s_frameLen > 0U && (now - s_lastByteTick) >= PROTO_RX_GAP_MS) {
		s_frameLen = 0U;    /* 半截帧，超时丢弃 */
	}
}

/* 分发已通过 CRC 校验的整帧 */
static void Proto_Dispatch(void)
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

	/* 3) 应答帧不算下行指令，但要刷新"对端还活着"的时间戳 */
	if (fc >= PROTO_FC_ACK_MASK) {
		s_p.lastDownTick = now;
	}

	switch (fc) {
	case PROTO_FC_CTRL:                               /* 0x01 是上行帧，误收到就静默丢弃 */
	case PROTO_FC_CFG_REPORT:                         /* 0x02 同理 */
		break;

	case PROTO_FC_CTRL | PROTO_FC_ACK_MASK:          /* 0x81 控制应答 */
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
		Proto_SendAck(PROTO_FC_ENTER_CFG, seq, PROTO_ST_OK);
		Proto_EnterConfig(period);
		break;
	}

	case PROTO_FC_EXIT_CFG:                           /* 0x11 退出配置模式 */
		s_p.lastDownTick = now;
		if (s_p.mode != PROTO_MODE_CONFIG) {
			Proto_SendAck(PROTO_FC_EXIT_CFG, seq, PROTO_ST_BAD_MODE);
		} else {
			Proto_SendAck(PROTO_FC_EXIT_CFG, seq, PROTO_ST_OK);
			Proto_LeaveConfig();
		}
		break;

	case PROTO_FC_WRITE_CALIB: {                      /* 0x20 写标定参数 */
		calib_params_t p;
		uint8_t st;

		s_p.lastDownTick = now;
		if (dataLen != 13U) {
			Proto_SendAck(PROTO_FC_WRITE_CALIB, seq, PROTO_ST_BAD_LENGTH);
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
		Proto_SendAck(PROTO_FC_WRITE_CALIB, seq, st);
		break;
	}

	case PROTO_FC_FACTORY_RESET:                      /* 0x21 恢复出厂设置 */
		s_p.lastDownTick = now;
		if (dataLen != 0U) {
			Proto_SendAck(PROTO_FC_FACTORY_RESET, seq, PROTO_ST_BAD_LENGTH);
			break;
		}
		/* 擦一页 Flash 约 20ms，期间 CPU 停住、DMA 仍在收，回复会晚一点，属正常 */
		Proto_SendAck(PROTO_FC_FACTORY_RESET, seq, Calib_ResetToDefault());
		break;

	case PROTO_FC_READ_CALIB: {                       /* 0x30 读标定参数 */
		const calib_params_t *p = Calib_Get();
		uint8_t d2[15];

		s_p.lastDownTick = now;
		if (dataLen != 0U) {
			Proto_SendAck(PROTO_FC_READ_CALIB, seq, PROTO_ST_BAD_LENGTH);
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
		Proto_Send((uint8_t)(PROTO_FC_READ_CALIB | PROTO_FC_ACK_MASK), seq, d2,
		           (uint8_t)sizeof(d2));
		break;
	}

	default:
		if (fc < PROTO_FC_ACK_MASK) {                  /* 未知的请求码，回"不支持" */
			s_p.lastDownTick = now;
			Proto_SendAck(fc, seq, PROTO_ST_UNSUPPORTED);
		}
		break;
	}
}

/* ===================== 对外接口 ===================== */
void Proto_Init(void)
{
	memset(&s_p, 0, sizeof(s_p));
	memset(&s_stats, 0, sizeof(s_stats));
	memset(s_lastTxFrame, 0, sizeof(s_lastTxFrame));

	s_p.mode        = PROTO_MODE_NORMAL;
	s_p.localAddr   = 1U;
	s_p.cfgPeriodMs = PROTO_CFG_PERIOD_DEF_MS;

	s_fifoHead = 0U;
	s_fifoTail = 0U;
	s_frameLen = 0U;
	s_lastTxLen = 0U;

	Proto_StartRx();
}

void Proto_Poll(const proto_input_t *in)
{
	uint32_t now = HAL_GetTick();
	uint8_t  a;

	if (in == NULL) {
		return;
	}

	/* 地址跟随拨码实时变化：拨码全 0 时按地址 1 处理，避免整机无法通信 */
	a = (uint8_t)(in->dip & 0x7FU);
	s_p.localAddr = (a == 0U) ? 1U : a;

	Proto_Parse(now);

	if (s_p.mode == PROTO_MODE_CONFIG) {
		if ((now - s_p.lastDownTick) >= PROTO_CFG_TIMEOUT_MS) {
			Proto_LeaveConfig();          /* 60s 无下行帧，自动退回正常模式 */
			return;
		}
		if ((now - s_p.txTick) >= s_p.cfgPeriodMs) {
			Proto_SendCfgReport(in);
		}
		return;
	}

	/* 应答超时判定：发出去 50ms 还没等到同序号的 0x81 就算这次失败 */
	if (s_p.pendingAck && (now - s_p.txTick) >= PROTO_ACK_TIMEOUT_MS) {
		s_p.pendingAck = 0U;
		Link_OnAckFail();
	}

	if ((now - s_p.txTick) >= PROTO_CTRL_PERIOD_MS) {
		Proto_SendCtrl(in);
	}
}

bool Proto_IsConfigMode(void)
{
	return (s_p.mode == PROTO_MODE_CONFIG);
}

uint8_t Proto_GetAddress(void)
{
	return s_p.localAddr;
}

const proto_stats_t *Proto_GetStats(void)
{
	return &s_stats;
}
