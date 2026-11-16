#include "debug_config.h"

#if (can_debug == 1) || (stepmotor_debug == 1) || (dji_motor_debug == 1) || (can_loopback == 1)

#include "drv_can_debug.h"
#include "main.h"
#include "drv_uart.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "task_it.h"
#include "tim.h"
#include <string.h>

#if can_debug == 1 || stepmotor_debug == 1 || dji_motor_debug == 1
CAN_DebugRx_t s_can_rx;

static void Debug_CanRxCallback(CAN_BusObject *bus, CAN_RxHeaderTypeDef *header, uint8_t *data);

/**
  * @brief  CAN 兜底接收回调(中断上下文): 只缓存最新一帧, 不做任何打印
  */
static void Debug_CanRxCallback(CAN_BusObject *bus, CAN_RxHeaderTypeDef *header, uint8_t *data)
{
  (void)bus;
  s_can_rx.count++;
  s_can_rx.id  = (uint16_t)((header->IDE == CAN_ID_EXT) ? header->ExtId : header->StdId);
  s_can_rx.dlc = header->DLC;
  memcpy(s_can_rx.data, data, 8U);
}

void CAN_Debug_Init(void)
{
    can1_bus.on_rx = Debug_CanRxCallback;     /* 挂兜底回调, 收任意帧都缓存 */
}
#endif /* can_debug || stepmotor_debug || dji_motor_debug */

#if can_debug == 1
void CAN_Debug_Run(uint32_t now)
{
    {
        static uint8_t s_counter = 0;
        static uint32_t s_last = 0;
        uint8_t frame[8];
        if (now - s_last >= 1000U)
        {
            s_last = now;
            s_counter++;
            for (uint8_t i = 0; i < 8U; i++) { frame[i] = s_counter; }
            if (CAN_Bus_Send(&can1_bus, 0x123U, frame, 8U) != 0U)
            {
                UART_Port_Printf(&uart1_port, "[can] [FAIL] tx failed (bus off? mail full?)\r\n");
            }
            /* 无负载时 bus_error 会涨: CAN 需要 120R 终端电阻或至少一个节点 */
            /* free: 空邮箱数 —— 持续 0 且 txerr 暴涨 = 发不出去(无 ACK);
               free 正常且 tx 持续涨 = 发成功, rx=0 则问题在接收侧 */
            UART_Port_Printf(&uart1_port,
                             "[can] tx=%lu rx=%lu txerr=%lu buserr=%lu free=%lu esr=0x%08lX | last: id=0x%03X dlc=%u [%02X %02X %02X %02X]\r\n",
                             (unsigned long)can1_bus.stats.tx_count,
                             (unsigned long)can1_bus.stats.rx_count,
                             (unsigned long)can1_bus.stats.tx_error,
                             (unsigned long)can1_bus.stats.bus_error,
                             (unsigned long)HAL_CAN_GetTxMailboxesFreeLevel(can1_bus.hcan),
                             (unsigned long)can1_bus.hcan->Instance->ESR,
                             s_can_rx.id, s_can_rx.dlc,
                             s_can_rx.data[0], s_can_rx.data[1], s_can_rx.data[2], s_can_rx.data[3]);
        }
    }
}
#endif /* can_debug == 1 */

#if can_loopback == 1
void CAN_Debug_LoopbackInit(void)
{
    /* CAN 环回自检: 片上自发自收, 信号不出芯片 —— 与收发器/接线/电机无关。
       通过 = 固件与 CAN 外设完好, 问题在板子外面; 失败 = 才查固件/CAN 外设 */
    hcan1.Init.Mode = CAN_MODE_LOOPBACK;
    if (HAL_CAN_Init(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }
}
#endif /* can_loopback == 1 */

#endif /* any CAN debug layer */
