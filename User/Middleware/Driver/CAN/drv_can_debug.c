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
