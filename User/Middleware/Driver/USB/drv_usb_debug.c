#include "debug_config.h"

#if usb_debug == 1

#include "drv_usb_debug.h"
#include "drv_usb.h"
#include "main.h"
#include "drv_uart.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "task_it.h"
#include "tim.h"
#include <string.h>

static void Debug_UsbRxCallback(uint8_t *buf, uint16_t len);

/**
  * @brief  USB CDC 接收回调(中断上下文): 原样回显, PC 端 COM 口发什么收什么
  * @note   上一帧没发完(CDC_Transmit_FS 返回 USBD_BUSY)则本段丢弃,
  *         由 USB_Transmit_Data 计入 stats.tx_error
  */
static void Debug_UsbRxCallback(uint8_t *buf, uint16_t len)
{
  (void)USB_Transmit_Data(buf, len);
}

void USB_Debug_Init(void)
{
    /* USB 设备已在 MX_USB_DEVICE_Init 初始化(必须先于 debug_init),
       这里绑定双缓冲与回显回调; 等枚举完成后 PC 端打开 COM 口自测 */
    USB_Init(Debug_UsbRxCallback);
    UART_Port_Printf(&uart1_port, "[usb] init ok, echo on: send bytes on COM port\r\n");
}

void USB_Debug_Run(uint32_t now)
{
    {
        static uint32_t s_last = 0;
        if (now - s_last >= 1000U)
        {
            s_last = now;
            /* 发送自检: PC 端 COM 口应每秒收到一帧 hello;
               未枚举/上一帧未发完 → BUSY/FAIL, 只计 tx_error 不阻塞 */
            (void)USB_Transmit_Data((uint8_t *)"hello world\n", 12U);
            UART_Port_Printf(&uart1_port,
                             "[usb] tx=%lu rx=%lu err=%lu drop=%lu | tick_ms=%lu\r\n",
                             (unsigned long)usb0.stats.tx_count,
                             (unsigned long)usb0.stats.rx_count,
                             (unsigned long)usb0.stats.tx_error,
                             (unsigned long)usb0.stats.rx_drop,
                             (unsigned long)TIM_Timer_GetIrqCount(&tim7_timer));
        }
    }
}

#endif /* usb_debug == 1 */
