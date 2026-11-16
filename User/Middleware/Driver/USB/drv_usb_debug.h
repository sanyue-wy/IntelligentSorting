#ifndef __DRV_USB_DEBUG__
#define __DRV_USB_DEBUG__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if usb_debug == 1
void USB_Debug_Init(void);
void USB_Debug_Run(uint32_t now);
#else
static inline void USB_Debug_Init(void) {}
static inline void USB_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __DRV_USB_DEBUG__ */
