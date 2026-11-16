#ifndef __TRAY_DEBUG__
#define __TRAY_DEBUG__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if tray_debug == 1
void Tray_Debug_Init(void);
void Tray_Debug_Run(uint32_t now);
#else
static inline void Tray_Debug_Init(void) {}
static inline void Tray_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __TRAY_DEBUG__ */
