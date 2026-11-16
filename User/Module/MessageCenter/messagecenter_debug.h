#ifndef __MESSAGECENTER_DEBUG__
#define __MESSAGECENTER_DEBUG__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if msgcenter_debug == 1
void MsgCenter_Debug_Init(void);
void MsgCenter_Debug_Run(uint32_t now);
#else
static inline void MsgCenter_Debug_Init(void) {}
static inline void MsgCenter_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __MESSAGECENTER_DEBUG__ */
