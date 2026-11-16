#ifndef __HOST_COMM_DEBUG__
#define __HOST_COMM_DEBUG__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if host_debug == 1
void HostComm_Debug_Init(void);
void HostComm_Debug_Run(uint32_t now);
#else
static inline void HostComm_Debug_Init(void) {}
static inline void HostComm_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __HOST_COMM_DEBUG__ */
