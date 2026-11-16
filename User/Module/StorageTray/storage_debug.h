#ifndef __STORAGE_DEBUG__
#define __STORAGE_DEBUG__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if storage_debug == 1
void Storage_Debug_Init(void);
void Storage_Debug_Run(uint32_t now);
#else
static inline void Storage_Debug_Init(void) {}
static inline void Storage_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __STORAGE_DEBUG__ */
