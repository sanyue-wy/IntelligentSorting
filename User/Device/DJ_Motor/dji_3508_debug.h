#ifndef __DJI_3508_DEBUG_H__
#define __DJI_3508_DEBUG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if dji_motor_debug == 1
void DJ_Debug_Init(void);
void DJ_Debug_Run(uint32_t now);
#else
static inline void DJ_Debug_Init(void) {}
static inline void DJ_Debug_Run(uint32_t now) { (void)now; }
#endif

#if dji_vofa_debug == 1
void DJVofa_Debug_Init(void);
void DJVofa_Debug_Run(uint32_t now);
#else
static inline void DJVofa_Debug_Init(void) {}
static inline void DJVofa_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __DJI_3508_DEBUG_H__ */
