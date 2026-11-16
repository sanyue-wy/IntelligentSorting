#ifndef __STEPMOTOR_DEBUG__
#define __STEPMOTOR_DEBUG__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if stepmotor_debug == 1
void StepMotor_Debug_Init(void);
void StepMotor_Debug_Run(uint32_t now);
#else
static inline void StepMotor_Debug_Init(void) {}
static inline void StepMotor_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __STEPMOTOR_DEBUG__ */
