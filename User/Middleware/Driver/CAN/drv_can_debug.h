#ifndef __DRV_CAN_DEBUG_H__
#define __DRV_CAN_DEBUG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

#if can_debug == 1 || stepmotor_debug == 1 || dji_motor_debug == 1
typedef struct {
    volatile uint32_t count;    /* 收到帧总数 */
    volatile uint16_t id;       /* 最后一帧 ID */
    volatile uint8_t  dlc;      /* 最后一帧长度 */
    uint8_t           data[8];  /* 最后一帧数据 */
} CAN_DebugRx_t;               /* 字段与原 s_can_rx 完全一致 */
extern CAN_DebugRx_t s_can_rx;
void CAN_Debug_Init(void);
#else
static inline void CAN_Debug_Init(void) {}
#endif

#if can_debug == 1
void CAN_Debug_Run(uint32_t now);
#else
static inline void CAN_Debug_Run(uint32_t now) { (void)now; }
#endif

#if can_loopback == 1
void CAN_Debug_LoopbackInit(void);
#else
static inline void CAN_Debug_LoopbackInit(void) {}
#endif

#ifdef __cplusplus
}
#endif

#endif /* __DRV_CAN_DEBUG_H__ */
