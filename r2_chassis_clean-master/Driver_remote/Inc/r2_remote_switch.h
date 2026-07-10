#ifndef R2_CHASSIS_R2_REMOTE_SWITCH_H
#define R2_CHASSIS_R2_REMOTE_SWITCH_H

#include <stdint.h>

#include "cmsis_os2.h"

/* Set to 1U to enable the handset link, or 0U to disable this mechanism. */
#ifndef R2_REMOTE_SWITCH_ENABLE
#define R2_REMOTE_SWITCH_ENABLE 1U
#endif

/* Set to 1U to send alternating ON/OFF STATUS frames for USART2 testing. */
#ifndef R2_USART2_TX_TEST_ENABLE
#define R2_USART2_TX_TEST_ENABLE 0U
#endif

#define R2_REMOTE_SWITCH_RX_BUFFER_SIZE 64U

typedef struct {
    uint16_t size;
    uint8_t data[R2_REMOTE_SWITCH_RX_BUFFER_SIZE];
} R2_RemoteSwitchRxMessage_t;

extern osMessageQueueId_t r2SwitchQueueHandle;

void StartTask_r2_remote_switch(void *argument);
void R2_RemoteSwitch_UartRxEventFromISR(uint16_t size);
void R2_RemoteSwitch_UartTxCompleteFromISR(void);
void R2_RemoteSwitch_UartErrorFromISR(void);
uint8_t R2_RemoteSwitch_IsEnabled(void);

#endif /* R2_CHASSIS_R2_REMOTE_SWITCH_H */
