#pragma once

#include "main.h"
#include <stdbool.h>

#define NETWORK_ID 1U
#define RECEIVER_RANK 11U
#define MAX_RANK_IN_SUBNET 2U
#define NODE_DATA_MAX_LENGTH 80U
#define SYNC_STEP_MS 1000U
#define DATA_SLOT_MS 5000U
#define FIRST_DATA_MS (6000U + (MAX_RANK_IN_SUBNET - 1U) * SYNC_STEP_MS)
#define COLLECTION_MS (FIRST_DATA_MS + MAX_RANK_IN_SUBNET * DATA_SLOT_MS)
#define STAMP_LENGTH 12U

_Static_assert(NETWORK_ID <= 99 && MAX_RANK_IN_SUBNET > 0 && MAX_RANK_IN_SUBNET < RECEIVER_RANK &&
               COLLECTION_MS < 50000U, "Radio slots must fit in one minute");

typedef struct
{
  char type;
  uint8_t sender;
  uint8_t origin;
  char stamp[STAMP_LENGTH + 1]; // YYMMDDhhmmss приёмника, идентификатор цикла
  char data[NODE_DATA_MAX_LENGTH + 1];
} RadioFrame;

void DX_LR32_UART_Init(void);
void radio_flush(void);
bool radio_send(char type, uint8_t sender, const char *stamp, const char *data);
bool radio_receive(RadioFrame *frame);
void radio_set_clock(RTC_HandleTypeDef *rtc, const char *stamp, uint32_t delay_s);
