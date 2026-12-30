#ifndef BLUETOOTH_H
#define BLUETOOTH_H
#include "main.h"
typedef struct
{
    uint32_t rx_bytes, rx_drops, uart_errors, tx_drops, last_rx_tick;
} BluetoothStats;
void Bluetooth_Init(void);
void Bluetooth_Process(void);
void Bluetooth_RxComplete(void);
void Bluetooth_RxError(void);
void Bluetooth_TxComplete(void);
uint8_t Bluetooth_Send(const char *text);
void Bluetooth_FlushInput(void);
void Bluetooth_GetStats(BluetoothStats *stats);
#endif
