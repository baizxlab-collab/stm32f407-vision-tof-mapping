#include "bluetooth.h"
#include "bluetooth_config.h"
#include "protocol.h"
#include "chassis.h"
#include "usart.h"
#include <string.h>
static uint8_t rx_byte, rx[BT_RX_SIZE], tx[BT_TX_SIZE];
static volatile uint16_t rx_head, rx_tail, tx_head, tx_tail;
static volatile uint8_t rx_loss, rx_discard, tx_busy;
static volatile uint16_t tx_count;
static BluetoothStats stats;
void Bluetooth_Init(void)
{
    rx_head = rx_tail = tx_head = tx_tail = 0;
    rx_loss = rx_discard = tx_busy = 0;
    memset(&stats, 0, sizeof(stats));
    Protocol_Init();
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1U);
}
void Bluetooth_RxComplete(void)
{
    uint16_t next = (uint16_t)((rx_head + 1U) % BT_RX_SIZE);
    stats.rx_bytes++;
    stats.last_rx_tick = HAL_GetTick();
    Protocol_UrgentByteISR(rx_byte);
    if (Protocol_EmergencyPending())
        Chassis_EmergencyCutoffISR(); /* 即使环形缓冲满，仍检测完整ESTOP行。 */
    if (rx_discard)
    {
        if (rx_byte == '\r' || rx_byte == '\n') rx_discard = 0;
    }
    else if (next == rx_tail)
    {
        stats.rx_drops++;
        rx_loss = 1;
        rx_discard = 1;
        rx_head = rx_tail = 0;
    }
    else
    {
        rx[rx_head] = rx_byte;
        rx_head = next;
    }
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1U);
}
void Bluetooth_RxError(void)
{
    stats.uart_errors++;
    rx_loss = rx_discard = 1;
    rx_head = rx_tail = 0;
    Protocol_UrgentResetISR();
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1U);
}
void Bluetooth_TxComplete(void)
{
    tx_tail = (uint16_t)((tx_tail + tx_count) % BT_TX_SIZE);
    tx_busy = 0;
}
uint8_t Bluetooth_Send(const char *text)
{
    size_t len = strlen(text), i;
    uint16_t free_bytes;
    /* 单一主循环写、TX中断只推进tail，满时整条丢弃，绝不写半条回复。 */
    free_bytes = (uint16_t)((tx_tail + BT_TX_SIZE - tx_head - 1U) % BT_TX_SIZE);
    if (len > free_bytes)
    {
        stats.tx_drops++;
        return 0;
    }
    for (i = 0; i < len; i++)
    {
        tx[tx_head] = (uint8_t)text[i];
        tx_head = (uint16_t)((tx_head + 1U) % BT_TX_SIZE);
    }
    return 1;
}
void Bluetooth_FlushInput(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    rx_head = rx_tail = 0;
    rx_loss = 0;
    Protocol_ResetInput();
    __set_PRIMASK(mask);
}
void Bluetooth_Process(void)
{
    uint16_t budget = 128;
    uint8_t b, have;
    /* 每次有限工作量；RX中断与消费索引交接只短暂关中断。 */
    while (budget--)
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (rx_loss)
        {
            rx_loss = 0;
            Protocol_ResetInput();
        }
        have = (rx_head != rx_tail);
        b = have ? rx[rx_tail] : 0;
        if (have) rx_tail = (uint16_t)((rx_tail + 1U) % BT_RX_SIZE);
        __set_PRIMASK(mask);
        if (!have) break;
        Protocol_Feed(b);
    }
    if (!tx_busy && tx_head != tx_tail)
    {
        tx_count =
            tx_head > tx_tail ? (uint16_t)(tx_head - tx_tail) : (uint16_t)(BT_TX_SIZE - tx_tail);
        tx_busy = 1;
        if (HAL_UART_Transmit_IT(&huart2, tx + tx_tail, tx_count) != HAL_OK) tx_busy = 0;
    }
    if (huart2.RxState == HAL_UART_STATE_READY) (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1U);
}
void Bluetooth_GetStats(BluetoothStats *s)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (s) *s = stats;
    __set_PRIMASK(mask);
}
