#include "protocol.h"
#include "bluetooth_config.h"
#include <string.h>
#include <stddef.h>
static char line[PROTOCOL_LINE_SIZE];
static uint8_t used, discard;
static ProtocolCommand queue[PROTOCOL_QUEUE_SIZE];
static uint8_t head, tail;
static ProtocolStats stats;
static volatile uint8_t emergency;
static uint8_t urgent_count, urgent_mismatch;
static uint8_t upper(uint8_t b) { return b >= 'a' && b <= 'z' ? (uint8_t)(b - 'a' + 'A') : b; }
void Protocol_UrgentResetISR(void) { urgent_count = urgent_mismatch = 0U; }
void Protocol_UrgentByteISR(uint8_t b)
{
    static const char word[] = "ESTOP";
    if (b == '\r' || b == '\n')
    {
        if (!urgent_mismatch && urgent_count == 5U) emergency = 1U;
        Protocol_UrgentResetISR();
        return;
    }
    if (urgent_count >= 5U || upper(b) != (uint8_t)word[urgent_count]) urgent_mismatch = 1U;
    if (urgent_count < 6U) urgent_count++;
}
uint8_t Protocol_EmergencyPending(void) { return emergency; }
void Protocol_RequestEmergency(void) { emergency = 1U; }
void Protocol_AcknowledgeEmergency(void) { emergency = 0U; }
void Protocol_ResetInput(void) { used = discard = head = tail = 0U; }
void Protocol_Init(void)
{
    Protocol_ResetInput();
    memset(&stats, 0, sizeof(stats));
    emergency = 0U;
    Protocol_UrgentResetISR();
}
/* 严格十进制：角度可带最多两位小数，数值保存为百分之一度。
 * 拒绝NaN、指数、尾随垃圾、溢出及遗漏参数，不使用宽松的atof。 */
static uint8_t number(const char *s, uint8_t angle, int32_t *result)
{
    int32_t whole = 0, fraction = 0, sign = 1;
    uint8_t digits = 0, n = 0;
    if (*s == '-' || *s == '+')
    {
        if (*s == '-') sign = -1;
        s++;
    }
    while (*s >= '0' && *s <= '9')
    {
        if (whole > 10000) return 0;
        whole = whole * 10 + (*s++ - '0');
        digits = 1;
    }
    if (!digits) return 0;
    if (*s == '.' && angle)
    {
        s++;
        while (*s >= '0' && *s <= '9')
        {
            if (n >= 2) return 0;
            fraction = fraction * 10 + (*s++ - '0');
            n++;
        }
        if (!n) return 0;
    }
    if (*s) return 0;
    if (angle)
    {
        if (n == 1) fraction *= 10;
        whole = whole * 100 + fraction;
    }
    *result = whole * sign;
    return 1;
}
static ProtocolCommand parse(char *s)
{
    ProtocolCommand c;
    char *token[5];
    uint8_t count = 1, i;
    memset(&c, 0, sizeof(c));
    token[0] = s;
    for (; *s; s++)
    {
        *s = (char)upper((uint8_t)*s);
        if (*s == ',')
        {
            if (count == 5U) return c;
            *s = 0;
            token[count++] = s + 1;
        }
    }
    if (count == 1U)
    {
        const char *names[] = {"F", "B", "L", "R", "S", "STATUS?", "ESTOP"};
        const ProtocolKind kinds[] = {CMD_FORWARD, CMD_BACK,   CMD_LEFT, CMD_RIGHT,
                                      CMD_STOP,    CMD_STATUS, CMD_ESTOP};
        for (i = 0; i < 7; i++)
            if (!strcmp(token[0], names[i]))
            {
                c.kind = kinds[i];
                return c;
            }
    }
    if (count == 2U)
    {
        if (!strcmp(token[0], "MODE"))
        {
            if (!strcmp(token[1], "MANUAL"))
                c.kind = CMD_MANUAL;
            else if (!strcmp(token[1], "MAP"))
                c.kind = CMD_MAP;
            else if (!strcmp(token[1], "AUTO"))
                c.kind = CMD_AUTO;
            return c;
        }
        if (!strcmp(token[0], "SCAN"))
        {
            if (!strcmp(token[1], "START"))
                c.kind = CMD_SCAN_START;
            else if (!strcmp(token[1], "STOP"))
                c.kind = CMD_SCAN_STOP;
            return c;
        }
        if (!strcmp(token[0], "ESTOP") && !strcmp(token[1], "CLEAR"))
        {
            c.kind = CMD_CLEAR;
            return c;
        }
        if (!strcmp(token[0], "PAN") && number(token[1], 1, &c.value[0]) && c.value[0] >= -18000 &&
            c.value[0] <= 18000)
            c.kind = CMD_PAN;
        if (!strcmp(token[0], "TILT") && number(token[1], 1, &c.value[0]) && c.value[0] >= -4500 &&
            c.value[0] <= 4500)
            c.kind = CMD_TILT;
        if (!strcmp(token[0], "SPEED") && number(token[1], 0, &c.value[0]) && c.value[0] >= 0 &&
            c.value[0] <= CHASSIS_MAX_SPEED_MM_S)
            c.kind = CMD_SPEED;
    }
    if (count == 5U && !strcmp(token[0], "SCANCFG"))
    {
        for (i = 0; i < 4; i++)
            if (!number(token[i + 1], 0, &c.value[i])) return c;
        c.kind = CMD_SCAN_CONFIG;
    }
    return c;
}
void Protocol_Feed(uint8_t b)
{
    if (b == '\r' || b == '\n')
    {
        if (discard)
        {
            stats.bad_lines++;
            used = discard = 0;
            return;
        }
        if (used)
        {
            ProtocolCommand c;
            uint8_t next;
            line[used] = 0;
            c = parse(line);
            next = (uint8_t)((head + 1U) % PROTOCOL_QUEUE_SIZE);
            /* 非法行也入队，以便返回明确ERR；ESTOP不依赖本队列。 */
            if (c.kind == CMD_INVALID) stats.bad_lines++;
            if (next == tail)
                stats.queue_drops++;
            else
            {
                queue[head] = c;
                head = next;
            }
        }
        used = 0;
        return;
    }
    if (discard) return;
    if (b < 32U || b > 126U || used >= PROTOCOL_LINE_SIZE - 1U)
    {
        discard = 1U;
        return;
    }
    line[used++] = (char)b;
}
uint8_t Protocol_Pop(ProtocolCommand *c)
{
    if (!c || head == tail) return 0;
    *c = queue[tail];
    tail = (uint8_t)((tail + 1U) % PROTOCOL_QUEUE_SIZE);
    return 1;
}
void Protocol_GetStats(ProtocolStats *s)
{
    if (s) *s = stats;
}
