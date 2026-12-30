#include "app_keys.h"
#include "main.h"
#include "mapping_config.h"

static uint8_t raw[3], stable[3], confirm_held, long_sent;
static uint32_t changed[3], confirm_tick;
static const uint16_t pins[3] = {GPIO_PIN_4, GPIO_PIN_3, GPIO_PIN_2};

void AppKeys_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint8_t i;
    __HAL_RCC_GPIOE_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_4 | GPIO_PIN_3 | GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &gpio);
    for (i = 0U; i < 3U; i++)
    {
        raw[i] = stable[i] = 1U;
        changed[i] = HAL_GetTick();
    }
    confirm_held = long_sent = 0U;
}

AppKeyEvent AppKeys_Process(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t i;
    AppKeyEvent event = APP_KEY_NONE;
    for (i = 0U; i < 3U; i++)
    {
        uint8_t sample = HAL_GPIO_ReadPin(GPIOE, pins[i]) == GPIO_PIN_SET ? 1U : 0U;
        if (sample != raw[i])
        {
            raw[i] = sample;
            changed[i] = now;
        }
        if (sample == stable[i] || now - changed[i] < MAP_KEY_DEBOUNCE_MS) continue;
        stable[i] = sample;
        if (i < 2U)
        {
            if (!sample && event == APP_KEY_NONE) event = i == 0U ? APP_KEY_PREVIOUS : APP_KEY_NEXT;
        }
        else if (!sample)
        {
            confirm_tick = now;
            confirm_held = 1U;
            long_sent = 0U;
        }
        else
        {
            /* 长按返回的松手不能再触发短按，否则会误启动另一项功能。 */
            if (confirm_held && !long_sent)
                event = now - confirm_tick >= APP_KEY_BACK_HOLD_MS ? APP_KEY_BACK : APP_KEY_CONFIRM;
            confirm_held = 0U;
        }
    }
    if (confirm_held && !stable[2] && !long_sent && now - confirm_tick >= APP_KEY_BACK_HOLD_MS)
    {
        long_sent = 1U;
        event = APP_KEY_BACK;
    }
    return event;
}
