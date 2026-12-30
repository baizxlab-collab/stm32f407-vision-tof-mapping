#include "tb6612.h"
#include "chassis_config.h"
#include "main.h"
static TIM_HandleTypeDef motor_timer;
static volatile uint8_t gpio_ready, pwm_ready;
void TB6612_CutoffISR(void)
{
    if (gpio_ready) HAL_GPIO_WritePin(GPIOG, GPIO_PIN_15, GPIO_PIN_RESET);
    if (pwm_ready)
    {
        __HAL_TIM_SET_COMPARE(&motor_timer, TIM_CHANNEL_1, 0U);
        __HAL_TIM_SET_COMPARE(&motor_timer, TIM_CHANNEL_2, 0U);
    }
}
void TB6612_EarlySafeInit(void)
{
    GPIO_InitTypeDef gpio = {0};
    /* 建议实物STBY加10k下拉，让复位阶段也关闭驱动。 */
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET);
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOG, &gpio);
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOD, &gpio);
    gpio_ready = 1U;
    TB6612_CutoffISR();
}
uint8_t TB6612_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef channel = {0};
    uint32_t clock, counts;
    TB6612_EarlySafeInit();
    pwm_ready = 0U;
    __HAL_RCC_TIM9_CLK_ENABLE();
    /* APB2分频不为1时，TIM9时钟为PCLK2的两倍；当前168MHz。 */
    clock = HAL_RCC_GetPCLK2Freq();
    if (clock != HAL_RCC_GetHCLKFreq()) clock *= 2U;
    counts = clock / CHASSIS_PWM_HZ;
    if (counts < 2U || counts > 65536U) return 0U;
    motor_timer.Instance = TIM9;
    motor_timer.Init.Prescaler = 0U;
    motor_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    motor_timer.Init.Period = counts - 1U;
    motor_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    motor_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&motor_timer) != HAL_OK) return 0U;
    channel.OCMode = TIM_OCMODE_PWM1;
    channel.Pulse = 0U;
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;
    channel.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&motor_timer, &channel, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&motor_timer, &channel, TIM_CHANNEL_2) != HAL_OK)
        return 0U;
    __HAL_TIM_ENABLE_OCxPRELOAD(&motor_timer, TIM_CHANNEL_1);
    __HAL_TIM_ENABLE_OCxPRELOAD(&motor_timer, TIM_CHANNEL_2);
    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF3_TIM9;
    HAL_GPIO_Init(GPIOE, &gpio);
    pwm_ready = 1U;
    if (HAL_TIM_PWM_Start(&motor_timer, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&motor_timer, TIM_CHANNEL_2) != HAL_OK)
    {
        TB6612_CutoffISR();
        pwm_ready = 0U;
        return 0U;
    }
    TB6612_CutoffISR();
    return 1U;
}
static void channel_direction(GPIO_TypeDef *port, int16_t duty)
{
    HAL_GPIO_WritePin(port, GPIO_PIN_6, duty > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(port, GPIO_PIN_7, duty < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
void TB6612_Apply(int16_t left, int16_t right)
{
    uint32_t l, r;
    if (!pwm_ready) return;
    if (left > CHASSIS_MAX_DUTY_PERMILLE) left = CHASSIS_MAX_DUTY_PERMILLE;
    if (left < -CHASSIS_MAX_DUTY_PERMILLE) left = -CHASSIS_MAX_DUTY_PERMILLE;
    if (right > CHASSIS_MAX_DUTY_PERMILLE) right = CHASSIS_MAX_DUTY_PERMILLE;
    if (right < -CHASSIS_MAX_DUTY_PERMILLE) right = -CHASSIS_MAX_DUTY_PERMILLE;
    left *= CHASSIS_LEFT_POLARITY;
    right *= CHASSIS_RIGHT_POLARITY;
    /* 上层先降为0再等待换向间隔；配置方向时短暂关STBY。 */
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_15, GPIO_PIN_RESET);
    channel_direction(GPIOG, left);
    channel_direction(GPIOD, right);
    l = (uint32_t)(left < 0 ? -left : left) * (motor_timer.Init.Period + 1U) / 1000U;
    r = (uint32_t)(right < 0 ? -right : right) * (motor_timer.Init.Period + 1U) / 1000U;
    __HAL_TIM_SET_COMPARE(&motor_timer, TIM_CHANNEL_1, l);
    __HAL_TIM_SET_COMPARE(&motor_timer, TIM_CHANNEL_2, r);
    if (left || right) HAL_GPIO_WritePin(GPIOG, GPIO_PIN_15, GPIO_PIN_SET);
}
