#include "delay.h"
#include "main.h"
#include <stdint.h>

static uint32_t fac_us = 0;  // us 延时倍乘数

/**
  * @brief  初始化延时函数
  * @note   必须在 SystemCoreClock 更新后调用（即 SystemClock_Config() 之后）
  */
void delay_init(void)
{
    // 1. 配置SysTick时钟源为HCLK + 使能SysTick定时器
    SysTick->CTRL |= SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    
    // 2. 设置LOAD为24位最大值（0xFFFFFF），确保SysTick可循环计数
    SysTick->LOAD = 0xFFFFFF;
    
    // 3. 计算每微秒对应的 tick 数
    fac_us = SystemCoreClock / 1000000U;
}

/**
  * @brief  微秒级延时
  * @param  us 延时时间，单位: 微秒（最大约59.6秒，取决于SystemCoreClock）
  */
void delay_us(uint32_t us)
{
    uint32_t ticks = us * fac_us;
    // 加volatile：强制读取实时寄存器值，防止编译器优化
    volatile uint32_t start = SysTick->VAL;
    volatile uint32_t reload = SysTick->LOAD + 1;  // 一个周期的总计数
    volatile uint32_t elapsed = 0;

    while (elapsed < ticks)
    {
        volatile uint32_t now = SysTick->VAL;
        uint32_t diff = (start >= now) ? (start - now) : (start + reload - now);
        elapsed += diff;
        start = now;
    }
}

/**
  * @brief  毫秒级延时
  * @param  ms 延时时间，单位: 毫秒（最大约59652毫秒，即59.6秒）
  */
void delay_ms(uint32_t ms)
{
    while (ms--)
    {
        delay_us(1000);
    }
}
