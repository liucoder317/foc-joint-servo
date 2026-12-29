#include "bsp_encoder.h"

#include "board_cfg.h"
#include "main.h"

#include <stddef.h>

/* 170 MHz 系统时钟下 DWT 周期换算与 KTH7823 SPI Mode 3 精确延时参数：
 * 1 cycle = 5.882 ns；T_H >= 120 ns -> >= 25 cycles (147 ns)；
 * T_pause > 150 ns -> >= 35 cycles (206 ns)。 */
#define BSP_ENC_CYCLES_PER_US (170UL)
#define BSP_ENC_SPI_TH_CYCLES (25UL)
#define BSP_ENC_SPI_TPAUSE_CYCLES (35UL)
#define BSP_ENC_SPI_MAX_TIMEOUT_US (100000UL)

/* TIM4 输入滤波系数：CKD=DIV1 下 Filter=6 对应 fDTS/4, N=6 -> 0.141 us 数字消抖 */
#define BSP_ENC_TIM4_IC_FILTER (6UL)

/* SPI1 波特率分频：BR[2:0] = 6 -> fPCLK2 / 128 = 170 MHz / 128 = 1.328125 MHz */
#define BSP_ENC_SPI1_BR_DIV128 (6UL)

/* SPI1 16-bit 数据长度编码：DS[3:0] = 15 (0b1111) */
#define BSP_ENC_SPI1_DS_16BIT (15UL)

static bool s_enc_inited = false;
static uint32_t s_last_cs_high_cyc = 0U;

/* 使能 Cortex-M4 DWT 周期计数器供 SPI 时序与高精度测时使用 */
static void bsp_enc_enable_dwt(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* 有界 DWT 周期延时：正常 170 MHz 下每轮循环至少数个周期，绝不提前退出；
 * 若 DWT->CYCCNT 停摆（恒定不变），则在有限迭代后安全退出并返回 false，杜绝死等。 */
static bool bsp_enc_delay_cycles_checked(uint32_t cycles)
{
    const uint32_t start = DWT->CYCCNT;
    const uint32_t max_spin = (cycles * 8U) + 64U;
    uint32_t spin = 0U;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
        spin++;
        if (spin >= max_spin)
        {
            return false;
        }
    }
    return true;
}

/* 拉低 PA4 软件片选（ENC_CS）启动 SPI 帧传输 */
static inline void bsp_enc_cs_low(void)
{
    GPIOA->BSRR = ((uint32_t)GPIO_PIN_4 << 16U);
}

/* 拉高 PA4 软件片选（ENC_CS）结束 SPI 帧并记录释放周期供帧间隔保护 */
static inline void bsp_enc_cs_high(void)
{
    GPIOA->BSRR = (uint32_t)GPIO_PIN_4;
    s_last_cs_high_cyc = DWT->CYCCNT;
}

bool BSP_Encoder_Init(void)
{
    /* 1. 强校验 UCPD 死电池下拉关闭（防 PA9/PA10 高电平时拉通 PB4/PB6 内部 5.1 kOhm 下拉） */
    if ((PWR->CR3 & PWR_CR3_UCPD_DBDIS) == 0U)
    {
        HAL_PWREx_DisableUCPDDeadBattery();
        if ((PWR->CR3 & PWR_CR3_UCPD_DBDIS) == 0U)
        {
            s_enc_inited = false;
            return false;
        }
    }

    bsp_enc_enable_dwt();

    /* 2. 开启 GPIOA / GPIOB / TIM4 / SPI1 时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();

    /* 3. 配置 PA4 (ENC_CS，先预置高电平再切推挽输出，全线 NOPULL) */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 4. 配置 PB8 (ENC_Z 输入，仅诊断观测，NOPULL) */
    gpio.Pin = GPIO_PIN_8;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 5. 配置 PB6 / PB7 -> TIM4_CH1 / TIM4_CH2 (AF2，显式 NOPULL) */
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 6. 配置 PB3 / PB4 / PB5 -> SPI1_SCK / MISO / MOSI (AF5，显式 NOPULL) */
    gpio.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 7. 配置 TIM4 4 倍频正交编码器模式：ARR = 0xFFFF，CKD = DIV1，IC1F/IC2F = 6，禁 Z 清零 */
    TIM4->CR1 = 0U;
    TIM4->PSC = 0U;
    TIM4->ARR = 0xFFFFU;
    TIM4->CNT = 0U;
    TIM4->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1; /* Encoder Mode 3: TI1 & TI2 */
    TIM4->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 |
                  (BSP_ENC_TIM4_IC_FILTER << TIM_CCMR1_IC1F_Pos) |
                  (BSP_ENC_TIM4_IC_FILTER << TIM_CCMR1_IC2F_Pos);
    TIM4->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E; /* Rising edge, non-inverted */
    TIM4->EGR = TIM_EGR_UG;
    TIM4->SR = 0U;
    TIM4->CR1 = TIM_CR1_CEN;

    /* 8. 配置 SPI1：主机、Mode 3 (CPOL=1, CPHA=1)、16-bit、MSB First、/128 (1.328 MHz)、软件 NSS */
    SPI1->CR1 = 0U;
    SPI1->CR2 = (BSP_ENC_SPI1_DS_16BIT << SPI_CR2_DS_Pos); /* FRXTH=0 -> 16-bit RXNE */
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
                SPI_CR1_CPOL | SPI_CR1_CPHA |
                (BSP_ENC_SPI1_BR_DIV128 << SPI_CR1_BR_Pos);
    SPI1->CR1 |= SPI_CR1_SPE;

    s_last_cs_high_cyc = DWT->CYCCNT;
    s_enc_inited = true;
    return true;
}

uint16_t BSP_Encoder_ReadAbzCnt(void)
{
    return (uint16_t)(TIM4->CNT & 0xFFFFU);
}

void BSP_Encoder_WriteAbzCnt(uint16_t cnt)
{
    TIM4->CNT = (uint32_t)cnt;
}

bool BSP_Encoder_ReadZPin(void)
{
    return (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8) == GPIO_PIN_SET);
}

bool BSP_Encoder_ReadSpiRaw(uint16_t *out_raw, uint32_t timeout_us)
{
    if (!s_enc_inited || (out_raw == NULL) || (timeout_us == 0U))
    {
        return false;
    }

    uint32_t clamped_us = (timeout_us > BSP_ENC_SPI_MAX_TIMEOUT_US)
                              ? BSP_ENC_SPI_MAX_TIMEOUT_US
                              : timeout_us;
    const uint32_t timeout_cyc = clamped_us * BSP_ENC_CYCLES_PER_US;
    const uint32_t t0_ms = HAL_GetTick();
    const uint32_t timeout_ms = (clamped_us / 1000U) + 2U;

    /* 保证与上一帧 CS 拉高之间的最小间隔 T_pause > 150 ns (>= 35 cycles)，并防 DWT 停摆死等 */
    {
        const uint32_t max_pause_spin = (BSP_ENC_SPI_TPAUSE_CYCLES * 8U) + 64U;
        uint32_t pause_spin = 0U;
        while ((uint32_t)(DWT->CYCCNT - s_last_cs_high_cyc) < BSP_ENC_SPI_TPAUSE_CYCLES)
        {
            pause_spin++;
            if ((pause_spin >= max_pause_spin) || ((HAL_GetTick() - t0_ms) >= timeout_ms))
            {
                return false;
            }
        }
    }

    /* 清空残留 RX FIFO 与 OVR 标志（严格使用 16 位指针访问 DR，加 4 次上限防硬件异常卡死） */
    volatile uint16_t *const spi_dr16 = (volatile uint16_t *)&SPI1->DR;
    for (uint32_t drain = 0U; (drain < 4U) && ((SPI1->SR & SPI_SR_FRLVL) != 0U); drain++)
    {
        (void)(*spi_dr16);
    }
    if ((SPI1->SR & SPI_SR_OVR) != 0U)
    {
        (void)(*spi_dr16);
        (void)SPI1->SR;
    }

    const uint32_t t0 = DWT->CYCCNT;
    bsp_enc_cs_low();
    if (!bsp_enc_delay_cycles_checked(BSP_ENC_SPI_TH_CYCLES))
    {
        bsp_enc_cs_high();
        return false;
    }

    while ((SPI1->SR & SPI_SR_TXE) == 0U)
    {
        if (((uint32_t)(DWT->CYCCNT - t0) >= timeout_cyc) ||
            ((HAL_GetTick() - t0_ms) >= timeout_ms))
        {
            bsp_enc_cs_high();
            return false;
        }
    }

    /* 严格 16 位写 DR：发送单帧 0x0000（16 个 SCK 脉冲），避免 32 位打包发两帧 */
    *spi_dr16 = 0x0000U;

    while ((SPI1->SR & SPI_SR_RXNE) == 0U)
    {
        if (((uint32_t)(DWT->CYCCNT - t0) >= timeout_cyc) ||
            ((HAL_GetTick() - t0_ms) >= timeout_ms))
        {
            bsp_enc_cs_high();
            return false;
        }
    }

    const uint16_t rx_raw = *spi_dr16;

    while ((SPI1->SR & SPI_SR_BSY) != 0U)
    {
        if (((uint32_t)(DWT->CYCCNT - t0) >= timeout_cyc) ||
            ((HAL_GetTick() - t0_ms) >= timeout_ms))
        {
            bsp_enc_cs_high();
            return false;
        }
    }

    const bool hold_ok = bsp_enc_delay_cycles_checked(BSP_ENC_SPI_TH_CYCLES);
    bsp_enc_cs_high();

    if (!hold_ok ||
        ((uint32_t)(DWT->CYCCNT - t0) >= timeout_cyc) ||
        ((HAL_GetTick() - t0_ms) >= timeout_ms))
    {
        return false;
    }

    *out_raw = rx_raw;
    return true;
}

uint32_t BSP_Encoder_GetCycles(void)
{
    return DWT->CYCCNT;
}
