#include "brazito_hw.h"

volatile uint32_t systick_ms = 0;
volatile uint32_t i2c_errors = 0;

/* ===================== SYSTICK ===================== */
void SysTick_Handler(void) { systick_ms++; }

void SysTick_Init(void)
{
    SysTick->LOAD = (SYSCLK_HZ / 1000UL) - 1UL;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = systick_ms;
    while ((systick_ms - start) < ms) { }
}

void delay_us(uint32_t us)
{
    for (volatile uint32_t i = 0; i < us * 4U; i++) { }
}

/* ===================== GPIO ===================== */
void GPIO_Init_All(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;

    /* Liberar PB3/PB4 de cualquier función de traza JTAG/SWO */
    DBGMCU->CR &= ~DBGMCU_CR_TRACE_IOEN;

    /* LED PC13 */
    GPIOC->MODER &= ~(3U << (13 * 2));
    GPIOC->MODER |=  (1U << (13 * 2));

    /* PA0, PA1: Encoder 1 (TIM2) -> AF1 */
    GPIOA->MODER  &= ~((3U << (0 * 2)) | (3U << (1 * 2)));
    GPIOA->MODER  |=  ((2U << (0 * 2)) | (2U << (1 * 2)));
    GPIOA->PUPDR  &= ~((3U << (0 * 2)) | (3U << (1 * 2)));
    GPIOA->PUPDR  |=  ((1U << (0 * 2)) | (1U << (1 * 2)));
    GPIOA->AFR[0] &= ~((0xFU << (0 * 4)) | (0xFU << (1 * 4)));
    GPIOA->AFR[0] |=  ((1U << (0 * 4))  | (1U << (1 * 4)));

    /* PB6, PB7: Encoder 2 (TIM4) -> AF2 */
    GPIOB->MODER  &= ~((3U << (6 * 2)) | (3U << (7 * 2)));
    GPIOB->MODER  |=  ((2U << (6 * 2)) | (2U << (7 * 2)));
    GPIOB->PUPDR  &= ~((3U << (6 * 2)) | (3U << (7 * 2)));
    GPIOB->PUPDR  |=  ((1U << (6 * 2)) | (1U << (7 * 2)));
    GPIOB->AFR[0] &= ~((0xFU << (6 * 4)) | (0xFU << (7 * 4)));
    GPIOB->AFR[0] |=  ((2U << (6 * 4))  | (2U << (7 * 4)));

    /* PB3, PB4: Encoder 3 (TIM3) -> AF2 */
    GPIOB->MODER   &= ~((3U << (3 * 2)) | (3U << (4 * 2)));
    GPIOB->MODER   |=  ((2U << (3 * 2)) | (2U << (4 * 2)));
    GPIOB->OSPEEDR |=  ((3U << (3 * 2)) | (3U << (4 * 2)));
    GPIOB->PUPDR   &= ~((3U << (3 * 2)) | (3U << (4 * 2)));
    GPIOB->PUPDR   |=  ((1U << (3 * 2)) | (1U << (4 * 2)));
    GPIOB->AFR[0]  &= ~((0xFU << (3 * 4)) | (0xFU << (4 * 4)));
    GPIOB->AFR[0]  |=  ((2U << (3 * 4))  | (2U << (4 * 4)));

    /* PA2: Botón Bloqueo/Desbloqueo (Pull-Up interno) */
    GPIOA->MODER  &= ~(3U << (2 * 2));
    GPIOA->PUPDR  &= ~(3U << (2 * 2));
    GPIOA->PUPDR  |=  (1U << (2 * 2));

    /* PA4: Sensor Flexión (ADC1_IN4) */
    GPIOA->MODER  |=  (3U << (4 * 2));
    GPIOA->PUPDR  &= ~(3U << (4 * 2));

    /* PA8, PA9, PA10: PWM TIM1 -> AF1 */
    GPIOA->MODER  &= ~((3U << (8 * 2)) | (3U << (9 * 2)) | (3U << (10 * 2)));
    GPIOA->MODER  |=  ((2U << (8 * 2)) | (2U << (9 * 2)) | (2U << (10 * 2)));
    GPIOA->AFR[1] &= ~((0xFU << ((8 - 8) * 4)) | (0xFU << ((9 - 8) * 4)) | (0xFU << ((10 - 8) * 4)));
    GPIOA->AFR[1] |=  ((1U << ((8 - 8) * 4))   | (1U << ((9 - 8) * 4))   | (1U << ((10 - 8) * 4)));

    /* PB8 (SCL), PB9 (SDA): I2C1 Open-Drain -> AF4 */
    GPIOB->MODER  &= ~((3U << (8 * 2)) | (3U << (9 * 2)));
    GPIOB->MODER  |=  ((2U << (8 * 2)) | (2U << (9 * 2)));
    GPIOB->OTYPER |=  ((1U << 8) | (1U << 9));
    GPIOB->OSPEEDR|=  ((3U << (8 * 2)) | (3U << (9 * 2)));
    GPIOB->PUPDR  &= ~((3U << (8 * 2)) | (3U << (9 * 2)));
    GPIOB->PUPDR  |=  ((1U << (8 * 2)) | (1U << (9 * 2)));
    GPIOB->AFR[1] &= ~((0xFU << ((8 - 8) * 4)) | (0xFU << ((9 - 8) * 4)));
    GPIOB->AFR[1] |=  ((4U << ((8 - 8) * 4))   | (4U << ((9 - 8) * 4)));

    /* Pines dirección motores y nSTBY */
    GPIOB->MODER &= ~((3U << (0 * 2))  | (3U << (1 * 2))  | (3U << (10 * 2)) |
                      (3U << (12 * 2)) | (3U << (13 * 2)) | (3U << (14 * 2)) | (3U << (15 * 2)));
    GPIOB->MODER |=  ((1U << (0 * 2))  | (1U << (1 * 2))  | (1U << (10 * 2)) |
                      (1U << (12 * 2)) | (1U << (13 * 2)) | (1U << (14 * 2)) | (1U << (15 * 2)));
}

/* ===================== ADC1 ===================== */
void ADC1_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC1->CR2   = 0; ADC1->CR1 = 0;
    ADC1->SMPR2 = (7U << (4 * 3));
    ADC1->SQR1  = 0; ADC1->SQR3 = 4U;
    ADC1->CR2  |= ADC_CR2_ADON;
    delay_ms(1);
}

uint16_t ADC1_Read(void)
{
    ADC1->CR2 |= ADC_CR2_ADON | ADC_CR2_SWSTART;
    uint32_t t = systick_ms;
    while (!(ADC1->SR & ADC_SR_EOC)) {
        if ((systick_ms - t) > 10U) return 4095U;
    }
    return (uint16_t)(ADC1->DR);
}

/* ===================== ENCODERS ===================== */
void TIM2_Encoder_Init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->CR1   = 0;
    TIM2->SMCR  = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    TIM2->CCMR1 = (1U << TIM_CCMR1_CC1S_Pos) | (0x4U << TIM_CCMR1_IC1F_Pos) |
                  (1U << TIM_CCMR1_CC2S_Pos) | (0x4U << TIM_CCMR1_IC2F_Pos);
    TIM2->CCER  = 0; TIM2->ARR = 0xFFFFFFFFU; TIM2->CNT = 0;
    TIM2->EGR   = TIM_EGR_UG; TIM2->CR1 |= TIM_CR1_CEN;
}

void TIM4_Encoder_Init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    TIM4->CR1   = 0;
    TIM4->SMCR  = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    TIM4->CCMR1 = (1U << TIM_CCMR1_CC1S_Pos) | (0x4U << TIM_CCMR1_IC1F_Pos) |
                  (1U << TIM_CCMR1_CC2S_Pos) | (0x4U << TIM_CCMR1_IC2F_Pos);
    TIM4->CCER  = 0; TIM4->ARR = 0xFFFFU; TIM4->CNT = 0;
    TIM4->EGR   = TIM_EGR_UG; TIM4->CR1 |= TIM_CR1_CEN;
}

void TIM3_Encoder_Init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    TIM3->CR1   = 0;
    TIM3->SMCR  = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    TIM3->CCMR1 = (1U << TIM_CCMR1_CC1S_Pos) | (0x4U << TIM_CCMR1_IC1F_Pos) |
                  (1U << TIM_CCMR1_CC2S_Pos) | (0x4U << TIM_CCMR1_IC2F_Pos);
    TIM3->CCER  = 0; TIM3->ARR = 0xFFFFU; TIM3->CNT = 0;
    TIM3->EGR   = TIM_EGR_UG; TIM3->CR1 |= TIM_CR1_CEN;
}

int32_t Encoder1_Read(void) { return (int32_t)TIM2->CNT; }
int32_t Encoder2_Read(void) { return (int32_t)(int16_t)TIM4->CNT; }
int32_t Encoder3_Read(void) { return (int32_t)(int16_t)TIM3->CNT; }

void Encoder_Reset(uint8_t id)
{
    if (id == 0U)      TIM2->CNT = 0;
    else if (id == 1U) TIM4->CNT = 0;
    else if (id == 2U) TIM3->CNT = 0;
}

/* ===================== TIM1 PWM Y MOTORES ===================== */
void TIM1_PWM_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    TIM1->PSC = PWM_PSC; TIM1->ARR = PWM_ARR;

    TIM1->CCMR1 &= ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC2M);
    TIM1->CCMR1 |=  (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                    (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;

    TIM1->CCMR2 &= ~(TIM_CCMR2_OC3M);
    TIM1->CCMR2 |=  (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;

    TIM1->CCER  |=  TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM1->BDTR  |=  TIM_BDTR_MOE;
    TIM1->CCR1   = 0; TIM1->CCR2 = 0; TIM1->CCR3 = 0;
    TIM1->CR1   |=  TIM_CR1_ARPE; TIM1->EGR = TIM_EGR_UG; TIM1->CR1 |= TIM_CR1_CEN;
}

void Motor_Enable(void) { GPIOB->BSRR = (1U << 10); }

void Motor1_Set(uint32_t duty, uint8_t dir)
{
    if (duty == 0U) { GPIOB->BSRR = (1U << (12 + 16)) | (1U << (13 + 16)); TIM1->CCR1 = 0; return; }
    if (duty > PWM_ARR) duty = PWM_ARR;
    if (dir) { GPIOB->BSRR = (1U << 12) | (1U << (13 + 16)); }
    else     { GPIOB->BSRR = (1U << 13) | (1U << (12 + 16)); }
    TIM1->CCR1 = duty;
}

void Motor2_Set(uint32_t duty, uint8_t dir)
{
    if (duty == 0U) { GPIOB->BSRR = (1U << (14 + 16)) | (1U << (15 + 16)); TIM1->CCR2 = 0; return; }
    if (duty > PWM_ARR) duty = PWM_ARR;
    if (dir) { GPIOB->BSRR = (1U << 14) | (1U << (15 + 16)); }
    else     { GPIOB->BSRR = (1U << 15) | (1U << (14 + 16)); }
    TIM1->CCR2 = duty;
}

void Motor3_Set(uint32_t duty, uint8_t dir)
{
    if (duty == 0U) { GPIOB->BSRR = (1U << (0 + 16)) | (1U << (1 + 16)); TIM1->CCR3 = 0; return; }
    if (duty > PWM_ARR) duty = PWM_ARR;
    if (dir) { GPIOB->BSRR = (1U << 0) | (1U << (1 + 16)); }
    else     { GPIOB->BSRR = (1U << 1) | (1U << (0 + 16)); }
    TIM1->CCR3 = duty;
}

void Motors_Stop(void)
{
    GPIOB->BSRR = (0xFU << (12 + 16)) | (3U << (0 + 16));
    TIM1->CCR1  = 0; TIM1->CCR2 = 0; TIM1->CCR3 = 0;
}

/* ===================== I2C1 ENGINE ===================== */
static void I2C1_ClearBus_GPIO(void)
{
    I2C1->CR1 &= ~I2C_CR1_PE;
    GPIOB->BSRR   = (1U << 8) | (1U << 9);
    GPIOB->OTYPER |= ((1U << 8) | (1U << 9));
    GPIOB->MODER &= ~((3U << (8 * 2)) | (3U << (9 * 2)));
    GPIOB->MODER |=  ((1U << (8 * 2)) | (1U << (9 * 2)));
    delay_us(10);

    for (uint8_t i = 0; i < 9; i++) {
        if (GPIOB->IDR & (1U << 9)) break;
        GPIOB->BSRR = (1U << (8 + 16)); delay_us(5);
        GPIOB->BSRR = (1U << 8);        delay_us(5);
    }

    GPIOB->BSRR = (1U << (8 + 16)); delay_us(5);
    GPIOB->BSRR = (1U << (9 + 16)); delay_us(5);
    GPIOB->BSRR = (1U << 8);        delay_us(5);
    GPIOB->BSRR = (1U << 9);        delay_us(5);

    GPIOB->MODER &= ~((3U << (8 * 2)) | (3U << (9 * 2)));
    GPIOB->MODER |=  ((2U << (8 * 2)) | (2U << (9 * 2)));
}

void I2C1_Init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    I2C1_ClearBus_GPIO();
    I2C1->CR1 |= I2C_CR1_SWRST; delay_us(10); I2C1->CR1 &= ~I2C_CR1_SWRST;
    I2C1->CR1   = 0;
    I2C1->CR2   = 16U;
#if BRAZO_I2C_400KHZ
    I2C1->CCR   = I2C_CCR_FS | 14U;
    I2C1->TRISE = 6U;
#else
    I2C1->CCR   = 80U;
    I2C1->TRISE = 17U;
#endif
    I2C1->CR1  |= I2C_CR1_PE;
}

static void I2C1_Recover(void) { i2c_errors++; I2C1_Init(); }

static void I2C1_WaitStopDone(void)
{
    uint32_t t = systick_ms;
    while (I2C1->CR1 & I2C_CR1_STOP) {
        if ((systick_ms - t) > 1U) { I2C1_Recover(); return; }
    }
}

static void I2C1_ClearAF_Stop(void)
{
    I2C1->SR1 = (uint16_t)~I2C_SR1_AF;
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1_WaitStopDone();
}

static uint8_t I2C1_Start(uint8_t addr, uint8_t rw)
{
    uint32_t t = systick_ms;
    while (I2C1->SR2 & I2C_SR2_BUSY) { if ((systick_ms - t) > 1U) { I2C1_Recover(); return 0; } }
    I2C1->CR1 |= I2C_CR1_START;
    t = systick_ms;
    while (!(I2C1->SR1 & I2C_SR1_SB)) { if ((systick_ms - t) > 1U) { I2C1_Recover(); return 0; } }
    I2C1->DR = (uint8_t)((addr << 1) | rw);
    t = systick_ms;
    while (!(I2C1->SR1 & I2C_SR1_ADDR)) {
        if (I2C1->SR1 & I2C_SR1_AF) { I2C1_ClearAF_Stop(); return 0; }
        if ((systick_ms - t) > 1U)  { I2C1_Recover(); return 0; }
    }
    (void)I2C1->SR1; (void)I2C1->SR2;
    return 1;
}

static uint8_t I2C1_Write_Byte(uint8_t data)
{
    uint32_t t = systick_ms;
    while (!(I2C1->SR1 & I2C_SR1_TXE)) {
        if (I2C1->SR1 & I2C_SR1_AF) { I2C1_ClearAF_Stop(); return 0; }
        if ((systick_ms - t) > 1U)  { I2C1_Recover(); return 0; }
    }
    I2C1->DR = data;
    return 1;
}

static uint8_t I2C1_WaitBTF(void)
{
    uint32_t t = systick_ms;
    while (!(I2C1->SR1 & I2C_SR1_BTF)) {
        if (I2C1->SR1 & I2C_SR1_AF) { I2C1_ClearAF_Stop(); return 0; }
        if ((systick_ms - t) > 1U)  { I2C1_Recover(); return 0; }
    }
    return 1;
}

static void I2C1_Stop(void)
{
    if (!I2C1_WaitBTF()) return;
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1_WaitStopDone();
}

void I2C1_Write(uint8_t addr, uint8_t *data, uint16_t len)
{
    if (!I2C1_Start(addr, 0)) return;
    for (uint16_t i = 0; i < len; i++) { if (!I2C1_Write_Byte(data[i])) return; }
    I2C1_Stop();
}

uint8_t I2C1_Read2Bytes_Safe(uint8_t addr, uint8_t reg, uint8_t *data)
{
    if (!I2C1_Start(addr, 0)) return 0;
    if (!I2C1_Write_Byte(reg)) return 0;
    if (!I2C1_WaitBTF()) return 0;

    uint32_t t = systick_ms;
    I2C1->CR1 |= I2C_CR1_START;
    while (!(I2C1->SR1 & I2C_SR1_SB)) { if ((systick_ms - t) > 1U) { I2C1_Recover(); return 0; } }

    I2C1->DR = (uint8_t)((addr << 1) | 1U);
    t = systick_ms;
    while (!(I2C1->SR1 & I2C_SR1_ADDR)) {
        if (I2C1->SR1 & I2C_SR1_AF) { I2C1_ClearAF_Stop(); return 0; }
        if ((systick_ms - t) > 1U)  { I2C1_Recover(); return 0; }
    }

    I2C1->CR1 &= ~I2C_CR1_ACK;
    I2C1->CR1 |=  I2C_CR1_POS;
    (void)I2C1->SR1; (void)I2C1->SR2;

    t = systick_ms;
    while (!(I2C1->SR1 & I2C_SR1_BTF)) {
        if ((systick_ms - t) > 1U) { I2C1->CR1 &= ~I2C_CR1_POS; I2C1_Recover(); return 0; }
    }

    I2C1->CR1 |= I2C_CR1_STOP;
    data[0] = (uint8_t)I2C1->DR;
    data[1] = (uint8_t)I2C1->DR;
    I2C1_WaitStopDone();
    I2C1->CR1 &= ~I2C_CR1_POS;
    return 1;
}

uint8_t I2C1_Probe(uint8_t addr)
{
    if (!I2C1_Start(addr, 0)) return 0;
    I2C1->CR1 |= I2C_CR1_STOP; I2C1_WaitStopDone();
    return 1;
}
