#ifndef BRAZITO_HW_H
#define BRAZITO_HW_H

#ifndef STM32F401xC
#define STM32F401xC
#endif

#include <stdint.h>
#include "stm32f4xx.h"

/* ===================== RELOJ / FRECUENCIAS ===================== */
#define SYSCLK_HZ             16000000UL  /* HSI 16 MHz */
#define PWM_PSC               0U          /* PWM 16 kHz */
#define PWM_ARR               999U        /* Duty cycle 0..999 */
#define BRAZO_I2C_400KHZ      0           /* 0 = 100 kHz (máxima inmunidad al ruido) */

/* ===================== VARIABLES DE TIEMPO Y BUS ===================== */
extern volatile uint32_t systick_ms;
extern volatile uint32_t i2c_errors;

/* ===================== TIEMPO Y DELAYS ===================== */
void SysTick_Init(void);
void delay_ms(uint32_t ms);
void delay_us(uint32_t us);

/* ===================== PERIFÉRICOS INTERNOS ===================== */
void GPIO_Init_All(void);
void ADC1_Init(void);
uint16_t ADC1_Read(void);

/* ===================== ENCODERS EN CUADRATURA ===================== */
void TIM2_Encoder_Init(void);
void TIM4_Encoder_Init(void);
void TIM3_Encoder_Init(void);
int32_t Encoder1_Read(void);
int32_t Encoder2_Read(void);
int32_t Encoder3_Read(void);
void Encoder_Reset(uint8_t id);

/* ===================== PWM Y DRIVERS TB6612FNG ===================== */
void TIM1_PWM_Init(void);
void Motor_Enable(void);
void Motor1_Set(uint32_t duty, uint8_t dir);
void Motor2_Set(uint32_t duty, uint8_t dir);
void Motor3_Set(uint32_t duty, uint8_t dir);
void Motors_Stop(void);

/* ===================== BUS I2C1 BARE-METAL ===================== */
void I2C1_Init(void);
void I2C1_Write(uint8_t addr, uint8_t *data, uint16_t len);
uint8_t I2C1_Read2Bytes_Safe(uint8_t addr, uint8_t reg, uint8_t *data);
uint8_t I2C1_Probe(uint8_t addr);

#endif /* BRAZITO_HW_H */
