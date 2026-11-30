/* ============================================================
 *  MANO 3D - BRAZITO (Arquitectura Modular .h / .c)
 *  - STM32F401CCU6 (Black Pill) - Bare-Metal (100% Registros)
 * ============================================================ */

#include "brazito_hw.h"
#include "brazito_periph.h"

int main(void)
{
    SysTick_Init();
    GPIO_Init_All();
    ADC1_Init();
    TIM1_PWM_Init();
    TIM2_Encoder_Init();
    TIM4_Encoder_Init();
    TIM3_Encoder_Init();

    I2C1_Init();
    INA3221_Init();

    Motors_Stop();
    Motor_Enable();
    OLED_Init();

    uint8_t  system_enabled = 1U;
    uint8_t  btn_cnt        = 0U;
    uint8_t  btn_latched    = 0U;
    uint8_t  is_bent        = 0U;
    int32_t  flex_f         = (int32_t)ADC1_Read();

    uint32_t last_ctrl = systick_ms;
    uint32_t last_page = systick_ms;
    uint32_t last_ui   = systick_ms;

    while (1)
    {
        /* 1. Lazo de control (cada 10 ms) */
        if ((systick_ms - last_ctrl) >= CTRL_PERIOD_MS)
        {
            last_ctrl = systick_ms;
            INA3221_ReadAll();

            uint8_t btn = (GPIOA->IDR & (1U << 2)) ? 0U : 1U;
            if (btn) { if (btn_cnt < 255U) btn_cnt++; }
            else     { btn_cnt = 0U; btn_latched = 0U; }

            if (btn_cnt >= 3U && !btn_latched) {
                btn_latched = 1U;
                system_enabled ^= 1U;
            }

            flex_f += ((int32_t)ADC1_Read() - flex_f) / 4;
            if (flex_f < FLEX_ON)       is_bent = 1U;
            else if (flex_f > FLEX_OFF) is_bent = 0U;

            if (!system_enabled) is_bent = 0U;

            Gripper_Update(&g1, Encoder1_Read(), is_bent);
            Gripper_Update(&g2, Encoder2_Read(), is_bent);
            Gripper_Update(&g3, Encoder3_Read(), is_bent);
        }

        /* 2. Refresco OLED por página (cada 20 ms) */
        if ((systick_ms - last_page) >= 20U)
        {
            last_page = systick_ms;
            OLED_UpdateNextPage();
        }

        /* 3. Actualización de telemetría OLED (cada 100 ms) */
        if ((systick_ms - last_ui) >= 100U)
        {
            last_ui = systick_ms;
            char l[24];
            uint8_t n;
            uint8_t bat_pct = Battery2S_GetPercent(bat_2s_mv);

            OLED_ClearBuffer();

            /* Línea 0: Estado del sistema */
            n = 0U; n = PutStr(l, n, system_enabled ? "SIS: HABILITADO" : "SIS: BLOQUEADO"); l[n] = '\0';
            OLED_PrintStr(0, 0, l);

            /* Línea 1: Sensor de flexión */
            n = 0U; n = PutStr(l, n, "FLX:"); n = PutNum(l, n, (uint32_t)flex_f, 4U);
            n = PutStr(l, n, is_bent ? " [DOBL]" : " [ESTI]"); l[n] = '\0';
            OLED_PrintStr(0, 1, l);

            /* Línea 2: Encoders en vivo */
            n = 0U; n = PutStr(l, n, "E");
            n = PutSignedNum(l, n, g1.pos, 4U); n = PutStr(l, n, " ");
            n = PutSignedNum(l, n, g2.pos, 4U); n = PutStr(l, n, " ");
            n = PutSignedNum(l, n, g3.pos, 4U); l[n] = '\0';
            OLED_PrintStr(0, 2, l);

            /* Línea 3: Estado de cada grupo de dedos */
            n = 0U;
            n = PutStr(l, n, "M1:"); n = PutStr(l, n, GName(g1.state));
            n = PutStr(l, n, " M2:"); n = PutStr(l, n, GName(g2.state));
            n = PutStr(l, n, " M3:"); n = PutStr(l, n, GName(g3.state)); l[n] = '\0';
            OLED_PrintStr(0, 3, l);

            /* Línea 5: Corriente total en Batería (CH1) y dirección detectada */
            n = 0U; n = PutStr(l, n, "ITOT:"); n = PutNum(l, n, (uint32_t)current_ma_total, 4U);
            n = PutStr(l, n, "mA A:"); n = PutNum(l, n, (uint32_t)ina3221_addr, 2U); l[n] = '\0';
            OLED_PrintStr(0, 5, l);

            /* Línea 7: Voltaje directo de Batería 2S y porcentaje */
            n = 0U; n = PutStr(l, n, "BAT:");
            n = PutNum(l, n, (uint32_t)(bat_2s_mv / 1000), 1U); n = PutStr(l, n, ".");
            n = PutNum(l, n, (uint32_t)((bat_2s_mv % 1000) / 10), 2U); n = PutStr(l, n, "V ");
            n = PutNum(l, n, (uint32_t)bat_pct, 3U); n = PutStr(l, n, "%"); l[n] = '\0';
            OLED_PrintStr(0, 7, l);

            GPIOC->ODR ^= (1U << 13);
        }
    }
}
