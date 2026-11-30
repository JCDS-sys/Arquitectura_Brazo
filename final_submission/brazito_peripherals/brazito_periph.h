#ifndef BRAZITO_PERIPH_H
#define BRAZITO_PERIPH_H

#include <stdint.h>

/* ===================== MECÁNICA ===================== */
#define COUNTS_PER_REV        3576L       /* 3 PPR (CH-N20-3) x 4 (cuadratura) x 298 */
#define SPOOL_DIAM_MM         10L         /* Diámetro del carrete (mm) */

#define TRAVEL_MM_M1          35L         /* Pulgar */
#define TRAVEL_MM_M2          40L         /* Índice y Medio */
#define TRAVEL_MM_M3          42L         /* Anular y Meñique */

#define MM_TO_COUNTS(mm)      (((mm) * COUNTS_PER_REV * 100L) / (314L * SPOOL_DIAM_MM))

/* Direcciones de Cierre (cambia a 0U si algún motor gira al revés) */
#define M1_CLOSE_DIR          1U
#define M2_CLOSE_DIR          1U
#define M3_CLOSE_DIR          1U

/* Signos de Encoders */
#define ENC1_SIGN             1
#define ENC2_SIGN             1
#define ENC3_SIGN             1

/* ===================== CONTROL DE TORQUE Y AGARRE ===================== */
#define CTRL_PERIOD_MS        10U
#define CLOSE_DUTY            999U
#define OPEN_DUTY             999U
#define HOLD_DUTY_MIN         750U        /* Fuerza sostenida en AGAR (550U..900U) */
#define RAMP_STEP             50U
#define BLANKING_MS           300U
#define CLOSE_TIMEOUT_MS      8000U
#define OPEN_TIMEOUT_MS       1800U
#define OPEN_TORQUE_MAX_MA    300L

/* UMBRAL DE TORQUE EN BATERÍA (CH1) */
#define SHUNT_RESISTOR_MOHM   100L        /* Resistencia Shunt R100 (100 mOhm) */
#define TORQUE_LIMIT_TOTAL_MA 380L        /* Disparo de agarre (320L suave .. 500L recio) */

/* RANGO DE BATERÍA 2S */
#define BAT_2S_MIN_MV         6600L       /* 3.3 V por celda = 0% */
#define BAT_2S_MAX_MV         8400L       /* 4.2 V por celda = 100% */

/* ===================== SENSOR DE FLEXIÓN (CODO) ===================== */
#define FLEX_ON               1500        /* < 1500 = Codo doblado (Cerrar mano) */
#define FLEX_OFF              1800        /* > 1800 = Codo estirado (Abrir mano) */

/* ===================== TIPOS Y VARIABLES EXPORTADAS ===================== */
typedef enum { G_OPEN, G_CLOSING, G_HOLD, G_OPENING } gstate_t;

typedef struct {
    uint8_t  id;
    gstate_t state;
    void    (*drive)(uint32_t, uint8_t);
    uint8_t  close_dir;
    int8_t   enc_sign;
    int32_t  close_limit;
    int32_t  pos;
    uint32_t duty;
    uint32_t t_state;
} gripper_t;

extern uint8_t ina3221_addr;
extern int32_t current_ma_total;
extern int32_t bat_2s_mv;

extern gripper_t g1;
extern gripper_t g2;
extern gripper_t g3;

/* ===================== INA3221 Y BATERÍA ===================== */
void INA3221_Init(void);
void INA3221_ReadAll(void);
uint8_t Battery2S_GetPercent(int32_t mv);

/* ===================== MÁQUINA DE ESTADOS DE AGARRE ===================== */
void Gripper_Update(gripper_t *g, int32_t raw, uint8_t is_bent);
const char *GName(gstate_t s);

/* ===================== PANTALLA OLED SSD1306 ===================== */
void OLED_Init(void);
void OLED_ClearBuffer(void);
void OLED_UpdateNextPage(void);
void OLED_PrintStr(uint8_t x, uint8_t page, const char *str);

/* ===================== UTILIDADES DE TEXTO ===================== */
uint8_t PutStr(char *d, uint8_t n, const char *s);
uint8_t PutNum(char *d, uint8_t n, uint32_t v, uint8_t digits);
uint8_t PutSignedNum(char *d, uint8_t n, int32_t v, uint8_t digits);

#endif /* BRAZITO_PERIPH_H */
