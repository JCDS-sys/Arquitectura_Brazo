#include "brazito_periph.h"
#include "brazito_hw.h"

static uint8_t oled_addr    = 0x3C;
uint8_t ina3221_addr        = 0x40;
static uint8_t oled_buffer[1024];

int32_t current_ma_total    = 0;
int32_t bat_2s_mv           = 0;

gripper_t g1 = { .id = 0, .state = G_OPEN, .drive = Motor1_Set, .close_dir = M1_CLOSE_DIR, .enc_sign = ENC1_SIGN, .close_limit = MM_TO_COUNTS(TRAVEL_MM_M1) };
gripper_t g2 = { .id = 1, .state = G_OPEN, .drive = Motor2_Set, .close_dir = M2_CLOSE_DIR, .enc_sign = ENC2_SIGN, .close_limit = MM_TO_COUNTS(TRAVEL_MM_M2) };
gripper_t g3 = { .id = 2, .state = G_OPEN, .drive = Motor3_Set, .close_dir = M3_CLOSE_DIR, .enc_sign = ENC3_SIGN, .close_limit = MM_TO_COUNTS(TRAVEL_MM_M3) };

/* ===================== INA3221 ===================== */
static uint8_t INA3221_ScanAddress(void)
{
    for (uint8_t a = 0x40; a <= 0x43; a++) {
        if (I2C1_Probe(a)) return a;
    }
    return 0x40;
}

void INA3221_Init(void)
{
    ina3221_addr = INA3221_ScanAddress();
    uint8_t pkt[3];
    pkt[0] = 0x00; pkt[1] = 0x80; pkt[2] = 0x00; I2C1_Write(ina3221_addr, pkt, 3); delay_ms(5);
    pkt[0] = 0x00; pkt[1] = 0x71; pkt[2] = 0x27; I2C1_Write(ina3221_addr, pkt, 3); delay_ms(2);
    pkt[0] = 0x0F; pkt[1] = 0x00; pkt[2] = 0x00; I2C1_Write(ina3221_addr, pkt, 3);
}

void INA3221_ReadAll(void)
{
    uint8_t buf[2];

    if (I2C1_Read2Bytes_Safe(ina3221_addr, 0x01, buf)) {
        int16_t raw_shunt = (int16_t)((buf[0] << 8) | buf[1]);
        raw_shunt >>= 3;
        int32_t ma = ((int32_t)raw_shunt * 40) / SHUNT_RESISTOR_MOHM;
        if (ma < 0) ma = -ma;
        current_ma_total = ma;
    } else {
        current_ma_total = 0;
    }

    if (I2C1_Read2Bytes_Safe(ina3221_addr, 0x02, buf)) {
        int16_t raw_bus = (int16_t)((buf[0] << 8) | buf[1]);
        bat_2s_mv = (int32_t)(raw_bus >> 3) * 8;
        if (bat_2s_mv < 0) bat_2s_mv = 0;
    }
}

uint8_t Battery2S_GetPercent(int32_t mv)
{
    if (mv <= BAT_2S_MIN_MV) return 0U;
    if (mv >= BAT_2S_MAX_MV) return 100U;
    return (uint8_t)(((mv - BAT_2S_MIN_MV) * 100L) / (BAT_2S_MAX_MV - BAT_2S_MIN_MV));
}

/* ===================== MÁQUINA DE ESTADOS ===================== */
static uint32_t Ramp(uint32_t cur, uint32_t target)
{
    if (cur + RAMP_STEP <= target) return cur + RAMP_STEP;
    if (cur >= target + RAMP_STEP) return cur - RAMP_STEP;
    return target;
}

static void G_SetState(gripper_t *g, gstate_t s)
{
    g->state = s; g->t_state = systick_ms; g->duty = 0U; g->drive(0U, g->close_dir);
}

void Gripper_Update(gripper_t *g, int32_t raw, uint8_t is_bent)
{
    g->pos     = (int32_t)g->enc_sign * raw;
    uint32_t t = systick_ms - g->t_state;

    switch (g->state) {
    case G_OPEN:
        g->duty = 0U; g->drive(0U, g->close_dir);
        if (is_bent) { Encoder_Reset(g->id); g->pos = 0; G_SetState(g, G_CLOSING); }
        break;

    case G_CLOSING:
        if (!is_bent) { G_SetState(g, G_OPENING); break; }
        if (t < 20U)  { g->drive(0U, g->close_dir); break; }

        uint32_t target_close = ((g->close_limit - g->pos) < 200) ? 550U : CLOSE_DUTY;
        g->duty = Ramp(g->duty, target_close);
        g->drive(g->duty, g->close_dir);

        if ((t > BLANKING_MS && current_ma_total >= TORQUE_LIMIT_TOTAL_MA) ||
            g->pos >= g->close_limit || t > CLOSE_TIMEOUT_MS) {
            G_SetState(g, G_HOLD);
        }
        break;

    case G_HOLD:
        if (!is_bent) { G_SetState(g, G_OPENING); break; }
        g->duty = HOLD_DUTY_MIN;
        g->drive(g->duty, g->close_dir);
        break;

    case G_OPENING:
        if (is_bent) { G_SetState(g, G_CLOSING); break; }
        uint32_t target_open = (g->pos < 150) ? 600U : OPEN_DUTY;
        g->duty = Ramp(g->duty, target_open);
        g->drive(g->duty, (g->close_dir == 1U) ? 0U : 1U);

        if ((t > 200U && g->pos <= -80) ||
            (t > BLANKING_MS && current_ma_total >= OPEN_TORQUE_MAX_MA) ||
            t > OPEN_TIMEOUT_MS) {
            Encoder_Reset(g->id);
            G_SetState(g, G_OPEN);
        }
        break;
    }
}

const char *GName(gstate_t s)
{
    switch (s) {
        case G_OPEN:    return "REPO";
        case G_CLOSING: return "CIER";
        case G_HOLD:    return "AGAR";
        default:        return "ABRE";
    }
}

/* ===================== OLED SSD1306 ===================== */
static uint8_t OLED_ScanAddress(void)
{
    if (I2C1_Probe(0x3C)) return 0x3C;
    if (I2C1_Probe(0x3D)) return 0x3D;
    return 0;
}

static void OLED_Cmd(uint8_t cmd) { uint8_t buf[2] = {0x00, cmd}; I2C1_Write(oled_addr, buf, 2); }
void OLED_ClearBuffer(void) { for (uint16_t i = 0; i < 1024; i++) oled_buffer[i] = 0x00; }

static void OLED_ClearHardwareVRAM(void)
{
    for (uint8_t page = 0; page < 8; page++) {
        OLED_Cmd((uint8_t)(0xB0 + page)); OLED_Cmd(0x00); OLED_Cmd(0x10);
        uint8_t chunk[129]; chunk[0] = 0x40;
        for (uint16_t col = 0; col < 128; col++) chunk[col + 1] = 0x00;
        I2C1_Write(oled_addr, chunk, 129);
    }
}

void OLED_Init(void)
{
    uint8_t detected = OLED_ScanAddress();
    oled_addr = (detected == 0U) ? 0x3C : detected;

    delay_ms(100); OLED_Cmd(0xAE); OLED_Cmd(0x20); OLED_Cmd(0x02);
    OLED_Cmd(0xB0); OLED_Cmd(0xC8); OLED_Cmd(0x00); OLED_Cmd(0x10);
    OLED_Cmd(0x40); OLED_Cmd(0x81); OLED_Cmd(0xCF); OLED_Cmd(0xA1);
    OLED_Cmd(0xA6); OLED_Cmd(0xA8); OLED_Cmd(0x3F); OLED_Cmd(0xA4);
    OLED_Cmd(0xD3); OLED_Cmd(0x00); OLED_Cmd(0xD5); OLED_Cmd(0x80);
    OLED_Cmd(0xD9); OLED_Cmd(0xF1); OLED_Cmd(0xDA); OLED_Cmd(0x12);
    OLED_Cmd(0xDB); OLED_Cmd(0x40); OLED_Cmd(0x8D); OLED_Cmd(0x14);
    OLED_ClearHardwareVRAM(); OLED_ClearBuffer(); OLED_Cmd(0xAF);
    delay_ms(100);
}

void OLED_UpdateNextPage(void)
{
    static uint8_t page = 0;
    OLED_Cmd((uint8_t)(0xB0 + page)); OLED_Cmd(0x00); OLED_Cmd(0x10);
    uint8_t chunk[129]; chunk[0] = 0x40;
    for (uint16_t col = 0; col < 128; col++) chunk[col + 1] = oled_buffer[page * 128 + col];
    I2C1_Write(oled_addr, chunk, 129);
    page = (uint8_t)((page + 1U) & 7U);
}

#define G5(a,b,c,d,e) {a,b,c,d,e}
static const uint8_t font5x7[][5] = {
    G5(0x00,0x00,0x00,0x00,0x00), G5(0x00,0x00,0x5F,0x00,0x00), G5(0x00,0x07,0x00,0x07,0x00),
    G5(0x14,0x7F,0x14,0x7F,0x14), G5(0x24,0x2A,0x7F,0x2A,0x12), G5(0x23,0x13,0x08,0x64,0x62),
    G5(0x36,0x49,0x55,0x22,0x50), G5(0x00,0x05,0x03,0x00,0x00), G5(0x00,0x1C,0x22,0x41,0x00),
    G5(0x00,0x41,0x22,0x1C,0x00), G5(0x14,0x08,0x3E,0x08,0x14), G5(0x08,0x08,0x3E,0x08,0x08),
    G5(0x00,0x50,0x30,0x00,0x00), G5(0x08,0x08,0x08,0x08,0x08), G5(0x00,0x60,0x60,0x00,0x00),
    G5(0x20,0x10,0x08,0x04,0x02), G5(0x3E,0x51,0x49,0x45,0x3E), G5(0x00,0x42,0x7F,0x40,0x00),
    G5(0x42,0x61,0x51,0x49,0x46), G5(0x21,0x41,0x45,0x4B,0x31), G5(0x18,0x14,0x12,0x7F,0x10),
    G5(0x27,0x45,0x45,0x45,0x39), G5(0x3C,0x4A,0x49,0x49,0x30), G5(0x01,0x71,0x09,0x05,0x03),
    G5(0x36,0x49,0x49,0x49,0x36), G5(0x06,0x49,0x49,0x29,0x1E), G5(0x00,0x36,0x36,0x00,0x00),
    G5(0x00,0x56,0x36,0x00,0x00), G5(0x08,0x14,0x22,0x41,0x00), G5(0x14,0x14,0x14,0x14,0x14),
    G5(0x00,0x41,0x22,0x14,0x08), G5(0x02,0x01,0x51,0x09,0x06), G5(0x32,0x49,0x79,0x41,0x3E),
    G5(0x7E,0x11,0x11,0x11,0x7E), G5(0x7F,0x49,0x49,0x49,0x36), G5(0x3E,0x41,0x41,0x41,0x22),
    G5(0x7F,0x41,0x41,0x22,0x1C), G5(0x7F,0x49,0x49,0x49,0x41), G5(0x7F,0x09,0x09,0x09,0x01),
    G5(0x3E,0x41,0x49,0x49,0x7A), G5(0x7F,0x08,0x08,0x08,0x7F), G5(0x00,0x41,0x7F,0x41,0x00),
    G5(0x20,0x40,0x41,0x3F,0x01), G5(0x7F,0x08,0x14,0x22,0x41), G5(0x7F,0x40,0x40,0x40,0x40),
    G5(0x7F,0x02,0x0C,0x02,0x7F), G5(0x7F,0x04,0x08,0x10,0x7F), G5(0x3E,0x41,0x41,0x41,0x3E),
    G5(0x7F,0x09,0x09,0x09,0x06), G5(0x3E,0x41,0x51,0x21,0x5E), G5(0x7F,0x09,0x19,0x29,0x46),
    G5(0x46,0x49,0x49,0x49,0x31), G5(0x01,0x01,0x7F,0x01,0x01), G5(0x3F,0x40,0x40,0x40,0x3F),
    G5(0x1F,0x20,0x40,0x20,0x1F), G5(0x3F,0x40,0x38,0x40,0x3F), G5(0x63,0x14,0x08,0x14,0x63),
    G5(0x07,0x08,0x70,0x08,0x07), G5(0x61,0x51,0x49,0x45,0x43)
};

static void OLED_DrawChar(uint8_t x, uint8_t page, char c)
{
    if (x > 122 || page > 7) return;
    uint8_t idx = 0;
    if (c >= ' ' && c <= 'Z') idx = (uint8_t)(c - ' ');
    else if (c >= 'a' && c <= 'z') idx = (uint8_t)(c - 'a' + 'A' - ' ');
    for (uint8_t i = 0; i < 5; i++) oled_buffer[page * 128 + x + i] = font5x7[idx][i];
    oled_buffer[page * 128 + x + 5] = 0x00;
}

void OLED_PrintStr(uint8_t x, uint8_t page, const char *str)
{
    while (*str && x < 122) { OLED_DrawChar(x, page, *str++); x += 6; }
}

/* ===================== UTILIDADES DE TEXTO ===================== */
uint8_t PutStr(char *d, uint8_t n, const char *s) { while (*s) d[n++] = *s++; return n; }

uint8_t PutNum(char *d, uint8_t n, uint32_t v, uint8_t digits)
{
    for (int8_t i = (int8_t)digits - 1; i >= 0; i--) {
        d[n + (uint8_t)i] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    return (uint8_t)(n + digits);
}

uint8_t PutSignedNum(char *d, uint8_t n, int32_t v, uint8_t digits)
{
    if (v < 0) { d[n++] = '-'; v = -v; } else { d[n++] = '+'; }
    return PutNum(d, n, (uint32_t)v, digits);
}
