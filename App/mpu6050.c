#include "mpu6050.h"
#include "config.h"
#include "tim.h"

/* PB4/PB3 are not a hardware I2C pair. Both lines need pull-ups. */
#define SDA GPIO_PIN_3
#define SCL GPIO_PIN_4
#define ADDR (0x68U << 1)

static void pause_bus(void)
{
    uint16_t start = (uint16_t)TIM3->CNT;
    while ((uint16_t)(TIM3->CNT - start) < 3U) { }
}

static void line(uint16_t pin, int high)
{
    GPIOB->BSRR = high ? pin : (uint32_t)pin << 16;
    pause_bus();
}

static void start(void)
{
    line(SDA, 1);
    line(SCL, 1);
    line(SDA, 0);
    line(SCL, 0);
}

static void finish(void)
{
    line(SDA, 0);
    line(SCL, 1);
    line(SDA, 1);
}

static int clock_bit(int release)
{
    int value;
    line(SDA, release);
    line(SCL, 1);
    value = (GPIOB->IDR & SDA) != 0;
    line(SCL, 0);
    return value;
}

static int send(uint8_t data)
{
    unsigned mask;
    for (mask = 0x80; mask; mask >>= 1) clock_bit(data & mask);
    return !clock_bit(1);
}

static int write_reg(uint8_t reg, uint8_t value)
{
    int ok;
    start();
    ok = send(ADDR) && send(reg) && send(value);
    finish();
    return ok;
}

static int read_regs(uint8_t reg, uint8_t *data, unsigned length)
{
    unsigned i, bit;
    int ok;
    start();
    ok = send(ADDR) && send(reg);
    if (ok) {
        start();
        ok = send(ADDR | 1U);
    }
    if (ok) {
        for (i = 0; i < length; ++i) {
            unsigned byte = 0;
            for (bit = 0; bit < 8; ++bit) byte = (byte << 1) | clock_bit(1);
            data[i] = (uint8_t)byte;
            clock_bit(i + 1 == length);
        }
    }
    finish();
    return ok && (GPIOB->IDR & (SDA | SCL)) == (SDA | SCL);
}

int MPU_Init(void)
{
    GPIO_InitTypeDef io = {0};
    uint8_t id;
    io.Pin = SDA | SCL;
    io.Mode = GPIO_MODE_OUTPUT_OD;
    io.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &io);
    finish();
    if (!write_reg(0x6B, 0x80)) return 0;
    HAL_Delay(100);
    if (!read_regs(0x75, &id, 1) || id != 0x68 || !write_reg(0x6B, 1)) return 0;
    HAL_Delay(50);
    return write_reg(0x1A, 3)                 /* DLPF, gyro bandwidth 42 Hz */
        && write_reg(0x19, 1000 / SAMPLE_HZ - 1)
        && write_reg(0x1B, 0x18)              /* +/-2000 deg/s */
        && write_reg(0x1C, 0)                 /* +/-2 g */
        && write_reg(0x37, 0x80)              /* active-low pulse on PB5 */
        && write_reg(0x38, 1);                /* DATA_RDY */
}

static int16_t word(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

int MPU_Read(ImuSample *s)
{
    uint8_t raw[14];
    if (!read_regs(0x3B, raw, sizeof raw)) return 0;
    s->ax = word(raw);
    s->ay = word(raw + 2);
    s->az = word(raw + 4);
    /* Skip the two temperature bytes. */
    s->gx = word(raw + 8);
    s->gy = word(raw + 10);
    s->gz = word(raw + 12);
    return 1;
}
