#include "display.h"
#include "i2c.h"
#include <stdio.h>
#include <string.h>

/* Minimal 5 x 7 columns for the four status lines. */
static const char alphabet[] = "0123456789-. ABCILMNOPRSTU";
static const uint8_t font[][5] = {
    {62,65,65,65,62}, {0,66,127,64,0}, {98,81,73,73,70}, {34,65,73,73,54},
    {24,20,18,127,16}, {39,69,69,69,57}, {62,73,73,73,48}, {1,113,9,5,3},
    {54,73,73,73,54}, {6,73,73,73,62}, {8,8,8,8,8}, {0,96,96,0,0}, {0},
    {126,9,9,9,126}, {127,73,73,73,54}, {62,65,65,65,34}, {0,65,127,65,0},
    {127,64,64,64,64}, {127,2,12,2,127}, {127,2,4,8,127}, {62,65,65,65,62},
    {127,9,9,9,6}, {127,9,25,41,70}, {38,73,73,73,50}, {1,1,127,1,1},
    {63,64,64,64,63}
};
static int connected;

static void write_bytes(uint8_t type, uint8_t *bytes, uint16_t n)
{
    if (connected && HAL_I2C_Mem_Write(&hi2c1, 0x78, type, I2C_MEMADD_SIZE_8BIT,
                                       bytes, n, 30) != HAL_OK) connected = 0;
}

static void page(unsigned y, const char *text)
{
    uint8_t pos[] = {(uint8_t)(0xB0 + y), 0, 0x10};
    uint8_t pixels[128] = {0};
    unsigned x;
    for (x = 0; x <= 120 && *text; x += 8) {
        const char *p = strchr(alphabet, *text++);
        if (p) memcpy(pixels + x + 1, font[p - alphabet], 5);
    }
    write_bytes(0, pos, sizeof pos);
    write_bytes(0x40, pixels, sizeof pixels);
}

void Display_Init(void)
{
    uint8_t init[] = {0xAE,0x20,2,0xA1,0xC8,0xA8,63,0xDA,0x12,0x81,0xAF,
                      0x8D,0x14,0xA4,0xA6,0xAF};
    unsigned i;
    HAL_Delay(200);
    connected = 1;
    write_bytes(0, init, sizeof init);
    for (i = 0; i < 8; i++) page(i, "");
}

void Display_Update(Mode mode, float angle, float bias, int left, int right, int cm)
{
    char line[32];
    const char *status = mode == RUNNING ? "RUN" : (mode == STOPPED ? "STOP" : "CAL");
    if (!connected) return;
    snprintf(line, sizeof line, "%s   %d CM", status, cm);
    page(0, line);
    snprintf(line, sizeof line, "ROLL %.1f", (double)angle);
    page(2, line);
    snprintf(line, sizeof line, "BIAS %.2f", (double)bias);
    page(4, line);
    snprintf(line, sizeof line, "L%d R%d", left, right);
    page(6, line);
}
