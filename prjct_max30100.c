/*
 * PPG / BPM / SpO2 / respiration monitor
 * MCU      : ATmega32, external crystal 11.0592 MHz
 * Compiler : MPLAB XC8 (AVR)
 * Sensor   : MAX30102 / MAX30105  (SCL = PC0, SDA = PC1)
 * Serial   : TXD = PD1, 115200 8N1
 */

#ifndef F_CPU
#define F_CPU 11059200UL
#endif
#define BAUD 115200UL

#include <xc.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/* ===================== 5 ms system tick (Timer1) ===================== */
static volatile uint32_t msTicks = 0;

ISR(TIMER1_COMPA_vect)
{
    msTicks += 5;
}

static void timer_init(void)
{
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);   /* CTC, clk/64 */
    OCR1A  = (uint16_t)(F_CPU / 64UL / 200UL - 1);       /* 200 Hz      */
    TIMSK |= (1 << OCIE1A);
}

static uint32_t millis(void)
{
    uint8_t sreg = SREG;
    cli();
    uint32_t t = msTicks;
    SREG = sreg;
    return t;
}

/* ===================== UART ===================== */
static void uart_init(void)
{
    uint16_t ubrr = (uint16_t)((F_CPU + 8UL * BAUD) / (16UL * BAUD) - 1);
    UBRRH = (uint8_t)(ubrr >> 8);
    UBRRL = (uint8_t)ubrr;
    UCSRB = (1 << TXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);  /* 8N1 */
}

static void uart_putc(char c)
{
    while (!(UCSRA & (1 << UDRE)));
    UDR = c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static void uart_int(int32_t v)
{
    char buf[11];
    uint8_t i = 0;
    uint32_t u;

    if (v < 0) { uart_putc('-'); u = (uint32_t)(-v); }
    else u = (uint32_t)v;

    do { buf[i++] = (char)('0' + u % 10); u /= 10; } while (u);
    while (i) uart_putc(buf[--i]);
}

/* Prints a float with 2 decimals, without pulling in printf */
static void uart_float2(float f)
{
    if (f < 0) { uart_putc('-'); f = -f; }
    uint32_t scaled = (uint32_t)(f * 100.0f + 0.5f);
    uart_int((int32_t)(scaled / 100));
    uart_putc('.');
    uart_putc((char)('0' + (scaled / 10) % 10));
    uart_putc((char)('0' + scaled % 10));
}

/* ===================== I2C (TWI) ===================== */
static void twi_init(void)
{
    TWSR = 0;       /* prescaler 1 */
    TWBR = 10;      /* about 307 kHz at 11.0592 MHz */
    TWCR = (1 << TWEN);
}

static bool twi_wait(void)
{
    uint16_t timeout = 20000;
    while (!(TWCR & (1 << TWINT))) {
        if (--timeout == 0) {
            TWCR = 0;                 /* reset a stuck bus */
            TWCR = (1 << TWEN);
            return false;
        }
    }
    return true;
}

static bool twi_start(uint8_t addr)
{
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    if (!twi_wait()) return false;

    TWDR = addr;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return false;

    uint8_t st = TWSR & 0xF8;
    return (st == 0x18) || (st == 0x40);   /* SLA+W or SLA+R ACKed */
}

static bool twi_write(uint8_t data)
{
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return false;
    return (TWSR & 0xF8) == 0x28;
}

static uint8_t twi_read(bool ack)
{
    TWCR = (1 << TWINT) | (1 << TWEN) | (ack ? (1 << TWEA) : 0);
    if (!twi_wait()) return 0;
    return TWDR;
}

static void twi_stop(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    uint16_t timeout = 20000;
    while ((TWCR & (1 << TWSTO)) && --timeout);
}

/* ===================== MAX3010x driver ===================== */
#define MAX_ADDR_W      0xAE
#define MAX_ADDR_R      0xAF
#define REG_FIFO_WR     0x04
#define REG_FIFO_OVF    0x05
#define REG_FIFO_RD     0x06
#define REG_FIFO_DATA   0x07
#define REG_FIFO_CONFIG 0x08
#define REG_MODE_CONFIG 0x09
#define REG_SPO2_CONFIG 0x0A
#define REG_LED1_PA     0x0C
#define REG_LED2_PA     0x0D
#define REG_PART_ID     0xFF

static bool max_write(uint8_t reg, uint8_t val)
{
    bool ok = twi_start(MAX_ADDR_W) && twi_write(reg) && twi_write(val);
    twi_stop();
    return ok;
}

static bool max_read(uint8_t reg, uint8_t *dst, uint8_t len)
{
    if (!twi_start(MAX_ADDR_W) || !twi_write(reg) || !twi_start(MAX_ADDR_R)) {
        twi_stop();
        return false;
    }
    while (len--) *dst++ = twi_read(len != 0);
    twi_stop();
    return true;
}

static bool max_init(void)
{
    uint8_t v = 0;

    if (!max_read(REG_PART_ID, &v, 1) || v != 0x15) return false;

    if (!max_write(REG_MODE_CONFIG, 0x40)) return false;   /* reset */
    for (uint8_t i = 0; i < 100; i++) {
        _delay_ms(1);
        if (max_read(REG_MODE_CONFIG, &v, 1) && !(v & 0x40)) break;
    }

    /* Same sensor settings as the working Arduino version:
       FIFO average 4, ADC sample rate 400 sps -> 100 samples/s to processing */
    return max_write(REG_FIFO_CONFIG, 0x50)   /* average 4, rollover */
        && max_write(REG_MODE_CONFIG, 0x03)   /* Red + IR            */
        && max_write(REG_SPO2_CONFIG, 0x2F)   /* 4096, 400 sps / avg 4 = 100 Hz, 411us */
        && max_write(REG_LED1_PA, 0x1F)       /* Red current         */
        && max_write(REG_LED2_PA, 0x1F)       /* IR current          */
        && max_write(REG_FIFO_WR, 0)
        && max_write(REG_FIFO_OVF, 0)
        && max_write(REG_FIFO_RD, 0);
}

static uint8_t max_available(void)
{
    uint8_t wr, rd;
    if (!max_read(REG_FIFO_WR, &wr, 1)) return 0;
    if (!max_read(REG_FIFO_RD, &rd, 1)) return 0;
    return (uint8_t)((wr - rd) & 0x1F);
}

static bool max_read_sample(uint32_t *red, uint32_t *ir)
{
    uint8_t b[6];
    if (!max_read(REG_FIFO_DATA, b, 6)) return false;

    *red = (((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) & 0x3FFFFUL;
    *ir  = (((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5]) & 0x3FFFFUL;
    return true;
}

/* ===================== Signal processing ===================== */
static float ppgWave = 0;
static float filteredBPM = 0;
static float spo2 = 0;
static int rpm = 0;

static float dcFilterIR = 0;
static float dcFilterRed = 0;
static float respFast = 0;
static float respSlow = 0;
static float irAC = 0, redAC = 0;

static float peakThreshold = 120.0f;
static uint32_t lastBeat = 0;
static float beatHistory[4] = {800, 800, 800, 800};
static uint8_t beatIdx = 0;
static uint8_t validBeats = 0;
static bool beatDetected = false;

static bool isBreathPhase = false;
static uint32_t lastBreathTime = 0;
static float breathIntervals[2] = {4000, 4000};
static uint8_t breathIndex = 0;
static uint8_t breathCount = 0;

static uint32_t fingerTouchTime = 0;

static void reset_readings(void)
{
    fingerTouchTime = 0;
    ppgWave = 0;
    filteredBPM = 0;
    spo2 = 0;
    rpm = 0;
    validBeats = 0;
    breathCount = 0;
    lastBreathTime = 0;
    dcFilterIR = 0;
    dcFilterRed = 0;
    respFast = 0;
    respSlow = 0;
}

static void process_sample(uint32_t rawRed, uint32_t rawIR)
{
    if (rawIR <= 50000UL) {          /* no finger */
        reset_readings();
        return;
    }

    if (fingerTouchTime == 0) fingerTouchTime = millis();

    if (millis() - fingerTouchTime < 1200) {   /* settling time */
        dcFilterIR = rawIR;
        dcFilterRed = rawRed;
        respFast = rawIR;
        respSlow = rawIR;
        lastBreathTime = millis();
        return;
    }

    /* 1. Clean PPG signal */
    dcFilterIR = (dcFilterIR * 0.90f) + (rawIR * 0.10f);
    float rawPPG = dcFilterIR - rawIR;
    ppgWave = (ppgWave * 0.5f) + (rawPPG * 0.5f);

    /* 2. BPM */
    if (ppgWave > peakThreshold) peakThreshold = ppgWave * 0.65f;
    peakThreshold *= 0.985f;
    if (peakThreshold < 60) peakThreshold = 60;

    if (ppgWave > peakThreshold && !beatDetected) {
        beatDetected = true;
        uint32_t delta = millis() - lastBeat;
        if (delta > 350 && delta < 1400) {
            float instantBPM = 60000.0f / delta;
            if (filteredBPM == 0) filteredBPM = instantBPM;
            else if (fabs(instantBPM - filteredBPM) < 25) {
                filteredBPM = (filteredBPM * 0.75f) + (instantBPM * 0.25f);
            }
            beatHistory[beatIdx] = delta;
            beatIdx = (beatIdx + 1) % 4;
            if (validBeats < 4) validBeats++;
        }
        lastBeat = millis();
    } else if (ppgWave < 0) {
        beatDetected = false;
    }

    /* 3. Respiration RPM (beat variation RSA + baseline RIIV) */
    respFast = (respFast * 0.985f) + (rawIR * 0.015f);
    respSlow = (respSlow * 0.996f) + (rawIR * 0.004f);
    float riivWave = respFast - respSlow;

    float rsaWave = 0;
    if (validBeats == 4) {
        float avgDelta = (beatHistory[0] + beatHistory[1] +
                          beatHistory[2] + beatHistory[3]) / 4.0f;
        rsaWave = avgDelta - (float)(millis() - lastBeat);
    }

    bool breathTriggerHigh = (riivWave > 0.2f) || (rsaWave > 5.0f && filteredBPM < 95);
    bool breathTriggerLow  = (riivWave < -0.2f) && (rsaWave <= 0);

    if (breathTriggerHigh && !isBreathPhase) {
        isBreathPhase = true;
        uint32_t bDuration = millis() - lastBreathTime;
        if (bDuration > 1300 && bDuration < 10000) {
            breathIntervals[breathIndex] = bDuration;
            breathIndex = (breathIndex + 1) % 2;
            if (breathCount < 2) breathCount++;
            if (breathCount == 1) {
                rpm = (int)(60000.0f / bDuration);
            } else {
                float avgBreath = (breathIntervals[0] + breathIntervals[1]) / 2.0f;
                rpm = (int)(60000.0f / avgBreath);
            }
            lastBreathTime = millis();
        } else if (bDuration >= 10000) {
            lastBreathTime = millis();
            breathCount = 0;
        }
    } else if (breathTriggerLow) {
        isBreathPhase = false;
    }

    /* Clear RPM after 10 s without a breath */
    if (millis() - lastBreathTime > 10000 && lastBreathTime != 0) {
        rpm = 0;
        breathCount = 0;
    }

    /* 4. SpO2 */
    dcFilterRed = (dcFilterRed * 0.90f) + (rawRed * 0.10f);
    float redPPG = dcFilterRed - rawRed;
    irAC  = (irAC * 0.95f) + (fabs(ppgWave) * 0.05f);
    redAC = (redAC * 0.95f) + (fabs(redPPG) * 0.05f);

    if (irAC > 10 && dcFilterRed > 0) {
        float R = (redAC / dcFilterRed) / (irAC / dcFilterIR);
        float calcSpo2 = 104.0f - (17.0f * R);
        if (calcSpo2 > 99.5f) calcSpo2 = 99.0f;
        if (calcSpo2 < 85.0f) calcSpo2 = 95.0f;   /* see warning in notes */
        if (spo2 == 0) spo2 = calcSpo2;
        else spo2 = (spo2 * 0.95f) + (calcSpo2 * 0.05f);
    }
}

/* ===================== Main ===================== */
int main(void)
{
    uint32_t lastPrintTime = 0;

    uart_init();
    twi_init();
    timer_init();
    sei();
    _delay_ms(100);

    uart_puts("BOOT OK\r\n");

    while (!max_init()) {                 /* retry and keep reporting */
        uart_puts("MAX3010x not found\r\n");
        _delay_ms(1000);
    }
    uart_puts("Sensor OK\r\n");

    while (1) {
        uint8_t n = max_available();
        while (n--) {
            uint32_t red, ir;
            if (max_read_sample(&red, &ir)) process_sample(red, ir);
        }

        if (millis() - lastPrintTime >= 10) {
            lastPrintTime = millis();
            uart_puts("PPG:");
            uart_float2(ppgWave / 8.0f);
            uart_puts(",BPM:");
            uart_int((int)filteredBPM);
            uart_puts(",SpO2:");
            uart_int((int)spo2);
            uart_puts(",RPM:");
            uart_int(rpm);
            uart_puts("\r\n");
        }
    }
}
