/**
 * @file as5600.c
 * @brief See as5600.h.
 *
 * Bus: open drain emulated with the port direction register. The output latch of both pins stays 0; a line is
 * pulled low by making the pin an output and released by making it an input (internal pull-up enabled in the pin
 * table, usually helped by pull-ups on the sensor board). Nothing else writes PORT1's direction register at run
 * time, so the read-modify-write here needs no protection.
 */
#include <stddef.h>
#include "hal_data.h"
#include "hal/ag_hal.h"
#include "as5600.h"

#define AS5600_ADDR          0x36u
#define AS5600_REG_STATUS    0x0Bu
#define AS5600_REG_RAW_ANGLE 0x0Cu

#define PIN_P101   (1u << 1)    /* Arduino SDA (J1-9)  */
#define PIN_P100   (1u << 0)    /* Arduino SCL (J1-10) */
#define BOTH_PINS  (PIN_P101 | PIN_P100)

/* Normally SDA = P101 and SCL = P100; the bus scan also tries them the other way round. */
static uint16_t s_sda_mask = PIN_P101;
static uint16_t s_scl_mask = PIN_P100;
#define SDA_MASK   s_sda_mask
#define SCL_MASK   s_scl_mask

#define QUARTER_US     3u       /* quarter bit time: ~80 kHz, slow enough for the internal pull-ups alone */
#define RISE_WAIT_US   200u     /* longest we wait for a released line to read high */
#define REPROBE_MS     1000u    /* while absent, look for the sensor this often */
#define STATUS_EVERY   100u     /* refresh the magnet status every N angle reads */

static bool     s_present;
static uint8_t  s_status;
static uint32_t s_last_probe_ms;
static uint32_t s_reads_since_status;

static inline void Delay(uint32_t us) { R_BSP_SoftwareDelay(us, BSP_DELAY_UNITS_MICROSECONDS); }

static inline void SdaLow(void)     { R_PORT1->PDR = (uint16_t) (R_PORT1->PDR | SDA_MASK); }
static inline void SdaRelease(void) { R_PORT1->PDR = (uint16_t) (R_PORT1->PDR & (uint16_t) ~SDA_MASK); }
static inline void SclLow(void)     { R_PORT1->PDR = (uint16_t) (R_PORT1->PDR | SCL_MASK); }
static inline bool SdaRead(void)    { return (R_PORT1->PIDR & SDA_MASK) != 0u; }
static inline bool SclRead(void)    { return (R_PORT1->PIDR & SCL_MASK) != 0u; }

/* Release SCL and wait until it is really high (rise time through a weak pull-up). False = line stuck low. */
static bool SclRelease(void)
{
    R_PORT1->PDR = (uint16_t) (R_PORT1->PDR & (uint16_t) ~SCL_MASK);
    for (uint32_t waited = 0u; waited < RISE_WAIT_US; waited++)
    {
        if (SclRead()) { return true; }
        Delay(1u);
    }
    return false;
}

static bool Start(void)
{
    SdaRelease();
    if (!SclRelease()) { return false; }
    Delay(QUARTER_US);
    if (!SdaRead()) { return false; }      /* someone holds SDA: bus not idle */
    SdaLow();
    Delay(QUARTER_US);
    SclLow();
    Delay(QUARTER_US);
    return true;
}

static void Stop(void)
{
    SdaLow();
    Delay(QUARTER_US);
    (void) SclRelease();
    Delay(QUARTER_US);
    SdaRelease();
    Delay(QUARTER_US);
}

/* Clock one bit out; SCL is low on entry and on exit. */
static bool WriteBit(bool bit)
{
    if (bit) { SdaRelease(); } else { SdaLow(); }
    Delay(QUARTER_US);
    if (!SclRelease()) { return false; }
    Delay(2u * QUARTER_US);
    SclLow();
    Delay(QUARTER_US);
    return true;
}

static bool ReadBit(bool *bit)
{
    SdaRelease();
    Delay(QUARTER_US);
    if (!SclRelease()) { return false; }
    Delay(QUARTER_US);
    *bit = SdaRead();
    Delay(QUARTER_US);
    SclLow();
    Delay(QUARTER_US);
    return true;
}

/* Returns true when the byte was clocked out and acknowledged. */
static bool WriteByte(uint8_t value)
{
    for (uint8_t mask = 0x80u; mask != 0u; mask >>= 1)
    {
        if (!WriteBit((value & mask) != 0u)) { return false; }
    }
    bool nack = true;
    if (!ReadBit(&nack)) { return false; }
    return !nack;
}

static bool ReadByte(uint8_t *value, bool ack)
{
    uint8_t v = 0u;
    for (uint8_t i = 0u; i < 8u; i++)
    {
        bool bit = false;
        if (!ReadBit(&bit)) { return false; }
        v = (uint8_t) ((v << 1) | (bit ? 1u : 0u));
    }
    *value = v;
    return WriteBit(!ack);                 /* ACK = drive low, NACK = release */
}

/* Nine clocks with SDA released free a slave that was left in the middle of a byte. */
static void BusRecover(void)
{
    SdaRelease();
    for (uint8_t i = 0u; i < 9u; i++)
    {
        SclLow();
        Delay(2u * QUARTER_US);
        (void) SclRelease();
        Delay(2u * QUARTER_US);
    }
    Stop();
}

static bool ReadRegisters(uint8_t reg, uint8_t *data, uint8_t count)
{
    bool ok = Start()
              && WriteByte((uint8_t) (AS5600_ADDR << 1))
              && WriteByte(reg)
              && (SdaRelease(), SclRelease())        /* repeated start: both lines high first */
              && Start()
              && WriteByte((uint8_t) ((AS5600_ADDR << 1) | 1u));
    for (uint8_t i = 0u; ok && (i < count); i++)
    {
        ok = ReadByte(&data[i], (uint8_t) (i + 1u) < count);
    }
    Stop();
    return ok;
}

void As5600_Init(void)
{
    /* Output latches at 0 so that "output" always means "low". */
    R_PORT1->PODR = (uint16_t) (R_PORT1->PODR & (uint16_t) ~BOTH_PINS);
    SdaRelease();
    (void) SclRelease();
    s_present = false;
    s_status  = 0u;
    s_reads_since_status = STATUS_EVERY;   /* read the status on the first successful access */
    s_last_probe_ms = 0u;
    BusRecover();
}

bool As5600_ReadRaw(uint16_t *raw)
{
    uint32_t now_ms = AG_HAL_TimeUs() / 1000u;

    if (!s_present)
    {
        /* Not there (or lost): probing costs a failed address byte, so do it only now and then. */
        if ((uint32_t) (now_ms - s_last_probe_ms) < REPROBE_MS)
        {
            return false;
        }
        s_last_probe_ms = now_ms;
        s_reads_since_status = STATUS_EVERY;
    }

    uint8_t bytes[2];
    if (!ReadRegisters(AS5600_REG_RAW_ANGLE, bytes, 2u))
    {
        if (s_present) { BusRecover(); }
        s_present = false;
        s_status  = 0u;
        s_last_probe_ms = now_ms;
        return false;
    }
    s_present = true;
    *raw = (uint16_t) ((((uint16_t) bytes[0] & 0x0Fu) << 8) | bytes[1]);

    if (++s_reads_since_status >= STATUS_EVERY)
    {
        uint8_t st = 0u;
        if (ReadRegisters(AS5600_REG_STATUS, &st, 1u))
        {
            s_status = (uint8_t) (st & 0x38u);
        }
        s_reads_since_status = 0u;
    }
    return true;
}

/* Does anything acknowledge this 7-bit address? */
static bool Probe(uint8_t address)
{
    bool ok = Start() && WriteByte((uint8_t) (address << 1));
    Stop();
    return ok;
}

static size_t Put(char *buf, size_t cap, size_t len, const char *text)
{
    while ((*text != '\0') && (len + 1u < cap))
    {
        buf[len++] = *text++;
    }
    buf[len] = '\0';
    return len;
}

static size_t PutHex2(char *buf, size_t cap, size_t len, uint8_t value)
{
    static const char digits[] = "0123456789ABCDEF";
    char text[6] = { ' ', '0', 'x', digits[value >> 4], digits[value & 0x0Fu], '\0' };
    return Put(buf, cap, len, text);
}

static size_t PutDec(char *buf, size_t cap, size_t len, uint32_t value)
{
    char text[11];
    uint8_t n = 0u;
    do { text[n++] = (char) ('0' + (value % 10u)); value /= 10u; } while ((value != 0u) && (n < 10u));
    while ((n > 0u) && (len + 1u < cap)) { buf[len++] = text[--n]; }
    buf[len] = '\0';
    return len;
}

/* Pull one line low for 1 ms, release it and time how long it takes to read high (cycle counter; 99999 = never). */
static uint32_t RiseTimeUs(uint16_t mask)
{
    uint32_t per_us = SystemCoreClock / 1000000u;
    R_PORT1->PDR = (uint16_t) (R_PORT1->PDR | mask);
    Delay(1000u);
    uint32_t t0 = DWT->CYCCNT;
    R_PORT1->PDR = (uint16_t) (R_PORT1->PDR & (uint16_t) ~mask);
    while ((R_PORT1->PIDR & mask) == 0u)
    {
        if ((uint32_t) (DWT->CYCCNT - t0) > (20000u * per_us)) { return 99999u; }
    }
    return (uint32_t) (DWT->CYCCNT - t0) / per_us;
}

/* ------------------------------------------------------------------------------------------------ pin search
 * Bring-up aid for "the sensor does not answer": try the encoder addresses on every ordered pair of header pins
 * that the application does not use, so a sensor wired to the wrong pins is found wherever it is. Uses the
 * generic IOPORT calls (slow but pin-agnostic) and restores the whole pin table afterwards. Only called with the
 * stage disabled. Left out on purpose: the PWM, enable, current-sense, bus-voltage, debug, LED and switch pins,
 * D2 (its falling edge would latch the output-disable input) and D11 (tied to the debugger). */
typedef struct
{
    bsp_io_port_pin_t pin;
    const char       *name;
} search_pin_t;

static const search_pin_t s_search_pins[] =
{
    { BSP_IO_PORT_01_PIN_01, "SDA(P101)" }, { BSP_IO_PORT_01_PIN_00, "SCL(P100)" },
    { BSP_IO_PORT_00_PIN_03, "A4(P003)"  }, { BSP_IO_PORT_00_PIN_13, "A5(P013)"  },
    { BSP_IO_PORT_04_PIN_10, "D0(P410)"  }, { BSP_IO_PORT_04_PIN_11, "D1(P411)"  },
    { BSP_IO_PORT_04_PIN_08, "D3(P408)"  }, { BSP_IO_PORT_00_PIN_08, "D7(P008)"  },
    { BSP_IO_PORT_00_PIN_06, "D8(P006)"  }, { BSP_IO_PORT_04_PIN_03, "D9(P403)"  },
    { BSP_IO_PORT_03_PIN_01, "D10(P301)" }, { BSP_IO_PORT_01_PIN_10, "D12(P110)" },
    { BSP_IO_PORT_01_PIN_11, "D13(P111)" }, { BSP_IO_PORT_01_PIN_02, "Pmod2-4(P102)" },
};
#define SEARCH_PIN_COUNT (sizeof(s_search_pins) / sizeof(s_search_pins[0]))

static const uint8_t s_search_addresses[] = { 0x36u /* AS5600 */, 0x06u /* MT6701 */, 0x40u /* AS5600L, AS5048B */ };

static void GLow(bsp_io_port_pin_t pin)
{
    (void) R_IOPORT_PinCfg(&g_ioport_ctrl, pin, (uint32_t) IOPORT_CFG_PORT_DIRECTION_OUTPUT | (uint32_t) IOPORT_CFG_PORT_OUTPUT_LOW);
}

static void GRelease(bsp_io_port_pin_t pin)
{
    (void) R_IOPORT_PinCfg(&g_ioport_ctrl, pin, (uint32_t) IOPORT_CFG_PORT_DIRECTION_INPUT | (uint32_t) IOPORT_CFG_PULLUP_ENABLE);
}

static bool GRead(bsp_io_port_pin_t pin)
{
    bsp_io_level_t level = BSP_IO_LEVEL_LOW;
    (void) R_IOPORT_PinRead(&g_ioport_ctrl, pin, &level);
    return level == BSP_IO_LEVEL_HIGH;
}

/* One address probe on an arbitrary pin pair. */
static bool GProbe(bsp_io_port_pin_t sda, bsp_io_port_pin_t scl, uint8_t address)
{
    uint8_t byte = (uint8_t) (address << 1);

    GLow(sda);  Delay(QUARTER_US);                 /* start */
    GLow(scl);  Delay(QUARTER_US);
    for (uint8_t mask = 0x80u; mask != 0u; mask >>= 1)
    {
        if (byte & mask) { GRelease(sda); } else { GLow(sda); }
        Delay(QUARTER_US);
        GRelease(scl);  Delay(2u * QUARTER_US);
        GLow(scl);      Delay(QUARTER_US);
    }
    GRelease(sda);  Delay(QUARTER_US);             /* acknowledge slot */
    GRelease(scl);  Delay(QUARTER_US);
    bool ack = !GRead(sda);
    Delay(QUARTER_US);
    GLow(scl);      Delay(QUARTER_US);
    GLow(sda);      Delay(QUARTER_US);             /* stop */
    GRelease(scl);  Delay(QUARTER_US);
    GRelease(sda);  Delay(QUARTER_US);
    return ack;
}

static size_t SearchPins(char *buf, size_t cap, size_t len)
{
    for (size_t i = 0u; i < SEARCH_PIN_COUNT; i++)
    {
        GRelease(s_search_pins[i].pin);
    }
    Delay(200u);

    uint8_t found = 0u;
    len = Put(buf, cap, len, " | pin search:");
    for (size_t a = 0u; a < SEARCH_PIN_COUNT; a++)
    {
        for (size_t b = 0u; b < SEARCH_PIN_COUNT; b++)
        {
            bsp_io_port_pin_t sda = s_search_pins[a].pin;
            bsp_io_port_pin_t scl = s_search_pins[b].pin;
            if ((a == b) || !GRead(sda) || !GRead(scl))
            {
                continue;                           /* a line that does not idle high cannot be a bus */
            }
            for (size_t k = 0u; k < sizeof(s_search_addresses); k++)
            {
                /* Twice: a floating pin that happens to read low in the acknowledge slot is not a device. */
                if (GProbe(sda, scl, s_search_addresses[k]) && GProbe(sda, scl, s_search_addresses[k])
                    && !GProbe(sda, scl, 0x7Eu))
                {
                    found++;
                    if (found <= 3u)
                    {
                        len = Put(buf, cap, len, " sda=");
                        len = Put(buf, cap, len, s_search_pins[a].name);
                        len = Put(buf, cap, len, " scl=");
                        len = Put(buf, cap, len, s_search_pins[b].name);
                        len = PutHex2(buf, cap, len, s_search_addresses[k]);
                    }
                }
            }
        }
    }
    if (found == 0u) { len = Put(buf, cap, len, " nothing on any pin pair"); }

    /* Everything back to the application's pin table (analog inputs, UART, bus pull-ups). */
    (void) R_IOPORT_PinsCfg(&g_ioport_ctrl, &g_bsp_pin_cfg);
    return len;
}

size_t As5600_Diag(char *buf, size_t cap)
{
    size_t len = 0u;
    if (cap == 0u) { return 0u; }
    buf[0] = '\0';

    for (uint8_t swapped = 0u; swapped < 2u; swapped++)
    {
        s_sda_mask = swapped ? PIN_P100 : PIN_P101;
        s_scl_mask = swapped ? PIN_P101 : PIN_P100;
        SdaRelease();
        (void) SclRelease();
        Delay(50u);
        bool sda_idle = SdaRead();
        bool scl_idle = SclRead();

        len = Put(buf, cap, len, swapped ? " | swapped (sda=P100 scl=P101):" : "as wired (sda=P101 scl=P100):");
        len = Put(buf, cap, len, sda_idle ? " sda=1" : " sda=0");
        len = Put(buf, cap, len, scl_idle ? " scl=1" : " scl=0");
        /* Loopback: each line must read low while we pull it and high again when released. */
        SdaLow();  Delay(20u);  bool sda_drives = !SdaRead();  SdaRelease();
        SclLow();  Delay(20u);  bool scl_drives = !SclRead();  (void) SclRelease();
        Delay(50u);
        len = Put(buf, cap, len, (sda_drives && scl_drives) ? " drive=ok" : " drive=FAIL");
        if (!swapped)
        {
            /* Rise time of each line after a 1 ms low: how fast the pull-ups really are. */
            len = Put(buf, cap, len, " rise_us sda=");
            len = PutDec(buf, cap, len, RiseTimeUs(s_sda_mask));
            len = Put(buf, cap, len, " scl=");
            len = PutDec(buf, cap, len, RiseTimeUs(s_scl_mask));
        }
        len = Put(buf, cap, len, " acks:");
        uint8_t found = 0u;
        if (sda_idle && scl_idle)
        {
            BusRecover();
            for (uint8_t address = 0x01u; address <= 0x7Fu; address++)   /* reserved addresses included: the MT6701 lives at 0x06 */
            {
                if (Probe(address))
                {
                    found++;
                    if (found <= 8u) { len = PutHex2(buf, cap, len, address); }
                }
            }
        }
        if (found == 0u) { len = Put(buf, cap, len, " none"); }
    }

    /* Nothing on the intended pins: look for the sensor on the other free header pins. */
    len = SearchPins(buf, cap, len);

    /* Back to the normal roles, bus idle, and probe again on the next read. */
    s_sda_mask = PIN_P101;
    s_scl_mask = PIN_P100;
    R_PORT1->PODR = (uint16_t) (R_PORT1->PODR & (uint16_t) ~BOTH_PINS);
    SdaRelease();
    (void) SclRelease();
    BusRecover();
    s_present = false;
    s_last_probe_ms = 0u;
    return len;
}

uint8_t As5600_Status(void)  { return s_status; }
bool    As5600_Present(void) { return s_present; }
