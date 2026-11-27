/* EL334 two-stage four-digit safe, Keil MDK, FRDM-K64F SCH E3/E4.
 * PIT channel 0: one millisecond per display digit and feedback timing.
 * PORTB interrupt: S3 press/release edges for PIN confirmation and relocking.
 * Stack the Multi-Function Shield and fit its button jumper J2.
 * Stage 1: external B1K potentiometer on A5/PTC10/ADC1_SE6b.
 * Wire +5V -> fixed 1 kOhm resistor -> B1K outer terminal.
 * Other outer terminal -> GND; centre terminal -> A5.
 * Verify wiper voltage (nominal 0..2.5 V) before connecting A5.
 * Never apply 5 V directly to A5. Set VR_ADC_MAX to measured raw maximum.
 * Turn to each digit and press S3 to store it; all four must match.
 * Stage 2: S1 increments, S2 moves, S3 checks the PIN or relocks.
 * Shield LEDs D1-D4: selected digit while typing, all on when open,
 * three flashes on a wrong PIN.
 * Change VR_SECRET and SECRET independently to choose the two codes.
 * Both codes default to 1234 (demonstration only).
 */
#include <stdint.h>
#include <string.h>
#include "MK64F12.h"

/* Both generations of the K64F device header are supported. */
#if !defined(GPIOA) && defined(PTA)
#define GPIOA PTA
#define GPIOB PTB
#define GPIOC PTC
#define GPIOD PTD
#endif

#define BIT(n) (1UL << (n))
#define S1 BIT(3)      /* A1 / PTB3 */
#define S2 BIT(10)     /* A2 / PTB10 */
#define S3 BIT(11)     /* A3 / PTB11 */
#define BUTTONS (S1 | S2 | S3)
#define BUZZER BIT(1)  /* D3 / PTA1 */
#define LATCH BIT(23)  /* D4 / PTB23 */
#define CLOCK BIT(3)   /* D7 / PTC3 */
#define DATA BIT(12)   /* D8 / PTC12 on SCH E3/E4 */
#define SHIELD_LEDS (BIT(0) | BIT(1) | BIT(2) | BIT(3))
#define ERROR_DISPLAY_MS 1200U
#define FLASH_HALF_PERIOD_MS 200U
/* Nominal 2.5 V / 3.3 V * 4095 = 3102.27 counts.
 * Adjust these endpoints to measured values in the Keil debugger. */
#define VR_ADC_MIN 0U
#define VR_ADC_MAX 3102U
#define VR_ADC_SPAN (VR_ADC_MAX - VR_ADC_MIN + 1U)
#define VR_HYST 120U
#if VR_ADC_MAX > 4095U || VR_ADC_MAX <= VR_ADC_MIN
#error Invalid VR ADC calibration
#endif
static volatile uint32_t vr_adc_raw; /* Watch in debugger for calibration. */

/* Shield LED labels D1, D2, D3, D4 -> Arduino headers D13, D12, D11, D10. */
static const uint8_t led_pins[4] = {1U, 3U, 2U, 0U}; /* Port D bit numbers */

static const uint8_t VR_SECRET[4] = {1, 2, 3, 4};
static const uint8_t SECRET[4] = {1, 2, 3, 4};
static const uint8_t digits[10] = {
    0xC0, 0xF9, 0xA4, 0xB0, 0x99, 0x92, 0x82, 0xF8, 0x80, 0x90
};
static const uint8_t open_text[4]  = {0xC0, 0x8C, 0x86, 0xAB}; /* OPEn */
static const uint8_t error_text[4] = {0x86, 0xAF, 0xAF, 0xFF}; /* Err  */

enum safe_state { ENTER_VR, ENTER_PIN, OPEN, WRONG_PIN };
static enum safe_state state = ENTER_VR;
static uint8_t vr_digit, vr_ready;
static uint32_t vr_filtered;
static uint8_t entry[4];
static unsigned cursor, beep_ms, error_ms;

/* Shared with the main loop. Only the PORTB handler updates it after init. */
static volatile uint32_t confirm_down;

static void init_shield_leds(void)
{
    unsigned i;
    SIM->SCGC5 |= SIM_SCGC5_PORTD_MASK;
    GPIOD->PDDR &= ~SHIELD_LEDS;
    GPIOD->PCOR = SHIELD_LEDS;
    for (i = 0U; i < 4U; ++i) {
        PORTD->PCR[led_pins[i]] = PORT_PCR_MUX(1) | PORT_PCR_DSE_MASK;
    }
}

static void update_shield_leds(void)
{
    uint32_t on = 0U;
    if (state == ENTER_PIN || state == ENTER_VR) {
        on = BIT(led_pins[cursor]);
    } else if (state == OPEN) {
        on = SHIELD_LEDS;
    } else {
        unsigned phase = (ERROR_DISPLAY_MS - error_ms) / FLASH_HALF_PERIOD_MS;
        if (phase % 2U == 0U) on = SHIELD_LEDS;
    }
    /* The shield supplies each LED through a resistor. Sink to turn on;
     * switch to high-impedance input to turn off. Preserve unrelated pins. */
    GPIOD->PDDR = (GPIOD->PDDR & ~SHIELD_LEDS) | on;
}

static void init_buttons(void)
{
    SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK;
    GPIOB->PDDR &= ~BUTTONS;
    PORTB->PCR[3]  = PORT_PCR_MUX(1);
    PORTB->PCR[10] = PORT_PCR_MUX(1);
    /* IRQC = 0xB: interrupt on either edge. J2 supplies the button pull-ups. */
    NVIC_DisableIRQ(PORTB_IRQn);
    NVIC_ClearPendingIRQ(PORTB_IRQn);
    PORTB->PCR[11] = PORT_PCR_MUX(1) | PORT_PCR_IRQC(0xBU);
    PORTB->ISFR = S3;
    confirm_down = ~GPIOB->PDIR & S3;
    NVIC_EnableIRQ(PORTB_IRQn);
}

void PORTB_IRQHandler(void)
{
    if ((PORTB->ISFR & S3) != 0U) {
        PORTB->ISFR = S3; /* Write one to clear only S3's edge flag. */
        confirm_down = ~GPIOB->PDIR & S3;
    }
    __DSB();
}

static void init_buzzer(void)
{
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;
    /* Active-low buzzer: turn on by sinking, turn off by releasing the pin. */
    GPIOA->PDDR &= ~BUZZER;
    GPIOA->PCOR = BUZZER;
    PORTA->PCR[1] = PORT_PCR_MUX(1);
}

static void set_buzzer(unsigned active)
{
    if (active) GPIOA->PDDR |= BUZZER;
    else        GPIOA->PDDR &= ~BUZZER;
}

/* A5 is ADC1_SE6b. Use 12-bit single-ended software conversions.
 * At a bus clock <=60 MHz, divide by 8 for an ADC clock <=7.5 MHz.
 * This coarse 0..9 selector does not require precision calibration.
 * Read finished conversions without blocking the multiplex/PIT service.
 */
static void init_adc(void)
{
    SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK;
    SIM->SCGC3 |= SIM_SCGC3_ADC1_MASK;
    PORTC->PCR[10] = 0U; /* Analog function, no digital pull-up. */
    ADC1->SC1[0] = ADC_SC1_ADCH(31U); /* Disable before setup. */
    ADC1->CFG1 = ADC_CFG1_ADIV(3U) | ADC_CFG1_MODE(1U) |
                 ADC_CFG1_ADLSMP_MASK;
    ADC1->CFG2 = ADC_CFG2_MUXSEL_MASK; /* Channel bank B. */
    ADC1->SC2 = 0U; /* Software trigger, default VDDA/VSSA reference. */
    ADC1->SC3 = 0U; /* Single conversion. */
    ADC1->SC1[0] = ADC_SC1_ADCH(6U);
}

static void sample_vr(void)
{
    uint32_t raw, scaled, next_digit;
    if ((ADC1->SC1[0] & ADC_SC1_COCO_MASK) == 0U) return;
    raw = ADC1->R[0] & 0xFFFU;
    vr_adc_raw = raw;
    ADC1->SC1[0] = ADC_SC1_ADCH(6U); /* Start next conversion. */
    /* IIR filter: 1/4 new reading, 3/4 previous reading. */
    if (!vr_ready) vr_filtered = raw;
    else vr_filtered = (3U * vr_filtered + raw + 2U) / 4U;
    /* Clamp to the calibrated endpoints before quantizing. */
    if (vr_filtered <= VR_ADC_MIN) scaled = 0U;
    else if (vr_filtered >= VR_ADC_MAX)
        scaled = (VR_ADC_MAX - VR_ADC_MIN) * 10U;
    else scaled = (vr_filtered - VR_ADC_MIN) * 10U;
    next_digit = scaled / VR_ADC_SPAN;
    if (next_digit > 9U) next_digit = 9U;
    /* Small hysteresis: prevent flickering at digit boundaries. */
    if (!vr_ready ||
        (next_digit > vr_digit &&
         scaled >= ((uint32_t)vr_digit + 1U) * VR_ADC_SPAN + VR_HYST) ||
        (next_digit < vr_digit &&
         scaled + VR_HYST < (uint32_t)vr_digit * VR_ADC_SPAN)) {
        vr_digit = (uint8_t)next_digit;
    }
    vr_ready = 1U;
}

static void init_display(void)
{
    SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK | SIM_SCGC5_PORTC_MASK;
    GPIOB->PCOR = LATCH;
    GPIOC->PCOR = DATA | CLOCK;
    PORTB->PCR[23] = PORT_PCR_MUX(1);
    PORTC->PCR[3]  = PORT_PCR_MUX(1);
    PORTC->PCR[12] = PORT_PCR_MUX(1);
    GPIOB->PDDR |= LATCH;
    GPIOC->PDDR |= DATA | CLOCK;
}

static uint8_t display_symbol(unsigned pos)
{
    if (state == OPEN) return open_text[pos];
    if (state == WRONG_PIN) return error_text[pos];
    if (pos != cursor) return 0xBF;           /* Show a dash. */
    if (state == ENTER_VR) {
        if (!vr_ready) return 0xBF;
        return (uint8_t)(digits[vr_digit] & 0x7F);
    }
    return (uint8_t)(digits[entry[pos]] & 0x7F); /* Light the cursor dot. */
}

static void refresh_digit(unsigned pos)
{
    uint32_t frame = ((uint32_t)display_symbol(pos) << 8) |
                     0xF0U | BIT(pos);
    uint32_t bit;
    GPIOB->PCOR = LATCH;
    for (bit = 0x8000U; bit != 0U; bit >>= 1) {
        if (frame & bit) GPIOC->PSOR = DATA;
        else             GPIOC->PCOR = DATA;
        GPIOC->PSOR = CLOCK;
        GPIOC->PCOR = CLOCK;
    }
    GPIOB->PSOR = LATCH;
}

/* Sample once per millisecond. Accept one button after 20 stable samples.
 * Require a stable release before another press. Ignore chords. */
static uint32_t button_press(uint32_t down)
{
    static uint32_t sample, stable;
    static unsigned age;
    uint32_t previous;
    if (sample != down) {
        sample = down;
        age = 1U;
    } else if (age < 20U) {
        ++age;
    }
    if (age < 20U || stable == sample) return 0U;
    previous = stable;
    stable = sample;
    if (previous == 0U && (sample == S1 || sample == S2 || sample == S3))
        return sample;
    return 0U;
}

static void lock_safe(void)
{
    memset(entry, 0, sizeof entry);
    cursor = 0U;
    beep_ms = 0U;
    error_ms = 0U;
    state = ENTER_VR;
}

static void wrong_code(void)
{
    state = WRONG_PIN;
    beep_ms = 400U;
    error_ms = ERROR_DISPLAY_MS;
    memset(entry, 0, sizeof entry);
}

static void update_safe(uint32_t press)
{
    if (beep_ms > 0U) --beep_ms;
    if (state == WRONG_PIN) {
        if (--error_ms == 0U) lock_safe();
    } else if (state == OPEN) {
        if (press == S3) lock_safe();
    } else if (state == ENTER_VR) {
        /* S1/S2 are deliberately ignored in stage 1. */
        if (press == S3 && vr_ready) {
            entry[cursor] = vr_digit;
            if (cursor < 3U) {
                ++cursor;
            } else if (memcmp(entry, VR_SECRET, sizeof entry) == 0) {
                memset(entry, 0, sizeof entry);
                cursor = 0U;
                state = ENTER_PIN;
                beep_ms = 120U;
            } else {
                wrong_code();
            }
        }
    } else if (press == S1) {
        entry[cursor] = (uint8_t)((entry[cursor] + 1U) % 10U);
    } else if (press == S2) {
        cursor = (cursor + 1U) % 4U;
    } else if (press == S3) {
        if (memcmp(entry, SECRET, sizeof entry) == 0) {
            state = OPEN;
            beep_ms = 120U;
        } else {
            wrong_code();
        }
        memset(entry, 0, sizeof entry);
    }
}

/* PIT runs from the bus clock. Derive it from the live core/bus dividers
 * so the reload also works when the Keil project's clock setup changes. */
static void init_timer(void)
{
    uint32_t core_div, bus_div, bus_hz;
    SystemCoreClockUpdate();
    core_div = 1U + ((SIM->CLKDIV1 & SIM_CLKDIV1_OUTDIV1_MASK) >> SIM_CLKDIV1_OUTDIV1_SHIFT);
    bus_div = 1U + ((SIM->CLKDIV1 & SIM_CLKDIV1_OUTDIV2_MASK) >> SIM_CLKDIV1_OUTDIV2_SHIFT);
    bus_hz = (SystemCoreClock * core_div) / bus_div;

    SIM->SCGC6 |= SIM_SCGC6_PIT_MASK;
    PIT->MCR &= ~PIT_MCR_MDIS_MASK;
    PIT->CHANNEL[0].TCTRL = 0U;
    PIT->CHANNEL[0].LDVAL = bus_hz / 1000U - 1U;
    PIT->CHANNEL[0].TFLG = PIT_TFLG_TIF_MASK;
    PIT->CHANNEL[0].TCTRL = PIT_TCTRL_TEN_MASK;  /* Poll PIT; S3 supplies IRQ. */
}

static void wait_timer_tick(void)
{
    while ((PIT->CHANNEL[0].TFLG & PIT_TFLG_TIF_MASK) == 0U) {
        /* PORTB interrupts remain enabled during the wait. */
    }
    PIT->CHANNEL[0].TFLG = PIT_TFLG_TIF_MASK;
}

static void service_tick(void)
{
    static unsigned pos;
    /* S1/S2 are polled. S3 comes exclusively from the pin-edge ISR after init. */
    uint32_t down = (~GPIOB->PDIR & (S1 | S2)) | confirm_down;
    sample_vr();
    update_safe(button_press(down));
    update_shield_leds();
    set_buzzer(beep_ms);
    refresh_digit(pos);
    pos = (pos + 1U) % 4U;
}

int main(void)
{
    init_buttons();
    init_buzzer();
    init_adc();
    init_display();
    init_shield_leds();
    lock_safe();
    update_shield_leds();
    init_timer();
    for (;;) {
        wait_timer_tick();
        service_tick();
    }
}
