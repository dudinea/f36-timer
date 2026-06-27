/*
 * E-36 Free-Flight Timer Firmware
 * Target: ATtiny85 @ 8 MHz (internal RC oscillator)
 *
 *                      ATtiny85
 *                   ┌────────────┐
 *        RESET  PB5 ┤1          8├ VCC ──── +5V
 *                   │            │
 *    Motor ESC  PB3 ┤2          7├ PB2 ──┬── 10kΩ ── VCC
 *      signal       │            │       └── [BUTTON] ── GND
 *                   │            │
 *     DT servo  PB4 ┤3          6├ PB1 ── 220Ω ── [RED LED] ── GND
 *      signal       │            │
 *                   │            │
 *               GND ┤4          5├ PB0 ── 220Ω ── [BLUE LED] ── GND
 *                   └────────────┘
 *
 *
 *    Motor ESC signal (PB3) ────────────────► ESC signal wire
 *    DT servo signal  (PB4) ────────────────► Servo signal wire
 *
 * FUSE SETTINGS (avrdude):
 *   lfuse = 0xE2  — 8 MHz internal oscillator, CKDIV8 disabled
 *   hfuse = 0xDF  — default, RESET/ISP pin kept active (safe to reprogram)
 *
 * avrdude example:
 *   avrdude -c usbasp -p attiny85 \
 *     -U lfuse:w:0xE2:m \
 *     -U flash:w:main.hex:i
 *
 * Hardware:
 *   PB3 — Motor ESC signal     (50 Hz servo PWM output)
 *   PB4 — Dethermalizer servo  (50 Hz servo PWM output)
 *   PB1 — Red LED  (resistor to GND; on during motor run, blinks during DT)
 *   PB0 — Blue LED (resistor to GND; steady in idle, blinks during flight)
 *   PB2 — Push button (10 kΩ pull-up to VCC, other side to GND; active-low)
 *
 * Button behaviour:
 *   IDLE + hold ≥ 2 s, release  → saves hold duration as motor run time to
 *                                  EEPROM; blue/red blink alternately twice.
 *   IDLE + hold ≥ 0.5 s, release  → starts flight.
 *   Flight + hold ≥ 0.25 s, release → aborts flight, returns to IDLE.
 *
 * Flight sequence:
 *   IDLE   Blue steady.
 *   MOTOR  Motor at full throttle for motor_run_ms. Blue blinks, red on.
 *   GLIDE  Motor off. Blue blinks, red off.
 *   DT     Dethermalizer deploys after DT_DELAY_SECS from launch.
 *          Blue and red both blink.
 */
#ifdef F_CPU
#undef F_CPU
#endif

#define F_CPU 8000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <util/atomic.h>
#include <stdint.h>
#include <stdbool.h>

/* ================================================================
 * User-configurable parameters
 * ================================================================ */
#define MOTOR_RUN_MS_DEFAULT  7000u  /* motor run if EEPROM value is absent/invalid */
#define MOTOR_RUN_MS_MAX     20000u  /* values above this are treated as invalid    */
#define DT_DELAY_SECS           90u  /* seconds from launch until DT servo deploys  */
#define BLINK_HALF_MS  500u   /* LED blink half-period (ms) — 500 = 1 Hz   */

/* EEPROM layout */
uint16_t EEMEM ee_motor_run_ms;   /* programmed motor run time in ms */

/*
 * Standard RC servo pulse widths.
 * Adjust to match your ESC/servo endpoint calibration.
 */
#define PULSE_OFF_MS    1u    /* 1 ms → motor off / servo stowed   */
#define PULSE_ON_MS     2u    /* 2 ms → full throttle / DT deployed */

/* ================================================================
 * Hardware pin assignments  (match schematic before changing)
 * ================================================================ */
#define PIN_MOTOR   PB3
#define PIN_DT      PB4
#define PIN_RED     PB1
#define PIN_BLUE    PB0
#define PIN_BTN     PB2

/*
 * The DT servo pulse is offset this many ms into the 20 ms frame
 * so the two PWM channels never overlap.
 * Must satisfy: DT_FRAME_OFFSET > PULSE_ON_MS  (i.e. > 2).
 */
#define DT_FRAME_OFFSET  3u

/* ================================================================
 * State machine
 * ================================================================ */
typedef enum { S_IDLE, S_MOTOR, S_GLIDE, S_DT } state_t;

/* ================================================================
 * ISR-shared variables
 * ================================================================ */
static volatile uint32_t g_ms       = 0;             /* 1 ms system tick  */
static volatile uint8_t  g_motor_pw = PULSE_OFF_MS;  /* motor pulse width */
static volatile uint8_t  g_dt_pw    = PULSE_OFF_MS;  /* DT servo pw       */
static volatile uint8_t  g_led_st  = 0;              /*  LED saved state  */
static volatile uint8_t  g_led_req  = 0;             /* LED required state  */

static inline void set_led(uint8_t pin, bool on)
{
    if (on) PORTB |=  (1 << pin);
    else    PORTB &= ~(1 << pin);
}

/* ================================================================
 * Timer0 Compare-Match-A ISR — fires every 1 ms
 *
 * Generates two software servo signals inside a 20 ms frame (50 Hz):
 *   Motor channel (PB3): pulse starts at cycle 0
 *   DT channel    (PB4): pulse starts at cycle DT_FRAME_OFFSET
 *
 * Timer setup (see main):
 *   CTC mode, prescaler /64, OCR0A = 124
 *   → 8 000 000 / 64 / 125 = 1000 Hz  →  1 ms period
 * ================================================================ */
ISR(TIMER0_COMPA_vect)
{
    static uint8_t cyc = 0;

    g_ms++;

    /* Motor channel on PB3 */
    if (cyc == 0)
        PORTB |= (1 << PIN_MOTOR);
    if (cyc == g_motor_pw)
        PORTB &= ~(1 << PIN_MOTOR);

    /* DT servo channel on PB4, offset to avoid overlap with motor pulse */
    if (cyc == DT_FRAME_OFFSET)
        PORTB |= (1 << PIN_DT);
    if (cyc == DT_FRAME_OFFSET + g_dt_pw)
        PORTB &= ~(1 << PIN_DT);

    if (++cyc >= 20u)
        cyc = 0;

    if (g_led_req != g_led_st) {
      set_led(PIN_RED, (g_led_req >> PIN_RED) & 1);
      set_led(PIN_BLUE, (g_led_req >> PIN_BLUE) & 1);
      g_led_st = g_led_req;
    }
}



/* Request a LED state change; the ISR applies it at the end of each 1 ms tick. */
static inline void led(uint8_t pin, bool on)
{
    if (on) g_led_req |=  (1 << pin);
    else    g_led_req &= ~(1 << pin);
}

/* ================================================================
 * Utility functions
 * ================================================================ */

/* Atomic read of the 32-bit millisecond counter. */
static uint32_t millis(void)
{
    uint32_t v;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { v = g_ms; }
    return v;
}

/* Busy-wait using the ISR-driven tick (interrupts remain enabled). */
static uint8_t wait_ms(uint16_t ms, uint8_t bpressed)
{
    uint32_t until = millis() + ms;
    uint8_t result = 1;
    while (millis() < until) {
      if (bpressed != ((PINB >> PIN_BTN) & 1)) {
	result = 0;
      }
    }
    return result;
    
}

/*
 * Returns the button hold duration in ms on release, 0 on any other call.
 * Both edges are debounced by 20 ms.
 * Call repeatedly from the main loop; do not call from an ISR.
 */
static uint32_t button_held_ms(void)
{
    static uint8_t  btn  = 1;   /* last confirmed level: 1=released, 0=pressed */
    static uint32_t t0   = 0;   /* millis() when press was confirmed            */
    uint8_t cur = (PINB >> PIN_BTN) & 1;

    if (btn == 1 && cur == 0) {             /* potential falling edge */
        if (wait_ms(20, cur)) {
            btn = 0;
            t0  = millis();
        }
    } else if (btn == 0 && cur == 1) {      /* potential rising edge  */
        if (wait_ms(20, cur)) {
            btn = 1;
            return millis() - t0;
        }
    }
    return 0;
}

/* Set motor ESC pulse width (uint8_t write is atomic on AVR). */
static void motor_set(bool on)
{
    g_motor_pw = on ? PULSE_ON_MS : PULSE_OFF_MS;
}

/* Set DT servo pulse width. */
static void dt_set(bool deployed)
{
    g_dt_pw = deployed ? PULSE_ON_MS : PULSE_OFF_MS;
}


/* ================================================================
 * Main
 * ================================================================ */
int main(void)
{
    /* Outputs: motor, DT servo, red LED, blue LED.
     * PIN_BTN (PB2) is input; external 10 kΩ pull-up holds it high. */
    DDRB  = (1 << PIN_MOTOR) | (1 << PIN_DT) |
            (1 << PIN_RED)   | (1 << PIN_BLUE);
    PORTB = 0;   /* all outputs low; LEDs are driven via g_led_req / ISR */

    /* Timer0: CTC mode, prescaler /64, OCR0A = 124  →  1 ms tick @ 8 MHz */
    TCCR0A = (1 << WGM01);
    TCCR0B = (1 << CS01) | (1 << CS00);
    OCR0A  = 124;
    TIMSK  = (1 << OCIE0A);
    sei();

    uint16_t motor_run_ms = eeprom_read_word(&ee_motor_run_ms);
    if (motor_run_ms == 0 || motor_run_ms > MOTOR_RUN_MS_MAX)
        motor_run_ms = MOTOR_RUN_MS_DEFAULT;

    state_t  state       = S_IDLE;
    uint32_t launch_time = 0;

    for (;;) {
        /* ---- Button handling ------------------------------------------ */
        uint32_t held = button_held_ms();
        if (state == S_IDLE && held >= 2000u) {
            /* Programming: hold duration → new motor run time */
            uint16_t new_val = (held > MOTOR_RUN_MS_MAX)
                               ? MOTOR_RUN_MS_MAX : (uint16_t)held;
            eeprom_write_word(&ee_motor_run_ms, new_val);
            motor_run_ms = new_val;
            /* Confirm with two alternating blue/red blinks */
            for (uint8_t i = 0; i < 2; i++) {
                led(PIN_BLUE, true);  led(PIN_RED, false); wait_ms(200, 1);
                led(PIN_BLUE, false); led(PIN_RED, true);  wait_ms(200, 1);
            }
        } else if (state == S_IDLE && held >= 500u) {
            /* Launch */
            launch_time = millis();
            motor_set(true);
            dt_set(false);
            state = S_MOTOR;
        } else if (state != S_IDLE && held >= 250u) {
            /* Abort flight, return to idle */
            motor_set(false);
            dt_set(false);
            state = S_IDLE;
        }

        /* Compute elapsed after the button handler so a fresh launch_time
         * is used immediately on the same iteration.                      */
        uint32_t now     = millis();
        uint32_t elapsed = now - launch_time;

        /* ---- State machine --------------------------------------------- */
        switch (state) {

        case S_IDLE:
	    led(PIN_BLUE, true);
	    led(PIN_RED , false);
            break;

        case S_MOTOR:
	    led(PIN_BLUE, (bool)((now / BLINK_HALF_MS) & 1));
            led(PIN_RED,  true);
            if (elapsed >= motor_run_ms) {
                motor_set(false);
                state = S_GLIDE;
            }
            break;

        case S_GLIDE:
	    led(PIN_BLUE, (bool)((now / BLINK_HALF_MS) & 1));
            led(PIN_RED,  false);
            if (elapsed >= (uint32_t)DT_DELAY_SECS * 1000UL) {
                dt_set(true);
                state = S_DT;
            }
            break;

        case S_DT: {
            bool b = (now / BLINK_HALF_MS) & 1;
            led(PIN_BLUE, b);
            led(PIN_RED,  b);
            break;
        }

        } /* switch */
    } /* for */
}
