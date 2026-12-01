/*------------------------------------------------------------------------------
* light_pwm.c : AL8860 PWM and the NTC / battery ADC (see light_pwm.h)
*
* 500 Hz, 16-bit. The AL8860 datasheet recommends dimming below 500 Hz and
* quotes better than 1 % accuracy from 1 % to 100 % duty at 500 Hz; going
* faster trades away low-level resolution to the 0.1 ms soft start.
*
* The four pulses are spread across the period so that up to 25 % duty no two
* strings draw from the pack at once (lower input ripple, and a bench supply
* sees one string at a time):
*   slice 4 A red   [0, d)      slice 4 B blue  [T-d, T)  (inverted output)
*   slice 1 A green [T/2, ..)   slice 1 B white [.., T/2) (counter starts at T/2)
* An inverted output is off when its level exceeds TOP, so TOP is 0xFFFE and
* "off" is 0xFFFF.
*-----------------------------------------------------------------------------*/
#include "light_pwm.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/adc.h"
#include <math.h>

#define PWM_HZ     500
#define PWM_TOP    0xFFFE
#define PWM_N      (PWM_TOP + 1)          /* counts per period */

static const uint pins[LM_N] = { 8, 2, 9, 3 };   /* R G B W */

void light_pwm_hold_off(void)
{
    for (int i = 0; i < LM_N; i++) {
        gpio_init(pins[i]);                 /* SIO, output value 0 */
        gpio_put(pins[i], 0);
        gpio_set_dir(pins[i], GPIO_OUT);
    }
}

/* As early as the runtime allows: the CTRL pins have 10k pull-downs, but an
 * undriven pin is still a pin we have not decided about. */
static void __attribute__((constructor)) early_off(void) { light_pwm_hold_off(); }

static inline bool inverted(uint pin) { return pwm_gpio_to_channel(pin) == PWM_CHAN_B; }

static void set_one(uint pin, float duty)
{
    uint32_t d = (uint32_t)lroundf((duty < 0 ? 0 : duty > 1 ? 1 : duty) * PWM_N);
    if (d > PWM_N) d = PWM_N;
    pwm_set_gpio_level(pin, (uint16_t)(inverted(pin) ? PWM_N - d : d));
}

void light_pwm_init(void)
{
    uint s1 = pwm_gpio_to_slice_num(2), s4 = pwm_gpio_to_slice_num(8);
    pwm_config c = pwm_get_default_config();

    light_pwm_hold_off();
    pwm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / ((float)PWM_HZ * PWM_N));
    pwm_config_set_wrap(&c, PWM_TOP);
    pwm_config_set_output_polarity(&c, false, true);
    pwm_init(s1, &c, false);
    pwm_init(s4, &c, false);
    for (int i = 0; i < LM_N; i++) set_one(pins[i], 0.0f);   /* every output low */
    pwm_set_counter(s1, PWM_N / 2);
    pwm_set_counter(s4, 0);
    pwm_set_mask_enabled((1u << s1) | (1u << s4));
    /* Compare levels are double-buffered and only take effect when the
     * counter wraps. Until then an inverted output still sees the level
     * pwm_init() wrote (0), and inverted 0 is "on": handing the pins over
     * straight away put white (slice 1 B, counter started half way) at full
     * current for about 1 ms at every boot. Wait for both slices to wrap. */
    busy_wait_us(2 * 1000000 / PWM_HZ);
    for (int i = 0; i < LM_N; i++) gpio_set_function(pins[i], GPIO_FUNC_PWM);
}

void light_pwm_set(const float duty[LM_N])
{
    for (int i = 0; i < LM_N; i++) set_one(pins[i], duty[i]);
}

/* --- sensors --------------------------------------------------------------- */
static float temp_f = 25.0f, vbat_f = 0.0f, ntc_v = 1.65f;
static bool  primed;

void light_sense_init(void)
{
    adc_init();
    adc_gpio_init(26);
    adc_gpio_init(27);
}

void light_sense_poll(void)
{
    const float k = 3.3f / 4095.0f;
    float v, vb;
    adc_select_input(0);
    v = adc_read() * k;
    adc_select_input(1);
    vb = adc_read() * k * 11.0f;
    if (!primed) { ntc_v = v; vbat_f = vb; primed = true; }
    ntc_v  += (v - ntc_v) * 0.1f;           /* ~0.1 s at 100 Hz */
    vbat_f += (vb - vbat_f) * 0.1f;
    if (ntc_v > 0.02f && ntc_v < 3.28f) {
        float r = 10000.0f * ntc_v / (3.3f - ntc_v);
        temp_f = 1.0f / (1.0f / 298.15f + logf(r / 10000.0f) / 3380.0f) - 273.15f;
    }
}

float light_sense_temp_c(bool *ok)
{
    /* Open NTC reads ~3.3 V (very cold), shorted ~0 V (very hot). */
    *ok = primed && ntc_v > 0.02f && ntc_v < 3.28f && temp_f > -40.0f && temp_f < 150.0f;
    return temp_f;
}

float light_sense_vbat(void) { return vbat_f; }
