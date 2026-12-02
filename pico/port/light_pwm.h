/*------------------------------------------------------------------------------
* light_pwm.h : the light controller's four AL8860 channels and its sensors
*
*   GPIO 8 red, 2 green, 9 blue, 3 white: AL8860 CTRL through 1k/10k, high = on
*   GPIO 26 (ADC0): NTC TH1, 10k B3380 to GND with 10k to 3V3
*   GPIO 27 (ADC1): battery, 100k/10k divider (x11)
*-----------------------------------------------------------------------------*/
#ifndef LIGHT_PWM_H
#define LIGHT_PWM_H
#include <stdbool.h>
#include "light_model.h"

/* Drive the four CTRL pins low as plain GPIO. Runs from a constructor, before
 * main(), and is safe to call again. */
void light_pwm_hold_off(void);
/* Configure the PWM slices with every output off, then hand the pins over. */
void light_pwm_init(void);
/* duty[LM_N] in 0..1 */
void light_pwm_set(const float duty[LM_N]);

void  light_sense_init(void);
/* Sample both ADC channels; call at ~100 Hz. Filtered values are kept. */
void  light_sense_poll(void);
float light_sense_temp_c(bool *ok);
float light_sense_vbat(void);
#endif
