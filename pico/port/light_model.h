/*------------------------------------------------------------------------------
* light_model.h : colour -> PWM duty for the light controller, with the
* thermal and power limits from hardware/light-controller/README.md
*
*   8-bit RGBW in -> optional white synthesis -> fade -> gamma 2.2
*   -> per-channel calibration gain -> NTC derating -> power cap -> duty 0..1
*
* Pure arithmetic, no hardware, so it runs in the host tests.
*-----------------------------------------------------------------------------*/
#ifndef LIGHT_MODEL_H
#define LIGHT_MODEL_H
#include <stdint.h>
#include <stdbool.h>
#include "mav_route.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { LM_R, LM_G, LM_B, LM_W, LM_N };

/* Electrical power of each string at 100 % (0.67 A x string voltage):
 * red ~3 x 2.2 V, the others ~3 x 3.1-3.3 V. Watts. */
extern const float LM_FULL_W[LM_N];

#define LM_DERATE_START_C   60.0f
#define LM_DERATE_ZERO_C    80.0f
#define LM_POWER_TAU_S      30.0f

typedef struct {
    float gain[LM_N];      /* white balance, 0..1                          */
    float white_mix;       /* 0..1: share of common RGB moved to W when a
                              command has no W of its own                  */
    float budget_w;        /* average power allowed over LM_POWER_TAU_S    */
} light_cal_t;

typedef struct {
    light_cal_t cal;
    float    from[LM_N], to[LM_N], cur[LM_N];   /* 0..255, after white mix */
    uint32_t fade_start_ms, fade_ms;
    /* outputs and diagnostics */
    float    duty[LM_N];   /* 0..1, what goes to the PWM                    */
    float    req_w;        /* power the colour asks for                     */
    float    out_w;        /* power actually delivered                      */
    float    avg_w;        /* running average, LM_POWER_TAU_S time constant */
    float    derate;       /* 0..1 from temperature                         */
    float    cap;          /* 0..1 from the power budget                    */
} light_model_t;

void lm_default_cal(light_cal_t *cal);
void lm_init(light_model_t *m, const light_cal_t *cal);
void lm_set_cal(light_model_t *m, const light_cal_t *cal);

/* Start moving to a new colour. */
void lm_command(light_model_t *m, const light_cmd_t *cmd, uint32_t now_ms);

/* Advance by dt_s and recompute duty[]. `temp_ok` false (NTC open or
 * shorted) halves the output rather than trusting a broken sensor. */
void lm_update(light_model_t *m, uint32_t now_ms, float dt_s, float temp_c, bool temp_ok);

/* White synthesis on its own, exposed for tests. */
void lm_mix_white(const light_cmd_t *cmd, float white_mix, float out[LM_N]);

#ifdef __cplusplus
}
#endif
#endif
