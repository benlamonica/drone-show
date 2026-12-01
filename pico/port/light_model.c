/*------------------------------------------------------------------------------
* light_model.c : colour -> duty with thermal and power limits (light_model.h)
*-----------------------------------------------------------------------------*/
#include "light_model.h"
#include <math.h>
#include <string.h>

const float LM_FULL_W[LM_N] = { 4.4f, 6.6f, 6.4f, 6.2f };

void lm_default_cal(light_cal_t *cal)
{
    for (int i = 0; i < LM_N; i++) cal->gain[i] = 1.0f;
    cal->white_mix = 0.5f;
    cal->budget_w  = 5.0f;
}

void lm_init(light_model_t *m, const light_cal_t *cal)
{
    memset(m, 0, sizeof(*m));
    m->cal = *cal;
    m->derate = m->cap = 1.0f;
}

void lm_set_cal(light_model_t *m, const light_cal_t *cal) { m->cal = *cal; }

static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

void lm_mix_white(const light_cmd_t *cmd, float white_mix, float out[LM_N])
{
    float r = cmd->r, g = cmd->g, b = cmd->b, w = cmd->w;
    if (!cmd->has_w) {
        /* Move the common (grey) part of the colour onto the white string:
         * brighter and more efficient than making white from RGB. */
        float common = fminf(r, fminf(g, b)) * clamp01(white_mix);
        r -= common; g -= common; b -= common;
        w = common;
    }
    out[LM_R] = r; out[LM_G] = g; out[LM_B] = b; out[LM_W] = w;
}

void lm_command(light_model_t *m, const light_cmd_t *cmd, uint32_t now_ms)
{
    memcpy(m->from, m->cur, sizeof(m->from));
    lm_mix_white(cmd, m->cal.white_mix, m->to);
    m->fade_start_ms = now_ms;
    m->fade_ms = cmd->fade_ms;
    if (!m->fade_ms) memcpy(m->cur, m->to, sizeof(m->cur));
}

void lm_update(light_model_t *m, uint32_t now_ms, float dt_s, float temp_c, bool temp_ok)
{
    float lin[LM_N], req = 0.0f, k, out = 0.0f;
    int i;

    if (m->fade_ms) {
        float f = (float)(uint32_t)(now_ms - m->fade_start_ms) / (float)m->fade_ms;
        if (f >= 1.0f) { f = 1.0f; m->fade_ms = 0; }
        for (i = 0; i < LM_N; i++) m->cur[i] = m->from[i] + (m->to[i] - m->from[i]) * f;
    }

    for (i = 0; i < LM_N; i++) {
        lin[i] = powf(clamp01(m->cur[i] / 255.0f), 2.2f) * clamp01(m->cal.gain[i]);
        req += lin[i] * LM_FULL_W[i];
    }

    /* Temperature: full output to 60 C, linear to zero at 80 C. */
    if (!temp_ok)                          m->derate = 0.5f;
    else if (temp_c <= LM_DERATE_START_C)  m->derate = 1.0f;
    else if (temp_c >= LM_DERATE_ZERO_C)   m->derate = 0.0f;
    else m->derate = (LM_DERATE_ZERO_C - temp_c) / (LM_DERATE_ZERO_C - LM_DERATE_START_C);

    /* Power: flashes above the budget are free until the 30 s average
     * reaches it; from then on output is scaled to hold the average there. */
    k = 1.0f;
    if (m->avg_w >= m->cal.budget_w && req * m->derate > m->cal.budget_w)
        k = m->cal.budget_w / (req * m->derate);
    m->cap = k;

    for (i = 0; i < LM_N; i++) {
        m->duty[i] = clamp01(lin[i] * m->derate * k);
        out += m->duty[i] * LM_FULL_W[i];
    }
    m->req_w = req;
    m->out_w = out;
    {
        float a = dt_s / LM_POWER_TAU_S;
        if (a > 1.0f) a = 1.0f;
        if (a < 0.0f) a = 0.0f;
        m->avg_w += (out - m->avg_w) * a;
    }
}
