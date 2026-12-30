/*------------------------------------------------------------------------------
* nav_report.c : rtk_t -> nav_report_t (see nav_report.h)
*-----------------------------------------------------------------------------*/
#include "nav_report.h"
#include <math.h>
#include <string.h>

bool nav_report(nav_report_t *r, const rtk_t *rtk, double geoid_sep)
{
    const sol_t *sol = &rtk->sol;
    double pos[3], enu[3], P[9], Q[9], azel[2 * MAXSAT], dop[4];
    int i, ns = 0;

    memset(r, 0, sizeof(*r));
    if (sol->stat == SOLQ_NONE || sol->time.time == 0) return false;

    r->time = sol->time;
    r->stat = sol->stat;
    r->sats = sol->ns;
    r->age  = sol->age;

    ecef2pos(sol->rr, pos);
    r->lat       = pos[0] * R2D;
    r->lon       = pos[1] * R2D;
    r->geoid_sep = geoid_sep;
    r->alt_msl   = pos[2] - geoid_sep;

    /* Real DOP from the geometry actually used, rather than a flattering
     * constant: ArduPilot's arming checks look at HDOP. */
    for (i = 0; i < MAXSAT; i++) {
        if (!rtk->ssat[i].vs) continue;
        azel[ns * 2]     = rtk->ssat[i].azel[0];
        azel[ns * 2 + 1] = rtk->ssat[i].azel[1];
        ns++;
    }
    if (ns >= 4) {
        dops(ns, azel, rtk->opt.elmin, dop);
        r->hdop = (float)dop[2];
        r->vdop = (float)dop[3];
        r->dop_valid = true;
    }

    /* qr is the ECEF covariance as xx,yy,zz,xy,yz,zx. */
    P[0] = sol->qr[0]; P[4] = sol->qr[1]; P[8] = sol->qr[2];
    P[1] = P[3] = sol->qr[3];
    P[5] = P[7] = sol->qr[4];
    P[2] = P[6] = sol->qr[5];
    covenu(pos, P, Q);
    r->sd_e = (float)sqrt(Q[0] > 0 ? Q[0] : 0);
    r->sd_n = (float)sqrt(Q[4] > 0 ? Q[4] : 0);
    r->sd_u = (float)sqrt(Q[8] > 0 ? Q[8] : 0);

    /* Velocity comes from pntpos()'s Doppler solution: relpos() only
     * overwrites rr[0..2], so rr[3..5] is this epoch's estimate. estvel() can
     * leave it stale if it failed to converge, and feeding the EKF a wrong
     * velocity is far worse than feeding it none -- so sanity-check the
     * magnitude and report no velocity rather than guess. */
    ecef2enu(pos, sol->rr + 3, enu);
    if (norm(sol->rr + 3, 3) < 100.0) {
        r->vn = (float)enu[1];
        r->ve = (float)enu[0];
        r->vd = (float)(-enu[2]);
        r->speed_acc = 0.2f;             /* typical L1 Doppler, conservative */
        r->vel_valid = true;
    }
    return true;
}
