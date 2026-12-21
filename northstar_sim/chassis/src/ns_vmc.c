#include "ns_vmc.h"
#include <math.h>
#include <string.h>

static int regular(const NsLeg *l) {
    return l && isfinite(l->dL_ddelta) && l->dL_ddelta>1.e-4f && isfinite(l->da_ddelta);
}

/* Local Hermite interpolation of the CAD branch. Value and derivative are
 * computed together, so reported virtual power matches joint power. */
static float hermite(float p,float q,float dp,float dq,float h,float t,float *d) {
    float a=2.f*(p-q)+h*(dp+dq), b=3.f*(q-p)-h*(2.f*dp+dq);
    *d=((3.f*a*t+2.f*b)*t)/h+dp;
    return ((a*t+b)*t+h*dp)*t+p;
}
int ns_vmc_state(const NsConfig *cfg,const float q[2],const float dq[2],NsLeg *l) {
    if (!l) return 0;
    memset(l,0,sizeof(*l));
    if (!q || !dq || !ns_check_config(cfg)) return 0;
    float d=q[1]-q[0],dd=dq[1]-dq[0];
    if (!isfinite(d) || !isfinite(dd) || d<cfg->nodes[0].delta-.045f ||
        d>cfg->nodes[NS_NODES-1].delta+.045f) return 0;
    unsigned k=0;
    while (k<NS_NODES-2 && d>cfg->nodes[k+1].delta) k++;
    const NsNode *a=cfg->nodes+k,*b=a+1;
    float h=b->delta-a->delta,t=(d-a->delta)/h;
    l->length=hermite(a->length,b->length,a->length_slope,b->length_slope,h,t,&l->dL_ddelta);
    l->angle=q[0]+hermite(-a->bench_q[0],-b->bench_q[0],a->angle_slope,b->angle_slope,h,t,&l->da_ddelta);
    l->dlength=l->dL_ddelta*dd;
    l->dangle=dq[0]+l->da_ddelta*dd;
    return regular(l) && isfinite(l->length) && isfinite(l->angle) && isfinite(l->dlength) && isfinite(l->dangle);
}

int ns_vmc_torque(const NsLeg *l,float f,float m,float t[2]) {
    if (!t) return 0;
    t[0]=t[1]=0;
    if (!regular(l) || !isfinite(f) || !isfinite(m)) return 0;
    float b=f*l->dL_ddelta + m*l->da_ddelta;
    if (!isfinite(b) || !isfinite(m-b)) return 0;
    t[0]=m-b; t[1]=b;
    return 1;
}

int ns_vmc_force(const NsLeg *l,const float t[2],float *f,float *m) {
    if (!f || !m) return 0;
    *f=*m=0;
    if (!regular(l) || !t || !isfinite(t[0]) || !isfinite(t[1])) return 0;
    float sum=t[0]+t[1], force=(t[1]-l->da_ddelta*sum)/l->dL_ddelta;
    if (!isfinite(force) || !isfinite(sum)) return 0;
    *f=force;*m=sum;
    return 1;
}
