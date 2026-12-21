#ifndef NS_VMC_H
#define NS_VMC_H
#include "ns_chassis.h"
#ifdef __cplusplus
extern "C" {
#endif
/* L is hip-to-axle distance, alpha is rearward axle angle in the body frame.
 * Inputs q are [217,117] on one side in CAD joint coordinates.
 * This independent module handles virtual work only, not contact estimation. */
typedef struct {
    float length, angle, dlength, dangle;
    float dL_ddelta, da_ddelta;
} NsLeg;
int ns_vmc_state(const NsConfig *cfg,const float q[2],const float dq[2],NsLeg *leg);
int ns_vmc_torque(const NsLeg *leg,float extension_n,float swing_nm,float tau_nm[2]);
int ns_vmc_force(const NsLeg *leg,const float tau_nm[2],float *extension_n,float *swing_nm);
#ifdef __cplusplus
}
#endif
#endif
