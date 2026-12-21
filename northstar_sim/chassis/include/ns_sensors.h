#ifndef NS_SENSORS_H
#define NS_SENSORS_H
#include "ns_chassis.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Optional DBUS input. All IDs are zero-based. Only the verified right switch
 * selects stop/active. The test stage is deliberately independent of the radio. */
typedef struct {
    uint8_t right_switch, forward, yaw, verified;
    int8_t forward_sign, yaw_sign;
    uint16_t deadband;
    uint32_t timeout_us;
    float max_v,max_yaw;
} NsRcMap;
typedef struct {
    uint32_t time_us;
    int16_t raw[4];
    uint8_t switches[2], valid;
} NsRc;
int ns_dbus_read(NsRc *rc,const uint8_t *bytes,size_t n,uint32_t now_us);
void ns_rc_input(const NsRc *rc,const NsRcMap *map,uint32_t now_us,uint32_t permitted_mode,NsInput *in);

/* q_world_sensor is a unit wxyz quaternion from the platform attitude filter.
 * body_from_sensor maps measured vectors into +X forward +Y left +Z up.
 * gyro bias in sensor coordinates. Right-hand positive pitch is nose down. */
typedef struct {
    float body_from_sensor[9], gyro_bias[3];
    uint32_t timeout_us;
    uint8_t verified;
} NsImuMap;
int ns_attitude_input(const NsImuMap *map,const float q_world_sensor[4],const float omega_sensor[3],
                      uint32_t stamp_us,uint32_t now_us,NsInput *in);
#ifdef __cplusplus
}
#endif
#endif
