#ifndef NORTHSTAR_UPPER_BMI088_H_
#define NORTHSTAR_UPPER_BMI088_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t  acc_id;
    uint8_t  gyro_id;
    uint8_t  inited;
    uint8_t  bias_ready;
    uint32_t sample_count;
    uint32_t bias_count;
    float    acc_raw_g[3];
    float    gyro_raw_dps[3];
    float    gyro_bias_dps[3];
} upper_bmi088_diag_t;

extern volatile upper_bmi088_diag_t g_upper_bmi_diag;

int  UpperBmi088_Init(void);
void UpperBmi088_Update(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_UPPER_BMI088_H_ */
