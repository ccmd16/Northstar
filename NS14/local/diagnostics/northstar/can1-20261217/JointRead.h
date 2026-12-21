#ifndef NORTHSTAR_JOINT_READ_H
#define NORTHSTAR_JOINT_READ_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

enum { JointReadCount = 12, JointReadId = 0x7ff };

/* 唯一允许的报文是达妙读参数。按官方例程补满八字节，禁止外部指定地址或数据。 */
static inline bool JointReadPacket(unsigned index, uint8_t data[8])
{
    static const uint8_t regs[] = {0x08, 0x07, 0x0a};
    if (index >= JointReadCount) {
        return false;
    }
    memset(data, 0, 8);
    data[0] = (uint8_t)(3 + index / 3);
    data[2] = 0x33;
    data[3] = regs[index % 3];
    return true;
}

/* 即使反馈 ID 设置错，也保留原始地址。只有帧头和当前读请求一致才记录。 */
static inline bool JointReadReply(unsigned index, const uint8_t *data, unsigned length,
                                  uint32_t *value)
{
    uint8_t expected[8];
    if (length != 8 || !JointReadPacket(index, expected) || memcmp(expected, data, 4)) {
        return false;
    }
    *value = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
             ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
    return true;
}

#endif
