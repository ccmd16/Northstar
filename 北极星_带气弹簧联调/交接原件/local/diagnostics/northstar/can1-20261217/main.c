/* 北极星上电开启外部 5 V，CAN1 默认只监听，只允许调试器触发固定的达妙读参。 */
#include <errno.h>
#include <soc.h>
#include <stm32h7xx_ll_gpio.h>
#include "JointRead.h"
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

typedef struct
{
    uint32_t key, count, lastMs, flags, length;
    uint8_t data[8];
} FrameRecord;

volatile struct
{
    uint32_t magic;
    int32_t initError;
    uint32_t ready, uptime, total, used, dropped, rxErrors, overruns;
    FrameRecord frames[64];
} CanWatch;

static const struct device *const bus = DEVICE_DT_GET(DT_NODELABEL(fdcan1));

/* 调试器只能触发一次固定表读取，不接受串口命令。开机时请求字为零。 */
volatile struct
{
    uint32_t magic, request, running, finished;
    int32_t error;
    uint32_t sent, replies, duplicate;
    uint32_t replyId[JointReadCount], value[JointReadCount];
} JointWatch;

static volatile unsigned waiting;
static volatile int txError;
static K_SEM_DEFINE(txComplete, 0, 1);

static void captureReply(const struct can_frame *f)
{
    unsigned index = waiting - 1u;
    uint32_t value;
    if (index >= JointReadCount || f->flags != 0 || f->id == JointReadId ||
        f->id == 0x201 || f->id == 0x202 ||
        !JointReadReply(index, f->data, f->dlc, &value)) {
        return;
    }
    if ((JointWatch.replies & BIT(index)) != 0u) {
        JointWatch.duplicate |= BIT(index);
        return;
    }
    JointWatch.replyId[index] = f->id;
    JointWatch.value[index] = value;
    JointWatch.replies |= BIT(index);
}

bool z_arm_on_enter_cpu_idle(void)
{
    return false;
}

static void capture(const struct device *dev, struct can_frame *f, void *arg)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(arg);
    if (waiting) {
        captureReply(f);
    }
    uint32_t key = f->id | ((f->flags & CAN_FRAME_IDE) ? BIT(31) : 0u);
    uint32_t i = 0;
    while (i < CanWatch.used && CanWatch.frames[i].key != key) {
        ++i;
    }
    if (i == ARRAY_SIZE(CanWatch.frames)) {
        ++CanWatch.dropped;
        return;
    }
    volatile FrameRecord *row = &CanWatch.frames[i];
    row->key = key;
    row->lastMs = k_uptime_get_32();
    row->flags = f->flags;
    row->length = (f->flags & CAN_FRAME_RTR) ? 0u : MIN(f->dlc, 8u);
    for (int j = 0; j < 8; ++j) {
        row->data[j] = j < row->length ? f->data[j] : 0u;
    }
    ++row->count;
    if (i == CanWatch.used) {
        ++CanWatch.used;
    }
    ++CanWatch.total;
}

static int listen(void)
{
    const struct device *port = DEVICE_DT_GET(DT_NODELABEL(gpiod));
    const struct device *power = DEVICE_DT_GET(DT_NODELABEL(gpioc));
    if (!device_is_ready(port) || !device_is_ready(power)) {
        return -ENODEV;
    }
    int rc = gpio_pin_configure(port, 1, GPIO_INPUT | GPIO_PULL_UP);
    if (rc != 0) {
        return rc;
    }
    /* 先让 CAN1 发送脚保持输入，再开启 MC02 外供 5 V。其余两路电源不动。 */
    rc = gpio_pin_configure(power, 15, GPIO_OUTPUT_HIGH);
    if (rc != 0) {
        return rc;
    }
    if (!device_is_ready(bus)) {
        return -ENODEV;
    }
    rc = can_set_mode(bus, CAN_MODE_LISTENONLY);
    if (rc != 0 || can_get_mode(bus) != CAN_MODE_LISTENONLY) {
        return rc ? rc : -EIO;
    }
    rc = can_set_bitrate(bus, 1000000u);
    if (rc != 0) {
        return rc;
    }
    struct can_filter filter = {0};
    rc = can_add_rx_filter(bus, capture, NULL, &filter);
    if (rc < 0) {
        return rc;
    }
    filter.flags = CAN_FILTER_IDE;
    rc = can_add_rx_filter(bus, capture, NULL, &filter);
    return rc < 0 ? rc : can_start(bus);
}

static const struct device *const uart = DEVICE_DT_GET(DT_NODELABEL(usart1));

static void sendText(const char *text)
{
    while (*text != '\0') {
        uart_poll_out(uart, (uint8_t)*text++);
    }
}

/* 预期编号始终显示，新增帧单独列出，避免把配置或旧数据误当作电机在线。 */
static void report(uint32_t now)
{
    static const uint32_t ids[] = {0x201, 0x202, 0x013, 0x014, 0x015, 0x016};
    static uint32_t previous[ARRAY_SIZE(CanWatch.frames)];
    uint32_t counts[ARRAY_SIZE(ids)] = {0};
    char line[192];
    uint32_t used = CanWatch.used;

    snprintk(line, sizeof(line), "CAN1 LISTEN ms=%u init=%d total=%u ids=%u err=%u overrun=%u drop=%u\r\n",
             now, CanWatch.initError, CanWatch.total, used, CanWatch.rxErrors,
             CanWatch.overruns, CanWatch.dropped);
    sendText(line);
    for (uint32_t i = 0; i < used; ++i) {
        /* 只在复制单条记录时屏蔽中断，串口发送不占用 CAN 接收回调。 */
        unsigned int key = irq_lock();
        FrameRecord row = CanWatch.frames[i];
        irq_unlock(key);
        uint32_t added = row.count - previous[i];
        previous[i] = row.count;
        for (size_t j = 0; j < ARRAY_SIZE(ids); ++j) {
            if (row.key == ids[j]) {
                counts[j] = added;
            }
        }
        if (added == 0) {
            continue;
        }
        char raw[17] = {0};
        for (uint32_t j = 0; j < row.length; ++j) {
            snprintk(raw + j * 2, 3, "%02X", (unsigned int)row.data[j]);
        }
        snprintk(line, sizeof(line), "RX %s0x%03X +%u last_ms=%u data=%s\r\n",
                 (row.key & BIT(31)) ? "ext " : "", row.key & 0x1fffffffu,
                 added, row.lastMs, raw);
        sendText(line);
    }
    snprintk(line, sizeof(line), "DELTA 0x201=%u 0x202=%u 0x013=%u 0x014=%u 0x015=%u 0x016=%u\r\n",
             counts[0], counts[1], counts[2], counts[3], counts[4], counts[5]);
    sendText(line);
}

static void sent(const struct device *dev, int error, void *arg)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(arg);
    txError = error;
    k_sem_give(&txComplete);
}

/* Zephyr 4.4 的 M_CAN 驱动不支持 ONE_SHOT，限在停止配置期间设置硬件禁止重发位。 */
static int switchBus(bool query)
{
    int rc = can_stop(bus);
    if (rc != 0) {
        return rc;
    }
    rc = can_set_mode(bus, query ? CAN_MODE_NORMAL : CAN_MODE_LISTENONLY);
    if (rc != 0) {
        return rc;
    }
    const uint32_t config = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE;
    if ((FDCAN1->CCCR & config) != config || FDCAN1->TXBRP != 0u) {
        return -EBUSY;
    }
    if (query) {
        SET_BIT(FDCAN1->CCCR, FDCAN_CCCR_DAR);
    } else {
        CLEAR_BIT(FDCAN1->CCCR, FDCAN_CCCR_DAR);
    }
    return can_start(bus);
}

static int readJoints(void)
{
    if (FDCAN1->TXBRP != 0u || (FDCAN1->CCCR & FDCAN_CCCR_MON) == 0u) {
        return -EBUSY;
    }
    int rc = switchBus(true);
    if (rc != 0) {
        return rc;
    }
    /* 确认无待发帧、禁止重发后才接通 PD1。保持上拉，退出时先断开发送脚。 */
    if (FDCAN1->CCCR != FDCAN_CCCR_DAR || FDCAN1->TXBRP != 0u) {
        return -EIO;
    }
    LL_GPIO_SetAFPin_0_7(GPIOD, LL_GPIO_PIN_1, LL_GPIO_AF_9);
    LL_GPIO_SetPinMode(GPIOD, LL_GPIO_PIN_1, LL_GPIO_MODE_ALTERNATE);
    for (unsigned i = 0; i < JointReadCount; ++i) {
        struct can_frame frame = {.id = JointReadId, .dlc = 8, .flags = 0};
        if (!JointReadPacket(i, frame.data) || FDCAN1->CCCR != FDCAN_CCCR_DAR ||
            FDCAN1->TXBRP != 0u) {
            return -EIO;
        }
        k_sem_reset(&txComplete);
        txError = -ETIMEDOUT;
        waiting = i + 1;
        rc = can_send(bus, &frame, K_NO_WAIT, sent, NULL);
        if (rc != 0) {
            return rc;
        }
        if (k_sem_take(&txComplete, K_MSEC(20)) != 0 || txError != 0) {
            return txError != 0 ? txError : -ETIMEDOUT;
        }
        ++JointWatch.sent;
        /* 逐项等待，超时保持未读标记，不重发、不补零。 */
        k_sleep(K_MSEC(25));
        waiting = 0;
    }
    return 0;
}

static void checkRequest(void)
{
    if (JointWatch.request == 0u) {
        return;
    }
    uint32_t trigger = JointWatch.request;
    JointWatch.request = 0;
    if (trigger != 0x52443336u || !CanWatch.ready || JointWatch.running) {
        return;
    }
    JointWatch.running = 1;
    JointWatch.sent = 0;
    JointWatch.replies = 0;
    JointWatch.duplicate = 0;
    int rc = readJoints();
    LL_GPIO_SetPinMode(GPIOD, LL_GPIO_PIN_1, LL_GPIO_MODE_INPUT);
    waiting = 0;
    int restore = switchBus(false);
    if (restore != 0 || FDCAN1->CCCR != FDCAN_CCCR_MON) {
        CanWatch.initError = restore != 0 ? restore : -EIO;
        CanWatch.ready = 0;
        rc = CanWatch.initError;
    }
    JointWatch.error = rc;
    JointWatch.request = 0;
    ++JointWatch.finished;
    JointWatch.running = 0;
    if (!device_is_ready(uart)) {
        return;
    }
    char text[120];
    snprintk(text, sizeof(text), "DM READ sent=%u mask=%03X duplicate=%03X rc=%d listen=%u\r\n",
             JointWatch.sent, JointWatch.replies, JointWatch.duplicate, rc, CanWatch.ready);
    sendText(text);
    for (unsigned i = 0; i < JointReadCount; ++i) {
        if ((JointWatch.replies & BIT(i)) != 0u) {
            uint8_t request[8];
            JointReadPacket(i, request);
            snprintk(text, sizeof(text), "DM id=%u rid=%02X rx=%03X value=%u\r\n",
                     request[0], request[3], JointWatch.replyId[i], JointWatch.value[i]);
            sendText(text);
        }
    }
}

int main(void)
{
    CanWatch.magic = 0x4e533031u;
    CanWatch.initError = listen();
    CanWatch.ready = (CanWatch.initError == 0);
    JointWatch.magic = 0x4e53444du;
    uint32_t next = k_uptime_get_32() + 1000u;
    while (true) {
        checkRequest();
        CanWatch.uptime = k_uptime_get_32();
        if (CanWatch.ready) {
            CanWatch.rxErrors = can_stats_get_bit_errors(bus) + can_stats_get_crc_errors(bus)
                + can_stats_get_form_errors(bus) + can_stats_get_stuff_errors(bus);
            CanWatch.overruns = can_stats_get_rx_overruns(bus);
        }
        if ((int32_t)(CanWatch.uptime - next) >= 0 && device_is_ready(uart)) {
            next += 1000u;
            report(CanWatch.uptime);
        }
        k_sleep(K_MSEC(20));
    }
}
