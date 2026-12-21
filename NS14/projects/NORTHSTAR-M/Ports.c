#include "Control.h"
#include <math.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/watchdog.h>
#include <stm32h7xx_ll_gpio.h>
#include "Ports.h"

#define DEV(x) DEVICE_DT_GET(DT_NODELABEL(x))
static const struct device *const portC = DEV(gpioc), *const portA = DEV(gpioa);
static const struct device *const spi = DEV(spi2), *const bus = DEV(fdcan1);
static const struct device *const rx = DEV(uart5), *const wd = DEV(iwdg);
static struct spi_config cfg = {
    .frequency = 8000000, .operation = SPI_WORD_SET(8) | SPI_MODE_CPOL | SPI_MODE_CPHA
};
/* 中断里只复制原始字节，数学换算留给主循环。 */
typedef struct {
    uint8_t bytes[8];
    uint32_t tick;
    bool valid;
} RawMotor;
static RawMotor rawMotor[6];
static Radio radio;
static bool busBad, txConnected, overflow;
static Crsf crsf;
static struct {
    uint8_t value;
    uint32_t tick;
} queue[256];
static volatile uint8_t head, tail;
static int channel;
static volatile int txResult;
K_SEM_DEFINE(done, 0, 1);

static bool transfer(bool gyro, int reg, uint8_t *bytes, int n)
{
    uint8_t tx[8] = {0}, data[8];
    int off = gyro ? 1 : 2;
    tx[0] = (uint8_t)(n ? reg | 128 : reg);
    if (!n) tx[1] = *bytes;
    int pin = gyro ? 3 : 0;
    struct spi_buf t = {tx, n ? n + off : 2}, r = {data, t.len};
    struct spi_buf_set a = {&t, 1}, b = {&r, 1};
    if (gpio_pin_set(portC,pin,0)) return false;
    int err = spi_transceive(spi, &cfg, &a, &b);
    if (gpio_pin_set(portC,pin,1) || err) return false;
    k_busy_wait(3);
    if (n) memcpy(bytes, data + off, n);
    return true;
}

static bool writeReg(bool gyro, int reg, uint8_t value)
{
    if (!transfer(gyro, reg, &value, 0)) return false;
    k_msleep(3);
    if (value == 0xb6) return true;
    uint8_t readback;
    return transfer(gyro, reg, &readback, 1) && readback == value;
}

static bool initImu(void)
{
    uint8_t v;
    if (!device_is_ready(spi) || gpio_pin_configure(portC,0,GPIO_OUTPUT_HIGH) ||
        gpio_pin_configure(portC,3,GPIO_OUTPUT_HIGH)) return false;
    k_msleep(40);
    transfer(false,0,&v,1);
    if (!writeReg(false,0x7e,0xb6) || !writeReg(true,0x14,0xb6)) return false;
    k_msleep(80);
    transfer(false,0,&v,1);
    return transfer(false,0,&v,1) && v == 0x1e && transfer(true,0,&v,1) && v == 0x0f &&
           writeReg(false,0x7d,4) && writeReg(false,0x7c,0) && writeReg(false,0x41,0) &&
           writeReg(false,0x40,0xab) && writeReg(true,0xf,0) &&
           writeReg(true,0x10,0x82) && writeReg(true,0x11,0) && writeReg(true,0x15,0x80);
}

static bool vector(bool gyro, const int *map, float *v)
{
    uint8_t d[6], ready;
    if (!transfer(gyro, gyro ? 10 : 3, &ready, 1) || !(ready & 0x80) ||
        !transfer(gyro, gyro ? 2 : 0x12, d, 6)) return false;
    for (int i = 0; i < 3; ++i) {
        int j = 2 * ((map[i] < 0 ? -map[i] : map[i]) - 1);
        int raw = (int16_t)(d[j] | (d[j+1] << 8));
        if (raw <= -32760 || raw >= 32760) return false;
        v[i] = raw * (map[i] < 0 ? -1 : 1) * (gyro ? 0.0010652644f : 3.f / 32768.f);
    }
    return true;
}

static bool attitude(Sample *u, const int *map)
{
    static float bias[3], lastPitch, lastRoll;
    static int samples;
    float a[3], g[3];
    if (!vector(false,map,a) || !vector(true,map,g)) {
        samples = 0;
        return false;
    }
    float norm = sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
    float pitch = atan2f(-a[0],hypotf(a[1],a[2])), roll = atan2f(a[1],a[2]);
    if (samples < 700) {
        if (samples == 0) {
            memset(bias,0,sizeof bias);
            lastPitch = pitch;
            lastRoll = roll;
        }
        if (fabsf(norm-1) > .04f || fabsf(pitch-lastPitch) > .025f ||
            fabsf(roll-lastRoll) > .025f || fabsf(g[0])+fabsf(g[1])+fabsf(g[2]) > .08f) {
            samples = 0;
            return false;
        }
        for (int i = 0; i < 3; ++i) bias[i] += g[i]/700;
        u->pitch = pitch;
        u->roll = roll;
        ++samples;
        return false;
    }
    for (int i = 0; i < 3; ++i) g[i] -= bias[i];
    u->rate = g[1]*cosf(u->roll) - g[2]*sinf(u->roll);
    u->yaw = g[2];
    u->pitch += u->rate*u->dt;
    u->roll += (g[0]+tanf(u->pitch)*(g[1]*sinf(u->roll)+g[2]*cosf(u->roll)))*u->dt;
    if (fabsf(norm-1) < .09f) {
        u->pitch += .003f*(pitch-u->pitch);
        u->roll += .003f*(roll-u->roll);
    }
    if (norm < .35f || norm > 2.5f || fabsf(u->pitch) > 1.25f || fabsf(u->roll) > 1.25f) {
        samples = 0;
        return false;
    }
    return true;
}

static void receive(const struct device *dev, struct can_frame *f, void *arg)
{
    int i = (f->id == 0x201 || f->id == 0x202) ? f->id - 0x201 :
            (f->id >= 0x13 && f->id <= 0x16) ? f->id - 0x11 : -1;
    if (f->flags || f->dlc != 8 || i < 0 || (i < 2 ? f->data[0] > 31 : (f->data[0] & 15) != i+1)) {
        busBad = true;
        return;
    }
    memcpy(rawMotor[i].bytes,f->data,8);
    rawMotor[i].tick = k_uptime_get_32();
    rawMotor[i].valid = true;
}

static void rxReady(const struct device *dev, void *arg)
{
    uint8_t val;
    while (uart_irq_update(dev) && uart_irq_rx_ready(dev)) {
        if (uart_fifo_read(dev,&val,1) < 1) break;
        if ((uint8_t)(head+1) == tail) {
            overflow = true;
            continue;
        }
        queue[head].value = val;
        queue[head].tick = k_uptime_get_32();
        ++head;
    }
}

static bool peripherals(void)
{
    struct uart_config rc = {
        .baudrate = 420000, .parity = UART_CFG_PARITY_NONE, .data_bits = UART_CFG_DATA_BITS_8,
        .stop_bits = UART_CFG_STOP_BITS_1,
        .flow_ctrl = UART_CFG_FLOW_CTRL_NONE
    };
    if (!device_is_ready(rx) || uart_configure(rx,&rc) || uart_irq_callback_user_data_set(rx,rxReady,NULL)) return false;
    uart_irq_rx_enable(rx);
    struct can_filter filter = {0};
    if (!device_is_ready(bus) || can_set_mode(bus,CAN_MODE_LISTENONLY) ||
        can_set_bitrate(bus,1000000) || can_add_rx_filter(bus,receive,NULL,&filter) < 0) return false;
    filter.flags = CAN_FILTER_IDE;
    return can_add_rx_filter(bus,receive,NULL,&filter) >= 0 && can_start(bus) == 0;
}

bool PortsInit(const Profile *p)
{
    ARG_UNUSED(p);
    if (!device_is_ready(portC) || gpio_pin_configure(portC,15,GPIO_OUTPUT_HIGH) ||
        gpio_pin_configure(DEV(gpiod),1,GPIO_INPUT|GPIO_PULL_UP) ||
        gpio_pin_configure(portA,15,GPIO_INPUT|GPIO_PULL_UP) ||
        gpio_pin_configure(portA,0,GPIO_INPUT|GPIO_PULL_UP) || !peripherals() || !initImu()) return false;
    struct wdt_timeout_cfg watchdog = {.window = {0,100}, .flags = WDT_FLAG_RESET_SOC};
    if (!device_is_ready(wd)) return false;
    channel = wdt_install_timeout(wd,&watchdog);
    return channel >= 0 && wdt_setup(wd,0) == 0;
}

void PortsSample(Sample *u, const Profile *p)
{
    enum can_state state;
    int key = gpio_pin_get(portA,15);
    u->key = key != 1;
    u->permit = gpio_pin_get(portA,0) == 0;
    u->imuOk = attitude(u,p->map);
    RawMotor snapshot[6];
    unsigned int lock = irq_lock();
    bool rcError = uart_err_check(rx) || overflow;
    overflow = false;
    uint8_t end = head;
    memcpy(snapshot,rawMotor,sizeof snapshot);
    u->now = k_uptime_get_32();
    bool bad = busBad;
    irq_unlock(lock);
    bool released = false;
    while (tail != end) {
        int rc = RadioFeed(&crsf,&radio,queue[tail].value,queue[tail].tick);
        if (rc < 0) rcError = true;
        if (rc == 1 && (radio.a != 1 || radio.b != 1)) released = true;
        ++tail;
    }
    if (rcError) radio.valid = false;
    u->rc = radio;
    if (released && radio.a == 1 && radio.b == 1) u->rc.valid = false;
    for (int i = 0; i < 6; ++i) {
        if (snapshot[i].valid && !MotorRead(&u->motor[i],i,snapshot[i].bytes,snapshot[i].tick)) bad = true;
    }
    int fed = wdt_feed(wd,channel);
    u->busOk = !bad && !can_get_state(bus,&state,NULL) && state == CAN_STATE_ERROR_ACTIVE &&
               !can_stats_get_rx_overruns(bus) && fed == 0;
}

bool PortsConnect(void)
{
    if (can_stop(bus) || can_set_mode(bus,CAN_MODE_NORMAL) || FDCAN1->TXBRP ||
        can_start(bus) || (FDCAN1->CCCR & (FDCAN_CCCR_INIT|FDCAN_CCCR_MON))) return false;
    LL_GPIO_SetAFPin_0_7(GPIOD,LL_GPIO_PIN_1,LL_GPIO_AF_9);
    LL_GPIO_SetPinMode(GPIOD,LL_GPIO_PIN_1,LL_GPIO_MODE_ALTERNATE);
    txConnected = true;
    return true;
}

void PortsDisconnect(void)
{
    LL_GPIO_SetPinMode(GPIOD,LL_GPIO_PIN_1,LL_GPIO_MODE_INPUT);
    txConnected = false;
    FDCAN1->TXBCR = FDCAN1->TXBRP;
}

static void sent(const struct device *dev, int error, void *arg)
{
    txResult = error;
    k_sem_give(&done);
}

bool PortsSend(const Frame *f, bool live)
{
    if (!txConnected || FDCAN1->TXBRP ||
        (live && (gpio_pin_get(portA,0) != 0 || gpio_pin_get(portA,15) != 1))) return false;
    struct can_frame pkt = {.id = f->id, .dlc = 8};
    memcpy(pkt.data,f->data,8);
    k_sem_reset(&done);
    txResult = -1;
    if (can_send(bus,&pkt,K_NO_WAIT,sent,NULL) ||
        k_sem_take(&done,K_USEC(800)) || txResult) {
        // 超时立即断开输出脚并取消排队，禁止迟到的旧指令重发。
        PortsDisconnect();
        return false;
    }
    return true;
}
