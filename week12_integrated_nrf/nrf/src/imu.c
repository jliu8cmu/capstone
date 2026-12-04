#include "imu.h"
#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/printk.h>

#define IMU_NODE DT_NODELABEL(imu)
#define REG_COUNTER_BDR1 0x0B
#define REG_INT1_CTRL 0x0D
#define REG_WHO_AM_I 0x0F
#define REG_CTRL1_XL 0x10
#define REG_CTRL2_G 0x11
#define REG_CTRL3_C 0x12
#define REG_OUTX_L_G 0x22
#define BURST_LEN 12

static const struct spi_dt_spec bus = SPI_DT_SPEC_GET(
    IMU_NODE, SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB);
static const struct gpio_dt_spec int1 = GPIO_DT_SPEC_GET(IMU_NODE, irq_gpios);
static struct gpio_callback int1_cb;
static void (*int1_handler)(void);
K_MUTEX_DEFINE(imu_lock);

static int xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    const struct spi_buf tx_buf = {.buf = (void *)tx, .len = len};
    const struct spi_buf rx_buf = {.buf = rx, .len = len};
    const struct spi_buf_set tx_set = {.buffers = &tx_buf, .count = 1};
    const struct spi_buf_set rx_set = {.buffers = &rx_buf, .count = 1};
    return spi_transceive_dt(&bus, &tx_set, rx ? &rx_set : NULL);
}

static int reg_read(uint8_t reg, uint8_t *val)
{
    uint8_t tx[2] = {reg | 0x80, 0};
    uint8_t rx[2] = {0};
    int err = xfer(tx, rx, sizeof(tx));
    if (!err) {
        *val = rx[1];
    }
    return err;
}

static int reg_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = {reg & 0x7f, val};
    return xfer(tx, NULL, sizeof(tx));
}

static bool configure(void)
{
    uint8_t id = 0;
    int err = reg_read(REG_WHO_AM_I, &id);
    if (err || id != 0x6c) {
        printk("imu: WHO_AM_I=0x%02x spi_err=%d\n", id, err);
        return false;
    }
    if (reg_write(REG_CTRL3_C, 0x01)) {
        return false;
    }
    uint8_t ctrl = 1;
    for (int i = 0; i < 20; i++) {
        if (reg_read(REG_CTRL3_C, &ctrl)) {
            return false;
        }
        if (!(ctrl & 1)) {
            break;
        }
        k_msleep(1);
    }
    if (ctrl & 1) {
        printk("imu: reset stuck\n");
        return false;
    }
    static const uint8_t cfg[][2] = {
        {REG_CTRL3_C, 0x44},
        {REG_CTRL1_XL, 0x4c},
        {REG_CTRL2_G, 0x4c},
        {REG_COUNTER_BDR1, 0x80},
        {REG_INT1_CTRL, 0x01},
    };
    for (size_t i = 0; i < ARRAY_SIZE(cfg); i++) {
        if (reg_write(cfg[i][0], cfg[i][1])) {
            return false;
        }
    }
    for (size_t i = 0; i < ARRAY_SIZE(cfg); i++) {
        uint8_t got = 0;
        err = reg_read(cfg[i][0], &got);
        if (err || got != cfg[i][1]) {
            printk("imu: reg=0x%02x got=0x%02x want=0x%02x spi_err=%d\n",
                   cfg[i][0], got, cfg[i][1], err);
            return false;
        }
    }
    return true;
}

bool imu_init(void)
{
    if (!spi_is_ready_dt(&bus) || !gpio_is_ready_dt(&int1)) {
        printk("imu: bus not ready\n");
        return false;
    }
    if (gpio_pin_configure_dt(&int1, GPIO_INPUT) < 0) {
        return false;
    }
    printk("imu: spi %u Hz\n", bus.config.frequency);
    k_msleep(20);
    k_mutex_lock(&imu_lock, K_FOREVER);
    bool ok = configure();
    k_mutex_unlock(&imu_lock);
    return ok;
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

int imu_read(imu_sample_t *s)
{
    if (!s) {
        return -EINVAL;
    }
    uint8_t tx[1 + BURST_LEN] = {REG_OUTX_L_G | 0x80};
    uint8_t rx[sizeof(tx)] = {0};
    k_mutex_lock(&imu_lock, K_FOREVER);
    int err = xfer(tx, rx, sizeof(tx));
    k_mutex_unlock(&imu_lock);
    if (err) {
        return err;
    }
    const uint8_t *d = rx + 1;
    s->ax = le16(d + 6);
    s->ay = le16(d + 8);
    s->az = le16(d + 10);
    s->gx = le16(d);
    s->gy = le16(d + 2);
    s->gz = le16(d + 4);
    return 0;
}

bool imu_ok(void)
{
    uint8_t id = 0;
    k_mutex_lock(&imu_lock, K_FOREVER);
    int err = reg_read(REG_WHO_AM_I, &id);
    k_mutex_unlock(&imu_lock);
    return err == 0 && id == 0x6c;
}

static void int1_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);
    if (int1_handler) {
        int1_handler();
    }
}

int imu_irq_setup(void (*handler)(void))
{
    if (!gpio_is_ready_dt(&int1)) {
        return -ENODEV;
    }
    int1_handler = handler;
    gpio_init_callback(&int1_cb, int1_isr, BIT(int1.pin));
    return gpio_add_callback_dt(&int1, &int1_cb);
}

int imu_irq_enable(bool on)
{
    return gpio_pin_interrupt_configure_dt(
        &int1, on ? GPIO_INT_EDGE_TO_ACTIVE : GPIO_INT_DISABLE);
}


//Implementation approach inspired by ChatGPT