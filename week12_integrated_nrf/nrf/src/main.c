#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include "packet.h"
#include "ringbuffer.h"
#include "builder.h"
#include "ble_payload.h"
#if defined(CONFIG_APP_REAL_IMU)
#include "imu.h"
#endif

#define TICK_MS 50
#define TICKS_PER_SEC (1000 / TICK_MS)
static ringbuf_t rb;
static builder_t builder;
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0});
K_TIMER_DEFINE(tick_timer, NULL, NULL);

#if defined(CONFIG_APP_REAL_IMU)
K_SEM_DEFINE(drdy_sem, 0, 1);
static atomic_t isr_count;
static atomic_t read_errors;
static atomic_t read_count;

static void on_drdy(void)
{
    atomic_inc(&isr_count);
    k_sem_give(&drdy_sem);
}

static void imu_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    while (true) {
        imu_sample_t sample;
        k_sem_take(&drdy_sem, K_FOREVER);
        if (imu_read(&sample) == 0) {
            atomic_inc(&read_count);
            rb_push(&rb, &sample);
        } else {
            atomic_inc(&read_errors);
        }
    }
}
K_THREAD_DEFINE(imu_tid, 1536, imu_thread, NULL, NULL, NULL, K_PRIO_COOP(7), 0, 0);
#endif

#if defined(CONFIG_APP_SYNTHETIC)
static int64_t next_sample_us;
static uint32_t synthetic_index;

static void generate_samples(uint32_t now_ms)
{
    int64_t now_us = (int64_t)now_ms * 1000;
    while (next_sample_us <= now_us) {
        int16_t wave = (int16_t)((int)(synthetic_index % 200) * 40 - 4000);
        imu_sample_t sample = {
            .ax = wave, .ay = (int16_t)-wave, .az = 4096,
            .gx = (int16_t)(wave / 2), .gy = 0, .gz = (int16_t)(wave / 4),
        };
        rb_push(&rb, &sample);
        synthetic_index++;
        next_sample_us += SAMPLE_PERIOD_US;
    }
}
#endif

int main(void)
{
    bool led_ready = gpio_is_ready_dt(&led);
    if (led_ready) {
        gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
    }
    rb_init(&rb);
    builder_init(&builder);
    if (ble_payload_init() != 0) {
        return 0;
    }
#if defined(CONFIG_APP_REAL_IMU)
    printk("SOURCE=REAL_IMU SPI 104Hz accel=8g gyro=2000dps\n");
    int err = imu_irq_setup(on_drdy);
    if (err) {
        printk("IMU interrupt setup failed: %d\n", err);
        return 0;
    }
    bool imu_alive = imu_init();
    if (imu_alive) {
        imu_alive = imu_irq_enable(true) == 0;
    }
    printk("imu_init=%d\n", imu_alive);
    uint32_t last_read_errors = (uint32_t)atomic_get(&read_errors);
#else
    printk("SOURCE=SYNTHETIC -- generated test data, not physical IMU readings\n");
    next_sample_us = k_uptime_get() * 1000 + SAMPLE_PERIOD_US;
#endif
    printk("Battery measurement disabled: DK VDD is not LiPo battery voltage. batt=0 is unspecified.\n");

    uint32_t ticks = 0;
    uint32_t missed_ticks = 0;
    unsigned int empty_streak = 0;
    uint32_t encode_errors = 0;
    int64_t next_status = k_uptime_get() + 1000;
    packet_t pkt;
    uint8_t buf[PKT_MAX_LEN];
    k_timer_start(&tick_timer, K_MSEC(TICK_MS), K_MSEC(TICK_MS));

    while (true) {
        uint32_t expirations = k_timer_status_sync(&tick_timer);
        if (!expirations) {
            continue;
        }
        missed_ticks += expirations - 1;
        ticks++;
        uint32_t now_ms = k_uptime_get_32();
        uint8_t extra = 0;
#if defined(CONFIG_APP_SYNTHETIC)
        generate_samples(now_ms);
#else
        if (!imu_alive) {
            extra |= PKT_FLAG_IMU_ERR;
        }
        uint32_t errors_now = (uint32_t)atomic_get(&read_errors);
        if (errors_now != last_read_errors) {
            extra |= PKT_FLAG_IMU_ERR;
        }
        last_read_errors = errors_now;
#endif
        builder_build(&builder, &rb, now_ms, 0, extra, &pkt);
        empty_streak = pkt.n == 0 ? empty_streak + 1 : 0;
        if (empty_streak >= 2) {
            pkt.flags |= PKT_FLAG_IMU_ERR;
        }
        int len = packet_encode(&pkt, buf, sizeof(buf));
        if (len > 0) {
            ble_set_payload(buf, (size_t)len);
        } else {
            encode_errors++;
        }
        if (led_ready && ticks % (TICKS_PER_SEC / 2) == 0) {
            gpio_pin_toggle_dt(&led);
        }
        if (k_uptime_get() >= next_status) {
            next_status = k_uptime_get() + 1000;
            ble_payload_stats_t stats;
            ble_payload_get_stats(&stats);
            printk("APP source=%s seq=%u n=%u packet_len=%d flags=0x%02x ovr=%u forwarded=%u fwd_err=%u last=%d encode_err=%u missed_ticks=%u\n",
                   IS_ENABLED(CONFIG_APP_REAL_IMU) ? "REAL_IMU" : "SYNTHETIC",
                   pkt.seq, pkt.n, len, pkt.flags, rb_overruns(&rb),
                   stats.forwarded, stats.errors, stats.last_error,
                   encode_errors, missed_ticks);
#if defined(CONFIG_APP_REAL_IMU)
            printk("IMU drdy=%u read_ok=%u read_err=%u\n",
                   (unsigned int)atomic_get(&isr_count),
                   (unsigned int)atomic_get(&read_count),
                   (unsigned int)atomic_get(&read_errors));
            if (imu_alive) {
                imu_alive = imu_ok() && empty_streak < TICKS_PER_SEC;
            }
            if (!imu_alive) {
                imu_irq_enable(false);
                k_sem_reset(&drdy_sem);
                imu_alive = imu_init();
                if (imu_alive) {
                    empty_streak = 0;
                    imu_alive = imu_irq_enable(true) == 0;
                }
                printk("IMU reinit=%d\n", imu_alive);
            }
#endif
        }
    }
    return 0;
}


//Implementation approach inspired by ChatGPT
