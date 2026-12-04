#include <assert.h>
#include <stdio.h>
#include "builder.h"
#include "packet.h"
#include "ringbuffer.h"

int main(void)
{
    ringbuf_t rb;
    builder_t builder;
    rb_init(&rb);
    builder_init(&builder);
    uint32_t next_us = SAMPLE_PERIOD_US;
    puts("kind,host_time,instance,rssi,az,el,channel,anchor,user,ts_ms,counter,payload_hex");
    for (uint32_t tick = 1; tick <= 1000; tick++) {
        uint32_t now_ms = tick * 50;
        while (next_us <= now_ms * 1000) {
            imu_sample_t s = {.ax = (int16_t)(tick % 1000), .az = 4096, .gz = -123};
            assert(rb_push(&rb, &s));
            next_us += SAMPLE_PERIOD_US;
        }
        packet_t pkt, decoded;
        builder_build(&builder, &rb, now_ms, 0, 0, &pkt);
        assert(pkt.n == 5 || pkt.n == 6);
        assert(pkt.seq == tick - 1);
        assert(pkt.flags == 0);
        uint8_t bytes[PKT_MAX_LEN];
        int len = packet_encode(&pkt, bytes, sizeof(bytes));
        assert(len == 12 + 12 * pkt.n);
        assert(packet_decode(bytes, (size_t)len, &decoded) == 0);
        assert(decoded.seq == pkt.seq && decoded.n == pkt.n);
        assert(decoded.samples[0].gz == -123);
        printf("P,%u,000000000001,,,,,,,,,%02XFFFFFF", now_ms, len + 3);
        for (int i = 0; i < len; i++) {
            printf("%02X", bytes[i]);
        }
        putchar('\n');
        bytes[len - 1] ^= 1;
        assert(packet_decode(bytes, (size_t)len, &decoded) == PKT_ERR_CRC);
    }
    assert(rb_overruns(&rb) == 0);
    return 0;
}


//Implementation approach inspired by ChatGPT