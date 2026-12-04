#pragma once

#include <stddef.h>
#include <stdint.h>

void ble_set_payload(const uint8_t *buf, size_t len);

typedef struct {
    uint32_t forwarded;
    uint32_t errors;
    int last_error;
} ble_payload_stats_t;

int ble_payload_init(void);
void ble_payload_get_stats(ble_payload_stats_t *out);


//Implementation approach inspired by ChatGPT