#ifndef AURON_DXL_MANUAL_H
#define AURON_DXL_MANUAL_H

#include <stdbool.h>
#include <stdint.h>

/* One MX-28AT on the LPUART2 half-duplex bus. */
enum {
    DXL_PHASE_SCAN = 0, DXL_PHASE_PING = 1, DXL_PHASE_POSITION = 2,
    DXL_PHASE_MOTOR_ERROR = 3, DXL_PHASE_TX_STALL = 4,
    DXL_PHASE_CLOCK_ERROR = 5
};

#ifndef DXL_POLLING
#define DXL_POLLING 1
#endif
typedef struct {
    uint32_t irq_entries, poll_calls, overrun_errors, framing_errors, noise_errors, parity_errors;
    uint32_t rx_during_tx, last_error_stat, ctrl_after_tx, rx_trace_count;
    uint32_t irq_enabled, irq_pending, polling_mode;
    uint8_t rx_trace[128]; /* chronological circular bytes; next index = count & 127 */
    uint8_t tx_packet[32];
    uint32_t tx_size;
    uint32_t sent, tx_done, rx_bytes, rx_errors, timeouts;
    uint32_t rx_overflows, crc_errors, frame_errors, id_errors;
    uint32_t status_packets, position_packets, motor_errors, tx_stalls;
    uint32_t baud, actual_baud, clock_hz;
    uint32_t last_reply_ms, last_position_ms, now_ms;
    uint32_t scg_fircdiv, pcc_lpuart2, uart_ctrl, uart_stat, uart_baud, pcr9;
    uint16_t seen_model;
    uint8_t device_id, last_motor_error, phase, last_rx_size;
    uint8_t last_rx_packet[32];
} DxlDebug;

extern volatile DxlDebug dxl_debug;

void dxl_uart_init(void);
void dxl_uart_poll(void);
bool dxl_uart_set_baud(uint32_t baud);
int dxl_uart_read(void);
bool dxl_uart_write(const uint8_t *data, unsigned size);
bool dxl_uart_idle(void);
void dxl_uart_abort(void);
void dxl_uart_snapshot(void);

typedef struct {
    uint16_t model, position, center, target;
    uint32_t baud;
    uint8_t id, protocol, error;
    bool valid, centered, automatic, torque_off, oriented;
} MxSteering;

extern MxSteering mx_steering;
void mx_steering_service(uint32_t now, bool automatic, int16_t goal);
bool mx_steering_bus_busy(void);
bool mx_steering_center(void);
bool mx_steering_right(void);
int16_t mx_steering_input(void);

#endif
