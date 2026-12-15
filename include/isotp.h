/**
 * @file isotp.h
 * @brief ISO 15765-2 (ISO-TP) transport for classic CAN, normal addressing.
 *
 * Segments messages up to 4095 bytes into Single/First/Consecutive frames and
 * handles Flow Control (CTS / WAIT / OVFLW), block size, STmin and the
 * N_Bs / N_Cr timeouts. No dynamic memory, no OS dependency: feed received
 * CAN frames into isotp_on_can_frame() and call isotp_poll() periodically.
 */
#ifndef ISOTP_H
#define ISOTP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ISOTP_CAN_DL          8U
#define ISOTP_MAX_PAYLOAD     4095U
#define ISOTP_PAD_BYTE        0xCCU
#define ISOTP_TIMEOUT_MS      1000U   /* N_Bs and N_Cr */

typedef enum {
    ISOTP_OK = 0,
    ISOTP_ERR_ARG,
    ISOTP_ERR_BUSY,
    ISOTP_ERR_OVERFLOW,
    ISOTP_ERR_SEQUENCE,
    ISOTP_ERR_TIMEOUT,
    ISOTP_ERR_CAN
} isotp_result_t;

typedef int  (*isotp_can_send_t)(void *ctx, uint32_t can_id, const uint8_t data[ISOTP_CAN_DL]);
typedef void (*isotp_rx_done_t)(void *ctx, const uint8_t *payload, size_t len);
typedef void (*isotp_error_t)(void *ctx, isotp_result_t err);

typedef enum { ISOTP_TX_IDLE, ISOTP_TX_WAIT_FC, ISOTP_TX_SENDING } isotp_tx_state_t;

typedef struct {
    /* configuration */
    uint32_t tx_id;
    uint32_t rx_id;
    isotp_can_send_t can_send;
    isotp_rx_done_t on_rx;
    isotp_error_t on_error;      /* optional */
    void *ctx;
    uint8_t *rx_buf;
    size_t rx_buf_size;
    uint8_t *tx_buf;
    size_t tx_buf_size;

    /* receive state */
    bool rx_active;
    size_t rx_len;
    size_t rx_pos;
    uint8_t rx_sn;
    uint32_t rx_last_ms;

    /* transmit state */
    isotp_tx_state_t tx_state;
    size_t tx_len;
    size_t tx_pos;
    uint8_t tx_sn;
    uint8_t tx_bs;               /* block size granted by receiver, 0 = unlimited */
    uint8_t tx_bs_count;
    uint32_t tx_stmin_ms;
    uint32_t tx_last_ms;
} isotp_link_t;

void isotp_init(isotp_link_t *link, uint32_t tx_id, uint32_t rx_id,
                uint8_t *rx_buf, size_t rx_buf_size, uint8_t *tx_buf, size_t tx_buf_size,
                isotp_can_send_t can_send, isotp_rx_done_t on_rx, void *ctx);

isotp_result_t isotp_send(isotp_link_t *link, const uint8_t *payload, size_t len, uint32_t now_ms);
void isotp_on_can_frame(isotp_link_t *link, uint32_t can_id, const uint8_t *data, uint8_t dlc, uint32_t now_ms);
void isotp_poll(isotp_link_t *link, uint32_t now_ms);

/** Decode an STmin byte into milliseconds (sub-ms values round up to 1 ms). */
uint32_t isotp_stmin_to_ms(uint8_t stmin);

#ifdef __cplusplus
}
#endif

#endif /* ISOTP_H */
