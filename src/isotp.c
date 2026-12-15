/**
 * @file isotp.c
 * @brief ISO 15765-2 transport implementation (classic CAN, normal addressing).
 */
#include "isotp.h"

#include <string.h>

#define PCI_SF  0x0U
#define PCI_FF  0x1U
#define PCI_CF  0x2U
#define PCI_FC  0x3U

#define FC_CTS   0x0U
#define FC_WAIT  0x1U
#define FC_OVFLW 0x2U

static void report(isotp_link_t *link, isotp_result_t err)
{
    if (link->on_error != NULL) {
        link->on_error(link->ctx, err);
    }
}

static int send_frame(isotp_link_t *link, uint8_t frame[ISOTP_CAN_DL])
{
    return link->can_send(link->ctx, link->tx_id, frame);
}

static void send_fc(isotp_link_t *link, uint8_t flag)
{
    uint8_t f[ISOTP_CAN_DL];
    (void)memset(f, ISOTP_PAD_BYTE, sizeof(f));
    f[0] = (uint8_t)((PCI_FC << 4) | flag);
    f[1] = 0U;   /* block size: unlimited */
    f[2] = 0U;   /* STmin: 0 ms */
    (void)send_frame(link, f);
}

uint32_t isotp_stmin_to_ms(uint8_t stmin)
{
    if (stmin <= 0x7FU) {
        return stmin;
    }
    if ((stmin >= 0xF1U) && (stmin <= 0xF9U)) {
        return 1U;              /* 100-900 us: round up */
    }
    return 0x7FU;               /* reserved values: use the maximum */
}

void isotp_init(isotp_link_t *link, uint32_t tx_id, uint32_t rx_id,
                uint8_t *rx_buf, size_t rx_buf_size, uint8_t *tx_buf, size_t tx_buf_size,
                isotp_can_send_t can_send, isotp_rx_done_t on_rx, void *ctx)
{
    (void)memset(link, 0, sizeof(*link));
    link->tx_id = tx_id;
    link->rx_id = rx_id;
    link->rx_buf = rx_buf;
    link->rx_buf_size = rx_buf_size;
    link->tx_buf = tx_buf;
    link->tx_buf_size = tx_buf_size;
    link->can_send = can_send;
    link->on_rx = on_rx;
    link->ctx = ctx;
    link->tx_state = ISOTP_TX_IDLE;
}

static isotp_result_t send_next_cf(isotp_link_t *link, uint32_t now_ms)
{
    uint8_t f[ISOTP_CAN_DL];
    (void)memset(f, ISOTP_PAD_BYTE, sizeof(f));
    f[0] = (uint8_t)((PCI_CF << 4) | (link->tx_sn & 0x0FU));
    size_t chunk = link->tx_len - link->tx_pos;
    if (chunk > 7U) {
        chunk = 7U;
    }
    (void)memcpy(&f[1], &link->tx_buf[link->tx_pos], chunk);
    if (send_frame(link, f) != 0) {
        link->tx_state = ISOTP_TX_IDLE;
        return ISOTP_ERR_CAN;
    }
    link->tx_pos += chunk;
    link->tx_sn = (uint8_t)((link->tx_sn + 1U) & 0x0FU);
    link->tx_last_ms = now_ms;

    if (link->tx_pos >= link->tx_len) {
        link->tx_state = ISOTP_TX_IDLE;
    } else if (link->tx_bs != 0U) {
        link->tx_bs_count++;
        if (link->tx_bs_count >= link->tx_bs) {
            link->tx_state = ISOTP_TX_WAIT_FC;   /* receiver must grant the next block */
        }
    } else {
        /* keep sending */
    }
    return ISOTP_OK;
}

isotp_result_t isotp_send(isotp_link_t *link, const uint8_t *payload, size_t len, uint32_t now_ms)
{
    if ((link == NULL) || (payload == NULL) || (len == 0U) || (len > ISOTP_MAX_PAYLOAD)) {
        return ISOTP_ERR_ARG;
    }
    if (link->tx_state != ISOTP_TX_IDLE) {
        return ISOTP_ERR_BUSY;
    }

    uint8_t f[ISOTP_CAN_DL];
    (void)memset(f, ISOTP_PAD_BYTE, sizeof(f));

    if (len <= 7U) {
        f[0] = (uint8_t)((PCI_SF << 4) | (uint8_t)len);
        (void)memcpy(&f[1], payload, len);
        return (send_frame(link, f) == 0) ? ISOTP_OK : ISOTP_ERR_CAN;
    }

    if (len > link->tx_buf_size) {
        return ISOTP_ERR_OVERFLOW;
    }
    (void)memcpy(link->tx_buf, payload, len);
    link->tx_len = len;
    f[0] = (uint8_t)((PCI_FF << 4) | (uint8_t)((len >> 8) & 0x0FU));
    f[1] = (uint8_t)(len & 0xFFU);
    (void)memcpy(&f[2], payload, 6U);
    /* Enter WAIT_FC before sending: a CAN driver that delivers the receiver's
     * Flow Control synchronously (e.g. from inside can_send) must find us ready. */
    link->tx_pos = 6U;
    link->tx_sn = 1U;
    link->tx_state = ISOTP_TX_WAIT_FC;
    link->tx_last_ms = now_ms;
    if (send_frame(link, f) != 0) {
        link->tx_state = ISOTP_TX_IDLE;
        return ISOTP_ERR_CAN;
    }
    return ISOTP_OK;
}

static void handle_fc(isotp_link_t *link, const uint8_t *data, uint8_t dlc, uint32_t now_ms)
{
    if ((link->tx_state != ISOTP_TX_WAIT_FC) || (dlc < 3U)) {
        return;
    }
    switch (data[0] & 0x0FU) {
    case FC_CTS:
        link->tx_bs = data[1];
        link->tx_bs_count = 0U;
        link->tx_stmin_ms = isotp_stmin_to_ms(data[2]);
        link->tx_state = ISOTP_TX_SENDING;
        /* first CF of the block goes out immediately */
        (void)send_next_cf(link, now_ms);
        break;
    case FC_WAIT:
        link->tx_last_ms = now_ms;   /* restart N_Bs */
        break;
    case FC_OVFLW:
    default:
        link->tx_state = ISOTP_TX_IDLE;
        report(link, ISOTP_ERR_OVERFLOW);
        break;
    }
}

void isotp_on_can_frame(isotp_link_t *link, uint32_t can_id, const uint8_t *data, uint8_t dlc, uint32_t now_ms)
{
    if ((link == NULL) || (data == NULL) || (can_id != link->rx_id) || (dlc == 0U)) {
        return;
    }
    const uint8_t pci = (uint8_t)(data[0] >> 4);

    if (pci == PCI_SF) {
        const size_t len = data[0] & 0x0FU;
        if ((len == 0U) || (len > 7U) || (len > (size_t)(dlc - 1U)) || (len > link->rx_buf_size)) {
            return;
        }
        link->rx_active = false;     /* a new SF aborts any reception in progress */
        (void)memcpy(link->rx_buf, &data[1], len);
        link->on_rx(link->ctx, link->rx_buf, len);
    } else if (pci == PCI_FF) {
        if (dlc < 8U) {
            return;
        }
        const size_t len = ((size_t)(data[0] & 0x0FU) << 8) | data[1];
        if (len <= 7U) {
            return;                  /* invalid: should have been a single frame */
        }
        if (len > link->rx_buf_size) {
            send_fc(link, FC_OVFLW);
            report(link, ISOTP_ERR_OVERFLOW);
            return;
        }
        (void)memcpy(link->rx_buf, &data[2], 6U);
        link->rx_len = len;
        link->rx_pos = 6U;
        link->rx_sn = 1U;
        link->rx_active = true;
        link->rx_last_ms = now_ms;
        send_fc(link, FC_CTS);
    } else if (pci == PCI_CF) {
        if (!link->rx_active) {
            return;
        }
        if ((data[0] & 0x0FU) != link->rx_sn) {
            link->rx_active = false;
            report(link, ISOTP_ERR_SEQUENCE);
            return;
        }
        size_t chunk = link->rx_len - link->rx_pos;
        if (chunk > 7U) {
            chunk = 7U;
        }
        if (chunk > (size_t)(dlc - 1U)) {
            link->rx_active = false;
            report(link, ISOTP_ERR_SEQUENCE);
            return;
        }
        (void)memcpy(&link->rx_buf[link->rx_pos], &data[1], chunk);
        link->rx_pos += chunk;
        link->rx_sn = (uint8_t)((link->rx_sn + 1U) & 0x0FU);
        link->rx_last_ms = now_ms;
        if (link->rx_pos >= link->rx_len) {
            link->rx_active = false;
            link->on_rx(link->ctx, link->rx_buf, link->rx_len);
        }
    } else if (pci == PCI_FC) {
        handle_fc(link, data, dlc, now_ms);
    } else {
        /* unknown PCI: ignore */
    }
}

void isotp_poll(isotp_link_t *link, uint32_t now_ms)
{
    if (link == NULL) {
        return;
    }
    if (link->rx_active && ((now_ms - link->rx_last_ms) > ISOTP_TIMEOUT_MS)) {
        link->rx_active = false;          /* N_Cr expired */
        report(link, ISOTP_ERR_TIMEOUT);
    }
    if ((link->tx_state == ISOTP_TX_WAIT_FC) && ((now_ms - link->tx_last_ms) > ISOTP_TIMEOUT_MS)) {
        link->tx_state = ISOTP_TX_IDLE;   /* N_Bs expired */
        report(link, ISOTP_ERR_TIMEOUT);
    }
    if ((link->tx_state == ISOTP_TX_SENDING) && ((now_ms - link->tx_last_ms) >= link->tx_stmin_ms)) {
        (void)send_next_cf(link, now_ms);
    }
}
