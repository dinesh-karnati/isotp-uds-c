/**
 * Host-side unit tests: ISO-TP segmentation/flow control, UDS services,
 * and an end-to-end tester <-> ECU exchange over a simulated CAN bus.
 */
#include "isotp.h"
#include "uds_server.h"

#include <stdio.h>
#include <string.h>

static int failures = 0;
static int checks = 0;
#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

/* ---------- simulated CAN bus capture ---------- */
#define MAX_FRAMES 64
typedef struct {
    uint32_t id[MAX_FRAMES];
    uint8_t data[MAX_FRAMES][8];
    int count;
    uint8_t rx[ISOTP_MAX_PAYLOAD];
    size_t rx_len;
    int rx_done;
    isotp_result_t last_err;
    int errors;
} bus_t;

static int cap_send(void *ctx, uint32_t id, const uint8_t data[8])
{
    bus_t *b = (bus_t *)ctx;
    if (b->count >= MAX_FRAMES) return -1;
    b->id[b->count] = id;
    memcpy(b->data[b->count], data, 8);
    b->count++;
    return 0;
}
static void cap_rx(void *ctx, const uint8_t *p, size_t n)
{
    bus_t *b = (bus_t *)ctx;
    memcpy(b->rx, p, n);
    b->rx_len = n;
    b->rx_done++;
}
static void cap_err(void *ctx, isotp_result_t e)
{
    bus_t *b = (bus_t *)ctx;
    b->last_err = e;
    b->errors++;
}

static uint8_t rxbuf[256], txbuf[256];

static void make_link(isotp_link_t *l, bus_t *b)
{
    memset(b, 0, sizeof(*b));
    isotp_init(l, 0x7E8, 0x7E0, rxbuf, sizeof(rxbuf), txbuf, sizeof(txbuf), cap_send, cap_rx, b);
    l->on_error = cap_err;
}

/* ---------- ISO-TP tests ---------- */

static void test_single_frame_tx_rx(void)
{
    isotp_link_t l; bus_t b; make_link(&l, &b);
    const uint8_t msg[] = {0x22, 0xF1, 0x90};
    CHECK(isotp_send(&l, msg, 3, 0) == ISOTP_OK);
    CHECK(b.count == 1 && b.id[0] == 0x7E8);
    CHECK(b.data[0][0] == 0x03 && b.data[0][1] == 0x22 && b.data[0][3] == 0x90);
    CHECK(b.data[0][4] == ISOTP_PAD_BYTE && b.data[0][7] == ISOTP_PAD_BYTE);

    const uint8_t sf[8] = {0x02, 0x3E, 0x00, 0xCC, 0xCC, 0xCC, 0xCC, 0xCC};
    isotp_on_can_frame(&l, 0x7E0, sf, 8, 0);
    CHECK(b.rx_done == 1 && b.rx_len == 2 && b.rx[0] == 0x3E);
    isotp_on_can_frame(&l, 0x123, sf, 8, 0);      /* wrong CAN ID is ignored */
    CHECK(b.rx_done == 1);
}

static void test_multi_frame_tx_with_block_size_and_stmin(void)
{
    isotp_link_t l; bus_t b; make_link(&l, &b);
    uint8_t msg[20];
    for (int i = 0; i < 20; i++) msg[i] = (uint8_t)i;
    CHECK(isotp_send(&l, msg, 20, 0) == ISOTP_OK);
    CHECK(b.count == 1 && b.data[0][0] == 0x10 && b.data[0][1] == 20 && b.data[0][7] == 5);
    CHECK(isotp_send(&l, msg, 20, 0) == ISOTP_ERR_BUSY);

    /* FC: CTS, BS=1, STmin=10 ms -> one CF, then wait for another FC */
    const uint8_t fc[8] = {0x30, 0x01, 0x0A, 0, 0, 0, 0, 0};
    isotp_on_can_frame(&l, 0x7E0, fc, 8, 100);
    CHECK(b.count == 2 && b.data[1][0] == 0x21 && b.data[1][1] == 6 && b.data[1][7] == 12);
    isotp_poll(&l, 200);
    CHECK(b.count == 2);                           /* blocked until next FC */

    const uint8_t fc2[8] = {0x30, 0x00, 0x0A, 0, 0, 0, 0, 0};
    isotp_on_can_frame(&l, 0x7E0, fc2, 8, 300);
    CHECK(b.count == 3 && b.data[2][0] == 0x22 && b.data[2][1] == 13 && b.data[2][7] == 19);
    CHECK(l.tx_state == ISOTP_TX_IDLE);            /* 6 + 7 + 7 = 20 bytes sent */
}

static void test_stmin_is_respected(void)
{
    isotp_link_t l; bus_t b; make_link(&l, &b);
    uint8_t msg[30] = {0};
    isotp_send(&l, msg, 30, 0);
    const uint8_t fc[8] = {0x30, 0x00, 0x14, 0, 0, 0, 0, 0};   /* STmin 20 ms */
    isotp_on_can_frame(&l, 0x7E0, fc, 8, 0);
    CHECK(b.count == 2);
    isotp_poll(&l, 10);
    CHECK(b.count == 2);                           /* too early */
    isotp_poll(&l, 20);
    CHECK(b.count == 3);
    isotp_poll(&l, 40);
    CHECK(b.count == 4);
    CHECK(l.tx_state == ISOTP_TX_SENDING);         /* 6 + 3*7 = 27 of 30 bytes */
    isotp_poll(&l, 60);
    CHECK(b.count == 5 && l.tx_state == ISOTP_TX_IDLE);
}

static void test_multi_frame_rx_and_sequence_error(void)
{
    isotp_link_t l; bus_t b; make_link(&l, &b);
    const uint8_t ff[8]  = {0x10, 0x0A, 1, 2, 3, 4, 5, 6};
    const uint8_t cf1[8] = {0x21, 7, 8, 9, 10, 0xCC, 0xCC, 0xCC};
    isotp_on_can_frame(&l, 0x7E0, ff, 8, 0);
    CHECK(b.count == 1 && b.data[0][0] == 0x30);   /* we sent FC CTS */
    isotp_on_can_frame(&l, 0x7E0, cf1, 8, 5);
    CHECK(b.rx_done == 1 && b.rx_len == 10 && b.rx[9] == 10);

    const uint8_t bad_cf[8] = {0x22, 7, 8, 9, 10, 0, 0, 0};
    isotp_on_can_frame(&l, 0x7E0, ff, 8, 10);
    isotp_on_can_frame(&l, 0x7E0, bad_cf, 8, 11);
    CHECK(b.rx_done == 1 && b.last_err == ISOTP_ERR_SEQUENCE);
}

static void test_overflow_and_timeouts(void)
{
    isotp_link_t l; bus_t b; make_link(&l, &b);
    const uint8_t big_ff[8] = {0x11, 0x00, 0, 0, 0, 0, 0, 0};  /* 256 bytes: fits the buffer */
    const uint8_t huge_ff[8] = {0x12, 0x00, 0, 0, 0, 0, 0, 0}; /* 512 bytes */
    isotp_on_can_frame(&l, 0x7E0, huge_ff, 8, 0);
    CHECK(b.count == 1 && b.data[0][0] == 0x32);   /* FC overflow */
    CHECK(b.last_err == ISOTP_ERR_OVERFLOW);

    isotp_on_can_frame(&l, 0x7E0, big_ff, 8, 0);
    CHECK(l.rx_active);
    isotp_poll(&l, ISOTP_TIMEOUT_MS + 1);         /* N_Cr */
    CHECK(!l.rx_active && b.last_err == ISOTP_ERR_TIMEOUT);

    uint8_t msg[10] = {0};
    isotp_send(&l, msg, 10, 0);
    isotp_poll(&l, ISOTP_TIMEOUT_MS + 1);         /* N_Bs: no FC arrived */
    CHECK(l.tx_state == ISOTP_TX_IDLE);
    CHECK(isotp_stmin_to_ms(0xF3) == 1 && isotp_stmin_to_ms(0x05) == 5);
}

/* ---------- UDS tests ---------- */

static uint8_t vin[17] = "1LUCIDTEST0000001";
static uint8_t cal[2] = {0x00, 0x10};
static uds_did_t dids[] = {
    {0xF190, vin, 17, false},
    {0x0101, cal, 2, true},
};

static int reset_calls;
static void on_reset(void *ctx, uint8_t type) { (void)ctx; (void)type; reset_calls++; }

static size_t run(uds_server_t *s, const uint8_t *req, size_t n, uint8_t *resp, bool *sent)
{
    size_t len = 0;
    *sent = uds_server_handle(s, req, n, resp, 64, &len, 0);
    return len;
}

static void test_uds_services(void)
{
    uds_server_t s; uint8_t r[64]; bool sent; size_t n;
    uds_server_init(&s, dids, 2);
    s.on_reset = on_reset;

    const uint8_t sess[] = {0x10, 0x03};
    n = run(&s, sess, 2, r, &sent);
    CHECK(sent && n == 6 && r[0] == 0x50 && r[1] == 0x03 && r[3] == 0x32 && r[4] == 0x01 && r[5] == 0xF4);
    CHECK(s.session == UDS_SESSION_EXTENDED);

    const uint8_t tp_suppress[] = {0x3E, 0x80};
    run(&s, tp_suppress, 2, r, &sent);
    CHECK(!sent);

    const uint8_t rd[] = {0x22, 0xF1, 0x90};
    n = run(&s, rd, 3, r, &sent);
    CHECK(sent && n == 20 && r[0] == 0x62 && r[3] == '1' && r[19] == '1');

    const uint8_t rd_bad[] = {0x22, 0xAB, 0xCD};
    n = run(&s, rd_bad, 3, r, &sent);
    CHECK(n == 3 && r[0] == 0x7F && r[1] == 0x22 && r[2] == UDS_NRC_REQUEST_OUT_OF_RANGE);

    const uint8_t wr[] = {0x2E, 0x01, 0x01, 0x12, 0x34};
    n = run(&s, wr, 5, r, &sent);
    CHECK(n == 3 && r[0] == 0x6E && cal[0] == 0x12 && cal[1] == 0x34);

    const uint8_t wr_ro[] = {0x2E, 0xF1, 0x90, 0x00};
    n = run(&s, wr_ro, 4, r, &sent);
    CHECK(r[0] == 0x7F && r[2] == UDS_NRC_REQUEST_OUT_OF_RANGE);

    /* S3 timeout drops back to default; writes are then rejected */
    uds_server_poll(&s, UDS_S3_TIMEOUT_MS + 1);
    CHECK(s.session == UDS_SESSION_DEFAULT);
    n = run(&s, wr, 5, r, &sent);
    CHECK(r[0] == 0x7F && r[2] == UDS_NRC_SERVICE_NOT_SUPPORTED_IN_SESSION);

    const uint8_t rst[] = {0x11, 0x01};
    n = run(&s, rst, 2, r, &sent);
    CHECK(n == 2 && r[0] == 0x51 && reset_calls == 1);

    const uint8_t unknown[] = {0x85, 0x01};
    n = run(&s, unknown, 2, r, &sent);
    CHECK(r[0] == 0x7F && r[1] == 0x85 && r[2] == UDS_NRC_SERVICE_NOT_SUPPORTED);

    const uint8_t badlen[] = {0x10};
    run(&s, badlen, 1, r, &sent);
    CHECK(r[2] == UDS_NRC_INCORRECT_LENGTH);
}

static void test_uds_dtcs(void)
{
    uds_server_t s; uint8_t r[64]; bool sent; size_t n;
    uds_server_init(&s, dids, 2);

    CHECK(uds_dtc_report(&s, 0xC07300, true));   /* e.g. lost communication */
    CHECK(uds_dtc_report(&s, 0x0A1F00, true));
    CHECK(uds_dtc_report(&s, 0x0A1F00, false));  /* test now passes: testFailed cleared */

    const uint8_t count_failed[] = {0x19, 0x01, UDS_DTC_TEST_FAILED};
    n = run(&s, count_failed, 3, r, &sent);
    CHECK(n == 6 && r[0] == 0x59 && r[2] == UDS_DTC_AVAILABILITY_MASK && r[5] == 1);

    const uint8_t list_confirmed[] = {0x19, 0x02, UDS_DTC_CONFIRMED};
    n = run(&s, list_confirmed, 3, r, &sent);
    CHECK(n == 3 + 8);
    CHECK(r[3] == 0xC0 && r[4] == 0x73 && r[5] == 0x00 && (r[6] & UDS_DTC_TEST_FAILED));
    CHECK(r[7] == 0x0A && (r[10] & UDS_DTC_TEST_FAILED) == 0 && (r[10] & UDS_DTC_CONFIRMED));

    const uint8_t clear[] = {0x14, 0xFF, 0xFF, 0xFF};
    n = run(&s, clear, 4, r, &sent);
    CHECK(n == 1 && r[0] == 0x54 && s.dtc_count == 0);
}

/* ---------- end-to-end: tester <-> ECU over ISO-TP ---------- */

typedef struct {
    isotp_link_t ecu, tester;
    uds_server_t uds;
    uint8_t ecu_rx[128], ecu_tx[128], t_rx[128], t_tx[128];
    uint8_t resp[128];
    size_t resp_len;
    uint32_t now;
} e2e_t;

static e2e_t sys;

static int bus_to_tester(void *ctx, uint32_t id, const uint8_t d[8]) { (void)ctx; isotp_on_can_frame(&sys.tester, id, d, 8, sys.now); return 0; }
static int bus_to_ecu(void *ctx, uint32_t id, const uint8_t d[8]) { (void)ctx; isotp_on_can_frame(&sys.ecu, id, d, 8, sys.now); return 0; }

static void ecu_on_request(void *ctx, const uint8_t *p, size_t n)
{
    (void)ctx;
    uint8_t out[128]; size_t len = 0;
    if (uds_server_handle(&sys.uds, p, n, out, sizeof(out), &len, sys.now)) {
        (void)isotp_send(&sys.ecu, out, len, sys.now);
    }
}
static void tester_on_response(void *ctx, const uint8_t *p, size_t n)
{
    (void)ctx;
    memcpy(sys.resp, p, n);
    sys.resp_len = n;
}

static void test_end_to_end_vin_read(void)
{
    memset(&sys, 0, sizeof(sys));
    uds_server_init(&sys.uds, dids, 2);
    isotp_init(&sys.ecu, 0x7E8, 0x7E0, sys.ecu_rx, 128, sys.ecu_tx, 128, bus_to_tester, ecu_on_request, NULL);
    isotp_init(&sys.tester, 0x7E0, 0x7E8, sys.t_rx, 128, sys.t_tx, 128, bus_to_ecu, tester_on_response, NULL);

    const uint8_t req[] = {0x22, 0xF1, 0x90};
    CHECK(isotp_send(&sys.tester, req, 3, 0) == ISOTP_OK);
    for (sys.now = 0; sys.now < 50 && sys.resp_len == 0; sys.now++) {
        isotp_poll(&sys.ecu, sys.now);
        isotp_poll(&sys.tester, sys.now);
    }
    /* 20-byte response travels as FF + 2 CFs with flow control */
    CHECK(sys.resp_len == 20 && sys.resp[0] == 0x62 && memcmp(&sys.resp[3], vin, 17) == 0);
}

int main(void)
{
    test_single_frame_tx_rx();
    test_multi_frame_tx_with_block_size_and_stmin();
    test_stmin_is_respected();
    test_multi_frame_rx_and_sequence_error();
    test_overflow_and_timeouts();
    test_uds_services();
    test_uds_dtcs();
    test_end_to_end_vin_read();
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
