/**
 * @file uds_server.c
 * @brief Minimal ISO 14229-1 (UDS) diagnostic server implementation.
 */
#include "uds_server.h"

#include <string.h>

#define SID_SESSION       0x10U
#define SID_ECU_RESET     0x11U
#define SID_CLEAR_DTC     0x14U
#define SID_READ_DTC      0x19U
#define SID_READ_DID      0x22U
#define SID_WRITE_DID     0x2EU
#define SID_TESTER        0x3EU

#define POSITIVE_OFFSET   0x40U
#define SUPPRESS_BIT      0x80U

/* P2 = 50 ms, P2* = 5000 ms (reported in 10 ms units) */
#define P2_MS             50U
#define P2_STAR_10MS      500U

typedef struct {
    uint8_t *buf;
    size_t cap;
    size_t len;
} out_t;

static bool put(out_t *o, uint8_t b)
{
    if (o->len >= o->cap) {
        return false;
    }
    o->buf[o->len] = b;
    o->len++;
    return true;
}

static bool negative(out_t *o, uint8_t sid, uint8_t nrc)
{
    o->len = 0U;
    (void)put(o, 0x7FU);
    (void)put(o, sid);
    (void)put(o, nrc);
    return true;
}

static uds_did_t *find_did(uds_server_t *srv, uint16_t id)
{
    for (size_t i = 0U; i < srv->did_count; i++) {
        if (srv->dids[i].id == id) {
            return &srv->dids[i];
        }
    }
    return NULL;
}

void uds_server_init(uds_server_t *srv, uds_did_t *dids, size_t did_count)
{
    (void)memset(srv, 0, sizeof(*srv));
    srv->session = UDS_SESSION_DEFAULT;
    srv->dids = dids;
    srv->did_count = did_count;
}

bool uds_dtc_report(uds_server_t *srv, uint32_t code, bool failed)
{
    code &= 0x00FFFFFFU;
    for (size_t i = 0U; i < srv->dtc_count; i++) {
        if (srv->dtcs[i].code == code) {
            if (failed) {
                srv->dtcs[i].status |= (uint8_t)(UDS_DTC_TEST_FAILED | UDS_DTC_PENDING |
                                                 UDS_DTC_CONFIRMED | UDS_DTC_TEST_FAILED_SINCE_LAST_CLEAR);
            } else {
                srv->dtcs[i].status &= (uint8_t)~UDS_DTC_TEST_FAILED;
            }
            return true;
        }
    }
    if (!failed) {
        return true;                       /* passing test for an unknown DTC: nothing stored */
    }
    if (srv->dtc_count >= UDS_MAX_DTCS) {
        return false;
    }
    srv->dtcs[srv->dtc_count].code = code;
    srv->dtcs[srv->dtc_count].status = (uint8_t)(UDS_DTC_TEST_FAILED | UDS_DTC_PENDING |
                                                 UDS_DTC_CONFIRMED | UDS_DTC_TEST_FAILED_SINCE_LAST_CLEAR);
    srv->dtc_count++;
    return true;
}

static bool svc_session(uds_server_t *srv, const uint8_t *req, size_t len, out_t *o)
{
    if (len != 2U) {
        return negative(o, SID_SESSION, UDS_NRC_INCORRECT_LENGTH);
    }
    const uint8_t sub = (uint8_t)(req[1] & 0x7FU);
    if ((sub != UDS_SESSION_DEFAULT) && (sub != UDS_SESSION_EXTENDED)) {
        return negative(o, SID_SESSION, UDS_NRC_SUBFUNCTION_NOT_SUPPORTED);
    }
    srv->session = sub;
    if ((req[1] & SUPPRESS_BIT) != 0U) {
        return false;
    }
    (void)put(o, SID_SESSION + POSITIVE_OFFSET);
    (void)put(o, sub);
    (void)put(o, (uint8_t)(P2_MS >> 8));
    (void)put(o, (uint8_t)(P2_MS & 0xFFU));
    (void)put(o, (uint8_t)(P2_STAR_10MS >> 8));
    (void)put(o, (uint8_t)(P2_STAR_10MS & 0xFFU));
    return true;
}

static bool svc_reset(uds_server_t *srv, const uint8_t *req, size_t len, out_t *o)
{
    if (len != 2U) {
        return negative(o, SID_ECU_RESET, UDS_NRC_INCORRECT_LENGTH);
    }
    const uint8_t sub = (uint8_t)(req[1] & 0x7FU);
    if ((sub != 0x01U) && (sub != 0x03U)) {
        return negative(o, SID_ECU_RESET, UDS_NRC_SUBFUNCTION_NOT_SUPPORTED);
    }
    if (srv->on_reset != NULL) {
        srv->on_reset(srv->ctx, sub);
    }
    if ((req[1] & SUPPRESS_BIT) != 0U) {
        return false;
    }
    (void)put(o, SID_ECU_RESET + POSITIVE_OFFSET);
    (void)put(o, sub);
    return true;
}

static bool svc_clear_dtc(uds_server_t *srv, const uint8_t *req, size_t len, out_t *o)
{
    if (len != 4U) {
        return negative(o, SID_CLEAR_DTC, UDS_NRC_INCORRECT_LENGTH);
    }
    const uint32_t group = ((uint32_t)req[1] << 16) | ((uint32_t)req[2] << 8) | req[3];
    if (group != 0x00FFFFFFU) {
        return negative(o, SID_CLEAR_DTC, UDS_NRC_REQUEST_OUT_OF_RANGE);
    }
    srv->dtc_count = 0U;
    (void)put(o, SID_CLEAR_DTC + POSITIVE_OFFSET);
    return true;
}

static bool svc_read_dtc(uds_server_t *srv, const uint8_t *req, size_t len, out_t *o)
{
    if (len != 3U) {
        return negative(o, SID_READ_DTC, UDS_NRC_INCORRECT_LENGTH);
    }
    const uint8_t sub = req[1];
    const uint8_t mask = req[2];
    if ((sub != 0x01U) && (sub != 0x02U)) {
        return negative(o, SID_READ_DTC, UDS_NRC_SUBFUNCTION_NOT_SUPPORTED);
    }
    (void)put(o, SID_READ_DTC + POSITIVE_OFFSET);
    (void)put(o, sub);
    (void)put(o, UDS_DTC_AVAILABILITY_MASK);

    if (sub == 0x01U) {
        uint16_t count = 0U;
        for (size_t i = 0U; i < srv->dtc_count; i++) {
            if ((srv->dtcs[i].status & mask) != 0U) {
                count++;
            }
        }
        (void)put(o, 0x01U);               /* DTC format: ISO 14229-1 */
        (void)put(o, (uint8_t)(count >> 8));
        (void)put(o, (uint8_t)(count & 0xFFU));
        return true;
    }

    for (size_t i = 0U; i < srv->dtc_count; i++) {
        const uds_dtc_t *d = &srv->dtcs[i];
        if ((d->status & mask) == 0U) {
            continue;
        }
        if (!(put(o, (uint8_t)(d->code >> 16)) && put(o, (uint8_t)(d->code >> 8)) &&
              put(o, (uint8_t)d->code) && put(o, (uint8_t)(d->status & UDS_DTC_AVAILABILITY_MASK)))) {
            return negative(o, SID_READ_DTC, UDS_NRC_RESPONSE_TOO_LONG);
        }
    }
    return true;
}

static bool svc_read_did(uds_server_t *srv, const uint8_t *req, size_t len, out_t *o)
{
    if ((len < 3U) || (((len - 1U) % 2U) != 0U)) {
        return negative(o, SID_READ_DID, UDS_NRC_INCORRECT_LENGTH);
    }
    (void)put(o, SID_READ_DID + POSITIVE_OFFSET);
    for (size_t i = 1U; i < len; i += 2U) {
        const uint16_t id = (uint16_t)(((uint16_t)req[i] << 8) | req[i + 1U]);
        const uds_did_t *did = find_did(srv, id);
        if (did == NULL) {
            return negative(o, SID_READ_DID, UDS_NRC_REQUEST_OUT_OF_RANGE);
        }
        bool ok = put(o, req[i]) && put(o, req[i + 1U]);
        for (uint8_t k = 0U; ok && (k < did->len); k++) {
            ok = put(o, did->data[k]);
        }
        if (!ok) {
            return negative(o, SID_READ_DID, UDS_NRC_RESPONSE_TOO_LONG);
        }
    }
    return true;
}

static bool svc_write_did(uds_server_t *srv, const uint8_t *req, size_t len, out_t *o)
{
    if (len < 4U) {
        return negative(o, SID_WRITE_DID, UDS_NRC_INCORRECT_LENGTH);
    }
    const uint16_t id = (uint16_t)(((uint16_t)req[1] << 8) | req[2]);
    uds_did_t *did = find_did(srv, id);
    if ((did == NULL) || !did->writable) {
        return negative(o, SID_WRITE_DID, UDS_NRC_REQUEST_OUT_OF_RANGE);
    }
    if (srv->session != UDS_SESSION_EXTENDED) {
        return negative(o, SID_WRITE_DID, UDS_NRC_SERVICE_NOT_SUPPORTED_IN_SESSION);
    }
    if ((len - 3U) != did->len) {
        return negative(o, SID_WRITE_DID, UDS_NRC_INCORRECT_LENGTH);
    }
    (void)memcpy(did->data, &req[3], did->len);
    (void)put(o, SID_WRITE_DID + POSITIVE_OFFSET);
    (void)put(o, req[1]);
    (void)put(o, req[2]);
    return true;
}

static bool svc_tester_present(const uint8_t *req, size_t len, out_t *o)
{
    if (len != 2U) {
        return negative(o, SID_TESTER, UDS_NRC_INCORRECT_LENGTH);
    }
    if ((req[1] & 0x7FU) != 0x00U) {
        return negative(o, SID_TESTER, UDS_NRC_SUBFUNCTION_NOT_SUPPORTED);
    }
    if ((req[1] & SUPPRESS_BIT) != 0U) {
        return false;
    }
    (void)put(o, SID_TESTER + POSITIVE_OFFSET);
    (void)put(o, 0x00U);
    return true;
}

bool uds_server_handle(uds_server_t *srv, const uint8_t *req, size_t req_len,
                       uint8_t *resp, size_t resp_cap, size_t *resp_len, uint32_t now_ms)
{
    out_t o = { resp, resp_cap, 0U };
    bool send = false;

    if ((srv == NULL) || (req == NULL) || (req_len == 0U) || (resp == NULL) ||
        (resp_len == NULL) || (resp_cap < 3U)) {
        return false;
    }
    srv->last_request_ms = now_ms;

    switch (req[0]) {
    case SID_SESSION:   send = svc_session(srv, req, req_len, &o);   break;
    case SID_ECU_RESET: send = svc_reset(srv, req, req_len, &o);     break;
    case SID_CLEAR_DTC: send = svc_clear_dtc(srv, req, req_len, &o); break;
    case SID_READ_DTC:  send = svc_read_dtc(srv, req, req_len, &o);  break;
    case SID_READ_DID:  send = svc_read_did(srv, req, req_len, &o);  break;
    case SID_WRITE_DID: send = svc_write_did(srv, req, req_len, &o); break;
    case SID_TESTER:    send = svc_tester_present(req, req_len, &o); break;
    default:            send = negative(&o, req[0], UDS_NRC_SERVICE_NOT_SUPPORTED); break;
    }
    *resp_len = send ? o.len : 0U;
    return send;
}

void uds_server_poll(uds_server_t *srv, uint32_t now_ms)
{
    if ((srv != NULL) && (srv->session != UDS_SESSION_DEFAULT) &&
        ((now_ms - srv->last_request_ms) > UDS_S3_TIMEOUT_MS)) {
        srv->session = UDS_SESSION_DEFAULT;
    }
}
