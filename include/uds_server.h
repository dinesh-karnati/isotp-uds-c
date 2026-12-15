/**
 * @file uds_server.h
 * @brief Minimal ISO 14229-1 (UDS) diagnostic server for an ECU.
 *
 * Transport-independent: hand it a complete request (e.g. from ISO-TP) and it
 * produces the positive or negative response. Supported services:
 *
 *   0x10 DiagnosticSessionControl   (default 0x01, extended 0x03)
 *   0x11 ECUReset                   (hard 0x01, soft 0x03)
 *   0x14 ClearDiagnosticInformation (group 0xFFFFFF)
 *   0x19 ReadDTCInformation         (0x01 count by status mask, 0x02 list by status mask)
 *   0x22 ReadDataByIdentifier       (one or more DIDs)
 *   0x2E WriteDataByIdentifier      (extended session only)
 *   0x3E TesterPresent
 *
 * Suppress-positive-response (bit 7 of the sub-function) is honoured for
 * 0x10, 0x11 and 0x3E. The S3 session timer returns to the default session.
 */
#ifndef UDS_SERVER_H
#define UDS_SERVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Negative response codes */
#define UDS_NRC_SERVICE_NOT_SUPPORTED          0x11U
#define UDS_NRC_SUBFUNCTION_NOT_SUPPORTED      0x12U
#define UDS_NRC_INCORRECT_LENGTH               0x13U
#define UDS_NRC_RESPONSE_TOO_LONG              0x14U
#define UDS_NRC_CONDITIONS_NOT_CORRECT         0x22U
#define UDS_NRC_REQUEST_OUT_OF_RANGE           0x31U
#define UDS_NRC_SERVICE_NOT_SUPPORTED_IN_SESSION 0x7FU

/* DTC status bits (ISO 14229-1 Annex D) */
#define UDS_DTC_TEST_FAILED                    0x01U
#define UDS_DTC_PENDING                        0x04U
#define UDS_DTC_CONFIRMED                      0x08U
#define UDS_DTC_TEST_FAILED_SINCE_LAST_CLEAR   0x20U
#define UDS_DTC_AVAILABILITY_MASK              (UDS_DTC_TEST_FAILED | UDS_DTC_PENDING | \
                                                UDS_DTC_CONFIRMED | UDS_DTC_TEST_FAILED_SINCE_LAST_CLEAR)

#define UDS_SESSION_DEFAULT    0x01U
#define UDS_SESSION_EXTENDED   0x03U
#define UDS_S3_TIMEOUT_MS      5000U
#define UDS_MAX_DTCS           16U

typedef struct {
    uint16_t id;
    uint8_t *data;
    uint8_t len;
    bool writable;
} uds_did_t;

typedef struct {
    uint32_t code;      /* 24-bit DTC */
    uint8_t status;
} uds_dtc_t;

typedef void (*uds_reset_cb_t)(void *ctx, uint8_t reset_type);

typedef struct {
    uint8_t session;
    uint32_t last_request_ms;
    uds_did_t *dids;
    size_t did_count;
    uds_dtc_t dtcs[UDS_MAX_DTCS];
    size_t dtc_count;
    uds_reset_cb_t on_reset;   /* optional, called after the reset response is queued */
    void *ctx;
} uds_server_t;

void uds_server_init(uds_server_t *srv, uds_did_t *dids, size_t did_count);

/**
 * Process one request.
 * @return true if a response must be sent (resp/resp_len filled), false if suppressed.
 */
bool uds_server_handle(uds_server_t *srv, const uint8_t *req, size_t req_len,
                       uint8_t *resp, size_t resp_cap, size_t *resp_len, uint32_t now_ms);

/** Call periodically: enforces the S3 session timeout. */
void uds_server_poll(uds_server_t *srv, uint32_t now_ms);

/** Record a diagnostic test result for a DTC (creates the entry on first failure). */
bool uds_dtc_report(uds_server_t *srv, uint32_t code, bool failed);

#ifdef __cplusplus
}
#endif

#endif /* UDS_SERVER_H */
