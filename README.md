# isotp-uds-c

A compact, dependency-free C99 implementation of **ISO 15765-2 (ISO-TP)** transport and a minimal **ISO 14229-1 (UDS)** diagnostic server, written for ECUs on classic CAN. It uses no heap, no OS calls and one callback to your CAN driver, so it drops into AUTOSAR-style platform code, FreeRTOS, Zephyr or bare metal.

## ISO-TP transport (`isotp.h`)

- Single, First, Consecutive and Flow Control frames, normal addressing, payloads up to 4095 bytes
- Flow control: CTS / WAIT / OVFLW, receiver block size (BS) and STmin, including 100–900 µs codes
- N_Bs and N_Cr timeouts, consecutive-frame sequence-number checking, 0xCC padding
- Safe when the CAN driver delivers the peer's Flow Control synchronously from inside `can_send`

## UDS server (`uds_server.h`)

| SID | Service | Notes |
|-----|---------|-------|
| 0x10 | DiagnosticSessionControl | default / extended, returns P2 and P2* timing |
| 0x11 | ECUReset | hard / soft, application reset callback |
| 0x14 | ClearDiagnosticInformation | all groups (0xFFFFFF) |
| 0x19 | ReadDTCInformation | 0x01 count by status mask, 0x02 list by status mask |
| 0x22 | ReadDataByIdentifier | one or more DIDs per request |
| 0x2E | WriteDataByIdentifier | extended session only, length-checked |
| 0x3E | TesterPresent | with suppress-positive-response |

It also provides negative responses (NRC 0x11, 0x12, 0x13, 0x14, 0x22, 0x31, 0x7F), the S3 session timeout, and a DTC store with ISO 14229 status bits (testFailed, pending, confirmed, testFailedSinceLastClear).

## Wiring it up

```c
static int can_send(void *ctx, uint32_t id, const uint8_t data[8])
{
    return board_can_tx(id, data, 8);          /* your CAN driver */
}

static void on_request(void *ctx, const uint8_t *req, size_t len)
{
    uint8_t resp[64]; size_t n;
    if (uds_server_handle(&uds, req, len, resp, sizeof(resp), &n, now_ms())) {
        isotp_send(&link, resp, n, now_ms());
    }
}

isotp_init(&link, 0x7E8, 0x7E0, rx_buf, sizeof(rx_buf), tx_buf, sizeof(tx_buf),
           can_send, on_request, NULL);
uds_server_init(&uds, dids, NUM_DIDS);

/* CAN RX ISR / task:  isotp_on_can_frame(&link, id, data, dlc, now_ms());   */
/* 1 ms task:          isotp_poll(&link, now_ms()); uds_server_poll(&uds, now_ms()); */
/* fault monitors:     uds_dtc_report(&uds, 0xC07300, comm_lost);             */
```

## Build and test (host)

```sh
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure
```

The library builds with `-Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror`. The tests cover segmentation with block size and STmin, sequence errors, overflow, both timeouts, every UDS service and NRC path, DTC status handling, and an end-to-end tester-to-ECU VIN read over a simulated CAN bus. GitHub Actions runs them on every push.

## Scope

Classic CAN (8-byte frames) with normal addressing. CAN-FD frame lengths, extended/mixed addressing and security access (0x27) are natural next steps.

## License

MIT
