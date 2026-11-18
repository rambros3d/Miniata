/* ODrive-style Endpoint 0 / RPC delegate consumed by the Fibre UART/CDC
 * host path (e.g. odrivetool-style tooling) when the `miniata_uart`
 * firmware is built with `COMM_MODE_UART=1`.
 *
 * This is deliberately a separate symbol from the local cascaded servo path
 * so host tooling can probe Fibre endpoint semantics without disturbing the
 * existing control table / SimpleFOC motion path.
 */
extern "C" {

uint8_t commUartReadRegister(uint8_t reg, void* dest, uint8_t len);
uint8_t commUartWriteRegister(uint8_t reg, const void* src, uint8_t len);
}

#if defined(COMM_MODE_UART)
#include <Stream.h>
#include "fibre_stream_adapter.h"
#include "fibre_endpoints.h"
#include "fibre_json_crc16.h"
#include "fibre_schema_bytes.h"
#include "FibreEndpoints.h"

static fibre::FibreStreamAdapter fibre_io;
static fibre::FibreContext fibre_ctx;
static bool fibre_initialized = false;

static void fibre_initialize(Stream& stream) {
    // Stub context so the curated endpoint dispatch compiles and can be
    // exercised by host tooling before we wire real BLDCMotor / driver
    // references into fibre_ctx.
    fibre_ctx.motor = nullptr;
    fibre_ctx.driver_voltage_supply = 5.0f;
    fibre_ctx.current_state = 0;
    fibre_ctx.requested_state = 0;

    fibre_io.begin(stream);
    fibre_initialized = true;
}

static bool fibre_dispatch(void* user_data) {
    auto* adapter = static_cast<fibre::FibreStreamAdapter*>(user_data);
    fibre::FibreFrame frame;
    if (!adapter->release_frame(frame)) {
        return true;
    }

    fibre::FibreRequest request;
    if (!fibre::parse_request(frame.payload, frame.payload_length, request)) {
        return true;
    }

    uint8_t out_frame[256];
    fibre::FibreDispatchResult result =
        fibre::dispatch_request(request, fibre_ctx,
                                fibre_schema_bytes, fibre_schema_bytes_len,
                                FIBRE_JSON_CRC16, out_frame,
                                sizeof(out_frame));

    if (result == fibre::FibreDispatchResult::ok) {
        adapter->queue_response(out_frame, sizeof(out_frame));
        return true;
    }
    return true;
}

static void fibre_tick() {
    if (!fibre_initialized) {
        return;
    }
    fibre_io.poll(fibre_dispatch, &fibre_io);
    fibre_io.pump_tx();
}
#endif // COMM_MODE_UART
}
