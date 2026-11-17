# fibre-uart-transport Specification

## Purpose

Define the initial Fibre protocol compatibility layer for SimpleFOC over UART / USB-CDC stream transports, including framing, Endpoint 0 discovery, schema CRC verification, RPC dispatch, and a curated initial endpoint set mapped from SimpleFOC state.

## ADDED Requirements

### Requirement: Stream framing on UART / USB-CDC

The Fibre implementation SHALL support Fibre stream framing over a byte-stream transport, with frames consisting of a sync byte, payload length, header CRC, RPC payload, and frame CRC.

#### Scenario: Valid frame is accepted
- **WHEN** a complete frame arrives with valid sync, length, header CRC, payload, and frame CRC
- **THEN** the payload is passed to the RPC handler

#### Scenario: Sync loss recovers
- **WHEN** the receiver is out of sync
- **THEN** it reacquires the next sync byte without hanging

#### Scenario: CRC failure discards frame
- **WHEN** header CRC or frame CRC does not match
- **THEN** the frame is discarded and the receiver returns to sync acquisition

### Requirement: Endpoint 0 JSON schema discovery

The device SHALL expose Endpoint 0 as the JSON schema endpoint and SHALL support chunked reads from a static minified schema.

#### Scenario: Schema chunk is returned
- **WHEN** a client reads Endpoint 0 with an offset and expected length
- **THEN** the device returns the corresponding schema chunk or an empty payload at EOF

#### Scenario: Schema CRC is verified
- **WHEN** an RPC request includes a JSON CRC for a non-zero endpoint
- **THEN** the device verifies the CRC against the schema it was generated from and rejects mismatches

### Requirement: RPC dispatch for curated endpoints

The device SHALL dispatch RPC reads and writes for a curated initial set of SimpleFOC-related endpoints using the Fibre request/response packet format.

#### Scenario: Read returns a bound value
- **WHEN** a client reads a supported endpoint
- **THEN** the device returns the current value in the expected little-endian binary form

#### Scenario: Write sets a bound value
- **WHEN** a client writes to a supported writable endpoint
- **THEN** the device updates the bound SimpleFOC object or control state

#### Scenario: Unsupported endpoint is rejected
- **WHEN** a client accesses an endpoint outside the initial curated set
- **THEN** the device returns an appropriate error response rather than silently ignoring it

### Requirement: Stream I/O is non-blocking in the hot path

The Fibre parser and dispatcher SHALL be usable from the main loop alongside `motor.move()` and `motor.loopFOC()` without introducing unbounded blocking.

#### Scenario: RX processing stays bounded
- **WHEN** bytes arrive
- **THEN** the parser processes them in bounded time and bounded memory

#### Scenario: Response transmission does not stall motor control
- **WHEN** a response must be sent
- **THEN** transmission is scheduled or pumped without blocking the FOC hot path for an unbounded interval

### Requirement: Initial endpoint subset is self-describing

The Endpoint 0 schema SHALL describe the initial curated endpoints so a compatible client can discover names, types, and access without hardcoding SimpleFOC register knowledge.

#### Scenario: Client discovers endpoints
- **WHEN** a client downloads and parses Endpoint 0
- **THEN** it can identify supported read/write endpoints and their types

## Out of Scope

- Native USB bulk Fibre transport.
- CAN Fibre transport.
- Full ODrive object tree parity.
- Changes to SimpleFOC motion control, FOC math, encoder drivers, or driver init.
