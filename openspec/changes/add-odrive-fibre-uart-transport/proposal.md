## Why

SimpleFOC's current host↔MCU story is split between an ASCII `Commander` text protocol and a binary packet layer (`PacketCommander` / `BinaryIO`) that sits on top of the existing register abstraction. The ASCII path is easy to use from a serial terminal but it pays parse cost on the MCU for every command, and telemetry arrives as text that a client has to re-parse. The binary path is more compact and already real-time oriented, but it still expects clients to know SimpleFOC's register IDs and packet conventions rather than presenting a self-describing object tree.

The ODrive Fibre protocol is a concrete, widely used alternative in the motor-control space. It is transport-agnostic, self-describing via an Endpoint 0 JSON schema, and it uses numeric endpoint IDs plus a schema CRC so a client and a firmware either match on version or refuse to talk. Reusing that wire protocol — not ODrive's firmware internals — would let a SimpleFOC board speak to `odrivetool`, the open-source ODrive GUI, and compatible Python tooling over UART or USB-CDC without writing a new client stack from scratch.

The right scope for this project is **Fibre protocol compatibility on SimpleFOC**, initially delivered over stream transports (UART / USB-CDC). That gives an immediate, testable integration point with existing open-source tooling and a clean migration path later toward other transports and other host environments.

## What Changes

- Add a Fibre-compatible RPC engine as a first-class communications class inside SimpleFOC.
- Publish a self-describing static endpoint schema from Endpoint 0, with a pre-computed JSON CRC and a chunked reader, so clients can discover the object tree dynamically.
- Map a curated set of SimpleFOC state, setpoints, and config into the endpoint table so a Fibre client can read telemetry and write control parameters without string parsing on the MCU.
- Provide a stream framing layer for UART / USB-CDC (sync byte, length, header CRC, payload, frame CRC) and an RPC packet parser/dispatcher that runs alongside `motor.move()` and `motor.loopFOC()`.
- Keep the existing ASCII and binary SimpleFOC paths available; Fibre is an added communications option, not a replacement for the register-based packet layer that already exists.
- Scope the initial target to Fibre protocol compatibility over UART / USB-CDC stream framing. Native USB bulk and CAN are explicitly deferred.

## Capabilities

### New Capabilities
- `fibre-uart-transport`: Fibre protocol v1 stream framing, Endpoint 0 JSON schema with chunked read and CRC verification, and a register-backed endpoint dispatch table for a curated set of SimpleFOC objects over UART / USB-CDC.

### Modified Capabilities

<!-- Existing capabilities whose REQUIREMENTS are changing (not just implementation).
     Only list here if spec-level behavior changes. Each needs a delta spec file.
     Use existing spec names from openspec/specs/. Leave empty if no requirement changes. -->

- `serial-stream-io`: Extend the existing stream IO layer so a Fibre stream frame parser can be plugged in as another serial/network stream consumer alongside the existing ASCII and binary packet IO.

## Impact

- New code under `simplefoc-drivers/src/comms/odrive-fibre/`.
- A Python-based schema/code generator for the static endpoint table and CRC, so the endpoint map is maintained from a single source of truth instead of hand-edited C++ enums and magic numbers.
- A small set of curated SimpleFOC objects mapped to Fibre-style paths for initial compatibility; the full ODrive object tree is out of scope for the first version.
- Streams API integration, not a new physical transport by itself: UART and USB-CDC are the initial targets.
- No change to motion control, FOC math, encoder drivers, or driver init semantics. This is a communications addition.
- Existing ASCII/Binary PacketCommander usage remains available and unchanged.
