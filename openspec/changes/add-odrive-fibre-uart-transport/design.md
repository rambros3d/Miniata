## Context

SimpleFOC already has:
- an ASCII `Commander`-style text path for interactive use,
- a binary packet IO layer (`PacketCommander` / `BinaryIO`) built on the existing register abstraction,
- and a shared register catalog (`SimpleFOCRegisters`).

Fibre is attractive because it is self-describing, version-checked via a schema CRC, and already supported by open-source tooling. The engineering problem here is to add a Fibre-compatible wire layer on top of SimpleFOC without rewriting motion control, drivers, or the existing register/packet infrastructure.

So the design goal is a **Fibre protocol adapter**, not an ODrive firmware clone.

## Goals / Non-Goals

**Goals:**
- Add a Fibre-compatible RPC/stream engine for SimpleFOC.
- Deliver it first over stream transports: UART and USB-CDC.
- Provide Endpoint 0 with a static JSON schema, chunked reads, and a schema CRC handshake.
- Map a curated set of SimpleFOC state, setpoints, and config into Fibre-style endpoints.
- Make the endpoint map maintainable via a Python generator rather than hand-edited C++ magic numbers.
- Keep it as a communications layer that can run alongside existing SimpleFOC comms paths.

**Non-Goals:**
- Reimplement ODrive firmware internals, motor states, or axis state machines.
- Claim full ODrive GUI compatibility on day one — only a meaningful initial subset.
- Add native USB bulk or CAN in this change.
- Remove or break ASCII/binary SimpleFOC comms.

## Decisions

### 1. Scope the first cut to Fibre protocol compatibility over stream framing
UART / USB-CDC is the realistic initial target because the codebase already already works with Arduino `Stream`-style IO. The first version should prove the protocol behavior, not chase every transport.

### 2. Keep Fibre separate from the existing packet layer
Fibre is not a new serialization of the existing SimpleFOC register protocol. It has its own framing, endpoint numbering, schema, and CRC. So the Fibre code should live in its own module and use the existing registers only as one possible source of truth for the initial endpoint mapping, not as the protocol itself.

### 3. Use a pre-computed static schema for Endpoint 0
Endpoint 0 needs to return a JSON schema that a client can use to discover endpoints. A generator should produce:
- the minified JSON bytes,
- the JSON CRC used in RPC verification,
- and the endpoint dispatch table that the firmware uses.

That keeps the firmware small and predictable and avoids dynamic schema construction on the MCU.

### 4. Chunk Endpoint 0 reads
A client may request a large schema in one go. The firmware should respond in bounded chunks using the request's offset and expected length, with an empty payload as the EOF signal. This is the standard Fibre pattern and keeps responses bounded on small MCUs.

### 5. Start with a curated endpoint subset
Initial Fibre compatibility should cover enough to be useful and testable:
- bus voltage,
- motor state / requested state mapping,
- control mode,
- input position / velocity / torque,
- a few config gains,
- encoder position and velocity estimate,
- measured quadrature current.

That is enough to get telemetry and basic control through a Fibre client without trying to mirror the entire ODrive object model.

### 6. Bind some endpoints as getters/setters and some as virtual properties
Concrete SimpleFOC variables can be bound through pointers or register-backed access where that is clean. Virtual or mode-dependent semantics — for example, which input field is active depending on control mode — should be handled by small callbacks or adapter logic instead of pretending every Fibre path is a raw memory alias.

### 7. Keep real-time behavior in mind
The Fibre parser and dispatcher should be designed to run in a non-blocking style from the main loop, with bounded buffers and no hidden heavy work in the hot path. Telemetry and RPC responses should not disrupt `motor.loopFOC()`.

## Risks / Trade-offs

- **Partial GUI compatibility is likely at first.** A curated subset can be useful without being a drop-in replacement for an ODrive board. The design should say that plainly.
- **Schema maintenance is the long-term cost.** A static schema is small and fast, but it has to be regenerated when endpoints change. A generator helps, but someone still has to keep the mapping honest.
- **Stream framing is fiddly.** Sync loss, CRC failures, overflow, and chunked reads all have to be handled cleanly.
- **Transport parity is uneven.** UART and USB-CDC are realistic; native bulk and CAN are not in this change.
- **Register abstraction reuse is convenient but not a perfect fit.** Fibre endpoints and SimpleFOC registers are related but not identical, so the mapping will need adapter logic rather than a pure 1:1 binding.
