## 1. Schema generation and static artifact

- [x] 1.1 Add a generator script that produces the minified Endpoint 0 JSON, the JSON CRC, and the endpoint dispatch-table source from a single curated endpoint definition.
- [x] 1.2 Add the generated static schema artifact under `simplefoc-drivers/src/comms/odrive-fibre/` and wire the build so the firmware consumes the generated header/data rather than hand-edited constants.

## 2. Core Fibre engine

- [x] 2.1 Implement CRC8 and CRC16 helpers matching the Fibre stream/packet polynomials and init values used by this change.
- [x] 2.2 Implement the stream frame receiver state machine: sync acquisition, length, header CRC, payload + frame CRC, with discard-on-mismatch and sync recovery.
- [x] 2.3 Implement Endpoint 0 chunked reader over the static schema with offset/length slicing and empty-payload EOF.

## 3. RPC dispatch

- [x] 3.1 Implement the RPC request parser: sequence number, endpoint ID with read/write flag, expected response size, payload, and verification field handling.
- [x] 3.2 Implement the response builder for the Fibre response packet format.
- [x] 3.3 Add the initial curated endpoint bindings for the Fibre paths in scope: bus voltage, motor state / requested state, control mode, input position/velocity/torque, relevant config gains, encoder position and velocity estimate, and measured quadrature current.
- [x] 3.4 Add support for virtual/endpoint-level semantics where a Fibre path does not map cleanly to a raw SimpleFOC variable, instead of forcing a bad 1:1 binding.

## 4. Stream I/O integration

- [x] 4.1 Add a stream-based Fibre I/O adapter that can feed the frame receiver from an Arduino `Stream` and pump responses back out without unbounded blocking.
- [x] 4.2 Add an example or mini-harness that runs the Fibre engine over UART/CDC and can be exercised by a host side.
- [x] 4.3 Add a basic host-side check path for the initial curated endpoints so the no-hardware path can confirm schema delivery, CRC behavior, and basic read/write semantics.

## 5. Safety and compatibility

- [x] 5.1 Confirm the Fibre engine does not silently accept frames/responses with mismatched CRC in a way that could drive control state.
- [x] 5.2 Confirm that adding the Fibre engine does not break the existing ASCII/binary SimpleFOC comms paths.
- [x] 5.3 Document the initial compatibility scope explicitly: Fibre protocol compatibility over UART/CDC for a curated subset, not full ODrive board emulation.

## 6. Pending integration

- [ ] 6.1 Wire the harness into the repo as a committed example with a documented host-side check.
- [ ] 6.2 Integrate the Fibre engine into `firmware/src/motor_app.cpp` and bind the generated endpoint table to the live motor context.
- [ ] 6.3 Confirm the rewritten Miniata UART/I2C/control-table files still compile cleanly via a PlatformIO build/check.
