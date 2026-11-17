# ODrive Fibre Protocol — Architecture & Comparison Brief

> This is a standalone research note, written as a reference for the Miniata team.
> It is **not** part of any Miniata change and describes an external technology
> (ODrive's Fibre protocol) against Miniata's current i2c-register + UART-text
> comms model.

---

## 1. What Fibre Is

Fibre is ODrive's custom RPC / object-serialization layer. It connects an
embedded firmware (on an STM32) to host libraries (Python, a WebUSB/WebSerial
GUI, C++, ROS) over byte-stream or packet transports — USB CDC/Bulk, UART, CAN.

The core idea: instead of hand-maintained register maps or parsed ASCII
commands, the firmware exposes an introspectable C++ object tree. A client asks
the device for a JSON schema once, then drives numeric endpoint IDs for the rest
of the session.

---

## 2. The Introspection Model

On boot, the firmware generates a JSON interface definition that lists every
exposed property, function, and sub-object — nested mirroring the firmware's
C++ object layout.

A simplified snippet:

```json
[
  {"name": "vbus_voltage", "id": 1, "type": "float", "access": "r"},
  {
    "name": "axis0",
    "members": [
      {
        "name": "controller",
        "members": [
          {"name": "input_vel", "id": 24, "type": "float", "access": "rw"},
          {"name": "vel_gain",  "id": 25, "type": "float", "access": "rw"}
        ]
      },
      {
        "name": "set_abs_pos",
        "id": 26,
        "type": "function",
        "inputs": [{"name": "pos", "type": "float"}],
        "outputs": []
      }
    ]
  }
]
```

The textual names (`axis0`, `controller`, `input_vel`) exist only in the
schema. After the client parses it, all later traffic uses compact numeric IDs —
e.g. endpoint `24` for `input_vel`.

Self-validation is built in: the JSON schema is hashed into a CRC (commonly
called `json_crc`). Every RPC packet carries that CRC. If a client was built
against a different firmware build, the device rejects the connection before any
writes can go through.

---

## 3. Wire Framing

Fibre has two framing styles depending on transport:

- **Packet-based** (e.g. USB Bulk endpoints) — framed per message.
- **Stream-based** (e.g. UART, USB CDC, WebSerial) — start-of-frame sync plus
  length framing.

For a stream-oriented UART-like case, a frame is commonly described as:

| Field | Size | Purpose |
| --- | --- | --- |
| Sync byte | 1 byte | Frame start marker (often `0xAA`) |
| Payload length | 1 byte | Length of the enclosed RPC frame |
| Header CRC | 1 byte | CRC-8 over sync + length |
| RPC payload | N bytes | The actual request/response |
| Frame CRC | 2 bytes | CRC-16 over the payload |

Inside the payload, the RPC packet carries:

| Field | Size | Purpose |
| --- | --- | --- |
| Endpoint ID | 2 bytes | 15-bit ID + 1-bit read/write flag (MSB = 1 for a read) |
| Expected response | 2 bytes | Sequence / expected response length |
| JSON CRC | 2 bytes | Schema CRC (omitted on transports that keep schema state) |
| Payload data | variable | Raw binary value, or function arguments |

---

## 4. Read and Write Are Pointer Dereferences, Not String Parsing

**Read example — `vbus_voltage` (endpoint ID 1, type float, 4 bytes):**

1. Client looks up ID 1 in its parsed schema: type `float`, access `r`.
2. Client sends a read RPC with endpoint ID `0x8001` (bit 15 set = read) and
   an expected response length of 4.
3. Firmware looks up ID 1 in its endpoint table, dereferences `&vbus_voltage`,
   and returns the 4 raw bytes — e.g. `0x00 0x00 0x18 0x41` for 24.0 V.
4. Client unpacks the IEEE-754 float.

**Write example — `axis0.controller.input_vel = 10.0` (ID 24):**

1. Client packs `10.0f` into 4 bytes — e.g. `0x00 0x00 0x20 0x41`.
2. Client sends a write RPC with endpoint ID `0x0018` (bit 15 clear = write)
   and the 4-byte payload.
3. Firmware writes those 4 bytes into `axis0.controller.input_vel`.
4. Firmware returns a zero-byte or status ACK.

The point: the MCU does fast numeric-table lookups and `memcpy`-style moves.
There is no per-command tokenizing or float-parsing on the wire path.

---

## 5. Why It Enables a Zero-Hardcoded GUI

Because the GUI fetches the schema from the device, it can:

- Dynamically build sliders, input boxes, and telemetry graphs from the types
  and hierarchy the specific board reports.
- Remain version-agnostic in client code: a firmware update that adds a
  temperature observer or a new config field appears in the GUI without changing
  the frontend's hardcoded layout.

The tradeoff is that the **firmware** carries the complexity — an endpoint table,
schema generation, CRC bookkeeping, and a type-aware RPC handler — in exchange
for flexible, self-describing host integration.

---

## 6. How Fibre Compares to the Two Common Approaches

Current Miniata comms sit at two other points in the design space:

| Approach | Example | Strengths | Weaknesses |
| --- | --- | --- | --- |
| ASCII command stream | SimpleFOC Commander (`V 12.5`, `M0 P 20`) | Human-readable, easy to debug over a serial terminal | CPU-heavy tokenize/parse on the MCU; bandwidth-inefficient; fragile to typos |
| Static register table | Modbus, VESC (fixed IDs) | Compact binary traffic; predictable | Adding/renumbering a parameter can break clients unless firmware + host are updated together |
| Introspection-based RPC | ODrive Fibre | Client builds from device schema; new fields appear automatically; schema CRC catches version mismatch; MCU does pointer lookups, not string parsing | Firmware-side implementation cost; schema generation and endpoint-table maintenance; tighter coupling to the device's C++ object model |

Miniata currently uses:

- an I2C **target register protocol** with a fixed 0x00–0x50 control-table map
  (see `firmware/src/control_table.h`), and
- a UART **text command interface** over `DevSerial` for bring-up / bench use
  (commands like `arm`, `t 0.60`, `v 5.0`, `save`).

Fibre is essentially a more general, self-describing, version-safe alternative to
that combination — not a different physical layer by itself.

---

## 7. Consequences if Miniata Ever Adopted Something Like Fibre

If Miniata were to move toward an introspection/RPC model rather than its current
fixed register table + text commands, the relevant design questions would be:

1. **Transport.** Fibre is transport-agnostic, but the framing and the schema
   state machine differ per medium. Miniata has no USB; the realistic transports
   are UART (PB6/PB7, or PB4) and I2C/I3C. UART stream framing and I2C
   request/response framing are not the same problem.
2. **Where the schema lives and who owns it.** In Fibre, the device emits the
   schema. Miniata would need equivalent machinery: an endpoint table populated
   from the control-table enums, a schema emitter, and a schema-CRC handshake.
3. **Versioning and breakage.** The CRC handshake is the good part: it makes an
   old client refuse to talk to a new firmware (or vice versa) instead of writing
   into the wrong register. Miniata's current approach relies on the operator not
   mixing a stale host script against a changed register map.
4. **Cost vs. benefit right now.** Miniata is a one-actuator board with one host
   at a time and a small, known register set. The main win Fibre buys — dynamic
   GUI generation and automatic propagation of new fields — is higher-value when
   there are many clients, many board variants, or a rapidly changing feature set.
   The current table is simpler to audit and to reproduce from `control_table.h`.
5. **What would not change.** Fibre does **not** replace the safety model, the
   FOC loop, the encoder bus, or the flash-persistence story. It is purely a
   host↔device communication layer. Any Fibre-style migration would still need to
   preserve the disarm-on-exit, voltage-ceiling, and kinematic-sign guarantees
   that the current UART/I2C code and the characterization runner already enforce.

---

## 8. One Concrete Comparison Point: VBUS

The brief's read example centers on `vbus_voltage` as a first-class observable.

Miniata's control table already reserves a slot for this idea —
`REG_PRESENT_VBUS` at `0x34` in `control_table.h`, mirrored in the `ControlTableData`
struct as `present_vbus`. In the current firmware that field is initialized to a
constant `5.0f` in `control_table.cpp` and is not populated from hardware.
That is exactly the kind of field Fibre would advertise as a readable endpoint —
and exactly the kind of field Miniata cannot currently mean on a battery run
because there is no rail sense populated.

So in this codebase, the Fibre-style "oh, the device just exposes
`present_vbus` and the client reads it" story is gated by an actual hardware
addition (an ADC channel on the supply rail), not by the communication protocol.

---

## 9. Bottom Line for This Repo

- Fibre is a coherent, well-structured alternative to Miniata's current
  ASCII-command + fixed-register approach.
- It is strongest when the priority is flexible host tooling, many clients, and
  version-safe schema evolution.
- It is heavier than Miniata's current model, and Miniata currently has no USB,
  one host bus, and a small, stable register set — so the tradeoff is not
  obviously one-sided today.
- Anything Fibre-like would still need to preserve Miniata's existing safety
  guarantees and would still be blocked on hardware for things like real VBUS
  reporting.

---

*Written as context only. Not an implementation plan, not part of any tracked
Miniata change.*
