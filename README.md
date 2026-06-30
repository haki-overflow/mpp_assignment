# Honda MPP Discharger ECU Firmware

## Overview

This firmware implements the Discharger ECU side of the Honda MPP (Motor
Power Pack) discharge/charge protocol. The ECU (STM32H523VETx, Cortex-M33)
communicates with up to four MPP battery units over a single FDCAN1 bus at
500 kbps, handling MPP ID assignment, connection monitoring, and status
reporting.

## File Structure

| File     | Responsibility |
|----------|----------------|
| `main.c` | CubeMX-generated peripheral initialization. Calls the application startup function; contains no application logic. |
| `can.h`  | Public interface of the CAN driver. |
| `can.c`  | FDCAN1 initialization, frame transmission, and reception. Decodes incoming CAN frames into the shared `battery[]` array. |
| `mpp.h`  | Public interface of the MPP driver. |
| `mpp.c`  | MPP ID assignment, stale-connection purging, and UART status reporting. |
| `data.h` | Shared data definitions: `MPP_Battery_t`, protocol status enumerations, and configuration constants. |

## Architecture

The CAN driver (`can.c`) and the MPP driver (`mpp.c`) communicate through
two pieces of shared state, both declared in `data.h` and defined
externally:

- `MPP_Battery_t battery[MAX_MPP]` — per-slot state for each tracked
  battery (index 0 unused; indices 1–4 correspond to MPP slots 1–4).
- `volatile uint8_t mpp_id_assigned_flag` — set by the CAN RX callback when
  a battery acknowledges its assigned ID, consumed by `AssignID()`.

This separation keeps `can.c` responsible only for moving data on and off
the bus, while `mpp.c` owns the assignment and connection-monitoring state
machines.

---

## API Reference

### can.h / can.c

#### `HAL_StatusTypeDef CAN_Init(void)`

Initializes FDCAN1: configures receive filters, sets the global filter
policy, enables the RX FIFO0 interrupt, and starts the peripheral. Must be
called once at startup, before any other CAN driver function is used.

| | |
|---|---|
| **Parameters** | None |
| **Returns** | `HAL_OK` on success; `HAL_ERROR` if any filter, global filter, notification, or peripheral start call fails |

Filter configuration:

| Filter | Type  | Range / Mask        | Purpose |
|--------|-------|----------------------|---------|
| 0 | Range | `0x70`–`0x78`        | ID assignment / ACK frames |
| 1 | Range | `0xB0`–`0xB8`        | SOP (State of Power) frames |
| 2 | Mask  | `0x400` / `0x70C`    | `0x4xx` voltage/temperature/SOC frames |
| 3 | Mask  | `0x500` / `0x70C`    | `0x5xx` battery identification/rating frames |
| 4 | Mask  | `0x600` / `0x70C`    | `0x6xx` individual cell voltage frames |

All frames not matching the above are rejected at the hardware level, as
are all remote frames.

#### `HAL_StatusTypeDef CAN_SendFrames(uint32_t id, uint8_t *data, uint8_t len)`

Transmits a single classic CAN data frame.

| | |
|---|---|
| **Parameters** | `id` — standard 11-bit CAN identifier.<br>`data` — pointer to the payload to transmit.<br>`len` — payload length in bytes (0–8). |
| **Returns** | `HAL_OK` on success; `HAL_ERROR` if `len > 8` or the HAL transmit FIFO queue rejects the message (e.g. queue full) |

The frame is always sent as classic CAN (not FD), standard ID, with bit
rate switching disabled. This function does not block or retry; the caller
is responsible for handling a failed return value.

#### `void CAN_ProcessFrames(void)`

Declared as the application-facing entry point for consuming received
frames. Frame decoding currently occurs directly within the RX interrupt
callback (below); this function is reserved for any future main-loop-side
processing.

#### `void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)`

HAL interrupt callback, invoked automatically when a frame arrives in RX
FIFO0. This function is not called directly by application code; it
executes in interrupt context as a result of the notification enabled in
`CAN_Init()`.

| | |
|---|---|
| **Parameters** | `hfdcan` — handle of the FDCAN peripheral that received the frame.<br>`RxFifo0ITs` — interrupt status flags (unused; required by the HAL callback signature). |
| **Returns** | None |

Behavior: retrieves the pending frame via `HAL_FDCAN_GetRxMessage`, then
decodes the payload into the corresponding `battery[]` slot based on CAN
identifier:

| Identifier | Decoded fields |
|------------|----------------|
| `0x7n` | Protocol version, control status, BMU status 1–3, charge status. Also sets `mpp_id_assigned_flag = 1`. |
| `0xBn` | Discharge and charge SOP byte arrays. |
| `0x4n0` | Cell voltage max/min, cell temperature max/min. |
| `0x4n1` | Pack voltage, pack current, commanded charge current. |
| `0x4n2` | RSOC, remaining capacity, SOH. |
| `0x5n0` | Battery ID, rated capacity/voltage, FET test voltage. |
| `0x5n1` | Discharge voltage min, discharge current max (plus mirrored rating fields). |
| `0x5n2` | Charge voltage max, charge current max, charge time max. |
| `0x6n0`–`0x6n3` | Individual cell voltages (14 cells across four frames). |

Every successfully decoded frame updates
`battery[n].last_mpp_update_counter = HAL_GetTick()`, which `Purge()`
later uses to detect disconnects.

---

### mpp.h / mpp.c

#### `void AssignID(void)`

Drives the MPP ID assignment state machine. Intended to be called once per
main loop iteration.

| | |
|---|---|
| **Parameters** | None |
| **Returns** | None |
| **Depends on** | `mpp_id_assigned_flag` and `battery[]`, both updated by `HAL_FDCAN_RxFifo0Callback()` |

Behavior, per call:

1. If the previously targeted slot was acknowledged
   (`mpp_id_assigned_flag == 1`) and its `mpp_id` is populated, the
   internal slot pointer advances to the next slot.
2. A status frame is transmitted on identifier `0x88`.
3. If the current slot remains unassigned and slots are available
   (`mpp < 5`), an assignment request is transmitted on identifier `0x6E`.
4. After 20 calls without acknowledgment for the current slot, the
   corresponding GPIO pin is pulsed low for 1 second to retrigger the
   battery, and the retry counter resets.

#### `void Purge(void)`

Monitors MPP slots for communication timeout and clears any slot that has
gone stale. Intended to be called once per main loop iteration; checks one
slot per call.

| | |
|---|---|
| **Parameters** | None |
| **Returns** | None |

Behavior, per call:

1. Evaluates the slot currently indicated by an internal cycling index
   (1 → 2 → 3 → 4 → 1).
2. If that slot is occupied (`mpp_id != 0`) and more than 500 ms have
   elapsed since `last_mpp_update_counter`, the slot is considered
   disconnected and the entire `MPP_Battery_t` structure for that slot is
   zeroed.
3. If the cleared slot precedes or equals the slot currently targeted by
   `AssignID()`, the assignment pointer is rewound so the freed slot
   number is reused rather than skipped.

#### `void PrintData(void)`

Transmits a formatted status report for all four MPP slots over UART1
(`huart1`). Intended for diagnostic use.

| | |
|---|---|
| **Parameters** | None |
| **Returns** | None |

For each of `battery[1]`–`battery[4]`, the following is transmitted in
sequence: protocol/control/charge status, cell voltage and temperature
extremes, pack voltage and current, estimated time to full charge, RSOC,
SOH, remaining capacity, battery identification and ratings, and all 14
individual cell voltages. Output is generated and transmitted in chunks
rather than as a single buffer.

Safe to call regardless of slot occupancy; unassigned slots report zeroed
values.

---

### data.h

Defines the shared data types consumed by the API described above. No
executable logic is contained in this header beyond the declaration of
`MPP_Data_Init()`.

| Symbol | Description |
|--------|-------------|
| `MPP_Battery_t` | Per-battery state structure. Fields are grouped by the CAN frame identifier that populates them; see inline documentation in `data.h`. |
| `battery[MAX_MPP]` | Array of tracked batteries shared between `can.c` and `mpp.c`. Index 0 is unused; indices 1–4 correspond to MPP slots 1–4. |
| `VoltageProtectiveInfo` | Enumeration of voltage protection levels reported in BMU status 1 (`0x7n` frames). |
| `CurrentProtectiveInfo` | Enumeration of current protection levels reported in BMU status 1 (`0x7n` frames). |
| `TemperatureProtectiveInfo` | Enumeration of temperature protection levels reported in BMU status 2 (`0x7n` frames). |

#### `void MPP_Data_Init(void)`

Declared in `data.h`; implementation not included in this file set.
Intended to zero-initialize `battery[]` and related driver state prior to
`CAN_Init()` and the start of the main loop.

---

## Call Sequence

```c
CAN_Init();               /* Once, at startup */

while (1)
{
    AssignID();            /* Assign/retry IDs for unassigned slots */
    Purge();                /* Check one slot per call for timeout */
    PrintData();            /* Report current status of all four slots */
}
```

`HAL_FDCAN_RxFifo0Callback()` executes asynchronously on every received CAN
frame and keeps `battery[]` current independent of the main loop's
iteration rate.
