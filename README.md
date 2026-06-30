# Honda MPP Discharger ECU Firmware

STM32H523VETx (Cortex-M33) firmware for a Discharger ECU communicating with
up to 4 Honda MPP (Motor Power Pack) battery units over a single FDCAN1 bus
at 500 kbps.

## File Roles

| File      | Role |
|-----------|------|
| `main.c`  | CubeMX-generated peripheral init only; calls the application startup function. |
| `can.h`   | Declares the CAN driver's public interface. |
| `can.c`   | Implements FDCAN1 init, frame transmission, and RX frame parsing into `battery[]`. |
| `mpp.h`   | Declares the MPP driver's public interface. |
| `mpp.c`   | Implements MPP ID assignment, stale-slot purging, and UART telemetry printing. |
| `data.h`  | Defines `MPP_Battery_t`, protocol status enums, and shared constants. |

---

## API Reference

### can.h / can.c

#### `HAL_StatusTypeDef CAN_Init(void)`
Configures FDCAN1 and starts the peripheral. Must be called once at startup
before any other CAN function is used.

- **Parameters:** none
- **Returns:** `HAL_OK` on success, `HAL_ERROR` if any filter, global filter,
  notification, or start call fails.
- **What it does:**
  - Sets up 5 standard-ID filters, all routing to RX FIFO0:
    - Range `0x70-0x78` — ID assignment / ACK frames
    - Range `0xB0-0xB8` — SOP (State of Power) frames
    - Mask `0x400 / 0x70C` — `0x4xx` voltage/temperature/SOC frames
    - Mask `0x500 / 0x70C` — `0x5xx` battery identification/rating frames
    - Mask `0x600 / 0x70C` — `0x6xx` individual cell voltage frames
  - Sets the global filter to reject any frame not matched above, and
    reject all remote frames.
  - Enables the RX FIFO0 "new message" interrupt.
  - Starts FDCAN1.

#### `HAL_StatusTypeDef CAN_SendFrames(uint32_t id, uint8_t *data, uint8_t len)`
Sends one classic CAN data frame.

- **Parameters:**
  - `id` — standard 11-bit CAN identifier to transmit on.
  - `data` — pointer to the payload bytes to send.
  - `len` — number of payload bytes, 0-8.
- **Returns:** `HAL_OK` on success; `HAL_ERROR` if `len > 8` or the HAL TX
  FIFO queue add fails (e.g. FIFO full).
- **Notes:** Always builds a classic CAN (non-FD), standard-ID, no-BRS
  frame with no TX event recorded. Caller is responsible for any retry
  logic — this function does not block or retry on failure.

#### `void CAN_ProcessFrames(void)`
Declared in `can.h` as the application-facing entry point for consuming
received frames. Frame handling is currently done directly inside the RX
interrupt callback (below), so this exists as a hook for any future
main-loop-side frame processing.

#### `void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)`
HAL interrupt callback — **not called directly by application code**. HAL
invokes this automatically whenever a new frame lands in RX FIFO0 (this is
why `CAN_Init()` must enable that interrupt).

- **Parameters:**
  - `hfdcan` — handle of the FDCAN peripheral that received the frame.
  - `RxFifo0ITs` — interrupt status flags (unused, required by the HAL
    callback signature).
- **What it does:** Reads the pending frame with `HAL_FDCAN_GetRxMessage`,
  then based on the CAN ID, decodes the payload directly into the matching
  `battery[]` slot:
  - `0x7n` → protocol version, control status, BMU status 1-3, charge
    status; also sets `mpp_id_assigned_flag = 1` so `AssignID()` knows a
    battery just acknowledged.
  - `0xBn` → discharge/charge SOP byte arrays.
  - `0x4n0` → cell voltage max/min, cell temperature max/min.
  - `0x4n1` → pack voltage, pack current, commanded charge current.
  - `0x4n2` → RSOC, remaining capacity, SOH.
  - `0x5n0` → battery ID, rated capacity/voltage, FET test voltage.
  - `0x5n1` → discharge voltage min, discharge current max (plus rating
    fields, mirrored from 0x5n0).
  - `0x5n2` → charge voltage max, charge current max, charge time max.
  - `0x6n0`-`0x6n3` → the 14 individual cell voltages, 4 per frame (last
    frame carries only 2).
  - Every successfully decoded frame also stamps
    `last_mpp_update_counter = HAL_GetTick()` on that battery's slot, which
    `Purge()` later uses to detect disconnects.

---

### mpp.h / mpp.c

#### `void AssignID(void)`
Drives the MPP ID assignment state machine. Call once per main loop
iteration.

- **Parameters:** none
- **Returns:** nothing
- **What it does:**
  1. If the previous slot was just acknowledged
     (`mpp_id_assigned_flag == 1`) and its `battery[].mpp_id` is now filled
     in, advances the internal slot pointer to the next slot.
  2. Sends a periodic frame on ID `0x88` every call (heartbeat-style; not
     part of the assignment handshake itself).
  3. If the current slot is still unassigned and slots remain
     (`mpp < 5`), sends the assignment request frame on ID `0x6E`.
  4. If 20 calls pass with no acknowledgment for the current slot, pulses
     that slot's GPIO pin (off, 1 second delay, back on) to retrigger the
     battery, then resets the retry counter.
- **Depends on:** `mpp_id_assigned_flag` and `battery[]`, both updated by
  `HAL_FDCAN_RxFifo0Callback()` in `can.c`.

#### `void Purge(void)`
Checks one MPP slot per call for a communication timeout, and clears it if
stale. Call once per main loop iteration.

- **Parameters:** none
- **Returns:** nothing
- **What it does:**
  1. Looks at the current slot being checked (cycles 1→2→3→4→1, one slot
     per call).
  2. If that slot has an assigned battery (`mpp_id != 0`) and more than
     500 ms have passed since `last_mpp_update_counter`, the slot is
     considered disconnected: the entire `MPP_Battery_t` struct for that
     slot is zeroed.
  3. If the slot that was just cleared is at or before the slot currently
     being assigned by `AssignID()`, the assignment pointer is rewound so
     the freed slot number gets reused instead of skipped.

#### `void PrintData(void)`
Debug/telemetry output — prints a formatted status report for all 4 MPP
slots over UART1 (`huart1`).

- **Parameters:** none
- **Returns:** nothing
- **What it does:** For `battery[1]` through `battery[4]`, transmits (in
  separate chunks via `HAL_UART_Transmit`, 100 ms timeout each):
  - Protocol version, control status, charge status
  - Max/min cell voltage and temperature
  - Pack voltage, pack current, estimated time to full charge
  - RSOC, SOH, remaining capacity
  - Battery ID, rated capacity/voltage, discharge voltage min
  - All 14 individual cell voltages, one line each
- **Notes:** Purely diagnostic; does not affect any state machine or CAN
  traffic. Safe to call even for unassigned/empty slots (will just print
  zeroed values).

---

### data.h

This header declares no functions of its own other than `MPP_Data_Init()`
(declared, implementation not shown here). It defines the shared data
types consumed by the API calls above:

- **`MPP_Battery_t`** — per-battery state struct; see inline comments in
  `data.h` for the full field list and which CAN frame fills in each
  group of fields.
- **`battery[MAX_MPP]`** — the array of tracked batteries shared between
  `can.c` and `mpp.c`. Index 0 is unused; indices 1-4 map to MPP slots 1-4.
- **`VoltageProtectiveInfo` / `CurrentProtectiveInfo` / `TemperatureProtectiveInfo`**
  — enums decoding the BMU status byte values received in `0x7n` frames.

#### `void MPP_Data_Init(void)`
Declared but not implemented in the files reviewed here. Intended to
zero-initialize `battery[]` and any related driver state before
`CAN_Init()`/the main loop start running.

---

## Typical Call Sequence

```
CAN_Init();              // once, at startup

while (1) {
    AssignID();           // try to assign/retry IDs for unassigned slots
    Purge();              // check one slot per call for timeout
    PrintData();          // print current status of all 4 slots
}

// Meanwhile, HAL_FDCAN_RxFifo0Callback() fires asynchronously on every
// received CAN frame and keeps battery[] up to date.
```# mpp_assignment
