# ATmega64 Modbus RTU Digital I/O (16 DI / 16 DO)

This firmware targets an **ATmega64** running at **11.0592 MHz** and exposes **16 digital inputs** and **16 digital outputs** via **Modbus RTU (UART0)**.

The design is **polling-based** in the main loop (outputs are continuously updated and inputs are periodically sampled), while Modbus RTU reception/transmission and RTU frame timing are handled using **interrupts**.

---

## Key Features

- **MCU:** ATmega64 (`F_CPU = 11059200`)
- **Modbus RTU:** UART0, **9600 baud**, 8 data bits, 1 stop bit (no parity configured)
- **16 Digital Inputs:** read as a 16-bit status word
- **16 Digital Outputs:** controlled as Modbus coils (bitmask `coilModbus`)
- **Interrupt-driven Modbus:**
  - UART RX interrupt fills the RX buffer
  - Timer0 compare interrupt detects “end of RTU frame”
  - UART UDRE/TX interrupts send the response
- **Config + persistence:** settings and I/O behavior stored in EEPROM blocks

---

## I/O Mapping 
### Digital Inputs (16)
Inputs are read from **PINF (lower byte)** and **PINA (upper byte)** and combined into one 16-bit value:

- **DI[0..7]**  → `PINF` (bit order is reversed in software before use)
- **DI[8..15]** → `PINA`

> Inputs are treated as **active-low** in code (`~(...)` is applied), so `1` means “active”.

### Digital Outputs (logical coils 0..15)
Output state is stored in `coilModbus` (16-bit). In the main loop, bits are pushed to MCU ports.

From the output update block:
- `PORTD = coilModbus << 2;`  → drives outputs using Port D shifted by 2
- `PORTC = coilModbus >> 6;`  → drives outputs using Port C shifted by 6
- Additional explicit mapping:
  - coil bit 3 → `PORTB4`
  - coil bit 4 → `PORTB5`
  - coil bit 5 → `PORTB6`
  - coil bit 10 → `PORTE3`
  - coil bit 11 → `PORTE4`
  - coil bit 12 → `PORTE5`

> If your hardware truly has 16 physical outputs, double-check the DDRx configuration and the bit-to-pin mapping to ensure all 16 are actually routed and enabled as outputs.

---

## Modbus RTU Implementation Details

### RTU Frame Detection (interrupt-based)
- **`ISR(USART0_RX_vect)`**:
  - reads each received byte from `UDR0` into `rxBuffer`
  - resets `TCNT0` on every byte
  - enables Timer0 timing on the first byte

- **`ISR(TIMER0_COMP_vect)`**:
  - triggers when there is a silent gap long enough to consider the frame complete
  - sets `isReceived = 1` → main loop calls `modbus_slave()` to process the frame

### Response Sending (interrupt-based)
- `sendToUsart()` appends CRC and enables **UDRE interrupt**
- **`ISR(USART0_UDRE_vect)`** sends response bytes from `txBuffer`
- **`ISR(USART0_TX_vect)`** fires at end of transmission, resets state

---

## Supported Modbus Function Codes

| Function Code | Name                    | Supported | Notes |
|-------------:|--------------------------|:---------:|------|
| `0x02`       | Read Discrete Inputs     | +       | Returns DI + DO status as bits (see map below) |
| `0x03`       | Read Holding Registers   | +        | Used for configuration blocks (EEPROM-backed) |
| `0x05`       | Write Single Coil        | +        | Control one output bit |
| `0x06`       | Write Single Register    | +        | Update one configuration register (EEPROM update) |
| `0x0F`       | Write Multiple Coils     | +        | Control multiple outputs in one request |
| `0x04`       | Read Input Registers     | - (      | Present but disabled in code |
| `0x10`       | Write Multiple Registers | - (      | Present but disabled in code |

> Broadcast address (`slave_id = 0`) is accepted for write-type commands; the firmware won’t reply to broadcasts (standard Modbus behavior).

---

## Modbus Data Map 

### FC 0x02 — Discrete Inputs (bit access)
Address range is treated as a continuous bit field:

- **0..15**  → DI status (read-only)
- **16..31** → DO status (read-only, reflects `coilModbus`)

### FC 0x03 / 0x06 — Holding Registers (configuration)
The firmware uses EEPROM “blocks” with a spacing of 50:

| Holding Register Address | Meaning | Size |
|---:|---|---:|
| `0..15`     | `di_mode[]`   | 16 regs |
| `50..65`    | `di_jumper[]` | 16 regs |
| `100..115`  | `do_mode[]`   | 16 regs |
| `150`       | `settings[0]` = Modbus Slave ID | 1 reg |
| `151`       | `settings[1]` = input polling delay | 1 reg |
| `200..203`  | `modified[]` flags (read status) | 4 regs |

---

## Input Logic (DI modes)

Each input `i` can control an output selected by `di_jumper[i]`. Behavior depends on `di_mode[i]`:

- `0` — no action
- `1` — “momentary style”: toggles mapped output on press **and** on release
- `2` — toggle mapped output on press only (latched)
- `3` — “latched input event”: input is held until it is read (software uses `freezeInputStatus`)

Default `di_jumper[i] = i` (DI1→DO1, DI2→DO2, …).

---

## Output Interlock Logic (`do_mode[]`)

When turning ON an output (via FC05/FC0F), the firmware can enforce a “mutual exclusion” rule:

- `do_mode[x] = y` (0..15): if coil **x** is turned ON, coil **y** is forced OFF
- `do_mode[x] = 99`: no interlock for that output

This is implemented both for single-coil writes and for multiple-coil writes.

---

## Main Loop Flow (high-level)

1. Push `coilModbus` bits to output ports (continuous update)
2. Check current DI state vs previous DI state and apply `di_mode` + `di_jumper` actions
3. Periodically sample the DI pins (Timer2-based pacing + `settings[1]`)
4. If `isReceived == 1`, parse the Modbus frame (`modbus_slave()`), validate CRC, and respond

A watchdog is enabled and refreshed (`asm("WDR")`) in the main loop.

---

## Build / Flash (example)

This repo currently contains  . Typical toolchain:
- `avr-gcc`, `avr-libc`
- `avrdude`

Example (your Makefile/project may differ):
```bash
avr-gcc -mmcu=atmega64 -DF_CPU=11059200UL -Os -o main.elf main.c
avr-objcopy -O ihex main.elf main.hex
avrdude -c <programmer> -p m64 -U flash:w:main.hex:i
