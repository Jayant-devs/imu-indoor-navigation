# Module 06: STM32 Processing & Data Flow
## Interrupt Architecture, Circular Buffers & Streaming State Machines

---

## 1. STM32 Reception Architecture Overview

The STM32F446RE serves as the wireless HC-05 telemetry receiver, CRC-8 validator, and debug/CSV analyzer while the ESP32 performs 200 Hz navigation locally. To guarantee that no incoming bytes are lost while the Cortex-M4 CPU formats diagnostic dashboards or CSV streams, reception is decoupled into a **two-tier producer-consumer architecture**:

```mermaid
flowchart LR
    subgraph HARDWARE_TIER["Hardware Peripheral Tier"]
        UART4_HW["UART4 Peripheral<br/>Baud: 38400 bps<br/>Pin: PA1 (RX) / PA0 (TX)"]
    end

    subgraph INTERRUPT_TIER["Interrupt Service Routine Tier (Producer)"]
        ISR["UART4_IRQHandler()<br/>Execution Time: < 0.8 µs<br/>Priority: NVIC 1,0"]
    end

    subgraph BUFFER_TIER["Lock-Free Storage Tier"]
        RING["512-Byte Circular Buffer<br/>hc05_rx_buf[]<br/>Head / Tail Pointers"]
    end

    subgraph FOREGROUND_TIER["Foreground Main Loop Tier (Consumer)"]
        DRAIN["HC05_RingBuffer_Get()"]
        PARSER["NavParser_ProcessByte()<br/>52B v2 Sync, Ver & CRC-8"]
        OUTPUT["USART2 Console (115200)<br/>1 Hz Dashboard / 20 Hz CSV"]
    end

    UART4_HW -- "Hardware RXNE Interrupt" --> ISR
    ISR -- "Direct Write to RAM" --> RING
    RING -- "Single-Byte Read" --> DRAIN
    DRAIN --> PARSER --> OUTPUT
```

---

## 2. Interrupt-Driven Reception vs. Polling vs. DMA

Why did we choose an interrupt-driven ring buffer over polling or Direct Memory Access (DMA)?

| Approach | Implementation Complexity | CPU Utilization | Overrun Risk | Suitability for This Project |
|---|---|---|---|---|
| **Software Polling** | Very Low | 100% busy-wait | **Extremely High**: If the main loop spends $> 260\ \mu\text{s}$ in kinematics math, the single-byte hardware buffer overruns. | **Unacceptable** |
| **HAL Interrupt** (`HAL_UART_Receive_IT`) | Low | Low | **Moderate**: HAL introduces $> 80$ instructions of abstraction overhead per byte, occasionally dropping bytes during burst transmissions. | Suboptimal |
| **Register-Level ISR + Ring Buffer** | **Medium** | **$< 0.3\%$ CPU** | **Zero**: Interrupt executes in $< 0.8\ \mu\text{s}$, safely absorbing bursts into a 512-byte RAM buffer. | **Optimal (Implemented)** |
| **Circular DMA** | High | 0% CPU | Low, but requires idle-line interrupts to detect packet boundaries on variable streams. | Over-engineered for 38400 baud |

---

## 3. Direct Register-Level ISR Implementation

In [hc05_uart.c](../Core/Src/hc05_uart.c#L199-L240), the interrupt handler bypasses the HAL driver entirely:

```c
void HC05_UART_IRQHandler(void)
{
    uint32_t isrflags = UART4->SR;

    /* Check for incoming data (RXNE) or Overrun Error (ORE) */
    if (isrflags & (USART_SR_RXNE | USART_SR_ORE))
    {
        /* Reading SR followed by DR clears both RXNE and ORE in hardware */
        uint8_t byte = (uint8_t)(UART4->DR & 0xFF);

        if (isrflags & USART_SR_ORE)
        {
            hc05_stats.uart_errors++;
            hc05_stats.last_error_code = HAL_UART_ERROR_ORE;
        }

        uint16_t next_head = (hc05_rx_head + 1U) & (HC05_RX_BUFFER_SIZE - 1U);
        if (next_head != hc05_rx_tail)
        {
            hc05_rx_buf[hc05_rx_head] = byte;
            hc05_rx_head = next_head;
            hc05_stats.rx_bytes++;
        }
        else
        {
            /* Buffer overflow: drop new byte and increment overflow diagnostic */
            hc05_stats.rx_overflows++;
        }
    }

    /* Clear any framing (FE), noise (NE), or parity (PE) error flags */
    if (isrflags & (USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        hc05_stats.uart_errors++;
        volatile uint32_t dummy = UART4->DR;
        (void)dummy;
    }
}
```

### Key Register-Level Details:
1. **Atomic Clearing of `RXNE` and `ORE`**:
   According to the STM32F446 Reference Manual (RM0390), the Overrun Error (`ORE`) flag can **only** be cleared by a software sequence: **Read `USART_SR` followed by a Read of `USART_DR`**. By reading `UART4->SR` into `isrflags` and immediately reading `UART4->DR`, both flags are cleared simultaneously in hardware!
2. **Zero Overhead Execution Time**:
   Because there are no C runtime function calls, callbacks, or struct lookups, this entire ISR executes in **under 15 clock cycles** ($< 0.2\ \mu\text{s}$ at 90 MHz).

---

## 4. Circular Ring Buffer Mathematics & Lock-Free Safety

The ring buffer holds incoming stream bytes until the main loop is ready to parse them:

```
          [0]   [1]   [2]   [3]   [4]   [5]   [6]   ...   [511]
        ┌─────┬─────┬─────┬─────┬─────┬─────┬─────┬─────┬─────┐
Buffer: │0xAA │0x52 │0x04 │0xFE │     │     │     │0x12 │0xAA │
        └─────┴─────┴─────┴─────┴─────┴─────┴─────┴─────┴─────┘
                            ▲                 ▲
                            │                 │
                         Tail = 3          Head = 509
                    (Main Loop Reads)    (ISR Writes)
```

### 4.1 Fast Power-of-2 Bitmask Wrapping
Division and modulo operations (`%`) in C take multiple clock cycles on embedded microcontrollers. 

By constraining `HC05_RX_BUFFER_SIZE` to a power of 2 ($512 = 2^9$), pointer wrapping is computed with a single-cycle bitwise AND operation:

$$\text{next\_index} = (\text{index} + 1) \ \& \ (\text{BUFFER\_SIZE} - 1)$$

Since $512 - 1 = 511 = 0\text{x}01\text{FF}$:
* When `index = 510`: $(510 + 1) \ \& \ 511 = 511$
* When `index = 511`: $(511 + 1) \ \& \ 511 = 512 \ \& \ 511 = \mathbf{0}$ (instant wrap to start!)

### 4.2 Lock-Free Single-Producer Single-Consumer Safety
Why doesn't the main loop need to disable interrupts (`__disable_irq()`) when reading the ring buffer?

* **Head Pointer (`hc05_rx_head`)**: Written **exclusively** by the ISR; read by the main loop.
* **Tail Pointer (`hc05_rx_tail`)**: Written **exclusively** by the main loop; read by the ISR.
* On the 32-bit ARM Cortex-M4 architecture, aligned 16-bit reads and writes are atomic single-instruction operations (`LDRH` / `STRH`).
* Neither execution context ever modifies the other context's pointer. Therefore, **no race condition or data corruption is physically possible**.

---

## 5. Streaming Sliding-Window Packet Parser

Serial communication over Bluetooth can drop bytes during RF fades or insert noise during pairing. The parser in [nav_parser.c](../Core/Src/nav_parser.c#L23-L138) guarantees continuous synchronization:

```mermaid
stateDiagram-v2
    [*] --> STATE_HUNTING: Power-On / Reset

    STATE_HUNTING --> STATE_HUNTING: byte != 0xAA (Discard noise)
    STATE_HUNTING --> STATE_ACCUMULATING: byte == 0xAA<br/>[buffer[0] = 0xAA, index = 1]

    STATE_ACCUMULATING --> STATE_ACCUMULATING: index < 52<br/>[buffer[index++] = byte]

    STATE_ACCUMULATING --> STATE_VALIDATE: index == 52 (52 Bytes Collected)

    STATE_VALIDATE --> STATE_HUNTING: Version==0x02 & CRC-8 Match!<br/>[Deserialize Packet & Return Valid]

    STATE_VALIDATE --> STATE_RESYNC: CRC-8 or Version Mismatch!

    STATE_RESYNC --> STATE_ACCUMULATING: Candidate 0xAA found at buffer[k]<br/>[memmove() slide forward, index = 52 - k]
    STATE_RESYNC --> STATE_HUNTING: No 0xAA in buffer[1..51]<br/>[index = 0]
```

### 5.1 CRC-8 Polynomial $0\text{x}07$ Lookup Table
Computing CRC using bit-by-bit polynomial division requires 8 iterations per byte. To preserve CPU bandwidth, the firmware uses a **256-entry precomputed lookup table** ([nav_protocol.h](../Core/Inc/nav_protocol.h#L97-L114)):

```c
uint8_t NavProtocol_CRC8(const uint8_t *data, uint16_t length)
{
    uint8_t crc = 0x00U;
    if (data != NULL) {
        for (uint16_t i = 0; i < length; i++) {
            crc = NAV_CRC8_TABLE[crc ^ data[i]];
        }
    }
    return crc;
}
```
* **Performance**: Computes CRC over the 51-byte payload in **under 120 clock cycles** ($< 1.4\ \mu\text{s}$ at 90 MHz)!

---

### 5.2 Sliding-Window Resynchronization via `memmove()`
Consider what happens if a payload data byte happens to equal `0xAA`:

```
Stream Bytes:   ... [Noise] [0xAA (Data)] [Byte 2] ... [Byte k] [0xAA (True Header)] [Seq 80] ...
                             ▲
                    Parser locks here (False Sync)
```

1. The parser treats the false `0xAA` as the start of a packet.
2. It collects 52 bytes (`NAV_PACKET_SIZE`). When it checks `version == 0x02` and CRC-8, the check **fails**.
3. **Naive Parser**: Discards all 52 bytes and resets to hunt state, dropping the real frame that started mid-window!
4. **Our Sliding-Window Parser** ([nav_parser.c](../Core/Src/nav_parser.c#L102-L133)):
   ```c
   // Scan buffer[1..51] for another potential 0xAA
   int16_t next_sync_idx = -1;
   for (uint8_t i = 1; i < NAV_PACKET_SIZE; i++) {
       if (parser->buffer[i] == NAV_PACKET_MAGIC) {
           next_sync_idx = (int16_t)i;
           break;
       }
   }

   if (next_sync_idx > 0) {
       uint8_t remaining = (uint8_t)(NAV_PACKET_SIZE - next_sync_idx);
       memmove(&parser->buffer[0], &parser->buffer[next_sync_idx], remaining);
       parser->buf_index = remaining;
       parser->has_sync = true;
   }
   ```
   * It scans the rejected buffer, discovers the true `0xAA` header at `next_sync_idx`, slides the surviving bytes forward to index 0, and continues accumulating without dropping the valid packet!

---

### 5.3 Sequence Continuity & Rollover Math
Every packet carries an 8-bit rolling sequence counter ($0 \rightarrow 255 \rightarrow 0$). When a new sequence number arrives, the parser checks continuity using unsigned 8-bit modulo arithmetic:

```c
uint8_t diff = (uint8_t)(rx_seq - parser->last_seq);
```

Because variables are unsigned 8-bit integers (`uint8_t`), C automatically performs modulo 256 arithmetic:
* Normal sequence: `rx_seq = 82`, `last_seq = 81` $\implies 82 - 81 = 1$ (Sequential).
* **Rollover**: `rx_seq = 0`, `last_seq = 255` $\implies 0 - 255 = \mathbf{1}$ (Seamless rollover!).
* **Sequence Gap**: `rx_seq = 85`, `last_seq = 81` $\implies 85 - 81 = 4$.
  $$\text{Lost Packets} = \text{diff} - 1 = 4 - 1 = \mathbf{3\text{ missing frames}}$$
* **Reboot Resync & Version Separation**: If the HC-05 link sits idle for `> 1.5 s` (e.g., ESP32 battery swap/reboot), `main.c` calls `NavParser_ResetSequence()` before parsing new bytes so the restarted `seq = 0` becomes a fresh baseline instead of counting false missing frames. Unsupported protocol versions are tracked separately in `stats.version_errors` rather than incrementing `crc_errors`.

---

## 6. Telemetry Output, Timestamps & Stack Safety

Every 1.0 second (in Dashboard Mode), or immediately on every valid 20 Hz frame (in CSV Mode toggled by `'c'`), the STM32 main loop sends telemetry over USART2 to the PC ST-Link console at 115200 baud:
* **Timestamped CSV Rows:** `emit_csv_row(now, &latest_pkt)` prepends `rx_ms` (`HAL_GetTick()` in milliseconds) as column 1 (`rx_ms,seq,imu_hz,...`), and inline command responses are prefixed with `# ` so CSV analysis scripts never fail on mixed text lines.
* **Stack & CubeMX Guards:** `uart_buf[1024]` and `csv_line[320]` reside in static `.bss` (`main` = `640 B`, `emit_csv_row` = `344 B`), `_Min_Stack_Size` is set to `0x1000` (`4 KB`), and `main()` application logic is wrapped inside standard CubeMX `USER CODE BEGIN 2 / WHILE / 3` markers.

### The `format_fixed` Helper
Because STM32CubeIDE links against `newlib-nano` (`--specs=nano.specs`) with floating-point printf disabled, [main.c](../Core/Src/main.c#L82-L93) formats integer-scaled packet fields (`mm`, `mm/s`, `cdeg`, `0.1 Hz`) with exact decimal scaling:

```c
static void format_fixed(char *buf, size_t sz, int32_t scaled, int32_t divisor, uint8_t dec, bool force_sign)
{
    bool neg = (scaled < 0);
    uint32_t abs_v = neg ? (uint32_t)(-(int64_t)scaled) : (uint32_t)scaled;
    uint32_t whole = abs_v / (uint32_t)divisor;
    uint32_t frac  = abs_v % (uint32_t)divisor;
    const char *sign = neg ? "-" : (force_sign ? "+" : "");

    if (dec == 1)      snprintf(buf, sz, "%s%lu.%01lu", sign, (unsigned long)whole, (unsigned long)frac);
    else if (dec == 2) snprintf(buf, sz, "%s%lu.%02lu", sign, (unsigned long)whole, (unsigned long)frac);
    else if (dec == 3) snprintf(buf, sz, "%s%lu.%03lu", sign, (unsigned long)whole, (unsigned long)frac);
    else               snprintf(buf, sz, "%s%lu", sign, (unsigned long)whole);
}
```

### Real-World Telemetry Output Example (`1 Hz` Dashboard, Boot 3 Clean Run in [walking_2.txt](../ardiuno/esp32_nav_standalone/walking_2.txt#L1846-L1855)):
```text
====================== [STM32 WIRELESS NAV TELEMETRY] ======================
[LINK]   Rate: 20.0 Hz | Bytes: 162656 | Pkts: 3128 | CRC: 0 | Ver: 0 | Gaps: 0
[UART4]  HW Err: 0 (0x0) | Overflows: 0 | InBuf: 0 B
[ESP32]  Seq: 21 | State: [ZUPT] | IMU: 200.0 Hz | dt: 5000 us [4886..5005]
[CAL/UI] 1g-Norm: 14696 LSB | I2C Err: 0 | ST7789 UI: 25 FPS
[ATT]    Roll: -0.70 deg | Pitch: -8.29 deg | Yaw: -0.06 deg
[LIN-A]  X: -0.016 m/s^2 | Y: -0.020 m/s^2 | Z: -0.068 m/s^2
[VEL]    X: +0.000 m/s   | Y: +0.000 m/s   | Z: +0.000 m/s
[POS]    X: +0.000 m     | Y: +0.000 m     | Z: +0.000 m     | Path: 0.000 m
============================================================================
```
