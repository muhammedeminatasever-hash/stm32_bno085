# STM32F446RE + BNO085 6-DoF IMU SPI Driver (CEVA SH-2)

Modular STM32 HAL + CEVA SH-2 (`SHTP`) driver for reading 100 Hz calibrated 6-DoF IMU data from an Adafruit BNO085 module over SPI2 Mode 3 on `NUCLEO-F446RE`.

## Hardware & Clock Configuration

- **MCU:** `STM32F446RE` (`8 MHz HSE BYPASS` → `180 MHz SYSCLK`, `45 MHz APB1`, `90 MHz APB1 Timer`)
- **SPI2:** Mode 3 (`CPOL = 1`, `CPHA = 1`), Software NSS, `/32` prescaler → `1.40625 MHz`
- **TIM2:** 32-bit up-counter, `PSC = 89` (`90 MHz / 90 = 1 MHz`, `1 µs/tick` timestamp source for SH-2)
- **Sensor Mode:** 6-DoF `SH2_GAME_ROTATION_VECTOR` (`SH2_CAL_ACCEL | SH2_CAL_GYRO`, magnetometer disabled to avoid motor EMI yaw drift)

## Pinout

| STM32 Pin | BNO085 Pin | Peripheral / Mode | Purpose |
| :--- | :--- | :--- | :--- |
| `PB10` / `PC1` / `PC2` | `SCK` / `MOSI` / `MISO` | `SPI2` (Mode 3, Full-Duplex) | Synchronous SHTP sensor bus |
| `PA4` / `PA5` / `PA6` | `CS` / `RSTN` / `WK(P0)` | GPIO Output (PP) | Software CS, hardware reset, SPI wake |
| `PA7` | `INTN` | `EXTI7` (Falling, Pull-Up) | Falling-edge interrupt timestamp capture |
| — | `P1` | `3.3V` | Enables BNO085 SPI mode |

## Modular Driver (`bno085_port`)

- **Clean Separation:** Application and SH-2 HAL callbacks live in `Core/Inc/bno085_port.h` and `Core/Src/bno085_port.c`; `main.c` only initializes peripherals and calls `BNO085_Init(&hspi2, &htim2)` + `BNO085_Process()`.
- **EXTI7 Timestamp Capture:** `BNO085_OnIntnExti()` captures `TIM2->CNT` at the `INTN` falling edge and sets the pending flag; `bno_hal_read()` consumes the captured timestamp (with pin-low fallback for queued SHTP packets).
- **Full-Duplex `write()`:** `bno_hal_write()` uses `HAL_SPI_TransmitReceive()`, stashes any simultaneous MISO SHTP packet (`s_rx_stash`) so `shtp_service()` drains it before the next write, releases `WK(P0)` while `CS` is active LOW, and returns negative `SH2_ERR_*` on timeout/error.
- **Safety & Recovery:** Null/length (`len < 4`) guards on HAL read/write, zero-quaternion filter (`norm_sq > 0.5f`), 3-report sync (`ready_mask` → `frame_ready`), and automatic `SH2_RESET` report re-enable.
- **Live Expressions:** Watch `bno` (`initialized`, `data_valid`, `frame_count`, `roll_deg`, `pitch_deg`, `yaw_deg`, `accel_*`, `gyro_*`).

## Repository Structure

- `Core/Inc/bno085_port.h`, `Core/Src/bno085_port.c` — BNO085/SH-2 port, EXTI timestamping, full-duplex SPI write, and frame validation
- `Core/Src/main.c` — 180 MHz clock, SPI2/TIM2 init, EXTI7 callback dispatch, main processing loop
- `Core/Src/sh2*.c`, `Core/Src/shtp.c` — Upstream CEVA SH-2 protocol stack
- `BNO085_SPI_sh2_TEST.ioc` — CubeMX configuration

## Verification Status

- **Build:** v2 modular refactor full compile & link verified with `arm-none-eabi-gcc` (`-Wall -Wextra -Werror`, `text=14496`, `data=112`, `bss=5904`); hardware re-test on `NUCLEO-F446RE` + `BNO085` pending.
- **CubeMX Note:** `HAL_NVIC_DisableIRQ(SPI2_IRQn)` is applied in `SPI2_MspInit` (`USER CODE BEGIN SPI2_MspInit 1`) since SPI2 uses blocking transfers; if regenerating from `.ioc`, you may uncheck `SPI2 global interrupt` in NVIC Settings.
