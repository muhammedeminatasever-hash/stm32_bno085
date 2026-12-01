# stm32_bno085
STM32F446RE (NUCLEO-F446RE) üzerinde SPI ve CEVA SH-2 kütüphanesi ile BNO085 6-DoF IMU okuma ve test projesi.


# STM32F446RE — BNO085 SPI (SH-2) Test Projesi

STM32F446RE (`NUCLEO-F446RE`) kartı ile **Adafruit BNO085** IMU sensörünü **SPI2** ve resmi **CEVA SH-2** kütüphanesi üzerinden okumak için hazırlanmış temel sürücü ve test projesi.

## Amaç
- BNO085 sensörünü SPI üzerinden stabil şekilde başlatmak ve 100 Hz hızında 6-DoF verisi (doğrusal ivme, jiroskop, yönelim kuaterniyonu) okumak.
- Verileri ileride ROS 2 (`sensor_msgs/Imu`) tarafına aktarılmaya uygun, ham kalibre biçimde hazırlamak.

## Neden Manyetometre Kullanılmıyor?
Manyetometre, yakınındaki motorlar, yüksek akım kabloları ve metal yüzeylerden kolayca etkilenip `yaw` açısında ani sapmalar üretebiliyor. Bu yüzden manyetometre raporları ve manyetometre kalibrasyonu kapatıldı; yalnızca ivmeölçer ve jiroskop kullanan `SH2_GAME_ROTATION_VECTOR` (6-DoF) tercih edildi.

## Yapılanlar
- **Haberleşme:** SPI2 Mode 3 (`CPOL=1`, `CPHA=1`), ~1.4 MHz, Software NSS, `INTN` (EXTI Falling) ve `WK` / `RSTN` pin yönetimi.
- **Zamanlayıcı:** `TIM2` (32-bit, `1 MHz`) ile SH-2 mikrosaniye zaman damgası.
- **100 Hz Raporlar:**
  - `SH2_GAME_ROTATION_VECTOR` → yönelim kuaterniyonu (`i, j, k, real`) ve gözlem için Euler açıları
  - `SH2_GYROSCOPE_CALIBRATED` → açısal hız (`rad/s`)
  - `SH2_LINEAR_ACCELERATION` → yerçekiminden arındırılmış ivme (`m/s²`)
- **Temel Korumalar:** Yalnızca Accel + Gyro dinamik kalibrasyonu (`SH2_CAL_ACCEL | SH2_CAL_GYRO`), sıfır kuaterniyon kontrolü (`data_valid`), 3 rapor senkronizasyonu (`frame_ready`) ve `SH2_RESET` sonrası raporların yeniden açılması.

## Pin Bağlantıları (NUCLEO-F446RE ↔ Adafruit BNO085)

| STM32 Pini | Nucleo Header | BNO085 Pini | Görev |
| :--- | :--- | :--- | :--- |
| `3.3V` | `3V3` | `VIN`, `P1` | Besleme ve SPI modu (`P1 = HIGH`) |
| `GND` | `GND` | `GND` | Toprak |
| `PB10` | `D6` / `CN10-25` | `SCL` | `SPI2_SCK` |
| `PC1` | `A4` / `CN7-36` | `DI` | `SPI2_MOSI` |
| `PC2` | `CN7-35` (Morpho) | `SDA` | `SPI2_MISO` |
| `PA4` | `A2` / `CN7-32` | `CS` | Chip Select |
| `PA5` | `D13` / `CN10-11` | `RST` | Reset |
| `PA6` | `D12` / `CN10-13` | `P0` | `PS0 / WAKE` *(arka `PS0` pedini lehimlemeyin)* |
| `PA7` | `D11` / `CN10-15` | `INT` | `INTN` (EXTI7 Falling, Pull-Up) |

## Çalıştırma
1. Projeyi **STM32CubeIDE** ile içe aktarın (`File -> Import -> Existing Projects into Workspace`).
2. Derleyip (`Ctrl+B`) Debug modunda karta yükleyin.
3. **Live Expressions** penceresine `bno` ekleyerek değerleri izleyin (`initialized == 1`, `data_valid == 1` ve `frame_count` düzenli artmalıdır).

## Kullanılan Kütüphaneler
- [CEVA SH-2 Sensor Hub Library (`ceva-dsp/sh2`)](https://github.com/ceva-dsp/sh2) — `Core/Inc` ve `Core/Src` klasörlerine dahil edilmiştir.
- STM32Cube FW_F4 (`V1.28.3`)

## Planlananlar
- [ ] `bno.frame_ready` ile üst bilgisayara UART/CAN üzerinden paket gönderimi
- [ ] ROS 2 `sensor_msgs/Imu` entegrasyonu
