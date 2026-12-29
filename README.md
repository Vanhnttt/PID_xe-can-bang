# Xe Hai Bánh Tự Cân Bằng ESP32 (ESP-IDF / C)

Firmware điều khiển xe 2 bánh tự cân bằng cho **ESP32 DevKit V1** (ESP-IDF 5.3.1 / PlatformIO): đọc **MPU6050/MPU6500 bằng ngắt ngoài `INT` 250 Hz**, lọc **Kalman 2 trạng thái**, điều khiển **Parallel PD + Velocity PI**, tích hợp **Web App tiếng Việt (`192.168.4.1`)** để lái và chỉnh PID sống qua Wi-Fi.

---

## 1. Sơ đồ nối chân (GPIO)

| Thiết bị | Tín hiệu | GPIO ESP32 | Ghi chú |
| :--- | :--- | :---: | :--- |
| **MPU6050 / MPU6500** | `SDA` / `SCL` | `21` / `22` | I²C 200 kHz, `AD0 → GND` (`0x68`) |
| **MPU Ngắt phần cứng** | `INT` | `16` (`D16`) | Cạnh lên, **250 Hz (4 ms/mẫu)** |
| **Motor Trái (TB6612)** | `PWMA` / `AIN1` / `AIN2` | `25` / `26` / `27` | PWM 20 kHz, `LEFT_MOTOR_SIGN = -1` |
| **Motor Phải (TB6612)** | `PWMB` / `BIN1` / `BIN2` | `23` / `19` / `18` | PWM 20 kHz, `RIGHT_MOTOR_SIGN = +1` |
| **Encoder Trái (4x)** | `A` / `B` | `34` / `35` | PCNT0, `LEFT_ENCODER_SIGN = +1` |
| **Encoder Phải (4x)** | `A` / `B` | `36` / `39` | PCNT1, `RIGHT_ENCODER_SIGN = -1` |

> **Nguồn:** Pin 3S Li-ion **11–12.6 V** cấp cho `VM` TB6612FNG (`STBY → 3.3 V`) và hạ áp `5 V` nuôi ESP32. Tắt nguồn pin khi cắm USB nạp code.

---

## 2. Sơ đồ thuật toán

```mermaid
flowchart TD
    MPU["MPU6050/6500 (250 Hz)\nPhát xung ngắt INT -> GPIO 16"] --> ISR["ISR (Core 1)\nĐánh thức control_task tức thì"]
    ISR --> READ["Đọc I2C (Accel + Gyro)\n& Encoder 4x (PCNT0/1)"]
    READ --> KAL["Bộ lọc Kalman 2 trạng thái\nƯớc lượng góc pitch (θ) & gyro bias"]
    KAL --> CHK{"Góc |θ| > 45°\nhoặc lỗi cảm biến?"}
    CHK -- "Có" --> STOP["FAULT: Ngắt motor an toàn"]
    CHK -- "Không" --> PD["Vòng góc (Upright PD)\nu_angle = Kp·(θ - trim) + Kd·θ̇_filt"]
    READ --> VEL["Vòng tốc độ & giữ chỗ (Velocity PI)\nu_vel = Kv·(v - v_ref) + Kpos·∫(v - v_ref)dt\n(Anti-windup ≤ 0.14 PWM)"]
    PD --> MIX["Tổng hợp & Ưu tiên cân bằng\nbase = clamp(u_angle + u_vel, ±0.85)\nPWM_L/R = base ± turn"]
    VEL --> MIX
    WIFI["Core 0: Wi-Fi AP (192.168.4.1)\nLệnh lái & Đổi PID sống"] -.-> VEL
    WIFI -.-> MIX
    MIX --> OUT["TB6612FNG (PWM 20 kHz)\nDead-zone 0.008 + Short Brake + Bù ma sát 0.016"]
```

**Máy trạng thái:** `WAIT_CAL` → `CALIBRATING` (1 s tự cân gyro) → `READY` → dựng thẳng `±6°` trong `0.25 s` → `BALANCING` (`FAULT` nếu ngã quá `±45°` hoặc mất xung `INT`).

---

## 3. Kiến thức cốt lõi

- **Ngắt ngoài `INT` 250 Hz vs Polling:** Cảm biến tự phát xung mỗi `4 ms` đánh thức `control_task` trên **Core 1** (tách hoàn toàn khỏi Wi-Fi trên **Core 0**) → loại bỏ trễ pha ngẫu nhiên, `dt` đều, `Kd` sạch nhiễu.
- **Kalman 2 trạng thái thích nghi:** Kết hợp góc tĩnh từ gia tốc kế và tốc độ góc từ gyro (tự khử bias). Khi xe giật/tăng tốc ($\|\vec{a}\| \neq 1g$), bộ lọc tự tăng phương sai nhiễu gia tốc kế lên tối đa $40\times$ để tạm tin vào gyro.
- **Parallel PD + Velocity PI:**
  - $u_{\text{angle}} = K_p(\theta - \text{trim}) + K_d \dot{\theta}_{\text{filt}}$ (lọc gyro `14 ms` chặn rung hộp số; `Ki` góc `= 0`).
  - $u_{\text{vel}} = 0.05\,s_p(v - v_{\text{ref}}) + 0.05\,s_i \int (v - v_{\text{ref}})\,dt$: vừa phanh tốc độ, vừa khóa vị trí tại chỗ và tự bù lệch trọng tâm nhẹ.
- **Chống bão hòa tích phân (Anti-windup):** Giới hạn phần tích phân `speed_i` tối đa `±0.14` PWM và chỉ tích khi $|\theta| < 12^\circ$ và $|v| < 900\text{ cps}$ → không bị nghiêng sâu rồi lao đi sau va chạm.
- **Back-EMF & Điện áp pin:** Motor GA25-370 có $K_{\text{emf}} \approx 0.0027\text{ V/cps}$; `sp` phải lớn hơn ngưỡng back-EMF (`> 0.0045` ở `12 V`) mới phanh được bánh. Khi điện áp pin thay đổi nhiều (vd `7 V` → `12 V`), lực motor tăng tỉ lệ thuận nên cần hạ `Kp, Kd, sp` tương ứng để không bị rung giật.
- **Short Brake & Bù ma sát mượt:** Khi `|effort| ≤ 0.008`, TB6612 bật phanh từ (`IN1 = IN2 = 1`). Khi vượt vùng chết, cộng bù ma sát tăng dốc tuyến tính (`0.016` trong dải `0.045`) giúp vượt ma sát tĩnh của hộp số mà không gây rung rè.

---

## 4. Thông số PID chốt (Pin 3S ~12 V · `src/config.h`)

```c
#define MPU_PITCH_OFFSET (-8.45f)
#define DEAD_ZONE        0.008f
#define LEFT_FRICTION    0.016f
#define RIGHT_FRICTION   0.016f
#define INITIAL_GAINS    {0.035f, 0.0f, 0.0015f, 1.0f, 0.0090f, 0.0015f, 0.88f}
```

| Tham số | Giá trị | Tác dụng chính |
| :--- | :---: | :--- |
| `Kp` góc | `0.035` | Lực dựng thẳng. Thấp → đổ mềm; cao → rung nhanh. |
| `Ki` góc | `0.0` | Để `0` (tránh trễ pha gây lắc). |
| `Kd` góc | `0.0015` | Giảm chấn tốc độ nghiêng. Cao quá → rè bánh. |
| `pos` | `1.0` | Hệ số nhân độ cứng giữ vị trí khi đứng yên. |
| `sp` (Kp tốc độ) | `0.0090` | Phanh tốc độ bánh (vượt back-EMF để không trôi). |
| `si` (Ki tốc độ) | `0.0015` | Kéo xe về vị trí gốc (~1 cm) & bù lệch trọng tâm. |
| `trim` | `+0.88°` | Tinh chỉnh góc đứng thẳng quanh `MPU_PITCH_OFFSET`. |

---

## 5. Hướng dẫn nạp code & Sử dụng

### Build & Nạp code (VS Code + PlatformIO)
1. Mở thư mục dự án trong **VS Code** (đã cài **PlatformIO IDE**).
2. Kiểm tra cổng COM trong `platformio.ini` (mặc định `COM8`), cắm USB (tắt pin) → bấm **Upload (`→`)**.
   Hoặc chạy lệnh:
   ```bash
   pio run -e esp32dev -t upload --upload-port COM8
   ```

### Chạy xe & Điều khiển điện thoại
1. Rút USB, **bật pin (11–12.6 V)**, đợi `1 giây` hiệu chuẩn gyro rồi dựng thẳng xe (`±6°`) để xe tự cân bằng.
2. Kết nối Wi-Fi **`Robot-ESP32`** (mật khẩu **`Robot8266`**) → mở **`http://192.168.4.1`** để lái **Tiến / Lùi / Trái / Phải** hoặc chỉnh PID trực tiếp ngay khi xe đang đứng (lưu RAM; ưng ý thì chép vào `src/config.h` và nạp lại).

---

## 6. Cấu trúc mã nguồn

- `src/config.h` — Chân GPIO, dấu cảm biến/motor, giới hạn và `INITIAL_GAINS`.
- `src/main.c` — Khởi tạo, vòng điều khiển 250 Hz (Core 1), máy trạng thái, Serial CSV `10 Hz` (`115200 baud`).
- `src/board.c/.h` — Driver MPU6050/6500 (I²C + ISR `GPIO 16`), Encoder PCNT 4x, PWM 20 kHz TB6612FNG.
- `src/control.c/.h` — Bộ lọc Kalman 2 trạng thái & thuật toán Parallel PD + Velocity PI.
- `src/web.c`, `src/panel.html`, `src/robot.h` — Wi-Fi AP, HTTP server (`/`, `/status`, `/cmd`) và giao diện web.

---

Phát hành theo giấy phép **GNU GPL v3** (`LICENSE`).
