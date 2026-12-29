# Xe Hai Bánh Tự Cân Bằng ESP32 (ESP-IDF / C)

Firmware điều khiển xe hai bánh tự cân bằng viết bằng **C thuần trên ESP-IDF 5.3.1** cho **ESP32 DevKit V1**: đọc cảm biến **MPU6050/MPU6500 bằng ngắt phần cứng `INT` 250 Hz**, lọc **Kalman 2 trạng thái**, điều khiển song song **Upright PD + Velocity PI**.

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

> **Nguồn:** Pin 3S Li-ion **11–12.6 V** cấp cho `VM` của TB6612FNG (`STBY → 3.3 V`) và qua mạch hạ áp `5 V` nuôi ESP32.

---

## 2. Sơ đồ thuật toán

```mermaid
flowchart TD
    A(["Bật nguồn ESP32"]) --> B["1. Hiệu chuẩn Gyro (1 giây)\nĐo độ trôi điểm 0 khi xe đứng yên"]
    B --> C["2. Dựng thẳng xe trong ±6°\nTự động bật chế độ cân bằng"]
    C --> D["3. Chờ xung ngắt INT (GPIO 16)\nĐúng chu kỳ 4 ms (250 Hz)"]
    D --> E["4. Đọc dữ liệu cảm biến\n• MPU6050/6500: Gia tốc + Tốc độ góc\n• Encoder 2 bánh: Vị trí & Tốc độ quay"]
    E --> F["5. Lọc Kalman 2 trạng thái\nKết hợp Accel + Gyro cho góc nghiêng mượt"]
    F --> G{"Xe có bị ngã\n(|góc| > 45°)?"}
    G -- "Có" --> H["Ngắt motor an toàn\nChờ dựng thẳng lại"]
    H --> C
    G -- "Không" --> I["6. Tính lực điều khiển song song\n• Vòng góc (PD): Dựng thẳng thân xe\n• Vòng tốc độ (PI): Phanh bánh & giữ đứng yên 1 chỗ"]
    I --> J["7. Điều khiển 2 motor (TB6612FNG)\n• Sai số rất nhỏ: Phanh từ (Short Brake)\n• Lớn hơn vùng chết: Bù ma sát mượt + xuất PWM"]
    J --> D
```

---

## 3. Kiến thức cốt lõi

- **Ngắt ngoài `INT` 250 Hz (Core 1):** Cảm biến tự phát xung mỗi `4 ms` đánh thức vòng điều khiển trên **Core 1** (tách riêng khỏi Wi-Fi trên **Core 0**) → loại bỏ trễ pha ngẫu nhiên, `dt` đều, `Kd` sạch nhiễu.
- **Lọc Kalman 2 trạng thái thích nghi:** Kết hợp góc tĩnh từ gia tốc kế và tốc độ góc từ gyro (tự khử độ trôi bias). Khi xe tăng tốc hoặc va chạm ($\|\vec{a}\| \neq 1g$), bộ lọc tự giảm trọng số gia tốc kế (tối đa $40\times$) để không bị nhiễu gia tốc đánh lừa.
- **Điều khiển song song (Parallel PD + Velocity PI):**
  - **Vòng góc (PD):** $u_{\text{angle}} = K_p(\theta - \text{trim}) + K_d \dot{\theta}_{\text{filt}}$ — giữ thân xe thẳng đứng (lọc gyro `14 ms` để chặn rung hộp số; `Ki` góc `= 0`).
  - **Vòng tốc độ & vị trí (PI):** $u_{\text{vel}} = 0.05\,s_p(v - v_{\text{ref}}) + 0.05\,s_i \int (v - v_{\text{ref}})\,dt$ — phanh tốc độ bánh, kéo xe về đúng chỗ cũ và tự bù lệch trọng tâm nhẹ.
- **Chống bão hòa tích phân (Anti-windup):** Giới hạn thành phần tích phân `speed_i` tối đa `±0.14` PWM và chỉ tích khi $|\theta| < 12^\circ$, $|v| < 900\text{ cps}$ để xe không bị nghiêng sâu rồi lao đi sau khi va chạm.
- **Sức phản điện động (Back-EMF) & Điện áp pin:** Motor GA25-370 có $K_{\text{emf}} \approx 0.0027\text{ V/cps}$; hệ số phanh `sp` phải vượt ngưỡng back-EMF (`> 0.0045` ở `12 V`) mới hãm được bánh. Khi pin đổi áp nhiều (ví dụ `7 V` → `12 V`), lực motor tăng tỉ lệ thuận nên cần chỉnh `Kp, Kd, sp` tỉ lệ nghịch theo điện áp.
- **Short Brake & Bù ma sát mượt:** Khi `|effort| ≤ 0.008`, TB6612 đóng phanh từ (`IN1 = IN2 = 1`). Khi vượt vùng chết, cộng bù ma sát tăng dốc tuyến tính (`0.016` trên dải `0.045`) để vượt ma sát tĩnh hộp số mà không gây rung rè.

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
| `Kd` góc | `0.0015` | Giảm chấn tốc độ nghiêng. Quá cao → rè bánh. |
| `pos` | `1.0` | Độ cứng giữ vị trí khi đứng yên. |
| `sp` (Kp tốc độ) | `0.0090` | Lực phanh bánh (vượt back-EMF để không trôi). |
| `si` (Ki tốc độ) | `0.0015` | Khóa gọn vị trí (~1 cm) & tự bù lệch trọng tâm. |
| `trim` | `+0.88°` | Tinh chỉnh góc đứng thẳng quanh `MPU_PITCH_OFFSET`. |

---

## 5. Cấu trúc mã nguồn

- `src/config.h` — Chân GPIO, dấu cảm biến/motor, giới hạn và `INITIAL_GAINS`.
- `src/main.c` — Vòng điều khiển 250 Hz (Core 1), máy trạng thái và xuất log Serial CSV `10 Hz`.
- `src/board.c/.h` — Driver MPU6050/6500 (I²C + ngắt `GPIO 16`), Encoder PCNT 4x, PWM 20 kHz TB6612FNG.
- `src/control.c/.h` — Bộ lọc Kalman 2 trạng thái & thuật toán Parallel PD + Velocity PI.
- `src/web.c`, `src/panel.html`, `src/robot.h` — Máy chủ Wi-Fi nội bộ và giao diện giám sát/tinh chỉnh thông số.

---

Giấy phép: **GNU GPL v3** (`LICENSE`).
