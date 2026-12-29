# Xe Hai Bánh Tự Cân Bằng ESP32 (Self-Balancing Robot · ESP-IDF / C)

Firmware điều khiển **xe hai bánh tự cân bằng** viết bằng **C thuần trên nền ESP-IDF 5.3.1 (PlatformIO)** cho **ESP32 DevKit V1**. Hệ thống sử dụng **ngắt phần cứng `INT` 250 Hz** từ cảm biến IMU **MPU6050/MPU6500**, **bộ lọc Kalman 2 trạng thái**, thuật toán **Parallel Upright PD + Velocity/Position PI**, và tích hợp sẵn **Web App tiếng Việt** trên ESP32 để theo dõi, lái xe và tinh chỉnh PID trực tiếp không dây qua Wi-Fi.

---

## Mục lục

1. [Tính năng nổi bật](#1-tính-năng-nổi-bật)
2. [Phần cứng & Sơ đồ nối chân (GPIO)](#2-phần-cứng--sơ-đồ-nối-chân-gpio)
3. [Sơ đồ kiến trúc & Thuật toán](#3-sơ-đồ-kiến-trúc--thuật-toán)
   - [3.1. Kiến trúc đa nhân FreeRTOS & Ngắt phần cứng](#31-kiến-trúc-đa-nhân-freertos--ngắt-phần-cứng)
   - [3.2. Lưu đồ máy trạng thái (State Machine)](#32-lưu-đồ-máy-trạng-thái-state-machine)
   - [3.3. Sơ đồ khối bộ điều khiển Parallel PD + Velocity PI](#33-sơ-đồ-khối-bộ-điều-khiển-parallel-pd--velocity-pi)
4. [Những kiến thức quan trọng (Lý thuyết & Thực chiến)](#4-những-kiến-thức-quan-trọng-lý-thuyết--thực-chiến)
5. [Cấu trúc thư mục mã nguồn](#5-cấu-trúc-thư-mục-mã-nguồn)
6. [Hướng dẫn cài đặt, Build & Nạp code](#6-hướng-dẫn-cài-đặt-build--nạp-code)
7. [Hướng dẫn vận hành & Điều khiển qua điện thoại](#7-hướng-dẫn-vận-hành--điều-khiển-qua-điện-thoại)
8. [Bộ thông số chuẩn & Quy trình chỉnh PID](#8-bộ-thông-số-chuẩn--quy-trình-chỉnh-pid)
9. [Chẩn đoán & Xử lý sự cố thường gặp](#9-chẩn-đoán--xử-lý-sự-cố-thường-gặp)
10. [Giấy phép](#10-giấy-phép)

---

## 1. Tính năng nổi bật

- **Đọc IMU đồng bộ bằng ngắt phần cứng (`GPIO 16`, 250 Hz / 4 ms):** Không dùng `delay()` hay polling gây trễ pha; mỗi khi MPU có mẫu mới sẽ kích xung ngắt đánh thức tác vụ điều khiển ngay lập tức.
- **Tách riêng 2 nhân ESP32 (Dual-Core Isolation):** Core 1 dành riêng cho vòng điều khiển thời gian thực (ưu tiên cao); Core 0 chạy Wi-Fi AP, HTTP server và xuất log CSV 10 Hz — Wi-Fi không bao giờ làm giật vòng PID.
- **Bộ lọc Kalman 2 trạng thái thích nghi:** Ước lượng đồng thời góc nghiêng và độ trôi gyro (bias), tự giảm trọng số gia tốc kế khi xe tăng tốc hoặc va chạm (`||a|| ≠ 1g`).
- **Thuật toán Parallel PD + Velocity PI + Chống bão hòa (Anti-windup):** Khóa vị trí gọn tại chỗ (~1 cm), tự học độ lệch trọng tâm nhẹ, phục hồi tốt khi bị đẩy nhẹ bằng tay.
- **Tối ưu cho động cơ DC giảm tốc (GA25-370) & TB6612FNG:** PWM 20 kHz siêu êm (không rít), phanh điện tử **Short Brake** trong vùng chết và **bù ma sát nghỉ tăng dốc mượt** chống rung hộp số.
- **Tự động hiệu chuẩn & Tự bật cân bằng an toàn:** Bật nguồn đợi 1 giây hiệu chuẩn gyro, dựng thẳng xe trong `±6°` là tự bám cân bằng; tự ngắt motor ngay nếu đổ quá `±45°` hoặc mất tín hiệu cảm biến.
- **Web App tiếng Việt tích hợp (`http://192.168.4.1`):** Lái Tiến/Lùi/Trái/Phải, theo dõi góc/gyro/encoder/PWM và **cập nhật PID trực tiếp ngay khi xe đang đứng** (không cần tắt motor).

---

## 2. Phần cứng & Sơ đồ nối chân (GPIO)

### Danh sách linh kiện chính
- **Vi điều khiển:** ESP32 DevKit V1 (30 chân, chip USB-UART CH340/CP2102).
- **Cảm biến IMU:** MPU6050 / MPU6500 (địa chỉ I²C `0x68`, hỗ trợ `WHO_AM_I` gồm `0x68, 0x69, 0x70, 0x71, 0x72, 0x73, 0x98`).
- **Mạch cầu H:** TB6612FNG (kéo `STBY` lên `3.3 V`).
- **Động cơ:** 2× DC giảm tốc có encoder 2 pha **GA25-370** (đọc chế độ 4x quadrature qua ngoại vi phần cứng PCNT).
- **Nguồn:** Pack pin **3S Li-ion 18650 (11.0 – 12.6 V)** cấp trực tiếp cho `VM` của TB6612FNG và qua mạch hạ áp (MP1584EN / LM2596) ra `5 V` nuôi ESP32.

### Bảng nối chân thực tế (`src/config.h`)

| Khối phần cứng | Tín hiệu | Chân GPIO ESP32 | Ghi chú kỹ thuật |
| :--- | :--- | :---: | :--- |
| **IMU (MPU6050/6500)** | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | I²C 200 kHz, bật pull-up nội; `AD0 → GND` (`0x68`) |
| **IMU Ngắt ngoài** | `INT` | `GPIO 16` (`D16 / RX2`) | Cạnh lên (`POSEDGE`), pull-down nội, **250 Hz (4 ms)** |
| **Motor Trái (TB6612)** | `PWMA` / `AIN1` / `AIN2` | `GPIO 25` / `26` / `27` | PWM 20 kHz, 10-bit (`0–1023`), `LEFT_MOTOR_SIGN = -1` |
| **Motor Phải (TB6612)** | `PWMB` / `BIN1` / `BIN2` | `GPIO 23` / `19` / `18` | PWM 20 kHz, 10-bit (`0–1023`), `RIGHT_MOTOR_SIGN = +1` |
| **Encoder Trái (PCNT0)** | `A_left` / `B_left` | `GPIO 34` / `GPIO 35` | Ngõ vào thuần (không có pull-up nội), `LEFT_ENCODER_SIGN = +1` |
| **Encoder Phải (PCNT1)** | `A_right` / `B_right` | `GPIO 36 (VP)` / `39 (VN)` | Ngõ vào thuần (không có pull-up nội), `RIGHT_ENCODER_SIGN = -1` |

> **Lưu ý an toàn trước khi cấp nguồn:**
> 1. **Đo thông mạch công tắc nguồn** trước khi lắp pin — tránh đấu nhầm chân công tắc SPDT làm chập dương pin xuống GND.
> 2. **Kiểm tra mức logic 3.3 V:** Các chân `GPIO 34, 35, 36, 39` chỉ nhận tín hiệu vào và không có trở kéo lên nội; đảm bảo encoder & I²C không đẩy áp `5 V` trực tiếp vào chân ESP32.
> 3. **Khi nạp code qua USB:** Nên tắt công tắc nguồn pin `VM` để tránh cấp ngược áp và tránh bánh xe bất ngờ quay trên bàn.

---

## 3. Sơ đồ kiến trúc & Thuật toán

### 3.1. Kiến trúc đa nhân FreeRTOS & Ngắt phần cứng

```mermaid
flowchart LR
    subgraph HW["Phần cứng cảm biến & chấp hành"]
        MPU["MPU6050 / MPU6500\nSMPLRT=250Hz, DLPF=94Hz"]
        ENC["Encoder 2 pha (4x)\nPCNT0 & PCNT1"]
        DRV["TB6612FNG\nPWM 20kHz + Short Brake"]
    end

    subgraph C1["ESP32 Core 1 — Thời gian thực (Priority 10)"]
        ISR["GPIO 16 ISR (IRAM_ATTR)\nvTaskNotifyGiveFromISR()"]
        READ["Đọc I2C 14 byte + PCNT\nTính dt thực tế (~4 ms)"]
        KAL["Bộ lọc Kalman 2 trạng thái\n(pitch, gyro bias)"]
        FSM["Máy trạng thái & Bảo vệ\n(CAL / ARM / FAULT ±45°)"]
        PID["Parallel PD + Velocity PI\n+ Yaw giữ thẳng"]
        OUT["Dead-zone + Bù ma sát mượt\n+ Xuất PWM LEDC"]
    end

    subgraph C0["ESP32 Core 0 — Giao tiếp & Giám sát"]
        WIFI["Wi-Fi AP: Robot-ESP32\nHTTP Server 192.168.4.1"]
        SER["Serial CSV Logger\n10 Hz @ 115200 baud"]
    end

    LOCK[("Shared State & Inbox\nportMUX Critical Section")]

    MPU -- "Xung INT 250 Hz" --> ISR
    ISR -- "Đánh thức tức thì" --> READ
    MPU -- "I2C 200 kHz" --> READ
    ENC --> READ
    READ --> KAL --> FSM --> PID --> OUT --> DRV
    FSM <--> LOCK
    WIFI <--> LOCK
    LOCK --> SER
```

### 3.2. Lưu đồ máy trạng thái (State Machine)

```mermaid
stateDiagram-v2
    [*] --> WAIT_CAL : Bật nguồn (motors_coast)
    WAIT_CAL --> CALIBRATING : Tự động (AUTO_BALANCE_ONLY=1)\nhoặc bấm "Hiệu chuẩn"
    CALIBRATING --> READY : Đủ 250 mẫu yên (max_gyro ≤ 15°/s)\nLưu zero_g & zero_a
    CALIBRATING --> CALIBRATING : Xe rung mạnh (reset bộ đếm)
    READY --> BALANCING : Giữ thẳng |pitch| ≤ 6°, |rate| < 15°/s\ntrong 0.24s (60 ticks) hoặc bấm "Bật cân bằng"
    BALANCING --> BALANCING : Cập nhật PID sống qua Wi-Fi\n(không ngắt motor)
    BALANCING --> READY : Bấm "Dừng motor" (STOP)
    BALANCING --> FAULT : |pitch| > 45° (Ngã)\nhoặc mất ngắt INT / lỗi I2C
    FAULT --> READY : Tự hồi phục khi dựng thẳng\n(nếu cảm biến OK & chưa STOP)
    FAULT --> CALIBRATING : Bấm "Hiệu chuẩn" lại
```

### 3.3. Sơ đồ khối bộ điều khiển Parallel PD + Velocity PI

Thay vì dùng vòng nối tiếp (Cascade) 3 tầng dễ bị trễ pha trên động cơ DC có độ rơ hộp số, firmware sử dụng **kiến trúc cộng song song (Parallel Upright PD + Velocity/Position PI)** chạy đồng bộ tại **250 Hz**:

```mermaid
flowchart TD
    IMU["Kalman Filter\npitch (θ), rate (θ̇)"] --> LP_G["Lọc thông thấp Gyro\nτ = 14 ms"]
    IMU --> ERR_A["Sai số góc\ne_θ = θ - trim"]
    ERR_A --> KP["Kp · e_θ"]
    LP_G --> KD["Kd · θ̇_filt"]
    KP --> SUM_A((" + "))
    KD --> SUM_A
    SUM_A --> U_ANG["u_angle\n(Vòng giữ thẳng đứng)"]

    ENC["Encoder trung bình\npos = (L + R) / 2"] --> DIFF_V["Tính tốc độ & Lọc\nτ = 30 ms -> speed (v)"]
    CMD["Lệnh lái Wi-Fi\nTiến/Lùi -> speed_ref"] --> ERR_V["Sai số tốc độ\ne_v = v - speed_ref"]
    DIFF_V --> ERR_V
    ERR_V --> KV["Phanh tốc độ\nKv · e_v  (Kv = 0.05·sp)"]
    ERR_V --> INT_V["Tích phân vị trí (speed_i)\nAnti-windup ≤ 0.14 PWM\nChỉ tích khi |θ|<12° & |v|<900"]
    INT_V --> KPOS["Khóa vị trí & bù lệch CG\nKpos · pos · speed_i\n(Kpos = 0.05·si)"]
    KV --> SUM_V((" + "))
    KPOS --> SUM_V
    SUM_V --> CLAMP_V["Giới hạn ±0.45"] --> U_VEL["u_vel\n(Vòng phanh & giữ chỗ)"]

    U_ANG --> SUM_ALL((" + "))
    U_VEL --> SUM_ALL
    SUM_ALL --> BASE["base = clamp(u_angle + u_vel, ±0.85)"]

    YAW["Vi sai giữ hướng (L - R)\nhoặc lệnh Trái / Phải"] --> TURN["turn (ưu tiên PWM cân bằng)"]
    BASE --> MIX["Trộn 2 bánh\nL = base + turn\nR = base - turn"]
    TURN --> MIX
    MIX --> MOTOR["Dead-zone (0.008)\n+ Short Brake\n+ Bù ma sát mượt (0.016)"]
```

---

## 4. Những kiến thức quan trọng (Lý thuyết & Thực chiến)

Phần này tổng hợp các kiến thức cốt lõi đã được kiểm chứng thực tế trên xe — rất hữu ích khi viết báo cáo và trả lời câu hỏi bảo vệ đồ án.

### 4.1. Nguyên lý con lắc ngược (Inverted Pendulum)
- Xe tự cân bằng là một **hệ phi tuyến, không ổn định hở** (tương tự việc giữ một cây gậy đứng thẳng trên lòng bàn tay).
- **Quy tắc sống còn về chiều motor:** Khi thân xe nghiêng về phía trước, **hai bánh xe phải chạy về phía trước nhanh hơn tốc độ đổ** để đưa trục bánh quay lại nằm dưới trọng tâm, đẩy thân xe dựng ngược lên. Nếu chỉ cần sai dấu 1 bánh hoặc sai dấu góc IMU, hệ thống sẽ trở thành hồi tiếp dương và lao đổ ngay lập tức.

### 4.2. Vì sao đọc MPU bằng ngắt phần cứng `INT` (250 Hz) tốt hơn đọc chu kỳ (Polling)?
- **Polling bằng `vTaskDelay`:** Đồng hồ ESP32 và đồng hồ nội của MPU6050 không đồng bộ → sinh hiện tượng trễ pha ngẫu nhiên (jitter), đôi lúc đọc trùng mẫu cũ hoặc bỏ sót mẫu mới.
- **Ngắt ngoài `INT` (`GPIO 16`):** Cấu hình `SMPLRT_DIV = 3` (trên xung nội 1 kHz khi bật DLPF `0x1A = 2` ~94 Hz) cho tần số lấy mẫu chính xác **250 Hz (4 ms)**. Ngay khi ADC của MPU chuyển đổi xong, chân `INT` phát xung `50 µs` gọi `mpu_isr` (nằm trong `IRAM_ATTR`) gửi `vTaskNotifyGiveFromISR` đánh thức `control_task`. Độ trễ đọc cảm biến giảm xuống dưới **< 0.5 ms**, `dt` cực đều, giúp khâu vi phân `Kd` sạch nhiễu và xe phản xạ nhanh hơn hẳn.

### 4.3. Bộ lọc Kalman 2 trạng thái thích nghi (`filter_step`)
- **Gia tốc kế (Accelerometer):** Đúng về trung bình dài hạn nhưng rất nhiễu khi motor chạy rung hoặc xe tăng tốc ngang.
- **Con quay hồi chuyển (Gyroscope):** Rất mượt và phản xạ tức thời nhưng tích phân lâu ngày bị trôi điểm 0 (**gyro bias**).
- **Kalman 2 trạng thái** kết hợp cả hai với vector trạng thái $[\theta,\; b]^T$ (góc và bias):
  - Dự đoán góc từ gyro: $\hat{\theta}_k^- = \hat{\theta}_{k-1} + \Delta t \cdot (\dot{\theta}_{\text{raw}} - \hat{b}_{k-1})$.
  - **Cơ chế thích nghi theo độ lớn gia tốc (`norm_g`):**
    $$R = 0.03 \cdot \min\left(40,\; 1 + 250 \cdot (\|\vec{a}\| - 1)^2\right)$$
    Khi xe đứng yên ($\|\vec{a}\| \approx 1g$), $R$ nhỏ để gia tốc kế kéo góc về chuẩn; khi xe giật mạnh hoặc tăng tốc ($\|\vec{a}\| \neq 1g$), $R$ tăng gấp tới 40 lần để bộ lọc tạm thời tin vào gyro, không bị nhiễu gia tốc đánh lừa làm xe lao đi.

### 4.4. Công thức toán học của bộ điều khiển (`control_step`)
1. **Vòng giữ thẳng đứng (Upright PD):**
   $$u_{\text{angle}} = K_p \cdot (\theta - \text{trim}) + K_d \cdot \dot{\theta}_{\text{filt}}$$
   Trong đó $\dot{\theta}_{\text{filt}}$ là tốc độ góc qua lọc thông thấp bậc 1 hằng số thời gian $\tau_g = 14\text{ ms}$ giúp chặn rung động tần số cao (`15–30 Hz`) từ hộp số bánh răng phản hồi ngược vào motor. (`Ki` góc đặt `= 0` để tránh trễ pha gây lắc).
2. **Vòng phanh tốc độ & khóa vị trí (Parallel Velocity PI):**
   $$u_{\text{vel}} = K_v \cdot (v - v_{\text{ref}}) + K_{\text{pos}} \cdot \text{pos\_scale} \cdot \int (v - v_{\text{ref}})\,dt$$
   Với $K_v = 0.05 \cdot s_p$, $K_{\text{pos}} = 0.05 \cdot s_i$. Chú ý rằng khi đang giữ chỗ ($v_{\text{ref}} = 0$), tích phân của tốc độ $\int v\,dt$ **chính là quãng đường dịch chuyển** tính từ điểm gốc, đồng thời tự động tích lũy một góc nghiêng nhỏ để bù sai lệch trọng tâm!
3. **Tổng hợp lệnh PWM & Ưu tiên cân bằng khi rẽ:**
   $$\text{base} = \text{clamp}(u_{\text{angle}} + u_{\text{vel}},\; \pm 0.85)$$
   $$\text{turn} = \text{clamp}(\text{steer},\; \pm(0.85 - |\text{base}|))$$
   $$\text{PWM}_L = \text{base} + \text{turn}, \qquad \text{PWM}_R = \text{base} - \text{turn}$$
   Khi xe sắp chạm giới hạn lực đỡ (`|base|` lớn), phần rẽ `turn` tự động thu hẹp để ưu tiên tuyệt đối cho việc giữ xe không bị đổ.

### 4.5. Sức phản điện động (Back-EMF) & Ảnh hưởng của điện áp pin
Đây là điểm rất hay gặp khi làm xe thực tế:
- Động cơ DC **GA25-370** khi quay với tốc độ $v$ (xung/s) sẽ sinh sức phản điện động $E_b = K_{\text{emf}} \cdot v$ (đo thực tế trên xe này: $K_{\text{emf}} \approx 0.0027\text{ V/cps}$).
- Lực hãm thực sự của bánh xe tỉ lệ với $(K_v \cdot V_{\text{pin}} - K_{\text{emf}}) \cdot v$.
- Do đó, để vòng tốc độ **thực sự phanh được bánh** chứ không bị trôi theo quán tính, hệ số `sp` bắt buộc phải lớn hơn ngưỡng back-EMF:
  - Pin **12 V**: ngưỡng $s_{p,\min} \approx \frac{0.0027}{12 \times 0.05} \approx 0.0045$ → chọn `sp = 0.0090` cho lực phanh chắc chắn.
  - **Tỉ lệ theo điện áp pin:** Cùng một giá trị PWM, mô-men động cơ tỉ lệ thuận với điện áp pin $V_{\text{pin}}$. Nếu bộ số êm ở `7 V` mà sạc pin lên `12 V`, độ lợi thực tế tăng $\frac{12}{7} \approx 1.7\times$ dễ gây giật/quay tít bánh → cần hạ nhóm $(K_p, K_d, s_p)$ tỉ lệ nghịch với điện áp pin.

### 4.6. Chống bão hòa tích phân (Anti-windup)
- Nếu xe bị vấp hoặc bị giữ tay khiến bánh quay nhanh, khâu tích phân `speed_i` không được giới hạn sẽ tích lũy cực lớn (windup), khiến xe nghiêng hẳn một góc `6–9°` và phóng đi sau khi nhả tay.
- Firmware giải quyết bằng 2 lớp bảo vệ trong `src/control.c`:
  1. **Giới hạn biên độ tích phân:** Khống chế phần đóng góp của `speed_i` tối đa ở **`±0.14` PWM**.
  2. **Điều kiện tích phân có cổng (Conditional Integration):** Chỉ tích lũy `speed_i` khi đầu ra chưa bão hòa (`!saturated`), góc thân còn nhỏ (`|pitch| < 12°`) và tốc độ bánh chưa quá lớn (`|speed| < 900 cps`).

### 4.7. Vùng chết (Dead-zone), Short Brake, Độ rơ hộp số & Bù ma sát mượt
- **Short Brake của TB6612FNG (`IN1 = 1, IN2 = 1`):** Khi `|effort| ≤ DEAD_ZONE` (`0.008`), cầu H nối tắt 2 đầu cuộn dây motor để tạo phanh từ giữ bánh không lăn tự do (khác với Coast `IN1 = 0, IN2 = 0` dùng lúc dừng khẩn cấp/ngã).
- **Bù ma sát nghỉ tăng dốc mượt (`src/board.c`):** Motor DC hộp số có ma sát tĩnh (~3–4% PWM) và khe rơ bánh răng. Nếu cộng một bước nhảy cứng (step) ngay khi vượt `DEAD_ZONE`, xe sẽ rung/rè liên tục. Firmware dùng hàm tăng dốc tuyến tính:
  $$\text{mag}' = \text{mag} + F_{\text{fric}} \cdot \min\left(1,\; \frac{\text{mag} - \text{DEAD\_ZONE}}{0.045}\right)$$
  Với `LEFT_FRICTION = RIGHT_FRICTION = 0.016` và độ dốc `0.045`, xe vượt qua vùng chết nhanh mà vẫn êm, không bị tự kích dao động trong khe rơ hộp số.

### 4.8. Trọng tâm cơ khí (`MPU_PITCH_OFFSET` và `trim`)
- Để xe đứng yên không trôi, **trọng tâm tổng của xe bắt buộc phải nằm thẳng đứng phía trên trục 2 bánh**.
- `MPU_PITCH_OFFSET` (`-8.45°`) bù độ nghiêng vật lý lúc gắn module MPU lên mạch; `trim` (`+0.88°`) là góc tinh chỉnh nhỏ quanh điểm cân bằng.
- Nếu pin hoặc linh kiện nặng đặt hơi lệch về một phía, xe sẽ tự nghiêng nhẹ `1–3°` về phía nhẹ hơn để đưa trọng tâm vào đúng trục bánh rồi đứng im — muốn mặt mạch nằm phẳng ngang tuyệt đối, hãy cân chỉnh vị trí khối pin gần chính giữa trục bánh.

---

## 5. Cấu trúc thư mục mã nguồn

```text
.
├── platformio.ini              # Cấu hình PlatformIO (espressif32@6.9.0, ESP-IDF 5.3.1, COM8)
├── CMakeLists.txt              # CMake gốc của dự án ESP-IDF
├── sdkconfig.defaults          # Cấu hình FreeRTOS tick = 1000 Hz (1 ms)
├── src/
│   ├── config.h                # Toàn bộ chân GPIO, dấu cảm biến/motor, giới hạn & INITIAL_GAINS
│   ├── main.c                  # Khởi tạo hệ thống, control_task (Core 1), máy trạng thái, Serial CSV 10 Hz
│   ├── board.h / board.c       # Driver I2C MPU6050/6500, ISR GPIO 16, PCNT 4x encoder, LEDC PWM 20 kHz
│   ├── control.h / control.c   # Bộ lọc Kalman 2 trạng thái & thuật toán Parallel PD + Velocity PI
│   ├── robot.h                 # Kiểu dữ liệu Status, State, Action và giao tiếp an toàn đa luồng
│   ├── web.c                   # Wi-Fi AP (Robot-ESP32) & HTTP Server (/ , /status , /cmd)
│   └── panel.html              # Giao diện điều khiển tiếng Việt (nhúng vào binary khi build)
├── firmware/                   # File .bin đã biên dịch sẵn (bootloader, partitions, firmware)
├── test_host/
│   └── control_test.c          # Unit test chạy trên PC (GCC) kiểm chứng Kalman & dấu PID
├── GHI_CHU_THONG_SO_CHOT.txt   # Ghi chú nhanh bộ thông số đã chốt thực tế
└── LICENSE                     # Giấy phép GNU GPL v3
```

---

## 6. Hướng dẫn cài đặt, Build & Nạp code

### Cách 1: Dùng VS Code + PlatformIO IDE (Khuyên dùng)
1. Cài **Visual Studio Code** và extension **PlatformIO IDE**.
2. Clone repo và mở thư mục dự án bằng **File → Open Folder**:
   ```bash
   git clone https://github.com/Vanhnttt/PID_xe-can-bang.git
   ```
3. Kiểm tra cổng COM của ESP32 trong **Device Manager** (mặc định trong `platformio.ini` là `COM8`; sửa lại nếu máy bạn là cổng khác).
4. Cắm cáp USB (tắt công tắc pin motor), bấm **Build (✓)** rồi **Upload (→)** trên thanh công cụ dưới cùng của VS Code.
5. Có thể bấm **Serial Monitor** (`115200 baud`) để xem log trạng thái và dữ liệu CSV 10 Hz.

### Cách 2: Dùng PlatformIO CLI (dòng lệnh)
```bash
# Biên dịch firmware
pio run -e esp32dev

# Nạp xuống ESP32 (thay COM8 bằng cổng thật của bạn)
pio run -e esp32dev -t upload --upload-port COM8

# Xem log Serial 115200 baud
pio device monitor -b 115200 -p COM8
```

### Cách 3: Nạp nhanh bằng `esptool.py` từ file `.bin` build sẵn
```bash
esptool.py --chip esp32 --port COM8 --baud 460800 write_flash ^
  --flash_mode dio --flash_freq 40m --flash_size 4MB ^
  0x1000 firmware/bootloader.bin ^
  0x8000 firmware/partitions.bin ^
  0x10000 firmware/firmware.bin
```

---

## 7. Hướng dẫn vận hành & Điều khiển qua điện thoại

### Quy trình chạy xe hằng ngày (chế độ `AUTO_BALANCE_ONLY = 1`)
1. Đặt xe trên mặt phẳng, **bật công tắc nguồn pin (11–12.6 V)**.
2. Đợi khoảng **1 giây** để ESP32 tự hiệu chuẩn gyro (`CALIBRATING → READY`, giữ xe không rung lắc mạnh).
3. Dựng xe thẳng đứng trong khoảng **`±6°`** khoảng `0.25 giây` → motor tự bám nhẹ nhàng và cân bằng.
4. Thả hẳn tay ra — xe tự giữ thăng bằng và khóa vị trí tại chỗ. Nếu xe bị ngã quá `±45°`, motor tự ngắt an toàn; dựng thẳng lại là xe tự cân bằng tiếp.

### Điều khiển & Giám sát qua Web App
1. Kết nối điện thoại/laptop vào Wi-Fi:
   - **SSID:** `Robot-ESP32`
   - **Mật khẩu:** `Robot8266`
   *(Chọn "Giữ kết nối" nếu điện thoại báo không có Internet).*
2. Mở trình duyệt truy cập **`http://192.168.4.1`**.
3. Các chức năng trên giao diện:
   - **Thông số thời gian thực:** Trạng thái, góc nghiêng (`°`), tốc độ góc (`°/s`), xung encoder trái/phải, tốc độ (`xung/s`), PWM 2 bánh.
   - **Nút lái:** Giữ **Tiến / Lùi / Trái / Phải** để di chuyển; thả tay ra xe tự phanh và khóa vị trí (có cơ chế timeout `350 ms` chống mất sóng).
   - **Chỉnh PID trực tiếp:** Có thể sửa 7 tham số PID và bấm **Áp dụng** ngay lúc xe đang cân bằng (lưu trong RAM để thử nhanh; khi ưng ý hãy chép vào `INITIAL_GAINS` trong `src/config.h` và nạp lại).
   - **Dừng motor:** Ngắt toàn bộ lực motor (nhớ đỡ thân xe trước khi bấm).

### HTTP API tích hợp (phục vụ tự động hóa / thu thập log vẽ đồ thị)
- `GET http://192.168.4.1/status` → Trả về JSON trạng thái đầy đủ (`state, pitch, rate, l, r, ref, speed, pwm, g[7]`).
- `POST http://192.168.4.1/cmd?op=...` *(bắt buộc kèm header `X-Robot-Control: 1`)*:
  - `op=stop` | `op=cal` | `op=arm` | `op=full` | `op=angle` | `op=default`
  - `op=gains&kp=0.035&ki=0&kd=0.0015&pos=1&sp=0.009&si=0.0015&trim=0.88`
  - `op=drive&d=f|b|l|r|h&epoch=<epoch>&seq=<seq>`

### Log dữ liệu CSV qua Serial (`115200 baud`, `10 Hz`)
```csv
ms,state,pitch_deg,gyro_dps,ref_deg,speed_cps,target_cps,left,right,pwmL,pwmR
```
*(Mã `state`: `0 = WAIT_CAL`, `1 = CALIBRATING`, `2 = READY`, `3 = BALANCING`, `4 = FAULT`)*

---

## 8. Bộ thông số chuẩn & Quy trình chỉnh PID

### Bộ thông số đã chốt thực tế trên xe (Pin 3S đầy ~12.1 V)
Khai báo tại `src/config.h`:
```c
#define MPU_PITCH_OFFSET (-8.45f)
#define DEAD_ZONE        0.008f
#define LEFT_FRICTION    0.016f
#define RIGHT_FRICTION   0.016f
#define INITIAL_GAINS    {0.035f, 0.0f, 0.0015f, 1.0f, 0.0090f, 0.0015f, 0.88f}
```

| Thứ tự | Tham số | Giá trị chốt (12 V) | Vai trò & Tác dụng khi tăng/giảm |
| :---: | :--- | :---: | :--- |
| 1 | `Kp` góc | `0.035` | Lực dựng thẳng theo độ nghiêng. Quá thấp → xe đổ mềm; quá cao → rung giật nhanh. |
| 2 | `Ki` góc | `0.0` | Luôn để `0` vì khâu `si` ở vòng tốc độ đã tự bù lệch góc hiệu quả hơn mà không gây lắc. |
| 3 | `Kd` góc | `0.0015` | Lực giảm chấn theo tốc độ nghiêng (`gyro`). Giúp dập lắc thân; quá cao → rè/rung tần số cao. |
| 4 | `pos` (Kp vị trí) | `1.0` | Hệ số nhân độ cứng giữ chỗ khi thả nút lái (`1.0` là chuẩn). |
| 5 | `sp` (Kp tốc độ) | `0.0090` | Lực phanh bánh theo tốc độ (`Kv = 0.05·sp`). Phải lớn hơn ngưỡng back-EMF để hãm bánh. |
| 6 | `si` (Ki tốc độ) | `0.0015` | Lực kéo xe về đúng vị trí cũ và tự bù lệch trọng tâm. Tăng → khóa gọn hơn; quá cao → lăn qua lại chậm. |
| 7 | `trim` (độ) | `+0.88°` | Góc tinh chỉnh điểm đứng thẳng quanh `MPU_PITCH_OFFSET`. |

### Thứ tự kiểm tra khi lắp sang xe mới
1. **Kiểm tra chiều IMU (chưa cấp nguồn motor):** Nghiêng xe về trước → `pitch` tăng và `rate` dương. Sai trục thì đổi `IMU_AXIS_Y`; ngược dấu thì đổi `IMU_SIGN`.
2. **Kiểm tra chiều Encoder (chưa cấp nguồn motor):** Đẩy xe tiến tới → cả `l` và `r` đều phải tăng dương. Ngược bánh nào thì đổi `LEFT_ENCODER_SIGN` / `RIGHT_ENCODER_SIGN`.
3. **Kiểm tra chiều đỡ thân (kê bánh lên khỏi sàn):** Bật chế độ **Chỉ cân bằng góc** → nghiêng xe về trước, **cả hai bánh phải quay về trước**. Ngược bánh nào đổi `LEFT_MOTOR_SIGN` / `RIGHT_MOTOR_SIGN`.
4. **Tinh chỉnh PID:** Chỉnh `Kp` và `Kd` ở chế độ chỉ cân bằng góc trước cho xe đứng êm → bật chế độ đầy đủ và tăng dần `sp` (phanh không trôi) rồi tới `si` (khóa gọn 1–2 cm) → chỉnh `trim` để vừa thả tay là đứng yên ngay.

---

## 9. Chẩn đoán & Xử lý sự cố thường gặp

| Hiện tượng | Nguyên nhân phổ biến | Cách khắc phục |
| :--- | :--- | :--- |
| Báo lỗi `Mat xung ngat INT GPIO 16` | Đứt/lỏng dây nối chân `INT` của MPU với `D16` (`GPIO 16`), hoặc MPU chưa cấp nguồn | Kiểm tra lại dây `INT → GPIO 16`, dây `SDA/SCL (21/22)`, reset nguồn. |
| Xe vừa bật đã lao đổ 1 chiều | Ngược dấu motor, ngược dấu IMU, hoặc lệch `MPU_PITCH_OFFSET` quá lớn | Kiểm tra lại mục 8 (chiều IMU, encoder, motor) trước khi thả xuống sàn. |
| Xe đứng được nhưng cứ trôi dài rồi mới quay lại | `sp` nhỏ hơn back-EMF hoặc `si` quá nhỏ, hoặc lệch `trim` | Tăng dần `sp` (`0.008–0.010`), tăng `si` (`0.0012–0.0018`), chỉnh lại `trim`. |
| Xe đứng tại chỗ nhưng rung lắc/rè nhanh | Pin vừa sạc đầy áp cao hơn lúc tune, `Kp`/`Kd` hoặc `FRICTION` hơi gắt | Giảm nhẹ `Kp` (`-0.003`) & `Kd` (`-0.0002`), giữ `DEAD_ZONE = 0.008`, `FRICTION ≤ 0.016`. |
| Xe đứng yên nhưng thân hơi nghiêng `1–3°` | Phân bố khối lượng (pin/mạch hạ áp) hơi lệch khỏi tâm trục bánh | Dịch khối pin về phía nhẹ hơn ~1 cm cho trọng tâm rơi đúng trục bánh. |
| Đang chạy bị reset ESP32 về mặc định | Sụt áp nguồn 5 V khi motor đổi chiều đột ngột cùng lúc Wi-Fi phát sóng | Lắp thêm tụ lọc lớn (`470–1000 µF`) gần nguồn motor và gần chân `5V/GND` ESP32; kiểm tra pin không quá yếu. |

---

## 10. Giấy phép

Dự án phát hành theo giấy phép **GNU General Public License v3.0 (GPL-3.0-only)** — xem chi tiết trong file [`LICENSE`](LICENSE).
Một số ý tưởng ban đầu tham khảo từ dự án nguồn mở `SLYPD/Self-Balancing-Robot-based-on-Qlearning`, đã được viết lại hoàn toàn bằng C thuần trên **ESP-IDF 5.3.1** với ngắt phần cứng `INT` 250 Hz, kiến trúc điều khiển song song và giao diện Web tiếng Việt.
