# Cánh tay robot STM32F411 điều khiển XY qua UART trên Windows và Ubuntu

Nhánh `feature/uart-xy-windows-ubuntu` dùng pySerial trên Windows và Ubuntu. Bản chỉ dùng thư viện chuẩn trên Ubuntu vẫn ở nhánh `feature/uart-xy-ubuntu`. Nhập hai tọa độ trên terminal. Laptop gửi một điểm đích qua USB–UART, STM32F411CEU6 tính góc J2, J3, J5 và điều khiển ba servo. Không cần ESP32, BLE, trình duyệt hay ROS 2. Bản điều khiển bằng điện thoại vẫn ở nhánh `Bach`.

- [Chương trình Python 3](laptop/robot_xy.py) dùng [pySerial](laptop/requirements.txt) trên cả hai hệ điều hành.
- [Firmware F411](RobotArm_6DOF/Core/Src/main.c) nhận và trả lời qua USART2 bằng ngắt.
- [Mô hình động học phẳng](RobotArm_6DOF/Core/Inc/xy_kinematics.h) chứa chiều dài khâu và giới hạn khi chạy XY.

## 1. Nối dây và nạp firmware

Dùng USB–UART TTL mức logic **3,3 V** như CP2102, CH340 hoặc FT232 được cấu hình đúng mức điện áp. Cổng USB cấp nguồn trên bo không tự chuyển thành USART2. Nếu dùng ST-LINK, cần bản có Virtual COM Port và nối VCP tới đúng hai chân.

| Bộ USB–UART | STM32F411 | Ý nghĩa |
| --- | --- | --- |
| TXD | PA3 / USART2_RX | Laptop gửi lệnh |
| RXD | PA2 / USART2_TX | STM32 trả trạng thái |
| GND | GND | Mass chung |

Giữ riêng nguồn động lực cho 3 MG996R và 3 MG90S, nối chung mass với bo. Không cấp nguồn servo từ bộ USB–UART. Nếu bo đã có nguồn, chỉ nối ba dây trên. Đỡ cơ cấu và ngắt nguồn servo khi nạp và kiểm tra lần đầu.

Mở [RobotArm_6DOF.uvprojx](RobotArm_6DOF/MDK-ARM/RobotArm_6DOF.uvprojx) trong Keil, chọn **Rebuild all target files** rồi nạp qua SWD. Các tệp HEX/AXF cũ trong thư mục MDK-ARM có từ nhánh gốc. Chỉ nạp kết quả vừa build. Project `RobotArm/` là bản F103 trước đây.

## 2. Chạy chương trình trên laptop

Mở terminal tại thư mục gốc của repo. Cài pySerial một lần cho môi trường Python đang dùng. Chạy `--list` để tìm CP2102 và thay tên cổng ví dụ bằng cổng thực tế. Đóng Serial Monitor trước khi kết nối. Nếu bo đã có firmware XY1 của nhánh này, bạn có thể dùng ngay mà không cần nạp lại.

### Windows (PowerShell hoặc CMD)

```powershell
py -m pip install -r laptop/requirements.txt
py laptop/robot_xy.py --list
py laptop/robot_xy.py --port COM3
```

Nếu máy có Python 3 nhưng thiếu lệnh `py`, thay `py` bằng `python` trong cả ba dòng. Nếu chưa thấy cổng, kiểm tra **Device Manager → Ports (COM & LPT)** và cài [driver CP210x VCP của Silicon Labs](https://www.silabs.com/developer-tools/usb-to-uart-bridge-vcp-drivers) khi cần.

### Ubuntu

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r laptop/requirements.txt
python3 laptop/robot_xy.py --list
python3 laptop/robot_xy.py --port /dev/ttyUSB0
```

Chương trình cũng nhận `/dev/ttyACM0` hoặc đường dẫn ổn định trong `/dev/serial/by-id/`. Nếu báo thiếu quyền, kiểm tra `ls -l /dev/ttyUSB0`. Khi thiết bị thuộc nhóm dialout, chạy `sudo usermod -aG dialout "$USER"` rồi đăng xuất và đăng nhập lại. Khi mở terminal mới, chạy lại `source .venv/bin/activate`.

### Nhập tọa độ trên cả hai hệ điều hành

Python kiểm tra `PING` → `PONG XY1` rồi đọc `STATUS`. Sau reset, ví dụ phản hồi từ mô hình là

```text
OK X=160.2 Y=230.9 mm J=90,135,120,90,60,90 PWM=0x00 IDLE
```

**Kiểm tra chiều J3 trước khi chạy XY.** Đỡ cánh tay, tách tải và bảo đảm trục có khoảng trống để quay. Sau reset, thử riêng `J3 -1` rồi `J3 +1`, chờ `DONE` sau mỗi lệnh. Góc lệnh phải đi từ 120° xuống 119° rồi trở lại 120°. Xung trên PB0 tương ứng là 1233 → 1242 → 1233 µs. Lần bật PWM đầu tiên có thể gây chuyển động lớn hơn 1° nếu vị trí thực khác góc khởi tạo.

**Trước khi thử XY**, kiểm tra giới hạn cơ khí từng khớp theo từng bước nhỏ, không tải. J2, J3 và J5 có thể đi đến 0° hoặc 180° khi chạy XY. Cùng một tọa độ có thể cho tư thế khác so với bản trước. Ở dấu nhắc `XY>`, nhập `255 70` hoặc `255,70` rồi nhấn Enter. Dùng dấu chấm cho phần thập phân. Chờ `DONE` trước khi nhập điểm tiếp theo. Ví dụ sau dùng tín hiệu mô phỏng khi bắt đầu từ góc mặc định.

```text
XY> 255 70
DONE X=254.8 Y=70.4 mm J=90,116,100,90,33,90 PWM=0x16 IDLE
XY> 260 40
DONE X=259.9 Y=40.0 mm J=90,107,105,90,30,90 PWM=0x16 IDLE
XY> 0 0
ERR unreachable XY; holding
```

Để gửi một điểm rồi thoát, thêm `--xy 255 70` vào lệnh kết nối của hệ điều hành tương ứng.

```powershell
py laptop/robot_xy.py --port COM3 --xy 255 70
```

```bash
python3 laptop/robot_xy.py --port /dev/ttyACM0 --xy 255 70
```

**Ctrl+C** trong lúc chạy sẽ yêu cầu STOP và thoát. Nhập `Q` khi ở dấu nhắc để thoát. STOP giữ PWM ở góc lệnh cuối. Đỡ tay trước khi tắt PWM hoặc cắt nguồn. Luôn chuẩn bị công tắc ngắt nguồn độc lập.

## 3. Hiểu hệ tọa độ trước khi thử trên mô hình

X và Y là **tọa độ tuyệt đối, đơn vị mm** trong mặt phẳng chuyển động của J2–J3–J5. Gốc tại tâm trục J2. Khi cả ba góc lệnh bằng 90°, ba khâu thẳng hàng theo +X. +Y theo chiều quay dương của mô hình. Phải đối chiếu với hướng lắp thật. Đây không phải bản đồ XY trên mặt bàn. J1 thay đổi hướng của cả mặt phẳng. Lệnh XY giữ nguyên góc và trạng thái bật/tắt của J1, J4 và J6.

| Khớp | PWM | Góc lệnh sau reset | Dải góc lệnh | Lệnh XY |
| --- | --- | ---: | ---: | --- |
| J1 – Đế | PA6 / TIM3_CH1 | 90° | 0–180° | Giữ nguyên |
| J2 – Vai | PA7 / TIM3_CH2 | 135° | 0–180° | Tham gia |
| J3 – Khuỷu | PB0 / TIM3_CH3 | 120° | 0–180° | Tham gia |
| J4 – Xoay cổ tay | PB1 / TIM3_CH4 | 90° | 0–180° | Giữ nguyên |
| J5 – Gập cổ tay | PB6 / TIM4_CH1 | 60° | 0–180° | Tham gia |
| J6 – Kẹp | PB7 / TIM4_CH2 | 90° | 45–135° | Giữ nguyên |

**J3 lắp ngược chiều.** Firmware dùng `180° − góc lệnh J3` khi ghi PWM cho TIM3_CH3. Mốc giữa là 90°. Góc khởi tạo J3 trong mô hình đã đổi từ 60° sang 120° để giữ nguyên xung đầu tiên của bản Windows/Ubuntu trước đây. Các lệnh XY, J3, CSV và phản hồi STATUS đều dùng góc khớp trong mô hình. Khi dùng lại bộ góc CSV cũ để tái tạo cùng tư thế vật lý, đổi riêng giá trị thứ ba thành `180 − giá trị cũ` một lần. Với lệnh mới, nhập trực tiếp góc mong muốn.

Theo mô hình từ Bach, các khâu dài 100, 100 và 90 mm. Góc tương đối mỗi khâu là góc lệnh của khớp trừ 90°. Tọa độ đầu khâu cuối bằng tổng ba vectơ với góc lần lượt là q1, q1+q2 và q1+q2+q3. Khoảng cách đến gốc không quá 290 mm chỉ là điều kiện cần. Giới hạn khớp khiến nhiều điểm gần gốc không tới được.

STM32 duyệt góc nguyên J2 và J3, tính hướng J5 gần nhất rồi kiểm tra sai số bằng động học thuận. Trong các nghiệm cách đích không quá 1,5 mm theo mô hình, chương trình cân nhắc cả sai số và quãng quay từ tư thế hiện tại. Nếu không tìm được nghiệm, firmware trả lỗi trước khi bật PWM. Có thể chuyển từ điều khiển từng khớp sang XY từ bất kỳ góc hợp lệ nào trong dải 0–180° của J2, J3 và J5.

Ba khớp được nội suy theo góc để tới đích cùng lúc, tối đa 1° mỗi 50 ms. Đường đi của đầu tay có thể cong. Chương trình chưa phát hiện va chạm. PWM TIM3/TIM4 vẫn là 50 Hz, dải 700–2300 µs trên 0–180°. Mức PWM ban đầu tắt. Khi bật lần đầu, góc thật có thể khác góc khởi tạo và gây giật. Hãy kiểm tra xung khi chưa cấp nguồn động cơ, sau đó thử từng servo tách tải, đo chiều quay, góc gốc, chiều dài khâu và giới hạn cơ khí trước khi vận hành.

**DONE** xác nhận đã phát xong dãy góc lệnh. Hệ thống chưa có cảm biến vị trí. Sai số 1,5 mm là ngưỡng chọn nghiệm trên mô hình, không phải độ chính xác thực. `PWM` là mặt nạ kênh bật, bit 0 ứng với J1. `0x16` là J2, J3, J5.

## 4. Lệnh terminal và giao thức

Cấu hình USART2 **115200 baud, 8N1**, không điều khiển luồng. Mỗi dòng ASCII kết thúc LF hoặc CRLF.

| Nhập trong Python | Dòng gửi đến STM32 | Kết quả |
| --- | --- | --- |
| `255 70` | `XY 255.000 70.000` | Đi tới một điểm |
| `STATUS` | `STATUS` | Tọa độ mô hình, 6 góc, mặt nạ PWM và trạng thái |
| `J1 90`, `J4 -5`, `J6 +5` | Cùng cú pháp | Góc tuyệt đối hoặc tương đối. J1–J5 cho phép 0–180°, J6 cho phép 45–135° |
| `90,135,120,90,60,90` | Sáu góc CSV | Bật cả sáu kênh và chuyển đến tư thế |
| `STOP` | `STOP` | Dừng, giữ góc lệnh |
| `OFF 1`, `OFF ALL` | Cùng cú pháp sau khi xác nhận | Tắt PWM từng kênh hoặc tất cả |
| `HELP`, `PING` | Cùng cú pháp | Trợ giúp hoặc kiểm tra kết nối |

Sau `OK MOVING`, Python tự gửi `KEEP` khoảng 120 ms/lần. Nếu 500 ms không có KEEP, STM32 dừng tăng góc và giữ PWM. Khi điều khiển từ chương trình khác cũng cần gửi KEEP, kể cả khi dùng lệnh góc hoặc CSV. Không gửi lệnh chuyển động mới trước DONE. Lỗi UART hoặc tràn bộ đệm có thể làm STM32 hủy lệnh và giữ tư thế.

## 5. Kiểm thử khi chưa có bo

Dùng `py tests/test_robot_xy.py` trên Windows hoặc `python3 tests/test_robot_xy.py` trên Ubuntu để kiểm tra cổng COM giả lập và xử lý Ctrl+C.

Từ thư mục gốc, chạy `python3 tests/uart_xy.py` trên Ubuntu có GCC. Bài thử biên dịch phần điều khiển C với HAL giả lập, kiểm tra 2.197 tư thế, giới hạn, lỗi PWM, STOP và timeout, rồi nối chương trình Python vào cổng giả lập `/dev/pts/*`. Thử nghiệm này không đo góc, độ chính xác, tải trọng hay an toàn cơ khí trên robot thật.
