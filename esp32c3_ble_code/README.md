# Web Bluetooth và STM32F411 trên nhánh Bach

Dùng cùng phiên bản của [index.html](../index.html), sketch trong thư mục này (gồm cả CommandLine.h) và [main.c của F411](../RobotArm_6DOF/Core/Src/main.c). STM32 tính toán Jacobian và phát PWM. ESP32-C3 làm cầu nối giữa BLE và USART1.

## Cài đặt và kiểm tra không tải

1. Đỡ cánh tay và ngắt nguồn servo trong khi thử đường truyền. Nối GPIO5 (TX) của ESP32-C3 đến PA10 (RX) của F411, GPIO4 (RX) đến PA9 (TX) và GND chung. Dùng logic 3,3 V, 9600 baud 8N1. Không nối đồng thời TX của HC-06 vào PA10.
2. Mở esp32c3_ble_code.ino trong Arduino IDE với gói esp32 của Espressif 3.3.7 và chọn đúng bo C3. Nạp sketch. Build và nạp lại project RobotArm_6DOF trên nhánh Bach để dùng bộ đệm UART và bộ điều khiển XY mới.
3. Mở index.html qua HTTPS hoặc chạy `python3 -m http.server 8000 --bind 127.0.0.1` tại thư mục gốc và dùng Chrome trên chính máy đó để mở http://localhost:8000. Điện thoại cần một trang HTTPS hỗ trợ Web Bluetooth. Chọn **Kết nối BLE**, chọn RobotArm và ghép đôi theo PASSKEY trong sketch. Dịch vụ FFE0, đặc tính FFE1 nhận Write và phát Notify. Đổi mã cố định trước khi triển khai ngoài nhóm.
4. Web tự gửi STATUS. Kiểm tra 6 dòng trạng thái và bấm Ping để xác nhận PONG. Nếu chỉ thấy kết nối mà không có phản hồi, kiểm tra ghép đôi, Notify, baud, dây TX/RX và ngắt USART1.
5. Đo PWM khi nguồn servo còn tắt. Xác nhận lệnh và thứ tự khớp, sau đó thử từng servo đã tháo tải. Tránh vật cản và chuẩn bị công tắc cắt nguồn riêng. Bật PWM lần đầu có thể làm trục nhảy về góc khởi tạo. Giới hạn góc trong firmware chưa khẳng định hành trình an toàn cho cơ khí.

## Web gửi gì?

| Thao tác | Lệnh trên USART1 |
| --- | --- |
| Kéo thanh trượt | Ví dụ `J2 100`. Khi đổi khớp, STM32 giữ các khớp còn lại ở góc lệnh hiện tại |
| Soạn tư thế | Chỉ gửi sau khi xác nhận. Ví dụ `90,135,60,90,60,90`. Home gửi chính bộ góc này. Bật đồng thời cả sáu kênh |
| Bắt đầu kéo cần | `J,0,0,0,0` để cho phép điều khiển |
| Giữ cần | `J,x,y,turn,1` mỗi khoảng 50 ms. X/Y điều khiển J2, J3, J5. Turn điều khiển J1. Mỗi giá trị từ −100 đến 100, vùng chết dưới 8 |
| Thả hết cần | `J,0,0,0,0` để giữ góc hiện tại |
| Cổ tay và kẹp | Ví dụ `J4 +5`, `J6 -5`. Thả cần trước khi gửi. Giới hạn J6 từ 45° đến 135° |
| Dừng hoặc Esc | `STOP` hủy chuyển động, PWM vẫn bật |
| Tắt PWM | `OFF 1` đến `OFF 6` hoặc `OFF ALL`. Đỡ tay trước vì servo mất lực giữ |

Mỗi lệnh là văn bản ASCII kết thúc bằng LF. C3 nhận cả CR và CRLF, ghép các mảnh BLE trước khi gửi một dòng có đúng một LF. Web chia dữ liệu thành từng lần ghi tối đa 20 byte. C3 giới hạn 79 ký tự nội dung, bỏ dòng lỗi hoặc quá dài và yêu cầu STOP. C3 gửi phản hồi UART về từng mảnh tối đa 20 byte. Web ghép lại theo CR/LF. Mở **Lệnh hệ thống và nhật ký** để xem HELP và các dòng phản hồi.

Bảng góc là ảnh chụp khi gọi STATUS, không có cảm biến đo vị trí thực. Trong chế độ soạn tư thế, đồng bộ chỉ cập nhật bảng và giữ nguyên bản nháp. Trước khi kéo cần XY, đặt J2/J3/J5 trong 45–135°. Cần xoay đế J1 hoạt động độc lập. Sau OFF, STM32 giữ giá trị góc lệnh cuối cùng trong bộ nhớ. Khi bật lại, vị trí vật lý có thể đã thay đổi. Nếu giới hạn riêng trên web hẹp hơn miền joystick của STM32, web khóa joystick để tránh vượt phạm vi đó.

## Khi có lỗi

- STM32 nhận và phát bằng ngắt trên cả hai cổng UART. Mỗi cổng giữ tối đa bốn dòng hoàn chỉnh đang chờ. Khi tràn hàng đợi nhận, lỗi UART hoặc lệnh tồn đọng từ 200 ms, firmware hủy lệnh chờ và giữ góc lệnh đang phát. Khi bộ đệm phát đầy, phản hồi có thể bị bỏ qua. C3 giãn cách lệnh theo thời gian truyền dự kiến, ưu tiên STOP và thử lại một lần khi đang trong khoảng chờ. Đây là biện pháp giảm mất lệnh, không bảo đảm lệnh đã đến.
- Khi BLE ngắt, C3 xóa dữ liệu chờ và yêu cầu STOP. F411 còn có timeout riêng khi joystick đang bật và quá 200 ms không nhận gói hợp lệ. Sau STOP hoặc timeout, thả rồi kéo cần lại để web gửi gói trung tính mới. Timeout này không bảo vệ lệnh góc đơn hoặc CSV. Không dùng BLE thay nút dừng khẩn cấp. Không điều khiển đồng thời qua USART2 vì lệnh từ máy tính có thể thay đổi đích.
- Thử lại bằng `python3 tests/bridge.py` (g++ hỗ trợ C++17) và `python3 tests/web_ble.py` (Python Playwright và Chromium). Các bài kiểm thử mô phỏng giao tiếp, không kiểm tra được đường điện hoặc chuyển động vật lý.
