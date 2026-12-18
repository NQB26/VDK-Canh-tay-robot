# Điều khiển tự động STM32F411

Dùng project RobotArm_6DOF trên nhánh feature/teach-playback. Build lại project F411 và nạp qua SWD. Giữ nguyên ESP32-C3 và USART1 9600 8N1. Chạy `python3 tests/teach_playback.py` từ thư mục gốc với GCC và Python 3 để kiểm thử logic bằng HAL mô phỏng.

## Thử không tải

- Đỡ cánh tay, ngắt nguồn servo trước khi nạp. Giữ nguồn logic, nối mass chung. Dùng ứng dụng BLE kết nối RobotArm, bật Notify FFE1 rồi ghi từng dòng ASCII có LF. Gửi PING, chờ PONG. Không gửi dồn nhiều lệnh.
- Khi reset, PWM tắt. Gửi J1 90 để bật PA6. Kiểm tra xung 1500 µs chu kỳ 20 ms. Gửi DEMO để chạy 90 → 95 → 85 → 90 độ, xung tương ứng 1500 → 1556 → 1444 → 1500 µs. Chờ DONE. Thử STOP giữa lúc chạy và kiểm tra xung không đổi nữa.
- Xác nhận J1 và khoảng 85–95° an toàn trên mô hình. Thử riêng servo đã tháo liên kết trước khi lắp. Khi bật từng khớp lần đầu, xung bắt đầu ở 90° dù vị trí thật chưa biết, có thể giật mạnh. Dải 500–2500 µs kế thừa từ dự án chưa được hiệu chuẩn. Chỉnh servo_min_deg, servo_max_deg và thông số xung theo số đo trước khi dùng rộng hơn.
- STOP hủy chuỗi, giữ góc lệnh. OFF 1 hoặc OFF ALL hủy chuỗi và tắt PWM tương ứng, tay có thể rơi. Đỡ tay trước. Không dùng BLE thay công tắc ngắt nguồn khẩn cấp. Mất kết nối BLE không tự dừng chuỗi. Luôn giám sát khi thử.

## Dạy một hành động

Ví dụ với J1 đã hiệu chuẩn, bắt đầu sau reset. Gửi từng lệnh riêng. Sau mỗi lệnh J, chờ khớp dừng, dùng STATUS kiểm tra góc hiện tại bằng đích và quan sát vị trí thật trước khi SAVE.

```text
CLEAR
J1 90
SAVE
J1 95
SAVE
J1 85
SAVE
J1 90
SAVE
RUN
```

- Mỗi SAVE ghi góc lệnh của tất cả khớp đang ON, tối đa 16 tư thế trong RAM. Khớp OFF tại lúc lưu được bỏ qua ở tư thế đó. Bật và đặt từng khớp cần dùng trước lần SAVE đầu. Nếu muốn quy định thứ tự chuyển động, lưu một tư thế sau mỗi lần di chuyển một khớp.
- RUN kiểm tra toàn chuỗi, yêu cầu các khớp liên quan đang ON. Mỗi tư thế di chuyển lần lượt J1 đến J6, mỗi bước 1° sau ít nhất 20 ms. Chờ 600 ms sau khi đạt góc lệnh rồi chuyển tiếp. Đổi HOLD_MS trong main.c nếu cần. Robot không có phản hồi vị trí hoặc phát hiện vật cản. Kiểm tra cả đường đi giữa hai tư thế.
- AUTO? báo MOVE hoặc HOLD cùng số bước và số tư thế đã lưu. DONE báo kết thúc một lượt, giữ góc cuối. Khi đang chạy, lệnh chỉnh góc bị từ chối. STOP hủy lượt, RUN tiếp theo chạy lại từ đầu. CLEAR xóa danh sách. Reset hoặc mất điện cũng xóa danh sách.
- Lệnh mới dùng chữ hoa. DEMO độc lập với danh sách đã lưu. Nếu ERR moving, chờ rồi gửi lại. Nếu ERR joint OFF, kiểm tra trạng thái từng khớp trước khi bật lại.
- UART dùng hàng đợi phát 512 byte để tránh chờ khi trả STATUS. Gửi quá nhanh có thể mất phản hồi. STOP qua UART không bảo đảm thời gian thực. Không chạy không người giám sát.
