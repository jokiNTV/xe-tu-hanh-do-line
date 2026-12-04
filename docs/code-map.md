# Bản đồ mã nguồn

## Raspberry Pi

Tệp chính: [`guion2_ai_v7_fullframe_fix.py`](../src/raspberry_pi/guion2_ai_v7_fullframe_fix.py).

| Khối | Công việc trong code |
| --- | --- |
| `TrafficLightAI` | Mở camera thứ hai, chạy mô hình đèn, kết hợp kiểm tra màu HSV. Đây là nhánh thử nghiệm còn trong bản lưu trữ. |
| `SignAI` | Nạp mô hình `slow/up`, tiền xử lý ảnh, suy luận, NMS và giữ kết quả nhận diện. |
| `LineFollowGUI._process_roi()` | Resize ROI, Gaussian blur, lọc HSV, morphology, chọn contour và tính tâm vạch. |
| `LineFollowGUI._update_video()` | Lấy ảnh, tạo ROI gần/xa, gọi xử lý ảnh, cập nhật giao diện và gọi điều khiển. |
| `predict_corner_approach()` | Xem sai số ROI xa và xu hướng gần đây để phân loại mức cua và tạo thành phần lái nhìn trước. |
| `compute_smart_steering()` | Kết hợp sai số gần với thành phần nhìn trước theo ngưỡng. |
| `_compute_and_send()` | Tính lệnh lái theo Kp/Kd, lọc/giới hạn lệnh, tính lệnh tốc độ và gửi sang Arduino. |
| `_send_to_arduino()` | Giới hạn tần suất gửi và xuất dòng `speed steer cam`. |
| `_apply_boost()` | Quản lý pha tăng tốc theo nhận diện biển; cần lưu ý ảnh hưởng đến lệnh tốc độ cuối. |

`confidence` của khối phân loại cua là điểm được tạo bằng các ngưỡng trong code, không phải độ chính xác của mô hình học máy.

`SERIAL_HZ = 30` là giới hạn tần suất gửi được cấu hình. FPS hiển thị và các ô cài đặt trên GUI không thay thế số liệu benchmark.

## Arduino

Sketch chính: [`arduinov2.ino`](../src/arduino/arduinov2/arduinov2.ino).

| Hàm | Công việc |
| --- | --- |
| `handleSerial()` | Tách ba trường lệnh, giới hạn giá trị và lưu tốc độ/góc lái mong muốn. |
| `setSpeed255()` | Đổi lệnh tốc độ sang xung ESC, xử lý dải lệnh thấp và giới hạn xung. |
| `setSteerCommand()` | Đổi lệnh lái chuẩn hóa sang xung servo. |
| `setCamCommand()` | Đổi lệnh quay camera sang xung servo, có deadband. |
| `measureDistanceCm()` | Đọc siêu âm bằng Trig/Echo. |
| `loop()` | Đọc Serial, đo khoảng cách, chọn tốc độ áp dụng và tăng/giảm xung các cơ cấu theo từng bước. |

Firmware dùng thư viện Servo, không phải bộ điều khiển tốc độ kín dựa trên encoder. Không có dữ liệu encoder trong bộ mã này.

## Tệp lưu trữ khác

- `archive/python/fileon.py`: một phiên bản Python khác trong ZIP, giữ để đối chiếu.
- `archive/arduino/root/arduino.ino` và `archive/arduino/subfolder/arduino/arduino.ino`: các bản Arduino khác, có giá trị hiệu chỉnh khác nhau.
- `archive/notes/tom_tat_hoc_file_v7.txt`: ghi chú học tập gốc; một số cách gọi PID/feedforward trong ghi chú cần được đọc cùng phép tính thực tế của chương trình.

Cặp tệp chính được chọn theo xác nhận của người thực hiện. Các bản trong `archive/` không được coi là cùng một phiên bản firmware đã nạp.
