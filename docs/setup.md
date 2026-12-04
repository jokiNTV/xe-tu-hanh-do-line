# Thiết lập phần cứng và chương trình

Hướng dẫn này được đối chiếu với mã nguồn lưu trữ. Chưa có bản ghi phiên bản hệ điều hành, Python hoặc bộ thư viện trên chiếc xe ban đầu. Các bước dưới đây cần được kiểm tra trên đúng Raspberry Pi và Arduino sử dụng lại.

## 1. Chân Arduino

Theo `src/arduino/arduinov2/arduinov2.ino`:

| Tín hiệu | Chân trong code | Ghi chú |
| --- | --- | --- |
| ESC | D9 | Lệnh chạy động cơ bằng xung điều khiển ESC. |
| Servo quay camera | D10 | Điều chỉnh hướng camera. |
| Servo lái | D11 | Điều khiển cơ cấu lái. |
| Siêu âm Trig | D4 | Phát xung đo khoảng cách. |
| Siêu âm Echo | D5 | Đọc xung phản hồi. |
| Raspberry Pi - Arduino | USB Serial | Baud rate cấu hình `115200`. |

Đây là bảng chân từ firmware, không thay thế sơ đồ cấp nguồn. Model board, điện áp cấp cho từng cơ cấu và bộ nguồn thực tế cần được đối chiếu trước khi đấu lại. Giữ nguồn truyền động tắt khi nạp hoặc sửa cấu hình lần đầu.

## 2. Thư viện trên Raspberry Pi

Chương trình import các module sau:

| Module | Vai trò |
| --- | --- |
| `picamera2` | Đọc camera Raspberry Pi. |
| `cv2`, `numpy` | Xử lý ảnh. |
| `tkinter`, `PIL.Image`, `PIL.ImageTk` | Giao diện và hiển thị ảnh. |
| `serial`, `serial.tools.list_ports` | Giao tiếp Arduino, cung cấp bởi pyserial. |
| `tflite_runtime.interpreter` | Chạy mô hình TensorFlow Lite. |

Picamera2 nên được cài theo [hướng dẫn chính thức](https://github.com/raspberrypi/picamera2#installation), ưu tiên gói hệ điều hành để khớp với libcamera. Tkinter và ImageTk cũng cần môi trường đồ họa.

`tflite-runtime` cần bản tương thích với kiến trúc ARM và phiên bản Python thực tế. Repository chưa khóa phiên bản dependency vì bộ tệp gốc không lưu thông tin đó. Không coi việc cài thành công thư viện là xác nhận xe đã chạy đúng.

Có thể kiểm tra nhanh các import bằng:

```bash
python3 -c "import cv2, numpy, serial, tkinter; from picamera2 import Picamera2; from PIL import Image, ImageTk; import tflite_runtime.interpreter"
```

## 3. Đường dẫn mô hình

Tải hai tệp `.tflite` từ Releases theo [hướng dẫn trong models/](../models/README.md), rồi đặt vào đúng thư mục bên dưới. Lệnh `git clone` chỉ tải mã nguồn, metadata và media; không tải hai tệp trọng số.

Trong `src/raspberry_pi/guion2_ai_v7_fullframe_fix.py`, các giá trị mặc định vẫn là đường dẫn trên máy cũ:

| Tham số | Giá trị trong mã gốc | Vị trí tệp sau khi tải mô hình |
| --- | --- | --- |
| `TrafficLightAI.model_path` | `/home/vinh/models/traffic_light/best_float16.tflite` | `models/traffic_light/best_float16.tflite` |
| `TrafficLightAI.meta_path` | `/home/vinh/models/traffic_light/metadata.yaml` | `models/traffic_light/metadata.yaml` |
| `SignAI.model_path` | `/home/vinh/models_upslow_float32.tflite` | `models/signs/models_upslow_float32.tflite` |

Cần sửa ba đường dẫn mặc định này sang đường dẫn tuyệt đối phù hợp trên máy chạy lại. Bản lưu trữ vẫn khởi tạo `TrafficLightAI` và camera thứ hai, dù chức năng đèn đã được bỏ khỏi phạm vi sử dụng về sau. Không chỉ xóa mô hình đèn vì constructor vẫn mở tệp này.

## 4. Camera và vạch đường

- Camera chính được mở qua `Picamera2()`; nhánh nhận diện mở `Picamera2(1)`.
- Kích thước ảnh khởi tạo trong code là `800 x 600`.
- Mặc định `USE_CYAN_LINE = True`, `USE_YELLOW_LINE = False`, `USE_BLACK_LINE = False`.
- Nếu thử với vạch vàng như trong video sa bàn, cần chọn đúng cấu hình màu và kiểm tra lại ngưỡng HSV. Chỉ để một màu vạch được bật.

Các giá trị trên là cấu hình của tệp nguồn, không phải kết quả đo FPS hay độ phân giải đã được xác nhận cho mọi camera.

## 5. Arduino và khung lệnh

Mở sketch `src/arduino/arduinov2/arduinov2.ino` bằng Arduino IDE, chọn đúng board và nạp với thư viện `Servo` tương thích board đó.

Raspberry Pi gửi một dòng ASCII kết thúc bằng newline:

```text
speed steer cam\n
```

| Trường | Khoảng lệnh | Ý nghĩa |
| --- | --- | --- |
| `speed` | `0..255` | Giá trị lệnh, được firmware đổi sang xung ESC; không phải m/s. |
| `steer` | `-100..100` | Giá trị lái chuẩn hóa; không phải góc đo bằng độ. |
| `cam` | `-100..100` | Giá trị quay camera chuẩn hóa. |

`0 0 0` đặt lệnh tốc độ về 0 và các servo về vị trí giữa đã cấu hình. Xung giữa và hai đầu hành trình phải khớp cơ cấu thực tế. Ngưỡng siêu âm hiện đặt `30 cm`; việc giảm xung ESC diễn ra qua ramp, vì vậy đây không phải khoảng cách phanh đã được đo.

## 6. Chạy giao diện

Sau khi đã kiểm tra chân, nguồn, thư viện, mô hình và camera:

```bash
python3 src/raspberry_pi/guion2_ai_v7_fullframe_fix.py
```

Giao diện có các nhóm DRIVE, CAMERA, IMAGE, STEERING và PAN. Cổng ưu tiên là `/dev/ttyACM0`; chương trình còn tìm các cổng `ttyACM` và `ttyUSB` nếu cần.

Tắt AUTO không tự đặt thanh tốc độ về 0 trong bản lưu trữ. Nhánh `STOP`, mất line và mất kết nối cũng cần được kiểm tra như mô tả tại [known-issues.md](known-issues.md) trước khi cấp nguồn truyền động.

## 7. Kiểm tra tệp gốc

Chạy tại thư mục gốc repository:

```bash
sha256sum -c docs/SHA256SUMS
```

Danh sách này kiểm tra nội dung code, mô hình và media gốc được chuyển từ bộ tệp cung cấp. Nó không xác nhận kết quả chạy trên phần cứng mới.
