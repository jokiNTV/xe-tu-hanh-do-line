# Xe tự hành dò line bằng camera

Xe bám vạch trên sa bàn, sử dụng Raspberry Pi 5 để xử lý ảnh và Arduino để điều khiển ESC, servo lái và đọc cảm biến siêu âm. Phần nhận diện biển báo chạy bằng TensorFlow Lite trên Raspberry Pi.

Tôi thực hiện dự án cá nhân, từ lựa chọn linh kiện, thiết kế và lắp ráp đến tích hợp chương trình, chạy thử và hiệu chỉnh trên xe. Vấn đề tập trung xử lý là xe vào cua muộn khi góc lái cơ khí bị giới hạn. Giải pháp sử dụng hai vùng quan sát gần và xa để đưa thông tin hướng cua vào lệnh lái sớm hơn.

**Người thực hiện:** Nguyễn Thái Vinh.

## Hình ảnh và video

<img src="media/images/giao-dien-hai-roi.webp" alt="Giao diện giám sát: vùng ROI xa ở phía trên, ROI gần và ảnh nhị phân ở phía dưới" width="900">

*Ảnh giao diện thực tế: điều chỉnh ROI, tham số xử lý ảnh, góc lái và theo dõi kết nối Serial.*

| Video | Nội dung |
| --- | --- |
| [Xe chạy trên sa bàn, khoảng 38 giây](media/videos/chay-sa-ban-01.mp4) | Quan sát xe qua các đoạn thẳng và cong. Đoạn cuối có sự cố; theo quá trình thử nghiệm, Raspberry Pi sụt nguồn làm gián đoạn truyền lệnh xuống Arduino. |
| [Thử xe trên sa bàn, góc quay rộng, khoảng 18 giây](media/videos/chay-sa-ban-02.mp4) | Video chạy thử được giữ nguyên để đối chiếu quá trình thực hiện. |
| [Thử nhận diện đèn, khoảng 9 giây](media/videos/archive/thu-nhan-dien-den.mp4) | Thử nghiệm nhận diện bằng hình ảnh trên điện thoại. Chức năng đèn giao thông không còn thuộc phạm vi sử dụng về sau. |

Các video là bản gốc được cung cấp cùng dự án, không phải mô phỏng. Video chạy thử không được dùng để suy ra tỷ lệ hoàn thành hoặc độ chính xác khi chưa có số liệu đo.

## Phần cứng và phân chia xử lý

| Thành phần | Công việc |
| --- | --- |
| Raspberry Pi 5 | Lấy ảnh, nhận diện vạch, tính lệnh lái và tốc độ, chạy mô hình biển báo và giao diện giám sát. |
| Arduino | Nhận lệnh qua USB Serial, phát xung điều khiển ESC/servo, đọc siêu âm và xử lý dừng khi phát hiện vật cản. |
| Camera | Camera chính quan sát vạch; mã nguồn lưu trữ còn mở camera thứ hai cho nhánh nhận diện. |
| Servo lái và ESC | Thực hiện góc lái và lệnh chạy do Arduino xuất ra. |
| Cảm biến siêu âm | Phát hiện vật thể phía trước bằng khoảng cách. Chức năng này không nhận dạng ý nghĩa của biển STOP. |

Model Arduino, model camera và sơ đồ cấp nguồn chi tiết chưa được ghi đầy đủ trong bộ mã nguồn. Các chân điều khiển hiện có trong firmware được liệt kê ở [hướng dẫn phần cứng và chạy thử](docs/setup.md).

## Xử lý đường cua bằng hai ROI

Với vùng quan sát chỉ nằm gần xe, lệnh lái có thể được đưa ra khi xe đã tới sát cua. Trong khi đó, góc lái của khung xe có giới hạn. Tôi tách ảnh thành hai vùng để sử dụng thêm thông tin phía trước:

1. **ROI gần:** lọc màu vạch trong không gian HSV, xử lý nhiễu, tìm contour và tính tâm vạch. Sai số là khoảng lệch giữa tâm vạch và tâm ảnh.
2. **ROI xa:** lấy vùng nằm cao hơn trong ảnh để quan sát hướng vạch ở phía trước. Đây là vùng khác trên cùng ảnh camera, không phải một cảm biến khoảng cách riêng.
3. **Kết hợp thông tin:** dùng sai số gần, sai số xa và xu hướng thay đổi để phân loại mức cua, sau đó tạo sai số điều khiển.
4. **Điều khiển:** sử dụng hệ số Kp/Kd, lọc biến thiên sai số, lọc lệnh lái và giới hạn mức thay đổi trước khi gửi lệnh xuống Arduino.

Phần này nằm trong các hàm `_process_roi()`, `_update_video()`, `predict_corner_approach()` và `compute_smart_steering()` của [chương trình Raspberry Pi](src/raspberry_pi/guion2_ai_v7_fullframe_fix.py). Bộ điều khiển trong bản lưu trữ dùng Kp/Kd; không có thành phần tích phân Ki dù một số tên biến và chú thích vẫn ghi PID.

## Biển báo và vật cản

- Mô hình biển báo có hai nhãn `slow` và `up`; kết quả nhận diện được nối với logic điều chỉnh tốc độ.
- Mô hình được triển khai ở dạng `.tflite`; hai tệp trọng số gốc được tải từ [Releases](https://github.com/jokiNTV/xe-tu-hanh-do-line/releases/tag/models-v1). Xem [hướng dẫn tải mô hình](models/README.md). Tệp cấu hình dữ liệu đi kèm còn trong `models/signs/`; bộ lưu trữ không có notebook huấn luyện hoặc tập ảnh train/validation.
- Firmware đặt ngưỡng siêu âm `STOP_DISTANCE_CM = 30.0`. Đây là ngưỡng phát hiện được cấu hình, không phải số đo bảo đảm khoảng cách phanh thực tế.
- Nhánh nhận diện đèn vẫn còn trong mã nguồn và cần được phân biệt với chức năng đang giới thiệu. Bản đã loại bỏ hoàn toàn nhánh đèn không có trong bộ tệp được lưu trữ này.

## Mã nguồn sử dụng và cách chạy

Cặp tệp được xác nhận dùng trên xe:

- Raspberry Pi: [`guion2_ai_v7_fullframe_fix.py`](src/raspberry_pi/guion2_ai_v7_fullframe_fix.py).
- Arduino: [`arduinov2.ino`](src/arduino/arduinov2/arduinov2.ino).

Xem [hướng dẫn thiết lập](docs/setup.md) để kiểm tra thư viện, đường dẫn mô hình, camera, màu vạch và cổng Serial trước khi chạy. Bộ mã lưu trữ vẫn giữ đường dẫn tuyệt đối từ máy cũ; chưa phải gói cài đặt một lệnh trên Raspberry Pi mới.

| Thư mục | Nội dung |
| --- | --- |
| `src/raspberry_pi/` | Chương trình chính, xử lý ảnh và giao diện. |
| `src/arduino/arduinov2/` | Firmware Arduino được xác nhận sử dụng. |
| `models/` | Hướng dẫn tải hai mô hình gốc từ Releases, cấu hình dữ liệu và metadata đi kèm. |
| `media/` | Ảnh và video gốc. |
| `archive/` | Các phiên bản khác và ghi chú học tập, tách khỏi cặp tệp chính. |
| `docs/` | Hướng dẫn thiết lập, bản đồ mã nguồn, giới hạn và SHA-256 các tệp gốc. |

## Kết quả và giới hạn

Xe đã được lắp ráp và chạy thử trên sa bàn. Ảnh và video thể hiện phần cứng thực tế, giao diện xử lý ảnh và các lượt thử. Chưa có bộ dữ liệu đo tốc độ, sai số bám vạch hoặc tỷ lệ hoàn thành để công bố kết quả định lượng.

Sự cố nguồn và mất truyền lệnh ở cuối video là một việc cần xử lý tiếp. Firmware hiện chưa có timeout tự dừng khi Raspberry Pi ngừng gửi lệnh. Một số nhánh điều khiển khác cũng cần rà soát trước khi thử lại trên phần cứng; xem [các điểm đã biết](docs/known-issues.md).

## Tài liệu liên quan

- [Bản đồ các khối mã nguồn](docs/code-map.md).
- [Thông tin nguồn và SHA-256](docs/source-manifest.json). Các tệp code, mô hình, ảnh và video được giữ nguyên nội dung; chỉ sắp xếp lại thư mục.
- [Picamera2 của Raspberry Pi](https://github.com/raspberrypi/picamera2): tài liệu thư viện camera sử dụng trong chương trình.
- Thông tin nguồn và giấy phép đi kèm mô hình được giữ tại [`metadata.yaml`](models/traffic_light/metadata.yaml) và [`bienbaodata.yaml`](models/signs/bienbaodata.yaml).
