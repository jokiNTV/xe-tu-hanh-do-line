# Các điểm đã biết trong bản lưu trữ

Tài liệu này phân biệt sự cố đã được người thực hiện báo lại với các điểm thấy khi đọc code. Những nhận xét từ code chưa thay thế việc kiểm thử lại trên xe.

## Nguồn Raspberry Pi và mất truyền lệnh

Ở cuối video `chay-sa-ban-01.mp4`, xe đi ra khỏi phần đường chạy. Theo người thực hiện, Raspberry Pi sụt nguồn làm gián đoạn kết nối với Arduino.

Trong firmware, `desiredSpeed` được giữ sau khi nhận lệnh. Chưa thấy timeout đặt tốc độ về 0 nếu lâu không nhận được dòng Serial mới. Vì vậy cần xử lý cả độ ổn định nguồn và phản ứng khi mất lệnh; chỉ đặt lại kết nối không giải quyết hết trường hợp này.

## Phạm vi nhánh đèn giao thông

Người thực hiện đã bỏ chức năng đèn khỏi phạm vi sử dụng về sau. Tuy nhiên, cả hai tệp Python được cung cấp vẫn chứa nhánh này; tệp chính còn khởi tạo nó ngay khi mở ứng dụng.

Do đó cần model đèn và camera thứ hai khi khôi phục nguyên bản, hoặc có một thay đổi code riêng để tách nhánh. Lần sắp xếp repository này không sửa logic chương trình gốc.

## Tần suất ROI xa

`FAR_SKIP_FRAMES = 4` làm ROI xa chỉ được xử lý ở một số khung hình. Trong `_update_video()`, `has_line_far` và `error_far_norm` lại được đặt lại ở mỗi khung hình. Cần kiểm tra tác động của việc thông tin nhìn trước không được giữ giữa hai lần xử lý.

## Lệnh tốc độ và nút STOP

`_compute_and_send()` tính tốc độ theo sai số và mức cua, sau đó gọi `_apply_boost()`. Trong bản này `_apply_boost()` có các nhánh trả về giá trị thanh tốc độ thay vì dùng đối số tốc độ đã tính. Vì vậy lệnh giảm tốc trước đó có thể bị ghi đè.

`on_stop()` tắt AUTO và gọi `_apply_boost(0)`, nhưng không đặt thanh tốc độ về 0. Không coi nút STOP này là cơ chế dừng đã được xác minh. `on_emergency_stop()` có đặt thanh tốc độ về 0; vẫn cần kiểm tra đường truyền và phản ứng cơ cấu trên xe.

Khi mất line, code có các nhánh giữ lệnh lái gần nhất và tiếp tục gửi lệnh tốc độ thấp, chưa phải chính sách luôn dừng. Phản ứng thực tế còn chịu ảnh hưởng của nhánh tốc độ nêu trên.

## Số liệu và kiểm chứng

- Chưa có nhật ký thử nghiệm đủ để công bố tỷ lệ hoàn thành, sai số bám vạch, độ chính xác nhận diện hoặc FPS ổn định.
- Ngưỡng nhận diện, tần suất cấu hình, giá trị tốc độ trên slider và `STOP_DISTANCE_CM` là tham số chương trình.
- Video thử nhận diện đèn dùng ảnh trên điện thoại; không đủ để xác nhận toàn bộ chu trình nhận đèn và dừng xe ngoài thực tế.
- Kiểm tra cú pháp Python và SHA-256 chỉ kiểm tra tệp nguồn, không xác nhận hiệu năng hoặc độ tin cậy phần cứng.
