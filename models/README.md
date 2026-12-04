# Mô hình TensorFlow Lite

Hai tệp trọng số gốc được lưu ở [Releases — models-v1](https://github.com/jokiNTV/xe-tu-hanh-do-line/releases/tag/models-v1). Tải từng tệp và đặt vào vị trí dưới đây trước khi chạy chương trình.

| Tệp tải | Vị trí trong thư mục dự án | Dung lượng |
| --- | --- | --- |
| [models_upslow_float32.tflite](https://github.com/jokiNTV/xe-tu-hanh-do-line/releases/download/models-v1/models_upslow_float32.tflite) | `models/signs/models_upslow_float32.tflite` | 44.6 MB |
| [best_float16.tflite](https://github.com/jokiNTV/xe-tu-hanh-do-line/releases/download/models-v1/best_float16.tflite) | `models/traffic_light/best_float16.tflite` | 22.4 MB |

Chạy tại thư mục gốc dự án trên Linux/Raspberry Pi:

```bash
curl --fail --location --output models/signs/models_upslow_float32.tflite \
  https://github.com/jokiNTV/xe-tu-hanh-do-line/releases/download/models-v1/models_upslow_float32.tflite
curl --fail --location --output models/traffic_light/best_float16.tflite \
  https://github.com/jokiNTV/xe-tu-hanh-do-line/releases/download/models-v1/best_float16.tflite
sha256sum -c docs/SHA256SUMS
```

Checksum kiểm tra mô hình cùng các tệp nguồn và media gốc. Mô hình đèn được giữ để tương thích với bản mã lưu trữ vẫn khởi tạo nhánh `TrafficLightAI`, dù chức năng đèn không còn thuộc phạm vi sử dụng về sau.

Tệp `signs/bienbaodata.yaml` và `traffic_light/metadata.yaml` giữ thông tin nguồn đi kèm. Bộ tệp cung cấp không có tập ảnh huấn luyện, notebook hoặc báo cáo đánh giá mô hình.
