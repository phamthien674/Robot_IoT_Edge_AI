# Robot IoT Left V6 — Embedded Edge AI + HTTP

Bản nâng cấp riêng dựa trên firmware V5.4, app_ml_v54.py, dashboard_v54.html và
Random Forest V5 thật được khôi phục từ gói nén của người dùng.
Không chỉnh sửa bản V5.4 gốc. Không cần huấn luyện lại để thử mô hình này.

## 1. Phạm vi và trạng thái

- Random Forest V5: 100 cây, 4.324 node; được xuất thành `edge_model.h`.
- 3 feature đúng theo metadata của mô hình khôi phục: RMS, Peak, dominant_hz.
  Đơn vị gia tốc m/s²; trục Z, 200 Hz, 400 mẫu, hop 200 mẫu, Hann đối xứng.
- Encoder RPM trái/phải được thêm vào payload và log dưới dạng tốc độ có dấu
  trung bình xấp xỉ từ chênh lệch bộ đếm trong mỗi cửa sổ, **không phải feature
  của mô hình V5**. Khi đảo chiều, tốc độ trung bình có thể triệt tiêu.
  CPR vẫn là giá trị trong firmware gốc, cần hiệu chuẩn thực tế.
- Edge AI chạy trong task độc lập, không chờ HTTP hoặc Wi-Fi.
- Giữ PI, setpoint 50 RPM, GUI điều khiển, watchdog, E-STOP, kiểm tra FIFO.
  Không thêm tự động điều khiển động cơ theo nhãn ML; cảnh báo chỉ tư vấn.
- HTTP là giao thức truyền thông duy nhất trong bản này (cần GVHD đồng ý
  nếu thay MQTT trong phiếu đề tài). Telegram vẫn dùng HTTPS khi cấu hình.
- Dashboard V6 kế thừa V5.4, bổ sung nhãn Edge/Server, RPM, thời gian DSP/ML,
  trạng thái trùng khớp, nguồn suy luận. Mặc định giữ cả waveform và server AI.
- Bản gốc telegram_alert.py nằm sau vị trí archive bị cắt; adapter Telegram
  được viết lại tương thích giao diện backend, mặc định tắt.
- Không mang mật khẩu Hotspot, token HTTP hoặc token Telegram cũ sang bản mới.
- Không có Arduino CLI/bo mạch trong môi trường tạo bản này; chưa biên dịch
  firmware đích, chưa đo RAM/Flash/độ trễ ESP32, chưa test Telegram thật.
  Đây là bản tích hợp để kiểm thử, chưa phải bản phát hành đã nghiệm thu.

## 2. Cấu trúc

```
Robot_IoT_V6_Edge/
  app_ml_v6.py                  Backend HTTP + RF đối chứng + logging
  dashboard_v6.html             Dashboard V5.4 nâng cấp
  simulate_motor.py             Feature extraction Python tái tạo từ log
  telegram_alert.py             Adapter cảnh báo tùy chọn
  requirements.txt
  Dataset_real/                 14 nguồn JSONL đúng SHA-256 theo metadata V5
  models_real_v5/               Mô hình, metadata và hồ sơ huấn luyện
  edge_ai/
    conversion/export_model.py  Sinh C++ từ mô hình joblib
    firmware/Robot_Edge_V6/
      Robot_Edge_V6.ino
      robot_gui.h
      edge_model.h
      edge_features.h
      edge_config.h
      secrets.h
    validation/
      validate_edge.py
      test_edge.cpp
      v54_reference.jsonl
      validation_results.json
      prediction_comparison.csv
      http_smoke_test.json
```

## 3. Khởi động backend trên Windows (PowerShell)

Mở PowerShell tại thư mục gốc sau khi giải nén. Dùng Python 3.11 như môi
trường huấn luyện gốc, hoặc môi trường V5.4 đã cài đúng sklearn 1.8.0.

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
$env:IOT_TOKEN = "<TOKEN_MOI_TOI_THIEU_16_KY_TU>"
.\.venv\Scripts\python.exe app_ml_v6.py --host 0.0.0.0 --port 8765
```

Thay giá trị mẫu bằng token ngẫu nhiên do bạn tự tạo. Không dùng dấu ngoặc
nhọn. `secrets.h` phải có cùng token. Dừng app V5.4 trước khi chạy V6 vì
cả hai dùng cổng 8765. Nếu Windows Firewall hỏi, chỉ cho phép mạng riêng
tin cậy; không chuyển tiếp cổng ra Internet. Dashboard và tải log chỉ mở
từ địa chỉ 127.0.0.1 trên laptop. Dữ liệu trên mạng nội bộ qua HTTP không mã hóa.

Mở trình duyệt: `http://127.0.0.1:8765/`.

Telegram là tùy chọn. Nếu sử dụng, khai báo hai biến môi trường trước khi
chạy server; không ghi token vào mã nguồn hoặc gửi token cho người khác:

```powershell
$env:TELEGRAM_BOT_TOKEN = "<BOT_TOKEN>"
$env:TELEGRAM_CHAT_ID = "<CHAT_ID>"
```

## 4. Nạp firmware

1. Giữ bản sao firmware V5.4 đã chạy được. Mở Arduino IDE và mở
   `edge_ai/firmware/Robot_Edge_V6/Robot_Edge_V6.ino`.
2. Trong `secrets.h` điền SSID và mật khẩu hotspot laptop, token giống server;
   để `EDGE_HOST_OVERRIDE` rỗng nếu gateway tự phát hiện đúng.
3. Chọn đúng board ESP32-S3 và cấu hình Arduino Core, partition, thư viện
   MKE_I2C_MotorDriver đã dùng cho V5.4. Không tự đổi GPIO hoặc gain PI.
4. Compile trước. Xem báo cáo Flash/RAM; nếu không đủ, dừng và xem xét
   mô hình nhỏ hơn. Không giả định bản này đã được biên dịch trên ESP32.
5. Nạp khi xe dừng, nâng bánh khỏi đất để thử; có công tắc ngắt nguồn vật lý.
   Serial Monitor 115200. Sau khi kết nối Hotspot, mở CONTROL URL được in ra.
6. Kiểm tra `EDGE #...` trong Serial: IDLE/NORMAL/ABNORMAL, DSP và ML (µs).
   Backend nhận POST tại cổng 8765. Dashboard sẽ hiện nguồn `ESP32-S3`.
7. Xác nhận không có FIFO overflow, trễ motor-control, encoder timeout,
   giảm tốc độ lấy mẫu hoặc lỗi watchdog. So sánh nhiều phiên V5/V6.

## 5. Chế độ vận hành

Trong `edge_config.h`:
- `EDGE_SEND_RAW = true` (mặc định): hybrid. `/api/raw` mang 400 mẫu,
  kết quả Edge, RPM; Python chạy cùng RF để đối chứng. Dashboard còn waveform.
- `EDGE_SEND_RAW = false`: edge-only. `/api/edge` chỉ mang đặc trưng,
  nhãn, thời gian, RPM và metadata. Không có waveform/đối chứng Python.
  Sau khi đổi, biên dịch và nạp lại firmware.

Backend V6 cũng chấp nhận `/api/raw` V5.4 không có trường edge để fallback
Server AI. Nguồn phải hiển thị PC, không được gọi đó là Edge AI.

Mặc định nhãn ESP32 là nguồn cảnh báo trong hybrid. Dashboard dùng hai cửa sổ
ABNORMAL liên tiếp để xác nhận, hai cửa sổ non-ABNORMAL để giải trừ;
gián đoạn chuỗi phải được ghi nhận. Không có mạng thì không có âm thanh mới
trên dashboard; xe tự dừng theo firmware gốc. Kiểm thử Edge offline bằng
Serial và dữ liệu thử an toàn, không vô hiệu hóa cơ chế STOP.

## 6. Kiểm chứng

Chạy kiểm tra Python/C++ nếu có g++ (MinGW/MSYS2 hoặc Linux):

```powershell
.\.venv\Scripts\python.exe edge_ai\validation\validate_edge.py
```

Kết quả tại thời điểm đóng gói:
- 668/668 cửa sổ log V5.4 trùng nhãn giữa Python và C++ trên máy tính.
- RMS/Peak Python khớp log gốc; tần số Hann khớp tất cả 668 cửa sổ.
- Max sai khác C++–Python trên RMS ≈ 1.98e-7 m/s²; Peak ≈ 1.25e-6 m/s²;
  tần số trội 0 Hz; confidence sai khác 0 trong phép kiểm thử.
- HTTP smoke test: hybrid, edge-only, V5 legacy, trang web và tải log thành công;
  token sai 403, cửa sổ trùng bị từ chối 400. JavaScript qua `node --check`.
- Đây là **độ tương đương triển khai trên PC**, không phải accuracy 100%
  hoặc benchmark ESP32. Dataset V5 có trạng thái DEMO_ONLY; chưa kiểm định
  độc lập lỗi cơ khí thật.

Để tái sinh model header (chỉ khi thay file mô hình tin cậy, đúng contract):

```powershell
.\.venv\Scripts\python.exe edge_ai\conversion\export_model.py
```

Nếu mô hình mới có RPM, đổi schema, đơn vị, thứ tự feature, export C++ và
kiểm thử lại. Không chỉ sửa tên model hoặc bổ sung số RPM vào vector cũ.
Không tải joblib/pickle không tin cậy vì có khả năng chạy mã khi deserialization.

## 7. Các kiểm thử cần hoàn tất trước bảo vệ

- Biên dịch/nạp ESP32, ghi kích thước firmware và RAM thực tế.
- Đo DSP time, ML time, P95, độ trễ cảnh báo và số cửa sổ bị mất.
- So sánh cùng dữ liệu trên PC/ESP32; kiểm tra sai khác do firmware gửi
  mẫu làm tròn 5 chữ số thập phân, trong khi Edge dùng float32 gốc.
- Hiệu chuẩn CPR, kiểm chứng đồng bộ RPM (timestamp drain FIFO là xấp xỉ),
  thu/test độc lập ở nhiều RPM nếu mở rộng phạm vi vận hành.
- Kiểm thử mất Wi-Fi (xe dừng, Edge tiếp tục xử lý nếu cảm biến còn hoạt động).
- Bảo toàn chế độ dừng an toàn; cảnh báo ML không thay thế ngắt nguồn vật lý.
- Thống nhất với GVHD: Random Forest thay Decision Tree, HTTP thay MQTT,
  Dashboard riêng, Telegram thay SMS, phương thức cảnh báo cục bộ.
