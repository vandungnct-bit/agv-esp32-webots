# Xe vận chuyển hàng ESP32 ba trạm trên Webots

Hai world dùng sân 2,40 × 2,40 m và ba trạm A, B, C. Xe dài 21,5 cm, rộng 15,5 cm, bánh đường kính 3,5 cm. Mô hình dùng khoảng cách tâm hai bánh 13 cm và khối lượng giả định. Đường đi trong hai ca bắt đầu ở A và kết thúc ở B hoặc tại vật cản.

| World | Ca thử |
|---|---|
| `worlds/A_B_Dock.wbt` | Xe lùi rời A, chạy bảy đoạn theo góc quay bánh, xác nhận vùng thẻ B, vào Dock và chờ nhận hàng. |
| `worlds/A_B_Obstacle.wbt` | Trên cùng tuyến có một hộp ở tâm (145, 180) cm. Khi khoảng cách trước ≤ 20 cm, xe ngắt lệnh chạy, quét trái–phải–giữa, phân loại kết quả và giữ dừng. |

Bộ điều khiển Python dựa trên trình tự của firmware ESP32 v02. Cặp góc bánh là tuyến mẫu dựng từ kích thước sân. Cảm biến phía trước dùng tia đo khoảng cách và servo ảo có phản hồi góc. RFID được giả lập bằng vùng vị trí tại B. Động cơ nhận vận tốc từ bộ điều khiển mô phỏng. Các giá trị này phục vụ thử hành vi 3D. Góc servo, trượt bánh, phản xạ âm, công suất motor và kết nối Blynk cần được kiểm tra riêng.

Mở từng world và bấm **Run**. Trạng thái và mã kết quả xuất hiện trên khung nhìn và console. Với Webots Cloud, đăng ký URL kho GitHub theo [hướng dẫn Cyberbotics](https://github.com/cyberbotics/webots-cloud-simulation-template).
