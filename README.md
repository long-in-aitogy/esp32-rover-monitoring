# ESP32 Rover Monitoring

Firmware Rover đọc dữ liệu GNSS qua UART và chuyển tiếp NMEA hợp lệ lên Connect:

- MQTT là kênh chính.
- WebSocket gửi thay khi MQTT không kết nối hoặc publish thất bại.
- Không tính chuyển dịch hay biến đổi tọa độ trong firmware.
- WebSocket fallback nối tới `ws://connect.aitogy.com:8002/ws/agent/<serial>?token=<device_token>`.
- PlatformIO bật `BACKEND_WEBSOCKET_ENABLED=1` cho các environment Rover.
- Các lệnh Auto Base, Reference Check và VN2000 không được hỗ trợ trong bản Rover; bộ giải mã VN2000 bị loại khỏi build.

Connect nhận NMEA trên MQTT topic `pi/devices/<serial>/raw_data` và lưu telemetry; WebSocket dự phòng gửi cùng dữ liệu dưới event `gnss.nmea`.

OTA Rover dùng API riêng trong `connect/aitogy.click/backend/control_plane/rover_firmware_routes.py`. Firmware kiểm tra chữ ký và SHA-256 trước khi ghi vào phân vùng OTA.
