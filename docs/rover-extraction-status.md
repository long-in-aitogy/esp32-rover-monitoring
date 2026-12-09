# Rover monitoring firmware

- Firmware queues checksum-valid NMEA sentences from the GNSS UART.
- MQTT is the primary telemetry transport. Connect consumes `pi/devices/<serial>/raw_data`.
- If MQTT publish fails, WebSocket sends `event_type=gnss.nmea` to `connect.aitogy.com:8002/ws/agent/<serial>` with the provisioned device token.
- Backend traffic uses `connect.aitogy.com:8002`; old Base host and port preferences are no longer used.
- VN2000, RTCM uplink, NTRIP caster, Base/Reference workflows, receiver setup commands, and legacy Serial/MQTT ATG commands are removed.
- Connect provides separate Rover upload, release, download, and signed OTA update routes.

Build: `pio run -e tdm240x_dev_general`.
