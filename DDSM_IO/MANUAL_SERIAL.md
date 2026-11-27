# Hướng dẫn lệnh Serial cho IMU, Neon Pixel và đèn PCF8575

Mở Serial Monitor trên cổng COM của ESP32, chọn **115200 baud** và đặt ký tự kết thúc dòng là **LF** hoặc **CR**. Khi thấy `ddsm>`, nhập lệnh bằng chữ thường, mỗi dòng một lệnh, rồi gửi bằng **Enter**.

## IMU BNO085

| Lệnh | Cách dùng |
| --- | --- |
| `imu` | In dữ liệu IMU mỗi 100 ms cho đến khi bạn dừng. |
| `imu 5` | In dữ liệu IMU trong khoảng 5 giây rồi tự dừng. Thay `5` bằng số giây cần đo. `imu 0` chạy liên tục. |
| `imu0` | Lấy hướng hiện tại làm mốc yaw 0°. Đặt xe theo hướng làm mốc rồi gửi lệnh. Console báo `yaw zeroed`. |
| `yaw` | Chỉ in góc yaw, mặc định mỗi 100 ms. |
| `yaw 200` | Chỉ in góc yaw mỗi 200 ms. Thay `200` bằng khoảng cách giữa hai lần in, tính bằng mili giây. Tối thiểu 10 ms. |

Dòng `imu` hiển thị thời gian từ lúc bắt đầu (`t`), góc hướng (`yaw`), góc chúi/ngẩng (`pitch`), góc nghiêng ngang (`roll`) và tốc độ quay quanh trục Z (`gz`, độ/giây). `acc` là mức chính xác do cảm biến báo và `n` là số bản tin góc đã nhận.

Để dừng `imu` hoặc `yaw` đang in liên tục, gửi một dòng trống (CR hoặc LF). Khi `ddsm>` xuất hiện lại, bạn có thể gửi lệnh tiếp theo. Nếu console báo `IMU not running`, gửi `imu 1` để firmware thử kết nối lại với BNO085.

## Dải Neon Pixel

| Lệnh | Cách dùng |
| --- | --- |
| `start` | Cho cả dải sáng xanh lá. |
| `stop` | Cho cả dải sáng vàng. |
| `running` | Cho cả dải sáng xanh dương. |
| `warning` | Cho cả dải sáng đỏ. |
| `led (R, G, B)` | Đặt màu theo ba giá trị đỏ, xanh lá và xanh dương, mỗi giá trị từ 0 đến 255. Ví dụ `led (128, 0, 128)` cho màu tím. |
| `pulse` | Tăng giảm độ sáng của màu hiện tại theo nhịp. |
| `blink` | Chớp màu hiện tại hai lần mỗi chu kỳ. |
| `scan led` | Cho một đoạn sáng chạy qua lại trong 70 pixel đầu, dùng màu hiện tại. |

Chọn màu trước khi gửi lệnh hiệu ứng. Ví dụ, gửi `running` rồi `pulse` để dải xanh dương sáng dần và mờ dần. Gửi một lệnh đặt màu để dừng hiệu ứng và chuyển sang màu cố định. Gửi `led (0, 0, 0)` để tắt cả dải.

## Xi nhan và đèn pha PCF8575

| Lệnh | Chân | Cách dùng |
| --- | --- | --- |
| `led right on` | P00 | Bật nháy xi nhan phải. |
| `led right off` | P00 | Tắt xi nhan phải. |
| `led left on` | P01 | Bật nháy xi nhan trái. |
| `led left off` | P01 | Tắt xi nhan trái. |
| `led on` | P03 | Bật đèn pha sáng liên tục. |
| `led off` | P03 | Tắt đèn pha. |

Xi nhan sáng 500 ms rồi tắt 500 ms và lặp lại. Gửi lại cùng lệnh `on` thì xi nhan tiếp tục nháy. Khi bật xi nhan bên kia, bên đang nháy tự tắt. Lệnh `off` của xi nhan chỉ áp dụng cho bên được chỉ định. Bạn có thể bật hoặc tắt đèn pha trong khi xi nhan đang nháy.
