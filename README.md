# CVAT 3D Point Booster

Browser extension that improves point-cloud visibility and adds measurement
references in CVAT 3D.

## Install locally

1. Clone this repository or download its files.
2. In Chrome, open `chrome://extensions`.
3. Enable **Developer mode**, choose **Load unpacked**, and select this folder.
4. Open CVAT. Press **Alt+P** to show or hide the extension panel.

## Cài trên Firefox (Windows và Ubuntu)

Cần Firefox **128 trở lên** (xem bằng menu ☰ → Help → About Firefox, hoặc `firefox --version`
trên Ubuntu). Firefox ESR 115 không chạy được.

Tải file `cvat-point-booster-firefox-vX.Y.zip` ở trang Releases. Đừng dùng bản Chrome hay
thư mục mã nguồn: Firefox không nhận số cổng `:8080` trong manifest của bản Chrome nên
extension sẽ không chạy trên CVAT local.

**Cài tạm (nhanh, mất khi tắt Firefox):**

1. Mở `about:debugging#/runtime/this-firefox`.
2. Bấm **Load Temporary Add-on…** và chọn file zip.
3. Mở hoặc tải lại (F5) trang CVAT.

**Cài lâu dài:** Firefox bản thường chỉ cài extension đã được Mozilla ký.

1. Đăng nhập <https://addons.mozilla.org/developers/>, chọn **Submit a New Add-on** →
   **On your own** (không đăng công khai), tải file zip Firefox lên.
2. Mozilla ký tự động, thường trong vài phút. Tải file `.xpi` đã ký về.
3. Trong Firefox mở `about:addons`, bấm ⚙ → **Install Add-on From File…** và chọn file `.xpi`.

Mỗi lần ra bản mới phải tăng `version` trong `manifest.json` rồi ký lại.

**Riêng Ubuntu:** Firefox mặc định là bản snap, chỉ mở được file trong thư mục nhà
(ví dụ `~/Downloads`), không mở được `/tmp` hay thư mục ẩn. Hãy để file zip / xpi ở `~/Downloads`.

Nếu panel không hiện: bấm biểu tượng mảnh ghép trên thanh công cụ, chọn CVAT 3D Point
Booster và cho phép chạy trên trang này (hoặc `about:addons` → extension → tab **Permissions**).

## Đóng gói bản phát hành

```
python build.py
```

Lệnh tạo 2 file trong `dist/`: `cvat-point-booster-chrome-vX.Y.zip` (Chrome, Edge) và
`cvat-point-booster-firefox-vX.Y.zip` (Firefox). `X.Y` lấy từ `version` trong `manifest.json`.

## Get the latest version

After cloning, run `git pull` from this folder to update to the latest version.

## Khoá chọn object

Bật **🔒 Chỉ bấm mới chọn object** trong panel (hoặc nhấn **Alt+L**) để CVAT không
đổi object đang chọn khi bạn rê chuột qua cuboid khác trong view 3D hay qua thanh bên.
Bấm vào một cuboid trong view 3D hoặc một dòng ở thanh bên để chọn nó. Nhờ vậy bạn có
thể đưa chuột sang view Top/Side/Front để zoom mà không mất object đang chỉnh.
