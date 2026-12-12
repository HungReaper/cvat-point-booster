# CVAT 3D Point Booster

Browser extension that improves point-cloud visibility and adds measurement
references in CVAT 3D.

## Install locally

1. Clone this repository or download its files.
2. In Chrome, open `chrome://extensions`.
3. Enable **Developer mode**, choose **Load unpacked**, and select this folder.
4. Open CVAT. Press **Alt+P** to show or hide the extension panel.

## Get the latest version

After cloning, run `git pull` from this folder to update to the latest version.

## Khoá chọn object

Bật **🔒 Chỉ bấm mới chọn object** trong panel (hoặc nhấn **Alt+L**) để CVAT không
đổi object đang chọn khi bạn rê chuột qua cuboid khác trong view 3D hay qua thanh bên.
Bấm vào một cuboid trong view 3D hoặc một dòng ở thanh bên để chọn nó. Nhờ vậy bạn có
thể đưa chuột sang view Top/Side/Front để zoom mà không mất object đang chỉnh.
