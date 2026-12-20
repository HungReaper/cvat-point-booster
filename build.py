"""Đóng gói extension thành 2 file zip: bản Chrome/Edge và bản Firefox.

    python build.py

Kết quả nằm trong dist/. Bản Firefox dùng chung inject.js, chỉ khác manifest: thêm phần
browser_specific_settings mà Firefox cần (Chrome báo lỗi nếu có phần này) và bỏ số cổng
khỏi địa chỉ trang.
"""
import json
import pathlib
import re
import zipfile

ROOT = pathlib.Path(__file__).parent
FILES = ["inject.js", "README.md"]

FIREFOX = {
    "gecko": {
        "id": "cvat-point-booster@hungreaper.github.io",
        "strict_min_version": "128.0",  # "world": "MAIN" cho content script có từ Firefox 128
        "data_collection_permissions": {"required": ["none"]},  # AMO bắt buộc khai báo khi ký
    }
}


def pack(out, manifest):
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("manifest.json", json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")
        for f in FILES:
            z.write(ROOT / f, f)
    with zipfile.ZipFile(out) as z:  # tự kiểm: manifest nằm ở gốc file zip và đọc được
        assert json.loads(z.read("manifest.json"))["version"] == manifest["version"]
        assert sorted(z.namelist()) == sorted(["manifest.json", *FILES])
    print("Đã tạo", out.relative_to(ROOT))


def firefox_manifest(manifest):
    # Firefox bỏ qua match pattern có số cổng (http://localhost:8080/*) => script không chạy.
    # Bỏ cổng đi: Firefox khớp mọi cổng của host đó.
    cs = [{**c, "matches": sorted({re.sub(r"^(\w+://[^/:]+):\d+", r"\1", m) for m in c["matches"]})}
          for c in manifest["content_scripts"]]
    return {**manifest, "content_scripts": cs, "browser_specific_settings": FIREFOX}


def main():
    manifest = json.loads((ROOT / "manifest.json").read_text(encoding="utf-8"))
    dist = ROOT / "dist"
    dist.mkdir(exist_ok=True)
    v = manifest["version"]
    pack(dist / f"cvat-point-booster-chrome-v{v}.zip", manifest)
    pack(dist / f"cvat-point-booster-firefox-v{v}.zip", firefox_manifest(manifest))


if __name__ == "__main__":
    main()
