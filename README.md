# Real2Sim · Scenario Studio

**Đề tài N3-09B (Cohort 5A): Xuất cảnh thật thành kịch bản mô phỏng.**

Công cụ lấy quỹ đạo đã gán nhãn của xe và người trong **nuScenes** rồi làm 4 việc:

1. Dựng lại cảnh thành kịch bản chuẩn **OpenSCENARIO 1.3** (`.xosc`) kèm đường **OpenDRIVE** (`.xodr`), chạy được trong esmini hoặc CARLA.
2. **Tự tìm tình huống then chốt** trong cảnh: xe tạt đầu, xe phía trước phanh, người băng qua đường.
3. **Sinh lưới biến thể 5×5** neo vào đúng thời điểm sự kiện đó, rồi lọc bỏ các biến thể sai vật lý.
4. **Kiểm thử vòng kín**: thay tài xế đã ghi bằng một hệ ACC + FCW + AEB tham chiếu (SUT), chấm kết quả từng biến thể là ĐẠT / AEB can thiệp / VA CHẠM.

```
nuScenes ─► trích xuất ─► làm mượt 10 Hz ─► dựng đường + .xosc ─► tìm tình huống then chốt
                                                                        │
     dashboard ◄── report.json ◄── SUT vòng kín ◄── lọc hợp lệ ◄── lưới biến thể 5×5
```

## Cài đặt

```powershell
cd D:\real2sim
py -3.11 -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

## Chạy

```powershell
# 1) Cảnh tổng hợp: không cần dataset, dùng để kiểm tra pipeline
.venv\Scripts\python scripts\convert.py --synthetic

# 2) Dữ liệu thật nuScenes-mini (xem mục "Dữ liệu")
.venv\Scripts\python scripts\convert.py --list
.venv\Scripts\python scripts\convert.py --scene scene-0061
.venv\Scripts\python scripts\convert.py --all            # chạy hết 10 cảnh mini

# 3) Phát lại bằng esmini và đo ADE/FDE (cần cài esmini, xem bên dưới)
.venv\Scripts\python scripts\convert.py --scene scene-0061 --replay

# 4) Mở dashboard
.venv\Scripts\python -m http.server 8765
# rồi mở http://localhost:8765/web/
```

Chạy test: `.venv\Scripts\python -m pytest -q`

## Dữ liệu

nuScenes-mini (khoảng 4 GB) phải tải thủ công:
1. Đăng ký tài khoản tại https://www.nuscenes.org/nuscenes#download.
2. Tải **v1.0-mini** và **Map expansion**.
3. Giải nén vào `data/nuscenes-mini/`, sao cho có các thư mục `data/nuscenes-mini/v1.0-mini/`, `samples/`, `sweeps/`, `maps/`.

Giấy phép nuScenes là CC BY-NC-SA 4.0: chỉ dùng phi thương mại và phải ghi nguồn.

## Cài esmini

Tải bản esmini dành cho Windows (`esmini-bin_Windows.zip`) từ trang release chính thức: https://github.com/esmini/esmini/releases. Giải nén vào `tools/esmini/`, sao cho có file `tools/esmini/bin/esmini.exe`.

Xem một kịch bản bằng giao diện đồ hoạ:

```powershell
tools\esmini\bin\esmini.exe --window 60 60 1280 720 --osc scenarios\scene-0061\scene.xosc
```

## Cấu trúc

| Đường dẫn | Vai trò |
|---|---|
| `src/real2sim/extract.py` | nuScenes → quỹ đạo ego + agent theo `instance_token` (keyframe 2 Hz) |
| `src/real2sim/smooth.py` | Spline bậc 3 lên 10 Hz, unwrap yaw, tính động học |
| `src/real2sim/road.py` | Hệ toạ độ cục bộ theo hướng ego + đường OpenDRIVE |
| `src/real2sim/export_xosc.py` | OpenSCENARIO: `FollowTrajectoryAction`, Polyline theo thời gian tuyệt đối |
| `src/real2sim/analysis.py` | Xếp hạng mức nguy hiểm (TTC, time-headway), phân loại tình huống |
| `src/real2sim/variants.py` | Họ biến thể neo theo sự kiện; sửa trong hệ toạ độ của ego |
| `src/real2sim/validate.py` | Giới hạn động học theo loại, chồng lấn, va chạm, TTC |
| `src/real2sim/sut.py` | SUT tham chiếu: IDM-ACC (tối đa −3.5 m/s²) + FCW + AEB (−8 m/s²) |
| `src/real2sim/evaluate.py` | Chạy esmini không giao diện, đo ADE/FDE so với nguồn |
| `src/real2sim/pipeline.py` | Ghép toàn bộ các bước, xuất `report.json` và dữ liệu cho dashboard |
| `scenarios/<scene>/` | `scene.xosc`, `road.xodr`, `variants/*.xosc`, `report.json` |
| `web/` | Dashboard (Three.js): 3D, biểu đồ, ma trận biến thể |

## Thay SUT bằng hệ thống của bạn

`sut.run(scene, cfg)` chỉ cần trả về quỹ đạo ego và log. Có thể viết controller khác cùng giao diện, hoặc bỏ ego ra khỏi `.xosc` và để esmini `ExternalController` / CARLA điều khiển xe.

## Giới hạn đã biết

- Đường mới là "sân khấu" thẳng nhiều làn. Bản v2 sẽ dựng lane thật từ nuScenes map-expansion.
- SUT chỉ điều khiển dọc. Ego giữ đúng đường đi đã ghi, không đổi làn.
- Cảnh `synthetic_*` chỉ dùng để phát triển và kiểm thử. Số liệu báo cáo phải lấy từ nuScenes.
