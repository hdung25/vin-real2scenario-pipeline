# Kịch bản thuyết trình (khoảng 7 phút) và câu hỏi dự kiến

## 1. Vấn đề (45 giây)
- Muốn kiểm thử ADAS thì cần **tình huống nguy hiểm**, nhưng ngoài đường thật những tình huống này hiếm và không thể cố tình tạo ra.
- Dữ liệu đã gán nhãn như nuScenes có sẵn quỹ đạo thật, nhưng **chỉ là bản ghi**: không chỉnh được, không đưa vào trình mô phỏng được.
- Câu hỏi của đề tài: *từ một cảnh thật, sinh được bao nhiêu bài kiểm thử có ý nghĩa, và hệ ADAS vượt qua được bao nhiêu bài?*

## 2. Demo trực tiếp (3 phút), mở `http://localhost:8765/web/`
1. **Tab Pipeline & Phương pháp**: chỉ 8 bước và các con số tổng.
2. **Studio, cảnh gốc**: bấm Phát. Chỉ vào chấm keyframe (nhãn thật 2 Hz) và quỹ đạo đã làm mượt 10 Hz. Bảng "Tình huống then chốt" do hệ thống tự phát hiện.
3. **Ma trận biến thể**: giải thích hai trục là tham số neo vào đúng thời điểm sự kiện. Bấm một ô vàng (AEB): xe tạt gần hơn và phanh gấp hơn, bóng mờ màu cam là quỹ đạo gốc.
4. Chỉ vào **biểu đồ TTC**: lúc đường TTC chạm vạch AEB, dải đỏ hiện lên và HUD báo AEB.
5. Chuyển sang **Vòng hở**: ma trận chuyển gần hết sang đỏ. Đây là ý chính: phát lại vòng hở đánh giá sai, vì tài xế đã ghi lại không phản ứng với biến thể.
6. Bấm **⬇ .xosc**: file chuẩn OpenSCENARIO 1.3, mở được trong esmini hoặc CARLA.

## 3. Kết quả (1 phút 30)
- Đọc bảng so sánh vòng hở và vòng kín trên các cảnh nuScenes.
- Độ trung thực khi phát lại: ADE/FDE (m) đo từ log esmini.
- Tỉ lệ biến thể hợp lệ, và các ô VA CHẠM: đó là **ranh giới an toàn** của SUT, nên đưa vào bộ kiểm thử hồi quy.

## 4. Giới hạn và hướng phát triển (45 giây)
- Đường hiện là "sân khấu" thẳng. Bản v2 dựng lane thật từ nuScenes map-expansion.
- SUT tham chiếu mới điều khiển dọc. Có thể thay bằng Autoware hoặc một stack khác qua `ExternalController`.
- Mở rộng sang dữ liệu VinFast hoặc dashcam Việt Nam: xe máy tạt đầu là họ biến thể nên làm tiếp theo.

---

## Câu hỏi người chấm có thể hỏi

**"Biến thể có thực tế không, hay chỉ là dịch toạ độ?"**
Mỗi biến thể phải qua bộ lọc động học: gia tốc, tốc độ và yaw-rate tối đa theo từng loại đối tượng, và không được tạo chồng lấn mới giữa các agent. Các ô gạch chéo là biến thể bị loại. Phép sửa tạt đầu làm trong hệ toạ độ của ego nên vẫn đúng trên đường cong.

**"Sao không dùng luôn tham số ngẫu nhiên?"**
Biến thể được neo vào **tình huống then chốt** (TTC và time-headway nhỏ nhất). Nhờ vậy toàn bộ ngân sách mô phỏng dồn vào đúng hành vi nguy hiểm đã xảy ra, thay vì rải đều ra khắp không gian tham số.

**"Vì sao cần vòng kín?"**
Ở vòng hở, xe chủ phát lại đúng như tài xế đã lái và không biết xe kia phanh gấp hơn, nên kết quả báo va chạm giả. Vòng kín mới cho biết hệ ADAS thật sự xử lý được hay không.

**"SUT này có phải ADAS thật không?"**
Không. Đây là bản tham chiếu minh bạch: IDM-ACC giới hạn −3.5 m/s² theo kiểu ISO 15622, FCW ở 2.6 s, AEB ở 1.4 s với độ trễ 0.3 s. Công cụ được thiết kế để thay SUT bằng hệ khác.

**"Đo độ chính xác ở đâu?"**
Ba chỗ, đều đo bằng esmini v3.12.1 chạy không giao diện:
1. **Dựng lại:** vị trí esmini phát lại so với nhãn gốc 2 Hz trước khi làm mượt. Trên cảnh tổng hợp, sai số trung bình 2–4 cm.
2. **Xuất file không mất dữ liệu:** ADE so với quỹ đạo 10 Hz khoảng 0 mm.
3. **Kiểm chứng va chạm độc lập:** chạy lại mọi biến thể cả vòng hở lẫn vòng kín bằng bộ phát hiện va chạm của esmini. Kết quả khớp 138/140. Hai ca lệch đều là xe dừng cách người đi bộ 0.15–0.64 m: esmini coi là chạm, còn chỉ số "khoảng hở nhỏ nhất" của mình ghi lại đúng khoảng cách đó.

Ngoài ra có 10 unit test, gồm kiểm tra biến thể đồng nhất phải trả lại đúng cảnh gốc.

**"Dữ liệu tổng hợp?"**
Chỉ dùng để phát triển và test pipeline khi chưa có dataset. Mọi số liệu báo cáo đều lấy từ nuScenes.
