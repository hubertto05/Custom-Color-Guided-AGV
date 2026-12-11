# Lưu đồ AGV vẽ lại theo mẫu

Chỉ vẽ lại lưu đồ theo cách trình bày trong luudo.pdf: lưu đồ dọc, nét đen, nền trắng, chia chương trình chính và chương trình con. Không sửa mã nguồn, ELF/BIN, tài liệu Word hay các kiểm thử của bộ firmware đã bàn giao.

- Luu_do_AGV_A0_moi.pdf: một tờ A0 ngang 1189 × 841 mm, in 100%.
- Luu_do_AGV_tach_4_trang.pdf: bốn lưu đồ tách trang A3 dọc để xem hoặc chèn báo cáo.
- Luu_do_AGV_moi.drawio: năm tab gồm A0 và bốn lưu đồ riêng. Hình, chữ, mũi tên là đối tượng vector có thể sửa; không phải ảnh chụp chèn vào file.
- source/: nguồn tạo PDF và drawio từ cùng một đồ thị, kèm tên file/hàm của các khối.

## Phạm vi và các bước được giữ

Bản vẽ theo cấu hình mặc định của firmware hiện tại và sa bàn người dùng đã xác nhận: cuối nhánh không có vạch hay dấu riêng, đường line kết thúc trên nền trắng. Vì vậy dùng end_on_white=1. Chỉ tại giai đoạn TO_END, không thấy line và peak chuẩn hóa dưới 0.35 mới được đếm là mẫu hết đường; phanh từ mẫu đầu, đủ ba mẫu liên tiếp mới DONE. Nếu line trở lại trước khi đủ mẫu, xe tiếp tục bám. Tùy chọn dấu ngang end_on_white=0 còn trong firmware nhưng không được dùng cho sa bàn này và không vẽ vào luồng mới.

Các con số 1 giây khởi động, 1.5 giây ổn định hàng, 3 mẫu trắng và 5 mẫu màu là mặc định. Đỏ trái/xanh phải là quy ước mặc định; firmware vẫn hỗ trợ đảo red_left. Không thay đổi tham số khi vẽ lại.

Chờ không chặn: các nhánh chưa đạt trả quyền về vòng nền hoặc nhịp kế tiếp, cảm biến và STOP vẫn được phục vụ. Nhóm 2 cập nhật điều khiển 10 ms; TCS xử lý trong nền. Nhóm 4 gộp WAIT_LOAD và CLASSIFY ở mức chức năng để trình bày gọn; việc chuyển trạng thái/đặt lại phiếu khi mới bắt đầu phân loại vẫn do mission_step thực hiện. Mỗi mẫu TCS mới chỉ được dùng một lần để tăng phiếu.

Nhóm 2 gộp đọc ADC, chọn cụm, trọng tâm/LUT và PD, rồi gọi PI hai bánh ở nhóm 3. Encoder thực tế được chụp theo nhịp trước khi tính điều khiển; các nhóm trên bản vẽ mô tả quan hệ chức năng, không phải tạo thêm tên hàm C hoặc đổi thứ tự lấy mẫu trong mã nguồn.

Sau DONE xe giữ phanh và chờ START mới; không tự chạy tiếp. STOP/lỗi ở mọi trạng thái đi đường phanh riêng. Mất line ngoài điều kiện hết đường được phanh và báo lỗi theo giám sát của firmware, không coi mọi mất line là hoàn thành.

## Đối chiếu nhóm chức năng

| Số mới | Nội dung | File và hàm thực hiện |
|---|---|---|
| 1 | Chương trình chính, lượt mới, trạm/nhánh/đích | src/app/main.c:main; control_loop.c:control_step/control_cmd_start; mission_fsm.c:mission_step |
| 2 | Đọc line và tạo tốc độ đặt | drivers/line_sensor.c:line_process/centroid/line_lut_apply; control/pd_line.c:pd_line_step; app/control_loop.c:execute_drive |
| 3 | PI tốc độ hai bánh và PWM | drivers/encoder.c:encoder_update/encoder_counts_to_rpm; control/pi_speed.c:pi_speed_step; drivers/motor_drv8871.c:motor_set_pwm_pct |
| 4 | Nhận hàng, chờ ổn định, phiếu màu | app/mission_fsm.c:mission_step; app/control_loop.c:control_background; app/color_classifier.c:color_classify/color_vote_feed/color_vote_reset |
| STOP/lỗi | Phanh, hủy tự chạy, chờ xử lý | app/control_loop.c:control_cmd_stop/brake_all/control_cmd_reset; app/mission_fsm.c:mission_fault |

Số nhóm 1–4 được sắp lại để giống mẫu. Bảng số khối trong tài liệu Word cũ thuộc bố cục A0 cũ; xem bảng này và graph.json để đối chiếu bản vẽ mới. Bộ firmware gốc vẫn giữ nguyên, bản vẽ mới được đóng ZIP riêng.
