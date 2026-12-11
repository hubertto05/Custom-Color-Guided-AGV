# AGV PD và nhận nhánh Y sớm

Bản thử ngày 01/12/2026 giữ tốc độ yêu cầu 0,30 m/s và bộ PI hiện có. Thay đổi ở quan sát nhánh, PD và cách chuyển lệnh quay. Bản này chưa được xác nhận đạt dưới 3 mm trên xe thật. Mô hình Y lý tưởng vẫn có đoạn vượt 3 mm; không coi mô phỏng hay phát lại log cũ là kết quả nghiệm thu.

## Thuật toán

`line_guide.c` học vị trí hai mép so với trọng tâm vạch đơn sau khi rời trạm nhận và đã biết màu. Nó sắp năm mắt theo `line_order`, đóng băng khoảng cách đã học khi dải đen mở rộng, rồi dùng mép của nhánh đã chọn làm mục tiêu trước khi hai cụm tách hẳn. Dấu mở rộng cần tổng mức đen >=2,15, hai mắt trong >=0,5, mắt giữa >=0,7, bề rộng tăng >=8 mm, giữ 30 ms. Không dùng cửa sổ quãng đường cố định.

Mục tiêu từ mép ngoài hoặc mép trong dùng khoảng cách quang học đã học, không mặc định nửa băng đen bằng 13 mm. `e_raw_mm` giữ trọng tâm toàn dãy; `e_meas_mm/e_pd_mm` là mục tiêu dùng cho PD. Không cắt sai số về 3 mm. Nếu không quan sát đủ mép, giữ mục tiêu tối đa 80 ms và báo `guide_valid=0`, sau đó phanh/LINE_LOST. Không tự nhận cụm phía đối diện làm nhánh đang bám khi vị trí nhảy bất khả thi.

Bắt nhánh hoàn tất khi vạch trở lại đơn, bề rộng bình thường và sai số trong +/-3 mm giữ 100 ms sau tối thiểu 100 ms bắt nhánh. Không bắt buộc thấy hai cụm nếu đánh lái sớm đưa nhánh kia ra khỏi dãy. Quá 2 giây chưa bắt được sẽ phanh. PD giữ liên tục lệnh quay qua lúc bắt xong; thay nguồn mục tiêu chỉ đặt lại lịch sử D, không đẩy lệnh quay về 0 giữa cua.

`pd_omega_slew` giới hạn tốc độ tăng lệnh quay; tốc độ giảm gấp bốn. Đảo chiều đi qua 0 trước. STOP/lỗi phanh trực tiếp, không chờ giới hạn này. PI, điều kiện nhận màu và luồng nhận hàng/đến đích vẫn giữ kiến trúc cũ. Không có tự tune hệ số.

## Bộ thử đầu tiên

Sau nạp và kiểm tra dữ liệu, gửi khi xe đã phanh:

```text
STOP
SET autostart 0
SET v_ref 0.30
SET pd_kp 0.25
SET pd_kd 0.008
SET pd_d_filter 1
SET pd_d_tau 0.05
SET pd_omega_slew 20
GAINS
LINE
```

Giữ PI và phần cứng đã hiệu chuẩn. Chưa SAVE bộ thử. Căn xe giữa line và thử riêng hàng đỏ/xanh cùng tải. `v_ref` vẫn cho chỉnh 0,10..0,50 m/s; yêu cầu thử này dùng 0,30. Slew nhận 0..200 rad/s^2; 0 tắt, 20 tăng 20 và giảm 80 rad/s^2.

## Nâng cấp giữ hiệu chuẩn

Trang tham số là 1 KB tại 0x0800FC00, ngoài vùng chương trình 63 KB. Định dạng mới v8 giữ toàn bộ hiệu chuẩn, dấu, CPR, PI/PD, cấu hình nhiệm vụ, TCS và autostart của v6/v7 hợp lệ. V7 giữ cả v_ref; v6 thêm v_ref mặc định 0,300. Chỉ thêm slew mặc định 20. LOAD chuyển đổi trong RAM, SAVE mới ghi định dạng mới. V3/v4/v5 giữ hiệu chuẩn/phần cứng nhưng thay kiến trúc điều khiển cũ bằng mặc định.

Trước nạp: ghi lại STATUS/GAINS/CPR/dấu/autostart; STOP, SET autostart 0, SAVE. Giữ ngắt nguồn động cơ hoặc kê chắc bánh; logic và ST-Link cần có nguồn. Trong thư mục firmware chạy:

```powershell
powershell -ExecutionPolicy Bypass -File .\nap_firmware.ps1
```

Script kiểm tra mã băm ELF, sao lưu trang tham số và đối chiếu nguyên trang sau nạp. Không dùng Full chip erase/Mass erase. Giữ thư mục `backups`. Sau nạp kiểm tra STATUS phiên bản 8, GAINS, GET v_ref, GET pd_omega_slew, CPR/dấu/autostart, LINE và COLOR trên mẫu thật. STATUS một mình chưa đủ. Không cần CAL lại nếu dữ liệu và kiểm tra thực tế còn đúng. Khi đúng, SAVE/LOAD rồi tắt/bật logic thật để kiểm tra lưu giữ. Hướng dẫn đầy đủ nằm trong `deliverables` ở bộ ZIP.

## Ghi log và kiểm tra 3 mm

Phải dùng logger mới đi kèm: FULL có 52 trường, CSV có 100 cột; logger vẫn đọc FULL cũ 43 trường. Đóng Monitor, giữ nguồn logic, chạy:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" .\tools\agv_line_run.py COM7 --profile FULL --out-dir .\logs\do
```

Chờ READY, xe giữa line/khay trống, cấp nguồn động cơ rồi gõ START. Đặt hàng đỏ tại trạm. Sau DONE/STOP, đưa xe về đầu, lấy hàng ra, chạy lại với `--out-dir .\logs\xanh` và hàng xanh. Giữ CSV lẫn raw log.

`omega_pd_radps` là P+D trước giới hạn; `omega_radps` là lệnh áp dụng. `guide_method`: 0 FULL, 1 mép ngoài, 2 mép trong, 3 cụm, 4 giữ tạm, 5 không có. `guide_phase`: 0 OFF, 1 LEARN, 2 EARLY, 3 SPLIT, 4 ALIGNED. Sai số giữ tạm không phải quan sát mới.

CSV 20 Hz có thể bỏ lỡ đỉnh giữa hai mẫu. Firmware có thống kê từng lần chạy PD 100 Hz: `run_control_ticks`, `run_e_max_mm`, `run_e_ge3_ticks` (|e|>=3) và `run_guide_unknown_ticks`. Nhịp mất quan sát bị chặn cũng được tính là unknown. Chỉ START mới/init xóa, STOP/DONE/RESET/SET giữ lại. Trắng kết thúc/phanh chờ không chạy PD nên không thêm mẫu. Logger gọi STATUS sau STOP để lưu `#PD_RUN` cuối cùng. `run_pd_under3_recorded=1` chỉ khi đã START, có nhịp, ge3=0 và unknown=0; trước START/n=0 để trống. Không bỏ các mẫu Y hoặc giữ tạm để làm chỉ tiêu đạt. Các sai số vẫn là ước lượng quang học, chưa phải chứng nhận sai số vật lý 3 mm.

## Build và kiểm tra

```powershell
powershell -ExecutionPolicy Bypass -File .\build_firmware.ps1
powershell -ExecutionPolicy Bypass -File .\nap_firmware.ps1 -Build
```

Lệnh đầu chỉ build; lệnh sau build rồi nạp có sao lưu. Script dùng đường dẫn tạm không dấu cho GCC ARM cũ. Native: `pio test -e native`, hoặc `tools/run_native_direct.py` khi đã có GCC/Unity. Python: `python -m unittest discover -s python_tests -v`, không mở UART. Kết quả chính xác nằm trong `verification`; các bài thử trên máy không thay thế lượt chạy thật.
