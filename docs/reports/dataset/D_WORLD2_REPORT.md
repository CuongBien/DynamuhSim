# D-WORLD-2 · Catalog p1/v4 và plan p1-v6

Commit gốc `adafdf7a2faef484bd8167d2c0ce6778f6d4938f`. Qualification chạy trong worktree riêng trên nhánh `feat/d-world-2`, với tối đa 10 tiến trình `spawn` và 4 GiB không gian địa chỉ mỗi worker. BLAS và OpenMP dùng một thread, không dùng DISPLAY hoặc WAYLAND_DISPLAY. Venv và journal của D-WORLD được đọc từ checkout gốc. Mọi journal D-WORLD-2 được ghi dưới `runs/d_world2/`.

## Ước lượng trước khi chạy

| Pha | Ước lượng local | Cơ sở |
| --- | --- | --- |
| Thử FP và các ô thiếu | 4–9 phút với 10 worker | Một rank hash mỗi ô, đến năm replay native nếu đạt NC |
| FP và các ô thiếu | 75–150 phút với 10 worker | 120 FP và tối đa 40 mục tiêu IN/OS, tùy tỷ lệ qua witness và replay |
| Bù hình học và cập nhật plan | 90–200 phút với 10 worker | Ước lượng 175–230 hình học bổ sung, chủ yếu BC và ND, sẽ chốt sau plan nháp có FP |
| Cổng bản phát hành | 15–35 phút | Dựng hai lần, kiểm toàn bộ dataset, kiểm snapshot 24.000 bản ghi |
