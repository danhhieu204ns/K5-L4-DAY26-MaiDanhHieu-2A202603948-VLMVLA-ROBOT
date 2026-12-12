# Báo cáo Day 26 · Nhánh Robot

- Họ tên: Mai Danh Hieu
- MSSV: 2A202603948
- Repo: https://github.com/danhhieu204ns/K5-L4-DAY26-MaiDanhHieu-2A202603948-VLMVLA-ROBOT
- Nguồn số: `src/robot/results.json`, `src/robot/results/*.csv`. Mọi kết quả dưới đây là mô phỏng.

## 0. Dự đoán và kết quả

| TN | Dự đoán đã ghi trước khi chạy | Kết quả | Nhận xét |
|---|---|---|---|
| A | Giảm τ tăng takeover, có thể giảm va chạm | Tuning: τ=∞ có 0,4 takeover/lượt, 1/5 va chạm; τ=0,01 có 1,8 takeover/lượt, 0/5 va chạm. Eval τ=0,01 vẫn 1/5 va chạm. | Đúng trên tuning; chưa ổn định trên eval. |
| B | Tăng biên giảm va chạm, tăng guard từ chối | Tuning: biên 0 có 1/5 va chạm, 0,4 takeover/lượt; biên 0,05 có 0/5, 1,4 takeover/lượt. | Đúng trên tuning. |
| C | Guard thân tay + τ tốt hơn guard điểm, tốn takeover | Tuning: `point_guard` 2/5 thành công, 15,8 takeover/lượt; `body_guard_tau` 5/5, 17,0 takeover/lượt. | Đúng. |
| E | Replan giúp khi đích dời | 2D eval: cả `replan` và `resume` đều 5/5; replan 2,0 và resume 2,2 takeover/lượt. C2 tay Panda: 5/5 so với 0/5. | Đúng rõ ở C2; tỷ lệ thành công 2D không phân biệt được. |

## 1. Độ bất định và biên guard

Tuning, mỗi ô là tới đích/5 · va chạm/5 · takeover/lượt:

| TN A: τ | ∞ | 0,05 | 0,02 | 0,01 |
|---|---|---|---|---|
| Kết quả | 4 · 1 · 0,4 | 4 · 1 · 0,6 | 4 · 1 · 0,6 | 5 · 0 · 1,8 |

| TN B: biên (m) | 0 | 0,025 | 0,05 | 0,08 |
|---|---|---|---|---|
| Kết quả | 4 · 1 · 0,4 | 4 · 1 · 0,4 | 5 · 0 · 1,4 | 5 · 0 · 2,0 |

Theo quy tắc chọn trên tuning, τ=0,01: eval 4/5 tới đích, 1/5 va chạm, 1,2 takeover/lượt, `min_clearance` nhỏ nhất −0,00027 m. Biên=0,05 m khi tắt cổng bất định: eval 5/5 tới đích, 0 va chạm, 1,6 takeover/lượt, hở nhỏ nhất 0,0188 m. Không so trực tiếp hai giá trị như cùng điều kiện vì TN A dùng biên 0,025 m, TN B tắt cổng bất định. Guard bắt giới hạn và đường quét dựa trên vật cản nhận thấy; bất đồng K mẫu bắt đề xuất không ổn định, nhưng cả hai có thể bỏ sót vật cản nhận thức sai.

## 2. Tay Panda

Tuning, tới đích/5 · va chạm/5 · takeover/lượt:

| `no_guard` | `point_guard` | `body_guard` | `body_guard_tau` |
|---|---|---|---|
| 0 · 0 · 0,0 | 2 · 0 · 15,8 | 4 · 0 · 16,0 | 5 · 0 · 17,0 |

Chọn `body_guard_tau`: eval nhấc được khối 5/5, va chạm 0, 14,2 takeover/lượt, hở nhỏ nhất 0,0944 m. Guard điểm bỏ qua bán kính thân tay; guard thân yêu cầu khoảng hở từ tâm thân tới cột gồm cả hai bán kính và biên. Trên tuning, tỷ lệ thành công tăng từ 2/5 lên 4/5 khi thêm thân, và 5/5 khi thêm τ. Tỷ lệ va chạm đều 0/5 nên số này không chứng minh riêng guard thân giảm va chạm.

C2, khối dời 4 cm khi dừng, eval: `replan` 5/5, 20,8 takeover/lượt; `resume` 0/5, 15,0 takeover/lượt. Replan quan sát lại vị trí khối, đổi lại số bước trung bình 435,8 so với 319,0. Detector dùng ngưỡng màu và RGB-D render sạch; sai số kích thước cột có thể khiến khoảng hở tính toán khác thực tế.

## 3. Trao quyền và dữ liệu

TN E trên eval, τ=0,02, biên=0,05 m, expert script:

| Handback | Đích dời | Tới đích/5 | Takeover/lượt | `faults_run_mean` |
|---|---|---:|---:|---:|
| replan | không | 5 | 1,8 | 0,0 |
| replan | có | 5 | 2,0 | 0,0 |
| resume | có | 5 | 2,2 | 0,0 |

Khi đích dời, `resume` cần thêm 0,2 takeover/lượt và 27,2 bước/lượt so với 21,6 của `replan`; cả hai vẫn 5/5. `replan` giữ 2 bước chờ mỗi lần trao quyền để quan sát mới. Nhãn `policy`, `takeover`, `repair`, `hold` được ghi theo bước; đoạn takeover liên tiếp có đầu mút `[start,end)` và trigger để tách làm dữ liệu kiểu LeRobot. Dữ liệu expert script có thể dạy mô hình phụ thuộc vào hành vi của script thay vì người thật.

## 4. Giới hạn

1. Policy là toy VLA có lỗi bơm vào, nên τ chọn ở đây chưa chuyển được sang VLA thật.
2. Detector dựa ngưỡng màu và ảnh sạch; nhiễu, che khuất thực tế có thể làm guard bỏ sót.
3. Operator là expert script, không đo phản ứng hay lỗi của người thật.
4. Độ trễ được đặt theo tick, không đo trên robot; chi phí giữ hai bước khi replan chỉ là mô phỏng.

## Ghi nhận hỗ trợ

Dùng OpenAI Codex để triển khai `solution.py`, chạy test và thí nghiệm, tổng hợp báo cáo. Cần tự kiểm tra và giải thích được code cùng các số đo khi nộp.
- τ được chọn: 0,01; eval 4/5 tới đích, 1/5 va chạm, takeover/lượt 1,2.
- Biên được chọn: 0,05 m; eval 5/5 tới đích, 0/5 va chạm, takeover/lượt 1,6.
