# TASK 09.11C · Notebook production và D19-EXEC

**Trạng thái** `READY_WITH_LIMITATIONS`. Notebook dùng CLI giống Local, với đường dẫn scratch và Drive riêng. Cell setup ghim checkout/version runtime. Cell preflight xuất bằng chứng D19-EXEC. Sau mỗi checkpoint, merge sao chép shard, đối chiếu checksum khi đọc lại rồi ghi marker. Resume truy vấn các marker ở đích bền vững. D19-PARITY giữ phân tích so sánh 12 trial như chẩn đoán. Nền tảng của từng split khóa trước lần thu đầu.

Cổng D19-EXEC còn `NOT_EXECUTED_ON_COLAB`. Có 0 lần nghiệm thu trên Colab CPU, 0 lần nghiệm thu trên Colab GPU và 0 lần kiểm đọc lại trên Drive thật trong TASK PIPE. Số đo local chỉ bao phủ mô phỏng filesystem bền vững và kiểm cú pháp của notebook. Bằng chứng Colab của researcher là đầu vào cho cổng cloud.

[Notebook production](../../../scripts/colab/production_collection.ipynb) · [Quy trình D19 và bộ bằng chứng](../../research/RESEARCHER_DECISION_REGISTER.md#d19--localcolab-runtime-compatibility)
