# README — Hướng dẫn viết báo cáo Lab CoppeliaSim

## 1. Mục tiêu
README này giúp bạn viết báo cáo đúng yêu cầu: đầy đủ cấu trúc, rõ ràng, và dễ đạt điểm cao.

---

## 2. Cấu trúc báo cáo

### Trang bìa
- Họ tên
- Lớp / nhóm
- MSSV
- Tên bài
- Ngày thực hiện

---

### 1. Mục tiêu
Mô tả ngắn gọn mục tiêu của bài lab.

---

### 2. Các nhiệm vụ đã thực hiện
- Liệt kê các bài đã làm (bài 1 → bài 6/8) 
Số bài đã làm được 7/7 bài
---

### 3. Môi trường thực hiện
- CoppeliaSim version
- Robot model : UR5 
- Ngôn ngữ (Lua: 1-6 / Python 7) 
- UBUNTU 

---

### 4. Cơ sở lý thuyết
- Hệ tọa độ (local / global)
- Động học thuận (FK)
- Động học nghịch (IK)
Check lecture in wikipedia 
---

### 5. Nội dung thực hiện

#### Format mỗi bài:
- Mục tiêu 
- Các bước thực hiện : comment trong code 
- Code chính
- Kết quả : console va hinh anh 
- Nhận xét
- Câu hỏi kiểm tra : check cau tra loi dua vao 

---

### Ví dụ (Bài 1)

- Sử dụng sim.getObjectPosition
- Sử dụng sim.setObjectPosition
- Chụp ảnh kết quả

---

### 6. Hình ảnh và log
- Screenshot scene
- code (Lua)
- Log console
- Đồ thị nếu có

---

### 7. Kết luận
- Học được gì
- Khó khăn
- Hướng phát triển


---

## 3. Lưu ý quan trọng

- Không nhầm local vs global
- IK có thể fail nếu target ngoài workspace
- Giảm dt để chuyển động mượt

---

## 4. Tip để đạt điểm cao

- Có ảnh minh họa
- Code có comment
- Trả lời đầy đủ câu hỏi
- Viết rõ ràng, sạch sẽ
