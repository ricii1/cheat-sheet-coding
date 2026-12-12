# SQL Query Cheat Sheet (PostgreSQL)

## DDL (Mengelola Tabel & Struktur)

### Membuat Tabel Baru (CREATE TABLE)
```sql
CREATE TABLE users (
    id SERIAL PRIMARY KEY,
    name VARCHAR(100) NOT NULL,
    email VARCHAR(150) UNIQUE NOT NULL,
    age INT DEFAULT 18,
    created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
);
```
Penjelasan: Membuat tabel baru beserta tipe data dan constraint (`PRIMARY KEY`, `NOT NULL`, `UNIQUE`, `DEFAULT`). `SERIAL` otomatis membuat angka auto-increment di PostgreSQL.

### Mengubah Struktur Tabel (ALTER TABLE)
```sql
-- Menambah kolom baru
ALTER TABLE users ADD COLUMN phone VARCHAR(20);

-- Mengubah tipe data kolom
ALTER TABLE users ALTER COLUMN age TYPE SMALLINT;

-- Mengganti nama kolom
ALTER TABLE users RENAME COLUMN name TO full_name;

-- Menghapus kolom
ALTER TABLE users DROP COLUMN phone;
```
Penjelasan: Digunakan untuk memodifikasi struktur tabel yang sudah ada tanpa harus menghapus tabelnya.

### Menghapus Tabel atau Isinya (DROP & TRUNCATE)
```sql
-- Menghapus semua data tapi struktur tabel tetap ada (lebih cepat dari DELETE)
TRUNCATE TABLE users RESTART IDENTITY;

-- Menghapus tabel beserta seluruh datanya secara permanen
DROP TABLE IF EXISTS users;
```
Penjelasan: `TRUNCATE` mengosongkan isi tabel dan mereset ID auto-increment, sedangkan `DROP` menghapus tabel sepenuhnya dari database.

## CRUD Dasar (Manipulasi Data)

### Menambah Data (INSERT)
```sql
-- Insert satu baris
INSERT INTO users (name, email, age)
VALUES ('Budi', 'budi@email.com', 25);

-- Insert banyak baris sekaligus
INSERT INTO users (name, email, age)
VALUES 
    ('Ani', 'ani@email.com', 22),
    ('Citra', 'citra@email.com', 28);

-- Insert dan langsung kembalikan data yang baru masuk (khas PostgreSQL)
INSERT INTO users (name, email)
VALUES ('Dedi', 'dedi@email.com')
RETURNING id, created_at;
```
Penjelasan: Menambahkan baris baru ke dalam tabel. `RETURNING` berguna untuk langsung mendapatkan `id` yang baru dibuat tanpa perlu query `SELECT` lagi.

### Mengambil Data (SELECT)
```sql
-- Ambil semua kolom
SELECT * FROM users;

-- Ambil kolom tertentu dengan alias
SELECT name AS nama_lengkap, email FROM users;
```
Penjelasan: Mengambil data dari tabel. Sebaiknya sebutkan nama kolom spesifik di production daripada menggunakan `*` agar query lebih efisien.

### Mengubah Data (UPDATE)
```sql
UPDATE users
SET age = 26, name = 'Budi Santoso'
WHERE id = 1;
```
Penjelasan: Memperbarui data yang sudah ada. **Selalu sertakan `WHERE`**, jika lupa maka seluruh baris di tabel akan ikut berubah.

### Menghapus Data (DELETE)
```sql
DELETE FROM users
WHERE id = 1;
```
Penjelasan: Menghapus baris tertentu dari tabel berdasarkan kondisi `WHERE`.

## Filtering & Pencarian Data

### Operator Perbandingan & Logika
```sql
-- AND, OR, NOT
SELECT * FROM users
WHERE age >= 20 AND (name = 'Budi' OR name = 'Ani');

-- Rentang nilai (BETWEEN)
SELECT * FROM users
WHERE age BETWEEN 20 AND 30;

-- Cocok dengan salah satu nilai dalam daftar (IN)
SELECT * FROM users
WHERE id IN (1, 3, 5);

-- Cek nilai kosong (NULL)
SELECT * FROM users
WHERE email IS NOT NULL;
```
Penjelasan: Menyaring baris data sesuai kriteria. Untuk mengecek `NULL`, selalu gunakan `IS NULL` atau `IS NOT NULL`, bukan `= NULL`.

### Pencarian Teks (LIKE & ILIKE)
```sql
-- Case-sensitive (membedakan huruf besar/kecil)
SELECT * FROM users WHERE name LIKE 'Bu%';

-- Case-insensitive (khusus PostgreSQL, tidak peduli huruf besar/kecil)
SELECT * FROM users WHERE email ILIKE '%@gmail.com';
```
Penjelasan: `%` mewakili nol atau lebih karakter apa saja, sedangkan `_` mewakili tepat satu karakter.

## Sorting, Pagination & Distinct

### Mengurutkan Data (ORDER BY)
```sql
-- Urutkan dari besar ke kecil (DESC), lalu kecil ke besar (ASC)
SELECT * FROM users
ORDER BY age DESC, name ASC;
```
Penjelasan: Mengurutkan hasil query. Default-nya adalah `ASC` (menaik) jika tidak ditulis.

### Membatasi Jumlah Data / Pagination (LIMIT & OFFSET)
```sql
-- Ambil 10 data pertama (Halaman 1)
SELECT * FROM users ORDER BY id LIMIT 10 OFFSET 0;

-- Ambil 10 data berikutnya (Halaman 2)
SELECT * FROM users ORDER BY id LIMIT 10 OFFSET 10;
```
Penjelasan: `LIMIT` membatasi jumlah baris yang ditampilkan, sedangkan `OFFSET` melewati sejumlah baris pertama untuk kebutuhan pagination.

### Menghilangkan Duplikat (DISTINCT)
```sql
SELECT DISTINCT age FROM users;
```
Penjelasan: Menampilkan nilai unik saja tanpa duplikasi pada kolom yang dipilih.

## Fungsi Agregasi & Grouping

### Fungsi Agregasi Dasar
```sql
SELECT 
    COUNT(*) AS total_user,
    AVG(age) AS rata_rata_umur,
    MIN(age) AS termuda,
    MAX(age) AS tertua,
    SUM(age) AS total_umur
FROM users;
```
Penjelasan: Melakukan kalkulasi statistik dari sekumpulan baris menjadi satu nilai ringkasan.

### Pengelompokan Data (GROUP BY & HAVING)
```sql
SELECT role, COUNT(*) AS jumlah_user
FROM users
GROUP BY role
HAVING COUNT(*) > 5;
```
Penjelasan: `GROUP BY` mengelompokkan baris berdasarkan kolom tertentu. `HAVING` digunakan untuk memfilter hasil agregasi (berbeda dengan `WHERE` yang memfilter sebelum dikelompokkan).

## JOIN (Menggabungkan Tabel)

### INNER JOIN
```sql
SELECT orders.id, users.name, orders.total
FROM orders
INNER JOIN users ON orders.user_id = users.id;
```
Penjelasan: Hanya menampilkan data yang memiliki pasangan cocok di kedua tabel (`orders` dan `users`).

### LEFT JOIN
```sql
SELECT users.name, orders.id AS order_id
FROM users
LEFT JOIN orders ON users.id = orders.user_id;
```
Penjelasan: Menampilkan semua data dari tabel kiri (`users`), meskipun tidak memiliki pasangan di tabel kanan (`orders` akan bernilai `NULL`).

### RIGHT JOIN & FULL OUTER JOIN
```sql
-- Semua data dari tabel kanan + yang cocok dari tabel kiri
SELECT users.name, orders.id
FROM users
RIGHT JOIN orders ON users.id = orders.user_id;

-- Semua data dari kedua tabel, baik yang cocok maupun tidak
SELECT users.name, orders.id
FROM users
FULL OUTER JOIN orders ON users.id = orders.user_id;
```
Penjelasan: `RIGHT JOIN` kebalikan dari `LEFT JOIN`, sementara `FULL OUTER JOIN` menggabungkan seluruh baris dari kedua tabel.

## Query Lanjutan

### Kondisi di Dalam Query (CASE WHEN)
```sql
SELECT 
    name,
    age,
    CASE 
        WHEN age < 18 THEN 'Remaja'
        WHEN age BETWEEN 18 AND 59 THEN 'Dewasa'
        ELSE 'Lansia'
    END AS kategori
FROM users;
```
Penjelasan: Berfungsi seperti `if-else` di dalam query SQL untuk membuat kolom kategorisasi dinamis.

### Subquery
```sql
SELECT name, age
FROM users
WHERE age > (SELECT AVG(age) FROM users);
```
Penjelasan: Query di dalam query lain. Contoh di atas mengambil user yang umurnya di atas rata-rata semua user.

### CTE (Common Table Expression / WITH)
```sql
WITH active_users AS (
    SELECT id, name
    FROM users
    WHERE is_active = true
)
SELECT au.name, COUNT(o.id) AS total_order
FROM active_users au
LEFT JOIN orders o ON au.id = o.user_id
GROUP BY au.name;
```
Penjelasan: Membuat tabel sementara yang hanya berlaku selama satu query dijalankan. Jauh lebih rapi dan mudah dibaca dibanding subquery bertumpuk.

### Menggabungkan Hasil Query (UNION)
```sql
-- Menggabungkan hasil dan menghapus duplikat
SELECT email FROM users
UNION
SELECT email FROM subscribers;

-- Menggabungkan semua hasil termasuk duplikat (lebih cepat)
SELECT email FROM users
UNION ALL
SELECT email FROM subscribers;
```
Penjelasan: Menggabungkan baris hasil dari dua query `SELECT` secara vertikal. Jumlah dan tipe data kolom harus sama.

## Index & Transaksi

### Membuat & Menghapus Index
```sql
-- Membuat index untuk mempercepat pencarian
CREATE INDEX idx_users_email ON users(email);

-- Menghapus index
DROP INDEX IF EXISTS idx_users_email;
```
Penjelasan: Index mempercepat query `SELECT` dan `WHERE` pada tabel besar, tetapi sedikit memperlambat proses `INSERT`/`UPDATE`.

### Transaksi Database (BEGIN, COMMIT, ROLLBACK)
```sql
BEGIN;

UPDATE accounts SET balance = balance - 100000 WHERE id = 1;
UPDATE accounts SET balance = balance + 100000 WHERE id = 2;

-- Simpan perubahan secara permanen jika semua berhasil
COMMIT;

-- Atau batalkan semua perubahan di atas jika ada error
-- ROLLBACK;
```
Penjelasan: Memastikan sekumpulan query dijalankan sebagai satu kesatuan (atomic). Jika salah satu gagal, semua perubahan bisa dibatalkan dengan `ROLLBACK`.
