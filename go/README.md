# Cheat Sheet Go

Rangkuman dasar Go dari inisialisasi variabel, alur program, hingga struktur data.

## Daftar Isi

- [Menjalankan Program](#menjalankan-program)
- [Inisialisasi Variabel](#inisialisasi-variabel)
  - [Memilih Cara Inisialisasi](#memilih-cara-inisialisasi)
- [Konstanta](#konstanta)
- [Tipe Data Dasar](#tipe-data-dasar)
- [Konversi Tipe Data](#konversi-tipe-data)
- [Operator](#operator)
- [Percabangan](#percabangan)
- [Perulangan](#perulangan)
- [Fungsi](#fungsi)
- [Pointer](#pointer)
- [Array](#array)
- [Slice](#slice)
- [Map](#map)
- [Struct dan Method](#struct-dan-method)
- [Stack dan Queue](#stack-dan-queue)
- [Ringkasan Struktur Data](#ringkasan-struktur-data)

## Menjalankan Program

Buat module untuk proyek baru, lalu buat file `main.go`.

```sh
mkdir belajar-go
cd belajar-go
go mod init contoh/belajar-go
```

```go
package main

import "fmt"

func main() {
	fmt.Println("Halo, Go!")
}
```

```sh
go run .              # Menjalankan program
go build -o belajar   # Membuat executable
go fmt ./...          # Merapikan format kode
```

Contoh berikut adalah potongan kode. Letakkan pernyataan di dalam `func main()`, deklarasikan fungsi dan method di tingkat package, serta tambahkan import yang digunakan. Variabel lokal dan import harus dipakai agar program bisa dikompilasi.

## Inisialisasi Variabel

Gunakan `var` untuk deklarasi dengan tipe eksplisit atau tipe yang disimpulkan dari nilai awal.

```go
var nama string = "Budi"
var umur = 20
var aktif bool

fmt.Println(nama, umur, aktif) // Budi 20 false
```

Di dalam fungsi, gunakan `:=` untuk deklarasi singkat. Gunakan `=` untuk mengubah nilai variabel yang sudah ada.

```go
nama := "Budi"
nama = "Siti"

x, y := 10, 20
x, z := 30, 40 // Boleh: z adalah variabel baru pada scope ini
x, y = y, x    // Menukar nilai

fmt.Println(nama, x, y, z) // Siti 20 30 40
```

`:=` harus memperkenalkan minimal satu variabel baru pada scope yang sama dan tidak bisa digunakan di tingkat package.

## Memilih Cara Inisialisasi

Di Go, deklarasi variabel, `make`, dan `new` punya kegunaan berbeda:

| Cara | Kegunaan | Hasil |
| --- | --- | --- |
| `var` atau `:=` | Mendeklarasikan variabel dengan zero value atau nilai awal | Nilai bertipe yang dideklarasikan |
| `make` | Menyiapkan slice, map, atau channel agar siap dipakai | Nilai yang sudah diinisialisasi, bukan pointer |
| `new` | Mengalokasikan zero value untuk suatu tipe | Pointer ke nilai tersebut |

Slice bisa langsung dibuat dengan literal atau disiapkan memakai `make`. Untuk slice, argumennya adalah panjang dan kapasitas opsional.

```go
daftar := []string{"Go", "Rust"} // Slice langsung berisi nilai
skor := make([]int, 3)            // Slice panjang 3, isi awal [0 0 0]
buffer := make([]byte, 0, 64)     // Slice kosong dengan kapasitas 64

daftar = append(daftar, "Python")
skor[0] = 100 // Bisa ditulis karena panjangnya 3
buffer = append(buffer, 'G')

fmt.Println(daftar, skor, buffer)
```

Map dapat dibuat dengan literal atau `make`. Map `nil` aman dibaca, tetapi harus diinisialisasi sebelum diberi nilai.

```go
umur := map[string]int{"Budi": 20}
skorMap := make(map[string]int)
skorMap["Go"] = 100

var belumSiap map[string]int
fmt.Println(belumSiap["Go"]) // 0; membaca map nil aman
// belumSiap["Go"] = 100     // Panic: map nil belum bisa ditulisi
```

`new(T)` mengembalikan `*T`, yaitu pointer ke zero value bertipe `T`. Biasanya `var` lebih sederhana untuk nilai biasa.

```go
angka := new(int)
*angka = 10

fmt.Println(*angka) // 10
```

Pilih `var` atau `:=` untuk nilai biasa, literal untuk koleksi dengan isi awal, dan `make` saat membutuhkan slice, map, atau channel siap dipakai. `make` tidak membuat pointer; gunakan `new` hanya ketika memang membutuhkan pointer ke zero value.

Variabel tanpa nilai awal mendapat *zero value*:

| Tipe | Zero value |
| --- | --- |
| Angka | `0` |
| `bool` | `false` |
| `string` | `""` |
| Pointer, slice, map, channel, fungsi, interface | `nil` |
| Array dan struct | Setiap elemennya mendapat zero value |

## Konstanta

`const` menyimpan nilai yang tidak dapat diubah. `iota` membantu membuat urutan konstanta dalam satu blok.

```go
const aplikasi = "Belajar Go"
const pi = 3.14159

const (
	Menunggu = iota // 0
	Berjalan        // 1
	Selesai         // 2
)

fmt.Println(aplikasi, pi, Menunggu, Berjalan, Selesai)
```

## Tipe Data Dasar

| Tipe | Kegunaan | Contoh |
| --- | --- | --- |
| `bool` | Nilai benar atau salah | `true` |
| `string` | Teks, bersifat immutable | `"Halo"` |
| `int`, `int8`, `int16`, `int32`, `int64` | Bilangan bulat bertanda | `-10` |
| `uint`, `uint8`, `uint16`, `uint32`, `uint64` | Bilangan bulat tanpa tanda | `10` |
| `float32`, `float64` | Bilangan desimal | `3.14` |
| `complex64`, `complex128` | Bilangan kompleks | `2 + 3i` |
| `byte` | Alias `uint8`, satu byte | `'A'` |
| `rune` | Alias `int32`, satu code point Unicode | `'世'` |

Ukuran `int` dan `uint` bergantung pada arsitektur, yaitu 32 atau 64 bit.

```go
teks := "Go世"
fmt.Println(len(teks))         // 5 byte
fmt.Println(len([]rune(teks))) // 3 code point, bukan selalu 3 karakter visual
fmt.Printf("%T\n", teks)       // string
```

## Konversi Tipe Data

Konversi angka dilakukan secara eksplisit. Konversi float ke integer membuang bagian pecahan.

```go
jumlah := 10
rasio := float64(jumlah) / 4
bulat := int(rasio)

fmt.Println(rasio, bulat) // 2.5 2
```

Gunakan package `strconv` untuk mengubah angka menjadi teks atau sebaliknya.

```go
teks := strconv.Itoa(123)
angka, err := strconv.Atoi("456")
if err != nil {
	fmt.Println("Konversi gagal:", err)
	return
}

fmt.Println(teks, angka) // 123 456
```

`string(65)` menghasilkan `"A"`, bukan `"65"`. Gunakan `strconv.Itoa(65)` untuk mendapatkan teks angka.

## Operator

| Kelompok | Operator | Contoh |
| --- | --- | --- |
| Aritmetika | `+`, `-`, `*`, `/`, `%` | `10 % 3 == 1` |
| Perbandingan | `==`, `!=`, `<`, `>`, `<=`, `>=` | `umur >= 17` |
| Logika | `&&`, `\|\|`, `!` | `aktif && umur >= 17` |
| Penugasan | `=`, `+=`, `-=`, `*=`, `/=`, `%=` | `jumlah += 2` |
| Increment/decrement | `++`, `--` | `jumlah++` |

Pembagian dua integer menghasilkan integer: `5 / 2` bernilai `2`. `++` dan `--` adalah pernyataan tersendiri, sehingga tidak bisa ditulis sebagai `hasil := jumlah++`.

## Percabangan

### If dan Else

Kondisi harus bertipe `bool` dan tidak perlu dibungkus tanda kurung.

```go
nilai := 85
if nilai >= 80 {
	fmt.Println("A")
} else if nilai >= 70 {
	fmt.Println("B")
} else {
	fmt.Println("C")
}
```

### Switch

`switch` tidak memerlukan `break` di akhir setiap `case`; secara default hanya case yang cocok yang dijalankan.

```go
hari := "Sabtu"
switch hari {
case "Sabtu", "Minggu":
	fmt.Println("Libur")
default:
	fmt.Println("Hari kerja")
}
```

## Perulangan

Go menggunakan `for` untuk perulangan biasa, perulangan dengan kondisi, dan perulangan tanpa batas.

```go
for i := 0; i < 3; i++ {
	fmt.Println(i) // 0, 1, 2
}

n := 3
for n > 0 {
	fmt.Println(n) // 3, 2, 1
	n--
}

for {
	fmt.Println("Berjalan sekali")
	break
}
```

Gunakan `range` untuk menelusuri koleksi. `_` mengabaikan nilai yang tidak diperlukan.

```go
angka := []int{10, 20, 30}
for indeks, nilai := range angka {
	fmt.Println(indeks, nilai)
}

for _, nilai := range angka {
	if nilai == 20 {
		continue // Lewati iterasi ini
	}
	fmt.Println(nilai) // 10, 30
}
```

`range` pada string menghasilkan indeks byte dan nilai `rune`. Nilai elemen hasil `range` merupakan salinan; gunakan `angka[indeks] = ...` untuk mengubah elemen slice.

## Fungsi

Fungsi dapat memiliki parameter dan lebih dari satu nilai kembalian. Pola `(hasil, error)` umum digunakan untuk operasi yang dapat gagal.

```go
func tambah(a, b int) int {
	return a + b
}

func bagi(a, b float64) (float64, error) {
	if b == 0 {
		return 0, fmt.Errorf("pembagi tidak boleh nol")
	}
	return a / b, nil
}
```

Pemanggilan di dalam `main`:

```go
fmt.Println(tambah(2, 3)) // 5

hasil, err := bagi(10, 2)
if err != nil {
	fmt.Println(err)
	return
}
fmt.Println(hasil) // 5
```

## Pointer

Pointer menyimpan alamat suatu nilai. `&` mengambil alamat, sedangkan `*` mengakses nilai pada alamat tersebut.

```go
angka := 10
alamat := &angka
*alamat = 20

fmt.Println(angka) // 20
```

Go mengirim argumen fungsi sebagai salinan. Mengirim pointer memungkinkan fungsi mengubah nilai yang ditunjuk. Zero value pointer adalah `nil`; dereference pointer `nil` menyebabkan panic.

## Array

Array memiliki panjang tetap. Panjang merupakan bagian dari tipe: `[3]int` berbeda dari `[4]int`.

```go
var kosong [3]int
angka := [3]int{10, 20, 30}
otomatis := [...]string{"Go", "Python"}

angka[0] = 99
salinan := angka
salinan[0] = 1 // Tidak mengubah angka

fmt.Println(kosong)          // [0 0 0]
fmt.Println(angka, salinan)  // [99 20 30] [1 20 30]
fmt.Println(len(otomatis))   // 2
```

Indeks dimulai dari `0`. Mengakses indeks di luar batas menyebabkan panic saat runtime; indeks konstan yang jelas di luar batas ditolak saat kompilasi.

## Slice

Slice adalah tampilan ke sebagian atau seluruh array yang mendasarinya. Panjangnya dapat berubah melalui operasi seperti `append`.

```go
angka := []int{10, 20, 30}
angka = append(angka, 40, 50)

fmt.Println(angka[0])   // 10
fmt.Println(angka[1:3]) // [20 30], batas akhir tidak disertakan
fmt.Println(len(angka)) // 5

buffer := make([]int, 2, 5) // Panjang 2, kapasitas 5
fmt.Println(buffer, len(buffer), cap(buffer)) // [0 0] 2 5
```

`len` adalah jumlah elemen yang dapat diakses, sedangkan `cap` adalah kapasitas dari awal slice pada array yang mendasarinya. Selalu simpan hasil `append`, karena operasi ini dapat mengalokasikan array baru.

### Berbagi Data dan Menyalin Slice

```go
asal := []int{10, 20, 30}
bagian := asal[:2]
bagian[0] = 99
fmt.Println(asal) // [99 20 30], array yang mendasarinya sama

salinan := make([]int, len(asal))
copy(salinan, asal)
salinan[0] = 1
fmt.Println(asal, salinan) // [99 20 30] [1 20 30]
```

`copy` menyalin sebanyak nilai terkecil dari panjang tujuan dan sumber. Untuk elemen berupa pointer, map, atau slice, penyalinan ini tidak ikut menduplikasi data yang dirujuk.

### Menghapus Elemen

```go
angka := []int{10, 20, 30, 40}
indeks := 1
angka = append(angka[:indeks], angka[indeks+1:]...)

fmt.Println(angka) // [10 30 40]
```

Cara ini mempertahankan urutan dan dapat mengubah array yang juga dipakai slice lain. Pastikan indeks valid. Slice `nil` memiliki panjang `0` dan tetap bisa menerima `append`.

## Map

Map menyimpan pasangan key-value. Key harus bertipe yang bisa dibandingkan dengan `==`, seperti string atau integer; slice, map, dan fungsi tidak bisa menjadi key.

```go
umur := map[string]int{
	"Budi": 20,
	"Siti": 21,
}

umur["Andi"] = 22 // Menambah
umur["Budi"] = 23 // Mengubah

nilai, ada := umur["Siti"]
fmt.Println(nilai, ada) // 21 true

nilai, ada = umur["Rina"]
fmt.Println(nilai, ada) // 0 false

delete(umur, "Andi")
fmt.Println(len(umur)) // 2

for nama, usia := range umur {
	fmt.Println(nama, usia)
}
```

Urutan iterasi map tidak dijamin. Membaca key yang tidak ada menghasilkan zero value; gunakan hasil kedua (`ada`) untuk membedakannya dari nilai yang memang nol.

```go
var belumDibuat map[string]int // nil, bisa dibaca tetapi tidak bisa ditulisi
fmt.Println(belumDibuat["Go"]) // 0

skor := make(map[string]int)
skor["Go"] = 100
fmt.Println(skor["Go"]) // 100
```

Penugasan map ke variabel lain tetap merujuk data map yang sama. Penulisan ke map `nil` menyebabkan panic.

## Struct dan Method

Struct mengelompokkan field dengan tipe yang dapat berbeda. Method adalah fungsi yang terikat pada suatu tipe.

```go
type Mahasiswa struct {
	Nama  string
	Umur  int
	Nilai []int
}

func (m Mahasiswa) Perkenalan() string {
	return "Halo, saya " + m.Nama
}

func (m *Mahasiswa) UlangTahun() {
	m.Umur++
}
```

Pemakaian di dalam `main`:

```go
mhs := Mahasiswa{
	Nama:  "Budi",
	Umur:  20,
	Nilai: []int{80, 90},
}

mhs.UlangTahun()
fmt.Println(mhs.Nama, mhs.Umur) // Budi 21
fmt.Println(mhs.Perkenalan())   // Halo, saya Budi

daftar := []Mahasiswa{mhs, {Nama: "Siti", Umur: 19}}
fmt.Println(daftar[1].Nama) // Siti
```

Receiver `Mahasiswa` menerima salinan struct; receiver `*Mahasiswa` dapat mengubah struct asal. Penyalinan struct tetap berbagi data yang dirujuk oleh field slice, map, atau pointer. Nama tipe, field, dan method yang diawali huruf kapital dapat diakses dari package lain.

## Stack dan Queue

Slice bisa digunakan untuk membuat struktur data sederhana. Selalu periksa panjang sebelum mengambil elemen.

### Stack (LIFO)

Elemen terakhir masuk menjadi elemen pertama keluar, seperti tumpukan piring.

```go
stack := []int{}
stack = append(stack, 10) // Push
stack = append(stack, 20)

if len(stack) > 0 {
	terakhir := len(stack) - 1
	nilai := stack[terakhir]
	stack = stack[:terakhir] // Pop
	fmt.Println(nilai)      // 20
}
```

### Queue (FIFO)

Elemen pertama masuk menjadi elemen pertama keluar, seperti antrean loket.

```go
queue := []string{}
queue = append(queue, "Budi") // Enqueue
queue = append(queue, "Siti")

if len(queue) > 0 {
	nama := queue[0]
	queue[0] = ""     // Lepaskan referensi string yang sudah diambil
	queue = queue[1:] // Dequeue
	fmt.Println(nama) // Budi
}
```

Queue berbasis slice ini cukup untuk contoh sederhana. Slice hasil pemotongan masih bisa menahan array lama di memori; untuk antrean yang terus berjalan, pertimbangkan circular buffer. Saat menghapus elemen yang mengandung referensi dari stack atau slice, kosongkan slot yang dilepas bila retensi memori menjadi masalah.

## Ringkasan Struktur Data

| Struktur | Sifat | Contoh penggunaan |
| --- | --- | --- |
| Array | Panjang tetap, elemen satu tipe, disalin saat assignment | Koordinat `[3]float64` |
| Slice | Panjang fleksibel, dapat berbagi array | Daftar nilai `[]int` |
| Map | Pasangan key-value, urutan tidak dijamin | Skor berdasarkan nama `map[string]int` |
| Struct | Kumpulan field dengan tipe berbeda | Data `Mahasiswa` |
| Stack | LIFO, bisa memakai slice | Riwayat undo |
| Queue | FIFO, bisa memakai slice | Antrean pekerjaan |

Array, slice, map, dan struct didukung langsung oleh bahasa Go. Stack dan queue pada contoh di atas dibangun dengan operasi slice.
