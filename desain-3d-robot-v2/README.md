# Desain 3D Versi 2 — Gaya Lengan Industri (Sendi Drum Bulat + Wrist Roll)

Folder ini adalah **Versi 2** yang mengikuti bentuk anatomi lengan industri pada `robotic-arm-structure-parts-joints-anatomy-02-diagram.jpg` (**tanpa menghapus atau mengubah Versi 1** di `~/desain-3d-robot/`).

### Keunggulan Versi 2 Dibanding Versi 1:
1. **Kepala Sendi Berbentuk Drum Silinder Bulat (`Ø52–54 mm` & `Ø38–40 mm`):**  
   Atap garpu setiap lengan dibuat melengkung konsentris mengelilingi drum bulat di bawahnya—**tidak ada sudut kotak yang mentok**, sehingga Bahu, Siku, dan Pergelangan bebas mengayun hampir **180° penuh**!
2. **Kotak Base Persegi Industri (`136 × 136 mm` + flensa baut sudut):**  
   Ruang dalam muat untuk **ESP32 + PCA9685 + kabel daya**, dilengkapi **1 lubang jendela kabel belakang (`36 × 20 mm`)** dan **dek datar webcam USB** yang menyatu di ekor belakang.
3. **Mendukung 6 Servo (*Wrist Roll* Pemutar Capit 180°) SEKALIGUS 5 Servo:**  
   - **Mode 6 Servo (seperti foto baru):** Pasang 1× `MG90S` di dalam `B06_Wrist_Pitch_dan_Rumah_Roll.stl` → capit bisa **berputar memelintir 180°** menyesuaikan kemiringan posisi kotak di meja!
   - **Mode 5 Servo (lebih hemat):** Tidak perlu beli servo ke-6, cukup pasang 2 baut `M3` pada lubang pengunci samping `B06 ↔ B07` agar capit terkunci lurus.

---

## 1. File Preview Bentuk Utuh (Buka di `https://3dviewer.net`)
- **`00_PREVIEW_ROBOT_V2_LENGKAP.stl`** *(Khusus dilihat & diputar 360° — JANGAN kirim file `00_PREVIEW...` ke tukang cetak!)*

---

## 2. Daftar File `.STL` Siap Cetak (Semua Muat Printer Standar `220 × 220 mm`)

| File STL | Cetak | Fungsi & Komponen | Ukuran Fisik (`mm`) | Berat PLA+ |
|---|---:|---|---|---:|
| `B01_Base_Alas_Kotak_dan_Kamera.stl` | **1×** | Flensa dasar persegi + standoff ESP32/PCA9685 + dek datar webcam di belakang | `156 × 192 × 12` | ~77 g |
| `B02_Base_Kotak_Mesin_Satu_Lubang.stl` | **1×** | Kotak mesin persegi + kerah bundar turret + **1 lubang kabel belakang** + sumur **MG996R #1 (Base Yaw 180°)** | `136 × 141 × 50` | ~101 g |
| `B03_Turret_Drum_Bahu_MG996R.stl` | **1×** | Meja putar bundar + **Drum Bulat Bahu** (**MG996R #2**) | `98 × 98 × 68` | ~74 g |
| `B04_Lengan_Industri_L1_MG996R.stl` | **1×** | Lengan bawah balok industri (`L1 = 11.0 cm`) + pipi drum bulat + **Drum Bulat Siku** (**MG996R #3**) | `61 × 54 × 163` | ~87 g |
| `B05_Lengan_Industri_L2_MG90S.stl` | **1×** | Lengan atas balok industri (`L2 = 10.5 cm`) + pipi drum bulat + **Drum Bulat Pergelangan** (**MG90S #1**) | `61 × 54 × 148` | ~65 g |
| `B06_Wrist_Pitch_dan_Rumah_Roll.stl` | **1×** | Garpu angguk pergelangan + tabung rumah **MG90S #2 (Wrist Roll 180°)** | `43 × 46 × 66` | ~22 g |
| `B07_Flensa_Putar_Gripper.stl` | **1×** | Piringan putar capit → pelat 4 baut M3 `32 × 20 mm` penyambung capit paralel | `54 × 46 × 9` | ~7 g |
| `G01_Gripper_Rumah_MG90S.stl` | **1×** | Rumah servo **MG90S #3 (Capit Paralel)** | `54 × 34 × 28` | ~12 g |
| `G02_Gripper_Rel_Geser.stl` | **1×** | Rel geser paralel capit (`60 mm`) | `60 × 15.5 × 40` | ~10 g |
| `G03_Gripper_Roda_Gigi.stl` | **1×** | Roda gigi (*spur gear*) capit | `18.2 × 18.2 × 6.2` | ~1 g |
| `G04_Gripper_Batang_Gigi_x2.stl` | **2×** | Batang gigi geser *(cetak 2 buah!)* | `36.7 × 26 × 36.5` | ~8 g |
| `G05_Gripper_Jari_Capit_x2.stl` | **2×** | Jari penjepit kotak *(cetak 2 buah!)* | `36.5 × 49 × 13` | ~10 g |
| `B08_Dudukan_Datar_Webcam_Tiang.stl` | *(Opsional)* | Pelat datar webcam tambahan di atas pipa PVC 1/2" | `76 × 60 × 31` | ~16 g |

---

## 3. Ukuran Panjang Antar-Sendi (Sama dengan Kode Simulasi)
- **Putaran Pangkal (`Base Yaw`):** **180° kiri–kanan**
- **Tinggi Poros Bahu dari Meja (`TINGGI_BAHU`):** **9,9 cm** (`99,5 mm`)
- **Bahu → Siku (`L1`):** **11,0 cm** (`110 mm`) — bebas mengayun depan-belakang tanpa sudut mentok
- **Siku → Pergelangan (`L2`):** **10,5 cm** (`105 mm`)
- **Pergelangan → Tengah Jepitan Capit (`L3`):** **~11,5 cm** (dengan modul *Wrist Roll* `B06 + B07`), tinggi tegak total ~46 cm.
