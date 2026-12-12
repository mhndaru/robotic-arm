## Daftar File `.STL` Siap Cetak — Versi 2 (Dudukan Kamera di Atas Pangkal Capit)

> **Catatan:** File `00_PREVIEW_ROBOT_V2_LENGKAP.stl` hanya untuk dilihat utuh di `https://3dviewer.net` — **JANGAN** dikirim ke tukang cetak 3D. Kirimkan **12 file satuan** di bawah ini:

| File STL | Cetak | Fungsi & Komponen | Ukuran Fisik (`mm`) | Berat PLA+ |
|---|---:|---|---|---:|
| `B01_Base_Alas_Kotak.stl` | **1×** | Flensa dasar persegi + standoff M3 ESP32 & PCA9685 | `156 × 156 × 12` | ~77 g |
| `B02_Base_Kotak_Mesin_Satu_Lubang.stl` | **1×** | Kotak mesin persegi + kerah bundar turret + **1 lubang kabel belakang** + sumur **MG996R #1 (Base Yaw 180°)** | `136 × 141 × 50` | ~101 g |
| `B03_Turret_Drum_Bahu_MG996R.stl` | **1×** | Meja putar bundar + **Drum Bulat Bahu** (**MG996R #2**) | `98 × 98 × 68` | ~74 g |
| `B04_Lengan_Industri_L1_MG996R.stl` | **1×** | Lengan bawah balok industri (`L1 = 11.0 cm`) + pipi drum bulat + **Drum Bulat Siku** (**MG996R #3**) | `61 × 54 × 163` | ~87 g |
| `B05_Lengan_Industri_L2_MG90S.stl` | **1×** | Lengan atas balok industri (`L2 = 10.5 cm`) + pipi drum bulat + **Drum Bulat Pergelangan** (**MG90S #1**) | `61 × 54 × 151` | ~60 g |
| `B06_Wrist_Pitch_dan_Dudukan_Kamera.stl` | **1×** | Garpu pergelangan + rumah **MG90S #2 (Wrist Roll 180°)** + **pelat datar kamera (`50 × 40 mm`)** tepat di atas pangkal capit | `50 × 52 × 76` | ~30 g |
| `B07_Flensa_Putar_Gripper.stl` | **1×** | Piringan putar capit → pelat 4 baut M3 `32 × 20 mm` penyambung capit paralel | `54 × 46 × 9` | ~7 g |
| `G01_Gripper_Rumah_MG90S.stl` | **1×** | Rumah servo **MG90S #3 (Capit Paralel)** | `54 × 34 × 28` | ~12 g |
| `G02_Gripper_Rel_Geser.stl` | **1×** | Rel geser paralel capit (`60 mm`) | `60 × 15.5 × 40` | ~10 g |
| `G03_Gripper_Roda_Gigi.stl` | **1×** | Roda gigi (*spur gear*) capit | `18.2 × 18.2 × 6.2` | ~1 g |
| `G04_Gripper_Batang_Gigi_x2.stl` | **2×** | Batang gigi geser *(cetak 2 buah!)* | `36.7 × 26 × 36.5` | ~8 g |
| `G05_Gripper_Jari_Capit_x2.stl` | **2×** | Jari penjepit kotak *(cetak 2 buah!)* | `36.5 × 49 × 13` | ~10 g |

---

## Ukuran Panjang Antar-Sendi
- **Putaran Pangkal (`Base Yaw`):** **180° kiri–kanan**
- **Tinggi Poros Bahu dari Meja (`TINGGI_BAHU`):** **9,9 cm** (`99,5 mm`)
- **Bahu → Siku (`L1`):** **11,0 cm** (`110 mm`)
- **Siku → Pergelangan (`L2`):** **10,5 cm** (`105 mm`)
- **Pergelangan → Tengah Jepitan Capit (`L3`):** **~11,5 cm** (posisi pelat datar kamera berada tepat di atas punggung `B06`, sekitar `8–9 cm` di belakang ujung jari capit).
