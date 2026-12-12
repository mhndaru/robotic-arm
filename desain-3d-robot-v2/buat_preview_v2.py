"""
buat_preview_v2.py - Merakit seluruh komponen V2 menjadi 00_PREVIEW_ROBOT_V2_LENGKAP.stl
dan merender gambar tampilan depan, belakang, serta daftar komponen satuan V2.
"""
import math
import os
import struct

import cv2
import numpy as np

DIR = os.path.dirname(os.path.abspath(__file__))


def baca_stl(nama):
    path = os.path.join(DIR, nama)
    with open(path, "rb") as f:
        _ = f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        dt = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("attr", "<u2")])
        arr = np.frombuffer(f.read(n * 50), dtype=dt)
    return arr["v"].reshape(-1, 3, 3).astype(np.float64)


def tulis_stl(nama, tris):
    path = os.path.join(DIR, nama)
    p0, p1, p2 = tris[:, 0], tris[:, 1], tris[:, 2]
    nv = np.cross(p1 - p0, p2 - p0)
    ln = np.linalg.norm(nv, axis=1, keepdims=True)
    nu = (nv / np.where(ln == 0, 1.0, ln)).astype("<f4")
    dt = np.dtype([("n", "<3f4"), ("v0", "<3f4"), ("v1", "<3f4"), ("v2", "<3f4"), ("attr", "<u2")])
    buf = np.zeros(len(tris), dtype=dt)
    buf["n"], buf["v0"], buf["v1"], buf["v2"] = nu, p0.astype("<f4"), p1.astype("<f4"), p2.astype("<f4")
    with open(path, "wb") as f:
        f.write(f"Preview Rakitan V2 - {nama} (JANGAN DICETAK LANGSUNG)".encode("ascii").ljust(80, b"\0"))
        f.write(struct.pack("<I", len(tris)))
        f.write(buf.tobytes())
    print(f"[OK] Disimpan {nama} ({len(tris)} segitiga)")


def rot_x(tris, deg):
    a = math.radians(deg)
    R = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    return tris @ R.T


def rot_z(tris, deg):
    a = math.radians(deg)
    R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    return tris @ R.T


def norm_pusat_xy_z0(tris):
    t = tris.copy()
    cx = 0.5 * (t[:, :, 0].min() + t[:, :, 0].max())
    cy = 0.5 * (t[:, :, 1].min() + t[:, :, 1].max())
    z0 = t[:, :, 2].min()
    t -= np.array([cx, cy, z0])
    return t


def rakit_v2():
    # Palet warna mengacu pada diagram industri pengguna (BGR):
    BIRU_TUA = (150, 100, 52)
    PUTIH_ABU = (228, 230, 232)
    ORANYE_SENDI = (45, 135, 235)
    ABU_GELAP = (85, 90, 96)

    b01 = baca_stl("B01_Base_Alas_Kotak_dan_Kamera.stl")
    b02 = baca_stl("B02_Base_Kotak_Mesin_Satu_Lubang.stl") + np.array([0.0, 0.0, 6.0])

    # Turret berpusat di (x=0, y=+12, z=57.0); kita putar sedikit 12 deg untuk memamerkan putaran Base Yaw 180 deg!
    yaw_deg = -14.0
    b03_lok = baca_stl("B03_Turret_Drum_Bahu_MG996R.stl")
    p_turret = np.array([0.0, 12.0, 57.0])
    b03 = rot_z(b03_lok, yaw_deg) + p_turret
    p_bahu_lok = np.array([0.0, 0.0, 42.0])  # relatif terhadap p_turret

    # L1 (poros bahu z0=-27 -> geser -27), ayun sedikit ke belakang lalu siku menekuk maju seperti pose foto industri!
    sudut_l1 = 16.0   # sedikit condong ke belakang seperti pose S-curve lengan industri di foto!
    b04_lok = baca_stl("B04_Lengan_Industri_L1_MG996R.stl") - np.array([0.0, 0.0, 27.0])
    b04_di_turret = rot_x(b04_lok, sudut_l1) + p_bahu_lok
    p_siku_lok = rot_x(np.array([[[0.0, 0.0, 110.0]]]), sudut_l1)[0, 0] + p_bahu_lok

    # L2 (poros siku z0=-27 -> geser -27), mengarah maju seperti lengan atas di foto!
    sudut_l2 = -72.0
    b05_lok = baca_stl("B05_Lengan_Industri_L2_MG90S.stl") - np.array([0.0, 0.0, 27.0])
    b05_di_turret = rot_x(b05_lok, sudut_l2) + p_siku_lok
    p_wrist_lok = rot_x(np.array([[[0.0, 0.0, 105.0]]]), sudut_l2)[0, 0] + p_siku_lok

    # B06 (Wrist Pitch + Roll Housing, z0=-20 -> geser -20) + B07 (Flensa Putar) + G01..G05 (Capit Paralel)
    sudut_w = -102.0
    b06_lok = baca_stl("B06_Wrist_Pitch_dan_Rumah_Roll.stl") - np.array([0.0, 0.0, 20.0])
    b07_lok = baca_stl("B07_Flensa_Putar_Gripper.stl") + np.array([0.0, 0.0, 47.0])

    z_grip = 56.0
    g01 = norm_pusat_xy_z0(rot_x(baca_stl("G01_Gripper_Rumah_MG90S.stl"), 180.0)) + np.array([0.0, 0.0, z_grip])
    g02 = norm_pusat_xy_z0(rot_x(baca_stl("G02_Gripper_Rel_Geser.stl"), 90.0)) + np.array([0.0, 0.0, z_grip + 28.0])
    g03 = norm_pusat_xy_z0(baca_stl("G03_Gripper_Roda_Gigi.stl")) + np.array([0.0, 0.0, z_grip + 31.0])

    g04_raw = norm_pusat_xy_z0(baca_stl("G04_Gripper_Batang_Gigi_x2.stl"))
    g04_kiri = g04_raw + np.array([-8.0, -4.0, z_grip + 31.0])
    g04_kanan = rot_z(g04_raw, 180.0) + np.array([8.0, 4.0, z_grip + 31.0])

    g05_kiri_lok = norm_pusat_xy_z0(rot_z(rot_x(baca_stl("G05_Gripper_Jari_Capit_x2.stl"), 90.0), -90.0))
    g05_kiri = g05_kiri_lok + np.array([-16.5, 0.0, z_grip + 47.0])
    g05_kanan = rot_z(g05_kiri_lok, 180.0) + np.array([16.5, 0.0, z_grip + 47.0])

    # Putar seluruh sub-unit roll (B07 + G01..G05) sebesar 18 derajat untuk memperlihatkan fitur Wrist Roll!
    roll_deg = 18.0
    ujung_roll = [rot_z(p, roll_deg) for p in (b07_lok, g01, g02, g03, g04_kiri, g04_kanan, g05_kiri, g05_kanan)]

    b06_di_turret = rot_x(b06_lok, sudut_w) + p_wrist_lok
    ujung_di_turret = [rot_x(p, sudut_w) + p_wrist_lok for p in ujung_roll]

    # Terapkan putaran Turret Yaw ke seluruh bagian di atas turret
    b04 = rot_z(b04_di_turret, yaw_deg) + p_turret
    b05 = rot_z(b05_di_turret, yaw_deg) + p_turret
    b06 = rot_z(b06_di_turret, yaw_deg) + p_turret
    ujung = [rot_z(p, yaw_deg) + p_turret for p in ujung_di_turret]

    daftar = [
        (b01, BIRU_TUA),
        (b02, BIRU_TUA),
        (b03, ORANYE_SENDI),
        (b04, PUTIH_ABU),
        (b05, PUTIH_ABU),
        (b06, BIRU_TUA),
        (ujung[0], ORANYE_SENDI),
        (ujung[1], BIRU_TUA),
        (ujung[2], (165, 170, 175)),
        (ujung[3], ORANYE_SENDI),
        (ujung[4], ABU_GELAP),
        (ujung[5], ABU_GELAP),
        (ujung[6], (60, 65, 70)),
        (ujung[7], (60, 65, 70)),
    ]
    tulis_stl("00_PREVIEW_ROBOT_V2_LENGKAP.stl", np.concatenate([d[0] for d in daftar], axis=0))
    return daftar


def render_cepat(parts_cols, w=530, h=560, az_deg=-38, el_deg=23):
    """Z-buffer / painter render dengan pencahayaan kontras ala diagram teknis."""
    img = np.full((h, w, 3), 247, dtype=np.uint8)
    az, el = math.radians(az_deg), math.radians(el_deg)
    all_t = np.concatenate([p[0] for p in parts_cols], axis=0)
    cols = np.concatenate([np.tile(p[1], (len(p[0]), 1)) for p in parts_cols], axis=0).astype(np.float64)

    pusat = 0.5 * (all_t.reshape(-1, 3).min(0) + all_t.reshape(-1, 3).max(0))
    p = all_t - pusat
    x, y, z = p[..., 0], p[..., 1], p[..., 2]
    xs = x * math.cos(az) - y * math.sin(az)
    ys = -(z * math.cos(el) - (x * math.sin(az) + y * math.cos(az)) * math.sin(el))
    zs = x * math.sin(az) * math.cos(el) + y * math.cos(az) * math.cos(el) + z * math.sin(el)

    span = max(xs.max() - xs.min(), ys.max() - ys.min(), 1e-6)
    skala = min(w * 0.84, (h - 65) * 0.84) / span
    cx = w / 2.0 - 0.5 * (xs.min() + xs.max()) * skala
    cy = (h + 32) / 2.0 - 0.5 * (ys.min() + ys.max()) * skala
    px = (xs * skala + cx).astype(np.int32)
    py = (ys * skala + cy).astype(np.int32)

    v0, v1, v2 = all_t[:, 0], all_t[:, 1], all_t[:, 2]
    nrm = np.cross(v1 - v0, v2 - v0)
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm = nrm / np.where(ln == 0, 1.0, ln)
    cam_dir = np.array([math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el)])
    # Backface culling pada mesh tertutup mempercepat render 2x lipat!
    hadap_kamera = (nrm @ cam_dir) > -0.15
    px, py, zs, nrm, cols = px[hadap_kamera], py[hadap_kamera], zs[hadap_kamera], nrm[hadap_kamera], cols[hadap_kamera]

    cahaya = cam_dir * 0.60 + np.array([0.2, -0.2, 0.85]) * 0.60
    cahaya /= np.linalg.norm(cahaya)
    terang = 0.36 + 0.64 * np.clip(nrm @ cahaya, 0.0, 1.0)

    for idx in np.argsort(zs.mean(axis=1)):
        pts2 = np.column_stack([px[idx], py[idx]])
        warna = tuple(int(min(255, c)) for c in (cols[idx] * terang[idx]))
        cv2.fillConvexPoly(img, pts2, warna, lineType=cv2.LINE_AA)
    return img


if __name__ == "__main__":
    daftar = rakit_v2()
    depan = render_cepat(daftar, w=530, h=560, az_deg=-42, el_deg=22)
    belakang = render_cepat(daftar, w=530, h=560, az_deg=138, el_deg=24)

    cv2.putText(depan, "Versi 2 - Tampak Depan (Gaya Lengan Industri)", (14, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.56, (25, 25, 25), 2, cv2.LINE_AA)
    cv2.putText(depan, "Sendi Drum Bulat (Ayun 180°) + Wrist Roll + Capit Paralel", (14, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.43, (80, 80, 80), 1, cv2.LINE_AA)

    cv2.putText(belakang, "Versi 2 - Tampak Belakang (Kotak Mesin + Kamera)", (14, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (25, 25, 25), 2, cv2.LINE_AA)
    cv2.putText(belakang, "1 Lubang Kabel USB/Power + Dek Datar Webcam USB", (14, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.43, (80, 80, 80), 1, cv2.LINE_AA)

    cv2.rectangle(depan, (0, 0), (529, 559), (205, 205, 205), 1)
    cv2.rectangle(belakang, (0, 0), (529, 559), (205, 205, 205), 1)
    cv2.imwrite(os.path.join(DIR, "preview_robot_v2_utuh.png"), np.hstack([depan, belakang]))

    # Render juga 6 part utama V2 agar detail drum bulat & wrist roll terlihat jelas
    satuan = [
        ("B01_Base_Alas_Kotak_dan_Kamera.stl",   "B01. Alas Persegi + Dek Webcam", (150, 100, 52), 135, 34),
        ("B02_Base_Kotak_Mesin_Satu_Lubang.stl", "B02. Kotak Mesin + 1 Lubang Kabel", (150, 100, 52), 135, 28),
        ("B03_Turret_Drum_Bahu_MG996R.stl",      "B03. Turret + Drum Bulat Bahu", (45, 135, 235), 42, 24),
        ("B04_Lengan_Industri_L1_MG996R.stl",    "B04. Lengan L1 (Drum Bulat Ø52)", (215, 218, 222), 45, 22),
        ("B05_Lengan_Industri_L2_MG90S.stl",     "B05. Lengan L2 (Drum Bulat Ø38)", (215, 218, 222), 45, 22),
        ("B06_Wrist_Pitch_dan_Rumah_Roll.stl",   "B06. Wrist Pitch + Rumah Roll 180°", (150, 100, 52), 42, 26),
    ]
    kartu = []
    for fn, jdl, col, az, el in satuan:
        im = render_cepat([(baca_stl(fn), col)], w=350, h=290, az_deg=az, el_deg=el)
        cv2.putText(im, jdl, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (25, 25, 25), 2, cv2.LINE_AA)
        cv2.rectangle(im, (0, 0), (349, 289), (205, 205, 205), 1)
        kartu.append(im)
    cv2.imwrite(os.path.join(DIR, "preview_v2_semua_part.png"),
                np.vstack([np.hstack(kartu[:3]), np.hstack(kartu[3:])]))
    print("[OK] Render V2 selesai!")
