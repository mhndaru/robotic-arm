"""
buat_robot_v2.py - Desain 3D Versi 2 (Gaya Lengan Industri dengan Sendi Drum Bulat + Wrist Roll)

Mengikuti referensi robotic-arm-structure-parts-joints-anatomy-02-diagram.jpg:
  - Kotak Base persegi bergaya industri (ESP32 + PCA9685 di dalam, 1 lubang kabel belakang, dek datar kamera)
  - Turret bundar berputar 180° (MG996R #1)
  - Semua kepala sendi (Bahu, Siku, Pergelangan) berbentuk DRUM SILINDER BULAT + cincin hub dekoratif,
    dan atap garpu melengkung konsentris sehingga tiap sendi bebas mengayun ~180° tanpa sudut kotak mentok!
  - Tambahan Sendi ke-6 opsional: Pemutar Capit 180° (Wrist Roll - MG90S #2) sebelum Parallel Gripper (MG90S #3).
    (Bisa juga dikunci dengan 2 baut M3 bila hanya ingin memakai 5 servo!)
"""
import collections
import math
import os
import struct
import time

import numpy as np

OUT_DIR = os.path.dirname(os.path.abspath(__file__))


# ===================== Primitif SDF =====================

def smin(a, b, k=4.0):
    h = np.clip(0.5 + 0.5 * (b - a) / k, 0.0, 1.0)
    return b * (1.0 - h) + a * h - k * h * (1.0 - h)


def union(*args):
    res = args[0]
    for a in args[1:]:
        res = np.minimum(res, a)
    return res


def diff(a, *cuts):
    res = a
    for c in cuts:
        res = np.maximum(res, -c)
    return res


def sd_box(x, y, z, hx, hy, hz, r=0.0):
    qx = np.abs(x) - (hx - r)
    qy = np.abs(y) - (hy - r)
    qz = np.abs(z) - (hz - r)
    luar = np.sqrt(np.maximum(qx, 0.0) ** 2 + np.maximum(qy, 0.0) ** 2 + np.maximum(qz, 0.0) ** 2)
    dalam = np.minimum(np.maximum(qx, np.maximum(qy, qz)), 0.0)
    return luar + dalam - r


def sd_cyl_z(x, y, z, r, z0, z1):
    d_rad = np.sqrt(x * x + y * y) - r
    zc = 0.5 * (z0 + z1)
    hz = 0.5 * (z1 - z0)
    d_z = np.abs(z - zc) - hz
    return np.sqrt(np.maximum(d_rad, 0.0) ** 2 + np.maximum(d_z, 0.0) ** 2) + np.minimum(np.maximum(d_rad, d_z), 0.0)


def sd_cyl_x(x, y, z, r, x0, x1):
    d_rad = np.sqrt(y * y + z * z) - r
    xc = 0.5 * (x0 + x1)
    hx = 0.5 * (x1 - x0)
    d_x = np.abs(x - xc) - hx
    return np.sqrt(np.maximum(d_rad, 0.0) ** 2 + np.maximum(d_x, 0.0) ** 2) + np.minimum(np.maximum(d_rad, d_x), 0.0)


def sd_ring_x(x, y, z, r_mid, tebal_r, x0, x1):
    """Alur cincin melingkar pada permukaan drum sendi (gaya aksen hub industri)."""
    d_rad = np.abs(np.sqrt(y * y + z * z) - r_mid) - tebal_r
    xc = 0.5 * (x0 + x1)
    hx = 0.5 * (x1 - x0)
    d_x = np.abs(x - xc) - hx
    return np.maximum(d_rad, d_x)


# ===================== Surface Nets + Validasi Manifold =====================

def _perbaiki_saddle_grid(inside):
    for _ in range(3):
        ubah = 0
        for sl00, sl10, sl01, sl11 in [
            ((slice(None), slice(None, -1), slice(None, -1)),
             (slice(None), slice(1, None), slice(None, -1)),
             (slice(None), slice(None, -1), slice(1, None)),
             (slice(None), slice(1, None), slice(1, None))),
            ((slice(None, -1), slice(None), slice(None, -1)),
             (slice(1, None), slice(None), slice(None, -1)),
             (slice(None, -1), slice(None), slice(1, None)),
             (slice(1, None), slice(None), slice(1, None))),
            ((slice(None, -1), slice(None, -1), slice(None)),
             (slice(1, None), slice(None, -1), slice(None)),
             (slice(None, -1), slice(1, None), slice(None)),
             (slice(1, None), slice(1, None), slice(None))),
        ]:
            a, b, c, d = inside[sl00], inside[sl10], inside[sl01], inside[sl11]
            sad1 = a & d & (~b) & (~c)
            sad2 = (~a) & (~d) & b & c
            if np.any(sad1):
                inside[sl10] |= sad1
                ubah += int(np.sum(sad1))
            if np.any(sad2):
                inside[sl00] |= sad2
                ubah += int(np.sum(sad2))
        if ubah == 0:
            break
    return inside


def sdf_ke_stl(nama_file, sdf_fn, bmin, bmax, pitch=0.75):
    t0 = time.time()
    xs = np.arange(bmin[0] - pitch * 2, bmax[0] + pitch * 3, pitch, dtype=np.float32)
    ys = np.arange(bmin[1] - pitch * 2, bmax[1] + pitch * 3, pitch, dtype=np.float32)
    zs = np.arange(bmin[2] - pitch * 2, bmax[2] + pitch * 3, pitch, dtype=np.float32)
    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")
    F = sdf_fn(X, Y, Z).astype(np.float32)
    F[0, :, :] = F[-1, :, :] = F[:, 0, :] = F[:, -1, :] = F[:, :, 0] = F[:, :, -1] = 10.0

    inside = _perbaiki_saddle_grid(F < 0.0)

    cnt = (inside[:-1, :-1, :-1].astype(np.uint8) + inside[1:, :-1, :-1]
           + inside[:-1, 1:, :-1] + inside[1:, 1:, :-1]
           + inside[:-1, :-1, 1:] + inside[1:, :-1, 1:]
           + inside[:-1, 1:, 1:] + inside[1:, 1:, 1:])
    active = (cnt > 0) & (cnt < 8)
    cell_idx = np.full(active.shape, -1, dtype=np.int32)
    ai, aj, ak = np.nonzero(active)
    cell_idx[ai, aj, ak] = np.arange(len(ai), dtype=np.int32)

    vsum = np.zeros((len(ai), 3), dtype=np.float64)
    wsum = np.zeros(len(ai), dtype=np.float64)
    edges12 = [
        ((0, 0, 0), (1, 0, 0)), ((0, 1, 0), (1, 1, 0)), ((0, 0, 1), (1, 0, 1)), ((0, 1, 1), (1, 1, 1)),
        ((0, 0, 0), (0, 1, 0)), ((1, 0, 0), (1, 1, 0)), ((0, 0, 1), (0, 1, 1)), ((1, 0, 1), (1, 1, 1)),
        ((0, 0, 0), (0, 0, 1)), ((1, 0, 0), (1, 0, 1)), ((0, 1, 0), (0, 1, 1)), ((1, 1, 0), (1, 1, 1)),
    ]
    for (dx0, dy0, dz0), (dx1, dy1, dz1) in edges12:
        i0, j0, k0 = ai + dx0, aj + dy0, ak + dz0
        i1, j1, k1 = ai + dx1, aj + dy1, ak + dz1
        m = inside[i0, j0, k0] != inside[i1, j1, k1]
        if not np.any(m):
            continue
        f0, f1 = F[i0[m], j0[m], k0[m]], F[i1[m], j1[m], k1[m]]
        denom = f0 - f1
        t = np.where(np.abs(denom) > 1e-6, np.clip(f0 / np.where(denom == 0, 1.0, denom), 0.0, 1.0), 0.5)
        p0 = np.column_stack([xs[i0[m]], ys[j0[m]], zs[k0[m]]])
        p1 = np.column_stack([xs[i1[m]], ys[j1[m]], zs[k1[m]]])
        vsum[m] += p0 + t[:, None] * (p1 - p0)
        wsum[m] += 1.0
    verts = vsum / np.maximum(wsum[:, None], 1.0)

    eps = 0.03
    for _ in range(2):
        vx, vy, vz = verts[:, 0], verts[:, 1], verts[:, 2]
        fx = sdf_fn(vx, vy, vz)
        gx = (sdf_fn(vx + eps, vy, vz) - sdf_fn(vx - eps, vy, vz)) / (2 * eps)
        gy = (sdf_fn(vx, vy + eps, vz) - sdf_fn(vx, vy - eps, vz)) / (2 * eps)
        gz = (sdf_fn(vx, vy, vz + eps) - sdf_fn(vx, vy, vz - eps)) / (2 * eps)
        gn = np.maximum(np.sqrt(gx * gx + gy * gy + gz * gz), 1e-6)
        langkah = np.clip(fx / gn, -0.38 * pitch, 0.38 * pitch)
        verts -= langkah[:, None] * np.column_stack([gx / gn, gy / gn, gz / gn])

    quad_list = []
    ei, ej, ek = np.nonzero(inside[:-1, 1:-1, 1:-1] != inside[1:, 1:-1, 1:-1])
    ej += 1; ek += 1
    c0, c1, c2, c3 = cell_idx[ei, ej - 1, ek - 1], cell_idx[ei, ej, ek - 1], cell_idx[ei, ej, ek], cell_idx[ei, ej - 1, ek]
    fl = inside[ei, ej, ek]
    quad_list.extend([np.column_stack([c0[fl], c1[fl], c2[fl], c3[fl]]),
                      np.column_stack([c0[~fl], c3[~fl], c2[~fl], c1[~fl]])])

    ei, ej, ek = np.nonzero(inside[1:-1, :-1, 1:-1] != inside[1:-1, 1:, 1:-1])
    ei += 1; ek += 1
    c0, c1, c2, c3 = cell_idx[ei - 1, ej, ek - 1], cell_idx[ei - 1, ej, ek], cell_idx[ei, ej, ek], cell_idx[ei, ej, ek - 1]
    fl = inside[ei, ej, ek]
    quad_list.extend([np.column_stack([c0[fl], c1[fl], c2[fl], c3[fl]]),
                      np.column_stack([c0[~fl], c3[~fl], c2[~fl], c1[~fl]])])

    ei, ej, ek = np.nonzero(inside[1:-1, 1:-1, :-1] != inside[1:-1, 1:-1, 1:])
    ei += 1; ej += 1
    c0, c1, c2, c3 = cell_idx[ei - 1, ej - 1, ek], cell_idx[ei, ej - 1, ek], cell_idx[ei, ej, ek], cell_idx[ei - 1, ej, ek]
    fl = inside[ei, ej, ek]
    quad_list.extend([np.column_stack([c0[fl], c1[fl], c2[fl], c3[fl]]),
                      np.column_stack([c0[~fl], c3[~fl], c2[~fl], c1[~fl]])])

    quads = np.vstack(quad_list)
    tris = np.vstack([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])

    z_shift = float(verts[:, 2].min())
    verts[:, 2] -= z_shift

    he = collections.Counter()
    for i0, i1, i2 in tris:
        he[(int(i0), int(i1))] += 1
        he[(int(i1), int(i2))] += 1
        he[(int(i2), int(i0))] += 1
    dup = sum(1 for c in he.values() if c != 1)
    opn = sum(1 for (u, w) in he if (w, u) not in he)
    assert dup == 0 and opn == 0, f"{nama_file}: non-manifold={dup}, open={opn}"

    p0, p1, p2 = verts[tris[:, 0]], verts[tris[:, 1]], verts[tris[:, 2]]
    nv = np.cross(p1 - p0, p2 - p0)
    vol_cm3 = float(np.sum(np.einsum("ij,ij->i", p0, nv)) / 6000.0)
    assert vol_cm3 > 0, f"{nama_file}: volume negatif {vol_cm3}"

    ln = np.linalg.norm(nv, axis=1, keepdims=True)
    nu = (nv / np.where(ln == 0, 1.0, ln)).astype("<f4")
    dt_stl = np.dtype([("n", "<3f4"), ("v0", "<3f4"), ("v1", "<3f4"), ("v2", "<3f4"), ("attr", "<u2")])
    buf = np.zeros(len(tris), dtype=dt_stl)
    buf["n"], buf["v0"], buf["v1"], buf["v2"] = nu, p0.astype("<f4"), p1.astype("<f4"), p2.astype("<f4")

    out_path = os.path.join(OUT_DIR, nama_file)
    with open(out_path, "wb") as f:
        f.write(f"Binary STL V2 - {nama_file} (unit: mm)".encode("ascii").ljust(80, b"\0"))
        f.write(struct.pack("<I", len(tris)))
        f.write(buf.tobytes())

    dims = verts.max(0) - verts.min(0)
    gram = vol_cm3 * 1.24 * 0.42
    print(f"[OK] {nama_file:38s} | {dims[0]:5.1f} x {dims[1]:5.1f} x {dims[2]:5.1f} mm | "
          f"vol={vol_cm3:5.1f} cm3 (~{gram:3.0f}g) | z0={z_shift:5.1f} | {time.time()-t0:.1f}s")
    return z_shift


# ===================== Pemotong Rongga Sendi Drum Industri =====================

def potong_mg996r_drum(x, y, z, y_shaft, z_shaft, x_flange=8.5):
    """
    MG996R dipasang dengan bagian ekor panjang mengarah ke -Z (masuk ke batang lengan/turret),
    sehingga setengah bagian atas drum (z > z_shaft) 100% SILINDER BULAT MURNI (R=26 mm) tanpa sudut kotak!
    """
    yc, zc = y_shaft, z_shaft - 10.35
    baut = [(yc - 5.0, zc - 24.75), (yc + 5.0, zc - 24.75),
            (yc - 5.0, zc + 24.75), (yc + 5.0, zc + 24.75)]
    rongga_bodi = sd_box(x - 8.0, y - yc, z - zc, 26.5, 10.3, 21.1, r=0.8)
    ruang_kuping = sd_box(x - (x_flange + 18.0), y - yc, z - zc, 18.0, 11.5, 29.0, r=1.0)
    lubang_baut = union(*[sd_cyl_x(x, y - by, z - bz, 1.65, x_flange - 8.0, x_flange + 5.0) for by, bz in baut])
    poros_kiri_m4 = sd_cyl_x(x, y - y_shaft, z - z_shaft, 2.15, -35.0, -15.0)
    # Alur cincin hub dekoratif di dinding kiri drum (-X = -24.0) seperti cincin sendi foto industri
    alur_kiri = sd_ring_x(x, y - y_shaft, z - z_shaft, 17.5, 1.5, -25.5, -22.6)
    return union(rongga_bodi, ruang_kuping, lubang_baut, poros_kiri_m4, alur_kiri)


def potong_garpu_drum_mg996r(x, y, z, z_axis=0.0):
    """
    Celah garpu bawah dengan ATAP MELENGKUNG SILINDER KONSENTRIS (R_clear = 28.0 mm)
    mengelilingi drum R=26.0 mm di bawahnya -> BEBAS MENGAYUN ~180 DERAJAT PENUH TANPA MENTOK!
    """
    # Silinder konsentris R=28.0 mm + bukaan bawah agar masuk dari atas drum
    celah_bulat = sd_cyl_x(x, y, z - z_axis, 28.0, -24.5, 24.5)
    celah_bawah = sd_box(x, y, z - (z_axis - 18.0), 24.5, 28.5, 18.0, r=1.0)
    m4_kiri = sd_cyl_x(x, y, z - z_axis, 2.15, -36.0, -20.0)
    tengah_kanan = sd_cyl_x(x, y, z - z_axis, 3.6, 20.0, 36.0)
    cekung_horn = sd_cyl_x(x, y, z - z_axis, 10.8, 23.0, 26.0)
    baut_horn = union(*[
        sd_cyl_x(x, y - 7.4 * math.cos(a), z - (z_axis + 7.4 * math.sin(a)), 1.5, 20.0, 36.0)
        for a in [k * math.pi / 4.0 for k in range(8)]
    ])
    # Cincin hub aksen industri di kedua pipi luar garpu (x = -30.5 dan +30.5)
    alur_pipi_kiri = sd_ring_x(x, y, z - z_axis, 18.5, 1.5, -32.0, -29.1)
    alur_pipi_kanan = sd_ring_x(x, y, z - z_axis, 18.5, 1.5, 29.1, 32.0)
    return union(celah_bulat, celah_bawah, m4_kiri, tengah_kanan, cekung_horn, baut_horn, alur_pipi_kiri, alur_pipi_kanan)


# ===================== 8 Komponen Utama Robot V2 (Gaya Industri) =====================

def buat_semua_v2():
    # ------------------------------------------------------------------
    # B01: Base Alas Persegi Industri (Flensa Kotak 156x156 + Dek Datar Webcam Belakang -> total 156x204 mm)
    # ------------------------------------------------------------------
    def sdf_b01(x, y, z):
        flensa = sd_box(x, y + 10.0, z - 3.0, 78.0, 78.0, 3.0, r=10.0)
        dek_kamera = sd_box(x, y + 95.0, z - 3.0, 44.0, 21.0, 3.0, r=4.0)
        alas = smin(flensa, dek_kamera, 5.0)
        alas = np.maximum(alas, np.maximum(-z, z - 6.0))

        # Bibir penahan kotak mesin atas (masuk ke dalam dinding kotak 136x136 yang berpusat di y=-10)
        bibir = diff(
            sd_box(x, y + 10.0, z - 7.8, 63.2, 63.2, 1.8, r=7.0),
            sd_box(x, y + 10.0, z - 7.8, 59.8, 59.8, 3.0, r=5.0),
            sd_box(x, y + 73.0, z - 8.0, 22.0, 10.0, 4.0),
        )
        pilar_pos = [(-55, 45), (55, 45), (-55, -10), (55, -10), (-55, -65), (55, -65)]
        tiang_tutup = union(*[sd_cyl_z(x - px, y - py, z, 4.8, 6.0, 12.0) for px, py in pilar_pos])

        # Standoff M3 ESP32 & PCA9685 di bagian belakang kotak persegi (y = -22..-70)
        pcb_pos = [(-36, -22), (-36, -70), (-13, -22), (-13, -70),
                   (12, -16), (12, -72), (31, -16), (31, -72)]
        standoff = union(*[sd_cyl_z(x - sx, y - sy, z, 3.5, 6.0, 11.0) for sx, sy in pcb_pos])
        bodi = union(alas, bibir, tiang_tutup, standoff)

        # 4 lubang baut sudut flensa persegi (persis kotak biru bawah di foto diagram!)
        lub_sudut = union(*[
            sd_cyl_z(x - sx, y - sy, z, 2.3, -2.0, 10.0)
            for sx in (-66.0, 66.0) for sy in (-76.0, 56.0)
        ])
        lub_tutup = union(*[sd_cyl_z(x - px, y - py, z, 1.6, -2.0, 15.0) for px, py in pilar_pos])
        lub_pcb = union(*[sd_cyl_z(x - sx, y - sy, z, 1.4, 2.0, 14.0) for sx, sy in pcb_pos])
        lub_kamera = union(
            sd_cyl_z(x, y + 98.0, z, 3.3, -2.0, 10.0),
            sd_cyl_z(x - 30.0, y + 88.0, z, 2.2, -2.0, 10.0),
            sd_cyl_z(x + 30.0, y + 88.0, z, 2.2, -2.0, 10.0),
            sd_cyl_z(x - 30.0, y + 108.0, z, 2.2, -2.0, 10.0),
            sd_cyl_z(x + 30.0, y + 108.0, z, 2.2, -2.0, 10.0),
        )
        return diff(bodi, lub_sudut, lub_tutup, lub_pcb, lub_kamera)

    sdf_ke_stl("B01_Base_Alas_Kotak_dan_Kamera.stl", sdf_b01, (-82, -120, -1), (82, 72, 14), pitch=0.75)

    # ------------------------------------------------------------------
    # B02: Kotak Mesin Persegi Industri (136x136x50 mm + Kerah Bundar Turret + 1 Lubang Kabel Belakang)
    # Pusat putaran Turret di (x=0, y=+12) agar seimbang gagah di atas kotak persegi!
    # ------------------------------------------------------------------
    y_turret = 12.0

    def sdf_b02(x, y, z):
        kotak_luar = sd_box(x, y + 10.0, z - 29.0, 68.0, 68.0, 23.0, r=8.0)
        kerah_atas = sd_cyl_z(x, y - y_turret, z, 52.0, 48.0, 56.0)
        luar = smin(kotak_luar, kerah_atas, 4.0)
        luar = np.maximum(luar, np.maximum(6.0 - z, z - 56.0))

        kotak_dalam = sd_box(x, y + 10.0, z - 26.5, 63.6, 63.6, 22.5, r=5.5)
        cangkang = diff(luar, kotak_dalam)

        blok_sumur = sd_cyl_z(x, y - y_turret, z, 35.0, 36.5, 56.0)
        pilar_pos = [(-55, 45), (55, 45), (-55, -10), (55, -10), (-55, -65), (55, -65)]
        pilar = union(*[sd_cyl_z(x - px, y - py, z, 5.0, 6.0, 51.0) for px, py in pilar_pos])
        cangkang = union(cangkang, blok_sumur, pilar)

        sumur_atas = sd_cyl_z(x, y - y_turret, z, 30.5, 41.5, 60.0)
        rongga_servo = sd_box(x, y - (y_turret - 10.35), z - 39.0, 10.3, 21.1, 22.0, r=0.8)
        baut_servo = union(*[
            sd_cyl_z(x - sx, y - (y_turret - 10.35 + sy), z, 1.65, 32.0, 46.0)
            for sx in (-5.0, 5.0) for sy in (-24.75, 24.75)
        ])
        lub_kabel_servo = sd_cyl_z(x - 23.0, y - (y_turret - 8.0), z, 7.0, 32.0, 60.0)

        # 1 Jendela kabel belakang (y = -78, lebar 36 x tinggi 20 mm) untuk USB Laptop + Power
        jendela_belakang = sd_box(x, y + 78.0, z - 16.0, 18.0, 10.0, 10.0, r=3.5)
        lub_pilar = union(*[sd_cyl_z(x - px, y - py, z, 1.75, 4.0, 46.0) for px, py in pilar_pos])
        return diff(cangkang, sumur_atas, rongga_servo, baut_servo, lub_kabel_servo, jendela_belakang, lub_pilar)

    sdf_ke_stl("B02_Base_Kotak_Mesin_Satu_Lubang.stl", sdf_b02, (-72, -82, 5), (72, 62, 58), pitch=0.75)

    # ------------------------------------------------------------------
    # B03: Turret Bundar + DRUM BAHU SILINDER BULAT (Ø52 mm, poros bahu di z_lokal = 42.0 mm)
    # ------------------------------------------------------------------
    def sdf_b03(x, y, z):
        piring = sd_cyl_z(x, y, z, 49.0, 0.0, 8.0)
        leher = sd_box(x, y, z - 21.0, 24.0, 24.0, 16.0, r=5.0)
        drum_bahu = sd_cyl_x(x, y, z - 42.0, 26.0, -24.0, 24.0)
        bodi = union(smin(piring, leher, 6.0), drum_bahu)
        bodi = np.maximum(bodi, np.maximum(-z, np.abs(x) - 24.0 if False else -1e9))
        # Pastikan drum tidak melebar melebihi x = +-24 di atas z=14 agar masuk mulus ke garpu +-24.5!
        batas_lebar_atas = np.where(z > 12.0, np.abs(x) - 24.0, -100.0)
        bodi = np.maximum(bodi, np.maximum(-z, batas_lebar_atas))

        tengah_yaw = sd_cyl_z(x, y, z, 3.6, -2.0, 10.0)
        cekung_yaw = sd_cyl_z(x, y, z, 11.0, -1.0, 2.2)
        baut_yaw = union(*[
            sd_cyl_z(x - 7.4 * math.cos(a), y - 7.4 * math.sin(a), z, 1.5, -2.0, 9.0)
            for a in [k * math.pi / 4.0 for k in range(8)]
        ])
        jalur_kabel = sd_cyl_z(x - 31.0, y + 14.0, z, 7.0, -2.0, 14.0)
        pot_bahu = potong_mg996r_drum(x, y, z, y_shaft=0.0, z_shaft=42.0, x_flange=8.5)
        return diff(bodi, tengah_yaw, cekung_yaw, baut_yaw, jalur_kabel, pot_bahu)

    sdf_ke_stl("B03_Turret_Drum_Bahu_MG996R.stl", sdf_b03, (-52, -52, -1), (52, 52, 70), pitch=0.7)

    # ------------------------------------------------------------------
    # B04: Lengan Industri L1 (110 mm) - Pipi Garpu Bulat Ø54 mm -> Balok Chamfer Industri -> Drum Siku Bulat Ø52 mm
    # ------------------------------------------------------------------
    def sdf_b04(x, y, z):
        pipi_bawah = sd_cyl_x(x, y, z, 27.0, -30.5, 30.5)
        bahu_sambung = sd_box(x, y, z - 24.0, 30.5, 21.0, 10.0, r=4.0)
        balok_putih = sd_box(x, y, z - 58.0, 22.0, 18.5, 32.0, r=4.0)
        drum_siku = sd_cyl_x(x, y, z - 110.0, 26.0, -24.0, 24.0)
        bodi = union(pipi_bawah, smin(bahu_sambung, balok_putih, 5.0), smin(balok_putih, drum_siku, 5.0))
        # Jaga lebar area kepala siku (z > 82) tepat x = -24..+24 agar masuk ke garpu L2!
        batas_atas = np.where(z > 80.0, np.abs(x) - 24.0, -100.0)
        bodi = np.maximum(bodi, batas_atas)

        pot_bawah = potong_garpu_drum_mg996r(x, y, z, z_axis=0.0)
        pot_atas = potong_mg996r_drum(x, y, z, y_shaft=0.0, z_shaft=110.0, x_flange=8.5)

        # Alur panel samping bergaya balok lengan industri putih + terowongan kabel ringan di dalam
        panel_kiri = sd_box(x + 22.0, y, z - 56.0, 2.2, 9.0, 18.0, r=2.0)
        panel_kanan = sd_box(x - 22.0, y, z - 56.0, 2.2, 9.0, 18.0, r=2.0)
        lorong_dalam = sd_box(x, y, z - 56.0, 13.0, 11.0, 18.0, r=3.0)
        lub_kabel = sd_box(x, y + 18.0, z - 56.0, 9.0, 6.0, 10.0, r=2.5)
        return diff(bodi, pot_bawah, pot_atas, panel_kiri, panel_kanan, lorong_dalam, lub_kabel)

    sdf_ke_stl("B04_Lengan_Industri_L1_MG996R.stl", sdf_b04, (-33, -30, -29), (33, 30, 139), pitch=0.7)

    # ------------------------------------------------------------------
    # B05: Lengan Industri L2 (105 mm) - Pipi Garpu Bulat Ø54 mm -> Balok Industri -> Drum Pergelangan Bulat Ø38 mm (MG90S)
    # ------------------------------------------------------------------
    def sdf_b05(x, y, z):
        pipi_bawah = sd_cyl_x(x, y, z, 27.0, -30.5, 30.5)
        bahu_sambung = sd_box(x, y, z - 24.0, 30.5, 20.5, 9.0, r=4.0)
        balok = sd_box(x, y, z - 58.0, 17.5, 15.5, 30.0, r=3.5)
        drum_wrist = sd_cyl_x(x, y, z - 105.0, 19.0, -16.0, 16.0)
        bodi = union(pipi_bawah, smin(bahu_sambung, balok, 5.0), smin(balok, drum_wrist, 5.0))
        batas_atas = np.where(z > 82.0, np.abs(x) - 16.0, -100.0)
        bodi = np.maximum(bodi, batas_atas)

        pot_bawah = potong_garpu_drum_mg996r(x, y, z, z_axis=0.0)

        # Rongga MG90S #1 di dalam Drum Pergelangan Bulat (z_shaft = 105.0, ekor panjang ke -Z)
        zc_m = 105.0 - 5.15
        rongga_mg90 = sd_box(x - 4.0, y, z - zc_m, 15.0, 6.35, 11.75, r=0.5)
        kuping_mg90 = sd_box(x - 12.0, y, z - zc_m, 7.0, 6.6, 16.8, r=0.6)
        baut_mg90 = union(
            sd_cyl_x(x, y, z - (zc_m - 13.75), 1.15, -2.0, 8.0),
            sd_cyl_x(x, y, z - (zc_m + 13.75), 1.15, -2.0, 8.0),
        )
        poros_kiri_m3 = sd_cyl_x(x, y, z - 105.0, 1.65, -20.0, -10.0)
        alur_drum_kiri = sd_ring_x(x, y, z - 105.0, 12.5, 1.2, -17.5, -14.8)

        panel_kiri = sd_box(x + 17.5, y, z - 58.0, 1.8, 7.5, 17.0, r=1.5)
        panel_kanan = sd_box(x - 17.5, y, z - 58.0, 1.8, 7.5, 17.0, r=1.5)
        lorong_dalam = sd_box(x, y, z - 58.0, 10.0, 9.5, 17.0, r=2.5)
        return diff(bodi, pot_bawah, rongga_mg90, kuping_mg90, baut_mg90,
                    poros_kiri_m3, alur_drum_kiri, panel_kiri, panel_kanan, lorong_dalam)

    sdf_ke_stl("B05_Lengan_Industri_L2_MG90S.stl", sdf_b05, (-33, -30, -29), (33, 30, 126), pitch=0.65)

    # ------------------------------------------------------------------
    # B06: Pergelangan Angguk + Rumah Servo Pemutar Capit 180° (Wrist Roll MG90S #2!)
    # Pipi garpu bulat Ø40 mm di z=0 -> tabung kerah biru industri Ø46 mm (z=16..46) tempat MG90S Roll!
    # ------------------------------------------------------------------
    def sdf_b06(x, y, z):
        pipi = sd_cyl_x(x, y, z, 20.0, -21.5, 21.5)
        tabung_roll = sd_cyl_z(x, y, z, 23.0, 17.0, 46.0)
        bodi = smin(pipi, tabung_roll, 4.0)
        bodi = np.maximum(bodi, z - 46.0)

        # Celah garpu konsentris R=20.5 mm mengelilingi drum R=19.0 mm -> bebas mengangguk 180°!
        celah_bulat = sd_cyl_x(x, y, z, 20.5, -16.5, 16.5)
        celah_bawah = sd_box(x, y, z + 12.0, 16.5, 21.0, 12.0, r=1.0)
        m3_kiri = sd_cyl_x(x, y, z, 1.65, -25.0, -14.0)
        tengah_kanan = sd_cyl_x(x, y, z, 2.8, 14.0, 25.0)
        horn_mg90 = union(
            sd_cyl_x(x, y, z - 7.0, 1.1, 14.0, 25.0),
            sd_cyl_x(x, y, z + 7.0, 1.1, 14.0, 25.0),
            sd_cyl_x(x, y - 7.0, z, 1.1, 14.0, 25.0),
            sd_cyl_x(x, y + 7.0, z, 1.1, 14.0, 25.0),
        )
        alur_kiri = sd_ring_x(x, y, z, 13.5, 1.1, -23.0, -20.3)
        alur_kanan = sd_ring_x(x, y, z, 13.5, 1.1, 20.3, 23.0)

        # Sumur aksial MG90S #2 (Wrist Roll) menghadap +Z agar porosnya tepat di (x=0, y=0)!
        # Lantai kuping MG90S di z=35.5 -> permukaan horn pas muncul di z=47.0 (1 mm di atas z=46)
        yc_r = -5.15
        sumur_atas = sd_box(x, y - yc_r, z - 42.0, 7.0, 16.8, 6.5, r=0.8)
        rongga_roll = sd_box(x, y - yc_r, z - 31.0, 6.35, 11.75, 12.0, r=0.5)
        baut_roll = union(
            sd_cyl_z(x, y - (yc_r - 13.75), z, 1.15, 27.0, 38.0),
            sd_cyl_z(x, y - (yc_r + 13.75), z, 1.15, 27.0, 38.0),
        )
        # 2 lubang baut M3 pengunci opsional di (x = +-17, y = 0) kalau hanya ingin mode 5-servo tanpa MG90S Roll!
        kunci_5dof = union(
            sd_cyl_z(x - 17.0, y, z, 1.65, 32.0, 49.0),
            sd_cyl_z(x + 17.0, y, z, 1.65, 32.0, 49.0),
        )
        jalur_kabel_gripper = sd_cyl_z(x + 15.5, y - 10.5, z, 4.2, 20.0, 49.0)
        return diff(bodi, celah_bulat, celah_bawah, m3_kiri, tengah_kanan, horn_mg90,
                    alur_kiri, alur_kanan, sumur_atas, rongga_roll, baut_roll, kunci_5dof, jalur_kabel_gripper)

    sdf_ke_stl("B06_Wrist_Pitch_dan_Rumah_Roll.stl", sdf_b06, (-25, -25, -22), (25, 25, 48), pitch=0.55)

    # ------------------------------------------------------------------
    # B07: Flensa Putar Capit (Wrist Roll Disc Ø46 mm -> Pelat Baut 32x20 mm M3 Parallel Gripper!)
    # ------------------------------------------------------------------
    def sdf_b07(x, y, z):
        cakram = sd_cyl_z(x, y, z, 23.0, 0.0, 4.5)
        flensa = sd_box(x, y, z - 6.5, 27.0, 17.0, 2.5, r=3.0)
        bodi = smin(cakram, flensa, 2.5)
        bodi = np.maximum(bodi, np.maximum(-z, z - 9.0))

        tengah_roll = sd_cyl_z(x, y, z, 2.8, -2.0, 11.0)
        cekung_horn = sd_cyl_z(x, y, z, 9.5, -1.0, 2.0)
        baut_horn = union(
            sd_cyl_z(x - 7.0, y, z, 1.1, -2.0, 11.0),
            sd_cyl_z(x + 7.0, y, z, 1.1, -2.0, 11.0),
            sd_cyl_z(x, y - 7.0, z, 1.1, -2.0, 11.0),
            sd_cyl_z(x, y + 7.0, z, 1.1, -2.0, 11.0),
        )
        # 2 lubang kunci M3 opsional (segaris dengan B06 bila ingin mode 5-servo)
        kunci_5dof = union(
            sd_cyl_z(x - 17.0, y, z, 1.65, -2.0, 11.0),
            sd_cyl_z(x + 17.0, y, z, 1.65, -2.0, 11.0),
        )
        # 4 lubang baut M3 pola 32 x 20 mm untuk Parallel Gripper G01 + G02
        baut_gripper = union(*[
            sd_cyl_z(x - gx, y - gy, z, 1.7, -2.0, 11.0)
            for gx in (-16.0, 16.0) for gy in (-10.0, 10.0)
        ])
        return diff(bodi, tengah_roll, cekung_horn, baut_horn, kunci_5dof, baut_gripper)

    sdf_ke_stl("B07_Flensa_Putar_Gripper.stl", sdf_b07, (-30, -25, -1), (30, 25, 11), pitch=0.5)

    # ------------------------------------------------------------------
    # B08: Pelat Dudukan Datar Webcam Tiang Opsional (PVC 1/2")
    # ------------------------------------------------------------------
    def sdf_b08(x, y, z):
        soket = sd_cyl_z(x, y, z, 15.5, 0.0, 26.0)
        pelat = sd_box(x, y, z - 28.5, 38.0, 30.0, 2.5, r=3.0)
        bodi = smin(soket, pelat, 3.0)
        bodi = np.maximum(bodi, np.maximum(-z, z - 31.0))

        lub_pvc = sd_cyl_z(x, y, z, 11.25, -2.0, 25.0)
        lub_tripod = sd_cyl_z(x, y + 18.0, z, 3.3, 22.0, 34.0)
        lub_ikat = union(*[
            sd_cyl_z(x - px, y - py, z, 2.2, 22.0, 34.0)
            for px in (-26.0, 26.0) for py in (-18.0, 18.0)
        ])
        return diff(bodi, lub_pvc, lub_tripod, lub_ikat)

    sdf_ke_stl("B08_Dudukan_Datar_Webcam_Tiang.stl", sdf_b08, (-41, -33, -1), (41, 33, 33), pitch=0.65)


if __name__ == "__main__":
    print("=== Membangun 8 Komponen STL Robot V2 (Gaya Industri Drum Bulat + Wrist Roll) ===")
    buat_semua_v2()
    print("=== Seluruh 8 Komponen STL V2 Selesai & 100% Watertight Manifold ===")
