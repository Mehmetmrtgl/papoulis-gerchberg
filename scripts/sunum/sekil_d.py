#!/usr/bin/env python3
"""D: ZED IMU çerçevesi düzeltmesi (D1–D3). Veri: results/sunum/veri/imu.npz (konteyner_veri.py imu; giriş kaydı),
tam_duz_1..3 (eski zincir) ve imu_govde_1..2 (ZED_IMU_GOVDE=true) koşularının TUM dosyaları."""
import os
import sys

import numpy as np

import stil
from stil import RENK, kaydet, plt

sys.path.insert(0, os.path.join(stil.KOK, "scripts"))
import bolum_degerlendir as bd  # noqa: E402

ESKI, YENI = ("tam_duz_1", "tam_duz_2", "tam_duz_3"), ("imu_govde_1", "imu_govde_2")


def d1():
    z = np.load(os.path.join(stil.VERI, "imu.npz"))
    f = (z["f_ara"] * z["n_ara"][:, None]).sum(0) / z["n_ara"].sum()
    fig, axs = plt.subplots(1, 2, figsize=(stil.TEK + 1.3, 1.9), sharex=True, gridspec_kw=dict(wspace=0.35))
    sat = []
    for ax, (ad, R) in zip(axs, (("Old TF chain", z["R_eski"]), ("Fixed (ZED_IMU_GOVDE=true)", z["R_yeni"]))):
        fb = R @ f
        aci = np.degrees(np.arccos(np.clip(fb[2] / np.linalg.norm(fb), -1, 1)))
        ax.barh([0, 1, 2], fb, color=stil.GRI1, height=0.55)
        ax.axvline(0, color=stil.AXIS, lw=0.8)
        ax.scatter([0, 0, 9.81], [0, 1, 2], marker="|", s=80, color=stil.INK, zorder=3, linewidths=1.4)
        ax.set_yticks([0, 1, 2])
        ax.set_yticklabels(["x (forward)", "y (left)", "z (up)"])
        ax.set_ylim(2.6, -0.6)
        ax.set_title(f"{ad}\nangle to +z: {aci:.1f}°", fontsize=7.5)
        ax.set_xlim(-11, 11)
        ax.grid(axis="y", visible=False)
        sat.append((ad, *np.round(fb, 3), round(aci, 2)))
    axs[0].set_xlabel("Specific force in base_link (m/s²)")
    axs[1].set_xlabel("Specific force in base_link (m/s²)")
    fig.text(0.5, -0.2, "Bars: mean accelerometer while stationary, transformed to base_link. Ticks: expected (0, 0, +9.81).",
             ha="center", fontsize=6.5, color=stil.INK2)
    kaydet(fig, "15_D1_specific_force",
           "D1. Robot dururken ivmeölçerin ortalaması (özgül kuvvet) base_link'te: solda eski dönüşüm zinciri, sağda düzeltme "
           "(ZED_IMU_GOVDE=true). Dururken özgül kuvvet +z'yi (yukarı) göstermeli.",
           (f"Eski zincirde dururken özgül kuvvet +z'den {sat[0][-1]:.1f}° sapıyor (IMU'nun +z'si base_link'in +x'ine "
            f"taşınıyordu), düzeltmeyle {sat[1][-1]:.1f}°."),
           f"Giriş kaydı; tekerlek odometrisine göre durağan 2 aralık (kaydın başı ve sonu, toplam {int(z['n_ara'].sum())} IMU örneği).")
    stil.tablo_yaz("D1_ozgul_kuvvet", ["zincir", "fx", "fy", "fz", "aci_derece"], sat)


def d2():
    z = np.load(os.path.join(stil.VERI, "imu.npz"))
    g = np.degrees(z["gps_hiz"])
    fig, axs = plt.subplots(1, 2, figsize=(stil.GENIS, 2.75), sharex=True, sharey=True, gridspec_kw=dict(wspace=0.08))
    sat = []
    for ax, (ad, R) in zip(axs, (("Old TF chain", z["R_eski"]), ("Fixed (ZED_IMU_GOVDE=true)", z["R_yeni"]))):
        wz = np.degrees((z["w_par"] @ R.T)[:, 2])
        ok = np.isfinite(wz) & np.isfinite(g)
        r = np.corrcoef(g[ok], wz[ok])[0, 1]
        eg = np.polyfit(g[ok], wz[ok], 1)[0]
        ax.scatter(g[ok], wz[ok], s=5, color=stil.GRI1, alpha=0.6, linewidths=0, rasterized=True)
        lim = 40
        ax.plot([-lim, lim], [-lim, lim], color=stil.INK, lw=0.8)
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal")
        ax.set_title(f"{ad}: r = {r:.3f}, slope = {eg:.3f}".replace("-", "−"), fontsize=7.5)
        ax.set_xlabel("GPS-RTK yaw rate (°/s, per 2 m segment)")
        sat.append((ad, round(r, 4), round(eg, 4), int(ok.sum())))
    axs[0].set_ylabel("Gyro yaw rate in base_link (°/s)")
    axs[1].text(lim * 0.95, -lim * 0.85, "line: 1:1", ha="right", fontsize=6.5, color=stil.INK2)
    kaydet(fig, "16_D2_gyro_vs_gps",
           "D2. 2 m'lik GPS parçalarında GPS-RTK yön hızı ile ZED jiroskobunun base_link'teki z açısal hızı: solda eski zincir, "
           "sağda düzeltme; çizgi 1:1.",
           (f"Eski zincirde jiroskobun base_link z ekseni yön değişimini görmüyor (r = {sat[0][1]:.3f}), düzeltmeyle "
            f"r = {sat[1][1]:.3f} ve eğim {sat[1][2]:.3f}."),
           f"Giriş kaydı; {sat[0][3]} parça (bolum_degerlendir.py bölümlemesi).")
    stil.tablo_yaz("D2_jiroskop_gps", ["zincir", "r", "egim", "parca"], sat)


def _dikey(kosu, kol):
    d = os.path.join(stil.KOK, "results", kosu, "degerlendirme")
    g = bd.tum_oku(os.path.join(d, "gps_fix_odometry.tum"))
    e = bd.tum_oku(os.path.join(d, f"rtabmap_{kol}_odom.tum"))
    e = e[~np.all(e[:, 1:4] == 0.0, axis=1)]
    i, j = bd.eslestir(g[:, 0], e[:, 0], 0.05)
    R, t = bd.umeyama(e[j, 1:4], g[i, 1:4])
    P = (R @ e[j, 1:4].T).T + t
    dz = P[:, 2] - g[i, 3]
    egim = float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))
    return g[i, 0] - g[0, 0], dz, float(np.sqrt(np.mean(dz ** 2))), egim


def d3():
    fig, axs = plt.subplots(1, 2, figsize=(stil.GENIS, 2.6), sharey=True, gridspec_kw=dict(wspace=0.08))
    sat = []
    for ax, kol, ad in ((axs[0], "zed", "ZED arm"), (axs[1], "pg", "PG default arm")):
        for kosular, renk, et, lw in ((ESKI, stil.GRI2, "old TF chain", 0.9), (YENI, RENK[kol], "IMU fix", 1.1)):
            rm = []
            for k in kosular:
                t, dz, r, egim = _dikey(k, kol)
                ax.plot(t, dz, color=renk, lw=lw, alpha=0.9)
                rm.append(r)
                sat.append((kol, k, et, round(r, 3), round(egim, 1)))
            ax.plot([], [], color=renk, lw=lw, label=f"{et} ({len(kosular)} runs): vertical APE {np.mean(rm):.2f} m")
        ax.axhline(0, color=stil.AXIS, lw=0.8)
        ax.set_title(ad, fontsize=8)
        ax.set_xlabel("Time (s)")
        ax.legend(loc="upper center", fontsize=6.5, frameon=True, framealpha=0.92, edgecolor="none")
    axs[0].set_ylabel("Vertical error after SE(3) alignment (m)")
    kaydet(fig, "17_D3_vertical_drift",
           "D3. Zamana göre dikey hata (SE(3) Umeyama hizalamasından sonra odometri − GPS-RTK yüksekliği): eski IMU zinciri (gri, "
           "tam_duz 3 koşu) ve düzeltme (renkli, imu_govde 2 koşu), ZED ve varsayılan PG kolları.",
           "Düzeltme başlangıç yönelimini düzeltiyor (hizalama eğimi ~90–100°'den ~30°'ye) ama F2F'te yerçekimi kısıtı " \
           "olmadığı için dikey kayma kalıyor (H7).",
           "Koşular tam_duz_1..3 (1–8 açık, eski zincir), imu_govde_1..2 (ZED_IMU_GOVDE=true); hız 1.0.")
    stil.tablo_yaz("D3_dikey", ["kol", "kosu", "zincir", "dikey_ape_m", "hizalama_egimi_derece"], sat)


def main():
    stil.kur()
    d1()
    d2()
    d3()


if __name__ == "__main__":
    main()
