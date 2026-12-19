#!/usr/bin/env python3
"""FR3 sabitleri ve ROS'a bağlı olmayan yardımcı hesaplar."""
import math

import numpy as np

GROUP_NAME = 'fr3_arm'
BASE_LINK = 'fr3_link0'
EE_LINK = 'fr3_hand_tcp'  # parmak uçlarının arası
JOINT_NAMES = [f'fr3_joint{i}' for i in range(1, 8)]

# Franka'nın "ready" pozu (radyan). go_home.py ve mover.py buradan okur.
HOME_POSE = [0.0, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2, math.pi / 4]

# franka_description/robots/fr3/joint_limits.yaml
JOINT_LOWER = np.array([-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508])
JOINT_UPPER = np.array([2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508])
MAX_VELOCITY = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
# franka_fr3_moveit_config/config/fr3_joint_limits.yaml
MAX_ACCELERATION = np.array([3.75, 1.875, 2.5, 3.125, 3.75, 5.0, 5.0])


def normalize_joints(q):
    """
    Unity'den gelen açıları FR3 limitlerine göre düzelt ve doğrula.

    Unity, pi'den büyük açılardan 2*pi çıkarıyor. FR3'ün 6. eklemi 0.44..4.62 rad
    çalıştığı için geçerli 3.5 rad, -2.78 olarak geliyor. Limit dışı bir açı tam
    tur eklenince limite giriyorsa düzeltilir, girmiyorsa hata verilir.
    Dönüş: (7 elemanlı numpy dizi, hata metni veya None)
    """
    q = np.array(q, dtype=float)
    if q.shape != (7,):
        return None, f'7 eklem bekleniyordu, {q.size} geldi'
    if not np.all(np.isfinite(q)):
        return None, 'eklem açılarında geçersiz sayı (NaN/inf) var'
    tol = 1e-3
    for i in range(7):
        for turn in (0.0, 2 * math.pi, -2 * math.pi):
            if JOINT_LOWER[i] - tol <= q[i] + turn <= JOINT_UPPER[i] + tol:
                q[i] = min(max(q[i] + turn, JOINT_LOWER[i]), JOINT_UPPER[i])
                break
        else:
            return None, (f'{JOINT_NAMES[i]} = {q[i]:.3f} rad limit dışında '
                          f'({JOINT_LOWER[i]:.2f} .. {JOINT_UPPER[i]:.2f})')
    return q, None


def remove_duplicates(points, tol=1e-4):
    """Art arda gelen aynı noktaları at (zamanlamayı bozarlar)."""
    kept = [np.array(points[0], dtype=float)]
    for p in points[1:]:
        p = np.array(p, dtype=float)
        if np.max(np.abs(p - kept[-1])) > tol:
            kept.append(p)
    return np.array(kept)


def _resample(points, max_step):
    """Noktaların arasını eklem uzayında düz çizgiyle sıklaştır."""
    out = [points[0]]
    for a, b in zip(points[:-1], points[1:]):
        n = max(1, int(math.ceil(np.max(np.abs(b - a)) / max_step)))
        out.extend(a + (b - a) * k / n for k in range(1, n + 1))
    return np.array(out)


def _smooth(points, passes):
    """Köşeleri yumuşat; ilk ve son nokta sabit kalır."""
    q = points.copy()
    for _ in range(passes):
        q[1:-1] = 0.25 * q[:-2] + 0.5 * q[1:-1] + 0.25 * q[2:]
    return q


def time_parameterize(points, velocity_scale, acceleration_scale, dt=0.02):
    """
    Eklem noktalarına hız ve ivme limitlerine uyan zaman ata.

    moveit_commander.retime_trajectory()'nin yerini tutar. Kol durur halde başlar
    ve durur halde biter. Dönüş: (zaman, konum, hız, ivme) dizileri.
    Geçerli bir sonuç üretilemezse ValueError atar; çağıran hareketi iptal etmeli.
    """
    points = remove_duplicates(points)
    if len(points) < 2:
        raise ValueError('yörüngede birbirinden farklı en az 2 nokta olmalı')
    if not (0 < velocity_scale <= 1 and 0 < acceleration_scale <= 1):
        raise ValueError('hız/ivme ölçeği 0 ile 1 arasında olmalı')
    vmax = MAX_VELOCITY * velocity_scale
    amax = MAX_ACCELERATION * acceleration_scale

    q = _smooth(_resample(points, 0.005), passes=8)
    seg = np.linalg.norm(np.diff(q, axis=0), axis=1)
    keep = np.concatenate(([True], seg > 1e-9))
    q = q[keep]
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))))
    if s[-1] < 1e-6:
        raise ValueError('yörünge uzunluğu sıfır')

    # Eşit aralıklı yol parametresi üzerinde yön ve eğrilik.
    n = max(50, int(math.ceil(s[-1] / 0.004)))
    grid = np.linspace(0.0, s[-1], n + 1)
    ds = grid[1]
    qs = np.column_stack([np.interp(grid, s, q[:, j]) for j in range(7)])
    d1 = np.gradient(qs, ds, axis=0)
    d2 = np.gradient(d1, ds, axis=0)

    # Yol hızı sınırı: eklem hızı + eğrilikten gelen ivme (ivme payının yarısı).
    eps = 1e-9
    v_lim = np.min(vmax / (np.abs(d1) + eps), axis=1)
    v_lim = np.minimum(v_lim, np.sqrt(np.min(0.5 * amax / (np.abs(d2) + eps), axis=1)))
    a_lim = np.min(0.5 * amax / (np.abs(d1) + eps), axis=1)
    v = v_lim.copy()
    v[0] = v[-1] = 0.0
    for i in range(1, n + 1):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * min(a_lim[i - 1], a_lim[i]) * ds))
    for i in range(n - 1, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * min(a_lim[i + 1], a_lim[i]) * ds))
    t = np.concatenate(([0.0], np.cumsum(2 * ds / (v[:-1] + v[1:]))))

    # Sabit zaman aralığına çevir, hızı ve ivmeyi gerçek sonuçtan hesapla.
    m = max(10, int(math.ceil(t[-1] / dt)))
    time = np.linspace(0.0, t[-1], m + 1)
    idx = np.clip(np.searchsorted(t, time, side='right') - 1, 0, n - 1)
    tau = time - t[idx]
    acc = (v[idx + 1] ** 2 - v[idx] ** 2) / (2 * ds)
    path = np.clip(grid[idx] + v[idx] * tau + 0.5 * acc * tau ** 2, 0.0, s[-1])
    pos = np.column_stack([np.interp(path, grid, qs[:, j]) for j in range(7)])
    pos[0], pos[-1] = points[0], points[-1]

    def derivatives(step):
        vel_ = np.gradient(pos, step, axis=0)
        vel_[0] = vel_[-1] = 0.0
        acc_ = np.gradient(vel_, step, axis=0)
        acc_[0] = acc_[-1] = 0.0
        return vel_, acc_

    # Ayrıklaştırma payı kalırsa tüm yörüngeyi eşit oranda yavaşlat.
    vel, acc_j = derivatives(time[1])
    slow = max(1.0, float(np.max(np.abs(vel) / vmax)),
               math.sqrt(float(np.max(np.abs(acc_j) / amax))))
    time = time * slow
    vel, acc_j = derivatives(time[1])

    if not (np.all(np.isfinite(time)) and np.all(np.isfinite(pos)) and np.all(np.diff(time) > 0)):
        raise ValueError('zamanlama hesabı geçersiz sonuç verdi')
    if np.any(pos < JOINT_LOWER - 1e-3) or np.any(pos > JOINT_UPPER + 1e-3):
        raise ValueError('yörünge eklem limitlerini aşıyor')
    return time, pos, vel, acc_j


def quat_multiply(a, b):
    """(x, y, z, w) sırasıyla a * b."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz])
