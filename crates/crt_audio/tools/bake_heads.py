#!/usr/bin/env python3
"""Bakes measured heads into data/heads.bin for crt_audio.

usage: bake_heads.py <folder with the .sofa files> <output heads.bin>

For each head: 48 kHz, left ear first, common delay removed, 1200 directions chosen evenly,
128 taps, diffuse-field equalised so a room sounds neutral on headphones, and Ambisonic decoders
by Magnitude Least Squares (Schorkhuber, Zaunschirm and Holdrich 2018) up to order 5.
CIPIC people come from their hrir_final.mat files, as s010.mat and so on in a cipic folder.
Needs numpy, scipy and sofar.
"""
import struct, sys, warnings
import numpy as np
from scipy.io import loadmat
from scipy.signal import resample_poly
from scipy.spatial import SphericalVoronoi
import sofar
warnings.filterwarnings('ignore')

TAPS, KEEP, LEAD, MAX_ORDER, RATE = 128, 1200, 8, 7, 48000
DECODER_TAPS = 256
N_FFT = 1024

def real_sh(order, v):
    """Real spherical harmonics, ACN order, N3D: squares average to 1 over the sphere. Matches sh.rs."""
    x, y, z = v[:, 0], v[:, 1], v[:, 2]
    n = len(v)
    out = np.zeros((n, (order + 1) ** 2))
    pmm = np.ones(n)
    p = {}
    for m in range(order + 1):
        if m > 0:
            pmm = pmm * (2 * m - 1)  # P_m^m / (sin el)^m, with no sign flip
        p[(m, m)] = pmm.copy()
        if m < order:
            p[(m + 1, m)] = z * (2 * m + 1) * p[(m, m)]
        for l in range(m + 2, order + 1):
            p[(l, m)] = ((2 * l - 1) * z * p[(l - 1, m)] - (l + m - 1) * p[(l - 2, m)]) / (l - m)
    c, s = [np.ones(n)], [np.zeros(n)]
    for m in range(1, order + 1):
        c.append(x * c[m - 1] - y * s[m - 1])
        s.append(y * c[m - 1] + x * s[m - 1])
    for l in range(order + 1):
        for m in range(-l, l + 1):
            a = abs(m)
            k = np.sqrt((2 * l + 1) * np.prod(1.0 / np.arange(l - a + 1, l + a + 1)) if a else (2 * l + 1))
            if m > 0:
                out[:, l * l + l + m] = np.sqrt(2) * k * p[(l, a)] * c[a]
            elif m < 0:
                out[:, l * l + l + m] = np.sqrt(2) * k * p[(l, a)] * s[a]
            else:
                out[:, l * l + l] = k * p[(l, 0)]
    return out

def unit(p):
    az, el = np.radians(p[:, 0]), np.radians(p[:, 1])
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)

def areas(v):
    # Merge exact repeats, as at the poles. A hole in a set must not count as one huge cell.
    keep = np.unique(np.round(v, 5), axis=0, return_index=True)[1]
    sv = SphericalVoronoi(v[keep], 1.0)
    w = np.zeros(len(v))
    w[keep] = sv.calculate_areas()
    w = np.minimum(w, 4 * np.median(w[keep]))
    return w / w.sum()

def whole_sphere(d, v):
    """CIPIC has nothing below -45 degrees. Decoders need a whole sphere, so the gap takes the nearest measurement."""
    n = 1500
    i = np.arange(n)
    z = 1 - (2 * i + 1) / n
    r = np.sqrt(1 - z * z)
    p = i * 2.39996323
    grid = np.stack([r * np.cos(p), r * np.sin(p), z], 1)
    near = (grid @ v.T).argmax(1)
    gap = (grid * v[near]).sum(1) < np.cos(np.radians(10))
    return np.concatenate([d, d[near[gap]]]), np.concatenate([v, grid[gap]])

def min_phase(mag):
    """Spectrum with this magnitude and the least delay, by the real cepstrum."""
    n = (len(mag) - 1) * 2
    log = np.log(np.maximum(mag, 1e-6))
    c = np.fft.irfft(log, n)
    c[1:n // 2] *= 2
    c[n // 2 + 1:] = 0
    return np.exp(np.fft.rfft(c))

def smooth_octave(p, f, frac=3):
    out = p.copy()
    for i, fc in enumerate(f):
        if fc <= 0: continue
        m = (f >= fc / 2 ** (0.5 / frac)) & (f <= fc * 2 ** (0.5 / frac))
        if m.any(): out[i] = p[m].mean()
    return out

def prepare(d, v):
    """Left ear first, common delay gone, diffuse-field equalised, 0 dB at low frequencies."""
    d = d.astype(np.float64)
    left = np.argmax(v @ np.array([0, 1, 0]))
    if (d[left, 0] ** 2).sum() < (d[left, 1] ** 2).sum():
        d = d[:, ::-1]
    peak = np.abs(d).max(2)
    onset = np.argmax(np.abs(d) > 0.1 * peak[:, :, None], axis=2)
    first = int(np.percentile(onset.min(axis=1), 5))
    print('   onsets', onset.min(), first, onset.max())
    d = np.roll(d, LEAD - first, axis=2)
    if first > LEAD:
        d[:, :, -(first - LEAD):] = 0
    w = areas(v)
    n = 4096
    D = np.fft.rfft(d, n, axis=2)
    f = np.fft.rfftfreq(n, 1 / RATE)
    power = 0.5 * ((np.abs(D) ** 2 * w[:, None, None]).sum(0).sum(0))
    smooth = smooth_octave(power, f)
    # Below where a head matters, leave the level alone. Limited so a measurement's edge doesn't blow up.
    low = smooth[(f > 200) & (f < 600)].mean()
    eq = np.clip(low / smooth, 0.06, 16.0)
    eq[f < 100] = 1.0
    eq[f > 18000] = eq[np.argmin(np.abs(f - 18000))]
    H = min_phase(np.sqrt(eq) / np.sqrt(low))
    d = np.fft.irfft(D * H, n, axis=2)[:, :, :TAPS]
    fade = np.ones(TAPS)
    fade[-24:] = 0.5 + 0.5 * np.cos(np.linspace(0, np.pi, 24))
    return d * fade

def pick(v, count):
    """Directions spread evenly: each new one the farthest from those chosen."""
    if len(v) <= count:
        return np.arange(len(v))
    chosen = [0]
    near = v @ v[0]
    for _ in range(count - 1):
        i = int(np.argmin(near))
        chosen.append(i)
        near = np.maximum(near, v @ v[i])
    return np.array(chosen)

def decoders(d, v):
    """For each order, filters from Ambisonic channels to the two ears, by MagLS."""
    w = areas(v)
    H = np.fft.rfft(d, N_FFT, axis=2)  # directions, ears, bins
    f = np.fft.rfftfreq(N_FFT, 1 / RATE)
    out = {}
    for N in range(1, MAX_ORDER + 1):
        Y = real_sh(N, v)
        A = Y.T * w
        P = np.linalg.solve(A @ Y + 1e-4 * np.eye(Y.shape[1]), A)
        cut = N * 343.0 / (2 * np.pi * 0.0875)
        D = np.zeros((Y.shape[1], 2, len(f)), complex)
        for ear in range(2):
            last = None
            for b in range(len(f)):
                t = H[:, ear, b]
                if f[b] <= cut:
                    last = P @ t
                else:
                    phase = np.angle(Y @ last)
                    k = np.clip((f[b] - cut) / (0.5 * cut), 0, 1)
                    wanted = (1 - k) * t + k * np.abs(t) * np.exp(1j * phase)
                    last = P @ wanted
                D[:, ear, b] = last
        t = np.fft.irfft(D, N_FFT, axis=2)[:, :, :DECODER_TAPS]
        fade = np.ones(DECODER_TAPS)
        fade[-48:] = 0.5 + 0.5 * np.cos(np.linspace(0, np.pi, 48))
        out[N] = t * fade
        # How well the decoder rebuilds the head, over 200 Hz to 16 kHz.
        G = np.fft.rfft(out[N], N_FFT, axis=2)
        rebuilt = np.einsum('dc,ceb->deb', Y, G)
        # Third octave levels, which is about what hearing resolves.
        centres = 200 * 2 ** (np.arange(0, 19) / 3)
        errs = []
        for fc in centres:
            m = (f >= fc / 2 ** (1 / 6)) & (f <= fc * 2 ** (1 / 6))
            if m.any():
                a_ = (np.abs(rebuilt[:, :, m]) ** 2).mean(2) + 1e-12
                b_ = (np.abs(H[:, :, m]) ** 2).mean(2) + 1e-12
                errs.append(10 * np.log10(a_ / b_))
        e = np.stack(errs, 2)
        print(f'   order {N}: third octave error {np.sqrt((e ** 2 * w[:, None, None]).sum() / (2 * e.shape[2])):.2f} dB')
    return out

def cipic(file):
    """Interaural polar directions: x front, y left, z up."""
    m = loadmat(file)
    az = np.radians([-80, -65, -55] + list(range(-45, 50, 5)) + [55, 65, 80])
    el = np.radians(-45 + 5.625 * np.arange(50))
    aa, ee = np.meshgrid(az, el, indexing='ij')
    v = np.stack([np.cos(aa) * np.cos(ee), -np.sin(aa), np.cos(aa) * np.sin(ee)], 2).reshape(-1, 3)
    d = np.stack([m['hrir_l'].reshape(-1, 200), m['hrir_r'].reshape(-1, 200)], 1)
    return resample_poly(d, RATE, 44100, axis=2), v

def write_head(f, name, d, v):
    print(name, d.shape)
    dec = decoders(*whole_sphere(d, v))
    idx = pick(v, KEEP)
    peak = max(np.abs(d).max(), max(np.abs(x).max() for x in dec.values()))
    scale = 32000.0 / peak
    raw = name.encode()
    f.write(struct.pack('<I', len(raw)) + raw + struct.pack('<If', len(idx), 1.0 / scale))
    f.write(v[idx].astype('<f4').tobytes())
    f.write(np.round(d[idx] * scale).astype('<i2').tobytes())
    for N in range(1, MAX_ORDER + 1):
        f.write(np.round(dec[N] * scale).astype('<i2').tobytes())

def main():
    src, out = sys.argv[1], sys.argv[2]
    heads = [('KU100 dummy head', 'FHK_HRIR_L2354.sofa'), ('MIT KEMAR dummy head', 'MIT_KEMAR_normal_pinna.sofa')]
    people = ['010']
    with open(out, 'wb') as f:
        f.write(struct.pack('<5I', len(heads) + len(people), TAPS, DECODER_TAPS, MAX_ORDER, LEAD))
        for name, file in heads:
            s = sofar.read_sofa(f'{src}/{file}', verify=False, verbose=False)
            d = np.asarray(s.Data_IR, float)
            fs = int(np.asarray(s.Data_SamplingRate).ravel()[0])
            if fs != RATE:
                d = resample_poly(d, RATE, fs, axis=2)
            v = unit(np.asarray(s.SourcePosition, float))
            write_head(f, name, prepare(d, v), v)
        for n in people:
            d, v = cipic(f'{src}/cipic/s{n}.mat')
            write_head(f, f'CIPIC person {n}', prepare(d, v), v)

main()
