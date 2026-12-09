#!/usr/bin/env python3
"""
Trains and exports an authentic INT8 TinyMaix (.tmdl + .h) 6-Axis IMU Motion & Gesture
CNN classifier for the Sipeed M0sense onboard QMI8658A IMU.

Input tensor:  32 x 6 x 1  (32 frames @ 50 Hz of normalized uint8 [ax, ay, az, gx, gy, gz])
               0..255 mapped to [-2g..+2g] for accel and [-500..+500 dps] for gyro (128 = 0).
Architecture:  Conv2D(12, k=3x6, valid, stride=1x1, ReLU) -> [30 x 1 x 12]
            -> Conv2D(16, k=3x1, valid, stride=2x1, ReLU) -> [14 x 1 x 16]
            -> GAP                                        -> [ 1 x 1 x 16]
            -> FC(5)                                      -> [ 1 x 1 x  5]
            -> Softmax                                    -> [ 1 x 1 x  5]
Classes (5):   0: Idle, 1: Wave, 2: Tilt, 3: Rotate, 4: Tap
"""
import os
import struct
import sys
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
from inspect_tmdl import bytes_to_header, inspect_tmdl_bytes, print_summary  # noqa: E402

LABELS = ["Idle", "Wave", "Tilt", "Rotate", "Tap"]


def align8(x: int) -> int:
    return (x + 7) // 8 * 8


def generate_dataset(n_per_class: int = 240, seed: int = 42):
    rng = np.random.default_rng(seed)
    T = 32
    t = np.linspace(0.0, 1.0, T, dtype=np.float32)
    xs, ys = [], []

    for cls in range(5):
        for _ in range(n_per_class):
            x = rng.normal(0.0, 0.025, size=(T, 6)).astype(np.float32)
            if cls == 0:  # Idle: ~1g upright (az ~ +0.5 in [-2g,+2g]) + tiny sensor noise
                ang = rng.uniform(-0.15, 0.15)
                x[:, 0] += 0.5 * np.sin(ang)
                x[:, 2] += 0.5 * np.cos(ang)
            elif cls == 1:  # Wave / Shake: 2.5..4.5 Hz lateral oscillation in ax/ay + gz/gx
                freq = rng.uniform(2.2, 4.5)
                ph = rng.uniform(0, 2 * np.pi)
                amp = rng.uniform(0.35, 0.85)
                s = np.sin(2 * np.pi * freq * t + ph)
                c = np.cos(2 * np.pi * freq * t + ph)
                x[:, 0] += amp * s
                x[:, 2] += 0.45
                x[:, 5] += amp * 0.8 * c
            elif cls == 2:  # Tilt / Flip: strong static/ramp pitch or roll (>45 deg, high ax/ay, low gyro oscillation)
                side = rng.choice([-1.0, 1.0])
                axis = rng.choice([0, 1])
                ramp = np.clip(np.linspace(0.2, 1.0, T) + rng.uniform(-0.1, 0.2), 0.35, 0.9)
                x[:, axis] += side * ramp * rng.uniform(0.55, 0.85)
                x[:, 2] += rng.uniform(-0.35, 0.2)
                x[:, 3 + (1 - axis)] += side * 0.15 * np.exp(-((t - 0.3) ** 2) / 0.04)
            elif cls == 3:  # Rotate / Circle: sustained multi-axis angular velocity + phase-quadrature accel
                dirn = rng.choice([-1.0, 1.0])
                ph = rng.uniform(0, 2 * np.pi)
                w = rng.uniform(0.45, 0.9)
                x[:, 0] += 0.35 * np.cos(2 * np.pi * 1.3 * t + ph)
                x[:, 1] += 0.35 * dirn * np.sin(2 * np.pi * 1.3 * t + ph)
                x[:, 2] += 0.35
                x[:, 3] += dirn * w * 0.5 * np.sin(2 * np.pi * 1.3 * t + ph)
                x[:, 4] += w * 0.5 * np.cos(2 * np.pi * 1.3 * t + ph)
                x[:, 5] += dirn * w
            elif cls == 4:  # Tap / Shock: sharp transient impulse spike in accel + gyro ringdown
                center = rng.uniform(0.2, 0.8)
                env = np.exp(-((t - center) ** 2) / 0.0025)
                pol = rng.choice([-1.0, 1.0])
                x[:, 2] += 0.5 + pol * rng.uniform(0.65, 0.98) * env
                x[:, 0] += rng.uniform(-0.5, 0.5) * env
                x[:, 3] += pol * rng.uniform(0.4, 0.8) * env * np.sin(30 * (t - center))

            x = np.clip(x, -1.0, 1.0)
            xs.append(x[:, :, None])  # (32, 6, 1)
            ys.append(cls)

    X = np.stack(xs, axis=0)
    Y = np.array(ys, dtype=np.int64)
    perm = rng.permutation(len(Y))
    return X[perm], Y[perm]


def train_cnn(X: np.ndarray, Y: np.ndarray, epochs: int = 160, lr: float = 0.03):
    rng = np.random.default_rng(123)
    # Layer 1: Conv2D in=(32,6,1), k=(3,6), stride=(1,1), valid -> out=(30,1,12), ReLU
    C1 = 12
    W1 = rng.normal(0, 0.25, size=(C1, 3, 6, 1)).astype(np.float32)  # (co, kh, kw, ci)
    b1 = np.zeros((C1,), dtype=np.float32)

    # Layer 2: Conv2D in=(30,1,12), k=(3,1), stride=(2,1), valid -> out=(14,1,16), ReLU
    C2 = 16
    W2 = rng.normal(0, 0.22, size=(C2, 3, 1, C1)).astype(np.float32)
    b2 = np.zeros((C2,), dtype=np.float32)

    # Layer 3: GAP -> (1,1,16)
    # Layer 4: FC in=16 -> out=5
    W3 = rng.normal(0, 0.25, size=(5, C2)).astype(np.float32)
    b3 = np.zeros((5,), dtype=np.float32)

    N = len(Y)
    bs = 64

    for ep in range(epochs):
        cur_lr = lr * (0.5 if ep > 100 else 1.0)
        for start in range(0, N, bs):
            xb = X[start : start + bs]  # (B, 32, 6, 1)
            yb = Y[start : start + bs]
            B = len(yb)

            # Forward Conv1: patches (B, 30, 3, 6, 1)
            p1 = np.stack([xb[:, i : i + 3, :, :] for i in range(30)], axis=1)  # (B, 30, 3, 6, 1)
            z1 = np.einsum("bthwc,ohwc->bto", p1, W1) + b1  # (B, 30, 12)
            a1 = np.maximum(z1, 0.0)

            # Forward Conv2: stride 2 over length 30 -> 14 positions: i=0,2,...,26 (i..i+3)
            p2 = np.stack([a1[:, 2 * i : 2 * i + 3, :] for i in range(14)], axis=1)  # (B, 14, 3, 12)
            W2_sq = W2[:, :, 0, :]  # (C2, 3, C1)
            z2 = np.einsum("btkc,okc->bto", p2, W2_sq) + b2  # (B, 14, 16)
            a2 = np.maximum(z2, 0.0)

            # GAP
            gap = a2.mean(axis=1)  # (B, 16)

            # FC + Softmax
            logits = gap @ W3.T + b3  # (B, 5)
            logits_shift = logits - logits.max(axis=1, keepdims=True)
            exp_l = np.exp(logits_shift)
            probs = exp_l / exp_l.sum(axis=1, keepdims=True)

            # Backprop
            dlogits = probs.copy()
            dlogits[np.arange(B), yb] -= 1.0
            dlogits /= B

            dW3 = dlogits.T @ gap
            db3 = dlogits.sum(axis=0)
            dgap = dlogits @ W3  # (B, 16)

            da2 = np.repeat(dgap[:, None, :], 14, axis=1) / 14.0  # (B, 14, 16)
            dz2 = da2 * (z2 > 0)

            dW2_sq = np.einsum("bto,btkc->okc", dz2, p2)
            db2 = dz2.sum(axis=(0, 1))
            dp2 = np.einsum("bto,okc->btkc", dz2, W2_sq)  # (B, 14, 3, 12)

            da1 = np.zeros_like(a1)
            for i in range(14):
                da1[:, 2 * i : 2 * i + 3, :] += dp2[:, i, :, :]
            dz1 = da1 * (z1 > 0)

            dW1 = np.einsum("bto,bthwc->ohwc", dz1, p1)
            db1 = dz1.sum(axis=(0, 1))

            W3 -= cur_lr * dW3
            b3 -= cur_lr * db3
            W2[:, :, 0, :] -= cur_lr * dW2_sq
            b2 -= cur_lr * db2
            W1 -= cur_lr * dW1
            b1 -= cur_lr * db1

    return (W1, b1), (W2, b2), (W3, b3)


def quantize_and_pack_tmdl(X_cal: np.ndarray, params, out_tmdl: str, out_hdr: str):
    (W1, b1), (W2, b2), (W3, b3) = params

    # Forward calibration activations to compute per-tensor activation scale/zp
    p1 = np.stack([X_cal[:, i : i + 3, :, :] for i in range(30)], axis=1)
    a1 = np.maximum(np.einsum("bthwc,ohwc->bto", p1, W1) + b1, 0.0)[:, :, None, :]  # (B,30,1,12)
    p2 = np.stack([a1[:, 2 * i : 2 * i + 3, 0, :] for i in range(14)], axis=1)
    a2 = np.maximum(np.einsum("btkc,okc->bto", p2, W2[:, :, 0, :]) + b2, 0.0)[:, :, None, :]  # (B,14,1,16)
    gap = a2.mean(axis=(1, 2))  # (B,16)
    logits = gap @ W3.T + b3  # (B,5)

    # Input: TMPP_UINT2INT maps uint8 [0..255] -> int8 [-128..127] representing [-1.0..+1.0]
    s0, zp0 = 1.0 / 128.0, 0

    def act_qparams_relu(arr):
        mx = float(np.percentile(arr, 99.9))
        mx = max(mx, 1e-3)
        # Map [0 .. mx] -> [-128 .. 127]
        s = mx / 255.0
        zp = -128
        return s, zp

    def act_qparams_sym(arr):
        mx = float(max(abs(arr.min()), abs(arr.max()), 1e-3))
        return mx / 127.0, 0

    s1, zp1 = act_qparams_relu(a1)
    s2, zp2 = act_qparams_relu(a2)
    s3, zp3 = s2, zp2  # GAP preserves non-negative range
    s4, zp4 = act_qparams_sym(logits)
    s5, zp5 = 1.0 / 256.0, -128  # Softmax [0..1]

    def quant_weights_per_channel(W_float: np.ndarray, b_float: np.ndarray, in_s: float, in_zp: int):
        # W_float shape: (co, ...) flattened per channel in HWC order
        co = W_float.shape[0]
        flat = W_float.reshape(co, -1)
        ws = np.zeros((co,), dtype=np.float32)
        wq = np.zeros_like(flat, dtype=np.int8)
        bq = np.zeros((co,), dtype=np.int32)
        for c in range(co):
            amax = max(float(np.max(np.abs(flat[c]))), 1e-6)
            sc = amax / 127.0
            ws[c] = sc
            q = np.clip(np.round(flat[c] / sc), -127, 127).astype(np.int8)
            wq[c] = q
            b_int = int(np.round(float(b_float[c]) / (in_s * sc)))
            # TinyMaix fuses (-in_zp * sum(w_c)) into bias!
            bq[c] = b_int + (-in_zp * int(np.sum(q.astype(np.int32))))
        return ws, wq.reshape(-1), bq

    # Layer specs:
    # TinyMaix Conv2D kernel memory order is (cho, chi, kh, kw)
    ws1, wq1, bq1 = quant_weights_per_channel(W1.transpose(0, 3, 1, 2), b1, s0, zp0)
    # 1: CONV2D (30,1,12) -> (14,1,16)
    ws2, wq2, bq2 = quant_weights_per_channel(W2.transpose(0, 3, 1, 2), b2, s1, zp1)
    # 2: GAP (14,1,16) -> (1,1,16)
    # 3: FC (1,1,16) -> (1,1,5)
    ws3, wq3, bq3 = quant_weights_per_channel(W3, b3, s3, zp3)
    # 4: SOFTMAX (1,1,5) -> (1,1,5) (is_out=1, out_deq=1)

    layer_defs = [
        {"type": 0, "is_out": 0, "in": (3, 32, 6, 1),  "out": (3, 30, 1, 12), "is": s0, "izp": zp0, "os": s1, "ozp": zp1,
         "kh": 3, "kw": 6, "sh": 1, "sw": 1, "act": 1, "ws": ws1, "w": wq1, "b": bq1},
        {"type": 0, "is_out": 0, "in": (3, 30, 1, 12), "out": (3, 14, 1, 16), "is": s1, "izp": zp1, "os": s2, "ozp": zp2,
         "kh": 3, "kw": 1, "sh": 2, "sw": 1, "act": 1, "ws": ws2, "w": wq2, "b": bq2},
        {"type": 1, "is_out": 0, "in": (3, 14, 1, 16), "out": (3, 1, 1, 16),  "is": s2, "izp": zp2, "os": s3, "ozp": zp3},
        {"type": 2, "is_out": 0, "in": (1, 1, 1, 16),  "out": (1, 1, 1, 5),   "is": s3, "izp": zp3, "os": s4, "ozp": zp4,
         "ws": ws3, "w": wq3, "b": bq3},
        {"type": 3, "is_out": 1, "in": (1, 1, 1, 5),   "out": (1, 1, 1, 5),   "is": s4, "izp": zp4, "os": s5, "ozp": zp5},
    ]

    # Compute ping-pong buf_size identically to tflite2tmdl.py
    buf_sizes = []
    for ld in layer_defs:
        in_elems = int(np.prod(ld["in"][1:]))
        out_elems = int(np.prod(ld["out"][1:]))
        if ld["is_out"]:
            bsz = align8(in_elems) + align8(out_elems) + align8(out_elems * 4)
        elif ld["type"] == 3:
            bsz = align8(in_elems) + align8(out_elems * 4)
        else:
            bsz = align8(in_elems) + align8(out_elems)
        buf_sizes.append(bsz)
    buf_size = max(buf_sizes)

    # Pack 64-byte tm_mdlbin_t header
    blob = bytearray()
    blob += b"MAIX"
    blob += struct.pack("<BBHHHII", 0, 1, 1, 1, len(layer_defs), buf_size, 0)
    blob += struct.pack("<4H", 3, 32, 6, 1)
    blob += struct.pack("<4H", 1, 1, 1, 5)
    blob += bytes(28)
    assert len(blob) == 64

    out_oft = 0
    for ld in layer_defs:
        out_elems = int(np.prod(ld["out"][1:]))
        if ld["is_out"]:
            out_sz = align8(out_elems) + align8(out_elems * 4)
        elif ld["type"] == 3:
            out_sz = align8(out_elems * 4)
        else:
            out_sz = align8(out_elems)
        in_oft = out_oft
        out_oft = 0 if out_oft != 0 else (buf_size - out_sz)

        body = bytearray()
        if ld["type"] == 0:  # TML_CONV2D
            co = ld["out"][3]
            body += struct.pack("<BBBBBBHBBBBII",
                ld["kw"], ld["kh"], ld["sw"], ld["sh"], 1, 1, ld["act"],
                0, 0, 0, 0,  # valid pad
                0, 0         # depth_mul=0, reserve=0
            )
            ws_oft = 48 + len(body) + 12
            ws_sz = align8(co * 4)
            w_oft = ws_oft + ws_sz
            w_sz = align8(ld["w"].size)
            b_oft = w_oft + w_sz
            b_sz = align8(co * 4)
            body += struct.pack("<III", ws_oft, w_oft, b_oft)
            ws_bytes = ld["ws"].astype("<f4").tobytes()
            body += ws_bytes + bytes(ws_sz - len(ws_bytes))
            w_bytes = ld["w"].astype(np.int8).tobytes()
            body += w_bytes + bytes(w_sz - len(w_bytes))
            b_bytes = ld["b"].astype("<i4").tobytes()
            body += b_bytes + bytes(b_sz - len(b_bytes))
        elif ld["type"] == 2:  # TML_FC
            co = ld["out"][3]
            ws_oft = 48 + 16
            ws_sz = align8(co * 4)
            w_oft = ws_oft + ws_sz
            w_sz = align8(ld["w"].size)
            b_oft = w_oft + w_sz
            b_sz = align8(co * 4)
            body += struct.pack("<IIII", ws_oft, w_oft, b_oft, 0)
            ws_bytes = ld["ws"].astype("<f4").tobytes()
            body += ws_bytes + bytes(ws_sz - len(ws_bytes))
            w_bytes = ld["w"].astype(np.int8).tobytes()
            body += w_bytes + bytes(w_sz - len(w_bytes))
            b_bytes = ld["b"].astype("<i4").tobytes()
            body += b_bytes + bytes(b_sz - len(b_bytes))

        layer_total = 48 + len(body)
        assert layer_total % 8 == 0
        lh = struct.pack(
            "<HHIII4H4Hfifi",
            ld["type"], ld["is_out"], layer_total, in_oft, out_oft,
            *ld["in"], *ld["out"],
            float(ld["is"]), int(ld["izp"]), float(ld["os"]), int(ld["ozp"])
        )
        assert len(lh) == 48
        blob += lh + body

    raw = bytes(blob)
    os.makedirs(os.path.dirname(os.path.abspath(out_tmdl)), exist_ok=True)
    with open(out_tmdl, "wb") as f:
        f.write(raw)
    bytes_to_header(raw, "imu_gesture", out_hdr, LABELS)
    info = inspect_tmdl_bytes(raw)
    print_summary(out_tmdl, info)
    return raw


def main():
    proj = os.path.normpath(os.path.join(SCRIPT_DIR, ".."))
    out_tmdl = os.path.join(proj, "models", "imu_gesture_q.tmdl")
    out_hdr = os.path.join(proj, "models", "imu_gesture_mdl.h")
    X, Y = generate_dataset(260, seed=42)
    params = train_cnn(X, Y, epochs=160, lr=0.035)

    # Evaluate float accuracy on held-out seed
    Xv, Yv = generate_dataset(60, seed=999)
    (W1, b1), (W2, b2), (W3, b3) = params
    p1 = np.stack([Xv[:, i : i + 3, :, :] for i in range(30)], axis=1)
    a1 = np.maximum(np.einsum("bthwc,ohwc->bto", p1, W1) + b1, 0.0)
    p2 = np.stack([a1[:, 2 * i : 2 * i + 3, :] for i in range(14)], axis=1)
    a2 = np.maximum(np.einsum("btkc,okc->bto", p2, W2[:, :, 0, :]) + b2, 0.0)
    preds = (a2.mean(axis=1) @ W3.T + b3).argmax(axis=1)
    acc = float((preds == Yv).mean()) * 100.0
    print(f"[imu-cnn] Held-out validation accuracy: {acc:.1f}% ({(preds==Yv).sum()}/{len(Yv)})")
    quantize_and_pack_tmdl(X[:256], params, out_tmdl, out_hdr)

    # Export 5 test uint8 gesture samples (one per class) into models/imu_test_samples.h
    samples_hdr = os.path.join(proj, "models", "imu_test_samples.h")
    lines = [
        "/* 5 representative 6-axis IMU gesture windows (32x6 uint8, 128 = 0) */",
        "#pragma once",
        "#include <stdint.h>",
        "static const uint8_t imu_test_windows[5][32 * 6] = {",
    ]
    X_demo, Y_demo = generate_dataset(4, seed=2026)
    for cls in range(5):
        idx = int(np.where(Y_demo == cls)[0][0])
        u8 = np.clip(np.round(X_demo[idx, :, :, 0] * 127.0 + 128.0), 0, 255).astype(np.uint8).reshape(-1)
        hex_vals = ", ".join(f"0x{b:02x}" for b in u8)
        lines.append(f"    /* Class {cls}: {LABELS[cls]} */ {{ {hex_vals} }},")
    lines.append("};")
    with open(samples_hdr, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"[imu-cnn] Wrote {samples_hdr}")


if __name__ == "__main__":
    main()
