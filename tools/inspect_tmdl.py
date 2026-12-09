#!/usr/bin/env python3
"""
Inspects TinyMaix .tmdl binaries and converts between .tmdl and C header (.h) files
without requiring TensorFlow.
"""
import argparse
import os
import re
import struct
import zlib

MDL_TYPES = {0: "INT8", 1: "INT16", 2: "FP32", 3: "FP16", 4: "FP8_143", 5: "FP8_152"}
LAYER_TYPES = {
    0: "CONV2D",
    1: "GAP",
    2: "FC",
    3: "SOFTMAX",
    4: "RESHAPE",
    5: "DWCONV2D",
    6: "ADD",
}


def inspect_tmdl_bytes(data: bytes) -> dict:
    if len(data) < 64 or data[:4] != b"MAIX":
        raise ValueError(f"Invalid TinyMaix .tmdl magic: {data[:4]!r}")
    (
        mdl_type,
        out_deq,
        in_cnt,
        out_cnt,
        layer_cnt,
        buf_size,
        sub_size,
    ) = struct.unpack_from("<BBHHHII", data, 4)
    in_dims = struct.unpack_from("<4H", data, 20)
    out_dims = struct.unpack_from("<4H", data, 28)

    layers = []
    oft = 64
    for i in range(layer_cnt):
        ltype, is_out, lsize, in_oft, out_oft = struct.unpack_from("<HHIII", data, oft)
        lin = struct.unpack_from("<4H", data, oft + 16)
        lout = struct.unpack_from("<4H", data, oft + 24)
        if mdl_type in (0, 1):
            in_s, in_zp, out_s, out_zp = struct.unpack_from("<fifi", data, oft + 32)
        else:
            in_s, in_zp, out_s, out_zp = struct.unpack_from("<ffff", data, oft + 32)
        layers.append(
            {
                "idx": i,
                "type": LAYER_TYPES.get(ltype, f"UNK({ltype})"),
                "is_out": is_out,
                "size": lsize,
                "in_oft": in_oft,
                "out_oft": out_oft,
                "in_dims": lin,
                "out_dims": lout,
                "in_s": in_s,
                "in_zp": in_zp,
                "out_s": out_s,
                "out_zp": out_zp,
            }
        )
        oft += lsize

    return {
        "size": len(data),
        "crc32": zlib.crc32(data) & 0xFFFFFFFF,
        "mdl_type": MDL_TYPES.get(mdl_type, str(mdl_type)),
        "out_deq": out_deq,
        "layer_cnt": layer_cnt,
        "buf_size": buf_size,
        "sub_size": sub_size,
        "in_dims": in_dims,
        "out_dims": out_dims,
        "layers": layers,
    }


def header_to_bytes(header_path: str) -> bytes:
    txt = open(header_path, "r", encoding="utf-8", errors="replace").read()
    m = re.search(r"mdl_data\s*\[[^\]]*\]\s*=\s*\{([^}]+)\}", txt, re.S)
    if not m:
        raise ValueError(f"No mdl_data[] array found in {header_path}")
    tokens = re.findall(r"0x[0-9a-fA-F]+|\d+", m.group(1))
    return bytes(int(t, 0) & 0xFF for t in tokens)


def bytes_to_header(data: bytes, sym_prefix: str, out_path: str, labels: list[str] | None = None):
    info = inspect_tmdl_bytes(data)
    lines = [
        f"/* Auto-generated TinyMaix model header ({sym_prefix}) */",
        "#pragma once",
        "#include <stdint.h>",
        "",
        f"#define {sym_prefix.upper()}_MDL_LEN ({len(data)})",
        f"#define {sym_prefix.upper()}_BUF_LEN ({info['buf_size']})",
        f"#define {sym_prefix.upper()}_IN_H    ({info['in_dims'][1]})",
        f"#define {sym_prefix.upper()}_IN_W    ({info['in_dims'][2]})",
        f"#define {sym_prefix.upper()}_IN_C    ({info['in_dims'][3]})",
        f"#define {sym_prefix.upper()}_OUT_C   ({info['out_dims'][3]})",
        "",
    ]
    if labels:
        lbl_str = ", ".join(f'"{l}"' for l in labels)
        lines.append(f"static const char* const {sym_prefix}_labels[{len(labels)}] = {{{lbl_str}}};")
        lines.append("")
    lines.append(f"static const uint8_t {sym_prefix}_mdl_data[{len(data)}] __attribute__((aligned(8))) = {{")
    for i in range(0, len(data), 16):
        chunk = ", ".join(f"0x{b:02x}" for b in data[i : i + 16])
        lines.append(f"    {chunk},")
    lines.append("};")
    lines.append("")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def print_summary(path: str, info: dict):
    print(f"Model: {path}")
    print(
        f"  Type={info['mdl_type']}  Flash={info['size']} B ({info['size']/1024:.1f} KB)  "
        f"RAM_buf={info['buf_size']} B  CRC32=0x{info['crc32']:08x}"
    )
    print(f"  Input={info['in_dims'][1:]}  Output={info['out_dims'][1:]}  Layers={info['layer_cnt']}")
    for l in info["layers"]:
        print(
            f"    [{l['idx']:02d}] {l['type']:<8} {str(l['in_dims'][1:]):<14} -> {str(l['out_dims'][1:]):<14} "
            f"size={l['size']:<6} in_oft={l['in_oft']:<5} out_oft={l['out_oft']:<5} "
            f"s={l['in_s']:.5f}/{l['out_s']:.5f}"
        )


def main():
    ap = argparse.ArgumentParser(description="Inspect or convert TinyMaix .tmdl <-> .h")
    ap.add_argument("input", help="Input .tmdl or .h file")
    ap.add_argument("--to-tmdl", help="Write extracted .tmdl binary to path")
    ap.add_argument("--to-header", help="Write C header to path")
    ap.add_argument("--prefix", default="custom", help="C symbol prefix for --to-header")
    ap.add_argument("--labels", default="", help="Comma-separated class labels")
    args = ap.parse_args()

    if args.input.endswith(".h"):
        data = header_to_bytes(args.input)
    else:
        data = open(args.input, "rb").read()

    info = inspect_tmdl_bytes(data)
    print_summary(args.input, info)

    if args.to_tmdl:
        os.makedirs(os.path.dirname(os.path.abspath(args.to_tmdl)), exist_ok=True)
        with open(args.to_tmdl, "wb") as f:
            f.write(data)
        print(f"  -> Wrote {args.to_tmdl} ({len(data)} bytes)")

    if args.to_header:
        os.makedirs(os.path.dirname(os.path.abspath(args.to_header)), exist_ok=True)
        lbls = [x.strip() for x in args.labels.split(",") if x.strip()] if args.labels else None
        bytes_to_header(data, args.prefix, args.to_header, lbls)
        print(f"  -> Wrote {args.to_header}")


if __name__ == "__main__":
    main()
