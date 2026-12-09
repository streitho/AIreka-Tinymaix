#!/usr/bin/env python3
"""
Converts a compiled BL702 firmware binary (*_bl702.bin) into a Sipeed M0sense
drag-and-drop UF2 image (Family ID 0x11DE784A, 256-byte payload per 512-byte UF2 block).
"""
import argparse
import os
import struct

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END    = 0x0AB16F30

UF2_FLAG_NOT_MAIN_FLASH    = 0x00000001
UF2_FLAG_FAMILY_ID_PRESENT = 0x00002000
M0SENSE_FAMILY_ID          = 0x11DE784A


def bin_to_uf2(bin_data: bytes, base_addr: int = 0) -> bytes:
    payload_sz = 256
    num_blocks = (len(bin_data) + payload_sz - 1) // payload_sz
    flags = UF2_FLAG_NOT_MAIN_FLASH | UF2_FLAG_FAMILY_ID_PRESENT
    out = bytearray()

    for blk_no in range(num_blocks):
        off = blk_no * payload_sz
        chunk = bin_data[off : off + payload_sz]
        data_476 = chunk.ljust(476, b"\x00")
        block = struct.pack(
            "<IIIIIIII476sI",
            UF2_MAGIC_START0,
            UF2_MAGIC_START1,
            flags,
            base_addr + off,
            payload_sz,
            blk_no,
            num_blocks,
            M0SENSE_FAMILY_ID,
            data_476,
            UF2_MAGIC_END,
        )
        assert len(block) == 512
        out.extend(block)
    return bytes(out)


def main():
    ap = argparse.ArgumentParser(description="Convert BL702 .bin to Sipeed M0sense .uf2")
    ap.add_argument("input_bin", help="Input *_bl702.bin file")
    ap.add_argument("output_uf2", nargs="?", help="Output .uf2 file")
    args = ap.parse_args()

    raw = open(args.input_bin, "rb").read()
    out_path = args.output_uf2 or (os.path.splitext(args.input_bin)[0] + ".uf2")
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    uf2 = bin_to_uf2(raw)
    with open(out_path, "wb") as f:
        f.write(uf2)
    print(f"[uf2_conv] {args.input_bin} ({len(raw)} B) -> {out_path} ({len(uf2)//512} blocks, {len(uf2)} B)")


if __name__ == "__main__":
    main()
