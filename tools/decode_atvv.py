#!/usr/bin/env python3
"""Decode an ATVV v1.0 capture exported by the diagnostic firmware."""

import argparse
import re
import struct
import sys
import wave
from pathlib import Path

STEPS = (7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31,
         34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130,
         143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449,
         494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411,
         1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026,
         4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442,
         11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623,
         27086, 29794, 32767)
INDEX = (-1, -1, -1, -1, 2, 4, 6, 8)


def decode(text):
    """解析捕获日志并解码 ATVV 音频。

    Args:
        text: 包含完整捕获标记和数据记录的串口日志。

    Returns:
        PCM 采样、采样率、音频包数、丢弃数和同步事件数。

    Raises:
        ValueError: 日志不完整、数据损坏或音频编码不受支持。
    """
    begin = re.search(r"ATVV_CAPTURE_BEGIN 1 packets=(\d+) dropped=(\d+)", text)
    if not begin:
        raise ValueError("capture start marker missing")
    end = text.find("ATVV_CAPTURE_END", begin.end())
    if end < 0:
        raise ValueError("capture end marker missing; serial export is incomplete")
    lines = text[begin.end():end].splitlines()
    records = []
    for line in lines:
        if "ATVV_CAPTURE_" not in line:
            continue
        match = re.search(r"ATVV_CAPTURE_([AC]) ([0-9a-f]+)\s*$", line)
        if not match:
            raise ValueError("malformed capture record: " + line[:100])
        records.append((match[1], bytes.fromhex(match[2])))
    expected, dropped = map(int, begin.groups())
    actual = sum(kind == "A" for kind, _ in records)
    if actual != expected:
        raise ValueError(f"missing audio records: expected {expected}, got {actual}")
    if not actual:
        raise ValueError("capture contains no audio")

    predictor = index = 0
    samples = []
    sample_rate = None
    syncs = 0
    for kind, data in records:
        if kind == "C":
            if len(data) >= 4 and data[0] == 4:
                if data[2] not in (1, 2):
                    raise ValueError(f"unsupported audio codec {data[2]}")
                sample_rate = 16000 if data[2] == 2 else 8000
            elif len(data) >= 7 and data[0] == 10:
                predictor = int.from_bytes(data[4:6], "big", signed=True)
                index = min(data[6], 88)
                syncs += 1
            continue
        for byte in data:
            for nibble in (byte >> 4, byte & 15):
                step = STEPS[index]
                diff = (step >> 3) + ((step >> 2) if nibble & 1 else 0)
                diff += ((step >> 1) if nibble & 2 else 0) + (step if nibble & 4 else 0)
                predictor = max(-32768, min(32767, predictor + (-diff if nibble & 8 else diff)))
                index = max(0, min(88, index + INDEX[nibble & 7]))
                samples.append(predictor)
    if sample_rate is None:
        raise ValueError("v1.0 AUDIO_START with codec missing")
    return samples, sample_rate, actual, dropped, syncs


def main():
    """解析命令行参数，将日志解码成 WAV 并输出诊断信息。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="serial log including capture markers")
    parser.add_argument("wav", type=Path, help="output WAV")
    args = parser.parse_args()
    try:
        samples, rate, packets, dropped, syncs = decode(args.log.read_text(errors="replace"))
        with wave.open(str(args.wav), "wb") as output:
            output.setnchannels(1)
            output.setsampwidth(2)
            output.setframerate(rate)
            output.writeframes(struct.pack(f"<{len(samples)}h", *samples))
    except (ValueError, OSError) as exc:
        parser.exit(1, f"Error: {exc}\n")
    print(f"{packets} packets, {len(samples) / rate:.2f}s, {rate} Hz, {syncs} sync events: {args.wav}")
    if dropped:
        print(f"Warning: firmware dropped {dropped} records; audio is incomplete", file=sys.stderr)
    if not syncs:
        print("Warning: no AUDIO_SYNC; initial decoder state assumed zero", file=sys.stderr)


if __name__ == "__main__":
    main()
