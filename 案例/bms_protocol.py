#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SLMC607 BMS RS485 协议工具。

用途：
  1. 构造 A8 11 请求帧
  2. 解析 51 字节 BMS 回复
  3. 生成假 BMS 回复，供 F407 主站联调
  4. 可选：通过 USB-RS485 读真机

用法：
  python bms_protocol.py request
  python bms_protocol.py request --fun 4 --sub 1
  python bms_protocol.py simulate
  python bms_protocol.py parse "A8 11 02 2E ..."
  python bms_protocol.py serial COM3
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from typing import Dict, List, Optional

HEADER = 0xA8
DEV_ID = 0x11

FUN_GAIN = 0x01
FUN_BMS_DATA = 0x02
FUN_REG = 0x03
FUN_CTRL = 0x04

CTRL_NAMES = {
    0x01: "放电 MOS 开",
    0x02: "放电 MOS 关",
    0x03: "充电 MOS 开",
    0x04: "充电 MOS 关",
    0x05: "清告警",
    0x06: "进入船运/低功耗",
}

REG_NAMES = [
    "SysStatus", "CellBal1", "CellBal2", "CellBal3",
    "SysCtrl1", "SysCtrl2", "Protect1", "Protect2", "Protect3",
    "OVTrip", "UVTrip", "CCCfg",
]


def checksum(body: bytes) -> int:
    """8 位累加取反：整帧（含 CRC）求和为 0。"""
    return (0x100 - (sum(body) & 0xFF)) & 0xFF


def build_frame(fun: int, data: bytes = b"", dev_id: int = DEV_ID) -> bytes:
    """构造 A8 11 FUN LEN DATA CRC。"""
    body = bytes([HEADER, dev_id & 0xFF, fun & 0xFF, len(data) & 0xFF]) + data
    return body + bytes([checksum(body)])


def verify_frame(frame: bytes) -> bool:
    """整帧求和为 0 则校验通过。"""
    return len(frame) >= 5 and (sum(frame) & 0xFF) == 0


def parse_frame(frame: bytes) -> Dict:
    """拆出帧头、ID、功能码、数据区和校验。"""
    if len(frame) < 5:
        raise ValueError("帧太短，至少 5 字节")

    header, dev_id, fun, length = frame[0], frame[1], frame[2], frame[3]
    total = 4 + length + 1
    if len(frame) != total:
        raise ValueError(f"长度不一致：LEN={length}，整帧应为 {total}，实际 {len(frame)}")

    return {
        "header": header,
        "dev_id": dev_id,
        "fun": fun,
        "len": length,
        "data": frame[4:4 + length],
        "crc": frame[-1],
        "valid": verify_frame(frame),
    }


def encode_temp_c10(c10: int) -> int:
    """温度编码：bit15 符号位，低 15 位幅值，单位 0.1℃。

    注意：源码 TemChange() 末尾还有 *90/100 校准；
    这里只做协议层的符号-幅值编码，实测时以 25℃ 标定为准。
    """
    if c10 < 0:
        return 0x8000 | (abs(c10) & 0x7FFF)
    return c10 & 0x7FFF


def decode_temp_c10(raw: int) -> float:
    """温度解码：返回摄氏度浮点数。"""
    if raw & 0x8000:
        c10 = -(raw & 0x7FFF)
    else:
        c10 = raw & 0x7FFF
    return c10 / 10.0


def build_bms_response(
    cells_mv: List[int],
    pack_mv: Optional[int] = None,
    ts1_c: float = 25.0,
    current_a: float = 0.0,
    soc_pct: float = 80.0,
    balance_mask: int = 0,
) -> bytes:
    """生成 FUN=02 的 51 字节假回复，供 F407 联调。"""
    if not cells_mv:
        raise ValueError("至少给 1 节电压")

    cells = list(cells_mv[:15])
    cells += [0] * (15 - len(cells))
    if pack_mv is None:
        pack_mv = sum(cells_mv[:5])

    data = bytearray()
    for mv in cells:
        data += struct.pack(">H", max(0, min(0xFFFF, int(mv))))
    data += struct.pack(">H", max(0, min(0xFFFF, int(pack_mv))))
    data += struct.pack(">H", encode_temp_c10(int(round(ts1_c * 10))))
    data += struct.pack(">H", 0)  # TS2：BQ76920 无
    data += struct.pack(">H", 0)  # TS3：BQ76920 无
    data += struct.pack(">h", int(round(current_a * 100)))  # 0.01A，有符号
    data += struct.pack(">H", max(0, min(1000, int(round(soc_pct * 10)))))
    data += struct.pack(">I", balance_mask & 0xFFFFFFFF)

    if len(data) != 46:
        raise AssertionError(f"FUN=02 数据区应为 46 字节，实际 {len(data)}")

    return build_frame(FUN_BMS_DATA, bytes(data))


def parse_bms_data(data: bytes) -> Dict:
    """解析 FUN=02 的 46 字节数据区。"""
    if len(data) != 46:
        raise ValueError(f"FUN=02 数据区应为 46 字节，实际 {len(data)}")

    cells_all = [int.from_bytes(data[i * 2:i * 2 + 2], "big") for i in range(15)]
    pack_mv = int.from_bytes(data[30:32], "big")
    ts1_raw = int.from_bytes(data[32:34], "big")
    ts2_raw = int.from_bytes(data[34:36], "big")
    ts3_raw = int.from_bytes(data[36:38], "big")
    current_raw = int.from_bytes(data[38:40], "big", signed=True)
    soc_raw = int.from_bytes(data[40:42], "big")
    balance = int.from_bytes(data[42:46], "big")

    return {
        "cells_mv": cells_all[:5],
        "cells_mv_all": cells_all,
        "pack_mv": pack_mv,
        "ts1_c": decode_temp_c10(ts1_raw),
        "ts1_raw": ts1_raw,
        "ts2_raw": ts2_raw,
        "ts3_raw": ts3_raw,
        "current_a": current_raw / 100.0,
        "current_raw": current_raw,
        "soc_pct": soc_raw / 10.0,
        "soc_raw": soc_raw,
        "balance_mask": balance,
        "balance_cells": [i + 1 for i in range(32) if balance & (1 << i)],
    }


def parse_gain(data: bytes) -> Dict:
    if len(data) != 3:
        raise ValueError(f"FUN=01 数据区应为 3 字节，实际 {len(data)}")
    return {
        "gain_uv": int.from_bytes(data[0:2], "big"),
        "offset": data[2],
    }


def parse_regs(data: bytes) -> Dict:
    if len(data) != len(REG_NAMES):
        raise ValueError(f"FUN=03 数据区应为 {len(REG_NAMES)} 字节，实际 {len(data)}")
    return {name: data[i] for i, name in enumerate(REG_NAMES)}


def build_gain_response(gain_uv: int = 844, offset: int = 0) -> bytes:
    """FUN=01：2 字节增益 + 1 字节 offset，共 3 字节数据。"""
    data = struct.pack(">H", gain_uv & 0xFFFF) + bytes([offset & 0xFF])
    return build_frame(FUN_GAIN, data)


def build_regs_response(values: Optional[Dict[str, int]] = None) -> bytes:
    """FUN=03：12 字节 BQ 寄存器快照；未给的字段默认 0。"""
    src = values or {}
    data = bytes(int(src.get(name, 0)) & 0xFF for name in REG_NAMES)
    return build_frame(FUN_REG, data)


def request_frame(fun: int, sub: int = 0x00) -> bytes:
    if fun == FUN_CTRL:
        return build_frame(fun, bytes([sub & 0xFF]))
    return build_frame(fun, b"\x00")


def cmd_request(args: argparse.Namespace) -> None:
    fun = args.fun
    if fun == FUN_CTRL:
        sub = args.sub
        frame = build_frame(fun, bytes([sub & 0xFF]))
        print(f"{CTRL_NAMES.get(sub, '未知子命令')}: {frame.hex(' ').upper()}")
        return
    frame = request_frame(fun)
    print(frame.hex(" ").upper())


def cmd_simulate(args: argparse.Namespace) -> None:
    frame = build_bms_response(
        cells_mv=[3700, 3710, 3690, 3720, 3680],
        ts1_c=25.0,
        current_a=-0.20,
        soc_pct=80.0,
        balance_mask=0b00001,
    )
    print("假 BMS 回复：")
    print(frame.hex(" ").upper())
    print()
    print("解析结果：")
    print(parse_bms_data(parse_frame(frame)["data"]))


def cmd_parse(args: argparse.Namespace) -> None:
    raw = bytes.fromhex(args.hex.replace("0x", "").replace("0X", ""))
    frame = parse_frame(raw)
    print(f"帧头=0x{frame['header']:02X} ID=0x{frame['dev_id']:02X} "
          f"FUN=0x{frame['fun']:02X} LEN={frame['len']} CRC=0x{frame['crc']:02X} "
          f"校验={'OK' if frame['valid'] else 'FAIL'}")

    if frame["fun"] == FUN_BMS_DATA:
        print(parse_bms_data(frame["data"]))
    elif frame["fun"] == FUN_GAIN:
        print(parse_gain(frame["data"]))
    elif frame["fun"] == FUN_REG:
        print(parse_regs(frame["data"]))
    else:
        print(frame["data"].hex(" ").upper())


def cmd_serial(args: argparse.Namespace) -> None:
    try:
        import serial  # type: ignore
    except ImportError:
        print("需要 pyserial：pip install pyserial", file=sys.stderr)
        sys.exit(1)

    frame = request_frame(FUN_BMS_DATA)
    with serial.Serial(args.port, 115200, timeout=1.0) as ser:
        ser.reset_input_buffer()
        ser.write(frame)
        print(f"TX: {frame.hex(' ').upper()}")
        resp = ser.read(51)
        if not resp:
            print("没有收到回复：先查 A/B、GND、DE/RE、波特率。", file=sys.stderr)
            sys.exit(2)
        print(f"RX: {resp.hex(' ').upper()}")
        parsed = parse_frame(resp)
        print(f"校验={'OK' if parsed['valid'] else 'FAIL'}")
        if parsed["fun"] == FUN_BMS_DATA:
            print(parse_bms_data(parsed["data"]))


def _read_one_frame(ser) -> Optional[bytes]:
    """从串口读一整帧：先读 5 字节头，再按 LEN 读剩余。"""
    head = ser.read(1)
    if not head:
        return None

    buf = bytearray(head)
    while len(buf) < 5:
        chunk = ser.read(5 - len(buf))
        if not chunk:
            return None
        buf += chunk

    total = 4 + buf[3] + 1
    while len(buf) < total:
        chunk = ser.read(total - len(buf))
        if not chunk:
            return None
        buf += chunk
    return bytes(buf[:total])


def cmd_serve(args: argparse.Namespace) -> None:
    """把 PC + USB-RS485 变成 BMS 从机，供 F407 主站联调。"""
    try:
        import serial  # type: ignore
    except ImportError:
        print("需要 pyserial：pip install pyserial", file=sys.stderr)
        sys.exit(1)

    cells = [int(x.strip()) for x in args.cells.split(",") if x.strip()]
    if not cells:
        print("--cells 至少给 1 节，例如 3700,3710,3690,3720,3680", file=sys.stderr)
        sys.exit(1)

    ser = serial.Serial(args.port, 115200, timeout=0.05)
    print(f"BMS simulator on {args.port} @115200-8N1")
    print(f"cells={cells} temp={args.temp}C current={args.current}A soc={args.soc}% "
          f"balance=0x{args.balance:08X}")
    print("等待 F407 请求：A8 11 02 01 00 44；Ctrl-C 退出。")

    try:
        while True:
            frame = _read_one_frame(ser)
            if frame is None:
                continue

            if not verify_frame(frame):
                print(f"RX bad checksum: {frame.hex(' ').upper()}")
                continue

            try:
                parsed = parse_frame(frame)
            except ValueError as exc:
                print(f"RX parse error: {exc}")
                continue

            if parsed["dev_id"] != DEV_ID:
                continue

            fun = parsed["fun"]
            if fun == FUN_BMS_DATA:
                resp = build_bms_response(
                    cells_mv=cells,
                    ts1_c=args.temp,
                    current_a=args.current,
                    soc_pct=args.soc,
                    balance_mask=args.balance,
                )
            elif fun == FUN_GAIN:
                resp = build_gain_response(args.gain, args.offset)
            elif fun == FUN_REG:
                resp = build_regs_response()
            elif fun == FUN_CTRL:
                sub = parsed["data"][0] if parsed["data"] else 0
                print(f"RX ctrl: {CTRL_NAMES.get(sub, '未知')}（BMS 原固件不应答）")
                continue
            else:
                continue

            if args.delay > 0:
                time.sleep(args.delay)
            ser.write(resp)
            print(f"RX {frame.hex(' ').upper()} -> TX {resp.hex(' ').upper()}")
    except KeyboardInterrupt:
        print("\nbye")
    finally:
        ser.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="SLMC607 BMS RS485 协议工具")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_req = sub.add_parser("request", help="打印请求帧")
    p_req.add_argument("--fun", type=lambda x: int(x, 0), default=FUN_BMS_DATA,
                       choices=[FUN_GAIN, FUN_BMS_DATA, FUN_REG, FUN_CTRL])
    p_req.add_argument("--sub", type=lambda x: int(x, 0), default=0x01,
                       help="FUN=04 子命令：1~6")
    p_req.set_defaults(func=cmd_request)

    p_sim = sub.add_parser("simulate", help="打印假 BMS 回复并解析")
    p_sim.set_defaults(func=cmd_simulate)

    p_parse = sub.add_parser("parse", help="解析十六进制帧")
    p_parse.add_argument("hex", help='例如 "A8 11 02 01 00 44"')
    p_parse.set_defaults(func=cmd_parse)

    p_serial = sub.add_parser("serial", help="通过 USB-RS485 读真机")
    p_serial.add_argument("port", help="COM3 / /dev/ttyUSB0")
    p_serial.set_defaults(func=cmd_serial)

    p_serve = sub.add_parser("serve", help="把 PC 变成 BMS 从机模拟器，供 F407 主站联调")
    p_serve.add_argument("port", help="COM3 / /dev/ttyUSB0")
    p_serve.add_argument("--cells", default="3700,3710,3690,3720,3680",
                         help="5 节电压 mV，逗号分隔")
    p_serve.add_argument("--temp", type=float, default=25.0, help="TS1 温度 ℃")
    p_serve.add_argument("--current", type=float, default=-0.2, help="电流 A，负=放电")
    p_serve.add_argument("--soc", type=float, default=80.0, help="SOC %%")
    p_serve.add_argument("--balance", type=lambda x: int(x, 0), default=0,
                         help="均衡掩码，如 0b00001")
    p_serve.add_argument("--gain", type=lambda x: int(x, 0), default=844, help="FUN=01 增益")
    p_serve.add_argument("--offset", type=lambda x: int(x, 0), default=0, help="FUN=01 offset")
    p_serve.add_argument("--delay", type=float, default=0.005, help="回复前延时 s")
    p_serve.set_defaults(func=cmd_serve)

    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
