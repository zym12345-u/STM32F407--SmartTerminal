#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BMS 网关 Modbus RTU 读寄存器验证脚本
用途：通过 USB-RS485 读取 STM32 板上 BMS 数据（0x0020~0x002F），验证 Modbus 链路。
用法：
  python bms_modbus.py                 # 自动选 CH340 串口，读一次
  python bms_modbus.py --port COM9     # 强制指定串口
  python bms_modbus.py --loop 1        # 每 1 秒循环读取
  python bms_modbus.py --help
依赖：pip install pymodbus pyserial
"""
import argparse
import sys
import time

from pymodbus.client import ModbusSerialClient

# ---------- BMS 寄存器映射（与固件 ModbusTask.c 保持一致）----------
# 地址 : (名称, 单位/说明, 是否有符号)
REG_MAP = [
    (0x0020, "总压",     "mV",   False),
    (0x0021, "电流",     "0.1A", True),   # 正=放电, 负=充电
    (0x0022, "SOC",      "%",    False),
    (0x0023, "最高电芯", "mV",   False),
    (0x0024, "最低电芯", "mV",   False),
    (0x0025, "温度1",    "0.1°C", True),
    (0x0026, "温度2",    "0.1°C", True),
    (0x0027, "状态",     "",     False),
    (0x0028, "保护标志", "hex",  False),
    (0x0029, "均衡掩码", "hex",  False),
    (0x002A, "MOS状态",  "hex",  False),
    (0x002B, "电芯数",   "",     False),
    (0x002C, "电芯1",    "mV",   False),
    (0x002D, "电芯2",    "mV",   False),
    (0x002E, "电芯3",    "mV",   False),
    (0x002F, "电芯4",    "mV",   False),
]
SLAVE = 1
BAUD = 9600


def list_ports():
    """列出系统所有串口，返回 [(口, 描述), ...]"""
    try:
        from serial.tools import list_ports
        return [(p.device, p.description) for p in list_ports.comports()]
    except Exception as e:
        print(f"[警告] 无法枚举串口: {e}")
        return []


def pick_port(force=None):
    """选择串口：优先 CH340，排除 ST-Link；可强制指定"""
    ports = list_ports()
    if not ports:
        print("[错误] 没检测到任何串口，请检查 USB-RS485 是否插上。")
        sys.exit(1)
    print("=== 可用串口 ===")
    for dev, desc in ports:
        print(f"  {dev}  ({desc})")
    if force:
        print(f"\n[指定] 使用串口: {force}")
        return force
    # 自动选：优先描述含 CH340 / USB-SERIAL 的；排除 ST-Link / 串行设备(COM3)
    for dev, desc in ports:
        if any(k in desc.upper() for k in ("CH340", "USB-SERIAL", "USB TO UART")):
            print(f"\n[自动] 检测到 USB-RS485: {dev} ({desc})")
            return dev
    # 兜底选第一个非 COM3 的
    for dev, desc in ports:
        if dev.upper() != "COM3":
            print(f"\n[自动] 选择非调试口: {dev} ({desc})")
            return dev
    print("[错误] 找不到合适的串口，请用 --port 指定。")
    sys.exit(1)


def s16(v):
    return v - 0x10000 if v >= 0x8000 else v


def fmt(addr, raw):
    _, name, unit, signed = REG_MAP[addr - 0x0020]
    val = s16(raw) if signed else raw
    if unit == "hex":
        return f"0x{raw:04X}"
    if unit in ("0.1A", "0.1°C"):
        return f"{val/10:.1f} {unit.replace('0.1','')}"
    if unit:
        return f"{val} {unit}"
    return str(val)


def read_once(client):
    rr = client.read_holding_registers(address=0x0020, count=16, device_id=SLAVE)
    if rr.isError():
        print(f"[读取失败] {rr}")
        return False
    print(f"\n{'='*42}")
    print(f"  BMS 数据 (从站 {SLAVE}, 0x0020~0x002F)")
    print(f"{'='*42}")
    for i, (addr, name, unit, signed) in enumerate(REG_MAP):
        raw = rr.registers[i]
        print(f"  0x{addr:04X}  {name:<8} = {fmt(addr, raw)}")
    print(f"{'='*42}")
    return True


def main():
    ap = argparse.ArgumentParser(description="BMS Modbus RTU 读寄存器验证")
    ap.add_argument("--port", help="强制指定串口 (如 COM9)，不填则自动选 CH340")
    ap.add_argument("--loop", type=float, metavar="SEC",
                    help="循环读取，间隔秒数 (如 --loop 1)")
    args = ap.parse_args()

    port = pick_port(args.port)
    client = ModbusSerialClient(
        port=port, baudrate=BAUD, bytesize=8, parity="N",
        stopbits=1, timeout=1.0,
    )
    if not client.connect():
        print(f"[错误] 无法打开串口 {port}。检查是否被其他程序占用。")
        sys.exit(1)
    print(f"[已连接] {port} @ {BAUD} 8N1, 从站 {SLAVE}")

    try:
        if args.loop:
            print(f"[循环] 每 {args.loop}s 读一次，Ctrl+C 退出")
            while True:
                read_once(client)
                time.sleep(args.loop)
        else:
            ok = read_once(client)
            sys.exit(0 if ok else 2)
    except KeyboardInterrupt:
        print("\n[退出]")
    finally:
        client.close()


if __name__ == "__main__":
    main()
