#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MQTT 遥测验证脚本：订阅 stm32/dev01/telemetry，确认 JSON 中含 bms 对象。
用法：python bms_mqtt_check.py [--host 192.168.10.3] [--port 1883] [--count 2]
"""
import argparse
import json
import sys
import time

import paho.mqtt.client as mqtt

TOPIC = "stm32/dev01/telemetry"
got = {"n": 0, "bms_ok": False}


def on_connect(client, userdata, flags, rc, *a):
    if rc == 0:
        print(f"[已连接] broker, 订阅 {TOPIC}")
        client.subscribe(TOPIC)
    else:
        print(f"[连接失败] rc={rc}")


def on_message(client, userdata, msg):
    got["n"] += 1
    payload = msg.payload.decode("utf-8", errors="replace")
    print(f"\n--- 收到 #{got['n']} (topic={msg.topic}) ---")
    try:
        obj = json.loads(payload)
        print(json.dumps(obj, indent=2, ensure_ascii=False))
        if "bms" in obj:
            got["bms_ok"] = True
            print("\n[OK] 遥测包含 bms 对象:")
            print(json.dumps(obj["bms"], indent=2, ensure_ascii=False))
        else:
            print("\n[WARN] 遥测里没有 bms 字段!")
    except Exception as e:
        print(f"[原始] {payload}")
        print(f"[解析失败] {e}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.10.3")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--count", type=int, default=2, help="收到几条后退出")
    ap.add_argument("--timeout", type=int, default=20, help="最长等待秒数")
    args = ap.parse_args()

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="bms_check_pc")
    c.on_connect = on_connect
    c.on_message = on_message
    c.connect(args.host, args.port, keepalive=30)
    c.loop_start()

    t0 = time.time()
    try:
        while got["n"] < args.count and (time.time() - t0) < args.timeout:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        c.loop_stop()
        c.disconnect()

    print("\n" + "=" * 40)
    if got["bms_ok"]:
        print("[验证通过] 遥测 JSON 包含 bms 对象 ✓")
        sys.exit(0)
    elif got["n"] > 0:
        print("[验证失败] 收到了遥测，但没有 bms 字段 ✗")
        sys.exit(1)
    else:
        print("[超时] 没收到任何遥测消息，检查设备是否在线/已发布 ✗")
        sys.exit(2)


if __name__ == "__main__":
    main()
