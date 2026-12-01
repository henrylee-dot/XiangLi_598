#!/usr/bin/env python3
"""在机器人上反复尝试连接热点，直到连上为止（兼容 Python 3.6）。

用法:
    sudo python3 wifi_connect.py                  # 默认连接配置 LH123
    sudo python3 wifi_connect.py --reload-every 0 # 不重载网卡驱动

只使用已有的 NetworkManager 配置，不会新建，也就不会产生 "LH123 1"。
"""
import argparse
import os
import subprocess
import sys
import time


def run(cmd, timeout=20):
    """执行命令，返回 (返回码, 输出)；超时返回 124。"""
    env = dict(os.environ, LC_ALL="C")
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           universal_newlines=True, env=env, timeout=timeout)
        return p.returncode, p.stdout.strip()
    except subprocess.TimeoutExpired:
        return 124, "timeout"
    except OSError as e:
        return 127, str(e)


def log(msg):
    print("[%s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


def is_connected(dev, profile):
    _, out = run(["nmcli", "-t", "-f", "DEVICE,STATE,CONNECTION", "dev"])
    return "%s:connected:%s" % (dev, profile) in out.splitlines()


def is_connecting(dev):
    _, out = run(["nmcli", "-t", "-f", "DEVICE,STATE", "dev"])
    return any(l.startswith(dev + ":connecting") for l in out.splitlines())


def wait_while_connecting(dev, limit):
    """系统正在自动连接时先等它，不去打断；最多等 limit 秒。"""
    end = time.time() + limit
    told = False
    while is_connecting(dev) and time.time() < end:
        if not told:
            log("already connecting, waiting up to %ds" % limit)
            told = True
        time.sleep(1)


def profile_exists(profile):
    """返回 True/False；NetworkManager 还没就绪时返回 None。"""
    rc, out = run(["nmcli", "-t", "-f", "NAME", "c", "show"])
    if rc != 0:
        return None
    return profile in out.splitlines()


def reload_driver(module):
    log("reloading driver %s" % module)
    rc, out = run(["modprobe", "-r", module], 30)
    if rc != 0:
        log("unload failed, skipped: %s" % out)
        return
    rc, out = run(["modprobe", module], 30)
    if rc != 0:
        log("load failed: %s" % out)
    time.sleep(10)


def main():
    ap = argparse.ArgumentParser(description="Keep trying to join the hotspot until connected")
    ap.add_argument("--profile", default="LH123", help="NetworkManager connection name")
    ap.add_argument("--dev", default="wlan0")
    ap.add_argument("--module", default="brcmfmac", help="wifi kernel module")
    ap.add_argument("--wait", type=int, default=40, help="max seconds per attempt")
    ap.add_argument("--interval", type=int, default=8, help="seconds between attempts")
    ap.add_argument("--reload-every", type=int, default=5,
                    help="reload driver after N failures, 0 = never")
    a = ap.parse_args()

    if os.geteuid() != 0:
        sys.exit("please run with sudo")

    n = 0
    while True:
        if is_connected(a.dev, a.profile):
            _, ip = run(["ip", "-4", "-o", "addr", "show", a.dev])
            log("CONNECTED to %s  %s" % (a.profile, ip))
            return
        exists = profile_exists(a.profile)
        if exists is None:
            log("NetworkManager not ready, will retry")
            time.sleep(a.interval)
            continue
        if not exists:
            sys.exit("connection %s does not exist, create it with nmcli first" % a.profile)

        wait_while_connecting(a.dev, a.wait)
        if is_connected(a.dev, a.profile):
            continue
        # 扫描被拒绝（正在扫描）是正常的，忽略结果
        run(["nmcli", "dev", "wifi", "rescan", "ifname", a.dev])
        time.sleep(4)
        wait_while_connecting(a.dev, a.wait)
        if is_connected(a.dev, a.profile):
            continue  # 等待期间已自动连上
        n += 1
        log("attempt %d: connecting to %s ..." % (n, a.profile))
        rc, out = run(["nmcli", "-w", str(a.wait), "c", "up", a.profile],
                      a.wait + 15)
        if rc == 0:
            continue
        log("failed: %s" % (out.splitlines()[-1] if out else "rc=%d" % rc))
        if a.reload_every > 0 and n % a.reload_every == 0:
            reload_driver(a.module)
        time.sleep(a.interval)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("stopped")
