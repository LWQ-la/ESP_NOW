#!/usr/bin/env python3
# -*- coding: utf-8 -*-
'''
ota_stage8_regress.py  --  阶段 8 收尾 / 可靠性回归编排脚本（V3.8, 修订版 v3）

v3 修订原因（务必先读）
----------------------
v2 里所有子项都报 None / 用时 0.0s，但单独手跑 ota_update.py 正常。根因是
"用 sys.executable 起子进程"在 Windows 上的经典坑：

  * 你命令行用的是 py launcher（默认解释器，装了 pyserial）；
  * 而脚本里 sys.executable 指向的可能是"另一个"没装 pyserial 的 python；
  * 于是子脚本一 import serial 就 ModuleNotFoundError 秒退（用时约 0.0s），
    输出里只有 traceback，不含 Image:/BEGIN accepted，解析全成 None。
  * 另外 --py-dir/--tests-dir 的相对路径是相对当前目录解析的，你 cd 到
    py\ 下再跑时，py\py\ota_update.py 找不到。

v3 的三处修复：
  1) 子进程统一用 py -3 启动（Windows launcher，和你手动 py 选的是同一个
     解释器；非 Windows 自动回退 sys.executable），并注入 PYTHONUNBUFFERED。
  2) 子脚本路径自动探测：在 --py-dir / --tests-dir / 当前目录 / 本脚本所在
     目录 等多个候选里找存在的文件，cd 到哪一层都不怕。
  3) 任一子项 rc!=0 或解析不到关键字段时，直接把子脚本输出的最后若干行
     透传打印（如 No module named serial / could not open port），让报错
     立刻可见，而不是默默变 None。

顺序仍沿用 v2（负向回归会擦 manifest 故前置，正向安装取证收尾）：
    段1 stage6_neg(10/10) 段2 stage7_neg(4/4) -> 段3 重复正向升级取证 -> 段4 HELLO
只想做正向安装取证、不跑会擦 manifest 的负向回归，用 --skip-neg。

用法
----
    py ota_stage8_regress.py COM3 app.bin
    py ota_stage8_regress.py COM3 app.bin --rounds 3
    py ota_stage8_regress.py COM3 app.bin --skip-neg
    py ota_stage8_regress.py COM3 app.bin --py-dir py --tests-dir tests
退出码：可自动化子测试全通过返回 0，任一失败返回 1。
'''

import argparse
import os
import re
import subprocess
import sys
import tempfile
import time


# ------------------------------------------------ 解释器选择
def child_python():
    if os.name == "nt":
        return ["py", "-3"]
    return [sys.executable]


def child_env():
    env = dict(os.environ)
    env["PYTHONUNBUFFERED"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    return env


# ------------------------------------------------ 子脚本路径探测
def find_script(name, search_dirs):
    seen = []
    for d in search_dirs:
        if not d:
            continue
        rp = os.path.abspath(os.path.join(d, name))
        if rp in seen:
            continue
        seen.append(rp)
        if os.path.isfile(rp):
            return rp
    return None


# ------------------------------------------------ 工具调用层
def run_tool(script_path, args, log_path, tail_on_fail=14):
    if script_path is None or not os.path.isfile(script_path):
        msg = "找不到子脚本: %s\n  请用 --py-dir / --tests-dir 指定实际目录。" % script_path
        return None, -1, 0.0, msg
    cmd = child_python() + [script_path] + list(args)
    t0 = time.time()
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           timeout=900, text=True, encoding="utf-8",
                           errors="replace", env=child_env())
        out, rc = (p.stdout or ""), p.returncode
    except FileNotFoundError:
        return None, -1, 0.0, ("无法启动解释器 %r（Windows 需 py launcher）。" % cmd[0])
    except subprocess.TimeoutExpired as e:
        o = e.stdout
        out = (o.decode("utf-8", "replace") if isinstance(o, bytes) else (o or "")) if o else ""
        rc, out = -2, out + ("\n[TIMEOUT] %s 超过 900s\n" % script_path)
    dt = time.time() - t0
    with open(log_path, "w", encoding="utf-8") as f:
        f.write("$ " + " ".join(cmd) + "\n" + out)

    diag = None
    low = out or ""
    bad_markers = ("No module named", "Traceback (most recent call",
                   "could not open port", "PermissionError",
                   "FileNotFoundError", "ImportError", "SyntaxError")
    hit = any(m in low for m in bad_markers)
    if rc != 0 or hit:
        tail = "\n".join(("  | " + ln) for ln in low.strip().splitlines()[-tail_on_fail:])
        hint = ""
        if "No module named 'serial'" in low or "No module named serial" in low:
            hint = ("\n  [诊断] 子脚本所在解释器缺 pyserial。这正是 v2 全 None 的根因："
                    "手敲 py 能跑说明 py launcher 解释器已装，但子进程换了别的环境。\n"
                    "         现在已改用 py -3 启动；若仍报此错，请给 py -3 装："
                    "  py -3 -m pip install pyserial")
        elif "could not open port" in low or "PermissionError" in low:
            hint = ("\n  [诊断] 串口打不开：COM 口被占用（Keil 串口助手 / 上一次脚本未关）"
                    "或被其它程序占用。关掉占用者后重试。")
        diag = ("子脚本 %s 返回 rc=%d%s：\n%s%s"
                % (os.path.basename(str(script_path)), rc,
                   "（检测到异常）" if hit else "", tail, hint))
    return out, rc, dt, diag


def report_diag(diag):
    if diag:
        for ln in diag.splitlines():
            print("    " + ln)


def wait_enter(prompt):
    try:
        input(prompt)
    except EOFError:
        print("  (无交互输入，自动继续)")


# ------------------------------------------------ 解析层
def parse_update(out):
    size = crc = None
    if out:
        m = re.search(r"Image:\s*(\d+)\s*bytes.*?CRC32\s*=\s*(0x[0-9A-Fa-f]+)", out, re.S)
        if m:
            size, crc = int(m.group(1)), m.group(2).upper()
    return {
        "size": size, "crc32": crc,
        "begin_ok": bool(out) and "BEGIN accepted" in out,
        "end_ok": bool(out) and (("END accepted" in out) or ("manifest committed" in out)),
    }


def parse_passfail(out):
    if not out:
        return (None, None)
    m = re.search(r"PASS\s+(\d+)\s*\|\s*FAIL\s+(\d+)", out)
    return (int(m.group(1)), int(m.group(2))) if m else (None, None)


def parse_hello_status(out):
    if not out:
        return None
    m = re.search(r"status\s*=\s*(-?\d+)", out)
    return int(m.group(1)) if m else None


# ------------------------------------------------ 主流程
def main():
    ap = argparse.ArgumentParser(
        description="阶段8 收尾回归（负向前置 + 正向安装取证收尾，解释器/路径已加固）")
    ap.add_argument("port", help="ESP-A 串口号，如 COM3")
    ap.add_argument("bin", help="待上传的 APP raw BIN (<=49152 字节)")
    ap.add_argument("--rounds", type=int, default=3, help="重复完整升级次数，文档要求>=3")
    ap.add_argument("--py-dir", default="py", help="ota_update.py / ota_send.py 所在目录")
    ap.add_argument("--tests-dir", default="tests", help="ota_stage6/7_neg.py 所在目录")
    ap.add_argument("--skip-neg", action="store_true",
                    help="跳过会擦 manifest 的阶段6/7负向回归，只做正向安装+幂等+链路回归")
    ap.add_argument("--log-dir", default="logs_stage8", help="子脚本原始输出落盘目录")
    a = ap.parse_args()

    if not os.path.isfile(a.bin):
        print("[错误] 找不到镜像文件: %s （相对当前目录 %s）" % (a.bin, os.getcwd()))
        return 1

    try:
        os.makedirs(a.log_dir, exist_ok=True)
    except OSError:
        fallback = os.path.join(tempfile.gettempdir(), "logs_stage8")
        os.makedirs(fallback, exist_ok=True)
        print("[提示] 日志目录 %s 不可写，改用 %s" % (a.log_dir, fallback))
        a.log_dir = fallback

    script_dir = os.path.dirname(os.path.abspath(__file__))
    cwd = os.getcwd()
    py_cand = [a.py_dir, cwd, script_dir,
               os.path.join(script_dir, "py"), os.path.join(cwd, "py")]
    test_cand = [a.tests_dir, cwd, script_dir,
                 os.path.join(script_dir, "tests"), os.path.join(cwd, "tests")]

    update_py = find_script("ota_update.py", py_cand)
    send_py = find_script("ota_send.py", py_cand)
    neg6_py = find_script("ota_stage6_neg.py", test_cand)
    neg7_py = find_script("ota_stage7_neg.py", test_cand)

    print("=" * 70)
    print("阶段 8 收尾回归 v3  port=%s bin=%s rounds=%d skip_neg=%s"
          % (a.port, a.bin, a.rounds, a.skip_neg))
    print("子解释器: %s   当前目录: %s" % (" ".join(child_python()), cwd))
    print("执行顺序: [负向回归(会擦manifest, 前置)] -> [正向安装取证(收尾)] -> [链路回归]")
    print("=" * 70)

    def loc(p):
        return os.path.abspath(p) if p else "<未找到!>"
    print("[脚本定位] ota_update=%s" % loc(update_py))
    print("[脚本定位] ota_send  =%s" % loc(send_py))
    if not a.skip_neg:
        print("[脚本定位] stage6_neg=%s" % loc(neg6_py))
        print("[脚本定位] stage7_neg=%s" % loc(neg7_py))

    missing = [n for n, p in (("ota_update.py", update_py), ("ota_send.py", send_py)) if p is None]
    if not a.skip_neg:
        missing += [n for n, p in (("ota_stage6_neg.py", neg6_py),
                                   ("ota_stage7_neg.py", neg7_py)) if p is None]
    if missing:
        print("\n[错误] 以下子脚本在所有候选目录都没找到: %s" % ", ".join(missing))
        print("       请用 --py-dir / --tests-dir 指向它们真实所在的目录。")
        return 2

    rows, fail = [], 0
    p6 = f6 = p7 = f7 = None
    st = None

    if not a.skip_neg:
        print("\n--- 段1 阶段6 负向回归 (期望 10/10) [含ABORT,会擦manifest] ---")
        out, rc, dt, diag = run_tool(neg6_py, [a.port], os.path.join(a.log_dir, "stage6_neg.log"))
        report_diag(diag)
        p6, f6 = parse_passfail(out)
        ok6 = (p6 == 10 and f6 == 0); fail += 0 if ok6 else 1
        print("  stage6: PASS %s | FAIL %s -> %s" % (p6, f6, "PASS" if ok6 else "FAIL"))

        print("\n--- 段2 阶段7 负向安装回归 (期望 4/4, T2防刷死) [含ABORT,会擦manifest] ---")
        out, rc, dt, diag = run_tool(neg7_py, [a.port], os.path.join(a.log_dir, "stage7_neg.log"))
        report_diag(diag)
        p7, f7 = parse_passfail(out)
        ok7 = (p7 == 4 and f7 == 0); fail += 0 if ok7 else 1
        print("  stage7: PASS %s | FAIL %s -> %s" % (p7, f7, "PASS" if ok7 else "FAIL"))
    else:
        print("\n[已跳过阶段6/7负向回归 (--skip-neg)]")

    print("\n--- 段3 重复正向升级 + 安装取证 ---")
    print("说明: 以下每轮 上传->复位取值 全部完成之前不会再发任何擦manifest命令，")
    print("      因此每轮复位都应能读到 ota_install_result==1，再复位读到 ==0。")
    for r in range(1, a.rounds + 1):
        print("\n===== 升级轮次 %d/%d =====" % (r, a.rounds))
        wait_enter("  请先【复位一次 STM32】清除上一轮状态/残留 manifest，准备好后回车开始本轮上传 ... ")
        log = os.path.join(a.log_dir, "update_round%d.log" % r)
        out, rc, dt, diag = run_tool(update_py, [a.port, a.bin], log)
        report_diag(diag)
        info = parse_update(out)
        ok = info["begin_ok"] and info["end_ok"]
        fail += 0 if ok else 1
        rows.append(dict(round=r, size=info["size"], crc32=info["crc32"],
                         begin=info["begin_ok"], end=info["end_ok"],
                         t=round(dt, 1), ok=ok))
        print("  size=%s B  CRC32=%s  BEGIN=%s END=%s  用时=%.1fs  -> %s"
              % (info["size"], info["crc32"], "OK" if info["begin_ok"] else "NO",
                 "OK" if info["end_ok"] else "NO", dt, "PASS" if ok else "FAIL"))
        if not ok:
            print("  [提示] 本轮 BEGIN/END 未全部成功，manifest 可能未提交，复位读到的值不可信。")
            if not diag:
                print("  [提示] 无异常堆栈：多为串口/链路层问题，请看上面子脚本原样输出。")
            continue
        print("\n  >>> 本轮 manifest 已提交，请在 Keil 侧完成安装实物取证：")
        print("      1) 复位 STM32 -> 在 Bootloader/User/main.c 的 OTA_InstallIfPending()")
        print("         返回处断点命中 -> Watch 读 ota_install_result 应为 0x01")
        print("      2) 放行(Run) -> 跳转新 APP，PC13 慢闪6次自检通过")
        print("      3) 再次复位 -> 同断点读 ota_install_result 应为 0x00（manifest已擦,幂等）")
        wait_enter("  完成本轮 1/2/3 三步后回车进入下一轮 ... ")

    print("\n--- 段4 链路回归 HELLO (期望 status=0) ---")
    out, rc, dt, diag = run_tool(send_py, [a.port, "--cmd", "hello"],
                                os.path.join(a.log_dir, "hello.log"))
    report_diag(diag)
    st = parse_hello_status(out)
    okh = (st == 0); fail += 0 if okh else 1
    print("  HELLO status=%s -> %s" % (st, "PASS" if okh else "FAIL"))

    print("\n" + "=" * 70)
    print("SUMMARY - 阶段 8 回归 v3（复制此块进交接文档）")
    print("=" * 70)
    print("%-6s %-10s %-12s %-7s %-7s %-8s %s"
          % ("round", "size(B)", "CRC32", "BEGIN", "END", "t(s)", "result"))
    for x in rows:
        print("%-6d %-10s %-12s %-7s %-7s %-8s %s"
              % (x["round"], x["size"], x["crc32"],
                 "OK" if x["begin"] is True else ("NO" if x["begin"] is False else "-"),
                 "OK" if x["end"] is True else ("NO" if x["end"] is False else "-"),
                 x["t"], "PASS" if x["ok"] else "FAIL"))
    print("-" * 70)
    print("重复升级轮次   : %d (要求 >=3)" % len(rows))
    if not a.skip_neg:
        print("阶段6 负向     : PASS %s | FAIL %s (要求 10/0)" % (p6, f6))
        print("阶段7 负向安装 : PASS %s | FAIL %s (要求 4/0)" % (p7, f7))
    else:
        print("阶段6/7 负向   : 已跳过 (--skip-neg)")
    print("链路回归 HELLO : status=%s (要求 0)" % st)
    print("=" * 70)
    print("PC 侧可自动化项判定: %s" % ("全部通过" if fail == 0 else "存在 %d 项失败" % fail))
    print("\n【重要】本脚本收尾后再不要去跑 stage6/stage7 负向脚本(它们会擦 manifest)。")
    print("\n提醒：以下阶段 8 项属 Keil/实物项，本脚本无法自动判定，须单独取证：")
    print("  - 6.2 ARMCC5 编译 0 error + Bootloader map ROM<=0x3C00 + APP<=0xC000")
    print("  - 6.3 上电连续复位 5 次不擦写 0x7F0000 测试扇区（正式APP已去自检,见 main_3.c）")
    print("  - 6.3 正常上电 JEDEC=0xEF4017；断器件/断线时 LED 快闪停留（main_3.c 150ms 翻转）")
    print("  - 6.5 断 W25Q64 后复位 -> Bootloader 错误停留（main_4.c result==2 时 2s 慢闪，不擦不跳）")
    print("=" * 70)
    return 0 if fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
