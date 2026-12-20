#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ota_stage7_neg.py  --  STM32 ESP8266 OTA  V3.7 阶段7 负向安装 / 链路健康 测试

作用：阶段7（Bootloader 安装）的验收主体发生在 Bootloader 上电流程里，
      必须靠「复位 + Keil 断点读 ota_install_result」取证，PC 端无法直接调用。
      本脚本负责【制造前置条件 + 证明拒绝路径干净】这一半：

  T1  baseline HELLO        : APP 还活着 -> ACK OK(status=0)
  T2  未提交 manifest 场景   : BEGIN(size=2048) -> 一帧 DATA -> 发【size 不符 / CRC 错】的 END
                              期望 END 被拒(非 OK)，manifest【不得提交】
  T3  ABORT 清理            : 复位暂存状态，避免污染后续测试 -> ACK OK
  T4  post-ABORT HELLO      : 原 APP 未被误刷，链路仍健康 -> ACK OK

  跑完本脚本 4/4 PASS 后，再去 Keil 里「复位 + 断点取 ota_install_result」做正向安装(7-1)、
  幂等(7-3)、负向安装(7-4) 的实物验收——详见配套测试步骤。

协议（与交接文档第4节 / ota_send.py / ota_update.py / ota_stage6_neg.py 完全一致）：
  帧 = A5 5A | Ver(01) | Cmd | Seq(2B LE) | Len(2B LE,0~192) | Payload | CRC16(2B LE)
  CRC-16/CCITT-FALSE: poly=0x1021 init=0xFFFF refin=false refout=false xorout=0x0000
  CRC 覆盖范围 = 从 Version 字节(下标2)起, 共 6+PayloadLen 字节 (不含 SOF 与 CRC 本身), 全小端
  命令: HELLO 0x01 BEGIN 0x10 DATA 0x11 END 0x12 QUERY 0x13 ABORT 0x14 ACK 0x7F
  状态: OK0 BAD_CMD1 BAD_LEN2 BAD_CRC3 BAD_STATE4 BUSY5 FLASH_ERR6
  ACK 负载 = [原命令, 状态], Length=2, Seq 必须与原请求一致才算确认

用法：
  pip install pyserial
  py ota_stage7_neg.py COM3
  py ota_stage7_neg.py COM3 --data-len 128 --end-payload-size 4096   # 自定义干扰参数
"""

import sys
import time
import argparse

try:
    import serial
except ImportError:
    print("需要 pyserial:  py -m pip install pyserial")
    sys.exit(1)

# ---- 协议常量 ----
SOF0, SOF1 = 0xA5, 0x5A
VER = 0x01
CMD_HELLO, CMD_BEGIN, CMD_DATA, CMD_END, CMD_QUERY, CMD_ABORT, CMD_ACK = \
    0x01, 0x10, 0x11, 0x12, 0x13, 0x14, 0x7F
ST = {0x00: "OK", 0x01: "BAD_CMD", 0x02: "BAD_LENGTH", 0x03: "BAD_CRC",
      0x04: "BAD_STATE", 0x05: "BUSY", 0x06: "FLASH_ERROR"}


def u16le(x):
    return bytes([x & 0xFF, (x >> 8) & 0xFF])


def u32le(x):
    return bytes([x & 0xFF, (x >> 8) & 0xFF, (x >> 16) & 0xFF, (x >> 24) & 0xFF])


def crc16_ccitt_false(data):
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFFFF


def make_frame(cmd, seq, payload=b"", force_bad_crc=False):
    """组一帧完整 OTA 帧。force_bad_crc=True 时故意把 CRC 末位翻 1 bit。"""
    body = bytes([VER, cmd]) + u16le(seq) + u16le(len(payload)) + payload
    crc = crc16_ccitt_false(body)
    if force_bad_crc:
        crc ^= 0x0001
    return bytes([SOF0, SOF1]) + body + u16le(crc)


class Link:
    def __init__(self, port, baud=115200, timeout=2.0):
        self.s = serial.Serial(port, baud, timeout=timeout)
        time.sleep(0.2)
        self.s.reset_input_buffer()
        self.seq = 201          # 从 201 起，绕开 ota_update / ota_stage6 已用区间，避免同 seq+cmd 去重吞帧

    def next_seq(self):
        s = self.seq
        self.seq += 1
        return s

    def send(self, frame):
        self.s.write(frame)
        self.s.flush()

    def read_ack(self, expect_cmd, expect_seq):
        """从字节流里滑窗找合法 ACK 帧(A5 5A 01 7F)，校验 seq 与原命令。
        返回 (original_cmd, status) 或 None。"""
        buf = bytearray()
        deadline = time.time() + self.s.timeout + 0.3
        while time.time() < deadline:
            chunk = self.s.read(1)
            if not chunk:
                continue
            buf += chunk
            # 找帧头
            if len(buf) >= 10 and buf[0] == SOF0 and buf[1] == SOF1 and buf[3] == CMD_ACK:
                plen = buf[6] | (buf[7] << 8)
                need = 10 + plen
                while len(buf) < need and time.time() < deadline:
                    more = self.s.read(need - len(buf))
                    if not more:
                        break
                    buf += more
                if len(buf) < need:
                    continue
                body = bytes(buf[2:8 + plen])
                rx_crc = buf[8 + plen] | (buf[9 + plen] << 8)
                calc = crc16_ccitt_false(body)
                if rx_crc == calc and plen >= 2:
                    ocmd = buf[8]
                    status = buf[9]
                    rseq = buf[4] | (buf[5] << 8)
                    if rseq == expect_seq and ocmd == expect_cmd:
                        return ocmd, status
                    # seq/cmd 不匹配：可能是上一条的迟到 ACK，跳过继续找
                    del buf[:need]
                    continue
                else:
                    del buf[:2]   # 假头，丢一字节重找
                    continue
            if len(buf) > 64:
                del buf[:len(buf) - 8]
        return None

    def request(self, cmd, payload=b"", force_bad_crc=False):
        """发一帧并等 ACK；ACK 里的 seq 用的是本请求的 seq。"""
        sq = self.next_seq()
        self.send(make_frame(cmd, sq, payload, force_bad_crc))
        return self.read_ack(cmd, sq)


def hx(b):
    return " ".join("%02X" % x for x in b)


# ---------- 用例 ----------
def t1_baseline(link, rows):
    r = link.request(CMD_HELLO)
    ok = (r is not None and r[1] == 0x00)
    rows.append(("T1", "baseline HELLO (APP alive)", "ACK=OK",
                 "OK" if ok else ("None/timeout" if r is None else ST.get(r[1], hex(r[1]))), ok))
    return ok


def t2_bad_end(link, rows, data_len, end_size):
    """BEGIN -> DATA -> 错 END，期望 END 被拒(非 OK)，证明 manifest 不提交。"""
    # BEGIN payload: size(4B LE) + imageCrc32(4B LE)  —— 声明 size=2048
    declared_size = 2048
    rb = link.request(CMD_BEGIN, u32le(declared_size) + u32le(0xDEADBEEF))
    begin_ok = (rb is not None and rb[1] == 0x00)
    # 一帧 DATA: offset(4B LE)=0 + 填充
    payload = u32le(0) + bytes((i & 0xFF) for i in range(data_len))
    rd = link.request(CMD_DATA, payload)
    # 错 END：total_size 与 BEGIN 声明(2048)不符 -> 应被判 BAD_STATE/BAD_LENGTH，绝不 OK
    re_ = link.request(CMD_END, u32le(end_size) + u32le(0xDEADBEEF))
    rejected = (re_ is not None and re_[1] != 0x00) or (re_ is None)
    detail = "begin=%s data=%s" % (
        ("OK" if begin_ok else "None"),
        (ST.get(rd[1], hex(rd[1])) if rd else "None"))
    got = "None/timeout" if re_ is None else ST.get(re_[1], hex(re_[1]))
    ok = begin_ok and rejected
    rows.append(("T2", "END size mismatch (must NOT commit)", "ACK!=OK", got, ok))
    if not ok:
        rows.append(("T2*", "  detail", detail, "", False))
    return ok


def t3_abort(link, rows):
    r = link.request(CMD_ABORT)
    ok = (r is not None and r[1] == 0x00)
    rows.append(("T3", "ABORT (clear staging state)", "ACK=OK",
                 "OK" if ok else ("None" if r is None else ST.get(r[1], hex(r[1]))), ok))
    return ok


def t4_after(link, rows):
    r = link.request(CMD_HELLO)
    ok = (r is not None and r[1] == 0x00)
    rows.append(("T4", "post-ABORT HELLO (APP intact)", "ACK=OK",
                 "OK" if ok else ("None" if r is None else ST.get(r[1], hex(r[1]))), ok))
    return ok


def main():
    ap = argparse.ArgumentParser(description="OTA V3.7 stage7 negative-install / link-health test")
    ap.add_argument("port", help="COM 口，例如 COM3")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--data-len", type=int, default=128, help="T2 里 DATA 负载字节数(<=188)")
    ap.add_argument("--end-payload-size", type=int, default=4096,
                    help="T2 错 END 声明的 total_size，需与 BEGIN 声明的 2048 不符")
    args = ap.parse_args()

    if args.data_len > 188:
        args.data_len = 188

    print("open %s @ %d | settle 1.0s | T2 data_len=%d  BEGIN declared=2048  END claim=%d"
          % (args.port, args.baud, args.data_len, args.end_payload_size))
    try:
        link = Link(args.port, args.baud)
    except Exception as e:
        print("无法打开串口: %s" % e)
        sys.exit(2)

    rows = []
    t1_baseline(link, rows)
    time.sleep(0.15)
    t2_bad_end(link, rows, args.data_len, args.end_payload_size)
    time.sleep(0.15)
    t3_abort(link, rows)
    time.sleep(0.15)
    t4_after(link, rows)
    link.s.close()

    print("\n" + "=" * 70)
    print("SUMMARY - copy this block into the handover doc")
    print("=" * 70)
    npass = nfail = 0
    for cid, name, exp, got, ok in rows:
        if cid.endswith("*"):
            print("     %-52s %s" % (name, got))
            continue
        verdict = "PASS" if ok else "FAIL"
        npass += ok
        nfail += (not ok)
        print("%-4s [%s] %-46s expect %-10s got %s" % (cid, verdict, name, exp, got))
    print("-" * 70)
    print("PASS %d | FAIL %d | total %d" % (npass, nfail, npass + nfail))
    print("=" * 70)
    print("判读:")
    print("  T2 got!=OK  -> 错 END 被拒, manifest 未提交 (关键: 防刷死) ; T4 OK -> 原 APP 完好.")
    print("  若 T2 竟然 got=OK -> END 误提交了 manifest, 复位后 Bootloader 会去装残缺镜像 -> 必须回查")
    print("     ota_storage.c / ota_installer.c 的 size & CRC 校验.")
    print("")
    print("接下来在 Keil 侧完成阶段7实物验收 (复位触发 + 断点取 ota_install_result):")
    print("  7-1 正向安装 : 先跑 ota_update.py 提交合法 manifest -> 复位 -> 断点读 = 1")
    print("  7-2 升级自检 : 跳转后 PC13 慢闪6次 + ALL_PASS=1")
    print("  7-3 幂等     : 再次复位 -> 断点读 = 0 (manifest 已擦, 不重装)")
    print("  7-4 负向安装 : 跑本脚本制造未提交场景 -> 复位 -> 断点读 = 0, APP 不被擦")
    print("  7-6 链路回归 : py ota_send.py COMx --cmd hello -> status=0 且 g_frame_cnt 递增")


if __name__ == "__main__":
    main()
