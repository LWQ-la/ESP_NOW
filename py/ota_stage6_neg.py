#!/usr/bin/env python3
"""阶段 6 负向 / 边界测试：验证 STM32 对非法 OTA 帧的拒绝能力（文档第 9 节阶段6判据）。
用法:  python ota_stage6_neg.py COM5
依赖:  python -m pip install pyserial
前置:  板子已跑 main_2.c(APP)，接线同阶段5/6；ESP-A 已接 PC；先单独跑过一次 ota_update.py 正向上传更佳。
说明:  每条命令都用唯一递增 seq，避免命中 STM32 的「同 seq+同 cmd 去重」误判。
判据:  除 ABORT 期望 status=0 外，其余非法帧都期望被拒(status!=0)或无 ACK；
       错 CRC 的 END 用例后，必须再发 HELLO 且原 APP 仍回 status=0，证明未误提交可安装 manifest。
"""
import sys, struct, time, zlib, serial

SOF=b"\xA5\x5A"; VER=1
CMD_HELLO,CMD_BEGIN,CMD_DATA,CMD_END,CMD_ABORT,CMD_ACK=0x01,0x10,0x11,0x12,0x14,0x7F
ST={0:"OK",1:"BAD_CMD",2:"BAD_LENGTH",3:"BAD_CRC",4:"BAD_STATE",5:"BUSY",6:"FLASH_ERROR"}

def crc16(data):
    c=0xFFFF
    for b in data:
        c^=b<<8
        for _ in range(8):
            c=((c<<1)^0x1021)&0xFFFF if c&0x8000 else (c<<1)&0xFFFF
    return c
def frame(cmd,seq,payload=b""):
    body=bytes((VER,cmd))+struct.pack("<HH",seq,len(payload))+payload
    return SOF+body+struct.pack("<H",crc16(body))
def read_ack(port,seq,orig,timeout):
    end=time.monotonic()+timeout; buf=bytearray()
    while time.monotonic()<end:
        buf.extend(port.read(256))
        while True:
            k=buf.find(SOF)
            if k<0:
                if buf and buf[-1]==SOF[0]: buf[:]=buf[-1:]
                else: buf.clear()
                break
            if k: del buf[:k]
            if len(buf)<8: break
            ln=struct.unpack_from("<H",buf,6)[0]
            if ln>192: del buf[0]; continue
            total=10+ln
            if len(buf)<total: break
            pkt=bytes(buf[:total]); del buf[:total]
            if crc16(pkt[2:-2])!=struct.unpack("<H",pkt[-2:])[0]: continue
            ver,cmd,rseq,rlen=struct.unpack_from("<BBHH",pkt,2)
            pay=pkt[8:8+rlen]
            if ver==VER and cmd==CMD_ACK and rseq==seq and rlen>=2 and pay[0]==orig:
                return pay[1]
    return None
def send(port,cmd,payload,seq,timeout=4.0):
    port.write(frame(cmd,seq,payload)); port.flush()
    return read_ack(port,seq,cmd,timeout)

def main():
    if len(sys.argv)<2:
        raise SystemExit("usage: python ota_stage6_neg.py COM5")
    port=serial.Serial(sys.argv[1],115200,timeout=0.05,write_timeout=3)
    seq=200                      # 从 200 起，远离正常上传用过的小 seq
    results=[]
    def case(cid,desc,payload_cmd,payload,expect_reject=True):
        nonlocal seq; seq+=1
        st=send(port,payload_cmd,payload,seq)
        got = "no ACK" if st is None else ST.get(st,hex(st))
        rejected = (st is None) or (st!=0)
        ok = rejected if expect_reject else (st==0)
        results.append((cid,desc,got,ok))
        print(f"{cid:4s} {'[PASS]' if ok else '[FAIL]'} {desc:52s} -> ACK={got}")

    # 基线：HELLO 必须正常
    seq+=1; hb=send(port,CMD_HELLO,b"",seq)
    print(f"baseline HELLO -> {ST.get(hb,'TIMEOUT') if hb is not None else 'no ACK'}  (需为 OK)\n")

    # E1 未 BEGIN 直接 DATA -> 期望被拒(BAD_STATE)
    case("E1","DATA without BEGIN (offset=0)",CMD_DATA,struct.pack("<I",0)+b"\x00"*16)
    # E2 BEGIN size=0 -> 期望被拒(BAD_LENGTH/RANGE)
    case("E2","BEGIN size=0",CMD_BEGIN,struct.pack("<II",0,0))
    # E3 BEGIN size>49152 -> 期望被拒
    case("E3","BEGIN size=0xC001(>48K)",CMD_BEGIN,struct.pack("<II",0xC001,0))
    # E4 BEGIN 合法，但乱序 offset -> 期望被拒(BAD_LENGTH/RANGE)
    size=2048; img=zlib.crc32(b"")
    seq+=1; sb=send(port,CMD_BEGIN,struct.pack("<II",size,0),seq)
    print(f"     (setup BEGIN size={size} -> {ST.get(sb,'?')})")
    seq+=1
    case("E4","DATA offset!=received (乱序 offset=512)",CMD_DATA,struct.pack("<I",512)+b"\xAB"*16)
    # E5 DATA 长度=0 -> 期望被拒
    seq+=1
    case("E5","DATA len=0",CMD_DATA,struct.pack("<I",0))
    # E6 DATA offset 越界(>size) -> 期望被拒
    seq+=1
    case("E6","DATA offset beyond size",CMD_DATA,struct.pack("<I",size+10)+b"\xAB"*16)
    # E7 错 CRC 的 END（前面只收了一部分/未收满，received!=size 也会拒）-> 期望被拒
    seq+=1
    case("E7","END wrong CRC / size mismatch",CMD_END,struct.pack("<II",size,0xDEADBEEF))
    # E8 未知命令 -> 期望 BAD_CMD
    seq+=1
    case("E8","unknown command 0x30",CMD_BEGIN if False else 0x30,b"\x00"*4)

    # ABORT：清理状态，期望 status=0(OK)
    seq+=1; ab=send(port,CMD_ABORT,b"",seq)
    rejected_ab = ab!=0
    results.append(("A1","ABORT -> expect OK(0)", "no ACK" if ab is None else ST.get(ab,hex(ab)), not rejected_ab))
    print(f"A1   {'[PASS]' if not rejected_ab else '[FAIL]'} ABORT (清理暂存状态)  -> ACK={ST.get(ab,'no ACK') if ab is not None else 'no ACK'}")

    # 关键旁证：错 CRC 的 END 之后，原 APP 必须仍然活着 -> 再发 HELLO
    seq+=1; hb2=send(port,CMD_HELLO,b"",seq)
    alive = (hb2==0)
    results.append(("A2","post-NACK HELLO (原APP未被误刷)", "no ACK" if hb2 is None else ST.get(hb2,hex(hb2)), alive))
    print(f"A2   {'[PASS]' if alive else '[FAIL]'} post-NACK HELLO 仍 status=0 (未误提交可安装 manifest)")

    port.close()
    npass=sum(1 for r in results if r[3])
    nfail=len(results)-npass
    print("\n"+"="*68)
    print(f"SUMMARY  PASS {npass} | FAIL {nfail} | total {len(results)}")
    for cid,desc,got,ok in results:
        print(f"  {cid:4s} {'PASS' if ok else 'FAIL'}  {desc:50s} ACK={got}")
    print("="*68)
    print("Watch 交叉核对: E1..E8 期间 g_frame_cnt 每次 +1(帧被解析)，")
    print("  g_last_ack_status 反映最后一条被拒状态；A1 后 g_last_ack_status=0。")
    print("若某条 [FAIL] 且 got=OK -> STM32 把非法帧当成合法接受了，需回查 ota_storage 边界判断。")

if __name__=="__main__":
    main()
