#!/usr/bin/env python3
"""Stage 6 OTA uploader: PC -> ESP-A -> ESP-NOW -> ESP-B -> STM32 APP -> W25Q64.
Usage: python ota_update.py COM5 firmware.bin
Dependency: python -m pip install pyserial

Optional throttle (for flaky ESP-NOW/DMA links that stall under continuous
high-rate DATA bursts):
    python ota_update.py COM5 firmware.bin --frame-gap-ms 20
Only inserts a delay BETWEEN consecutive DATA frames. BEGIN/END, protocol,
CRC and all default behaviour are unchanged when the flag is omitted.
"""
import argparse, struct, time, zlib, serial

SOF=b"\xA5\x5A"
VER=1
MAX_PAYLOAD=192
CMD_BEGIN, CMD_DATA, CMD_END, CMD_ABORT = 0x10,0x11,0x12,0x14
CMD_ACK=0x7F

def crc16(data):
    c=0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c=((c<<1)^0x1021)&0xFFFF if c&0x8000 else (c<<1)&0xFFFF
    return c

def make_frame(cmd, seq, payload):
    body=bytes((VER,cmd))+struct.pack("<HH",seq,len(payload))+payload
    return SOF+body+struct.pack("<H",crc16(body))

def read_ack(port, seq, original_cmd, timeout):
    end=time.monotonic()+timeout
    buf=bytearray()
    while time.monotonic()<end:
        buf.extend(port.read(256))
        while True:
            k=buf.find(SOF)
            if k<0:
                # Preserve a trailing first SOF byte split across serial reads.
                keep = (len(buf) > 0 and buf[-1] == SOF[0])
                if keep:
                    buf[:] = buf[-1:]
                else:
                    buf.clear()
                break
            if k:
                del buf[:k]
            if len(buf)<8:
                break
            ln=struct.unpack_from("<H",buf,6)[0]
            total=10+ln
            if ln>MAX_PAYLOAD:
                del buf[0]
                continue
            if len(buf)<total:
                break
            pkt=bytes(buf[:total]); del buf[:total]
            body=pkt[2:-2]
            got=struct.unpack("<H",pkt[-2:])[0]
            if crc16(body)!=got:
                continue
            ver,cmd,rseq,rlen=struct.unpack_from("<BBHH",pkt,2)
            payload=pkt[8:8+rlen]
            if ver==VER and cmd==CMD_ACK and rseq==seq and rlen>=2 and payload[0]==original_cmd:
                return payload[1]
    return None

def transact(port, cmd, seq, payload, timeout, retries):
    packet=make_frame(cmd,seq,payload)
    for attempt in range(retries+1):
        port.write(packet); port.flush()
        status=read_ack(port,seq,cmd,timeout)
        if status is not None:
            if status!=0:
                raise RuntimeError(f"STM32 NACK cmd=0x{cmd:02X}, seq={seq}, status={status}")
            return
        # Only announce a retry when one will actually follow (attempt<retries).
        # This removes the misleading "retry 5/4" line on the final give-up.
        if attempt < retries:
            print(f"ACK timeout cmd=0x{cmd:02X} seq={seq}, retry {attempt+1}/{retries}")
    raise TimeoutError(f"No application ACK for cmd=0x{cmd:02X}, seq={seq} "
                       f"(gave up after {retries+1} sends)")

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("port",help="ESP-A USB serial COM port, e.g. COM5")
    ap.add_argument("firmware",help="APP binary (.bin), linked at 0x08004000")
    ap.add_argument("--baud",type=int,default=115200)
    ap.add_argument("--timeout",type=float,default=5.0)
    ap.add_argument("--retries",type=int,default=4)
    ap.add_argument("--frame-gap-ms",type=float,default=0.0,
                    help="Delay BETWEEN consecutive DATA frames (ms). 0 = no throttle "
                         "(default). Try 20 if the link stalls under continuous bursts.")
    args=ap.parse_args()

    with open(args.firmware,"rb") as f:
        image=f.read()
    if not image or len(image)>0xC000:
        raise SystemExit(f"Image size must be 1..49152 bytes; got {len(image)}")
    image_crc=zlib.crc32(image)&0xFFFFFFFF
    print(f"Image: {len(image)} bytes, CRC32=0x{image_crc:08X}")
    if args.frame_gap_ms>0:
        print(f"Throttle: {args.frame_gap_ms:g} ms gap between DATA frames "
              f"(BEGIN/END unaffected)")
    seq=1
    begin=struct.pack("<II",len(image),image_crc)
    with serial.Serial(args.port,args.baud,timeout=0.05,write_timeout=3) as port:
        port.reset_input_buffer()
        transact(port,CMD_BEGIN,seq,begin,max(args.timeout,15.0),args.retries)
        print("BEGIN accepted; W25Q64 staging area erased.")
        seq=(seq+1)&0xFFFF
        sent=0
        while sent<len(image):
            chunk=image[sent:sent+188]
            payload=struct.pack("<I",sent)+chunk
            transact(port,CMD_DATA,seq,payload,args.timeout,args.retries)
            sent+=len(chunk)
            seq=(seq+1)&0xFFFF
            print(f"\rTransferred {sent}/{len(image)} bytes ({sent*100/len(image):.1f}%)",end="",flush=True)
            # Throttle ONLY between DATA frames, and only when more remain.
            if args.frame_gap_ms>0 and sent<len(image):
                time.sleep(args.frame_gap_ms/1000.0)
        print()
        end=struct.pack("<II",len(image),image_crc)
        transact(port,CMD_END,seq,end,max(args.timeout,10.0),args.retries)
        print("END accepted: staged image CRC32 verified; install manifest committed.")
    print("Power-cycle/reset the STM32 to let Bootloader install the image.")

if __name__=="__main__":
    main()
