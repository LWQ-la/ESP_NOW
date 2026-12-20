"""Minimal Windows serial test sender for the ESP-A USB bridge.
Install: py -m pip install pyserial
Usage: py ota_send.py COM5 --cmd hello
"""
import argparse, struct, time, serial
SOF=b'\xA5\x5A'; VER=1
CMD={'hello':0x01,'begin':0x10,'data':0x11,'end':0x12,'query':0x13,'abort':0x14}

def crc16(data):
    crc=0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8): crc=((crc<<1)^0x1021)&0xFFFF if crc&0x8000 else (crc<<1)&0xFFFF
    return crc

def frame(cmd, seq, payload=b''):
    body=bytes([VER,cmd])+struct.pack('<HH',seq,len(payload))+payload
    return SOF+body+struct.pack('<H',crc16(body))

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('port'); ap.add_argument('--baud',type=int,default=115200)
    ap.add_argument('--cmd',choices=CMD,default='hello'); ap.add_argument('--seq',type=int,default=1)
    ap.add_argument('--payload',default=''); ap.add_argument('--timeout',type=float,default=2.0)
    a=ap.parse_args(); payload=bytes.fromhex(a.payload) if a.payload else b''
    pkt=frame(CMD[a.cmd],a.seq,payload)
    with serial.Serial(a.port,a.baud,timeout=0.1) as s:
        s.reset_input_buffer(); s.write(pkt); s.flush(); print('TX:',pkt.hex(' '))
        end=time.time()+a.timeout; buf=bytearray()
        while time.time()<end:
            buf.extend(s.read(256))
            while True:
                i=buf.find(SOF)
                if i<0: buf.clear(); break
                if i: del buf[:i]
                if len(buf)<8: break
                n=struct.unpack_from('<H',buf,6)[0]
                total=10+n
                if n>192: del buf[0]; continue
                if len(buf)<total: break
                p=bytes(buf[:total]); del buf[:total]
                body=p[2:-2]; got=struct.unpack('<H',p[-2:])[0]
                if crc16(body)!=got: print('RX CRC ERROR'); continue
                ver,cmd,seq,l=struct.unpack_from('<BBHH',p,2)
                data=p[8:8+l]
                print(f'RX ver={ver} cmd=0x{cmd:02X} seq={seq} len={l} payload={data.hex()}')
                if cmd==0x7F and l>=2 and data[0]==CMD[a.cmd] and seq==a.seq:
                    print('APPLICATION ACK status=',data[1]); return
        raise SystemExit('ACK timeout: check channel/MAC/ESP bridges/STM32 OTA_Service')
if __name__=='__main__': main()
