#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# ota_neg_batch.py -- STM32 OTA protocol layer (V3.4 stage 4) batch negative / edge test
#
# Sends malformed and edge-case OTA frames through ESP-A's USB serial, waits for an
# ACK, then probes with a normal HELLO to see whether the STM32 parser resynchronizes.
# Every expectation below is derived from ota_proto.c parser_byte() and from the
# OTA_Service() command dispatch actually flashed in app_main_ota.c.
#
# usage:
#   py ota_neg_batch.py COM3
#   py ota_neg_batch.py COM3 --dry          print frames + expectations, no serial
#   py ota_neg_batch.py COM3 --gap 1500     per-step settle time, ms
#   py ota_neg_batch.py COM3 --only N1,N7   run a subset
#
# Close every serial monitor / other script on that COM port before running.

import sys
import time

SOF0 = 0xA5
SOF1 = 0x5A
VER = 0x01
MAX_PAYLOAD = 192
CMD_ACK = 0x7F
ST_NAMES = {
    0x00: 'OK', 0x01: 'BAD_CMD', 0x02: 'BAD_LENGTH', 0x03: 'BAD_CRC',
    0x04: 'BAD_STATE', 0x05: 'BUSY', 0x06: 'FLASH_ERROR',
}


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build(cmd, seq, payload=b'', ver=VER, sof=(SOF0, SOF1), crc=None, declared_len=None):
    dl = declared_len if declared_len is not None else len(payload)
    body = bytes([ver, cmd, seq & 0xFF, (seq >> 8) & 0xFF, dl & 0xFF, (dl >> 8) & 0xFF]) + payload
    if crc is None:
        crc = crc16(body)
    return bytes([sof[0], sof[1]]) + body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def hexs(b):
    return ' '.join('%02X' % x for x in b)


# ---------------------------------------------------------------- test cases
# expect 'reject' : frame must NOT produce an OK ACK (silent drop, or BAD_* ACK if the
#                   parser is later upgraded to answer -- both count as correctly refused)
# expect ('ack', s) : frame must be ACKed with status s
# pollute : expected effect on the normal HELLO probe sent right after
#           'none'  probe1 already succeeds  (no residue)
#           'one'   probe1 fails, probe2 succeeds (one frame eaten, self-heals)
#           'flush' probe1+probe2 fail, filler needed (no frame timeout -- sec.9 defect)
CASES = [
    dict(id='N1', name='bad SOF (A6 5A)',
         frame=build(0x01, 1, crc=0x9755, sof=(0xA6, 0x5A)),
         expect='reject', pollute='none', doc='4-3'),
    dict(id='N2', name='bad CRC (55 97 -> 55 98)',
         frame=build(0x01, 1, crc=0x9855),
         expect='reject', pollute='none', doc='4-2 regress'),
    dict(id='N3', name='bad Version (ver=02, CRC valid)',
         frame=build(0x01, 1, ver=0x02),
         expect='reject', pollute='none', doc='4-4'),
    dict(id='N4', name='over-long Length (len=FFFF > 192)',
         frame=build(0x01, 1, declared_len=0xFFFF),
         expect='reject', pollute='none', doc='4-3'),
    dict(id='N5', name='truncated frame (6 of 10 bytes)',
         frame=build(0x01, 1)[:6],
         expect='reject', pollute='one', doc='4-5'),
    dict(id='N6', name='hang Length (len=C0=192, header only)',
         frame=build(0x01, 1, declared_len=MAX_PAYLOAD)[:8],
         expect='reject', pollute='flush', doc='4-5 / sec.9'),
    dict(id='N7', name='unknown command (cmd=20)',
         frame=build(0x20, 7),
         expect=('ack', 0x01), pollute='none', doc='4-6 BAD_CMD'),
    dict(id='N8', name='BEGIN wrong length (cmd=10, len=0, want 8)',
         frame=build(0x10, 8),
         expect=('ack', 0x02), pollute='none', doc='4-4 BAD_LENGTH'),
    dict(id='N9', name='DATA short length (cmd=11, len=2, want >=4)',
         frame=build(0x11, 9, payload=b'\x00\x00'),
         expect=('ack', 0x02), pollute='none', doc='4-4 BAD_LENGTH'),
]
FLUSH = bytes([0x00]) * 210


def parse_acks(buf):
    # ACK wire layout: A5 5A | ver | 7F | seqL seqH | lenL lenH | orig_cmd status | crcL crcH
    out = []
    i = 0
    n = len(buf)
    while i + 9 < n:
        if (buf[i] == SOF0 and buf[i + 1] == SOF1 and buf[i + 2] == VER
                and buf[i + 3] == CMD_ACK):
            ln = buf[i + 6] | (buf[i + 7] << 8)
            if ln >= 2 and i + 10 + ln <= n:
                got = buf[i + 8 + ln] | (buf[i + 9 + ln] << 8)
                calc = crc16(buf[i + 2:i + 8 + ln])
                if got == calc:
                    out.append((buf[i + 4] | (buf[i + 5] << 8), buf[i + 8], buf[i + 9]))
                    i += 10 + ln
                    continue
        i += 1
    return out


class Port:
    def __init__(self, port, baud=115200, settle=1.2):
        import serial
        self.s = serial.Serial(port, baud, timeout=0.05)
        try:
            self.s.dtr = False
            self.s.rts = False
        except Exception:
            pass
        self.settle = settle
        time.sleep(1.5)          # let CH340/ESP-A settle after open
        self.s.reset_input_buffer()

    def send(self, data):
        self.s.write(data)
        self.s.flush()

    def drain(self, wait):
        buf = bytearray()
        t0 = time.time()
        while time.time() - t0 < wait:
            r = self.s.read(256)
            if r:
                buf += r
            else:
                time.sleep(0.01)
        return bytes(buf)

    def request(self, data, wait=None):
        self.send(data)
        raw = self.drain(wait or self.settle)
        return raw, parse_acks(raw)

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass


HELLO_SENT = [0]


def probe(p, seq):
    HELLO_SENT[0] += 1
    return p.request(build(0x01, seq))


def run_case(p, case, seq_probe):
    raw, acks = p.request(case['frame'])
    if case['expect'] == 'reject':
        sent_ok = not any(a[2] == 0x00 for a in acks)
        exp_txt = 'no OK ACK (silent reject)'
    else:
        want_cmd = case['frame'][3]
        want_st = case['expect'][1]
        sent_ok = any(a[1] == want_cmd and a[2] == want_st for a in acks)
        exp_txt = 'ACK orig_cmd=%02X status=%d %s' % (want_cmd, want_st, ST_NAMES[want_st])

    lvl = 'none'
    _, a1 = probe(p, seq_probe)
    p.drain(0.3)
    if any(x[2] == 0x00 for x in a1):
        lvl = 'none'
    else:
        _, a2 = probe(p, seq_probe + 1)
        p.drain(0.3)
        if any(x[2] == 0x00 for x in a2):
            lvl = 'one'
        else:
            p.send(FLUSH)
            p.drain(0.6)
            _, a3 = probe(p, seq_probe + 2)
            lvl = 'flush' if any(x[2] == 0x00 for x in a3) else 'stuck'

    return dict(id=case['id'], name=case['name'], doc=case['doc'],
                frame=hexs(case['frame']), exp=exp_txt, n_raw=len(raw),
                acks=['orig_cmd=%02X status=%s' % (a[1], ST_NAMES.get(a[2], hex(a[2])))
                      for a in acks],
                sent_ok=sent_ok, pollute=lvl,
                pollute_ok=(lvl == case['pollute']))


def main():
    args = sys.argv[1:]
    if not args:
        print('usage: py ota_neg_batch.py COM3 [--dry] [--gap ms] [--only N1,N7]')
        return 2
    port = args[0]
    dry = '--dry' in args
    gap = 1200
    if '--gap' in args:
        gap = int(args[args.index('--gap') + 1])
    only = None
    if '--only' in args:
        only = set(x.strip().upper() for x in args[args.index('--only') + 1].split(','))
    cases = [c for c in CASES if (only is None or c['id'] in only)]

    if dry:
        print('DRY RUN - frames that would be sent on %s' % port)
        for c in cases:
            exp = ('ACK status=%d %s' % (c['expect'][1], ST_NAMES[c['expect'][1]])
                   if c['expect'] != 'reject' else 'reject (no OK ACK)')
            print('%s  %-46s' % (c['id'], c['name']))
            print('    TX   %s' % hexs(c['frame']))
            print('    exp  %-26s recovery=%s  [doc %s]' % (exp, c['pollute'], c['doc']))
        return 0

    p = Port(port, settle=gap / 1000.0)
    print('port %s open | %d cases | settle %.1fs' % (port, len(cases), gap / 1000.0))
    raw, acks = probe(p, 0x20)
    print('baseline HELLO -> %s' % (acks if acks else 'NO ACK: fix the link first (channel/MAC/wiring)'))
    if not acks:
        p.close()
        return 1
    p.drain(0.4)

    results = []
    seq = 0x30
    for c in cases:
        r = run_case(p, c, seq)
        seq += 4
        r['verdict'] = 'PASS' if (r['sent_ok'] and r['pollute_ok']) else (
            'WEAK' if r['sent_ok'] else 'FAIL')
        results.append(r)
        print('')
        print('%s [%s] %s' % (r['id'], r['verdict'], r['name']))
        print('    TX       : %s' % r['frame'])
        print('    expect   : %s | RX bytes: %d' % (r['exp'], r['n_raw']))
        print('    got ACK  : %s' % (', '.join(r['acks']) if r['acks'] else 'none'))
        print('    recovery : actual=%s expected=%s' % (r['pollute'], c['pollute']))
    p.close()

    print('')
    print('=' * 76)
    print('SUMMARY - copy this block into the handover doc')
    print('=' * 76)
    print('%-4s %-14s %-44s %-7s %-8s %s' % ('id', 'doc row', 'case', 'frame', 'recover', 'verdict'))
    for r in results:
        print('%-4s %-14s %-44s %-7s %-8s %s' % (
            r['id'], r['doc'], r['name'][:44],
            'ok' if r['sent_ok'] else 'BAD', r['pollute'], r['verdict']))
    print('')
    print('PASS %d | WEAK %d | FAIL %d | total %d' % (
        sum(1 for r in results if r['verdict'] == 'PASS'),
        sum(1 for r in results if r['verdict'] == 'WEAK'),
        sum(1 for r in results if r['verdict'] == 'FAIL'), len(results)))
    print('')
    print('script sent %d normal HELLO frames of its own (probes included)' % HELLO_SENT[0])
    n_valid = HELLO_SENT[0] + sum(1 for r in results if r['id'] in ('N7', 'N8', 'N9') and r['sent_ok'])
    print('so g_frame_cnt SHOULD have grown by about +%d (all HELLOs + the 3 accepted' % n_valid)
    print('   error-command frames N7/N8/N9). If it grew LESS, some HELLO was eaten.')
    print('')
    print('Keil Watch cross-check: g_frame_cnt must NOT have moved during N1..N6.')
    print('  N7 -> g_last_cmd_seen=0x20 g_last_ack_status=0x01')
    print('  N8 -> g_last_cmd_seen=0x10 g_last_ack_status=0x02')
    print('  N9 -> g_last_cmd_seen=0x11 g_last_ack_status=0x02')
    print('recovery=one (N5) / recovery=flush (N6) reproduce sec.9 "no frame timeout":')
    print('known limit, not a new defect. recovery=stuck = parser really deadlocks, needs')
    print('the timeout-reset patch before stage 5.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
