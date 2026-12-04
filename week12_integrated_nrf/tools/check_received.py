#!/usr/bin/env python3
import argparse
import collections
import csv
import struct

def crc16(data):
    crc = 0xffff
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return crc

def decode_payload(hexdata):
    raw = bytes.fromhex(hexdata)
    mfg = None
    i = 0
    while i < len(raw):
        length = raw[i]
        if length == 0 or i + 1 + length > len(raw):
            break
        if length >= 1 and raw[i + 1] == 0xff:
            mfg = raw[i + 2:i + 1 + length]
            break
        i += 1 + length
    if mfg is None and raw[:2] == b'\xff\xff':
        mfg = raw  
    if mfg is None or mfg[:2] != b'\xff\xff':
        raise ValueError('manufacturer data missing or unexpected company ID')
    packet = mfg[2:]
    if len(packet) < 12:
        raise ValueError('short packet')
    if crc16(packet[:-2]) != int.from_bytes(packet[-2:], 'little'):
        raise ValueError('CRC mismatch')
    version, seq, t0_ms, n = struct.unpack_from('<BHIB', packet)
    if version != 1 or n > 6 or len(packet) != 12 + 12 * n:
        raise ValueError('version / sample count / length mismatch')
    samples = [struct.unpack_from('<hhhhhh', packet, 8 + 12 * j) for j in range(n)]
    return {'seq': seq, 't0_ms': t0_ms, 'n': n, 'batt': packet[-4],
            'flags': packet[-3], 'samples': samples, 'raw_len': len(raw)}

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('csv_file')
    ap.add_argument('--instance', default='000000000001')
    a = ap.parse_args()
    good = bad = angles = duplicates = missing = segments = 0
    lengths = collections.Counter()
    counts = collections.Counter()
    flags = collections.Counter()
    keys = set()
    prev = None
    first = None
    with open(a.csv_file, newline='', encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            if row.get('instance') != a.instance:
                continue
            if row.get('kind') == 'A':
                angles += 1
            if row.get('kind') != 'P':
                continue
            try:
                d = decode_payload(row['payload_hex'])
            except (ValueError, TypeError, KeyError, struct.error) as e:
                bad += 1
                if bad <= 3:
                    print('Invalid payload:', e)
                continue
            good += 1
            lengths[d['raw_len']] += 1
            counts[d['n']] += 1
            flags[d['flags']] += 1
            key = (d['seq'], d['t0_ms'])
            if key in keys:
                duplicates += 1
                continue
            keys.add(key)
            if first is None:
                first = d
            if prev is not None:
                gap = (d['seq'] - prev['seq']) & 0xffff
                if 0 < gap < 0x8000:
                    missing += gap - 1
                else:
                    segments += 1
            prev = d
    print('Angle events:', angles)
    print('Valid payload events:', good, '| invalid:', bad)
    print('Payload byte lengths:', dict(lengths))
    print('Samples per packet:', dict(counts))
    print('Flags:', {hex(k): v for k, v in flags.items()})
    print('Distinct (seq, timestamp) packets:', len(keys), '| repeat events:', duplicates)
    if len(keys) > 1:
        print('Sequence gaps within forward-running observed segments:', missing)
        print('Possible restarts / out-of-order boundaries:', segments)
        print('Gaps include radio/serial loss AND packets overwritten before the next advertisement.')
        print('This is not an isolated RF packet-loss measurement; start/end omissions are excluded.')
    else:
        print('Too few distinct packets to measure sequence continuity.')
    if first:
        print('First packet: seq=%d n=%d t0_ms=%d' % (first['seq'], first['n'], first['t0_ms']))
        print('First sample [ax, ay, az, gx, gy, gz] raw int16:',
              first['samples'][0] if first['samples'] else None)
    print('Payload validity:', 'PASS' if good > 0 and bad == 0 else 'CHECK')
    return 0 if good > 0 and bad == 0 else 1

if __name__ == '__main__':
    raise SystemExit(main())


#Implementation approach inspired by ChatGPT