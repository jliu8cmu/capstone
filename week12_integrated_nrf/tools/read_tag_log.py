#!/usr/bin/env python3
import argparse
import time
from anchor_tool import open_port

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', required=True)
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=float, default=30)
    a = ap.parse_args()
    p = open_port(a.port, a.baud)
    start = time.monotonic()
    print('Reading tag logs. Press Ctrl+C to stop.', flush=True)
    try:
        while a.seconds <= 0 or time.monotonic() - start < a.seconds:
            line = p.read_line(time.perf_counter() + 0.25)
            if line:
                print(line.decode('ascii', 'replace'), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        p.close()


if __name__ == '__main__':
    main()


#Implementation approach inspired by ChatGPT