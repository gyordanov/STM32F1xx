#!/usr/bin/env python3
"""
test_http_transfer.py -- time and verify HTTP transfers to the D1S SD card.

Run it only while the machine is idle. Each round uploads random data to the root
of the card, downloads it, compares every byte and deletes it again.
The ESP32 does the upload and the download, grblHAL the delete and the listing,
so the card changes hands twice per round.

Usage:
    python3 tools/test_http_transfer.py 192.168.1.114
    python3 tools/test_http_transfer.py 192.168.1.114 --size-kb 1024 --rounds 5
"""

import argparse
import http.client
import json
import os
import sys
import time


def request(args, method, path, body=None, headers=None):
    """One request; a card that is changing hands answers 409 or 503: try again."""
    for attempt in range(6):
        conn = http.client.HTTPConnection(args.host, args.port, timeout=args.timeout)
        try:
            conn.request(method, path, body, dict(headers or {}, Connection="close"))
            resp = conn.getresponse()
            data = resp.read()
        finally:
            conn.close()
        if resp.status not in (409, 503) or method != "GET":
            break
        time.sleep(1)
    return resp.status, data


def upload(args, name, data):
    b = "----transfer" + os.urandom(8).hex()
    body = (f'--{b}\r\nContent-Disposition: form-data; name="path"\r\n\r\n/\r\n'
            f'--{b}\r\nContent-Disposition: form-data; name="{name}S"\r\n\r\n{len(data)}\r\n'
            f'--{b}\r\nContent-Disposition: form-data; name="myfiles"; filename="{name}"\r\n'
            f'Content-Type: application/octet-stream\r\n\r\n').encode() + data + f'\r\n--{b}--\r\n'.encode()
    return request(args, "POST", "/sdfiles?quiet=yes", body, {"Content-Type": f"multipart/form-data; boundary={b}"})


def names(args, extra=""):
    t = time.monotonic()
    status, body = request(args, "GET", "/sdfiles?path=/" + extra)
    took = time.monotonic() - t
    return {f["name"] for f in json.loads(body)["files"]} if status == 200 else None, took


def round_trip(args, n):
    name = f"xfer-{os.urandom(3).hex()}.bin"
    data = os.urandom(args.size_kb * 1024)
    ok, up, down = False, 0.0, 0.0
    try:
        t = time.monotonic()
        status, answer = upload(args, name, data)
        up = args.size_kb / (time.monotonic() - t)
        if status != 200 or b"failed" in answer:
            print(f"[{n}] upload: HTTP {status} {answer[:120]!r}")
        else:
            t = time.monotonic()
            status, got = request(args, "GET", "/sd/" + name)
            down = args.size_kb / (time.monotonic() - t)
            ok = status == 200 and got == data
            if ok:
                print(f"[{n}] upload {up:7.1f} KB/s   download {down:7.1f} KB/s   identical")
            else:
                same = next((i for i, (a, b) in enumerate(zip(data, got)) if a != b), min(len(data), len(got)))
                print(f"[{n}] MISMATCH: HTTP {status}, {len(got)} of {len(data)} bytes, first difference at {same}")
    except (OSError, http.client.HTTPException) as e:
        print(f"[{n}] FAILED: {type(e).__name__}: {e}")
    try:
        left, took = names(args, f"&action=delete&filename={name}")
        if left is None or name in left:
            print(f"    /{name} is still on the card")
            ok = False
        else:
            print(f"    deleted, {took:.2f} s with the listing")
    except (OSError, ValueError, KeyError, http.client.HTTPException) as e:
        print(f"    /{name} may still be on the card: {e}")
        ok = False
    return ok, up, down


def main():
    p = argparse.ArgumentParser(description="Time and verify HTTP transfers to the D1S SD card")
    p.add_argument("host")
    p.add_argument("--port", type=int, default=80)
    p.add_argument("--size-kb", type=int, default=512)
    p.add_argument("--rounds", type=int, default=3)
    p.add_argument("--timeout", type=float, default=60)
    args = p.parse_args()

    before, took = names(args)
    if before is None:
        sys.exit("the card is not available: is a job running?")
    print(f"listing: {len(before)} files in {took:.2f} s")
    runs = [round_trip(args, n) for n in range(1, args.rounds + 1)]
    good = [r for r in runs if r[0]]
    if good:
        print(f"average: upload {sum(r[1] for r in good) / len(good):.1f} KB/s, "
              f"download {sum(r[2] for r in good) / len(good):.1f} KB/s")
    after, _ = names(args)
    same = after == before
    print("card as before" if same else f"card changed: {before ^ (after or set())}")
    passed = same and len(good) == len(runs)
    print("PASS" if passed else "FAIL")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
