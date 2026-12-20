#!/usr/bin/env python3
# rexd の put / get で X68000 実機とファイルをやり取りするクライアント
#
#   目的: ZMODEM の代わり。PPP を張ったまま送れるので、実機のリセットも PPP の張り直しも要らない。
#         (ftp.x は xip 上でデータ未着のまま受信を打ち切るので使えなかった)
#   rexd は起動時に -a で許可したアドレスからしか受けないので、そのホストで動かす。
#   標準ライブラリだけで動く (Python 3)。
#
#   HOST は実機の IP アドレス (--host は必須)。
#   送る:   python3 x68put.py --host HOST [--dir 'A:\XBIN'] FILE...   (実機側の名前は basename を大文字に)
#           python3 x68put.py --host HOST FILE --as ZT.X              (名前を変えて 1 個だけ送る)
#   取る:   python3 x68put.py --host HOST --get 'A:\XBIN\FOO.X' [--out foo.x]
#
#   プロトコル (rexd.c 参照):
#     put <path> <size>  -> "ready" -> 生データ <size> バイト -> "ok <size> <crc32>"
#     get <path>         -> "size <N>" -> 生データ N バイト -> "ok <N> <crc32>"
#   各応答の後に "rexd> " が来る。失敗は "rexd: put failed (...)" 等。
import socket, sys, os, time, argparse, zlib

PROMPT = b"rexd> "

class Rexd:
    def __init__(self, host, port, timeout):
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.buf = b""

    def _fill(self):
        chunk = self.s.recv(4096)
        if not chunk:
            raise EOFError("rexd が接続を閉じた")
        self.buf += chunk

    def until(self, mark):
        """mark まで読み、mark の手前を返す"""
        while mark not in self.buf:
            self._fill()
        head, _, self.buf = self.buf.partition(mark)
        return head

    def line(self):
        return self.until(b"\r\n").decode("latin-1")

    def exact(self, n):
        out = bytearray()
        take = min(n, len(self.buf))
        out += self.buf[:take]
        self.buf = self.buf[take:]
        while len(out) < n:
            chunk = self.s.recv(min(65536, n - len(out)))
            if not chunk:
                raise EOFError("データの途中で rexd が接続を閉じた (%d/%d)" % (len(out), n))
            out += chunk
        return bytes(out)

    def cmd(self, text):
        self.s.sendall(text.encode("latin-1") + b"\r\n")

    def close(self):
        # bye は送らず、こちらから先に切る。bye で実機に先に閉じさせると（こちらの FIN と
        # 重なって同時に閉じる形になると）xip がその後 TIME_WAIT のあたりで固まる。
        # 実機が受け身で閉じる (rexd は recv()==0 で close する) なら固まらない。
        self.s.close()

def check_ok(line, size, crc):
    """'ok <size> <crc>' を確かめる。駄目なら理由の文字列"""
    f = line.split()
    if len(f) != 3 or f[0] != "ok":
        return "応答が変: %r" % line
    if int(f[1]) != size:
        return "サイズ不一致: 実機 %s / こちら %d" % (f[1], size)
    if int(f[2], 16) != crc:
        return "CRC 不一致: 実機 %s / こちら %08x" % (f[2], crc)
    return None

def rate(n, dt):
    return "%d B / %.2f s = %d B/s" % (n, dt, n / dt if dt > 0 else 0)

def put(r, local, remote):
    data = open(local, "rb").read()
    crc = zlib.crc32(data) & 0xffffffff
    t0 = time.time()
    r.cmd("put %s %d" % (remote, len(data)))
    first = r.line()
    if first != "ready":
        r.until(PROMPT)
        return "put %s: %s" % (remote, first)
    r.s.sendall(data)
    res = check_ok(r.line(), len(data), crc)
    dt = time.time() - t0
    r.until(PROMPT)
    if res:
        return "put %s: %s" % (remote, res)
    print("put %s -> %s  %s  crc %08x" % (local, remote, rate(len(data), dt), crc), flush=True)
    return None

def get(r, remote, local):
    t0 = time.time()
    r.cmd("get %s" % remote)
    first = r.line()
    if not first.startswith("size "):
        r.until(PROMPT)
        return "get %s: %s" % (remote, first)
    size = int(first.split()[1])
    data = r.exact(size)
    crc = zlib.crc32(data) & 0xffffffff
    res = check_ok(r.line(), size, crc)
    dt = time.time() - t0
    r.until(PROMPT)
    if res:
        return "get %s: %s" % (remote, res)
    with open(local + ".part", "wb") as fp:
        fp.write(data)
    os.replace(local + ".part", local)
    print("get %s -> %s  %s  crc %08x" % (remote, local, rate(size, dt), crc), flush=True)
    return None

def main():
    p = argparse.ArgumentParser()
    p.add_argument("files", nargs="*", help="送るファイル")
    p.add_argument("--host", required=True, help="実機 (rexd) の IP アドレス")
    p.add_argument("--port", type=int, default=7008)
    p.add_argument("--dir", default="A:\\XBIN", help="実機側の置き場所")
    p.add_argument("--as", dest="as_name", help="送るのが 1 個のとき、実機側の名前")
    p.add_argument("--get", help="実機から取るファイル (実機のパス)")
    p.add_argument("--out", help="--get の保存先 (既定: basename を小文字に)")
    p.add_argument("--timeout", type=float, default=60.0)
    a = p.parse_args()

    if not a.files and not a.get:
        p.error("送るファイルか --get を指定して")
    if a.as_name and len(a.files) != 1:
        p.error("--as はファイル 1 個のときだけ")

    try:
        r = Rexd(a.host, a.port, a.timeout)
        r.until(PROMPT)
    except Exception as e:
        print("x68put: rexd (%s:%d) に繋がらない -- %s" % (a.host, a.port, e), file=sys.stderr)
        return 1

    errors = []
    try:
        for f in a.files:
            name = a.as_name or os.path.basename(f).upper()
            err = put(r, f, a.dir.rstrip("\\") + "\\" + name)
            if err:
                errors.append(err)
        if a.get:
            out = a.out or a.get.replace("\\", "/").rsplit("/", 1)[-1].rsplit(":", 1)[-1].lower()
            err = get(r, a.get, out)
            if err:
                errors.append(err)
    except Exception as e:
        errors.append("%s: %s" % (type(e).__name__, e))
    finally:
        r.close()

    for e in errors:
        print("x68put: " + e, file=sys.stderr)
    return 1 if errors else 0

if __name__ == "__main__":
    sys.exit(main())
