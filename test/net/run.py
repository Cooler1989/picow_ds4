#!/usr/bin/env python3
"""Uses the update server as a phone or laptop would. Runs in the container of
scripts/test-net.sh: run.py SERVER UPDATE_FILE TEST"""

import json
import os
import re
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

SERVER, FILE, TEST = sys.argv[1:]
ROOT = Path(__file__).resolve().parents[2]
HOST = "192.168.4.1"
UPDATE = Path(FILE).read_bytes()


def run(*command, **options):
    return subprocess.run(command, check=True, capture_output=True, text=True, **options).stdout


class Server:
    """The car in update mode, and this computer joined to its network."""

    def __enter__(self):
        self.process = subprocess.Popen([SERVER], stdout=subprocess.PIPE, text=True,
                                        env={**os.environ, "PRECONFIGURED_TAPIF": "tap0"})
        assert self.process.stdout.readline() == "serving\n"
        run("ip", "link", "set", "tap0", "up")
        lease = subprocess.run(["udhcpc", "-i", "tap0", "-n", "-q", "-f", "-t", "5", "-T", "1",
                                "-s", "/bin/true"], capture_output=True, text=True)
        self.address = re.search(r"lease of (\S+) obtained", lease.stderr + lease.stdout)[1]
        run("ip", "addr", "replace", self.address + "/24", "dev", "tap0")
        return self

    def __exit__(self, *_):
        self.process.kill()
        self.process.wait()

    def restarted(self):
        out, _ = self.process.communicate(timeout=10)
        assert self.process.returncode == 0, out
        return out.splitlines()[-1]

    def running(self):
        return self.process.poll() is None


def curl(path, *options):
    out = run("curl", "-sS", "-m", "30", "-w", "\n%{http_code}", *options, f"http://{HOST}{path}")
    body, _, status = out.rpartition("\n")
    return int(status), body


def upload(data, *options):
    with tempfile.NamedTemporaryFile() as file:
        file.write(data)
        file.flush()
        return curl("/update", "-X", "POST", "-H", "X-OTA: 1", "-T", file.name, *options)


def curl_fails():
    return subprocess.run(["curl", "-s", "-m", "1", f"http://{HOST}/status"],
                          capture_output=True).returncode != 0


def connect(data=b""):
    connection = socket.create_connection((HOST, 80), timeout=10)
    connection.sendall(data)
    return connection


def upload_head(size):
    return f"POST /update HTTP/1.1\r\nHost: x\r\nX-OTA: 1\r\nContent-Length: {size}\r\n\r\n".encode()


def receive(connection):
    data = b""
    while part := connection.recv(4096):
        data += part
    return data


def test_page_and_status():
    with Server() as server:
        assert server.address == "192.168.4.16", server.address
        status, body = curl("/")
        assert (status, body) == (200, (ROOT / "ota/net/page.html").read_text())
        assert json.loads(curl("/status")[1]) == {
            "board": "picow_ds4", "version": "test 1", "slot": "A"}
        assert curl("/favicon.ico")[0] == 404
        # Many in a row: closed connections must not use everything up
        for _ in range(30):
            assert curl("/status")[0] == 200
        assert server.running()


def test_update():
    with Server() as server:
        status, body = upload(UPDATE)
        assert (status, json.loads(body)) == (200, {"ok": "Installed, restarting"})
        assert server.restarted() == "restart: slot B, on trial"


def test_cancel():
    with Server() as server:
        assert curl("/cancel", "-X", "POST")[0] == 403
        assert curl("/cancel", "-X", "POST", "-H", "X-OTA: 1")[0] == 200
        assert server.restarted() == "restart: slot A"


def test_refused():
    with Server() as server:
        status, body = upload(b"x" * 300_000)
        assert (status, json.loads(body)) == (400, {"error": "This is not an update file"})
        damaged = bytearray(UPDATE)
        damaged[len(UPDATE) * 3 // 4] ^= 1
        status, body = upload(damaged)
        assert (status, json.loads(body)) == (400, {"error": "The file is damaged"})
        status, body = upload(UPDATE[:-1000])
        assert (status, json.loads(body)) == (400, {"error": "The file is incomplete"})
        assert upload(b"x" * 3_000_000, "-H", "Expect:")[0] == 413
        assert curl("/update", "-X", "POST", "--data-binary", "abc")[0] == 403
        assert b" 431 " in receive(connect(b"GET / HTTP/1.1\r\nX: " + b"y" * 1100))
        # A good one still works after all that
        assert upload(UPDATE)[0] == 200
        assert server.restarted() == "restart: slot B, on trial"


def test_connection_lost():
    with Server() as server:
        for size in (0, 100, 256, 5_000, 400_000, len(UPDATE) - 1):
            connect(upload_head(len(UPDATE)) + UPDATE[:size]).close()
            time.sleep(0.1)
        assert curl("/status")[0] == 200
        assert upload(UPDATE)[0] == 200
        assert server.restarted() == "restart: slot B, on trial"


def test_two_at_once():
    with Server() as server:
        first = connect(upload_head(len(UPDATE)) + UPDATE[:100_000])
        status, body = upload(UPDATE)
        assert (status, json.loads(body)) == (409, {"error": "Another update is running"})
        first.sendall(UPDATE[100_000:])
        assert b" 200 " in receive(first)
        assert server.restarted() == "restart: slot B, on trial"


def test_phone_gone():
    """No connection is closed, there is just silence. They time out."""
    with Server() as server:
        stalled = [connect(upload_head(len(UPDATE)) + UPDATE[:50_000]), connect(b"GET /"),
                   connect(), connect()]
        assert curl_fails(), "a fifth connection should be refused"
        time.sleep(6)
        assert upload(UPDATE)[0] == 200
        assert server.restarted() == "restart: slot B, on trial"
        assert len(stalled) == 4


def test_small_pieces():
    with Server() as server:
        connection = connect()
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        for byte in upload_head(len(UPDATE)):
            connection.sendall(bytes([byte]))
        sent = 0
        for size in range(1, 1300):
            connection.sendall(UPDATE[sent:sent + size])
            sent += size
        connection.sendall(UPDATE[sent:])
        assert b" 200 " in receive(connection)
        assert server.restarted() == "restart: slot B, on trial"


def test_bad_reception():
    """Every tenth packet to the car is lost."""
    with Server() as server:
        try:
            run("tc", "qdisc", "add", "dev", "tap0", "root", "netem", "loss", "10%", "delay", "3ms")
        except subprocess.CalledProcessError as error:
            return f"SKIPPED, no packet loss on this kernel: {error.stderr.strip()}"
        assert upload(UPDATE)[0] == 200
        assert server.restarted() == "restart: slot B, on trial"


def test_script():
    """scripts/ota.sh, already connected to the car."""
    with Server() as server:
        out = run(ROOT / "scripts/ota.sh", FILE, stderr=None)
        assert "Installed" in out, out
        assert server.restarted() == "restart: slot B, on trial"
    with Server(), tempfile.NamedTemporaryFile(suffix=".ota") as bad:
        bad.write(UPDATE[:1000])
        bad.flush()
        result = subprocess.run([ROOT / "scripts/ota.sh", bad.name], capture_output=True, text=True)
        assert result.returncode != 0 and "incomplete" in result.stderr, result


def main():
    started = time.monotonic()
    failed = False
    try:
        result = globals()["test_" + TEST]() or "ok"
    except Exception as error:
        result = f"FAILED at line {error.__traceback__.tb_next.tb_lineno}: {type(error).__name__}: {error}"
        if isinstance(error, subprocess.CalledProcessError):
            result += f"\n{error.stdout}\n{error.stderr}"
        failed = True
    print(f"{TEST}: {result} ({time.monotonic() - started:.1f} s)", flush=True)
    sys.exit(failed)


if __name__ == "__main__":
    main()
