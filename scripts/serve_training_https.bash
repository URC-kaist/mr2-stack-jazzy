#!/usr/bin/env bash
# Run an isolated, foreground proxy. Never write to the system nginx prefix.
set -euo pipefail
exec python3 - "$(dirname -- "$(realpath "$0")")" "$@" <<'PY'
import argparse
import ipaddress
import json
import os
from pathlib import Path
import re
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
from urllib.parse import urlencode

here = Path(sys.argv[1])
parser = argparse.ArgumentParser(prog="serve_training_https.bash")
mode = parser.add_mutually_exclusive_group(required=True)
mode.add_argument("--address", type=ipaddress.IPv4Address, help="LAN IPv4 address for HTTPS")
mode.add_argument("--usb-loopback", action="store_true", help="HTTP on 127.0.0.1 only, for adb reverse")
parser.add_argument("--port", type=int)
parser.add_argument("--cert", type=Path)
parser.add_argument("--key", type=Path)
parser.add_argument("--users", type=Path, required=True, help="nginx htpasswd with vr, ps5 or observer")
args = parser.parse_args(sys.argv[2:])
usb = args.usb_loopback
if usb and (args.cert or args.key):
    parser.error("USB loopback does not use certificates")
if not usb and (not args.cert or not args.key or args.address.is_unspecified or args.address.is_multicast):
    parser.error("HTTPS requires an assigned IPv4 address, --cert and --key")
ip = "127.0.0.1" if usb else str(args.address)
port = args.port if args.port is not None else (18443 if usb else 8443)
ui = int(os.getenv("MR2_TRAINING_UI_PORT", "17830"))
radio = int(os.getenv("MR2_TRAINING_GATEWAY_PORT", "17831"))
if not all(1024 <= n <= 65535 for n in (port, ui, radio)) or port in (ui, radio):
    parser.error("choose a distinct non-privileged port")
host = f"{ip}:{port}"
origin = ("http://" if usb else "https://") + host
nginx = shutil.which("nginx")
if not nginx:
    parser.error("nginx is required on PATH")
session = here.parent / "simulation/urc2026/state/lite-proxy.key"
if not session.is_file() or session.is_symlink() or session.stat().st_uid != os.getuid():
    parser.error("start Lite in this checkout first")
if stat.S_IMODE(session.stat().st_mode) & 0o077:
    parser.error("Lite session file must be private")
meta = json.loads(session.read_text())
if not re.fullmatch("[0-9a-f]{64}", meta["proxyKey"]):
    parser.error("invalid Lite session")
pid = int(meta["pid"])
if pid <= 0 or not Path(f"/proc/{pid}").is_dir():
    parser.error("expired Lite session")
users = args.users.read_text().splitlines()
if not users or not all(re.fullmatch(r"(vr|ps5|observer):[^:]+", line) for line in users):
    parser.error("use nonempty htpasswd entries named vr, ps5 or observer")
query = urlencode(dict(engine="lite", training=meta["mode"], year=meta["year"], arm=meta["arm"]))
os.umask(0o077)
with tempfile.TemporaryDirectory(prefix="mr2-training-") as tmp:
    root = Path(tmp)
    shutil.copyfile(args.users, root / "users")
    cert = ""
    if not usb:
        check = ["openssl", "x509", "-in", str(args.cert), "-noout"]
        probe = subprocess.run(check + ["-checkip", ip], capture_output=True, text=True)
        expires = subprocess.run(check + ["-checkend", "0"], capture_output=True)
        if expires.returncode or probe.returncode or "does match" not in probe.stdout:
            parser.error("provide a valid certificate with the selected IP in subjectAltName")
        (root / "cert").symlink_to(args.cert.resolve(strict=True))
        (root / "key").symlink_to(args.key.resolve(strict=True))
        cert = "ssl_certificate cert; ssl_certificate_key key; ssl_protocols TLSv1.2 TLSv1.3;"
    config = (here / "nginx/training.conf.template").read_text()
    for key, value in dict(HOST=host, IP=ip, ORIGIN=origin, SSL="" if usb else "ssl",
                           CERT=cert, SECRET=meta["proxyKey"], UI=ui, RADIO=radio).items():
        config = config.replace(f"@{key}@", str(value))
    (root / "training.conf").write_text(config)
    cmd = [nginx, "-e", "stderr", "-p", tmp + "/", "-c", "training.conf"]
    subprocess.run(cmd + ["-t"], check=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    child = subprocess.Popen(cmd)
    try:
        print(f"Dashboard  {origin}/?{query}\nQuest  {origin}/vr?{query}", flush=True)
        if usb:
            print(f"USB  adb reverse tcp:{port} tcp:{port}", flush=True)
        while session.is_file() and Path(f"/proc/{pid}").is_dir() and json.loads(session.read_text()) == meta:
            try:
                sys.exit(child.wait(timeout=0.5))
            except subprocess.TimeoutExpired:
                pass
    except KeyboardInterrupt:
        pass
    finally:
        child.terminate()
        child.wait()
PY
