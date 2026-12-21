"""LAN HTTPS access for Quest WebXR."""

import ipaddress
import socket
import ssl
import subprocess
from pathlib import Path


def lan_address():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.connect(("192.0.2.1", 9))
            return sock.getsockname()[0]
        except OSError:
            return None


def tls_context(address):
    ipaddress.IPv4Address(address)
    directory = Path.home() / ".config" / "piper-teleop" / "tls"
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    cert = directory / f"{address}.pem"
    key = directory / f"{address}.key"
    if (
        not cert.exists()
        or not key.exists()
        or subprocess.run(
            ["openssl", "x509", "-checkend", "86400", "-noout", "-in", str(cert)],
            capture_output=True,
            check=False,
        ).returncode
    ):
        subprocess.run(
            [
                "openssl",
                "req",
                "-x509",
                "-newkey",
                "rsa:2048",
                "-nodes",
                "-days",
                "365",
                "-subj",
                f"/CN={address}",
                "-addext",
                f"subjectAltName=IP:{address}",
                "-keyout",
                str(key),
                "-out",
                str(cert),
            ],
            check=True,
            capture_output=True,
        )
        key.chmod(0o600)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(cert, key)
    return context
