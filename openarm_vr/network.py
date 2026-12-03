"""LAN endpoint and per-PC TLS identity shared by the two PC launchers."""
import argparse
import fcntl
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import ssl
import subprocess
import tempfile


PROJECT = Path(__file__).resolve().parents[1]
HEALTH_PATH = '/api/dual-arm/receiver'


def ipv4(value):
    try:
        host = ipaddress.IPv4Address(value)
    except ipaddress.AddressValueError as exc:
        raise argparse.ArgumentTypeError('请输入这台 PC 的局域网 IPv4 地址') from exc
    if host.is_unspecified or host.is_multicast:
        raise argparse.ArgumentTypeError('请选择 PICO 可访问的具体网卡地址')
    return str(host)


def add_endpoint_arguments(parser):
    parser.add_argument('--host', type=ipv4, default=os.environ.get('VR_HOST'),
                        help='PC 局域网 IPv4，默认按本机路由选择，可通过 VR_HOST 指定')
    parser.add_argument('--port', type=int, default=os.environ.get('VR_PORT', 4443),
                        help='HTTPS 端口，默认 4443，可通过 VR_PORT 指定')


def endpoint(args, parser):
    if not 1 <= args.port <= 65535:
        parser.error('端口范围为 1～65535')
    if args.host is None:
        try:
            # Kernel route lookup only. This does not open an internet connection.
            route = subprocess.check_output(['ip', '-j', '-4', 'route', 'get', '1.1.1.1'],
                                            text=True, stderr=subprocess.DEVNULL)
            args.host = ipv4(json.loads(route)[0]['prefsrc'])
        except (OSError, ValueError, IndexError, KeyError, subprocess.SubprocessError):
            parser.error('未自动识别 PC 的 IPv4 地址，请用 --host 指定 Wi-Fi 网卡地址')
    return args.host, args.port


def receiver_id():
    return {'service': 'dual-arm-webxr-v1',
            'checkout': hashlib.sha256(os.fsencode(PROJECT)).hexdigest()[:16],
            'ros_domain': int(os.environ.get('OPENARM_MOTION_ROS_DOMAIN_ID', '193'))}


def tls_files(host):
    state = Path(os.environ.get('XDG_STATE_HOME') or Path.home()/'.local/state')
    folder = state/'vr-to-dual-arm'/'tls'/host
    folder.mkdir(parents=True, exist_ok=True, mode=0o700)
    cert, key = folder/'cert.pem', folder/'key.pem'
    with (folder/'.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if cert.is_file() and key.is_file():
            valid = subprocess.run(['openssl', 'x509', '-in', str(cert), '-noout', '-checkend', '86400'],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if valid.returncode == 0:
                ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER).load_cert_chain(cert, key)
                return cert, key
        with tempfile.TemporaryDirectory(dir=folder) as temp:
            new_cert, new_key = Path(temp)/'cert.pem', Path(temp)/'key.pem'
            subprocess.run(['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes', '-days', '365',
                            '-subj', f'/CN={host}', '-addext', f'subjectAltName=IP:{host}',
                            '-out', str(new_cert), '-keyout', str(new_key)], check=True,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            new_key.chmod(0o600)
            new_key.replace(key)
            new_cert.replace(cert)
    return cert, key
