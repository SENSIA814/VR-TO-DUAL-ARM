#!/usr/bin/env python3
"""Identify the PEAK Pro FD pair; configure only these two SocketCAN ports."""
import argparse
import json
from pathlib import Path
import subprocess


def identify():
    ports = []
    for path in Path('/sys/class/net').iterdir():
        driver = (path / 'device/driver').resolve()
        if driver.name != 'peak_usb':
            continue
        usb_interface = (path / 'device').resolve()
        usb = usb_interface.parent
        if ((usb / 'idVendor').read_text().strip(),
                (usb / 'idProduct').read_text().strip()) != ('0c72', '0011'):
            continue
        ports.append({'interface': path.name,
                      'channel': int((path / 'dev_id').read_text().strip(), 16),
                      'usb_path': str(usb), 'driver': driver.name})
    if len(ports) != 2 or {p['channel'] for p in ports} != {0, 1} or len({p['usb_path'] for p in ports}) != 1:
        raise RuntimeError(f'Expected one PEAK PCAN-USB Pro FD with channels 0/1: {ports}')
    return sorted(ports, key=lambda p: p['channel'])


def link_info(name):
    return json.loads(subprocess.check_output(['ip', '-j', '-details', '-statistics', 'link', 'show', name], timeout=4))[0]


def matches(info):
    data = info.get('linkinfo', {}).get('info_data', {})
    return ('UP' in info['flags'] and info['mtu'] == 72
            and data.get('state') == 'ERROR-ACTIVE'
            and data.get('bittiming', {}).get('bitrate') == 1000000
            and data.get('data_bittiming', {}).get('bitrate') == 5000000)


def configure(apply=False):
    """Return pair readiness; the caller must hold the OpenArm driver lock.

    Only stopped ports are configured. No CAN frames or motor commands are
    emitted, and an already-UP port is never taken down or reset.
    """
    ports = identify()
    # Validate the entire pair before making changes. Never reset a live port.
    infos = {p['interface']: link_info(p['interface']) for p in ports}
    for name, info in infos.items():
        if 'UP' in info['flags'] and not matches(info):
            raise RuntimeError(f'{name} is already UP with different settings; leaving it untouched')
    configured = []
    if apply:
        for name, info in infos.items():
            if 'UP' not in info['flags']:
                subprocess.run(['sudo', '-n', 'ip', 'link', 'set', name, 'type', 'can',
                                'bitrate', '1000000', 'dbitrate', '5000000', 'fd', 'on'], check=True, timeout=5)
                subprocess.run(['sudo', '-n', 'ip', 'link', 'set', name, 'up'], check=True, timeout=5)
                configured.append(name)
        infos = {p['interface']: link_info(p['interface']) for p in ports}
    return {'ports': ports, 'links': infos, 'configured': configured,
            'ready': all(matches(i) for i in infos.values())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    result = configure(apply=args.apply)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.apply and not result['ready']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
