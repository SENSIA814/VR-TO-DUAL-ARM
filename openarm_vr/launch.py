"""Start motion after this checkout's HTTPS receiver is ready; own only spawned processes."""
import argparse
import http.client
import json
import os
import signal
import ssl
import subprocess
import sys
import time

from .network import HEALTH_PATH, PROJECT, add_endpoint_arguments, endpoint, receiver_id


def ready(host, port):
    # Only inspect the local listener; the PICO browser handles human certificate trust.
    connection = http.client.HTTPSConnection(host, port, context=ssl._create_unverified_context(), timeout=.7)
    try:
        connection.request('GET', HEALTH_PATH)
        response = connection.getresponse()
        return response.status == 200 and json.loads(response.read(2048)) == receiver_id()
    except (OSError, ValueError, http.client.HTTPException):
        return False
    finally:
        connection.close()


def stop(process):
    if process is not None and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait()


def main():
    parser = argparse.ArgumentParser(description='启动 PICO WebXR 接收端及双臂 VR 控制')
    add_endpoint_arguments(parser)
    parser.add_argument('--simulate', action='store_true', help='运行本地模拟器')
    parser.add_argument('--headless', action='store_true', help='使用项目的无 RViz 启动模式')
    parser.add_argument('--gravity', action='store_true', help='启用 1 倍模型重力前馈')
    parser.add_argument('--gravity-scale', type=float, help='手动指定 0～1 的模型重力倍率')
    args = parser.parse_args()
    host, port = endpoint(args, parser)
    if args.gravity_scale is not None and not 0 <= args.gravity_scale <= 1:
        parser.error('--gravity-scale 须在 0～1 之间')
    receiver = motion = None
    def interrupted(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        if not ready(host, port):
            receiver = subprocess.Popen(['bash', str(PROJECT/'启动VR接收端.sh'), '--host', host, '--port', str(port)])
            deadline = time.monotonic()+30
            while not ready(host, port):
                if receiver.poll() is not None:
                    return receiver.returncode or 1
                if time.monotonic() >= deadline:
                    print('HTTPS 接收端未就绪，请检查接收端输出、网卡地址及端口。', file=sys.stderr)
                    return 1
                time.sleep(.2)
        print(f'PICO 浏览器打开 https://{host}:{port}', flush=True)
        command = ['bash', str(PROJECT/'启动机械臂Pinocchio规划.sh'), '--vr']
        if args.gravity_scale is not None:
            command.append(f'--gravity-scale={args.gravity_scale}')
        elif args.gravity:
            command.append('--gravity')
        if args.simulate:
            command.append('--simulate')
        if args.headless:
            command.append('--headless')
        motion = subprocess.Popen(command, env={**os.environ, 'VR_HOST': host, 'VR_PORT': str(port)})
        while motion.poll() is None:
            if receiver is not None and receiver.poll() is not None:
                print('本次启动的 VR 接收端已退出，正在关闭遥操作会话。', file=sys.stderr)
                return 1
            time.sleep(.2)
        return motion.returncode
    except KeyboardInterrupt:
        return 130
    finally:
        stop(motion)
        stop(receiver)


if __name__ == '__main__':
    sys.exit(main())
