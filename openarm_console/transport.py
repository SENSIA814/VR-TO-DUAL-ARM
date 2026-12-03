"""SSH stdio transports; no exposed TCP service or ROS discovery required."""
import json
import os
from pathlib import Path
import re
import select
import shlex
import subprocess
import time

REMOTE = 'exec python3 -u "$HOME/.cache/openarm_console/agent.py"'
DEPLOY = 'python3 -c ' + shlex.quote(
    'from pathlib import Path; import sys,os; '
    'p=Path.home()/".cache/openarm_console"; p.mkdir(parents=True,exist_ok=True); '
    'os.chmod(p,0o700); q=p/"agent.py.new"; q.write_bytes(sys.stdin.buffer.read()); '
    'q.chmod(0o600); q.replace(p/"agent.py")')


def check_config(config):
    host, user = config['host'].strip(), config['user'].strip()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.:-]{0,252}', host):
        raise ValueError('请输入有效的 S600 IP 或主机名')
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]{0,63}', user):
        raise ValueError('SSH 用户名无效')
    port = int(config.get('port', 22))
    if not 1 <= port <= 65535:
        raise ValueError('SSH 端口无效')
    return host, user, port


class SSHTransport:
    def __init__(self, config, *, payload=None, cache_name='agent.py'):
        self.config = config
        if not re.fullmatch(r'[A-Za-z0-9_]+\.(py|pyz)',cache_name):
            raise ValueError('Invalid remote program name')
        self.payload,self.cache_name=payload,cache_name
        self.proc = self.client = self.channel = None
        self.buffer = b''
        self.stderr = b''

    def connect(self):
        host, user, port = check_config(self.config)
        source = self.payload if self.payload is not None else Path(__file__).with_name('agent.py').read_bytes()
        remote = REMOTE.replace('agent.py',self.cache_name) + (' --read-only' if self.config.get('read_only') else '')
        deploy = DEPLOY.replace('agent.py',self.cache_name)
        password = self.config.get('password', '')
        if password:
            import paramiko
            self.client = paramiko.SSHClient()
            self.client.load_system_host_keys()
            self.client.set_missing_host_key_policy(paramiko.RejectPolicy())
            self.client.connect(hostname=host, port=port, username=user, password=password,
                                timeout=8, auth_timeout=10, banner_timeout=10,
                                allow_agent=False, look_for_keys=False)
            stdin, stdout, stderr = self.client.exec_command(deploy, timeout=15)
            stdin.write(source)
            stdin.flush()
            stdin.channel.shutdown_write()
            if stdout.channel.recv_exit_status() != 0:
                raise RuntimeError(stderr.read().decode(errors='replace'))
            self.channel = self.client.get_transport().open_session(timeout=10)
            self.channel.exec_command(remote)
            self.channel.settimeout(.2)
            self.client.get_transport().set_keepalive(3)
        else:
            args = ['ssh', '-T', '-p', str(port), '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                    '-o', 'StrictHostKeyChecking=yes', '-o', 'ServerAliveInterval=3',
                    '-o', 'ServerAliveCountMax=2']
            if (host, user, port) == ('192.168.1.135', 'sunrise', 22):
                for path in ['/tmp/openarm_s600_console_control', '/tmp/openarm_s600_ssh_control']:
                    if Path(path).exists():
                        args += ['-o', f'ControlPath={path}']
                        break
            args += [f'{user}@{host}']
            deployed = subprocess.run(args+[deploy], input=source, capture_output=True, timeout=18)
            if deployed.returncode:
                err = deployed.stderr.decode(errors='replace').strip()
                raise RuntimeError(f'SSH 连接失败，请填写密码或先在终端登录。\n{err}')
            self.proc = subprocess.Popen(args+[remote], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=subprocess.PIPE, bufsize=0)
        self.config.pop('password', None)

    def send(self, message):
        data = (json.dumps(message, ensure_ascii=False)+'\n').encode()
        if self.proc:
            self.proc.stdin.write(data)
            self.proc.stdin.flush()
        elif self.channel:
            self.channel.sendall(data)
        else:
            raise RuntimeError('SSH 未连接')

    def poll(self):
        data = b''
        if self.proc:
            ready, _, _ = select.select([self.proc.stdout, self.proc.stderr], [], [], .08)
            for stream in ready:
                part = os.read(stream.fileno(), 65536)
                if stream is self.proc.stdout:
                    data += part
                else:
                    self.stderr = (self.stderr+part)[-8000:]
            ended = self.proc.poll() is not None
        else:
            if self.channel.recv_ready():
                data = self.channel.recv(65536)
            if self.channel.recv_stderr_ready():
                self.stderr = (self.stderr+self.channel.recv_stderr(4096))[-8000:]
            ended = self.channel.exit_status_ready() and not self.channel.recv_ready()
            if not data:
                time.sleep(.025)
        self.buffer += data
        if len(self.buffer) > 2_000_000:
            raise RuntimeError('S600 返回数据异常')
        messages = []
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            if line:
                messages.append(json.loads(line))
        if ended and not messages:
            raise RuntimeError('SSH 会话已结束。'+self.stderr.decode(errors='replace').strip())
        return messages

    def close(self):
        if self.proc and self.proc.poll() is None:
            try:
                self.send({'op': 'quit','id':'transport-close'})
                self.proc.stdin.close()
                self.proc.wait(timeout=2)
            except Exception:
                self.proc.terminate()
        if self.client:
            self.client.close()
