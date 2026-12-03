"""Fetch completed captures over a separate read-only SSH channel."""
import gzip
import json
from pathlib import Path
import queue
import re
import shlex
import subprocess
import threading

from openarm_console.transport import check_config


class TraceDownloads:
    def __init__(self,config,folder,simulation):
        self.config=dict(config);self.folder=Path(folder);self.simulation=simulation
        self.queue=queue.Queue(maxsize=8);self.latest={};self.records={}
        self.worker=threading.Thread(target=self._run,daemon=True);self.worker.start()

    def submit(self,event):
        self.records[event['goal']]=dict(event)
        try:self.queue.put_nowait(event)
        except queue.Full:self.latest=dict(goal=event['goal'],ok=False,error='日志下载队列已满；S600 本地记录仍保留')

    def _run(self):
        while True:
            event=self.queue.get();goal=event['goal']
            try:
                if not event.get('ok'):raise ValueError(event.get('error','S600 日志保存失败'))
                filename=event['filename']
                if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}\.jsonl\.gz',filename) or filename!=goal+'.jsonl.gz':
                    raise ValueError('Invalid trace filename')
                if self.simulation:data=(Path('/tmp/openarm_motion_sim_traces')/filename).read_bytes()
                else:
                    host,user,port=check_config(self.config)
                    args=['ssh','-T','-p',str(port),'-o','BatchMode=yes','-o','ConnectTimeout=5','-o','StrictHostKeyChecking=yes']
                    if (host,user,port)==('192.168.1.135','sunrise',22):
                        for control in ['/tmp/openarm_s600_console_control','/tmp/openarm_s600_ssh_control']:
                            if Path(control).exists():args+=['-S',control];break
                    args+=[f'{user}@{host}','cat -- "$HOME"/.local/state/openarm_motion/traces/'+shlex.quote(filename)]
                    result=subprocess.run(args,capture_output=True,timeout=25)
                    if result.returncode:raise RuntimeError(result.stderr.decode(errors='replace')[-1000:])
                    data=result.stdout
                if len(data)!=event['bytes']:raise ValueError('Incomplete trace download')
                self.folder.mkdir(parents=True,exist_ok=True);path=self.folder/filename;tmp=path.with_suffix('.tmp')
                tmp.write_bytes(data)
                count=0;footer={}
                with gzip.open(tmp,'rt',encoding='utf-8') as stream:
                    header=json.loads(next(stream))
                    if header.get('goal')!=goal:raise ValueError('Trace goal mismatch')
                    if header.get('simulation')!=self.simulation:raise ValueError('Trace simulation/hardware identity mismatch')
                    for line in stream:
                        item=json.loads(line)
                        if item['type']=='sample':count+=1
                        elif item['type']=='footer':footer=item
                if count!=event['samples'] or footer.get('samples')!=count:raise ValueError('Incomplete trace samples')
                tmp.replace(path)
                status=dict(goal=goal,ok=True,path=str(path),samples=count,dropped=footer['dropped'])
            except Exception as exc:status=dict(goal=goal,ok=False,error=str(exc))
            self.latest=status;self.records[goal]=status
