"""Headset HTTPS receiver only; no motor control or IK in this process."""
import argparse
import asyncio
from contextlib import asynccontextmanager, suppress
import json
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
import xacro
from ament_index_python.packages import get_package_share_directory
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from fastapi import HTTPException
from fastapi.responses import FileResponse,Response
from fastapi.routing import APIRoute
from teleop_xr import Teleop
from teleop_xr.config import TeleopSettings,RobotVisConfig
import uvicorn

from .network import HEALTH_PATH, add_endpoint_arguments, endpoint, receiver_id, tls_files

ROOT=Path(__file__).resolve().parent


class ControllerOnlyTeleop(Teleop):
    async def _start_video_session(self, websocket):
        # The WebXR client requests video even when there are no camera views.
        # A WebRTC offer without media sections is invalid on PICO.
        return


def main():
    parser=argparse.ArgumentParser(description='PICO WebXR 双手柄 HTTPS 接收端')
    add_endpoint_arguments(parser)
    args=parser.parse_args()
    host,port=endpoint(args,parser)
    cert,key=tls_files(host)
    (ROOT/'log').mkdir(exist_ok=True)
    assets=Path(get_package_share_directory('openarm_description')).resolve()
    xacro_file=assets/'assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro'
    model=ET.fromstring(xacro.process_file(str(xacro_file),mappings={
        'robot_preset':'default_bimanual','use_fake_hardware':'true'}).toxml())
    for plugin in model.findall('ros2_control'):
        model.remove(plugin)
    for mesh in model.findall('.//mesh'):
        # The browser resolves relative filenames against /robot_assets/robot.urdf.
        mesh.set('filename',mesh.get('filename').removeprefix('package://openarm_description/'))
    urdf=ET.tostring(model,encoding='unicode');(ROOT/'log/robot.urdf').write_text(urdf)
    settings=TeleopSettings(host=host,port=port,input_mode='controller',camera_views={},
        robot_vis=RobotVisConfig(urdf_path=str(ROOT/'log/robot.urdf'),mesh_path=str(assets)))
    teleop=ControllerOnlyTeleop(settings)
    # Only serve this robot's public meshes; do not expose arbitrary paths
    # through the upstream asset endpoint on the LAN.
    async def asset(file_path:str):
        if file_path=='robot.urdf':return Response(urdf,media_type='application/xml')
        path=(assets/file_path).resolve()
        if not path.is_relative_to(assets) or path.suffix.lower() not in ('.stl','.dae','.glb','.png','.jpg','.jpeg') or not path.is_file():
            raise HTTPException(404)
        return FileResponse(path)
    for index,route in enumerate(teleop.app.router.routes):
        if getattr(route,'path',None)=='/robot_assets/{file_path:path}':
            teleop.app.router.routes[index]=APIRoute('/robot_assets/{file_path:path}',asset,methods=['GET'])
    async def health():
        return receiver_id()
    teleop.app.router.routes.insert(0,APIRoute(HEALTH_PATH,health,methods=['GET']))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('openarm_vr_receiver')
    publisher=node.create_publisher(String,'/openarm/vr/input',1)
    preview={};actual={};state={'frames':0,'received':0.,'devices':[]};last_log=0.
    def joints(msg):actual.update(zip(msg.name,msg.position))
    def ghost(msg):
        nonlocal preview
        preview=json.loads(msg.data)
    node.create_subscription(JointState,'/joint_states',joints,10)
    node.create_subscription(String,'/openarm/vr/preview',ghost,1)
    def incoming(_pose,data):
        nonlocal last_log
        now=time.monotonic();state.update(frames=state['frames']+1,received=now,devices=data.get('devices',[]))
        publisher.publish(String(data=json.dumps(dict(received_monotonic=now,sequence=state['frames'],**data))))
        if now-last_log>.25:
            report=dict(time=time.time(),frames=state['frames'],received_monotonic=now,
                controllers=[dict(side=d.get('handedness'),pose=d.get('gripPose'),buttons=(d.get('gamepad') or {}).get('buttons',[])) for d in state['devices'] if d.get('role')=='controller'])
            p=ROOT/'log/receiver.json';tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(report,ensure_ascii=False,indent=2));tmp.replace(p);last_log=now
    teleop.subscribe(incoming)
    async def model_updates():
        while True:
            q=preview.get('positions') if time.monotonic()-preview.get('monotonic',0)<.3 else actual
            if q:await teleop.publish_joint_state(q)
            await asyncio.sleep(.05)
    stopping=threading.Event()
    def spin():
        while not stopping.is_set() and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
    original_lifespan=teleop.app.router.lifespan_context
    @asynccontextmanager
    async def lifespan(app):
        async with original_lifespan(app) as state:
            worker=threading.Thread(target=spin,name='vr-receiver-ros')
            worker.start()
            task=asyncio.create_task(model_updates())
            try:
                yield state
            finally:
                stopping.set()
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task
                worker.join()
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
    teleop.app.router.lifespan_context=lifespan
    print(f'PICO 浏览器打开 https://{host}:{port} 。首次访问请在头显中确认本机证书。',flush=True)
    with suppress(KeyboardInterrupt):
        uvicorn.run(teleop.app,host=host,port=port,ssl_certfile=str(cert),ssl_keyfile=str(key),log_level='info')


if __name__=='__main__':main()
