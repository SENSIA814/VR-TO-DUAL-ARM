"""SSH motor feedback -> direct joint states -> Pinocchio FK -> RViz TF.

No controller, enable, disable, zero or motion command is exposed by this node.
The remote agent is also started with an enforced --read-only gate.
"""
import collections
import json
import math
from pathlib import Path
import threading
import time

import pinocchio as pin
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Pose, PoseArray, TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from openarm_console.transport import SSHTransport
from .model import PinocchioModel, JOINT_NAMES, map_feedback


class Reader(threading.Thread):
    def __init__(self,config):
        super().__init__(daemon=True)
        self.config=config
        self.latest=collections.deque(maxlen=1)
        self.stop_event=threading.Event()
        self.error='等待 SSH 连接'
        self.hello=None

    def run(self):
        while not self.stop_event.is_set():
            self.run_session()
            if self.stop_event.wait(3):break

    def run_session(self):
        transport=SSHTransport(self.config)
        self.hello=None
        try:
            transport.connect()
            next_ping=0
            while not self.stop_event.is_set():
                now=time.monotonic()
                if now>=next_ping:
                    transport.send({'op':'ping'});next_ping=now+2
                for event in transport.poll():
                    if event['type']=='fatal':raise RuntimeError(event['error'])
                    if event['type']=='hello':
                        if event.get('read_only') is not True:raise RuntimeError('S600 未进入只读模式')
                        self.hello=event;self.error=''
                    if event['type']=='snapshot':
                        if not self.hello:raise RuntimeError('未收到只读会话确认')
                        self.latest.append((event,time.monotonic()))
        except Exception as exc:
            self.error=str(exc)
        finally:
            transport.close()


def pose_from_se3(transform):
    msg=Pose()
    msg.position.x,msg.position.y,msg.position.z=map(float,transform.translation)
    q=pin.Quaternion(transform.rotation).coeffs()
    msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w=map(float,q)
    return msg


class FeedbackNode(Node):
    def __init__(self):
        super().__init__('openarm_pinocchio_feedback')
        for name,value in [('host','192.168.1.135'),('user','sunrise'),('port',22),('urdf_path','')]:
            self.declare_parameter(name,value)
        urdf=Path(self.get_parameter('urdf_path').value).read_text()
        self.engine=PinocchioModel(urdf)
        self.tf=TransformBroadcaster(self)
        self.static_tf=StaticTransformBroadcaster(self)
        self.js=self.create_publisher(JointState,'/joint_states',10)
        self.raw=self.create_publisher(String,'/openarm/raw_motor_states',10)
        self.poses=self.create_publisher(PoseArray,'/openarm/pinocchio_end_effectors',10)
        self.markers=self.create_publisher(MarkerArray,'/openarm/inspection_markers',10)
        self.axes=self.create_publisher(MarkerArray,'/openarm/joint_axis_markers',10)
        self.diagnostics=self.create_publisher(DiagnosticArray,'/diagnostics',10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.description=self.create_publisher(String,'/robot_description',qos)
        self.description.publish(String(data=urdf))
        self.zero=self.engine.fk({n:0. for n in JOINT_NAMES})
        self.static_tf.sendTransform(self.transforms(self.zero,self.get_clock().now().to_msg(),'zero_ref/'))
        self.reader=Reader(dict(host=self.get_parameter('host').value,user=self.get_parameter('user').value,
                                port=self.get_parameter('port').value,read_only=True))
        self.last_valid=0.
        self.last_status=0.
        self.last_snapshot=None
        self.last_error=None
        self.last_marker_height=max(float(x.translation[2]) for x in self.zero.values())+.16
        self.timer=self.create_timer(.02,self.tick)
        self.reader.start()
        self.get_logger().info(f'Pinocchio {pin.__version__}: {len(self.engine.links)} link frames; '
                               'direct arm joints and calibrated grippers, read-only SSH')

    def transforms(self,poses,stamp,prefix=''):
        result=[]
        if prefix:
            root=TransformStamped()
            root.header.stamp=stamp;root.header.frame_id='world';root.child_frame_id=prefix+'world'
            root.transform.rotation.w=1.
            result.append(root)
        for parent,child in self.engine.edges:
            local=poses[parent].inverse()*poses[child]
            pose=pose_from_se3(local)
            tf=TransformStamped()
            tf.header.stamp=stamp;tf.header.frame_id=prefix+parent;tf.child_frame_id=prefix+child
            tf.transform.translation.x=pose.position.x
            tf.transform.translation.y=pose.position.y
            tf.transform.translation.z=pose.position.z
            tf.transform.rotation=pose.orientation
            result.append(tf)
        return result

    def status(self,level,message,raw=None,positions=None):
        stamp=self.get_clock().now().to_msg()
        row=DiagnosticStatus(level=level,name='OpenArm / 只读零位方向校验',hardware_id='S600 dual arm',message=message)
        row.values=[KeyValue(key='kinematics',value=f'Pinocchio {pin.__version__}'),
                    KeyValue(key='motor_writes',value='FORBIDDEN'),KeyValue(key='joint_mapping',value='arms direct; grippers calibrated')]
        if raw:
            for name,m in raw.items():
                row.values.append(KeyValue(key=name,value=f"{m['bus']}:{m['id']} q={m['position_rad']:+.6f} rad status={m['status']}"))
        self.diagnostics.publish(DiagnosticArray(header=dict_to_header(stamp),status=[row]))
        marker=Marker()
        marker.header.frame_id='world';marker.header.stamp=stamp
        marker.ns='inspection_status';marker.id=0;marker.type=Marker.TEXT_VIEW_FACING;marker.action=Marker.ADD
        marker.pose.position.z=self.last_marker_height
        marker.pose.orientation.w=1.;marker.scale.z=.035
        marker.color.r=1. if level==DiagnosticStatus.ERROR else .35
        marker.color.g=.3 if level==DiagnosticStatus.ERROR else .95
        marker.color.b=.45 if level==DiagnosticStatus.ERROR else .75
        marker.color.a=1.
        marker.lifetime.sec=1
        if level==DiagnosticStatus.OK:
            marker.text='LIVE:16/16\nDISABLED\nREAD-ONLY'
        elif raw:
            marker.text='CHECK-STATUS\nREAD-ONLY\nSEE-DIAGNOSTICS'
        else:
            marker.text='STALE\nWAITING-S600\nPOSE-NOT-LIVE'
        self.markers.publish(MarkerArray(markers=[marker]))
        self.last_status=time.monotonic()
        if message!=self.last_error:
            if level==DiagnosticStatus.OK:self.get_logger().info(message)
            else:self.get_logger().warn(message)
            self.last_error=message
        numeric_level=level[0] if isinstance(level,bytes) else int(level)
        report=dict(time=time.time(),live=bool(raw),level=numeric_level,message=message,
                    pinocchio=pin.__version__,joint_positions=positions or {},motors=raw or {},
                    read_only_agent=bool(self.reader.hello and self.reader.hello.get('read_only')))
        path=Path(__file__).with_name('log')/'live_status.json'
        tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(report,ensure_ascii=False,indent=2));tmp.replace(path)

    def publish_axes(self,poses,positions,stamp):
        markers=[]
        for side in ('left','right'):
            for i in range(1,8):
                name=f'openarm_{side}_joint{i}'
                joint=self.engine.root.find(f"joint[@name='{name}']")
                child=joint.find('child').get('link')
                xyz=[float(v) for v in joint.find('axis').get('xyz').split()]
                origin=poses[child].translation
                direction=poses[child].rotation.dot(xyz)
                arrow=Marker();arrow.header.frame_id='world';arrow.header.stamp=stamp
                arrow.ns='positive_joint_axis';arrow.id=len(markers);arrow.type=Marker.ARROW
                arrow.pose.orientation.w=1.
                arrow.points=[Point(x=float(origin[0]),y=float(origin[1]),z=float(origin[2])),
                              Point(x=float(origin[0]+direction[0]*.09),y=float(origin[1]+direction[1]*.09),z=float(origin[2]+direction[2]*.09))]
                arrow.scale.x=.006;arrow.scale.y=.014;arrow.scale.z=.02
                arrow.color.r=.25;arrow.color.g=.95 if side=='left' else .55;arrow.color.b=.65 if side=='left' else 1.;arrow.color.a=.9
                markers.append(arrow)
                text=Marker();text.header=arrow.header;text.ns='joint_angles';text.id=len(markers)
                text.type=Marker.TEXT_VIEW_FACING;text.pose.position.x=float(origin[0]+.025)
                text.pose.position.y=float(origin[1]);text.pose.position.z=float(origin[2]+.035)
                text.pose.orientation.w=1.;text.scale.z=.022;text.color=arrow.color
                text.text=f'{side[0].upper()}{i}:{math.degrees(positions[name]):+.1f}deg'
                markers.append(text)
        self.axes.publish(MarkerArray(markers=markers))

    def tick(self):
        if self.reader.latest:
            snapshot,received=self.reader.latest.pop()
            self.last_snapshot=snapshot
            try:
                if time.monotonic()-received>.5:raise ValueError('SSH 反馈已过期')
                positions,velocities,efforts,raw=map_feedback(snapshot)
                poses=self.engine.fk(positions)
                stamp=self.get_clock().now().to_msg()
                js=JointState();js.header.stamp=stamp
                js.name=JOINT_NAMES;js.position=[positions[n] for n in JOINT_NAMES]
                js.velocity=[velocities[n] for n in JOINT_NAMES];js.effort=[efforts[n] for n in JOINT_NAMES]
                self.js.publish(js)
                self.tf.sendTransform(self.transforms(poses,stamp))
                ee=PoseArray();ee.header.frame_id='world';ee.header.stamp=stamp
                ee.poses=[pose_from_se3(poses[f'openarm_{side}_ee_base_link']) for side in ('left','right')]
                self.poses.publish(ee)
                self.raw.publish(String(data=json.dumps(dict(stamp_sec=stamp.sec,stamp_nanosec=stamp.nanosec,
                                                          received_monotonic=received,snapshot=snapshot))))
                self.publish_axes(poses,positions,stamp)
                self.last_valid=time.monotonic()
                if self.last_valid-self.last_status>.5:
                    nonzero=[f"{m['bus']}/{m['id']} 状态 {m['status']}" for m in raw.values() if m['status']!=0]
                    limits=self.engine.limit_violations(positions)
                    if nonzero:self.status(DiagnosticStatus.ERROR,'校验条件不满足：'+', '.join(nonzero),raw,positions)
                    elif limits:self.status(DiagnosticStatus.WARN,'真实角度超出模型限位：'+', '.join(limits),raw,positions)
                    else:self.status(DiagnosticStatus.OK,'16/16 实时反馈，全部未使能，Pinocchio 正运动学更新正常',raw,positions)
            except (ValueError,KeyError) as exc:
                if time.monotonic()-self.last_status>.5:self.status(DiagnosticStatus.ERROR,str(exc))
        if time.monotonic()-self.last_valid>.7 and time.monotonic()-self.last_status>.5:
            self.status(DiagnosticStatus.ERROR,self.reader.error or '反馈过期：保留最后姿态，等待完整真实反馈')

    def close(self):
        self.reader.stop_event.set()
        self.reader.join(timeout=4)


def dict_to_header(stamp):
    from std_msgs.msg import Header
    return Header(stamp=stamp,frame_id='world')


def main():
    rclpy.init()
    node=FeedbackNode()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
