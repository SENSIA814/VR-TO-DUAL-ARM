"""Small native operator panel for the VR gate and motor enable services."""
import json
import os
from pathlib import Path
import sys
import time
from PyQt5 import QtCore,QtWidgets
import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from openarm_vr.ready_button import PicoReadyPose, SETTINGS


class Panel(QtWidgets.QWidget):
    def __init__(self,node):
        super().__init__();self.node=node;self.state={};self.received=0.;self.pending=[];self.confirming=False
        self.setWindowTitle('OpenArm · VR 操作');self.resize(850,850)
        area=QtWidgets.QApplication.primaryScreen().availableGeometry();self.move(area.right()-900,area.top()+90)
        layout=QtWidgets.QVBoxLayout(self);layout.setContentsMargins(28,24,28,24);layout.setSpacing(18)
        title=QtWidgets.QLabel('OpenArm · VR 遥操作');title.setStyleSheet('font-size:26px;font-weight:bold');layout.addWidget(title)
        host=os.environ.get('VR_HOST')
        address=f"https://{host}:{os.environ.get('VR_PORT','4443')}" if host and host!='0.0.0.0' else '见 PC 接收端启动输出'
        url=QtWidgets.QLabel('头显浏览器：'+address);url.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse);layout.addWidget(url)
        self.summary=QtWidgets.QLabel('等待 VR 与机械臂状态');self.summary.setWordWrap(True);layout.addWidget(self.summary)
        self.message=QtWidgets.QLabel('');self.message.setWordWrap(True);layout.addWidget(self.message)
        self.arm=QtWidgets.QPushButton('① 使能并进入曲肘预备姿态');self.arm.clicked.connect(lambda:self.call('motor',True));layout.addWidget(self.arm)
        self.start=QtWidgets.QPushButton('② 开启 VR 跟随');self.start.clicked.connect(lambda:self.call('vr',True));layout.addWidget(self.start)
        self.pause=QtWidgets.QPushButton('暂停 VR · 保持最后目标');self.pause.clicked.connect(lambda:self.call('vr',False));layout.addWidget(self.pause)
        self.disable=QtWidgets.QPushButton('失能 / 释放电机');self.disable.clicked.connect(lambda:self.call('motor',False));self.disable.setStyleSheet('background:#723341;color:#ffe3e8');layout.addWidget(self.disable)
        self.reset=QtWidgets.QPushButton('复位故障（仍未使能）');self.reset.clicked.connect(lambda:self.call('reset',False));layout.addWidget(self.reset)
        instructions=QtWidgets.QLabel(
            '模拟预览时，进入头显的 VR 模式即可在 RViz 查看目标。\n\n'
            '侧握键控制同侧机械臂。按住后移动或转动手柄，松开时机械臂停在当前位置。'
            '松手后可以换个舒服的手势，再握住继续拖动。\n\n'
            '食指扳机独立控制同侧夹爪，侧握键松开时也有效。'
            '扣到底张到最大工作开度，扣一半开一半，完全松开则闭合。\n\n'
            '真机确认使能后，双臂先移到曲肘预备姿态。到位后松开两侧握持键和扳机，再开启 VR 跟随。'
            '已使能时，按右手 A 键可暂停跟随并回到曲肘预备姿态，夹爪保持；到位后可重新开启 VR 跟随。'
            '短时断流会保持。双手松开侧握和扳机，再握一侧可从当前位置续接。手动暂停或失能后需重新开启跟随。')
        instructions.setWordWrap(True);layout.addWidget(instructions);layout.addStretch()
        self.reply=QtWidgets.QLabel('');self.reply.setWordWrap(True);layout.addWidget(self.reply)
        self.startup=PicoReadyPose(node,json.loads(SETTINGS.read_text()),self.reply.setText,
                                   operator_busy=lambda:self.confirming or bool(self.pending))
        self.clients={'motor':node.create_client(SetBool,'/openarm/enable'),'vr':node.create_client(SetBool,'/openarm/vr/enable'),'reset':node.create_client(Trigger,'/openarm/reset_fault'),'stop':node.create_client(Trigger,'/openarm/stop')}
        node.create_subscription(String,'/openarm/vr/status',self.update,1)
        self.timer=QtCore.QTimer();self.timer.timeout.connect(self.tick);self.timer.start(16)

    def update(self,msg):self.state=json.loads(msg.data);self.received=time.monotonic()
    def call(self,name,value):
        self.startup.discard_prior_presses()
        if name=='motor' and value:
            mode=self.state.get('robot_mode')
            epoch=self.startup.snapshot.get('epoch')
            if self.confirming or self.pending or self.startup.phase or mode not in ('DISABLED','HOLD') or time.monotonic()-self.received>=.5:return
            self.confirming=True
            try:
                confirmed=QtWidgets.QMessageBox.question(self,'双臂曲肘准备','确认后，双臂从当前姿态平滑移动至左右 J4 各 +90°、其余臂关节 0°，夹爪保持。请确认双臂运动空间已清空。',QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)==QtWidgets.QMessageBox.Yes
            finally:
                self.confirming=False
                self.startup.discard_prior_presses()
            if not confirmed:return
            if mode!=self.state.get('robot_mode') or epoch!=self.startup.snapshot.get('epoch') or time.monotonic()-self.received>=.5:
                self.reply.setText('确认期间机械臂状态已变化，请重新检查')
                return
            if mode=='HOLD':
                self.startup.begin(None)
                return
        elif self.startup.phase and not value and name in ('vr','motor'):
            self.startup.cancel('已取消曲肘准备')
            if name=='vr':name='stop'
        elif self.startup.phase and name=='vr' and value:
            return
        client=self.clients[name]
        if not client.service_is_ready():self.reply.setText('服务未就绪');return
        request=Trigger.Request() if name in ('reset','stop') else SetBool.Request(data=value)
        future=client.call_async(request)
        self.pending.append(future)
        if name=='motor' and value:self.startup.begin(future)
    def tick(self):
        if not rclpy.ok():self.timer.stop();QtWidgets.QApplication.instance().quit();return
        rclpy.spin_once(self.node,timeout_sec=0)
        for future in self.pending[:]:
            if future.done():
                self.pending.remove(future)
                self.startup.discard_prior_presses()
                try:r=future.result();self.reply.setText(('✓ ' if r.success else '未执行：')+r.message)
                except Exception as exc:self.reply.setText(str(exc))
        self.startup.tick()
        state=self.state;fresh=time.monotonic()-self.received<.5;mode=state.get('robot_mode','DISCONNECTED') if fresh else 'DISCONNECTED'
        connected=fresh and state.get('connected')
        grips=state.get('grips',{});triggers=state.get('triggers',{})
        hands=[]
        for side,label in [('left','左手'),('right','右手')]:
            if connected and side in grips and side in triggers:
                grip='按住' if grips[side] else '松开'
                hands.append(f'{label}　侧握{grip}　扳机 {triggers[side]:.0%}')
            else:
                hands.append(f'{label}　等待手柄')
        device='模拟器' if state.get('simulation') else 'S600 真机'
        heading=f'{device} · {mode}' if fresh else '等待机械臂状态'
        self.summary.setText('\n'.join([heading,f'头显{"已连接" if connected else "等待连接"} · 已收 {state.get("frames",0)} 帧',*hands,
            f'Pinocchio 逆解 {state.get("ik_ms",0):.1f} ms · 场景检查 {state.get("check_ms",0):.1f} ms']))
        self.message.setText(state.get('message',''))
        self.arm.setText('进入曲肘预备姿态' if mode=='HOLD' else '① 使能并进入曲肘预备姿态')
        preparing=bool(self.startup.phase)
        self.arm.setEnabled(fresh and mode in ('DISABLED','HOLD') and not state.get('resume_pending') and not preparing and not self.pending)
        self.start.setEnabled(fresh and state.get('ready',False) and not self.pending and not preparing)
        self.pause.setText('停止曲肘准备' if preparing else '暂停 VR · 保持最后目标')
        self.pause.setEnabled(preparing or (fresh and (mode=='VR' or state.get('resume_pending',False))))
        self.disable.setEnabled(fresh and mode in ('ARMING','HOLD','EXECUTING','VR','FAULT'))
        self.reset.setEnabled(fresh and mode=='FAULT' and not self.pending)


def main():
    rclpy.init();node=rclpy.create_node('openarm_vr_panel');app=QtWidgets.QApplication(sys.argv)
    font=app.font();font.setPointSize(11);app.setFont(font);app.setStyle('Fusion')
    app.setStyleSheet((Path(__file__).resolve().parents[1]/'openarm_live_pc/dark.qss').read_text())
    window=Panel(node);window.show();app.aboutToQuit.connect(window.timer.stop);app.aboutToQuit.connect(window.startup.cancel);code=app.exec_()
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
    return code


if __name__=='__main__':sys.exit(main())
