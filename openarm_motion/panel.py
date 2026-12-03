"""Operator-owned enable/hold/disable controls; no automatic motion."""
import argparse
import json
import math
from pathlib import Path
import time
import sys

from PyQt5 import QtCore,QtGui,QtWidgets
import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from openarm_motion_pc.keypoint_sequence import KeypointSequence, fresh as fresh_status
from openarm_motion_pc.teach_planning import plannable_points
from openarm_motion_pc.teach_points import load_points, points_file


class Panel(QtWidgets.QWidget):
    def __init__(self,node,continuous=False):
        super().__init__();self.node=node;self.last=None;self.received=0.;self.pending=[]
        self.continuous=continuous
        self.setWindowTitle('双臂 · 连续轨迹回放' if continuous else 'OpenArm · 真机实验控制')
        area=QtWidgets.QApplication.primaryScreen().availableGeometry()
        width=min(980,max(460,int(area.width()*.29)))
        self.resize(width,min(1850,area.height()-60));self.move(area.right()-width-12,area.top()+20)
        layout=QtWidgets.QVBoxLayout(self);layout.setContentsMargins(22,20,22,20);layout.setSpacing(12)
        title=QtWidgets.QLabel('OpenArm 2.0');title.setStyleSheet('font-size:26px;font-weight:600');layout.addWidget(title)
        layout.addWidget(QtWidgets.QLabel('连续示教 · 双臂轨迹回放' if continuous else 'Pinocchio IK  ·  双臂 MoveIt / 单点示教'))
        log_dir=Path(__file__).resolve().parents[1]/'openarm_motion_pc/log'
        settings=json.loads((log_dir/'settings.json').read_text())
        self.teach_folder=log_dir/'hand_guiding'
        arm_limit=settings['joints'][settings['arm_names'][0]]
        layout.addWidget(QtWidgets.QLabel(f'规划上限 {arm_limit["planning_velocity"]:.2f} rad/s · 加速度 {arm_limit["planning_acceleration"]:.2f} rad/s²\n末点误差仅记录，不作精度超时判定'))
        self.mode=QtWidgets.QLabel('等待反馈');self.mode.setStyleSheet('font-size:22px;color:#64dcc3;padding:10px');layout.addWidget(self.mode)
        self.reason=QtWidgets.QLabel('');self.reason.setWordWrap(True);layout.addWidget(self.reason)
        self.tracking=QtWidgets.QLabel('');self.tracking.setWordWrap(True);layout.addWidget(self.tracking)
        self.trace=QtWidgets.QLabel('');self.trace.setWordWrap(True);layout.addWidget(self.trace)
        self.table=QtWidgets.QTableWidget(16,4);self.table.setHorizontalHeaderLabels(['电机','弧度','角度','状态'])
        self.table.verticalHeader().hide();self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().setDefaultSectionSize(36 if area.width()>2000 else 25)
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch);layout.addWidget(self.table,1)
        self.arm=QtWidgets.QPushButton('使能并保持当前位置');self.arm.setMinimumHeight(44);self.arm.clicked.connect(self.enable);layout.addWidget(self.arm)
        point_row=QtWidgets.QHBoxLayout()
        self.point_picker=QtWidgets.QComboBox()
        self.point_picker.setAccessibleName('连续录制文件' if continuous else '目标关键点')
        if continuous:
            self.point_picker.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
            self.point_picker.setMinimumContentsLength(12)
        self.run_points=QtWidgets.QPushButton('前往起点并回放整段' if continuous else '规划并前往所选点')
        self.run_points.clicked.connect(self.replay_take if continuous else self.go_to_point)
        point_row.addWidget(self.point_picker,1);point_row.addWidget(self.run_points);layout.addLayout(point_row)
        self.sequence_status=QtWidgets.QLabel('');self.sequence_status.setWordWrap(True);layout.addWidget(self.sequence_status)
        if continuous:
            from openarm_motion_pc.continuous_playback import ContinuousPlayback
            self.sequence=ContinuousPlayback(node,settings,self.sequence_status.setText)
            self.selected_take=None
            self.point_picker.currentIndexChanged.connect(self.select_take)
        else:
            self.sequence=KeypointSequence(node,settings['arm_names'],self.sequence_status.setText,self.point_completed)
        self.points_mode=None
        self.taught_points={}
        self.stop=QtWidgets.QPushButton('停止轨迹 · 保持当前位置');self.stop.setMinimumHeight(44);self.stop.clicked.connect(lambda:self.call('stop'));layout.addWidget(self.stop)
        row=QtWidgets.QHBoxLayout();self.disable=QtWidgets.QPushButton('失能 / 释放电机');self.disable.clicked.connect(lambda:self.call('disable'))
        self.reset=QtWidgets.QPushButton('复位故障');self.reset.clicked.connect(lambda:self.call('reset'));row.addWidget(self.disable);row.addWidget(self.reset);layout.addLayout(row)
        self.disable.setStyleSheet('background:#723341;color:#ffe3e8;padding:10px')
        instructions=('选择录制文件，使能并等待 HOLD。点击回放后，双臂先前往录制起点，再按录制顺序一起运动。'
                      if continuous else '使能并等待 HOLD。选择关键点后，每点击一次前往一个点。也可以在 RViz 拖动末端，先 Plan 预览，再 Execute。')
        guide=QtWidgets.QLabel(instructions+'\n\n失能或断线后电机会释放，请支撑双臂。')
        guide.setWordWrap(True);layout.addWidget(guide)
        self.result=QtWidgets.QLabel('');self.result.setWordWrap(True);layout.addWidget(self.result)
        self.clients={'enable':node.create_client(SetBool,'/openarm/enable'),'stop':node.create_client(Trigger,'/openarm/stop'),'reset':node.create_client(Trigger,'/openarm/reset_fault')}
        node.create_subscription(String,'/openarm/motion_status',self.update_status,1)
        self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(80)
        for b in [self.arm,self.run_points,self.stop,self.disable,self.reset]:b.setEnabled(False)

    def update_status(self,msg):self.last=json.loads(msg.data);self.received=time.monotonic()

    def tick(self):
        if not rclpy.ok():
            self.timer.stop();QtWidgets.QApplication.instance().quit();return
        try:rclpy.spin_once(self.node,timeout_sec=0)
        except Exception:
            if rclpy.ok():raise
            self.timer.stop();QtWidgets.QApplication.instance().quit();return
        for future in self.pending[:]:
            if future.done():
                self.pending.remove(future)
                try:r=future.result();self.result.setText(('✓ ' if r.success else '未执行：')+r.message)
                except Exception as exc:self.result.setText(str(exc))
        state=self.last;report_fresh=bool(state and time.monotonic()-self.received<.5)
        connected=bool(report_fresh and state.get('connected',state['live']))
        fresh=bool(connected and state['live'])
        self.sequence.tick(state)
        mode=state['mode'] if connected else 'DISCONNECTED';sim=bool(state and state['simulation'])
        count=state.get('feedback_count',16 if fresh else 0) if report_fresh else 0
        gravity=(state or {}).get('gravity_scale')
        profile=f'  ·  重力 ×{gravity:g}' if gravity else ''
        self.mode.setText(('模拟器' if sim else 'S600 真机')+'  ·  '+mode+f'  ·  {count}/16'+profile)
        result=(state or {}).get('last_result') or {}
        warning=mode=='HOLD' and result.get('accuracy_warning',False)
        self.mode.setStyleSheet('font-size:22px;padding:10px;color:'+('#ffc26b' if warning else '#64dcc3'))
        self.reason.setText(state['reason'] if report_fresh else '等待实时反馈；执行入口不可用')
        diagnostic=(state or {}).get('diagnostics') or {}
        if fresh and mode in ('ARMING','HOLD','EXECUTING','VR') and diagnostic:
            n=diagnostic['max_error_joint'];label=('左' if '_left_' in n else '右')+('夹爪' if 'finger' in n else 'J'+n[-1])
            self.tracking.setText(f'最大跟踪误差：{label} {math.degrees(diagnostic["max_error_rad"]):.2f}°\n控制周期：{diagnostic["loop_last_ms"]:.1f} ms，最大 {diagnostic["loop_max_ms"]:.1f} ms\nCAN 提交耗时：{diagnostic.get("can_send_batch_ms",0):.2f} ms；反馈年龄：{diagnostic.get("max_feedback_age_ms",0):.1f} ms')
        else:self.tracking.setText('')
        capture=(state or {}).get('recorder') or {};saved=(state or {}).get('control_log') or {}
        if capture.get('error'):self.trace.setText('诊断记录异常：'+capture['error'])
        elif capture.get('recording'):self.trace.setText(f'S600 本地 100 Hz 记录：{capture["samples"]} 个周期')
        elif saved.get('ok'):self.trace.setText(f'100 Hz 日志已保存到 PC：{saved["samples"]} 个周期，丢弃 {saved["dropped"]}')
        elif saved:self.trace.setText('日志下载失败（不影响控制）：'+saved.get('error',''))
        else:self.trace.setText('每次执行自动记录 S600 100 Hz 数据')
        self.arm.setEnabled(fresh and mode=='DISABLED' and state.get('can_arm',False) and not self.pending)
        if connected and self.points_mode != sim:
            if self.continuous:
                self.load_take_choices(sim)
            else:
                self.load_point_choices(sim)
        self.point_picker.setEnabled(connected and not self.sequence.active)
        has_target=self.selected_take is not None if self.continuous else self.point_picker.currentData() is not None
        self.run_points.setEnabled(fresh and mode=='HOLD' and not self.pending and not self.sequence.active and has_target)
        self.stop.setEnabled(fresh and mode in ('ARMING','HOLD','EXECUTING','VR'))
        self.disable.setEnabled(connected and mode in ('ARMING','HOLD','EXECUTING','VR','FAULT'))
        self.reset.setEnabled(fresh and mode=='FAULT' and not self.pending)
        if report_fresh:
            for i,(n,m) in enumerate(state['motors'].items()):
                side='左' if '_left_' in n else '右';joint='夹爪' if 'finger' in n else 'J'+n[-1]
                available=m.get('available',fresh)
                rad=f'{m["position_rad"]:+.4f}' if available else '—'
                deg=f'{math.degrees(m["position_rad"]):+.2f}°' if available else '—'
                label=m.get('display_status','无反馈')
                for j,s in enumerate([side+joint,rad,deg,label]):
                    item=self.table.item(i,j)
                    if item is None:item=QtWidgets.QTableWidgetItem();self.table.setItem(i,j,item)
                    item.setText(s)

    def enable(self):
        sim=self.last and self.last['simulation']
        text=('当前是模拟器，不连接 CAN。' if sim else '将使能真机的 14 个关节和 2 个夹爪，并保持当前姿态。\n请支撑好机械臂，确认周围无干涉。')+'\n不会自动回零。是否使能？'
        if QtWidgets.QMessageBox.question(self,'使能当前位置',text,QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)==QtWidgets.QMessageBox.Yes:self.call('enable')

    def load_point_choices(self, simulation):
        self.points_mode=simulation
        self.point_picker.clear()
        self.taught_points={}
        try:
            points=load_points(points_file(self.teach_folder,simulation),simulation)
            self.taught_points,rejected=plannable_points(points)
            for number in self.taught_points:
                self.point_picker.addItem(f'点 {number}',number)
            if rejected:
                self.sequence_status.setText('需重录：'+'；'.join(f'点 {n}（{why}）' for n,why in rejected.items()))
            else:
                self.sequence_status.setText('' if points else '请先在重力拖动终端记录关键点。')
        except (OSError,ValueError) as exc:
            self.sequence_status.setText(f'读取关键点失败：{exc}')

    def load_take_choices(self, simulation):
        from openarm_motion_pc.continuous_recording import list_takes
        self.points_mode=simulation
        self.selected_take=None
        try:
            with QtCore.QSignalBlocker(self.point_picker):
                self.point_picker.clear()
                for path in reversed(list_takes(self.teach_folder,simulation)):
                    label=path.stem.removeprefix('take_').rsplit('_',1)[0]
                    self.point_picker.addItem(label,str(path))
                    self.point_picker.setItemData(self.point_picker.count()-1,path.name,QtCore.Qt.ToolTipRole)
            self.select_take()
        except (OSError,ValueError) as exc:
            self.sequence_status.setText(f'读取录制列表失败：{exc}')

    def select_take(self):
        from openarm_motion_pc.continuous_recording import load_take
        path=self.point_picker.currentData()
        self.selected_take=None
        if not path:
            self.sequence_status.setText('暂无连续录制。请先在连续示教录制终端用 start 和 stop 保存一段。')
            return
        try:
            self.selected_take=load_take(Path(path),self.points_mode)
            samples=self.selected_take['samples']
            self.sequence_status.setText(f'已选录制：{samples[-1]["t"]:.2f} 秒，{len(samples)} 帧。')
        except (OSError,ValueError) as exc:
            self.sequence_status.setText(f'录制文件无法回放：{exc}')

    def replay_take(self):
        state=self.last
        if (self.selected_take is None or self.sequence.active or self.pending or not fresh_status(state)
                or state['mode']!='HOLD' or state['simulation']!=self.points_mode):
            return
        try:
            self.sequence.start(self.selected_take,state)
            self.run_points.setEnabled(False)
            self.point_picker.setEnabled(False)
        except (OSError,ValueError,RuntimeError) as exc:
            self.sequence_status.setText('未回放：'+str(exc))

    def go_to_point(self):
        number=self.point_picker.currentData()
        state=self.last
        if (number is None or self.sequence.active or self.pending or not fresh_status(state)
                or state['mode']!='HOLD' or state['simulation']!=self.points_mode):
            return
        try:
            self.sequence.start_one(number,self.taught_points[number],state)
            self.run_points.setEnabled(False)
            self.point_picker.setEnabled(False)
        except (OSError,ValueError,RuntimeError) as exc:
            self.sequence_status.setText('未执行：'+str(exc))

    def point_completed(self,number):
        index=self.point_picker.findData(number)+1
        if index<self.point_picker.count():
            self.point_picker.setCurrentIndex(index)
            message=f'点 {number} 执行完成，已保持。准备好后点击前往点 {self.point_picker.currentData()}。'
        else:
            self.point_picker.setCurrentIndex(-1)
            message=f'点 {number} 执行完成，已保持。再次运动前请先选择目标点。'
        self.sequence_status.setText(message)

    def call(self,action):
        if action in ('stop','disable'):
            self.sequence.cancel('操作者停止' if action=='stop' else '操作者失能')
        client=self.clients['enable' if action in ('enable','disable') else action]
        if not client.service_is_ready():self.result.setText('控制服务未就绪');return
        request=SetBool.Request(data=action=='enable') if action in ('enable','disable') else Trigger.Request()
        self.pending.append(client.call_async(request));self.result.setText('正在处理…')


def main():
    parser=argparse.ArgumentParser(description='双臂操作面板')
    parser.add_argument('--continuous',action='store_true',help='连续示教回放面板')
    args,remaining=parser.parse_known_args()
    rclpy.init(args=remaining);node=rclpy.create_node('openarm_operator_panel');app=QtWidgets.QApplication([sys.argv[0]])
    # Qt already scales points with screen DPI. Avoid applying a second
    # screen-size multiplier, which hid half the motors on the PC's HiDPI panel.
    font=app.font();font.setPointSize(11);app.setFont(font)
    app.setStyle('Fusion');app.setStyleSheet((Path(__file__).resolve().parents[1]/'openarm_live_pc/dark.qss').read_text())
    window=Panel(node,continuous=args.continuous)
    app.aboutToQuit.connect(window.timer.stop)
    app.aboutToQuit.connect(window.sequence.close if args.continuous else window.sequence.cancel)
    window.show();code=app.exec_();node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
    return code


if __name__=='__main__':sys.exit(main())
