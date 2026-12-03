#!/usr/bin/env python3
"""Native dark desktop console for OpenArm on an SSH-connected S600."""
import argparse
import collections
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import sys
import time
import uuid

from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import (QAbstractItemView, QApplication, QCheckBox, QComboBox,
    QDialog, QFileDialog, QFrame, QGridLayout, QHBoxLayout, QHeaderView, QLabel,
    QLineEdit, QMainWindow, QMessageBox, QPushButton, QSpinBox, QTableWidget,
    QTableWidgetItem, QTextEdit, QVBoxLayout, QWidget)

from .agent import STATUS
from .transport import SSHTransport, check_config

ROOT = Path(__file__).resolve().parent
GREEN, MUTED, RED = '#57e0bc', '#8290a7', '#ff7e8c'
STYLE = """
QWidget { background:#0b1019; color:#dfe6f1; font-family:'Noto Sans CJK SC','DejaVu Sans'; font-size:13px; }
QLabel { background:transparent; }
QMainWindow { background:#0b1019; }
QFrame#sidebar { background:#101722; border-right:1px solid #263146; }
QFrame#card, QFrame#detail { background:#121b29; border:1px solid #263247; border-radius:12px; }
QFrame#card QLabel, QFrame#detail QLabel { background:transparent; }
QLabel#brand { font-size:24px; font-weight:800; color:#eef5ff; letter-spacing:2px; }
QLabel#eyebrow { font-size:10px; color:#6f83a1; letter-spacing:2px; }
QLabel#title { font-size:25px; font-weight:700; color:#f0f5fc; }
QLabel#muted { color:#8290a7; font-size:12px; }
QLabel#metric { font-size:32px; font-family:'DejaVu Sans'; font-weight:700; color:#eff6ff; }
QLabel#bigAngle { font-size:32px; font-family:'DejaVu Sans Mono'; color:#57e0bc; }
QLabel#badge { border:1px solid #2f665a; border-radius:12px; padding:6px 13px; color:#57e0bc; background:#112b27; }
QLineEdit, QSpinBox, QComboBox { background:#0d1420; border:1px solid #2b3950; border-radius:7px; padding:9px; selection-background-color:#225a60; }
QLineEdit:focus, QSpinBox:focus, QComboBox:focus { border:1px solid #57e0bc; }
QComboBox::drop-down { border:0; width:23px; }
QPushButton { background:#1b293d; border:1px solid #30405b; border-radius:7px; padding:9px 15px; font-weight:600; }
QPushButton:hover { background:#263951; border-color:#536d8e; }
QPushButton:pressed { background:#304963; }
QPushButton:disabled { background:#151e2c; color:#536079; border-color:#253047; }
QPushButton#primary { background:#57e0bc; border-color:#57e0bc; color:#09261e; }
QPushButton#primary:hover { background:#87f0d2; }
QPushButton#primary:disabled { background:#1c4039; border-color:#28483f; color:#6b8f82; }
QPushButton#zero { background:#8267e8; color:white; border-color:#a18cf0; padding:12px 20px; }
QPushButton#zero:hover { background:#967bf2; }
QPushButton#zero:disabled { background:#28243e; color:#6e668d; border-color:#3c3455; }
QTableWidget { background:#101824; alternate-background-color:#141e2d; gridline-color:#213047; border:1px solid #263247; border-radius:9px; selection-background-color:#243e52; }
QTableWidget::item { padding:5px; border-bottom:1px solid #1d2a3b; }
QTableWidget::item:selected { background:#22394c; color:#f0f7ff; }
QHeaderView::section { background:#182435; color:#8c9cb3; border:0; border-bottom:1px solid #314057; padding:10px 5px; font-size:11px; }
QTableCornerButton::section { background:#182435; border:0; }
QCheckBox::indicator, QTableWidget::indicator { width:15px; height:15px; border:1px solid #546784; border-radius:3px; background:#101925; }
QCheckBox::indicator:checked, QTableWidget::indicator:checked { background:#57e0bc; border:1px solid #a5f5dc; image:none; }
QTextEdit { background:#0c131e; border:1px solid #243148; border-radius:7px; color:#92a3ba; padding:6px; font-size:11px; }
QScrollBar:vertical { background:#111a28; width:8px; margin:0; }
QScrollBar::handle:vertical { background:#34445c; min-height:30px; border-radius:4px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height:0; }
QScrollBar:horizontal { background:#111a28; height:8px; }
QScrollBar::handle:horizontal { background:#34445c; min-width:30px; }
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width:0; }
QToolTip { background:#203149; color:#e5f1ff; border:1px solid #4e6686; padding:6px; }
QDialog, QMessageBox { background:#121b29; }
"""


def label(text='', kind=None):
    w = QLabel(text)
    if kind:
        w.setObjectName(kind)
    return w


class LinkWorker(QThread):
    event = pyqtSignal(dict)
    failed = pyqtSignal(str)

    def __init__(self, config):
        super().__init__()
        self.config = config
        self.outgoing = queue.Queue()
        self.stopping = False

    def send(self, message):
        self.outgoing.put(message)

    def run(self):
        transport = SSHTransport(self.config)
        try:
            transport.connect()
            next_ping = 0
            while not self.stopping:
                now = time.monotonic()
                if now >= next_ping:
                    transport.send({'op': 'ping'})
                    next_ping = now+2
                try:
                    transport.send(self.outgoing.get_nowait())
                except queue.Empty:
                    pass
                for event in transport.poll():
                    if event.get('type') == 'fatal':
                        raise RuntimeError(event['error'])
                    self.event.emit(event)
        except Exception as exc:
            if not self.stopping:
                self.failed.emit(str(exc))
        finally:
            transport.close()


class PositionChart(QWidget):
    def __init__(self):
        super().__init__()
        self.values = []
        self.setFixedHeight(100)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        width, height = self.width(), self.height()
        p.fillRect(self.rect(), QColor('#101925'))
        p.setPen(QColor('#253348'))
        for y in (25, 60, 95):
            p.drawLine(10, y, width-10, y)
        values = self.values[-80:]
        if len(values) < 2:
            p.setPen(QColor(MUTED))
            p.drawText(self.rect(), Qt.AlignCenter, '等待实时位置反馈')
            return
        lo, hi = min(values), max(values)
        center, span = (lo+hi)/2, max(.04, hi-lo)*1.4
        path = QPainterPath()
        for i, value in enumerate(values):
            x = 12+i*(width-24)/79
            y = 65-(value-center)/span*80
            if i == 0:
                path.moveTo(x,y)
            else:
                path.lineTo(x,y)
        p.setPen(QPen(QColor(GREEN), 2))
        p.drawPath(path)
        p.setPen(QColor(MUTED))
        p.drawText(10, height-5, f'近 8 秒   ·   {values[-1]:+.4f} rad')


class Console(QMainWindow):
    def __init__(self, auto_connect=False):
        super().__init__()
        self.worker = None
        self.connected = False
        self.last_update = 0.
        self.snapshot = {'buses': []}
        self.checked = set()
        self.row_keys = []
        self.current_key = None
        self.pending_zero = False
        self.history = collections.defaultdict(lambda: collections.deque(maxlen=80))
        self.pending = {}
        self.setWindowTitle('OpenArm · S600 电机上位机')
        self.resize(1680, 1040)
        self.setMinimumSize(1250, 780)
        self.build_ui()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.watch_connection)
        self.timer.start(250)
        self.log('上位机就绪。连接 S600 后读取 CAN 电机反馈。')
        if auto_connect:
            QTimer.singleShot(300, self.connect_ssh)

    def build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        layout = QHBoxLayout(root)
        layout.setContentsMargins(0,0,0,0)
        layout.setSpacing(0)
        sidebar = QFrame()
        sidebar.setObjectName('sidebar')
        sidebar.setFixedWidth(254)
        side = QVBoxLayout(sidebar)
        side.setContentsMargins(22,28,22,22)
        side.setSpacing(11)
        side.addWidget(label('◈ OPENARM', 'brand'))
        side.addWidget(label('S600  /  MOTOR CONSOLE', 'eyebrow'))
        side.addSpacing(27)
        side.addWidget(label('SSH 连接'))
        side.addWidget(label('S600 地址', 'muted'))
        self.host = QLineEdit('192.168.1.135')
        self.host.setObjectName('hostInput')
        side.addWidget(self.host)
        row = QHBoxLayout()
        self.user = QLineEdit('sunrise')
        self.user.setPlaceholderText('SSH 用户名')
        self.port = QSpinBox()
        self.port.setRange(1,65535)
        self.port.setValue(22)
        self.port.setFixedWidth(83)
        row.addWidget(self.user)
        row.addWidget(self.port)
        side.addLayout(row)
        self.password = QLineEdit()
        self.password.setEchoMode(QLineEdit.Password)
        self.password.setPlaceholderText('密码（已有 SSH 会话可留空）')
        side.addWidget(self.password)
        self.connect_button = QPushButton('连接 S600')
        self.connect_button.setObjectName('primary')
        self.connect_button.clicked.connect(self.connect_ssh)
        side.addWidget(self.connect_button)
        self.disconnect_button = QPushButton('断开连接')
        self.disconnect_button.clicked.connect(self.disconnect_ssh)
        self.disconnect_button.setEnabled(False)
        side.addWidget(self.disconnect_button)
        self.connection_hint = label('通过局域网 SSH 加密连接\n密码仅用于本次登录，不保存', 'muted')
        self.connection_hint.setWordWrap(True)
        side.addWidget(self.connection_hint)
        side.addSpacing(20)
        side.addWidget(label('设备工具'))
        self.configure_button = QPushButton('初始化 OpenArm CAN')
        self.configure_button.setToolTip('使用 S600 已验证的 PEAK CAN 配置工具；不重置配置正确的活动总线。')
        self.configure_button.clicked.connect(lambda: self.command('configure'))
        self.configure_button.setEnabled(False)
        side.addWidget(self.configure_button)
        self.export_button = QPushButton('导出反馈快照')
        self.export_button.clicked.connect(self.export_snapshot)
        side.addWidget(self.export_button)
        side.addStretch()
        side.addWidget(label('操作记录', 'muted'))
        self.activity = QTextEdit()
        self.activity.setReadOnly(True)
        self.activity.setMaximumHeight(185)
        side.addWidget(self.activity)
        side.addWidget(label('OPENARM 2.0  ·  双臂', 'eyebrow'))
        layout.addWidget(sidebar)
        main = QVBoxLayout()
        main.setContentsMargins(26,25,26,23)
        main.setSpacing(18)
        header = QHBoxLayout()
        titles = QVBoxLayout()
        titles.addWidget(label('电机监测与零点标定', 'title'))
        titles.addWidget(label('查看每条 CAN 总线的电机反馈，在手动零位完成标定。', 'muted'))
        header.addLayout(titles)
        header.addStretch()
        self.badge = label('●  未连接', 'badge')
        header.addWidget(self.badge, alignment=Qt.AlignTop)
        main.addLayout(header)
        metrics = QHBoxLayout()
        metrics.setSpacing(13)
        self.metric_values = {}
        for key, title, subtitle in [('motors','在线电机','新鲜反馈 / 已列出电机'),
                                     ('buses','CAN 总线','S600 SocketCAN 接口'),
                                     ('enabled','已使能','电机当前使能状态'),
                                     ('faults','电机异常','故障或未知状态码')]:
            card = QFrame()
            card.setObjectName('card')
            box = QVBoxLayout(card)
            box.setContentsMargins(17,12,17,12)
            box.setSpacing(3)
            box.addWidget(label(title, 'muted'))
            value = label('—', 'metric')
            self.metric_values[key] = value
            box.addWidget(value)
            box.addWidget(label(subtitle, 'muted'))
            metrics.addWidget(card)
        main.addLayout(metrics)
        toolbar = QHBoxLayout()
        toolbar.addWidget(label('总线视图'))
        self.scope = QComboBox()
        self.scope.addItem('全部总线', '')
        self.scope.setMinimumWidth(205)
        self.scope.currentIndexChanged.connect(self.render)
        toolbar.addWidget(self.scope)
        toolbar.addStretch()
        self.scan_label = label('等待连接', 'muted')
        toolbar.addWidget(self.scan_label)
        self.rescan_button = QPushButton('重新发现电机')
        self.rescan_button.setEnabled(False)
        self.rescan_button.setToolTip('在当前波特率下读取 ID 1–2046 的达妙电机标识；不改变电机参数。')
        self.rescan_button.clicked.connect(self.rescan)
        toolbar.addWidget(self.rescan_button)
        main.addLayout(toolbar)
        center = QHBoxLayout()
        center.setSpacing(16)
        self.table = QTableWidget(0,10)
        self.table.setObjectName('motorTable')
        self.table.setHorizontalHeaderLabels(['选','总线','电机 / ID','状态','位置 rad','速度 rad/s','力矩 N·m','MOS °C','线圈 °C','帧龄 ms'])
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(33)
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Fixed)
        self.table.setColumnWidth(0,32)
        self.table.itemChanged.connect(self.selection_changed)
        self.table.currentCellChanged.connect(self.focus_changed)
        center.addWidget(self.table,1)
        detail = QFrame()
        detail.setObjectName('detail')
        detail.setFixedWidth(246)
        box = QVBoxLayout(detail)
        box.setContentsMargins(17,18,17,17)
        box.setSpacing(8)
        box.addWidget(label('电机详情'))
        self.detail_name = label('选择一行查看', 'muted')
        box.addWidget(self.detail_name)
        box.addSpacing(5)
        self.detail_angle = label('—', 'bigAngle')
        self.detail_angle.setMinimumHeight(46)
        box.addWidget(self.detail_angle)
        self.detail_degrees = label('位置反馈 · rad / °', 'muted')
        box.addWidget(self.detail_degrees)
        self.chart = PositionChart()
        box.addWidget(self.chart)
        self.details = {}
        info_grid = QGridLayout()
        info_grid.setHorizontalSpacing(8)
        info_grid.setVerticalSpacing(9)
        for row,(key, title) in enumerate([('model','型号 / 预设'),('ids','发送 / 反馈'),('scale','反馈标度'),
                           ('status','当前状态'),('temperatures','MOS / 线圈'),('frames','反馈帧')]):
            info_grid.addWidget(label(title,'muted'),row,0)
            self.details[key] = label('—')
            self.details[key].setAlignment(Qt.AlignRight|Qt.AlignVCenter)
            info_grid.addWidget(self.details[key],row,1)
        box.addLayout(info_grid)
        box.addStretch()
        info = label('勾选电机以加入标定选区。\n夹爪需单独勾选。', 'muted')
        info.setWordWrap(True)
        box.addWidget(info)
        center.addWidget(detail)
        main.addLayout(center,1)
        footer = QFrame()
        footer.setObjectName('card')
        f = QHBoxLayout(footer)
        f.setContentsMargins(17,14,17,14)
        text = QVBoxLayout()
        self.selection_label = label('标定选区 · 已选 0 个电机')
        text.addWidget(self.selection_label)
        text.addWidget(label('手动摆到零位并支撑好机械臂；未使能且静止后，可将当前位置设为零点。', 'muted'))
        f.addLayout(text,1)
        self.select_button = QPushButton('选中关节')
        self.select_button.setToolTip('勾选当前视图的关节 J1–J7；不包含夹爪。')
        self.select_button.clicked.connect(self.select_joints)
        f.addWidget(self.select_button)
        clear = QPushButton('清空')
        clear.clicked.connect(self.clear_selection)
        f.addWidget(clear)
        self.zero_button = QPushButton('当前位置设为零点')
        self.zero_button.setObjectName('zero')
        self.zero_button.setEnabled(False)
        self.zero_button.clicked.connect(self.prepare_zero)
        f.addWidget(self.zero_button)
        main.addWidget(footer)
        self.status_line = label('等待 SSH 连接  ·  正常监测仅查询  ·  位置以电机零点为参考', 'muted')
        main.addWidget(self.status_line)
        layout.addLayout(main,1)

    def log(self, message, event=None):
        stamp = datetime.now().strftime('%H:%M:%S')
        self.activity.append(f'{stamp}  {message}')
        self.activity.verticalScrollBar().setValue(self.activity.verticalScrollBar().maximum())
        if event:
            (ROOT/'log').mkdir(exist_ok=True)
            with (ROOT/'log/events.jsonl').open('a') as f:
                f.write(json.dumps(dict(time=datetime.now().astimezone().isoformat(), event=event), ensure_ascii=False)+'\n')

    def connect_ssh(self):
        if self.worker and self.worker.isRunning():
            return
        config = dict(host=self.host.text().strip(), user=self.user.text().strip(),
                      port=self.port.value(), password=self.password.text())
        try:
            check_config(config)
        except ValueError as exc:
            QMessageBox.warning(self,'连接参数',str(exc))
            return
        self.checked.clear()
        self.snapshot = {'buses': []}
        self.history.clear()
        self.render()
        self.connect_button.setEnabled(False)
        self.badge.setText('◌  正在连接')
        self.log(f"连接 {config['user']}@{config['host']} …")
        self.worker = LinkWorker(config)
        self.worker.event.connect(self.on_event)
        self.worker.failed.connect(self.on_failure)
        self.worker.finished.connect(self.on_finished)
        self.worker.start()

    def disconnect_ssh(self):
        if self.worker:
            self.worker.stopping = True
        self.connected = False
        self.render()
        self.log('已请求断开连接。')

    def on_failure(self, error):
        self.connected = False
        if self.pending_zero:
            error += '\n标定状态未确认。请重连查看反馈和标定日志，不会自动重试置零。'
        self.pending_zero = False
        self.log('连接异常：'+error)
        self.connection_hint.setText(error[:220])
        self.render()

    def on_finished(self):
        self.connected = False
        self.pending_zero = False
        self.connect_button.setEnabled(True)
        self.disconnect_button.setEnabled(False)
        self.configure_button.setEnabled(False)
        self.rescan_button.setEnabled(False)
        self.badge.setText('●  未连接')
        self.render()

    def on_event(self, event):
        kind = event.get('type')
        if kind == 'hello':
            self.connected = True
            self.password.clear()
            self.disconnect_button.setEnabled(True)
            self.configure_button.setEnabled(True)
            self.rescan_button.setEnabled(True)
            self.connection_hint.setText(f"已连接 {event['hostname']}\nSSH 加密通道 · 10 Hz 反馈")
            self.log('SSH 已连接，正在发现 CAN 电机。',event)
        elif kind == 'snapshot':
            self.last_update = time.monotonic()
            self.snapshot = event
            for b in event['buses']:
                for m in b['motors']:
                    if m['fresh'] and m['position_rad'] is not None:
                        self.history[(b['name'],m['id'])].append(m['position_rad'])
            self.render()
        elif kind == 'zero_progress':
            r=event['result']
            self.log(f"标定 {event['index']}/{event['total']} · {r['bus']}/{r['id']} · "+('反馈确认归零' if r['verified'] else '未确认'),event)
        elif kind == 'reply':
            op = event['op']
            self.pending.pop(event.get('id'),None)
            if not event['ok']:
                self.pending_zero = False
                self.log(event.get('error','操作失败'),event)
                QMessageBox.warning(self,'操作未完成',event.get('error','未知错误'))
            elif op == 'prepare_zero':
                self.confirm_zero(event['result'])
            elif op == 'commit_zero':
                self.pending_zero = False
                result=event['result']
                success=sum(r['verified'] for r in result['results'])
                text=f"{success}/{len(result['results'])} 个电机反馈确认归零。"
                self.log(text,event)
                failures=[f"{r['bus']}/{r['id']}: {r.get('error','未确认')}" for r in result['results'] if not r['verified']]
                details='\n'.join(failures) if failures else '电机保持未使能。已保存置零前后的反馈记录。'
                QMessageBox.information(self,'标定结果',text+'\n'+details)
            else:
                self.log({'rescan':'已重新开始电机发现。','configure':'CAN 配置已检查。'}.get(op,'操作完成。'))
            self.render()

    def command(self, op, **extra):
        if not self.connected or not self.worker:
            return
        request = dict(op=op,id=uuid.uuid4().hex,**extra)
        self.pending[request['id']] = op
        self.worker.send(request)
        return request['id']

    def rescan(self):
        name=self.scope.currentData()
        bus=next((b for b in self.snapshot['buses'] if b['name']==name),None)
        if bus and not bus['monitoring']:
            self.command('scan_bus',bus=name)
        else:
            self.command('rescan')

    def all_motors(self):
        return {(b['name'],m['id']):(b,m) for b in self.snapshot['buses'] for m in b['motors']}

    def fresh_connection(self):
        return self.connected and time.monotonic()-self.last_update < 1.2

    def render(self, *_):
        fresh = self.fresh_connection()
        buses = self.snapshot['buses']
        mapping = self.all_motors()
        scope = self.scope.currentData() or ''
        wanted = [('', '全部总线')]+[(b['name'], f"{b['name']}  ·  {b['side'] or b['driver']}") for b in buses]
        if [self.scope.itemData(i) for i in range(self.scope.count())] != [a for a,b in wanted]:
            self.scope.blockSignals(True)
            self.scope.clear()
            for key, title in wanted:
                self.scope.addItem(title,key)
            index = self.scope.findData(scope)
            self.scope.setCurrentIndex(max(index,0))
            self.scope.blockSignals(False)
            scope=self.scope.currentData() or ''
        visible = [(key,b,m) for key,(b,m) in mapping.items() if not scope or key[0]==scope]
        self.row_keys = [key for key,b,m in visible]
        self.table.blockSignals(True)
        self.table.setRowCount(len(visible))
        for row,(key,b,m) in enumerate(visible):
            live = fresh and m['fresh']
            status = STATUS.get(m['status'], f"未知 {m['status']}") if live else '离线 / 过期'
            def number(value, digits=3):
                return '—' if value is None else f'{value:+.{digits}f}'
            values=['',b['name'],f"{m['label']} · {m['id']}",status,number(m['position_rad'],4),
                    number(m['velocity']),number(m['torque']),str(m['mos_temp']) if m['mos_temp'] is not None else '—',
                    str(m['rotor_temp']) if m['rotor_temp'] is not None else '—',str(m['age_ms']) if live else '—']
            for col,value in enumerate(values):
                item=self.table.item(row,col)
                if item is None:
                    item=QTableWidgetItem()
                    self.table.setItem(row,col,item)
                item.setText(value)
                item.setForeground(QColor('#dfe6f1' if live else '#657187'))
                if col==0:
                    item.setFlags(Qt.ItemIsEnabled|Qt.ItemIsSelectable|Qt.ItemIsUserCheckable)
                    item.setCheckState(Qt.Checked if key in self.checked else Qt.Unchecked)
                if col>=4:
                    item.setTextAlignment(Qt.AlignRight|Qt.AlignVCenter)
                if col==3 and live:
                    item.setForeground(QColor(GREEN if m['status']==0 else '#73bbff' if m['status']==1 else RED))
                item.setToolTip(f"{b['name']} / ID {m['id']} · 反馈标度：{m['scale_source']}"+(' · 缓存数据' if not live else ''))
        self.table.blockSignals(False)
        if self.current_key not in mapping:
            self.current_key=self.row_keys[0] if self.row_keys else None
        self.metric_values['motors'].setText(f"{sum(fresh and m['fresh'] for b,m in mapping.values())} / {len(mapping)}")
        self.metric_values['buses'].setText(str(len(buses)))
        self.metric_values['enabled'].setText(str(sum(m['enabled'] is True and m['fresh'] for b,m in mapping.values())) if fresh else '—')
        faults=sum(m['status'] not in (0,1) and m['fresh'] for b,m in mapping.values())
        self.metric_values['faults'].setText(str(faults) if fresh else '—')
        self.metric_values['faults'].setStyleSheet('color:'+ (RED if faults and fresh else '#eff6ff'))
        if self.connected:
            self.badge.setText('●  正在标定' if self.pending_zero else '●  实时监测' if fresh else '◌  等待反馈')
        scan=min((b['scan_progress'] for b in buses if b['monitoring']),default=0)
        self.scan_label.setText(('电机发现完成' if scan==100 else f'电机发现 {scan}%') if fresh else '未接收实时数据')
        descriptions=[]
        for b in buses:
            descriptions.append(f"{b['name']} {b['state']} · {b['bitrate']/1e6:g}M/{b['dbitrate']/1e6:g}M"+(' · '+b['error'] if b['error'] else '')+(' · 未启用达妙扫描' if not b['monitoring'] else ''))
        self.status_line.setText('    |    '.join(descriptions) if fresh else '反馈未更新，显示缓存值；置零不可用。' if buses else '等待 SSH 连接  ·  正常监测仅查询  ·  位置以电机零点为参考')
        self.status_line.setToolTip(self.status_line.text())
        self.selection_label.setText(f'标定选区 · 已选 {len(self.checked)} 个电机')
        eligible=bool(self.checked) and all(key in mapping and mapping[key][1]['fresh'] and
                  mapping[key][1]['confirmed'] and mapping[key][1]['status']==0 for key in self.checked)
        self.zero_button.setEnabled(fresh and eligible and not self.pending_zero)
        self.disconnect_button.setEnabled(self.connected and not self.pending_zero)
        self.configure_button.setEnabled(self.connected and not self.pending_zero)
        self.rescan_button.setEnabled(self.connected and not self.pending_zero)
        selected_bus=next((b for b in buses if b['name']==scope),None)
        self.rescan_button.setText('启用达妙电机扫描' if selected_bus and not selected_bus['monitoring'] else '重新发现电机')
        self.render_detail(mapping)

    def render_detail(self, mapping):
        if self.current_key not in mapping:
            self.detail_name.setText('选择一行查看')
            self.detail_angle.setText('—')
            self.detail_degrees.setText('位置反馈 · rad / °')
            self.chart.values=[]
            self.chart.update()
            for widget in self.details.values():widget.setText('—')
            return
        b,m=mapping[self.current_key]
        self.detail_name.setText(f"{b['name']} / {b['side']} / {m['label']}")
        q=m['position_rad']
        self.detail_angle.setText(f'{q:+.4f}' if q is not None else '—')
        self.detail_degrees.setText(f'rad   /   {math.degrees(q):+.2f}°' if q is not None else '位置反馈 · rad / °')
        self.chart.values=list(self.history[self.current_key])
        self.chart.update()
        self.details['model'].setText(m['model'])
        self.details['ids'].setText(f"0x{m['id']:03X}  →  "+(f"0x{m['recv_id']:03X}" if m['recv_id'] is not None else '未发现'))
        self.details['scale'].setText(m['scale_source'])
        self.details['status'].setText(STATUS.get(m['status'],'未知') if self.fresh_connection() and m['fresh'] else '离线 / 缓存数据')
        self.details['temperatures'].setText(f"{m['mos_temp']} °C  /  {m['rotor_temp']} °C" if m['mos_temp'] is not None else '—')
        self.details['frames'].setText(str(m['responses']))

    def selection_changed(self,item):
        if item.column()!=0 or item.row()>=len(self.row_keys):return
        key=self.row_keys[item.row()]
        if item.checkState()==Qt.Checked:self.checked.add(key)
        else:self.checked.discard(key)
        self.render()

    def focus_changed(self,row,col,old_row,old_col):
        if 0<=row<len(self.row_keys):
            self.current_key=self.row_keys[row]
            self.render_detail(self.all_motors())

    def select_joints(self):
        mapping=self.all_motors()
        self.checked.update(k for k in self.row_keys if 1<=k[1]<=7 and mapping[k][1]['fresh'])
        self.render()

    def clear_selection(self):
        self.checked.clear()
        self.render()

    def prepare_zero(self):
        if not self.zero_button.isEnabled():return
        self.pending_zero=True
        self.command('prepare_zero',targets=[dict(bus=b,id=i) for b,i in sorted(self.checked)])
        self.log('检查所选电机的反馈、使能和静止状态…')
        self.render()

    def confirm_zero(self,result):
        dialog=QMessageBox(self)
        dialog.setWindowTitle('确认当前位置置零')
        dialog.setIcon(QMessageBox.Question)
        dialog.setText(f"将 {len(result['before'])} 个电机的当前实际位置写为机械零点。")
        lines=[f"{m['bus']} / ID {m['id']}   当前 {math.degrees(m['position_rad']):+.2f}°" for m in result['before']]
        dialog.setInformativeText('请确认已手动摆到正确零位，并支撑好机械臂。\n此操作会改变电机零点，电机保持未使能。\n\n'+'\n'.join(lines))
        confirm=dialog.addButton('确认，当前位置置零',QMessageBox.AcceptRole)
        cancel=dialog.addButton('取消',QMessageBox.RejectRole)
        dialog.setDefaultButton(cancel)
        dialog.exec_()
        if dialog.clickedButton() is confirm and self.fresh_connection():
            self.log('已确认标定目标，正在写入并核对反馈。')
            self.command('commit_zero',token=result['token'])
        else:
            self.pending_zero=False
            self.log('已取消置零。')
        self.render()

    def export_snapshot(self):
        path,_=QFileDialog.getSaveFileName(self,'导出反馈快照',str(ROOT/f'openarm-{datetime.now():%Y%m%d-%H%M%S}.json'),'JSON (*.json)')
        if path:
            record=dict(exported_at=datetime.now().astimezone().isoformat(), connection_live=self.fresh_connection(),
                        host=self.host.text(), snapshot=self.snapshot)
            try:
                Path(path).write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
                self.log('反馈快照已导出。')
            except OSError as exc:
                QMessageBox.warning(self,'导出失败',str(exc))

    def watch_connection(self):
        if self.connected and not self.fresh_connection():
            self.render()

    def closeEvent(self,event):
        if self.pending_zero:
            QMessageBox.information(self,'标定进行中','请等待当前标定反馈完成，再关闭窗口。')
            event.ignore()
            return
        if self.worker and self.worker.isRunning():
            self.worker.stopping=True
            self.worker.wait(3000)
            if self.worker.isRunning():
                self.connection_hint.setText('正在关闭 SSH 会话，请稍候…')
                QTimer.singleShot(1500,self.close)
                event.ignore()
                return
        event.accept()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--connect',action='store_true',help='使用已有 SSH 会话自动连接默认 S600')
    args=parser.parse_args()
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)
    app=QApplication(sys.argv[:1])
    app.setStyle('Fusion')
    app.setStyleSheet(STYLE)
    window=Console(args.connect)
    available=app.primaryScreen().availableGeometry()
    if available.width()<1720 or available.height()<1080:
        window.showMaximized()
    else:
        window.show()
    return app.exec_()


if __name__=='__main__':
    raise SystemExit(main())
