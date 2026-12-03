"""Handle a PICO ready-pose request through the existing arm trajectory action."""
import json
from pathlib import Path
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool

from openarm_vr.startup_pose import StartupPose


SETTINGS = Path(__file__).resolve().parents[1] / 'openarm_motion_pc/log/settings.json'


class PicoReadyPose(StartupPose):
    def __init__(self, node, settings, notify, operator_busy=None):
        super().__init__(node, settings, notify)
        self.operator_busy = operator_busy
        self.stop_follow = node.create_client(SetBool, '/openarm/vr/enable')
        self.last_press = time.monotonic()
        self.return_epoch = None
        node.create_subscription(String, '/openarm/vr/return_ready', self.on_press, 1)

    def discard_prior_presses(self):
        self.last_press = time.monotonic()

    def on_press(self, msg):
        try:
            event = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(event, dict) or not {'monotonic', 'mode', 'epoch', 'vr_token'} <= event.keys():
            return
        stamp = event['monotonic']
        if (type(stamp) not in (int, float) or not 0 <= time.monotonic() - stamp < .2
                or stamp <= self.last_press):
            return
        self.last_press = stamp
        if self.phase or (self.operator_busy and self.operator_busy()):
            return
        state = self.snapshot
        mode = state.get('mode')
        if (not state.get('live') or not 0 <= time.time() - state.get('time', 0.) < .5
                or mode not in ('HOLD', 'VR') or event['mode'] != mode
                or type(event['epoch']) is not int or event['epoch'] != state.get('epoch')):
            return
        token = state.get('vr_token' if mode == 'VR' else 'vr_resume_token')
        if token != event['vr_token'] or (mode == 'VR' and not token):
            return

        stop_future = None
        if token:
            if not self.stop_follow.service_is_ready():
                self.notify('曲肘回位未执行，VR 暂停服务未就绪')
                return
            try:
                stop_future = self.stop_follow.call_async(SetBool.Request(data=False))
            except Exception as exc:
                self.notify(f'曲肘回位未执行，无法暂停 VR 跟随：{exc}')
                return
        self.begin_return(stop_future)
        if self.phase:
            # Both explicit VR stop and clearing a regrip token advance the board epoch once.
            self.return_epoch = event['epoch'] + int(stop_future is not None)

    def paused_hold(self, state):
        return (super().paused_hold(state) and state.get('epoch') == self.return_epoch
                and not state.get('vr_resume_token'))

    def feedback(self, msg):
        super().feedback(msg)
        if not self.phase or self.return_epoch is None:
            return
        epoch = self.snapshot.get('epoch')
        if epoch != self.return_epoch and not (self.phase == 'pausing' and epoch == self.return_epoch - 1):
            self.cancel('曲肘回位已取消，控制会话已变化')

    def cancel(self, message=''):
        self.return_epoch = None
        super().cancel(message)


def main():
    rclpy.init()
    node = rclpy.create_node('openarm_vr_ready_button')
    owner = PicoReadyPose(node, json.loads(SETTINGS.read_text()), node.get_logger().info)
    node.create_timer(.02, owner.tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            owner.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
