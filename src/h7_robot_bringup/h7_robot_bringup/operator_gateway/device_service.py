"""Restart only the installed robot unit; never launch a second device owner."""
import os
import subprocess
import time

SERVICE = 'surface189-paired.service'
RESTART = ['/usr/bin/systemctl', '--no-block', 'restart', SERVICE]


class DeviceService:
    def __init__(self):
        self.deadline = None
        self.available = False
        self.message = '需在 Nano 更新并安装开机服务，才能从 UI 一键重置'
        if os.environ.get('GUANGZHI_ROBOT_SERVICE') == SERVICE:
            try:
                check = subprocess.run(['/usr/bin/sudo', '-n', '-l', *RESTART],
                    capture_output=True, text=True, timeout=2)
                self.available = check.returncode == 0
                if self.available:
                    self.message = '重启雷达和双控制桥，重新连接；保留已保存地图和配置'
            except (OSError, subprocess.TimeoutExpired):
                pass

    def snapshot(self):
        return dict(reset_available=self.available, resetting=self.deadline is not None,
                    message=self.message)

    def request(self, confirmed):
        if confirmed is not True:
            raise ValueError('重置会中断建图和控制，请先确认')
        if not self.available:
            raise ValueError(self.message)
        if self.deadline is not None:
            raise ValueError('设备正在重置，请等待重新连接')
        # Acknowledge before systemd terminates this gateway and its launch.
        self.deadline = time.monotonic()+.8
        return '已接受重置，正在重启雷达和控制桥；稍后自动重新连接'

    def tick(self):
        if self.deadline is None or time.monotonic() < self.deadline:
            return
        self.deadline = None
        try:
            result = subprocess.run(['/usr/bin/sudo', '-n', *RESTART],
                capture_output=True, text=True, timeout=3)
            if result.returncode:
                raise ValueError(result.stderr.strip() or 'systemd 拒绝重启')
            self.deadline = float('inf')
        except (OSError, subprocess.TimeoutExpired, ValueError) as exc:
            self.message = '重置失败：'+str(exc)
            return self.message
