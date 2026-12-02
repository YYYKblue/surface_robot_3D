#!/usr/bin/env python3
"""Install Nano boot services once; daily use is entirely through Windows UI."""
import argparse
import os
from pathlib import Path
import pwd
import re
import subprocess
import sys
import tempfile

SERVICE = 'surface189-paired.service'


def unit_quote(value, *, command=False):
    text = str(value)
    if '\n' in text or '\r' in text or '\x00' in text:
        raise ValueError('路径不能包含换行符')
    text = text.replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%')
    if command:
        text = text.replace('$', '$$')
    return '"'+text+'"'


def service_text(workspace, user, domain):
    if not workspace.is_absolute() or str(workspace) != str(workspace).strip():
        raise ValueError('工作空间必须是绝对路径，末尾不能包含空格')
    if not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_-]*', user):
        raise ValueError('无效 Linux 用户名')
    if not 0 <= domain <= 232:
        raise ValueError('ROS_DOMAIN_ID 需在 0–232 之间')
    return f'''[Unit]
Description=Guangzhi robot devices and Windows UI gateway
Wants=network-online.target
After=network-online.target
Conflicts=guangzhi-robot.service nano-bridge.service nano-mid360.service
StartLimitIntervalSec=0

[Service]
Type=simple
User={user}
WorkingDirectory={str(workspace).replace('%', '%%')}
Environment=ROS_DOMAIN_ID={domain}
Environment=ROS_LOCALHOST_ONLY=0
Environment=PYTHONUNBUFFERED=1
Environment=PYTHONDONTWRITEBYTECODE=1
Environment=GUANGZHI_ROBOT_SERVICE={SERVICE}
ExecStart=/bin/bash {unit_quote(workspace/'src/h7_robot_bringup/scripts/start_robot.sh', command=True)}
Restart=always
RestartSec=5
# SIGINT permits FAST-LIO to save maps and controllers to release control.
# systemd owns the whole cgroup, including gateway-created subprocesses.
KillSignal=SIGINT
KillMode=control-group
TimeoutStopSec=45
UMask=0022

[Install]
WantedBy=multi-user.target
'''


def preflight(workspace, user):
    required = ['install/local_setup.bash', 'src/h7_robot_bringup/scripts/start_robot.sh',
                'src/h7_robot_bringup/config/h7_bridge.yaml', 'src/h7_rs485_bridge/underwater/black/H7_under_nano_bradge/config.json',
                'src/h7_robot_bringup/scripts/pool_ui_gateway', 'src/h7_robot_bringup/h7_robot_bringup/operator_gateway/gateway.py',
                'src/fastlio_localization/launch/run_mid360_indoor.py']
    for relative in required:
        if not (workspace/relative).is_file():
            raise ValueError('缺少文件：'+str(workspace/relative))
    if not Path('/opt/ros/humble/setup.bash').is_file():
        raise ValueError('未找到 ROS 2 Humble 环境')
    if user == 'root':
        raise ValueError('请通过 --user 指定 Nano 的普通登录用户，例如 nvidia')
    pwd.getpwnam(user)
    # Run imports and package lookups as the service account, with exactly the
    # same environment setup as the production launcher. No device is opened.
    check = '''set -e
source /opt/ros/humble/setup.bash
source "$1/install/local_setup.bash"
export PYTHONPATH="$1/src/h7_rs485_bridge/surface/H7_boat_nano_bradge/rs485:$1/src/h7_robot_bringup:$1/src/h7_rs485_bridge/underwater/black/H7_under_nano_bradge:$1/src/h7_underwater_motion:$1/src/h7_surface_coverage:$1/src/fastlio_localization:$1/src/fast_lio_sam:$1/src/livox_ros_driver2${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
python3 - <<'CHECK'
import rclpy, websockets, yaml, numpy, PIL
import interfaces.msg, h7_robot_bringup.bringup
import h7_underwater_motion.executor, h7_surface_coverage.node
from h7_robot_bringup.operator_gateway.gateway import Gateway
from ament_index_python.packages import get_package_prefix
from pathlib import Path
for package, executable in [('h7_robot_bringup', 'pool_localization'),
                            ('h7_rs485_bridge', 'fleet_bridge'),
                            ('h7_surface_coverage', 'coverage'),
                            ('fast_lio_sam', 'fastlio_sam_ros2'),
                            ('fastlio_localization', 'fastlio_localization_ros2'),
                            ('livox_ros_driver2', 'livox_ros_driver2_node')]:
    binary = Path(get_package_prefix(package))/'lib'/package/executable
    if not binary.is_file():
        raise RuntimeError('ROS executable missing: '+str(binary))
print('ROS、地图服务、建图、定位、弓字形覆盖及双设备包检查通过')
CHECK
'''
    subprocess.run(['runuser', '-u', user, '--', '/bin/bash', '-c', check, 'preflight', str(workspace)], check=True)


def install(workspace, user, domain):
    if os.geteuid() != 0:
        raise ValueError('首次安装需管理员权限，请使用 sudo python3 运行此脚本')
    preflight(workspace, user)
    content = service_text(workspace, user, domain)
    install_reset_permission(user)
    destination = Path('/etc/systemd/system')/SERVICE
    # Preserve the previous service definition for a reversible configuration update.
    if destination.exists() and destination.read_text() != content:
        destination.with_suffix('.service.previous').write_text(destination.read_text())
    destination.write_text(content)
    destination.chmod(0o644)
    subprocess.run(['systemctl', 'daemon-reload'], check=True)
    for legacy in ('guangzhi-robot.service', 'nano-bridge.service', 'nano-mid360.service'):
        old = subprocess.run(['systemctl', 'show', legacy, '--property=LoadState', '--value'],
                             text=True, capture_output=True, check=True)
        if old.stdout.strip() == 'loaded':
            subprocess.run(['systemctl', 'disable', '--now', legacy], check=True)
    subprocess.run(['systemctl', 'enable', SERVICE], check=True)
    subprocess.run(['systemctl', 'restart', SERVICE], check=True)
    print('已安装并启动开机自启。之后 Nano 开机，打开 Windows 光之智即可选图、定位、开始清洗。')
    print('开机仅启动设备和地图服务，不提交运动或自动清洗指令。')
    print('查看状态：systemctl status '+SERVICE)
    print('查看日志：journalctl -u '+SERVICE+' -f')


def reset_permission(user):
    if not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_-]*', user) or user == 'root':
        raise ValueError('重置服务权限需要普通登录用户')
    return f'{user} ALL=(root) NOPASSWD: /usr/bin/systemctl --no-block restart {SERVICE}\n'


def install_reset_permission(user):
    # Grant exactly one fixed restart command, without shell/argument wildcards.
    directory = Path('/etc/sudoers.d')
    directory.mkdir(mode=0o755, exist_ok=True)
    target = directory/'surface189-paired-reset'
    with tempfile.NamedTemporaryFile(mode='w', dir=directory, prefix='.guangzhi-reset-', delete=False) as stream:
        pending = Path(stream.name)
        stream.write(reset_permission(user))
    try:
        pending.chmod(0o440)
        subprocess.run(['/usr/sbin/visudo', '-cf', str(pending)], check=True)
        pending.replace(target)
    finally:
        pending.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[3])
    parser.add_argument('--user', default=os.environ.get('SUDO_USER') or pwd.getpwuid(os.getuid()).pw_name)
    parser.add_argument('--ros-domain-id', type=int, default=int(os.environ.get('ROS_DOMAIN_ID', '0')))
    parser.add_argument('--dry-run', action='store_true', help='Print the exact unit without modifying the machine')
    args = parser.parse_args()
    workspace = args.workspace.expanduser().resolve()
    try:
        if args.dry_run:
            print(service_text(workspace, args.user, args.ros_domain_id), end='')
        else:
            install(workspace, args.user, args.ros_domain_id)
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as exc:
        print('安装失败：'+str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
