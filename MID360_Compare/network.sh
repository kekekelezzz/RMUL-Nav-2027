#!/usr/bin/env bash
# 只读检查，不更改地址或路由，也不启动硬件驱动。
set -eo pipefail
case "${PROFILE:-rmul}" in
  rmul) out="$HOME/rmul_nav_2027_build" ;;
  nav) out="$HOME/nav2027_build" ;;
  *) echo 'PROFILE=rmul 或 PROFILE=nav'; exit 2 ;;
esac
python3 - "$out/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json" <<'PY'
import json, subprocess, sys
from pathlib import Path
cfg = json.loads(Path(sys.argv[1]).read_text())
host = cfg['MID360']['host_net_info']['point_data_ip']
sensor = cfg['lidar_configs'][0]['ip']
def routes(*args):
    return json.loads(subprocess.check_output(['ip','-j','-4','route',*args]))
default = routes('show','default')
print('默认路由', [(r['dev'], r.get('gateway')) for r in default])
if sensor == 'auto':
    direct = [r for r in routes('show','scope','link') if r.get('prefsrc') == host]
    if not direct:
        sys.exit('等待雷达直连网卡 ' + host)
    route = direct[0]
    sensor = route['dst'] + ' (SDK 自动发现)'
else:
    route = routes('get',sensor)[0]
print('雷达路由', route.get('prefsrc'), '→', sensor, '经', route['dev'])
if route.get('prefsrc') != host or route.get('gateway'):
    sys.exit('雷达未走配置的直连网卡，请检查网线、桥接和静态地址。')
if any(r['dev']==route['dev'] for r in default):
    sys.exit('雷达网卡占用了默认路由，请检查网络配置。')
print('主机地址与直连路由正确。是否收到点云请以 RViz 帧号为准。')
PY
