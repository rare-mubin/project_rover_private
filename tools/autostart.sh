#!/usr/bin/env bash
# Start the whole rover (ros2 launch rover_bridge rover.launch.py) at every boot, or stop doing so.
#   sudo bash tools/autostart.sh on       install + enable the service "rover" (starts it now too)
#   sudo bash tools/autostart.sh off      disable + stop it (run the command by hand again)
#   bash tools/autostart.sh status        is it on? (messages: journalctl -u rover -f)
set -e
case "${1:-status}" in
  status) systemctl is-enabled rover 2>/dev/null || true; systemctl is-active rover 2>/dev/null || true; exit 0 ;;
  on|off) [ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; } ;;
  *) echo "usage: $0 on|off|status"; exit 1 ;;
esac
if [ "$1" = off ]; then
  systemctl disable --now rover 2>/dev/null || true
  echo "Autostart off. Start the rover by hand: ros2 launch rover_bridge rover.launch.py"
  exit 0
fi
USER_NAME=${SUDO_USER:-$(logname)}
HOME_DIR=$(getent passwd "$USER_NAME" | cut -d: -f6)
cat > /etc/systemd/system/rover.service <<UNIT
# The whole rover at boot (tools/autostart.sh). Stop/start by hand: sudo systemctl stop|start rover
[Unit]
Description=Rover: bridge, web control panel, LCD face
After=network-online.target lidar-motor-hold.service lcd-pinmux.service
Wants=network-online.target

[Service]
User=$USER_NAME
Environment=HOME=$HOME_DIR
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source $HOME_DIR/ros2_ws/install/setup.bash && exec ros2 launch rover_bridge rover.launch.py'
KillSignal=SIGINT
TimeoutStopSec=40
Restart=on-failure
RestartSec=10

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable --now rover
echo "Autostart on: the rover starts at boot. Panel: http://$(hostname).local:8080   Log: journalctl -u rover -f"
