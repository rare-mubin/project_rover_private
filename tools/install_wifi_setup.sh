#!/bin/bash
# Installs the rover Wi-Fi setup service (tools/wifi_setup.py).
#   sudo bash tools/install_wifi_setup.sh                 hotspot password: random, printed below
#   sudo bash tools/install_wifi_setup.sh 'my-password'   choose it (8..63 characters)
# Run it again after changing wifi_setup.py (the service runs a root-owned copy).
set -e
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
cd "$(dirname "$0")"
CONF=/etc/rover-wifi.conf

if [ -n "$1" ]; then
  PW="$1"
elif [ -f "$CONF" ]; then
  PW=$(sed -n 's/^HOTSPOT_PASSWORD=//p' "$CONF")
else
  PW=$(tr -dc 'a-km-z2-9' < /dev/urandom | head -c 10)
fi
[ ${#PW} -ge 8 ] && [ ${#PW} -le 63 ] || { echo "password must be 8..63 characters"; exit 1; }

cat > "$CONF" <<CONF
# Rover Wi-Fi setup (tools/wifi_setup.py). Change, then: sudo systemctl restart wifi-setup
HOTSPOT_SSID=Rover-$(hostname)
HOTSPOT_PASSWORD=$PW
PORT=80
CONF
chmod 600 "$CONF"

install -d /usr/local/lib/rover
install -m 755 wifi_setup.py /usr/local/lib/rover/wifi_setup.py
# phones on the hotspot: every name points to the rover, so the setup page opens by itself
install -d /etc/NetworkManager/dnsmasq-shared.d
echo "address=/#/10.42.0.1" > /etc/NetworkManager/dnsmasq-shared.d/rover-captive.conf
install -m 644 wifi-setup.service /etc/systemd/system/wifi-setup.service
systemctl daemon-reload
systemctl enable wifi-setup
systemctl restart wifi-setup

echo
echo "Installed. Hotspot (only when no known Wi-Fi is in reach):"
echo "   name:     Rover-$(hostname)"
echo "   password: $PW"
echo "   page:     http://10.42.0.1"
echo "On your normal Wi-Fi the page is http://$(hostname).local (PIN = the hotspot password)."
