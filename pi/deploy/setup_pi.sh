#!/usr/bin/env bash
set -euo pipefail

CAPSTONE="$HOME/Capstone"
WEBAPP="$HOME/18500_Webapp_TimeTracker"
WEBAPP_URL="https://github.com/crypt0chicken/18500_Webapp_TimeTracker.git"
HOTSPOT_PW=""
HOTSPOT_AUTOSTART=0

while [ $# -gt 0 ]; do
    case "$1" in
        --hotspot) HOTSPOT_PW="$2"; shift 2 ;;
        --hotspot-autostart) HOTSPOT_AUTOSTART=1; shift ;;
        *) echo "unknown option: $1"; exit 1 ;;
    esac
done

step() { printf '\n== %s\n' "$1"; }

step "Updating code"
git -C "$CAPSTONE" pull --ff-only
if [ -d "$WEBAPP/.git" ]; then
    git -C "$WEBAPP" pull --ff-only
else
    git clone "$WEBAPP_URL" "$WEBAPP"
fi
git -C "$CAPSTONE" log --oneline -1
git -C "$WEBAPP" log --oneline -1

step "Pipeline venv"
[ -d "$CAPSTONE/pi/venv" ] || python3 -m venv "$CAPSTONE/pi/venv"
"$CAPSTONE/pi/venv/bin/pip" install -q --upgrade pip
"$CAPSTONE/pi/venv/bin/pip" install -q -r "$CAPSTONE/requirements.txt"

step "Dashboard venv"
[ -d "$WEBAPP/venv" ] || python3 -m venv "$WEBAPP/venv"
"$WEBAPP/venv/bin/pip" install -q --upgrade pip
"$WEBAPP/venv/bin/pip" install -q django daphne channels channels_redis websockets
(cd "$WEBAPP" && venv/bin/python manage.py migrate -v0)

step "Serial port access and log folder"
if ! id -nG "$USER" | grep -qw dialout; then
    sudo usermod -aG dialout "$USER"
    echo "added $USER to dialout: reboot before the pipeline can open /dev/ttyUSB0"
fi
mkdir -p "$CAPSTONE/logs"

step "Pipeline self-test"
(cd "$CAPSTONE/pi" && venv/bin/python -m pytest -q tests tools/test_read_frames.py | tail -1)

step "systemd services"
sudo cp "$CAPSTONE/pi/deploy/swim-web.service" "$CAPSTONE/pi/deploy/swim-pipeline.service" /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable swim-web swim-pipeline
sudo systemctl restart swim-web swim-pipeline
sleep 5
systemctl is-active swim-web swim-pipeline || true
curl -s -o /dev/null -w "dashboard http %{http_code}\n" -L http://127.0.0.1:8000/ || echo "dashboard not answering yet"

if [ -n "$HOTSPOT_PW" ]; then
    step "Hotspot swimnet"
    if ! nmcli -t -f NAME con show | grep -qx swim-hotspot; then
        sudo nmcli con add type wifi ifname wlan0 con-name swim-hotspot autoconnect no ssid swimnet \
            mode ap 802-11-wireless.band bg ipv4.method shared wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$HOTSPOT_PW"
    else
        sudo nmcli con modify swim-hotspot wifi-sec.psk "$HOTSPOT_PW"
    fi
    echo "created. Test with:  sudo nmcli con up swim-hotspot   then open http://10.42.0.1:8000 on the tablet"
    echo "this drops the Pi's current Wi-Fi (and your SSH session if it uses Wi-Fi)"
fi

if [ "$HOTSPOT_AUTOSTART" = 1 ]; then
    step "Hotspot autostart"
    sudo nmcli con modify swim-hotspot connection.autoconnect yes connection.autoconnect-priority 10
    echo "swimnet will start on boot"
fi

step "Done"
echo "logs:  journalctl -u swim-pipeline -f    journalctl -u swim-web -f"
