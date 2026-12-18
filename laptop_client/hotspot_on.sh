#!/bin/bash
# ==============================================================================
# Bat Hotspot 2.4GHz (AGV_Robot_Net) tren may tinh khach (Ubuntu / NetworkManager)
# Raspberry Pi 3 tren xe se TU DONG ket noi vao voi IP tinh: 192.168.60.10
#
# Cach dung:
#   ./hotspot_on.sh              (tu dong chon card Wi-Fi)
#   ./hotspot_on.sh wlp3s0       (chi dinh ro card Wi-Fi neu may co 2 card)
# ==============================================================================

set -e

CON_NAME="AGV-Hotspot"
SSID="AGV_Robot_Net"
PASS="agv12345678"
HOST_IP="192.168.60.1/24"
PI_IP="192.168.60.10"

if ! command -v nmcli >/dev/null 2>&1; then
  echo "Loi: Khong tim thay nmcli (NetworkManager). Hay bat Hotspot thu cong:"
  echo "  SSID=$SSID | Password=$PASS | Band=2.4GHz | IP=$HOST_IP"
  exit 1
fi

IFACE="$1"
if [ -z "$IFACE" ]; then
  IFACE=$(nmcli -t -f DEVICE,TYPE dev status | awk -F: '$2=="wifi"{print $1; exit}')
fi
if [ -z "$IFACE" ]; then
  echo "Loi: Khong tim thay card Wi-Fi nao tren may tinh!"
  exit 1
fi

echo "=== BAT HOTSPOT XE AGV ==="
echo "  Card Wi-Fi : $IFACE"
echo "  SSID       : $SSID (2.4GHz)"
echo "  Mat khau   : $PASS"
echo "  IP May     : 192.168.60.1"
echo "  IP Xe (Pi) : $PI_IP"

# Tao hoac cap nhat profile AGV-Hotspot (2.4GHz 'bg' tuong thich 100% voi Pi 3)
if nmcli -t -f NAME con show | grep -qx "$CON_NAME"; then
  nmcli con modify "$CON_NAME" \
    connection.interface-name "$IFACE" \
    802-11-wireless.ssid "$SSID" \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    802-11-wireless-security.key-mgmt wpa-psk \
    802-11-wireless-security.psk "$PASS" \
    ipv4.method shared \
    ipv4.addresses "$HOST_IP" \
    ipv6.method ignore \
    connection.autoconnect no
else
  nmcli con add type wifi ifname "$IFACE" con-name "$CON_NAME" autoconnect no ssid "$SSID"
  nmcli con modify "$CON_NAME" \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    802-11-wireless-security.key-mgmt wpa-psk \
    802-11-wireless-security.psk "$PASS" \
    ipv4.method shared \
    ipv4.addresses "$HOST_IP" \
    ipv6.method ignore
fi

nmcli con up "$CON_NAME"
echo ""
echo "Hotspot DA BAT! Dang cho Raspberry Pi ($PI_IP) tu dong ket noi (toi da 45s)..."

for i in $(seq 1 45); do
  if ping -c 1 -W 1 "$PI_IP" >/dev/null 2>&1; then
    echo ""
    echo "============================================================"
    echo " XE AGV DA KET NOI THANH CONG!"
    echo "   Web Control : http://${PI_IP}:8080"
    echo "   Mo RViz 3D  : ./setup_and_run_rviz.sh"
    echo "   Tat Hotspot : ./hotspot_off.sh"
    echo "============================================================"
    exit 0
  fi
  printf "."
  sleep 1
done

echo ""
echo "Hotspot da bat nhung chua thay Pi phan hoi sau 45s."
echo "Hay kiem tra xe da bat nguon chua (cho ~25s sau khi bat cong tac) roi thu: ping $PI_IP"
