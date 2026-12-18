#!/bin/bash
# Tat Hotspot AGV-Hotspot va tra Wi-Fi may tinh ve mang binh thuong
set -e

CON_NAME="AGV-Hotspot"
if nmcli -t -f NAME con show --active | grep -qx "$CON_NAME"; then
  nmcli con down "$CON_NAME"
  echo "Da tat Hotspot $CON_NAME. Wi-Fi se tu dong ket noi lai mang thuong."
else
  echo "Hotspot $CON_NAME hien khong bat."
fi
