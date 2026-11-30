#!/bin/bash
# 把一个 WiFi 记成"备用网络"：已有同名 SSID 的配置就更新它，没有才新建，
# 避免两个配置抢同一个 SSID（2026-11-24 踩过）。
# 用法： sudo bash ~/ros2_ws/tools/set_second_wifi.sh "热点名" "热点密码" [优先级，默认50]
set -u
if [ "$#" -lt 2 ]; then
  echo "用法: sudo bash $0 <SSID> <密码> [优先级]" >&2; exit 1
fi
SSID="$1"; PASS="$2"; PRIO=50
if [ "$#" -ge 3 ]; then PRIO="$3"; fi

TARGET=""
while IFS= read -r c; do
  s=$(nmcli -g 802-11-wireless.ssid con show "$c" 2>/dev/null) || continue
  if [ "$s" = "$SSID" ]; then TARGET="$c"; break; fi
done <<LIST
$(nmcli -t -f NAME con show | sed 's/\\:/:/g')
LIST

if [ -n "$TARGET" ]; then
  echo "找到已有配置：$TARGET —— 更新密码与优先级"
  nmcli con mod "$TARGET" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" || exit 1
else
  TARGET=wheeltec-hotspot
  echo "新建配置：$TARGET"
  nmcli con add type wifi ifname wlan0 con-name "$TARGET" ssid "$SSID" >/dev/null || exit 1
  nmcli con mod "$TARGET" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" || exit 1
fi
nmcli con mod "$TARGET" connection.autoconnect yes >/dev/null
nmcli con mod "$TARGET" connection.autoconnect-priority "$PRIO" >/dev/null
nmcli con mod "$TARGET" connection.autoconnect-retries 3 >/dev/null
nmcli con mod "$TARGET" ipv4.method auto >/dev/null

echo "=== 结果 ==="
nmcli con show "$TARGET" | grep -E "connection.id|connection.autoconnect:|autoconnect-priority|autoconnect-retries|802-11-wireless.ssid|key-mgmt"
echo "=== 所有 WiFi（数字越大越优先） ==="
nmcli -t -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY con show | grep 802-11-wireless
