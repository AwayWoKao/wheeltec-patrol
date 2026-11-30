#!/bin/bash
set -u
if [ "$(id -u)" -ne 0 ]; then echo "需要 root" >&2; exit 1; fi
SRC=$(dirname "$(readlink -f "$0")")

install -m 755 "$SRC/wheeltec-wifi-setup.py" /usr/local/bin/wheeltec-wifi-setup
mkdir -p /etc/wheeltec-wifi /run/wheeltec-wifi /var/lib/wheeltec-wifi
chmod 755 /run/wheeltec-wifi /var/lib/wheeltec-wifi

if [ ! -s /etc/wheeltec-wifi/pin ]; then
  printf '%06d\n' $(( RANDOM % 1000000 )) > /etc/wheeltec-wifi/pin
fi
chmod 600 /etc/wheeltec-wifi/pin
[ -s /etc/wheeltec-wifi/ap.ssid ] || printf 'wheeltec-setup\n' > /etc/wheeltec-wifi/ap.ssid

AP_SSID=$(cat /etc/wheeltec-wifi/ap.ssid)
AP_PSK=""
[ -s /etc/wheeltec-wifi/ap.psk ] && AP_PSK=$(tr -d '\n' < /etc/wheeltec-wifi/ap.psk)

# 连接名与 SSID 同名（单一真相）；顺手清掉旧名字的残留配置
CON_NAME="$AP_SSID"
[ "$CON_NAME" != "wheeltec-setup" ] && nmcli con delete wheeltec-setup >/dev/null 2>&1
nmcli con delete "$CON_NAME" >/dev/null 2>&1
nmcli con add type wifi ifname wlan0 con-name "$CON_NAME" ssid "$AP_SSID" >/dev/null || exit 1
nmcli con mod "$CON_NAME" 802-11-wireless.mode ap >/dev/null
nmcli con mod "$CON_NAME" 802-11-wireless.band bg >/dev/null
nmcli con mod "$CON_NAME" ipv4.method shared >/dev/null
nmcli con mod "$CON_NAME" connection.autoconnect no >/dev/null
if [ "$(printf %s "$AP_PSK" | wc -c)" -ge 8 ]; then
  nmcli con mod "$CON_NAME" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$AP_PSK" >/dev/null
  echo "热点：WPA2"
else
  echo "热点：开放（无密码）"
fi

cat > /etc/systemd/system/wheeltec-wifi-setup.service <<'EOF'
[Unit]
Description=Wheeltec WiFi provisioning hotspot + setup page
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=simple
ExecStart=/usr/local/bin/wheeltec-wifi-setup
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable --now wheeltec-wifi-setup.service >/dev/null 2>&1
systemctl restart wheeltec-wifi-setup.service
sleep 2
echo "=== 服务 $(systemctl is-active wheeltec-wifi-setup.service) ==="
nmcli con show "$CON_NAME" | grep -E "connection.id|802-11-wireless.mode|802-11-wireless.ssid|key-mgmt"
curl -s -o /dev/null -w 'page=%{http_code}\n' http://127.0.0.1/