#!/usr/bin/env bash
# Makes the robot a Wi-Fi access point, so a laptop or phone that joins it opens
# the web UI at http://10.42.0.1:8000 without any other network. The hotspot comes
# up at every boot; while it is on, wlan0 is not connected to any other Wi-Fi.
#
#   sudo bash scripts/setup-hotspot.sh [ssid] [password]   default T3-GEM-UGV / t3t3t3t3
#   sudo bash scripts/setup-hotspot.sh off                 back to the saved Wi-Fi networks
#
# WPA2 needs a password of 8 to 63 characters. The access point is on 5 GHz
# channel 44 (UGV_WIFI_BAND=bg UGV_WIFI_CHANNEL=6 for 2.4 GHz): with its antenna
# the robot's RTL8822CS hears nothing on 2.4 GHz, so phones did not see it there.
set -euo pipefail

CON=ugv-hotspot
IFACE=${UGV_WIFI_IFACE:-wlan0}
ADDR=10.42.0.1/24
BAND=${UGV_WIFI_BAND:-a}
CHANNEL=${UGV_WIFI_CHANNEL:-44}

if [[ $EUID -ne 0 ]]; then
    echo "run with sudo" >&2
    exit 1
fi

if [[ ${1:-} == off ]]; then
    if nmcli -t -f NAME con show | grep -qx "$CON"; then
        nmcli con mod "$CON" connection.autoconnect no
        nmcli con down "$CON" 2>/dev/null || true
    fi
    nmcli dev wifi rescan ifname "$IFACE" 2>/dev/null || true
    sleep 3
    nmcli dev connect "$IFACE" || echo "no saved Wi-Fi network in range" >&2
    exit 0
fi

SSID=${1:-T3-GEM-UGV}
PASS=${2:-t3t3t3t3}
if (( ${#PASS} < 8 || ${#PASS} > 63 )); then
    echo "the WPA2 password must be 8 to 63 characters" >&2
    exit 1
fi

# Without a country the radio stays in the world domain ("00"), which beacons
# weakly; as a client it learns the country from the access point, as an access
# point it never does. UGV_WIFI_COUNTRY overrides TR.
COUNTRY=${UGV_WIFI_COUNTRY:-TR}
echo "options cfg80211 ieee80211_regdom=$COUNTRY" > /etc/modprobe.d/cfg80211-regdom.conf
command -v iw >/dev/null && iw reg set "$COUNTRY" || true

# Ubuntu's NetworkManager drives Wi-Fi through iwd, which starts an access point
# on 2.4 GHz channel 6 whatever band and channel the connection asks for. Switch
# to wpa_supplicant (the saved Wi-Fi passwords stay, they live in /etc/netplan).
NM_BACKEND=/etc/NetworkManager/conf.d/iwd.conf
if ! grep -qs '^wifi.backend=wpa_supplicant' "$NM_BACKEND"; then
    printf '%s\n' '# Shadows /usr/lib/NetworkManager/conf.d/iwd.conf (scripts/setup-hotspot.sh):' \
        '# iwd ignores the band and channel of an access point.' \
        '[device]' 'wifi.backend=wpa_supplicant' > "$NM_BACKEND"
    systemctl stop iwd 2>/dev/null || true
    systemctl restart NetworkManager
    nm-online -q -t 30 || true
fi

nmcli con delete "$CON" >/dev/null 2>&1 || true
# Non-DFS 5 GHz channel (the radio cannot do radar detection as an access point).
# pmf off: some clients do not join an rtw88 access point with protected
# management frames. ipv4 shared: NM runs dnsmasq for DHCP on 10.42.0.0/24.
nmcli con add type wifi ifname "$IFACE" con-name "$CON" ssid "$SSID" \
    802-11-wireless.mode ap 802-11-wireless.band "$BAND" 802-11-wireless.channel "$CHANNEL" \
    802-11-wireless.powersave 2 \
    wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn \
    wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.pmf 1 \
    wifi-sec.psk "$PASS" \
    ipv4.method shared ipv4.addresses "$ADDR" ipv6.method disabled \
    connection.autoconnect yes connection.autoconnect-priority 100 >/dev/null
nmcli con up "$CON" >/dev/null

echo "hotspot $SSID is on; join it and open http://${ADDR%/*}:8000"
