#!/bin/sh
# Share the dev box's wlan0 internet with Kutum on the 10.42.0.0/24 link, both ends.
#
# NetworkManager's "Shared to other computers" gives the link an address and DHCP
# but NOT a masquerade rule for this subnet -- Docker's rules were present and the
# Pi's was not, which is why the Pi could resolve DNS (systemd-resolved on the dev
# box answered) while every packet to an external IP was dropped. That split is
# the confusing part: name lookups work, nothing else does.
set -e
LAN=enp59s0u1c2      # the Pi link
WAN=wlan0            # the internet-facing interface
sysctl -qw net.ipv4.ip_forward=1
iptables -t nat -C POSTROUTING -s 10.42.0.0/24 -o "$WAN" -j MASQUERADE 2>/dev/null || \
  iptables -t nat -A POSTROUTING -s 10.42.0.0/24 -o "$WAN" -j MASQUERADE
iptables -C FORWARD -i "$LAN" -o "$WAN" -j ACCEPT 2>/dev/null || \
  iptables -A FORWARD -i "$LAN" -o "$WAN" -j ACCEPT
iptables -C FORWARD -i "$WAN" -o "$LAN" -m state --state RELATED,ESTABLISHED -j ACCEPT 2>/dev/null || \
  iptables -A FORWARD -i "$WAN" -o "$LAN" -m state --state RELATED,ESTABLISHED -j ACCEPT
echo "Pi internet sharing: $LAN -> $WAN (10.42.0.0/24 masqueraded)"

# Kutum's netplan gives eth0 no gateway (the vehicle network has none), so point
# it here for this boot only: a default route and public resolvers, then time.
# Nothing persistent changes on Kutum; a reboot returns it to offline.
PI=${PI:-fh1m@kutum.local}
# iptables needs root; the key to Kutum belongs to whoever ran sudo.
as_user() { if [ -n "${SUDO_USER:-}" ]; then sudo -u "$SUDO_USER" "$@"; else "$@"; fi; }
if as_user ssh -o BatchMode=yes -o ConnectTimeout=5 "$PI" true 2>/dev/null; then
  as_user ssh -o BatchMode=yes "$PI" 'ip route show default | grep -q "via 10.42.0.1" ||
      sudo -n ip route add default via 10.42.0.1 dev eth0 metric 600
    sudo -n resolvectl dns eth0 1.1.1.1 8.8.8.8 && sudo -n resolvectl domain eth0 "~."
    sudo -n timedatectl set-ntp true' &&
  echo "ok   $PI routes through this box until it reboots"
else
  echo "WARNING: $PI not reachable: only this end is set up"
fi
