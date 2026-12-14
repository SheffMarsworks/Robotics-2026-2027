#!/bin/bash
# Bring a CAN interface up. Usage: ./setup_can.sh [interface] [bitrate]
# Defaults: can0 at 1 Mbit/s
IFACE="${1:-can0}"
BITRATE="${2:-1000000}"

sudo ip link set "$IFACE" down 2>/dev/null
sudo ip link set "$IFACE" type can bitrate "$BITRATE" || { echo "Failed to set $IFACE"; exit 1; }
sudo ip link set "$IFACE" up || { echo "Failed to bring $IFACE up"; exit 1; }

echo "$IFACE up at $BITRATE bit/s"
ip -details link show "$IFACE" | grep -o "state [A-Z-]*" | tail -1
