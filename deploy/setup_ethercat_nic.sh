#!/usr/bin/env bash
# Safely bind ONLY the dedicated wired EtherCAT NIC (never Wi-Fi / SSH NIC) in /etc/ethercat.conf,
# prevent NetworkManager from bouncing the EtherCAT link on DHCP timeout, start IgH ethercat.service,
# and run read-only slave diagnostics.
#
# Usage:
#   sudo ./deploy/setup_ethercat_nic.sh [IFACE] [--generic]
# Example:
#   sudo ./deploy/setup_ethercat_nic.sh enp8s0

set -euo pipefail

IFACE="${1:-enp8s0}"
FORCE_GENERIC="${2:-}"

if [[ "${EUID}" -ne 0 ]]; then
  echo "[ERROR] Run as root (e.g. sudo $0 ${IFACE})." >&2
  exit 1
fi

# Idempotency: when a native IgH driver (e.g. ec_r8169) is already bound, Linux hides the netdev.
# Temporarily stop ethercat.service to restore the netdev so safety checks and re-binding work cleanly.
if [[ ! -d "/sys/class/net/${IFACE}" ]] && systemctl is-active --quiet ethercat.service; then
  echo "[INFO] '${IFACE}' currently hidden by active ethercat.service; stopping service to re-inspect..."
  systemctl stop ethercat.service
  for _ in $(seq 1 30); do
    [[ -d "/sys/class/net/${IFACE}" ]] && break
    sleep 0.1
  done
fi

if [[ ! -d "/sys/class/net/${IFACE}" ]]; then
  echo "[ERROR] Interface '${IFACE}' does not exist." >&2
  ip -br link
  exit 1
fi

# Hard safety guard: never bind wireless or default-route / SSH interfaces.
if [[ -d "/sys/class/net/${IFACE}/wireless" || -d "/sys/class/net/${IFACE}/phy80211" ]]; then
  echo "[ERROR] Refusing to bind wireless interface '${IFACE}' to EtherCAT." >&2
  exit 1
fi

DEFAULT_DEV="$(ip route show default 2>/dev/null | awk '{for (i=1;i<=NF;i++) if ($i=="dev") {print $(i+1); exit}}')"
if [[ -n "${DEFAULT_DEV}" && "${IFACE}" == "${DEFAULT_DEV}" ]]; then
  echo "[ERROR] Refusing to bind default-route interface '${IFACE}' (likely SSH uplink)." >&2
  exit 1
fi

if ip -4 addr show dev "${IFACE}" | grep -q 'inet '; then
  echo "[ERROR] Interface '${IFACE}' has an IPv4 address assigned; refusing to bind to avoid dropping network." >&2
  ip -4 addr show dev "${IFACE}"
  exit 1
fi

MAC="$(cat "/sys/class/net/${IFACE}/address")"
KVER="$(uname -r)"
NIC_DRIVER="$(basename "$(readlink -f "/sys/class/net/${IFACE}/device/driver" 2>/dev/null || echo unknown)")"

# Prevent NetworkManager from running DHCP or cycling the EtherCAT NIC down/up.
if command -v nmcli >/dev/null 2>&1 && systemctl is-active --quiet NetworkManager; then
  mkdir -p /etc/NetworkManager/conf.d
  cat >/etc/NetworkManager/conf.d/99-ethercat-unmanaged.conf <<EOF
# Managed by rcs_linux/deploy/setup_ethercat_nic.sh
# Keep dedicated EtherCAT wired NIC (${IFACE}) unmanaged so DHCP timeouts never bounce the bus.
[keyfile]
unmanaged-devices=mac:${MAC}
EOF
  nmcli device set "${IFACE}" managed no 2>/dev/null || true
  nmcli device disconnect "${IFACE}" 2>/dev/null || true
  systemctl reload NetworkManager 2>/dev/null || true
fi

DEVICE_MODULE="generic"
UPDOWN="${IFACE}"
if [[ "${FORCE_GENERIC}" != "--generic" && "${NIC_DRIVER}" != "unknown" ]]; then
  if find "/lib/modules/${KVER}/ethercat" -name "ec_${NIC_DRIVER}.ko*" 2>/dev/null | grep -q .; then
    DEVICE_MODULE="${NIC_DRIVER}"
    UPDOWN=""
  fi
fi

echo "[INFO] Kernel=${KVER}, Interface=${IFACE}, MAC=${MAC}, Driver=${NIC_DRIVER} -> DEVICE_MODULES=${DEVICE_MODULE}"
if [[ "${KVER}" != *rt* ]]; then
  echo "[WARN] Running non-RT kernel (${KVER}) with DEVICE_MODULES=${DEVICE_MODULE}."
  echo "[WARN] Suitable for read-only slave inspection; reboot into 6.12.121-rt (ec_${NIC_DRIVER}) before active motor motion."
fi

cat >/etc/ethercat.conf <<EOF
# Auto-configured by rcs_linux/deploy/setup_ethercat_nic.sh
# Bound strictly to dedicated wired EtherCAT NIC ${IFACE} (never Wi-Fi/SSH NIC).
MASTER0_DEVICE="${MAC}"
DEVICE_MODULES="${DEVICE_MODULE}"
UPDOWN_INTERFACES="${UPDOWN}"
EOF

if [[ "${DEVICE_MODULE}" == "generic" ]]; then
  ip link set dev "${IFACE}" up
fi

systemctl restart ethercat.service
for _ in $(seq 1 10); do
  if ethercat master 2>/dev/null | grep -q "Link: UP"; then
    break
  fi
  sleep 0.5
done

echo "=== /dev/EtherCAT0 ==="
ls -l /dev/EtherCAT* || true

echo "=== ethercat master ==="
ethercat master

echo "=== ethercat slaves -v ==="
ethercat slaves -v

echo "=== ethercat cstruct ==="
ethercat cstruct
