#!/bin/bash
# ──────────────────────────────────────────────────────────────────────
# AMR — one-time hardware interface setup on the Raspberry Pi 5.
#
#   sudo bash scripts/setup_pi_hardware.sh                       # 16 MHz MCP2515, 1 Mbit/s, INT on GPIO25
#   sudo bash scripts/setup_pi_hardware.sh --oscillator 8000000 --bitrate 500000
#   sudo bash scripts/setup_pi_hardware.sh --usb                 # USB CAN adapter (gs_usb): no overlay
#
# What it does (safe to run again):
#   1. /boot/firmware/config.txt: SPI + the MCP2515 overlay (can0), I2C, full USB current
#   2. can0.service: brings can0 up at boot with an explicit bit timing
#   3. can-watchdog.service: restarts can0 if its transmit path stalls, and finds an
#      MCP2515 that was not answering at boot (scripts/can-watchdog)
#   4. lidars: /dev/lidar_front and /dev/lidar_rear by each lidar's own serial
#      number, in any USB port (udev + lidar-id); ModemManager off
#   5. ROS shared memory: RemoveIPC=no and lingering for the robot user, so an SSH
#      logout cannot cut the running stack off from new ROS tools and subscriptions
#   6. reminds you to reboot
#
# Name the lidars once, after the reboot:
#   sudo bash scripts/setup_pi_hardware.sh --lidar SERIAL front
#   sudo bash scripts/setup_pi_hardware.sh --lidar SERIAL rear
#   lidar-id --show                     # which serial is in which port, and its name
#
# Why an explicit bit timing: the hoverboard board has no crystal (internal RC oscillator,
# up to ~2 % off). The kernel's default timing uses a synchronisation jump width of 1 time
# quantum, which tolerates only about half of that. The timing below matches the one the
# body controller (Blackpill) computes for the same crystal and bitrate.
#
# Wiring and the full pinout: docs/wiring.md in the Electrical_Development repository.
# ──────────────────────────────────────────────────────────────────────
set -euo pipefail

OSCILLATOR=16000000
BITRATE=1000000
INTERRUPT=25
USB=false
LIDAR_SERIAL=""
LIDAR_ROLE=""
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LIDAR_CONF=/etc/amr/lidars.conf
ARGS="$*"     # for the sudo hint: the loop below shifts them away

need() {   # need N OPTION ARGS...: the option takes N values (set -u would stop on a missing one)
    if [ $(($# - 2)) -lt "$1" ]; then echo "$2 needs $1 value(s) (see --help)"; exit 1; fi
}
number() {   # the arithmetic below needs plain positive integers
    if ! [[ "$2" =~ ^[1-9][0-9]*$ ]]; then echo "$1 needs a positive whole number, not '$2'"; exit 1; fi
}

while [ $# -gt 0 ]; do
    case "$1" in
        --oscillator) need 1 "$@"; number "$1" "$2"; OSCILLATOR="$2"; shift 2 ;;
        --bitrate)    need 1 "$@"; number "$1" "$2"; BITRATE="$2"; shift 2 ;;
        --interrupt)  need 1 "$@"; number "$1" "$2"; INTERRUPT="$2"; shift 2 ;;
        --usb)        USB=true; shift ;;
        --lidar)      need 2 "$@"; LIDAR_SERIAL="${2^^}"; LIDAR_ROLE="$3"; shift 3 ;;
        -h|--help)    sed -n '2,31p' "$0"; exit 0 ;;
        *) echo "Unknown option: $1 (see --help)"; exit 1 ;;
    esac
done

if [ "$(id -u)" -ne 0 ]; then
    echo "Run with sudo: sudo bash $0 ${ARGS}"
    exit 1
fi

# ── Name one lidar and stop ───────────────────────────────────────────
if [ -n "$LIDAR_SERIAL" ]; then
    if ! [[ "$LIDAR_SERIAL" =~ ^[0-9A-F]{32}$ ]] || ! [[ "$LIDAR_ROLE" =~ ^[a-z0-9_]+$ ]]; then
        echo "Usage: --lidar SERIAL ROLE   (32 hex digits from 'lidar-id --show'; role like front or rear)"
        exit 1
    fi
    mkdir -p "$(dirname "$LIDAR_CONF")"
    touch "$LIDAR_CONF"
    # One line per serial and per role.
    sed -i -E "/^${LIDAR_SERIAL}[[:space:]]/d; /^[0-9A-F]{32}[[:space:]]+${LIDAR_ROLE}([[:space:]]|$)/d" "$LIDAR_CONF"
    sed -i '$a\' "$LIDAR_CONF"    # end a hand-edited last line, or the next one is glued to it
    echo "${LIDAR_SERIAL} ${LIDAR_ROLE}" >> "$LIDAR_CONF"
    udevadm control --reload
    udevadm trigger --action=add --subsystem-match=tty --sysname-match='ttyUSB*'
    udevadm settle
    echo "  ✓ ${LIDAR_SERIAL} is named ${LIDAR_ROLE} in ${LIDAR_CONF}"
    if [ ! -e "/dev/lidar_${LIDAR_ROLE}" ]; then
        echo "  ! /dev/lidar_${LIDAR_ROLE} is not there: plug the lidar in. If it is plugged in, stop the stack"
        echo "    (the driver keeps the port busy) and run this again."
    fi
    ls -l /dev/lidar_* 2>/dev/null || true
    exit 0
fi

# ── Bit timing (same layouts as Blackpill_CAN_Software/lib/MCP2515) ───
# The MCP2515's time quantum is 2 * BRP / Fosc (the kernel driver's clock is Fosc / 2).
if $USB; then
    # The adapter's clock is not known here: let the kernel compute the timing, widen the SJW.
    TIMING="bitrate ${BITRATE} sample-point 0.75 sjw 2"
    SUMMARY="${BITRATE} bit/s, kernel timing, SJW 2"
else
    CLOCK=$((OSCILLATOR / 2))
    RATIO=0
    if [ $((CLOCK % BITRATE)) -eq 0 ]; then
        RATIO=$((CLOCK / BITRATE))    # time quanta per bit x prescaler
    fi
    if   [ "$RATIO" -ge 16 ] && [ $((RATIO % 16)) -eq 0 ]; then NTQ=16; PROP=4; PS1=6; PS2=5; SJW=4    # sample point 68.75 %
    elif [ "$RATIO" -ge 10 ] && [ $((RATIO % 10)) -eq 0 ]; then NTQ=10; PROP=2; PS1=4; PS2=3; SJW=2    # 70 %
    elif [ "$RATIO" -ge 8 ]  && [ $((RATIO % 8))  -eq 0 ]; then NTQ=8;  PROP=1; PS1=3; PS2=3; SJW=2    # 62.5 %
    else
        echo "✗ ${BITRATE} bit/s is not reachable with a ${OSCILLATOR} Hz crystal"
        echo "  (an 8 MHz crystal reaches at most 500 kbit/s)."
        exit 1
    fi
    TQ_NS=$((1000000000 / (BITRATE * NTQ)))
    TIMING="tq ${TQ_NS} prop-seg ${PROP} phase-seg1 ${PS1} phase-seg2 ${PS2} sjw ${SJW}"
    SUMMARY="${BITRATE} bit/s, ${NTQ} time quanta of ${TQ_NS} ns, SJW ${SJW}"
fi

echo "═══════════════════════════════════════════════════════════════"
echo "  AMR — Raspberry Pi hardware interfaces"
echo "  CAN: ${SUMMARY}"
if $USB; then
    echo "  Adapter: USB (gs_usb)"
else
    echo "  Adapter: MCP2515 on SPI0 CE0, ${OSCILLATOR} Hz crystal, INT on GPIO${INTERRUPT}"
fi
echo "═══════════════════════════════════════════════════════════════"

# ── 1. Boot configuration ─────────────────────────────────────────────
CONFIG=/boot/firmware/config.txt
[ -f "$CONFIG" ] || CONFIG=/boot/config.txt
if [ ! -f "$CONFIG" ]; then
    echo "✗ No config.txt found (is this a Raspberry Pi?)"
    exit 1
fi
BEGIN="# >>> AMR hardware (setup_pi_hardware.sh) >>>"
END="# <<< AMR hardware <<<"
cp -n "$CONFIG" "${CONFIG}.amr-backup" 2>/dev/null || true
# Drop the block written by an earlier run, then write the current one.
sed -i "/^${BEGIN}$/,/^${END}$/d" "$CONFIG"
# A last line without a newline would swallow the BEGIN marker (and the next run would not find it).
sed -i '$a\' "$CONFIG"
{
    echo "$BEGIN"
    echo "[all]"    # the file may end inside a section for another board, such as [cm4]
    echo "dtparam=i2c_arm=on"
    # Yellow LED of the RJ45 jack (GPIO17, header pin 11, through 330 ohm); can-watchdog blinks it.
    echo "dtoverlay=gpio-led,gpio=17,label=can_yellow,trigger=none"
    # Powered through the GPIO header the Pi 5 cannot negotiate USB-PD and limits its USB ports
    # to 600 mA in total: not enough for two lidar motors.
    echo "usb_max_current_enable=1"
    if ! $USB; then
        echo "dtparam=spi=on"
        echo "dtoverlay=mcp2515-can0,oscillator=${OSCILLATOR},interrupt=${INTERRUPT}"
    fi
    echo "$END"
} >> "$CONFIG"
echo "  ✓ ${CONFIG} updated (original kept as ${CONFIG}.amr-backup)"

# ── 2. can0 at boot ───────────────────────────────────────────────────
cat > /etc/systemd/system/can0.service <<EOF
[Unit]
Description=AMR CAN bus (can0, ${BITRATE} bit/s)
BindsTo=sys-subsystem-net-devices-can0.device
After=sys-subsystem-net-devices-can0.device

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStartPre=-/sbin/ip link set can0 down
ExecStart=/sbin/ip link set can0 up type can ${TIMING} restart-ms 100
ExecStop=/sbin/ip link set can0 down

[Install]
WantedBy=sys-subsystem-net-devices-can0.device
EOF
# An older setup from docs/hardware.md would fight over the interface.
rm -f /etc/systemd/network/80-can0.network
systemctl daemon-reload
systemctl enable can0.service > /dev/null
echo "  ✓ can0.service installed and enabled"

if ip link show can0 > /dev/null 2>&1; then
    systemctl restart can0.service && echo "  ✓ can0 is up" || echo "  ! can0 did not come up: journalctl -u can0"
fi

# ── 3. CAN self-recovery ─────────────────────────────────────────────
install -D -m 0755 "${SCRIPT_DIR}/can-watchdog" /usr/local/lib/amr/can-watchdog
ln -sf /usr/local/lib/amr/can-watchdog /usr/local/bin/can-watchdog
cat > /etc/systemd/system/can-watchdog.service <<'EOF'
[Unit]
Description=AMR CAN self-recovery (restarts a stalled can0, finds a late MCP2515)
After=can0.service

[Service]
ExecStart=/usr/local/lib/amr/can-watchdog --interface can0
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable can-watchdog.service > /dev/null
systemctl restart can-watchdog.service
echo "  ✓ can-watchdog installed and running (journalctl -u can-watchdog)"

# ── 4. Lidars by their own serial number ─────────────────────────────
install -D -m 0755 "${SCRIPT_DIR}/lidar-id" /usr/local/lib/amr/lidar-id
ln -sf /usr/local/lib/amr/lidar-id /usr/local/bin/lidar-id
install -m 0644 "${SCRIPT_DIR}/99-amr-lidar.rules" /etc/udev/rules.d/99-amr-lidar.rules
mkdir -p "$(dirname "$LIDAR_CONF")"
if [ ! -f "$LIDAR_CONF" ]; then
    cat > "$LIDAR_CONF" <<'EOF'
# RPLidar serial number -> name, for /dev/lidar_<name> (see scripts/99-amr-lidar.rules).
# Add a line with:  sudo bash scripts/setup_pi_hardware.sh --lidar SERIAL front
EOF
fi
# The robot has no modem, and ModemManager probing a lidar port can wedge it.
if systemctl list-unit-files ModemManager.service > /dev/null 2>&1; then
    systemctl disable --now ModemManager.service > /dev/null 2>&1 || true
    systemctl mask ModemManager.service > /dev/null 2>&1 || true
fi
udevadm control --reload
echo "  ✓ lidar naming installed (/dev/lidar_<name>, names in ${LIDAR_CONF}); ModemManager off"

# ── 5. ROS shared memory ─────────────────────────────────────────────
# Fast DDS passes data between ROS processes on the same machine through /dev/shm. systemd-logind
# deletes a user's /dev/shm files when that user's last login session ends (RemoveIPC=yes). The
# stack runs as the robot user from amr-launcher.service, so every SSH logout of that user removed
# its files: processes already connected kept working, but ros2 CLI tools, a restarted node or a new
# rosbridge subscription found nobody. Lingering keeps the user's session alive; RemoveIPC=no
# covers users that do not linger.
ROBOT_USER="${SUDO_USER:-$(logname 2>/dev/null || echo "")}"
mkdir -p /etc/systemd/logind.conf.d
cat > /etc/systemd/logind.conf.d/90-amr-keep-ipc.conf <<'EOF'
[Login]
# ROS 2 (Fast DDS) talks between processes through /dev/shm. With RemoveIPC=yes, logind deletes
# those files whenever the robot user's last login session ends (an SSH logout), and nothing new
# can reach the running stack any more. Written by setup_pi_hardware.sh.
RemoveIPC=no
EOF
if [ -n "$ROBOT_USER" ] && [ "$ROBOT_USER" != "root" ]; then
    loginctl enable-linger "$ROBOT_USER"
fi
systemctl restart systemd-logind
echo "  ✓ ROS shared memory kept across logouts (RemoveIPC=no${ROBOT_USER:+, ${ROBOT_USER} lingers})"

echo ""
echo "  Reboot to load the overlay:  sudo reboot"
echo "  Then check:"
echo "    ip -details link show can0      # state ERROR-ACTIVE, the timing above"
echo "    candump can0                    # 0x011 from the body controller, 0x181/0x281/0x381 from the drive,"
echo "                                    # 0x2A0-0x2A3 from the IMU"
echo "    can-watchdog --status           # can0 state, queue and counters"
echo "    lidar-id --show                 # each lidar's serial; name them with --lidar SERIAL front|rear"
echo "═══════════════════════════════════════════════════════════════"
