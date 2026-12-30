#!/usr/bin/env bash
# Turn a Raspberry Pi into the RTK base station. Safe to run again after a git pull.
#   sudo ./install.sh
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
[ "$(id -u)" = 0 ] || { echo "Run it with sudo: sudo ./install.sh" >&2; exit 1; }
repo=$(cd .. && pwd)
owner=$(stat -c %U "$repo")

echo "== Packages"
apt-get update -q
apt-get install -qy build-essential git python3-serial

echo "== str2str (from the repo's own RTKLIB)"
src="$repo/rtklib/app/consapp/str2str/gcc"
if [ ! -f "$src/makefile" ]; then
    # .gitmodules uses an SSH address; the Pi has no GitHub key, so use HTTPS.
    sudo -u "$owner" git -C "$repo" -c 'url.https://github.com/.insteadOf=git@github.com:' \
        submodule update --init rtklib
fi
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
cp -R "$repo/rtklib/src" "$build/"
mkdir -p "$build/app/consapp"
cp -R "$repo/rtklib/app/consapp/str2str" "$build/app/consapp/"
make -s -C "$build/app/consapp/str2str/gcc" -j"$(nproc)" CFLAGS="-O2 -w -I../../../../src -DENAGLO -DENAGAL -DENACMP -DTRACE -DNFREQ=5 -DNEXOBS=3 -DSVR_REUSEADDR" str2str
install -m 755 "$build/app/consapp/str2str/gcc/str2str" /usr/local/bin/str2str

echo "== Files"
getent passwd caster >/dev/null || useradd --system --no-create-home --shell /usr/sbin/nologin caster
install -d /opt/drone-show /etc/drone-show /etc/systemd/journald.conf.d /etc/NetworkManager/conf.d
install -m 755 configure_base.py run-caster.sh /opt/drone-show/
install -m 644 files/ntrip-caster.service /etc/systemd/system/
install -m 644 files/99-gnssbase.rules /etc/udev/rules.d/
install -m 644 files/99-persistent.conf /etc/systemd/journald.conf.d/
install -m 644 files/99-wifi-powersave-off.conf /etc/NetworkManager/conf.d/

if [ ! -f /etc/drone-show/caster.env ]; then
    install -m 600 caster.env.example /etc/drone-show/caster.env
    if [ -t 0 ]; then
        read -rsp "Caster password (the one the drones use): " pw; echo
        [[ $pw =~ ^[A-Za-z0-9._-]+$ ]] || { rm /etc/drone-show/caster.env
            echo "Use only letters, digits, '.', '_' and '-'. Run install.sh again." >&2; exit 1; }
        sed -i "s/^CASTER_PASSWORD=.*/CASTER_PASSWORD=$pw/" /etc/drone-show/caster.env
    else
        echo "Set CASTER_PASSWORD in /etc/drone-show/caster.env, then: sudo systemctl restart ntrip-caster"
    fi
fi

echo "== Services"
mkdir -p /var/log/journal
systemctl restart systemd-journald
journalctl --flush
udevadm control --reload
udevadm trigger --subsystem-match=tty --action=add
systemctl daemon-reload
systemctl enable ntrip-caster
if [ -e /dev/gnssbase ]; then
    systemctl restart ntrip-caster
    echo "Done. Watch it with: journalctl -fu ntrip-caster"
else
    echo "Done. The caster starts by itself when the GPS receiver is plugged in."
fi
echo "Wi-Fi power saving is off from the next reboot."
