# RTK base station

A Raspberry Pi with a u-blox NEO-M8P-2 on USB. The receiver works out where it
is, then sends RTCM corrections, and the Pi serves them to the drones over Wi-Fi
as an NTRIP caster (`str2str` from this repo's RTKLIB).

```
antenna -> NEO-M8P-2 --USB--> Raspberry Pi (str2str) --Wi-Fi--> drones
                              port 2101, mount point BASE1
```

## Set up a Pi

1. Write Raspberry Pi OS Lite to a card with Raspberry Pi Imager. Set the
   hostname, user, Wi-Fi and SSH there.
2. On the Pi:

   ```
   sudo apt install -y git
   git clone https://github.com/benlamonica/drone-show.git
   cd drone-show/base-station
   sudo ./install.sh
   ```

   It asks for the caster password, which must match the one in the drones'
   firmware config.
3. Reboot, then plug in the receiver. The caster starts by itself.
4. Give the Pi the old one's address in the router (a DHCP reservation), or
   change the caster address in the drones' config.

To update later: `git pull`, then `sudo ./install.sh` again. Your settings in
`/etc/drone-show` are kept.

## Check it

```
journalctl -fu ntrip-caster          # one line a minute; bps should not be 0
systemctl status ntrip-caster
```

The status tool shares the receiver's port with the caster, so stop that first:

```
sudo systemctl stop ntrip-caster
/opt/drone-show/configure_base.py status      # survey progress and accuracy
sudo systemctl start ntrip-caster
```

Drones get no usable corrections until the survey has finished, at least
10 minutes after the receiver powers up.

## Base position

By default the base surveys itself in to about 1.5 m each time the receiver
powers up, so all drone positions can shift by metres between sessions. (A
caster restart or USB dropout doesn't restart the survey while the receiver
keeps its power.) The drones still agree with each other.

If the antenna goes back to **exactly the same spot** every time, save its
position once and there's no more wait or shift. Let it survey for a long time
first, for example with `SURVEY_SECONDS=43200` and `SURVEY_ACCURACY_M=0.5` in
`/etc/drone-show/caster.env`, then:

```
sudo systemctl stop ntrip-caster
sudo /opt/drone-show/configure_base.py save-position
sudo systemctl start ntrip-caster
```

**Delete `/etc/drone-show/base-position` before using the base anywhere else.**
A wrong saved position shifts or breaks every drone's fix.

## What goes where

| Here | On the Pi | |
|---|---|---|
| `configure_base.py` | `/opt/drone-show/` | survey-in or saved position; RTCM 1005, 1077, 1087, 1230 on, NMEA off |
| `run-caster.sh` | `/opt/drone-show/` | starts `str2str` |
| `caster.env.example` | `/etc/drone-show/caster.env` | login, port, survey settings |
| `files/ntrip-caster.service` | `/etc/systemd/system/` | stops when the receiver drops off USB, restarts when it's back |
| `files/99-gnssbase.rules` | `/etc/udev/rules.d/` | names the receiver `/dev/gnssbase` |
| `files/99-persistent.conf` | `/etc/systemd/journald.conf.d/` | logs survive reboots, 100 MB at most |
| `files/99-wifi-powersave-off.conf` | `/etc/NetworkManager/conf.d/` | Wi-Fi power saving off |

This repo is public. Keep the password and the saved position out of it: the
position is where you live. Anyone with a login on the Pi can see the caster
password in the process list, because `str2str` only takes it on the command
line.

## Tests

`test_base_station.py` runs the scripts against a pretend receiver:

```
python3 -m pip install pyserial
STR2STR=/usr/local/bin/str2str python3 -m unittest -v
```

The commands are for the NEO-M8P. An F9P or F10N base needs different ones.
