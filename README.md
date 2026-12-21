# harmony-ng-linux

Run [harmony-ng](https://github.com/iranl/harmony-ng) on a Linux system with systemd instead of a
Logitech Harmony Hub: a Raspberry Pi with Raspberry Pi OS (64-bit) or Debian, or any Linux host whose
kernel drives an IR LED and receiver. Activities, devices, IR, Bluetooth (remotes and Bluetooth HID
output), plugins, MQTT, Home Assistant and the web UI are harmony-ng's own. Harmony RF remotes
(Harmony Elite, Companion) work through an nRF52840 USB dongle in place of the Hub's CC2544 radio
([RF remotes](#rf-remotes)).

**Work in progress.** Builds and tests run on arm64 and x86_64, in containers, with the kernel's
`rc-loopback` IR device and BlueZ's virtual Bluetooth controllers. The first hardware tests are on a
Raspberry Pi 3A+.

## How it fits with harmony-ng

The firmware is harmony-ng's: it is pinned as a submodule in `core/`, and built with core's
`compile_all.sh host` target. This project brings only what differs from a Hub:

| | Here | Hub (core) |
|---|---|---|
| IR | `src/ir_lirc.c`: the kernel's LIRC devices (`/dev/lirc*`) | `ir_i2s.c`: `/dev/i2s` |
| Platform | `src/platform_linux.h` (core's `platform.h` hooks) | `platform.h`: the Hub's answers |
| Install | `install/`: systemd units, `install.sh` | the Hub's init and OTA |

Core keeps no Linux-specific code; changes core needs go there as pull requests.

## What the operating system does instead

| | Hub | Linux |
|---|---|---|
| Wi-Fi, Ethernet, network settings | web UI (`network_manager.sh`, `wpa_cli`) | the OS (Raspberry Pi Imager, NetworkManager); the routes answer 501 |
| Hostname | set from the hub name | unchanged |
| Clock | SNTP in hub_daemon | the OS (systemd-timesyncd) |
| Updates | OTA (`update.sh`) | a new release of this project, then `install.sh` again; the update routes answer 501 |
| Factory reset, USB storage, kernel packages | Hub scripts | 501 |
| Reboot | `safe_reboot.sh` | `systemctl reboot` |
| hub_id | mfg partition (else the ath0 MAC) | the Wi-Fi adapter's MAC (else the default route's adapter) |
| IR | `/dev/i2s` | the kernel's LIRC devices (`/dev/lirc*`) |
| Bluetooth | CSR8811 over BCSP | the board's controller as `hci0`, over the HCI user channel |
| RF remotes | CC2544 on SPI (`/dev/rfspi`) | an nRF52840 USB dongle (`/dev/harmony-rf`), [RF remotes](#rf-remotes) |
| Plugins | all | `linux-<arch>` builds (harmony-ng-plugins' `PLATFORM=linux-arm64` ..., not published in its `repository.json` yet; install the archive by hand) and `"platform": "any"` ones. `ps5-wake`'s cold wake needs the Hub's CSR8811 and is skipped |

`GET /api/system-info` reports `"platform": "linux"`. The reporting routes (`/api/network-status`,
`/api/update-status`, `GET /api/usb-storage`) still answer.

## Build

On the board, or on any machine with a compiler for the board (64-bit Raspberry Pi OS: aarch64):

```sh
git clone --recurse-submodules https://github.com/dwglazer/harmony-ng-linux.git
cd harmony-ng-linux
./build.sh                                # host gcc
CC=aarch64-linux-gnu-gcc ./build.sh       # cross compiler
tests/run.sh                              # unit tests (ASan, UBSan)
```

The output is in `build/output`: `hub_daemon`, `hub_fetch`, `hub_btstack` and `lib/libbearssl.so.0`.
A Pi 3A+ has 512 MB of RAM: building on another machine is quicker. CI builds arm64 and x86_64
packages on every push.

The web UI is harmony-ng's, the same for every platform: take `harmony-webui-<version>.tar.gz` from
the [harmony-ng release](https://github.com/iranl/harmony-ng/releases) that matches `core/`.

## Install

From a release package (or a checkout after `./build.sh`), on the board:

```sh
sudo sh install/install.sh --www harmony-webui-<version>.tar.gz
```

It installs the programs into `/data/harmony/bin` (the Hub's layout, which every path in hub_daemon
uses), the web UI into `/cache/www`, and two services (and `hub_rf.service` for RF remotes, see
[RF remotes](#rf-remotes)):

- `hub_daemon.service`: the web UI and the API on port 8089 (`http://<hostname>.local:8089/`)
- `hub_btstack.service`: Bluetooth. It stops and disables BlueZ's `bluetooth.service`: hub_btstack
  uses the controller (`hci0`) itself. The web UI's Bluetooth switch still works (the service waits
  while Bluetooth is off). `install.sh --uninstall` removes both; then `systemctl enable --now bluetooth`
  gives the controller back to BlueZ. Without BlueZ nothing else prepares the controller, so before
  hub_btstack starts the service clears Bluetooth's rfkill soft block, and on a Raspberry Pi it writes
  the Pi's own Bluetooth address once to `/data/harmony/bt_bd_addr.conf` (the controller otherwise
  starts with a placeholder address every such Pi shares). Edit that file to use another address.

It also installs `wget` when missing (plugin downloads use it). Settings stay in `/data/harmony` across
installs and an uninstall. Logs: `journalctl -u hub_daemon -u hub_btstack`, and `/tmp/hub-btstack.log`.

## RF remotes

Harmony RF remotes need a 2.4 GHz radio that talks like the Hub's CC2544. The
[harmony-ng-rf-dongle](https://github.com/Harmony-NG/harmony-ng-rf-dongle) firmware turns an nRF52840
USB dongle (Nordic PCA10059 or a compatible one) into one; its README explains how to flash it.

- `install.sh` installs `hub_rf` (when the build has it: a core with harmony-ng#953), the udev rule
  `/etc/udev/rules.d/70-harmony-rf.rules` and `hub_rf.service`. The rule names the dongle
  `/dev/harmony-rf` and starts `hub_rf` when it is plugged in; unplugging stops it.
- `hub_rf` uses the dongle through `RF_SPI_DEV=/dev/harmony-rf`. There is no Pair button
  (`RF_PAIR_BUTTON_DEV=none`): pair from the web UI, or with
  `curl -X POST 'http://127.0.0.1:8092/api/rf/pair?slot=1'`, then start pairing on the remote. A board
  with a button sets its input device in a drop-in (`systemctl edit hub_rf`).
- A remote must run a harmony-ng `remote_ui` that takes frames with sub-ID `0x13` (harmony-ng#953):
  with an older one it pairs and sends, but receives nothing from the dongle. Update it first, over
  USB or from a Harmony Hub.

Tested with a Harmony Elite on an aarch64 Linux box: pairing, buttons, activity and config sync, and
remote updates over RF. Logs: `journalctl -u hub_rf`.

## Raspberry Pi wiring

IR uses the kernel's own drivers. In `/boot/firmware/config.txt`, then reboot:

```
dtoverlay=pwm-ir-tx,gpio_pin=18   # IR LED driver (e.g. a transistor module) on GPIO18
dtoverlay=gpio-ir,gpio_pin=17     # 38 kHz IR receiver on GPIO17
dtparam=audio=off                 # GPIO18's PWM is shared with the analog audio output
```

The transmitter and the receiver are found by what they can do. With more than one, name them:
`HARMONY_LIRC_TX=/dev/lirc0,/dev/lirc2` (in IR port order) and `HARMONY_LIRC_RX=/dev/lirc1` in
`hub_daemon.service` (`Environment=`).

A Pi 3, 3A+, 4 or 5 has Bluetooth on board. On a Pi 3 or 3A+ Wi-Fi and Bluetooth share one antenna:
use 5 GHz Wi-Fi where you can.

## Updating core

`core/` follows harmony-ng. To move to a newer core:

```sh
git -C core fetch && git -C core checkout <tag or commit>
./build.sh && tests/run.sh
git commit -am "core: <tag>"
```

## License

MIT, as harmony-ng. Logitech, Harmony, and related marks are trademarks or registered trademarks of
Logitech Europe S.A. This project is not affiliated with, sponsored by, or endorsed by Logitech.
