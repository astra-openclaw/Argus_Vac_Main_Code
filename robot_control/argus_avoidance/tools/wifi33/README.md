# Argus Wi-Fi V3.3

For Justin's staged installation, use `bash ~/argus/manual33/tools/setup-manual33` from Ethernet SSH with motor power off and ESP32 removed from the Mega. It checks the stopped Mega, asks for the PC network locally, prints the Pi's Wi-Fi address, disables the legacy bridge and activates Direct. Keep the address for SSH. Reserve it on the router if needed.

Open https://10.42.0.1:8833/ on Argus-Direct. Every device on this hotspot can control Argus. Keep the Wi-Fi password private. No separate pairing key is required. The manual joystick requires live video and defaults to 35%. Test release, Stop, loss of Wi-Fi and correct wheel directions on raised wheels before floor use. There is no automatic obstacle guard. On a rejected switch, close Settings to use Stop. Development mode stops the controller and leaves SSH available. The camera service stays local.

For recovery over Ethernet, stop the manual service with `sudo systemctl stop argus-manual33` and disable automatic AP startup with `sudo systemctl disable argus-network-direct`. Do not restart the legacy bridge without restoring its prior hardware configuration. Original preview and checkout remain separate.

## Low-level installer

Install from this directory on the Pi, with the manual service already installed. Obtain the UUID of the saved trusted development Wi-Fi connection and supply the manual service's Linux User. The installer reads the saved Argus-Local password directly from NetworkManager and stores it with root-only permissions. It does not take a password on the command line.

```bash
nmcli -f NAME,UUID,TYPE connection show
sudo bash install-wifi <trusted-client-UUID> <manual-service-user>
sudo /usr/local/sbin/argus-network direct
```

The last command queues a transition and can disconnect Wi-Fi SSH. Use the existing Ethernet SSH path or have local console recovery available. Confirm the robot is stopped before activation. The direct service is enabled at boot, stops the temporary Wi-Fi test, takes over the Wi-Fi adapter from NetworkManager, starts the AP and DHCP server, and starts the manual service only after the AP reports enabled.

Connect to Argus-Direct with the existing password. The access point is on channel 6, with Pi address 10.42.0.1 and DHCP leasing 10.42.0.20–90 without gateway or DNS options. Ethernet configuration is untouched.

## Development and recovery

After controller stop is confirmed, the manual service can request the exact privileged command:

```bash
sudo -n /usr/local/sbin/argus-network development
```

The independent system timer restores Direct after 120 seconds unless confirmation is received. Connect over the trusted network, SSH to the Pi, and run:

```bash
sudo /usr/local/sbin/argus-network confirm
```

From an administrator SSH session or local console, return to Direct at any time:

```bash
sudo /usr/local/sbin/argus-network direct
```

The command queues a transition. After reboot the default is Direct. The manual service is disabled as an independent boot service and is started by the Direct transition. If Direct fails, manual remains stopped. Prior installed configuration is backed up in the root-only directory reported by the installer.

## On-Pi verification

```bash
sudo systemctl status argus-network-direct.service argus-network-hostapd.service argus-network-dnsmasq.service argus-manual33.service --no-pager
wifi=$(sudo cat /etc/argus-network/wifi-device); ip -4 addr show dev "$wifi"; ip -4 route show dev "$wifi"
```

The Direct oneshot unit can show inactive (dead) after successful completion. Confirm hostapd, DHCP and the manual service are active, that the address is 10.42.0.1/24 and the route is 10.42.0.0/24 dev <Wi-Fi interface> scope link src 10.42.0.1. Try a stationary development transition without confirmation and verify Direct reappears after the timer expires. Then test a confirmed transition, explicit return and a reboot. If any service fails, capture the failed unit status and error lines while keeping passwords private. The repository scripts have been authored without executing them against the Pi.

## Cold boot

For an existing installation with the updated scripts staged on the Pi, use
`sudo bash ~/argus/manual33/tools/wifi33/install-recovery` once over Ethernet with the robot stopped.
The Direct boot job requests AP mode. A timer checks from 25 seconds after boot
and then 15 seconds after each check finishes. If the radio or DHCP is down
twice three seconds apart, the recovery job stops the controller and restores
Direct. It never arms the Mega. Development mode clears the runtime Direct marker,
so recovery stays idle until return to Direct or reboot.

Verify after a cold boot without Ethernet by joining Argus-Direct and opening
https://10.42.0.1:8833/. A running hostapd process alone does not establish
that the adapter is in AP mode.
