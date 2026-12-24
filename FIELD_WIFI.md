# Field WiFi: the Pi's own hotspot

**Status: written, not set up. Nothing here has been run on the Pi.** The profile and the
start-up unit were checked for mistakes on the Pi without being applied.

- At power-on the Pi looks for home WiFi for about a minute. If it is not there, it starts
  its own WiFi, `drone-field`, on **5 GHz** (channel 36), away from the 2.4 GHz RC link.
- In the field, connect the page to `http://10.42.0.1:8001`. SSH is `pi@10.42.0.1`.
- **To get back to home WiFi, restart the Pi at home.** Once on its hotspot it does not look
  for home WiFi again until it restarts.
- The home WiFi settings are never touched, so undoing this is only removing what was added.

**The password** is typed by Evan straight into the Pi. It is kept in one file there that only
the administrator account can read. It is never part of a command, so it does not reach the
logs. Do not paste it into Claude, and do not reuse the home WiFi password.

## Set it up (at home, about 15 minutes)

Have a network cable ready to plug the Pi into the router. It is the way in if WiFi fails.

**1. Connect to the Pi** from PowerShell. Every step after this is typed on the Pi.

```powershell
ssh pi@192.168.86.36
```

**2. Type the hotspot password.** Use 12 to 63 letters, numbers and hyphens. Nothing shows
while you type.

```bash
read -rsp 'New hotspot password: ' HP; echo; read -rsp 'Again: ' HP2; echo
[[ $HP == "$HP2" && $HP =~ ^[A-Za-z0-9-]{12,63}$ ]] && echo "Good" || { unset HP; echo "Not accepted: do this step again"; }; unset HP2
```

**3. Only if it said Good, save the hotspot.** This does not start it.

```bash
F=/etc/NetworkManager/system-connections/field-hotspot.nmconnection
sudo install -m 600 /dev/null $F
printf '%s\n' '[connection]' 'id=field-hotspot' 'uuid=5b0f3a52-7c1e-4c57-9d0e-2f6f3c1f7a10' \
  'type=wifi' 'interface-name=wlan0' 'autoconnect=false' '' \
  '[wifi]' 'mode=ap' 'ssid=drone-field' 'band=a' 'channel=36' '' \
  '[wifi-security]' 'key-mgmt=wpa-psk' 'proto=rsn;' 'pairwise=ccmp;' 'group=ccmp;' 'pmf=1' \
  "psk=$HP" '' '[ipv4]' 'method=shared' 'address1=10.42.0.1/24' '' '[ipv6]' 'method=disabled' \
  | sudo tee $F >/dev/null; unset HP
sudo nmcli connection load $F && nmcli -f NAME,AUTOCONNECT,DEVICE connection show
```

`field-hotspot` should be listed with `no` and `--`. Home WiFi should still show `wlan0`.

**4. Note the Pi's fingerprint**, to compare in step 6.

```bash
ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub
```

**5. Try the hotspot once.** The first line restarts the Pi after 10 minutes whatever
happens, which brings back home WiFi. The second starts the hotspot, and **this window stops
answering**.

```bash
sudo systemd-run --on-active=10min systemctl reboot
sudo systemd-run --on-active=5 nmcli connection up field-hotspot
```

**6. On the laptop**, join `drone-field` from the WiFi menu and type the password there. Then
in PowerShell check that the band says **5 GHz**, and that the Pi answers:

```powershell
netsh wlan show interfaces
```
```powershell
ssh pi@10.42.0.1
```

SSH asks about a new address: accept only if the fingerprint matches step 4. If `drone-field`
never appears, wait for the restart, reconnect as in step 1, and stop here.

**7. After the 10 minutes**, put the laptop back on home WiFi and connect as in step 1. If that
works, the way home is proven.

**8. Make it start by itself** when home WiFi is missing:

```bash
sudo tee /etc/systemd/system/field-wifi.service >/dev/null <<'EOF'
[Unit]
Description=Start the drone's own WiFi when home WiFi is not there
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/bin/sh -c 'for n in $(seq 30); do nmcli -t -f DEVICE,STATE device | grep -qx wlan0:connected && exit 0; sleep 2; done; exec nmcli connection up field-hotspot'
Restart=on-failure
RestartSec=15

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload && sudo systemctl enable field-wifi.service
```

**9. Test both ways.**

- Restart the Pi at home (`sudo reboot`). It must come back on home WiFi, and `drone-field`
  must **not** appear.
- Shut it down, power it somewhere home WiFi does not reach, and wait 2 minutes.
  `drone-field` must appear. Do this before any field day.

## Get back to home WiFi

1. Bring the Pi home and restart it: `sudo reboot`, or `sudo poweroff`, then unplug and plug in.
2. Put the laptop back on home WiFi and wait about a minute.
3. `ssh pi@192.168.86.36`. If the address has changed, use `pi@raspberrypi.local`.

If the home router was off or slow when the Pi started, the Pi will be on `drone-field`.
Restart it once the router is up.

## Undo it completely

Connected over **home WiFi or a network cable**, not the hotspot:

```bash
sudo systemctl disable field-wifi.service
sudo rm /etc/systemd/system/field-wifi.service && sudo systemctl daemon-reload
sudo nmcli connection delete field-hotspot
sudo ls /etc/NetworkManager/system-connections
sudo reboot
```

The listing must not show `field-hotspot`: the password goes with that file. On the laptop,
"forget" `drone-field` in the WiFi settings.

## If the Pi cannot be reached at all

Try these in order:

1. Restart it at home and wait 2 minutes. Look for both `drone-field` and home WiFi.
2. Plug a network cable from the Pi into the router, then `ssh pi@raspberrypi.local`. The cable
   does not depend on WiFi.
3. Shut it down and put its card in the laptop. On the small drive that opens, add this to the
   **end of the single line** in `cmdline.txt`, after a space: `systemd.mask=field-wifi.service`.
   The hotspot then cannot start. Remove it again afterwards.
   Do not let Windows format the other part of the card.

To change the password, undo everything and set it up again.
