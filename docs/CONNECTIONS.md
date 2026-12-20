# Leo Connections

Use /connections from the paired workstation over NetBird. The page is available only
on the live server. It reads saved infrastructure profiles and signal strength in percent
from NetworkManager on the robot. The Network chart uses a separate dBm measurement.

Select Pause and close calibration. Use Scan now to refresh visibility. For the selected
adapter, only matching SSIDs and compatible security modes seen in the last 45 seconds
enable Connect. The Pi checks again immediately before switching. Adding a profile
does not activate it. A newly added profile has autoconnect off. Open, WPA/WPA2 Personal
and WPA3 Personal profiles can be added. Passwords are sent once to the paired agent
over the NetBird tunnel and saved by NetworkManager. Do not expose this service through
an untrusted reverse proxy or a public port forward.

A connection change creates a 60-second NetworkManager checkpoint. The client confirms
it only after seeing the target UUID active and completing another exchange with the
server. Otherwise NetworkManager attempts to restore the previous connection. Physical
adapter failures and disappearing access points can prevent reconnection.

## Deployment

- The Raspberry Pi needs NetworkManager, the system python3-dbus package, iproute2 and
  the leo-client source in src/client. Install src/client/leo_client/network_manager.py
  as root-owned /usr/local/lib/leo-network-manager.py with mode 0755. Reads run as the
  client user. Mutations use sudo -n /usr/bin/python3 -I with this fixed helper path
  and JSON via stdin. No sudo policy or service unit changes are required on the current Pi.
- Both endpoints need matching private JSON files (mode 0600). Keep these out of Git.
  The server file in /opt/leo/data/connections-access.json contains robot (Pi NetBird IPv4),
  operator (workstation NetBird IPv4), host (server NetBird IPv4 and HTTP port),
  and token (random shared secret). The Pi file ~/.config/leo/connections.json contains
  server (server NetBird IPv4), port (integer), robot and token. The control worker
  checks wt0 and binds its network requests to the configured robot address.
- Keep the client service enabled. Activation of new client code requires starting it
  with the robot clear and the server paused. Do not start a parallel client.
- The server retains only the last known addresses and observation timestamps in
  connections-addresses.json. Local addresses come from active wireless and Ethernet
  interfaces. The public IPv4 comes from https://api.ipify.org via the Pi every two
  minutes and after network changes. Failed lookups leave the last confirmed address
  visible. Wi-Fi operations and secrets do not pass through the replay recorder.

## Try Network

Choose Pause and scan first. A test requires a current Wi-Fi profile and a different
saved profile with a recent compatible access point. The Pi verifies both before
starting a 40-second NetworkManager checkpoint. The window includes association,
DHCP and NetBird reconnect time. The checkpoint expires even if the server responds.
The client checks the original UUID on return and retries it once after 10 seconds
if necessary. It will not override a third profile selected independently.

The Pi verifies the target UUID before testing and again after each success. An
authenticated request over the NetBird tunnel tests the Leo web API independently
of normal telemetry. The server check requires the selected Wi-Fi adapter to be
the only IPv4 default route. HTTPS probes to google.com and ya.ru use curl bound to
that adapter. They accept HTTP 2xx or 3xx with valid TLS and do not follow redirects.
One successful site is sufficient for the Internet indicator. The individual results
show the first success time measured from the switch request.

The Pi retains a pending report in ~/.config/leo/pending-try.json until the server
acknowledges the test ID. The server stores only the latest report in
/opt/leo/data/connections-try.json. If the original network cannot be restored,
the report can be delivered only when a route to the server is available again.
This action is separate from Connect, which keeps a successfully confirmed switch.

## Automatic recovery

The independent leo-network-recovery system service starts at boot as KIR.
It checks the paired Leo HTTP endpoint over NetBird every two seconds with a
fresh request ID. It cannot consume operator commands. It checks server reachability
even when the robot client is stopped. A healthy API does not guarantee healthy
robot telemetry. Missing credentials and explicit authentication failures require
repairing the pairing and do not trigger switching.

After 180 seconds of lost contact the service cycles through recently visible,
compatible saved profiles on the selected adapter, including profiles saved with
autoconnect off. Creating a saved profile makes it eligible for recovery. Each
accepted activation gets 60 seconds including association, DHCP and tunnel setup.
The least recently attempted alternative wins, with signal strength breaking ties.
When no alternative is visible the service keeps probing and requesting scans.
It never disconnects the current network just to start a scan.

Manual switches, automatic rollback and individual successful probes cannot reset
the outage timer. Successful replies defer the next switch while they continue.
Only more than ten seconds of uninterrupted success on the same connection end
recovery. Another failed probe resumes the original schedule. A healthy service
continues monitoring. An outage of the server itself can also cause Wi-Fi rotation.

Install after configuring the paired client and sudo helper described above.
Run from the repository root on the Pi.

```sh
sudo install -o root -g root -m 0755 src/client/leo_client/network_manager.py /usr/local/lib/leo-network-manager.py
sudo install -d -o root -g root -m 0755 /usr/local/lib/leo-recovery
sudo install -o root -g root -m 0644 src/client/leo_client/connections.py src/client/leo_client/network_recovery.py /usr/local/lib/leo-recovery/
sudo install -o root -g root -m 0644 tools/leo-network-recovery.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now leo-network-recovery.service
systemctl status leo-network-recovery.service
journalctl -u leo-network-recovery.service -n 40
```

After updating installed files, restart only leo-network-recovery.service. Systemd
restarts the daemon on exit and watches for a stalled loop with a 60-second watchdog.
