# Wi-Fi reconnection on wake

## Goals

- Minimise wake-to-publish time.
- Connect to the strongest AP in the mesh.

## Assumptions

- Wakes from deep sleep a few times a day.
- Device is rarely moved. Changes on the AP side (mesh node reboot, firmware update, channel change) are more likely than the device moving.

## Stored state (NVS)

- BSSID and channel of the chosen AP.
- Reference RSSI for that AP, taken from the last scan.
- Channels the mesh nodes were seen on in the last full scan.

NVS rather than RTC memory: a few writes a day is no wear concern, and NVS survives power cycles. Only write when a value changes.

## Flow on each wake

1. If there is no stored state, go to step 3.
2. Connect using the stored BSSID, channel and static IP, with a short timeout (a few hundred ms). Also fail fast on disconnect reason `WIFI_REASON_NO_AP_FOUND` (201) rather than waiting for the timeout.
3. If step 2 failed or was skipped: full scan, connect to the strongest AP, save it.
4. If step 2 connected: take one `WiFi.RSSI()` reading. If it is ~10 dB or more below the reference, or below an absolute floor (e.g. -75 dBm), do a full scan, reconnect to the strongest AP and save it. Thresholds are starting points.
5. Publish.
6. Scan the stored channels (fall back to all channels if nothing is found). Save the strongest AP, its channel and its scan RSSI as the new reference.
7. Sleep.

## Decisions

- **Single RSSI reading in step 4, no averaging.** `WiFi.RSSI()` returns a value held by the driver that only changes when frames arrive from the AP, so a real average means waiting (possibly ~100 ms per sample if updates are beacon-paced; not verified). A noisy reading occasionally causes an unnecessary rescan, which is acceptable at a few wakes a day.
- **Step 4 handles the first wake after a move.** Without it, that wake would still connect and publish through the old, weaker AP; step 6 alone only fixes the following wake.
- **Reference refreshed every wake by step 6.** The baseline can't drift down over time, and an AP that becomes better (e.g. a node coming back after a reboot) is picked up on the next wake.
- **Step 6 runs after publishing**, so it adds energy but no wake-to-publish latency.
- **Reference comes from the scan RSSI**, so it is measured the same way as the other candidates. Step 4 compares a post-connect reading against a scan reading; that mismatch is accepted.

## Other speed-ups

- **Static IP plus a DHCP reservation on the router.** Obtaining a DHCP lease can dominate connection time (one report: ~200 ms with static IP + BSSID + channel, up to ~2 s with DHCP). `CONFIG_LWIP_DHCP_RESTORE_LAST_IP` is not used: it needs an IDF build with sdkconfig control, and the lease may have expired between wakes.
- **Precomputed 64-hex-digit PSK** passed to `WiFi.begin()` instead of the passphrase, to skip the PBKDF2 (4096-iteration) PMK derivation on every boot. WPA2-PSK only; no benefit with WPA3/SAE.
- **CPU at maximum frequency** during connection (speeds up key calculation).
- **Scan dwell.** Driver default is 120 ms per channel active (passive on 12–13), ~2 s for a full scan. Current bridge code uses 300 ms per channel; reduce it.

## To check / measure

- Does the mesh use WPA2-PSK or WPA3/SAE?
- Which channels are the mesh nodes on?
- Boot-to-`GOT_IP` time with and without the precomputed PSK.
- Boot-to-`GOT_IP` time with static IP vs DHCP on this router.
