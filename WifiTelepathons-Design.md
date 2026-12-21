# WiFi telepathons: Chinampa reads its water sensor boards

Design, 2026-12-20. Nothing here is built yet.

## The idea

A water sensor board is a **telepathon** to Chinampa, just as a Daffodil is a telepathon to Annabelle. It
lands in the Telepathons nucleus as its own DeneChain. Adding a board changes nothing in Chinampa's
Denome. The only difference is how it travels:

| | Annabelle (LoRa, today) | Chinampa (WiFi, this design) |
|---|---|---|
| Device | sends its struct by itself | answers a request that carries a valid TOTP code |
| Carried by | LoRa → Annabelle's ESP32 → serial | WiFi on the main network, found by mDNS |
| Read by | AnnabelleReader | ChinampaMicroController |
| Turned into a DeneChain by | the deserializer named in the line (e.g. ChinampaDataDeserializer) | a new ChinampaWaterSensorDeserializer |
| Lands in | Telepathons nucleus | Telepathons nucleus |

Rules:
- The board knows nothing about who reads it. It answers any request with a valid code from the
  customer's shared secret, and nothing else. Several Teleonomes can read the same board.
- Chinampa asks each board for its data once a pulse; the boards never send on their own (decided 12-20).
  So the board never needs to know which Teleonomes exist.
- The Denome says which **functions** a Teleonome reads (e.g. ChinampaWaterSensor), never which boards.
- A board with a different secret never answers, so it never becomes a telepathon.

## 1. Firmware (ChinampaWaterSensor.ino)

What it has already: the customer secret (SetSecret, the same NVS as Esp32SecretManager), TOTP
(GetCommandCode / VerifyUserCode), NTP with the RTC following it, mDNS `http`, `GET /api/sensordata`
returning one `#` line.

Changes:
1. **Announce the function.** Next to the `http` service:
   `MDNS.addService("digitalstables", "tcp", 80)` with TXT `function=ChinampaWaterSensor`,
   `serial=<MAC>`, `name=<device name>`, `hardware=<board>`, `firmware=<number>`. One service type for
   every DigitalStables device; the TXT says what it does (a Gloria board can be many things).
2. **A code on every request on the main network.** `/api/sensordata`, `/api/state` and `/api/action`
   need `code=<6 digits>`. They are checked like FieldPacketTotp: the current 30 s step and one on each
   side, compared as numbers. Without a valid code, or before the clock has been set, the answer is 401
   and no data.
3. **Setup stays open on its own network.** While the board is on its own softAP (no network saved, or
   lost for too long), the page and `/api/*` work without a code, as now, so a new board can be set up
   from a phone.
4. **The device name in the line.** The `#` line has no name, and a telepathon DeneChain is named after
   its device. Append field 14 = device name (append only, as the comment demands).

## 2. Framework

### ChinampaMicroController
- **Discovery:** a JmDNS listener on `_digitalstables._tcp.local.`, as DiscoverTeleonoms does for
  `_teleonome._tcp`. It keeps a map serial → address of the boards whose TXT `function` is in the Denome's
  list. When a board moves networks or gets a new IP, the map follows; nothing is typed by hand.
- **Each pulse:** for every board in the map, `GET http://<address>/api/sensordata?code=<TOTP>`, with a
  short timeout. A 401 or no answer = skip that board this pulse (logged once, not every pulse).
- **The secret:** Chinampa has no mother ESP32 that holds the secret (Annabelle does), so it reads it from
  a file named by a `Secret File` DeneWord, the same as the Field Packet Receiver (FieldPacketSettings).
- **Board Address goes away**, and so does the Board Reachable / fixed sensor line the pulse builds today.

### ChinampaWaterSensorDeserializer (new)
Turns the `#` line into a telepathon DeneChain with the same Denes a Daffodil's has (Purpose with the
readings, Serial Number, Seconds Time from field 2), so the webapp and the history treat it the same.

### Shared telepathon intake (refactor)
The block in AnnabelleReader that takes a deserialized telepathon: the serial/name check against garbled
names, the rename after RENAME_CONFIRMATIONS, the carry-over of Vital Signs / Device Identity / Power
Profile / Sensor Denes, the freshness guard, injectDeneChainIntoNucleus, storeTelepathon, DevicesOutbox,
publishToHeart. It moves into one class, e.g. `TelepathonIntake.accept(telepathon, sourceOriginalTime)`,
that AnnabelleReader and ChinampaMicroController both call. AnnabelleReader must behave exactly as
before; this is the riskiest part, because Annabelle is live.

### Denome (by sperm, through the Fertilizer)
- In Chinampa.sperm: replace Board Address with `Telepathon Functions` = ["ChinampaWaterSensor"] and add
  `Secret File`.
- A Mutate sperm for the live Chinampa doing the same (replaces the unfertilized
  ChinampaBoardAddress.sperm, which then is deleted).

## 3. Webapp

- The boards arrive as telepathons, so Chinampa gets the same telepathon cards Annabelle has.
- **The settings cog goes through the Teleonome**, which holds the secret: the cog's form posts to a
  TeleonomeServlet handler, which queues a command with `requestCommandToExecute` (6-digit user code, as
  every destructive command); ChinampaMicroController sends it to the board as `POST /api/action` with a
  TOTP code. The phone never needs the secret, and it works away from home.
- First version of the cog: calibration (pH 4/7/10, DO air and pressure), device name, WiFi network.

## 4. Order, all testable in the office

1. Firmware 1–4, flash ChinH2O. Check: `curl ChinH2O.local/api/sensordata` → 401;
   with `?code=` from GetCommandCode → the line; `avahi-browse -r _digitalstables._tcp` shows the TXT.
2. Framework: TelepathonIntake refactor first, on its own; Ari builds and runs Annabelle on it before
   anything else, to see that nothing changed.
3. Framework: discovery + deserializer in ChinampaMicroController; Chinampa sperm; fertilize the live
   Chinampa. Check: ChinH2O appears in Chinampa's Telepathons nucleus, readings change every pulse.
4. Webapp: cards, then the cog.

## Open questions

1. **The board's own page on the main network.** With a code on every request it can't show anything
   there. Recommendation: the page asks once for a 6-digit code (as the webapp does) and keeps it for the
   session; the normal place for settings is the cog anyway.
2. **The telepathon name:** the factory device name (NVS DeviceSenInf `devicename`) or the WiFi hostname
   (ChinH2O)? Recommendation: the device name, falling back to the hostname when it's empty, so a board
   keeps its name if its hostname changes.
3. **Chinampa's actions that read pH or water temperature today** read the Purpose words the fixed sensor
   line fills. With telepathons they must point to `@Chinampa:Telepathons:<board>:...`, which assumes one
   board per reading. Which board feeds the Chinampa's own logic, if there are several?
4. **Codes can be replayed for about 90 s** on the local network. Fine for readings; for `/api/action`,
   is that acceptable, or should an action code be used only once (the board remembers the last one)?
