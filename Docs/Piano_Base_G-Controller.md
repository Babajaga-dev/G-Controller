# G-Controller, la base: piano di sviluppo

> **Registro dello sviluppo.** Questo piano è stato eseguito e resta come registro: il codice cita le sue decisioni e i suoi task, e le caselle dei passi non sono state spuntate. Il software com'è oggi (0.4.8) è descritto in [Analisi_G-Controller.md](Analisi_G-Controller.md), [PRODUCT.md](../PRODUCT.md), [DESIGN.md](../DESIGN.md) e nelle specifiche dei pezzi; le prove ancora da fare sulla scheda sono nelle liste `Verifica_*.md`.

> **Per chi esegue il piano (agente):** SOTTO-SKILL RICHIESTA: superpowers:subagent-driven-development (consigliata) oppure superpowers:executing-plans, un task alla volta. I passi usano le caselle (`- [ ]`) per tenere il conto.

**Obiettivo:** costruire la base di G-Controller. È un eseguibile Windows in Rust + egui che si collega alla FC_RPi3 via MAVLink e offre: Panoramica con "fatto / da fare", Stato dei sensori, Parametri completi (con spiegazioni, valori consigliati, scrittura con rilettura e file `.parm`), temi scuro e chiaro. I pezzi di configurazione e la schermata di volo vengono dopo, in piani propri.

**Architettura:** un workspace con due crate.
- `gc-core` non ha interfaccia grafica. Contiene collegamento, stato del veicolo, protocollo dei parametri, file `.parm`, metadati, profilo della scheda e controlli della Panoramica, ed è tutto provabile con i test senza la scheda.
- `gc-app` è l'interfaccia egui. Legge lo stato condiviso a ogni frame e manda comandi su un canale.
- Un veicolo finto (`gc-core::sim`) parla MAVLink su UDP. Serve ai test e all'avvio `--sim`, per lavorare senza la scheda.

**Tecnologie:** Rust stable (1.99 installata), `eframe`/`egui` 0.37 (come SeaXterm), `mavlink` 0.21 (feature di default: dialetto ardupilotmega, UDP, TCP), `crossbeam-channel` 0.5, `serde` + `serde_json` + `toml`.

**Spec:** [Analisi_G-Controller.md](Analisi_G-Controller.md) (§5 architettura, §7 base, §8 sicurezza, §10 aspetto), [PRODUCT.md](../PRODUCT.md), [bozze](Bozze/G-Controller_bozze.html) (schermate Panoramica, Stato, Parametri), `../DESIGN.md` (valori del tema, scritto dalla revisione di design).

## Vincoli globali

- Lingua dell'interfaccia: italiano. Numeri con la virgola decimale e il segno meno tipografico "−". Un valore che manca si mostra come "—".
- Solo dati veri: ogni valore a schermo viene da un messaggio MAVLink, da un parametro o da un calcolo su di essi. Niente soglie, obiettivi o stati inventati (PRODUCT.md, principio 6).
- Collegamento di default: `udpin:0.0.0.0:14550`. In alternativa `tcpout:192.168.100.204:5760` (accetta un solo client). MAVLink 2. La GCS usa `system_id` 255 e `component_id` 190.
- Mai scrivere parametri quando il drone è armato: il controllo si fa nel worker, nel momento dell'invio. Ogni scrittura viene riletta.
- Niente runtime async. Il collegamento gira su thread di sistema; l'interfaccia non si blocca mai su I/O.
- Il tema scuro e quello chiaro usano i valori di `DESIGN.md`. Il colore ha un significato fisso: ciano o blu = impostato/selezionato, magenta = obiettivo/consigliato, verde/ambra/rosso = solo stato, sempre con icona ed etichetta.
- Caratteri incorporati (licenza OFL): Barlow, Barlow Semi Condensed, JetBrains Mono.
- Download: il file dei metadati di ArduPilot e i caratteri si scaricano una volta sola, **dopo aver chiesto all'utente** (nome del file, fonte, dimensione). Una volta copiati nel progetto, il programma non usa la rete.
- Git: si lavora sul ramo `g-controller-base`. Si committa a fine task solo se l'utente ha autorizzato i commit per questa esecuzione. Il push lo fa l'utente.
- Comandi da `G-Controller/`: `cargo test --workspace` deve passare a ogni task; `cargo clippy --workspace -- -D warnings` dal task 1 in poi.

## Punti di attenzione (non coperti dai test di base)

1. **Porta UDP 14550 già occupata** da Mission Planner aperto: l'utente deve leggere "La porta 14550 è usata da un altro programma: chiudilo o usa TCP", non un errore generico. Test nel task 2.
2. **TCP verso un indirizzo che non risponde:** su Windows `connect` può restare fermo circa 20 s. L'interfaccia mostra "Connessione in corso…" e resta usabile. Test nel task 2.
3. **La scheda si riavvia durante la sessione** (watchdog di ArduPilot, 2-4 s senza heartbeat): oltre 3 s lo stato passa a "Persa", poi torna "Collegata". Il riavvio lo riconosce il `time_boot_ms` tornato indietro: subito se la scheda non tace per più di 2 s; dopo un silenzio (ripresa corta, "Persa" o una riapertura del TCP) rispetto all'orologio di prima, quando la versione conferma che è la stessa scheda (correzione del 03/12/2026: prima l'orologio si buttava al ritorno e il riavvio lungo non si vedeva). Dopo un silenzio l'identità resta non confermata anche finché un `time_boot_ms` non è confrontato con l'orologio di prima (al più 4 s, 9 s con un candidato di riavvio aperto; poi vale la versione da sola): la versione può arrivare prima dei due valori tornati indietro. Se la versione non risponde, allo scadere delle richieste (46 s) la scheda si conta come un'altra e le calibrazioni in corso finiscono interrotte. Un valore meno di 1 s sotto il massimo è un pacchetto fuori ordine, e il contatore che ricomincia dopo 49,7 giorni non è un riavvio. In tutti e due i casi i parametri vengono segnati come da rileggere e riscaricati; un solo heartbeat perso non è un riavvio. Test nei task 2, 2b e 5.
4. **Il drone viene armato tra la modifica e "Scrivi sulla scheda":** la scrittura viene rifiutata nel worker, non solo disattivata nell'interfaccia. Test nel task 6.
5. **File `.parm` scritti a mano o da altri programmi:** righe CRLF, commenti `#`, separatore virgola, spazio o tab, notazione scientifica (`4.06375e+06` nella baseline). Il parser li accetta e segnala la riga sbagliata. Test nel task 7.

---

## Struttura dei file

```
G-Controller/
  Cargo.toml                       workspace (members: crates/gc-core, crates/gc-app)
  profile/seacontroller.toml       profilo della scheda (task 9)
  crates/gc-core/
    Cargo.toml
    src/lib.rs                     moduli pubblici
    src/modes.rs                   numero del modo ArduCopter -> nome
    src/transport.rs               trait Transport, adattatore mavlink, coppia in memoria per i test
    src/link.rs                    Gcs: worker, heartbeat, stato del collegamento, statistiche
    src/vehicle.rs                 Vehicle: stato aggiornato dai messaggi
    src/streams.rs                 richiesta dei messaggi e della versione del firmware
    src/params/mod.rs              ParamStore: scaricamento e scrittura
    src/params/file.rs             file .parm: lettura, scrittura, confronto
    src/params/meta.rs             metadati di ArduPilot (apm.pdef.json)
    src/profile.rs                 lettura del profilo TOML
    src/checks.rs                  controlli "fatto / da fare" della Panoramica
    src/sim.rs                     veicolo finto su UDP (feature "sim")
    data/apm.pdef.json             metadati di ArduCopter (scaricato, task 8)
    tests/data/params_2026-11-18.txt   copia della baseline della scheda
  crates/gc-app/
    Cargo.toml
    assets/fonts/*.ttf             Barlow, Barlow Semi Condensed, JetBrains Mono
    src/main.rs                    avvio, argomenti (--sim)
    src/app.rs                     GcApp: guscio (barra laterale, barra in alto, piè di pagina), registro delle pagine
    src/theme.rs                   token dei due temi, caratteri, Visuals di egui
    src/fmt.rs                     formattazione italiana dei numeri
    src/widgets.rs                 chip di stato, pillola, intestazione di pannello
    src/drone.rs                   drone 3D a linee (proiezione + disegno)
    src/lanes.rs                   grafico a due corsie
    src/pages/mod.rs               trait Page
    src/pages/panoramica.rs
    src/pages/stato.rs
    src/pages/parametri.rs
```

---

### Task 1: Workspace, `gc-core` e nomi dei modi

**File:**
- Crea: `G-Controller/Cargo.toml`, `crates/gc-core/Cargo.toml`, `crates/gc-core/src/lib.rs`, `crates/gc-core/src/modes.rs`
- Crea: `G-Controller/.gitignore` con `target/`

**Interfacce:**
- Produce: `pub fn copter_mode_name(custom_mode: u32) -> Option<&'static str>`

- [ ] **Passo 1:** crea il ramo `g-controller-base` e il workspace. `[workspace] members = ["crates/gc-core", "crates/gc-app"]`, `resolver = "2"`. Per ora `gc-app` è un `main` vuoto. Nel `Cargo.toml` di `gc-core`: `mavlink = "0.21"`, `crossbeam-channel = "0.5"`, `serde = { version = "1", features = ["derive"] }`, `serde_json = "1"`, `toml = "0.8"`; `[features] sim = []`.
- [ ] **Passo 2:** scrivi il test che deve fallire, in `modes.rs`:

```rust
#[test]
fn copter_modes_have_ardupilot_names() {
    assert_eq!(copter_mode_name(0), Some("Stabilize"));
    assert_eq!(copter_mode_name(2), Some("AltHold"));
    assert_eq!(copter_mode_name(5), Some("Loiter"));
    assert_eq!(copter_mode_name(6), Some("RTL"));
    assert_eq!(copter_mode_name(16), Some("PosHold"));
    assert_eq!(copter_mode_name(8), None); // 8 non è usato da ArduCopter
}
```
- [ ] **Passo 3:** `cargo test -p gc-core modes`: FAIL, `copter_mode_name` non esiste.
- [ ] **Passo 4:** implementa con la tabella di ArduCopter: 0 Stabilize, 1 Acro, 2 AltHold, 3 Auto, 4 Guided, 5 Loiter, 6 RTL, 7 Circle, 9 Land, 11 Drift, 13 Sport, 14 Flip, 15 AutoTune, 16 PosHold, 17 Brake, 18 Throw, 19 Avoid_ADSB, 20 Guided_NoGPS, 21 Smart_RTL, 22 FlowHold, 23 Follow, 24 ZigZag, 25 SystemID, 26 Heli_Autorotate, 27 Auto_RTL, 28 Turtle.
- [ ] **Passo 5:** `cargo test --workspace` e `cargo clippy --workspace -- -D warnings`: tutto PASS.
- [ ] **Passo 6:** commit `G-Controller: workspace e nomi dei modi ArduCopter`.

### Task 2: Trasporto e collegamento (`Gcs`)

**File:**
- Crea: `src/transport.rs`, `src/link.rs`, `src/sim.rs` (solo la parte che manda heartbeat e risponde a richieste generiche; i parametri del veicolo finto si aggiungono nel task 5)
- Test: `crates/gc-core/tests/link.rs`

**Interfacce:**
- Produce:
  - `pub trait Transport: Send + Sync { fn recv(&self) -> io::Result<(MavHeader, MavMessage)>; fn send(&self, h: &MavHeader, m: &MavMessage) -> io::Result<()>; }`
  - `pub fn open(endpoint: &Endpoint) -> Result<Arc<dyn Transport>, LinkError>`, che usa `mavlink::connect::<MavMessage>(&endpoint.address())` e imposta `MavlinkVersion::V2` prima di condividere la connessione;
  - `pub fn memory_pair() -> (Arc<dyn Transport>, Arc<dyn Transport>)`, solo per i test;
  - `pub enum Endpoint { Udp { listen: SocketAddr }, Tcp { remote: SocketAddr } }` con `fn address(&self) -> String` (`"udpin:0.0.0.0:14550"`, `"tcpout:192.168.100.204:5760"`);
  - `pub enum LinkError { PortInUse(u16), Unreachable(String), Other(String) }` con `Display` in italiano;
  - `pub enum LinkState { Connecting, WaitingForVehicle, Connected, Lost, Failed(LinkError) }`;
  - `pub struct LinkStats { pub state: LinkState, pub target: Option<(u8, u8)>, pub heartbeat_age: Option<Duration>, pub msgs_per_sec: f32, pub loss_percent: f32, pub rate_by_msg: BTreeMap<&'static str, f32> }`;
  - `pub struct Shared { pub link: LinkStats, pub vehicle: Vehicle, pub params: ParamStore }` (Vehicle e ParamStore vuoti finché non arrivano i task 3 e 5);
  - `pub enum Command { Connect(Endpoint), Disconnect, RequestParams, SetParam { name: String, value: f32 } }`;
  - `pub struct Gcs`, con:
    - `fn start(on_update: Box<dyn Fn() + Send + Sync>) -> Gcs`;
    - `fn start_with(t: Arc<dyn Transport>, on_update: …) -> Gcs` per i test;
    - `fn send(&self, c: Command)`;
    - `fn read<R>(&self, f: impl FnOnce(&Shared) -> R) -> R`;
    - `fn reader(&self) -> Reader`: `pub struct Reader` (`Clone`) legge con `fn read` come `Gcs::read`, senza tenere il `Gcs`; serve a chi non deve tenerlo in vita, come una `on_update` che legge lo stato (gira sul thread del worker).

**Comportamento da fissare:**
- **Apertura:** `connect` gira nel thread del worker, quindi l'interfaccia vede subito `Connecting`.
- **Thread:** uno riceve (`recv` bloccante, poi su un canale); il worker fa un `select!` tra comandi, messaggi in arrivo e un tick da 50 ms.
- **Heartbeat della GCS:** uno al secondo: `MAV_TYPE_GCS`, `MAV_AUTOPILOT_INVALID`, `MAV_STATE_ACTIVE`. In `udpin` la libreria risponde all'ultimo mittente: prima del primo pacchetto ricevuto l'errore di invio si ignora e lo stato resta `WaitingForVehicle`.
- **Bersaglio:** il primo sistema con `autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA` e `component_id == 1`.
- **Stati:** `Connected` all'heartbeat del bersaglio. `Lost` dopo 3 s senza heartbeat, poi di nuovo `Connected` al successivo.
- **Pacchetti persi:** dai salti nel numero di sequenza del bersaglio, su una finestra di 10 s.
- **Frequenze:** `msgs_per_sec` e `rate_by_msg` su una finestra mobile di 2 s.
- **Errori di apertura:** `io::ErrorKind::AddrInUse` diventa `LinkError::PortInUse(porta)`.
- **TCP con un solo client** (analisi §8): se in TCP passano 5 s da `WaitingForVehicle` senza un heartbeat, `LinkStats.hint = Some("Nessuna risposta: la porta TCP 5760 accetta un solo client, chiudi Mission Planner o gli script")`. Campo `pub hint: Option<String>` in `LinkStats`; il test `tcp_silent_peer_gives_hint` usa un `TcpListener` locale che accetta e non manda niente.
- **Ridisegno:** `on_update()` si chiama al massimo 30 volte al secondo.

- [ ] **Passo 1:** test che devono fallire, in `tests/link.rs`:
  - `connects_and_tracks_target`: con `memory_pair` il veicolo manda un heartbeat ArduPilot (sys 1, comp 1). Lo stato diventa `Connected` e `target == Some((1,1))`. Il veicolo riceve gli heartbeat della GCS (`mavtype == MAV_TYPE_GCS`, 255/190): il primo all'apertura, poi uno al secondo, il terzo non prima di 2 s dall'avvio.
  - `lost_after_three_seconds_then_back`: heartbeat ogni 1 s, poi silenzio: stato `Lost`, non prima di 3 s dall'ultimo heartbeat. Un heartbeat in più: `Connected`.
  - `counts_lost_packets`: 100 heartbeat con sequenze 0..=99, tranne 10 saltate. `loss_percent` è tra 9 e 11.
  - `udp_port_in_use_is_reported`: si occupa `127.0.0.1:<porta libera>` con un `UdpSocket`, poi `Connect(Udp { listen: stesso indirizzo })`: lo stato diventa `Failed(LinkError::PortInUse(porta))` e `to_string()` contiene "usata da un altro programma".
  - `tcp_connect_does_not_block_reader`: `Connect(Tcp)` verso un listener locale con la coda delle connessioni piena, che non risponde finché il test non la svuota; poi `gcs.read(|s| …)` risponde con stato `Connecting`, e il primo tentativo riesce solo dopo, quando la coda si svuota: la lettura è tornata mentre era in corso.
  - `tcp_attempt_without_answer_ends_in_lost_with_the_reason`: verso lo stesso indirizzo, senza svuotare la coda, lo stato diventa `Lost` con `LinkError::Unreachable`, non prima di 1,9 s.
- [ ] **Passo 2:** `cargo test -p gc-core --test link`: FAIL (tipi mancanti).
- [ ] **Passo 3:** implementa `transport.rs` e `link.rs` con le firme sopra. `sim.rs` per ora espone `pub struct FakeVehicle` con `fn spawn_udp(to: SocketAddr) -> FakeVehicle`, `fn pause_heartbeat(&self, d: Duration)` e `fn stop(self)`: manda heartbeat ArduPilot ogni secondo da un socket UDP verso `to`.
- [ ] **Passo 4:** `cargo test --workspace`: PASS.
- [ ] **Passo 5:** commit `G-Controller: collegamento MAVLink con stato, heartbeat e statistiche`.

### Task 3: Stato del veicolo

**File:**
- Crea: `src/vehicle.rs`
- Modifica: `src/link.rs` (il worker chiama `vehicle.apply` per ogni messaggio del bersaglio)
- Test: dentro `vehicle.rs`

**Interfacce:**
- Produce:
  - `#[derive(Default, Clone)] pub struct Vehicle`, con i campi:
    - `armed: bool`, `custom_mode: u32`, `mode: Option<&'static str>`;
    - `firmware: Option<Firmware { major, minor, patch, kind: u8 }>`;
    - `sensors: SensorBits { present: u32, enabled: u32, healthy: u32 }`;
    - `load_percent: Option<f32>`;
    - `attitude: Option<Attitude { roll, pitch, yaw: f32 /* rad */ }>`;
    - `gps: Option<Gps { fix: u8, sats: u8, hdop: Option<f32>, ground_speed: Option<f32> /* m/s */, course: Option<f32> }>`;
    - `imu: [Option<Imu { acc_g: [f32;3], gyro_dps: [f32;3], temp_c: Option<f32> }>; 2]`;
    - `baro: [Option<Baro { press_hpa: f32, temp_c: f32 }>; 2]`;
    - `mag_mgauss: Option<[f32;3]>`;
    - `battery: Option<Battery { volt: f32, amp: Option<f32>, used_mah: Option<f32>, remaining_pct: Option<u8> }>`; *(piano originale: `used_mah` e `remaining_pct` sono stati tolti nella revisione del gruppo 3, perché nessuna pagina li leggeva)*
    - `rc: Option<Rc { count: u8, channels: [u16;18], rssi: u8 }>`;
    - `servo: Option<[u16;8]>`;
    - `texts: VecDeque<StatusText { at: SystemTime, severity: u8, text: String }>` (massimo 200 righe);
  - `fn apply(&mut self, msg: &MavMessage, now: SystemTime)`;
  - `fn prearm_ok(&self) -> Option<bool>`, dal bit `MAV_SYS_STATUS_PREARM_CHECK` (presente e abilitato; `healthy` = superato);
  - `fn prearm_messages(&self) -> Vec<&StatusText>`: testi che iniziano con "PreArm:", senza doppioni, il più recente per testo.

**Conversioni da fissare** (unità dei messaggi MAVLink):
- `RAW_IMU` e `SCALED_IMU2`: accelerazioni in mG, quindi g = /1000. Giroscopi in mrad/s, quindi °/s = ×0,0572958. Temperatura in cdegC, /100; il valore 0 si tratta come assente.
- `SCALED_PRESSURE` va in `baro[0]`, `SCALED_PRESSURE2` in `baro[1]`.
- `GPS_RAW_INT`: `vel` in cm/s; `u16::MAX` significa assente. `eph` /100 dà l'HDOP; `u16::MAX` significa assente.
- `SYS_STATUS.voltage_battery` in mV (`u16::MAX` = assente); `load` /10 dà la percentuale.
- `BATTERY_STATUS`: `current_battery` in cA (−1 = assente), `current_consumed` in mAh (−1 = assente), `battery_remaining` −1 = assente.
- `AUTOPILOT_VERSION.flight_sw_version`: major = >>24, minor = >>16 & 255, patch = >>8 & 255, tipo = & 255.

- [ ] **Passo 1:** test che devono fallire:
  - `heartbeat_sets_mode_and_armed`: `custom_mode` 5 con il flag `MAV_MODE_FLAG_SAFETY_ARMED` dà `mode == Some("Loiter")` e `armed == true`.
  - `raw_imu_converts_units`: `xacc = -12`, `zacc = -1003`, `zgyro = 3` (mrad/s) danno `acc_g[0] ≈ -0.012`, `acc_g[2] ≈ -1.003`, `gyro_dps[2] ≈ 0.1719` (tolleranza 1e-3).
  - `gps_missing_speed_is_none`: `vel == u16::MAX` dà `ground_speed == None`.
  - `prearm_from_sys_status_bit`: bit 28 presente, abilitato e non sano dà `prearm_ok() == Some(false)`.
  - `prearm_messages_deduplicated`: tre "PreArm: RC not calibrated" e un "PreArm: Compass not calibrated" danno 2 righe.
  - `autopilot_version_decoded`: `0x04070000 | 255` dà `4.7.0`, tipo 255.
- [ ] **Passo 2:** `cargo test -p gc-core vehicle`: FAIL.
- [ ] **Passo 3:** implementa le firme sopra.
- [ ] **Passo 4:** `cargo test --workspace`: PASS.
- [ ] **Passo 5:** commit `G-Controller: stato del veicolo dai messaggi MAVLink`.

### Task 4: Richiesta dei messaggi e della versione del firmware

**File:**
- Crea: `src/streams.rs`
- Modifica: `src/link.rs` (all'ingresso in `Connected`), `src/sim.rs`

**Interfacce:**
- Produce:
  - `pub const STREAMS: &[(u32 /* msg id */, f32 /* Hz */)]`;
  - `pub fn interval_commands(target: (u8, u8)) -> Vec<MavMessage>`: un `COMMAND_LONG` `MAV_CMD_SET_MESSAGE_INTERVAL` (511) per voce, `param2 = 1e6 / Hz` (µs);
  - `pub fn version_request(target: (u8, u8)) -> MavMessage`: `MAV_CMD_REQUEST_MESSAGE` (512), `param1 = 148`;
  - `pub fn legacy_stream_request(target: (u8, u8)) -> MavMessage`: `REQUEST_DATA_STREAM`, `MAV_DATA_STREAM_ALL`, 4 Hz, avvio.

**Valori di `STREAMS`:**

| Messaggio | Id | Hz |
|---|---|---|
| SYS_STATUS | 1 | 2 |
| ATTITUDE | 30 | 10 |
| GPS_RAW_INT | 24 | 5 |
| RAW_IMU | 27 | 25 |
| SCALED_IMU2 | 116 | 25 |
| SCALED_PRESSURE | 29 | 5 |
| SCALED_PRESSURE2 | 137 | 5 |
| BATTERY_STATUS | 147 | 2 |
| VFR_HUD | 74 | 5 |
| RC_CHANNELS | 65 | 5 |
| SERVO_OUTPUT_RAW | 36 | 5 |

**Ripiego:** se entro 2 s nessun `COMMAND_ACK` per il comando 511 arriva con `MAV_RESULT_ACCEPTED`, si manda `legacy_stream_request`. Gli script di `Tools/rpi_check` usano questo metodo e sulla scheda funziona.

- [ ] **Passo 1:** test che devono fallire:
  - `interval_commands_use_microseconds`: per ATTITUDE `param2 == 100_000.0`, per RAW_IMU `param2 == 40_000.0`, `target_system == 1`.
  - Test d'integrazione `requests_streams_on_connect`, con `FakeVehicle` su UDP locale: dopo `Connected` il veicolo finto ha ricevuto 11 comandi 511 e un 512 con `param1 == 148`.
  - `falls_back_to_legacy_streams`: con il veicolo finto che non risponde agli ACK, il veicolo riceve `REQUEST_DATA_STREAM` una volta, non prima di 2 s.
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** implementa. `FakeVehicle` registra i messaggi ricevuti (`fn received(&self) -> Vec<MavMessage>`) e ha `fn set_ack(&self, on: bool)`.
- [ ] **Passo 4:** PASS.
- [ ] **Passo 5:** commit `G-Controller: richiesta dei flussi e della versione del firmware`.

### Task 5: Scaricamento dei parametri

**File:**
- Crea: `src/params/mod.rs`
- Modifica: `src/link.rs` (avvia lo scaricamento quando arriva `Connected` e su `Command::RequestParams`), `src/sim.rs` (il veicolo finto serve i parametri)
- Crea: `tests/data/params_2026-11-18.txt`, copia di `Tools/rpi_check/baseline/params_2026-11-18.txt`
- Test: in `params/mod.rs` e `tests/params.rs`

**Interfacce:**
- Produce:
  - `pub struct Param { pub name: String, pub value: f32, pub kind: MavParamType, pub index: u16 }`;
  - `pub enum Download { Idle, Running { received: usize, total: usize }, Complete, Incomplete { received: usize, total: usize }, Stale }`;
  - `pub struct ParamStore`, con:
    - `fn new() -> Self`;
    - `fn set_target(&mut self, t: (u8, u8))`;
    - `fn start_download(&mut self, now: Instant) -> Vec<MavMessage>`;
    - `fn on_param_value(&mut self, v: &PARAM_VALUE_DATA, now: Instant)`;
    - `fn poll(&mut self, now: Instant) -> Vec<MavMessage>`;
    - `fn mark_stale(&mut self)`;
    - `fn state(&self) -> &Download`;
    - `fn missing(&self) -> Option<usize>` (indici dell'ultimo scaricamento mai arrivati; `None` se non si sa) e `fn unrequestable(&self) -> usize` (la parte dei mancanti con indice oltre 32767);
    - `fn get(&self, name: &str) -> Option<&Param>`;
    - `fn iter(&self) -> impl Iterator<Item = &Param>` (ordine alfabetico).
  - Nel `sim`: `FakeVehicle::with_params(to, params: Vec<(String, f32)>)` e `fn drop_every_nth_param(&self, n: usize)`.

**Regole da fissare:**
- **Avvio:** `start_download` manda `PARAM_REQUEST_LIST`.
- **Mancanti:** dopo 1,5 s senza nuovi `PARAM_VALUE`, `poll` chiede ogni indice mancante con `PARAM_REQUEST_READ` (`param_index = i`, `param_id` vuoto). Al massimo 3 giri; poi lo scaricamento chiude con quello che c'è: `Complete` se è arrivato tutto, altrimenti `Incomplete` (mai `Complete` con indici mancanti). Un valore dello stesso elenco arrivato dopo si conta, e con l'ultimo mancante lo stato diventa `Complete`. Se la scheda non ha mandato nessun valore (`Incomplete { 0, 0 }`), i valori dello scaricamento di prima si tolgono, e il primo valore che arriva dopo porta il conteggio: lo scaricamento può ancora diventare `Complete`. Con `Incomplete` si scrive solo un parametro letto in questo scaricamento; uno mai letto dà `UnknownParam`. `unrequestable` si conta ogni volta da quello che è arrivato (0 con `Complete`).
- **Valori fuori lista:** un `PARAM_VALUE` con `param_index == 65535`, che ArduPilot manda dopo una scrittura, aggiorna il valore per nome.
- **Nomi:** si leggono con `param_id.to_str()`, ignorando gli zeri finali.
- **Collegamento perso:** il worker chiama `mark_stale()` quando lo stato passa a `Lost`. Al ritorno di `Connected` riparte lo scaricamento.

- [ ] **Passo 1:** test che devono fallire:
  - `collects_all_values`: 3 `PARAM_VALUE` con `count == 3` danno `Complete`, e `get("BATT_LOW_VOLT").unwrap().value == 10.5`.
  - `rerequests_missing_after_silence`: arrivano gli indici 0 e 2 di 3; a +1,6 s `poll` restituisce un solo `PARAM_REQUEST_READ` con `param_index == 1`.
  - `index_65535_updates_by_name`.
  - Integrazione `downloads_baseline_over_udp`: veicolo finto con la baseline (1000 parametri) e `drop_every_nth_param(37)`. Entro 10 s lo stato è `Complete`, ci sono 1000 parametri e `FRAME_CLASS == 1.0`.
  - `stale_after_reboot`: con `pause_heartbeat(3.5 s)` lo stato passa a `Stale`, poi torna `Complete`.
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** PASS.
- [ ] **Passo 5:** commit `G-Controller: scaricamento completo dei parametri con recupero dei mancanti`.

### Task 6: Scrittura dei parametri con rilettura

**File:**
- Modifica: `src/params/mod.rs`, `src/link.rs` (`Command::SetParam`), `src/sim.rs` (il veicolo finto accetta `PARAM_SET` e risponde con `PARAM_VALUE`; ha `fn set_armed(&self, on: bool)` e `fn clamp_param(&self, name, max)` per simulare un valore riletto diverso)

**Interfacce:**
- Produce:
  - `pub enum WriteError { Armed, UnknownParam, AlreadyPending }` con `Display` in italiano ("Il drone è armato: disarma prima di scrivere");
  - `pub enum WriteOutcome { Confirmed(f32), Mismatch { wanted: f32, got: f32 }, Timeout }`;
  - `ParamStore::begin_write(&mut self, name: &str, value: f32, armed: bool, now: Instant) -> Result<MavMessage, WriteError>`;
  - `ParamStore::take_outcomes(&mut self) -> Vec<(String, WriteOutcome)>`;
  - `ParamStore::pending(&self) -> impl Iterator<Item = &str>`.

**Regole da fissare:**
- **Invio:** `PARAM_SET` porta il `param_type` già noto del parametro.
- **Conferma:** è il `PARAM_VALUE` con lo stesso nome. Per i reali uguale se è lo stesso f32, esatto (`got == wanted`: la scheda rimanda il f32 salvato; +0 e −0 sono uguali, NaN non è uguale a niente); un valore scritto come testo si converte in f32 una volta sola; per i tipi interi, uguale se `got == wanted.round()`.
- **Ritentativi:** dopo 1,0 s senza risposta si rimanda, fino a 3 volte, poi `Timeout`.
- **Armato:** il controllo `armed` lo fa il worker con lo stato del veicolo al momento del comando.

- [ ] **Passo 1:** test che devono fallire:
  - `write_confirmed`;
  - `write_mismatch_reports_readback`: il veicolo finto limita `BATT_CAPACITY` a 4000; scrivendo 5000 si ottiene `Mismatch { wanted: 5000.0, got: 4000.0 }`;
  - `write_refused_when_armed`: `set_armed(true)`, poi `SetParam` dà un esito `Err(Armed)` registrato in `take_outcomes` come errore, e nessun `PARAM_SET` arriva al veicolo;
  - `write_timeout_after_three_retries`: il veicolo non risponde; dopo 4 invii, `Timeout`.
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** implementa. In `Shared` aggiungi `pub write_log: VecDeque<(String, Result<WriteOutcome, WriteError>)>`, perché l'interfaccia mostri ogni esito.
- [ ] **Passo 4:** PASS.
- [ ] **Passo 5:** commit `G-Controller: scrittura dei parametri con rilettura e blocco da armato`.

### Task 7: File `.parm`: lettura, scrittura, confronto

**File:**
- Crea: `src/params/file.rs`

**Interfacce:**
- Produce:
  - `pub fn parse_param_file(text: &str) -> Result<Vec<(String, f32)>, ParseError { line: usize, content: String }>`;
  - `pub fn write_param_file<'a>(it: impl Iterator<Item = (&'a str, f32)>) -> String`: righe `NOME,VALORE\n` in ordine alfabetico, valore con il `Display` di `f32` (la rappresentazione più corta che si rilegge uguale);
  - `pub struct Diff { pub changed: Vec<(String, f32 /*scheda*/, f32 /*file*/)>, pub only_board: Vec<String>, pub only_file: Vec<String> }`;
  - `pub fn compare(board: &ParamStore, file: &[(String, f32)]) -> Diff`, dove "uguale" segue la stessa regola della rilettura del task 6.

- [ ] **Passo 1:** test che devono fallire:
  - `parses_baseline_file`: la baseline dà 1000 voci, e `INS_ACC_ID` vale `4063750.0`;
  - `accepts_comma_tab_crlf_comments`: `"# c\r\nA,1\r\nB\t2.5\r\n\r\nC 3"` dà 3 voci;
  - `reports_bad_line`: `"A,1\nB,x\n"` dà `ParseError { line: 2, .. }`;
  - `roundtrip`: scrivere e poi rileggere restituisce gli stessi valori;
  - `compare_lists_changes`.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** PASS. **Passo 5:** commit `G-Controller: file dei parametri`.

### Task 8: Metadati dei parametri

**File:**
- Crea: `src/params/meta.rs`, `data/apm.pdef.json`, `tests/data/pdef_sample.json`

**Prima del codice:** chiedi all'utente il permesso di scaricare `apm.pdef.json` di ArduCopter da `https://autotest.ardupilot.org/Parameters/ArduCopter/apm.pdef.json`, dicendogli la dimensione (circa 1-2 MB). Lo si salva in `data/` e lo si incorpora con `include_str!`.

**Interfacce:**
- Produce:
  - `pub struct ParamMeta { pub display_name: String, pub description: String, pub units: Option<String>, pub range: Option<(f64, f64)>, pub values: Vec<(f64, String)>, pub bitmask: Vec<(u8, String)>, pub increment: Option<f64>, pub reboot_required: bool, pub read_only: bool, pub volatile: bool }`, con `fn set_bits(&self, value: f32) -> Option<Vec<SetBit<'_>>>` (i bit accesi con il nome dei metadati, `None` per i bit senza nome; `None` in tutto se non c'è maschera o il valore non è un intero da 0 a 2⁶⁴ − 1) e `fn bitmask_exact(value: f32) -> bool` (vero sotto 2²⁴: da lì in su il f32 ha perso i bit bassi e la scomposizione può sbagliare);
  - `pub struct MetaDb`, con `fn from_pdef_json(text: &str) -> Result<MetaDb, serde_json::Error>`, `fn get(&self, name: &str) -> Option<&ParamMeta>` e `fn embedded() -> &'static MetaDb` (`OnceLock`).

**Lettura tollerante:** si visita il JSON in modo generico (`serde_json::Value`). Ogni oggetto che ha la chiave `"Description"` è un parametro e il suo nome è la chiave. `Range.low`/`Range.high` e `Increment` possono essere stringhe o numeri. `Values` e `Bitmask` sono mappe con chiave numerica in stringa. `RebootRequired`, `ReadOnly` e `Volatile` possono essere `"True"` o `true` (il file di ArduPilot scrive `"True"`).

- [ ] **Passo 1:** test che devono fallire, con il file campione scritto a mano nello stesso formato:
  - `reads_range_units_values`: `BATT_FS_LOW_ACT` ha `values` che contiene `(2.0, "RTL")`; `BATT_LOW_VOLT` ha `units == Some("V")`;
  - `embedded_has_copter_params`: `embedded().get("FRAME_CLASS")` esiste e `embedded().get("BATT_CAPACITY").unwrap().units == Some("mAh")`.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** PASS. **Passo 5:** commit `G-Controller: metadati dei parametri di ArduCopter`.

### Task 9: Profilo della scheda e controlli della Panoramica

**File:**
- Crea: `G-Controller/profile/seacontroller.toml`, `src/profile.rs`, `src/checks.rs`

**Interfacce:**
- Consuma: `Vehicle` (task 3), i parametri (task 5) attraverso il trait qui sotto. Dal task 17 del Piano_Joypad i controlli non leggono più il veicolo: consumano i parametri e i `PilotFacts` del joypad.
- Produce:
  - `pub trait ParamLookup { fn value(&self, name: &str) -> Option<f32>; fn kind(&self, name: &str) -> Option<MavParamType>; fn all_read(&self) -> bool; }`, implementato da `ParamStore` (`all_read`: `missing() == Some(0)`) e da `HashMap<String, f32>` (valori senza tipo: REAL32; un elenco intero, `all_read` vero); i valori si confrontano con `params::same_value`;
  - `pub struct Profile { pub board: Board, pub sensors: Vec<SensorSpec>, pub recommended: Vec<Recommended>, pub groups: Vec<Group>, pub pieces: Vec<PieceSpec>, pub group_labels: Vec<GroupLabel> }`, letto con `Profile::from_toml(&str) -> Result<Profile, ProfileError>` e con il profilo incorporato `Profile::embedded()`;
  - `pub struct GroupLabel { pub prefix: String, pub label: String }`: le tabelle `[[group_label]]`, facoltative, danno il nome italiano di un gruppo dei metadati (`prefix`, per esempio `"BATT_"`); `Profile::group_label(&self, prefix: &str) -> Option<&str>` lo cerca;
  - `pub enum ProfileError { Toml(toml::de::Error), UnknownPiece(String), MissingRecommended { piece: String, param: String }, EmptyGroupLabel(String), RepeatedGroupLabel(String) }` (il task 17 del Piano_Joypad aggiunge `EmptyAuxLabel(u16)`, `RepeatedAux(u16)` e `VerifyMark(String)`), con `Display` in italiano: `from_toml` rifiuta il testo che non ha la forma del profilo, un pezzo senza controllo, un parametro di un pezzo (`PieceSpec::params`) senza il suo `[[recommended]]`, un `[[group_label]]` con prefisso o etichetta vuoti e un prefisso ripetuto;
  - `pub enum PieceKind { Telaio, Accel, Bussola, Joypad, Esc, Batteria, Failsafe, Iniziali, Notch }`, il controllo di un pezzo, scelto dal suo `id` nel profilo: `PieceKind::ALL`, `fn id(self) -> &'static str`, `fn from_id(id: &str) -> Option<PieceKind>` e `PieceSpec::kind(&self) -> Option<PieceKind>`. `evaluate` fa un `match` completo su `PieceKind`: un pezzo nuovo senza il suo controllo non compila;
  - `pub struct Recommended { pub param: String, pub value: f32, pub why: String, pub source: String }` (il task 17 del Piano_Joypad aggiunge `pub verify: bool`, il consigliato ancora da verificare, e rifiuta i campi sconosciuti);
  - `pub enum PieceStatus { Done, Partial, Todo, Blocked, AfterFlight, Unknown }` (`Unknown`: «Non letto»);
  - `pub struct PieceReport { pub id: String, pub number: u8, pub title: String, pub plan_ref: String, pub status: PieceStatus, pub detail: String }`;
  - `pub fn evaluate(p: &Profile, params: &dyn ParamLookup, pilot: &PilotFacts) -> Vec<PieceReport>` (dal task 17 del Piano_Joypad: prima aveva `v: &Vehicle`, che leggeva solo la radio).

**Contenuto del profilo** (valori dalla spec, Analisi telaio §2bis e decisioni del 29/11):
- `[board]`: `name = "FC_RPi3 · SeaController"`, `frame = "Quad X F450"`, `battery = "LiPo 3S 5000 mAh"`.
- `[[sensor]]`, sei voci con `key`, `label`, `chip`, `source`:
  - imu0 = ICM-45686 da `RAW_IMU`;
  - imu1 = LSM6DSV16X da `SCALED_IMU2`;
  - baro1 = BMP581 da `SCALED_PRESSURE2`, per primo: è il barometro principale (`BARO_PRIMARY 1` = BMP581 primario; ordine delle istanze confermato dal proprietario il 01/12);
  - baro0 = MS5611 da `SCALED_PRESSURE`, il secondario;
  - mag0 = IST8310 da `RAW_IMU`;
  - gps0 = NEO-M9N da `GPS_RAW_INT`.
- `[[recommended]]`:
  - batteria: `BATT_MONITOR 4`, `BATT_CAPACITY 5000`, `BATT_ARM_VOLT 11.3`, `BATT_LOW_VOLT 10.5`, `BATT_CRT_VOLT 10.2`, `BATT_FS_LOW_ACT 2`, `BATT_FS_CRT_ACT 1`, `MOT_BAT_VOLT_MAX 12.6`, `MOT_BAT_VOLT_MIN 9.9`;
  - telaio e uscite: `FRAME_CLASS 1`, `FRAME_TYPE 1`, `AHRS_ORIENTATION 0` (4 dal 01/12, dopo la revisione finale della base), `MOT_PWM_TYPE 2`, `RC_SPEED 1600`;
  - sensori: `BARO_PRIMARY 1`, `INS_GYRO_RATE 1`, `GPS1_RATE_MS 100`;
  - failsafe: `FS_THR_ENABLE 1`, `FS_EKF_ACTION 1`.
  
  Ognuno con `why` e `source`, per esempio `why = "3,4 V per cella su una LiPo 3S"`, `source = "Analisi telaio §2bis"`.
- `[[group]]` "Batteria": i 9 parametri della batteria qui sopra.
- `[[piece]]`, i 9 pezzi nell'ordine di lavoro:

| # | id | Titolo | Titolo breve (barra laterale, campo `short`) | Titolo breve della barra in alto (campo `bar_short`, altrimenti `short`) | Piano |
|---|---|---|---|---|---|
| 1 | telaio | Telaio e verso della scheda | Telaio e verso | Telaio e verso | 8.1 |
| 2 | accel | Accelerometri | Accelerometri | Accelerometri | 9.1 |
| 3 | bussola | Bussola | Bussola | Bussola | 9.2 |
| 4 | joypad | Joypad e modi di volo | Joypad e modi | Joypad | 9.3 |
| 5 | esc | ESC e motori | ESC e motori | ESC e motori | 9.4 |
| 6 | batteria | Batteria | Batteria | Batteria | 9.5 |
| 7 | failsafe | Failsafe | Failsafe | Failsafe | 9.6 |
| 8 | iniziali | Parametri iniziali | Parametri iniziali | Valori iniziali | 11 |
| 9 | notch | Filtro notch | Filtro notch | Filtro notch | 11.5 |

**Regole dei controlli** (solo dati veri). Prima di ogni regola: se lo scaricamento non è completo (`all_read` falso) e anche un solo parametro che il pezzo usa non è arrivato, il pezzo è Unknown («Non letto») e il dettaglio nomina i parametri mancanti; mai un verdetto su un valore non letto. Se lo scaricamento è completo, un parametro senza valore è assente sulla scheda: il pezzo si giudica con quello che c'è e il dettaglio aggiunge «X assente sulla scheda» (la regola della radio è sostituita dal pezzo joypad, Piano_Joypad task 17).

| Pezzo | Regola |
|---|---|
| telaio | Done se `FRAME_CLASS`, `FRAME_TYPE` e `AHRS_ORIENTATION` sono uguali ai consigliati; altrimenti Todo |
| accel | Done se almeno un `INS_ACCOFFS_*` ≠ 0 **e** almeno un `INS_ACC2OFFS_*` ≠ 0; Partial se solo uno dei due; Todo se nessuno |
| bussola | Done se almeno un `COMPASS_OFS_*` ≠ 0, altrimenti Todo |
| joypad (era radio) | Sostituito dal pezzo joypad: regola nel Piano_Joypad, task 17 |
| esc | Todo; il dettaglio dice "si segna quando la calibrazione si fa da G-Controller" (dalla scheda non si può sapere) |
| batteria, failsafe | Done se tutti i consigliati del gruppo sono uguali; Partial se almeno uno lo è; Todo se nessuno. Il dettaglio elenca i diversi come `NOME attuale (consigliato X)` |
| iniziali | Todo; il calcolo arriva col pezzo 8 |
| notch | Done se `INS_HNTCH_ENABLE == 1`, altrimenti AfterFlight |

- [ ] **Passo 1:** test che devono fallire, `evaluate` sulla baseline del 18/11 con `Vehicle::default()` (dal task 17 del Piano_Joypad con `PilotFacts::default()` al posto del veicolo):
  - telaio = Done;
  - accel = Todo;
  - bussola = Todo;
  - radio = Blocked (sostituito dal pezzo joypad, Piano_Joypad task 17);
  - esc = Todo;
  - batteria = Partial, con dettaglio che contiene "BATT_CAPACITY 3300 (consigliato 5000)";
  - failsafe = Partial (FS_THR_ENABLE e FS_EKF_ACTION uguali, BATT_FS_LOW_ACT diverso);
  - iniziali = Todo;
  - notch = AfterFlight.
  
  Più il test `embedded_profile_parses`: 9 pezzi, 6 sensori.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** PASS. **Passo 5:** commit `G-Controller: profilo della scheda e controlli della panoramica`.

### Task 10: Guscio dell'applicazione, tema e caratteri

**File:**
- Crea: `crates/gc-app/Cargo.toml` (`eframe = { version = "0.37", features = ["persistence"] }`, `gc-core = { path = "../gc-core", features = ["sim"] }`), `src/main.rs`, `src/app.rs`, `src/theme.rs`, `src/fmt.rs`, `src/widgets.rs`, `src/pages/mod.rs`, `assets/fonts/`

**Prima del codice:** chiedi all'utente il permesso di scaricare i TTF da Google Fonts: Barlow 400/500/600/700, Barlow Semi Condensed 600/700, JetBrains Mono 400/500/600 (licenza OFL, qualche centinaio di kB in tutto).

**Interfacce:**
- Consuma: `Gcs`, `Shared`, `Command` (task 2), `Profile`, `evaluate` (task 9).
- Produce:
  - `pub fn num(v: Option<f64>, decimals: usize) -> String` in `fmt.rs`: virgola decimale, "−" per i negativi, "—" se `None`;
  - `pub enum ThemeKind { Dark, Light }`;
  - `pub struct Tokens { pub bg, rail, panel, inset, line, line2, tx, tx2, tx3, acc, acc_ink, tgt, ok, warn, bad, off: Color32 }`, con `fn tokens(k: ThemeKind) -> Tokens` e `fn apply(ctx: &egui::Context, k: ThemeKind)`, che imposta `Visuals` e caratteri;
  - `pub trait Page { fn id(&self) -> &'static str; fn title(&self) -> &'static str; fn ui(&mut self, ui: &mut egui::Ui, cx: &mut PageCx); }`, dove `PageCx` dà accesso a `Gcs`, `Profile`, `Tokens`, `MetaDb`;
  - `GcApp`:
    - barra laterale con i gruppi "Scheda" (Panoramica, Stato dei sensori, Parametri) e "Configura" (i 9 pezzi numerati con icona di stato da `evaluate`; quelli non ancora costruiti mostrano "arriva dopo");
    - riquadro di collegamento in fondo alla barra (UDP/TCP e indirizzo, salvati con la persistenza di eframe);
    - barra in alto con titolo, contesto, modo, batteria, GPS, armato/disarmato e scelta del tema;
    - piè di pagina con l'ultimo STATUSTEXT, msg/s, età dell'heartbeat e pacchetti persi.
  - `main.rs`: `--sim` avvia `FakeVehicle::with_params` (baseline) verso `127.0.0.1:14550` e collega la GCS a `udpin:127.0.0.1:14550`.

**Valori dei token:** da `DESIGN.md`. Se non c'è ancora, dal CSS della bozza:

| Token | Scuro | Chiaro |
|---|---|---|
| bg | #0B1118 | #F3F4F6 |
| rail | #070C12 | #FFFFFF |
| panel | #101A25 | #FFFFFF |
| inset | #0C141D | #F6F7F9 |
| line | #1D2B3A | #D6DAE0 |
| line2 | #2A3B4E | #C3CAD3 |
| tx | #D8E4EE | #14181D |
| tx2 | #93A5B7 | #566272 |
| tx3 | #8798AA | #6B7684 |
| acc | #2FD3C6 | #1F6FEB |
| acc_ink | #04201D | #FFFFFF |
| tgt | #E46AD6 | #A82596 |
| ok | #3BE08A | #17803F |
| warn | #FFB547 | #A35A00 |
| bad | #FF5A5F | #C42B2F |
| off | #93A5B7 | #6B7684 |

- [ ] **Passo 1:** test che devono fallire:
  - `num_uses_comma_and_minus`: `num(Some(-0.42), 2) == "−0,42"`, `num(None, 1) == "—"`, `num(Some(1005.03), 2) == "1005,03"`;
  - `tokens_text_contrast`: il rapporto di contrasto WCAG di `tx2` su `panel` è ≥ 4,5 in entrambi i temi (funzione `contrast(a, b) -> f32` in `theme.rs`).
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** `cargo test --workspace` PASS. Poi `cargo run -p gc-app -- --sim`: si apre la finestra, il piè di pagina mostra "Collegato" e msg/s > 0, e il tema cambia con il pulsante. Confronta barra laterale, barra in alto e piè di pagina con le bozze (tasto 1), in tutti e due i temi.
- [ ] **Passo 5:** commit `G-Controller: guscio, temi e collegamento`.

### Task 11: Panoramica e drone dal vivo

**File:**
- Crea: `src/pages/panoramica.rs`, `src/drone.rs`

**Interfacce:**
- Consuma: `evaluate` (task 9), `Vehicle` (task 3).
- Produce:
  - `pub fn project(p: [f32; 3], cam: &Camera) -> egui::Pos2` e `pub struct Camera { pub az: f32, pub el: f32, pub center: Pos2, pub scale: f32 }`, in coordinate NED, con proiezione prospettica leggera (fattore `5 / (5 − profondità)`) come nella bozza;
  - `pub fn draw_drone(painter: &egui::Painter, att: (f32, f32), cam: &Camera, style: DroneStyle)`, con `DroneStyle { color, dashed: bool, axes: bool, ground: bool }`: Quad X con bracci a ±45°, 4 eliche, piastra, batteria sotto, assi X avanti / Y / Z neutri con etichetta.

**Come appare** (bozza, Panoramica):
- a sinistra la lista "Pronto al volo?": 9 righe con numero, titolo, chip di stato con icona ed etichetta, dettaglio con "piano X.Y", e il pulsante "Completa ora" sul primo pezzo non fatto, al posto della sua pastiglia di stato;
- a destra il drone dal vivo (rollio, beccheggio e rotta in cifre) e la lista dei sensori dal profilo, con valore e icona di stato;
- sotto, i messaggi PreArm.

Se manca un dato si mostra "—". Il chip "Non armabile" viene da `prearm_ok() == Some(false)`.

- [ ] **Passo 1:** test che deve fallire, `projection_matches_mockup`: con `az = 225°`, `el = 24°`, `center = (0,0)`, `scale = 100`, il punto `[1,0,0]` (avanti) cade a sinistra del centro e sopra, `[0,0,1]` (giù) cade sotto il centro, e l'origine cade sul centro.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** PASS. Poi `cargo run -p gc-app -- --sim`: la Panoramica mostra telaio Fatto (con il consigliato 0 di allora; dal 01/12 il consigliato è 4 e sulla baseline il telaio è Da fare), batteria Da completare con "BATT_CAPACITY 3300 (consigliato 5000)", radio Bloccato, e il drone si muove con l'assetto simulato. Confronto visivo con la bozza nei due temi.
- [ ] **Passo 5:** commit `G-Controller: panoramica e drone dal vivo`.

### Task 12: Stato dei sensori

**File:**
- Crea: `src/pages/stato.rs`, `src/lanes.rs`

**Interfacce:**
- Produce:
  - `pub struct Lanes { pub a: VecDeque<f32>, pub b: VecDeque<f32>, pub cap: usize }`, con `fn push(&mut self, a: f32, b: f32)` e `fn stats(v: &VecDeque<f32>) -> (f32 /*media*/, f32 /*deviazione std*/)`;
  - `pub fn draw_lanes(ui: &mut egui::Ui, lanes: &Lanes, limit: f32, unit: &str, names: [&str; 2], decimals: usize, t: &Tokens)`: due corsie con la stessa scala, linea neutra da 1,5 px, etichetta "nome · varia X unità", e al passaggio del mouse una riga verticale con i due valori.

**Come appare** (bozza, Stato):
- tabella per sensore con le colonne Controllo / Valore / Da dove arriva / Esito, solo con dati veri: dati in arrivo (dalla frequenza del messaggio), sano (bit di `SYS_STATUS`), campionamento impostato (`INS_GYRO_RATE`), temperatura, variazione negli ultimi 10 s;
- due grafici: gyro Z delle due IMU (`±0,6 °/s`) e quota dai due barometri (`±0,25 m`, dalla pressione: `Δh ≈ −8,43 m/hPa × Δp`, rispetto alla media della finestra).

La mappa della scheda resta fuori dalla base: serve l'export delle posizioni da Altium.

- [ ] **Passo 1:** test che deve fallire, `stats_mean_and_std`: `[1,2,3,4]` dà media 2,5 e deviazione ≈ 1,118 (deviazione della popolazione).
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** PASS, poi controllo visivo con `--sim`.
- [ ] **Passo 5:** commit `G-Controller: stato dei sensori`.

### Task 13: Parametri

**File:**
- Crea: `src/pages/parametri.rs`

**Interfacce:**
- Consuma: `ParamStore`, `WriteOutcome`, `Command::SetParam` (task 5 e 6), `parse_param_file`, `write_param_file`, `compare` (task 7), `MetaDb` (task 8), `Profile.recommended` e `Profile.groups` (task 9).
- Produce:
  - `pub struct Edits { map: BTreeMap<String, f32> }`, con `fn set(&mut self, name, v)`, `fn clear(&mut self)`, `fn len(&self)`;
  - `pub fn filter_rows<'a>(store: &'a ParamStore, q: &str, f: Filter, prof: &Profile, edits: &Edits) -> Vec<&'a Param>`;
  - `pub enum Filter { All, Modified, DiffersFromRecommended, Group(usize) }`.

**Comportamento da fissare:**
- La ricerca guarda nome e `display_name`/`description` dei metadati, senza distinguere maiuscole e minuscole.
- Il valore si modifica nella riga:
  - campo numerico con i limiti di `range`;
  - per i parametri con `values`, menu a tendina con le scelte "numero · etichetta";
  - una modifica mette il valore in ciano e il vecchio valore barrato a sinistra.
- Pannello di dettaglio:
  - titolo, descrizione, unità;
  - barra della scala con il valore attuale e il consigliato in magenta, ma solo se il profilo ha un consigliato;
  - "Perché" e "Da dove" del consigliato;
  - pulsanti "Usa il consigliato" e "Lascia com'è".
- Barra in basso: "N modifiche non scritte", Annulla, Scrivi sulla scheda. Il pulsante Scrivi è disattivato quando il drone è armato, con il motivo scritto accanto.
- Ogni esito arriva da `write_log`: confermato toglie la modifica; diverso lascia la riga rossa con il valore riletto; nessuna risposta lascia la riga rossa con "nessuna risposta".
- File: "Salva su file…" e "Carica da file…" con `rfd` (`rfd = "0.15"`, come SeaXterm). Caricare un file non scrive niente: riempie le modifiche. "Confronta con un file…" mostra il `Diff` in una finestra con le tre liste.

- [ ] **Passo 1:** test che devono fallire:
  - `filter_by_text_and_group`: sulla baseline, la ricerca "capacity" trova `BATT_CAPACITY`; il gruppo Batteria dà 9 righe;
  - `differs_from_recommended_on_baseline`: contiene `BATT_CAPACITY`, `BATT_CRT_VOLT`, `BATT_FS_LOW_ACT` e non contiene `BATT_LOW_VOLT`;
  - `loading_file_fills_edits_only`: dopo il caricamento `edits.len() == numero di differenze` e nessun comando inviato.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** PASS. Poi `--sim`:
  - cambia `BATT_CAPACITY` a 5000 e scrivi: la riga torna normale e il valore resta 5000;
  - con il veicolo finto armato (pulsante di debug solo in `--sim`) il pulsante Scrivi è disattivato;
  - salva su file e ricarica.
  
  Confronto con la bozza nei due temi.
- [ ] **Passo 5:** commit `G-Controller: pagina dei parametri`.

### Task 14: Verifica sulla scheda vera

**File:**
- Modifica: `G-Controller/Docs/Analisi_G-Controller.md` §10.1, con gli esiti.

Questa verifica la fa l'utente al banco, con la FC accesa e collegata in rete; l'agente prepara la lista e scrive gli esiti.
- [ ] **Passo 1:** `cargo build --release -p gc-app`; avvia `target/release/gc-app.exe` senza argomenti. Atteso: collegata via UDP 14550 entro 3 s, firmware `4.8.0 dev` nella barra in alto (letto su master, la scheda ha la 4.8.0-dev).
- [ ] **Passo 2:** Parametri: 1000 circa letti in meno di 10 s.
- [ ] **Passo 3:** Stato: le due IMU e i due barometri hanno dati in arrivo. Annota quale istanza è il BMP581, dal tipo di bus di `BARO1_DEVID`/`BARO2_DEVID`, e correggi il profilo se serve.
- [ ] **Passo 4:** annota se `SYS_STATUS` ha i bit `GYRO2`/`ACCEL2` e se in AltHold arriva `NAV_CONTROLLER_OUTPUT.alt_error`; servirà per la schermata di volo.
- [ ] **Passo 5:** scrivi un solo parametro innocuo concordato con l'utente (per esempio `BATT_CAPACITY` al valore vero della batteria, 5000) e verifica la rilettura.
- [ ] **Passo 6:** commit `G-Controller: verifica della base sulla scheda`.

---

## Dopo la base (piani separati)

Pezzi di configurazione nell'ordine della Panoramica (telaio e verso, accelerometri, bussola, radio, ESC e motori, batteria, failsafe, parametri iniziali, notch), poi la schermata di volo:
- mappa quadrata a sinistra, HUD a destra con sotto 3 + 3 strumenti, bordi trascinabili;
- orizzonte artificiale senza video;
- scala della quota automatica;
- mappe: OpenStreetMap per le strade ed Esri World Imagery per il satellite, con chiave gratuita di ArcGIS Location Platform, attribuzione obbligatoria e cache su disco. La cache su disco è una cache HTTP secondo i termini dei servizi: tiene solo quello che il pilota ha guardato, per il tempo che il servizio dichiara, e non è una mappa offline (niente zone scaricate); le tessere di Esri vanno su disco solo se la risposta lo permette (`Docs/Schermata_di_volo.md` §8).

La schermata di volo è fatta (`Docs/Piano_Volo.md`, `Docs/Schermata_di_volo.md`); la verifica del proprietario è in `Docs/Verifica_volo.md`.
