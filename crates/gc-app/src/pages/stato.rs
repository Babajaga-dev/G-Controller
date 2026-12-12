//! Stato dei sensori: i grafici di gyro Z e di quota e, per ogni sensore del
//! profilo, la tabella dei controlli con il loro esito. Ogni riga dice da dove
//! viene il valore; un esito compare solo quando la sua regola è vera (un bit di
//! salute, dati che arrivano, un parametro uguale al consigliato).

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use eframe::egui::{self, vec2, RichText, ScrollArea, Ui};
use gc_core::checks::ParamLookup;
use gc_core::link::{BoardIdentity, BoardUid, Gcs, LinkState, StreamRequest};
use gc_core::params::meta::MetaDb;
use gc_core::params::ParamStore;
use gc_core::profile::{Profile, SensorSpec};
use gc_core::vehicle::{Firmware, SensorHealth, SensorState};

use super::sensors::{
    baro_role, fix_and_satellites, norm, role_look, role_word, shared_bit, Satellites, Snapshot,
    BARO_PRIMARY,
};
use super::{Page, PageCx, PollCx};
use crate::app::checks_apply;
use crate::chrome::{
    firmware_kind_word, firmware_text, firmware_warning, ignored_notice, streams_notice, uid_text,
    NO_UID,
};
use crate::fmt::{num, with_unit, MISSING};
use crate::lanes::{draw_lanes, Lane, Lanes};
use crate::table::{table, Columns, Row, Verdict};
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_GAP};

const GYRO_RATE: &str = "INS_GYRO_RATE";
/// Scala dei due grafici: gyro Z in °/s, quota in m.
const GYRO_LIMIT: f32 = 0.6;
const ALTITUDE_LIMIT: f32 = 0.25;
/// Punti al massimo di una corsia: 10 s a 400 campioni al secondo.
const LANE_CAP: usize = 4_000;
/// Ogni quanto si guarda se i datagrammi ignorati crescono.
const GROWTH_EVERY: Duration = Duration::from_secs(2);

/// Quello che la tabella legge dalla scheda; vuoto se non c'è un collegamento
/// attivo, così non restano a schermo i dati dell'ultima sessione.
#[derive(Default)]
struct Reading {
    connected: bool,
    rates: BTreeMap<&'static str, f32>,
    sensors: Snapshot,
    gyro_rate: Option<f32>,
    /// La scheda seguita e come sono stati chiesti i flussi.
    board: Option<BoardIdentity>,
    streams: StreamRequest,
    /// La versione da AUTOPILOT_VERSION e se il veicolo è di ArduCopter.
    firmware: Option<Firmware>,
    copter: Option<bool>,
    /// La scheda non risponde alla richiesta della versione
    /// (`LinkStats::version_unanswered`).
    version_unanswered: bool,
    /// L'orologio della scheda è ripartito dopo un silenzio e si aspetta la
    /// versione per dire se è la stessa (`LinkStats::reboot_unconfirmed`).
    reboot_unconfirmed: bool,
    /// Dopo un silenzio l'orologio della scheda non è ancora confrontato con
    /// quello di prima (`LinkStats::clock_unchecked`).
    clock_unchecked: bool,
    /// La scheda non manda i messaggi richiesti (`LinkStats::streams_silent`).
    streams_silent: bool,
}

/// `INS_GYRO_RATE` letto dalla scheda; `None` finché non è arrivato, mentre è in
/// dubbio (una scrittura aperta o un valore incerto, `ParamLookup::value`) e durante
/// una rilettura, quando il valore è di prima: la stessa regola di `BARO_PRIMARY`
/// (`checks_apply`, solo una lettura finita).
fn gyro_rate(params: &ParamStore) -> Option<f32> {
    checks_apply(params.state())
        .then(|| params.value(GYRO_RATE))
        .flatten()
}

fn read(gcs: &Gcs, profile: &Profile) -> Reading {
    gcs.read(|s| {
        let Some(sensors) = Snapshot::read(s, profile) else {
            return Reading::default();
        };
        Reading {
            connected: true,
            rates: s.link.rate_by_msg.clone(),
            sensors,
            gyro_rate: gyro_rate(&s.params),
            board: s.link.board,
            streams: s.link.streams,
            firmware: s.vehicle.firmware,
            copter: s.vehicle.is_copter(),
            version_unanswered: s.link.version_unanswered,
            reboot_unconfirmed: s.link.reboot_unconfirmed,
            clock_unchecked: s.link.clock_unchecked,
            streams_silent: s.link.streams_silent,
        }
    })
}

/// Se un contatore cresce: lo si confronta con quello di almeno 2 s prima, così un
/// datagramma sperduto non resta un avviso per sempre. Senza collegamento, o con il
/// contatore azzerato (collegamento riaperto), si riparte.
#[derive(Debug, Default)]
struct Growth {
    last: Option<(u64, Instant)>,
    growing: bool,
}

impl Growth {
    fn update(&mut self, value: Option<u64>, now: Instant) {
        let Some(value) = value else {
            *self = Growth::default();
            return;
        };
        match self.last {
            Some((before, _)) if value < before => *self = Growth::default(),
            Some((before, at)) if now.duration_since(at) >= GROWTH_EVERY => {
                self.growing = value > before;
            }
            Some(_) => return,
            None => {}
        }
        self.last = Some((value, now));
    }

    /// Il conteggio da mostrare: solo mentre cresce.
    fn shown(&self) -> Option<u64> {
        self.last.map(|(n, _)| n).filter(|_| self.growing)
    }
}

/// Il perché di un UID che resta in attesa: la scheda non risponde alla
/// richiesta della versione (`LinkStats::version_unanswered`).
const VERSION_UNANSWERED: &str = "La scheda non risponde alla richiesta della versione: \
                                  identità non confermata, scritture bloccate";

/// Il perché di un'identità in attesa dopo un silenzio: l'orologio della
/// scheda è ripartito (`LinkStats::reboot_unconfirmed`).
const REBOOT_UNCONFIRMED: &str =
    "Orologio della scheda ripartito: si aspetta la versione per dire se è la stessa scheda";

/// Il perché di un'identità in attesa dopo un silenzio: l'orologio della
/// scheda non è ancora confrontato (`LinkStats::clock_unchecked`).
const CLOCK_UNCHECKED: &str = "Orologio della scheda da verificare: identità non confermata";

/// Il valore della richiesta dei flussi quando la scheda non manda i messaggi
/// richiesti (`LinkStats::streams_silent`).
const STREAMS_SILENT: &str = "la scheda non manda i messaggi richiesti";

/// Il perché sotto la tabella, in parole intere.
const STREAMS_SILENT_NOTICE: &str = "La scheda non manda i messaggi richiesti: l'heartbeat \
                                     arriva, ma dopo tre nuove richieste dei flussi i messaggi \
                                     di assetto, IMU e barometri tacciono, e i loro valori \
                                     restano «—». La richiesta si ripete ogni 30 s; se i \
                                     messaggi non tornano, ricollegarsi o riavviare la scheda.";

/// La tabella della scheda collegata: chi è, che firmware ha e come arrivano i
/// flussi. Il firmware sta anche qui perché alla finestra minima la barra in alto
/// non ha posto per il contesto: la versione e il suo tipo si leggono sempre.
fn link_rows(r: &Reading) -> Vec<Row> {
    let board = r.board.filter(|_| r.connected);
    let who = board.map_or_else(
        || MISSING.to_string(),
        |b| format!("SYSID {} · componente {}", b.system, b.component),
    );
    let uid = board.map_or_else(
        || MISSING.to_string(),
        |b| {
            // Accanto a «UID in attesa», quando le richieste della versione
            // restano senza risposta, il perché e che cosa comporta. La
            // tabella va a capo: il testo non si taglia.
            // Dopo un silenzio, il riavvio in attesa della versione e
            // l'orologio da verificare: l'identità non è confermata, e
            // si dice perché.
            if r.reboot_unconfirmed {
                format!("{}. {REBOOT_UNCONFIRMED}", uid_text(b.uid))
            } else if b.uid == BoardUid::Unknown && r.version_unanswered {
                format!("{}. {VERSION_UNANSWERED}", uid_text(b.uid))
            } else if r.clock_unchecked {
                format!("{}. {CLOCK_UNCHECKED}", uid_text(b.uid))
            } else {
                uid_text(b.uid)
            }
        },
    );
    let value = match (r.connected, r.streams) {
        (false, _) | (true, StreamRequest::None) => MISSING,
        (true, _) if r.streams_silent => STREAMS_SILENT,
        (true, StreamRequest::Waiting) => "in attesa di risposta",
        (true, StreamRequest::Intervals) => "accettata",
        (true, StreamRequest::Legacy) => "richiesta vecchia",
        (true, StreamRequest::Unanswered) => "senza risposta",
    };
    let mut streams = Row::new(
        "Richiesta dei flussi",
        value.to_string(),
        "COMMAND_ACK di SET_MESSAGE_INTERVAL".to_string(),
    );
    streams.verdict = match (r.connected, r.streams) {
        (true, _) if r.streams_silent => Some(Verdict::Warn("Senza dati")),
        (true, StreamRequest::Intervals) => Some(Verdict::Ok),
        (true, StreamRequest::Legacy) => Some(Verdict::Warn("Vecchia")),
        (true, StreamRequest::Unanswered) => Some(Verdict::Warn("Senza risposta")),
        _ => None,
    };
    let mut firmware = Row::new(
        "Firmware",
        // Senza la versione "—", come ogni valore che manca nella tabella.
        if r.connected && r.firmware.is_some() {
            firmware_text(r.copter, r.firmware)
        } else {
            MISSING.to_string()
        },
        "AUTOPILOT_VERSION".to_string(),
    );
    firmware.verdict = r
        .connected
        .then_some(r.firmware)
        .flatten()
        .and_then(|f| firmware_kind_word(f.kind))
        .map(Verdict::Warn);
    vec![
        Row::new("Scheda", who, "HEARTBEAT".to_string()),
        Row::new("UID", uid, "AUTOPILOT_VERSION".to_string()),
        firmware,
        streams,
    ]
}

/// Gli avvisi sotto la tabella della scheda, in parole intere.
fn link_notices(r: &Reading, ignored: Option<u64>) -> Vec<String> {
    if !r.connected {
        return Vec::new();
    }
    let mut out = Vec::new();
    out.extend(firmware_warning(r.firmware));
    if r.board.is_some_and(|b| b.uid == BoardUid::NotReported) {
        out.push(NO_UID.to_string());
    }
    out.extend(streams_notice(r.streams).map(str::to_string));
    if r.streams_silent {
        out.push(STREAMS_SILENT_NOTICE.to_string());
    }
    out.extend(ignored.map(ignored_notice));
    out
}

/// Tutto quello che serve a costruire le righe di un sensore.
struct Inputs<'a> {
    reading: &'a Reading,
    profile: &'a Profile,
    meta: &'a MetaDb,
    gyro: &'a Lanes,
    altitude: &'a Lanes,
}

/// "IMU 1 · ICM-45686": come il profilo chiama il sensore.
fn sensor_title(spec: &SensorSpec) -> String {
    format!("{} · {}", spec.label, spec.chip)
}

fn sensor_name(profile: &Profile, key: &str) -> String {
    profile
        .sensors
        .iter()
        .find(|s| s.key == key)
        .map_or_else(|| key.to_string(), sensor_title)
}

/// Le chiavi dei primi due sensori di un tipo, nell'ordine del profilo: sono le due
/// corsie del suo grafico (il profilo mette per primo il barometro principale).
fn lane_keys(profile: &Profile, kind: &str) -> [String; 2] {
    let mut keys = profile
        .sensors
        .iter()
        .map(|s| s.key.as_str())
        .filter(|k| kind_and_index(k).0 == kind);
    let first = keys
        .next()
        .map_or_else(|| format!("{kind}0"), str::to_string);
    let second = keys
        .next()
        .map_or_else(|| format!("{kind}1"), str::to_string);
    [first, second]
}

/// La corsia di un sensore nel suo grafico.
fn lane_of(profile: &Profile, key: &str) -> usize {
    let kind = kind_and_index(key).0;
    usize::from(lane_keys(profile, kind)[1] == key)
}

/// Il tipo del sensore (`imu`, `baro`, `mag`, `gps`) e la sua istanza dalla chiave del profilo.
fn kind_and_index(key: &str) -> (&str, usize) {
    let kind = key.trim_end_matches(|c: char| c.is_ascii_digit());
    (kind, key[kind.len()..].parse().unwrap_or(0))
}

/// Messaggi al secondo: con una cifra decimale sotto 10, per non scrivere "0"
/// accanto a un esito Ok quando ne arriva uno ogni due secondi. Si arrotonda
/// prima di scegliere il formato, così 9,96 diventa "10" e non "10,0".
fn rate_text(rate: f32) -> String {
    let tenths = (rate * 10.0).round() / 10.0;
    let decimals = usize::from(tenths > 0.0 && tenths < 10.0);
    format!("{} al secondo", num(Some(f64::from(rate)), decimals))
}

fn arriving(spec: &SensorSpec, r: &Reading) -> Row {
    let rate = r.rates.get(spec.source.as_str()).copied().unwrap_or(0.0);
    let mut row = Row::new(
        "Dati in arrivo",
        if r.connected {
            rate_text(rate)
        } else {
            MISSING.to_string()
        },
        format!("flusso {}", spec.source),
    );
    row.verdict = r.connected.then_some(if rate > 0.0 {
        Verdict::Ok
    } else {
        Verdict::Bad("Assenti")
    });
    row
}

/// La riga della salute di un sensore, dal verdetto di `Vehicle::sensor_health` (lo
/// stesso della Panoramica): sano se il bit è presente, abilitato e sano; presente ma
/// non abilitato è solo "disattivato". Prima del primo `SYS_STATUS` il valore è "—" e
/// l'esito il trattino grigio; senza collegamento non c'è né valore né esito.
/// `bits` dice quali bit di SYS_STATUS sono; se valgono per più sensori lo si aggiunge.
fn health_row(check: &'static str, key: &str, health: Option<SensorHealth>, bits: &str) -> Row {
    let mut source = format!("SYS_STATUS · bit {bits}");
    if let Some(shared) = shared_bit(key, health) {
        source += &format!(" · {shared}");
    }
    let mut row = Row::new(check, MISSING.to_string(), source);
    let Some(health) = health else {
        return row;
    };
    row.value = match health.state {
        SensorState::Unknown => "non noto",
        SensorState::NotPresent => "non presente",
        SensorState::Disabled => "disattivato",
        SensorState::Healthy => "sì",
        SensorState::Unhealthy => "no",
    }
    .to_string();
    row.verdict = Some(Verdict::Health(health.state));
    row
}

/// L'etichetta che i metadati di ArduPilot danno a un valore di `INS_GYRO_RATE`.
fn rate_label(meta: &MetaDb, v: f32) -> String {
    meta.get(GYRO_RATE)
        .and_then(|m| {
            m.values
                .iter()
                .find(|(k, _)| (*k - f64::from(v)).abs() < 0.5)
        })
        .map_or_else(|| num(Some(f64::from(v)), 0), |(_, label)| label.clone())
}

fn sampling(c: &Inputs) -> Row {
    let raw = c.reading.gyro_rate;
    let mut row = Row::new(
        "Campionamento impostato",
        raw.map_or_else(|| MISSING.to_string(), |v| rate_label(c.meta, v)),
        format!("parametro {GYRO_RATE}, uno per tutte le IMU"),
    );
    let wanted = c.profile.recommended_for(GYRO_RATE).map(|rec| rec.value);
    row.hint = wanted.map(|w| format!("consigliato {} · dal profilo", rate_label(c.meta, w)));
    row.verdict = raw.zip(wanted).map(|(v, w)| {
        if (v - w).abs() < 0.5 {
            Verdict::Ok
        } else {
            Verdict::Warn("Diverso")
        }
    });
    row
}

/// Variazione (deviazione standard) di una corsia negli ultimi 10 s; `None` quando il
/// sensore non manda più campioni (il suo valore è scaduto): allora "—", mai la
/// variazione di campioni vecchi accanto a "Dati in arrivo: Assenti".
fn variation(
    check: &'static str,
    lane: Option<&Lane>,
    decimals: usize,
    unit: &str,
    source: String,
) -> Row {
    let spread = lane.and_then(Lane::spread).map(f64::from);
    Row::new(check, with_unit(spread, decimals, unit), source)
}

fn rows_for(spec: &SensorSpec, index: usize, c: &Inputs) -> Vec<Row> {
    let r = c.reading;
    let (kind, i) = kind_and_index(&spec.key);
    let mut rows = vec![arriving(spec, r)];
    match kind {
        "imu" => {
            let imu = r.sensors.imu.get(i).copied().flatten();
            let health = r.sensors.health_at(index);
            // I bit sono per IMU solo se la scheda lo dice; senza dati vale il caso
            // comune di gc-core (un bit per tutte le IMU).
            let (check, bits) = if health.is_none_or(|h| h.shared) {
                (
                    "Giroscopi e accelerometri sani",
                    "giroscopi e accelerometri",
                )
            } else {
                (
                    "Giroscopio e accelerometro sani",
                    "giroscopio e accelerometro",
                )
            };
            rows.push(health_row(check, &spec.key, health, bits));
            rows.push(sampling(c));
            rows.push(Row::new(
                "Temperatura",
                with_unit(imu.and_then(|m| m.temp_c).map(f64::from), 1, "°C"),
                format!("{} · temperature", spec.source),
            ));
            rows.push(variation(
                "Variazione gyro Z",
                imu.map(|_| c.gyro.lane(lane_of(c.profile, &spec.key))),
                2,
                "°/s",
                format!("calcolata sugli ultimi 10 s · {} zgyro", spec.source),
            ));
        }
        "baro" => {
            let baro = r.sensors.baro.get(i).copied().flatten();
            let health = r.sensors.health_at(index);
            rows.push(health_row(
                "Barometro sano",
                &spec.key,
                health,
                "pressione assoluta",
            ));
            let role = baro_role(&spec.source, r.sensors.baro_primary);
            let role_value = if r.connected {
                role_word(role)
            } else {
                MISSING
            };
            rows.push(Row::new(
                "Ruolo",
                role_value.to_string(),
                format!("barometro preferito ({BARO_PRIMARY})"),
            ));
            rows.push(Row::new(
                "Pressione",
                with_unit(baro.map(|b| f64::from(b.press_hpa)), 2, "hPa"),
                format!("{} · press_abs", spec.source),
            ));
            rows.push(Row::new(
                "Temperatura",
                with_unit(baro.map(|b| f64::from(b.temp_c)), 1, "°C"),
                format!("{} · temperature", spec.source),
            ));
            rows.push(variation(
                "Variazione quota",
                baro.map(|_| c.altitude.lane(lane_of(c.profile, &spec.key))),
                3,
                "m",
                format!(
                    "calcolata sugli ultimi 10 s dalla pressione · {} press_abs",
                    spec.source
                ),
            ));
        }
        "mag" => {
            let health = r.sensors.health_at(index);
            rows.push(health_row("Bussola sana", &spec.key, health, "bussola"));
            let field = r.sensors.mag_mgauss.map(|m| norm(&m));
            rows.push(Row::new(
                "Campo magnetico",
                with_unit(field, 0, "mG"),
                format!("{} · xmag, ymag, zmag, modulo calcolato", spec.source),
            ));
        }
        "gps" => {
            let health = r.sensors.health_at(index);
            rows.push(health_row("GPS sano", &spec.key, health, "GPS"));
            let fix = r.sensors.gps.map_or_else(
                || MISSING.to_string(),
                |g| fix_and_satellites(g, Satellites::Full),
            );
            rows.push(Row::new(
                "Fix e satelliti",
                fix,
                format!("{} · fix_type, satellites_visible", spec.source),
            ));
        }
        _ => {}
    }
    rows
}

/// Un grafico a due corsie con i sensori del profilo che lo alimentano.
struct Series {
    keys: [String; 2],
    lanes: Lanes,
    /// Istante dell'ultimo campione messo in ogni corsia, per non ripetere un punto.
    last: [Option<u64>; 2],
}

impl Series {
    fn new(keys: [&str; 2]) -> Series {
        Series {
            keys: keys.map(str::to_string),
            lanes: Lanes::new(LANE_CAP),
            last: [None; 2],
        }
    }

    fn clear(&mut self) {
        self.lanes.clear();
        self.last = [None; 2];
    }

    /// Un punto per ogni campione nuovo di ogni sensore, ciascuno nel suo istante:
    /// se uno tace, o manca, l'altro va avanti da solo. Senza collegamento, o con
    /// nessuno dei due flussi in arrivo, il grafico si svuota: non restano i dati
    /// dell'ultima sessione.
    /// Le corsie seguono l'ordine del profilo: se cambia, si riparte da vuote.
    fn follow(&mut self, keys: [String; 2]) {
        if self.keys != keys {
            self.keys = keys;
            self.clear();
        }
    }

    fn feed(&mut self, r: &Reading, profile: &Profile, samples: [Option<(u64, f32)>; 2]) {
        let live = self
            .keys
            .iter()
            .filter_map(|k| profile.sensors.iter().find(|s| s.key == *k))
            .any(|s| r.rates.contains_key(s.source.as_str()));
        if !r.connected || !live {
            self.clear();
            return;
        }
        for (lane, sample) in samples.into_iter().enumerate() {
            match sample {
                Some((at_ms, value)) => {
                    if self.last[lane] != Some(at_ms) {
                        self.last[lane] = Some(at_ms);
                        self.lanes.push(lane, at_ms, value);
                    }
                }
                // Il valore del sensore è scaduto: la sua corsia si svuota, così né la
                // linea né la variazione mostrano campioni vecchi come attuali.
                None => {
                    self.last[lane] = None;
                    if lane == 0 {
                        self.lanes.a.clear();
                    } else {
                        self.lanes.b.clear();
                    }
                }
            }
        }
    }
}

pub struct Stato {
    /// Gyro Z in °/s delle due IMU.
    gyro: Series,
    /// Pressione in hPa dei due barometri; la quota si ricava al disegno.
    pressure: Series,
    /// Se i datagrammi ignorati crescono.
    ignored: Growth,
}

impl Stato {
    pub fn new() -> Stato {
        Stato {
            gyro: Series::new(["imu0", "imu1"]),
            pressure: Series::new(["baro0", "baro1"]),
            ignored: Growth::default(),
        }
    }

    /// Un campione per corsia, nell'ordine del profilo: la corsia di un sensore
    /// prende i valori della sua istanza sulla scheda.
    fn feed(&mut self, r: &Reading, profile: &Profile) {
        let gyro = lane_keys(profile, "imu");
        let imu = gyro.clone().map(|k| {
            let i = kind_and_index(&k).1;
            let sample = r.sensors.imu.get(i).copied().flatten();
            sample.map(|m| (m.at_ms, m.gyro_dps[2]))
        });
        self.gyro.follow(gyro);
        self.gyro.feed(r, profile, imu);
        let pressure = lane_keys(profile, "baro");
        let baro = pressure.clone().map(|k| {
            let i = kind_and_index(&k).1;
            let sample = r.sensors.baro.get(i).copied().flatten();
            sample.map(|b| (b.at_ms, b.press_hpa))
        });
        self.pressure.follow(pressure);
        self.pressure.feed(r, profile, baro);
    }
}

impl Page for Stato {
    fn id(&self) -> &'static str {
        "stato"
    }

    fn title(&self) -> &'static str {
        "Stato dei sensori"
    }

    /// I datagrammi ignorati si contano anche quando la pagina non è a schermo.
    fn poll(&mut self, cx: &PollCx) {
        let ignored = cx
            .gcs
            .read(|s| (s.link.state == LinkState::Connected).then_some(s.link.ignored_datagrams));
        self.ignored.update(ignored, cx.now);
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let reading = read(cx.gcs, cx.profile);
        self.feed(&reading, cx.profile);
        let altitude = self.pressure.lanes.altitude();
        let view = View {
            t: cx.tokens,
            profile: cx.profile,
            meta: cx.meta,
            reading: &reading,
            gyro: &self.gyro.lanes,
            altitude: &altitude,
            ignored: self.ignored.shown(),
        };
        ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| body(ui, &view));
    }
}

/// Quello che la pagina mostra, già letto.
struct View<'a> {
    t: &'a Tokens,
    profile: &'a Profile,
    meta: &'a MetaDb,
    reading: &'a Reading,
    gyro: &'a Lanes,
    altitude: &'a Lanes,
    /// I datagrammi ignorati, solo mentre crescono.
    ignored: Option<u64>,
}

/// La pagina, senza la parte che scorre.
fn body(ui: &mut Ui, view: &View) {
    let t = view.t;
    let inputs = Inputs {
        reading: view.reading,
        profile: view.profile,
        meta: view.meta,
        gyro: view.gyro,
        altitude: view.altitude,
    };
    let gyro_names = lane_keys(view.profile, "imu").map(|k| sensor_name(view.profile, &k));
    let baro_names = lane_keys(view.profile, "baro").map(|k| sensor_name(view.profile, &k));
    let tables: Vec<(&SensorSpec, Vec<Row>)> = view
        .profile
        .sensors
        .iter()
        .enumerate()
        .map(|(index, spec)| (spec, rows_for(spec, index, &inputs)))
        .collect();
    let link = link_rows(view.reading);
    let notices = link_notices(view.reading, view.ignored);
    let all = tables.iter().flat_map(|(_, rows)| rows).chain(&link);
    let columns = Columns::new(ui, t, all);
    ui.spacing_mut().item_spacing = vec2(PANEL_GAP, PANEL_GAP);
    widgets::titled_panel(
        ui,
        t,
        "La scheda collegata",
        "identità e flussi di telemetria",
        |_| {},
        |ui| {
            table(ui, t, columns, &link);
            if !notices.is_empty() {
                ui.add_space(8.0);
                widgets::panel_body(ui, 8, |ui| {
                    ui.spacing_mut().item_spacing.y = 6.0;
                    for notice in &notices {
                        notice_line(ui, t, notice);
                    }
                });
            }
        },
    );
    ui.columns(2, |cols| {
        let [a, b] = &gyro_names;
        widgets::titled_panel(
            &mut cols[0],
            t,
            "Gyro Z · due IMU",
            "ultimi 10 s · °/s",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 10, |ui| {
                    draw_lanes(ui, view.gyro, GYRO_LIMIT, "°/s", [a, b], 1, t);
                });
            },
        );
        let [a, b] = &baro_names;
        widgets::titled_panel(
            &mut cols[1],
            t,
            "Quota · due barometri",
            "ultimi 10 s · m",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 10, |ui| {
                    draw_lanes(ui, view.altitude, ALTITUDE_LIMIT, "m", [a, b], 2, t);
                });
            },
        );
    });
    for (spec, rows) in &tables {
        widgets::titled_panel(
            ui,
            t,
            &sensor_title(spec),
            &spec.source,
            |ui| {
                // Il ruolo di un barometro, con icona e parola, dal parametro letto.
                if kind_and_index(&spec.key).0 == "baro" {
                    let primary = view.reading.sensors.baro_primary;
                    let role = baro_role(&spec.source, primary).filter(|_| view.reading.connected);
                    let look = role_look(t, role);
                    widgets::chip(ui, look.color, look.icon, look.word);
                }
            },
            |ui| {
                table(ui, t, columns, rows);
                if let Some(note) = &spec.note {
                    ui.add_space(8.0);
                    widgets::panel_body(ui, 8, |ui| {
                        ui.add(
                            egui::Label::new(
                                RichText::new(note).font(Face::Body.font(12.5)).color(t.tx3),
                            )
                            .wrap(),
                        );
                    });
                }
            },
        );
    }
}

/// Un avviso in una riga: icona ambra e testo intero, che va a capo.
fn notice_line(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        widgets::icon(ui, Icon::Alert, 14.0, t.warn);
        ui.add(
            egui::Label::new(RichText::new(text).font(Face::Body.font(12.5)).color(t.tx)).wrap(),
        );
    });
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;

    use gc_core::vehicle::{Baro, Gps, Imu};

    use super::*;
    use crate::theme::{tokens, ThemeKind};
    use crate::widgets::Icon;

    fn profile() -> Profile {
        Profile::embedded()
    }

    fn spec(key: &str) -> SensorSpec {
        profile()
            .sensors
            .into_iter()
            .find(|s| s.key == key)
            .expect("sensore del profilo")
    }

    fn position(key: &str) -> usize {
        profile()
            .sensors
            .iter()
            .position(|s| s.key == key)
            .expect("sensore del profilo")
    }

    fn rows_with(key: &str, reading: &Reading, gyro: &Lanes, altitude: &Lanes) -> Vec<Row> {
        let profile = profile();
        let inputs = Inputs {
            reading,
            profile: &profile,
            meta: MetaDb::embedded(),
            gyro,
            altitude,
        };
        rows_for(&spec(key), position(key), &inputs)
    }

    fn rows(key: &str, reading: &Reading) -> Vec<Row> {
        let empty = Lanes::new(10);
        rows_with(key, reading, &empty, &empty)
    }

    fn health(state: SensorState, shared: bool) -> SensorHealth {
        SensorHealth {
            state,
            shared,
            bits: 0,
        }
    }

    /// Tutti i sensori nello stesso stato, con i bit di imu e barometri comuni.
    fn all(state: SensorState) -> Vec<Option<SensorHealth>> {
        profile()
            .sensors
            .iter()
            .map(|s| {
                Some(health(
                    state,
                    s.key.starts_with("imu") || s.key.starts_with("baro"),
                ))
            })
            .collect()
    }

    fn set_health(r: &mut Reading, key: &str, h: SensorHealth) {
        r.sensors.health[position(key)] = Some(h);
    }

    fn live() -> Reading {
        Reading {
            connected: true,
            rates: BTreeMap::from([("RAW_IMU", 25.0)]),
            sensors: Snapshot {
                health: all(SensorState::Healthy),
                ..Snapshot::default()
            },
            gyro_rate: Some(1.0),
            board: None,
            streams: StreamRequest::Intervals,
            firmware: None,
            copter: Some(true),
            version_unanswered: false,
            reboot_unconfirmed: false,
            clock_unchecked: false,
            streams_silent: false,
        }
    }

    fn imu(at_ms: u64, z: f32) -> Imu {
        Imu {
            at_ms,
            acc_g: [0.0; 3],
            gyro_dps: [0.0, 0.0, z],
            temp_c: Some(38.6),
        }
    }

    fn baro(at_ms: u64, hpa: f32) -> Baro {
        Baro {
            at_ms,
            press_hpa: hpa,
            temp_c: 46.6,
        }
    }

    #[test]
    fn without_a_link_nothing_is_shown_and_nothing_is_judged() {
        for key in ["imu0", "baro1", "mag0", "gps0"] {
            for r in rows(key, &Reading::default()) {
                assert_eq!(r.value, "—", "{key} {}", r.check);
                assert_eq!(r.verdict, None, "{key} {}", r.check);
            }
        }
    }

    #[test]
    fn imu_rows_follow_the_real_rules() {
        let table = rows("imu0", &live());
        assert_eq!(table[0].value, "25 al secondo");
        assert_eq!(table[0].verdict, Some(Verdict::Ok));
        assert_eq!(table[1].value, "sì");
        assert_eq!(
            table[1].verdict,
            Some(Verdict::Health(SensorState::Healthy))
        );
        assert_eq!(table[2].value, "2kHz");
        assert_eq!(table[2].verdict, Some(Verdict::Ok));
        assert_eq!(
            table[2].hint.as_deref(),
            Some("consigliato 2kHz · dal profilo")
        );
        // Senza un campione la temperatura e la variazione mancano e non si giudicano.
        assert_eq!(table[3].value, "—");
        assert_eq!(table[4].value, "—");
        assert!(table[3..].iter().all(|r| r.verdict.is_none()));
    }

    #[test]
    fn a_silent_or_unhealthy_sensor_is_reported() {
        let mut r = live();
        set_health(&mut r, "imu1", health(SensorState::Unhealthy, true));
        r.gyro_rate = Some(0.0);
        let table = rows("imu1", &r);
        assert_eq!(table[0].value, "0 al secondo");
        assert_eq!(table[0].verdict, Some(Verdict::Bad("Assenti")));
        assert_eq!(table[1].value, "no");
        assert_eq!(
            table[1].verdict,
            Some(Verdict::Health(SensorState::Unhealthy))
        );
        assert_eq!(table[2].value, "1kHz");
        assert_eq!(table[2].verdict, Some(Verdict::Warn("Diverso")));
    }

    #[test]
    fn slow_streams_keep_a_decimal() {
        assert_eq!(rate_text(0.5), "0,5 al secondo");
        assert_eq!(rate_text(0.0), "0 al secondo");
        assert_eq!(rate_text(9.94), "9,9 al secondo");
        assert_eq!(rate_text(9.96), "10 al secondo");
        assert_eq!(rate_text(0.04), "0 al secondo");
        assert_eq!(rate_text(25.0), "25 al secondo");
    }

    #[test]
    fn health_follows_the_vehicle_verdict() {
        let mut r = live();
        for (state, value) in [
            // SYS_STATUS non ancora arrivato (o scaduto): non si sa nulla, e lo si dice.
            (SensorState::Unknown, "non noto"),
            // Dichiarato ma non per questo sensore.
            (SensorState::NotPresent, "non presente"),
            // Presente ma non abilitato: spento, né bene né male.
            (SensorState::Disabled, "disattivato"),
            (SensorState::Healthy, "sì"),
            (SensorState::Unhealthy, "no"),
        ] {
            r.sensors.health = all(state);
            for key in ["imu0", "baro0", "mag0", "gps0"] {
                let row = &rows(key, &r)[1];
                assert_eq!(row.value, value, "{key} {state:?}");
                assert_eq!(row.verdict, Some(Verdict::Health(state)), "{key}");
            }
        }
    }

    #[test]
    fn a_shared_bit_is_said_and_a_per_imu_bit_is_not() {
        let mut r = live();
        let shared = rows("imu1", &r);
        assert_eq!(shared[1].check, "Giroscopi e accelerometri sani");
        assert_eq!(
            shared[1].source,
            "SYS_STATUS · bit giroscopi e accelerometri · comune alle due IMU"
        );
        // La scheda manda GYRO2 e ACCEL2: ogni IMU ha il suo verdetto.
        set_health(&mut r, "imu0", health(SensorState::Healthy, false));
        set_health(&mut r, "imu1", health(SensorState::Unhealthy, false));
        let own = rows("imu1", &r);
        assert_eq!(own[1].check, "Giroscopio e accelerometro sani");
        assert_eq!(own[1].source, "SYS_STATUS · bit giroscopio e accelerometro");
        assert_eq!(
            own[1].verdict,
            Some(Verdict::Health(SensorState::Unhealthy))
        );
        assert_eq!(
            rows("imu0", &r)[1].verdict,
            Some(Verdict::Health(SensorState::Healthy))
        );
        let baro = rows("baro0", &live());
        assert_eq!(
            baro[1].source,
            "SYS_STATUS · bit pressione assoluta · comune ai due barometri"
        );
        assert_eq!(rows("mag0", &live())[1].source, "SYS_STATUS · bit bussola");
    }

    #[test]
    fn before_connecting_the_imu_rows_claim_nothing_about_per_imu_bits() {
        // Senza collegamento non si è letto nulla: il testo è quello comune di gc-core
        // (un bit per tutte le IMU) e non cambia alla prima lettura.
        let disconnected = rows("imu1", &Reading::default());
        assert_eq!(disconnected[1].check, "Giroscopi e accelerometri sani");
        assert_eq!(
            disconnected[1].source,
            "SYS_STATUS · bit giroscopi e accelerometri"
        );
        assert_eq!(disconnected[1].value, "—");
        assert_eq!(disconnected[1].verdict, None);
        let mut r = live();
        r.sensors.health = all(SensorState::Unknown);
        let unknown = rows("imu1", &r);
        assert_eq!(unknown[1].check, disconnected[1].check);
        assert_eq!(unknown[1].source, disconnected[1].source);
    }

    #[test]
    fn a_verdict_reads_the_same_in_both_pages() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for (state, icon, color, word) in [
                (SensorState::Healthy, Icon::Check, t.ok, "Sano"),
                (SensorState::Unhealthy, Icon::Cross, t.bad, "Non sano"),
                (SensorState::Disabled, Icon::Dash, t.off, "Disattivato"),
                (SensorState::NotPresent, Icon::Dash, t.off, "Non presente"),
                (SensorState::Unknown, Icon::Dash, t.off, "Non noto"),
            ] {
                let mut r = live();
                r.sensors.health = all(state);
                let verdict = rows("mag0", &r)[1].verdict.expect("esito");
                let (from_table, from_overview) =
                    (verdict.look(&t), widgets::sensor_look(&t, state));
                for look in [from_table, from_overview] {
                    assert_eq!(
                        (look.icon, look.color, look.word),
                        (icon, color, word),
                        "{state:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn variation_shows_the_spread_of_the_lane() {
        let mut gyro = Lanes::new(10);
        gyro.push(0, 0, 1.0);
        gyro.push(0, 40, 3.0);
        gyro.push(1, 0, 0.5);
        let mut r = live();
        r.sensors.imu = [Some(imu(40, 3.0)), Some(imu(0, 0.5))];
        let table = rows_with("imu0", &r, &gyro, &Lanes::new(10));
        assert_eq!(table[4].value, "1,00 °/s");
        // Un punto solo non basta per una variazione.
        let table = rows_with("imu1", &r, &gyro, &Lanes::new(10));
        assert_eq!(table[4].value, "—");
    }

    #[test]
    fn baro_rows_show_pressure_temperature_and_altitude_spread() {
        let mut r = live();
        r.rates.insert("SCALED_PRESSURE2", 5.0);
        r.sensors.baro = [None, Some(baro(100, 1005.03))];
        // Il BMP581 (baro1) è la prima corsia: il profilo lo mette per primo.
        let mut pressure = Lanes::new(10);
        pressure.push(0, 0, 1000.0);
        pressure.push(0, 40, 1001.0);
        let altitude = pressure.altitude();
        let table = rows_with("baro1", &r, &Lanes::new(10), &altitude);
        assert_eq!(table[0].value, "5,0 al secondo");
        assert_eq!(table[1].value, "sì");
        assert_eq!(table[2].check, "Ruolo");
        assert_eq!(table[3].value, "1005,03 hPa");
        assert_eq!(table[4].value, "46,6 °C");
        // ±0,5 hPa attorno alla media sono ∓4,215 m: deviazione 4,215.
        assert_eq!(table[5].value, "4,215 m");
        // Il primo barometro non ha campioni.
        let table = rows("baro0", &r);
        assert_eq!(table[3].value, "—");
        assert_eq!(table[4].value, "—");
    }

    #[test]
    fn mag_and_gps_rows_show_field_and_fix() {
        let mut r = live();
        r.sensors.mag_mgauss = Some([300.0, 400.0, 0.0]);
        r.sensors.gps = Some(Gps {
            fix: 3,
            sats: Some(12),
            hdop: None,
        });
        let table = rows("mag0", &r);
        assert_eq!(table[1].value, "sì");
        assert_eq!(table[2].value, "500 mG");
        let table = rows("gps0", &r);
        assert_eq!(table[2].value, "3D · 12 satelliti");
        let table = rows("gps0", &live());
        assert_eq!(table[2].value, "—");
    }

    #[test]
    fn key_splits_into_kind_and_instance() {
        assert_eq!(kind_and_index("baro1"), ("baro", 1));
        assert_eq!(kind_and_index("gps0"), ("gps", 0));
    }

    fn feeding() -> (Series, Reading, Profile) {
        let mut r = live();
        r.rates.insert("SCALED_IMU2", 25.0);
        r.rates.insert("SCALED_PRESSURE", 5.0);
        r.rates.insert("SCALED_PRESSURE2", 5.0);
        (Series::new(["imu0", "imu1"]), r, profile())
    }

    fn samples(r: &Reading) -> [Option<(u64, f32)>; 2] {
        r.sensors.imu.map(|m| m.map(|m| (m.at_ms, m.gyro_dps[2])))
    }

    #[test]
    fn a_series_gets_one_point_per_new_sample() {
        let (mut series, mut r, profile) = feeding();
        r.sensors.imu = [Some(imu(1000, 0.1)), Some(imu(1001, 0.2))];
        // Lo stesso campione visto in tre fotogrammi vale un punto solo.
        for _ in 0..3 {
            series.feed(&r, &profile, samples(&r));
        }
        assert_eq!(series.lanes.a.values, [0.1]);
        // Solo la prima IMU ha un campione nuovo: la seconda non si ripete.
        r.sensors.imu[0] = Some(imu(1040, 0.3));
        series.feed(&r, &profile, samples(&r));
        assert_eq!(series.lanes.a.values, [0.1, 0.3]);
        assert_eq!(series.lanes.b.values, [0.2]);
        assert_eq!(series.lanes.b.at_ms, [1001]);
    }

    #[test]
    fn a_board_with_only_the_first_imu_still_draws_it() {
        let (mut series, mut r, profile) = feeding();
        r.sensors.imu = [Some(imu(1000, 0.1)), None];
        series.feed(&r, &profile, samples(&r));
        r.sensors.imu[0] = Some(imu(1040, 0.2));
        series.feed(&r, &profile, samples(&r));
        assert_eq!(series.lanes.a.values, [0.1, 0.2]);
        assert!(series.lanes.b.values.is_empty());
    }

    #[test]
    fn a_silent_imu_drops_out_of_the_window() {
        let (mut series, mut r, profile) = feeding();
        r.sensors.imu = [Some(imu(1000, 0.1)), Some(imu(1001, 0.2))];
        series.feed(&r, &profile, samples(&r));
        for k in 1..=300u64 {
            r.sensors.imu[0] = Some(imu(1000 + k * 40, 0.1));
            series.feed(&r, &profile, samples(&r));
        }
        assert!(series.lanes.b.values.is_empty());
        assert_eq!(series.lanes.b.spread(), None);
        assert!(series.lanes.a.spread().is_some());
    }

    #[test]
    fn pressure_series_follows_the_two_barometers() {
        let (_, mut r, profile) = feeding();
        let mut series = Series::new(["baro0", "baro1"]);
        let samples = |r: &Reading| r.sensors.baro.map(|b| b.map(|b| (b.at_ms, b.press_hpa)));
        r.sensors.baro = [Some(baro(500, 1005.9)), Some(baro(502, 1005.0))];
        series.feed(&r, &profile, samples(&r));
        r.sensors.baro = [Some(baro(700, 1005.8)), Some(baro(702, 1005.1))];
        series.feed(&r, &profile, samples(&r));
        assert_eq!(series.lanes.a.values, [1005.9, 1005.8]);
        assert_eq!(series.lanes.b.values, [1005.0, 1005.1]);
    }

    #[test]
    fn a_reboot_restarts_the_lane() {
        let (mut series, mut r, profile) = feeding();
        r.sensors.imu = [Some(imu(50_000, 0.1)), Some(imu(50_001, 0.2))];
        series.feed(&r, &profile, samples(&r));
        // La scheda riparte: il suo tempo torna indietro.
        r.sensors.imu = [Some(imu(300, 0.5)), Some(imu(301, 0.6))];
        series.feed(&r, &profile, samples(&r));
        assert_eq!(series.lanes.a.values, [0.5]);
        assert_eq!(series.lanes.b.values, [0.6]);
    }

    #[test]
    fn a_series_is_emptied_on_disconnect_and_when_no_stream_arrives() {
        let (mut series, mut r, profile) = feeding();
        r.sensors.imu = [Some(imu(1000, 0.1)), Some(imu(1001, 0.2))];
        series.feed(&r, &profile, samples(&r));
        assert_eq!(series.lanes.newest(), Some(1001));
        // Nessuno dei due flussi arriva più (i campioni restano nel veicolo).
        let mut quiet = live();
        quiet.rates.clear();
        quiet.sensors.imu = r.sensors.imu;
        series.feed(&quiet, &profile, samples(&quiet));
        assert_eq!(series.lanes.newest(), None);
        assert_eq!(series.last, [None; 2]);
        // Scollegato.
        series.feed(&r, &profile, samples(&r));
        assert_eq!(series.lanes.newest(), Some(1001));
        let gone = Reading {
            sensors: Snapshot {
                imu: r.sensors.imu,
                ..Snapshot::default()
            },
            ..Reading::default()
        };
        series.feed(&gone, &profile, samples(&gone));
        assert_eq!(series.lanes.newest(), None);
        assert_eq!(series.lanes.a.values, VecDeque::new());
    }

    #[test]
    fn an_expired_sensor_shows_no_variation_and_empties_its_lane() {
        let (mut series, mut r, profile) = feeding();
        r.sensors.imu = [Some(imu(1000, 0.1)), Some(imu(1001, 0.2))];
        series.feed(&r, &profile, samples(&r));
        r.sensors.imu = [Some(imu(1040, 0.3)), Some(imu(1041, 0.5))];
        series.feed(&r, &profile, samples(&r));
        assert!(series.lanes.b.spread().is_some());
        // La seconda IMU tace: il suo valore è scaduto (None) mentre la prima va avanti.
        r.sensors.imu = [Some(imu(1080, 0.2)), None];
        r.rates.insert("SCALED_IMU2", 0.0);
        series.feed(&r, &profile, samples(&r));
        assert!(series.lanes.b.values.is_empty(), "corsia vecchia");
        assert_eq!(series.lanes.a.values, [0.1, 0.3, 0.2]);
        let table = rows_with("imu1", &r, &series.lanes, &Lanes::new(10));
        assert_eq!(table[0].verdict, Some(Verdict::Bad("Assenti")));
        assert_eq!(table[3].value, "—", "temperatura");
        assert_eq!(table[4].value, "—", "variazione");
        // Anche con la corsia ancora piena, senza campione la variazione è "—".
        let mut full = Lanes::new(10);
        full.push(1, 0, 1.0);
        full.push(1, 40, 3.0);
        let table = rows_with("imu1", &r, &full, &Lanes::new(10));
        assert_eq!(table[4].value, "—");
        r.sensors.imu[1] = Some(imu(1081, 0.0));
        let table = rows_with("imu1", &r, &full, &Lanes::new(10));
        assert_eq!(table[4].value, "1,00 °/s");
    }

    #[test]
    fn ignored_datagrams_are_shown_only_while_they_grow() {
        let start = Instant::now();
        let at = |ms: u64| start + Duration::from_millis(ms);
        let mut g = Growth::default();
        g.update(Some(0), at(0));
        assert_eq!(g.shown(), None);
        g.update(Some(1), at(1_999));
        assert_eq!(g.shown(), None, "prima dei 2 s non si confronta");
        g.update(Some(1), at(2_000));
        assert_eq!(g.shown(), Some(1));
        // Fermo per 2 s: l'avviso sparisce.
        g.update(Some(1), at(4_000));
        assert_eq!(g.shown(), None);
        g.update(Some(9), at(6_000));
        assert_eq!(g.shown(), Some(9));
        // Collegamento riaperto (contatore azzerato) o perso: si riparte.
        g.update(Some(0), at(6_500));
        assert_eq!(g.shown(), None);
        g.update(Some(5), at(8_500));
        assert_eq!(g.shown(), Some(5));
        g.update(None, at(9_000));
        assert_eq!(g.shown(), None);
    }

    fn board(uid: BoardUid) -> Option<BoardIdentity> {
        Some(BoardIdentity {
            system: 1,
            component: 1,
            uid,
        })
    }

    /// `INS_GYRO_RATE` con una scrittura aperta non è noto: la riga dice «—».
    #[test]
    fn a_gyro_rate_in_doubt_is_unknown() {
        let mut store = ParamStore::new();
        let now = Instant::now();
        store.set_target((1, 1));
        store.on_heartbeat(now, false);
        store.start_download(now);
        store.on_param_value(
            &mavlink::dialects::ardupilotmega::PARAM_VALUE_DATA {
                param_value: 1.0,
                param_count: 1,
                param_index: 0,
                param_id: mavlink::types::CharArray::from(GYRO_RATE),
                param_type: mavlink::dialects::ardupilotmega::MavParamType::MAV_PARAM_TYPE_INT8,
            },
            now,
        );
        assert_eq!(gyro_rate(&store), Some(1.0));
        store
            .begin_write(GYRO_RATE, 2.0, false, now)
            .expect("scrittura");
        assert_eq!(gyro_rate(&store), None);
    }

    /// Durante una rilettura (dopo un ritorno della stessa scheda) il valore di
    /// prima non si mostra come attuale: «—» finché la lettura non è finita.
    #[test]
    fn a_gyro_rate_from_before_a_reread_is_not_shown() {
        let mut store = ParamStore::new();
        let now = Instant::now();
        store.set_target((1, 1));
        store.start_download(now);
        let value = mavlink::dialects::ardupilotmega::PARAM_VALUE_DATA {
            param_value: 1.0,
            param_count: 1,
            param_index: 0,
            param_id: mavlink::types::CharArray::from(GYRO_RATE),
            param_type: mavlink::dialects::ardupilotmega::MavParamType::MAV_PARAM_TYPE_INT8,
        };
        store.on_param_value(&value, now);
        assert_eq!(gyro_rate(&store), Some(1.0));
        store.start_download(now);
        assert!(store.get(GYRO_RATE).is_some(), "il valore di prima c'è");
        assert_eq!(gyro_rate(&store), None);
        store.on_param_value(&value, now);
        assert_eq!(gyro_rate(&store), Some(1.0));
    }

    #[test]
    fn the_baro_role_row_reads_baro_primary_from_the_board() {
        let mut r = live();
        // Non letto: "—", per tutti e due.
        for key in ["baro0", "baro1"] {
            assert_eq!(rows(key, &r)[2].value, "—", "{key}");
        }
        r.sensors.baro_primary = Some(1.0);
        assert_eq!(rows("baro1", &r)[2].value, "Primario");
        assert_eq!(rows("baro0", &r)[2].value, "Secondario");
        r.sensors.baro_primary = Some(0.0);
        assert_eq!(rows("baro0", &r)[2].value, "Primario");
        assert_eq!(rows("baro1", &r)[2].value, "Secondario");
        assert!(rows("baro0", &r)[2].source.contains("BARO_PRIMARY"));
        // Un valore che non nomina uno dei due: non si sa, "—" per tutti e due.
        r.sensors.baro_primary = Some(2.0);
        for key in ["baro0", "baro1"] {
            assert_eq!(rows(key, &r)[2].value, "—", "{key}");
        }
        // Senza collegamento nessun ruolo, anche con il valore di prima.
        let gone = Reading {
            sensors: r.sensors.clone(),
            ..Reading::default()
        };
        assert_eq!(rows("baro0", &gone)[2].value, "—");
    }

    #[test]
    fn the_lanes_follow_the_profile_order() {
        let profile = profile();
        // Il profilo mette il BMP581 (baro1) per primo.
        assert_eq!(lane_keys(&profile, "baro"), ["baro1", "baro0"]);
        assert_eq!(lane_keys(&profile, "imu"), ["imu0", "imu1"]);
        assert_eq!(lane_of(&profile, "baro1"), 0);
        assert_eq!(lane_of(&profile, "baro0"), 1);
        let mut stato = Stato::new();
        let mut r = live();
        r.rates.insert("SCALED_PRESSURE", 5.0);
        r.rates.insert("SCALED_PRESSURE2", 5.0);
        r.sensors.baro = [Some(baro(100, 1000.0)), Some(baro(101, 1005.0))];
        stato.feed(&r, &profile);
        // La prima corsia è quella del BMP581 (SCALED_PRESSURE2).
        assert_eq!(stato.pressure.lanes.a.values, [1005.0]);
        assert_eq!(stato.pressure.lanes.b.values, [1000.0]);
    }

    #[test]
    fn the_board_table_shows_the_firmware_with_its_kind() {
        use gc_core::vehicle::FirmwareKind;
        let mut r = live();
        let row = |r: &Reading| link_rows(r).remove(2);
        assert_eq!(row(&r).check, "Firmware");
        assert_eq!(row(&r).value, "—");
        assert_eq!(row(&r).verdict, None);
        let version = |kind| {
            Some(Firmware {
                major: 4,
                minor: 7,
                patch: 0,
                kind,
            })
        };
        r.firmware = version(FirmwareKind::Official);
        assert_eq!(row(&r).value, "ArduCopter 4.7.0");
        assert_eq!(row(&r).verdict, None);
        assert!(link_notices(&r, None).is_empty());
        r.firmware = version(FirmwareKind::Beta(1));
        assert_eq!(row(&r).value, "ArduCopter 4.7.0 beta 2");
        assert_eq!(row(&r).verdict, Some(Verdict::Warn("Beta")));
        let notices = link_notices(&r, None);
        assert_eq!(notices.len(), 1, "{notices:?}");
        assert!(notices[0].contains("non un rilascio ufficiale"));
        // Senza collegamento niente.
        let gone = Reading {
            firmware: r.firmware,
            ..Reading::default()
        };
        assert_eq!(row(&gone).value, "—");
        assert!(link_notices(&gone, None).is_empty());
    }

    #[test]
    fn the_board_table_says_who_the_board_is_and_how_the_streams_arrive() {
        let mut r = live();
        r.board = board(BoardUid::Unknown);
        let rows = link_rows(&r);
        assert_eq!(rows[0].value, "SYSID 1 · componente 1");
        assert_eq!(rows[1].value, "UID in attesa");
        assert_eq!(rows[3].value, "accettata");
        assert_eq!(rows[3].verdict, Some(Verdict::Ok));
        assert!(link_notices(&r, None).is_empty());
        r.board = board(BoardUid::Known {
            uid: 0xAB,
            uid2: [0; 18],
        });
        assert_eq!(link_rows(&r)[1].value, "00000000000000AB");
        r.board = board(BoardUid::NotReported);
        r.streams = StreamRequest::Legacy;
        let rows = link_rows(&r);
        assert_eq!(rows[1].value, "non fornito");
        assert_eq!(rows[3].verdict, Some(Verdict::Warn("Vecchia")));
        let notices = link_notices(&r, Some(3));
        assert_eq!(notices.len(), 3, "{notices:?}");
        assert!(notices[0].contains("non si distinguono"));
        assert!(notices[1].contains("REQUEST_DATA_STREAM"));
        assert!(notices[2].contains("3 datagrammi ignorati"));
        r.streams = StreamRequest::Unanswered;
        assert_eq!(
            link_rows(&r)[3].verdict,
            Some(Verdict::Warn("Senza risposta"))
        );
        for quiet in [StreamRequest::None, StreamRequest::Waiting] {
            r.streams = quiet;
            assert_eq!(link_rows(&r)[3].verdict, None);
        }
        // Senza collegamento niente, nemmeno la scheda di prima.
        let gone = Reading {
            board: board(BoardUid::NotReported),
            streams: StreamRequest::Legacy,
            ..Reading::default()
        };
        assert!(link_rows(&gone)
            .iter()
            .all(|row| row.value == "—" && row.verdict.is_none()));
        assert!(link_notices(&gone, Some(3)).is_empty());
    }

    #[test]
    fn the_uid_row_says_when_the_board_does_not_answer_the_version_request() {
        let mut r = live();
        r.board = board(BoardUid::Unknown);
        r.version_unanswered = true;
        assert_eq!(
            link_rows(&r)[1].value,
            "UID in attesa. La scheda non risponde alla richiesta della versione: \
             identità non confermata, scritture bloccate"
        );
        // Con un UID arrivato, o mentre si aspetta ancora, solo l'UID.
        r.board = board(BoardUid::NotReported);
        assert_eq!(link_rows(&r)[1].value, "non fornito");
        r.board = board(BoardUid::Unknown);
        r.version_unanswered = false;
        assert_eq!(link_rows(&r)[1].value, "UID in attesa");
    }

    #[test]
    fn the_uid_row_says_why_the_identity_waits_after_a_silence() {
        let mut r = live();
        r.board = board(BoardUid::Unknown);
        r.reboot_unconfirmed = true;
        r.version_unanswered = true;
        assert_eq!(
            link_rows(&r)[1].value,
            format!("UID in attesa. {REBOOT_UNCONFIRMED}")
        );
        r.reboot_unconfirmed = false;
        r.version_unanswered = false;
        r.board = board(BoardUid::NotReported);
        r.clock_unchecked = true;
        assert_eq!(
            link_rows(&r)[1].value,
            format!("non fornito. {CLOCK_UNCHECKED}")
        );
        r.clock_unchecked = false;
        assert_eq!(link_rows(&r)[1].value, "non fornito");
    }

    #[test]
    fn the_streams_row_says_when_the_board_does_not_send_them() {
        let mut r = live();
        r.streams_silent = true;
        let row = &link_rows(&r)[3];
        assert_eq!(row.value, STREAMS_SILENT);
        assert_eq!(row.verdict, Some(Verdict::Warn("Senza dati")));
        assert!(link_notices(&r, None).contains(&STREAMS_SILENT_NOTICE.to_string()));
        r.streams_silent = false;
        assert_eq!(link_rows(&r)[3].value, "accettata");
        assert!(link_notices(&r, None).is_empty());
        // Senza collegamento niente.
        let gone = Reading {
            streams_silent: true,
            ..Reading::default()
        };
        assert_eq!(link_rows(&gone)[3].value, MISSING);
        assert!(link_notices(&gone, None).is_empty());
    }

    /// Nessun testo della pagina ha due spazi di fila: una continuazione di
    /// riga senza `\` li lascia in mezzo alla frase, e il giro di
    /// disposizione non li vede. Vista fallire con l'avviso dei flussi muti.
    #[test]
    fn the_page_texts_have_single_spaces() {
        let mut texts: Vec<String> = [
            VERSION_UNANSWERED,
            REBOOT_UNCONFIRMED,
            CLOCK_UNCHECKED,
            STREAMS_SILENT,
            STREAMS_SILENT_NOTICE,
        ]
        .map(str::to_string)
        .to_vec();
        let mut r = live();
        r.streams_silent = true;
        r.version_unanswered = true;
        r.board = board(BoardUid::Unknown);
        for reboot in [false, true] {
            r.reboot_unconfirmed = reboot;
            r.clock_unchecked = !reboot;
            for row in link_rows(&r) {
                texts.push(row.check.to_string());
                texts.push(row.value);
                texts.push(row.source);
            }
            texts.extend(link_notices(&r, Some(2)));
        }
        for text in texts {
            assert!(!text.contains("  "), "spazi doppi: {text}");
        }
    }

    // --- Disposizione: nessun testo accorciato o sovrapposto. -----------------------

    /// La lettura con i testi più lunghi: ogni flusso in arrivo, bit comuni, valori
    /// larghi, la scheda senza UID, la richiesta vecchia e altri mittenti.
    fn widest_reading(state: SensorState, streams: StreamRequest) -> Reading {
        let mut r = live();
        for source in [
            "RAW_IMU",
            "SCALED_IMU2",
            "SCALED_PRESSURE",
            "SCALED_PRESSURE2",
            "SCALED_IMU",
            "GPS_RAW_INT",
        ] {
            r.rates.insert(source, 9.94);
        }
        r.sensors.health = all(state);
        r.sensors.imu = [Some(imu(1000, -0.5)), Some(imu(1001, 0.5))];
        r.sensors.baro = [Some(baro(1000, 1013.25)), Some(baro(1001, 1013.26))];
        r.sensors.mag_mgauss = Some([-32768.0; 3]);
        r.sensors.gps = Some(Gps {
            fix: 5,
            sats: Some(99),
            hdop: Some(655.34),
        });
        r.gyro_rate = Some(7.0);
        r.board = board(BoardUid::NotReported);
        r.streams = streams;
        r.firmware = Some(Firmware {
            major: 4,
            minor: 10,
            patch: 10,
            kind: gc_core::vehicle::FirmwareKind::Alpha(63),
        });
        r.sensors.baro_primary = Some(1.0);
        r
    }

    fn lanes_with_data() -> Lanes {
        let mut lanes = Lanes::new(LANE_CAP);
        for k in 0..250u64 {
            let v = ((k % 7) as f32 - 3.0) * 0.2;
            lanes.push(0, k * 40, v);
            lanes.push(1, k * 40 + 1, -v);
        }
        lanes
    }

    fn sweep(kind: ThemeKind, scales: &[f32]) {
        use crate::testkit::{self, SIZES};
        let profile = profile();
        let t = tokens(kind);
        let data = lanes_with_data();
        let altitude = data.altitude();
        let empty = Lanes::new(10);
        let with_primary = |mut r: Reading, primary: Option<f32>| {
            r.sensors.baro_primary = primary;
            r
        };
        // La terza lettura: la scheda che non risponde alla richiesta della
        // versione, con la frase lunga nella colonna «Valore» dell'UID.
        let unanswered = |mut r: Reading| {
            r.board = board(BoardUid::Unknown);
            r.version_unanswered = true;
            r
        };
        // Le due letture dei testi dopo un silenzio: il riavvio tenuto con
        // «UID in attesa», e l'orologio da verificare con un UID noto (il
        // testo più lungo).
        let held = |mut r: Reading| {
            r.board = board(BoardUid::Unknown);
            r.reboot_unconfirmed = true;
            r
        };
        // La scheda che non manda i messaggi richiesti: la frase nella
        // colonna «Valore» dei flussi e l'avviso sotto la tabella.
        let silent = |mut r: Reading| {
            r.streams_silent = true;
            r
        };
        let clock = |mut r: Reading| {
            r.board = board(BoardUid::Known {
                uid: 0x0123_4567_89AB_CDEF,
                uid2: [0xAB; 18],
            });
            r.clock_unchecked = true;
            r
        };
        let readings = [
            (Reading::default(), None),
            (
                with_primary(
                    widest_reading(SensorState::NotPresent, StreamRequest::Legacy),
                    Some(1.0),
                ),
                Some(u64::MAX),
            ),
            (
                with_primary(
                    widest_reading(SensorState::Unhealthy, StreamRequest::Unanswered),
                    Some(0.0),
                ),
                Some(1),
            ),
            (
                with_primary(
                    unanswered(widest_reading(SensorState::Unknown, StreamRequest::Waiting)),
                    None,
                ),
                None,
            ),
            (
                with_primary(
                    held(widest_reading(SensorState::Unknown, StreamRequest::Waiting)),
                    None,
                ),
                None,
            ),
            (
                with_primary(
                    clock(widest_reading(SensorState::Unknown, StreamRequest::Waiting)),
                    None,
                ),
                None,
            ),
            (
                with_primary(
                    silent(widest_reading(SensorState::Unknown, StreamRequest::Legacy)),
                    None,
                ),
                Some(u64::MAX),
            ),
        ];
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for (n, (reading, ignored)) in readings.iter().enumerate() {
                    let graphs = if reading.connected {
                        (&data, &altitude)
                    } else {
                        (&empty, &empty)
                    };
                    let view = View {
                        t: &t,
                        profile: &profile,
                        meta: MetaDb::embedded(),
                        reading,
                        gyro: graphs.0,
                        altitude: graphs.1,
                        ignored: *ignored,
                    };
                    let case = testkit::case(size, kind, ppp, &format!("lettura {n}"));
                    let shot = testkit::draw(&ctx, size, egui::style::ScrollStyle::solid(), |ui| {
                        body(ui, &view)
                    });
                    testkit::check(&shot, &case);
                    // Nessun testo disegnato con due spazi di fila.
                    for d in &shot.texts {
                        assert!(!d.text.contains("  "), "{case}: spazi doppi: {}", d.text);
                    }
                    // Il ruolo di ogni barometro, sul suo pannello: la pastiglia accanto
                    // al titolo e il valore della riga "Ruolo".
                    let (bmp, ms) = match reading.sensors.baro_primary {
                        Some(p) if reading.connected && p == 1.0 => ("Primario", "Secondario"),
                        Some(p) if reading.connected && p == 0.0 => ("Secondario", "Primario"),
                        _ => ("—", "—"),
                    };
                    for (title, word) in
                        [("Barometro 2 · BMP581", bmp), ("Barometro 1 · MS5611", ms)]
                    {
                        let (chip, value) = role_on_page(&shot, title, &case);
                        assert_eq!(chip, word.to_uppercase(), "{case}: pastiglia di {title}");
                        assert_eq!(value, word, "{case}: riga Ruolo di {title}");
                    }
                }
            }
        }
    }

    /// La pastiglia del ruolo accanto al titolo del pannello `title` e il valore della
    /// riga "Ruolo" della sua tabella, come sono disegnati.
    fn role_on_page(shot: &crate::testkit::Shot, title: &str, case: &str) -> (String, String) {
        // Il nome compare anche sopra la corsia del grafico: il pannello viene dopo.
        let head = shot
            .texts
            .iter()
            .filter(|d| d.text == title)
            .map(|d| d.rect)
            .max_by(|a, b| a.top().total_cmp(&b.top()))
            .unwrap_or_else(|| panic!("{case}: manca il pannello {title}"));
        let same_row = |a: egui::Rect, b: egui::Rect| (a.center().y - b.center().y).abs() < 6.0;
        let chip = shot
            .texts
            .iter()
            .filter(|d| same_row(d.rect, head) && d.rect.left() > head.right())
            // A destra della nota: la pastiglia è l'ultima della riga.
            .max_by(|a, b| a.rect.left().total_cmp(&b.rect.left()))
            .map(|d| d.text.clone())
            .unwrap_or_else(|| panic!("{case}: manca la pastiglia di {title}"));
        let label = shot
            .texts
            .iter()
            .filter(|d| d.text == "Ruolo" && d.rect.top() > head.top())
            .map(|d| d.rect)
            .min_by(|a, b| a.top().total_cmp(&b.top()))
            .unwrap_or_else(|| panic!("{case}: manca la riga Ruolo di {title}"));
        let value = shot
            .texts
            .iter()
            .filter(|d| same_row(d.rect, label) && d.rect.left() > label.right())
            .map(|d| d.text.clone())
            .next()
            .unwrap_or_else(|| panic!("{case}: manca il valore del ruolo di {title}"));
        (chip, value)
    }

    /// Il sottoinsieme che gira sempre: un tema, scale 1 e 2, le due finestre.
    #[test]
    fn the_sensor_page_never_cuts_or_overlaps_text() {
        sweep(ThemeKind::Dark, &[1.0, 2.0]);
    }

    // Le prove intere (due temi, quattro scale) sono lente: le fa girare il
    // coordinatore all'unione dei rami, con `cargo test -- --ignored`.
    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_sensor_page_never_cuts_or_overlaps_text_dark_every_scale() {
        sweep(ThemeKind::Dark, &crate::testkit::SCALES);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_sensor_page_never_cuts_or_overlaps_text_light_every_scale() {
        sweep(ThemeKind::Light, &crate::testkit::SCALES);
    }
}
