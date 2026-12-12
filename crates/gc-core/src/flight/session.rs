//! Armamento, tempo da armato, traccia e ultima posizione nota (task 5 del piano).
//!
//! La sessione è della scheda seguita e del collegamento aperto dall'utente
//! (spec §2.5, §2.6, §9.3):
//! - un ritorno dopo un silenzio, anche con il TCP riaperto, è la stessa
//!   scheda: traccia e ultima posizione continuano (`Vehicle::resume`,
//!   `Vehicle::keep_history` e `Vehicle::restart` tengono la sessione), e il
//!   tempo da armato continua solo se l'orologio della scheda dice che
//!   l'avvio è lo stesso (sotto);
//! - un riavvio della scheda visto dal collegamento chiude il tempo da armato
//!   e il tratto della traccia, che resta in vista; l'ultima posizione nota
//!   resta (`FlightSession::on_reboot`);
//! - un'altra scheda, o un collegamento nuovo, non eredita niente: la
//!   sessione riparte da `FlightSession::default()`. Un'altra scheda si
//!   riconosce dal suo heartbeat (sistema o componente diversi, UID mai
//!   arrivato) o dal suo UID: dopo una riapertura o un ritorno, una scheda
//!   con lo stesso SYSID di quella di prima e l'UID non ancora arrivato entra
//!   nella sessione di prima fino ad AUTOPILOT_VERSION, che la azzera.
//!
//! Il tempo da armato conta solo quello che la scheda ha detto: comincia
//! dall'heartbeat in cui G-Controller la vede passare da disarmata ad armata,
//! sull'orologio monotono del worker. Collegati a una scheda già armata, da
//! quanto sia armata non si sa: `armed_since` resta `None` (a schermo «—»,
//! spec §3.1) fino al prossimo armamento visto.
//!
//! Dopo un silenzio di oltre `SILENCE` (nessun heartbeat, ATTITUDE né
//! GLOBAL_POSITION_INT), e dopo ogni riapertura del TCP (`on_reopen`, anche
//! con un buco più corto: la riapertura azzera l'orologio che il
//! collegamento segue), un riavvio della scheda di norma il collegamento non
//! lo vede. Per questo il tempo da armato torna solo con una prova, dal
//! `time_boot_ms` di ATTITUDE o di GLOBAL_POSITION_INT (lo stesso
//! `AP_HAL::millis()` della scheda). Lo scarto di un campione è il suo arrivo
//! sull'orologio monotono meno `time_boot_ms`: dentro un avvio vale l'offset
//! fra i due orologi più la latenza del collegamento, che lo può solo alzare.
//! Il riferimento è lo scarto più basso visto in questo avvio (`floor`: il
//! campione arrivato con meno ritardo), non l'ultimo campione, che prima di
//! una caduta del Wi-Fi arriva spesso con secondi di coda del TCP. Dopo il
//! silenzio, per ogni campione, `Δ` = scarto − scarto più basso, e il bordo
//! alto della banda è `CLOCK_TOLERANCE` + `DRIFT_PPM` × (il `time_boot_ms` più
//! alto visto fuori dalla prova − quello del riferimento):
//! - −`CLOCK_TOLERANCE` ≤ `Δ` ≤ bordo alto: lo stesso avvio, il tempo torna
//!   quello del primo armamento;
//! - `Δ` oltre il bordo alto (il campione è in ritardo sul riferimento: dati
//!   ancora in coda, oppure un altro avvio): si aspetta. L'attesa finisce con
//!   un campione dopo dentro la banda (la coda si svuota: di solito in meno di
//!   un secondo), con un armamento visto, o mai, se è un altro avvio (il suo
//!   scarto resta più alto almeno di quanto la scheda era accesa al suo
//!   ultimo campione). Fino ad allora il tempo è `None` («—»);
//! - orologio tornato indietro, o `Δ` < −`CLOCK_TOLERANCE` (l'orologio della
//!   scheda non corre più del tempo): un altro avvio, dal lato sicuro. Il
//!   tempo resta `None` fino al prossimo armamento visto e il tratto della
//!   traccia si chiude.
//!
//! La deriva fra i quarzi della scheda e del PC: un orologio della scheda più
//! veloce abbassa lo scarto, e il riferimento lo segue a ogni campione; conta
//! solo la deriva dentro un silenzio, e per arrivare a −1 s servirebbe un
//! silenzio di ore. Un orologio della scheda più lento alza lo scarto di
//! continuo, e il riferimento, che scende soltanto, resta ai primi campioni:
//! per questo il bordo alto cresce con il tempo della scheda passato dal
//! riferimento, a `DRIFT_PPM`. Un riavvio non entra mai nella banda: dopo un
//! riavvio `Δ` è almeno quanto la scheda era accesa al suo ultimo campione
//! (`U`), meno la latenza più bassa, mentre il bordo alto è al più 1 s +
//! 0,0002 · `U`; servirebbe `U` sotto 1 s circa, e la scheda manda MAVLink e
//! si arma secondi dopo l'accensione.
//!
//! Senza nessun campione dell'orologio prima del silenzio la prova non c'è: il
//! tempo resta `None`. Limiti, dal lato sicuro o scritti nella spec (§2.5,
//! §3.1; verifica al banco nel task 19): un disarmo e un riarmo dentro un
//! silenzio, nello stesso avvio, l'orologio non li vede, e al ritorno il
//! tempo continua dal primo armamento; `time_boot_ms` è un u32 e gira dopo
//! 49,7 giorni di accensione: un giro durante un silenzio dà «—»; una deriva
//! oltre `DRIFT_PPM` dà «—» dopo ore di collegamento (la deriva vera fra la
//! scheda e il PC si misura al banco, task 19).

use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant, SystemTime};

use super::geo::{distance_m, LatLon};

/// I punti al più nella traccia: arrivati qui, si toglie un punto sì e uno
/// no dalla metà più vecchia (spec §9.3).
pub(crate) const TRACK_MAX: usize = 4096;
/// Lo spostamento minimo, in metri, perché un punto entri nella traccia.
pub(crate) const TRACK_STEP_M: f64 = 2.0;
/// Oltre questa distanza, in metri, fra due posizioni la linea si spezza.
pub(crate) const TRACK_BREAK_M: f64 = 500.0;
/// Oltre questo tempo fra due posizioni garantite da armati la linea si
/// spezza: in mezzo non c'è un dato, e una linea dritta disegnerebbe un
/// percorso che nessun messaggio ha detto (spec §9.3). È la validità di
/// GLOBAL_POSITION_INT (`streams::valid_for(33)`), oltre la quale la
/// posizione è scaduta.
const TRACK_GAP: Duration = Duration::from_secs(3);
/// Il silenzio della scheda dopo cui il tempo da armato chiede la prova
/// dell'orologio: 3 s, come il passaggio a Lost del collegamento. Sotto,
/// l'orologio della scheda resta seguito dal collegamento, che vede un
/// riavvio dal `time_boot_ms` tornato indietro (`on_reboot`).
const SILENCE: Duration = Duration::from_secs(3);
/// Lo scarto ammesso fra lo scarto di un campione dopo un silenzio e lo
/// scarto più basso dell'avvio (vedi il commento del modulo). Più largo
/// della latenza di un campione dal vivo sul Wi-Fi (decine o centinaia di
/// ms) sopra la latenza più bassa vista; più stretto di ogni riavvio, che
/// alza lo scarto almeno di quanto la scheda era accesa al riferimento: più
/// del tempo che ArduPilot impiega a partire e a mandare il primo messaggio
/// (secondi). La coda del TCP prima di una caduta (secondi) non conta: alza
/// lo scarto dell'ultimo campione, non quello più basso, e dopo fa solo
/// aspettare. La deriva dei quarzi non è qui: il bordo alto cresce a
/// `DRIFT_PPM`, il bordo basso non ne ha bisogno (vedi il commento del
/// modulo). Da verificare al banco (task 19).
const CLOCK_TOLERANCE: Duration = Duration::from_secs(1);
/// Quanto il bordo alto della banda «stesso avvio» cresce, in milionesimi del
/// tempo della scheda passato dal riferimento: un orologio della scheda più
/// lento di quello del PC alza lo scarto di tanto. Scelta della procedura:
/// 200 ppm, il doppio di un quarzo scadente (±100 ppm); la deriva vera fra
/// il Pi e il PC non è misurata (passo al banco nel task 19).
const DRIFT_PPM: i64 = 200;

/// Il numero di revisione dopo l'ultimo dato: unico nel processo, così una
/// traccia nuova (un'altra scheda, un collegamento nuovo) non riprende mai un
/// numero che una copia della traccia di prima ha già.
fn next_revision() -> u64 {
    static LAST: AtomicU64 = AtomicU64::new(0);
    LAST.fetch_add(1, Ordering::Relaxed) + 1
}

/// La traccia del volo, a tratti: un tratto finisce con un salto di oltre
/// `TRACK_BREAK_M`, con un buco di oltre `TRACK_GAP` fra due posizioni o con
/// un altro avvio della scheda (`end_segment`). Al più `TRACK_MAX` punti: la
/// memoria non cresce con la durata del volo.
#[derive(Default, Clone)]
pub struct Track {
    points: Vec<LatLon>,
    /// L'indice del primo punto di ogni tratto, in ordine crescente; il primo
    /// è 0 quando ci sono punti.
    starts: Vec<usize>,
    /// Il prossimo punto comincia un tratto nuovo, qualunque sia la distanza.
    broken: bool,
    revision: u64,
}

impl Track {
    /// Aggiunge `p`. Il primo punto di un tratto entra sempre; poi solo se
    /// dista almeno `TRACK_STEP_M` dall'ultimo, e se dista più di
    /// `TRACK_BREAK_M` comincia un tratto nuovo. Arrivati a `TRACK_MAX`
    /// punti si sfoltisce la metà più vecchia (`thin`). Consumatori: la
    /// sessione, e le prove disegnate della mappa (task 15), che costruiscono
    /// una traccia.
    pub fn push(&mut self, p: LatLon) {
        let last = self.points.last().copied();
        let starts_segment = match last {
            None => true,
            Some(_) if self.broken => true,
            Some(last) => {
                let d = distance_m(last, p);
                if d < TRACK_STEP_M {
                    return;
                }
                d > TRACK_BREAK_M
            }
        };
        if starts_segment {
            self.starts.push(self.points.len());
        }
        self.points.push(p);
        self.broken = false;
        if self.points.len() >= TRACK_MAX {
            self.thin();
        }
        self.revision = next_revision();
    }

    /// Chiude il tratto in corso: il prossimo punto ne comincia uno nuovo
    /// anche se è vicino. I punti in vista non cambiano, e la revisione
    /// nemmeno.
    pub(crate) fn end_segment(&mut self) {
        self.broken = true;
    }

    /// Toglie tutti i punti (un armamento nuovo comincia una traccia nuova).
    pub(crate) fn clear(&mut self) {
        if !self.points.is_empty() {
            self.points.clear();
            self.starts.clear();
            self.revision = next_revision();
        }
        self.broken = false;
    }

    /// I tratti, dal più vecchio, ognuno con almeno un punto. Consumatore:
    /// la mappa (task 15), che disegna una linea per tratto.
    pub fn segments(&self) -> Vec<&[LatLon]> {
        let ends = self
            .starts
            .iter()
            .skip(1)
            .copied()
            .chain([self.points.len()]);
        self.starts
            .iter()
            .zip(ends)
            .filter_map(|(&from, to)| self.points.get(from..to))
            .collect()
    }

    /// I punti in tutto. Consumatore: le prove del volo finto (task 9,
    /// `tests/sim_flight.rs`).
    pub fn len(&self) -> usize {
        self.points.len()
    }

    /// Nessun punto. Consumatore: la mappa (task 15), che senza traccia non
    /// disegna la linea.
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    /// Cresce a ogni cambiamento dei punti o dei tratti; uguale vuol dire la
    /// stessa traccia. Consumatore: la pagina del volo (task 15), che copia
    /// la traccia dal core solo quando cambia.
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// Toglie un punto sì e uno no fra i primi `TRACK_MAX / 2`, tenendo il
    /// primo punto di ogni tratto. Se i primi punti sono tutti inizi di
    /// tratto (salti continui) e non se ne toglie nessuno, esce il tratto più
    /// vecchio, intero: il limite vale sempre.
    fn thin(&mut self) {
        let half = TRACK_MAX / 2;
        let mut points = Vec::with_capacity(self.points.len());
        let mut starts = Vec::with_capacity(self.starts.len());
        let mut next_start = self.starts.iter().copied().peekable();
        for (i, &p) in self.points.iter().enumerate() {
            let is_start = next_start.next_if_eq(&i).is_some();
            if is_start {
                starts.push(points.len());
            }
            if is_start || i >= half || i % 2 == 0 {
                points.push(p);
            }
        }
        if points.len() == self.points.len() {
            if let Some(&end) = starts.get(1) {
                points.drain(..end);
                starts.remove(0);
                starts.iter_mut().for_each(|s| *s -= end);
            }
        }
        self.points = points;
        self.starts = starts;
    }
}

/// L'ultima posizione garantita dall'EKF, con il suo arrivo sull'orologio
/// monotono (`seen`, per l'età) e sull'ora di sistema (`wall`, per l'ora
/// scritta). Quando la posizione non è più fresca la mappa la mostra come
/// «Ultima posizione nota · HH:MM:SS (da N s)» (spec §2.5): mai come attuale.
/// Consumatore: i dati della schermata (task 6).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LastFix {
    pub at: LatLon,
    pub seen: Instant,
    pub wall: SystemTime,
}

/// Un campione dell'orologio della scheda: `time_boot_ms` e il suo arrivo.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ClockSample {
    boot_ms: u32,
    at: Instant,
}

/// L'epoca di una sessione nuova: unica nel processo e sempre più alta delle
/// precedenti (anche dopo un collegamento nuovo), come `next_revision`.
fn next_epoch() -> u64 {
    static LAST: AtomicU64 = AtomicU64::new(0);
    LAST.fetch_add(1, Ordering::Relaxed) + 1
}

/// Lo stato del volo che dura oltre i singoli messaggi. Consumatori: i dati
/// della schermata (task 6), l'apertura all'armamento (task 11b, con `epoch`
/// e `arm_events`), la mappa (task 15, con `track`).
#[derive(Clone)]
pub struct FlightSession {
    /// L'identità della sessione: ogni sessione nuova (`default`: un
    /// collegamento nuovo, un'altra scheda) ne prende una mai usata prima nel
    /// processo e più alta di tutte; le sessioni che restano (ritorno,
    /// riapertura del TCP, riavvio della stessa scheda) la tengono. Una copia
    /// porta `epoch` e `arm_events` insieme: chi legge vede una sessione nuova
    /// anche quando lo 0 del suo inizio non è mai arrivato a una copia (un
    /// cambio di scheda dall'heartbeat, con la nuova già armata, azzera e
    /// conta nello stesso messaggio).
    pub epoch: u64,
    /// L'heartbeat in cui la scheda è passata da disarmata ad armata, se
    /// G-Controller l'ha visto, la scheda è ancora armata e l'avvio è quello
    /// dell'armamento. `None` da disarmata; e, da armata, quando l'inizio non
    /// è noto: collegati a una scheda già armata, dopo un riavvio, dopo un
    /// silenzio finché l'orologio della scheda non prova lo stesso avvio. Il
    /// task 6 distingue i due casi con l'armamento dell'heartbeat: armata e
    /// `None` è «—», disarmata è «Disarmato: nessun volo in corso».
    pub armed_since: Option<Instant>,
    /// Gli armamenti visti in questa sessione, compreso quello di una scheda
    /// già armata al collegamento. Non scende mai: torna a 0 solo con
    /// un'altra scheda o un collegamento nuovo.
    pub arm_events: u32,
    /// La traccia dell'ultimo volo (spec §2.6, §9.3): vuota prima del primo
    /// armamento della sessione, resta dopo il disarmo, si azzera al
    /// prossimo armamento.
    pub track: Track,
    /// L'ultima posizione garantita, armati o no.
    pub last_fix: Option<LastFix>,
    /// L'armamento detto dall'ultimo heartbeat di questa scheda; `None` prima
    /// del primo. Resta attraverso ritorni, riaperture del TCP e riavvii,
    /// mentre `Vehicle` dopo una riapertura non ha ancora un heartbeat: così
    /// il ritorno di una scheda armata non è un armamento nuovo.
    armed: Option<bool>,
    /// L'armamento visto di questo avvio, anche mentre si aspetta la prova
    /// dell'orologio (`armed_since` lo mostra solo senza attesa).
    start: Option<Instant>,
    /// Il campione con lo scarto (arrivo − `time_boot_ms`) più basso di
    /// questo avvio: il riferimento della prova.
    floor: Option<ClockSample>,
    /// Il `time_boot_ms` più alto di questo avvio visto fuori dalla prova (o
    /// accettato da lei): da `floor` a qui la deriva allarga il bordo alto.
    newest_boot_ms: u32,
    /// Dopo un silenzio o una riapertura: si aspetta la prova che l'avvio è
    /// quello di `floor`.
    checking: bool,
    /// L'ultimo heartbeat, campione dell'orologio o posizione garantita.
    heard: Option<Instant>,
    /// L'ultima posizione garantita da armati.
    armed_fix: Option<Instant>,
}

impl Default for FlightSession {
    /// Una sessione nuova, con un'epoca sua (`next_epoch`).
    fn default() -> Self {
        FlightSession {
            epoch: next_epoch(),
            armed_since: None,
            arm_events: 0,
            track: Track::default(),
            last_fix: None,
            armed: None,
            start: None,
            floor: None,
            newest_boot_ms: 0,
            checking: false,
            heard: None,
            armed_fix: None,
        }
    }
}

impl FlightSession {
    /// L'heartbeat arrivato a `now` dice `armed`. Da disarmata ad armata:
    /// un armamento con il suo inizio e una traccia nuova. Al primo
    /// heartbeat, già armata: un armamento senza inizio noto e una traccia
    /// nuova. Da armata a disarmata: il tempo si ferma, la traccia resta.
    pub(crate) fn on_heartbeat(&mut self, armed: bool, now: Instant) {
        self.hear(now);
        match (self.armed, armed) {
            (Some(false), true) => {
                self.arm_events += 1;
                self.start = Some(now);
                self.forget_unproven_boot();
                self.track.clear();
            }
            (None, true) => {
                self.arm_events += 1;
                self.start = None;
                self.forget_unproven_boot();
                self.track.clear();
            }
            (Some(true), false) => self.start = None,
            _ => {}
        }
        self.armed = Some(armed);
        self.publish_start();
    }

    /// Il `time_boot_ms` di ATTITUDE o di GLOBAL_POSITION_INT, arrivato a
    /// `now`. Tiene lo scarto più basso dell'avvio e, dopo un silenzio o una
    /// riapertura, decide se l'avvio è lo stesso (vedi il commento del
    /// modulo).
    pub(crate) fn on_board_clock(&mut self, boot_ms: u32, now: Instant) {
        self.hear(now);
        let sample = ClockSample { boot_ms, at: now };
        match self.floor {
            None => {
                self.floor = Some(sample);
                self.newest_boot_ms = boot_ms;
            }
            Some(floor) => {
                let ran = i64::from(boot_ms) - i64::from(floor.boot_ms);
                let elapsed = millis(now.saturating_duration_since(floor.at));
                // Lo scarto di questo campione meno quello più basso.
                let delta = elapsed.saturating_sub(ran);
                let tolerance = millis(CLOCK_TOLERANCE);
                // Il tempo della scheda dal riferimento all'ultimo campione
                // visto prima della prova: la deriva lenta lo alza al più di
                // `DRIFT_PPM` (al più 4,3 · 10⁹ ms × 200: nessun traboccamento).
                let span = i64::from(self.newest_boot_ms.saturating_sub(floor.boot_ms));
                let upper = tolerance.saturating_add(span * DRIFT_PPM / 1_000_000);
                let same_boot = ran >= 0 && delta >= -tolerance;
                if self.checking {
                    if !same_boot {
                        // Un altro avvio: il tempo dell'armamento visto non
                        // vale più, e il riferimento è il suo.
                        self.start = None;
                        self.checking = false;
                        self.track.end_segment();
                        self.floor = Some(sample);
                        self.newest_boot_ms = boot_ms;
                    } else if delta <= upper {
                        self.checking = false;
                        self.follow(sample, delta);
                    }
                } else if ran >= 0 {
                    self.follow(sample, delta);
                }
            }
        }
        self.publish_start();
    }

    /// Una posizione garantita dall'EKF, arrivata a `now` (`wall` sull'ora
    /// di sistema): è l'ultima nota, e da armati entra nella traccia, in un
    /// tratto nuovo se la posizione garantita di prima è di oltre `TRACK_GAP`
    /// fa.
    pub(crate) fn on_position(&mut self, p: LatLon, now: Instant, wall: SystemTime) {
        self.hear(now);
        self.last_fix = Some(LastFix {
            at: p,
            seen: now,
            wall,
        });
        if self.armed == Some(true) {
            let gap = self
                .armed_fix
                .is_none_or(|t| now.saturating_duration_since(t) > TRACK_GAP);
            if gap {
                self.track.end_segment();
            }
            self.track.push(p);
            self.armed_fix = Some(now);
        }
        self.publish_start();
    }

    /// La scheda è ripartita: il tempo da armato non continua (un armamento
    /// dopo il riavvio si vede da capo) e la traccia resta in vista, ma il
    /// prossimo punto comincia un tratto nuovo. L'ultima posizione nota resta.
    pub(crate) fn on_reboot(&mut self) {
        self.start = None;
        self.checking = false;
        self.floor = None;
        self.track.end_segment();
        self.publish_start();
    }

    /// Il TCP si è riaperto (`Vehicle::keep_history`): come dopo un silenzio,
    /// il tempo da armato aspetta la prova dell'orologio, anche se il buco è
    /// stato più corto di `SILENCE`.
    pub(crate) fn on_reopen(&mut self) {
        self.begin_check();
        self.publish_start();
    }

    /// Un campione di questo avvio: il più alto `time_boot_ms` sale, e il
    /// riferimento scende se lo scarto è più basso (`delta` < 0).
    fn follow(&mut self, sample: ClockSample, delta: i64) {
        self.newest_boot_ms = self.newest_boot_ms.max(sample.boot_ms);
        if delta < 0 {
            self.floor = Some(sample);
        }
    }

    /// Qualcosa è arrivato dalla scheda a `now`. Dopo un silenzio di oltre
    /// `SILENCE` comincia la prova dell'orologio.
    fn hear(&mut self, now: Instant) {
        let silent = self
            .heard
            .is_some_and(|t| now.saturating_duration_since(t) > SILENCE);
        if silent {
            self.begin_check();
        }
        self.heard = Some(now);
    }

    /// L'avvio va provato di nuovo. Senza un riferimento la prova non c'è, e
    /// il tempo dell'armamento visto non vale più.
    fn begin_check(&mut self) {
        if self.floor.is_some() {
            self.checking = true;
        } else {
            self.start = None;
        }
    }

    /// Un armamento visto mentre la prova è ancora aperta: l'avvio può
    /// essere un altro, e il riferimento si rifà dai campioni dopo.
    fn forget_unproven_boot(&mut self) {
        if self.checking {
            self.checking = false;
            self.floor = None;
        }
    }

    /// `armed_since` mostra l'armamento visto solo senza una prova in attesa.
    fn publish_start(&mut self) {
        self.armed_since = self.start.filter(|_| !self.checking);
    }
}

/// `d` in millisecondi, come intero con segno (fino a 292 milioni di anni).
fn millis(d: Duration) -> i64 {
    i64::try_from(d.as_millis()).unwrap_or(i64::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flight::telemetry::EKF_POS_HORIZ_ABS;
    use crate::vehicle::Vehicle;
    use mavlink::dialects::ardupilotmega::{
        EkfStatusFlags, MavMessage, MavModeFlag, MavType, ATTITUDE_DATA, EKF_STATUS_REPORT_DATA,
        GLOBAL_POSITION_INT_DATA, HEARTBEAT_DATA,
    };
    use std::sync::OnceLock;
    use std::time::Duration;

    /// I metri di un grado di latitudine sulla sfera di `distance_m`.
    const M_PER_DEG: f64 = 6_371_008.8 * std::f64::consts::PI / 180.0;

    /// La latitudine del punto di partenza delle prove, in gradi.
    const LAT0: f64 = 45.438_4;
    /// La sua longitudine, in gradi.
    const LON0: f64 = 10.991_6;

    /// L'origine dell'orologio monotono delle prove: `t(ms)` è `ms` dopo.
    fn t(ms: u64) -> Instant {
        static ORIGIN: OnceLock<Instant> = OnceLock::new();
        *ORIGIN.get_or_init(Instant::now) + Duration::from_millis(ms)
    }

    fn wall(ms: u64) -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_millis(ms)
    }

    /// Il punto `m` metri a nord della partenza.
    fn north(m: f64) -> LatLon {
        LatLon::new(LAT0 + m / M_PER_DEG, LON0).expect("punto di prova valido")
    }

    fn heartbeat(armed: bool) -> MavMessage {
        let base_mode = if armed {
            MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
        } else {
            MavModeFlag::empty()
        };
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            base_mode,
            ..HEARTBEAT_DATA::DEFAULT
        })
    }

    fn ekf(flags: u16) -> MavMessage {
        MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
            flags: EkfStatusFlags::from_bits_truncate(flags),
            ..EKF_STATUS_REPORT_DATA::DEFAULT
        })
    }

    fn position_e7(lat: i32, lon: i32) -> MavMessage {
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            lat,
            lon,
            ..GLOBAL_POSITION_INT_DATA::DEFAULT
        })
    }

    /// GLOBAL_POSITION_INT `m` metri a nord della partenza, arrotondata ai
    /// gradi × 10⁷ del messaggio (1,1 cm).
    fn position(m: f64) -> MavMessage {
        let lat = ((LAT0 + m / M_PER_DEG) * 1e7).round() as i32;
        position_e7(lat, (LON0 * 1e7).round() as i32)
    }

    /// Il punto che `position(m)` porta, dopo l'arrotondamento.
    fn sent_point(m: f64) -> LatLon {
        let lat = ((LAT0 + m / M_PER_DEG) * 1e7).round() as i32;
        LatLon::from_e7(lat, (LON0 * 1e7).round() as i32).expect("punto di prova valido")
    }

    fn put(v: &mut Vehicle, m: &MavMessage, ms: u64) {
        v.apply(m, t(ms), wall(ms));
    }

    /// Un veicolo con l'EKF che garantisce la posizione, a 0 ms.
    fn proven() -> Vehicle {
        let mut v = Vehicle::default();
        put(&mut v, &ekf(EKF_POS_HORIZ_ABS), 0);
        v
    }

    /// I punti di tutti i tratti, in fila.
    fn points(track: &Track) -> Vec<LatLon> {
        track.segments().concat()
    }

    #[test]
    fn no_track_before_the_first_arming() {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &position(0.0), 100);
        put(&mut v, &position(10.0), 200);
        assert!(v.session.track.is_empty());
        assert_eq!(v.session.track.segments(), Vec::<&[LatLon]>::new());
        assert_eq!(
            v.session.last_fix,
            Some(LastFix {
                at: sent_point(10.0),
                seen: t(200),
                wall: wall(200),
            })
        );
        assert_eq!((v.session.arm_events, v.session.armed_since), (0, None));
    }

    #[test]
    fn arming_starts_the_timer_and_a_new_track() {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 1000);
        assert_eq!(v.session.armed_since, Some(t(1000)));
        assert_eq!(v.session.arm_events, 1);
        put(&mut v, &position(0.0), 1100);
        put(&mut v, &position(5.0), 1200);
        assert_eq!(points(&v.session.track), [sent_point(0.0), sent_point(5.0)]);
        // Disarmo e armamento nuovo: la traccia di prima se ne va, e il tempo
        // riparte dal nuovo armamento.
        put(&mut v, &heartbeat(false), 2000);
        put(&mut v, &heartbeat(true), 3000);
        assert_eq!(v.session.armed_since, Some(t(3000)));
        assert_eq!(v.session.arm_events, 2);
        assert!(v.session.track.is_empty());
        put(&mut v, &position(20.0), 3100);
        assert_eq!(points(&v.session.track), [sent_point(20.0)]);
    }

    #[test]
    fn disarming_stops_the_timer_and_keeps_the_track() {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 1000);
        put(&mut v, &position(0.0), 1100);
        put(&mut v, &position(5.0), 1200);
        put(&mut v, &heartbeat(false), 2000);
        assert_eq!(v.session.armed_since, None);
        assert_eq!(v.session.arm_events, 1);
        // Da disarmati la traccia dell'ultimo volo resta intera e non cresce,
        // per quanti heartbeat e posizioni arrivino.
        put(&mut v, &position(50.0), 2100);
        put(&mut v, &heartbeat(false), 3000);
        assert_eq!(points(&v.session.track), [sent_point(0.0), sent_point(5.0)]);
        assert_eq!(v.session.last_fix.map(|f| f.at), Some(sent_point(50.0)));
    }

    #[test]
    fn connecting_to_an_armed_vehicle_counts_but_has_no_start() {
        let mut v = proven();
        put(&mut v, &heartbeat(true), 0);
        assert_eq!((v.session.arm_events, v.session.armed_since), (1, None));
        // La traccia cresce lo stesso: la scheda è armata.
        put(&mut v, &position(0.0), 100);
        assert_eq!(points(&v.session.track), [sent_point(0.0)]);
    }

    #[test]
    fn repeated_armed_heartbeats_count_once() {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 1000);
        put(&mut v, &position(0.0), 1100);
        put(&mut v, &heartbeat(true), 2000);
        put(&mut v, &heartbeat(true), 3000);
        assert_eq!(
            (v.session.arm_events, v.session.armed_since),
            (1, Some(t(1000)))
        );
        assert_eq!(points(&v.session.track), [sent_point(0.0)]);
    }

    #[test]
    fn the_track_ignores_unproven_positions() {
        let mut v = Vehicle::default();
        put(&mut v, &heartbeat(true), 0);
        // Senza nessun EKF_STATUS_REPORT.
        put(&mut v, &position(0.0), 100);
        // Con l'EKF che non garantisce la posizione orizzontale (come dopo
        // una perdita del GPS: latitudine e longitudine restano diverse da 0).
        put(&mut v, &ekf(831 & !EKF_POS_HORIZ_ABS), 200);
        put(&mut v, &position(10.0), 300);
        // Con il bit, ma a (0, 0): la scheda prima dell'origine dell'EKF.
        put(&mut v, &ekf(EKF_POS_HORIZ_ABS), 400);
        put(&mut v, &position_e7(0, 0), 500);
        // Con il bit, ma fuori dalla Terra: non è una posizione.
        put(&mut v, &position_e7(910_000_000, 0), 600);
        put(&mut v, &position_e7(0, 1_810_000_000), 700);
        assert!(v.session.track.is_empty());
        assert_eq!(v.session.last_fix, None);
        // L'EKF scaduto (6 s) non garantisce più niente.
        put(&mut v, &heartbeat(true), 6000);
        put(&mut v, &position(20.0), 6500);
        assert!(v.session.track.is_empty());
        assert_eq!(v.session.last_fix, None);
    }

    #[test]
    fn the_track_grows_only_while_armed() {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &position(0.0), 100);
        put(&mut v, &heartbeat(true), 1000);
        put(&mut v, &position(10.0), 1100);
        put(&mut v, &position(20.0), 1200);
        put(&mut v, &heartbeat(false), 2000);
        put(&mut v, &position(30.0), 2100);
        assert_eq!(
            points(&v.session.track),
            [sent_point(10.0), sent_point(20.0)]
        );
    }

    #[test]
    fn points_closer_than_two_meters_are_skipped() {
        let mut track = Track::default();
        track.push(north(0.0));
        track.push(north(1.0));
        track.push(north(1.9));
        track.push(north(2.1));
        track.push(north(3.0));
        track.push(north(4.2));
        assert_eq!(points(&track), [north(0.0), north(2.1), north(4.2)]);
        assert_eq!(track.len(), 3);
    }

    #[test]
    fn a_jump_starts_a_new_segment() {
        let mut track = Track::default();
        track.push(north(0.0));
        track.push(north(10.0));
        track.push(north(610.0));
        track.push(north(620.0));
        // 490 m non spezzano.
        track.push(north(1110.0));
        assert_eq!(
            track.segments(),
            [
                &[north(0.0), north(10.0)][..],
                &[north(610.0), north(620.0), north(1110.0)][..],
            ]
        );
    }

    #[test]
    fn a_closed_segment_restarts_even_close_by() {
        let mut track = Track::default();
        track.push(north(0.0));
        track.push(north(10.0));
        track.end_segment();
        track.push(north(10.5));
        track.push(north(20.0));
        assert_eq!(
            track.segments(),
            [
                &[north(0.0), north(10.0)][..],
                &[north(10.5), north(20.0)][..],
            ]
        );
    }

    #[test]
    fn the_track_is_bounded() {
        let mut track = Track::default();
        for i in 0..10_000 {
            track.push(north(3.0 * f64::from(i)));
        }
        assert!(track.len() <= TRACK_MAX, "{}", track.len());
        let all = points(&track);
        assert_eq!(all.first(), Some(&north(0.0)));
        assert_eq!(all.last(), Some(&north(3.0 * 9_999.0)));
        assert_eq!(track.segments().len(), 1);
        // Il primo sfoltimento, a 4096 punti, lascia la metà più nuova intera
        // e la più vecchia a punti pari: 1024 + 2048.
        let mut track = Track::default();
        for i in 0..4096 {
            track.push(north(3.0 * f64::from(i)));
        }
        let all = points(&track);
        assert_eq!(all.len(), 3072);
        assert_eq!(all[1], north(6.0));
        assert_eq!(all[1023], north(3.0 * 2046.0));
        assert_eq!(all[1024], north(3.0 * 2048.0));
    }

    #[test]
    fn thinning_keeps_the_start_of_every_segment() {
        let mut track = Track::default();
        // Un tratto nuovo al punto 1 (dispari, che lo sfoltimento toglierebbe).
        track.push(north(0.0));
        for i in 1..4096 {
            track.push(north(1000.0 + 3.0 * f64::from(i)));
        }
        let segments = track.segments();
        assert_eq!(segments.len(), 2);
        assert_eq!(segments[0], [north(0.0)]);
        assert_eq!(segments[1].first(), Some(&north(1003.0)));
    }

    #[test]
    fn the_track_is_bounded_even_when_every_point_is_a_jump() {
        let mut track = Track::default();
        for i in 0..5000 {
            track.push(north(600.0 * f64::from(i)));
        }
        assert!(track.len() < TRACK_MAX, "{}", track.len());
        let segments = track.segments();
        assert_eq!(segments.len(), track.len());
        // Escono i più vecchi, uno per volta.
        assert_eq!(segments[0], [north(600.0 * f64::from(5000 - 4095))]);
        assert_eq!(segments.last(), Some(&&[north(600.0 * 4999.0)][..]));
    }

    #[test]
    fn the_epoch_never_repeats_and_never_goes_back() {
        // Ogni sessione nuova ha un'epoca più alta di tutte quelle di prima,
        // anche fra un collegamento e l'altro (una `Vehicle` nuova).
        let mut last = FlightSession::default().epoch;
        for _ in 0..100 {
            let next = Vehicle::default().session.epoch;
            assert!(next > last, "{next} dopo {last}");
            last = next;
        }
        // La sessione che resta tiene la sua: armamenti e copie non la toccano.
        let mut v = Vehicle::default();
        let epoch = v.session.epoch;
        put(&mut v, &heartbeat(true), 0);
        let copy = v.session.clone();
        assert_eq!((v.session.epoch, copy.epoch), (epoch, epoch));
        assert_eq!(v.session.arm_events, 1);
    }

    #[test]
    fn revision_grows_on_every_change() {
        let mut track = Track::default();
        let r0 = track.revision();
        track.push(north(0.0));
        let r1 = track.revision();
        assert!(r1 > r0);
        // Un punto troppo vicino non cambia niente.
        track.push(north(1.0));
        assert_eq!(track.revision(), r1);
        track.push(north(5.0));
        let r2 = track.revision();
        assert!(r2 > r1);
        // Chiudere il tratto non cambia i punti; il punto dopo sì.
        track.end_segment();
        assert_eq!(track.revision(), r2);
        track.push(north(5.5));
        let r3 = track.revision();
        assert!(r3 > r2);
        track.clear();
        let r4 = track.revision();
        assert!(r4 > r3);
        // Vuota resta vuota.
        track.clear();
        assert_eq!(track.revision(), r4);
        // Una traccia nuova non riprende i numeri della vecchia.
        let mut other = Track::default();
        other.push(north(0.0));
        assert!(other.revision() > r4);
    }

    #[test]
    fn a_reboot_stops_the_timer_and_closes_the_segment() {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 1000);
        put(&mut v, &position(0.0), 1100);
        put(&mut v, &position(5.0), 1200);
        v.session.on_reboot();
        assert_eq!((v.session.armed_since, v.session.arm_events), (None, 1));
        assert_eq!(v.session.last_fix.map(|f| f.at), Some(sent_point(5.0)));
        put(&mut v, &position(6.0), 1300);
        assert_eq!(
            v.session.track.segments(),
            [
                &[sent_point(0.0), sent_point(5.0)][..],
                &[sent_point(6.0)][..],
            ]
        );
        // Ancora armata dopo il riavvio: non è un armamento visto.
        put(&mut v, &heartbeat(true), 2000);
        assert_eq!((v.session.armed_since, v.session.arm_events), (None, 1));
    }

    /// ATTITUDE con l'orologio della scheda a `boot_ms`.
    fn attitude(boot_ms: u32) -> MavMessage {
        MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: boot_ms,
            ..ATTITUDE_DATA::DEFAULT
        })
    }

    /// `position(m)` con l'orologio della scheda a `boot_ms`.
    fn position_boot(m: f64, boot_ms: u32) -> MavMessage {
        match position(m) {
            MavMessage::GLOBAL_POSITION_INT(p) => {
                MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
                    time_boot_ms: boot_ms,
                    ..p
                })
            }
            other => other,
        }
    }

    /// Armata a 1000 ms davanti a G-Controller, con l'orologio della scheda
    /// a 60 s + l'istante (un minuto dopo l'accensione), due punti in
    /// traccia, poi silenzio dopo 1300 ms.
    fn armed_then_silent() -> Vehicle {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 1000);
        put(&mut v, &attitude(61_100), 1100);
        put(&mut v, &position_boot(0.0, 61_200), 1200);
        put(&mut v, &position_boot(5.0, 61_300), 1300);
        assert_eq!(v.session.armed_since, Some(t(1000)));
        v
    }

    #[test]
    fn a_silence_in_the_same_boot_keeps_the_timer() {
        let mut v = armed_then_silent();
        // 4 s di silenzio: l'heartbeat che torna non basta, manca la prova.
        put(&mut v, &heartbeat(true), 5300);
        assert_eq!(v.session.armed_since, None);
        // L'orologio della scheda è andato avanti di 4,05 s in 4,05 s: lo
        // stesso avvio, e il tempo torna quello del primo armamento.
        put(&mut v, &attitude(65_350), 5350);
        assert_eq!(v.session.armed_since, Some(t(1000)));
        assert_eq!(v.session.arm_events, 1);
    }

    #[test]
    fn the_clock_tolerance_is_one_second_each_way() {
        // Lo scarto più basso dell'avvio è 1100 − 61 100 = −60 000 ms; a
        // 5350 ms lo stesso avvio dà 65 350.
        let after = |boot_ms| {
            let mut v = armed_then_silent();
            put(&mut v, &attitude(boot_ms), 5350);
            v.session.armed_since
        };
        // 1 s in ritardo sul riferimento: ancora lo stesso avvio.
        assert_eq!(after(64_350), Some(t(1000)));
        // 1 ms in più: si aspetta.
        assert_eq!(after(64_349), None);
        // 1 s in anticipo: ancora lo stesso avvio (la deriva dei quarzi).
        assert_eq!(after(66_350), Some(t(1000)));
        // 1 ms in più: un altro avvio, che il campione dopo non cambia.
        let mut v = armed_then_silent();
        put(&mut v, &attitude(66_351), 5350);
        put(&mut v, &attitude(65_400), 5400);
        assert_eq!(v.session.armed_since, None);
    }

    #[test]
    fn a_reboot_in_a_silence_ends_the_timer_and_splits_the_track() {
        let mut v = armed_then_silent();
        // La scheda è ripartita nel silenzio e torna armata: l'orologio dice
        // 12 s, prima diceva più di un minuto.
        put(&mut v, &heartbeat(true), 20_000);
        put(&mut v, &attitude(12_000), 20_050);
        assert_eq!(v.session.armed_since, None);
        assert_eq!(v.session.arm_events, 1);
        // Non torna più, nemmeno con l'orologio nuovo che va avanti regolare.
        put(&mut v, &attitude(12_050), 20_100);
        put(&mut v, &heartbeat(true), 21_000);
        assert_eq!(v.session.armed_since, None);
        // La traccia resta, e il punto dopo comincia un tratto nuovo, anche
        // vicino.
        put(&mut v, &ekf(EKF_POS_HORIZ_ABS), 21_000);
        put(&mut v, &position_boot(5.5, 13_100), 21_100);
        assert_eq!(
            v.session.track.segments(),
            [
                &[sent_point(0.0), sent_point(5.0)][..],
                &[sent_point(5.5)][..],
            ]
        );
        assert_eq!(v.session.last_fix.map(|f| f.at), Some(sent_point(5.5)));
        // Un armamento visto dopo riparte da capo.
        put(&mut v, &heartbeat(false), 22_000);
        put(&mut v, &heartbeat(true), 23_000);
        assert_eq!(v.session.armed_since, Some(t(23_000)));
    }

    #[test]
    fn a_late_reference_is_the_same_boot() {
        let mut v = armed_then_silent();
        // Il Wi-Fi peggiora: l'ultimo campione prima del silenzio arriva con
        // 2 s di coda del TCP.
        put(&mut v, &attitude(61_400), 3400);
        // Il collegamento si riapre e il primo campione arriva dal vivo:
        // rispetto all'ultimo l'orologio è andato avanti più del tempo, ma
        // lo scarto è quello più basso dell'avvio. Lo stesso avvio.
        put(&mut v, &heartbeat(true), 8000);
        assert_eq!(v.session.armed_since, None);
        put(&mut v, &attitude(68_050), 8050);
        assert_eq!(v.session.armed_since, Some(t(1000)));
    }

    #[test]
    fn a_reboot_keeps_waiting_even_when_the_new_clock_is_larger() {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 500);
        put(&mut v, &attitude(40_000), 1000);
        assert_eq!(v.session.armed_since, Some(t(500)));
        // Riavvio a 2 s, scheda pronta 5 s dopo; il collegamento torna dopo
        // 120 s, quando l'orologio nuovo (114 s) supera il vecchio (40 s).
        put(&mut v, &heartbeat(true), 121_000);
        put(&mut v, &attitude(114_000), 121_000);
        assert_eq!(v.session.armed_since, None);
        // Lo scarto resta 46 s sopra il riferimento: l'attesa non finisce.
        put(&mut v, &attitude(115_000), 122_000);
        put(&mut v, &attitude(175_000), 182_000);
        assert_eq!(v.session.armed_since, None);
        // Un armamento visto la chiude, e il riferimento si rifà
        // sull'avvio nuovo: dopo un altro silenzio lo stesso avvio si prova.
        put(&mut v, &heartbeat(false), 183_000);
        put(&mut v, &heartbeat(true), 184_000);
        assert_eq!(v.session.armed_since, Some(t(184_000)));
        put(&mut v, &attitude(177_000), 184_000);
        put(&mut v, &heartbeat(true), 189_000);
        assert_eq!(v.session.armed_since, None);
        put(&mut v, &attitude(182_050), 189_050);
        assert_eq!(v.session.armed_since, Some(t(184_000)));
    }

    #[test]
    fn a_tcp_burst_returns_to_counting_within_the_burst() {
        let mut v = armed_then_silent();
        // Dopo il silenzio arriva di colpo la coda: campioni di 1,5 s, 1 s,
        // 0,5 s prima, ognuno in ritardo sul riferimento. Si aspetta.
        put(&mut v, &attitude(63_850), 5350);
        put(&mut v, &attitude(64_350), 5355);
        assert_eq!(v.session.armed_since, None);
        put(&mut v, &attitude(64_850), 5360);
        // Con 0,51 s di ritardo è già entro la tolleranza: lo stesso avvio,
        // dentro la raffica.
        assert_eq!(v.session.armed_since, Some(t(1000)));
        // E resta, per il resto del volo.
        for ms in [5400u32, 6000, 60_000, 600_000] {
            put(&mut v, &attitude(60_000 + ms), u64::from(ms) + 100);
            put(&mut v, &heartbeat(true), u64::from(ms) + 100);
            assert_eq!(v.session.armed_since, Some(t(1000)), "a {ms} ms");
        }
    }

    /// L'orologio della scheda all'istante `ms`: 60 s dall'accensione allo 0
    /// delle prove, più lento di quello del PC di `ppm` milionesimi (più
    /// veloce se `ppm` è negativo).
    fn drifting_board(ms: u64, ppm: i64) -> u32 {
        let ms = i64::try_from(ms).expect("ms di prova");
        u32::try_from(60_000 + ms - ms * ppm / 1_000_000).expect("orologio di prova")
    }

    /// Armata a 1 s davanti a G-Controller, poi collegata per `hours` ore
    /// con un campione dell'orologio ogni 2 s (nessun silenzio). Dà la
    /// sessione e l'istante dell'ultimo campione, in ms.
    fn connected_for(hours: u64, ppm: i64) -> (FlightSession, u64) {
        let mut session = FlightSession::default();
        session.on_heartbeat(false, t(0));
        session.on_heartbeat(true, t(1000));
        let mut last = 1000;
        while last + 2000 <= hours * 3_600_000 + 1000 {
            session.on_board_clock(drifting_board(last, ppm), t(last));
            last += 2000;
        }
        session.on_board_clock(drifting_board(last, ppm), t(last));
        assert_eq!(session.armed_since, Some(t(1000)));
        (session, last)
    }

    #[test]
    fn a_drifting_board_clock_after_hours_is_the_same_boot() {
        // Più lenta di 50 e 100 ppm (lo scarto sale e il riferimento resta ai
        // primi campioni), più veloce di 50 ppm (il riferimento la segue).
        for ppm in [50, 100, -50] {
            for hours in [3, 8, 24] {
                let (mut session, last) = connected_for(hours, ppm);
                // 4 s di silenzio, poi un campione dal vivo.
                let back = last + 4000;
                session.on_board_clock(drifting_board(back, ppm), t(back));
                assert_eq!(
                    session.armed_since,
                    Some(t(1000)),
                    "{ppm} ppm dopo {hours} h"
                );
            }
        }
    }

    #[test]
    fn a_reboot_after_hours_is_never_the_same_boot() {
        // La banda che cresce con la deriva non lascia passare un riavvio, a
        // nessuna età: né con l'orologio nuovo vicino a 0 (altro avvio), né
        // con l'orologio nuovo oltre quello del riferimento (si aspetta).
        for ppm in [50, 100, -50] {
            for hours in [3, 8, 24, 48] {
                for new_clock in [10_000, 190_000] {
                    let (mut session, last) = connected_for(hours, ppm);
                    // Riavvio subito dopo l'ultimo campione; il collegamento
                    // torna 200 s dopo.
                    let back = last + 200_000;
                    session.on_heartbeat(true, t(back));
                    session.on_board_clock(new_clock, t(back));
                    session.on_board_clock(new_clock + 1000, t(back + 1000));
                    assert_eq!(
                        session.armed_since, None,
                        "{ppm} ppm, {hours} h, orologio nuovo {new_clock}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_drift_band_cannot_hold_a_reboot() {
        // La prova del commento del modulo, a 8 h e a 48 h di accensione: il
        // riavvio più sfavorevole riparte appena dopo l'ultimo campione e
        // torna con l'orologio nuovo che ha appena superato quello del
        // riferimento. Lo scarto è sopra il riferimento di quasi tutta
        // l'accensione, il bordo alto è 1 s + 0,02 % di lei.
        for hours in [8, 48] {
            let (mut session, last) = connected_for(hours, 100);
            let floor_boot = drifting_board(1000, 100);
            let back = last + 4000;
            session.on_board_clock(floor_boot + 3000, t(back));
            assert_eq!(session.armed_since, None, "{hours} h");
            session.on_board_clock(floor_boot + 4000, t(back + 1000));
            assert_eq!(session.armed_since, None, "{hours} h");
        }
    }

    #[test]
    fn a_late_backlog_waits_for_a_live_sample() {
        let mut v = armed_then_silent();
        // Arrivano prima i campioni rimasti indietro nel collegamento:
        // l'orologio è andato avanti poco. Non si decide.
        put(&mut v, &attitude(61_350), 5300);
        put(&mut v, &attitude(62_000), 5310);
        assert_eq!(v.session.armed_since, None);
        // Poi il campione dal vivo: lo stesso avvio.
        put(&mut v, &attitude(65_400), 5400);
        assert_eq!(v.session.armed_since, Some(t(1000)));
    }

    #[test]
    fn without_clock_evidence_the_timer_is_unknown() {
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 1000);
        put(&mut v, &heartbeat(true), 2000);
        assert_eq!(v.session.armed_since, Some(t(1000)));
        // Nessun campione dell'orologio prima del silenzio: niente da
        // confrontare dopo. Il tempo non torna.
        put(&mut v, &heartbeat(true), 6000);
        assert_eq!(v.session.armed_since, None);
        put(&mut v, &attitude(10_000), 6050);
        put(&mut v, &attitude(10_050), 6100);
        assert_eq!(v.session.armed_since, None);
        assert_eq!(v.session.arm_events, 1);
    }

    #[test]
    fn a_short_pause_needs_no_proof() {
        let mut v = armed_then_silent();
        // 2,9 s senza niente: sotto il silenzio, il tempo continua.
        put(&mut v, &heartbeat(true), 4200);
        assert_eq!(v.session.armed_since, Some(t(1000)));
    }

    #[test]
    fn a_hovering_drone_keeps_one_segment() {
        // Fermo: posizioni garantite ogni secondo, tutte sotto i 2 m, per
        // 5 s; poi 3 m più in là. Nessun buco di posizioni: un tratto.
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 50);
        put(&mut v, &position(0.0), 100);
        for ms in [1100, 2100, 3100, 4100, 5100] {
            put(&mut v, &heartbeat(true), ms);
            put(&mut v, &position(0.5), ms);
        }
        put(&mut v, &ekf(EKF_POS_HORIZ_ABS), 5100);
        put(&mut v, &position(3.0), 6000);
        assert_eq!(
            v.session.track.segments(),
            [&[sent_point(0.0), sent_point(3.0)][..]]
        );
    }

    #[test]
    fn a_gap_without_positions_starts_a_new_segment() {
        // Heartbeat ogni secondo, ma la posizione garantita manca per 4 s.
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 50);
        put(&mut v, &position(0.0), 100);
        put(&mut v, &position(3.0), 200);
        for ms in [1000, 2000, 3000, 4000] {
            put(&mut v, &heartbeat(true), ms);
        }
        put(&mut v, &ekf(EKF_POS_HORIZ_ABS), 4000);
        put(&mut v, &position(6.0), 4200);
        assert_eq!(
            v.session.track.segments(),
            [
                &[sent_point(0.0), sent_point(3.0)][..],
                &[sent_point(6.0)][..],
            ]
        );
        // 2,9 s non spezzano.
        let mut v = proven();
        put(&mut v, &heartbeat(false), 0);
        put(&mut v, &heartbeat(true), 50);
        put(&mut v, &position(0.0), 100);
        put(&mut v, &position(3.0), 200);
        put(&mut v, &heartbeat(true), 1000);
        put(&mut v, &heartbeat(true), 2000);
        put(&mut v, &position(6.0), 3100);
        assert_eq!(
            v.session.track.segments(),
            [&[sent_point(0.0), sent_point(3.0), sent_point(6.0)][..]]
        );
    }

    #[test]
    fn the_track_gap_is_the_position_validity() {
        assert_eq!(TRACK_GAP, crate::streams::valid_for(33));
    }
}
