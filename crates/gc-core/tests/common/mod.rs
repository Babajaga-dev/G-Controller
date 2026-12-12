//! Aiutanti comuni ai test d'integrazione del collegamento, dei parametri e
//! del veicolo finto.
#![allow(
    dead_code,
    reason = "ogni file di test è un crate a sé e usa solo una parte degli aiutanti"
)]

pub mod bare;
pub mod board;

use std::net::{SocketAddr, UdpSocket};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::sim::FakeVehicle;
use gc_core::transport::{self, Endpoint, LinkError, Transport};
use mavlink::dialects::ardupilotmega::MavMessage;

/// La scadenza dell'attesa di una condizione che, con il sistema scarico,
/// arriva in un attimo: generosa, perché con più compilazioni in parallelo
/// arriva tardi. Un test che passa non la aspetta mai tutta.
pub const LONG_WAIT: Duration = Duration::from_secs(10);

/// Il lucchetto dei test a tempo vero: quelli che hanno finestre in tempo vero
/// (una risposta entro un secondo, un riavvio, una cartella lenta) con il finto e
/// il collegamento che sono thread veri. Lanciati insieme (un thread per test) si
/// rubano la CPU e una finestra scade perché un thread non ha girato, non perché
/// il codice sbaglia: ogni test che lo chiama (`realtime`) ne tiene il lucchetto
/// fino alla sua fine, uno alla volta. Un file di test lo chiama solo se ne ha
/// bisogno: gli altri restano in parallelo.
static REALTIME: Mutex<()> = Mutex::new(());

thread_local! {
    /// Il lucchetto preso dal test di questo thread, lasciato quando il thread
    /// finisce, cioè alla fine del test (dopo il `drop` del finto e della GCS).
    static REALTIME_HELD: std::cell::RefCell<Option<std::sync::MutexGuard<'static, ()>>> =
        const { std::cell::RefCell::new(None) };
}

/// Prende il lucchetto dei test a tempo vero, fino alla fine del test. Chi lo ha
/// già non lo riprende; un lucchetto avvelenato da un test fallito si usa lo
/// stesso (non protegge dati, ordina i test). Da chiamare dal thread del test,
/// non da un thread aiutante, che resterebbe fermo per sempre.
pub fn realtime() {
    REALTIME_HELD.with(|held| {
        let mut held = held.borrow_mut();
        if held.is_none() {
            *held = Some(REALTIME.lock().unwrap_or_else(PoisonError::into_inner));
        }
    });
}

/// Una porta UDP libera che nessun altro test di questo processo ha già avuto:
/// i test girano in parallelo e il sistema può riassegnare una porta appena
/// rilasciata.
pub fn free_udp_addr() -> SocketAddr {
    static HANDED_OUT: Mutex<Vec<u16>> = Mutex::new(Vec::new());
    let mut handed_out = HANDED_OUT.lock().unwrap_or_else(PoisonError::into_inner);
    loop {
        let addr = UdpSocket::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap();
        if !handed_out.contains(&addr.port()) {
            handed_out.push(addr.port());
            return addr;
        }
    }
}

/// `params` con il failsafe radio spento (`FS_THR_ENABLE` 0, aggiunto se
/// manca). Il finto ha il modello di ArduCopter: armato con `set_armed` senza
/// MANUAL_CONTROL e con il failsafe acceso andrebbe in failsafe radio e, a
/// terra, disarmerebbe al primo giro, come la scheda. Per i test che armano il
/// finto solo per il flag dell'heartbeat (`Silence`, `ShortReboot`, il
/// rifiuto da armata).
pub fn without_radio_failsafe(mut params: Vec<(String, f32)>) -> Vec<(String, f32)> {
    match params.iter_mut().find(|(n, _)| n == "FS_THR_ENABLE") {
        Some(entry) => entry.1 = 0.0,
        None => params.push(("FS_THR_ENABLE".to_string(), 0.0)),
    }
    params
}

/// L'heartbeat del finto per `quick_reboot`: a 200 ms un riavvio di 1,5 s lascia
/// un buco dell'heartbeat sotto i 2 s della ripresa.
pub const FAST_BEAT: Duration = Duration::from_millis(200);

/// L'età dell'heartbeat che conta come «appena visto» per `quick_reboot`.
const JUST_SEEN: Duration = Duration::from_millis(20);

/// Un riavvio del finto di 1,5 s con l'heartbeat a `FAST_BEAT`: nessuna
/// ripresa dell'heartbeat (buco sotto i 2 s), e il riavvio si vede solo dai
/// flussi chiesti di nuovo dalla sorveglianza del collegamento, con i flussi
/// della scheda a 0 (`gc_core::sim::with_board_streams_at_0`). Aspetta il riavvio contato;
/// `Err` se il carico ha allungato il buco fino a una ripresa o a Lost: la
/// prova non dice niente. Panico se il riavvio non si vede.
pub fn quick_reboot(gcs: &Gcs, vehicle: &FakeVehicle) -> Result<(), String> {
    vehicle.set_heartbeat_period(FAST_BEAT);
    // La pausa parte appena il collegamento ha visto un heartbeat: il buco
    // che misura è la pausa più il ritardo del primo heartbeat dopo, non
    // anche il tempo dall'ultimo heartbeat visto prima (che con il carico
    // arrivava a mezzo secondo e portava il buco oltre i 2 s).
    let gaps = gcs.read(|s| s.link.resumed_after_gap);
    if first_seen(gcs, |s| {
        s.link.heartbeat_age.is_some_and(|a| a <= JUST_SEEN)
    })
    .is_none()
    {
        return Err("nessun heartbeat appena visto prima della pausa".to_string());
    }
    vehicle.pause_heartbeat(Duration::from_millis(1500));
    let seen = first_value_within(gcs, LONG_WAIT, |s| {
        let l = &s.link;
        (l.reboots >= 1 || l.resumed_after_gap > gaps || l.state == LinkState::Lost)
            .then(|| (l.resumed_after_gap, l.state.clone()))
    });
    match seen {
        None => panic!("riavvio non visto: {:?}", gcs.read(|s| s.link.clone())),
        Some((_, (resumed, state))) if resumed > gaps || state == LinkState::Lost => Err(format!(
            "buco oltre la ripresa: {resumed} riprese, {state:?}"
        )),
        Some(_) => Ok(()),
    }
}

/// La scrittura di BATT_CAPACITY, il parametro dei test di scrittura.
pub fn set_capacity(value: f32) -> Command {
    Command::SetParam {
        name: "BATT_CAPACITY".into(),
        value,
    }
}

/// Aspetta fino a `timeout` che `cond` sia vera sullo stato condiviso.
pub fn wait_for(gcs: &Gcs, timeout: Duration, cond: impl Fn(&Shared) -> bool) -> bool {
    first_seen_within(gcs, timeout, cond).is_some()
}

/// Il primo istante in cui `f` dà un valore sullo stato condiviso, entro
/// `timeout`, con il valore: letti insieme, nella stessa lettura. Si vede, al
/// più, in ritardo: per un evento che non deve arrivare prima di un certo
/// istante, vederlo prima vuol dire che è arrivato prima; vederlo dopo, anche
/// con il sistema carico, non dà mai un falso errore.
pub fn first_value_within<T>(
    gcs: &Gcs,
    timeout: Duration,
    f: impl Fn(&Shared) -> Option<T>,
) -> Option<(Instant, T)> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(value) = gcs.read(&f) {
            return Some((Instant::now(), value));
        }
        if Instant::now() >= deadline {
            return None;
        }
        thread::sleep(Duration::from_millis(5));
    }
}

/// `first_value_within` entro `LONG_WAIT`.
pub fn first_value<T>(gcs: &Gcs, f: impl Fn(&Shared) -> Option<T>) -> Option<(Instant, T)> {
    first_value_within(gcs, LONG_WAIT, f)
}

/// Il primo istante in cui `cond` si vede vera sullo stato condiviso, entro
/// `timeout` (vedi `first_value_within`).
pub fn first_seen_within(
    gcs: &Gcs,
    timeout: Duration,
    cond: impl Fn(&Shared) -> bool,
) -> Option<Instant> {
    first_value_within(gcs, timeout, |s| cond(s).then_some(())).map(|(at, ())| at)
}

/// `first_seen_within` entro `LONG_WAIT`.
pub fn first_seen(gcs: &Gcs, cond: impl Fn(&Shared) -> bool) -> Option<Instant> {
    first_seen_within(gcs, LONG_WAIT, cond)
}

/// I messaggi della GCS fino all'`n`-esimo heartbeat dopo il primo messaggio
/// `from`, compreso; `None` se `messages` non arriva ancora fin lì. La GCS
/// manda al più un heartbeat al secondo, mai prima di un secondo dopo il
/// precedente: l'`n`-esimo parte almeno `n - 1` secondi dopo `from`, e chi
/// riceve nell'ordine di invio ha già ricevuto tutto quello che la GCS ha
/// mandato prima di lui.
pub fn up_to_heartbeat_after(
    messages: &[MavMessage],
    from: impl Fn(&MavMessage) -> bool,
    n: usize,
) -> Option<&[MavMessage]> {
    let start = messages.iter().position(from)?;
    let (end, _) = messages
        .iter()
        .enumerate()
        .skip(start)
        .filter(|(_, m)| matches!(m, MavMessage::HEARTBEAT(_)))
        .nth(n - 1)?;
    Some(&messages[..=end])
}

/// Quanti messaggi di `messages` soddisfano `f`.
pub fn count(messages: &[MavMessage], f: impl Fn(&MavMessage) -> bool) -> usize {
    messages.iter().filter(|m| f(m)).count()
}

/// Tutto quello che la GCS ha mandato al finto fino a `until`, con qualunque
/// carico: i conti fatti qui non perdono niente per strada. La GCS scrive al
/// finto solo dopo averne ricevuto il primo pacchetto, quindi dopo
/// `FakeVehicle::started`: il primo messaggio che il finto riceve parte dopo.
/// Da lì l'`n`-esimo heartbeat della GCS parte almeno `n - 1` secondi dopo
/// (vedi `up_to_heartbeat_after`): con `n - 1` oltre `until - started` parte
/// dopo `until`, e quando il finto l'ha ricevuto ha ricevuto anche tutto
/// quello che la GCS ha mandato prima. Fallisce solo se per `LONG_WAIT` non
/// arriva nessun heartbeat nuovo della GCS: l'attesa riparte a ogni heartbeat.
pub fn sent_until(vehicle: &FakeVehicle, until: Instant) -> Vec<MavMessage> {
    let whole_seconds = until.saturating_duration_since(vehicle.started()).as_secs();
    let n = usize::try_from(whole_seconds).expect("durata in secondi") + 2;
    let mut beats = 0;
    let mut deadline = Instant::now() + LONG_WAIT;
    loop {
        let received = vehicle.received();
        if let Some(sent) = up_to_heartbeat_after(&received, |_| true, n) {
            return sent.to_vec();
        }
        let now_beats = count(&received, |m| matches!(m, MavMessage::HEARTBEAT(_)));
        if now_beats > beats {
            beats = now_beats;
            deadline = Instant::now() + LONG_WAIT;
        }
        assert!(
            Instant::now() < deadline,
            "gli heartbeat della GCS non arrivano"
        );
        thread::sleep(Duration::from_millis(10));
    }
}

/// La GCS in ascolto su una porta libera. Il finto va avviato dopo, altrimenti
/// il suo socket potrebbe prendersi la porta; e tra la scelta della porta e
/// l'apertura un altro test in parallelo può prendersela lo stesso: allora si
/// riprova con un'altra.
pub fn listening_gcs() -> (Gcs, SocketAddr) {
    loop {
        let listen = free_udp_addr();
        let gcs = Gcs::start(Box::new(|| {}));
        gcs.send(Command::Connect(Endpoint::Udp { listen }));
        assert!(wait_for(&gcs, LONG_WAIT, |s| matches!(
            s.link.state,
            LinkState::WaitingForVehicle | LinkState::Failed(_)
        )));
        match gcs.read(|s| s.link.state.clone()) {
            LinkState::WaitingForVehicle => return (gcs, listen),
            LinkState::Failed(LinkError::PortInUse(_)) => {}
            other => panic!("collegamento: {other:?}"),
        }
    }
}

/// Un trasporto UDP in ascolto su una porta libera; se un altro test se la
/// prende nel frattempo, se ne prova un'altra.
pub fn open_udp() -> (SocketAddr, Arc<dyn Transport>) {
    loop {
        let listen = free_udp_addr();
        match transport::open(&Endpoint::Udp { listen }) {
            Err(LinkError::PortInUse(_)) => {}
            opened => return (listen, opened.unwrap()),
        }
    }
}

/// La pausa del riavvio breve: più dei 2 s dopo cui l'heartbeat che torna
/// conta come ripresa, meno dei 3 s di silenzio oltre cui la GCS passa a Lost.
const SHORT_REBOOT: Duration = Duration::from_millis(2300);

/// Il silenzio oltre cui la GCS passa a Lost (`LOST_AFTER` nel collegamento).
pub const LOST_AFTER: Duration = Duration::from_secs(3);

/// Una pausa del finto (`pause_heartbeat`) che il test tiene finché non vede
/// lo stato che aspetta, e poi chiude con `end_pause`: più lunga di ogni
/// attesa di una prova. Con una pausa a tempo, un sistema carico può vedere
/// l'heartbeat tornare prima di essersi accorto del silenzio.
pub const HELD_PAUSE: Duration = Duration::from_secs(60);

/// L'età oltre cui l'ultimo heartbeat non basta per scrivere, e i reinvii di
/// una scrittura sono sospesi (`HEARTBEAT_FRESH` nei parametri).
pub const HEARTBEAT_FRESH: Duration = Duration::from_millis(1500);

/// Un riavvio breve del finto (`pause_heartbeat` di 2,3 s), con quello che
/// serve a sapere se la GCS è passata da Lost. Il finto arma senza flusso:
/// va creato con `without_radio_failsafe`. La pausa la misura il thread del
/// finto, e il carico può allungare il silenzio che la GCS vede fino a Lost:
/// garantito è solo che il silenzio duri almeno la pausa. Che non arrivi a
/// Lost lo dice `without_lost`, con limiti che il carico può solo far
/// crescere; una prova in cui non lo esclude non dice niente.
pub struct ShortReboot {
    /// Prima dell'ultimo heartbeat che la GCS legge prima della pausa.
    sent: Instant,
}

impl ShortReboot {
    /// Avvia il riavvio breve. Prima si aspetta che l'orologio della scheda
    /// (`time_boot_ms` di SCALED_PRESSURE) passi 1 s: i primi valori dopo il
    /// riavvio restano sotto quelli di prima. Poi l'heartbeat da cui si conta
    /// il silenzio: il finto passa a un heartbeat al minuto e si arma, e
    /// l'heartbeat dell'armo parte subito, dopo `sent`; il prossimo sarebbe un
    /// minuto dopo. La GCS lo legge prima che la pausa parta: il silenzio dura
    /// almeno la pausa, con qualunque carico. Durante la pausa il finto torna
    /// disarmato e a un heartbeat al secondo, come una scheda ripartita.
    /// `Err` se il test arriva a impostarlo solo dopo la fine della pausa: la
    /// prova non dice niente.
    pub fn start(gcs: &Gcs, vehicle: &FakeVehicle) -> Result<ShortReboot, String> {
        assert!(wait_for(gcs, LONG_WAIT, |s| s.vehicle.baro[0]
            .is_some_and(|b| b.at_ms >= 1000)));
        vehicle.set_heartbeat_period(Duration::from_secs(60));
        let sent = Instant::now();
        vehicle.set_armed(true);
        assert!(
            wait_for(gcs, LONG_WAIT, |s| s.vehicle.armed),
            "l'heartbeat dell'armo non arriva"
        );
        vehicle.pause_heartbeat(SHORT_REBOOT);
        vehicle.set_armed(false);
        vehicle.set_heartbeat_period(Duration::from_secs(1));
        // La pausa finisce almeno `SHORT_REBOOT` dopo `sent`.
        let set = sent.elapsed();
        if set < SHORT_REBOOT {
            Ok(ShortReboot { sent })
        } else {
            Err(format!("pausa impostata {set:?} dopo l'armo, già finita"))
        }
    }

    /// Il primo istante in cui la scheda può essere tornata: la pausa parte
    /// dopo `sent`.
    pub fn back(&self) -> Instant {
        self.sent + SHORT_REBOOT
    }

    /// Il tempo che resta per le attese dopo la ripresa: oltre, `without_lost`
    /// non esclude più Lost.
    pub fn remaining(&self) -> Duration {
        (self.sent + SHORT_REBOOT + LOST_AFTER).saturating_duration_since(Instant::now())
    }

    /// `Ok` se la GCS non può essere passata da Lost prima di trattare
    /// l'heartbeat tornato, sapendo che a `resumed` l'aveva già trattato:
    /// l'heartbeat dell'armo l'ha letto dopo `sent`, e nessun tick prima può
    /// aver visto più di `resumed - sent` di silenzio. `Err` con il motivo, se
    /// no.
    pub fn resumed_in_time(&self, resumed: Instant) -> Result<(), String> {
        let resumed = resumed - self.sent;
        if resumed > LOST_AFTER {
            Err(format!(
                "ripresa vista {resumed:?} dopo l'armo: Lost possibile prima"
            ))
        } else {
            Ok(())
        }
    }

    /// `Ok` se la GCS non può essere passata da Lost fino a `last`: prima della
    /// ripresa come in `resumed_in_time`; dopo, l'heartbeat tornato l'ha letto
    /// almeno 2,3 s dopo `sent` (la pausa parte dopo `sent`), e fino alla
    /// scadenza, 3 s dopo, nessun tick vede più di 3 s di silenzio. `Err` con il
    /// motivo, se no.
    pub fn without_lost(&self, resumed: Instant, last: Instant) -> Result<(), String> {
        self.resumed_in_time(resumed)?;
        let last = last - self.sent;
        if last > SHORT_REBOOT + LOST_AFTER {
            Err(format!(
                "ultima lettura {last:?} dopo l'armo: Lost possibile dopo la ripresa"
            ))
        } else {
            Ok(())
        }
    }
}

/// Il finto smette di mandare l'heartbeat, e si sa da quando la GCS non ne
/// legge più. Il finto arma senza flusso: va creato con
/// `without_radio_failsafe`. Il finto passa a un heartbeat al minuto, si arma e si disarma:
/// ogni cambio di armato parte subito, e il prossimo heartbeat è un minuto
/// dopo, oltre le attese di una prova. Quando la GCS mostra di nuovo il
/// disarmo ha letto quell'ultimo heartbeat, partito dopo `before`: i limiti
/// qui sotto valgono con qualunque carico. Telemetria e risposte ai parametri
/// continuano.
pub struct Silence {
    /// Prima che parta l'ultimo heartbeat.
    before: Instant,
}

impl Silence {
    pub fn start(gcs: &Gcs, vehicle: &FakeVehicle) -> Silence {
        vehicle.set_heartbeat_period(Duration::from_secs(60));
        vehicle.set_armed(true);
        assert!(
            wait_for(gcs, LONG_WAIT, |s| s.vehicle.armed),
            "l'heartbeat dell'armo non arriva"
        );
        let before = Instant::now();
        vehicle.set_armed(false);
        assert!(
            wait_for(gcs, LONG_WAIT, |s| !s.vehicle.armed),
            "l'heartbeat del disarmo non arriva"
        );
        Silence { before }
    }

    /// `Ok` se quello che la GCS ha fatto entro `seen` l'ha fatto con
    /// l'heartbeat ancora fresco: l'ultimo l'ha letto dopo `before`, e fino a
    /// `seen` è passato al più `seen - before`. `Err` con il motivo, se no.
    pub fn fresh_at(&self, seen: Instant) -> Result<(), String> {
        let age = seen - self.before;
        if age > HEARTBEAT_FRESH {
            Err(format!(
                "vista {age:?} dopo il disarmo: l'heartbeat forse già vecchio"
            ))
        } else {
            Ok(())
        }
    }

    /// `Ok` se fino a `seen` la GCS non può essere passata a Lost: nessun tick
    /// può aver visto più di `seen - before` di silenzio. `Err` con il motivo,
    /// se no.
    pub fn connected_at(&self, seen: Instant) -> Result<(), String> {
        let silent = seen - self.before;
        if silent > LOST_AFTER {
            Err(format!(
                "vista {silent:?} dopo il disarmo: Lost possibile prima"
            ))
        } else {
            Ok(())
        }
    }
}

/// Ripete `attempt`, una prova che può non dire niente (`Err`, con il motivo),
/// finché una non è valida, al più 5 volte. Una prova valida fa tutte le sue
/// verifiche.
pub fn until_valid(attempt: impl FnMut() -> Result<(), String>) {
    until_valid_in(5, attempt);
}

/// `until_valid` con al più `tries` prove, per una prova che il carico rende
/// spesso muta (il suo test dice quanto spesso, misurato).
pub fn until_valid_in(tries: usize, mut attempt: impl FnMut() -> Result<(), String>) {
    let mut why = Vec::new();
    for _ in 0..tries {
        match attempt() {
            Ok(()) => return,
            Err(e) => why.push(e),
        }
    }
    panic!("nessuna prova valida su {tries}: {why:?}");
}
