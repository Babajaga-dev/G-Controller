//! Una GCS minima per i test del veicolo finto: riceve quello che il finto
//! manda e gli scrive, senza passare dalla GCS vera.

use std::collections::{BTreeMap, BTreeSet};
use std::iter;
use std::net::SocketAddr;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crossbeam_channel::Receiver;
use gc_core::sim::{bench_params, FakeVehicle};
use gc_core::transport::Transport;
use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::{MavHeader, Message};

use super::{open_udp, LONG_WAIT};

/// Una GCS minima: riceve quello che il finto manda e gli scrive. Un thread
/// riceve senza limite all'attesa e passa i messaggi su un canale.
pub struct Bare {
    transport: Closing,
    pub incoming: Receiver<MavMessage>,
    pub vehicle: FakeVehicle,
}

/// Il trasporto di `Bare`: quando cade, `close` ferma il thread che riceve.
struct Closing(Arc<dyn Transport>);

impl Drop for Closing {
    fn drop(&mut self) {
        self.0.close();
    }
}

impl Bare {
    /// Con i parametri del banco: con la lista vuota non ci sono bussole e la
    /// scheda non dice «Compass not calibrated».
    pub fn start() -> Bare {
        Self::with_setup(bench_params(), |_| {})
    }

    /// Come `start`, con un finto che serve i parametri dati e con `setup`
    /// (vedi `FakeVehicle::with_setup`).
    pub fn with_setup(params: Vec<(String, f32)>, setup: impl FnOnce(&FakeVehicle)) -> Bare {
        Self::with_vehicle(|listen| FakeVehicle::with_setup(listen, params, setup))
    }

    /// Come `with_setup`, con un finto che `start` avvia verso l'indirizzo della GCS.
    pub fn with_vehicle(start: impl FnOnce(SocketAddr) -> FakeVehicle) -> Bare {
        let (listen, transport) = open_udp();
        let (tx, incoming) = crossbeam_channel::unbounded();
        let reader = transport.clone();
        // Finisce con `close`, quando cade `Closing`.
        thread::spawn(move || {
            while let Ok((_, m)) = reader.recv() {
                if tx.send(m).is_err() {
                    return;
                }
            }
        });
        let vehicle = start(listen);
        // Il finto è raggiungibile solo dopo il suo primo pacchetto.
        assert!(
            incoming.recv_timeout(LONG_WAIT).is_ok(),
            "il finto non manda l'heartbeat"
        );
        Bare {
            transport: Closing(transport),
            incoming,
            vehicle,
        }
    }

    /// Come `with_setup`, senza impostazioni.
    pub fn with_params(params: Vec<(String, f32)>) -> Bare {
        Self::with_setup(params, |_| {})
    }

    /// Manda `m` come la GCS della scheda (sysid 255, `MAV_GCS_SYSID` di
    /// fabbrica).
    pub fn send(&self, m: MavMessage) {
        self.send_from(255, m);
    }

    /// Manda `m` dal sistema `sysid`, per esempio una seconda GCS.
    pub fn send_from(&self, sysid: u8, m: MavMessage) {
        let h = MavHeader {
            system_id: sysid.into(),
            component_id: 190,
            sequence: 0,
        };
        self.transport.0.send(&h, &m).unwrap();
    }

    pub fn next(&self, deadline: Instant) -> Option<MavMessage> {
        self.incoming
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            .ok()
    }

    /// Tutti i messaggi arrivati in `d`, in ordine di arrivo.
    pub fn received(&self, d: Duration) -> Vec<MavMessage> {
        let deadline = Instant::now() + d;
        iter::from_fn(|| self.next(deadline)).collect()
    }

    /// Aspetta il primo `name`, al più per `timeout`.
    pub fn wait_message(&self, name: &str, timeout: Duration) -> bool {
        let deadline = Instant::now() + timeout;
        while let Some(m) = self.next(deadline) {
            if m.message_name() == name {
                return true;
            }
        }
        false
    }

    /// Riceve fino a `n` messaggi `name`, al più per `timeout`: restituisce
    /// quelli e i nomi degli altri arrivati intanto.
    pub fn take(
        &self,
        name: &str,
        n: usize,
        timeout: Duration,
    ) -> (Vec<MavMessage>, BTreeSet<&'static str>) {
        let deadline = Instant::now() + timeout;
        let mut taken = Vec::new();
        let mut others = BTreeSet::new();
        while taken.len() < n {
            let Some(m) = self.next(deadline) else {
                break;
            };
            if m.message_name() == name {
                taken.push(m);
            } else {
                others.insert(m.message_name());
            }
        }
        (taken, others)
    }

    /// Riceve finché ognuno di `names` è arrivato almeno `n` volte, al più per
    /// `timeout`: restituisce i messaggi di ciascuno.
    pub fn take_each(
        &self,
        names: &[&str],
        n: usize,
        timeout: Duration,
    ) -> BTreeMap<&'static str, Vec<MavMessage>> {
        let deadline = Instant::now() + timeout;
        let mut taken: BTreeMap<&'static str, Vec<MavMessage>> = BTreeMap::new();
        let enough = |taken: &BTreeMap<&str, Vec<MavMessage>>| {
            names
                .iter()
                .all(|name| taken.get(name).is_some_and(|m| m.len() >= n))
        };
        while !enough(&taken) {
            let Some(m) = self.next(deadline) else {
                break;
            };
            taken.entry(m.message_name()).or_default().push(m);
        }
        taken
    }

    /// Riceve finché il finto non ha passato almeno 1 s del suo orologio dopo
    /// l'ultimo messaggio arrivato: fino al terzo heartbeat dopo, che parte
    /// almeno un periodo dopo (al più uno per giro, a passo fisso, mai prima
    /// del previsto: vedi
    /// `sim::tests::the_third_heartbeat_after_any_instant_is_a_period_later`;
    /// il secondo può partire quasi insieme al primo). Restituisce i nomi degli
    /// altri messaggi arrivati intanto.
    ///
    /// La prova vale solo con l'heartbeat al suo passo: un gancio dei test
    /// (`set_armed`, `set_mode`, `set_flying`) ne fa partire uno subito, fuori
    /// passo. Per questo i tre heartbeat devono dire la stessa cosa (armamento,
    /// modo, `system_status`): un cambio nella finestra fa fallire l'attesa,
    /// invece di accorciarla senza dirlo.
    pub fn one_board_second(&self) -> BTreeSet<&'static str> {
        let (beats, others) = self.take("HEARTBEAT", 3, LONG_WAIT);
        assert_eq!(beats.len(), 3, "heartbeat");
        let content: Vec<_> = beats
            .iter()
            .filter_map(|m| match m {
                MavMessage::HEARTBEAT(h) => Some((h.base_mode, h.custom_mode, h.system_status)),
                _ => None,
            })
            .collect();
        assert!(
            content.windows(2).all(|w| w[0] == w[1]),
            "la scheda è cambiata durante l'attesa: {content:?}"
        );
        others
    }

    /// Dal primo messaggio con l'orologio (vedi `board_ms`) a quello dopo l'
    /// `n`-esimo heartbeat: gli istanti dell'orologio e, per ogni heartbeat,
    /// l'istante del primo orologio dopo di lui. Il finto manda in ogni giro
    /// prima gli heartbeat e poi la telemetria: un heartbeat fra due orologi
    /// è partito fra i loro istanti, quello dello stesso giro del secondo
    /// compreso. Al più per `timeout`.
    pub fn heartbeats_on_the_clock(&self, n: usize, timeout: Duration) -> Clocked {
        let deadline = Instant::now() + timeout;
        let mut clocked = Clocked::default();
        let mut waiting = 0;
        while clocked.heartbeats.len() < n {
            let Some(m) = self.next(deadline) else {
                break;
            };
            if let Some(at) = board_ms(&m) {
                clocked.clock.push(at);
                clocked.heartbeats.extend(iter::repeat_n(at, waiting));
                waiting = 0;
            } else if !clocked.clock.is_empty() && m.message_name() == "HEARTBEAT" {
                waiting += 1;
            }
        }
        clocked
    }

    /// `name` si è fermato: sull'orologio della scheda, portato dagli altri
    /// messaggi che continuano, passano `span_ms` dopo l'ultimo `name` senza
    /// che ne arrivi un altro. Quelli già in volo arrivano prima e contano come
    /// ultimi. Con `span_ms` sopra 1 s (il periodo dell'intervallo 0, il più
    /// lento del finto), un flusso solo rallentato non passa per fermo. Al più
    /// per `timeout`.
    pub fn stops(&self, name: &str, span_ms: u64, timeout: Duration) -> bool {
        let deadline = Instant::now() + timeout;
        let mut last = None;
        while let Some(m) = self.next(deadline) {
            let Some(at) = board_ms(&m) else {
                continue;
            };
            if m.message_name() == name {
                last = Some(at);
            } else if at >= *last.get_or_insert(at) + span_ms {
                return true;
            }
        }
        false
    }
}

/// L'istante di un messaggio sull'orologio della scheda, in ms, per i messaggi
/// che lo portano.
pub fn board_ms(m: &MavMessage) -> Option<u64> {
    match m {
        MavMessage::ATTITUDE(a) => Some(u64::from(a.time_boot_ms)),
        MavMessage::SCALED_IMU2(i) => Some(u64::from(i.time_boot_ms)),
        MavMessage::SCALED_PRESSURE(p) => Some(u64::from(p.time_boot_ms)),
        MavMessage::SCALED_PRESSURE2(p) => Some(u64::from(p.time_boot_ms)),
        MavMessage::RC_CHANNELS(r) => Some(u64::from(r.time_boot_ms)),
        MavMessage::GLOBAL_POSITION_INT(p) => Some(u64::from(p.time_boot_ms)),
        MavMessage::GPS_RAW_INT(g) => Some(g.time_usec / 1000),
        MavMessage::RAW_IMU(i) => Some(i.time_usec / 1000),
        MavMessage::SERVO_OUTPUT_RAW(s) => Some(u64::from(s.time_usec) / 1000),
        _ => None,
    }
}

/// Gli istanti di `Bare::heartbeats_on_the_clock`, in ms sull'orologio della
/// scheda.
#[derive(Default)]
pub struct Clocked {
    pub clock: Vec<u64>,
    pub heartbeats: Vec<u64>,
}

/// L'intervallo mediano fra istanti consecutivi, in ms.
pub fn median_step(times: &[u64]) -> u64 {
    let mut intervals: Vec<u64> = times.windows(2).map(|w| w[1] - w[0]).collect();
    assert!(!intervals.is_empty(), "servono almeno due istanti");
    intervals.sort_unstable();
    intervals[intervals.len() / 2]
}

/// Mai più veloce del chiesto, con qualunque carico: si guarda tutta la serie
/// sull'orologio della scheda, non un intervallo per volta. Il finto manda a
/// passo fisso e mai prima del previsto, e un invio in ritardo di più di un
/// periodo fa ripartire il passo da lì: il secondo messaggio è in programma
/// non prima del primo, e da lì ognuno almeno un periodo dopo il precedente.
/// Quindi l'ultimo di `n` messaggi consecutivi viene almeno `n - 2` periodi
/// dopo il primo, per quanto in ritardo siano gli invii (il ritardo di un
/// invio accorcia l'intervallo dopo, mai la serie) e chi riceve. Un finto più
/// veloce di `(n - 1) / (n - 2)` volte il chiesto non ci sta. 1 ms per il
/// troncamento ai ms.
pub fn not_faster(messages: &[MavMessage], period_ms: u64) {
    let times: Vec<u64> = messages.iter().filter_map(board_ms).collect();
    not_faster_times(&times, period_ms);
}

/// `not_faster` su istanti già presi, in ms sull'orologio della scheda.
pub fn not_faster_times(times: &[u64], period_ms: u64) {
    let n = times.len() as u64;
    assert!(n >= 3, "servono almeno tre istanti: {times:?}");
    let span = times[times.len() - 1] - times[0];
    assert!(
        span + 1 >= (n - 2) * period_ms,
        "{n} messaggi in {span} ms, chiesti uno ogni {period_ms}"
    );
}
