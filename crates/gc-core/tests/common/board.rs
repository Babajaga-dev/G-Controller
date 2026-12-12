//! Una scheda scritta dal test, sul capo "scheda" di una coppia in memoria:
//! manda quello che il test le dice, più un heartbeat ArduCopter ogni 500 ms
//! e, a richiesta, le IMU e la richiesta di una posa che si ripetono da sole.
//!
//! Il capo della GCS registra ogni invio del worker mentre lo manda, nel
//! thread del worker: quando il worker pubblica un esito, gli invii fatti
//! prima sono già nel registro (vedi `commands`).

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use gc_core::link::{Gcs, LinkState};
use gc_core::transport::{memory_pair_raw, Frame, Transport};
use mavlink::dialects::ardupilotmega::{
    MavAutopilot, MavCmd, MavMessage, MavModeFlag, MavParamType, MavResult, MavState, MavType,
    AUTOPILOT_VERSION_DATA, COMMAND_ACK_DATA, COMMAND_LONG_DATA, HEARTBEAT_DATA, PARAM_VALUE_DATA,
    RAW_IMU_DATA, SCALED_IMU2_DATA,
};
use mavlink::types::CharArray;
use mavlink::MavHeader;

use super::{wait_for, LONG_WAIT};

/// Il periodo dell'heartbeat della scheda.
const BEAT: Duration = Duration::from_millis(500);
/// Il periodo delle IMU di `feed_imu` (25 Hz, come la base).
const IMU_PERIOD: Duration = Duration::from_millis(40);
/// Il periodo della richiesta ripetuta (`repeat_request`), come il firmware:
/// più di 1 s dall'ultima, a passi di 10 Hz (`AP_AccelCal::update`).
const REQUEST_PERIOD: Duration = Duration::from_millis(1100);
/// Il passo del thread della scheda.
const STEP: Duration = Duration::from_millis(5);

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Il capo della GCS: passa tutto al capo vero e registra ogni invio.
struct Recording {
    inner: Arc<dyn Transport>,
    log: Arc<Mutex<Vec<MavMessage>>>,
}

impl Transport for Recording {
    fn recv_frame(&self) -> io::Result<Frame> {
        self.inner.recv_frame()
    }

    fn send(&self, h: &MavHeader, m: &MavMessage) -> io::Result<()> {
        lock(&self.log).push(m.clone());
        self.inner.send(h, m)
    }

    fn close(&self) -> bool {
        self.inner.close()
    }
}

/// Lo stato condiviso fra il test e i thread della scheda.
struct Board {
    end: Arc<dyn Transport>,
    /// Consegna frame grezzi alla GCS (`send_raw_report`).
    raw: Sender<Frame>,
    /// Si tiene durante l'invio: i thread e il test non si scavalcano.
    sequence: Mutex<u8>,
    armed: AtomicBool,
    alive: AtomicBool,
    paused_until: Mutex<Option<Instant>>,
    params: Mutex<Vec<(String, f32)>>,
    /// L'accelerazione delle IMU mandate dal thread, in mG.
    feed: Mutex<Option<[i16; 3]>>,
    /// Il `param1` della richiesta ripetuta.
    repeat: Mutex<Option<f32>>,
    /// Da quando il thread ripete la richiesta dopo `repeat_request`: il
    /// passo riparte dall'invio, come `_last_position_request_ms`.
    request_from: Mutex<Option<Instant>>,
    /// L'accensione: l'orologio delle IMU di `feed_imu`.
    boot: Instant,
    /// Risponde alla richiesta della versione (`answer_version`).
    answer_version: AtomicBool,
}

/// L'UID che la scheda del test dice nella sua versione.
pub const BOARD_UID: u64 = 0x5EA_C0DE;

impl Board {
    fn send(&self, m: &MavMessage) -> io::Result<()> {
        let mut sequence = lock(&self.sequence);
        let h = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: *sequence,
        };
        *sequence = sequence.wrapping_add(1);
        self.end.send(&h, m)
    }

    /// Manda un MAG_CAL_REPORT grezzo con l'intestazione della scheda, sotto
    /// lo stesso lock della sequenza degli altri invii.
    fn send_raw_report(&self, payload: &[u8]) {
        let mut sequence = lock(&self.sequence);
        let h = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: *sequence,
        };
        *sequence = sequence.wrapping_add(1);
        self.raw
            .send(Frame::MagCalReport(h, payload.to_vec()))
            .expect("la GCS non riceve");
    }

    fn paused(&self) -> bool {
        lock(&self.paused_until).is_some_and(|t| Instant::now() < t)
    }

    /// Il thread della scheda: heartbeat, IMU e richiesta ripetuta.
    fn run(&self) {
        let start = Instant::now();
        let (mut next_beat, mut next_imu, mut next_request) = (start, start, start);
        while self.alive.load(Ordering::Relaxed) {
            let now = Instant::now();
            if now >= next_beat {
                next_beat = now + BEAT;
                if !self.paused() {
                    // Sotto il lock della sequenza: `set_armed` cambia e
                    // manda sotto lo stesso lock, e un heartbeat col valore
                    // di prima non arriva dopo il suo.
                    let mut sequence = lock(&self.sequence);
                    let beat = heartbeat(self.armed.load(Ordering::Relaxed));
                    let h = MavHeader {
                        system_id: 1,
                        component_id: 1,
                        sequence: *sequence,
                    };
                    *sequence = sequence.wrapping_add(1);
                    let _ = self.end.send(&h, &beat);
                }
            }
            if now >= next_imu {
                next_imu = now + IMU_PERIOD;
                if let Some(acc) = *lock(&self.feed) {
                    let at_ms = u64::try_from(now.duration_since(self.boot).as_millis())
                        .expect("orologio della scheda");
                    for m in imu_messages(at_ms, acc, [0; 3]) {
                        let _ = self.send(&m);
                    }
                }
            }
            // Sotto il lock della richiesta: `repeat_request` cambia posa e
            // passo insieme.
            let repeat = lock(&self.repeat);
            if let Some(from) = lock(&self.request_from).take() {
                next_request = from;
            }
            if now >= next_request {
                next_request = now + REQUEST_PERIOD;
                if let Some(param1) = *repeat {
                    let _ = self.send(&pose_request(param1));
                }
            }
            drop(repeat);
            thread::sleep(STEP);
        }
    }

    /// Il thread che riceve: passa tutto al test, serve i parametri, risponde
    /// alla richiesta della versione (con l'UID: l'identità della scheda si
    /// dimostra, come vuole il collegamento per non scambiarla con un'altra) e
    /// smette di ripetere la richiesta di una posa quando ne arriva l'eco,
    /// come il firmware.
    fn receive(&self, tx: &crossbeam_channel::Sender<MavMessage>) {
        while let Ok((_, m)) = self.end.recv() {
            match &m {
                MavMessage::PARAM_REQUEST_LIST(_) => {
                    let params = lock(&self.params).clone();
                    let count = u16::try_from(params.len()).expect("troppi parametri");
                    for (index, (name, value)) in (0u16..).zip(&params) {
                        let _ = self.send(&MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
                            param_value: *value,
                            param_count: count,
                            param_index: index,
                            param_id: CharArray::from(name.as_str()),
                            param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
                        }));
                    }
                }
                MavMessage::COMMAND_LONG(c)
                    if c.command == MavCmd::MAV_CMD_REQUEST_MESSAGE && c.param1 == 148.0 =>
                {
                    if self.answer_version.load(Ordering::Relaxed) {
                        let _ = self.send(&version(BOARD_UID));
                    }
                }
                MavMessage::COMMAND_LONG(c)
                    if c.command == MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS =>
                {
                    let mut repeat = lock(&self.repeat);
                    if *repeat == Some(c.param1) {
                        *repeat = None;
                    }
                }
                _ => {}
            }
            if tx.send(m).is_err() {
                return;
            }
        }
    }
}

/// La scheda del test (sistema 1, componente 1). Quando cade, i suoi thread
/// finiscono.
pub struct ScriptedBoard {
    board: Arc<Board>,
    incoming: Receiver<MavMessage>,
    /// Gli invii del worker, in ordine.
    log: Arc<Mutex<Vec<MavMessage>>>,
}

impl Drop for ScriptedBoard {
    fn drop(&mut self) {
        self.board.alive.store(false, Ordering::Relaxed);
        self.board.end.close();
    }
}

/// La GCS collegata alla scheda del test, disarmata, con l'identità della
/// scheda dimostrata.
pub fn scripted_gcs() -> (Gcs, ScriptedBoard) {
    let (gcs_end, end, raw) = memory_pair_raw();
    let log = Arc::new(Mutex::new(Vec::new()));
    let recording = Recording {
        inner: gcs_end,
        log: log.clone(),
    };
    let gcs = Gcs::start_with(Arc::new(recording), Box::new(|| {}));
    let board = Arc::new(Board {
        end,
        raw,
        sequence: Mutex::new(0),
        armed: AtomicBool::new(false),
        alive: AtomicBool::new(true),
        paused_until: Mutex::new(None),
        params: Mutex::new(Vec::new()),
        feed: Mutex::new(None),
        repeat: Mutex::new(None),
        request_from: Mutex::new(None),
        boot: Instant::now(),
        answer_version: AtomicBool::new(true),
    });
    let (tx, incoming) = crossbeam_channel::unbounded();
    let receiver = board.clone();
    thread::spawn(move || receiver.receive(&tx));
    let runner = board.clone();
    thread::spawn(move || runner.run());
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| s.link.state == LinkState::Connected
            && s.link.identity_confirmed),
        "la GCS non si collega alla scheda del test"
    );
    (
        gcs,
        ScriptedBoard {
            board,
            incoming,
            log,
        },
    )
}

impl ScriptedBoard {
    /// Manda `m` come sistema 1, componente 1, con la sequenza della scheda.
    pub fn send(&self, m: MavMessage) {
        self.board.send(&m).expect("la GCS non riceve");
    }

    /// Risponde (`true`, all'inizio) o no alla richiesta della versione:
    /// senza risposta, dopo un riavvio l'identità della scheda resta da
    /// dimostrare.
    pub fn answer_version(&self, on: bool) {
        self.board.answer_version.store(on, Ordering::Relaxed);
    }

    /// Quanti messaggi mandati dal worker finora soddisfano `pred` (vedi
    /// `commands` per quando il registro è completo).
    pub fn sent_count(&self, pred: impl Fn(&MavMessage) -> bool) -> usize {
        lock(&self.log).iter().filter(|m| pred(m)).count()
    }

    /// Un MAG_CAL_REPORT grezzo con il payload `payload`, come arriva da UDP
    /// o TCP (`Frame::MagCalReport`), con l'intestazione della scheda
    /// (sistema 1, componente 1, la sua sequenza): passa anche con una
    /// rotazione che il crate `mavlink` non conosce.
    pub fn send_raw_report(&self, payload: &[u8]) {
        self.board.send_raw_report(payload);
    }

    /// Arma o disarma: l'heartbeat con il nuovo stato parte subito, poi uno
    /// ogni 500 ms.
    pub fn set_armed(&self, on: bool) {
        let mut sequence = lock(&self.board.sequence);
        self.board.armed.store(on, Ordering::Relaxed);
        let h = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: *sequence,
        };
        *sequence = sequence.wrapping_add(1);
        self.board
            .end
            .send(&h, &heartbeat(on))
            .expect("la GCS non riceve");
    }

    /// Niente heartbeat per `d`, o fino a `end_pause`; le IMU e la richiesta
    /// ripetuta continuano.
    pub fn pause_heartbeat(&self, d: Duration) {
        *lock(&self.board.paused_until) = Some(Instant::now() + d);
    }

    /// Fa finire adesso la pausa dell'heartbeat: così un test la tiene finché
    /// non ha visto lo stato che aspetta, invece che per un tempo fisso.
    pub fn end_pause(&self) {
        *lock(&self.board.paused_until) = None;
    }

    /// Risponde a PARAM_REQUEST_LIST con `params`.
    pub fn serve_params(&self, params: Vec<(String, f32)>) {
        *lock(&self.board.params) = params;
    }

    /// RAW_IMU (`time_usec` = `at_ms` × 1000) e SCALED_IMU2 (`time_boot_ms` =
    /// `at_ms`) con l'accelerazione `acc_mg` e il giroscopio nullo.
    pub fn imu(&self, at_ms: u64, acc_mg: [i16; 3]) {
        self.imu_with_gyro(at_ms, acc_mg, [0; 3]);
    }

    /// Come `imu`, con il giroscopio in mrad/s.
    pub fn imu_with_gyro(&self, at_ms: u64, acc_mg: [i16; 3], gyro_mrad_s: [i16; 3]) {
        for m in imu_messages(at_ms, acc_mg, gyro_mrad_s) {
            self.send(m);
        }
    }

    /// Le IMU a 25 Hz con l'accelerazione `acc_mg` sull'orologio della
    /// scheda (dall'accensione), finché `None`. Non va mescolato con `imu`,
    /// che ha il suo tempo.
    pub fn feed_imu(&self, acc_mg: Option<[i16; 3]>) {
        *lock(&self.board.feed) = acc_mg;
    }

    /// La richiesta della posa `param1` subito e poi ogni `REQUEST_PERIOD`
    /// dall'invio (il passo del thread riparte da qui), finché `None` o finché
    /// arriva l'eco della stessa posa.
    pub fn repeat_request(&self, param1: Option<f32>) {
        let mut repeat = lock(&self.board.repeat);
        *lock(&self.board.request_from) = Some(Instant::now() + REQUEST_PERIOD);
        *repeat = param1;
        drop(repeat);
        if let Some(p) = param1 {
            self.send(pose_request(p));
        }
    }

    /// La risposta della scheda a `command`, per la GCS 255/190.
    pub fn ack(&self, command: MavCmd, result: MavResult) {
        self.send(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            target_system: 255,
            target_component: 190,
            ..COMMAND_ACK_DATA::DEFAULT
        }));
    }

    /// Il primo messaggio della GCS che soddisfa `pred`, entro `timeout`; gli
    /// altri arrivati prima si scartano.
    pub fn expect(
        &self,
        timeout: Duration,
        pred: impl Fn(&MavMessage) -> bool,
    ) -> Option<MavMessage> {
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            let m = self.incoming.recv_timeout(left).ok()?;
            if pred(&m) {
                return Some(m);
            }
        }
    }

    /// Gli heartbeat mandati finora dal worker (uno al secondo): un segno
    /// che il tempo è passato anche per lui, con tutti i suoi tick.
    pub fn gcs_heartbeats(&self) -> usize {
        lock(&self.log)
            .iter()
            .filter(
                |m| matches!(m, MavMessage::HEARTBEAT(hb) if hb.mavtype == MavType::MAV_TYPE_GCS),
            )
            .count()
    }

    /// Tutti i COMMAND_LONG `cmd` mandati dal worker finora. Un esito
    /// pubblicato dal worker viene dopo i suoi invii: letto l'esito, ci sono
    /// già; così anche dopo un suo heartbeat (`gcs_heartbeats`).
    pub fn commands(&self, cmd: MavCmd) -> Vec<COMMAND_LONG_DATA> {
        lock(&self.log)
            .iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_LONG(c) if c.command == cmd => Some(c.clone()),
                _ => None,
            })
            .collect()
    }
}

/// AUTOPILOT_VERSION con l'UID `uid`: con un UID diverso da `BOARD_UID` la
/// scheda si rivela un'altra.
pub fn version(uid: u64) -> MavMessage {
    MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
        flight_sw_version: 0x0407_00FF,
        uid,
        ..AUTOPILOT_VERSION_DATA::DEFAULT
    })
}

fn heartbeat(armed: bool) -> MavMessage {
    let mut base_mode = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    if armed {
        base_mode |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
    }
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode,
        system_status: MavState::MAV_STATE_STANDBY,
        mavlink_version: 3,
    })
}

/// La richiesta della scheda: COMMAND_LONG `MAV_CMD_ACCELCAL_VEHICLE_POS`
/// con `param1`, a sistema e componente 0, come la scheda vera
/// (`GCS_MAVLINK::send_accelcal_vehicle_position`, master 4.8.0-dev).
pub fn pose_request(param1: f32) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
        param1,
        ..COMMAND_LONG_DATA::DEFAULT
    })
}

/// RAW_IMU e SCALED_IMU2 come li manda la scheda: tempo in µs e in ms,
/// accelerazione in mG, giroscopio in mrad/s.
fn imu_messages(at_ms: u64, acc: [i16; 3], gyro: [i16; 3]) -> [MavMessage; 2] {
    [
        MavMessage::RAW_IMU(RAW_IMU_DATA {
            time_usec: at_ms * 1000,
            xacc: acc[0],
            yacc: acc[1],
            zacc: acc[2],
            xgyro: gyro[0],
            ygyro: gyro[1],
            zgyro: gyro[2],
            ..RAW_IMU_DATA::DEFAULT
        }),
        MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
            time_boot_ms: u32::try_from(at_ms).expect("tempo della scheda"),
            xacc: acc[0],
            yacc: acc[1],
            zacc: acc[2],
            xgyro: gyro[0],
            ygyro: gyro[1],
            zgyro: gyro[2],
            ..SCALED_IMU2_DATA::DEFAULT
        }),
    ]
}
