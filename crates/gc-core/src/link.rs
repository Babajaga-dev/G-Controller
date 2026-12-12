//! Collegamento con la scheda: il worker `Gcs`, l'heartbeat della GCS, lo stato
//! del collegamento e le statistiche. Anche i comandi delle calibrazioni
//! passano da qui, con i controlli di `calib` fatti nel worker.
//!
//! Tre thread: quello dell'interfaccia legge `Shared` e manda `Command`; il
//! worker apre il collegamento, tiene lo stato e scrive `Shared`; un thread per
//! collegamento riceve i messaggi e li passa al worker su un canale. In TCP
//! l'apertura gira in un thread a parte, che passa l'esito al worker. Nelle
//! prove il worker può girare a passi all'ora data, senza thread
//! (`Gcs::stepped`).

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::io;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, RwLock, RwLockWriteGuard};
use std::thread::{self, JoinHandle, ThreadId};
use std::time::{Duration, Instant, SystemTime};

use crossbeam_channel::{select, Receiver, RecvError, Sender};
use mavlink::dialects::ardupilotmega::{
    MavAutopilot, MavCmd, MavMessage, MavModeFlag, MavParamError, MavResult, MavState, MavType,
    AUTOPILOT_VERSION_DATA, HEARTBEAT_DATA, PARAM_ERROR_DATA, PARAM_VALUE_DATA,
};
use mavlink::{MavHeader, Message};

use crate::calc::compass::MagReport;
use crate::calib::accel::{AccelLink, AccelRequest};
use crate::calib::mag::{self, MagCal, MagRequest};
use crate::calib::motors::{self, MotorCal, MotorRequest, MotorSetup};
use crate::calib::{self, CalError, CalRequest, CalState, Flow, Readiness, RebootTrack};
use crate::params::meta::MetaDb;
use crate::params::{same_value, ParamStore, WriteError, WriteOutcome};
use crate::pilot::{CommandId, ManualControl, VehicleCommand};
use crate::streams;
use crate::transport::{self, Endpoint, Frame, LinkError, Transport};
use crate::vehicle::{GapKind, LinkGap, Vehicle};

mod piloting;
mod stream_watch;

use piloting::{addressed_to_gcs, ManualLog, Silence, VehicleCommands};
pub use piloting::{
    CommandRecord, KillCause, KillUnconfirmed, ManualStats, Mute, SilenceEnd, GAP_LIMIT, GAP_WINDOW,
};
use stream_watch::{BootEdge, StreamWatch, WatchAction};

/// Identità MAVLink della GCS.
pub const GCS_SYSTEM_ID: u32 = 255;
pub const GCS_COMPONENT_ID: u8 = 190;

pub const TCP_SINGLE_CLIENT_HINT: &str =
    "Nessuna risposta: la porta TCP 5760 accetta un solo client, chiudi Mission Planner o gli script";

/// Il giro del worker del collegamento: lo stato del veicolo si pubblica a ogni giro (e
/// dopo un MANUAL_CONTROL), quindi un messaggio della scheda arriva al pilota fino a un giro
/// dopo la ricezione, più la coda. Lo usa `pilot::bench_run::PASS_LAG`.
pub(crate) const PUBLISH_TICK: Duration = Duration::from_millis(50);
const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
/// Senza heartbeat della scheda per più di 3 s il collegamento è `Lost`
/// (scelta della procedura). Il fatto: ArduPilot manda l'heartbeat a 1 Hz; la
/// scelta: tre heartbeat persi di fila. Un riavvio della scheda è più lungo
/// (vedi `RESTART_BURST`), e dopo `Lost` lo riconosce solo l'orologio delle
/// IMU.
const LOST_AFTER: Duration = Duration::from_secs(3);
const TCP_HINT_AFTER: Duration = Duration::from_secs(5);
const LOSS_WINDOW: Duration = Duration::from_secs(10);
const RATE_WINDOW: Duration = Duration::from_secs(2);
/// TCP: intervallo tra un tentativo di apertura e il successivo.
const RETRY_PERIOD: Duration = Duration::from_secs(2);
/// Silenzio oltre il quale la sequenza del bersaglio può ripartire da 0 e,
/// per l'heartbeat, i flussi si chiedono di nuovo (scelta della procedura:
/// due periodi dell'heartbeat a 1 Hz; una scheda ripartita ha perso gli
/// intervalli dei messaggi e la sequenza).
const RESUME_GAP: Duration = Duration::from_secs(2);
/// Attesa della conferma dei comandi di intervallo prima del ripiego.
const ACK_WAIT: Duration = Duration::from_secs(2);
/// Le attese prima di chiedere di nuovo AUTOPILOT_VERSION, una dopo l'altra,
/// finché non arriva una risposta alla richiesta (all'ingresso in
/// `Connected`, a una ripresa, a un riavvio): dopo l'ultima (30 s dalla
/// prima richiesta) si continua con l'ultima attesa, ogni 16 s, finché il
/// collegamento resta `Connected`. Senza la versione l'identità della scheda
/// non è confermata e le scritture sono rifiutate
/// (`WriteError::BoardUnconfirmed`): smettere di chiederla le bloccherebbe
/// per sempre.
const VERSION_RETRIES: [Duration; 4] = [
    Duration::from_secs(2),
    Duration::from_secs(4),
    Duration::from_secs(8),
    Duration::from_secs(16),
];
/// Le richieste della versione in programma: la prima e una per attesa di
/// `VERSION_RETRIES`. Quando anche l'ultima resta senza risposta per la sua
/// attesa, la scheda non risponde (`LinkStats::version_unanswered`).
const VERSION_REQUESTS: usize = VERSION_RETRIES.len() + 1;
/// Quanto prima del candidato del messaggio che conferma un riavvio può
/// arrivare il primo segno del nuovo avvio di un altro messaggio (vedi
/// `BootClock::restarted`): il silenzio di una ripresa e qualche secondo.
const SIGN_SPAN: Duration = Duration::from_secs(5);
/// Quanto sotto il massimo visto deve stare un `time_boot_ms` per essere un
/// candidato al riavvio (vedi `BootClock::observe`): un pacchetto arrivato
/// fuori ordine o in ritardo porta un valore di poco sotto, un riavvio vero
/// valori di pochi secondi contro un massimo molto più grande. Scelta della
/// procedura.
const REORDER_MARGIN_MS: u32 = 1_000;
/// Il contatore a 32 bit di `time_boot_ms` ricomincia da 0 dopo 49,7 giorni
/// di accensione: un valore sotto questo margine dopo un massimo a meno di
/// questo margine dalla fine è il contatore che ricomincia, non un riavvio.
/// Scelta della procedura (un minuto da una parte e dall'altra).
const WRAP_MARGIN_MS: u32 = 60_000;
/// Dopo un ritorno della scheda (vedi `Worker::clock_check`), quanto si
/// aspetta un `time_boot_ms` da confrontare con l'orologio tenuto: l'attesa
/// dell'ACK dei flussi (dopo cui parte il ripiego) e la prima attesa della
/// versione. Passata senza confronti, l'identità si conferma come se
/// l'orologio fosse stato verificato.
const CLOCK_CHECK_WAIT: Duration = ACK_WAIT.saturating_add(VERSION_RETRIES[0]);
/// Voci tenute in `Shared::write_log`.
const WRITE_LOG_CAP: usize = 100;
/// `on_update` al massimo 30 volte al secondo.
const MIN_UPDATE_INTERVAL: Duration = Duration::from_nanos(1_000_000_000 / 30);

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum LinkState {
    /// Nessun collegamento aperto: all'avvio e dopo `Command::Disconnect`.
    #[default]
    Disconnected,
    Connecting,
    WaitingForVehicle,
    Connected,
    Lost,
    Failed(LinkError),
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct LinkStats {
    pub state: LinkState,
    /// Sistema e componente dell'autopilota seguito.
    pub target: Option<(u8, u8)>,
    pub heartbeat_age: Option<Duration>,
    /// Messaggi al secondo della scheda seguita, negli ultimi 2 s: quelli di
    /// altri sistemi o componenti non contano.
    pub msgs_per_sec: f32,
    pub loss_percent: f32,
    /// Come `msgs_per_sec`, per nome del messaggio.
    pub rate_by_msg: BTreeMap<&'static str, f32>,
    /// UDP: i datagrammi arrivati sulla porta da un indirizzo diverso da quello
    /// della scheda seguita, scartati, da quando il collegamento è aperto. Se
    /// cresce, sulla porta trasmette anche qualcun altro.
    pub ignored_datagrams: u64,
    /// L'IP della scheda all'altro capo del collegamento (`Transport::board_ip`): in TCP
    /// quello dell'indirizzo, in UDP quello da cui parla la scheda seguita. `None` senza
    /// collegamento o finché la scheda non ha parlato.
    pub board_ip: Option<std::net::IpAddr>,
    pub hint: Option<String>,
    /// Quante volte l'heartbeat del bersaglio è tornato dopo più di 2 s di
    /// silenzio: un heartbeat perso o un riavvio breve. Si chiedono di nuovo
    /// i flussi; i parametri restano.
    pub resumed_after_gap: u32,
    /// Quante volte la scheda è ripartita, riconosciuto dal `time_boot_ms`
    /// tornato indietro (vedi `BootClock`). Torna a 0 quando la scheda si
    /// rivela un'altra (`board_changes`): i riavvii erano di quella di prima.
    pub reboots: u32,
    /// Come sono stati chiesti i flussi di telemetria l'ultima volta.
    pub streams: StreamRequest,
    /// La scheda non manda i messaggi richiesti: con l'heartbeat vivo, i
    /// messaggi con il suo orologio (ATTITUDE, SCALED_IMU2, SCALED_PRESSURE*)
    /// tacciono, e le tre nuove richieste dei flussi (vedi
    /// `link::stream_watch`) sono rimaste senza effetto. Intanto i flussi si
    /// chiedono ancora ogni 30 s, finché l'heartbeat è vivo. Torna `false` al
    /// primo di quei messaggi.
    pub streams_silent: bool,
    /// La scheda seguita; `None` finché non ce n'è una.
    pub board: Option<BoardIdentity>,
    /// Quante volte, dall'ultimo `Connect`, la scheda seguita si è rivelata
    /// un'altra (vedi `BoardIdentity`). Chi mostra dati o modifiche della scheda
    /// li butta quando il numero cresce. Quando cresce, nel core non resta
    /// niente della scheda di prima: veicolo, parametri (con lo scaricamento
    /// da capo), orologio della scheda e conto dei riavvii ripartono.
    pub board_changes: u32,
    /// La generazione del flusso di MANUAL_CONTROL: cresce a ogni cambio di scheda
    /// e non torna mai indietro, nemmeno con `Connect`. Il runtime del pilota la
    /// legge all'attivazione e la porta in ogni `Command::Manual`; un messaggio di
    /// una generazione diversa non parte.
    pub manual_stream: u64,
    /// La scheda non risponde alla richiesta della versione: le cinque
    /// richieste in programma (a 0, 2, 6, 14 e 30 s) sono rimaste senza
    /// risposta, anche l'ultima per i suoi 16 s. L'identità non è confermata
    /// e le scritture sono bloccate; le richieste continuano ogni 16 s.
    /// Torna `false` alla prima risposta.
    pub version_unanswered: bool,
    /// L'identità della scheda seguita è dimostrata: AUTOPILOT_VERSION ha dato
    /// l'UID (o detto che non ne ha uno) e un heartbeat dopo l'ha seguita. È lo
    /// stesso fatto che lascia passare le scritture. Torna `false` dopo ogni
    /// silenzio, finché la scheda che parla non riconferma l'UID. Due schede che
    /// non hanno un UID (`BoardUid::NotReported`) e lo stesso SYSID non si
    /// distinguono: per il core sono la stessa.
    pub identity_confirmed: bool,
    /// L'orologio della scheda è ripartito dopo un silenzio (il suo
    /// `time_boot_ms` è tornato indietro due volte), e AUTOPILOT_VERSION non
    /// ha ancora detto se è la stessa scheda ripartita o un'altra con lo
    /// stesso SYSID: niente si conta ancora, e l'identità non è confermata.
    /// Se la versione non risponde (`version_unanswered`) la scheda si conta
    /// come un'altra (`board_changes`).
    pub reboot_unconfirmed: bool,
    /// La scheda è tornata dopo un silenzio e il suo orologio non è ancora
    /// stato confrontato con quello di prima: finché un `time_boot_ms` non
    /// dice che è la stessa accensione (o un riavvio), l'identità non è
    /// confermata. L'attesa dura al più 4 s dal ritorno (9 s con un candidato
    /// di riavvio aperto), poi vale la versione da sola.
    pub clock_unchecked: bool,
    /// L'ora di sistema presa all'arrivo dell'ultimo heartbeat della scheda
    /// seguita, da mostrare ("ultimo heartbeat alle"). Resta anche dopo una
    /// riapertura del TCP, finché un nuovo `Connect` non azzera tutto.
    pub last_heartbeat_at: Option<SystemTime>,
    /// Il collegamento è al simulatore (aperto con `Command::ConnectSimulator`): il
    /// veicolo finto di G-Controller. Torna `false` con ogni altro `Connect`, con
    /// `Disconnect` e con un collegamento fallito. Il runtime del pilota non lascia mai
    /// il joypad finto con un collegamento che non lo è, e con lui non registra la prova
    /// al banco.
    pub simulator: bool,
}

/// La richiesta dei flussi di telemetria fatta a ogni ingresso in `Connected`
/// e a ogni ripresa o riavvio.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum StreamRequest {
    /// Nessuna richiesta ancora.
    #[default]
    None,
    /// Mandati i MAV_CMD_SET_MESSAGE_INTERVAL: si aspetta l'ACK per 2 s.
    Waiting,
    /// La scheda ha accettato i comandi di intervallo.
    Intervals,
    /// Nessun ACK in 2 s: è partita la richiesta vecchia, REQUEST_DATA_STREAM
    /// con tutti i flussi a 4 Hz. Solo per un veicolo che l'heartbeat dichiara
    /// di ArduCopter (`Vehicle::is_copter` è `Some(true)`), che tiene quelle
    /// frequenze in RAM: non cambia niente di permanente sulla scheda. Se il
    /// tipo non è ancora noto si aspetta l'heartbeat. Un ACK arrivato dopo non
    /// cambia lo stato: anche le frequenze della richiesta vecchia restano.
    Legacy,
    /// Nessun ACK in 2 s e il veicolo dichiara un tipo che non è di
    /// ArduCopter: la richiesta vecchia non parte da sola (su Plane e Rover
    /// cambierebbe parametri salvati) e i flussi possono mancare. Un ACK
    /// accettato arrivato dopo porta a `Intervals`: la scheda li ha presi.
    Unanswered,
}

/// Chi è la scheda seguita: sistema e componente dall'heartbeat, e l'UID del
/// processore da AUTOPILOT_VERSION. Due schede con lo stesso SYSID (il caso
/// comune: tutte nascono con 1) si distinguono solo dall'UID.
///
/// La scheda è un'altra (`LinkStats::board_changes` cresce) quando, dopo una
/// perdita del collegamento o una riapertura, risponde un sistema o componente
/// diverso, o quando l'UID che arriva è diverso dall'ultimo noto. Dopo ogni
/// ritorno (Lost, riavvio, riapertura TCP, e anche un buco di heartbeat di
/// 2–3 s senza Lost) l'UID torna `Unknown` finché una risposta nuova di
/// AUTOPILOT_VERSION non lo conferma: fino ad allora non si sa se è la
/// stessa, e le scritture dei parametri sono rifiutate. Se a uno di questi
/// ritorni (anche un riavvio visto dall'orologio della scheda) l'UID non era
/// noto all'ultimo heartbeat prima, la scheda si conta subito come
/// un'altra: che sia la stessa non si può dimostrare. Una risposta arrivata
/// dopo quell'heartbeat (nel silenzio, durante Lost, o prima del riavvio)
/// non conta per questo giudizio: può essere già della scheda nuova. Per la
/// stessa ragione una risposta conferma l'UID per le scritture solo dal
/// heartbeat dopo: fino ad allora sono rifiutate. Il costo: una scheda la
/// cui prima risposta arriva e il cui heartbeat dopo tarda più di 2 s, o che
/// riparte prima di quell'heartbeat, si conta come un'altra, e il suo
/// elenco si rilegge.
///
/// Il limite che resta: lo scambio fra due schede che hanno risposto
/// entrambe alla versione, con meno di 2 s di silenzio dell'heartbeat fra
/// l'una e l'altra, non si vede (né una risposta vecchia della prima che un
/// collegamento consegna dopo il primo heartbeat della seconda). Per i testi
/// (`vehicle::GapKind`) il limite è lo stesso con il silenzio di tutti i
/// messaggi: uno scambio con meno di 2 s senza nessun messaggio dà
/// un'interruzione di soli heartbeat, e i testi della prima restano attuali
/// fino alla risposta della seconda. Una scheda che risponde senza UID
/// (`NotReported`) si riconosce solo dal sistema e dal componente.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardIdentity {
    pub system: u8,
    pub component: u8,
    pub uid: BoardUid,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum BoardUid {
    /// AUTOPILOT_VERSION non è ancora arrivato da quando la scheda è tornata.
    #[default]
    Unknown,
    /// AUTOPILOT_VERSION è arrivato con `uid` e `uid2` a zero: la scheda non
    /// dà un UID.
    NotReported,
    /// `uid` e `uid2` di AUTOPILOT_VERSION, com'erano.
    Known { uid: u64, uid2: [u8; 18] },
}

impl BoardUid {
    fn from_version(v: &AUTOPILOT_VERSION_DATA) -> BoardUid {
        if v.uid == 0 && v.uid2.iter().all(|&b| b == 0) {
            BoardUid::NotReported
        } else {
            BoardUid::Known {
                uid: v.uid,
                uid2: v.uid2,
            }
        }
    }
}

#[derive(Default)]
pub struct Shared {
    pub link: LinkStats,
    pub vehicle: Vehicle,
    pub params: ParamStore,
    /// Gli invii di MANUAL_CONTROL partiti davvero.
    pub manual: ManualStats,
    /// Gli ultimi comandi al veicolo, dal più vecchio, con i loro esiti.
    pub commands: VecDeque<CommandRecord>,
    /// Il silenzio della prova al banco in corso.
    pub mute: Option<Mute>,
    /// Come è finito l'ultimo silenzio; `None` mentre uno è in corso.
    pub silence_end: Option<SilenceEnd>,
    /// L'ultimo «Spegni i motori» finito senza un ACK accettato, con la causa.
    /// Resta finché un arresto più nuovo partito non è accettato o chi lo
    /// mostra non manda `Command::AcknowledgeKill`; `Connect`, `Disconnect`, un
    /// collegamento fallito e un cambio di scheda non lo tolgono (vedi
    /// `KillUnconfirmed`, con il contratto). Lo copia il runtime del pilota
    /// (`PilotStatus::kill_unconfirmed`) per la fascia (task 19 del joypad).
    pub kill_unconfirmed: Option<KillUnconfirmed>,
    /// Gli ultimi esiti delle scritture, dal più vecchio: quelle chiuse dalla
    /// scheda e quelle rifiutate prima dell'invio.
    pub write_log: VecDeque<(String, Result<WriteOutcome, WriteError>)>,
    /// Le calibrazioni: conferma delle eliche, rifiuti e riavvio.
    pub calib: CalState,
    /// Quante voci sono entrate in `write_log` dall'avvio, anche quelle già
    /// uscite: chi ha letto fino a `n` trova le voci nuove nelle ultime
    /// `write_count - n` (al più tutte quelle che il registro tiene ancora).
    pub write_count: u64,
    /// I parametri che chiedono il riavvio (`RebootRequired` nei metadati)
    /// scritti dall'ultimo riavvio della scheda, quando si sa che la scheda ha
    /// il valore nuovo: la scheda lo ha, ma lo usa solo dopo il riavvio.
    /// - Entra la scrittura confermata (`WriteOutcome::Confirmed`) e quella
    ///   chiusa senza rilettura la cui rilettura tardiva
    ///   (`WriteOutcome::LateReadback`) porta il valore voluto, anche quando
    ///   è la risposta alla rilettura chiesta per nome (è della scheda). Non
    ///   entra un valore in dubbio (`params::Closed::doubted`: può essere la
    ///   copia di una risposta di prima, anche con il nome già incerto), né
    ///   un altro esito (la scheda non ha il valore nuovo, o non si sa), né un
    ///   nome senza metadati.
    /// - Le scritture ancora aperte quando la scheda riparte si chiudono senza
    ///   rilettura, e in nessun caso entrano. Al riavvio tenuto in attesa
    ///   della versione si chiudono come alla ripresa (`Timeout`, o l'esito
    ///   già fissato se congelate; una risposta dopo è una rilettura tardiva,
    ///   `LateReadback`, che non dice se il valore è stato scritto prima del
    ///   riavvio o dopo). Al riavvio riconosciuto subito le chiude
    ///   `mark_stale` (una congelata finisce `Interrupted`), l'elenco si
    ///   riscarica e una risposta dopo non è un esito.
    /// - Un nome riscritto poi al valore in uso resta: il valore in uso
    ///   dall'avvio non si conosce, e un riavvio in più costa poco.
    /// - Si svuota al riavvio visto dall'orologio, anche tenuto in attesa
    ///   della versione (la scheda è ripartita comunque, stessa o un'altra),
    ///   al riavvio riconosciuto (`on_reboot`), al cambio di scheda
    ///   (`board_changed`) e con un `Connect` o un `Disconnect`, dopo cui non
    ///   si sa più se la scheda è la stessa né se è ripartita. Non si svuota
    ///   con una riapertura o un Lost senza riavvio.
    /// - Vuoto vuol dire «nessuna scrittura da riavviare vista da questo
    ///   collegamento», non «la scheda non deve ripartire».
    /// - A Lost, alla ripresa e finché `link.identity_confirmed` è falso è un
    ///   dato di prima (non si sa ancora se la scheda è ripartita): chi lo
    ///   mostra lo dice come gli altri dati del veicolo.
    pub reboot_due: BTreeSet<String>,
    /// Il numero del `Connect` o `Disconnect` di cui `link` mostra lo stato:
    /// chi scrive `link` (`Gcs::send` o il worker) non copre lo stato di un
    /// comando più recente con quello di uno precedente.
    link_generation: u64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    Connect(Endpoint),
    /// Come `Connect` in UDP su `listen`, verso il simulatore: il veicolo finto partito da
    /// G-Controller, con il socket in `fake`. Si ascolta solo lui
    /// (`transport::open_simulator`): è lui il simulatore di `LinkStats::simulator`, mai
    /// un altro mittente sulla stessa porta, che per ogni regola è una scheda vera.
    ConnectSimulator {
        listen: std::net::SocketAddr,
        fake: std::net::SocketAddr,
    },
    Disconnect,
    RequestParams,
    SetParam {
        name: String,
        value: f32,
    },
    Calib(CalRequest),
    /// MANUAL_CONTROL del pilota: parte subito, solo con la scheda
    /// `Connected` e fuori dai silenzi della prova al banco, e solo se `stream` è
    /// la generazione del flusso di adesso (`LinkStats::manual_stream`): il runtime
    /// la prende all'attivazione, che passa dal cancello dell'identità, e la porta
    /// in ogni messaggio. Al cambio di scheda il worker passa alla generazione dopo
    /// e ogni messaggio di quella di prima cade, quando che arrivi.
    Manual {
        mc: ManualControl,
        stream: u64,
    },
    /// Il pilota ferma il flusso apposta: la ripresa non conta come buco.
    ManualPause,
    /// Gancio dei test: il segnale di vita della prova motori di questo worker vale il
    /// tempo dato invece di `calib::motors::KEEPALIVE` (vedi `set_keepalive_hook`).
    #[cfg(feature = "test-hooks")]
    TestKeepAlive(Duration),
    /// Un comando al veicolo, seguito fino alla risposta in `Shared::commands`.
    Vehicle {
        id: CommandId,
        cmd: VehicleCommand,
    },
    /// Un silenzio della prova al banco, al più `BENCH_MUTE_MAX`.
    BenchMute(Mute),
    /// Fine anticipata del silenzio.
    BenchUnmute,
    /// Chi mostra `Shared::kill_unconfirmed` l'ha fatto vedere all'utente: il
    /// segno dell'arresto `id` si toglie (uno più nuovo resta, e anche quello di
    /// un arresto ancora aperto). Vedi `KillUnconfirmed`.
    AcknowledgeKill(CommandId),
    /// Toglie la storia dei messaggi della scheda (`Vehicle::clear_texts`): il pulsante
    /// «Cancella» della pagina Messaggi. Il collegamento non cambia.
    ClearTexts,
}

type OnUpdate = Box<dyn Fn() + Send + Sync>;

/// Un comando con il numero dell'ultimo `Connect` o `Disconnect` mandato, lui
/// compreso, e l'istante in cui è entrato nel canale.
type Order = (u64, Instant, Command);

/// Il canale dei comandi e il numero dell'ultimo `Connect` o `Disconnect`.
struct Orders {
    sender: Sender<Order>,
    generation: u64,
}

/// Chi sta leggendo `Shared` dentro `Gcs::read` o `Reader::read`, e lo stato
/// da mostrare quando smette.
#[derive(Default)]
struct Readers {
    /// Un elemento per ogni `read` aperta, con il thread che la tiene.
    threads: Vec<ThreadId>,
    /// Il `Connect` o `Disconnect` più recente mandato da dentro una `read`,
    /// con il suo numero: il lock era già preso, si mostra alla fine.
    deferred: Option<(u64, LinkState)>,
}

/// Il collegamento visto dall'interfaccia: nessun metodo aspetta l'I/O. Al
/// più si aspetta che il worker finisca di copiare lo stato in `Shared`, o che
/// un altro thread finisca la sua `read`.
///
/// Le copie (il pilota ne tiene una) parlano con lo stesso worker e
/// condividono i numeri dei comandi e il registro delle `read`; il worker
/// finisce quando cade l'ultima. Chi deve solo leggere senza tenerlo in vita
/// usa un `Reader`.
#[derive(Clone)]
pub struct Gcs {
    view: Arc<View>,
    /// Il lock tiene i numeri nell'ordine in cui i comandi entrano nel canale.
    orders: Arc<Mutex<Orders>>,
    /// Il thread del worker non è partito: lo stato resta questo errore e i
    /// comandi non hanno chi li esegue.
    dead: Option<LinkError>,
    /// Gancio dei test: l'ora dell'ultimo passo del worker a passi
    /// (`LinkStepper::step`), con cui si segna l'entrata dei comandi in coda;
    /// senza, l'ora vera.
    #[cfg(feature = "test-hooks")]
    clock: Arc<Mutex<Option<Instant>>>,
}

/// Avvia un thread con quel nome. Il worker la tiene in un campo: i test ne
/// mettono una che fallisce.
type Spawn = fn(&str, Box<dyn FnOnce() + Send>) -> io::Result<JoinHandle<()>>;

fn spawn_thread(name: &str, f: Box<dyn FnOnce() + Send>) -> io::Result<JoinHandle<()>> {
    thread::Builder::new().name(name.into()).spawn(f)
}

/// Fa partire chi riempie la coda di un collegamento appena aperto (vedi
/// `Feed`). Il worker la tiene in un campo: il worker a passi ne mette una
/// senza thread.
type StartFeed = fn(Spawn, Arc<dyn Transport>, Sender<Incoming>) -> io::Result<Feed>;

/// Chi riempie la coda di un collegamento (`ActiveLink::incoming`).
enum Feed {
    /// Il thread di ricezione (`spawn_reader`), da aspettare alla chiusura.
    Thread(JoinHandle<()>),
    /// Gancio dei test: il passo del worker a passi (`LinkStepper::step`) ci
    /// mette quello che il trasporto ha già ricevuto, con l'ora del passo.
    #[cfg(feature = "test-hooks")]
    Step(Sender<Incoming>),
}

/// L'errore mostrato quando il sistema non dà un thread.
fn thread_error(what: &str, e: &io::Error) -> LinkError {
    LinkError::Other(format!("impossibile avviare il thread {what}: {e}"))
}

/// Lo stato condiviso e chi lo sta leggendo: lo tengono ogni copia del `Gcs` e
/// ogni `Reader`.
struct View {
    shared: Arc<RwLock<Shared>>,
    readers: Mutex<Readers>,
}

/// Legge lo stato condiviso come `Gcs::read`, senza tenere il `Gcs`: per chi
/// non deve tenerlo in vita, come una `on_update` che legge lo stato (gira sul
/// thread del worker). Il worker finisce quando cade l'ultima copia del `Gcs`,
/// anche se restano dei `Reader`.
#[derive(Clone)]
pub struct Reader {
    view: Arc<View>,
}

impl Reader {
    /// Come `Gcs::read`: `f` vede lo stato condiviso con il lock preso; un
    /// `Connect` o `Disconnect` mandato da dentro, sullo stesso thread, si
    /// vede quando la lettura finisce.
    pub fn read<R>(&self, f: impl FnOnce(&Shared) -> R) -> R {
        self.view.read(f)
    }
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Una `read` aperta: quando cade la toglie da `Readers` e, se era l'ultima di
/// questo thread, mostra lo stato rimandato.
struct Reading<'a> {
    view: &'a View,
    thread: ThreadId,
}

impl Drop for Reading<'_> {
    fn drop(&mut self) {
        let deferred = {
            let mut readers = lock(&self.view.readers);
            if let Some(i) = readers.threads.iter().position(|t| *t == self.thread) {
                readers.threads.swap_remove(i);
            }
            if readers.threads.contains(&self.thread) {
                None
            } else {
                readers.deferred.take()
            }
        };
        if let Some((generation, state)) = deferred {
            self.view.show(generation, state);
        }
    }
}

impl View {
    fn read<R>(&self, f: impl FnOnce(&Shared) -> R) -> R {
        let thread = thread::current().id();
        lock(&self.readers).threads.push(thread);
        // Cade dopo `shared`: il lock è già libero quando mostra lo stato
        // rimandato.
        let _reading = Reading { view: self, thread };
        let shared = self.shared.read().unwrap_or_else(PoisonError::into_inner);
        f(&shared)
    }

    /// Mostra lo stato del comando `generation`, se il worker non ha già
    /// pubblicato quello di un comando uguale o più recente.
    fn show(&self, generation: u64, state: LinkState) {
        let mut shared = write(&self.shared);
        if shared.link_generation < generation {
            shared.link = LinkStats {
                state,
                ..LinkStats::default()
            };
            shared.link_generation = generation;
        }
    }
}

impl Gcs {
    /// Avvia il worker senza collegamento; si collega con `Command::Connect`.
    /// `on_update` viene chiamata dal worker quando lo stato cambia.
    pub fn start(on_update: OnUpdate) -> Gcs {
        Self::spawn(None, on_update)
    }

    /// Avvia il worker su un trasporto già aperto (per i test).
    pub fn start_with(t: Arc<dyn Transport>, on_update: OnUpdate) -> Gcs {
        Self::spawn(Some(t), on_update)
    }

    fn spawn(t: Option<Arc<dyn Transport>>, on_update: OnUpdate) -> Gcs {
        Self::spawn_with(t, on_update, spawn_thread)
    }

    /// Se il thread del worker non parte, lo stato è `Failed` con il motivo,
    /// e ci resta: nessun panico.
    fn spawn_with(t: Option<Arc<dyn Transport>>, on_update: OnUpdate, spawn: Spawn) -> Gcs {
        let shared = Arc::new(RwLock::new(Shared::default()));
        let (commands, command_rx) = crossbeam_channel::unbounded();
        let now = Instant::now();
        let mut worker = Worker::new(shared.clone(), on_update, now);
        worker.spawn = spawn;
        if let Some(t) = t {
            worker.attach(t, now);
        }
        let dead = spawn("gc-link", Box::new(move || worker.run(command_rx)))
            .err()
            .map(|e| thread_error("del collegamento", &e));
        if let Some(e) = &dead {
            write(&shared).link = LinkStats {
                state: LinkState::Failed(e.clone()),
                ..LinkStats::default()
            };
        }
        Self::handle(shared, commands, dead)
    }

    /// La maniglia del worker che legge `commands` e scrive `shared`.
    fn handle(
        shared: Arc<RwLock<Shared>>,
        commands: Sender<Order>,
        dead: Option<LinkError>,
    ) -> Gcs {
        Gcs {
            dead,
            view: Arc::new(View {
                shared,
                readers: Mutex::new(Readers::default()),
            }),
            orders: Arc::new(Mutex::new(Orders {
                sender: commands,
                generation: 0,
            })),
            #[cfg(feature = "test-hooks")]
            clock: Arc::default(),
        }
    }

    /// Gancio dei test: il worker senza il thread, sul trasporto `t` già
    /// aperto (come `start_with`), all'ora `now`. Ogni giro lo fa
    /// `LinkStepper::step` all'ora data, con lo stesso codice del thread; il
    /// trasporto si legge senza aspettare (`Transport::try_recv_frame`, solo
    /// quello in memoria). L'ora di sistema dei giri va avanti con quella data,
    /// dall'ora di sistema di adesso. Con `simulator` il collegamento è al
    /// simulatore, come aperto con `Command::ConnectSimulator`
    /// (`LinkStats::simulator`).
    #[cfg(feature = "test-hooks")]
    pub fn stepped(
        t: Arc<dyn Transport>,
        on_update: OnUpdate,
        simulator: bool,
        now: Instant,
    ) -> (Gcs, LinkStepper) {
        let shared = Arc::new(RwLock::new(Shared::default()));
        let (commands, orders) = crossbeam_channel::unbounded();
        let mut worker = Worker::new(shared.clone(), on_update, now);
        worker.start_feed = |_, _, tx| Ok(Feed::Step(tx));
        worker.stats.simulator = simulator;
        worker.attach(t, now);
        let gcs = Self::handle(shared, commands, None);
        *lock(&gcs.clock) = Some(now);
        let stepper = LinkStepper {
            worker: Some(worker),
            orders,
            clock: gcs.clock.clone(),
            start: (now, SystemTime::now()),
            next_tick: now + PUBLISH_TICK,
        };
        (gcs, stepper)
    }

    /// L'ora con cui un comando entra in coda: adesso, o quella del worker a
    /// passi.
    fn queued_at(&self) -> Instant {
        #[cfg(feature = "test-hooks")]
        if let Some(t) = *lock(&self.clock) {
            return t;
        }
        Instant::now()
    }

    /// Manda il comando al worker. Lo stato di `Connect` e `Disconnect` si vede
    /// subito in `Shared::link`, anche se il worker è ancora dentro i comandi di
    /// prima: quello che pubblica per loro non lo copre. Da dentro una `read`
    /// si vede quando la `read` finisce.
    pub fn send(&self, c: Command) {
        let state = match c {
            Command::Connect(_) | Command::ConnectSimulator { .. } | Command::Disconnect
                if self.dead.is_some() =>
            {
                self.dead.clone().map(LinkState::Failed)
            }
            Command::Connect(_) | Command::ConnectSimulator { .. } => Some(LinkState::Connecting),
            Command::Disconnect => Some(LinkState::Disconnected),
            Command::RequestParams | Command::SetParam { .. } | Command::Calib(_) => None,
            // I comandi del pilota non toccano lo stato del collegamento.
            Command::Manual { .. } => None,
            Command::ManualPause => None,
            #[cfg(feature = "test-hooks")]
            Command::TestKeepAlive(_) => None,
            Command::Vehicle { .. } => None,
            Command::BenchMute(_) => None,
            Command::BenchUnmute => None,
            Command::AcknowledgeKill(_) => None,
            Command::ClearTexts => None,
        };
        let generation = {
            let mut orders = lock(&self.orders);
            if state.is_some() {
                orders.generation += 1;
            }
            // Se il worker non c'è più non resta niente da fare.
            let _ = orders.sender.send((orders.generation, self.queued_at(), c));
            orders.generation
        };
        let Some(state) = state else {
            return;
        };
        {
            let mut readers = lock(&self.view.readers);
            if readers.threads.contains(&thread::current().id()) {
                // Un pulsante premuto mentre l'interfaccia disegna: il lock è
                // già preso da questo thread.
                if readers
                    .deferred
                    .as_ref()
                    .is_none_or(|(g, _)| *g < generation)
                {
                    readers.deferred = Some((generation, state));
                }
                return;
            }
        }
        self.view.show(generation, state);
    }

    pub fn read<R>(&self, f: impl FnOnce(&Shared) -> R) -> R {
        self.view.read(f)
    }

    /// Un lettore dello stato che non tiene il `Gcs` (vedi `Reader`).
    pub fn reader(&self) -> Reader {
        Reader {
            view: self.view.clone(),
        }
    }
}

/// Gancio dei test: il worker fatto girare a passi, con l'ora data
/// (`Gcs::stepped`).
#[cfg(feature = "test-hooks")]
pub struct LinkStepper {
    /// `None` quando il worker è finito: tutte le copie del `Gcs` sono cadute.
    worker: Option<Worker>,
    orders: Receiver<Order>,
    /// L'ora con cui entrano in coda i comandi (`Gcs::queued_at`).
    clock: Arc<Mutex<Option<Instant>>>,
    /// L'ora data alla creazione e l'ora di sistema di allora: l'ora di
    /// sistema dei giri va avanti con l'ora data.
    start: (Instant, SystemTime),
    /// Il prossimo giro periodico: come il `tick` del thread, un passo di
    /// `PUBLISH_TICK` dopo l'ultimo preso, senza recuperare quelli persi.
    next_tick: Instant,
}

#[cfg(feature = "test-hooks")]
impl LinkStepper {
    /// Un giro all'ora `now`, che non torna indietro: gli eventi pronti a
    /// `now`, ognuno con lo stesso gestore del thread e `after_event` dopo, in
    /// quest'ordine: i comandi in coda, quello che il trasporto ha già
    /// ricevuto, l'esito di un'apertura TCP, il giro periodico se è scaduto il
    /// suo passo, le scadenze del pilota. Il thread sceglie a caso fra gli
    /// eventi pronti insieme: quest'ordine è uno dei suoi, con i comandi (gli
    /// arresti compresi) davanti a tutto. `false` quando il worker è finito,
    /// come il thread che esce.
    pub fn step(&mut self, now: Instant) -> bool {
        use crossbeam_channel::TryRecvError;
        let Some(w) = self.worker.as_mut() else {
            return false;
        };
        *lock(&self.clock) = Some(now);
        let wall = self.start.1 + now.saturating_duration_since(self.start.0);
        let clock = || now;
        loop {
            match self.orders.try_recv() {
                Ok(order) => {
                    w.on_order(Ok(order), clock, wall);
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    w.on_order(Err(RecvError), clock, wall);
                    self.worker = None;
                    return false;
                }
            }
            w.after_event(&self.orders, now);
        }
        // Come il thread di ricezione: tutto quello che è arrivato, fino al
        // primo errore, dopo cui non legge più.
        if let Some(link) = w.link.as_mut() {
            if let Some(Feed::Step(tx)) = &link.feed {
                let mut closed = false;
                while !closed {
                    let Some(received) = link.transport.try_recv_frame() else {
                        break;
                    };
                    closed = received.is_err();
                    let _ = tx.send(received.map(|f| (now, f)));
                }
                if closed {
                    link.feed = None;
                }
            }
        }
        while let Some(incoming) = w.link.as_ref().map(|l| l.incoming.clone()) {
            let m = match incoming.try_recv() {
                Ok(m) => Ok(m),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => Err(RecvError),
            };
            let closed = m.is_err();
            w.on_received(m, now, wall);
            w.after_event(&self.orders, now);
            if closed {
                break;
            }
        }
        if let Some(attempt) = w.attempt.clone() {
            let opened = match attempt.try_recv() {
                Ok(opened) => Some(Ok(opened)),
                Err(TryRecvError::Empty) => None,
                Err(TryRecvError::Disconnected) => Some(Err(RecvError)),
            };
            if let Some(opened) = opened {
                w.on_opened(opened, now);
                w.after_event(&self.orders, now);
            }
        }
        if now >= self.next_tick {
            self.next_tick = now + PUBLISH_TICK;
            w.tick_after_arrived(clock, wall);
            w.after_event(&self.orders, now);
        }
        if w.pilot_deadline().is_some_and(|t| t <= now) {
            w.on_pilot_deadline(now, clock);
            w.after_event(&self.orders, now);
        }
        true
    }
}

fn write(shared: &RwLock<Shared>) -> RwLockWriteGuard<'_, Shared> {
    shared.write().unwrap_or_else(PoisonError::into_inner)
}

/// Un messaggio con l'istante in cui il thread di ricezione l'ha letto: la
/// freschezza non si gonfia se il worker è in ritardo.
type Incoming = io::Result<(Instant, Frame)>;

/// L'esito di un tentativo di apertura TCP.
type Opened = Result<Arc<dyn Transport>, LinkError>;

/// Un collegamento aperto. Lasciarlo cadere chiude il trasporto, che sveglia
/// il thread che riceve, e ne aspetta la fine: dopo, il socket è chiuso e la
/// porta di nuovo libera.
///
/// Se il risveglio non parte (un udpin legato all'indirizzo di una rete che non
/// c'è più) il thread non si aspetta: resta da solo, con il trasporto già
/// chiuso, e finisce al prossimo datagramma o errore; quello che legge va nel
/// canale di questo collegamento, che nessuno legge più. Il socket, e la porta,
/// si liberano solo allora.
struct ActiveLink {
    transport: Arc<dyn Transport>,
    incoming: Receiver<Incoming>,
    feed: Option<Feed>,
    opened_at: Instant,
}

impl Drop for ActiveLink {
    fn drop(&mut self) {
        // Senza risveglio il thread non si aspetta: la sua `JoinHandle` cade
        // con il collegamento e lo lascia andare.
        if self.transport.close() {
            if let Some(Feed::Thread(reader)) = self.feed.take() {
                let _ = reader.join();
            }
        }
    }
}

/// Che cosa è la scheda scelta da un heartbeat (vedi `Worker::choose_board`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Chosen {
    /// Niente di nuovo: la prima scheda dall'ultimo `Connect`, o nessuna
    /// scelta con questo messaggio.
    Same,
    /// La stessa scheda, tornata dopo Lost.
    Returned,
    /// Un'altra scheda, o una di cui non si può dire che sia la stessa.
    Other,
}

struct Worker {
    shared: Arc<RwLock<Shared>>,
    on_update: OnUpdate,
    /// Il numero dell'ultimo `Connect` o `Disconnect` eseguito (vedi
    /// `Shared::link_generation`).
    generation: u64,
    /// Il collegamento chiesto dall'utente; `None` dopo `Disconnect` e con
    /// `start_with`.
    endpoint: Option<Endpoint>,
    /// Con `ConnectSimulator`: l'indirizzo del veicolo finto, il solo che si ascolta.
    sim_fake: Option<std::net::SocketAddr>,
    link: Option<ActiveLink>,
    /// TCP: l'esito del tentativo di apertura in corso. Lasciarlo cadere
    /// abbandona il tentativo: il suo esito si scarta, e il trasporto, se si è
    /// aperto, si chiude.
    attempt: Option<Receiver<Opened>>,
    /// TCP: quando riprovare ad aprire il collegamento.
    retry_at: Option<Instant>,
    stats: LinkStats,
    vehicle: Vehicle,
    /// Il veicolo è cambiato dall'ultima pubblicazione.
    vehicle_dirty: bool,
    params: ParamStore,
    /// I parametri sono cambiati dall'ultima pubblicazione.
    params_dirty: bool,
    write_log: VecDeque<(String, Result<WriteOutcome, WriteError>)>,
    /// Le voci entrate in `write_log` dall'avvio.
    write_count: u64,
    /// `write_log` è cambiato dall'ultima pubblicazione.
    write_log_dirty: bool,
    /// Vedi `Shared::reboot_due`.
    reboot_due: BTreeSet<String>,
    /// `reboot_due` è cambiato dall'ultima pubblicazione.
    reboot_due_dirty: bool,
    /// Il valore voluto dall'ultima scrittura partita di ogni nome, dall'ultimo
    /// svuotamento di `reboot_due`: una rilettura tardiva con questo valore
    /// dice che la scheda lo ha.
    written: BTreeMap<String, f32>,
    calib: CalState,
    /// `calib` è cambiato dall'ultima pubblicazione.
    calib_dirty: bool,
    /// Accelerometri, livello e giroscopi: la macchina e il monitor della
    /// posa. `calib.accel` ne è la vista pubblicata.
    accel: AccelLink,
    /// La bussola. `calib.mag` ne è la vista pubblicata.
    mag: MagCal,
    /// La prova motori e la calibrazione degli ESC. `calib.motors` ne è la
    /// vista pubblicata.
    motors: MotorCal,
    /// Dopo l'ultimo comando di riavvio il collegamento è passato da `Lost`:
    /// il prossimo ingresso in `Connected` è il ritorno della scheda.
    lost_since_reboot: bool,
    /// La scheda è tornata dopo l'ultimo comando di riavvio (rientro in
    /// `Connected` dopo `Lost`, o riavvio riconosciuto dall'orologio della
    /// scheda), ma AUTOPILOT_VERSION non ha ancora confermato che è la stessa:
    /// `RebootTrack::back` aspetta `on_version`.
    reboot_returned: bool,
    last_heartbeat: Option<Instant>,
    /// L'orologio della scheda seguita. Resta attraverso Lost e le riaperture
    /// del TCP: il riavvio vero del Pi tace più di `LOST_AFTER` (e chiude il
    /// TCP), e al ritorno solo il `time_boot_ms` tornato indietro rispetto a
    /// prima del silenzio lo rivela. Si azzera solo con un'altra scheda
    /// (`board_changed`) e con un collegamento nuovo (`reset`).
    boot_clock: BootClock,
    /// La scheda è tornata dopo un silenzio (un suo messaggio dopo più di
    /// `RESUME_GAP`: ripresa corta, Lost, riapertura del TCP, apertura), o il
    /// collegamento è passato a Lost, e AUTOPILOT_VERSION non ha ancora detto
    /// se è la stessa: un riavvio rivelato dal suo orologio intanto si tiene
    /// (`held_reboot`), perché un orologio indietro non dice chi è.
    identity_pending: bool,
    /// Il riavvio rivelato dall'orologio mentre l'identità era da confermare
    /// (`identity_pending`) e l'UID noto all'ultimo heartbeat prima
    /// (`uid_proven`), con il primo segno del nuovo avvio. Diventa un
    /// riavvio (`on_reboot`) se la versione dice che è la stessa scheda, e
    /// cade se è un'altra (`board_changed`): un'altra scheda con lo stesso
    /// SYSID e l'orologio più indietro non si scambia mai per un riavvio. Se
    /// la versione non risponde (`version_unanswered`) la scheda si conta
    /// come un'altra (`count_as_another`). Si pubblica come
    /// `LinkStats::reboot_unconfirmed`.
    held_reboot: Option<Instant>,
    /// La scheda è tornata dopo un silenzio (più di `RESUME_GAP` senza suoi
    /// messaggi: ripresa corta, Lost, riapertura del TCP) con l'orologio di
    /// prima non vuoto, e nessun suo `time_boot_ms` l'ha ancora confrontato:
    /// la scadenza dell'attesa (`CLOCK_CHECK_WAIT` dal ritorno). Finché c'è
    /// l'identità non è confermata (`identity_confirmed`): la versione può
    /// arrivare prima dei due valori tornati indietro, e confermerebbe la
    /// scheda con il riavvio ancora da vedere. La toglie il primo valore
    /// confrontato (`ClockReading::Same`), un riavvio confermato, la
    /// scadenza, un'altra scheda e `reset`.
    clock_check: Option<Instant>,
    /// AUTOPILOT_VERSION ha detto che è la stessa scheda mentre l'orologio
    /// era da verificare (`clock_check`): quello che segue la conferma
    /// (`settle_same_board`) aspetta l'orologio.
    version_waits_clock: bool,
    /// La sorveglianza dei flussi chiesti (vedi `stream_watch`).
    watch: StreamWatch,
    last_target_message: Option<Instant>,
    last_sequence: Option<u8>,
    /// Un elemento per messaggio del bersaglio: quanti ne mancano prima di lui.
    sequence_gaps: VecDeque<(Instant, u32)>,
    received: VecDeque<(Instant, &'static str)>,
    next_heartbeat: Instant,
    sequence: u8,
    /// Fine dell'attesa dell'ACK dei comandi di intervallo; allo scadere, senza
    /// ACK, si usa la richiesta vecchia, se la scheda non ha mai accettato gli
    /// intervalli (`intervals_proven`).
    ack_deadline: Option<Instant>,
    /// La scheda seguita ha accettato i comandi di intervallo in questo
    /// collegamento: un ACK perso dopo (un nuovo tentativo su un collegamento
    /// marginale, anche in volo) non porta alla richiesta vecchia, che in
    /// master fissa ogni gruppo a 4 Hz e scavalca gli intervalli (ATTITUDE da
    /// 20 a 4 Hz, SERVO_OUTPUT_RAW della prova motori da 10 a 4 Hz), e li
    /// lascerebbe così. Il ripiego resta per una scheda che non li ha mai
    /// accettati (firmware vecchio). Si spegne con `forget_board` (un
    /// collegamento nuovo o riaperto), `board_changed` e `on_reboot`.
    intervals_proven: bool,
    /// La prossima richiesta di AUTOPILOT_VERSION se non arriva, con quante
    /// ne sono già partite da quando si è cominciato a chiederla.
    version_retry: Option<(Instant, usize)>,
    /// I parametri delle scritture chiuse a una ripresa, da rileggere quando
    /// AUTOPILOT_VERSION conferma la stessa scheda (vedi
    /// `ParamStore::close_writes`). Un nome esce solo quando arriva un suo
    /// PARAM_VALUE; uno scaricamento da capo li rende inutili.
    rereads: Vec<String>,
    /// La prossima rilettura di `rereads`, se il valore non arriva, con
    /// quante ne sono già partite: come per le scritture, ogni `WRITE_WAIT`
    /// al più `MAX_SENDS` volte; poi si riscarica tutto l'elenco.
    reread_at: Option<(Instant, u8)>,
    /// Passato a Lost: il primo heartbeat di un autopilota sceglie di nuovo la
    /// scheda da seguire, che può essere un'altra.
    reacquire: bool,
    /// L'ultima identità nota della scheda dall'ultimo `Connect`, con l'UID se
    /// è arrivato (`Unknown` se non è mai arrivato): il confronto per
    /// `LinkStats::board_changes`.
    known_board: Option<BoardIdentity>,
    /// All'ultimo heartbeat della scheda seguita l'UID era noto (o la scheda
    /// aveva detto di non averne uno). Dopo un silenzio, che la scheda che
    /// torna sia la stessa si giudica da questo, non da quello che si sa
    /// quando torna: una risposta della versione arrivata nel silenzio può
    /// essere già della scheda nuova. Lo azzera `reset`; `forget_board` lo
    /// tiene, come `known_board`.
    uid_proven: bool,
    /// L'arrivo del primo messaggio della scheda dopo l'ultimo silenzio di più
    /// di 2 s, sull'orologio monotono: i testi da lì in poi sono della scheda
    /// tornata, e restano quando il veicolo si azzera per un'altra scheda;
    /// dopo Lost, con la stessa scheda, restano anche quelli di prima, e qui
    /// finisce il silenzio segnato (`LinkGap`). Dopo un riavvio restano solo
    /// quelli dal primo segno del nuovo avvio (`on_reboot`).
    back_at: Option<Instant>,
    /// Riaperto il TCP: l'ultimo heartbeat della scheda di prima, finché il
    /// primo heartbeat dopo non dice se è tornata la stessa (la storia dei
    /// testi resta, con il silenzio segnato) o un'altra (si toglie).
    held: Option<(Instant, SystemTime)>,
    /// L'ora di sistema di `last_heartbeat` e di `back_at`, prese all'arrivo:
    /// le ore da mostrare di un silenzio, mai ricavate a ritroso.
    last_heartbeat_wall: Option<SystemTime>,
    back_wall: Option<SystemTime>,
    dirty: bool,
    last_update: Option<Instant>,
    /// Gli invii di MANUAL_CONTROL.
    manual: ManualLog,
    /// I comandi al veicolo con i loro esiti.
    commands: VehicleCommands,
    /// `commands` è cambiato dall'ultima pubblicazione.
    commands_dirty: bool,
    /// Il silenzio della prova al banco in corso.
    silence: Option<Silence>,
    /// Come è finito l'ultimo silenzio.
    silence_end: Option<SilenceEnd>,
    /// L'arresto abbandonato al cambio di scheda (`Shared::kill_unconfirmed`).
    kill_unconfirmed: Option<KillUnconfirmed>,
    /// MANUAL_CONTROL caduti e contati dall'ultima pubblicazione: si
    /// pubblicano una volta sola, a coda dei comandi vuota.
    manual_unpublished: bool,
    /// Avvia i thread di ricezione e di apertura TCP.
    spawn: Spawn,
    /// Fa partire chi riempie la coda di un collegamento aperto.
    start_feed: StartFeed,
}

impl Worker {
    fn new(shared: Arc<RwLock<Shared>>, on_update: OnUpdate, now: Instant) -> Worker {
        Worker {
            shared,
            on_update,
            generation: 0,
            endpoint: None,
            sim_fake: None,
            link: None,
            attempt: None,
            retry_at: None,
            stats: LinkStats::default(),
            vehicle: Vehicle::default(),
            vehicle_dirty: false,
            params: ParamStore::new(),
            params_dirty: false,
            write_log: VecDeque::new(),
            write_count: 0,
            write_log_dirty: false,
            reboot_due: BTreeSet::new(),
            reboot_due_dirty: false,
            written: BTreeMap::new(),
            calib: CalState::default(),
            calib_dirty: false,
            accel: AccelLink::default(),
            mag: MagCal::default(),
            motors: MotorCal::default(),
            lost_since_reboot: false,
            reboot_returned: false,
            last_heartbeat: None,
            boot_clock: BootClock::default(),
            identity_pending: false,
            held_reboot: None,
            clock_check: None,
            version_waits_clock: false,
            watch: StreamWatch::default(),
            last_target_message: None,
            last_sequence: None,
            sequence_gaps: VecDeque::new(),
            received: VecDeque::new(),
            next_heartbeat: now,
            sequence: 0,
            ack_deadline: None,
            intervals_proven: false,
            version_retry: None,
            rereads: Vec::new(),
            reread_at: None,
            reacquire: false,
            known_board: None,
            uid_proven: false,
            back_at: None,
            held: None,
            last_heartbeat_wall: None,
            back_wall: None,
            dirty: false,
            last_update: None,
            manual: ManualLog::default(),
            commands: VehicleCommands::default(),
            commands_dirty: false,
            silence: None,
            silence_end: None,
            kill_unconfirmed: None,
            manual_unpublished: false,
            spawn: spawn_thread,
            start_feed: spawn_reader,
        }
    }

    fn run(mut self, orders: Receiver<Order>) {
        let tick = crossbeam_channel::tick(PUBLISH_TICK);
        loop {
            let incoming = self
                .link
                .as_ref()
                .map_or_else(crossbeam_channel::never, |l| l.incoming.clone());
            let attempt = self
                .attempt
                .clone()
                .unwrap_or_else(crossbeam_channel::never);
            // Tentativi dei comandi e fine dei silenzi all'istante giusto, non
            // al passo di `PUBLISH_TICK`.
            let pilot = self
                .pilot_deadline()
                .map_or_else(crossbeam_channel::never, crossbeam_channel::at);
            // Ogni gestore ha l'ora di quando comincia, e l'ora di sistema del
            // giro accanto; un gestore che segna un invio riprende l'ora dopo
            // l'invio (`Instant::now`).
            select! {
                recv(orders) -> order => {
                    if !self.on_order(order, Instant::now, SystemTime::now()) {
                        return;
                    }
                },
                recv(incoming) -> m => self.on_received(m, Instant::now(), SystemTime::now()),
                recv(attempt) -> opened => self.on_opened(opened, Instant::now()),
                recv(tick) -> _ => self.tick_after_arrived(Instant::now, SystemTime::now()),
                recv(pilot) -> _ => self.on_pilot_deadline(Instant::now(), Instant::now),
            }
            self.after_event(&orders, Instant::now());
        }
    }

    /// Un comando dal canale; `false` se il canale è chiuso e il worker
    /// finisce.
    fn on_order(
        &mut self,
        order: Result<Order, RecvError>,
        clock: impl Fn() -> Instant,
        wall: SystemTime,
    ) -> bool {
        match order {
            Ok((generation, queued, c)) => {
                self.on_command(generation, queued, c, clock, wall);
                true
            }
            // Gcs è stato lasciato cadere: si chiude tutto, dopo lo STOP dei
            // motori se una prova può essere in corso.
            Err(RecvError) => {
                self.on_shutdown();
                false
            }
        }
    }

    /// Un elemento della coda del collegamento, o la sua chiusura.
    fn on_received(&mut self, m: Result<Incoming, RecvError>, now: Instant, wall: SystemTime) {
        match m {
            Ok(m) => self.on_incoming(m, now, wall),
            Err(RecvError) => self.on_closed(&io::ErrorKind::UnexpectedEof.into(), now),
        }
    }

    /// Dopo ogni evento del giro. Una coda di MANUAL_CONTROL scartati si
    /// smaltisce senza una pubblicazione per ciascuno, che ritarderebbe quelli
    /// dietro.
    fn after_event(&mut self, orders: &Receiver<Order>, now: Instant) {
        if self.manual_unpublished && orders.is_empty() {
            self.publish(now);
        }
        self.notify(now);
    }

    /// Il comando `c` all'ora `clock()`, con l'ora di sistema `wall`.
    fn on_command(
        &mut self,
        generation: u64,
        queued: Instant,
        c: Command,
        clock: impl Fn() -> Instant,
        wall: SystemTime,
    ) {
        let now = clock();
        self.generation = generation;
        match c {
            Command::Connect(endpoint) => {
                self.reset(LinkState::Connecting, now);
                self.endpoint = Some(endpoint);
                self.open(now);
            }
            Command::ConnectSimulator { listen, fake } => {
                self.reset(LinkState::Connecting, now);
                self.stats.simulator = true;
                self.endpoint = Some(Endpoint::Udp { listen });
                self.sim_fake = Some(fake);
                self.open(now);
            }
            Command::Disconnect => self.reset(LinkState::Disconnected, now),
            Command::RequestParams => {
                if self.stats.state == LinkState::Connected {
                    self.start_params(now);
                }
            }
            Command::SetParam { name, value } => self.write_param(&name, value, now),
            Command::Calib(r) => self.on_calib(r, now, wall),
            Command::Manual { mc, stream } => self.on_manual(mc, stream, queued, now, clock),
            Command::ManualPause => self.manual.pause(),
            #[cfg(feature = "test-hooks")]
            Command::TestKeepAlive(d) => crate::calib::motors::set_keepalive_hook(d),
            Command::Vehicle { id, cmd } => self.on_vehicle_command(id, cmd, clock),
            Command::BenchMute(kind) => self.on_bench_mute(kind, now),
            Command::BenchUnmute => self.on_bench_unmute(now),
            Command::AcknowledgeKill(id) => self.on_kill_acknowledged(id, now),
            Command::ClearTexts => {
                self.vehicle.clear_texts();
                self.publish(now);
            }
        }
    }

    /// I controlli di `calib` si fanno qui, con lo stato del worker al momento
    /// del comando: un rifiuto va in `CalState::refusals` e non parte niente.
    fn on_calib(&mut self, r: CalRequest, now: Instant, wall: SystemTime) {
        match r {
            // Una conferma ripetuta con la conferma già valida è un nulla di
            // fatto: durante una prova la scheda è armata dalla prova, e un
            // rifiuto `Armed` azzererebbe la conferma fermando la prova.
            CalRequest::PropsRemoved(true) if self.calib.props_removed => {}
            CalRequest::EscUnpowered(true) if self.calib.esc_unpowered => {}
            CalRequest::PropsRemoved(on) => {
                self.calib.props_removed = self.operator_confirms(on, now);
                // La conferma «ESC spenti» cade con le eliche, ritirate o
                // rifiutate.
                if !self.calib.props_removed {
                    self.calib.esc_unpowered = false;
                }
                // Le eliche ritirate durante una prova: lo STOP subito, senza
                // aspettare il giro.
                if !on && self.motors.busy().is_some() {
                    self.on_motor(MotorRequest::Stop, now, wall);
                }
            }
            CalRequest::EscUnpowered(on) => {
                self.calib.esc_unpowered = self.operator_confirms(on, now);
                // «ESC forse accesi» con le uscite che salgono al massimo, o
                // già al massimo prima di «Collegato»: lo STOP subito.
                if !on && matches!(self.motors.view().phase, motors::MotorPhase::EscMax { .. }) {
                    self.on_motor(MotorRequest::Stop, now, wall);
                }
            }
            CalRequest::Reboot => {
                // Sempre con le eliche tolte: al riavvio la scheda può avviare
                // da sola la calibrazione degli ESC, e il valore letto di
                // ESC_CALIBRATION non è una garanzia. `Connected` ha sempre un
                // bersaglio.
                let target = calib::start_gate(&self.readiness(now))
                    .map_err(|e| match e {
                        CalError::PropsNotConfirmed => CalError::PropsNeededForReboot,
                        e => e,
                    })
                    .and(self.stats.target.ok_or(CalError::NotConnected));
                match target {
                    // Il riavvio si segue solo se il comando è partito
                    // davvero: un comando fermato dal silenzio della prova al
                    // banco, o fallito sul trasporto, è un rifiuto.
                    Ok(target) if self.send(&calib::reboot_command(target)) => {
                        self.calib.reboot = RebootTrack {
                            sent_at: Some(now),
                            back: false,
                        };
                        self.lost_since_reboot = false;
                        self.reboot_returned = false;
                    }
                    Ok(_) => self.calib.refuse(now, CalError::NotSent),
                    Err(e) => self.calib.refuse(now, e),
                }
            }
            CalRequest::Accel(r) => self.on_accel(r, now, wall),
            CalRequest::Mag(r) => self.on_mag(r, now, wall),
            CalRequest::Motor(r) => self.on_motor(r, now, wall),
        }
        self.refresh_accel(now);
        self.refresh_mag();
        self.refresh_motors();
        self.calib_dirty = true;
        // Senza collegamento il giro può non pubblicare (UDP fallito,
        // Disconnected): si pubblica qui.
        self.publish(now);
    }

    /// Una conferma dell'operatore («eliche tolte», «ESC spenti») o il suo
    /// ritiro: fuori da `Connected` la conferma non vale, e nemmeno con la
    /// scheda armata, perché si dà a motori fermi. Il valore da tenere.
    fn operator_confirms(&mut self, on: bool, now: Instant) -> bool {
        let connected = self.stats.state == LinkState::Connected;
        let armed = self.vehicle.armed;
        if on && !connected {
            self.calib.refuse(now, CalError::NotConnected);
        } else if on && armed {
            self.calib.refuse(now, CalError::Armed);
        }
        on && connected && !armed
    }

    /// Le richieste degli accelerometri. Gli avvii passano da `start_gate` e
    /// dalla procedura in corso (`Busy`); la conferma da `action_gate` (le
    /// eliche sono state confermate all'avvio) e dal verdetto sulla posa,
    /// calcolato adesso su dati freschi.
    fn on_accel(&mut self, r: AccelRequest, now: Instant, wall: SystemTime) {
        // La bussola o i motori in corso bloccano gli avvii come una procedura
        // di qui.
        let mag_free = self
            .mag
            .busy()
            .or(self.motors.busy())
            .map_or(Ok(()), |f| Err(CalError::Busy(f)));
        let result = match r {
            AccelRequest::Start => self.accel_send(calib::start_gate, now, |a, target| {
                mag_free?;
                a.cal.start(target, now, wall)
            }),
            AccelRequest::StartLevel => self.accel_send(calib::start_gate, now, |a, target| {
                mag_free?;
                let checked = a.cal.level_checked();
                a.cal.start_level(target, checked, now, wall)
            }),
            AccelRequest::StartGyro => self.accel_send(calib::start_gate, now, |a, target| {
                mag_free?;
                a.cal.start_gyro(target, now, wall)
            }),
            AccelRequest::Confirm(pose) => self.accel_send(calib::action_gate, now, |a, target| {
                a.confirm(target, pose, now)
            }),
            AccelRequest::SetAutoConfirm(on) => {
                self.accel.cal.set_auto_confirm(on);
                Ok(())
            }
            AccelRequest::SetLevelChecked(on) => {
                self.accel.cal.set_level_checked(on);
                Ok(())
            }
            AccelRequest::Clear => self.accel.cal.clear(),
        };
        if let Err(e) = result {
            self.calib.refuse(now, e);
        }
        self.accel.sync();
    }

    /// Un comando degli accelerometri: il controllo `gate` con lo stato di
    /// adesso, il messaggio dalla macchina (`make`, che può rifiutare) e
    /// l'invio. Se l'invio fallisce la macchina torna com'era: non risulta
    /// mandato niente.
    fn accel_send(
        &mut self,
        gate: fn(&Readiness) -> Result<(), CalError>,
        now: Instant,
        make: impl FnOnce(&mut AccelLink, (u8, u8)) -> Result<MavMessage, CalError>,
    ) -> Result<(), CalError> {
        gate(&self.readiness(now))?;
        // `Connected` ha sempre un bersaglio.
        let target = self.stats.target.ok_or(CalError::NotConnected)?;
        let before = self.accel.cal.clone();
        let m = make(&mut self.accel, target)?;
        if self.send(&m) {
            Ok(())
        } else {
            self.accel.cal = before;
            Err(CalError::NotSent)
        }
    }

    /// Le richieste della bussola. L'avvio passa da `start_gate` e dalle
    /// procedure in corso (`Busy`); «Accetta» da `action_gate` (salva sulla
    /// scheda: vuole anche l'identità dimostrata); «Annulla» da nessun
    /// controllo, perché ferma soltanto (vedi `calib::mag`).
    fn on_mag(&mut self, r: MagRequest, now: Instant, wall: SystemTime) {
        self.confirm_mag_board();
        let accel_busy = self.accel.cal.busy().or(self.motors.busy());
        let board = self.stats.board;
        let result = match r {
            MagRequest::Start { mask } => self.mag_send(calib::start_gate, now, |m, target| {
                if let Some(flow) = accel_busy {
                    return Err(CalError::Busy(flow));
                }
                m.start(target, mask, now, wall)
            }),
            // `action_gate` rifiuta anche con la scheda armata: il firmware
            // non lo fa (ArduPilot master, `AP_Compass_Calibration.cpp`,
            // `Compass::handle_mag_cal_command`: DO_ACCEPT_MAG_CAL non guarda
            // `get_soft_armed`, e `Compass::_accept_calibration` chiama
            // `set_and_save_offsets`), ma gli offset della bussola non si
            // scrivono in un veicolo armato.
            MagRequest::Accept => self.mag_send(calib::action_gate, now, |m, target| {
                // `action_gate` vuole l'identità dimostrata: la scheda c'è.
                let board = board.ok_or(CalError::BoardUnconfirmed)?;
                m.accept(target, board, now).map(|msg| vec![msg])
            }),
            MagRequest::Cancel => self.mag_send(|_| Ok(()), now, |m, target| Ok(m.cancel(target))),
            MagRequest::Clear => self.mag.clear(),
        };
        if let Err(e) = result {
            self.calib.refuse(now, e);
        }
    }

    /// Un comando della bussola: il controllo `gate` con lo stato di adesso,
    /// i messaggi dalla macchina (`make`, che può rifiutare) e l'invio, in
    /// ordine. Se un invio fallisce la macchina torna com'era.
    fn mag_send(
        &mut self,
        gate: fn(&Readiness) -> Result<(), CalError>,
        now: Instant,
        make: impl FnOnce(&mut MagCal, (u8, u8)) -> Result<Vec<MavMessage>, CalError>,
    ) -> Result<(), CalError> {
        gate(&self.readiness(now))?;
        let target = self.stats.target.ok_or(CalError::NotConnected)?;
        let before = self.mag.clone();
        let out = make(&mut self.mag, target)?;
        if out.iter().all(|m| self.send(m)) {
            Ok(())
        } else {
            self.mag = before;
            Err(CalError::NotSent)
        }
    }

    /// Le richieste della prova motori e della calibrazione degli ESC (vedi
    /// `calib::motors`). Gli avvii passano da `start_gate` (identità della
    /// scheda, heartbeat fresco, disarmo, eliche tolte, nessuna scrittura
    /// aperta), dalle altre procedure (`Busy`) e dai parametri
    /// (`MotorSetup::from_params`: letti e non in dubbio); EscMax anche dalla
    /// conferma «ESC spenti», che consuma. I seguiti vogliono
    /// solo la loro fase, senza il controllo dell'armato: è la prova che arma
    /// la scheda. Lo STOP non passa da nessun controllo e parte anche nel
    /// silenzio della prova al banco (`send_motor`).
    fn on_motor(&mut self, r: MotorRequest, now: Instant, wall: SystemTime) {
        let result = match r {
            MotorRequest::Hold { .. } | MotorRequest::EscMax | MotorRequest::Ramp { .. } => {
                self.motor_start(&r, now, wall)
            }
            _ => self.motor_follow(&r, now, wall),
        };
        match result {
            // Il segnale di vita arriva a ogni frame: dopo la fine della prova
            // non è un rifiuto da mostrare.
            Err(CalError::NotActive) if r == MotorRequest::KeepAlive => {}
            Err(e) => self.calib.refuse(now, e),
            Ok(()) => {}
        }
        self.refresh_motors();
    }

    /// Un avvio. Se un invio non parte, la macchina torna com'era (con la
    /// frequenza della base da rimettere, se il 511 a 10 Hz era partito); ma
    /// se un comando che fa girare un motore era già partito, parte lo STOP.
    /// EscMax vuole la conferma «ESC spenti»: con gli ESC già accesi e
    /// calibrati i quattro motori girerebbero al massimo. L'avvio la consuma.
    fn motor_start(
        &mut self,
        r: &MotorRequest,
        now: Instant,
        wall: SystemTime,
    ) -> Result<(), CalError> {
        calib::start_gate(&self.readiness(now))?;
        if let Some(flow) = self.accel.cal.busy().or(self.mag.busy()) {
            return Err(CalError::Busy(flow));
        }
        let esc_max = *r == MotorRequest::EscMax;
        if esc_max && !self.calib.esc_unpowered {
            return Err(CalError::EscNotUnpowered);
        }
        // `Connected` ha sempre un bersaglio.
        let target = self.stats.target.ok_or(CalError::NotConnected)?;
        let setup = MotorSetup::from_params(&self.params);
        let before = self.motors.clone();
        let out = self.motors.request(r, &setup, target, now, wall)?;
        if esc_max {
            self.calib.esc_unpowered = false;
            self.calib_dirty = true;
        }
        let mut motor_sent = false;
        let mut rate_sent = false;
        for m in &out {
            if !self.send_motor(m) {
                if motor_sent {
                    let stop =
                        self.motors
                            .request(&MotorRequest::Stop, &setup, target, now, wall)?;
                    for m in &stop {
                        self.send_motor(m);
                    }
                } else {
                    self.motors.undo_start(before, rate_sent);
                }
                return Err(CalError::NotSent);
            }
            let motor = matches!(m, MavMessage::COMMAND_LONG(c)
                if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST);
            motor_sent |= motor;
            rate_sent |= !motor;
        }
        Ok(())
    }

    /// Un seguito o lo STOP. Un invio che non parte si rifà da solo: i
    /// rinnovi ogni secondo, lo STOP ogni 300 ms (`MotorCal::tick`).
    fn motor_follow(
        &mut self,
        r: &MotorRequest,
        now: Instant,
        wall: SystemTime,
    ) -> Result<(), CalError> {
        let Some(target) = self.stats.target else {
            // Senza bersaglio non parte niente: uno STOP con i motori che
            // possono girare lo dice.
            return match r {
                MotorRequest::Stop if self.motors.busy().is_some() => Err(CalError::NotConnected),
                MotorRequest::Stop | MotorRequest::KeepAlive => Ok(()),
                _ => Err(CalError::NotConnected),
            };
        };
        // I seguiti e lo STOP non guardano i parametri.
        let setup = Err(CalError::NotActive);
        let out = self.motors.request(r, &setup, target, now, wall)?;
        for m in &out {
            self.send_motor(m);
        }
        Ok(())
    }

    /// I tempi della prova motori a ogni tick: segnale di vita, rinnovi,
    /// passi della rampa, discesa degli ESC, STOP rimandati. I comandi
    /// partono solo con il collegamento `Connected`; l'identità della scheda
    /// dimostrata adesso, l'heartbeat fresco (`CAL_HEARTBEAT_FRESH`) e le
    /// eliche ancora confermate decidono se un rinnovo può partire (vedi
    /// `MotorCal::tick`).
    fn tick_motors(&mut self, now: Instant) {
        let target = self
            .stats
            .target
            .filter(|_| self.stats.state == LinkState::Connected);
        let proven = self.identity_confirmed();
        let fresh = self
            .last_heartbeat
            .is_some_and(|t| now.saturating_duration_since(t) <= calib::CAL_HEARTBEAT_FRESH)
            && self.calib.props_removed;
        for m in self.motors.tick(target, proven, fresh, now) {
            self.send_motor(&m);
        }
        self.refresh_motors();
    }

    /// I messaggi della scheda seguita per i motori: heartbeat (armata o
    /// no), ACK di `MAV_CMD_DO_MOTOR_TEST` e uscite di SERVO_OUTPUT_RAW
    /// (solo `port` 0, già filtrate in `Vehicle::servo`).
    fn on_motor_message(&mut self, m: &MavMessage, now: Instant) {
        match m {
            MavMessage::HEARTBEAT(_) => self.motors.on_heartbeat(self.vehicle.armed, now),
            MavMessage::COMMAND_ACK(a)
                if addressed_to_gcs(a) && a.command == MavCmd::MAV_CMD_DO_MOTOR_TEST =>
            {
                self.motors.on_ack(a, now);
            }
            MavMessage::SERVO_OUTPUT_RAW(s) if s.port == 0 => {
                if let Some(raw) = self.vehicle.servo {
                    self.motors.on_servo(raw, now);
                }
            }
            _ => return,
        }
        self.refresh_motors();
    }

    /// Copia in `calib.motors` la vista dei motori, se è cambiata.
    fn refresh_motors(&mut self) {
        let view = self.motors.view();
        if view != self.calib.motors {
            self.calib.motors = view;
            self.calib_dirty = true;
        }
    }

    /// Lo STOP dei motori prima di chiudere (Collega, Scollega, collegamento
    /// fallito, chiusura dell'applicazione, panico del worker), se una prova
    /// può essere in corso, al bersaglio dell'avvio: `STOP_BURST` di fila,
    /// perché dopo non ce ne saranno altri e su UDP uno solo può perdersi.
    fn stop_motors_now(&mut self) {
        if let Some(m) = self.stats.target.and_then(|t| self.motors.stop_now(t)) {
            for _ in 0..motors::STOP_BURST {
                self.send_motor(&m);
            }
        }
    }

    /// L'applicazione si chiude: lo STOP dei motori e, con una sessione
    /// della bussola viva o un rapporto che aspetta, il CANCEL dovuto alla
    /// scheda (come `reset`): senza, il calibratore resterebbe in corsa
    /// senza fine, o con il rapporto e le frequenze della procedura, fino al
    /// riavvio. Un tentativo solo, senza attese: dopo non parte più niente.
    fn on_shutdown(&mut self) {
        self.stop_motors_now();
        if let (Some(target), Some(_)) = (self.stats.target, self.mag.busy()) {
            for m in self.mag.cancel(target) {
                self.send(&m);
            }
        }
    }

    /// La scheda seguita è armata: un rapporto della bussola che aspettava
    /// la decisione si scarta, con il CANCEL alla scheda (`MagCal::on_armed`)
    /// e la fine `MagOutcome::Armed`, che la pagina Bussola e l'avviso del
    /// guscio dicono in parole. L'armamento non si tocca.
    fn discard_mag_report_if_armed(&mut self, now: Instant) {
        if !self.vehicle.armed {
            return;
        }
        let Some(target) = self.stats.target else {
            return;
        };
        for m in self.mag.on_armed(target) {
            self.send(&m);
        }
        self.after_mag(now);
    }

    /// Le attese della bussola a ogni tick: i messaggi di fine (CANCEL e
    /// frequenze che tornano quelle della scheda) partono.
    fn tick_mag(&mut self, now: Instant) {
        self.confirm_mag_board();
        let connected = self.stats.state == LinkState::Connected;
        for m in self.mag.tick(now, connected) {
            self.send(&m);
        }
        self.after_mag(now);
    }

    /// Con l'identità della scheda dimostrata, il segno di un «Accetta» di un
    /// collegamento di prima (`MagView::earlier_accept`) torna suo, se è la
    /// stessa scheda, o si toglie.
    fn confirm_mag_board(&mut self) {
        if !self.identity_confirmed() {
            return;
        }
        if let Some(board) = self.stats.board {
            self.mag.on_board_confirmed(board);
        }
    }

    /// Dopo ogni cambio della bussola: se la macchina lo chiede, si
    /// rileggono i parametri che l'«Accetta» o lo START possono aver scritto
    /// (`mag::SAVED_PARAMS`, `mag::LEARN_PARAM`, solo quelli nell'elenco della
    /// scheda), con le riletture per nome di `rereads`: subito con l'identità
    /// della scheda dimostrata, altrimenti alla conferma (`retry_rereads`).
    /// Poi la vista si pubblica.
    fn after_mag(&mut self, now: Instant) {
        let names = self.mag.take_reread();
        if !names.is_empty() {
            for name in names {
                if self.params.get(name).is_some() && !self.rereads.iter().any(|n| n == name) {
                    self.rereads.push(name.to_string());
                }
            }
            if !self.rereads.is_empty() {
                if self.identity_confirmed() {
                    self.send_rereads(now, 1);
                } else if self.reread_at.is_none() {
                    self.reread_at = Some((now, 0));
                }
            }
        }
        self.refresh_mag();
    }

    /// Copia in `calib.mag` la vista della bussola, se è cambiata.
    fn refresh_mag(&mut self) {
        let view = self.mag.view();
        if view != self.calib.mag {
            self.calib.mag = view;
            self.calib_dirty = true;
        }
    }

    /// I messaggi della scheda per la bussola, arrivati a `now` (`wall`
    /// sull'ora di sistema): avanzamenti, rapporti tipizzati (veicolo finto,
    /// scheda del test in memoria), gli ACK di START, ACCEPT e CANCEL e i
    /// valori dei parametri che l'«Accetta» può aver scritto.
    fn on_mag_message(&mut self, m: &MavMessage, now: Instant, wall: SystemTime) {
        match m {
            MavMessage::MAG_CAL_PROGRESS(p) => self.mag.on_progress(p, now, wall),
            MavMessage::PARAM_VALUE(v) => match v.param_id.to_str() {
                Ok(name) => self.mag.on_param_value(name, v.param_value),
                Err(_) => return,
            },
            MavMessage::MAG_CAL_REPORT(r) => self.mag.on_report(MagReport::from(r)),
            MavMessage::COMMAND_ACK(a)
                if addressed_to_gcs(a)
                    && matches!(
                        a.command,
                        MavCmd::MAV_CMD_DO_START_MAG_CAL
                            | MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL
                            | MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL
                    ) =>
            {
                // Il messaggio viene dalla scheda seguita: il bersaglio c'è.
                let Some(target) = self.stats.target else {
                    return;
                };
                for out in self.mag.on_ack(a, target, now) {
                    self.send(&out);
                }
            }
            _ => return,
        }
        self.after_mag(now);
    }

    /// Un MAG_CAL_REPORT grezzo (UDP, TCP): conta come ogni messaggio della
    /// scheda seguita, e va alla bussola letto con
    /// `mag::decode_mag_cal_report`. Un payload che non si sa leggere (un
    /// `cal_status` ignoto) si scarta.
    fn on_raw_report(&mut self, h: &MavHeader, payload: &[u8], now: Instant, wall: SystemTime) {
        let name = MavMessage::MAG_CAL_REPORT(Default::default()).message_name();
        if self.arrival(h, None, name, now, wall).is_none() {
            return;
        }
        if let Some(r) = mag::decode_mag_cal_report(payload) {
            self.mag.on_report(r);
            self.after_mag(now);
        }
    }

    /// A ogni tick: le attese della macchina, poi la conferma automatica
    /// quando la posa è verificata adesso, con gli stessi controlli del
    /// pulsante. Un suo rifiuto si registra una volta per richiesta.
    fn tick_accel(&mut self, now: Instant) {
        let connected = self.stats.state == LinkState::Connected;
        self.accel.cal.tick(now, connected);
        if let Some(pose) = self.accel.auto_confirm_due(now) {
            let result = self.accel_send(calib::action_gate, now, |a, target| {
                a.confirm(target, pose, now)
            });
            if let Err(e) = result {
                if self.accel.auto_refused(&e) {
                    self.calib.refuse(now, e);
                    self.calib_dirty = true;
                }
            }
        }
        self.accel.sync();
        self.refresh_accel(now);
    }

    /// Copia in `calib.accel` la vista degli accelerometri, se è cambiata.
    fn refresh_accel(&mut self, now: Instant) {
        let view = self.accel.view(now);
        if view != self.calib.accel {
            self.calib.accel = view;
            self.calib_dirty = true;
        }
    }

    /// Lo stato per i controlli di `calib`, con l'età dell'heartbeat misurata
    /// adesso e non quella dell'ultima pubblicazione.
    fn readiness(&self, now: Instant) -> Readiness {
        Readiness {
            connected: self.stats.state == LinkState::Connected,
            identity_confirmed: self.identity_confirmed(),
            heartbeat_age: self.last_heartbeat.map(|t| now.duration_since(t)),
            armed: self.vehicle.armed,
            props_removed: self.calib.props_removed,
            writes_open: self.params.pending().next().is_some(),
            pilot_stream: crate::calib::Interlock::of(&self.calib, self.manual.stats())
                .pilot_stream,
        }
    }

    /// Le conferme delle eliche e degli ESC spenti non valgono più: il collegamento è uscito da
    /// `Connected` o non c'è più, oppure la scheda si è riavviata
    /// (`on_reboot`, anche con il collegamento rimasto `Connected`).
    fn drop_props(&mut self) {
        self.calib.props_removed = false;
        self.calib.esc_unpowered = false;
        self.calib_dirty = true;
    }

    /// Il collegamento è passato a `Lost`: oltre alle eliche, dopo un comando
    /// di riavvio il prossimo `Connected` è il ritorno della scheda.
    fn on_lost(&mut self, now: Instant) {
        self.drop_props();
        // Niente più rinnovi dei motori: la prova si chiude al suo timeout, e
        // finché la scheda non torna non si sa se i motori girano.
        self.motors.on_link_lost(now);
        self.refresh_motors();
        // Un orologio indietro non dice chi è: durante il silenzio un
        // riavvio si tiene finché la versione non risponde (`held_reboot`).
        self.identity_pending = true;
        // I campioni di prima del buco non dicono niente della posa di dopo.
        self.accel.on_link_lost();
        // Al ritorno i flussi si chiedono da capo, e il ritorno passa già da
        // `note_return`: l'episodio della sorveglianza non serve più.
        self.watch.end_episode();
        if self.calib.reboot.sent_at.is_some() {
            self.lost_since_reboot = true;
        }
    }

    /// La scheda è tornata dopo il comando di riavvio: `RebootTrack::back` si
    /// segna quando AUTOPILOT_VERSION conferma che è la stessa (`on_version`),
    /// perché «la scheda è tornata dopo il riavvio» non si dica di una scheda
    /// ancora da riconoscere.
    fn reboot_returned(&mut self) {
        self.reboot_returned = true;
    }

    /// Il controllo dell'armato si fa qui, con lo stato dell'ultimo heartbeat:
    /// se è più vecchio di 1,5 s la scrittura è rifiutata (`NoFreshHeartbeat`).
    /// Un drone che l'ultimo heartbeat dà per armato non riceve un `PARAM_SET`
    /// nuovo né un reinvio; un'armata avvenuta nell'ultima finestra di 1,5 s
    /// senza un heartbeat nuovo non si può vedere.
    ///
    /// Qui si controlla anche l'identità: finché AUTOPILOT_VERSION non dice
    /// chi è la scheda (`BoardUid::Unknown`) la scrittura è rifiutata
    /// (`BoardUnconfirmed`), perché una modifica fatta per la scheda di prima
    /// non finisca su un'altra con lo stesso SYSID. Una scheda che risponde
    /// senza UID (`NotReported`) si scrive: la sua identità è il SYSID. La
    /// prima risposta di una scheda vale per le scritture solo dal suo
    /// heartbeat dopo (`uid_proven`): una risposta arrivata nel silenzio può
    /// essere già di un'altra.
    ///
    /// Durante una calibrazione degli accelerometri, del livello, dei
    /// giroscopi o della bussola nessuna scrittura parte
    /// (`CalibrationRunning`): niente deve cambiare `INS_*`, `AHRS_*` o
    /// `COMPASS_*` (priorità, uso, rotazioni, soglie, offset) sotto di lei.
    /// Con un rapporto della bussola che aspetta la decisione il rifiuto è
    /// `CompassReportWaiting`: l'«Accetta» scrive `COMPASS_*`.
    /// Letture e scaricamenti
    /// restano permessi. Una scrittura già aperta impedisce l'avvio di una
    /// calibrazione (`CalError::WriteOpen`); se la sessione nasce lo stesso
    /// (ripresa da una richiesta della scheda), la scrittura aperta si
    /// congela: nessun reinvio, 1 s per la rilettura, poi chiude con
    /// `WriteOutcome::CalibrationInterrupted` (vedi `poll_params`).
    fn write_param(&mut self, name: &str, value: f32, now: Instant) {
        let confirmed = self.identity_confirmed();
        let result = if self.stats.state != LinkState::Connected {
            // Senza collegamento vivo i valori non sono garantiti.
            Err(WriteError::NotConnected)
        } else if !confirmed {
            Err(WriteError::BoardUnconfirmed)
        } else if self.mag.busy() == Some(Flow::MagReport) {
            // Nessuna calibrazione in corso: un rapporto aspetta la scelta,
            // e l'«Accetta» scrive `COMPASS_*`.
            Err(WriteError::CompassReportWaiting)
        } else if self.accel.cal.busy().is_some()
            || self.mag.busy().is_some()
            || self.motors.busy().is_some()
        {
            Err(WriteError::CalibrationRunning)
        } else {
            self.params
                .begin_write(name, value, self.vehicle.armed, now)
        };
        match result {
            Ok(m) => {
                self.written.insert(name.to_string(), value);
                self.send(&m);
                self.params_dirty = true;
            }
            Err(e) => {
                self.log_write(name, Err(e));
                // Senza collegamento il giro può non pubblicare (UDP fallito,
                // Disconnected): si pubblica qui.
                self.publish(now);
            }
        }
    }

    fn log_write(&mut self, name: &str, r: Result<WriteOutcome, WriteError>) {
        self.record_write(name, r, false);
    }

    /// `log_write`, con `doubted` se il valore dell'esito può essere la copia
    /// di una risposta di prima (`params::Closed::doubted`).
    fn record_write(&mut self, name: &str, r: Result<WriteOutcome, WriteError>, doubted: bool) {
        if self.write_log.len() >= WRITE_LOG_CAP {
            self.write_log.pop_front();
        }
        // Un nome che i metadati non conoscono non si sa se chiede il riavvio.
        if !doubted && self.board_has_written(name, &r) && MetaDb::embedded().needs_reboot(name) {
            self.reboot_due_dirty |= self.reboot_due.insert(name.to_string());
        }
        self.write_log.push_back((name.to_string(), r));
        self.write_count += 1;
        self.write_log_dirty = true;
    }

    /// Si sa che la scheda ha il valore nuovo della scrittura di `name` chiusa
    /// con `r`: confermata, o riletta in ritardo con il valore voluto.
    fn board_has_written(&self, name: &str, r: &Result<WriteOutcome, WriteError>) -> bool {
        match r {
            Ok(WriteOutcome::Confirmed(_)) => true,
            Ok(WriteOutcome::LateReadback(got)) => {
                match (self.written.get(name), self.params.get(name)) {
                    (Some(&wanted), Some(p)) => same_value(wanted, *got, p.kind),
                    _ => false,
                }
            }
            _ => false,
        }
    }

    /// Chiude le scritture aperte senza rilettura (`ParamStore::close_writes`),
    /// alla ripresa o al riavvio tenuto. Alla ripresa i nomi si rileggono per
    /// nome quando la stessa scheda è confermata (`on_version`); al riavvio
    /// tenuto la versione fa riscaricare tutto l'elenco (`start_params`
    /// svuota `rereads`) o cambia scheda (`board_changed`). Un nome entra in
    /// `rereads` una volta sola.
    fn close_open_writes(&mut self) {
        for name in self.params.close_writes() {
            if !self.rereads.contains(&name) {
                self.rereads.push(name);
            }
        }
        self.params_dirty = true;
        self.collect_write_outcomes();
    }

    /// La scheda è ripartita, è un'altra o non si sa più quale sia: i
    /// parametri scritti non aspettano più il riavvio, e una rilettura
    /// tardiva dopo dice il valore in uso, non uno da riavviare. Prima si
    /// portano nel registro le scritture già chiuse, che sono di prima.
    fn clear_reboot_due(&mut self) {
        self.collect_write_outcomes();
        self.written.clear();
        if !self.reboot_due.is_empty() {
            self.reboot_due.clear();
            self.reboot_due_dirty = true;
        }
    }

    /// Porta in `write_log` le scritture chiuse, con il segno del dubbio che
    /// `ParamStore` mette sull'esito (`params::Closed::doubted`).
    fn collect_write_outcomes(&mut self) {
        for c in self.params.take_outcomes() {
            self.record_write(&c.name, Ok(c.outcome), c.doubted);
            self.params_dirty = true;
        }
    }

    /// Apre `self.endpoint`. UDP subito: è solo un bind. TCP in un thread a
    /// parte, perché `connect` verso un indirizzo muto resta fermo fino a 2 s:
    /// intanto il worker esegue i comandi, e un comando nuovo abbandona il
    /// tentativo (vedi `attempt`).
    fn open(&mut self, now: Instant) {
        self.retry_at = None;
        let Some(endpoint) = self.endpoint else {
            return;
        };
        match endpoint {
            Endpoint::Udp { listen } => match self.sim_fake.map_or_else(
                || transport::open(&endpoint),
                |fake| transport::open_simulator(listen, fake),
            ) {
                Ok(t) => self.attach(t, now),
                Err(e) => {
                    self.stats.state = LinkState::Failed(e);
                    self.publish(now);
                }
            },
            Endpoint::Tcp { .. } => {
                let (tx, attempt) = crossbeam_channel::bounded(1);
                let spawned = (self.spawn)(
                    "gc-connect",
                    Box::new(move || {
                        // Se il tentativo è stato abbandonato l'invio fallisce
                        // e l'esito cade qui.
                        let _ = tx.send(transport::open(&endpoint));
                    }),
                );
                match spawned {
                    Ok(_) => self.attempt = Some(attempt),
                    // Come un tentativo fallito: si riprova tra 2 s.
                    Err(e) => self.retry_later(thread_error("di apertura", &e), now),
                }
            }
        }
    }

    /// L'esito del tentativo di apertura TCP in corso.
    fn on_opened(&mut self, opened: Result<Opened, RecvError>, now: Instant) {
        self.attempt = None;
        match opened {
            Ok(Ok(t)) => self.attach(t, now),
            Ok(Err(e)) => self.retry_later(e, now),
            // Il thread del tentativo è finito senza esito: è andato in panico.
            Err(RecvError) => self.retry_later(
                LinkError::Other("il tentativo di apertura si è interrotto".to_string()),
                now,
            ),
        }
    }

    fn attach(&mut self, t: Arc<dyn Transport>, now: Instant) {
        // Anche una riapertura TCP è un collegamento nuovo: dall'altra parte
        // può esserci un'altra scheda, o la stessa ripartita. Flussi e
        // parametri si chiedono di nuovo all'ingresso in Connected. La storia
        // dei testi resta finché non si sa se risponde la stessa scheda, e così
        // la sessione degli accelerometri: se risponde un'altra scheda la
        // toglie `board_changed`.
        self.held = self.last_beat().or(self.held);
        // Un «Spegni i motori» aperto non avrà risposta dal trasporto di prima:
        // si chiude, ma resta detto (vedi `KillUnconfirmed`).
        self.note_abandoned_kill(now, KillCause::LinkReopened);
        self.forget_board();
        let (tx, incoming) = crossbeam_channel::unbounded();
        let feed = match (self.start_feed)(self.spawn, t.clone(), tx) {
            Ok(feed) => feed,
            Err(e) => {
                t.close();
                self.link_failed(thread_error("di ricezione", &e), now);
                return;
            }
        };
        self.link = Some(ActiveLink {
            transport: t,
            incoming,
            feed: Some(feed),
            opened_at: now,
        });
        self.stats.state = LinkState::WaitingForVehicle;
        self.stats.hint = None;
        self.measure(now);
        self.send_heartbeat(now);
        self.publish(now);
    }

    /// Dimentica la scheda del collegamento di prima: bersaglio, heartbeat,
    /// sequenze, messaggi contati, attese dell'ACK e della versione, stato del
    /// veicolo e parametri. Il primo heartbeat dopo non conta come ripresa
    /// dopo un buco, e niente della scheda di prima passa per quella nuova.
    /// Restano `known_board`, per riconoscere se la prossima è un'altra, la
    /// storia dei testi (`Vehicle::keep_history`) e l'orologio della scheda
    /// (`boot_clock`, con il riavvio tenuto): il Pi che riparte chiude il TCP,
    /// e alla riapertura solo il `time_boot_ms` tornato indietro dice che è
    /// ripartito. Se è un'altra li toglie `board_changed`; li azzera `reset`.
    fn forget_board(&mut self) {
        self.stats.target = None;
        self.stats.board = None;
        self.stats.streams = StreamRequest::None;
        self.version_retry = None;
        self.rereads.clear();
        self.reread_at = None;
        self.stats.version_unanswered = false;
        self.reacquire = false;
        self.back_at = None;
        self.back_wall = None;
        self.last_heartbeat = None;
        self.last_heartbeat_wall = None;
        self.last_target_message = None;
        self.last_sequence = None;
        self.sequence_gaps.clear();
        self.received.clear();
        self.ack_deadline = None;
        self.intervals_proven = false;
        self.vehicle.keep_history();
        self.vehicle_dirty = true;
        // Le scritture in volo non avranno più risposta: si chiudono nel
        // registro prima di buttare i parametri.
        self.params.mark_stale();
        self.collect_write_outcomes();
        self.params = ParamStore::new();
        self.params_dirty = true;
        self.forget_pilot();
        // La sessione degli accelerometri resta (la scheda ripete la sua
        // richiesta e ci si riaggancia), i campioni delle IMU no.
        self.accel.on_link_lost();
    }

    /// TCP chiuso dalla scheda o non aperto: collegamento perso, con il motivo
    /// in `hint`, e un nuovo tentativo ogni 2 s finché l'utente non cambia
    /// collegamento. Veicolo e parametri restano visibili (questi `Stale`)
    /// fino alla riapertura, che li dimentica (`forget_board`) tranne la
    /// storia dei testi.
    fn retry_later(&mut self, reason: LinkError, now: Instant) {
        // Senza trasporto il prossimo tentativo di un «Spegni i motori» aperto
        // non ha strada: si segna adesso, non alla riapertura.
        self.note_abandoned_kill(now, KillCause::LinkLost);
        self.link = None;
        self.retry_at = Some(now + RETRY_PERIOD);
        self.stats.state = LinkState::Lost;
        self.on_lost(now);
        self.stats.hint = Some(reason.to_string());
        self.params.mark_stale();
        self.params_dirty = true;
        self.collect_write_outcomes();
        self.publish(now);
    }

    /// Chiude il collegamento aperto (o abbandona il tentativo in corso) e
    /// azzera stato e statistiche. La conferma delle eliche e il riavvio
    /// seguito erano del collegamento di prima. Il segno di un arresto non
    /// confermato resta (è della scheda, non del collegamento: vedi
    /// `KillUnconfirmed`); un arresto ancora aperto, che questo azzeramento
    /// chiude, si segna a `now` (`KillCause::LinkLost` per un collegamento
    /// fallito, `KillCause::UserReset` per `Connect` e `Disconnect`).
    fn reset(&mut self, state: LinkState, now: Instant) {
        let open_kill = self.commands.open_kill();
        // Prima di tutto lo STOP dei motori, se una prova può essere in corso:
        // dopo questo collegamento non c'è più una strada per mandarlo.
        self.stop_motors_now();
        // Il calibratore della bussola non ha timeout: una sessione in corso
        // si ferma prima di lasciare la scheda (CANCEL ferma soltanto).
        if let (Some(target), Some(_)) = (self.stats.target, self.mag.busy()) {
            for m in self.mag.cancel(target) {
                self.send(&m);
            }
        }
        // Un collegamento chiesto dall'utente: il flusso riparte da capo, senza
        // buco. Una riapertura da sola (`attach`) invece il buco lo conta.
        self.manual.pause();
        self.link = None;
        self.attempt = None;
        self.endpoint = None;
        self.sim_fake = None;
        self.retry_at = None;
        self.forget_board();
        self.boot_clock.clear();
        self.identity_pending = false;
        self.held_reboot = None;
        self.clock_check = None;
        self.version_waits_clock = false;
        self.watch.reset();
        // La storia degli arrivi resta: il pilota la legge per conto (`Arrivals`).
        let arrivals = std::mem::take(&mut self.vehicle.arrivals);
        self.vehicle = Vehicle::default();
        self.vehicle.arrivals = arrivals;
        self.held = None;
        self.known_board = None;
        self.uid_proven = false;
        self.clear_reboot_due();
        self.drop_props();
        self.calib.reboot = RebootTrack::default();
        self.lost_since_reboot = false;
        self.reboot_returned = false;
        let cause = match state {
            LinkState::Failed(_) => KillCause::LinkLost,
            _ => KillCause::UserReset,
        };
        if let Some(id) = open_kill {
            self.mark_kill(id, now, cause);
        }
        // Un collegamento chiesto dall'utente: tutto da capo, ma il segno dei
        // riavvii cambia (non torna a 0): chi tiene un andamento della
        // temperatura lo fa ripartire, perché la scheda dopo può essere
        // un'altra.
        let epoch = self.accel.restart_epoch();
        self.accel = AccelLink::default();
        self.accel.set_restart_epoch(epoch.wrapping_add(1));
        self.refresh_accel(now);
        // Il segno di un «Accetta» senza risposta resta, per la scheda a cui
        // è partito (`MagCal::on_link_reset`).
        self.mag.on_link_reset();
        self.refresh_mag();
        self.motors.on_link_reset(now);
        self.refresh_motors();
        // La generazione del flusso del pilota non torna indietro: un messaggio
        // di prima non diventa mai di nuovo buono.
        self.stats = LinkStats {
            state,
            manual_stream: self.stats.manual_stream,
            ..LinkStats::default()
        };
        self.publish(now);
    }

    fn on_closed(&mut self, e: &io::Error, now: Instant) {
        use io::ErrorKind::*;
        let message = match e.kind() {
            UnexpectedEof | ConnectionReset | ConnectionAborted => {
                "la scheda ha chiuso il collegamento".to_string()
            }
            _ => e.to_string(),
        };
        self.link_failed(LinkError::Other(message), now);
    }

    /// Il collegamento è caduto o non si è potuto usare: in TCP si riprova tra
    /// 2 s, in UDP (e con `start_with`) resta l'errore.
    fn link_failed(&mut self, reason: LinkError, now: Instant) {
        if self.is_tcp() {
            self.retry_later(reason, now);
        } else {
            self.reset(LinkState::Failed(reason), now);
        }
    }

    fn is_tcp(&self) -> bool {
        matches!(self.endpoint, Some(Endpoint::Tcp { .. }))
    }

    /// `on_message` con l'ora di sistema `wall` del veicolo (le ore dei
    /// testi): i test la danno virtuale, come `now`.
    fn on_message_at(&mut self, h: &MavHeader, m: &MavMessage, now: Instant, wall: SystemTime) {
        let Some(back_at) = self.arrival(h, Some(m), m.message_name(), now, wall) else {
            return;
        };
        let back = (back_at, self.back_wall.unwrap_or(wall));
        // Prima del veicolo: se l'UID dice che la scheda è un'altra, il
        // veicolo riparte, e la versione appena arrivata è già della nuova.
        // Solo da `Connected`: una risposta arrivata durante Lost (in
        // ritardo, o chiesta da un'altra GCS) non dice chi tornerà, e non
        // deve coprire un UID mai arrivato prima del silenzio. Al ritorno la
        // versione si chiede di nuovo.
        if let (MavMessage::AUTOPILOT_VERSION(v), LinkState::Connected) = (m, &self.stats.state) {
            self.version_retry = None;
            self.stats.version_unanswered = false;
            self.on_version(v, now, back_at);
        }
        self.vehicle.apply(m, now, wall);
        self.vehicle_dirty = true;
        if matches!(m, MavMessage::COMMAND_ACK(ack)
            if ack.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL
                && ack.result == MavResult::MAV_RESULT_ACCEPTED)
        {
            self.ack_deadline = None;
            self.intervals_proven = true;
            // Anche dopo `Unanswered`: la scheda ha preso gli intervalli.
            // `Legacy` resta: le frequenze della richiesta vecchia restano.
            if matches!(
                self.stats.streams,
                StreamRequest::Waiting | StreamRequest::Unanswered
            ) {
                self.stats.streams = StreamRequest::Intervals;
            }
        }
        if let MavMessage::COMMAND_ACK(ack) = m {
            self.on_command_ack(ack, now);
        }
        self.on_accel_message(m, now, wall);
        self.on_mag_message(m, now, wall);
        if let MavMessage::PARAM_VALUE(v) = m {
            // Un valore di un nome da rileggere: la rilettura è arrivata. Con
            // l'indice dell'elenco è la risposta alla richiesta per nome, e si
            // registra come rilettura tardiva della scrittura chiusa (fuori
            // elenco la registra già `ParamStore`). Solo con l'identità
            // confermata: prima le richieste non sono partite.
            let confirmed = self.identity_confirmed();
            let mut answer = None;
            if let (Ok(name), true) = (v.param_id.to_str(), confirmed) {
                if self.rereads.iter().any(|n| n == name) {
                    self.rereads.retain(|n| n != name);
                    if self.rereads.is_empty() {
                        self.reread_at = None;
                    }
                    if v.param_index != u16::MAX {
                        if self.params.take_late(name) {
                            self.log_write(name, Ok(WriteOutcome::LateReadback(v.param_value)));
                        }
                        // La risposta alla rilettura chiesta: per l'elenco vale
                        // come una rilettura (indice 65535), non come una voce
                        // dell'elenco arrivata fuori da uno scaricamento, che
                        // `ParamStore` tratterebbe da copia in ritardo.
                        answer = Some(PARAM_VALUE_DATA {
                            param_index: u16::MAX,
                            ..v.clone()
                        });
                    }
                }
            }
            self.params
                .on_param_value(answer.as_ref().unwrap_or(v), now);
            self.params_dirty = true;
            self.collect_write_outcomes();
        }
        if let MavMessage::PARAM_ERROR(e) = m {
            self.on_param_error(e, now);
        }
        if let MavMessage::HEARTBEAT(beat) = m {
            let boot_edge = self.watch.heartbeat(beat.system_status);
            let resumed = self
                .last_heartbeat
                .is_some_and(|t| now.duration_since(t) > RESUME_GAP);
            if resumed {
                self.stats.resumed_after_gap += 1;
            }
            // L'heartbeat prima del silenzio, per segnarlo in una ripresa corta.
            let before = self.last_beat();
            self.last_heartbeat = Some(now);
            self.last_heartbeat_wall = Some(wall);
            self.stats.last_heartbeat_at = Some(wall);
            if self.stats.state != LinkState::Connected {
                // Il trasporto ascolta solo la scheda; dopo Lost l'indirizzo
                // era libero, e si fissa di nuovo.
                self.follow(self.stats.target);
                self.stats.state = LinkState::Connected;
                self.stats.hint = None;
                self.stats.heartbeat_age = Some(Duration::ZERO);
                // L'orologio di prima resta: un riavvio più lungo di Lost si
                // vede solo dal `time_boot_ms` tornato indietro rispetto a
                // prima del silenzio. Finché la versione non dice chi è, un
                // riavvio così si tiene (`held_reboot`).
                self.identity_pending = true;
                if std::mem::take(&mut self.lost_since_reboot) {
                    self.reboot_returned();
                }
                self.publish(now);
                self.request_streams(now);
                self.start_params(now);
            } else if resumed {
                // Un heartbeat perso o un riavvio più corto di 3 s, che non
                // passa da `Lost`. Una scheda ripartita ha perso gli intervalli
                // dei messaggi: chiederli di nuovo non costa niente. I parametri
                // restano: il riavvio lo conferma solo `time_boot_ms`. Nel
                // silenzio può essere arrivata un'altra scheda con lo stesso
                // SYSID: l'UID torna da confermare (scritture rifiutate) e la
                // versione si chiede finché non arriva una risposta nuova.
                // Se all'ultimo heartbeat prima del silenzio l'UID non era
                // noto, che sia la stessa non si può dimostrare: è un'altra,
                // come dopo Lost. Una risposta arrivata nel silenzio non
                // conta: può essere già della scheda nuova, e da qui l'UID
                // da confermare è il suo.
                if !self.uid_proven {
                    self.board_changed(now, back_at);
                    self.unconfirm_board();
                    self.known_board = self.stats.board;
                } else {
                    self.unconfirm_board();
                    // La versione vecchia non dice chi è adesso: torna con
                    // la risposta che conferma l'UID.
                    self.vehicle.firmware = None;
                    // I testi restano, con il silenzio segnato come dopo
                    // Lost: finché l'UID non è riconfermato, quelli di prima
                    // si mostrano come tali.
                    let lost = before.unwrap_or(back);
                    self.vehicle
                        .mark_gap(gap(lost, back, (now, wall), GapKind::Short));
                    self.vehicle_dirty = true;
                    // Le scritture in volo si chiudono: un loro reinvio
                    // potrebbe finire sull'altra.
                    self.close_open_writes();
                }
                self.request_streams(now);
            } else if boot_edge == BootEdge::BootEnd {
                // La scheda ha finito di avviarsi con un episodio aperto
                // (BOOT dopo un heartbeat che non lo era): durante l'avvio
                // non manda flussi, e quelli chiesti prima del riavvio sono
                // persi con la RAM. Si chiedono adesso, senza aspettare la
                // sorveglianza: una ridondanza voluta, perché una richiesta
                // arrivata durante il BOOT resterebbe (master inizializza
                // gli intervalli dai parametri al primo `update_send`, prima
                // del primo heartbeat). Il riavvio lo dice solo l'orologio, e
                // la versione la chiede il ritorno dei flussi: i tentativi
                // in corso non ripartono.
                if self.request_intervals(now) {
                    self.ask_version_once(now);
                }
            }
            // Dopo i cambi qui sopra: un elenco nuovo (`board_changed`) sa
            // anche lui dell'heartbeat appena arrivato.
            self.params.on_heartbeat(now, self.vehicle.armed);
            self.end_silence_if_disarmed(now);
            self.discard_mag_report_if_armed(now);
            // Quello che si sa della scheda a questo heartbeat: dopo un
            // silenzio, decide se quella che torna può essere la stessa.
            self.uid_proven = self.known_board.is_some_and(|k| k.uid != BoardUid::Unknown);
        }
        // Dopo i cambi di scheda e di stato qui sopra.
        self.on_motor_message(m, now);
    }

    /// L'arrivo di un messaggio della scheda (`name`, con `m` decodificato o
    /// `None` per un MAG_CAL_REPORT grezzo, che non sceglie la scheda e non
    /// porta il suo orologio): la scelta della scheda da seguire e, solo per
    /// la scheda seguita, frequenze, ritorno dopo un silenzio o un'altra
    /// scheda, riavvio e sequenza. Dà l'arrivo del primo messaggio dopo
    /// l'ultimo silenzio (`back_at`); `None` per un messaggio che non è della
    /// scheda seguita.
    fn arrival(
        &mut self,
        h: &MavHeader,
        m: Option<&MavMessage>,
        name: &'static str,
        now: Instant,
        wall: SystemTime,
    ) -> Option<Instant> {
        let sender = u8::try_from(h.system_id)
            .ok()
            .map(|system| (system, h.component_id));

        let chooses = (self.stats.target.is_none() || self.reacquire)
            && m.is_some_and(is_autopilot_heartbeat)
            && h.component_id == 1;
        let chosen = match sender {
            Some(board) if chooses => self.choose_board(board, now),
            _ => Chosen::Same,
        };
        if sender.is_none() || sender != self.stats.target {
            return None;
        }
        // Frequenze e "dati in arrivo": solo la scheda seguita.
        self.received.push_back((now, name));
        let returned = self
            .last_target_message
            .is_none_or(|t| now.duration_since(t) > RESUME_GAP);
        if returned {
            self.back_at = Some(now);
            self.back_wall = Some(wall);
        }
        let back_at = self.back_at.unwrap_or(now);
        let back = (back_at, self.back_wall.unwrap_or(wall));
        match chosen {
            Chosen::Other => {
                self.held = None;
                self.board_changed(now, back_at);
            }
            Chosen::Returned => {
                let lost = self.last_beat().unwrap_or(back);
                self.resume_vehicle(gap(lost, back, (now, wall), GapKind::Long));
            }
            Chosen::Same => {
                // Riaperto il TCP, è tornata la stessa scheda: la storia dei
                // testi resta, con il silenzio segnato.
                if let Some(lost) = self.held.take() {
                    self.vehicle
                        .resume(gap(lost, back, (now, wall), GapKind::Long));
                    self.vehicle_dirty = true;
                }
            }
        }

        if returned {
            self.note_return(now);
        }
        // I messaggi con l'orologio della scheda tornano dopo un episodio
        // della sorveglianza (flussi muti con l'heartbeat vivo, o un BOOT):
        // un riavvio è possibile. Come dopo ogni ritorno lo decide
        // l'orologio, prima del confronto qui sotto: con l'orologio di prima
        // l'identità aspetta il confronto, e un riavvio si tiene finché la
        // versione, chiesta adesso, non dice che è la stessa scheda. Un
        // ritorno dopo un silenzio di tutti i messaggi è già passato da
        // `note_return`, e la sua versione la chiede la ripresa.
        let clock = m.is_some_and(|m| time_boot_ms(m).is_some());
        if clock && self.watch.clock_message(now) && !returned {
            self.note_return(now);
            self.ask_version_once(now);
        }
        // Prima della sequenza: dopo un riavvio la sequenza riparte da 0.
        match m.and_then(|m| self.boot_clock.observe(m, now)) {
            Some(ClockReading::Same) => self.clock_verified(now),
            Some(ClockReading::Restarted(since)) => {
                // Il riavvio è visto: l'orologio non è più da verificare, e
                // quello che la versione ha confermato prima è dell'avvio di
                // prima (lo rifà la versione chiesta da `on_reboot`).
                self.clock_check = None;
                self.version_waits_clock = false;
                // Con l'UID non noto all'ultimo heartbeat `on_reboot` conta
                // già un'altra scheda, e non c'è niente da tenere.
                if self.identity_pending && self.uid_proven {
                    // Il primo segno resta quello del primo riavvio tenuto.
                    self.held_reboot.get_or_insert(since);
                    // Ripartita comunque, la stessa o un'altra: le scritture
                    // aperte si chiudono come a una ripresa (una risposta
                    // dopo non dice se il valore è stato scritto prima del
                    // riavvio o dopo), e i parametri scritti non aspettano
                    // più il riavvio.
                    self.close_open_writes();
                    self.clear_reboot_due();
                    // La prova motori della scheda ripartita è finita, o è
                    // di un'altra: resta aperta fino alla versione, che la
                    // chiude con il motivo vero (`on_reboot` o
                    // `board_changed`), anche se lo STOP è confermato prima.
                    self.motors.on_restart_held();
                    self.refresh_motors();
                } else {
                    self.on_reboot(now, since);
                }
            }
            Some(ClockReading::Unsure) | None => {}
        }
        self.count_sequence(h.sequence, now);
        Some(back_at)
    }

    /// La scelta della scheda da seguire, dal suo heartbeat: la prima volta
    /// dopo l'apertura, o dopo Lost (`reacquire`). Un'altra scheda fa
    /// dimenticare tutto di quella di prima (`forget_board`). Dice che cosa è
    /// la scheda scelta (vedi `Chosen`).
    fn choose_board(&mut self, board: (u8, u8), now: Instant) -> Chosen {
        let reacquired = std::mem::take(&mut self.reacquire);
        let returned = match self.stats.target {
            Some(old) if old != board => {
                self.note_abandoned_kill(now, KillCause::BoardChanged);
                self.forget_board();
                false
            }
            Some(_) => reacquired,
            None => false,
        };
        self.stats.target = Some(board);
        self.params.set_target(board);
        if self.note_board(board) {
            Chosen::Other
        } else if returned {
            Chosen::Returned
        } else {
            Chosen::Same
        }
    }

    /// La scheda seguita, con l'UID ancora da confermare. `true` se è
    /// un'altra: il sistema o il componente sono diversi dall'ultima nota, o
    /// all'ultimo heartbeat prima del silenzio l'UID non era noto (che sia la
    /// stessa non si può dimostrare). La prima scheda dall'ultimo `Connect`
    /// non è un'altra.
    fn note_board(&mut self, (system, component): (u8, u8)) -> bool {
        let board = BoardIdentity {
            system,
            component,
            uid: BoardUid::Unknown,
        };
        // L'UID si giudica da quello che si sapeva all'ultimo heartbeat
        // prima del silenzio (`uid_proven`), non da una risposta arrivata
        // dopo.
        let unproven = !self.uid_proven;
        let other = self
            .known_board
            .is_some_and(|k| (k.system, k.component) != (system, component) || unproven);
        if other || self.known_board.is_none() {
            self.known_board = Some(board);
        }
        self.stats.board = Some(board);
        other
    }

    /// AUTOPILOT_VERSION della scheda seguita: il suo UID. Se l'ultimo UID
    /// noto è diverso è un'altra scheda (`board_changed`, con i testi da
    /// `since` in poi).
    fn on_version(&mut self, v: &AUTOPILOT_VERSION_DATA, now: Instant, since: Instant) {
        let Some(board) = self.stats.board.as_mut() else {
            return;
        };
        board.uid = BoardUid::from_version(v);
        let board = *board;
        let other = self
            .known_board
            .is_some_and(|k| k.uid != BoardUid::Unknown && k.uid != board.uid);
        self.known_board = Some(board);
        self.identity_pending = false;
        if other {
            self.board_changed(now, since);
            return;
        }
        // La stessa scheda: il riavvio tenuto è suo, e conta adesso come uno
        // riconosciuto subito. Come dopo ogni riavvio l'UID torna da
        // confermare, e la versione richiesta da `on_reboot` lo conferma.
        if let Some(restart) = self.held_reboot.take() {
            self.on_reboot(now, restart);
            return;
        }
        // La versione è arrivata prima dell'orologio: un riavvio può ancora
        // rivelarsi, e il resto aspetta il confronto (`clock_verified`).
        if self.clock_check.is_some() {
            self.version_waits_clock = true;
            return;
        }
        self.settle_same_board(now);
    }

    /// La stessa scheda, con l'orologio verificato dopo il ritorno (o
    /// scaduta la sua attesa, `CLOCK_CHECK_WAIT`): le interruzioni segnate
    /// finora sono sue, i testi di prima delle riprese corte tornano attuali,
    /// il ritorno dopo il comando di riavvio si segna e le scritture chiuse
    /// alla ripresa si rileggono.
    fn settle_same_board(&mut self, now: Instant) {
        // L'orologio della scheda è rimasto seguito e, dopo il silenzio, un
        // suo `time_boot_ms` è stato confrontato: un riavvio si sarebbe
        // visto. Se nessuno è arrivato entro `CLOCK_CHECK_WAIT` il confronto
        // non c'è stato, e vale la versione da sola.
        self.vehicle.confirm_gaps();
        self.vehicle_dirty = true;
        // Il ritorno dopo il comando di riavvio è della stessa scheda.
        if std::mem::take(&mut self.reboot_returned) {
            self.calib.reboot.back = true;
            self.calib_dirty = true;
        }
        if !self.rereads.is_empty() && self.reread_at.is_none() {
            // La stessa scheda: le scritture chiuse alla ripresa si
            // rileggono, perché l'elenco mostri quello che la scheda tiene.
            // Si richiede finché il valore non arriva (`retry_rereads`). Con
            // le riletture già partite, un'altra risposta non le fa
            // ripartire da capo: continuano dal loro conto.
            self.send_rereads(now, 1);
        }
    }

    /// Manda la rilettura per nome di `rereads`, la `sends`-esima.
    fn send_rereads(&mut self, now: Instant, sends: u8) {
        for m in self.params.read_requests(&self.rereads) {
            self.send(&m);
        }
        self.reread_at = Some((now + crate::params::WRITE_WAIT, sends));
    }

    /// Un PARAM_ERROR diretto a G-Controller (bersaglio 0 o il suo). Su
    /// master (4.8.0-dev, `GCS_Param.cpp` `handle_param_set`,
    /// `handle_param_request_read`) arriva per una scrittura rifiutata (nome
    /// ignoto, sola lettura, NaN) e per la lettura di un nome che la scheda
    /// non ha. Il protocollo lega l'errore solo al nome, quindi:
    /// - `DOES_NOT_EXIST` per un nome che si sta rileggendo (`rereads`) è la
    ///   risposta alla rilettura, mai a una scrittura: non ripete la
    ///   rilettura, l'elenco non è quello della scheda e si riscarica tutto
    ///   (con l'identità dimostrata, come le riletture);
    /// - altrimenti conta per la scrittura aperta di quel nome, già inviata e
    ///   senza risposta (`ParamStore::on_param_error`), che finisce rifiutata
    ///   con il motivo; se il nome per la scheda non esiste (`DOES_NOT_EXIST`)
    ///   l'elenco è sbagliato anche qui, e si riscarica.
    ///
    /// Residuo accettato: la copia in ritardo dell'errore di una scrittura
    /// precedente dello stesso nome, arrivata durante la nuova, non si
    /// distingue dalla sua (niente nel messaggio le separa). Il danno è solo
    /// un esito «Rifiutato» da riprovare: il valore che la scheda tiene è
    /// quello riletto, mai quello voluto.
    fn on_param_error(&mut self, e: &PARAM_ERROR_DATA, now: Instant) {
        let system = u32::from(e.target_system);
        let to_us = (system == 0 || system == GCS_SYSTEM_ID)
            && (e.target_component == 0 || e.target_component == GCS_COMPONENT_ID);
        if !to_us {
            return;
        }
        let does_not_exist = e.error == MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST;
        let reread = e.param_index < 0
            && does_not_exist
            && e.param_id
                .to_str()
                .is_ok_and(|name| self.rereads.iter().any(|n| n == name));
        if reread {
            if self.identity_confirmed() {
                self.start_params(now);
            }
            return;
        }
        if self.params.on_param_error(e, now) {
            self.params_dirty = true;
            self.collect_write_outcomes();
            if does_not_exist && self.identity_confirmed() {
                self.start_params(now);
            }
        }
    }

    /// Le riletture dopo una ripresa senza risposta: di nuovo dopo
    /// `WRITE_WAIT`, al più `MAX_SENDS` invii, solo con l'identità dimostrata
    /// (`identity_confirmed`: un UID noto ma non dimostrato non basta).
    /// Finiti gli invii si riscarica tutto l'elenco: non resta `Complete`
    /// con un valore che nessuno ha confermato.
    fn retry_rereads(&mut self, now: Instant) {
        let Some((due, sends)) = self.reread_at else {
            return;
        };
        if now < due || !self.identity_confirmed() {
            return;
        }
        if sends < crate::params::MAX_SENDS {
            self.send_rereads(now, sends + 1);
        } else {
            self.start_params(now);
        }
    }

    /// La scheda seguita si è rivelata un'altra: si conta, e non resta niente
    /// di quella di prima. Il veicolo riparte con i testi da `since` in poi,
    /// che sono della scheda che parla adesso, e con i campi dell'ultimo
    /// heartbeat (armato, tipo, modo) fino al prossimo heartbeat. Quando il
    /// cambio arriva dall'heartbeat della scheda nuova quei campi sono suoi;
    /// quando arriva da AUTOPILOT_VERSION (anche una risposta nel silenzio)
    /// o da un riavvio (`on_reboot`, con un ATTITUDE o simili) sono ancora
    /// quelli dell'ultimo heartbeat prima, fino al prossimo. Per questo
    /// l'elenco nuovo non ha ancora un heartbeat della scheda, e intanto le
    /// scritture sono rifiutate (`NoFreshHeartbeat`, UID da confermare, poi
    /// scaricamento in corso). I parametri ripartono da un
    /// elenco vuoto per lo stesso bersaglio, e da `Connected` si riscaricano
    /// subito (da Lost, all'ingresso in `Connected`); le scritture in volo si
    /// chiudono nel registro; l'orologio della scheda riparte; i riavvii
    /// contati erano di quella di prima e tornano a 0; la sessione di volo
    /// riparte vuota.
    fn board_changed(&mut self, now: Instant, since: Instant) {
        // Prima di tutto, prima di ogni altro invio (la richiesta dei parametri
        // alla scheda nuova) e prima di dimenticare qualcosa: la prova motori
        // era di quella di prima, tre STOP al bersaglio dell'avvio, che può
        // essere ancora lei (vedi `MotorCal::on_board_changed`).
        for m in self.motors.on_board_changed(now) {
            self.send_motor(&m);
        }
        self.refresh_motors();
        self.stats.board_changes += 1;
        // Il flusso del pilota verso la scheda di prima non continua da solo verso
        // questa: la sua generazione finisce, e ogni MANUAL_CONTROL che la porta
        // cade (`on_manual`), anche uno messo in coda dopo da un giro del runtime
        // che vedeva ancora la scheda di prima. Riparte solo da un'attivazione
        // nuova, con l'identità della scheda nuova dimostrata.
        self.manual.pause();
        self.stats.manual_stream = self.stats.manual_stream.wrapping_add(1);
        self.stats.reboots = 0;
        self.vehicle.restart(since);
        // La sessione di volo era di quella di prima: tempo, traccia, ultima
        // posizione e armamenti ripartono da zero.
        self.vehicle.session = Default::default();
        self.vehicle_dirty = true;
        self.boot_clock.clear();
        self.held_reboot = None;
        self.clock_check = None;
        self.version_waits_clock = false;
        // I flussi visti, e gli intervalli accettati, erano di quella di prima.
        self.watch.reset();
        self.intervals_proven = false;
        self.params.mark_stale();
        self.collect_write_outcomes();
        self.clear_reboot_due();
        self.params = ParamStore::new();
        self.rereads.clear();
        self.reread_at = None;
        if let Some(target) = self.stats.target {
            self.params.set_target(target);
        }
        self.params_dirty = true;
        if self.stats.state == LinkState::Connected {
            self.start_params(now);
        }
        // Le calibrazioni erano di quella di prima: la conferma delle eliche, il
        // riavvio seguito, la sessione degli accelerometri con la riuscita che
        // aspettava il riavvio; e i comandi al veicolo ancora aperti.
        self.drop_props();
        self.calib.reboot = RebootTrack::default();
        self.lost_since_reboot = false;
        self.reboot_returned = false;
        let epoch = self.accel.restart_epoch();
        self.accel = AccelLink::default();
        // Chi tiene un andamento della temperatura lo fa ripartire.
        self.accel.set_restart_epoch(epoch.wrapping_add(1));
        self.refresh_accel(now);
        // La sessione della bussola era di quella di prima: finisce, e niente
        // di lei si mostra o si applica alla nuova.
        self.mag.on_board_changed();
        self.refresh_mag();
        // Un «Spegni i motori» ancora aperto si abbandona: rimandarlo potrebbe
        // spegnere un altro drone. Non in silenzio: resta in
        // `kill_unconfirmed` (vedi `KillUnconfirmed`).
        self.note_abandoned_kill(now, KillCause::BoardChanged);
        if self.commands.abandon() {
            self.commands_dirty = true;
        }
    }

    /// La stessa scheda è tornata dopo Lost, dopo il silenzio `gap`: il
    /// veicolo si azzera, ma la storia dei testi resta tutta, con il silenzio
    /// segnato (`Vehicle::resume`): una caduta del collegamento in volo non la
    /// cancella. I testi di prima si tolgono solo se la scheda si rivela
    /// un'altra (`board_changed`) o ripartita (`on_reboot`). Restano anche le
    /// statistiche del collegamento (conti delle riprese e dei riavvii,
    /// frequenze, perdite), che sono del collegamento e non della scheda, e i
    /// parametri, che si riscaricano. L'UID si conferma di nuovo.
    fn resume_vehicle(&mut self, gap: LinkGap) {
        self.vehicle.resume(gap);
        self.vehicle_dirty = true;
        self.unconfirm_board();
    }

    /// La scheda è ripartita: il veicolo si azzera e restano solo i testi
    /// arrivati da `since` in poi (dal primo segno del nuovo avvio). L'UID si
    /// conferma di nuovo.
    fn restart_vehicle(&mut self, since: Instant) {
        self.vehicle.restart(since);
        self.vehicle_dirty = true;
        self.unconfirm_board();
    }

    /// L'UID della scheda seguita torna da confermare.
    fn unconfirm_board(&mut self) {
        if let Some(board) = self.stats.board.as_mut() {
            board.uid = BoardUid::Unknown;
        }
    }

    /// La scheda è ripartita, e il primo segno del nuovo avvio (il primo
    /// `time_boot_ms` tornato indietro, vedi `BootClock`) è arrivato a `since`,
    /// sull'orologio monotono. Il veicolo si azzera (la sessione di volo
    /// resta, con il tempo da armato chiuso e la traccia interrotta:
    /// `Vehicle::flight_rebooted`) e restano solo i testi da quel segno in
    /// poi: quelli del nuovo avvio arrivati prima della conferma restano,
    /// quelli del vecchio no (con un riavvio veloce, senza silenzio, sono
    /// subito prima). I parametri vecchi non sono più
    /// garantiti e si riscaricano; la scheda ha perso gli intervalli dei
    /// messaggi; la sequenza riparte, e le perdite contate finora con lei;
    /// l'UID si conferma di nuovo.
    ///
    /// Se all'ultimo heartbeat l'UID non era noto (`uid_proven`), la scheda
    /// ripartita può essere un'altra: si conta come tale (`board_changed`) e
    /// il riavvio non si conta. Una risposta della versione arrivata dopo
    /// quell'heartbeat non lo prova: può essere già della scheda nuova. Il
    /// costo: una scheda la cui prima risposta è arrivata e che riparte
    /// prima del suo heartbeat dopo si conta come un'altra.
    ///
    /// Per le calibrazioni è l'unico riavvio riconosciuto, a `since`: la
    /// conferma "eliche tolte" è consumata (il prossimo avvio o riavvio ne vuole
    /// una nuova), la procedura degli accelerometri in corso è interrotta e la
    /// riuscita che aspettava il riavvio l'ha avuto (`AccelView::restarted_at`
    /// è `since`, lo stesso istante da cui restano i testi). Riconosciuto da un
    /// messaggio arrivato dopo il comando di riavvio, è il ritorno della scheda,
    /// che `RebootTrack::back` segna quando AUTOPILOT_VERSION la conferma.
    fn on_reboot(&mut self, now: Instant, since: Instant) {
        self.last_sequence = None;
        self.sequence_gaps.clear();
        // Gli intervalli accettati erano del firmware di prima.
        self.intervals_proven = false;
        // Come alla ripresa: conta quello che si sapeva all'ultimo heartbeat.
        let unproven = self.known_board.is_some() && !self.uid_proven;
        if unproven {
            self.count_as_another(now, since);
        } else {
            self.stats.reboots += 1;
            self.restart_vehicle(since);
            self.vehicle.flight_rebooted();
            if self.stats.state == LinkState::Connected {
                self.params.mark_stale();
                self.collect_write_outcomes();
                self.start_params(now);
            }
            self.clear_reboot_due();
            self.drop_props();
            // Il riavvio interrompe la calibrazione nel firmware.
            self.accel.on_board_restart(now, since);
            self.refresh_accel(now);
            self.mag.on_board_restart();
            self.refresh_mag();
            self.motors.on_board_restart();
            self.refresh_motors();
            if self.calib.reboot.sent_at.is_some_and(|t| now >= t) {
                self.reboot_returned();
            }
        }
        if self.stats.state == LinkState::Connected {
            self.request_streams(now);
        }
    }

    /// La scheda che risponde non si può dimostrare la stessa: si conta come
    /// un'altra (`board_changed`, con i testi da `since`), con l'UID da
    /// confermare da capo.
    fn count_as_another(&mut self, now: Instant, since: Instant) {
        self.board_changed(now, since);
        self.unconfirm_board();
        self.known_board = self.stats.board;
    }

    /// Un ritorno della scheda dopo un silenzio (vedi `clock_check`): un
    /// riavvio si tiene finché la versione non risponde, e con l'orologio di
    /// prima l'identità aspetta anche il suo confronto.
    fn note_return(&mut self, now: Instant) {
        self.identity_pending = true;
        // La versione arrivata nel ritorno di prima aspettava un orologio che
        // questo silenzio ha reso vecchio.
        self.version_waits_clock = false;
        if !self.boot_clock.is_empty() {
            self.clock_check = Some(now + CLOCK_CHECK_WAIT);
        }
    }

    /// L'orologio è verificato dopo il ritorno (un `time_boot_ms` della
    /// stessa accensione), o la sua attesa è scaduta: se la versione aveva
    /// già detto che è la stessa scheda, quello che segue la conferma parte
    /// adesso.
    fn clock_verified(&mut self, now: Instant) {
        if self.clock_check.take().is_some() && std::mem::take(&mut self.version_waits_clock) {
            self.settle_same_board(now);
        }
    }

    /// L'attesa del confronto dell'orologio (`clock_check`) scade: senza
    /// nessun `time_boot_ms` confrontato si torna alla versione da sola. Un
    /// candidato di riavvio ancora aperto la allunga di `SIGN_SPAN`, perché
    /// il valore che lo decide è il prossimo dello stesso messaggio.
    fn expire_clock_check(&mut self, now: Instant) {
        let Some(until) = self.clock_check else {
            return;
        };
        let until = if self.boot_clock.pending() {
            until + SIGN_SPAN
        } else {
            until
        };
        if now >= until {
            self.clock_verified(now);
        }
    }

    /// I messaggi della scheda per gli accelerometri: richieste delle pose,
    /// ACK, testi e IMU. Le IMU aggiornano la vista al prossimo tick. Il
    /// riavvio della scheda non si giudica qui: lo riconosce solo l'orologio
    /// della scheda (`BootClock`, `on_reboot`).
    fn on_accel_message(&mut self, m: &MavMessage, now: Instant, wall: SystemTime) {
        match m {
            MavMessage::COMMAND_LONG(c) => self.accel.cal.on_command_long(c, now, wall),
            MavMessage::COMMAND_ACK(a) if addressed_to_gcs(a) => self.accel.cal.on_ack(a, now),
            MavMessage::STATUSTEXT(t) => {
                // Il testo finisce al primo NUL o riempie il campo.
                let len = t.text.iter().position(|&b| b == 0).unwrap_or(t.text.len());
                self.accel
                    .cal
                    .on_text(&String::from_utf8_lossy(&t.text[..len]), now);
            }
            MavMessage::RAW_IMU(_) | MavMessage::SCALED_IMU2(_) => {
                self.accel.on_imu(m, now);
                return;
            }
            _ => return,
        }
        self.accel.sync();
        self.refresh_accel(now);
    }

    /// Pacchetti persi: i salti nel numero di sequenza del bersaglio. Dopo più
    /// di 2 s di silenzio (un riavvio) la sequenza può ripartire da 0: non si
    /// conta come perdita.
    fn count_sequence(&mut self, sequence: u8, now: Instant) {
        let resumed = self
            .last_target_message
            .is_some_and(|t| now.duration_since(t) > RESUME_GAP);
        self.last_target_message = Some(now);
        let missing = match self.last_sequence {
            Some(last) if !resumed => sequence.wrapping_sub(last.wrapping_add(1)),
            _ => 0,
        };
        self.last_sequence = Some(sequence);
        self.sequence_gaps.push_back((now, u32::from(missing)));
    }

    /// Il giro dopo i messaggi già arrivati, all'istante che `clock` dà a
    /// smaltimento finito (un errore del trasporto chiude all'istante che dà
    /// quando lo si incontra; i test e il worker a passi lo danno virtuale). Con il worker in ritardo
    /// (un carico che lo tiene fermo qualche centinaio di ms) il giro e la coda
    /// sono pronti insieme e `select!` sceglie a caso: senza smaltire la coda,
    /// un giro decideva su quello che il worker aveva già letto, e non su quello
    /// che era arrivato. Il rinnovo dei motori fermava così un motore dicendo che
    /// la sua uscita non era al valore comandato in SERVO_OUTPUT_RAW, con in coda
    /// un SERVO_OUTPUT_RAW arrivato prima, al valore comandato (visto fino a
    /// 400 ms prima dello STOP); e la perdita del collegamento può contare un
    /// heartbeat già arrivato come mancante. Si smaltisce solo quello che c'è
    /// adesso: un flusso che non finisce non tiene fermo il giro.
    fn tick_after_arrived(&mut self, clock: impl Fn() -> Instant, wall: SystemTime) {
        if let Some(incoming) = self.link.as_ref().map(|l| l.incoming.clone()) {
            for _ in 0..incoming.len() {
                let Ok(m) = incoming.try_recv() else {
                    break;
                };
                self.on_incoming(m, clock(), wall);
                // Un errore del trasporto chiude o riapre il collegamento: la
                // coda di prima non è più sua.
                if !self
                    .link
                    .as_ref()
                    .is_some_and(|l| l.incoming.same_channel(&incoming))
                {
                    break;
                }
            }
        }
        // L'istante a smaltimento finito: le scadenze del giro non perdono il
        // tempo dello smaltimento, e nessun messaggio trattato è nel futuro.
        self.tick(clock());
    }

    /// Un elemento della coda del lettore: un messaggio, un rapporto della
    /// bussola o l'errore che chiude il trasporto.
    /// Un messaggio porta l'istante dell'arrivo; l'errore chiude a `now`.
    /// L'ora di sistema `wall` è quella del giro.
    fn on_incoming(&mut self, m: Incoming, now: Instant, wall: SystemTime) {
        match m {
            Ok((at, Frame::Message(h, m))) => self.on_message_at(&h, &m, at, wall),
            Ok((at, Frame::MagCalReport(h, payload))) => self.on_raw_report(&h, &payload, at, wall),
            Err(e) => self.on_closed(&e, now),
        }
    }

    /// Il giro periodico a `now`: i test lo chiamano con istanti virtuali.
    /// Il passaggio Connected -> Lost si decide per primo: le attese degli
    /// accelerometri (`tick_accel`) non vedono mai un «collegato» vecchio, e
    /// il silenzio delle richieste di un collegamento appena perso non conta.
    fn tick(&mut self, now: Instant) {
        if self.retry_at.is_some_and(|t| now >= t) {
            self.open(now);
        }
        // Anche senza messaggi dalla scheda i valori scadono, sull'orologio
        // monotono.
        if self.vehicle.expire(now) {
            self.vehicle_dirty = true;
        }
        let silent = self
            .last_heartbeat
            .is_some_and(|t| now.saturating_duration_since(t) > LOST_AFTER);
        if self.stats.state == LinkState::Connected && silent {
            self.stats.state = LinkState::Lost;
            self.on_lost(now);
            // UDP: la scheda può tornare da un altro indirizzo (il Pi
            // ripartito esce da un'altra porta), e può tornare un'altra
            // scheda: il primo heartbeat la sceglie di nuovo.
            self.follow(None);
            self.reacquire = true;
            self.params.mark_stale();
            self.params_dirty = true;
            self.collect_write_outcomes();
        }
        // Anche senza collegamento le attese degli accelerometri scadono.
        self.tick_accel(now);
        self.tick_mag(now);
        self.tick_motors(now);
        // Senza collegamento `tick` può non pubblicare: il buco peggiore
        // scade lo stesso.
        if self.link.is_none() && (self.manual.expire(now) || self.calib_dirty) {
            self.publish(now);
        }
        let Some(opened_at) = self.link.as_ref().map(|l| l.opened_at) else {
            // TCP senza collegamento (tentativo in corso o in attesa del
            // prossimo): le statistiche scadono.
            if self.is_tcp() {
                self.measure(now);
                self.publish(now);
            }
            return;
        };

        if now >= self.next_heartbeat {
            self.send_heartbeat(now);
        }
        if self.ack_deadline.is_some_and(|t| now >= t) {
            match (
                &self.stats.state,
                self.stats.target,
                self.vehicle.is_copter(),
            ) {
                // Il tipo del veicolo non è ancora noto: si aspetta il
                // prossimo heartbeat, e intanto la scadenza resta.
                // La scheda ha già accettato gli intervalli: l'ACK perso non
                // porta al ripiego, la richiesta torna `Intervals` e il
                // prossimo tentativo lo decide la sorveglianza.
                (LinkState::Connected, Some(_), _) if self.intervals_proven => {
                    self.ack_deadline = None;
                    self.stats.streams = StreamRequest::Intervals;
                }
                (LinkState::Connected, Some(_), None) => {}
                (LinkState::Connected, Some(target), Some(copter)) => {
                    self.ack_deadline = None;
                    self.fall_back(target, copter);
                }
                _ => self.ack_deadline = None,
            }
        }
        let hint_due = self.is_tcp() && now.duration_since(opened_at) >= TCP_HINT_AFTER;
        if self.stats.state == LinkState::WaitingForVehicle && hint_due {
            self.stats.hint = Some(TCP_SINGLE_CLIENT_HINT.to_string());
        }
        if self.stats.state == LinkState::Connected {
            self.expire_clock_check(now);
            self.watch_streams(now);
            self.retry_version(now);
            self.retry_rereads(now);
            self.poll_params(now);
        }
        self.measure(now);
        self.publish(now);
    }

    /// Reinvii e chiusure delle scritture, recupero dello scaricamento. Con
    /// una calibrazione in corso le scritture aperte si congelano prima:
    /// nessun reinvio, 1 s per la rilettura, poi `CalibrationInterrupted`.
    /// Vale per ogni sessione, anche per una ripresa da una richiesta della
    /// scheda, che non è passata dai controlli dell'avvio.
    fn poll_params(&mut self, now: Instant) {
        if self.accel.cal.busy().is_some()
            || self.mag.busy().is_some()
            || self.motors.busy().is_some()
        {
            self.params.freeze_for_calibration();
        }
        let before = self.params.state().clone();
        let requests = self.params.poll(now);
        // Anche senza richieste lo stato può cambiare (Running -> Incomplete
        // quando si rinuncia ai mancanti).
        if !requests.is_empty() || *self.params.state() != before {
            self.params_dirty = true;
        }
        for m in requests {
            self.send(&m);
        }
        self.collect_write_outcomes();
    }

    fn measure(&mut self, now: Instant) {
        while self
            .received
            .front()
            .is_some_and(|(t, _)| now.duration_since(*t) > RATE_WINDOW)
        {
            self.received.pop_front();
        }
        while self
            .sequence_gaps
            .front()
            .is_some_and(|(t, _)| now.duration_since(*t) > LOSS_WINDOW)
        {
            self.sequence_gaps.pop_front();
        }

        let window = RATE_WINDOW.as_secs_f32();
        let mut counts: BTreeMap<&'static str, u32> = BTreeMap::new();
        for (_, name) in &self.received {
            *counts.entry(name).or_default() += 1;
        }
        self.stats.msgs_per_sec = self.received.len() as f32 / window;
        self.stats.rate_by_msg = counts
            .into_iter()
            .map(|(name, n)| (name, n as f32 / window))
            .collect();

        let missing: u32 = self.sequence_gaps.iter().map(|(_, n)| n).sum();
        let expected = self.sequence_gaps.len() as u32 + missing;
        self.stats.loss_percent = if expected == 0 {
            0.0
        } else {
            missing as f32 * 100.0 / expected as f32
        };
        self.stats.heartbeat_age = self.last_heartbeat.map(|t| now.duration_since(t));
        self.stats.ignored_datagrams = self.link.as_ref().map_or(0, |l| l.transport.ignored());
        self.stats.board_ip = self.link.as_ref().and_then(|l| l.transport.board_ip());
    }

    /// Dice al trasporto quale scheda seguire (vedi `Transport::follow`).
    fn follow(&self, target: Option<(u8, u8)>) {
        if let Some(link) = &self.link {
            link.transport.follow(target);
        }
    }

    fn send_heartbeat(&mut self, now: Instant) {
        self.next_heartbeat = now + HEARTBEAT_PERIOD;
        self.send(&gcs_heartbeat());
    }

    /// A ogni ingresso in `Connected`: flussi di telemetria e versione del
    /// firmware, poi si aspetta l'ACK per decidere se serve il ripiego.
    ///
    /// Con la prova motori che ha alzato SERVO_OUTPUT_RAW il suo intervallo è
    /// quello della prova (`MotorCal::servo_rate`), non quello della base: la
    /// richiesta rimette le frequenze giuste anche a prova in corso.
    fn request_streams(&mut self, now: Instant) {
        if self.request_intervals(now) {
            self.ask_version(now);
        }
    }

    /// I comandi di intervallo di tutti i flussi, poi l'attesa dell'ACK.
    /// `false` senza una scheda seguita.
    fn request_intervals(&mut self, now: Instant) -> bool {
        let Some(target) = self.stats.target else {
            return false;
        };
        let overrides: Vec<(u32, f32)> = self.motors.servo_rate().into_iter().collect();
        for m in streams::interval_commands_with(target, &overrides) {
            self.send(&m);
        }
        self.ack_deadline = Some(now + ACK_WAIT);
        self.stats.streams = StreamRequest::Waiting;
        self.watch.asked(now);
        true
    }

    /// Chiede AUTOPILOT_VERSION, con i nuovi tentativi da `now` (vedi
    /// `retry_version`). I tentativi in corso ricominciano da capo: chi non
    /// vuole fermare il loro conto (`version_unanswered`) usa
    /// `ask_version_once`.
    fn ask_version(&mut self, now: Instant) {
        let Some(target) = self.stats.target else {
            return;
        };
        self.send(&streams::version_request(target));
        self.version_retry = Some((now + VERSION_RETRIES[0], 1));
    }

    /// Chiede AUTOPILOT_VERSION se non ci sono già tentativi in corso: quelli
    /// la chiedono da sé, e il loro conto verso `version_unanswered` non
    /// riparte.
    fn ask_version_once(&mut self, now: Instant) {
        if self.version_retry.is_none() {
            self.ask_version(now);
        }
    }

    /// La sorveglianza dei flussi (`stream_watch`), a ogni giro collegato: solo
    /// con l'heartbeat fresco (al più `RESUME_GAP`: oltre, la ripresa chiede
    /// i flussi da sé), con la richiesta dei flussi già risposta o ripiegata, e
    /// fuori dal silenzio della prova al banco, dove niente partirebbe.
    fn watch_streams(&mut self, now: Instant) {
        let fresh = self
            .last_heartbeat
            .is_some_and(|t| now.saturating_duration_since(t) <= RESUME_GAP);
        let answered = !matches!(
            self.stats.streams,
            StreamRequest::None | StreamRequest::Waiting
        );
        if !fresh || !answered || self.silenced() {
            return;
        }
        // Solo gli intervalli: la versione la chiede la fine dell'episodio,
        // quando un riavvio può essersi rivelato, e i suoi tentativi in corso
        // non ripartono a ogni richiesta.
        if self.watch.due(now) == Some(WatchAction::Ask) {
            self.request_intervals(now);
        }
    }

    /// Nessun ACK ai comandi di intervallo entro 2 s, da una scheda che non li
    /// ha mai accettati: la richiesta vecchia, solo se l'heartbeat dichiara un
    /// veicolo di ArduCopter (`copter`; vedi `StreamRequest`).
    fn fall_back(&mut self, target: (u8, u8), copter: bool) {
        if copter {
            self.send(&streams::legacy_stream_request(target));
            self.stats.streams = StreamRequest::Legacy;
        } else {
            self.stats.streams = StreamRequest::Unanswered;
        }
    }

    /// Nessun AUTOPILOT_VERSION arrivato dall'ultima richiesta: si chiede di
    /// nuovo, alle scadenze di `VERSION_RETRIES`, e poi ogni ultima attesa. A
    /// fermare i tentativi è solo una risposta nuova (`on_message_at` toglie
    /// `version_retry`), non la versione già nota. Quando scade l'attesa
    /// dopo l'ultima richiesta in programma (`VERSION_REQUESTS`), la scheda
    /// non risponde (`LinkStats::version_unanswered`).
    fn retry_version(&mut self, now: Instant) {
        let (Some((due, sent)), Some(target)) = (self.version_retry, self.stats.target) else {
            return;
        };
        if now < due {
            return;
        }
        if sent >= VERSION_REQUESTS {
            self.stats.version_unanswered = true;
            // Un riavvio tenuto non aspetta per sempre: senza la versione non
            // si dimostra che è la stessa scheda, e si conta come un'altra
            // (la regola di `note_board` per un UID non dimostrato). Le
            // sessioni di calibrazione finiscono interrotte («ripartita o è
            // un'altra»), e niente di prima si applica. Solo a scheda
            // disarmata: con la scheda armata il flusso del pilota non si
            // taglia per questa regola (un flusso attivo continua senza
            // identità), e si decide al disarmo, alla prossima richiesta, o
            // alla versione.
            if !self.vehicle.armed {
                if let Some(since) = self.held_reboot.take() {
                    self.count_as_another(now, since);
                }
            }
        }
        self.send(&streams::version_request(target));
        // Dopo la richiesta `sent + 1`, l'attesa `sent` (contando da 0), al
        // più l'ultima.
        let wait = VERSION_RETRIES[sent.min(VERSION_RETRIES.len() - 1)];
        self.version_retry = Some((now + wait, sent + 1));
    }

    /// Avvia (o riavvia) lo scaricamento dei parametri. Le riletture in
    /// attesa (`rereads`) non servono più: arriva tutto l'elenco.
    fn start_params(&mut self, now: Instant) {
        self.rereads.clear();
        self.reread_at = None;
        for m in self.params.start_download(now) {
            self.send(&m);
        }
        self.params_dirty = true;
    }

    /// `true` se il messaggio è passato al trasporto senza errori.
    fn send(&mut self, m: &MavMessage) -> bool {
        // «Silenzia tutto» della prova al banco: non parte niente, HEARTBEAT
        // compreso.
        if self.silenced() {
            return false;
        }
        self.transmit(m)
    }

    /// Un messaggio dei motori: lo STOP parte anche nel silenzio della prova
    /// al banco, come «Spegni i motori», perché una prova in corso non si
    /// ferma in nessun altro modo prima del suo timeout; il resto come
    /// `send`.
    fn send_motor(&mut self, m: &MavMessage) -> bool {
        if motors::is_stop(m) {
            self.transmit(m)
        } else {
            self.send(m)
        }
    }

    /// L'invio sul trasporto, senza il controllo del silenzio.
    fn transmit(&mut self, m: &MavMessage) -> bool {
        let Some(link) = &self.link else {
            return false;
        };
        let header = MavHeader {
            system_id: GCS_SYSTEM_ID,
            component_id: GCS_COMPONENT_ID,
            sequence: self.sequence,
        };
        self.sequence = self.sequence.wrapping_add(1);
        // Un errore di invio non chiude niente: una chiusura vera la segnala il
        // thread che riceve. In TCP una scheda che non legge fa scadere l'invio
        // dopo 1 s. In udpin, prima del primo pacchetto ricevuto, l'invio non
        // parte: non c'è ancora a chi mandare. Chi deve contare gli invii veri
        // (MANUAL_CONTROL) guarda l'esito.
        link.transport.send(&header, m).is_ok()
    }

    /// Copia lo stato in `Shared` a `now`.
    fn publish(&mut self, now: Instant) {
        // Si copia solo quello che è cambiato (il giro pubblica ogni 50 ms:
        // i messaggi veloci non costano una copia ciascuno, e 1000 parametri
        // nemmeno). Le copie si fanno prima di prendere il lock, e le versioni
        // vecchie si buttano dopo averlo lasciato: chi legge, e `Gcs::send`,
        // aspettano solo gli scambi.
        self.stats.identity_confirmed = self.identity_confirmed();
        self.stats.reboot_unconfirmed = self.held_reboot.is_some();
        self.stats.clock_unchecked = self.clock_check.is_some();
        self.stats.streams_silent = self.watch.silent();
        let link = self.stats.clone();
        self.manual.expire(now);
        let manual = self.manual.stats().clone();
        let mute = self.silence.map(|s| s.kind);
        let silence_end = self.silence_end;
        let kill_unconfirmed = self.kill_unconfirmed;
        self.manual_unpublished = false;
        let commands = std::mem::take(&mut self.commands_dirty).then(|| self.commands.records());
        let vehicle = std::mem::take(&mut self.vehicle_dirty).then(|| self.vehicle.clone());
        let params = std::mem::take(&mut self.params_dirty).then(|| self.params.clone());
        let write_log = std::mem::take(&mut self.write_log_dirty)
            .then(|| (self.write_log.clone(), self.write_count));
        let reboot_due =
            std::mem::take(&mut self.reboot_due_dirty).then(|| self.reboot_due.clone());
        let calib = std::mem::take(&mut self.calib_dirty).then(|| self.calib.clone());
        let mut shared = write(&self.shared);
        // `Gcs::send` mostra già lo stato di un comando che il worker non ha
        // ancora eseguito: quello di adesso è più vecchio e non lo copre.
        if shared.link_generation <= self.generation {
            shared.link = link;
            shared.link_generation = self.generation;
        }
        shared.manual = manual;
        shared.mute = mute;
        shared.silence_end = silence_end;
        shared.kill_unconfirmed = kill_unconfirmed;
        let replaced = (
            commands.map(|c| std::mem::replace(&mut shared.commands, c)),
            vehicle.map(|v| std::mem::replace(&mut shared.vehicle, v)),
            params.map(|p| std::mem::replace(&mut shared.params, p)),
            write_log.map(|(w, count)| {
                shared.write_count = count;
                std::mem::replace(&mut shared.write_log, w)
            }),
            calib.map(|c| std::mem::replace(&mut shared.calib, c)),
            reboot_due.map(|r| std::mem::replace(&mut shared.reboot_due, r)),
        );
        drop(shared);
        drop(replaced);
        self.dirty = true;
    }

    fn notify(&mut self, now: Instant) {
        let due = self
            .last_update
            .is_none_or(|t| now.duration_since(t) >= MIN_UPDATE_INTERVAL);
        if self.dirty && due {
            self.dirty = false;
            self.last_update = Some(now);
            (self.on_update)();
        }
    }

    /// L'ultimo heartbeat della scheda seguita, sui due orologi (si scrivono
    /// insieme).
    fn last_beat(&self) -> Option<(Instant, SystemTime)> {
        self.last_heartbeat.zip(self.last_heartbeat_wall)
    }

    /// L'identità della scheda seguita è dimostrata: all'ultimo heartbeat l'UID
    /// era noto (`uid_proven`), la scheda di adesso l'ha confermato, e dopo un
    /// ritorno anche il suo orologio è verificato (`clock_check`) e non c'è un
    /// riavvio in attesa della versione (`held_reboot`). È il fatto che lascia
    /// passare le scritture, le partenze e i comandi legati a una sessione
    /// («Accetta», conferma della posa), e si pubblica come
    /// `LinkStats::identity_confirmed`. Arresti, kill e Disarm non lo chiedono.
    fn identity_confirmed(&self) -> bool {
        self.uid_proven
            && self.stats.board.is_some_and(|b| b.uid != BoardUid::Unknown)
            && self.clock_check.is_none()
            && self.held_reboot.is_none()
    }
}

/// Il panico del worker: prima che il collegamento si chiuda, lo STOP dei
/// motori se una prova può essere in corso (`stop_motors_now`), senza
/// contare solo sul timeout della scheda (2 s per un comando tenuto).
/// Alla chiusura normale lo STOP è già partito (`on_shutdown`).
impl Drop for Worker {
    fn drop(&mut self) {
        if thread::panicking() {
            self.stop_motors_now();
        }
    }
}

/// L'interruzione degli heartbeat fra l'ultimo heartbeat `lost` e il ritorno
/// `back`, ognuno sui due orologi come preso all'arrivo: le scelte con
/// l'orologio monotono, le ore di sistema solo da mostrare. `kind` dice da dove
/// viene (ripresa corta o dopo `Lost`/riapertura). Un ritorno mai prima della
/// perdita, né alla stessa ora: quando mancano solo gli heartbeat (gli altri
/// messaggi arrivano, e `back_at` resta quello di un silenzio di prima, o è
/// proprio l'ultimo heartbeat, come al primo heartbeat dopo una riapertura) il
/// ritorno è il messaggio di adesso, `now`, e l'interruzione è
/// `GapKind::HeartbeatsOnly`, anche passata da `Lost`. Un silenzio vero dopo
/// l'ultimo heartbeat sposta `back_at` più avanti, quindi l'uguaglianza vuol
/// dire "nessun silenzio da allora".
fn gap(
    lost: (Instant, SystemTime),
    back: (Instant, SystemTime),
    now: (Instant, SystemTime),
    kind: GapKind,
) -> LinkGap {
    let (back, kind) = if back.0 <= lost.0 {
        (now, GapKind::HeartbeatsOnly)
    } else {
        (back, kind)
    };
    LinkGap {
        lost_at: lost.1,
        lost_seen: lost.0,
        back_at: back.1,
        back_seen: back.0,
        kind,
        confirmed: false,
    }
}

/// Il thread che riceve: passa tutto al worker fino al primo errore, che è
/// anche quello che segue `close`. Quello che arriva dopo `close` finisce nel
/// canale del collegamento che si sta chiudendo, che nessuno legge più.
fn spawn_reader(spawn: Spawn, t: Arc<dyn Transport>, tx: Sender<Incoming>) -> io::Result<Feed> {
    spawn(
        "gc-recv",
        Box::new(move || loop {
            let received = t.recv_frame().map(|f| (Instant::now(), f));
            let closed = received.is_err();
            if tx.send(received).is_err() || closed {
                return;
            }
        }),
    )
    .map(Feed::Thread)
}

/// Riconosce il riavvio della scheda dal suo orologio, il `time_boot_ms` di
/// ATTITUDE, SCALED_IMU2, SCALED_PRESSURE e SCALED_PRESSURE2, seguito per
/// ogni messaggio. Un valore più di `REORDER_MARGIN_MS` sotto il massimo
/// visto è solo un candidato (un pacchetto arrivato in ritardo): il riavvio è
/// confermato se anche il valore dopo, dello stesso messaggio, resta così
/// sotto quel massimo, ed è scartato se torna vicino al massimo o sopra.
/// Costa un messaggio di ritardo. Un valore entro il margine sotto il
/// massimo è un pacchetto fuori ordine della stessa accensione. Dopo 49,7
/// giorni di accensione il contatore a 32 bit ricomincia da 0: un valore
/// sotto `WRAP_MARGIN_MS` dopo un massimo a meno di `WRAP_MARGIN_MS` dalla
/// fine è la stessa accensione, non un riavvio (che interromperebbe
/// calibrazioni e sessione di volo). Il residuo: un riavvio vero nell'ultimo
/// minuto prima dei 49,7 giorni non si vede.
#[derive(Default)]
struct BootClock {
    by_message: BTreeMap<&'static str, BootTime>,
}

#[derive(Clone, Copy)]
struct BootTime {
    max: u32,
    /// L'ultimo valore era sotto `max`: l'arrivo del primo dei valori sotto,
    /// sull'orologio monotono.
    behind_since: Option<Instant>,
}

/// Quello che dice un `time_boot_ms` confrontato con l'orologio seguito.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ClockReading {
    /// La stessa accensione: il valore è al massimo o sopra, entro
    /// `REORDER_MARGIN_MS` sotto, o il contatore che ricomincia.
    Same,
    /// Non si può dire ancora: il primo valore di questo messaggio, o un
    /// candidato di riavvio.
    Unsure,
    /// Il riavvio è confermato, con l'arrivo del primo segno del nuovo
    /// avvio.
    Restarted(Instant),
}

impl BootClock {
    /// Il `time_boot_ms` di `m`, arrivato a `now`, confrontato con
    /// l'orologio seguito; `None` per un messaggio senza. Quando conferma un
    /// riavvio dà l'arrivo del primo segno del nuovo avvio, il primo valore
    /// sotto il massimo fra tutti i messaggi ancora indietro, ma non più di
    /// `SIGN_SPAN` prima del candidato del messaggio che conferma: un
    /// messaggio che ha mandato un valore sotto e poi ha smesso non sposta
    /// indietro il segno di un riavvio venuto molto dopo. Da lì si segue
    /// l'orologio nuovo.
    fn observe(&mut self, m: &MavMessage, now: Instant) -> Option<ClockReading> {
        let t = time_boot_ms(m)?;
        let fresh = BootTime {
            max: t,
            behind_since: None,
        };
        let name = m.message_name();
        let Some(seen) = self.by_message.get_mut(name) else {
            self.by_message.insert(name, fresh);
            return Some(ClockReading::Unsure);
        };
        let wrapped = seen.max > u32::MAX - WRAP_MARGIN_MS && t < WRAP_MARGIN_MS;
        if t >= seen.max || wrapped {
            *seen = fresh;
            return Some(ClockReading::Same);
        }
        if t.saturating_add(REORDER_MARGIN_MS) >= seen.max {
            // Un pacchetto fuori ordine: il massimo resta, e un candidato
            // aperto cade come con un valore al massimo.
            seen.behind_since = None;
            return Some(ClockReading::Same);
        }
        let Some(own) = seen.behind_since else {
            seen.behind_since = Some(now);
            return Some(ClockReading::Unsure);
        };
        let first = self
            .by_message
            .values()
            .filter_map(|b| b.behind_since)
            .filter(|at| own.saturating_duration_since(*at) <= SIGN_SPAN)
            .min()
            .unwrap_or(own);
        // Gli altri messaggi hanno ancora i valori di prima del riavvio.
        self.by_message.clear();
        self.by_message.insert(name, fresh);
        Some(ClockReading::Restarted(first))
    }

    /// Un candidato di riavvio è aperto: il prossimo valore del suo
    /// messaggio lo decide.
    fn pending(&self) -> bool {
        self.by_message.values().any(|b| b.behind_since.is_some())
    }

    fn is_empty(&self) -> bool {
        self.by_message.is_empty()
    }

    fn clear(&mut self) {
        self.by_message.clear();
    }
}

fn time_boot_ms(m: &MavMessage) -> Option<u32> {
    match m {
        MavMessage::ATTITUDE(a) => Some(a.time_boot_ms),
        MavMessage::SCALED_IMU2(i) => Some(i.time_boot_ms),
        MavMessage::SCALED_PRESSURE(p) => Some(p.time_boot_ms),
        MavMessage::SCALED_PRESSURE2(p) => Some(p.time_boot_ms),
        _ => None,
    }
}

fn is_autopilot_heartbeat(m: &MavMessage) -> bool {
    matches!(m, MavMessage::HEARTBEAT(hb) if hb.autopilot == MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA)
}

fn gcs_heartbeat() -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype: MavType::MAV_TYPE_GCS,
        autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
        base_mode: MavModeFlag::empty(),
        system_status: MavState::MAV_STATE_ACTIVE,
        ..HEARTBEAT_DATA::DEFAULT
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::pose::AccelPose;
    use crate::calib::accel::{AccelOutcome, AccelPhase};
    use crate::calib::Refusal;
    use crate::params::Download;
    use mavlink::dialects::ardupilotmega::{
        MavParamType, COMMAND_ACK_DATA, COMMAND_LONG_DATA, PARAM_VALUE_DATA, RAW_IMU_DATA,
        SCALED_IMU2_DATA, STATUSTEXT_DATA,
    };
    use mavlink::types::CharArray;

    impl Worker {
        /// Un messaggio arrivato a `now`, con l'ora di sistema di adesso.
        pub(super) fn on_message(&mut self, h: &MavHeader, m: &MavMessage, now: Instant) {
            self.on_message_at(h, m, now, SystemTime::now());
        }
    }

    // Le finestre delle frequenze (2 s) e delle perdite (10 s) con istanti
    // virtuali: il risultato non dipende da quando il test legge.

    #[test]
    fn measure_counts_rates_and_loss_in_their_windows() {
        let mut w = Worker::new(
            Arc::new(RwLock::new(Shared::default())),
            Box::new(|| {}),
            Instant::now(),
        );
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        // Le sequenze 0..=99 in un secondo, senza le 10 che finiscono per 5.
        for seq in 0u8..=99 {
            if seq % 10 == 5 {
                continue;
            }
            let t = at(u64::from(seq) * 10);
            w.received.push_back((t, "HEARTBEAT"));
            w.count_sequence(seq, t);
        }
        // 90 messaggi nella finestra di 2 s: 45 al secondo; 10 mancanti su 100.
        w.measure(at(1000));
        assert_eq!(w.stats.msgs_per_sec, 45.0);
        assert_eq!(w.stats.rate_by_msg.get("HEARTBEAT"), Some(&45.0));
        assert!((w.stats.loss_percent - 10.0).abs() < 1e-3);
        // Oltre i 2 s le frequenze scadono; le perdite restano 10 s.
        w.measure(at(3000));
        assert_eq!(w.stats.msgs_per_sec, 0.0);
        assert!(w.stats.rate_by_msg.is_empty());
        assert!((w.stats.loss_percent - 10.0).abs() < 1e-3);
        w.measure(at(11_000));
        assert_eq!(w.stats.loss_percent, 0.0);
    }

    // Le regole delle calibrazioni che dipendono dallo stato del collegamento,
    // sul worker senza trasporto: gli invii non partono.

    fn worker() -> Worker {
        Worker::new(
            Arc::new(RwLock::new(Shared::default())),
            Box::new(|| {}),
            Instant::now(),
        )
    }

    /// Lo stato pubblicato.
    fn read(shared: &RwLock<Shared>) -> std::sync::RwLockReadGuard<'_, Shared> {
        shared.read().unwrap()
    }

    fn autopilot_heartbeat() -> (MavHeader, MavMessage) {
        let header = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        let m = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            // Disarmata: il valore predefinito è MAV_MODE_FLAG_SAFETY_ARMED.
            base_mode: MavModeFlag::empty(),
            ..HEARTBEAT_DATA::DEFAULT
        });
        (header, m)
    }

    /// L'ultimo rifiuto registrato dal worker.
    fn last_error(w: &Worker) -> Option<CalError> {
        w.calib.refusals.back().map(|r| r.error.clone())
    }

    /// Il worker collegato alla scheda (1, 1) disarmata, all'istante del suo
    /// heartbeat, con l'identità dimostrata (AUTOPILOT_VERSION con l'UID e un
    /// heartbeat dopo, come vuole `write_param`) e lo scaricamento dei
    /// parametri `params` completo; senza parametri lo scaricamento resta in
    /// corso. Con il worker torna il capo della scheda, che tiene aperto il
    /// trasporto in memoria.
    fn ready_worker(params: &[(&str, f32)]) -> (Worker, Instant, Arc<dyn Transport>) {
        let (gcs_end, board) = transport::memory_pair();
        let mut w = worker();
        let t0 = Instant::now();
        w.attach(gcs_end, t0);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &heartbeat, t0);
        w.on_message(&header, &version(7), t0);
        w.on_message(&header, &heartbeat, t0);
        assert!(w.identity_confirmed());
        let count = u16::try_from(params.len()).unwrap();
        for (index, (name, value)) in (0u16..).zip(params) {
            let v = PARAM_VALUE_DATA {
                param_value: *value,
                param_count: count,
                param_index: index,
                param_id: CharArray::from(*name),
                param_type: MavParamType::MAV_PARAM_TYPE_INT8,
            };
            w.on_message(&header, &MavMessage::PARAM_VALUE(v), t0);
        }
        (w, t0, board)
    }

    #[test]
    fn props_confirmation_needs_a_live_link() {
        let mut w = worker();
        let now = Instant::now();
        w.on_calib(CalRequest::PropsRemoved(true), now, SystemTime::now());
        assert!(!w.calib.props_removed, "confermate senza collegamento");
        assert_eq!(last_error(&w), Some(CalError::NotConnected));
        // Il ritiro non è un rifiuto.
        w.on_calib(CalRequest::PropsRemoved(false), now, SystemTime::now());
        assert_eq!(w.calib.refusals.len(), 1);
        w.stats.state = LinkState::Connected;
        w.on_calib(CalRequest::PropsRemoved(true), now, SystemTime::now());
        assert!(w.calib.props_removed);
        assert!(read(&w.shared).calib.props_removed, "non pubblicate");
        w.on_calib(CalRequest::PropsRemoved(false), now, SystemTime::now());
        assert!(!w.calib.props_removed);
        assert_eq!(w.calib.refusals.len(), 1);
        // Con la scheda armata la conferma non vale (revisione A del task 18, I2).
        w.vehicle.armed = true;
        w.on_calib(CalRequest::PropsRemoved(true), now, SystemTime::now());
        assert!(!w.calib.props_removed, "confermate a scheda armata");
        assert_eq!(last_error(&w), Some(CalError::Armed));
    }

    #[test]
    fn reboot_always_needs_props() {
        // Qualunque valore di ESC_CALIBRATION, anche 0 (avvio normale), 9
        // (disattivata) o nessuno: il valore letto non è una garanzia.
        let cases: [&[(&str, f32)]; 5] = [
            &[("ESC_CALIBRATION", 0.0)],
            &[("ESC_CALIBRATION", 9.0)],
            &[("ESC_CALIBRATION", 3.0)],
            &[("FRAME_CLASS", 1.0)],
            &[],
        ];
        for params in cases {
            let (mut w, t0, _board) = ready_worker(params);
            w.on_calib(CalRequest::Reboot, t0, SystemTime::now());
            assert_eq!(
                last_error(&w),
                Some(CalError::PropsNeededForReboot),
                "{params:?}"
            );
            assert_eq!(w.calib.reboot.sent_at, None, "{params:?}");
            w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
            w.on_calib(CalRequest::Reboot, t0, SystemTime::now());
            assert_eq!(w.calib.reboot.sent_at, Some(t0), "{params:?}");
            assert_eq!(w.calib.refusals.len(), 1, "{params:?}");
        }
    }

    #[test]
    fn reboot_not_sent_is_refused_not_tracked() {
        // Il silenzio della prova al banco ferma anche il riavvio, passati
        // i controlli (eliche comprese).
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_bench_mute(Mute::All, t0);
        w.on_calib(CalRequest::Reboot, t0, SystemTime::now());
        assert_eq!(last_error(&w), Some(CalError::NotSent));
        assert_eq!(w.calib.reboot, RebootTrack::default());
        // Il trasporto che rifiuta gli invii: lo stesso rifiuto.
        let (mut w, t0, board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        drop(board);
        w.on_calib(CalRequest::Reboot, t0, SystemTime::now());
        assert_eq!(last_error(&w), Some(CalError::NotSent));
        assert_eq!(w.calib.reboot, RebootTrack::default());
        assert_eq!(read(&w.shared).calib.refusals.len(), 1, "non pubblicato");
    }

    #[test]
    fn reboot_checks_link_heartbeat_and_arming_before_props() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.stats.state = LinkState::Lost;
        w.on_calib(CalRequest::Reboot, t0, SystemTime::now());
        assert_eq!(last_error(&w), Some(CalError::NotConnected));
        w.stats.state = LinkState::Connected;
        w.vehicle.armed = true;
        w.on_calib(CalRequest::Reboot, t0, SystemTime::now());
        assert_eq!(last_error(&w), Some(CalError::Armed));
        w.vehicle.armed = false;
        w.on_calib(
            CalRequest::Reboot,
            t0 + Duration::from_millis(2100),
            SystemTime::now(),
        );
        assert_eq!(last_error(&w), Some(CalError::NoFreshHeartbeat));
        assert_eq!(w.calib.reboot.sent_at, None);
    }

    #[test]
    fn a_timed_out_write_and_an_empty_download_leave_the_value_unknown() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        // La scrittura di 3 resta senza risposta: la scheda può averla
        // applicata, l'elenco ha ancora 0.
        w.write_param("ESC_CALIBRATION", 3.0, t0);
        let mut t = t0;
        for _ in 0..4 {
            t += Duration::from_millis(1000);
            w.params.on_heartbeat(t, false);
            w.params.poll(t);
        }
        w.collect_write_outcomes();
        assert_eq!(
            w.write_log.back(),
            Some(&("ESC_CALIBRATION".to_string(), Ok(WriteOutcome::Timeout)))
        );
        // Lo scaricamento riparte e non arriva niente: i giri di recupero
        // finiscono.
        w.start_params(t);
        for _ in 0..4 {
            t += Duration::from_millis(1600);
            w.params.on_heartbeat(t, false);
            w.params.poll(t);
        }
        assert_eq!(
            *w.params.state(),
            Download::Incomplete {
                received: 0,
                total: 0
            }
        );
        // L'elenco di prima non resta come se fosse letto adesso.
        assert_eq!(w.params.get("ESC_CALIBRATION"), None);
        assert_eq!(w.params.settled("ESC_CALIBRATION"), None);
    }

    /// `ESC_CALIBRATION` = `v` dalla scheda: rilettura (indice 65535) o voce
    /// `index` di un elenco di una voce.
    fn esc_value(v: f32, index: u16) -> MavMessage {
        MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_value: v,
            param_count: 1,
            param_index: index,
            param_id: CharArray::from("ESC_CALIBRATION"),
            param_type: MavParamType::MAV_PARAM_TYPE_INT8,
        })
    }

    /// La scrittura di `ESC_CALIBRATION` = `v`, mandata 4 volte senza
    /// risposta: chiusa con `Timeout`. Restituisce l'ultimo istante.
    fn write_without_reply(w: &mut Worker, v: f32, from: Instant) -> Instant {
        w.write_param("ESC_CALIBRATION", v, from);
        let mut t = from;
        for _ in 0..4 {
            t += Duration::from_millis(1000);
            w.params.on_heartbeat(t, false);
            w.params.poll(t);
        }
        t
    }

    #[test]
    fn duplicate_late_replies_do_not_let_a_stale_0_through() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 1.0)]);
        let (header, _) = autopilot_heartbeat();
        let readback = |v: f32| esc_value(v, u16::MAX);
        // A (0) mandata 4 volte, chiusa senza risposta.
        let t = write_without_reply(&mut w, 0.0, t0);
        // B (3) parte; arrivano due copie della risposta ad A.
        w.write_param("ESC_CALIBRATION", 3.0, t);
        w.on_message(&header, &readback(0.0), t);
        w.on_message(&header, &readback(0.0), t);
        assert_eq!(
            w.params.pending().collect::<Vec<_>>(),
            ["ESC_CALIBRATION"],
            "B chiusa da una copia della risposta ad A"
        );
        assert_eq!(w.params.settled("ESC_CALIBRATION"), None);
    }

    #[test]
    fn a_late_copy_after_the_newer_write_makes_the_value_uncertain() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 1.0)]);
        let (header, _) = autopilot_heartbeat();
        // A (0) chiusa senza risposta.
        let t = write_without_reply(&mut w, 0.0, t0);
        // B (3) confermata.
        w.write_param("ESC_CALIBRATION", 3.0, t);
        w.on_message(&header, &esc_value(3.0, u16::MAX), t);
        assert_eq!(w.params.pending().count(), 0);
        assert_eq!(w.params.settled("ESC_CALIBRATION"), Some(3.0));
        // La copia della risposta ad A arriva dopo, fuori ordine: il valore
        // della scheda non è più noto.
        w.on_message(&header, &esc_value(0.0, u16::MAX), t);
        assert_eq!(w.params.settled("ESC_CALIBRATION"), None);
        // Uno scaricamento nuovo legge 3: il valore è di nuovo noto.
        w.start_params(t);
        w.on_message(&header, &esc_value(3.0, 0), t);
        assert_eq!(*w.params.state(), Download::Complete);
        assert_eq!(w.params.settled("ESC_CALIBRATION"), Some(3.0));
    }

    #[test]
    fn a_copy_equal_to_a_timed_out_rewrite_of_a_superseded_value_is_uncertain() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 1.0)]);
        let (header, _) = autopilot_heartbeat();
        // A (0) senza risposta; B (3) confermata: lo 0 è superato.
        let t = write_without_reply(&mut w, 0.0, t0);
        w.write_param("ESC_CALIBRATION", 3.0, t);
        w.on_message(&header, &esc_value(3.0, u16::MAX), t);
        // C (0) non arriva alla scheda, che tiene 3: chiude senza risposta.
        let t = write_without_reply(&mut w, 0.0, t);
        // La copia di A (0) è uguale al valore di C, ma non dice che C è
        // arrivata.
        w.on_message(&header, &esc_value(0.0, u16::MAX), t);
        assert_eq!(w.params.settled("ESC_CALIBRATION"), None);
        // Uno scaricamento nuovo legge 3.
        w.start_params(t);
        w.on_message(&header, &esc_value(3.0, 0), t);
        assert_eq!(w.params.settled("ESC_CALIBRATION"), Some(3.0));
    }

    #[test]
    fn a_list_value_equal_to_a_superseded_value_in_the_same_download_is_uncertain() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 1.0)]);
        let (header, _) = autopilot_heartbeat();
        // A (0) chiude senza risposta durante uno scaricamento che non ha
        // ancora mandato il nome; poi la scheda rilegge 3 (un altro client):
        // lo 0 è superato.
        w.write_param("ESC_CALIBRATION", 0.0, t0);
        w.start_params(t0);
        let mut t = t0;
        for _ in 0..4 {
            t += Duration::from_millis(1000);
            w.params.on_heartbeat(t, false);
            w.params.poll(t);
        }
        w.on_message(&header, &esc_value(3.0, u16::MAX), t);
        // Il valore dell'elenco (0) può essere di prima di B.
        w.on_message(&header, &esc_value(0.0, 0), t);
        assert_eq!(*w.params.state(), Download::Complete);
        assert_eq!(w.params.settled("ESC_CALIBRATION"), None);
        // Lo scaricamento dopo lo rende noto.
        w.start_params(t);
        w.on_message(&header, &esc_value(3.0, 0), t);
        assert_eq!(w.params.settled("ESC_CALIBRATION"), Some(3.0));
    }

    /// `Disconnect` e `Connect` cambiano il segno dei riavvii anche quando era
    /// 0: l'andamento della temperatura di una scheda non passa alla prossima.
    #[test]
    fn connect_and_disconnect_change_the_restart_epoch() {
        let mut w = worker();
        assert_eq!(w.calib.accel.restart_epoch, 0);
        w.reset(LinkState::Disconnected, Instant::now());
        assert_eq!(read(&w.shared).calib.accel.restart_epoch, 1);
        w.reset(LinkState::Connecting, Instant::now());
        assert_eq!(read(&w.shared).calib.accel.restart_epoch, 2);
    }

    #[test]
    fn connect_disconnect_and_failure_drop_props_and_forget_the_reboot() {
        let failed = LinkState::Failed(LinkError::Other("prova".into()));
        for state in [LinkState::Disconnected, LinkState::Connecting, failed] {
            let mut w = worker();
            w.stats.state = LinkState::Connected;
            w.calib.props_removed = true;
            w.calib.reboot.sent_at = Some(Instant::now());
            w.reset(state.clone(), Instant::now());
            assert!(!w.calib.props_removed, "{state:?}");
            assert_eq!(w.calib.reboot, RebootTrack::default(), "{state:?}");
            assert!(!read(&w.shared).calib.props_removed, "{state:?}");
        }
    }

    #[test]
    fn reboot_refused_without_a_link() {
        let mut w = worker();
        let now = Instant::now();
        w.on_calib(CalRequest::Reboot, now, SystemTime::now());
        let last = |s: &CalState| s.refusals.back().cloned();
        let refused = Some(Refusal {
            at: now,
            error: CalError::NotConnected,
        });
        assert_eq!(last(&w.calib), refused);
        assert_eq!(w.calib.reboot.sent_at, None);
        // Senza collegamento il giro non pubblica: il rifiuto si vede lo
        // stesso.
        assert_eq!(last(&read(&w.shared).calib), refused);
    }

    #[test]
    fn readiness_takes_the_heartbeat_age_of_the_worker() {
        let mut w = worker();
        let t0 = Instant::now();
        w.stats.state = LinkState::Connected;
        w.last_heartbeat = Some(t0);
        // Quella pubblicata è dell'ultima misura: qui vecchia.
        w.stats.heartbeat_age = Some(Duration::ZERO);
        w.vehicle.armed = true;
        w.calib.props_removed = true;
        let later = t0 + Duration::from_millis(2100);
        assert_eq!(
            w.readiness(later),
            Readiness {
                connected: true,
                identity_confirmed: false,
                heartbeat_age: Some(Duration::from_millis(2100)),
                armed: true,
                props_removed: true,
                writes_open: false,
                pilot_stream: false,
            }
        );
        // L'identità è quella del worker: dimostrata con la versione e un
        // heartbeat dopo.
        let (w, t0, _board) = ready_worker(&[]);
        assert!(w.readiness(t0).identity_confirmed);
    }

    /// Il worker pronto in `Pose { Level }` a `t0`: eliche confermate, avvio
    /// partito, ACK e richiesta della posa in piano, livella confermata.
    fn worker_in_level_pose(w: &mut Worker, t0: Instant) {
        let (header, _) = autopilot_heartbeat();
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Accel(AccelRequest::Start),
            t0,
            SystemTime::now(),
        );
        let ack = MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            result: MavResult::MAV_RESULT_ACCEPTED,
            ..COMMAND_ACK_DATA::DEFAULT
        });
        w.on_message(&header, &ack, t0);
        w.on_message(&header, &pose_request(1.0), t0);
        w.on_calib(
            CalRequest::Accel(AccelRequest::SetLevelChecked(true)),
            t0,
            SystemTime::now(),
        );
        assert!(matches!(
            w.calib.accel.phase,
            AccelPhase::Pose {
                pose: AccelPose::Level,
                echoed_at: None,
                ..
            }
        ));
    }

    /// La richiesta della scheda della posa `param1`.
    fn pose_request(param1: f32) -> MavMessage {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            param1,
            ..COMMAND_LONG_DATA::DEFAULT
        })
    }

    /// RAW_IMU e SCALED_IMU2 in piano ogni 40 ms, con il tempo della scheda
    /// da 0 a `to_ms`, arrivati a `t0` più lo stesso tempo.
    fn feed_level(w: &mut Worker, t0: Instant, to_ms: u64) {
        let (header, _) = autopilot_heartbeat();
        for t in (0..=to_ms).step_by(40) {
            let raw = MavMessage::RAW_IMU(RAW_IMU_DATA {
                time_usec: t * 1000,
                zacc: -1000,
                ..RAW_IMU_DATA::DEFAULT
            });
            let scaled = MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
                time_boot_ms: u32::try_from(t).unwrap(),
                zacc: -1000,
                ..SCALED_IMU2_DATA::DEFAULT
            });
            let at = t0 + Duration::from_millis(t);
            w.on_message(&header, &raw, at);
            w.on_message(&header, &scaled, at);
        }
    }

    /// Il passaggio Connected -> Lost si decide prima delle attese degli
    /// accelerometri, e uscendo da `Connected` il silenzio delle richieste si
    /// azzera: al ritorno la scheda ha di nuovo 5 s interi. Con l'ordine di
    /// prima i 3 s contati prima di Lost restavano, e la sessione finiva per
    /// silenzio 2 s dopo il ritorno.
    #[test]
    fn the_accel_silence_restarts_after_a_lost_link() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        worker_in_level_pose(&mut w, t0);
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        for ms in (50..=3050).step_by(50) {
            w.tick(at(ms));
        }
        assert_eq!(w.stats.state, LinkState::Lost);
        for ms in (3100..=3450).step_by(50) {
            w.tick(at(ms));
        }
        // L'heartbeat torna; la scheda non chiede niente.
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &heartbeat, at(3500));
        assert_eq!(w.stats.state, LinkState::Connected);
        for ms in (3550..=8400).step_by(50) {
            // Heartbeat ogni secondo: il collegamento resta vivo.
            if ms % 1000 == 0 {
                w.on_message(&header, &heartbeat, at(ms));
            }
            w.tick(at(ms));
        }
        assert!(
            matches!(w.calib.accel.phase, AccelPhase::Pose { .. }),
            "{:?}",
            w.calib.accel.phase
        );
        w.tick(at(8550));
        assert_eq!(
            w.calib.accel.phase,
            AccelPhase::Finished(AccelOutcome::Interrupted(
                crate::calib::accel::InterruptCause::Silence
            ))
        );

        // Il tick in cui il collegamento diventa Lost non conta come vivo:
        // l'ultimo heartbeat a 2050 ms, l'ultima richiesta a 100 ms; a 5100 ms
        // il silenzio arriverebbe a 5 s proprio nel tick che decide Lost.
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        worker_in_level_pose(&mut w, t0);
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        w.on_message(&header, &pose_request(1.0), at(100));
        for ms in (150..=5100).step_by(50) {
            if (ms % 1000 == 0 && ms <= 2000) || ms == 2050 {
                w.on_message(&header, &heartbeat, at(ms));
            }
            w.tick(at(ms));
        }
        assert_eq!(w.stats.state, LinkState::Lost);
        assert!(
            matches!(w.calib.accel.phase, AccelPhase::Pose { .. }),
            "{:?}",
            w.calib.accel.phase
        );
    }

    /// Mentre la scheda calibra i giroscopi (fase `Starting`, IMU ferme)
    /// arrivano heartbeat e «Initialising ArduPilot» ogni 5 s: il worker non
    /// li prende per un riavvio, per un testo della calibrazione o per un
    /// rifiuto; la fase resta, il collegamento resta vivo, e l'ACK chiude
    /// come sempre.
    #[test]
    fn initialising_texts_during_the_gyros_change_nothing() {
        use crate::calib::firmware::INITIALISING;
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Accel(AccelRequest::Start),
            t0,
            SystemTime::now(),
        );
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let (header, heartbeat) = autopilot_heartbeat();
        let initialising = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            severity: mavlink::dialects::ardupilotmega::MavSeverity::MAV_SEVERITY_INFO,
            text: CharArray::from(INITIALISING),
            ..STATUSTEXT_DATA::DEFAULT
        });
        let refusals = w.calib.refusals.len();
        for ms in (50..=30_300).step_by(50) {
            if ms % 1000 == 0 {
                w.on_message(&header, &heartbeat, at(ms));
            }
            if ms % 5000 == 0 {
                w.on_message(&header, &initialising, at(ms));
            }
            w.tick(at(ms));
        }
        assert_eq!(w.stats.state, LinkState::Connected);
        assert_eq!(w.calib.accel.phase, AccelPhase::Starting { since: t0 });
        assert_eq!(w.calib.accel.restart_epoch, 0);
        assert_eq!(w.stats.reboots, 0);
        assert_eq!(w.calib.refusals.len(), refusals);
        let failed = MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            result: MavResult::MAV_RESULT_FAILED,
            ..COMMAND_ACK_DATA::DEFAULT
        });
        w.on_message(&header, &failed, at(30_300));
        assert_eq!(
            w.calib.accel.phase,
            AccelPhase::Finished(AccelOutcome::Refused(MavResult::MAV_RESULT_FAILED))
        );
    }

    /// Nella finestra del trim del livello (circa 500 ms dopo i giroscopi) la
    /// scheda non manda nemmeno l'heartbeat: fra due heartbeat passano fino a
    /// circa 1,5 s. Il collegamento resta vivo (`LOST_AFTER` 3 s) e il livello
    /// chiude con il suo ACK.
    #[test]
    fn the_trim_window_without_heartbeat_keeps_the_link() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Accel(AccelRequest::SetLevelChecked(true)),
            t0,
            SystemTime::now(),
        );
        w.on_calib(
            CalRequest::Accel(AccelRequest::StartLevel),
            t0,
            SystemTime::now(),
        );
        assert_eq!(w.calib.accel.phase, AccelPhase::Level { since: t0 });
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let (header, heartbeat) = autopilot_heartbeat();
        // Heartbeat a 1 Hz durante i giroscopi (2 s), poi la finestra del
        // trim: il prossimo arriva a 3500, 1,5 s dopo quello a 2000.
        for ms in (50..=3500).step_by(50) {
            if [1000, 2000, 3500].contains(&ms) {
                w.on_message(&header, &heartbeat, at(ms));
            }
            w.tick(at(ms));
            assert_eq!(w.stats.state, LinkState::Connected, "{ms} ms");
        }
        let ack = MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            result: MavResult::MAV_RESULT_ACCEPTED,
            ..COMMAND_ACK_DATA::DEFAULT
        });
        w.on_message(&header, &ack, at(3500));
        assert!(matches!(
            w.calib.accel.phase,
            AccelPhase::Finished(AccelOutcome::Level { .. })
        ));
    }

    #[test]
    fn auto_confirm_is_refused_with_a_stale_heartbeat() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        worker_in_level_pose(&mut w, t0);
        w.on_calib(
            CalRequest::Accel(AccelRequest::SetAutoConfirm(true)),
            t0,
            SystemTime::now(),
        );
        // Le IMU arrivano fino a 2,6 s, l'ultimo heartbeat è a 0.
        feed_level(&mut w, t0, 2600);
        let now = t0 + Duration::from_millis(2600);
        assert!(w.accel.auto_confirm_due(now).is_some(), "posa pronta");
        let before = w.calib.refusals.len();
        w.tick_accel(now);
        assert_eq!(last_error(&w), Some(CalError::NoFreshHeartbeat));
        assert!(matches!(
            w.calib.accel.phase,
            AccelPhase::Pose {
                echoed_at: None,
                ..
            }
        ));
        // Lo stesso rifiuto non si registra a ogni tick.
        w.tick_accel(now + Duration::from_millis(20));
        assert_eq!(w.calib.refusals.len(), before + 1);
    }

    /// Dopo una ripresa l'identità della scheda torna da confermare: nessun
    /// comando delle calibrazioni parte (avvii, conferma, riavvio, conferma
    /// automatica), finché AUTOPILOT_VERSION non conferma la stessa scheda.
    #[test]
    fn calibration_commands_wait_for_the_board_identity() {
        let (mut w, t0, board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let rx = board_reader(board);
        let (header, heartbeat) = autopilot_heartbeat();
        // Un silenzio di 3 s: ripresa, UID da confermare.
        let t1 = t0 + Duration::from_secs(3);
        w.on_message(&header, &heartbeat, t1);
        assert!(!w.identity_confirmed());
        w.on_calib(CalRequest::PropsRemoved(true), t1, SystemTime::now());
        w.on_calib(
            CalRequest::Accel(AccelRequest::SetLevelChecked(true)),
            t1,
            SystemTime::now(),
        );
        sent_so_far(&mut w, &rx);
        // I comandi delle calibrazioni e il riavvio (le richieste della
        // versione e dei flussi della ripresa non contano).
        let commands = |sent: &[MavMessage]| {
            sent.iter()
                .filter(|m| {
                    matches!(m, MavMessage::COMMAND_LONG(c) if matches!(
                        c.command,
                        MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION
                            | MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS
                            | MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
                    ))
                })
                .count()
        };
        for r in [
            CalRequest::Accel(AccelRequest::Start),
            CalRequest::Accel(AccelRequest::StartLevel),
            CalRequest::Accel(AccelRequest::StartGyro),
            CalRequest::Accel(AccelRequest::Confirm(AccelPose::Level)),
            CalRequest::Reboot,
        ] {
            let before = w.calib.refusals.len();
            w.on_calib(r.clone(), t1, SystemTime::now());
            assert_eq!(w.calib.refusals.len(), before + 1, "{r:?}");
            assert_eq!(last_error(&w), Some(CalError::BoardUnconfirmed), "{r:?}");
        }
        assert_eq!(w.calib.accel.phase, AccelPhase::Idle);
        assert_eq!(w.calib.reboot, RebootTrack::default());
        assert_eq!(commands(&sent_so_far(&mut w, &rx)), 0);
        // Una sessione ripresa da una richiesta della scheda: la conferma
        // automatica è rifiutata, e il rifiuto si registra una volta.
        w.on_message(&header, &pose_request(1.0), t1);
        // La ripresa comincia con la livella da rispuntare (task 14b).
        w.on_calib(
            CalRequest::Accel(AccelRequest::SetLevelChecked(true)),
            t1,
            SystemTime::now(),
        );
        w.on_calib(
            CalRequest::Accel(AccelRequest::SetAutoConfirm(true)),
            t1,
            SystemTime::now(),
        );
        feed_level(&mut w, t1, 1400);
        let now = t1 + Duration::from_millis(1400);
        assert!(w.accel.auto_confirm_due(now).is_some(), "posa pronta");
        let before = w.calib.refusals.len();
        w.tick_accel(now);
        w.tick_accel(now + Duration::from_millis(20));
        assert_eq!(w.calib.refusals.len(), before + 1);
        assert_eq!(last_error(&w), Some(CalError::BoardUnconfirmed));
        assert_eq!(commands(&sent_so_far(&mut w, &rx)), 0);
        // La versione conferma la stessa scheda: la conferma parte.
        w.on_message(&header, &version(7), now);
        assert!(w.identity_confirmed());
        w.tick_accel(now + Duration::from_millis(20));
        assert_eq!(commands(&sent_so_far(&mut w, &rx)), 1);
    }

    #[test]
    fn confirm_not_sent_leaves_no_echo() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        worker_in_level_pose(&mut w, t0);
        feed_level(&mut w, t0, 1400);
        let now = t0 + Duration::from_millis(1400);
        w.on_bench_mute(Mute::All, now);
        w.on_calib(
            CalRequest::Accel(AccelRequest::Confirm(AccelPose::Level)),
            now,
            SystemTime::now(),
        );
        assert_eq!(last_error(&w), Some(CalError::NotSent));
        assert!(matches!(
            w.calib.accel.phase,
            AccelPhase::Pose {
                echoed_at: None,
                ..
            }
        ));
        // Finito il silenzio la conferma parte.
        w.on_bench_unmute(Instant::now());
        w.on_calib(
            CalRequest::Accel(AccelRequest::Confirm(AccelPose::Level)),
            now,
            SystemTime::now(),
        );
        assert!(matches!(
            w.calib.accel.phase,
            AccelPhase::Pose {
                echoed_at: Some(_),
                ..
            }
        ));
    }

    #[test]
    fn a_pose_request_from_another_sender_is_ignored() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let other = MavHeader {
            system_id: 2,
            component_id: 1,
            sequence: 0,
        };
        w.on_message(&other, &pose_request(3.0), t0);
        assert_eq!(w.calib.accel.phase, AccelPhase::Idle);
        let (header, _) = autopilot_heartbeat();
        w.on_message(&header, &pose_request(3.0), t0);
        assert!(matches!(w.calib.accel.phase, AccelPhase::Pose { .. }));
    }

    /// Legge in un thread quello che il worker manda alla scheda.
    fn board_reader(board: Arc<dyn Transport>) -> crossbeam_channel::Receiver<MavMessage> {
        let (tx, rx) = crossbeam_channel::unbounded();
        thread::spawn(move || {
            while let Ok((_, m)) = board.recv() {
                if tx.send(m).is_err() {
                    return;
                }
            }
        });
        rx
    }

    /// Quello che il worker ha mandato finora: manda un segno e raccoglie
    /// fino a lui (il canale in memoria tiene l'ordine).
    fn sent_so_far(
        w: &mut Worker,
        rx: &crossbeam_channel::Receiver<MavMessage>,
    ) -> Vec<MavMessage> {
        let marker = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            text: CharArray::from("segno del test"),
            ..STATUSTEXT_DATA::DEFAULT
        });
        assert!(w.send(&marker));
        let mut sent = Vec::new();
        loop {
            let m = rx
                .recv_timeout(Duration::from_secs(10))
                .expect("il segno non arriva");
            if m == marker {
                return sent;
            }
            sent.push(m);
        }
    }

    #[test]
    fn a_calibration_does_not_start_with_a_write_open() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.write_param("ESC_CALIBRATION", 9.0, t0);
        for r in [
            AccelRequest::Start,
            AccelRequest::StartGyro,
            AccelRequest::SetLevelChecked(true),
            AccelRequest::StartLevel,
        ] {
            let before = w.calib.refusals.len();
            let setting = matches!(r, AccelRequest::SetLevelChecked(_));
            w.on_calib(CalRequest::Accel(r), t0, SystemTime::now());
            if !setting {
                assert_eq!(w.calib.refusals.len(), before + 1);
                assert_eq!(last_error(&w), Some(CalError::WriteOpen));
            }
        }
        assert_eq!(w.calib.accel.phase, AccelPhase::Idle);
        // Nemmeno il riavvio parte con un valore in volo.
        w.on_calib(CalRequest::Reboot, t0, SystemTime::now());
        assert_eq!(last_error(&w), Some(CalError::WriteOpen));
        // Confermata la scrittura, l'avvio parte.
        let (header, _) = autopilot_heartbeat();
        w.on_message(&header, &esc_value(9.0, u16::MAX), t0);
        assert_eq!(w.params.pending().count(), 0);
        w.on_calib(
            CalRequest::Accel(AccelRequest::Start),
            t0,
            SystemTime::now(),
        );
        assert!(matches!(w.calib.accel.phase, AccelPhase::Starting { .. }));
    }

    #[test]
    fn an_open_write_freezes_in_a_reattached_session() {
        let (mut w, t0, board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let rx = board_reader(board);
        w.write_param("ESC_CALIBRATION", 9.0, t0);
        // Una sessione che non è passata dall'avvio: ripresa da una
        // richiesta della scheda.
        let (header, _) = autopilot_heartbeat();
        w.on_message(&header, &pose_request(1.0), t0);
        assert!(w.calib.accel.reattached);
        sent_so_far(&mut w, &rx);
        let param_sets = |sent: &[MavMessage]| {
            sent.iter()
                .filter(|m| matches!(m, MavMessage::PARAM_SET(_)))
                .count()
        };
        // Senza calibrazione, a 1 s la scrittura si rimanderebbe.
        let t = t0 + Duration::from_millis(999);
        w.params.on_heartbeat(t, false);
        w.poll_params(t);
        assert!(w.params.pending().any(|n| n == "ESC_CALIBRATION"));
        let t = t0 + Duration::from_millis(1000);
        w.params.on_heartbeat(t, false);
        w.poll_params(t);
        assert_eq!(param_sets(&sent_so_far(&mut w, &rx)), 0);
        assert_eq!(w.params.pending().count(), 0);
        assert_eq!(
            w.write_log.back(),
            Some(&(
                "ESC_CALIBRATION".to_string(),
                Ok(WriteOutcome::CalibrationInterrupted)
            ))
        );
        // E dopo non riparte niente.
        let t = t0 + Duration::from_millis(5000);
        w.params.on_heartbeat(t, false);
        w.poll_params(t);
        assert_eq!(param_sets(&sent_so_far(&mut w, &rx)), 0);
    }

    #[test]
    fn parameter_writes_wait_for_the_calibration() {
        let (mut w, t0, _board) = ready_worker(&[
            ("ESC_CALIBRATION", 0.0),
            ("FS_GCS_ENABLE", 0.0),
            ("FRAME_CLASS", 1.0),
        ]);
        w.write_param("ESC_CALIBRATION", 9.0, t0);
        assert!(w.params.pending().any(|n| n == "ESC_CALIBRATION"));
        // La scheda la conferma: con una scrittura aperta l'avvio non parte.
        let (header, _) = autopilot_heartbeat();
        w.on_message(&header, &esc_value(9.0, u16::MAX), t0);
        worker_in_level_pose(&mut w, t0);
        w.write_param("FS_GCS_ENABLE", 1.0, t0);
        assert_eq!(
            w.write_log.back(),
            Some(&(
                "FS_GCS_ENABLE".to_string(),
                Err(WriteError::CalibrationRunning)
            ))
        );
        assert!(!w.params.pending().any(|n| n == "FS_GCS_ENABLE"));
        // Lo scaricamento resta permesso.
        w.on_command(
            w.generation,
            t0,
            Command::RequestParams,
            Instant::now,
            SystemTime::now(),
        );
        assert!(matches!(w.params.state(), Download::Running { .. }));
        let (header, _) = autopilot_heartbeat();
        let names = ["ESC_CALIBRATION", "FS_GCS_ENABLE", "FRAME_CLASS"];
        for (index, name) in (0u16..).zip(names) {
            let v = MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
                param_value: 0.0,
                param_count: 3,
                param_index: index,
                param_id: CharArray::from(name),
                param_type: MavParamType::MAV_PARAM_TYPE_INT8,
            });
            w.on_message(&header, &v, t0);
        }
        assert_eq!(*w.params.state(), Download::Complete);
        // Finita la sessione la scrittura parte.
        w.on_message(&header, &pose_request(16_777_216.0), t0);
        assert_eq!(w.calib.busy(), None);
        w.write_param("FRAME_CLASS", 2.0, t0);
        assert!(w.params.pending().any(|n| n == "FRAME_CLASS"));
    }

    #[test]
    fn accel_command_not_sent_is_refused_and_not_started() {
        // Il silenzio della prova al banco ferma l'avvio passati i controlli:
        // la macchina resta com'era.
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_bench_mute(Mute::All, t0);
        w.on_calib(
            CalRequest::Accel(AccelRequest::Start),
            t0,
            SystemTime::now(),
        );
        assert_eq!(last_error(&w), Some(CalError::NotSent));
        assert_eq!(w.calib.accel.phase, AccelPhase::Idle);
        assert_eq!(w.calib.busy(), None);
        assert_eq!(read(&w.shared).calib.accel.phase, AccelPhase::Idle);
    }

    #[test]
    fn statustext_and_ack_close_the_level() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, _) = autopilot_heartbeat();
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Accel(AccelRequest::StartLevel),
            t0,
            SystemTime::now(),
        );
        assert_eq!(last_error(&w), Some(CalError::LevelNotChecked));
        w.on_calib(
            CalRequest::Accel(AccelRequest::SetLevelChecked(true)),
            t0,
            SystemTime::now(),
        );
        w.on_calib(
            CalRequest::Accel(AccelRequest::StartLevel),
            t0,
            SystemTime::now(),
        );
        assert_eq!(w.calib.accel.phase, AccelPhase::Level { since: t0 });
        assert_eq!(w.calib.busy(), Some(calib::Flow::Level));
        let text = MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            text: CharArray::from("Trim OK: roll=0.52 pitch=-1.03 yaw=0.00"),
            ..STATUSTEXT_DATA::DEFAULT
        });
        w.on_message(&header, &text, t0);
        // Un ACK per un'altra GCS non conta.
        let ack = |target_system| {
            MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
                result: MavResult::MAV_RESULT_ACCEPTED,
                target_system,
                target_component: GCS_COMPONENT_ID,
                ..COMMAND_ACK_DATA::DEFAULT
            })
        };
        w.on_message(&header, &ack(254), t0);
        assert_eq!(w.calib.accel.phase, AccelPhase::Level { since: t0 });
        w.on_message(&header, &ack(255), t0);
        let done = AccelPhase::Finished(AccelOutcome::Level {
            result: MavResult::MAV_RESULT_ACCEPTED,
            trim_deg: Some((0.52, -1.03)),
        });
        assert_eq!(w.calib.accel.phase, done);
        w.publish(Instant::now());
        assert_eq!(read(&w.shared).calib.accel.phase, done);
    }

    #[test]
    fn disconnect_forgets_the_accel_session() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, _) = autopilot_heartbeat();
        // Una richiesta della scheda: sessione ripresa.
        let request = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            param1: 1.0,
            ..COMMAND_LONG_DATA::DEFAULT
        });
        w.on_message(&header, &request, t0);
        assert!(matches!(w.calib.accel.phase, AccelPhase::Pose { .. }));
        // `Lost` non la tocca.
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        w.tick_accel(t0 + Duration::from_secs(20));
        assert!(matches!(w.calib.accel.phase, AccelPhase::Pose { .. }));
        w.reset(LinkState::Disconnected, Instant::now());
        assert_eq!(w.calib.accel.phase, AccelPhase::Idle);
        assert_eq!(read(&w.shared).calib.accel.phase, AccelPhase::Idle);
    }

    #[test]
    fn a_board_reboot_consumes_the_props_confirmation() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        assert!(read(&w.shared).calib.props_removed);
        // Riconosciuto con il collegamento ancora `Connected`.
        let at = t0 + Duration::from_millis(1);
        w.on_reboot(at, at);
        assert_eq!(w.stats.state, LinkState::Connected);
        assert!(!w.calib.props_removed);
        w.publish(Instant::now());
        assert!(!read(&w.shared).calib.props_removed, "non pubblicate");
        // Il riavvio dopo, con la scheda di nuovo riconosciuta, vuole una
        // conferma nuova.
        let (header, _) = autopilot_heartbeat();
        w.on_message(&header, &version(7), t0 + Duration::from_millis(2));
        assert!(w.identity_confirmed());
        w.on_calib(
            CalRequest::Reboot,
            t0 + Duration::from_millis(2),
            SystemTime::now(),
        );
        assert_eq!(last_error(&w), Some(CalError::PropsNeededForReboot));
    }

    #[test]
    fn reboot_is_back_when_the_board_clock_restarts_after_the_command() {
        let (mut w, t0, _board) = ready_worker(&[]);
        let (header, heartbeat) = autopilot_heartbeat();
        let sent = t0 + Duration::from_millis(10);
        w.calib.reboot.sent_at = Some(sent);
        // Un riavvio riconosciuto da un messaggio arrivato prima del comando
        // non è quello chiesto, neanche con la versione dopo.
        let before = sent - Duration::from_millis(1);
        w.on_reboot(before, before);
        w.on_message(&header, &version(7), before);
        assert!(!w.calib.reboot.back);
        w.on_message(&header, &heartbeat, before);
        let after = sent + Duration::from_millis(1);
        w.on_reboot(after, after);
        // Tornata, ma non ancora riconosciuta: non si dice.
        assert!(!w.calib.reboot.back);
        w.on_message(&header, &version(7), after);
        assert!(w.calib.reboot.back);
    }

    /// Il ritorno dopo il riavvio si segna solo quando la versione conferma la
    /// stessa scheda: un UID diverso è un'altra scheda, e il riavvio seguito
    /// si dimentica.
    #[test]
    fn reboot_back_waits_for_the_version_of_the_same_board() {
        let (mut w, t0, _board) = ready_worker(&[]);
        let (header, _) = autopilot_heartbeat();
        w.calib.reboot.sent_at = Some(t0);
        let after = t0 + Duration::from_millis(1);
        w.on_reboot(after, after);
        assert!(!w.calib.reboot.back);
        w.on_message(&header, &version(8), after);
        assert!(!w.calib.reboot.back);
        assert_eq!(w.calib.reboot, RebootTrack::default());
        assert_eq!(w.stats.board_changes, 1);
        // Una versione dopo, della scheda nuova, non segna un ritorno.
        w.on_message(&header, &version(8), after);
        assert!(!w.calib.reboot.back);
    }

    #[test]
    fn reboot_is_back_when_a_closed_tcp_link_returns() {
        let mut w = worker();
        let t0 = Instant::now();
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &heartbeat, t0);
        assert_eq!(w.stats.state, LinkState::Connected);
        // L'identità dimostrata prima del silenzio: al ritorno è la stessa
        // scheda (senza, `board_changed` dimenticherebbe il riavvio seguito).
        w.on_message(&header, &version(7), t0);
        w.on_message(&header, &heartbeat, t0);
        w.calib.props_removed = true;
        w.calib.reboot.sent_at = Some(t0);
        // In TCP la scheda che riparte chiude il collegamento: Lost, poi la
        // riapertura (`attach`, che passa da `WaitingForVehicle`).
        w.retry_later(LinkError::Other("chiuso".into()), t0);
        assert_eq!(w.stats.state, LinkState::Lost);
        assert!(!w.calib.props_removed);
        assert!(!w.calib.reboot.back);
        w.forget_board();
        w.stats.state = LinkState::WaitingForVehicle;
        w.on_message(&header, &heartbeat, t0 + Duration::from_secs(5));
        assert_eq!(w.stats.state, LinkState::Connected);
        // Tornata, ma l'UID non l'ha ancora confermata.
        assert!(!w.calib.reboot.back);
        w.on_message(&header, &version(7), t0 + Duration::from_secs(5));
        assert!(w.calib.reboot.back);
    }

    /// La riuscita che aspetta il riavvio: un collegamento TCP che si chiude e
    /// si riapre da solo, senza riavvio della scheda, non la tocca; la chiude
    /// un riavvio riconosciuto, e la dimentica "Scollega".
    #[test]
    fn the_success_waits_for_a_reboot_across_a_tcp_reopening() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &pose_request(1.0), t0);
        let end = t0 + Duration::from_millis(10);
        w.on_message(&header, &pose_request(16_777_215.0), end);
        assert_eq!(w.calib.accel.success_needs_reboot, Some(end));
        // In TCP la riapertura passa da `Lost` e `WaitingForVehicle`.
        w.retry_later(
            LinkError::Other("chiuso".into()),
            t0 + Duration::from_secs(1),
        );
        assert_eq!(w.stats.state, LinkState::Lost);
        w.forget_board();
        w.stats.state = LinkState::WaitingForVehicle;
        w.on_message(&header, &heartbeat, t0 + Duration::from_secs(5));
        assert_eq!(w.stats.state, LinkState::Connected);
        w.publish(Instant::now());
        let v = read(&w.shared).calib.accel.clone();
        assert_eq!(v.success_needs_reboot, Some(end));
        assert!(!v.restarted_after_success);
        // Un riavvio riconosciuto la chiude; i testi dell'accensione nuova
        // valgono dal primo segno del nuovo avvio che dà l'orologio della
        // scheda (`BootClock`), qui a 5 s.
        w.on_reboot(t0 + Duration::from_secs(6), t0 + Duration::from_secs(5));
        w.publish(Instant::now());
        let v = read(&w.shared).calib.accel.clone();
        assert_eq!(v.success_needs_reboot, None);
        assert!(v.restarted_after_success);
        assert_eq!(v.restarted_at, Some(t0 + Duration::from_secs(5)));
        // "Scollega" dopo una riuscita: dimenticata.
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        w.on_message(&header, &pose_request(1.0), t0);
        w.on_message(&header, &pose_request(16_777_215.0), t0);
        assert!(w.calib.accel.success_needs_reboot.is_some());
        w.reset(LinkState::Disconnected, Instant::now());
        let v = read(&w.shared).calib.accel.clone();
        assert_eq!(v.success_needs_reboot, None);
        assert!(!v.restarted_after_success);
    }

    fn prearm_text(text: &str) -> MavMessage {
        MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            severity: mavlink::dialects::ardupilotmega::MavSeverity::MAV_SEVERITY_CRITICAL,
            text: CharArray::from(text),
            ..STATUSTEXT_DATA::DEFAULT
        })
    }

    /// SCALED_IMU2 con il tempo della scheda `ms`.
    fn imu2_at(ms: u32) -> MavMessage {
        MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
            time_boot_ms: ms,
            zacc: -1000,
            ..SCALED_IMU2_DATA::DEFAULT
        })
    }

    /// Il riavvio della scheda dopo una riuscita, riconosciuto dall'orologio
    /// della scheda (`BootClock`, l'unica fonte): due `time_boot_ms` di
    /// SCALED_IMU2 tornati indietro, arrivati durante `Lost`. I tre fatti delle
    /// calibrazioni, e i testi: `restarted_at` è il primo segno del nuovo avvio,
    /// lo stesso istante da cui il veicolo tiene i testi (`Vehicle::restart`).
    /// Un PreArm della nuova accensione arrivato dopo quel segno resta; quello
    /// di prima del silenzio il veicolo lo toglie.
    #[test]
    fn a_restart_recognised_by_the_board_clock_sets_the_three_facts() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        feed_level(&mut w, t0, 2000);
        let old = t0 + Duration::from_millis(2050);
        w.on_message(
            &header,
            &prearm_text("PreArm: 3D Accel calibration needed"),
            old,
        );
        w.on_message(&header, &pose_request(1.0), old);
        let end = t0 + Duration::from_millis(2100);
        w.on_message(&header, &pose_request(16_777_215.0), end);
        assert_eq!(w.calib.accel.success_needs_reboot, Some(end));
        // Il silenzio del riavvio: `Lost`.
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        // Il primo campione con l'orologio della scheda da capo: un candidato.
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &imu2_at(50), back);
        let text_at = back + Duration::from_millis(100);
        w.on_message(
            &header,
            &prearm_text("PreArm: Accels calibrated requires reboot"),
            text_at,
        );
        assert_eq!(w.calib.accel.restarted_at, None, "non ancora riconosciuto");
        // Il secondo lo conferma, ma durante il silenzio un orologio indietro
        // non dice chi è: il riavvio si tiene finché la versione non dice che
        // è la stessa scheda.
        w.on_message(&header, &imu2_at(90), back + Duration::from_millis(300));
        assert_eq!(w.stats.reboots, 0, "tenuto fino alla versione");
        assert!(w.held_reboot.is_some());
        w.on_message(&header, &heartbeat, back + Duration::from_millis(400));
        assert_eq!(w.stats.state, LinkState::Connected);
        w.on_message(&header, &version(7), back + Duration::from_millis(450));
        assert_eq!((w.stats.reboots, w.stats.board_changes), (1, 0));
        w.publish(Instant::now());
        let v = read(&w.shared).calib.accel.clone();
        assert_eq!(v.success_needs_reboot, None);
        assert!(v.restarted_after_success);
        assert_eq!(
            v.restarted_at,
            Some(back),
            "dal primo segno del nuovo avvio"
        );
        let texts = read(&w.shared).vehicle.texts.clone();
        let since = v.restarted_at.expect("riavvio");
        let new_boot: Vec<&str> = texts
            .iter()
            .filter(|t| t.arrived >= since)
            .map(|t| t.text.as_str())
            .collect();
        assert_eq!(new_boot, ["PreArm: Accels calibrated requires reboot"]);
        assert!(
            texts.iter().all(|t| t.arrived >= since),
            "i testi dell'accensione di prima restano: {texts:?}"
        );
        // Un testo arriva con l'istante del suo messaggio, lo stesso del worker.
        assert!(texts.iter().any(|t| t.arrived == text_at));
    }

    /// Un riavvio più lungo di `LOST_AFTER`, dopo cui la scheda torna con
    /// l'heartbeat prima dei suoi `time_boot_ms`: l'orologio di prima del
    /// silenzio resta, e i due valori tornati indietro rivelano il riavvio. Si
    /// tiene finché AUTOPILOT_VERSION non dice che è la stessa scheda, poi
    /// conta una volta sola, con il segno al primo valore del nuovo avvio.
    #[test]
    fn a_restart_through_lost_is_recognised_once_the_same_board_answers() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        feed_level(&mut w, t0, 2000);
        w.on_message(&header, &pose_request(1.0), t0);
        let end = t0 + Duration::from_millis(2100);
        w.on_message(&header, &pose_request(16_777_215.0), end);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &heartbeat, back);
        let sign = back + Duration::from_millis(100);
        w.on_message(&header, &imu2_at(50), sign);
        w.on_message(&header, &imu2_at(90), back + Duration::from_millis(140));
        assert_eq!(
            w.stats.reboots, 0,
            "prima della versione la scheda può essere un'altra"
        );
        w.on_message(&header, &version(7), back + Duration::from_millis(200));
        assert_eq!(w.stats.reboots, 1);
        assert_eq!(w.stats.board_changes, 0);
        // La versione dopo il riavvio riconferma l'UID; niente si conta di nuovo.
        w.on_message(&header, &version(7), back + Duration::from_millis(300));
        w.on_message(&header, &imu2_at(300), back + Duration::from_millis(400));
        assert_eq!(w.stats.reboots, 1);
        w.publish(Instant::now());
        let v = read(&w.shared).calib.accel.clone();
        assert_eq!(v.success_needs_reboot, None);
        assert!(v.restarted_after_success);
        assert_eq!(v.restarted_at, Some(sign));
    }

    /// In TCP il Pi che riparte chiude il collegamento: la riapertura vera
    /// (`attach`, che dimentica la scheda) tiene l'orologio, e il riavvio si
    /// riconosce come dopo Lost, quando la versione conferma la stessa scheda
    /// (la riuscita che aspettava il riavvio l'ha avuto). Se la versione dice
    /// un'altra scheda con lo stesso SYSID è un cambio di scheda, e la
    /// riuscita era di quella di prima.
    #[test]
    fn a_restart_across_a_tcp_reopening_is_recognised() {
        for (uid, counted) in [(7u64, (1, 0)), (8, (0, 1))] {
            let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
            let (header, heartbeat) = autopilot_heartbeat();
            w.on_message(&header, &imu2_at(60_000), t0);
            w.on_message(&header, &pose_request(1.0), t0);
            w.on_message(&header, &pose_request(16_777_215.0), t0);
            assert!(w.calib.accel.success_needs_reboot.is_some());
            w.retry_later(
                LinkError::Other("chiuso".into()),
                t0 + Duration::from_secs(1),
            );
            let (gcs_end, _board2) = transport::memory_pair();
            w.attach(gcs_end, t0 + Duration::from_secs(29));
            let back = t0 + Duration::from_secs(30);
            w.on_message(&header, &heartbeat, back);
            assert_eq!(w.stats.state, LinkState::Connected);
            let sign = back + Duration::from_millis(100);
            w.on_message(&header, &imu2_at(50), sign);
            w.on_message(&header, &imu2_at(90), back + Duration::from_millis(140));
            assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 0), "{uid}");
            w.on_message(&header, &version(uid), back + Duration::from_millis(200));
            assert_eq!((w.stats.reboots, w.stats.board_changes), counted, "{uid}");
            w.publish(Instant::now());
            let v = read(&w.shared).calib.accel.clone();
            assert_eq!(v.success_needs_reboot, None, "{uid}");
            assert_eq!(v.restarted_after_success, uid == 7, "{uid}");
            assert_eq!(v.restarted_at, (uid == 7).then_some(sign), "{uid}");
        }
    }

    /// Dopo Lost risponde un'altra scheda con lo stesso SYSID e il suo orologio
    /// più indietro: è un cambio di scheda, mai un riavvio.
    #[test]
    fn another_board_after_lost_with_an_earlier_clock_is_not_a_reboot() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &imu2_at(60_000), t0);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &heartbeat, back);
        w.on_message(&header, &imu2_at(50), back + Duration::from_millis(100));
        w.on_message(&header, &imu2_at(90), back + Duration::from_millis(140));
        // Prima della versione niente si conta: nemmeno per un momento.
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 0));
        w.on_message(&header, &version(8), back + Duration::from_millis(200));
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 1));
        w.on_message(&header, &version(8), back + Duration::from_millis(300));
        w.on_message(&header, &imu2_at(300), back + Duration::from_millis(400));
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 1));
    }

    /// Dopo Lost la stessa scheda con l'orologio andato avanti: nessun
    /// riavvio, e la sessione degli accelerometri continua.
    #[test]
    fn a_return_after_lost_with_the_clock_gone_on_is_not_a_reboot() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &imu2_at(60_000), t0);
        w.on_message(&header, &pose_request(1.0), t0);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &heartbeat, back);
        w.on_message(&header, &imu2_at(70_000), back + Duration::from_millis(100));
        w.on_message(&header, &imu2_at(70_040), back + Duration::from_millis(140));
        w.on_message(&header, &version(7), back + Duration::from_millis(200));
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 0));
        assert!(w.accel.cal.busy().is_some(), "{:?}", w.calib.accel.phase);
    }

    /// Dopo Lost la stessa scheda con l'orologio andato avanti: la riuscita
    /// che aspetta il riavvio continua ad aspettarlo (solo dati veri: un
    /// ritorno non è un riavvio).
    #[test]
    fn a_return_after_lost_with_the_clock_gone_on_keeps_the_success_waiting() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &imu2_at(60_000), t0);
        w.on_message(&header, &pose_request(1.0), t0);
        let end = t0 + Duration::from_millis(10);
        w.on_message(&header, &pose_request(16_777_215.0), end);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &heartbeat, back);
        w.on_message(&header, &imu2_at(70_000), back + Duration::from_millis(100));
        w.on_message(&header, &imu2_at(70_040), back + Duration::from_millis(140));
        w.on_message(&header, &version(7), back + Duration::from_millis(200));
        assert!(w.identity_confirmed());
        w.publish(Instant::now());
        let v = read(&w.shared).calib.accel.clone();
        assert_eq!(v.success_needs_reboot, Some(end));
        assert!(!v.restarted_after_success);
        assert_eq!(v.restarted_at, None);
    }

    /// Il ritorno dopo Lost con AUTOPILOT_VERSION che arriva prima dei due
    /// `time_boot_ms` tornati indietro: l'identità aspetta l'orologio, e
    /// intanto né le partenze né i comandi della sessione passano. Poi il
    /// riavvio si conta una volta con il segno al primo valore (la stessa
    /// scheda), o niente (un'altra: il cambio di scheda).
    #[test]
    fn the_version_before_the_clock_waits_for_the_clock() {
        for (uid, counted) in [(7u64, (1, 0)), (8, (0, 1))] {
            let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
            let (header, heartbeat) = autopilot_heartbeat();
            w.on_message(&header, &imu2_at(60_000), t0);
            w.stats.state = LinkState::Lost;
            w.on_lost(t0);
            let back = t0 + Duration::from_secs(10);
            w.on_message(&header, &heartbeat, back);
            let answered = back + Duration::from_millis(50);
            w.on_message(&header, &version(uid), answered);
            if uid == 7 {
                assert!(!w.identity_confirmed(), "la versione prima dell'orologio");
                assert!(!w.readiness(answered).identity_confirmed);
                w.publish(Instant::now());
                let link = read(&w.shared).link.clone();
                assert!(link.clock_unchecked && !link.identity_confirmed);
            }
            let sign = back + Duration::from_millis(100);
            w.on_message(&header, &imu2_at(50), sign);
            if uid == 7 {
                assert!(!w.identity_confirmed(), "un candidato non verifica");
            }
            w.on_message(&header, &imu2_at(90), back + Duration::from_millis(140));
            assert_eq!((w.stats.reboots, w.stats.board_changes), counted, "{uid}");
            if uid == 7 {
                assert_eq!(w.calib.accel.restarted_at, Some(sign));
                // La versione chiesta dal riavvio riconferma la scheda.
                w.on_message(&header, &version(7), back + Duration::from_millis(200));
                assert!(w.identity_confirmed());
                assert_eq!(w.stats.reboots, 1);
            }
        }
    }

    /// La versione prima dell'orologio, e l'orologio della stessa accensione:
    /// l'identità si conferma al primo valore confrontato, e il ritorno dopo
    /// il comando di riavvio si segna allora.
    #[test]
    fn the_clock_of_the_same_boot_confirms_after_the_version() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &imu2_at(60_000), t0);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &heartbeat, back);
        w.on_message(&header, &version(7), back + Duration::from_millis(50));
        assert!(!w.identity_confirmed());
        w.on_message(&header, &imu2_at(70_000), back + Duration::from_millis(100));
        assert!(w.identity_confirmed());
        w.publish(Instant::now());
        assert!(!read(&w.shared).link.clock_unchecked);
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 0));
    }

    /// Una scheda che dopo il ritorno non manda nessun `time_boot_ms`:
    /// l'attesa del confronto dura `CLOCK_CHECK_WAIT` dal ritorno, poi vale
    /// la versione da sola. Con un candidato di riavvio aperto si aspetta
    /// ancora `SIGN_SPAN`, il tempo del valore che lo decide.
    #[test]
    fn the_clock_check_ends_after_its_wait() {
        for candidate in [false, true] {
            let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
            let (header, heartbeat) = autopilot_heartbeat();
            w.on_message(&header, &imu2_at(60_000), t0);
            w.stats.state = LinkState::Lost;
            w.on_lost(t0);
            let back = t0 + Duration::from_secs(10);
            w.on_message(&header, &heartbeat, back);
            w.on_message(&header, &version(7), back + Duration::from_millis(50));
            if candidate {
                w.on_message(&header, &imu2_at(50), back + Duration::from_millis(100));
            }
            let ms = Duration::from_millis;
            let end = if candidate { ms(9_000) } else { ms(4_000) };
            // Gli heartbeat ogni secondo: il collegamento resta Connected.
            let mut at = ms(1000);
            while at < end {
                w.on_message(&header, &heartbeat, back + at);
                at += ms(1000);
            }
            w.tick(back + end - ms(1));
            assert!(!w.identity_confirmed(), "candidato {candidate}");
            w.tick(back + end);
            assert!(w.identity_confirmed(), "candidato {candidate}");
            assert_eq!(w.stats.reboots, 0);
        }
    }

    /// Il riavvio tenuto si pubblica: la pagina può dire che l'orologio della
    /// scheda è ripartito e che si aspetta la versione.
    #[test]
    fn a_held_reboot_is_published() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &imu2_at(60_000), t0);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &heartbeat, back);
        w.on_message(&header, &imu2_at(50), back + Duration::from_millis(100));
        w.on_message(&header, &imu2_at(90), back + Duration::from_millis(140));
        w.publish(Instant::now());
        let link = read(&w.shared).link.clone();
        assert!(link.reboot_unconfirmed && !link.identity_confirmed);
        w.on_message(&header, &version(7), back + Duration::from_millis(200));
        w.publish(Instant::now());
        assert!(!read(&w.shared).link.reboot_unconfirmed);
    }

    /// Il riavvio tenuto quando la versione non risponde mai: allo scadere
    /// delle richieste in programma (`version_unanswered`) la scheda si conta
    /// come un'altra, e la sessione della bussola finisce interrotta invece
    /// di restare «ferma» per sempre.
    #[test]
    fn a_held_reboot_without_a_version_ends_as_another_board() {
        use crate::calib::mag::{MagOutcome, MagPhase, MagRequest};
        use mavlink::dialects::ardupilotmega::{MagCalStatus, MAG_CAL_PROGRESS_DATA};
        let (mut w, t0, _board) = ready_worker(&[("COMPASS_OFS_X", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Mag(MagRequest::Start { mask: 1 }),
            t0,
            SystemTime::now(),
        );
        w.on_message(
            &header,
            &gcs_ack(
                MavCmd::MAV_CMD_DO_START_MAG_CAL,
                MavResult::MAV_RESULT_ACCEPTED,
            ),
            t0,
        );
        w.on_message(
            &header,
            &MavMessage::MAG_CAL_PROGRESS(MAG_CAL_PROGRESS_DATA {
                compass_id: 0,
                cal_mask: 1,
                cal_status: MagCalStatus::MAG_CAL_RUNNING_STEP_ONE,
                ..MAG_CAL_PROGRESS_DATA::DEFAULT
            }),
            t0,
        );
        assert_eq!(w.calib.mag.phase, MagPhase::Running);
        w.on_message(&header, &imu2_at(60_000), t0);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &heartbeat, back);
        w.on_message(&header, &imu2_at(50), back + Duration::from_millis(100));
        w.on_message(&header, &imu2_at(90), back + Duration::from_millis(140));
        let mut s = 1;
        while s <= 50 {
            let now = back + Duration::from_secs(s);
            w.on_message(&header, &heartbeat, now);
            w.tick(now);
            if s == 40 {
                assert_eq!(w.calib.mag.phase, MagPhase::Running, "a 40 s si aspetta");
                assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 0));
            }
            s += 1;
        }
        assert!(w.stats.version_unanswered);
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 1));
        assert_eq!(
            w.calib.mag.phase,
            MagPhase::Finished(MagOutcome::Interrupted { accept_sent: false })
        );
        w.publish(Instant::now());
        assert!(!read(&w.shared).link.reboot_unconfirmed);
    }

    /// Il riavvio tenuto che scade senza versione conta come un'altra
    /// scheda solo a scheda disarmata: con la scheda armata il flusso del
    /// pilota non si taglia mai per questa regola (un flusso attivo continua
    /// senza identità, vedi `piloting.rs`), e Disarm e kill restano a
    /// disposizione. Si decide al disarmo.
    #[test]
    fn a_held_reboot_never_cuts_the_stream_of_an_armed_board() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        let armed = armed_heartbeat();
        w.on_message(&header, &imu2_at(60_000), t0);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &armed, back);
        assert!(w.vehicle.armed);
        w.on_message(&header, &imu2_at(50), back + Duration::from_millis(100));
        w.on_message(&header, &imu2_at(90), back + Duration::from_millis(140));
        let stream = w.stats.manual_stream;
        for s in 1..=60 {
            let now = back + Duration::from_secs(s);
            w.on_message(&header, &armed, now);
            w.tick(now);
        }
        assert!(w.stats.version_unanswered);
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 0));
        assert_eq!(w.stats.manual_stream, stream, "il flusso non si taglia");
        assert!(w.held_reboot.is_some() && !w.identity_confirmed());
        // Il kill e il Disarm non aspettano l'identità.
        use crate::pilot::{CommandId, VehicleCommand};
        w.on_vehicle_command(CommandId(1), VehicleCommand::Disarm, Instant::now);
        let sent = w
            .commands
            .records()
            .into_iter()
            .find(|r| r.id == CommandId(1))
            .map(|r| r.result);
        assert_eq!(
            sent,
            Some(None),
            "il Disarm è partito e aspetta la risposta"
        );
        // Disarmata, alla prossima richiesta della versione si decide.
        for s in 61..=80 {
            let now = back + Duration::from_secs(s);
            w.on_message(&header, &heartbeat, now);
            w.tick(now);
        }
        assert!(!w.vehicle.armed);
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 1));
        assert!(w.held_reboot.is_none());
    }

    /// Un nuovo silenzio prima di un qualunque `time_boot_ms` toglie
    /// l'attesa della versione del ritorno di prima: il primo valore del
    /// ritorno dopo non conferma niente a nome di quella versione.
    #[test]
    fn a_new_silence_forgets_the_version_waiting_for_the_clock() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &imu2_at(60_000), t0);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &heartbeat, back);
        w.on_message(&header, &version(7), back + Duration::from_millis(50));
        assert!(w.version_waits_clock);
        // Un altro silenzio senza nessun orologio, poi il ritorno.
        w.reboot_returned = true;
        let again = back + Duration::from_millis(2_600);
        w.on_message(&header, &heartbeat, again);
        assert!(!w.version_waits_clock);
        w.on_message(
            &header,
            &imu2_at(70_000),
            again + Duration::from_millis(100),
        );
        assert!(!w.calib.reboot.back, "la versione di prima non vale");
        assert!(w.reboot_returned);
    }

    /// Un riavvio in una ripresa corta (meno di `LOST_AFTER`, senza Lost),
    /// rivelato prima dell'heartbeat: un orologio indietro non dice chi è, e
    /// il riavvio si tiene fino alla versione. La stessa scheda lo conta una
    /// volta; un'altra non lo conta mai, nemmeno per un momento.
    #[test]
    fn a_restart_in_a_short_resume_waits_for_the_version() {
        for (uid, counted) in [(7u64, (1, 0)), (8, (0, 1))] {
            let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
            let (header, heartbeat) = autopilot_heartbeat();
            w.on_message(&header, &imu2_at(60_000), t0);
            let back = t0 + Duration::from_millis(2500);
            w.on_message(&header, &imu2_at(50), back);
            w.on_message(&header, &imu2_at(90), back + Duration::from_millis(40));
            assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 0), "{uid}");
            assert!(!w.identity_confirmed(), "{uid}");
            w.on_message(&header, &heartbeat, back + Duration::from_millis(100));
            assert_eq!(w.stats.state, LinkState::Connected);
            w.on_message(&header, &version(uid), back + Duration::from_millis(200));
            assert_eq!((w.stats.reboots, w.stats.board_changes), counted, "{uid}");
        }
    }

    /// Due pacchetti fuori ordine poco sotto il massimo (due strade di
    /// latenza diversa) non sono un riavvio; un riavvio vero si vede ancora.
    #[test]
    fn late_packets_out_of_order_are_not_a_reboot() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, _) = autopilot_heartbeat();
        let ms = Duration::from_millis;
        w.on_message(&header, &imu2_at(10_000), t0);
        w.on_message(&header, &imu2_at(9_500), t0 + ms(10));
        w.on_message(&header, &imu2_at(9_600), t0 + ms(20));
        assert_eq!(w.stats.reboots, 0);
        w.on_message(&header, &imu2_at(10_040), t0 + ms(30));
        w.on_message(&header, &imu2_at(50), t0 + ms(40));
        w.on_message(&header, &imu2_at(90), t0 + ms(80));
        assert_eq!(w.stats.reboots, 1);
    }

    /// Il contatore a 32 bit che ricomincia dopo 49,7 giorni di accensione
    /// non è un riavvio.
    #[test]
    fn the_clock_wrapping_after_49_days_is_not_a_reboot() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, _) = autopilot_heartbeat();
        let ms = Duration::from_millis;
        w.on_message(&header, &imu2_at(u32::MAX - 500), t0);
        w.on_message(&header, &imu2_at(100), t0 + ms(600));
        w.on_message(&header, &imu2_at(140), t0 + ms(640));
        assert_eq!(w.stats.reboots, 0);
    }

    /// Un'altra scheda (`board_changed`, qui dall'UID diverso nella risposta
    /// della versione): niente delle calibrazioni di quella di prima resta, né
    /// la sessione degli accelerometri con la riuscita che aspettava il
    /// riavvio, né la conferma delle eliche, né il riavvio seguito.
    #[test]
    fn another_board_forgets_the_calibrations() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, _) = autopilot_heartbeat();
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_message(&header, &pose_request(1.0), t0);
        w.on_message(&header, &pose_request(16_777_215.0), t0);
        w.calib.reboot.sent_at = Some(t0);
        let epoch = w.calib.accel.restart_epoch;
        w.on_message(&header, &version(8), t0 + Duration::from_millis(10));
        assert_eq!(w.stats.board_changes, 1);
        w.publish(Instant::now());
        let c = read(&w.shared).calib.clone();
        assert_eq!(c.accel.success_needs_reboot, None);
        assert!(!c.accel.restarted_after_success);
        assert_eq!(c.accel.phase, AccelPhase::Idle);
        assert_ne!(c.accel.restart_epoch, epoch);
        assert!(!c.props_removed);
        assert_eq!(c.reboot, RebootTrack::default());
    }

    /// Una riapertura TCP da sola a cui risponde un'altra scheda (un altro
    /// `(sysid, compid)`): la riuscita che aspettava il riavvio era di quella di
    /// prima e si dimentica. La stessa scheda la tiene.
    #[test]
    fn another_board_on_a_tcp_reopening_forgets_the_success() {
        for (other, kept) in [(1u32, true), (7u32, false)] {
            let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
            let (header, heartbeat) = autopilot_heartbeat();
            w.on_message(&header, &pose_request(1.0), t0);
            w.on_message(&header, &pose_request(16_777_215.0), t0);
            assert!(w.calib.accel.success_needs_reboot.is_some());
            w.retry_later(
                LinkError::Other("chiuso".into()),
                t0 + Duration::from_secs(1),
            );
            let (gcs_end, _board2) = transport::memory_pair();
            w.attach(gcs_end, t0 + Duration::from_secs(3));
            let answer = MavHeader {
                system_id: other,
                ..header
            };
            w.on_message(&answer, &heartbeat, t0 + Duration::from_secs(4));
            assert_eq!(w.stats.state, LinkState::Connected);
            w.publish(Instant::now());
            let v = read(&w.shared).calib.accel.clone();
            assert_eq!(v.success_needs_reboot.is_some(), kept, "sysid {other}");
            assert!(!v.restarted_after_success, "sysid {other}");
        }
    }

    /// Una riuscita, poi un'altra sessione annullata con il riavvio: il riavvio
    /// chiude la riuscita che aspettava, e la sessione è interrotta.
    #[test]
    fn a_cancel_during_a_later_session_closes_the_waiting_success() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let (header, _) = autopilot_heartbeat();
        w.on_message(&header, &pose_request(1.0), t0);
        let end = t0 + Duration::from_millis(10);
        w.on_message(&header, &pose_request(16_777_215.0), end);
        // Una sessione nuova, ripresa dalla richiesta della scheda.
        w.on_message(&header, &pose_request(1.0), t0 + Duration::from_secs(1));
        assert!(matches!(w.calib.accel.phase, AccelPhase::Pose { .. }));
        assert_eq!(w.calib.accel.success_needs_reboot, Some(end));
        // Annulla = riavvio: il silenzio della scheda, poi il riconoscimento
        // al primo messaggio dopo (qui chiamato a mano).
        let restart = t0 + Duration::from_secs(9);
        w.on_message(&header, &pose_request(1.0), restart);
        w.on_reboot(restart, restart);
        w.publish(Instant::now());
        let v = read(&w.shared).calib.accel.clone();
        assert_eq!(
            v.phase,
            AccelPhase::Finished(AccelOutcome::Interrupted(
                crate::calib::accel::InterruptCause::BoardRestart
            ))
        );
        assert_eq!(v.success_needs_reboot, None);
        assert!(v.restarted_after_success);
        assert_eq!(v.restarted_at, Some(restart));
    }

    #[test]
    fn connected_again_without_lost_is_not_a_reboot() {
        let mut w = worker();
        let t0 = Instant::now();
        let (header, heartbeat) = autopilot_heartbeat();
        w.calib.reboot.sent_at = Some(t0);
        w.stats.state = LinkState::WaitingForVehicle;
        w.on_message(&header, &heartbeat, t0);
        assert_eq!(w.stats.state, LinkState::Connected);
        assert!(!w.calib.reboot.back);
    }

    /// Un trasporto che tiene quello che il worker manda; `recv` aspetta la
    /// chiusura.
    struct Recorder {
        sent: Mutex<Vec<MavMessage>>,
        /// Gli argomenti di `follow`, in ordine.
        followed: Mutex<Vec<Option<(u8, u8)>>>,
        ignored: Mutex<u64>,
        open: Mutex<Option<Sender<()>>>,
        closed: Receiver<()>,
        /// Se dato, ogni invio rimette nella coda del worker un heartbeat di
        /// `BOARD` arrivato all'istante dato: un flusso che non finisce.
        echo: Mutex<Option<(Sender<Incoming>, Instant)>>,
    }

    impl Recorder {
        fn new() -> Arc<Recorder> {
            let (open, closed) = crossbeam_channel::bounded(0);
            Arc::new(Recorder {
                sent: Mutex::new(Vec::new()),
                followed: Mutex::new(Vec::new()),
                ignored: Mutex::new(0),
                open: Mutex::new(Some(open)),
                closed,
                echo: Mutex::new(None),
            })
        }

        /// Quanti messaggi mandati soddisfano `f`.
        fn count(&self, f: impl Fn(&MavMessage) -> bool) -> usize {
            lock(&self.sent).iter().filter(|m| f(m)).count()
        }
    }

    impl Transport for Recorder {
        fn recv_frame(&self) -> io::Result<Frame> {
            let _ = self.closed.recv();
            Err(io::ErrorKind::NotConnected.into())
        }

        fn send(&self, _: &MavHeader, m: &MavMessage) -> io::Result<()> {
            lock(&self.sent).push(m.clone());
            if let Some((tx, at)) = lock(&self.echo).as_ref() {
                let beat = board_heartbeat(MavType::MAV_TYPE_QUADROTOR);
                let _ = tx.send(Ok((*at, Frame::Message(header(BOARD.0, BOARD.1), beat))));
            }
            Ok(())
        }

        fn close(&self) -> bool {
            lock(&self.open).take();
            true
        }

        fn follow(&self, target: Option<(u8, u8)>) {
            lock(&self.followed).push(target);
        }

        fn ignored(&self) -> u64 {
            *lock(&self.ignored)
        }
    }

    fn header(system_id: u32, component_id: u8) -> MavHeader {
        MavHeader {
            system_id,
            component_id,
            sequence: 0,
        }
    }

    fn board_heartbeat(mavtype: MavType) -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavtype,
            base_mode: MavModeFlag::empty(),
            ..HEARTBEAT_DATA::DEFAULT
        })
    }

    fn attitude(time_boot_ms: u32) -> MavMessage {
        MavMessage::ATTITUDE(mavlink::dialects::ardupilotmega::ATTITUDE_DATA {
            time_boot_ms,
            ..Default::default()
        })
    }

    fn pressure(time_boot_ms: u32) -> MavMessage {
        MavMessage::SCALED_PRESSURE(mavlink::dialects::ardupilotmega::SCALED_PRESSURE_DATA {
            time_boot_ms,
            ..Default::default()
        })
    }

    fn version(uid: u64) -> MavMessage {
        MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
            flight_sw_version: 0x0407_00FF,
            uid,
            ..AUTOPILOT_VERSION_DATA::DEFAULT
        })
    }

    fn text(s: &str) -> MavMessage {
        MavMessage::STATUSTEXT(mavlink::dialects::ardupilotmega::STATUSTEXT_DATA {
            text: mavlink::types::CharArray::from(s),
            ..Default::default()
        })
    }

    fn param(name: &str, value: f32) -> MavMessage {
        MavMessage::PARAM_VALUE(mavlink::dialects::ardupilotmega::PARAM_VALUE_DATA {
            param_value: value,
            param_count: 1,
            param_index: 0,
            param_id: mavlink::types::CharArray::from(name),
            param_type: mavlink::dialects::ardupilotmega::MavParamType::MAV_PARAM_TYPE_REAL32,
        })
    }

    fn is_param_set(m: &MavMessage) -> bool {
        matches!(m, MavMessage::PARAM_SET(_))
    }

    fn interval_ack() -> MavMessage {
        MavMessage::COMMAND_ACK(mavlink::dialects::ardupilotmega::COMMAND_ACK_DATA {
            command: MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
            result: MavResult::MAV_RESULT_ACCEPTED,
            ..Default::default()
        })
    }

    fn is_version_request(m: &MavMessage) -> bool {
        matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_REQUEST_MESSAGE)
    }

    // REQUEST_DATA_STREAM è superato nel dialetto, ma è proprio quello che si prova.
    #[allow(deprecated)]
    fn is_legacy_request(m: &MavMessage) -> bool {
        matches!(m, MavMessage::REQUEST_DATA_STREAM(_))
    }

    const BOARD: (u32, u8) = (1, 1);

    /// Il worker collegato in memoria alla scheda `BOARD`, con il tempo
    /// virtuale: ogni istante è in ms dall'inizio, uguale per l'orologio del
    /// worker e per l'ora di sistema del veicolo.
    struct Bench {
        w: Worker,
        t: Arc<Recorder>,
        t0: Instant,
        w0: SystemTime,
        mavtype: MavType,
        /// L'ultimo istante a cui è arrivato `run_until`.
        now_ms: u64,
    }

    impl Bench {
        /// Collegato dall'heartbeat di `BOARD`, che dichiara `mavtype`, a 0 ms.
        fn connected(mavtype: MavType) -> Bench {
            let mut w = Worker::new(
                Arc::new(RwLock::new(Shared::default())),
                Box::new(|| {}),
                Instant::now(),
            );
            let t = Recorder::new();
            let t0 = Instant::now();
            w.attach(t.clone(), t0);
            let mut b = Bench {
                w,
                t,
                t0,
                w0: SystemTime::now(),
                mavtype,
                now_ms: 0,
            };
            b.from(0, BOARD, &board_heartbeat(mavtype));
            assert_eq!(b.w.stats.state, LinkState::Connected);
            b
        }

        fn at(&self, ms: u64) -> (Instant, SystemTime) {
            let d = Duration::from_millis(ms);
            (self.t0 + d, self.w0 + d)
        }

        /// `m` da `(sistema, componente)` a `ms`.
        fn from(&mut self, ms: u64, (system, component): (u32, u8), m: &MavMessage) {
            let (now, wall) = self.at(ms);
            self.w
                .on_message_at(&header(system, component), m, now, wall);
        }

        /// Un heartbeat di `BOARD` a `ms`.
        fn beat(&mut self, ms: u64) {
            let mavtype = self.mavtype;
            self.from(ms, BOARD, &board_heartbeat(mavtype));
        }

        fn tick(&mut self, ms: u64) {
            let (now, _) = self.at(ms);
            self.w.tick(now);
        }

        /// `m` da `BOARD` a `ms` sull'orologio monotono, con l'ora di sistema
        /// `wall` scelta dal test.
        fn message_at_wall(&mut self, ms: u64, wall: SystemTime, m: &MavMessage) {
            let (now, _) = self.at(ms);
            self.w
                .on_message_at(&header(BOARD.0, BOARD.1), m, now, wall);
        }

        /// Uno scaricamento dei parametri finito, con il solo `name` a 1.
        fn download(&mut self, ms: u64, name: &str) {
            self.from(ms, BOARD, &param(name, 1.0));
            assert_eq!(*self.w.params.state(), crate::params::Download::Complete);
        }

        /// Scrive `name` a 2 a `ms`: l'ultimo esito nel registro, se la
        /// scrittura è stata rifiutata; `None` se è partita.
        fn write(&mut self, ms: u64, name: &str) -> Option<WriteError> {
            let (now, _) = self.at(ms);
            let logged = self.w.write_count;
            self.w.write_param(name, 2.0, now);
            if self.w.write_count == logged {
                return None;
            }
            match self.w.write_log.back() {
                Some((n, Err(e))) if n == name => Some(*e),
                other => panic!("esito inatteso: {other:?}"),
            }
        }

        /// Fino a `ms` la scheda manda un heartbeat a ogni secondo intero
        /// (niente Lost, niente riprese dopo un buco); poi un giro a `ms`.
        fn run_until(&mut self, ms: u64) {
            let mut beat = (self.now_ms / 1000 + 1) * 1000;
            while beat <= ms {
                self.from(beat, BOARD, &board_heartbeat(self.mavtype));
                beat += 1000;
            }
            self.tick(ms);
            self.now_ms = ms;
        }

        /// Come `run_until`, con un ATTITUDE 10 ms dopo ogni heartbeat, fino a
        /// `ms` (l'orologio
        /// della scheda a 60 s più l'istante): i flussi arrivano e la
        /// sorveglianza non ha niente da chiedere.
        fn run_streaming_until(&mut self, ms: u64) {
            let mut beat = (self.now_ms / 1000 + 1) * 1000;
            while beat <= ms {
                self.from(beat, BOARD, &board_heartbeat(self.mavtype));
                if beat + 10 <= ms {
                    let clock = u32::try_from(60_000 + beat + 10).unwrap_or(u32::MAX);
                    self.from(beat + 10, BOARD, &attitude(clock));
                }
                beat += 1000;
            }
            self.tick(ms);
            self.now_ms = ms;
        }

        fn sent(&self, f: impl Fn(&MavMessage) -> bool) -> usize {
            self.t.count(f)
        }

        fn texts(&self) -> Vec<&str> {
            self.w
                .vehicle
                .texts
                .iter()
                .map(|t| t.text.as_str())
                .collect()
        }

        fn uid(&self) -> Option<BoardUid> {
            self.w.stats.board.map(|b| b.uid)
        }
    }

    fn known(uid: u64) -> Option<BoardUid> {
        Some(BoardUid::Known { uid, uid2: [0; 18] })
    }

    #[test]
    fn the_transport_follows_the_target_and_lets_go_on_lost() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        assert_eq!(*lock(&b.t.followed), [Some((1, 1))]);
        *lock(&b.t.ignored) = 3;
        b.tick(100);
        assert_eq!(b.w.stats.ignored_datagrams, 3);
        // 3 s di silenzio non bastano; oltre, Lost libera l'indirizzo.
        b.tick(3000);
        assert_eq!(b.w.stats.state, LinkState::Connected);
        b.tick(3100);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        assert_eq!(*lock(&b.t.followed), [Some((1, 1)), None]);
        // L'heartbeat che torna lo fissa di nuovo.
        b.from(3200, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.state, LinkState::Connected);
        assert_eq!(*lock(&b.t.followed), [Some((1, 1)), None, Some((1, 1))]);
    }

    /// Il giro tratta prima i messaggi già arrivati: un heartbeat arrivato a
    /// 2,9 s e ancora in coda al giro di 3,1 s (il worker in ritardo) non fa
    /// perdere il collegamento (`tick_after_arrived`). Per il SERVO_OUTPUT_RAW
    /// che il rinnovo dei motori cerca vedi
    /// `a_renewal_reads_the_servo_output_already_arrived`.
    #[test]
    fn a_tick_first_reads_what_has_already_arrived() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        let (tx, rx) = crossbeam_channel::unbounded();
        if let Some(link) = b.w.link.as_mut() {
            link.incoming = rx;
        }
        let (at, _) = b.at(2900);
        let beat = board_heartbeat(MavType::MAV_TYPE_QUADROTOR);
        tx.send(Ok((at, Frame::Message(header(BOARD.0, BOARD.1), beat))))
            .expect("coda");
        let (now, _) = b.at(3100);
        b.w.tick_after_arrived(|| now, SystemTime::now());
        assert!(tx.is_empty());
        assert_eq!(b.w.stats.state, LinkState::Connected);
    }

    /// L'istante del giro si prende dopo lo smaltimento: le scadenze non si
    /// valutano in ritardo del tempo di trattare la coda.
    #[test]
    fn the_tick_instant_is_taken_after_the_queue() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        let (tx, rx) = crossbeam_channel::unbounded();
        if let Some(link) = b.w.link.as_mut() {
            link.incoming = rx;
        }
        let (at, _) = b.at(100);
        let beat = board_heartbeat(MavType::MAV_TYPE_QUADROTOR);
        tx.send(Ok((at, Frame::Message(header(BOARD.0, BOARD.1), beat))))
            .expect("coda");
        let left = std::cell::Cell::new(None);
        let (now, _) = b.at(200);
        b.w.tick_after_arrived(
            || {
                left.set(Some(tx.len()));
                now
            },
            SystemTime::now(),
        );
        assert_eq!(left.get(), Some(0), "istante preso prima dello smaltimento");
    }

    /// Un errore del trasporto in mezzo alla coda chiude il collegamento: lo
    /// smaltimento si ferma (il resto della coda non è più del collegamento) e
    /// il giro parte lo stesso, senza collegamento.
    #[test]
    fn a_transport_error_in_the_queue_stops_the_draining() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        let (tx, rx) = crossbeam_channel::unbounded();
        // Un ricevitore della prova: con il collegamento tolto la coda resta
        // aperta e si può contare.
        let _kept = rx.clone();
        if let Some(link) = b.w.link.as_mut() {
            link.incoming = rx;
        }
        tx.send(Err(io::ErrorKind::ConnectionAborted.into()))
            .expect("coda");
        let (at, _) = b.at(100);
        let beat = board_heartbeat(MavType::MAV_TYPE_QUADROTOR);
        tx.send(Ok((at, Frame::Message(header(BOARD.0, BOARD.1), beat))))
            .expect("coda");
        let ticked = std::cell::Cell::new(false);
        let (now, _) = b.at(200);
        b.w.tick_after_arrived(
            || {
                ticked.set(true);
                now
            },
            SystemTime::now(),
        );
        assert_eq!(tx.len(), 1, "smaltito anche dopo l'errore");
        assert!(b.w.link.is_none());
        assert!(matches!(b.w.stats.state, LinkState::Failed(_)));
        assert!(ticked.get(), "il giro non è partito");
    }

    /// Lo smaltimento tratta solo quello che c'era all'inizio: un flusso che
    /// continua ad arrivare (qui ogni invio della GCS rimette in coda un
    /// heartbeat) resta per il giro dopo e non tiene fermo questo.
    #[test]
    fn the_draining_stops_at_what_was_there() {
        let mut w = Worker::new(
            Arc::new(RwLock::new(Shared::default())),
            Box::new(|| {}),
            Instant::now(),
        );
        let t = Recorder::new();
        let t0 = Instant::now();
        w.attach(t.clone(), t0);
        let (tx, rx) = crossbeam_channel::unbounded();
        if let Some(link) = w.link.as_mut() {
            link.incoming = rx;
        }
        *lock(&t.echo) = Some((tx.clone(), t0));
        let before = t.count(|_| true);
        let beat = board_heartbeat(MavType::MAV_TYPE_QUADROTOR);
        tx.send(Ok((t0, Frame::Message(header(BOARD.0, BOARD.1), beat))))
            .expect("coda");
        w.tick_after_arrived(|| t0 + Duration::from_millis(100), SystemTime::now());
        assert_eq!(w.stats.state, LinkState::Connected);
        let sent = t.count(|_| true) - before;
        assert!(sent > 0, "nessun invio all'ingresso in Connected");
        assert_eq!(
            tx.len(),
            sent,
            "trattati anche gli arrivi durante lo smaltimento"
        );
    }

    #[test]
    fn only_the_target_counts_in_the_rates() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        // Un altro sistema e un altro componente dello stesso sistema.
        b.from(0, (2, 1), &attitude(1));
        b.from(0, (1, 2), &attitude(1));
        b.from(0, (2, 1), &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        b.from(0, BOARD, &attitude(1));
        let (now, _) = b.at(0);
        b.w.measure(now);
        // L'heartbeat e l'ATTITUDE del bersaglio, nella finestra di 2 s.
        assert_eq!(b.w.stats.msgs_per_sec, 1.0);
        assert_eq!(b.w.stats.rate_by_msg.get("HEARTBEAT"), Some(&0.5));
        assert_eq!(b.w.stats.rate_by_msg.get("ATTITUDE"), Some(&0.5));
    }

    #[test]
    fn the_version_is_asked_again_until_it_arrives() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        assert_eq!(b.sent(is_version_request), 1);
        // Dopo 2, 4, 8 e 16 s senza risposta; poi ogni 16 s, senza fine.
        for (ms, asked) in [
            (1999, 1),
            (2000, 2),
            (5999, 2),
            (6000, 3),
            (13_999, 3),
            (14_000, 4),
            (29_999, 4),
            (30_000, 5),
            (45_999, 5),
            (46_000, 6),
            (61_999, 6),
            (62_000, 7),
        ] {
            b.run_until(ms);
            assert_eq!(b.sent(is_version_request), asked, "a {ms} ms");
            // Le cinque richieste in programma (fino a 30 s) senza risposta,
            // anche l'ultima per i suoi 16 s: la scheda non risponde.
            assert_eq!(b.w.stats.version_unanswered, ms >= 46_000, "a {ms} ms");
        }
        for s in 63..=126 {
            b.run_until(s * 1000);
        }
        // 78, 94, 110 e 126 s.
        assert_eq!(b.sent(is_version_request), 11);
        // Arrivata la versione si smette, e la scheda risponde.
        b.from(126_100, BOARD, &version(0));
        assert!(!b.w.stats.version_unanswered);
        b.run_until(200_000);
        assert_eq!(b.sent(is_version_request), 11);
    }

    #[test]
    fn the_version_is_not_asked_again_once_it_arrived() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.run_until(40_000);
        assert_eq!(b.sent(is_version_request), 1);
    }

    #[test]
    fn without_ack_a_copter_falls_back_and_says_so() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        assert_eq!(b.w.stats.streams, StreamRequest::Waiting);
        b.run_until(1999);
        assert_eq!(b.sent(is_legacy_request), 0);
        assert_eq!(b.w.stats.streams, StreamRequest::Waiting);
        b.run_until(2000);
        assert_eq!(b.sent(is_legacy_request), 1);
        assert_eq!(b.w.stats.streams, StreamRequest::Legacy);
        // Un ACK arrivato tardi non cancella quello che è partito.
        b.from(2100, BOARD, &interval_ack());
        b.run_streaming_until(10_000);
        assert_eq!(b.sent(is_legacy_request), 1);
        assert_eq!(b.w.stats.streams, StreamRequest::Legacy);
    }

    #[test]
    fn without_ack_another_vehicle_gets_no_fallback() {
        let mut b = Bench::connected(MavType::MAV_TYPE_FIXED_WING);
        b.run_until(1999);
        assert_eq!(b.w.stats.streams, StreamRequest::Waiting);
        b.run_streaming_until(10_000);
        assert_eq!(b.sent(is_legacy_request), 0);
        assert_eq!(b.w.stats.streams, StreamRequest::Unanswered);
    }

    #[test]
    fn an_accepted_ack_needs_no_fallback() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(500, BOARD, &interval_ack());
        assert_eq!(b.w.stats.streams, StreamRequest::Intervals);
        b.run_streaming_until(10_000);
        assert_eq!(b.sent(is_legacy_request), 0);
        assert_eq!(b.w.stats.streams, StreamRequest::Intervals);
    }

    #[test]
    fn a_reboot_clears_the_vehicle_and_keeps_the_texts_from_the_first_sign_of_the_new_boot() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(200, BOARD, &text("prima"));
        b.from(300, BOARD, &attitude(5000));
        b.from(400, BOARD, &attitude(5100));
        assert!(b.w.vehicle.firmware.is_some());
        assert_eq!(b.uid(), known(1));
        // 2,3 s di silenzio, poi un testo e l'orologio della scheda tornato
        // indietro, confermato dal secondo ATTITUDE; in mezzo, un testo
        // dell'avvio.
        b.from(2700, BOARD, &text("dopo il silenzio"));
        b.from(2800, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        b.from(2900, BOARD, &attitude(100));
        b.from(2950, BOARD, &text("ArduPilot Ready"));
        assert_eq!(b.w.stats.reboots, 0);
        // La ripresa (2,8 s senza heartbeat) ha già tolto la versione, che
        // torna con la risposta che conferma l'UID.
        assert_eq!(b.w.vehicle.firmware, None);
        assert!(b.w.vehicle.attitude.is_some());
        b.from(3000, BOARD, &attitude(150));
        // Dopo un silenzio un orologio indietro non dice chi è: il riavvio si
        // tiene finché la versione non dice che è la stessa scheda.
        assert_eq!(b.w.stats.reboots, 0);
        assert!(b.w.held_reboot.is_some());
        b.from(3050, BOARD, &text("avvio"));
        b.from(3100, BOARD, &version(1));
        assert_eq!(b.w.stats.reboots, 1);
        // L'ultimo heartbeat resta finché non ne arriva un altro.
        assert_eq!(b.w.vehicle.mav_type, Some(MavType::MAV_TYPE_QUADROTOR));
        // Restano i testi dal primo orologio tornato indietro (2900 ms).
        assert_eq!(b.texts(), ["ArduPilot Ready", "avvio"]);
        // L'UID si conferma di nuovo, con la versione chiesta dal riavvio: la
        // stessa scheda.
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
        b.from(3200, BOARD, &version(1));
        assert_eq!(b.uid(), known(1));
        assert_eq!(b.w.stats.board_changes, 0);
        assert_eq!(b.w.stats.target, Some((1, 1)));
    }

    #[test]
    fn a_fast_reboot_drops_the_texts_of_the_old_boot() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(200, BOARD, &text("vecchio avvio"));
        b.from(300, BOARD, &attitude(5000));
        b.from(400, BOARD, &attitude(5100));
        // Nessun silenzio: l'orologio torna indietro due volte di fila, con un
        // testo del nuovo avvio prima della conferma.
        b.from(500, BOARD, &attitude(10));
        b.from(550, BOARD, &text("prima della conferma"));
        b.from(600, BOARD, &attitude(110));
        assert_eq!(b.w.stats.reboots, 1);
        assert_eq!(b.texts(), ["prima della conferma"]);
        b.from(700, BOARD, &text("nuovo avvio"));
        assert_eq!(b.texts(), ["prima della conferma", "nuovo avvio"]);
    }

    #[test]
    fn the_first_sign_of_a_reboot_is_the_earliest_among_the_messages() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(200, BOARD, &attitude(5000));
        b.from(250, BOARD, &pressure(5050));
        b.from(300, BOARD, &text("vecchio avvio"));
        // Il barometro torna indietro per primo, poi l'ATTITUDE, due volte.
        b.from(400, BOARD, &pressure(20));
        b.from(450, BOARD, &text("da tenere"));
        b.from(500, BOARD, &attitude(30));
        b.from(600, BOARD, &attitude(130));
        assert_eq!(b.w.stats.reboots, 1);
        assert_eq!(b.texts(), ["da tenere"]);
    }

    #[test]
    fn the_texts_kept_after_a_reboot_ignore_the_wall_clock() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        let hour = Duration::from_secs(3600);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(200, BOARD, &attitude(5000));
        // Un testo del vecchio avvio con l'orologio di sistema avanti di
        // un'ora, poi l'orologio torna indietro di due ore.
        b.message_at_wall(300, b.w0 + hour, &text("vecchio avvio"));
        b.from(400, BOARD, &attitude(10));
        b.message_at_wall(450, b.w0 - hour, &text("nuovo avvio"));
        b.from(500, BOARD, &attitude(110));
        assert_eq!(b.w.stats.reboots, 1);
        assert_eq!(b.texts(), ["nuovo avvio"]);
    }

    #[test]
    fn armed_stays_what_the_last_heartbeat_said_across_a_reboot() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        let armed = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            custom_mode: 5,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            ..HEARTBEAT_DATA::DEFAULT
        });
        // La versione prima dell'heartbeat armato: l'UID è noto a
        // quell'heartbeat, e il riavvio dopo è della stessa scheda.
        b.from(50, BOARD, &version(1));
        b.from(100, BOARD, &armed);
        b.from(200, BOARD, &attitude(5000));
        b.from(300, BOARD, &attitude(10));
        b.from(400, BOARD, &attitude(20));
        assert_eq!(b.w.stats.reboots, 1);
        // Mai "disarmato" per difetto: l'ultima cosa che la scheda ha detto.
        assert!(b.w.vehicle.armed);
        assert_eq!(b.w.vehicle.custom_mode, Some(5));
        assert_eq!(b.w.vehicle.mode, Some("Loiter"));
        // Il prossimo heartbeat la sostituisce.
        b.from(500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert!(!b.w.vehicle.armed);
    }

    /// Collegato, con l'UID 1 noto prima del silenzio, un testo "prima" a 200
    /// ms, Lost a 3200 ms, un testo "avvio" a 5000 ms e l'heartbeat a 5100
    /// ms: la stessa scheda è tornata.
    fn returned_after_lost() -> Bench {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        // L'heartbeat dopo la versione: l'UID è noto prima del silenzio.
        b.beat(150);
        b.from(200, BOARD, &text("prima"));
        b.tick(3200);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        // Mentre è persa i suoi valori restano.
        assert!(b.w.vehicle.firmware.is_some());
        b.from(5000, BOARD, &text("avvio"));
        b.from(5100, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.state, LinkState::Connected);
        b
    }

    #[test]
    fn after_lost_the_same_board_comes_back_with_a_fresh_vehicle_and_its_history() {
        let mut b = returned_after_lost();
        assert_eq!(b.w.vehicle.firmware, None);
        assert_eq!(b.w.vehicle.mav_type, Some(MavType::MAV_TYPE_QUADROTOR));
        // La storia resta: una caduta del collegamento non la cancella. Il
        // silenzio va dall'ultimo heartbeat al primo messaggio dopo.
        assert_eq!(b.texts(), ["prima", "avvio"]);
        let (lost_seen, lost_at) = b.at(150);
        let (back_seen, back_at) = b.at(5000);
        assert_eq!(
            b.w.vehicle.gaps,
            [LinkGap {
                lost_at,
                lost_seen,
                back_at,
                back_seen,
                kind: GapKind::Long,
                confirmed: false,
            }]
        );
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
        b.from(5200, BOARD, &version(1));
        assert_eq!(b.w.stats.board_changes, 0);
        assert_eq!(b.texts(), ["prima", "avvio"]);
    }

    #[test]
    fn after_lost_another_uid_drops_the_history_before_the_silence() {
        let mut b = returned_after_lost();
        b.from(5200, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.texts(), ["avvio"]);
        assert!(b.w.vehicle.gaps.is_empty());
    }

    #[test]
    fn a_prearm_reason_from_before_a_60_s_loss_is_not_current_after_the_return() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(
            200,
            BOARD,
            &text("PreArm: Compass calibrated requires reboot"),
        );
        b.tick(3200);
        b.beat(60_200);
        assert_eq!(b.w.stats.state, LinkState::Connected);
        let (_, now) = b.at(60_300);
        let window = Duration::from_secs(45);
        // Nella storia resta, come motivo attuale no.
        assert_eq!(b.texts(), ["PreArm: Compass calibrated requires reboot"]);
        assert!(b.w.vehicle.prearm_messages(now, window).is_empty());
        // Anche con una finestra che lo comprenderebbe: è di prima del buco.
        assert!(b
            .w
            .vehicle
            .prearm_messages(now, Duration::from_secs(3600))
            .is_empty());
    }

    #[test]
    fn a_tcp_reopen_keeps_the_history_of_the_same_board_only() {
        for (other, kept) in [(false, vec!["prima", "dopo"]), (true, vec!["dopo"])] {
            let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
            b.from(100, BOARD, &version(1));
            b.beat(150);
            b.from(200, BOARD, &text("prima"));
            // La scheda chiude il TCP; la riapertura riesce.
            let (now, _) = b.at(1000);
            b.w.retry_later(LinkError::Other("chiuso".to_string()), now);
            let (now, _) = b.at(3000);
            let t = b.t.clone();
            b.w.attach(t, now);
            assert_eq!(b.w.stats.state, LinkState::WaitingForVehicle);
            let board = if other { (2, 1) } else { BOARD };
            b.from(4000, board, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
            b.from(4100, board, &text("dopo"));
            assert_eq!(b.texts(), kept, "un'altra: {other}");
            assert_eq!(b.w.vehicle.gaps.len(), usize::from(!other));
            if !other {
                let (lost_seen, _) = b.at(150);
                let (back_seen, _) = b.at(4000);
                let g = b.w.vehicle.gaps[0];
                assert_eq!((g.lost_seen, g.back_seen), (lost_seen, back_seen));
            }
        }
    }

    #[test]
    fn a_new_connection_forgets_the_history() {
        let mut b = returned_after_lost();
        b.w.reset(LinkState::Disconnected, Instant::now());
        assert!(b.texts().is_empty());
        assert!(b.w.vehicle.gaps.is_empty());
        assert_eq!(b.w.stats.last_heartbeat_at, None);
    }

    /// L'identità pubblicata, come la legge chi mostra.
    fn published_identity(b: &mut Bench) -> bool {
        b.w.publish(Instant::now());
        b.w.shared.read().is_ok_and(|s| s.link.identity_confirmed)
    }

    #[test]
    fn after_a_return_the_old_texts_wait_for_the_identity() {
        // Prima del silenzio l'identità è dimostrata.
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        assert!(published_identity(&mut b));
        // Al ritorno i testi di prima ci sono e l'identità no: la finestra in
        // cui chi mostra deve segnarli.
        let mut b = returned_after_lost();
        assert_eq!(b.texts(), ["prima", "avvio"]);
        assert!(!published_identity(&mut b));
        // Chiusa da una parte: lo stesso UID, i testi restano.
        b.from(5200, BOARD, &version(1));
        assert!(published_identity(&mut b));
        assert_eq!(b.texts(), ["prima", "avvio"]);
        // Dall'altra: un altro UID, i testi di prima spariscono nello stesso
        // messaggio, e restano solo quelli della scheda che parla adesso.
        let mut b = returned_after_lost();
        b.from(5200, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.texts(), ["avvio"]);
        assert!(b.w.vehicle.gaps.is_empty());
    }

    #[test]
    fn after_lost_with_the_uid_never_received_the_old_texts_go_at_the_first_heartbeat() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(200, BOARD, &text("prima"));
        b.tick(3200);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        b.from(5000, BOARD, &text("avvio"));
        // Stesso SYSID, ma che sia la stessa scheda non si può dimostrare.
        b.from(5100, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.texts(), ["avvio"]);
        assert!(b.w.vehicle.gaps.is_empty());
    }

    #[test]
    fn a_return_is_never_before_its_loss_when_only_heartbeats_are_missing() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(200, BOARD, &text("a"));
        // Un silenzio vero.
        b.tick(3200);
        b.from(5000, BOARD, &text("b"));
        b.beat(5100);
        b.beat(6000);
        b.from(6100, BOARD, &text("c"));
        // Un collegamento che perde: mancano solo gli heartbeat, il resto arriva.
        for k in 0..8 {
            b.from(6500 + 500 * k, BOARD, &attitude(10_000 + 500 * k as u32));
            b.tick(6500 + 500 * k);
        }
        assert_eq!(b.w.stats.state, LinkState::Lost);
        b.beat(10_100);
        // "Perso" con gli altri messaggi che arrivavano: un'interruzione di soli
        // heartbeat, che non nasconde "c" (arrivato senza silenzio).
        assert_eq!(b.w.vehicle.gaps[1].kind, GapKind::HeartbeatsOnly);
        assert_eq!(last_current(&b), Some("c"));
        b.from(10_200, BOARD, &text("d"));
        let gaps = &b.w.vehicle.gaps;
        assert_eq!(gaps.len(), 2);
        assert!(gaps.iter().all(|g| g.lost_seen <= g.back_seen), "{gaps:?}");
        // Il secondo va dall'heartbeat delle 6000 al ritorno dell'heartbeat.
        let g = gaps[1];
        assert_eq!((g.lost_seen, g.back_seen), (b.at(6000).0, b.at(10_100).0));
        assert_eq!((g.lost_at, g.back_at), (b.at(6000).1, b.at(10_100).1));
        // "c" sta prima del secondo silenzio, "d" dopo.
        let arrived = |name: &str| {
            b.w.vehicle
                .texts
                .iter()
                .find(|t| t.text == name)
                .map(|t| t.arrived)
        };
        assert!(arrived("c").is_some_and(|a| a < g.back_seen));
        assert!(arrived("d").is_some_and(|a| a >= g.back_seen));
    }

    #[test]
    fn a_short_resume_marks_the_silence_and_keeps_the_telemetry() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(200, BOARD, &attitude(1000));
        b.from(250, BOARD, &text("a"));
        // 2,35 s senza messaggi: una ripresa, non Lost.
        b.beat(2600);
        assert_eq!(b.w.stats.state, LinkState::Connected);
        assert!(b.w.vehicle.attitude.is_some());
        assert_eq!(b.texts(), ["a"]);
        let g = b.w.vehicle.gaps[0];
        assert_eq!((g.lost_seen, g.back_seen), (b.at(150).0, b.at(2600).0));
        assert_eq!(g.kind, GapKind::Short);
        assert!(!published_identity(&mut b));
        assert!(b.w.vehicle.last_current_text().is_none());
    }

    /// Il motivo PreArm della prova, e se è attuale a `ms`.
    fn reason_is_current(b: &Bench, ms: u64) -> bool {
        let (_, now) = b.at(ms);
        !b.w.vehicle
            .prearm_messages(now, Duration::from_secs(45))
            .is_empty()
    }

    /// L'ultimo testo attuale per il piè di pagina.
    fn last_current(b: &Bench) -> Option<&str> {
        b.w.vehicle.last_current_text().map(|t| t.text.as_str())
    }

    #[test]
    fn after_a_short_resume_the_old_texts_count_again_once_the_identity_is_proven() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(
            250,
            BOARD,
            &text("PreArm: Compass calibrated requires reboot"),
        );
        // Un heartbeat perso con 2,35 s senza messaggi: ripresa corta.
        b.beat(2600);
        assert_eq!(b.w.vehicle.gaps[0].kind, GapKind::Short);
        // Finché l'identità non è riconfermata, non è attuale.
        assert_eq!(last_current(&b), None);
        assert!(!reason_is_current(&b, 2700));
        // Lo stesso UID: torna attuale, nel piè di pagina e fra i motivi.
        b.from(2800, BOARD, &version(1));
        assert!(published_identity(&mut b));
        assert_eq!(
            last_current(&b),
            Some("PreArm: Compass calibrated requires reboot")
        );
        assert!(reason_is_current(&b, 2900));
        // La riga dell'interruzione resta nella storia.
        assert_eq!(b.w.vehicle.gaps.len(), 1);
    }

    #[test]
    fn after_lost_the_old_texts_stay_hidden_even_with_the_identity_proven() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(
            250,
            BOARD,
            &text("PreArm: Compass calibrated requires reboot"),
        );
        b.tick(3200);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        b.beat(5000);
        b.from(5100, BOARD, &version(1));
        assert!(published_identity(&mut b));
        assert_eq!(b.w.vehicle.gaps[0].kind, GapKind::Long);
        assert_eq!(last_current(&b), None);
        assert!(!reason_is_current(&b, 5200));
    }

    #[test]
    fn a_text_that_arrived_without_a_silence_is_never_hidden() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        // Manca un heartbeat, gli altri messaggi arrivano, e un testo in mezzo.
        for k in 0..5 {
            b.from(500 + 500 * k, BOARD, &attitude(1000 + 500 * k as u32));
        }
        b.from(1800, BOARD, &text("PreArm: Throttle too high"));
        b.beat(2600);
        let g = b.w.vehicle.gaps[0];
        assert_eq!(g.kind, GapKind::HeartbeatsOnly);
        assert_eq!((g.lost_seen, g.back_seen), (b.at(150).0, b.at(2600).0));
        // Prima della risposta della versione, il testo è già attuale.
        assert!(!published_identity(&mut b));
        assert_eq!(last_current(&b), Some("PreArm: Throttle too high"));
        assert!(reason_is_current(&b, 2700));
    }

    #[test]
    fn after_a_reopen_a_late_heartbeat_with_messages_flowing_is_heartbeats_only() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(200, BOARD, &text("prima"));
        let (now, _) = b.at(1000);
        b.w.retry_later(LinkError::Other("chiuso".to_string()), now);
        let t = b.t.clone();
        b.w.attach(t, b.at(3000).0);
        // Il primo heartbeat dopo la riapertura è anche il primo messaggio: è lui
        // il ritorno, e l'ultimo heartbeat.
        b.beat(4000);
        b.from(4050, BOARD, &version(1));
        // I flussi arrivano, l'heartbeat dopo tarda 2,4 s.
        for k in 0..4 {
            b.from(4500 + 500 * k, BOARD, &attitude(1000 + 500 * k as u32));
        }
        b.beat(6400);
        let g = *b.w.vehicle.gaps.back().expect("interruzione");
        assert_eq!(g.kind, GapKind::HeartbeatsOnly);
        // Non "dalle T alle T": dall'heartbeat della riapertura a quello di adesso.
        assert_eq!((g.lost_seen, g.back_seen), (b.at(4000).0, b.at(6400).0));
    }

    #[test]
    fn a_resume_needs_more_than_two_seconds_between_heartbeats() {
        for (late, resumed) in [(2000, 0), (2001, 1)] {
            let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
            b.from(100, BOARD, &version(1));
            b.beat(150);
            b.from(200, BOARD, &text("prima"));
            b.beat(150 + late);
            assert_eq!(b.w.stats.resumed_after_gap, resumed, "{late} ms");
            assert_eq!(b.w.vehicle.gaps.len(), resumed as usize, "{late} ms");
        }
    }

    #[test]
    fn the_wall_time_of_the_last_heartbeat_is_published_and_survives_a_reopen() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.beat(1500);
        assert_eq!(b.w.stats.last_heartbeat_at, Some(b.at(1500).1));
        let (now, _) = b.at(2000);
        b.w.retry_later(LinkError::Other("chiuso".to_string()), now);
        let t = b.t.clone();
        b.w.attach(t, b.at(3000).0);
        assert_eq!(b.w.stats.last_heartbeat_at, Some(b.at(1500).1));
    }

    #[test]
    fn another_board_after_lost_is_followed_and_counted() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.from(200, BOARD, &text("prima"));
        // Prima di Lost un'altra scheda non si segue.
        b.from(300, (2, 1), &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.target, Some((1, 1)));
        b.tick(3100);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        // Dopo Lost, il primo heartbeat sceglie: un'altra scheda.
        b.from(3200, (2, 1), &attitude(1));
        assert_eq!(b.w.stats.target, Some((1, 1)), "solo da un heartbeat");
        b.from(3300, (2, 1), &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.target, Some((2, 1)));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.w.stats.state, LinkState::Connected);
        assert_eq!(lock(&b.t.followed).last(), Some(&Some((2, 1))));
        assert_eq!(b.w.vehicle.firmware, None);
        assert!(b.texts().is_empty());
        // Quella di prima non si ascolta più.
        b.from(3400, BOARD, &attitude(1));
        assert_eq!(b.w.vehicle.attitude, None);
        // Il primo UID della nuova scheda non è un cambio.
        b.from(3500, (2, 1), &version(7));
        assert_eq!(b.w.stats.board_changes, 1);
        b.from(3600, (2, 1), &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        // Stesso SYSID e un altro UID: un'altra scheda anche così.
        b.tick(7000);
        b.from(7100, (2, 1), &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 1, "UID non ancora confermato");
        b.from(7200, (2, 1), &version(8));
        assert_eq!(b.w.stats.board_changes, 2);
        b.from(7300, (2, 1), &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        // Una scheda che non dà l'UID non è quella con l'UID.
        b.tick(11_000);
        b.from(
            11_100,
            (2, 1),
            &board_heartbeat(MavType::MAV_TYPE_QUADROTOR),
        );
        b.from(11_200, (2, 1), &version(0));
        assert_eq!(b.uid(), Some(BoardUid::NotReported));
        assert_eq!(b.w.stats.board_changes, 3);
        b.from(
            11_300,
            (2, 1),
            &board_heartbeat(MavType::MAV_TYPE_QUADROTOR),
        );
        // La stessa di prima che torna: niente di nuovo.
        b.tick(15_000);
        b.from(
            15_100,
            (2, 1),
            &board_heartbeat(MavType::MAV_TYPE_QUADROTOR),
        );
        b.from(15_200, (2, 1), &version(0));
        assert_eq!(b.w.stats.board_changes, 3);
    }

    #[test]
    fn a_reopened_link_compares_the_board_and_a_new_connect_does_not() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        // Riapertura TCP: dall'altra parte risponde un altro sistema.
        let (now, _) = b.at(1000);
        b.w.attach(Recorder::new(), now);
        assert_eq!(b.w.stats.board, None);
        b.from(1100, (3, 1), &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 1);
        // Un `Connect` nuovo è una scelta dell'utente: si riparte da zero.
        b.w.reset(LinkState::Connecting, Instant::now());
        assert_eq!((b.w.stats.board, b.w.stats.board_changes), (None, 0));
        let (now, _) = b.at(2000);
        b.w.attach(Recorder::new(), now);
        b.from(2100, (4, 1), &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 0);
        assert_eq!(
            b.w.stats.board,
            Some(BoardIdentity {
                system: 4,
                component: 1,
                uid: BoardUid::Unknown
            })
        );
    }

    #[test]
    fn a_board_whose_uid_never_arrived_is_another_when_it_returns_after_lost() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.download(100, "SOLO_A");
        b.from(200, BOARD, &attitude(5000));
        b.tick(3100);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        // Lo stesso SYSID torna: senza l'UID di prima non si sa se è la stessa.
        b.from(4000, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.w.stats.state, LinkState::Connected);
        // Niente della scheda di prima: parametri riscaricati da un elenco
        // vuoto, veicolo da capo.
        assert!(b.w.params.get("SOLO_A").is_none());
        assert!(matches!(
            b.w.params.state(),
            crate::params::Download::Running { .. }
        ));
        assert_eq!(b.w.vehicle.attitude, None);
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
        // Il primo UID dopo non conta di nuovo.
        b.from(4100, BOARD, &version(5));
        assert_eq!(b.w.stats.board_changes, 1);
    }

    #[test]
    fn a_board_whose_uid_never_arrived_is_another_after_a_reboot() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.download(100, "SOLO_A");
        b.from(200, BOARD, &attitude(5000));
        b.from(300, BOARD, &attitude(10));
        b.from(400, BOARD, &attitude(20));
        // Contata come un'altra scheda, non come un riavvio.
        assert_eq!((b.w.stats.board_changes, b.w.stats.reboots), (1, 0));
        assert!(b.w.params.get("SOLO_A").is_none());
        assert!(matches!(
            b.w.params.state(),
            crate::params::Download::Running { .. }
        ));
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
    }

    fn armed_heartbeat() -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            ..HEARTBEAT_DATA::DEFAULT
        })
    }

    /// La sessione di volo del worker: armamenti, inizio del tempo da armato,
    /// punti e revisione della traccia, ultima posizione nota.
    fn session(
        b: &Bench,
    ) -> (
        u32,
        Option<Instant>,
        usize,
        u64,
        Option<crate::flight::session::LastFix>,
    ) {
        let s = &b.w.vehicle.session;
        (
            s.arm_events,
            s.armed_since,
            s.track.len(),
            s.track.revision(),
            s.last_fix,
        )
    }

    /// EKF_STATUS_REPORT che garantisce la posizione orizzontale.
    fn proven_ekf() -> MavMessage {
        MavMessage::EKF_STATUS_REPORT(mavlink::dialects::ardupilotmega::EKF_STATUS_REPORT_DATA {
            flags: mavlink::dialects::ardupilotmega::EkfStatusFlags::EKF_POS_HORIZ_ABS,
            ..Default::default()
        })
    }

    /// GLOBAL_POSITION_INT alla latitudine `lat` (gradi × 10⁷), con
    /// l'orologio della scheda a `boot_ms`.
    fn fix(lat: i32, boot_ms: u32) -> MavMessage {
        MavMessage::GLOBAL_POSITION_INT(
            mavlink::dialects::ardupilotmega::GLOBAL_POSITION_INT_DATA {
                time_boot_ms: boot_ms,
                lat,
                lon: 109_916_000,
                ..Default::default()
            },
        )
    }

    /// Collegati, UID 3 confermato a un heartbeat armato a 200 ms, due punti
    /// in traccia a 3 m l'uno dall'altro, con l'orologio della scheda a 60 s
    /// più l'istante.
    fn armed_with_two_points() -> Bench {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(3));
        b.from(200, BOARD, &armed_heartbeat());
        b.from(300, BOARD, &proven_ekf());
        b.from(400, BOARD, &fix(454_384_000, 60_400));
        b.from(500, BOARD, &fix(454_384_270, 60_500));
        let (armed_at, _) = b.at(200);
        let s = session(&b);
        assert_eq!((s.0, s.1, s.2), (1, Some(armed_at), 2));
        assert!(s.4.is_some());
        b
    }

    #[test]
    fn a_reopen_of_the_same_board_keeps_the_flight_session() {
        let mut b = armed_with_two_points();
        let before = session(&b);
        let epoch = b.w.vehicle.session.epoch;
        // Il TCP si riapre: il veicolo non ha ancora un heartbeat, ma la
        // sessione resta finché non si sa chi risponde; il tempo da armato
        // aspetta la prova dell'orologio.
        let (now, _) = b.at(1000);
        b.w.attach(Recorder::new(), now);
        assert_eq!(b.w.vehicle.mav_type, None);
        assert_eq!(session(&b), (before.0, None, before.2, before.3, before.4));
        // Torna la stessa scheda, armata: non è un armamento nuovo, e tempo,
        // traccia e ultima posizione continuano (spec §2.5).
        b.from(1100, BOARD, &armed_heartbeat());
        b.from(1200, BOARD, &version(3));
        assert_eq!(b.w.stats.board_changes, 0);
        // Il tempo aspetta la prova dell'orologio (la riapertura ha perso
        // l'orologio che il collegamento seguiva), poi continua.
        assert_eq!(session(&b), (before.0, None, before.2, before.3, before.4));
        b.from(1250, BOARD, &attitude(61_250));
        assert_eq!(session(&b), before);
        // La sessione è la stessa: l'epoca non cambia (task 11b).
        assert_eq!(b.w.vehicle.session.epoch, epoch);
    }

    #[test]
    fn a_quick_reopen_after_a_reboot_needs_the_clock_proof() {
        let mut b = armed_with_two_points();
        // La scheda riparte e il TCP si riapre in meno di 3 s: né il
        // collegamento né un silenzio lo dicono. Torna armata.
        let (now, _) = b.at(1000);
        b.w.attach(Recorder::new(), now);
        b.from(1100, BOARD, &armed_heartbeat());
        assert_eq!(session(&b).1, None);
        // L'orologio della scheda è indietro: un altro avvio.
        b.from(1150, BOARD, &attitude(800));
        b.from(1200, BOARD, &proven_ekf());
        b.from(1300, BOARD, &fix(454_384_540, 950));
        assert_eq!(b.w.stats.reboots, 0, "il collegamento non lo vede");
        let s = session(&b);
        assert_eq!((s.0, s.1, s.2), (1, None, 3));
        // Il tratto si chiude per l'orologio (fra le due posizioni ci sono
        // 0,8 s, meno del buco che spezza la traccia).
        assert_eq!(b.w.vehicle.session.track.segments().len(), 2);
        b.from(1400, BOARD, &attitude(1050));
        assert_eq!(session(&b).1, None);
    }

    #[test]
    fn a_quick_reopen_of_the_same_boot_continues_after_the_proof() {
        let mut b = armed_with_two_points();
        let before = session(&b);
        let (now, _) = b.at(1000);
        b.w.attach(Recorder::new(), now);
        b.from(1100, BOARD, &armed_heartbeat());
        assert_eq!(session(&b).1, None);
        // L'orologio è andato avanti quanto il tempo: lo stesso avvio.
        b.from(1150, BOARD, &attitude(61_150));
        b.from(1200, BOARD, &proven_ekf());
        b.from(1300, BOARD, &fix(454_384_540, 61_300));
        let (armed_at, _) = b.at(200);
        let s = session(&b);
        assert_eq!((s.0, s.1, s.2), (before.0, Some(armed_at), 3));
        assert_eq!(b.w.vehicle.session.track.segments().len(), 1);
    }

    #[test]
    fn a_reopen_to_another_board_starts_a_new_session() {
        let mut b = armed_with_two_points();
        let (now, _) = b.at(1000);
        b.w.attach(Recorder::new(), now);
        b.from(1100, BOARD, &armed_heartbeat());
        // Finché l'UID non arriva, quella che risponde con lo stesso SYSID
        // entra nella sessione di prima (limite scritto nella spec §2.5).
        b.from(1150, BOARD, &proven_ekf());
        b.from(1160, BOARD, &fix(454_390_000, 3000));
        assert_eq!(b.w.vehicle.session.track.len(), 3);
        // L'UID dice che è un'altra: non resta niente.
        b.from(1200, BOARD, &version(4));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(session(&b), (0, None, 0, 0, None));
        // È già armata: un armamento senza inizio noto.
        b.from(1300, BOARD, &armed_heartbeat());
        assert_eq!(session(&b), (1, None, 0, 0, None));
    }

    #[test]
    fn a_new_connection_starts_a_new_session() {
        let mut b = armed_with_two_points();
        // Scollega: un collegamento nuovo non eredita niente (task 11b).
        let queued = b.t0;
        b.w.on_command(
            1,
            queued,
            Command::Disconnect,
            Instant::now,
            SystemTime::now(),
        );
        assert_eq!(session(&b), (0, None, 0, 0, None));
    }

    #[test]
    fn another_board_by_its_heartbeat_inherits_nothing() {
        let mut b = armed_with_two_points();
        b.tick(3600);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        // Dopo Lost risponde un altro sistema, già armato.
        b.from(4000, (2, 1), &armed_heartbeat());
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(session(&b), (1, None, 0, 0, None));
    }

    #[test]
    fn a_board_change_from_the_heartbeat_starts_a_new_epoch() {
        let mut b = armed_with_two_points();
        let old = b.w.vehicle.session.epoch;
        assert_eq!(session(&b).0, 1);
        b.tick(3600);
        // Un altro sistema già armato: azzerare e contare avvengono nello
        // stesso messaggio, e il numero resta 1 come quello di prima. Lo
        // dice l'epoca, nuova e più alta, nella stessa copia.
        b.from(4000, (2, 1), &armed_heartbeat());
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(session(&b).0, 1);
        assert!(b.w.vehicle.session.epoch > old);
        // Un collegamento nuovo: un'altra epoca ancora.
        let changed = b.w.vehicle.session.epoch;
        let queued = b.t0;
        b.w.on_command(
            1,
            queued,
            Command::Disconnect,
            Instant::now,
            SystemTime::now(),
        );
        assert!(b.w.vehicle.session.epoch > changed);
    }

    #[test]
    fn a_reboot_with_an_unproven_uid_starts_a_new_session() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &armed_heartbeat());
        b.from(150, BOARD, &proven_ekf());
        b.from(160, BOARD, &fix(454_384_000, 60_160));
        assert_eq!(session(&b).0, 1);
        // Senza UID la scheda ripartita può essere un'altra: si conta come
        // tale, e la sessione riparte vuota.
        b.from(200, BOARD, &attitude(5000));
        b.from(300, BOARD, &attitude(10));
        b.from(400, BOARD, &attitude(20));
        assert_eq!((b.w.stats.board_changes, b.w.stats.reboots), (1, 0));
        assert_eq!(session(&b), (0, None, 0, 0, None));
    }

    #[test]
    fn after_a_reboot_a_new_arming_has_its_start() {
        let mut b = armed_with_two_points();
        let points = session(&b).3;
        b.from(600, BOARD, &attitude(5000));
        b.from(700, BOARD, &attitude(10));
        b.from(800, BOARD, &attitude(20));
        assert_eq!(b.w.stats.reboots, 1);
        assert_eq!(session(&b).1, None);
        // La scheda ripartita si disarma e si riarma davanti a G-Controller:
        // un armamento con il suo inizio e una traccia nuova.
        b.from(900, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        b.from(1000, BOARD, &armed_heartbeat());
        let (armed_at, _) = b.at(1000);
        let s = session(&b);
        assert_eq!((s.0, s.1, s.2), (2, Some(armed_at), 0));
        assert!(s.3 > points);
    }

    #[test]
    fn a_board_whose_uid_never_arrived_is_another_after_a_reopen() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        let (now, _) = b.at(1000);
        b.w.attach(Recorder::new(), now);
        b.from(1100, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 1);
        // Con l'UID arrivato, la stessa scheda riaperta non è un'altra.
        b.from(1200, BOARD, &version(3));
        b.beat(1250);
        let (now, _) = b.at(2000);
        b.w.attach(Recorder::new(), now);
        b.from(2100, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        b.from(2200, BOARD, &version(3));
        assert_eq!(b.w.stats.board_changes, 1);
    }

    #[test]
    fn a_new_uid_after_a_short_gap_forgets_the_old_board() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.download(200, "SOLO_A");
        // Un riavvio della scheda 1, per avere un riavvio contato.
        b.from(300, BOARD, &attitude(5000));
        b.from(400, BOARD, &attitude(10));
        b.from(500, BOARD, &attitude(20));
        b.from(600, BOARD, &version(1));
        b.beat(650);
        b.download(700, "SOLO_A");
        assert_eq!(b.w.stats.reboots, 1);
        // 2,5 s di silenzio, senza Lost: la ripresa chiede di nuovo i flussi
        // e la versione, che arriva con un altro UID.
        b.from(3200, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.resumed_after_gap, 1);
        b.from(3300, BOARD, &attitude(2000));
        b.from(3400, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.w.stats.reboots, 0, "i riavvii erano dell'altra");
        assert!(b.w.params.get("SOLO_A").is_none());
        assert!(matches!(
            b.w.params.state(),
            crate::params::Download::Running { .. }
        ));
        assert_eq!(b.w.vehicle.attitude, None);
        // La versione appena arrivata è della scheda nuova, e resta.
        assert!(b.w.vehicle.firmware.is_some());
        assert_eq!(b.uid(), known(2));
        // Il suo orologio riparte: un valore più basso non è un riavvio.
        b.from(3500, BOARD, &attitude(100));
        b.from(3600, BOARD, &attitude(200));
        assert_eq!(b.w.stats.reboots, 0);
    }

    #[test]
    fn writes_wait_for_the_identity_of_the_board() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.download(100, "SOLO_A");
        // Prima di AUTOPILOT_VERSION non si scrive.
        assert_eq!(b.write(200, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        assert_eq!(b.sent(is_param_set), 0);
        assert_eq!(
            WriteError::BoardUnconfirmed.to_string(),
            "Identità della scheda non ancora confermata"
        );
        // Una scheda che risponde senza UID: l'identità è il SYSID, si scrive.
        b.from(300, BOARD, &version(0));
        assert_eq!(b.uid(), Some(BoardUid::NotReported));
        // La prima risposta vale per le scritture dal heartbeat dopo.
        assert_eq!(b.write(320, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        b.beat(350);
        assert_eq!(b.write(400, "SOLO_A"), None);
        assert_eq!(b.sent(is_param_set), 1);
        // Dopo Lost la scheda torna con l'UID da confermare: di nuovo no.
        b.tick(3500);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        b.from(3600, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        b.download(3700, "SOLO_A");
        assert_eq!(b.write(3800, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        // Riconfermata (di nuovo senza UID), si scrive.
        b.from(3900, BOARD, &version(0));
        assert_eq!(b.write(4000, "SOLO_A"), None);
        assert_eq!(b.sent(is_param_set), 2);
    }

    #[test]
    fn writes_are_allowed_with_a_known_uid_and_again_once_it_is_reconfirmed() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(50, BOARD, &version(9));
        b.beat(60);
        b.download(100, "SOLO_A");
        assert_eq!(b.write(200, "SOLO_A"), None);
        assert_eq!(b.sent(is_param_set), 1);
        // Lost e ritorno: l'UID vero torna da confermare.
        b.tick(3500);
        b.from(3600, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        b.download(3700, "SOLO_A");
        assert_eq!(b.write(3800, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        // Lo stesso UID: la stessa scheda, nessun cambio, si scrive.
        b.from(3900, BOARD, &version(9));
        assert_eq!(b.uid(), known(9));
        assert_eq!(b.w.stats.board_changes, 0);
        assert_eq!(b.write(4000, "SOLO_A"), None);
        assert_eq!(b.sent(is_param_set), 2);
    }

    /// Collegata alla scheda con l'UID 1 e un elenco scaricato, poi un buco
    /// di 2,5 s di heartbeat, senza Lost: la ripresa è a 2500 ms.
    fn resumed_board() -> Bench {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.download(200, "SOLO_A");
        // Una scrittura in volo, senza rilettura, quando arriva il buco.
        assert_eq!(b.write(300, "SOLO_A"), None);
        assert_eq!(b.sent(is_version_request), 1);
        b.from(2500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        b.now_ms = 2500;
        assert_eq!(b.w.stats.resumed_after_gap, 1);
        assert_eq!(b.w.stats.state, LinkState::Connected);
        // Chiusa alla ripresa: non si rimanda a una scheda forse diversa.
        assert_eq!(b.w.params.pending().count(), 0);
        assert_eq!(
            b.w.write_log.back(),
            Some(&("SOLO_A".to_string(), Ok(WriteOutcome::Timeout)))
        );
        b
    }

    #[test]
    fn after_a_resume_the_uid_is_confirmed_again_and_no_write_goes_meanwhile() {
        let mut b = resumed_board();
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
        assert_eq!(b.sent(is_version_request), 2);
        // La versione di prima non dice chi è adesso: non si mostra, e
        // nessuna scrittura parte finché non arriva una risposta nuova.
        assert_eq!(b.w.vehicle.firmware, None);
        for ms in [2600, 3500, 4400] {
            b.run_until(ms);
            assert_eq!(b.write(ms, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        }
        assert_eq!(b.sent(is_param_set), 1);
        // La stessa scheda risponde: nessun cambio, si scrive di nuovo.
        b.from(4450, BOARD, &version(1));
        assert_eq!(b.uid(), known(1));
        assert!(b.w.vehicle.firmware.is_some());
        assert_eq!(b.w.stats.board_changes, 0);
        assert!(b.w.params.get("SOLO_A").is_some());
        assert_eq!(b.write(4500, "SOLO_A"), None);
        assert_eq!(b.sent(is_param_set), 2);
        // E la versione non si chiede più.
        b.run_until(40_000);
        assert_eq!(b.sent(is_version_request), 2);
    }

    #[test]
    fn after_a_resume_a_lost_version_request_is_retried_and_a_swap_detected() {
        let mut b = resumed_board();
        // La richiesta della ripresa va persa: si chiede di nuovo dopo 2 s,
        // anche se il veicolo ha ancora la versione di prima.
        b.run_until(4499);
        assert_eq!(b.sent(is_version_request), 2);
        b.run_until(4500);
        assert_eq!(b.sent(is_version_request), 3);
        assert_eq!(b.write(4500, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        assert_eq!(b.sent(is_param_set), 1);
        // Risponde un'altra scheda con lo stesso SYSID: niente di quella di prima.
        b.from(4600, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.uid(), known(2));
        assert!(b.w.params.get("SOLO_A").is_none());
        assert!(matches!(
            b.w.params.state(),
            crate::params::Download::Running { .. }
        ));
        // Le scritture chiuse alla ripresa erano dell'altra: non si rileggono.
        assert_eq!(b.sent(is_read_by_name), 0);
    }

    fn is_read_by_name(m: &MavMessage) -> bool {
        matches!(m, MavMessage::PARAM_REQUEST_READ(r)
            if r.param_index == -1 && r.param_id.to_str() == Ok("SOLO_A"))
    }

    /// La rilettura che la scheda manda dopo una scrittura: indice 65535.
    fn readback(name: &str, value: f32) -> MavMessage {
        MavMessage::PARAM_VALUE(mavlink::dialects::ardupilotmega::PARAM_VALUE_DATA {
            param_value: value,
            param_count: 1,
            param_index: u16::MAX,
            param_id: mavlink::types::CharArray::from(name),
            param_type: mavlink::dialects::ardupilotmega::MavParamType::MAV_PARAM_TYPE_REAL32,
        })
    }

    #[test]
    fn a_write_closed_at_a_resume_is_read_again_once_the_same_board_is_confirmed() {
        let mut b = resumed_board();
        assert_eq!(b.sent(is_read_by_name), 0);
        // La rilettura della scrittura a 2 si è persa nel buco: la scheda ha
        // 2, l'elenco ancora 1.
        assert_eq!(b.w.params.get("SOLO_A").map(|p| p.value), Some(1.0));
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        // La scheda risponde con il valore e il suo indice nell'elenco.
        b.from(2700, BOARD, &param("SOLO_A", 2.0));
        assert_eq!(b.w.params.get("SOLO_A").map(|p| p.value), Some(2.0));
        assert_eq!(*b.w.params.state(), crate::params::Download::Complete);
        // Una volta sola.
        b.from(2800, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
    }

    #[test]
    fn a_late_readback_of_a_write_closed_at_a_resume_is_logged() {
        let mut b = resumed_board();
        let logged = b.w.write_count;
        b.from(2600, BOARD, &readback("SOLO_A", 2.0));
        assert_eq!(b.w.write_count, logged + 1);
        assert_eq!(
            b.w.write_log.back(),
            Some(&("SOLO_A".to_string(), Ok(WriteOutcome::LateReadback(2.0))))
        );
        assert_eq!(b.w.params.get("SOLO_A").map(|p| p.value), Some(2.0));
    }

    #[test]
    fn a_version_answer_in_the_silence_does_not_prove_the_board_that_resumes() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.download(100, "SOLO_A");
        // L'UID di A non è arrivato all'ultimo heartbeat (0 ms). Nel silenzio
        // la richiesta della versione di 2 s ha la risposta di B.
        b.tick(2000);
        b.from(2300, BOARD, &version(2));
        b.from(2500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.resumed_after_gap, 1);
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.w.params.get("SOLO_A").is_none());
        assert!(matches!(
            b.w.params.state(),
            crate::params::Download::Running { .. }
        ));
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
        // B conferma il suo UID: nessuna scrittura parte dallo stato di A.
        b.from(2600, BOARD, &version(2));
        assert_eq!(b.uid(), known(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.write(2700, "SOLO_A").is_some());
        assert_eq!(b.sent(is_param_set), 0);
    }

    #[test]
    fn a_version_answer_in_the_silence_does_not_prove_the_board_that_returns_after_lost() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.download(100, "SOLO_A");
        b.tick(2000);
        b.from(2300, BOARD, &version(2));
        b.tick(3100);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        b.from(4000, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.w.params.get("SOLO_A").is_none());
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
        b.from(4100, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.write(4200, "SOLO_A").is_some());
        assert_eq!(b.sent(is_param_set), 0);
    }

    #[test]
    fn another_uid_answering_in_the_silence_is_another_board_at_once() {
        // L'UID di A è noto all'ultimo heartbeat; nel silenzio risponde B.
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(50, BOARD, &version(1));
        b.beat(100);
        b.download(200, "SOLO_A");
        b.from(2300, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.w.params.get("SOLO_A").is_none());
        // Il suo heartbeat: la ripresa chiede di nuovo la versione, e fino
        // alla risposta non si scrive.
        b.from(2500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.write(2600, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        b.from(2700, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        // L'elenco è quello di B, ancora in arrivo.
        assert_eq!(b.write(2800, "SOLO_A"), Some(WriteError::Busy));
        assert_eq!(b.sent(is_param_set), 0);
    }

    #[test]
    fn a_board_without_uid_then_one_with_a_uid_after_a_gap_is_another() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(50, BOARD, &version(0));
        b.beat(100);
        b.download(200, "SOLO_A");
        b.from(2500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.write(2600, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        b.from(2700, BOARD, &version(7));
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.w.params.get("SOLO_A").is_none());
        // Rifiutata (l'elenco nuovo aspetta il suo primo heartbeat e i suoi
        // valori).
        assert!(b.write(2800, "SOLO_A").is_some());
        assert_eq!(b.sent(is_param_set), 0);
    }

    #[test]
    fn a_known_board_reopened_and_answering_with_another_uid_is_another() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(50, BOARD, &version(1));
        b.beat(100);
        b.download(200, "SOLO_A");
        // Riapertura TCP: lo stesso SYSID risponde, l'UID va confermato.
        let (now, _) = b.at(1000);
        b.w.attach(Recorder::new(), now);
        b.beat(1100);
        assert_eq!(b.w.stats.board_changes, 0);
        assert!(b.w.params.get("SOLO_A").is_none());
        assert_eq!(b.write(1200, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        b.from(1300, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.write(1400, "SOLO_A").is_some());
        assert_eq!(b.sent(is_param_set), 0);
    }

    #[test]
    fn a_reboot_right_after_an_unproven_answer_is_another_board() {
        // L'UID di A non è noto all'ultimo heartbeat; arriva la risposta di
        // B, e l'orologio torna indietro senza buco di heartbeat. La risposta
        // non prova niente: si conta un'altra scheda, non un riavvio, e
        // nessuna scrittura parte con i valori di A.
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.download(100, "SOLO_A");
        b.from(200, BOARD, &attitude(5000));
        b.from(300, BOARD, &version(2));
        b.from(400, BOARD, &attitude(10));
        b.from(500, BOARD, &attitude(20));
        assert_eq!((b.w.stats.board_changes, b.w.stats.reboots), (1, 0));
        assert!(b.w.params.get("SOLO_A").is_none());
        assert!(matches!(
            b.w.params.state(),
            crate::params::Download::Running { .. }
        ));
        assert_eq!(b.write(600, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        b.from(700, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        b.beat(750);
        assert_eq!(b.write(800, "SOLO_A"), Some(WriteError::Busy));
        // Il primo valore dell'elenco nuovo butta quelli di prima.
        b.from(900, BOARD, &param("SOLO_B", 1.0));
        assert!(b.w.params.get("SOLO_A").is_none());
        assert_eq!(b.write(1000, "SOLO_A"), Some(WriteError::UnknownParam));
        assert_eq!(b.sent(is_param_set), 0);
    }

    #[test]
    fn another_answer_does_not_restart_the_rereads() {
        let mut b = resumed_board();
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        // Un'altra risposta (chiesta da un'altra GCS, o un doppione): le
        // riletture continuano dal loro conto.
        b.from(2700, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        b.tick(3600);
        assert_eq!(b.sent(is_read_by_name), 2);
    }

    /// Master (`handle_param_request_read`): un nome che la scheda non ha
    /// riceve PARAM_ERROR `DOES_NOT_EXIST`. La rilettura non si ripete: si
    /// riscarica l'elenco. Un PARAM_ERROR diretto a un'altra GCS non conta.
    #[test]
    fn a_reread_of_a_name_the_board_does_not_have_reloads_the_list() {
        use mavlink::dialects::ardupilotmega::PARAM_ERROR_DATA;
        let mut b = resumed_board();
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        let gone = |target_system| {
            MavMessage::PARAM_ERROR(PARAM_ERROR_DATA {
                param_index: -1,
                target_system,
                target_component: GCS_COMPONENT_ID,
                param_id: mavlink::types::CharArray::from("SOLO_A"),
                error: MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST,
            })
        };
        let lists = |b: &Bench| b.sent(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_)));
        let before = lists(&b);
        b.from(2650, BOARD, &gone(7));
        assert_eq!(lists(&b), before);
        b.from(2700, BOARD, &gone(255));
        assert_eq!(lists(&b), before + 1);
        assert!(b.w.rereads.is_empty());
        b.tick(3800);
        assert_eq!(b.sent(is_read_by_name), 1);
    }

    /// Un PARAM_ERROR per nome, da `source`, diretto a `target_system`.
    fn param_error(name: &str, error: MavParamError, target_system: u8) -> MavMessage {
        MavMessage::PARAM_ERROR(mavlink::dialects::ardupilotmega::PARAM_ERROR_DATA {
            param_index: -1,
            target_system,
            target_component: GCS_COMPONENT_ID,
            param_id: mavlink::types::CharArray::from(name),
            error,
        })
    }

    fn lists(b: &Bench) -> usize {
        b.sent(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_)))
    }

    fn refusals(b: &Bench) -> usize {
        b.w.write_log
            .iter()
            .filter(|(_, o)| matches!(o, Ok(WriteOutcome::Refused { .. })))
            .count()
    }

    /// Una scrittura aperta si rifiuta solo per un errore della scheda
    /// seguita e diretto a noi: un altro sistema o componente, o un altro
    /// bersaglio, non la tocca.
    #[test]
    fn a_param_error_from_another_sender_or_target_leaves_the_write_alone() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(50, BOARD, &version(1));
        b.beat(100);
        b.download(200, "SOLO_A");
        assert_eq!(b.write(300, "SOLO_A"), None);
        let denied = param_error(
            "SOLO_A",
            MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED,
            255,
        );
        b.from(350, (BOARD.0 + 1, BOARD.1), &denied);
        b.from(360, (BOARD.0, BOARD.1 + 1), &denied);
        let elsewhere = param_error(
            "SOLO_A",
            MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED,
            7,
        );
        b.from(370, BOARD, &elsewhere);
        b.tick(900);
        assert_eq!(refusals(&b), 0);
        // Quello della scheda e diretto a noi sì.
        assert_eq!(b.write(910, "SOLO_A"), Some(WriteError::AlreadyPending));
        b.from(920, BOARD, &denied);
        b.from(930, BOARD, &readback("SOLO_A", 1.0));
        assert_eq!(
            b.w.write_log.back(),
            Some(&(
                "SOLO_A".to_string(),
                Ok(WriteOutcome::Refused {
                    error: MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED,
                    kept: Some(1.0),
                })
            ))
        );
    }

    /// Master: un PARAM_SET per un nome che la scheda non ha dà
    /// `DOES_NOT_EXIST`. La scrittura finisce rifiutata senza valore, e
    /// l'elenco, che aveva un nome che la scheda non ha, si riscarica.
    #[test]
    fn does_not_exist_on_a_write_refuses_it_and_reloads_the_list() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(50, BOARD, &version(1));
        b.beat(100);
        b.download(200, "SOLO_A");
        assert_eq!(b.write(300, "SOLO_A"), None);
        let before = lists(&b);
        let gone = param_error("SOLO_A", MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST, 255);
        b.from(350, BOARD, &gone);
        assert_eq!(lists(&b), before + 1);
        b.tick(1500);
        assert_eq!(
            b.w.write_log.back(),
            Some(&(
                "SOLO_A".to_string(),
                Ok(WriteOutcome::Refused {
                    error: MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST,
                    kept: None,
                })
            ))
        );
    }

    /// Il PARAM_ERROR `DOES_NOT_EXIST` di una rilettura per nome non segna
    /// come rifiutata una scrittura nuova dello stesso nome.
    #[test]
    fn the_error_of_a_reread_does_not_refuse_a_new_write_of_the_same_name() {
        let mut b = resumed_board();
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        assert_eq!(b.write(2650, "SOLO_A"), None);
        let before = lists(&b);
        let gone = param_error("SOLO_A", MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST, 255);
        b.from(2700, BOARD, &gone);
        // È la risposta alla rilettura: si riscarica, la scrittura non è toccata.
        assert_eq!(lists(&b), before + 1);
        b.from(2750, BOARD, &readback("SOLO_A", 2.0));
        b.tick(4000);
        assert_eq!(refusals(&b), 0);
        assert!(!matches!(
            b.w.write_log.back(),
            Some((_, Ok(WriteOutcome::Refused { .. })))
        ));
    }

    /// Un errore che arriva quando la scrittura è già chiusa non fa niente.
    #[test]
    fn a_late_param_error_after_the_write_closed_changes_nothing() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(50, BOARD, &version(1));
        b.beat(100);
        b.download(200, "SOLO_A");
        assert_eq!(b.write(300, "SOLO_A"), None);
        b.from(350, BOARD, &readback("SOLO_A", 2.0));
        assert_eq!(
            b.w.write_log.back(),
            Some(&("SOLO_A".to_string(), Ok(WriteOutcome::Confirmed(2.0))))
        );
        let (logged, before) = (b.w.write_count, lists(&b));
        let late = param_error("SOLO_A", MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST, 255);
        b.from(400, BOARD, &late);
        assert_eq!((b.w.write_count, lists(&b)), (logged, before));
        // Una scrittura nuova, dopo, non porta il segno di quella di prima.
        assert_eq!(b.write(500, "SOLO_A"), None);
        b.from(550, BOARD, &readback("SOLO_A", 2.0));
        assert_eq!(refusals(&b), 0);
    }

    #[test]
    fn a_name_closed_at_two_resumes_is_read_once() {
        let mut b = resumed_board();
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        // Scritto di nuovo, e chiuso a un'altra ripresa prima della rilettura.
        assert_eq!(b.write(2650, "SOLO_A"), None);
        b.from(4800, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.resumed_after_gap, 2);
        assert_eq!(b.w.rereads, ["SOLO_A"]);
        b.from(4900, BOARD, &version(1));
        b.tick(4950);
        // Una richiesta sola per invio.
        assert_eq!(b.sent(is_read_by_name), 2);
    }

    #[test]
    fn a_reread_answered_as_a_readback_is_logged_once() {
        let mut b = resumed_board();
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        // La risposta alla richiesta per nome con l'indice 65535, come una
        // rilettura (ArduPilot può rispondere così: da confermare al banco).
        let logged = b.w.write_count;
        b.from(2700, BOARD, &readback("SOLO_A", 2.0));
        assert_eq!(b.w.write_count, logged + 1);
        assert_eq!(
            b.w.write_log.back(),
            Some(&("SOLO_A".to_string(), Ok(WriteOutcome::LateReadback(2.0))))
        );
        assert_eq!(b.w.params.get("SOLO_A").map(|p| p.value), Some(2.0));
        // Arrivata: non si chiede più.
        b.tick(3600);
        assert_eq!(b.sent(is_read_by_name), 1);
    }

    #[test]
    fn a_lost_reread_after_a_resume_is_sent_again() {
        let mut b = resumed_board();
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        // Nessuna risposta: di nuovo dopo 1 s, non prima.
        b.tick(3599);
        assert_eq!(b.sent(is_read_by_name), 1);
        b.tick(3600);
        assert_eq!(b.sent(is_read_by_name), 2);
        // Il valore arriva, con il suo indice: rilettura tardiva, e basta.
        b.from(3700, BOARD, &param("SOLO_A", 2.0));
        assert_eq!(b.w.params.get("SOLO_A").map(|p| p.value), Some(2.0));
        assert_eq!(
            b.w.write_log.back(),
            Some(&("SOLO_A".to_string(), Ok(WriteOutcome::LateReadback(2.0))))
        );
        b.beat(4000);
        b.tick(5000);
        assert_eq!(b.sent(is_read_by_name), 2);
    }

    /// Le riletture ritentate partono solo con l'identità dimostrata: un UID
    /// noto ma non dimostrato (M-B) non basta.
    #[test]
    fn retried_rereads_wait_for_a_proven_identity() {
        let mut b = resumed_board();
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.sent(is_read_by_name), 1);
        b.w.uid_proven = false;
        assert!(b.w.stats.board.is_some_and(|k| k.uid != BoardUid::Unknown));
        b.tick(3600);
        assert_eq!(b.sent(is_read_by_name), 1, "identità non dimostrata");
        b.w.uid_proven = true;
        b.tick(3700);
        assert_eq!(b.sent(is_read_by_name), 2);
    }

    #[test]
    fn rereads_that_all_go_unanswered_start_a_full_download() {
        let mut b = resumed_board();
        b.from(2600, BOARD, &version(1));
        b.now_ms = 2600;
        let lists = b.sent(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_)));
        for (ms, reads) in [(3600, 2), (4600, 3), (5600, 4)] {
            b.run_until(ms);
            assert_eq!(b.sent(is_read_by_name), reads, "a {ms} ms");
            assert_eq!(*b.w.params.state(), crate::params::Download::Complete);
        }
        // Finiti gli invii, l'elenco non resta `Complete` con un valore che
        // nessuno ha confermato: si riscarica.
        b.run_until(6600);
        assert_eq!(b.sent(is_read_by_name), 4);
        assert!(matches!(
            b.w.params.state(),
            crate::params::Download::Running { .. }
        ));
        assert_eq!(
            b.sent(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_))),
            lists + 1
        );
    }

    #[test]
    fn a_write_closed_at_a_resume_is_a_timeout_even_if_the_board_returns_armed() {
        // La scrittura si chiude prima che l'heartbeat che torna la congeli:
        // l'esito non segue l'armato di quell'heartbeat. «Nessuna risposta»
        // è vero: la rilettura non è arrivata; se poi arriva, si registra
        // come rilettura tardiva.
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.download(200, "SOLO_A");
        assert_eq!(b.write(300, "SOLO_A"), None);
        let armed = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            ..HEARTBEAT_DATA::DEFAULT
        });
        b.from(2500, BOARD, &armed);
        assert_eq!(b.w.stats.resumed_after_gap, 1);
        assert!(b.w.vehicle.armed);
        assert_eq!(
            b.w.write_log.back(),
            Some(&("SOLO_A".to_string(), Ok(WriteOutcome::Timeout)))
        );
    }

    #[test]
    fn a_resume_with_the_uid_never_received_is_another_board() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.download(100, "SOLO_A");
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
        // Buco di 2,5 s senza Lost; risponde la scheda B, con lo stesso SYSID.
        b.from(2500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.resumed_after_gap, 1);
        assert_eq!(b.w.stats.state, LinkState::Connected);
        // Contata subito come un'altra: niente di A resta.
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.w.params.get("SOLO_A").is_none());
        assert!(matches!(
            b.w.params.state(),
            crate::params::Download::Running { .. }
        ));
        assert_eq!(b.write(2600, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        // B dà il suo UID: nessun altro cambio, e dello stato di A non si
        // scrive niente.
        b.from(2700, BOARD, &version(2));
        assert_eq!(b.uid(), known(2));
        assert_eq!(b.w.stats.board_changes, 1);
        // La sua prima risposta vale per le scritture dal suo heartbeat dopo.
        assert_eq!(b.write(2720, "SOLO_A"), Some(WriteError::BoardUnconfirmed));
        b.beat(2750);
        assert_eq!(b.write(2800, "SOLO_A"), Some(WriteError::Busy));
        assert_eq!(b.sent(is_param_set), 0);
    }

    #[test]
    fn a_version_during_lost_does_not_hide_a_uid_never_received() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.download(100, "SOLO_A");
        b.tick(3100);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        // Una risposta in ritardo, o chiesta da un'altra GCS, durante Lost.
        b.from(3500, BOARD, &version(5));
        assert_eq!(b.uid(), Some(BoardUid::Unknown));
        b.from(4000, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.board_changes, 1);
        assert_eq!(b.w.vehicle.firmware, None);
        // La versione si chiede di nuovo, e conferma senza contare ancora.
        b.from(4100, BOARD, &version(5));
        assert_eq!(b.uid(), known(5));
        assert_eq!(b.w.stats.board_changes, 1);
    }

    #[test]
    fn a_stale_candidate_does_not_move_the_sign_of_a_later_reboot_back() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.from(200, BOARD, &attitude(5000));
        b.from(250, BOARD, &pressure(5050));
        // Il barometro manda un valore sotto e poi smette.
        b.from(400, BOARD, &pressure(20));
        b.from(2000, BOARD, &text("vecchio avvio"));
        // Gli heartbeat continuano: nessun silenzio, nessun ritorno.
        for at in (3_000..9_000).step_by(1_000) {
            b.beat(at);
        }
        b.from(9_000, BOARD, &attitude(13_800));
        // Molto dopo, il riavvio vero, visto dall'ATTITUDE.
        b.from(10_000, BOARD, &attitude(10));
        b.from(10_050, BOARD, &text("nuovo avvio"));
        b.from(10_100, BOARD, &attitude(110));
        assert_eq!(b.w.stats.reboots, 1);
        assert_eq!(b.texts(), ["nuovo avvio"]);
    }

    #[test]
    fn without_ack_and_with_the_type_unknown_the_fallback_waits_for_the_heartbeat() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.run_until(1900);
        // Il tipo non è noto (solo il codice può arrivarci: l'heartbeat resta
        // anche dopo un riavvio).
        b.w.vehicle.mav_type = None;
        b.tick(2000);
        b.tick(2500);
        assert_eq!(b.sent(is_legacy_request), 0);
        assert_eq!(b.w.stats.streams, StreamRequest::Waiting);
        // L'heartbeat dice che è un multirotore: il ripiego parte.
        b.from(2600, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        b.tick(2650);
        assert_eq!(b.sent(is_legacy_request), 1);
        assert_eq!(b.w.stats.streams, StreamRequest::Legacy);
    }

    #[test]
    fn a_late_ack_takes_unanswered_to_intervals() {
        let mut b = Bench::connected(MavType::MAV_TYPE_FIXED_WING);
        b.run_until(2000);
        assert_eq!(b.w.stats.streams, StreamRequest::Unanswered);
        b.from(2100, BOARD, &interval_ack());
        assert_eq!(b.w.stats.streams, StreamRequest::Intervals);
        assert_eq!(b.sent(is_legacy_request), 0);
    }

    #[test]
    fn expiry_follows_the_monotonic_clock_not_the_wall_clock() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &attitude(1000));
        assert!(b.w.vehicle.attitude.is_some());
        // L'orologio di sistema torna indietro di un'ora: 3,1 s dopo sul
        // monotono l'assetto scade lo stesso, anche con un messaggio.
        let back = b.w0 - Duration::from_secs(3600);
        b.message_at_wall(3200, back, &text("indietro"));
        assert_eq!(b.w.vehicle.attitude, None);
        // E con un giro senza messaggi.
        b.from(3300, BOARD, &attitude(4000));
        b.tick(6301);
        assert_eq!(b.w.vehicle.attitude, None);
    }

    #[test]
    fn a_tcp_receiver_that_cannot_start_is_retried() {
        let shared = Arc::new(RwLock::new(Shared::default()));
        let mut w = Worker::new(shared.clone(), Box::new(|| {}), Instant::now());
        w.spawn = no_threads;
        w.endpoint = Some(Endpoint::Tcp {
            remote: "127.0.0.1:9".parse().unwrap(),
        });
        // Il trasporto si è aperto, ma il thread che riceve non parte: come
        // un tentativo fallito, si riprova tra 2 s.
        let t = Recorder::new();
        w.attach(t.clone(), Instant::now());
        assert!(w.link.is_none());
        assert!(w.retry_at.is_some());
        assert!(lock(&t.open).is_none(), "trasporto non chiuso");
        let s = shared.read().unwrap();
        assert_eq!(s.link.state, LinkState::Lost);
        assert!(s.link.hint.as_deref().is_some_and(|h| h.contains("thread")));
    }

    /// Un sistema che non dà thread.
    fn no_threads(_: &str, _: Box<dyn FnOnce() + Send>) -> io::Result<JoinHandle<()>> {
        Err(io::Error::other("nessun thread"))
    }

    fn thread_failure(state: &LinkState) -> bool {
        matches!(state, LinkState::Failed(LinkError::Other(m)) if m.contains("thread"))
    }

    #[test]
    fn a_worker_that_cannot_start_is_an_error_not_a_panic() {
        let gcs = Gcs::spawn_with(None, Box::new(|| {}), no_threads);
        assert!(gcs.read(|s| thread_failure(&s.link.state)));
        // I comandi non hanno chi li esegue: lo stato resta l'errore.
        gcs.send(Command::Connect(Endpoint::Udp {
            listen: "127.0.0.1:0".parse().unwrap(),
        }));
        assert!(gcs.read(|s| thread_failure(&s.link.state)));
        gcs.send(Command::Disconnect);
        assert!(gcs.read(|s| thread_failure(&s.link.state)));
    }

    #[test]
    fn a_receiver_that_cannot_start_fails_the_udp_link() {
        let shared = Arc::new(RwLock::new(Shared::default()));
        let mut w = Worker::new(shared.clone(), Box::new(|| {}), Instant::now());
        w.spawn = no_threads;
        w.endpoint = Some(Endpoint::Udp {
            listen: "127.0.0.1:0".parse().unwrap(),
        });
        w.open(Instant::now());
        assert!(w.link.is_none());
        assert!(thread_failure(&shared.read().unwrap().link.state));
    }

    #[test]
    fn a_tcp_attempt_that_cannot_start_is_retried() {
        let shared = Arc::new(RwLock::new(Shared::default()));
        let mut w = Worker::new(shared.clone(), Box::new(|| {}), Instant::now());
        w.spawn = no_threads;
        w.endpoint = Some(Endpoint::Tcp {
            remote: "127.0.0.1:9".parse().unwrap(),
        });
        w.open(Instant::now());
        assert!(w.attempt.is_none() && w.retry_at.is_some());
        let s = shared.read().unwrap();
        assert_eq!(s.link.state, LinkState::Lost);
        assert!(s.link.hint.as_deref().is_some_and(|h| h.contains("thread")));
    }

    #[test]
    fn write_count_counts_every_entry_even_those_trimmed() {
        let shared = Arc::new(RwLock::new(Shared::default()));
        let mut w = Worker::new(shared.clone(), Box::new(|| {}), Instant::now());
        let extra = 5;
        for i in 0..WRITE_LOG_CAP + extra {
            w.log_write(&format!("P{i}"), Err(WriteError::NotConnected));
        }
        w.publish(Instant::now());
        let s = shared.read().unwrap();
        assert_eq!(s.write_count, (WRITE_LOG_CAP + extra) as u64);
        assert_eq!(s.write_log.len(), WRITE_LOG_CAP);
        // Le prime `extra` voci sono uscite: le ultime `write_count - n` sono le
        // nuove per chi aveva letto fino a `n`.
        assert_eq!(s.write_log.front().unwrap().0, format!("P{extra}"));
        assert_eq!(
            s.write_log.back().unwrap().0,
            format!("P{}", WRITE_LOG_CAP + extra - 1)
        );
    }

    // Il segno di un «Accetta» della bussola senza risposta e il collegamento
    // che ricomincia (N1 della revisione 2 del task 15): per la scheda a cui è
    // partito, attraverso i comandi veri del worker.

    fn gcs_ack(command: MavCmd, result: MavResult) -> MavMessage {
        MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            target_system: 255,
            target_component: 190,
            ..COMMAND_ACK_DATA::DEFAULT
        })
    }

    /// La bussola in `Reported` (rapporto SUCCESS della bussola 0) sulla
    /// scheda (1, 1) con l'UID 7, con `COMPASS_OFS_X` nell'elenco.
    fn worker_reported() -> (Worker, Instant, Arc<dyn Transport>) {
        use crate::calib::mag::{MagPhase, MagRequest};
        use mavlink::dialects::ardupilotmega::{
            MagCalStatus, MAG_CAL_PROGRESS_DATA, MAG_CAL_REPORT_DATA,
        };
        let (mut w, t0, board) = ready_worker(&[("COMPASS_OFS_X", 0.0)]);
        let (h, _) = autopilot_heartbeat();
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Mag(MagRequest::Start { mask: 1 }),
            t0,
            SystemTime::now(),
        );
        w.on_message(
            &h,
            &gcs_ack(
                MavCmd::MAV_CMD_DO_START_MAG_CAL,
                MavResult::MAV_RESULT_ACCEPTED,
            ),
            t0,
        );
        w.on_message(
            &h,
            &MavMessage::MAG_CAL_PROGRESS(MAG_CAL_PROGRESS_DATA {
                compass_id: 0,
                cal_mask: 1,
                cal_status: MagCalStatus::MAG_CAL_RUNNING_STEP_ONE,
                ..MAG_CAL_PROGRESS_DATA::DEFAULT
            }),
            t0,
        );
        w.on_message(
            &h,
            &MavMessage::MAG_CAL_REPORT(MAG_CAL_REPORT_DATA {
                compass_id: 0,
                cal_mask: 1,
                cal_status: MagCalStatus::MAG_CAL_SUCCESS,
                ..MAG_CAL_REPORT_DATA::DEFAULT
            }),
            t0,
        );
        assert_eq!(w.calib.mag.phase, MagPhase::Reported);
        (w, t0, board)
    }

    /// La bussola in `Accepting` sulla scheda (1, 1) con l'UID 7, con
    /// `COMPASS_OFS_X` nell'elenco.
    fn worker_accepting() -> (Worker, Instant, Arc<dyn Transport>) {
        use crate::calib::mag::{MagPhase, MagRequest};
        let (mut w, t0, board) = worker_reported();
        w.on_calib(CalRequest::Mag(MagRequest::Accept), t0, SystemTime::now());
        assert!(
            matches!(w.calib.mag.phase, MagPhase::Accepting { .. }),
            "{:?}",
            w.calib.mag
        );
        (w, t0, board)
    }

    /// Dopo il collegamento che ricomincia, «Collega» e la scheda con l'UID
    /// `uid`: identità dimostrata, elenco con `COMPASS_OFS_X`, un giro.
    fn reconnect_to(w: &mut Worker, uid: u64, t: Instant) {
        let listen = "127.0.0.1:0".parse().unwrap();
        w.on_command(
            9,
            t,
            Command::Connect(Endpoint::Udp { listen }),
            Instant::now,
            SystemTime::now(),
        );
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_message(&h, &heartbeat, t);
        w.on_message(&h, &version(uid), t);
        w.on_message(&h, &heartbeat, t);
        assert!(w.identity_confirmed());
        let v = PARAM_VALUE_DATA {
            param_value: 0.0,
            param_count: 1,
            param_index: 0,
            param_id: CharArray::from("COMPASS_OFS_X"),
            param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
        };
        w.on_message(&h, &MavMessage::PARAM_VALUE(v), t);
        w.tick(t);
    }

    /// Il segno tenuto senza scheda confermata, poi ritrovato o tolto.
    fn check_reconnect(mut w: Worker, t0: Instant, same: bool) {
        use crate::calib::mag::{AcceptState, MagOutcome, MagPhase};
        let held = w.calib.mag.earlier_accept.expect("segno tenuto");
        assert_eq!(held.state, AcceptState::Unknown);
        assert_eq!(w.calib.mag.accept, None);
        assert_eq!(w.calib.mag.phase, MagPhase::Idle);
        reconnect_to(&mut w, if same { 7 } else { 8 }, t0);
        let v = &w.calib.mag;
        assert_eq!(v.earlier_accept, None);
        if same {
            assert_eq!(v.accept.map(|a| a.state), Some(AcceptState::Unknown));
            assert_eq!(
                v.phase,
                MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true })
            );
            assert!(w.rereads.iter().any(|n| n == "COMPASS_OFS_X"));
        } else {
            assert_eq!((v.accept, v.phase), (None, MagPhase::Idle));
            assert!(w.rereads.is_empty());
        }
    }

    #[test]
    fn disconnect_keeps_the_accept_warning_for_the_same_board() {
        let (mut w, t0, _board) = worker_accepting();
        w.on_command(1, t0, Command::Disconnect, Instant::now, SystemTime::now());
        check_reconnect(w, t0, true);
    }

    #[test]
    fn reconnect_to_another_board_drops_the_accept_warning() {
        let (mut w, t0, _board) = worker_accepting();
        w.on_command(1, t0, Command::Disconnect, Instant::now, SystemTime::now());
        check_reconnect(w, t0, false);
    }

    #[test]
    fn connect_keeps_the_accept_warning_for_the_same_board() {
        let (mut w, t0, _board) = worker_accepting();
        let listen = "127.0.0.1:0".parse().unwrap();
        w.on_command(
            1,
            t0,
            Command::Connect(Endpoint::Udp { listen }),
            Instant::now,
            SystemTime::now(),
        );
        check_reconnect(w, t0, true);
    }

    /// `LinkStats::simulator` dice il collegamento aperto con `ConnectSimulator`, e solo
    /// quello: un `Connect`, `Disconnect` e un collegamento fallito lo tolgono.
    #[test]
    fn only_connect_simulator_marks_the_simulator() {
        let (mut w, t0, _board) = worker_accepting();
        assert!(!w.stats.simulator);
        let listen = "127.0.0.1:0".parse().unwrap();
        let fake = "127.0.0.1:9".parse().unwrap();
        let sim = || Command::ConnectSimulator { listen, fake };
        w.on_command(1, t0, sim(), Instant::now, SystemTime::now());
        assert!(w.stats.simulator);
        assert_eq!(w.sim_fake, Some(fake));
        w.on_closed(&io::ErrorKind::ConnectionAborted.into(), Instant::now());
        assert!(!w.stats.simulator, "fallito");
        w.on_command(2, t0, sim(), Instant::now, SystemTime::now());
        w.on_command(
            3,
            t0,
            Command::Connect(Endpoint::Udp { listen }),
            Instant::now,
            SystemTime::now(),
        );
        assert!(!w.stats.simulator, "Connect");
        assert_eq!(w.sim_fake, None, "Connect");
        w.on_command(4, t0, sim(), Instant::now, SystemTime::now());
        w.on_command(5, t0, Command::Disconnect, Instant::now, SystemTime::now());
        assert!(!w.stats.simulator, "Disconnect");
        assert_eq!(w.sim_fake, None, "Disconnect");
    }

    /// Il segno del simulatore resta attraverso un ritorno: il collegamento al finto
    /// perso (`Lost`, un riavvio lungo) e tornato, con l'orologio della scheda tenuto e
    /// l'identità confermata dalla versione dopo il ritorno, è sempre il simulatore, e
    /// si ascolta sempre solo il finto.
    #[test]
    fn the_simulator_mark_survives_a_return() {
        let (mut w, t0, _board) = ready_worker(&[("ESC_CALIBRATION", 0.0)]);
        let fake = "127.0.0.1:9".parse().unwrap();
        // Come dopo `ConnectSimulator` (il trasporto di prova al posto del socket).
        w.stats.simulator = true;
        w.sim_fake = Some(fake);
        let (header, heartbeat) = autopilot_heartbeat();
        feed_level(&mut w, t0, 2000);
        w.stats.state = LinkState::Lost;
        w.on_lost(t0);
        assert!(w.stats.simulator, "perso");
        let back = t0 + Duration::from_secs(10);
        w.on_message(&header, &imu2_at(50), back);
        w.on_message(&header, &imu2_at(90), back + Duration::from_millis(300));
        w.on_message(&header, &heartbeat, back + Duration::from_millis(400));
        assert_eq!(w.stats.state, LinkState::Connected);
        w.on_message(&header, &version(7), back + Duration::from_millis(450));
        assert_eq!((w.stats.reboots, w.stats.board_changes), (1, 0));
        assert!(w.stats.simulator, "tornato");
        assert_eq!(w.sim_fake, Some(fake));
        w.publish(Instant::now());
        assert!(read(&w.shared).link.simulator);
    }

    #[test]
    fn udp_failure_keeps_the_accept_warning_for_the_same_board() {
        let (mut w, t0, _board) = worker_accepting();
        w.on_closed(&io::ErrorKind::ConnectionAborted.into(), Instant::now());
        assert!(matches!(w.stats.state, LinkState::Failed(_)));
        check_reconnect(w, t0, true);
    }

    #[test]
    fn udp_failure_then_another_board_drops_the_accept_warning() {
        let (mut w, t0, _board) = worker_accepting();
        w.on_closed(&io::ErrorKind::ConnectionAborted.into(), Instant::now());
        check_reconnect(w, t0, false);
    }

    // La prova motori nel worker, con istanti virtuali: lo STOP passa anche
    // nel silenzio della prova al banco e parte alla chiusura; a un'altra
    // scheda non va niente.

    /// Il worker collegato alla scheda del banco, con i parametri del banco e
    /// le eliche confermate, e il lettore della scheda.
    fn motor_worker() -> (Worker, Instant, crossbeam_channel::Receiver<MavMessage>) {
        let bench = crate::sim::bench_params();
        let params: Vec<(&str, f32)> = bench.iter().map(|(n, v)| (n.as_str(), *v)).collect();
        let (mut w, t0, board) = ready_worker(&params);
        let rx = board_reader(board);
        w.on_calib(CalRequest::PropsRemoved(true), t0, SystemTime::now());
        (w, t0, rx)
    }

    /// Il worker collegato alla scheda del banco, con le eliche confermate e
    /// il motore B tenuto al 10 % (`Hold`), e il lettore della scheda.
    fn holding_worker() -> (Worker, Instant, crossbeam_channel::Receiver<MavMessage>) {
        use crate::calc::motors::Letter;
        let (mut w, t0, rx) = motor_worker();
        w.on_calib(
            CalRequest::Motor(MotorRequest::Hold {
                letter: Letter::B,
                throttle_pct: 10.0,
            }),
            t0,
            SystemTime::now(),
        );
        assert_eq!(w.calib.refusals.len(), 0, "{:?}", w.calib.refusals);
        let sent = sent_so_far(&mut w, &rx);
        let hold = [2.0, 0.0, 10.0, 2.0, 1.0, 1.0, 0.0];
        assert_eq!(motor_tests(&sent), vec![hold]);
        // La scheda riconosce l'avvio.
        let (h, _) = autopilot_heartbeat();
        let ack = gcs_ack(
            MavCmd::MAV_CMD_DO_MOTOR_TEST,
            MavResult::MAV_RESULT_ACCEPTED,
        );
        w.on_message(&h, &ack, t0);
        (w, t0, rx)
    }

    /// I parametri dei `MAV_CMD_DO_MOTOR_TEST` in `sent`.
    fn motor_tests(sent: &[MavMessage]) -> Vec<[f32; 7]> {
        sent.iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST => {
                    Some([
                        c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7,
                    ])
                }
                _ => None,
            })
            .collect()
    }

    const MOTOR_STOP: [f32; 7] = [1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0];

    /// Il rinnovo del motore tenuto vede il SERVO_OUTPUT_RAW già arrivato e
    /// ancora in coda (il worker in ritardo): niente STOP falso
    /// (`OutputNotSeen`), il rinnovo parte (`tick_after_arrived`).
    #[test]
    fn a_renewal_reads_the_servo_output_already_arrived() {
        let (mut w, t0, rx) = holding_worker();
        let (tx, incoming) = crossbeam_channel::unbounded();
        if let Some(link) = w.link.as_mut() {
            link.incoming = incoming;
        }
        let (h, _) = autopilot_heartbeat();
        tx.send(Ok((t0 + ms(450), Frame::Message(h, servo_raw(0, B_AT_10)))))
            .expect("coda");
        w.on_calib(
            CalRequest::Motor(MotorRequest::KeepAlive),
            t0 + ms(450),
            SystemTime::now(),
        );
        w.tick_after_arrived(|| t0 + ms(500), SystemTime::now());
        assert!(tx.is_empty());
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_HOLD]);
    }

    #[test]
    fn the_motor_stop_passes_the_bench_silence() {
        let (mut w, t0, rx) = holding_worker();
        w.on_bench_mute(Mute::All, t0);
        // Il rinnovo (B vista al 10 %) non parte nel silenzio; lo STOP sì, e
        // anche i suoi rinvii.
        let (h, _) = autopilot_heartbeat();
        w.on_message(&h, &servo_raw(0, B_AT_10), t0 + Duration::from_millis(950));
        w.on_calib(
            CalRequest::Motor(MotorRequest::KeepAlive),
            t0 + Duration::from_millis(900),
            SystemTime::now(),
        );
        w.tick(t0 + Duration::from_millis(1000));
        w.on_calib(
            CalRequest::Motor(MotorRequest::Stop),
            t0 + Duration::from_millis(1100),
            SystemTime::now(),
        );
        w.tick(t0 + Duration::from_millis(1400));
        w.on_bench_unmute(Instant::now());
        let sent = sent_so_far(&mut w, &rx);
        assert_eq!(motor_tests(&sent), vec![MOTOR_STOP, MOTOR_STOP]);
    }

    #[test]
    fn shutdown_and_disconnect_send_the_motor_stop() {
        let (mut w, _t0, rx) = holding_worker();
        w.on_shutdown();
        assert_eq!(
            motor_tests(&sent_so_far(&mut w, &rx)),
            vec![MOTOR_STOP; motors::STOP_BURST]
        );
        // A riposo niente.
        let (header, _) = autopilot_heartbeat();
        let t1 = Instant::now();
        w.on_message(
            &header,
            &MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                command: MavCmd::MAV_CMD_DO_MOTOR_TEST,
                result: MavResult::MAV_RESULT_FAILED,
                ..COMMAND_ACK_DATA::DEFAULT
            }),
            t1,
        );
        assert!(w.motors.busy().is_none());
        w.on_shutdown();
        assert!(motor_tests(&sent_so_far(&mut w, &rx)).is_empty());
    }

    /// I comandi della bussola (START, ACCEPT, CANCEL) in `sent`: comando e
    /// maschera.
    fn mag_commands(sent: &[MavMessage]) -> Vec<(MavCmd, f32)> {
        sent.iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_LONG(c)
                    if matches!(
                        c.command,
                        MavCmd::MAV_CMD_DO_START_MAG_CAL
                            | MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL
                            | MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL
                    ) =>
                {
                    Some((c.command, c.param1))
                }
                _ => None,
            })
            .collect()
    }

    /// Alla chiusura dell'app una sessione della bussola viva, o un rapporto
    /// che aspetta, riceve il CANCEL dovuto alla scheda; a riposo niente.
    #[test]
    fn shutdown_cancels_the_compass_session() {
        let (mut w, _t0, board) = worker_reported();
        let rx = board_reader(board);
        // Quello mandato fin qui (l'avvio della sessione) non conta.
        sent_so_far(&mut w, &rx);
        w.on_shutdown();
        assert_eq!(
            mag_commands(&sent_so_far(&mut w, &rx)),
            vec![(MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL, 1.0)]
        );
        assert_eq!(w.mag.busy(), None);
        w.on_shutdown();
        assert!(mag_commands(&sent_so_far(&mut w, &rx)).is_empty());
    }

    /// «Accetta» con la scheda armata non parte: il firmware non lo rifiuta
    /// (`Compass::handle_mag_cal_command`) e scriverebbe gli offset nel
    /// veicolo armato.
    #[test]
    fn an_accept_on_an_armed_board_is_refused() {
        use crate::calib::mag::{MagPhase, MagRequest};
        let (mut w, t0, board) = worker_reported();
        let rx = board_reader(board);
        sent_so_far(&mut w, &rx);
        w.vehicle.armed = true;
        w.on_calib(CalRequest::Mag(MagRequest::Accept), t0, SystemTime::now());
        assert_eq!(last_error(&w), Some(CalError::Armed));
        assert!(mag_commands(&sent_so_far(&mut w, &rx)).is_empty());
        assert_eq!(w.calib.mag.phase, MagPhase::Reported);
    }

    /// La scheda si arma con un rapporto che aspetta: parte il CANCEL di
    /// tutti i calibratori, la sessione finisce con il suo motivo, e
    /// nient'altro parte (l'armamento non si tocca). Un altro heartbeat
    /// armato non manda niente.
    #[test]
    fn arming_with_a_report_waiting_cancels_it_on_the_board() {
        use crate::calib::mag::{MagOutcome, MagPhase};
        let (mut w, t0, board) = worker_reported();
        let rx = board_reader(board);
        sent_so_far(&mut w, &rx);
        let (h, _) = autopilot_heartbeat();
        w.on_message(&h, &armed_heartbeat(), t0 + Duration::from_millis(100));
        let sent = sent_so_far(&mut w, &rx);
        assert_eq!(
            mag_commands(&sent),
            vec![(MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL, 0.0)]
        );
        assert!(sent.iter().all(|m| match m {
            MavMessage::COMMAND_LONG(c) => matches!(
                c.command,
                MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL | MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL
            ),
            _ => true,
        }));
        assert_eq!(w.calib.mag.phase, MagPhase::Finished(MagOutcome::Armed));
        assert!(w.vehicle.armed);
        w.on_message(&h, &armed_heartbeat(), t0 + Duration::from_millis(200));
        assert!(mag_commands(&sent_so_far(&mut w, &rx)).is_empty());
    }

    /// Con un rapporto che aspetta una scrittura dei parametri non parte, e
    /// il motivo è quello vero.
    #[test]
    fn a_waiting_report_refuses_writes_with_its_own_reason() {
        let (mut w, t0, _board) = worker_reported();
        w.write_param("COMPASS_OFS_X", 1.0, t0);
        assert_eq!(
            w.write_log.back(),
            Some(&(
                "COMPASS_OFS_X".to_string(),
                Err(WriteError::CompassReportWaiting)
            ))
        );
        assert!(!w.params.pending().any(|n| n == "COMPASS_OFS_X"));
        assert!(WriteError::CompassReportWaiting
            .to_string()
            .starts_with(crate::calib::MAG_REPORT_WAITS));
    }

    #[test]
    fn another_board_gets_three_motor_stops_to_the_old_target() {
        use crate::calib::motors::{MotorPhase, StopReason};
        let (mut w, t0, rx) = holding_worker();
        let (header, _) = autopilot_heartbeat();
        w.on_message(&header, &version(8), t0 + Duration::from_millis(10));
        assert_eq!(w.stats.board_changes, 1);
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::BoardChanged)
        );
        let sent = sent_so_far(&mut w, &rx);
        assert_eq!(motor_tests(&sent), vec![MOTOR_STOP; motors::STOP_BURST]);
        assert!(sent.iter().all(|m| match m {
            MavMessage::COMMAND_LONG(c) => (c.target_system, c.target_component) == (1, 1),
            _ => true,
        }));
        w.tick(t0 + Duration::from_millis(1000));
        assert!(motor_tests(&sent_so_far(&mut w, &rx)).is_empty());
        // E niente alla chiusura.
        w.on_shutdown();
        assert!(motor_tests(&sent_so_far(&mut w, &rx)).is_empty());
    }

    #[test]
    fn a_board_restart_ends_the_motor_session() {
        use crate::calib::motors::{MotorPhase, StopReason};
        let (mut w, t0, rx) = holding_worker();
        let (header, _) = autopilot_heartbeat();
        for (ms, boot) in [(10, 100_000), (20, 100), (30, 140)] {
            w.on_message(&header, &attitude(boot), t0 + Duration::from_millis(ms));
        }
        assert_eq!(w.stats.reboots, 1);
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::BoardRestarted)
        );
        // Lo STOP parte appena c'è il collegamento, prima che la stessa
        // scheda sia riconosciuta.
        assert_eq!(w.calib.busy(), Some(crate::calib::Flow::Motors));
        w.tick(t0 + Duration::from_millis(100));
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
        let (_, heartbeat) = autopilot_heartbeat();
        w.on_message(&header, &version(7), t0 + Duration::from_millis(200));
        w.on_message(&header, &heartbeat, t0 + Duration::from_millis(210));
        assert!(w.identity_confirmed());
        w.tick(t0 + Duration::from_millis(400));
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
        // Disarmata 1,2 s dopo il primo STOP: confermato.
        w.on_message(&header, &heartbeat, t0 + Duration::from_millis(1300));
        assert!(w.calib.busy().is_none());
    }

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    /// I giri del worker ogni 50 ms da `from` a `to` compresi: i
    /// `MAV_CMD_DO_MOTOR_TEST` mandati, con l'istante in ms.
    fn motor_ticks(
        w: &mut Worker,
        t0: Instant,
        rx: &crossbeam_channel::Receiver<MavMessage>,
        (from, to): (u64, u64),
    ) -> Vec<(u64, [f32; 7])> {
        let (h, _) = autopilot_heartbeat();
        let ack = gcs_ack(
            MavCmd::MAV_CMD_DO_MOTOR_TEST,
            MavResult::MAV_RESULT_ACCEPTED,
        );
        let mut out = Vec::new();
        for n in (from..=to).step_by(50) {
            w.tick(t0 + ms(n));
            for p in motor_tests(&sent_so_far(w, rx)) {
                // La scheda riconosce ogni comando che non è uno STOP.
                if p != MOTOR_STOP {
                    w.on_message(&h, &ack, t0 + ms(n));
                }
                out.push((n, p));
            }
        }
        out
    }

    const MOTOR_HOLD: [f32; 7] = [2.0, 0.0, 10.0, 2.0, 1.0, 1.0, 0.0];

    #[test]
    fn the_worker_resends_the_motor_stop_every_300_ms() {
        let (mut w, t0, rx) = holding_worker();
        w.on_calib(
            CalRequest::Motor(MotorRequest::Stop),
            t0 + ms(100),
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
        let sent = motor_ticks(&mut w, t0, &rx, (150, 1100));
        assert_eq!(
            sent,
            vec![(400, MOTOR_STOP), (700, MOTOR_STOP), (1000, MOTOR_STOP)]
        );
    }

    #[test]
    fn without_keepalive_the_worker_stops_the_motor() {
        use crate::calib::motors::{MotorPhase, StopReason};
        let (mut w, t0, rx) = holding_worker();
        let (h, heartbeat) = autopilot_heartbeat();
        // B vista al 10 %: il rinnovo a 0,5 s parte, lo STOP a 1 s senza
        // segnale di vita.
        let mut sent = Vec::new();
        for n in (50..=1000).step_by(50) {
            w.on_message(&h, &servo_raw(0, B_AT_10), t0 + ms(n - 10));
            sent.extend(motor_ticks(&mut w, t0, &rx, (n, n)));
        }
        assert_eq!(sent, vec![(500, MOTOR_HOLD), (1000, MOTOR_STOP)]);
        w.on_message(&h, &heartbeat, t0 + ms(2200));
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::KeepAliveLapsed)
        );
    }

    #[test]
    fn connect_disconnect_and_a_failed_link_send_three_motor_stops() {
        for close in 0..3 {
            let (mut w, t0, rx) = holding_worker();
            match close {
                0 => {
                    let listen = "127.0.0.1:0".parse().unwrap();
                    w.on_command(
                        9,
                        t0,
                        Command::Connect(Endpoint::Udp { listen }),
                        Instant::now,
                        SystemTime::now(),
                    );
                }
                1 => w.on_command(9, t0, Command::Disconnect, Instant::now, SystemTime::now()),
                _ => w.on_closed(&io::ErrorKind::ConnectionAborted.into(), Instant::now()),
            }
            // Il collegamento non c'è più: si leggono i primi tre invii.
            for n in 0..motors::STOP_BURST {
                let m = rx
                    .recv_timeout(Duration::from_secs(10))
                    .unwrap_or_else(|_| panic!("STOP numero {n} mancante ({close})"));
                assert!(motors::is_stop(&m), "{close}: {m:?}");
            }
        }
    }

    #[test]
    fn a_lost_link_sends_the_owed_stop_before_the_identity() {
        use crate::calib::motors::{MotorPhase, StopReason};
        let (mut w, t0, rx) = holding_worker();
        w.tick(t0 + ms(3100));
        assert_eq!(w.stats.state, LinkState::Lost);
        assert!(w.calib.motors.spin_unknown);
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_message(&h, &armed_heartbeat(), t0 + ms(4000));
        assert!(!w.identity_confirmed());
        w.tick(t0 + ms(4050));
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
        w.tick(t0 + ms(4350));
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
        // Confermato da una scheda non ancora riconosciuta: il dubbio resta.
        w.on_message(&h, &heartbeat, t0 + ms(5300));
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::LinkLost)
        );
        assert!(w.calib.motors.spin_unknown);
        w.on_message(&h, &version(7), t0 + ms(5400));
        w.on_message(&h, &heartbeat, t0 + ms(5410));
        assert!(w.identity_confirmed());
        w.tick(t0 + ms(5450));
        assert!(w.calib.busy().is_none());
        assert!(motor_tests(&sent_so_far(&mut w, &rx)).is_empty());
    }

    #[test]
    fn short_resumes_during_a_hold_stop_it_without_the_identity() {
        use crate::calib::motors::{MotorPhase, StopReason};
        let (mut w, t0, rx) = holding_worker();
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_calib(
            CalRequest::Motor(MotorRequest::KeepAlive),
            t0 + ms(2400),
            SystemTime::now(),
        );
        // Una ripresa corta della scheda armata dalla prova: l'identità
        // torna da dimostrare, e il rinnovo non parte. Parte lo STOP.
        w.on_message(&h, &armed_heartbeat(), t0 + ms(2500));
        assert_eq!(w.stats.state, LinkState::Connected);
        assert!(!w.identity_confirmed());
        w.tick(t0 + ms(2550));
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
        assert!(matches!(w.calib.motors.phase, MotorPhase::Stopping { .. }));
        // Un secondo silenzio corto prima della conferma dell'identità: lo
        // STOP continua.
        w.on_message(&h, &armed_heartbeat(), t0 + ms(5000));
        assert!(!w.identity_confirmed());
        assert_eq!(
            motor_ticks(&mut w, t0, &rx, (5050, 5050)),
            vec![(5050, MOTOR_STOP)]
        );
        w.on_message(&h, &heartbeat, t0 + ms(5100));
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::LinkLost)
        );
    }

    #[test]
    fn an_old_disarmed_heartbeat_does_not_confirm_the_worker_stop() {
        use crate::calib::motors::{MotorPhase, StopReason};
        let (mut w, t0, rx) = motor_worker();
        w.on_calib(CalRequest::Motor(hold_b()), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Motor(MotorRequest::Stop),
            t0 + ms(50),
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)).len(), 2);
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_message(&h, &heartbeat, t0 + ms(300));
        assert!(matches!(w.calib.motors.phase, MotorPhase::Stopping { .. }));
        assert_eq!(
            motor_ticks(&mut w, t0, &rx, (350, 350)),
            vec![(350, MOTOR_STOP)]
        );
        w.on_message(&h, &armed_heartbeat(), t0 + ms(1000));
        w.on_message(&h, &heartbeat, t0 + ms(1300));
        assert_eq!(w.calib.motors.phase, MotorPhase::Stopped(StopReason::User));
        // Di nuovo armata entro 5 s dalla conferma: lo STOP riparte.
        w.on_message(&h, &armed_heartbeat(), t0 + ms(2000));
        assert_eq!(
            motor_ticks(&mut w, t0, &rx, (2050, 2050)),
            vec![(2050, MOTOR_STOP)]
        );
    }

    #[test]
    fn withdrawn_props_or_a_stale_heartbeat_stop_the_worker_hold() {
        let (mut w, t0, rx) = holding_worker();
        w.on_calib(
            CalRequest::PropsRemoved(false),
            t0 + ms(100),
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);

        let (mut w, t0, rx) = holding_worker();
        let (h, _) = autopilot_heartbeat();
        // Un rinnovo ogni 0,5 s, con B vista al 10 % dopo il precedente.
        for n in [500, 1000, 1500] {
            w.on_message(&h, &servo_raw(0, B_AT_10), t0 + ms(n - 50));
            w.on_calib(
                CalRequest::Motor(MotorRequest::KeepAlive),
                t0 + ms(n - 50),
                SystemTime::now(),
            );
            assert_eq!(motor_ticks(&mut w, t0, &rx, (n, n)), vec![(n, MOTOR_HOLD)]);
        }
        w.on_message(&h, &servo_raw(0, B_AT_10), t0 + ms(2050));
        w.on_calib(
            CalRequest::Motor(MotorRequest::KeepAlive),
            t0 + ms(2050),
            SystemTime::now(),
        );
        // L'ultimo heartbeat ha più di 2 s: niente rinnovo, STOP.
        assert_eq!(
            motor_ticks(&mut w, t0, &rx, (2100, 2100)),
            vec![(2100, MOTOR_STOP)]
        );
    }

    #[test]
    fn esc_max_needs_the_escs_off_confirmed() {
        let (mut w, t0, rx) = motor_worker();
        w.on_calib(
            CalRequest::Motor(MotorRequest::EscMax),
            t0,
            SystemTime::now(),
        );
        assert_eq!(last_error(&w), Some(CalError::EscNotUnpowered));
        assert!(motor_tests(&sent_so_far(&mut w, &rx)).is_empty());
        w.on_calib(CalRequest::EscUnpowered(true), t0, SystemTime::now());
        assert!(w.calib.esc_unpowered);
        w.on_calib(
            CalRequest::Motor(MotorRequest::EscMax),
            t0,
            SystemTime::now(),
        );
        assert_eq!(
            motor_tests(&sent_so_far(&mut w, &rx)),
            vec![[1.0, 1.0, 2000.0, 2.0, 1.0, 1.0, 0.0]]
        );
        assert!(!w.calib.esc_unpowered, "conferma non consumata");
        assert!(!read(&w.shared).calib.esc_unpowered, "non pubblicata");
        // Cade con il ritiro delle eliche.
        let (mut w, t0, _rx) = motor_worker();
        w.on_calib(CalRequest::EscUnpowered(true), t0, SystemTime::now());
        assert!(w.calib.esc_unpowered);
        w.on_calib(CalRequest::PropsRemoved(false), t0, SystemTime::now());
        assert!(!w.calib.esc_unpowered);
        assert!(!read(&w.shared).calib.esc_unpowered, "non pubblicata");
        // Non vale fuori da `Connected`, e cade con le eliche.
        let mut w = worker();
        w.on_calib(CalRequest::EscUnpowered(true), t0, SystemTime::now());
        assert!(!w.calib.esc_unpowered);
        assert_eq!(last_error(&w), Some(CalError::NotConnected));
        let (mut w, t0, _rx) = motor_worker();
        w.on_calib(CalRequest::EscUnpowered(true), t0, SystemTime::now());
        w.tick(t0 + ms(3100));
        assert_eq!(w.stats.state, LinkState::Lost);
        assert!(!w.calib.esc_unpowered);
    }

    /// SERVO_OUTPUT_RAW con `port` e le uscite 1-4 `out`, le altre a 0.
    fn servo_raw(port: u8, out: [u16; 4]) -> MavMessage {
        MavMessage::SERVO_OUTPUT_RAW(mavlink::dialects::ardupilotmega::SERVO_OUTPUT_RAW_DATA {
            port,
            servo1_raw: out[0],
            servo2_raw: out[1],
            servo3_raw: out[2],
            servo4_raw: out[3],
            ..mavlink::dialects::ardupilotmega::SERVO_OUTPUT_RAW_DATA::DEFAULT
        })
    }

    /// Le uscite 1-4 del banco con B (OUT4) tenuto al 10 %: 1100 µs.
    const B_AT_10: [u16; 4] = [1000, 1000, 1000, 1100];

    #[test]
    fn a_refused_props_confirmation_drops_the_escs_off_one() {
        let (mut w, t0, _rx) = motor_worker();
        w.on_calib(CalRequest::PropsRemoved(false), t0, SystemTime::now());
        w.on_calib(CalRequest::EscUnpowered(true), t0, SystemTime::now());
        assert!(w.calib.esc_unpowered);
        let (h, _) = autopilot_heartbeat();
        w.on_message(&h, &armed_heartbeat(), t0 + ms(100));
        w.on_calib(
            CalRequest::PropsRemoved(true),
            t0 + ms(200),
            SystemTime::now(),
        );
        assert_eq!(last_error(&w), Some(CalError::Armed));
        assert!(!w.calib.props_removed);
        assert!(!w.calib.esc_unpowered);
        assert!(!read(&w.shared).calib.esc_unpowered, "non pubblicata");
    }

    #[test]
    fn confirmations_during_a_test_are_idempotent_and_escs_on_stops_the_rise() {
        // Le eliche confermate di nuovo con la scheda armata dalla prova: un
        // nulla di fatto, senza rifiuto né STOP.
        let (mut w, t0, rx) = holding_worker();
        let (h, _) = autopilot_heartbeat();
        w.on_message(&h, &armed_heartbeat(), t0 + ms(100));
        w.on_calib(
            CalRequest::PropsRemoved(true),
            t0 + ms(200),
            SystemTime::now(),
        );
        assert_eq!(w.calib.refusals.len(), 0, "{:?}", w.calib.refusals);
        assert!(w.calib.props_removed);
        assert!(motor_tests(&sent_so_far(&mut w, &rx)).is_empty());
        // «ESC spenti» ritirata durante la salita: lo STOP subito.
        let (mut w, t0, rx) = motor_worker();
        w.on_calib(CalRequest::EscUnpowered(true), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Motor(MotorRequest::EscMax),
            t0,
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)).len(), 1);
        w.on_calib(
            CalRequest::EscUnpowered(false),
            t0 + ms(100),
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
    }

    #[test]
    fn the_worker_raises_the_escs_one_letter_at_a_time_and_lowers_them_with_the_stop() {
        use crate::calc::motors::Letter;
        use crate::calib::motors::{MotorPhase, StopReason};
        let max = |seq: f32| [seq, 1.0, 2000.0, 2.0, 1.0, 1.0, 0.0];
        let (mut w, t0, rx) = motor_worker();
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_calib(CalRequest::EscUnpowered(true), t0, SystemTime::now());
        w.on_calib(
            CalRequest::Motor(MotorRequest::EscMax),
            t0,
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![max(1.0)]);
        // Il banco: A su OUT1, B su OUT4, C su OUT2, D su OUT3. Le uscite
        // 17-32 (`port` 1) al massimo non fanno salire la lettera dopo.
        w.on_message(&h, &servo_raw(1, [2000; 4]), t0 + ms(50));
        w.on_calib(
            CalRequest::Motor(MotorRequest::KeepAlive),
            t0 + ms(100),
            SystemTime::now(),
        );
        assert!(motor_ticks(&mut w, t0, &rx, (100, 100)).is_empty());
        let steps = [
            (200, [2000, 1000, 1000, 1000], 2.0),
            (400, [2000, 1000, 1000, 2000], 3.0),
            (600, [2000, 2000, 1000, 2000], 4.0),
        ];
        for (n, out, next) in steps {
            w.on_message(&h, &servo_raw(0, out), t0 + ms(n));
            w.on_calib(
                CalRequest::Motor(MotorRequest::KeepAlive),
                t0 + ms(n + 50),
                SystemTime::now(),
            );
            assert_eq!(
                motor_ticks(&mut w, t0, &rx, (n + 50, n + 50)),
                vec![(n + 50, max(next))]
            );
        }
        w.on_message(&h, &servo_raw(0, [2000; 4]), t0 + ms(800));
        w.on_calib(
            CalRequest::Motor(MotorRequest::KeepAlive),
            t0 + ms(850),
            SystemTime::now(),
        );
        assert!(motor_ticks(&mut w, t0, &rx, (850, 850)).is_empty());
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::EscMax {
                letter: Letter::D,
                at_max: true
            }
        );
        w.on_message(&h, &heartbeat, t0 + ms(1000));
        w.on_calib(
            CalRequest::Motor(MotorRequest::EscDescend),
            t0 + ms(1100),
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
        assert_eq!(w.calib.motors.phase, MotorPhase::EscMin);
        // Le quattro uscite al minimo dopo lo STOP, poi l'heartbeat disarmato
        // almeno 1,2 s dopo il primo STOP.
        w.on_message(&h, &servo_raw(0, [1000; 4]), t0 + ms(1200));
        w.on_calib(
            CalRequest::Motor(MotorRequest::KeepAlive),
            t0 + ms(1250),
            SystemTime::now(),
        );
        assert!(motor_ticks(&mut w, t0, &rx, (1250, 1250)).is_empty());
        assert!(matches!(w.calib.motors.phase, MotorPhase::Stopping { .. }));
        w.on_message(&h, &heartbeat, t0 + ms(2300));
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::EscAtMin)
        );
    }

    #[test]
    fn a_worker_panic_sends_three_motor_stops() {
        let (w, _t0, rx) = holding_worker();
        let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || {
            let _worker = w;
            panic!("panico di prova del worker");
        }));
        assert!(panicked.is_err());
        for n in 0..motors::STOP_BURST {
            let m = rx
                .recv_timeout(Duration::from_secs(10))
                .unwrap_or_else(|_| panic!("STOP numero {n} mancante"));
            assert!(motors::is_stop(&m), "{m:?}");
        }
    }

    // L'unione dei task 18 e 20 nella linea unica: le interazioni che nessuno dei
    // due rami poteva provare.

    /// L'ultimo rifiuto registrato.
    fn last_refusal(w: &Worker) -> Option<CalError> {
        w.calib.refusals.back().map(|r| r.error.clone())
    }

    fn hold_b() -> MotorRequest {
        MotorRequest::Hold {
            letter: crate::calc::motors::Letter::B,
            throttle_pct: 10.0,
        }
    }

    /// Con il flusso del joypad attivo nel worker non comincia nessuna procedura
    /// (motori, accelerometri, bussola, riavvio): niente parte. Fermato il flusso
    /// (`ManualPause`) la prova motori parte. Vista fallire senza `pilot_stream` in
    /// `readiness` (partiva il DO_MOTOR_TEST).
    #[test]
    fn no_calibration_starts_while_the_pilot_stream_flows() {
        use crate::calib::mag::MagRequest;
        let (mut w, t0, rx) = motor_worker();
        let stream = w.stats.manual_stream;
        w.on_command(
            0,
            Instant::now(),
            Command::Manual {
                mc: ManualControl::NEUTRAL,
                stream,
            },
            Instant::now,
            SystemTime::now(),
        );
        assert_eq!(w.manual.stats().sent, 1);
        sent_so_far(&mut w, &rx);
        for r in [
            CalRequest::Motor(hold_b()),
            CalRequest::Accel(AccelRequest::Start),
            CalRequest::Accel(AccelRequest::StartLevel),
            CalRequest::Mag(MagRequest::Start { mask: 1 }),
            CalRequest::Reboot,
        ] {
            w.on_calib(r.clone(), t0, SystemTime::now());
            assert_eq!(last_refusal(&w), Some(CalError::PilotStream), "{r:?}");
        }
        assert!(w.calib.busy().is_none());
        assert!(
            sent_so_far(&mut w, &rx)
                .iter()
                .all(|m| !matches!(m, MavMessage::COMMAND_LONG(_))),
            "un comando è partito"
        );
        w.on_command(
            0,
            Instant::now(),
            Command::ManualPause,
            Instant::now,
            SystemTime::now(),
        );
        w.on_calib(CalRequest::Motor(hold_b()), t0, SystemTime::now());
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_HOLD]);
        assert_eq!(w.calib.busy(), Some(crate::calib::Flow::Motors));
    }

    /// Motori e accelerometri si escludono nei due sensi (la bussola contro i motori
    /// la prova `calib_motors`).
    #[test]
    fn motors_and_accelerometers_block_each_other() {
        use crate::calib::Flow;
        let (mut w, t0, rx) = holding_worker();
        for r in [
            AccelRequest::Start,
            AccelRequest::StartLevel,
            AccelRequest::StartGyro,
        ] {
            w.on_calib(CalRequest::Accel(r.clone()), t0, SystemTime::now());
            assert_eq!(
                last_refusal(&w),
                Some(CalError::Busy(Flow::Motors)),
                "{r:?}"
            );
        }
        assert_eq!(w.calib.busy(), Some(Flow::Motors));
        assert!(sent_so_far(&mut w, &rx)
            .iter()
            .all(|m| !matches!(m, MavMessage::COMMAND_LONG(c)
                if c.command != MavCmd::MAV_CMD_DO_MOTOR_TEST)));

        let (mut w, t0, rx) = motor_worker();
        w.on_calib(
            CalRequest::Accel(AccelRequest::Start),
            t0,
            SystemTime::now(),
        );
        assert_eq!(w.calib.busy(), Some(Flow::Accel));
        sent_so_far(&mut w, &rx);
        for r in [hold_b(), MotorRequest::EscMax] {
            w.on_calib(CalRequest::EscUnpowered(true), t0, SystemTime::now());
            w.on_calib(CalRequest::Motor(r.clone()), t0, SystemTime::now());
            assert_eq!(last_refusal(&w), Some(CalError::Busy(Flow::Accel)), "{r:?}");
        }
        assert!(motor_tests(&sent_so_far(&mut w, &rx)).is_empty());
    }

    /// Un cambio di scheda durante una prova motori: i tre STOP alla scheda di prima
    /// partono per primi, prima della richiesta dei parametri alla nuova; poi la
    /// generazione del flusso del joypad cambia e un MANUAL_CONTROL di quella di
    /// prima, in coda, cade. Vista fallire con gli STOP in fondo a `board_changed`
    /// (partiva prima il PARAM_REQUEST_LIST).
    #[test]
    fn a_board_change_stops_the_old_board_before_anything_else() {
        let (mut w, t0, rx) = holding_worker();
        let old = w.stats.manual_stream;
        sent_so_far(&mut w, &rx);
        let (header, _) = autopilot_heartbeat();
        w.on_message(&header, &version(8), t0 + ms(10));
        assert_eq!(w.stats.board_changes, 1);
        let sent = sent_so_far(&mut w, &rx);
        assert!(sent.len() > motors::STOP_BURST, "{sent:?}");
        for m in &sent[..motors::STOP_BURST] {
            assert!(motors::is_stop(m), "{m:?}");
            assert!(matches!(m, MavMessage::COMMAND_LONG(c)
                if (c.target_system, c.target_component) == (1, 1)));
        }
        assert!(sent
            .iter()
            .any(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_))));
        assert_ne!(w.stats.manual_stream, old);
        w.on_command(
            0,
            Instant::now(),
            Command::Manual {
                mc: ManualControl::NEUTRAL,
                stream: old,
            },
            Instant::now,
            SystemTime::now(),
        );
        assert_eq!(w.manual.stats().dropped_old_stream, 1);
        assert!(sent_so_far(&mut w, &rx)
            .iter()
            .all(|m| !matches!(m, MavMessage::MANUAL_CONTROL(_))));
    }

    // L'unione del riavvio lungo con la prova motori: il riavvio tenuto finché
    // la versione non dice chi è, e la sessione dei motori.

    /// Il motore B tenuto, poi la scheda riparte con una ripresa corta:
    /// l'orologio torna indietro e il riavvio si tiene fino alla versione.
    /// Verso la scheda tenuta partono solo lo STOP e i suoi rinvii, mai un
    /// rinnovo; la scheda ripartita, disarmata, conferma lo STOP prima della
    /// versione, e la sessione resta aperta per il suo esito.
    fn held_restart_during_a_hold() -> (Worker, Instant, crossbeam_channel::Receiver<MavMessage>) {
        use crate::calib::motors::{MotorPhase, StopReason};
        let (mut w, t0, rx) = holding_worker();
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_message(&h, &attitude(100_000), t0 + ms(10));
        w.on_calib(
            CalRequest::Motor(MotorRequest::KeepAlive),
            t0 + ms(2400),
            SystemTime::now(),
        );
        w.on_message(&h, &heartbeat, t0 + ms(2500));
        // B al 10 %: con l'identità dimostrata il rinnovo partirebbe.
        w.on_message(&h, &servo_raw(0, B_AT_10), t0 + ms(2505));
        w.on_message(&h, &attitude(100), t0 + ms(2510));
        w.on_message(&h, &attitude(140), t0 + ms(2520));
        assert!(w.held_reboot.is_some());
        assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 0));
        assert_eq!(
            motor_ticks(&mut w, t0, &rx, (2550, 3500)),
            vec![
                (2550, MOTOR_STOP),
                (2850, MOTOR_STOP),
                (3150, MOTOR_STOP),
                (3450, MOTOR_STOP)
            ]
        );
        w.on_message(&h, &heartbeat, t0 + ms(3800));
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::LinkLost)
        );
        assert_eq!(w.calib.busy(), Some(crate::calib::Flow::Motors));
        (w, t0, rx)
    }

    /// La versione dice la stessa scheda: il riavvio si conta e la sessione
    /// finisce «riavviata», con lo STOP dovuto che parte prima dell'identità
    /// e il dubbio che finisce con la scheda riconosciuta. `on_reboot`
    /// raggiunge la prova motori una volta sola: una versione dopo non la
    /// riapre e non manda altri STOP. Vista fallire senza
    /// `MotorCal::on_restart_held` (fase `Idle`, nessuno STOP dopo la
    /// versione).
    #[test]
    fn a_held_restart_ends_the_motor_session_as_restarted_once() {
        use crate::calib::motors::{MotorPhase, StopReason};
        let (mut w, t0, rx) = held_restart_during_a_hold();
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_message(&h, &version(7), t0 + ms(3900));
        assert_eq!((w.stats.reboots, w.stats.board_changes), (1, 0));
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::BoardRestarted)
        );
        assert!(w.calib.motors.spin_unknown);
        assert!(!w.identity_confirmed());
        assert_eq!(
            motor_ticks(&mut w, t0, &rx, (3950, 3950)),
            vec![(3950, MOTOR_STOP)]
        );
        w.on_message(&h, &version(7), t0 + ms(4000));
        w.on_message(&h, &heartbeat, t0 + ms(4010));
        w.on_message(&h, &heartbeat, t0 + ms(5200));
        w.tick(t0 + ms(5250));
        assert!(w.identity_confirmed());
        assert!(w.calib.busy().is_none());
        assert_eq!(
            w.calib.motors.phase,
            MotorPhase::Stopped(StopReason::BoardRestarted)
        );
        w.on_message(&h, &version(7), t0 + ms(5300));
        assert!(motor_ticks(&mut w, t0, &rx, (5300, 6000)).is_empty());
        assert_eq!(w.stats.reboots, 1);
        assert!(w.calib.busy().is_none());
    }

    /// Il riavvio tenuto si rivela un'altra scheda, dalla versione o dal suo
    /// silenzio (a scheda disarmata): i tre STOP vanno alla scheda di prima,
    /// prima della richiesta dei parametri alla nuova, anche con lo STOP già
    /// confermato da chi risponde. Vista fallire senza
    /// `MotorCal::on_restart_held` (nessuno STOP).
    #[test]
    fn a_held_restart_of_another_board_stops_the_old_board_first() {
        use crate::calib::motors::{MotorPhase, StopReason};
        for silent in [false, true] {
            let (mut w, t0, rx) = held_restart_during_a_hold();
            sent_so_far(&mut w, &rx);
            let (h, heartbeat) = autopilot_heartbeat();
            let mut sent = Vec::new();
            if silent {
                let mut s = 4;
                while w.stats.board_changes == 0 && s <= 70 {
                    let now = t0 + Duration::from_secs(s);
                    w.on_message(&h, &heartbeat, now);
                    w.tick(now);
                    sent = sent_so_far(&mut w, &rx);
                    s += 1;
                }
                assert!(w.stats.version_unanswered);
            } else {
                w.on_message(&h, &version(8), t0 + ms(3900));
                sent = sent_so_far(&mut w, &rx);
            }
            assert_eq!((w.stats.reboots, w.stats.board_changes), (0, 1), "{silent}");
            assert_eq!(
                w.calib.motors.phase,
                MotorPhase::Stopped(StopReason::BoardChanged),
                "{silent}"
            );
            let stops: Vec<usize> = (0..sent.len())
                .filter(|&i| motors::is_stop(&sent[i]))
                .collect();
            assert_eq!(stops.len(), motors::STOP_BURST, "{silent}: {sent:?}");
            assert!(stops.iter().all(|&i| matches!(&sent[i],
                MavMessage::COMMAND_LONG(c) if (c.target_system, c.target_component) == (1, 1))));
            let list = sent
                .iter()
                .position(|m| matches!(m, MavMessage::PARAM_REQUEST_LIST(_)))
                .expect("richiesta dei parametri alla scheda nuova");
            assert!(stops.iter().all(|&i| i < list), "{silent}: {sent:?}");
        }
    }

    /// Dopo un ritorno l'identità aspetta anche il confronto dell'orologio
    /// (`clock_check`), con la versione già arrivata: un avvio dei motori è
    /// rifiutato e parte solo dopo il confronto; uno STOP non aspetta mai.
    /// Vista fallire con `identity_confirmed` senza `clock_check` (il motore
    /// partiva prima del confronto).
    #[test]
    fn the_clock_wait_refuses_motor_starts_and_never_stops() {
        let (mut w, t0, rx) = motor_worker();
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_message(&h, &attitude(100_000), t0 + ms(10));
        w.on_message(&h, &heartbeat, t0 + ms(2500));
        w.on_message(&h, &version(7), t0 + ms(2510));
        w.on_message(&h, &heartbeat, t0 + ms(2520));
        assert!(w.clock_check.is_some() && !w.identity_confirmed());
        sent_so_far(&mut w, &rx);
        w.on_calib(
            CalRequest::Motor(hold_b()),
            t0 + ms(2530),
            SystemTime::now(),
        );
        assert_eq!(last_refusal(&w), Some(CalError::BoardUnconfirmed));
        assert!(motor_tests(&sent_so_far(&mut w, &rx)).is_empty());
        // Un valore della stessa accensione: l'orologio è verificato.
        w.on_message(&h, &attitude(102_600), t0 + ms(2540));
        assert!(w.identity_confirmed());
        w.on_calib(
            CalRequest::Motor(hold_b()),
            t0 + ms(2550),
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_HOLD]);
        let ack = gcs_ack(
            MavCmd::MAV_CMD_DO_MOTOR_TEST,
            MavResult::MAV_RESULT_ACCEPTED,
        );
        w.on_message(&h, &ack, t0 + ms(2560));
        // Un altro ritorno: l'orologio è di nuovo da confrontare, e lo STOP
        // della pagina parte subito, poi i suoi rinvii.
        w.on_message(&h, &heartbeat, t0 + ms(5100));
        assert!(w.clock_check.is_some() && !w.identity_confirmed());
        w.on_calib(
            CalRequest::Motor(MotorRequest::Stop),
            t0 + ms(5110),
            SystemTime::now(),
        );
        assert_eq!(motor_tests(&sent_so_far(&mut w, &rx)), vec![MOTOR_STOP]);
        assert_eq!(
            motor_ticks(&mut w, t0, &rx, (5150, 5450)),
            vec![(5450, MOTOR_STOP)]
        );
    }

    // La sorveglianza dei flussi (`stream_watch`): con l'heartbeat vivo, i
    // messaggi con l'orologio della scheda che tacciono.

    fn is_interval(m: &MavMessage) -> bool {
        matches!(m, MavMessage::COMMAND_LONG(c)
            if c.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL)
    }

    /// Il banco con la versione (UID 1), l'ACK degli intervalli e l'heartbeat
    /// dopo (l'UID dimostrato), e un ATTITUDE con l'orologio `clock` a 300 ms.
    fn streaming_bench(clock: u32) -> Bench {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.from(200, BOARD, &interval_ack());
        b.beat(250);
        b.from(300, BOARD, &attitude(clock));
        assert!(b.w.identity_confirmed());
        b
    }

    /// Vista fallire senza la sorveglianza: nessuna richiesta dopo il
    /// silenzio dei flussi, e nessuno stato da mostrare.
    #[test]
    fn silent_streams_are_asked_again_three_times_then_said() {
        let mut b = streaming_bench(60_000);
        let flows = streams::STREAMS.len();
        let start = b.sent(is_interval);
        assert_eq!(start, flows);
        // 3 s dall'ultimo ATTITUDE: ancora niente.
        b.run_until(3300);
        assert_eq!(b.sent(is_interval), start);
        b.run_until(3350);
        assert_eq!(b.sent(is_interval), start + flows);
        // Un tentativo ogni 5 s, tre in tutto.
        b.run_until(8300);
        assert_eq!(b.sent(is_interval), start + flows);
        b.run_until(8350);
        assert_eq!(b.sent(is_interval), start + 2 * flows);
        b.run_until(13_350);
        assert_eq!(b.sent(is_interval), start + 3 * flows);
        assert!(!b.w.stats.streams_silent);
        b.run_until(18_350);
        assert!(b.w.stats.streams_silent);
        b.w.publish(Instant::now());
        assert!(read(&b.w.shared).link.streams_silent);
        // Poi un tentativo lento ogni 30 s, finché dura l'heartbeat, con lo
        // stato che resta. Vista fallire con la sorveglianza muta per sempre.
        b.run_until(48_300);
        assert_eq!(b.sent(is_interval), start + 3 * flows);
        b.run_until(48_350);
        assert_eq!(b.sent(is_interval), start + 4 * flows);
        assert!(b.w.stats.streams_silent);
        b.run_until(78_300);
        assert_eq!(b.sent(is_interval), start + 4 * flows);
        b.run_until(78_350);
        assert_eq!(b.sent(is_interval), start + 5 * flows);
        // Il primo messaggio con l'orologio chiude l'episodio.
        b.from(78_400, BOARD, &attitude(138_100));
        b.tick(78_450);
        assert!(!b.w.stats.streams_silent);
        assert_eq!(b.w.stats.reboots, 0);
    }

    /// Un tentativo della sorveglianza senza ACK, con la scheda che ha già
    /// accettato gli intervalli in questo collegamento: niente ripiego
    /// (REQUEST_DATA_STREAM a 4 Hz porterebbe ATTITUDE da 20 a 4 Hz e
    /// SERVO_OUTPUT_RAW della prova motori da 10 a 4 Hz, e li lascerebbe
    /// così), la richiesta resta quella degli intervalli. Vista fallire con il
    /// ripiego.
    #[test]
    fn a_lost_ack_after_accepted_intervals_never_falls_back() {
        let mut b = streaming_bench(60_000);
        b.run_until(3350);
        assert_eq!(b.w.stats.streams, StreamRequest::Waiting);
        b.run_until(6350);
        assert_eq!(b.sent(is_legacy_request), 0);
        assert_eq!(b.w.stats.streams, StreamRequest::Intervals);
    }

    /// Dopo un riavvio gli intervalli vanno di nuovo provati: la richiesta
    /// del riavvio senza ACK ripiega, come all'ingresso.
    #[test]
    fn after_a_reboot_the_intervals_are_proven_again() {
        let mut b = streaming_bench(60_000);
        b.run_until(3350);
        b.from(3400, BOARD, &interval_ack());
        b.from(3500, BOARD, &attitude(2000));
        b.from(3550, BOARD, &attitude(2050));
        b.from(3600, BOARD, &version(1));
        assert_eq!(b.w.stats.reboots, 1);
        assert_eq!(b.w.stats.streams, StreamRequest::Waiting);
        b.from(3650, BOARD, &attitude(2150));
        b.run_until(5650);
        assert_eq!(b.sent(is_legacy_request), 1);
        assert_eq!(b.w.stats.streams, StreamRequest::Legacy);
    }

    /// Una richiesta iniziale a cui non è mai arrivato niente (persa su UDP,
    /// o una scheda che accetta e non manda): tentativi a 3, 8 e 13 s e «non
    /// manda» a 18 s. Vista fallire con la sorveglianza che partiva solo dal
    /// primo messaggio con l'orologio: ogni pagina a «—» per sempre.
    #[test]
    fn streams_that_never_came_are_asked_again_from_the_first_request() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.from(200, BOARD, &interval_ack());
        let flows = streams::STREAMS.len();
        assert_eq!(b.sent(is_interval), flows);
        b.run_until(3000);
        assert_eq!(b.sent(is_interval), flows);
        b.run_until(3050);
        assert_eq!(b.sent(is_interval), 2 * flows);
        b.run_until(8050);
        assert_eq!(b.sent(is_interval), 3 * flows);
        b.run_until(13_050);
        assert_eq!(b.sent(is_interval), 4 * flows);
        assert!(!b.w.stats.streams_silent);
        b.run_until(18_050);
        assert!(b.w.stats.streams_silent);
        assert_eq!(b.sent(is_legacy_request), 0);
    }

    /// La fine del BOOT chiede gli intervalli e lascia stare i tentativi
    /// della versione in corso (la chiede il ritorno dei flussi). Vista
    /// fallire con la versione chiesta di nuovo, e il suo conto ripartito.
    #[test]
    fn the_boot_end_does_not_restart_the_version_retries() {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(200, BOARD, &interval_ack());
        b.from(300, BOARD, &attitude(60_000));
        let (intervals, versions) = (b.sent(is_interval), b.sent(is_version_request));
        b.from(500, BOARD, &booting_heartbeat());
        b.beat(600);
        assert_eq!(b.sent(is_interval), 2 * intervals);
        assert_eq!(b.sent(is_version_request), versions);
    }

    /// Un riavvio con l'heartbeat sempre vivo e i flussi della scheda a 0:
    /// chiesti di nuovo, tornano con l'orologio ripartito, e il riavvio si
    /// riconosce una volta, dopo la versione. Vista fallire senza la
    /// sorveglianza: nessun riavvio, nessuna richiesta.
    #[test]
    fn a_reboot_without_a_heartbeat_gap_is_recognised_once_when_the_streams_return() {
        let mut b = streaming_bench(60_000);
        let versions = b.sent(is_version_request);
        b.run_until(3350);
        b.from(3400, BOARD, &interval_ack());
        b.from(3500, BOARD, &attitude(2000));
        // Il ritorno dei flussi chiede la versione: un riavvio si tiene finché
        // non risponde.
        assert_eq!(b.sent(is_version_request), versions + 1);
        b.from(3550, BOARD, &attitude(2050));
        assert_eq!(b.w.stats.reboots, 0);
        assert!(b.w.held_reboot.is_some() && !b.w.identity_confirmed());
        b.from(3600, BOARD, &version(1));
        assert_eq!(b.w.stats.reboots, 1);
        b.from(3650, BOARD, &attitude(2150));
        b.from(3700, BOARD, &version(1));
        b.beat(3800);
        b.run_until(20_000);
        assert_eq!((b.w.stats.reboots, b.w.stats.board_changes), (1, 0));
        assert_eq!(b.w.stats.resumed_after_gap, 0);
    }

    /// I flussi azzerati da altri, senza riavvio: chiesti di nuovo, tornano
    /// con l'orologio di prima, e niente si conta.
    #[test]
    fn silent_streams_without_a_reboot_count_nothing() {
        let mut b = streaming_bench(60_000);
        b.run_until(3350);
        b.from(3400, BOARD, &attitude(63_400));
        b.from(3450, BOARD, &attitude(63_450));
        assert!(b.w.identity_confirmed());
        b.from(3500, BOARD, &version(1));
        b.run_until(10_000);
        assert_eq!((b.w.stats.reboots, b.w.stats.board_changes), (0, 0));
        assert!(b.w.identity_confirmed() && !b.w.stats.streams_silent);
    }

    fn booting_heartbeat() -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            base_mode: MavModeFlag::empty(),
            system_status: MavState::MAV_STATE_BOOT,
            ..HEARTBEAT_DATA::DEFAULT
        })
    }

    /// Heartbeat in `MAV_STATE_BOOT`: la scheda si avvia e non manda flussi,
    /// la sorveglianza aspetta; all'uscita i flussi si chiedono subito.
    #[test]
    fn the_boot_heartbeats_hold_the_watch_and_their_end_asks_at_once() {
        let mut b = streaming_bench(60_000);
        let start = b.sent(is_interval);
        for at in (1000..=6000).step_by(1000) {
            b.from(at, BOARD, &booting_heartbeat());
            b.tick(at + 50);
        }
        assert_eq!(b.sent(is_interval), start);
        b.beat(7000);
        assert_eq!(b.sent(is_interval), 2 * start);
    }

    /// Una richiesta dei flussi con la prova motori in corso rimette
    /// SERVO_OUTPUT_RAW alla frequenza della prova (10 Hz), non a quella della
    /// base. Vista fallire con la sola richiesta della base (5 Hz).
    #[test]
    fn a_new_stream_request_keeps_the_motor_servo_rate() {
        let (mut w, t0, rx) = holding_worker();
        sent_so_far(&mut w, &rx);
        w.request_streams(t0 + ms(100));
        let last_servo = sent_so_far(&mut w, &rx).iter().rev().find_map(|m| match m {
            MavMessage::COMMAND_LONG(c)
                if c.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL && c.param1 == 36.0 =>
            {
                Some(c.param2)
            }
            _ => None,
        });
        assert_eq!(last_servo, Some(100_000.0));
    }

    /// Gli intervalli di SERVO_OUTPUT_RAW (id 36) in `sent`, in µs.
    fn servo_intervals(sent: &[MavMessage]) -> Vec<f32> {
        sent.iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_LONG(c)
                    if c.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL && c.param1 == 36.0 =>
                {
                    Some(c.param2)
                }
                _ => None,
            })
            .collect()
    }

    /// Lo STOP della prova del motore tenuto, confermato dalla scheda
    /// disarmata.
    fn stop_confirmed(w: &mut Worker, t0: Instant, at: u64) {
        use crate::calib::motors::{MotorPhase, StopReason};
        w.on_calib(
            CalRequest::Motor(MotorRequest::Stop),
            t0 + ms(at),
            SystemTime::now(),
        );
        let (h, heartbeat) = autopilot_heartbeat();
        w.on_message(&h, &heartbeat, t0 + ms(at + 200));
        w.on_message(&h, &heartbeat, t0 + ms(at + 1200));
        assert_eq!(w.calib.motors.phase, MotorPhase::Stopped(StopReason::User));
    }

    /// Una richiesta dei flussi dopo la fine della prova (STOP confermato)
    /// chiede SERVO_OUTPUT_RAW alla frequenza della base (5 Hz), e il
    /// ripristino del giro dopo non la contraddice.
    #[test]
    fn a_stream_request_after_the_motor_test_asks_the_base_servo_rate() {
        let (mut w, t0, rx) = holding_worker();
        stop_confirmed(&mut w, t0, 100);
        sent_so_far(&mut w, &rx);
        w.request_streams(t0 + ms(1400));
        w.tick(t0 + ms(1450));
        let sent = servo_intervals(&sent_so_far(&mut w, &rx));
        assert!(sent.iter().all(|&us| us == 200_000.0), "{sent:?}");
        assert!(!sent.is_empty());
    }

    /// Un tentativo con il motore che gira, e la prova che finisce prima
    /// dell'ACK: la richiesta porta i 10 Hz della prova, e il ripristino
    /// della base, mandato dopo, è l'ultimo.
    #[test]
    fn a_request_while_the_motor_spins_then_the_test_ends_before_the_ack() {
        let (mut w, t0, rx) = holding_worker();
        sent_so_far(&mut w, &rx);
        w.request_streams(t0 + ms(50));
        assert_eq!(servo_intervals(&sent_so_far(&mut w, &rx)), vec![100_000.0]);
        stop_confirmed(&mut w, t0, 100);
        w.tick(t0 + ms(1350));
        let (h, _) = autopilot_heartbeat();
        w.on_message(&h, &interval_ack(), t0 + ms(1400));
        w.tick(t0 + ms(1450));
        assert_eq!(servo_intervals(&sent_so_far(&mut w, &rx)), vec![200_000.0]);
    }

    // Parametri scritti che aspettano il riavvio (`Shared::reboot_due`).

    /// Collegata alla scheda con l'UID 1 e l'identità dimostrata, l'elenco con
    /// il solo `FRAME_CLASS` (chiede il riavvio) a 1, e la sua scrittura a 2
    /// partita a 300 ms, senza rilettura.
    fn frame_class_written() -> Bench {
        let mut b = Bench::connected(MavType::MAV_TYPE_QUADROTOR);
        b.from(100, BOARD, &version(1));
        b.beat(150);
        b.download(200, "FRAME_CLASS");
        assert_eq!(b.write(300, "FRAME_CLASS"), None);
        b
    }

    fn frame_class_due(b: &Bench) -> bool {
        b.w.reboot_due.iter().eq(["FRAME_CLASS"])
    }

    /// Chiusa senza rilettura da una ripresa dopo 2,5 s di silenzio.
    fn frame_class_closed_at_a_resume() -> Bench {
        let mut b = frame_class_written();
        b.from(2500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(b.w.stats.resumed_after_gap, 1);
        assert_eq!(
            b.w.write_log.back(),
            Some(&("FRAME_CLASS".to_string(), Ok(WriteOutcome::Timeout)))
        );
        assert!(b.w.reboot_due.is_empty());
        b
    }

    #[test]
    fn a_late_readback_of_the_wanted_value_is_reboot_due() {
        let mut b = frame_class_closed_at_a_resume();
        b.from(2600, BOARD, &readback("FRAME_CLASS", 2.0));
        assert_eq!(
            b.w.write_log.back(),
            Some(&(
                "FRAME_CLASS".to_string(),
                Ok(WriteOutcome::LateReadback(2.0))
            ))
        );
        assert!(frame_class_due(&b), "{:?}", b.w.reboot_due);
    }

    #[test]
    fn a_late_readback_of_another_value_is_not_reboot_due() {
        let mut b = frame_class_closed_at_a_resume();
        b.from(2600, BOARD, &readback("FRAME_CLASS", 1.0));
        assert_eq!(
            b.w.write_log.back(),
            Some(&(
                "FRAME_CLASS".to_string(),
                Ok(WriteOutcome::LateReadback(1.0))
            ))
        );
        assert!(b.w.reboot_due.is_empty());
    }

    /// Il valore voluto che è anche una risposta di prima superata: può essere
    /// la sua copia, e non dice che la scheda ha il valore nuovo.
    #[test]
    fn a_doubtful_late_readback_is_not_reboot_due() {
        let mut b = frame_class_written();
        b.from(350, BOARD, &readback("FRAME_CLASS", 2.0));
        let (at, _) = b.at(400);
        b.w.write_param("FRAME_CLASS", 1.0, at);
        b.from(450, BOARD, &readback("FRAME_CLASS", 1.0));
        assert_eq!(b.write(500, "FRAME_CLASS"), None);
        b.from(2500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(
            b.w.write_log.back(),
            Some(&("FRAME_CLASS".to_string(), Ok(WriteOutcome::Timeout)))
        );
        // Le conferme di prima sono già contate: qui si guarda solo la
        // rilettura tardiva.
        b.w.reboot_due.clear();
        b.from(2600, BOARD, &readback("FRAME_CLASS", 2.0));
        let last: Vec<_> = b.w.write_log.iter().rev().take(2).collect();
        assert_eq!(
            last,
            [
                &("FRAME_CLASS".to_string(), Ok(WriteOutcome::Uncertain(2.0))),
                &(
                    "FRAME_CLASS".to_string(),
                    Ok(WriteOutcome::LateReadback(2.0))
                ),
            ]
        );
        assert!(b.w.reboot_due.is_empty(), "{:?}", b.w.reboot_due);
    }

    /// L'orologio della scheda tornato indietro dopo Lost: il riavvio si tiene
    /// fino alla versione, ma la scheda è ripartita comunque, e l'insieme si
    /// svuota subito, pubblicato.
    #[test]
    fn a_held_reboot_clears_reboot_due() {
        let mut b = frame_class_written();
        b.from(350, BOARD, &readback("FRAME_CLASS", 2.0));
        assert!(frame_class_due(&b));
        b.from(400, BOARD, &imu2_at(60_000));
        b.tick(4000);
        assert_eq!(b.w.stats.state, LinkState::Lost);
        b.beat(10_000);
        b.from(10_100, BOARD, &imu2_at(50));
        b.from(10_140, BOARD, &imu2_at(90));
        assert!(b.w.held_reboot.is_some());
        b.w.publish(Instant::now());
        let (held, due) = {
            let s = read(&b.w.shared);
            (s.link.reboot_unconfirmed, s.reboot_due.clone())
        };
        assert!(held);
        assert!(due.is_empty(), "{due:?}");
        // La versione dice che è la stessa: il riavvio si conta, e resta vuoto.
        b.from(10_200, BOARD, &version(1));
        assert_eq!((b.w.stats.reboots, b.w.stats.board_changes), (1, 0));
        assert!(b.w.reboot_due.is_empty());
    }

    #[test]
    fn another_board_clears_reboot_due() {
        let mut b = frame_class_written();
        b.from(350, BOARD, &readback("FRAME_CLASS", 2.0));
        assert!(frame_class_due(&b));
        b.from(400, BOARD, &version(2));
        assert_eq!(b.w.stats.board_changes, 1);
        assert!(b.w.reboot_due.is_empty());
    }

    fn last_logged(b: &Bench) -> Option<&(String, Result<WriteOutcome, WriteError>)> {
        b.w.write_log.back()
    }

    /// 2, 1, poi di nuovo 2, con un valore dell'elenco fuori da uno
    /// scaricamento arrivato mentre la terza scrittura è aperta: il nome è già
    /// incerto e nessun `Uncertain` segue la conferma, che può essere la copia
    /// della risposta al primo 2.
    #[test]
    fn a_confirmation_of_an_already_uncertain_name_is_not_reboot_due() {
        let mut b = frame_class_written();
        b.from(350, BOARD, &readback("FRAME_CLASS", 2.0));
        let (at, _) = b.at(400);
        b.w.write_param("FRAME_CLASS", 1.0, at);
        b.from(450, BOARD, &readback("FRAME_CLASS", 1.0));
        assert_eq!(b.write(500, "FRAME_CLASS"), None);
        // Le conferme di prima sono già contate: qui si guarda solo la terza.
        b.w.reboot_due.clear();
        b.from(550, BOARD, &param("FRAME_CLASS", 3.0));
        assert_eq!(
            last_logged(&b),
            Some(&("FRAME_CLASS".to_string(), Ok(WriteOutcome::Uncertain(3.0))))
        );
        b.from(600, BOARD, &readback("FRAME_CLASS", 2.0));
        assert_eq!(
            last_logged(&b),
            Some(&("FRAME_CLASS".to_string(), Ok(WriteOutcome::Confirmed(2.0))))
        );
        assert!(b.w.reboot_due.is_empty(), "{:?}", b.w.reboot_due);
    }

    /// La risposta alla rilettura chiesta per nome, con l'indice dell'elenco
    /// e il valore voluto, è della scheda: entra, anche se `ParamStore`, che
    /// la riceve come rilettura, mette poi in dubbio il valore (è anche una
    /// risposta di prima superata).
    #[test]
    fn a_reread_by_name_with_the_wanted_value_is_reboot_due() {
        let mut b = frame_class_written();
        b.from(350, BOARD, &readback("FRAME_CLASS", 2.0));
        let (at, _) = b.at(400);
        b.w.write_param("FRAME_CLASS", 1.0, at);
        b.from(450, BOARD, &readback("FRAME_CLASS", 1.0));
        assert_eq!(b.write(500, "FRAME_CLASS"), None);
        b.from(2500, BOARD, &board_heartbeat(MavType::MAV_TYPE_QUADROTOR));
        assert_eq!(
            last_logged(&b),
            Some(&("FRAME_CLASS".to_string(), Ok(WriteOutcome::Timeout)))
        );
        // Le conferme di prima sono già contate: qui si guarda solo la
        // rilettura.
        b.w.reboot_due.clear();
        b.from(2600, BOARD, &version(1));
        assert_eq!(b.w.rereads, ["FRAME_CLASS"]);
        b.from(2700, BOARD, &param("FRAME_CLASS", 2.0));
        let last: Vec<_> = b.w.write_log.iter().rev().take(2).collect();
        assert_eq!(
            last,
            [
                &("FRAME_CLASS".to_string(), Ok(WriteOutcome::Uncertain(2.0))),
                &(
                    "FRAME_CLASS".to_string(),
                    Ok(WriteOutcome::LateReadback(2.0))
                ),
            ]
        );
        assert!(frame_class_due(&b), "{:?}", b.w.reboot_due);
    }

    /// La scheda riparte con la scrittura aperta e l'heartbeat sempre vivo (a
    /// Lost le scritture si chiudono già), e il riavvio si tiene fino alla
    /// versione: la scrittura si chiude come a una ripresa, e la risposta che
    /// arriva dopo è una rilettura tardiva (non si sa se il valore è stato
    /// scritto prima del riavvio o dopo), che non entra.
    #[test]
    fn a_write_open_at_a_held_reboot_is_closed_and_not_reboot_due() {
        let mut b = streaming_bench(60_000);
        b.download(320, "FRAME_CLASS");
        assert_eq!(b.write(330, "FRAME_CLASS"), None);
        b.run_until(3350);
        b.from(3400, BOARD, &interval_ack());
        b.from(3500, BOARD, &attitude(2000));
        b.from(3550, BOARD, &attitude(2050));
        assert!(b.w.held_reboot.is_some());
        assert_eq!(b.w.params.pending().count(), 0);
        assert_eq!(
            last_logged(&b),
            Some(&("FRAME_CLASS".to_string(), Ok(WriteOutcome::Timeout)))
        );
        b.from(3600, BOARD, &readback("FRAME_CLASS", 2.0));
        assert_eq!(
            last_logged(&b),
            Some(&(
                "FRAME_CLASS".to_string(),
                Ok(WriteOutcome::LateReadback(2.0))
            ))
        );
        assert!(b.w.reboot_due.is_empty(), "{:?}", b.w.reboot_due);
        b.from(3700, BOARD, &version(1));
        assert_eq!((b.w.stats.reboots, b.w.stats.board_changes), (1, 0));
        assert!(b.w.reboot_due.is_empty());
    }

    /// Lo stesso con il riavvio riconosciuto subito: la scrittura aperta si
    /// chiude con l'elenco da riscaricare, e la risposta dopo non la conferma.
    #[test]
    fn a_write_open_at_a_reboot_is_closed_and_not_reboot_due() {
        let mut b = frame_class_written();
        b.from(400, BOARD, &imu2_at(60_000));
        b.from(500, BOARD, &imu2_at(50));
        b.from(540, BOARD, &imu2_at(90));
        assert_eq!(b.w.stats.reboots, 1);
        assert_eq!(b.w.params.pending().count(), 0);
        assert_eq!(
            last_logged(&b),
            Some(&("FRAME_CLASS".to_string(), Ok(WriteOutcome::Timeout)))
        );
        let logged = b.w.write_count;
        b.from(600, BOARD, &readback("FRAME_CLASS", 2.0));
        assert_eq!(b.w.write_count, logged);
        assert!(b.w.reboot_due.is_empty(), "{:?}", b.w.reboot_due);
    }
}
