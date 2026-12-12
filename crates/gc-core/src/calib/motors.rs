//! Prova motori e calibrazione degli ESC: la macchina del protocollo
//! (`MotorCal`, senza I/O, con istanti espliciti) e il controllo dei
//! parametri prima di ogni avvio (`MotorSetup`).
//!
//! I calcoli puri (mappa del Quad X, comando di STOP,
//! controllo dei parametri RC) stanno in `calc::motors`; qui si usano senza
//! rifarli. I fatti del firmware dietro questo modulo sono letti su ArduPilot
//! `master` (4.8.0-dev, la versione della scheda) il 01/12/2026 e riletti dalla
//! revisione del task 9 (`ArduCopter/motor_test.cpp`,
//! `ArduCopter/GCS_MAVLink_Copter.cpp` `handle_MAV_CMD_DO_MOTOR_TEST`,
//! `libraries/AP_Arming/AP_Arming.cpp`; vedi `Docs/Calibrazione_ESC.md`,
//! "Che cosa ferma una prova motori"):
//! - una prova in corso si ferma **solo** con un comando nuovo con timeout 0
//!   (lo STOP di `calc::motors::stop_command`) o allo scadere del suo timeout:
//!   un DISARM MAVLink risponde ACCEPTED e non la ferma, e la perdita del
//!   collegamento nemmeno, perché durante la prova il firmware spegne i
//!   failsafe del gas e della GCS. Per questo ogni prova parte con il timeout
//!   più breve che serve al passo (2 s rinnovati ogni mezzo secondo per i
//!   comandi singoli e per gli ESC), così la scheda si ferma da sola se
//!   G-Controller muore. La sequenza dei quattro motori della pagina è fatta
//!   di comandi singoli, uno per motore: la sequenza del firmware (un comando
//!   con più motori) non c'è, perché girerebbe da sola senza aspettare la
//!   risposta dell'operatore;
//! - un comando mandato durante una prova salta tutti i controlli e risponde
//!   ACCEPTED; senza una prova in corso è una richiesta di avvio, con i suoi
//!   rifiuti (FAILED, TEMPORARILY_REJECTED). Un ACK diverso da ACCEPTED dice
//!   quindi che non c'era una prova in corso; un ACCEPTED da solo non dice a
//!   quale comando risponde (COMMAND_ACK non lo porta), e non conferma
//!   niente;
//! - la prova arma la scheda da sola: l'heartbeat la dice armata finché la
//!   prova dura, e disarmata quando finisce (`motor_test_stop`).
//!
//! **Regole della macchina** (i controlli del collegamento, dell'identità,
//! del disarmo e delle eliche li fa il worker con `calib::start_gate` prima di
//! chiamare `MotorCal::request`):
//! - gli **avvii** (`Hold` da fermo, `EscMax`, `Ramp`) vogliono nessuna
//!   procedura in corso (`busy`), un `MotorSetup` valido e il gas nei limiti
//!   (`OutOfRange`);
//! - i **seguiti** (`KeepAlive`, `Release`, `EscDescend`, `Spinning`)
//!   vogliono la loro fase attiva (`NotActive`), senza il controllo
//!   dell'armato: è la prova stessa che arma la scheda. Nessun seguito alza
//!   le uscite;
//! - lo **STOP** non passa da nessun controllo, nemmeno l'identità della
//!   scheda. Da una fase attiva porta a `Stopping`, rimandato ogni
//!   `STOP_RETRY` finché il collegamento è vivo, fino a un heartbeat
//!   disarmato arrivato almeno `STOP_CONFIRM_AFTER` dopo il primo STOP o a
//!   un ACK diverso da ACCEPTED. Un heartbeat armato entro `REARM_WATCH`
//!   dalla conferma lo fa ripartire, se la scheda non ha già chiuso la prova
//!   da sola (`deadline` più `LOSS_MARGIN`). Con un disarmo visto dopo il
//!   primo STOP e quel tempo passato la prova è finita per forza: niente più
//!   STOP, e un heartbeat armato arrivato almeno `STOP_CONFIRM_AFTER` dopo
//!   l'ultimo dice la scheda armata da altri (`RearmedByOther`). A riposo
//!   parte solo se l'ultimo heartbeat dice armato;
//! - l'**armamento della prova** (`MotorView::armed_by_test`) va dall'ACK
//!   ACCEPTED dell'avvio, o dal primo heartbeat armato della sessione, alla
//!   fine della sessione, ed è vero in ogni `Stopping` (anche quello riaperto
//!   dopo la conferma o dovuto dopo un riavvio o un `Lost`): è il worker a
//!   dirlo, e il guscio mostra ogni altro armamento;
//! - ogni richiesta è un **segnale di vita**: senza segnale per `KEEPALIVE`
//!   con una fase attiva, STOP (`KeepAliveLapsed`); e nessun rinnovo, passo
//!   della rampa, della salita o della discesa degli ESC parte senza un
//!   heartbeat fresco e le eliche confermate: al loro posto lo STOP
//!   (`GateLost`);
//! - gli **ESC** (revisione del task 20, fatti del firmware riletti su
//!   master): la prova è una sola, un comando nuovo la riscrive e scrive solo
//!   l'uscita della sua lettera, e più comandi nello stesso giro di ricezione
//!   scrivono solo l'ultimo. Le uscite salgono quindi una lettera alla volta,
//!   ciascuna dopo aver visto in SERVO_OUTPUT_RAW quella prima al massimo
//!   (`ESC_RISE_WAIT`, poi STOP); il rinnovo riscrive D al massimo solo con
//!   le quattro uscite viste al massimo, al più per `ESC_MAX_HOLD` senza
//!   la discesa (poi STOP, `EscMaxTooLong`); la discesa è lo STOP, chiesta
//!   dalla pagina (`EscDescend`) a un tempo fisso dalla batteria collegata,
//!   che con `MOT_SAFE_DISARM` 0 porta le quattro uscite a `MOT_PWM_MIN`
//!   nello stesso giro, e finisce quando le quattro sono viste al minimo e
//!   la scheda conferma lo STOP (uno STOP della pagina durante la discesa si
//!   manda e la discesa resta). `MOT_SAFE_DISARM` letto e a 0 è una condizione
//!   dell'avvio;
//! - a collegamento perso (`on_link_lost`) niente più rinnovi, la fase è
//!   `Stopped(LinkLost)` e **non si sa se i motori girano**
//!   (`MotorView::spin_unknown`): lo STOP parte appena il collegamento torna,
//!   senza aspettare l'identità, e la procedura resta occupata finché la
//!   scheda non lo conferma e non è riconosciuta come la stessa (`tick`). Lo
//!   stesso dopo un riavvio della scheda (`on_board_restart`); a un'altra
//!   scheda, o a una di cui non si può dire che sia la stessa, partono
//!   `STOP_BURST` STOP al bersaglio dell'avvio (`on_board_changed`).

use std::time::{Duration, Instant, SystemTime};

use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage, MavResult, COMMAND_ACK_DATA};

use super::{command_long, CalError, Flow};
use crate::calc::motors::{
    percent_to_pwm, quad_map, rc_params_ok, stop_command, Letter, MapError, MotorTestCommand,
    RcCheck, SequenceSeconds, Throttle, MOTOR_TEST_PWM_MAX, THROTTLE_CAP_PCT,
};
use crate::checks::ParamLookup;
use crate::streams::{base_rate, default_interval_command, interval_command};

/// Il gas più basso che la pagina può chiedere, in % (scelta della
/// procedura, decisione 6 del piano): sotto, un motore può non partire e la
/// prova non dice niente.
pub const THROTTLE_MIN_PCT: f32 = 5.0;
/// Il gas più alto, in % (scelta della procedura, decisione 6): lo stesso
/// tetto di `calc::motors::THROTTLE_CAP_PCT`, che `MotorTestCommand::new` fa
/// rispettare.
pub const THROTTLE_MAX_PCT: f32 = THROTTLE_CAP_PCT;
/// Il timeout di ogni comando singolo, degli ESC e della rampa, in s (scelta
/// della procedura, decisione 6): rinnovato ogni `RENEW`, così fino a due
/// rinnovi persi di fila lasciano almeno 0,5 s di margine; al terzo la scheda
/// chiude la prova da sola. G-Controller che muore la ferma entro 2 s.
/// Il firmware lo applica come `MIN(T, 600)` (fatto del firmware,
/// `mavlink_motor_test_start`, ArduCopter/motor_test.cpp).
pub const HOLD_TIMEOUT_S: f32 = 2.0;
/// Ogni quanto si rinnovano il comando di `Hold` e quello degli ESC al
/// massimo (scelta della procedura, decisione 6): un quarto del timeout, così
/// un rinnovo perso, o un invio TCP fermo circa 1 s, lascia ancora almeno
/// 0,5 s di margine prima che la scheda chiuda la prova da sola. Il rinnovo
/// parte solo se una lettura di SERVO_OUTPUT_RAW arrivata dopo il comando
/// precedente mostra le uscite ancora al valore comandato: dopo un timeout
/// della scheda un rinnovo sarebbe un avvio nuovo.
pub const RENEW: Duration = Duration::from_millis(500);
/// Un rinnovo, o un passo della rampa, parte solo se l'ultimo COMMAND_ACK
/// ACCEPTED del comando di prova è arrivato meno di così fa (scelta della
/// procedura, decisione 6): le letture di SERVO_OUTPUT_RAW provano che la
/// prova girava quando sono state generate, non che la scheda abbia trattato
/// l'ultimo comando. Con 1,2 s la scheda ha trattato un comando a meno di
/// 1,2 s più il ritardo d'andata, quindi la chiusura a 2 s resta lontana
/// finché il tempo di andata e ritorno è sotto 0,8 s; un ACK o un rinnovo
/// perso è tollerato (età circa 1,0 s), due di fila danno lo STOP.
pub const ACK_FRESH: Duration = Duration::from_millis(1200);
/// Senza un segnale di vita della pagina per questo tempo, con una fase
/// attiva, i motori si fermano (scelta della procedura, decisione 6): la
/// pagina ne manda uno a ogni frame, e un'interfaccia bloccata non tiene
/// girare un motore.
pub const KEEPALIVE: Duration = Duration::from_secs(1);

#[cfg(feature = "test-hooks")]
thread_local! {
    /// Gancio dei test (`Command::TestKeepAlive`): il `KEEPALIVE` del worker di questo
    /// thread.
    static KEEPALIVE_HOOK: std::cell::Cell<Option<Duration>> = const { std::cell::Cell::new(None) };
}

/// Gancio dei test: il segnale di vita del worker che gira su questo thread vale `d`
/// invece di `KEEPALIVE`. Per le prove con l'interfaccia vera che non provano il segnale:
/// un loro giro di disegno può durare più di `KEEPALIVE` sotto carico, e lo STOP sarebbe
/// giusto. Ogni worker ha il suo thread, così le prove in parallelo non si toccano.
#[cfg(feature = "test-hooks")]
pub(crate) fn set_keepalive_hook(d: Duration) {
    KEEPALIVE_HOOK.with(|k| k.set(Some(d)));
}

/// Il tempo senza segnale di vita che ferma i motori: `KEEPALIVE`, o quello del gancio dei
/// test.
fn keepalive() -> Duration {
    #[cfg(feature = "test-hooks")]
    if let Some(d) = KEEPALIVE_HOOK.with(std::cell::Cell::get) {
        return d;
    }
    KEEPALIVE
}
/// Il passo della rampa del PWM di partenza (scelta della procedura,
/// decisione 8): 1 % di (MAX − MIN) ogni 0,5 s.
pub const RAMP_STEP: Duration = Duration::from_millis(500);
/// Ogni quanto si rimanda lo STOP senza conferma (scelta della procedura,
/// decisione 6).
pub const STOP_RETRY: Duration = Duration::from_millis(300);
/// Un heartbeat disarmato conferma lo STOP solo se arriva almeno così dopo
/// il primo STOP (scelta della procedura, revisione del task 18): a 1 Hz,
/// uno generato prima che la scheda trattasse lo STOP, o l'avvio, arriva
/// prima. Un ACK diverso da ACCEPTED conferma invece senza soglia: FAILED e
/// TEMPORARILY_REJECTED vengono solo dai controlli di un avvio, che una prova
/// in corso salta (`mavlink_motor_test_start`, master).
pub const STOP_CONFIRM_AFTER: Duration = Duration::from_millis(1200);
/// Per quanto, dopo la conferma di uno STOP, un heartbeat armato dice che la
/// prova gira ancora e lo STOP riparte (scelta della procedura, revisione
/// del task 18); dopo, è l'operatore che arma.
pub const REARM_WATCH: Duration = Duration::from_secs(5);
/// Quanti STOP partono di fila quando non ce ne saranno altri (Collega,
/// Scollega, collegamento fallito, chiusura, panico del worker, un'altra
/// scheda): su UDP uno solo può perdersi (scelta della procedura, revisione
/// del task 18).
pub const STOP_BURST: usize = 3;
/// Il margine sul tempo entro cui la scheda chiude la prova da sola dopo la
/// perdita del collegamento: la scheda conta da quando riceve, con la
/// latenza e un invio TCP che può restare bloccato fino a 1 s (scelta della
/// procedura, revisione del task 18).
pub const LOSS_MARGIN: Duration = Duration::from_secs(1);
/// La frequenza di SERVO_OUTPUT_RAW chiesta durante i motori (scelta della
/// procedura, decisione 6); dopo torna quella della base (`base_rate`).
pub const SERVO_HZ: f32 = 10.0;
/// Quanto un'uscita può stare sotto o sopra `MOT_PWM_MAX` per dirsi al
/// massimo, o sotto o sopra `MOT_PWM_MIN` per dirsi al minimo (tolleranza
/// della procedura): il valore logico di SERVO_OUTPUT_RAW è quello
/// comandato, ma il comando passa da un float.
pub const AT_MAX_TOLERANCE_US: u16 = 2;
/// Un SERVO_OUTPUT_RAW più vecchio di così non dice niente delle uscite di
/// adesso (scelta della procedura, `Docs/Calibrazione_ESC.md`, "Uscita
/// comandata").
pub const SERVO_FRESH: Duration = Duration::from_secs(1);
/// ESC: quanto si aspetta di vedere in SERVO_OUTPUT_RAW l'uscita di una
/// lettera al massimo prima di comandare la lettera dopo; oltre, STOP
/// (scelta della procedura, revisione del task 20). Più breve di
/// `HOLD_TIMEOUT_S`, così la prova non scade mentre si aspetta: ogni lettera
/// comandata rinnova il timeout unico della prova.
pub const ESC_RISE_WAIT: Duration = Duration::from_secs(1);
/// ESC: dopo lo STOP della discesa, quanto si aspetta di vedere le quattro
/// uscite a `MOT_PWM_MIN` in SERVO_OUTPUT_RAW (scelta della procedura,
/// revisione del task 20).
pub const ESC_MIN_WAIT: Duration = Duration::from_secs(2);
/// ESC: il tetto del massimo tenuto senza la discesa (scelta
/// della procedura, `Docs/Calibrazione_ESC.md`, passo 5, e lista del banco):
/// chi tarda a collegare la batteria degli ESC, o non lo conferma, non
/// lascia le uscite al massimo senza fine. Oltre, STOP
/// (`StopReason::EscMaxTooLong`).
pub const ESC_MAX_HOLD: Duration = Duration::from_secs(30);

/// L'id di SERVO_OUTPUT_RAW.
const SERVO_OUTPUT_RAW_ID: u32 = 36;
/// Le uscite che SERVO_OUTPUT_RAW porta in `Vehicle::servo`.
const RAW_OUTPUTS: usize = 8;

/// I limiti nei rifiuti `OutOfRange`.
const GAS_LIMITS: &str = "Gas fuori dai limiti della procedura (dal 5 al 20 %)";
const SECONDS_LIMITS: &str = "Timeout del comando tenuto fuori dai limiti del firmware";
const PWM_LIMITS: &str =
    "MOT_PWM_MIN e MOT_PWM_MAX non validi: servono interi con 1 ≤ MIN < MAX ≤ 2200 e un PWM da 800 a 2200 µs";

/// Le richieste della pagina dei motori (`CalRequest::Motor`).
#[derive(Debug, Clone, PartialEq)]
pub enum MotorRequest {
    /// Un motore, tenuto finché arriva `Release` (pulsante premuto).
    Hold {
        letter: Letter,
        throttle_pct: f32,
    },
    Release,
    /// ESC: le uscite di A, B, C e D a `MOT_PWM_MAX`, una lettera alla
    /// volta. Vuole `MOT_SAFE_DISARM` letto e a 0.
    EscMax,
    /// ESC: la discesa al minimo (la pagina la chiede a un tempo fisso dalla
    /// batteria degli ESC collegata), con le quattro uscite al
    /// massimo; la discesa al minimo parte subito.
    EscDescend,
    /// Rampa del PWM di partenza di un motore.
    Ramp {
        letter: Letter,
    },
    /// Il motore della rampa gira: si legge la sua uscita e ci si ferma.
    Spinning,
    /// Segnale di vita della pagina: non manda niente.
    KeepAlive,
    Stop,
}

/// I parametri che ogni avvio vuole letti e non in dubbio.
#[derive(Debug, Clone, PartialEq)]
pub struct MotorSetup {
    pub pwm_min: u16,
    pub pwm_max: u16,
    /// Le uscite di A, B, C e D (`QuadMap::start_outputs`).
    pub outputs: [u8; 4],
    /// I parametri RC passano il controllo del firmware (`RcCheck::Ok`): il
    /// gas si dà in percentuale. Altrimenti in PWM (decisione 7).
    pub percent_ok: bool,
    /// `MOT_SAFE_DISARM` come letto; `None` se non letto o in dubbio. Gli ESC
    /// lo vogliono a 0 (`MotorRequest::EscMax`).
    pub safe_disarm: Option<f32>,
}

impl MotorSetup {
    /// Dai parametri della scheda, in quest'ordine: la mappa del Quad X (un
    /// motore senza uscita o su più uscite dà `MotorStart`), `MOT_PWM_MIN` e
    /// `MOT_PWM_MAX` (interi, 1 ≤ MIN < MAX come vuole `check_mot_pwm_params`),
    /// i parametri RC. Un parametro non letto o in dubbio (`ParamLookup`
    /// dà `None`) è `MissingParam` con i nomi: mai un valore presunto.
    pub fn from_params(p: &dyn ParamLookup) -> Result<MotorSetup, CalError> {
        let map = quad_map(p).map_err(map_error)?;
        let outputs = map.start_outputs().map_err(CalError::MotorStart)?;
        let (pwm_min, pwm_max) = pwm_range(p)?;
        let percent_ok = match rc_params_ok(p) {
            RcCheck::Ok => true,
            RcCheck::Refused(_) => false,
            RcCheck::Unread { unread, .. } => {
                return Err(CalError::MissingParam(unread.join(", ")))
            }
        };
        Ok(MotorSetup {
            pwm_min,
            pwm_max,
            outputs,
            percent_ok,
            safe_disarm: p.value("MOT_SAFE_DISARM"),
        })
    }

    /// L'uscita della lettera, da 1.
    fn output(&self, letter: Letter) -> u8 {
        self.outputs[letter.index()]
    }
}

/// Un `MapError` nel rifiuto dell'avvio.
fn map_error(e: MapError) -> CalError {
    match e {
        MapError::NotQuadX { .. } => CalError::NotQuadX,
        MapError::Missing(name) => CalError::MissingParam(name.to_string()),
        MapError::UnreadOutputs(outputs) => {
            let names: Vec<String> = outputs
                .iter()
                .map(|n| format!("SERVO{n}_FUNCTION"))
                .collect();
            CalError::MissingParam(names.join(", "))
        }
    }
}

/// `MOT_PWM_MIN` e `MOT_PWM_MAX`, letti, interi e con 1 ≤ MIN < MAX
/// (`AP_MotorsMulticopter::check_mot_pwm_params`, master (4.8.0-dev)), e
/// MAX al più `MOTOR_TEST_PWM_MAX` (2200 µs, `motor_test_output`).
fn pwm_range(p: &dyn ParamLookup) -> Result<(u16, u16), CalError> {
    let min = p.value("MOT_PWM_MIN");
    let max = p.value("MOT_PWM_MAX");
    let (Some(min), Some(max)) = (min, max) else {
        let missing: Vec<&str> = [("MOT_PWM_MIN", min), ("MOT_PWM_MAX", max)]
            .into_iter()
            .filter(|(_, v)| v.is_none())
            .map(|(n, _)| n)
            .collect();
        return Err(CalError::MissingParam(missing.join(", ")));
    };
    // Oltre `MOTOR_TEST_PWM_MAX` la prova motori si ferma al primo comando:
    // meglio un rifiuto chiaro all'avvio.
    let whole = |v: f32| v.fract() == 0.0 && (1.0..=f32::from(MOTOR_TEST_PWM_MAX)).contains(&v);
    if !(whole(min) && whole(max) && min < max) {
        return Err(CalError::OutOfRange(PWM_LIMITS));
    }
    // Interi da 1 a 2200: la conversione è esatta.
    Ok((min as u16, max as u16))
}

/// Perché la prova è ferma.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StopReason {
    /// STOP della pagina (pulsante, tasto, uscita dalla pagina) o pulsante
    /// del motore singolo lasciato.
    User,
    /// Un comando tenuto (`Hold`, rampa, ESC al massimo) è stato chiuso dalla
    /// scheda da sola (l'heartbeat è passato da armato a disarmato), di
    /// solito al suo timeout, mentre un rinnovo poteva essere in volo: un
    /// rinnovo arrivato dopo sarebbe un avvio nuovo. Lo STOP parte ed è
    /// confermato come ogni STOP.
    BoardTimedOut,
    /// `Hold` o rampa: al rinnovo, o al passo, l'uscita di `letter` non era
    /// al valore comandato in un SERVO_OUTPUT_RAW arrivato dopo il comando
    /// precedente. Il comando non parte, parte lo STOP.
    OutputNotSeen { letter: Letter },
    /// Fase tenuta (`Hold`, rampa, ESC al massimo): al rinnovo, o al passo,
    /// l'ultimo COMMAND_ACK ACCEPTED del comando di prova mancava, o era
    /// vecchio di `ACK_FRESH` o più. Il comando non parte, parte lo STOP.
    AckNotSeen,
    /// La pagina non ha dato segni di vita per `KEEPALIVE`.
    KeepAliveLapsed,
    /// Il collegamento è perso, o l'identità della scheda è tornata da
    /// dimostrare durante la prova.
    LinkLost,
    /// Collega, Scollega o un collegamento fallito durante la prova: lo STOP
    /// è partito prima di chiudere, senza conferma.
    LinkReset,
    /// La rampa è arrivata al 20 % senza «Gira».
    RampTop,
    /// «Gira»: l'uscita della lettera valeva `pwm` in SERVO_OUTPUT_RAW.
    StartPwmRead { letter: Letter, pwm: u16 },
    /// La scheda ha rifiutato l'avvio (ACK diverso da ACCEPTED).
    Refused(MavResult),
    /// La scheda si è riavviata durante la prova.
    BoardRestarted,
    /// Risponde un'altra scheda: tre STOP al bersaglio di prima, senza una
    /// conferma possibile; la prova di prima finisce comunque al suo timeout
    /// (vedi `MotorCal::on_board_changed`).
    BoardChanged,
    /// Durante la prova l'heartbeat non è più fresco o la conferma delle
    /// eliche tolte è stata ritirata.
    GateLost,
    /// ESC: l'uscita di `letter`, o di una lettera prima, non è stata vista
    /// a `MOT_PWM_MAX` entro `ESC_RISE_WAIT` dal comando di `letter`.
    EscNotRaised { letter: Letter },
    /// ESC: con gli ESC tenuti al massimo un'uscita non era al massimo, e
    /// parte lo STOP. Tre casi: al rinnovo, in un SERVO_OUTPUT_RAW fresco
    /// arrivato dopo il rinnovo precedente (il rinnovo non parte); fra due
    /// rinnovi, in una lettura qualunque del lotto smaltito prima della
    /// `tick`, anche se non è l'ultima (`off_max_seen`); alla discesa, che
    /// allora non avviano la discesa.
    EscNotAtMax,
    /// ESC: la discesa è finita. Lo STOP è confermato e le quattro uscite
    /// sono state viste a `MOT_PWM_MIN` in un SERVO_OUTPUT_RAW arrivato dopo
    /// il primo STOP.
    EscAtMin,
    /// ESC: lo STOP della discesa è confermato, ma le quattro uscite non
    /// sono state viste a `MOT_PWM_MIN` entro `ESC_MIN_WAIT`.
    EscMinNotSeen,
    /// ESC: le quattro uscite sono rimaste al massimo `ESC_MAX_HOLD` senza i
    /// discesa: STOP. La batteria degli ESC va staccata e la
    /// calibrazione rifatta.
    EscMaxTooLong,
    /// In `Stopping` la scheda si è vista disarmata e poi di nuovo armata,
    /// oltre il tempo entro cui chiude comunque la prova da sola (`deadline`
    /// più `LOSS_MARGIN`): l'armamento è di qualcun altro (il radiocomando, un
    /// altro GCS). La sessione si chiude senza altri STOP.
    RearmedByOther,
}

/// La fase della prova.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum MotorPhase {
    #[default]
    Idle,
    Hold {
        letter: Letter,
    },
    /// ESC: le uscite salgono a `MOT_PWM_MAX` una lettera alla volta.
    /// `letter` è l'ultima comandata; `at_max` dice che tutte e quattro sono
    /// state viste al massimo, ciascuna in un SERVO_OUTPUT_RAW arrivato dopo
    /// il suo comando.
    EscMax {
        letter: Letter,
        at_max: bool,
    },
    /// ESC: lo STOP della discesa è partito; si aspettano le quattro uscite
    /// a `MOT_PWM_MIN` in SERVO_OUTPUT_RAW, poi `Stopping`.
    EscMin,
    Ramp {
        letter: Letter,
        pwm: u16,
    },
    /// STOP mandato `sends` volte dal primo, a `since`: si aspetta la
    /// conferma della scheda.
    Stopping {
        sends: u32,
        since: Instant,
    },
    Stopped(StopReason),
}

impl MotorPhase {
    /// Una fase in cui G-Controller comanda i motori (STOP compreso).
    fn active(&self) -> bool {
        !matches!(self, MotorPhase::Idle | MotorPhase::Stopped(_))
    }
}

/// La vista dei motori, pubblicata in `CalState::motors`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MotorView {
    pub phase: MotorPhase,
    /// Il PWM di partenza letto con «Gira», per lettera (da A).
    pub start_pwm: [Option<u16>; 4],
    /// L'ultimo STOP è stato confermato da un heartbeat disarmato arrivato
    /// almeno `STOP_CONFIRM_AFTER` dopo il primo STOP.
    pub disarmed_after_stop: bool,
    /// L'ora di sistema dell'ultimo avvio.
    pub started_at: Option<SystemTime>,
    /// Alla perdita del collegamento (o alla sua chiusura, o a un'altra
    /// scheda), entro quanti secondi, circa, la scheda chiude la prova da
    /// sola: il timeout dell'ultimo comando, contato dall'invio o dall'ultimo ACK ACCEPTED se è dopo, più
    /// `LOSS_MARGIN`. La pagina lo dice «circa».
    pub remaining_after_loss: Option<f32>,
    /// Il collegamento è caduto (o la scheda si è riavviata) con una prova
    /// che poteva essere in corso: non si sa se i motori girano finché la
    /// scheda tornata non conferma uno STOP (heartbeat disarmato o ACK
    /// diverso da ACCEPTED) ed è riconosciuta come la stessa.
    pub spin_unknown: bool,
    /// L'armamento della scheda è della prova: dall'ACK ACCEPTED del comando
    /// di avvio (o di un rinnovo), o dal primo heartbeat armato della
    /// sessione, fino alla fine della sessione (STOP confermato, rifiuto,
    /// collegamento perso o chiuso, riarmo da altri); e in
    /// ogni `Stopping`, anche quello riaperto dopo una conferma o dovuto dopo
    /// un riavvio o un `Lost`, che finisce sempre in un tempo limitato. Fuori
    /// da qui, con la scheda armata, l'armamento è vero: il guscio lo mostra e
    /// la pagina non lo dice della prova.
    pub armed_by_test: bool,
    /// ESC: da quando le quattro uscite sono state viste al massimo (la `tick`
    /// che ha visto D al massimo, `MotorPhase::EscMax { at_max: true }`), per
    /// tutta la sessione; `None` prima e in ogni altra sessione. La pagina ne
    /// mostra il tempo al massimo.
    pub esc_max_since: Option<Instant>,
    /// Gancio dei test: quante volte la prova è entrata in `Stopping`, solo in
    /// crescita. Le prove con i fili veri vedono così un ritorno in `Stopping`
    /// senza doverlo campionare a un giro, che sotto carico può durare più
    /// dell'intero `Stopping`.
    #[cfg(feature = "test-hooks")]
    pub stopping_entries: u32,
}

impl MotorView {
    /// La prova occupa le calibrazioni: una fase attiva, o motori che
    /// possono girare dopo un collegamento caduto.
    pub fn busy(&self) -> Option<Flow> {
        (self.phase.active() || self.spin_unknown).then_some(Flow::Motors)
    }
}

/// La macchina del protocollo, senza I/O.
#[derive(Debug, Clone, Default)]
pub struct MotorCal {
    view: MotorView,
    /// I parametri dell'avvio della sessione.
    setup: Option<MotorSetup>,
    /// Il comando da rinnovare ogni `RENEW`: quello di `Hold`, o D al
    /// massimo dopo la salita degli ESC; la rampa ha i suoi passi.
    held: Vec<MotorTestCommand>,
    /// `Hold`: l'uscita della lettera che il comando tenuto scrive, in µs.
    hold_pwm: Option<u16>,
    /// ESC, salita: quando è partito il comando dell'ultima lettera; `None`
    /// fuori dalla salita.
    esc_sent: Option<Instant>,
    /// ESC, discesa: gli STOP mandati e il primo; `None` fuori dalla
    /// discesa.
    descent: Option<(u32, Instant)>,
    last_renew: Option<Instant>,
    /// L'arrivo dell'ultimo COMMAND_ACK ACCEPTED di una fase tenuta (il
    /// primo, dopo l'avvio, è quello del comando di avvio).
    accepted_at: Option<Instant>,
    last_signal: Option<Instant>,
    /// L'ultimo heartbeat diceva armato.
    armed: bool,
    /// La scheda si è detta armata dopo l'avvio della sessione.
    seen_armed: bool,
    /// L'ultimo SERVO_OUTPUT_RAW, con il suo arrivo.
    servo: Option<([u16; RAW_OUTPUTS], Instant)>,
    /// ESC tenuti al massimo: un SERVO_OUTPUT_RAW arrivato dopo che le
    /// quattro uscite sono state viste al massimo ne ha mostrata una fuori.
    /// Lo fissa `on_servo` per ogni lettura, così lo STOP non dipende da
    /// quale lettura del lotto è l'ultima alla `tick`.
    off_max_seen: bool,
    /// SERVO_OUTPUT_RAW è stato chiesto a `SERVO_HZ`.
    rate_raised: bool,
    /// Alla prossima `tick` la frequenza di SERVO_OUTPUT_RAW torna quella
    /// della base.
    restore_due: bool,
    /// Il motivo dello STOP in attesa di conferma.
    pending: Option<StopReason>,
    last_stop: Option<Instant>,
    /// Quando la scheda chiude la prova da sola: il timeout dell'ultimo
    /// comando.
    deadline: Option<Instant>,
    /// Il passo della rampa (gas in %) e il suo istante.
    ramp: Option<(u8, Instant)>,
    /// Dopo un collegamento caduto o un riavvio, con una prova che poteva
    /// essere in corso: lo STOP da mandare appena il collegamento torna,
    /// senza aspettare l'identità della scheda.
    stop_owed: bool,
    /// Il bersaglio dell'avvio della sessione: gli STOP vanno a lui.
    target: Option<(u8, u8)>,
    /// Il timeout dell'ultimo comando, da quando la scheda lo riceve:
    /// `HOLD_TIMEOUT_S`.
    span: Duration,
    /// Quando la scheda ha confermato l'ultimo STOP (heartbeat disarmato o
    /// ACK diverso da ACCEPTED in `Stopping`).
    confirmed_at: Option<Instant>,
    /// All'ultima `tick` l'identità della scheda era dimostrata, con il
    /// collegamento vivo.
    proven: bool,
    /// L'ACK del comando di avvio non è ancora arrivato: il primo ACK di
    /// DO_MOTOR_TEST della sessione è il suo (un collegamento ordinato, e la
    /// scheda risponde nel giro in cui tratta il comando).
    start_ack_due: bool,
    /// In `Stopping`, dopo il primo STOP, la scheda si è vista disarmata.
    disarm_seen: bool,
}

impl MotorCal {
    pub fn view(&self) -> MotorView {
        self.view.clone()
    }

    pub fn busy(&self) -> Option<Flow> {
        self.view.busy()
    }

    /// Una richiesta della pagina. `setup` è il controllo dei parametri di
    /// adesso: lo guardano solo gli avvii, così uno STOP o un seguito non
    /// dipendono mai dai parametri. Ogni richiesta è un segnale di vita.
    pub fn request(
        &mut self,
        r: &MotorRequest,
        setup: &Result<MotorSetup, CalError>,
        target: (u8, u8),
        now: Instant,
        wall: SystemTime,
    ) -> Result<Vec<MavMessage>, CalError> {
        self.last_signal = Some(now);
        match r {
            MotorRequest::Stop => Ok(self.user_stop(target, now)),
            MotorRequest::KeepAlive => {
                self.need(MotorPhase::active)?;
                Ok(Vec::new())
            }
            MotorRequest::Release => {
                self.need(|p| matches!(p, MotorPhase::Hold { .. }))?;
                Ok(self.begin_stop(StopReason::User, target, now))
            }
            MotorRequest::EscDescend => {
                // Solo dopo la `tick` che ha visto le quattro al massimo e
                // fissato il rinnovo di D. Senza le quattro al massimo adesso,
                // o dopo una lettura con un'uscita fuori dal massimo
                // (`off_max_seen`), la discesa non calibra niente: lo STOP
                // subito, mai un rifiuto che lascerebbe le uscite in alto.
                self.need(|p| matches!(p, MotorPhase::EscMax { at_max: true, .. }))?;
                if self.off_max_seen || !self.outputs_at_max(now) {
                    return Ok(self.begin_stop(StopReason::EscNotAtMax, target, now));
                }
                Ok(self.esc_min(target, now))
            }
            MotorRequest::Spinning => {
                let MotorPhase::Ramp { letter, .. } = self.view.phase else {
                    return Err(CalError::NotActive);
                };
                // Senza un'uscita fresca non c'è un dato da tenere: ci si
                // ferma lo stesso, perché il motore gira.
                let reason = match self.output_now(letter, now) {
                    Some(pwm) => {
                        self.view.start_pwm[letter.index()] = Some(pwm);
                        StopReason::StartPwmRead { letter, pwm }
                    }
                    None => StopReason::User,
                };
                Ok(self.begin_stop(reason, target, now))
            }
            &MotorRequest::Hold {
                letter,
                throttle_pct,
            } => {
                let setup = self.start_check(setup)?;
                let throttle = throttle(&setup, throttle_pct)?;
                // L'uscita che la prova scrive (`motor_test_output`): fuori
                // da 800-2200 µs il firmware ferma la prova.
                let level = match throttle {
                    Throttle::Pwm(pwm) => Some(pwm),
                    Throttle::Percent(pct) => percent_to_pwm(pct, setup.pwm_min, setup.pwm_max),
                }
                .ok_or(CalError::OutOfRange(PWM_LIMITS))?;
                let cmd = MotorTestCommand::new(letter, throttle, hold_seconds()?, 1)
                    .map_err(|_| CalError::OutOfRange(GAS_LIMITS))?;
                let phase = MotorPhase::Hold { letter };
                let deadline = hold_deadline(now);
                let out =
                    self.begin_session((phase, vec![cmd], deadline), setup, target, now, wall);
                self.hold_pwm = Some(level);
                Ok(out)
            }
            MotorRequest::EscMax => {
                let setup = self.start_check(setup)?;
                match setup.safe_disarm {
                    Some(0.0) => {}
                    Some(_) => return Err(CalError::EscSafeDisarm),
                    None => return Err(CalError::MissingParam("MOT_SAFE_DISARM".to_string())),
                }
                let cmd = esc_command(Letter::A, setup.pwm_max)?;
                let phase = MotorPhase::EscMax {
                    letter: Letter::A,
                    at_max: false,
                };
                let deadline = hold_deadline(now);
                let out =
                    self.begin_session((phase, vec![cmd], deadline), setup, target, now, wall);
                self.esc_sent = Some(now);
                Ok(out)
            }
            &MotorRequest::Ramp { letter } => {
                let setup = self.start_check(setup)?;
                let pwm = ramp_pwm(&setup, 0).ok_or(CalError::OutOfRange(PWM_LIMITS))?;
                let cmd = MotorTestCommand::new(letter, Throttle::Pwm(pwm), hold_seconds()?, 1)
                    .map_err(|_| CalError::OutOfRange(PWM_LIMITS))?;
                let phase = MotorPhase::Ramp { letter, pwm };
                let deadline = hold_deadline(now);
                let out =
                    self.begin_session((phase, vec![cmd], deadline), setup, target, now, wall);
                self.ramp = Some((0, now));
                Ok(out)
            }
        }
    }

    /// Il controllo dei seguiti: la fase giusta, altrimenti `NotActive`.
    fn need(&self, ok: impl Fn(&MotorPhase) -> bool) -> Result<(), CalError> {
        if ok(&self.view.phase) {
            Ok(())
        } else {
            Err(CalError::NotActive)
        }
    }

    /// Il controllo comune degli avvii: nessuna procedura in corso e
    /// parametri validi.
    fn start_check(&self, setup: &Result<MotorSetup, CalError>) -> Result<MotorSetup, CalError> {
        if let Some(flow) = self.busy() {
            return Err(CalError::Busy(flow));
        }
        setup.clone()
    }

    /// Una sessione nuova con la fase `phase` e i comandi `commands`, che la
    /// scheda chiude da sola a `deadline`: niente della precedente, tranne i
    /// PWM di partenza già letti. Al primo comando SERVO_OUTPUT_RAW passa a
    /// `SERVO_HZ`.
    fn begin_session(
        &mut self,
        (phase, commands, deadline): (MotorPhase, Vec<MotorTestCommand>, Instant),
        setup: MotorSetup,
        target: (u8, u8),
        now: Instant,
        wall: SystemTime,
    ) -> Vec<MavMessage> {
        self.view = MotorView {
            phase,
            start_pwm: self.view.start_pwm,
            started_at: Some(wall),
            ..MotorView::default()
        };
        self.setup = Some(setup);
        self.seen_armed = false;
        self.pending = None;
        self.last_stop = None;
        self.confirmed_at = None;
        self.target = Some(target);
        self.esc_sent = None;
        self.descent = None;
        self.hold_pwm = None;
        // Di difesa: il segno vale solo con gli ESC tenuti al massimo, e
        // ogni uscita da lì passa da `clear_steps`, che lo azzera.
        self.off_max_seen = false;
        self.span = deadline.saturating_duration_since(now);
        self.deadline = Some(deadline);
        self.last_renew = Some(now);
        self.accepted_at = None;
        self.start_ack_due = true;
        self.disarm_seen = false;
        let mut out = Vec::new();
        if !self.rate_raised {
            out.push(interval_command(target, SERVO_OUTPUT_RAW_ID, SERVO_HZ));
            self.rate_raised = true;
        }
        out.extend(commands.iter().map(|c| motor_command(target, c)));
        // La rampa e la salita degli ESC hanno i loro passi.
        self.held = match phase {
            MotorPhase::Hold { .. } => commands,
            _ => Vec::new(),
        };
        out
    }

    /// Lo STOP della pagina: da una fase attiva porta a `Stopping`; in
    /// `Stopping` e nella discesa degli ESC (che è già lo STOP) si rimanda
    /// subito; a riposo parte solo con la scheda armata
    /// all'ultimo heartbeat. Dopo un collegamento caduto, con i motori che
    /// possono girare, parte senza cambiare fase: i rinnovi dello STOP li fa
    /// `tick` quando la scheda torna.
    fn user_stop(&mut self, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        match self.view.phase {
            MotorPhase::Stopping { .. } => self.send_stop(target, now),
            // La discesa è già lo STOP: si rimanda subito e la discesa resta,
            // con il suo esito (`EscAtMin` o `EscMinNotSeen`).
            MotorPhase::EscMin => self.descent_stop(target, now),
            p if p.active() => self.begin_stop(StopReason::User, target, now),
            _ if self.view.spin_unknown => vec![stop_message(self.stop_target(target))],
            _ if self.armed => self.begin_stop(StopReason::User, target, now),
            _ => Vec::new(),
        }
    }

    /// Il bersaglio degli STOP: quello dell'avvio della sessione, se c'è.
    fn stop_target(&self, target: (u8, u8)) -> (u8, u8) {
        self.target.unwrap_or(target)
    }

    /// Passa a `Stopping` con il motivo `reason` e manda lo STOP.
    fn begin_stop(
        &mut self,
        reason: StopReason,
        target: (u8, u8),
        now: Instant,
    ) -> Vec<MavMessage> {
        self.enter_stopping(reason, now);
        self.send_stop(target, now)
    }

    /// `Stopping` con il motivo `reason`, senza STOP ancora partiti: il
    /// primo lo manda chi chiama, o la prossima `tick`. In ogni `Stopping`
    /// l'armamento è della prova: la prova può girare ancora (una conferma
    /// falsa, uno STOP dovuto dopo un riavvio o un `Lost`), o l'armato è il
    /// giro dato da un nostro STOP a una scheda senza prova. Un armamento vero
    /// resta nascosto solo fino alla fine di `Stopping`, che arriva sempre in
    /// un tempo limitato.
    fn enter_stopping(&mut self, reason: StopReason, now: Instant) {
        self.view.phase = MotorPhase::Stopping {
            sends: 0,
            since: now,
        };
        self.count_stopping();
        self.view.armed_by_test = true;
        self.view.disarmed_after_stop = false;
        self.pending = Some(reason);
        self.last_stop = None;
        self.confirmed_at = None;
        self.disarm_seen = false;
        self.clear_steps();
    }

    /// La scheda ha chiuso comunque la prova da sola: `deadline` più
    /// `LOSS_MARGIN` sono passati. `deadline` conta dall'ultimo comando
    /// mandato (avvio, rinnovo, passo: ognuno la rimette), e un ACK ACCEPTED
    /// la può solo spostare più avanti. Senza una fine prevista: nessuna prova
    /// della pagina da chiudere, tranne dopo un riavvio con i motori in
    /// dubbio (`spin_unknown`), in cui la fine prevista è persa e non si sa
    /// che cosa fanno le uscite: lì gli STOP continuano fino alla conferma.
    fn closed_by_board(&self, now: Instant) -> bool {
        match self.deadline {
            Some(d) => now >= d + LOSS_MARGIN,
            None => !self.view.spin_unknown,
        }
    }

    /// In `Stopping`, la prova è finita per forza: dopo il primo STOP la
    /// scheda si è vista disarmata, e il tempo entro cui la chiude comunque
    /// da sola è passato (`deadline` più `LOSS_MARGIN`: il firmware chiude la
    /// prova al suo timeout, `motor_test_output`). Prima di quel tempo un
    /// disarmo visto può essere di un heartbeat generato prima dell'avvio, e
    /// gli STOP continuano. Da qui niente più STOP: a una scheda senza prova
    /// uno STOP è un avvio di durata zero, che la arma per un giro
    /// (`mavlink_motor_test_start`, che arma solo `if (!motors->armed())`) e
    /// la disarma al giro dopo (`motor_test_stop`, `motors->armed(false)`):
    /// un heartbeat può dirla armata per colpa nostra, e una scheda armata dal
    /// pilota a terra verrebbe disarmata.
    fn over_for_sure(&self, now: Instant) -> bool {
        self.disarm_seen
            && self.closed_by_board(now)
            && matches!(self.view.phase, MotorPhase::Stopping { .. })
    }

    /// Un heartbeat armato in `Stopping` a prova finita per forza
    /// (`over_for_sure`), arrivato almeno `STOP_CONFIRM_AFTER` dopo l'ultimo
    /// STOP (quindi non l'armamento di un giro dato dal nostro STOP): la
    /// scheda è armata da qualcun altro (il radiocomando, un altro GCS), e la
    /// sessione finisce `RearmedByOther`. Disarmato, lo conferma
    /// `on_heartbeat` come ogni STOP.
    fn rearmed_by_other(&mut self, now: Instant) {
        let quiet = self
            .last_stop
            .is_none_or(|t| now.saturating_duration_since(t) >= STOP_CONFIRM_AFTER);
        if self.armed && quiet && self.over_for_sure(now) {
            self.finish(StopReason::RearmedByOther);
        }
    }

    /// Un ingresso in `Stopping`, contato per le prove (`MotorView::stopping_entries`);
    /// senza `test-hooks` non fa niente.
    fn count_stopping(&mut self) {
        #[cfg(feature = "test-hooks")]
        {
            self.view.stopping_entries = self.view.stopping_entries.saturating_add(1);
        }
    }

    /// Niente più rinnovi, passi della rampa, della salita o della discesa
    /// degli ESC.
    fn clear_steps(&mut self) {
        self.held.clear();
        self.hold_pwm = None;
        self.ramp = None;
        self.esc_sent = None;
        self.descent = None;
        self.accepted_at = None;
        self.off_max_seen = false;
    }

    /// Uno STOP in `Stopping`, contato: il primo fissa `since`, da cui si
    /// misura `STOP_CONFIRM_AFTER`.
    fn send_stop(&mut self, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        let MotorPhase::Stopping { sends, since } = self.view.phase else {
            return Vec::new();
        };
        self.view.phase = MotorPhase::Stopping {
            sends: sends + 1,
            since: if sends == 0 { now } else { since },
        };
        self.last_stop = Some(now);
        vec![stop_message(self.stop_target(target))]
    }

    /// La discesa degli ESC al minimo: lo STOP. Al giro dopo la scheda
    /// chiude la prova e, disarmata con `MOT_SAFE_DISARM` 0, porta le quattro
    /// uscite a `MOT_PWM_MIN` nello stesso giro (fatto del firmware,
    /// `motor_test_stop` e `AP_MotorsMulticopter::output_to_pwm`). Quattro
    /// comandi a MIN no: una raffica abbassa solo l'ultima lettera.
    fn esc_min(&mut self, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        self.view.phase = MotorPhase::EscMin;
        self.clear_steps();
        self.descent = Some((1, now));
        self.last_stop = Some(now);
        vec![stop_message(self.stop_target(target))]
    }

    /// Uno STOP della discesa, contato in `descent`.
    fn descent_stop(&mut self, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        let Some((sends, since)) = self.descent else {
            return Vec::new();
        };
        self.descent = Some((sends + 1, since));
        self.last_stop = Some(now);
        vec![stop_message(self.stop_target(target))]
    }

    /// Le uscite di `letters` sono a `level` ± `AT_MAX_TOLERANCE_US` in un
    /// SERVO_OUTPUT_RAW fresco arrivato dopo `after` (se dato).
    fn outputs_at(
        &self,
        letters: &[Letter],
        level: u16,
        after: Option<Instant>,
        now: Instant,
    ) -> bool {
        let late = match (self.servo, after) {
            (Some((_, at)), Some(after)) => at > after,
            (Some(_), None) => true,
            (None, _) => false,
        };
        late && letters.iter().all(|&l| {
            self.output_now(l, now)
                .is_some_and(|v| v.abs_diff(level) <= AT_MAX_TOLERANCE_US)
        })
    }

    /// Le uscite di A, B, C e D sono a `MOT_PWM_MAX` ± `AT_MAX_TOLERANCE_US`
    /// in un SERVO_OUTPUT_RAW fresco.
    fn outputs_at_max(&self, now: Instant) -> bool {
        self.setup
            .as_ref()
            .is_some_and(|s| self.outputs_at(&Letter::ALL, s.pwm_max, None, now))
    }

    /// L'uscita della lettera nell'ultimo SERVO_OUTPUT_RAW, se è fresco e
    /// la porta.
    fn output_now(&self, letter: Letter, now: Instant) -> Option<u16> {
        let setup = self.setup.as_ref()?;
        let (raw, at) = self.servo?;
        if now.saturating_duration_since(at) > SERVO_FRESH {
            return None;
        }
        raw.get(usize::from(setup.output(letter)).checked_sub(1)?)
            .copied()
    }

    /// Un SERVO_OUTPUT_RAW della scheda (`port` 0): le uscite 1-8. I passi
    /// degli ESC li decide
    /// `tick` sull'ultima lettura, tranne un'uscita fuori dal massimo con gli
    /// ESC tenuti, che conta in ogni lettura (`off_max_seen`).
    pub fn on_servo(&mut self, raw: [u16; RAW_OUTPUTS], now: Instant) {
        self.servo = Some((raw, now));
        let Some(setup) = &self.setup else {
            return;
        };
        if matches!(self.view.phase, MotorPhase::EscMax { at_max: true, .. }) {
            let at_max = |l: Letter| {
                usize::from(setup.output(l))
                    .checked_sub(1)
                    .and_then(|i| raw.get(i))
                    .is_some_and(|v| v.abs_diff(setup.pwm_max) <= AT_MAX_TOLERANCE_US)
            };
            if !Letter::ALL.iter().all(|&l| at_max(l)) {
                self.off_max_seen = true;
            }
        }
    }

    /// Un COMMAND_ACK di `MAV_CMD_DO_MOTOR_TEST`. ACCEPTED non conferma
    /// niente (può essere di un rinnovo), ma dice che la scheda ha ricevuto
    /// un comando adesso: la fine prevista non viene prima di `now` più il
    /// timeout dell'ultimo comando. Un altro esito dice che non c'è una
    /// prova in corso: in `Stopping` è la conferma dello STOP, in una fase
    /// attiva il rifiuto dell'avvio.
    pub fn on_ack(&mut self, a: &COMMAND_ACK_DATA, now: Instant) {
        if a.command != MavCmd::MAV_CMD_DO_MOTOR_TEST {
            return;
        }
        let accepted = matches!(
            a.result,
            MavResult::MAV_RESULT_ACCEPTED | MavResult::MAV_RESULT_IN_PROGRESS
        );
        // L'avvio accettato: da qui l'armamento è della prova, anche se nel
        // frattempo è partito lo STOP (la prova arma comunque la scheda).
        let start_ack = std::mem::take(&mut self.start_ack_due);
        if accepted && start_ack && self.view.phase.active() {
            self.view.armed_by_test = true;
        }
        if accepted {
            let running = !matches!(
                self.view.phase,
                MotorPhase::Stopping { .. } | MotorPhase::EscMin
            );
            if matches!(
                self.view.phase,
                MotorPhase::Hold { .. } | MotorPhase::Ramp { .. } | MotorPhase::EscMax { .. }
            ) {
                self.accepted_at = Some(now);
            }
            if running && self.view.phase.active() {
                self.deadline = self.deadline.map(|d| d.max(now + self.span));
                // Un rinnovo accettato: la prova gira (l'ACK dell'avvio può
                // essersi perso).
                self.view.armed_by_test = true;
            }
            return;
        }
        match self.view.phase {
            MotorPhase::Stopping { .. } => {
                let reason = self.pending.unwrap_or(StopReason::User);
                self.confirm(reason, now);
            }
            // La discesa finisce solo con le uscite viste al minimo.
            MotorPhase::EscMin => {}
            p if p.active() => self.finish(StopReason::Refused(a.result)),
            _ => {}
        }
    }

    /// Un heartbeat della scheda:
    /// - in `Stopping`, disarmata almeno `STOP_CONFIRM_AFTER` dopo il primo
    ///   STOP: la conferma (uno arrivato prima può essere stato generato
    ///   prima che la scheda trattasse lo STOP, o l'avvio); disarmata prima,
    ///   un disarmo visto; armata dopo un disarmo visto, con la prova chiusa
    ///   dalla scheda per forza, la fine `RearmedByOther` (`rearmed_by_other`);
    /// - dopo uno STOP confermato, armata entro `REARM_WATCH` e prima che la
    ///   scheda chiuda la prova da sola: la prova gira ancora, e si torna a
    ///   `Stopping` (lo STOP parte alla prossima `tick`), con l'armamento
    ///   della prova. Una prova mai partita non ha una conferma, e l'armato dopo è dell'operatore;
    /// - in una fase attiva, armata: l'armamento è della prova (la sessione è
    ///   partita con la scheda disarmata), anche con l'ACK dell'avvio perso;
    /// - in una fase tenuta (`Hold`, rampa, ESC al massimo), da armata a
    ///   disarmata: la scheda ha chiuso la prova da sola mentre un rinnovo
    ///   poteva essere in volo, e quel rinnovo sarebbe un avvio nuovo. Lo
    ///   STOP parte alla prossima `tick` ed è confermato come ogni STOP
    ///   (`BoardTimedOut`). Non nella discesa degli ESC, che lo STOP chiude
    ///   apposta e che finisce solo con le uscite viste al minimo.
    pub fn on_heartbeat(&mut self, armed: bool, now: Instant) {
        self.armed = armed;
        match self.view.phase {
            MotorPhase::Stopping { sends, since } => {
                let late = now.saturating_duration_since(since) >= STOP_CONFIRM_AFTER;
                if !armed && sends > 0 && late {
                    let reason = self.pending.unwrap_or(StopReason::User);
                    self.confirm(reason, now);
                    self.view.disarmed_after_stop = true;
                } else if !armed && sends > 0 {
                    self.disarm_seen = true;
                } else if armed {
                    self.rearmed_by_other(now);
                }
            }
            MotorPhase::Stopped(reason)
                if armed
                    && self
                        .confirmed_at
                        .is_some_and(|t| now.saturating_duration_since(t) <= REARM_WATCH)
                    && !self.closed_by_board(now) =>
            {
                // La conferma di prima può essere falsa: il disarmo che
                // conta è uno visto dopo il prossimo STOP.
                self.enter_stopping(reason, now);
            }
            MotorPhase::EscMin => {}
            p if p.active() => {
                if armed {
                    // La sessione è partita con la scheda disarmata (l'avvio lo
                    // esige): l'armato è della prova anche con l'ACK
                    // dell'avvio perso.
                    self.seen_armed = true;
                    self.view.armed_by_test = true;
                } else if self.seen_armed {
                    self.enter_stopping(StopReason::BoardTimedOut, now);
                }
            }
            _ => {}
        }
    }

    /// Il tempo che passa. `target` è `Some` solo con il collegamento vivo;
    /// `proven` dice che l'identità della scheda è dimostrata adesso; `fresh`
    /// che l'ultimo heartbeat ha al più `CAL_HEARTBEAT_FRESH` e le eliche
    /// sono ancora confermate:
    /// - in una fase attiva con l'identità tornata da dimostrare, STOP: un
    ///   rinnovo a una scheda di cui non si sa chi è sarebbe un avvio;
    /// - in una fase attiva senza `fresh`, STOP (`GateLost`): un rinnovo a
    ///   una scheda che non è più in prova è un avvio, e nel silenzio prima
    ///   di Lost i motori non devono continuare;
    /// - senza segnale di vita per `KEEPALIVE`, STOP;
    /// - i rinnovi ogni `RENEW` (solo con le uscite viste al valore comandato
    ///   dopo il comando precedente), i passi della salita degli ESC, la loro
    ///   discesa automatica e lo STOP rimandato della discesa, i passi
    ///   della rampa;
    /// - lo STOP rimandato ogni `STOP_RETRY`;
    /// - dopo un collegamento caduto o un riavvio, appena il collegamento è
    ///   vivo, lo STOP al bersaglio dell'avvio, senza aspettare l'identità
    ///   (anche da disarmata: «non si sa se i motori girano» finisce solo con
    ///   uno STOP confermato e la scheda riconosciuta);
    /// - la frequenza di SERVO_OUTPUT_RAW che torna quella della base.
    pub fn tick(
        &mut self,
        target: Option<(u8, u8)>,
        proven: bool,
        fresh: bool,
        now: Instant,
    ) -> Vec<MavMessage> {
        let Some(target) = target else {
            self.proven = false;
            return Vec::new();
        };
        self.proven = proven;
        let mut out = match self.view.phase {
            MotorPhase::Stopping { .. } if self.over_for_sure(now) => Vec::new(),
            MotorPhase::Stopping { .. } => {
                if self
                    .last_stop
                    .is_none_or(|t| now.saturating_duration_since(t) >= STOP_RETRY)
                {
                    self.send_stop(target, now)
                } else {
                    Vec::new()
                }
            }
            p if p.active() => self.tick_active(p, target, proven, fresh, now),
            MotorPhase::Stopped(reason) if self.stop_owed => {
                self.stop_owed = false;
                self.begin_stop(reason, target, now)
            }
            _ => Vec::new(),
        };
        // Lo STOP dovuto confermato prima che la scheda fosse riconosciuta:
        // il dubbio finisce quando lo è (un'altra scheda sarebbe passata da
        // `on_board_changed`).
        let confirmed = matches!(self.view.phase, MotorPhase::Stopped(_)) && !self.stop_owed;
        if proven && confirmed {
            self.view.spin_unknown = false;
        }
        if std::mem::take(&mut self.restore_due) {
            out.push(restore_rate(target));
        }
        out
    }

    fn tick_active(
        &mut self,
        phase: MotorPhase,
        target: (u8, u8),
        proven: bool,
        fresh: bool,
        now: Instant,
    ) -> Vec<MavMessage> {
        if !proven {
            return self.begin_stop(StopReason::LinkLost, target, now);
        }
        if !fresh {
            return self.begin_stop(StopReason::GateLost, target, now);
        }
        if self
            .last_signal
            .is_none_or(|t| now.saturating_duration_since(t) >= keepalive())
        {
            return self.begin_stop(StopReason::KeepAliveLapsed, target, now);
        }
        match phase {
            MotorPhase::EscMax {
                letter,
                at_max: false,
            } => self.esc_rise(letter, target, now),
            MotorPhase::EscMax { at_max: true, .. }
                if self
                    .view
                    .esc_max_since
                    .is_some_and(|t| now.saturating_duration_since(t) >= ESC_MAX_HOLD) =>
            {
                self.begin_stop(StopReason::EscMaxTooLong, target, now)
            }
            MotorPhase::EscMax { .. } => self.esc_hold(target, now),
            MotorPhase::EscMin => self.esc_descent(target, now),
            MotorPhase::Ramp { letter, pwm } => self.ramp_step(letter, pwm, target, now),
            MotorPhase::Hold { letter } => self.hold_renew(letter, target, now),
            _ => Vec::new(),
        }
    }

    /// Il passo della salita degli ESC. ArduCopter ha una prova sola: un
    /// comando nuovo la riscrive e scrive solo l'uscita della sua lettera,
    /// le altre tengono l'ultimo PWM, e più comandi trattati nello stesso
    /// giro di ricezione scrivono solo l'ultimo (fatti del firmware,
    /// `mavlink_motor_test_start`, `motor_test_output` e
    /// `AP_MotorsMatrix::_output_test_seq`, revisione del task 20). La lettera
    /// dopo parte quindi solo quando un SERVO_OUTPUT_RAW arrivato dopo il
    /// comando di `letter` mostra al massimo le uscite da A a `letter`; con D
    /// vista, le quattro sono al massimo. Non vista entro `ESC_RISE_WAIT`:
    /// STOP (`EscNotRaised`), mai uscite lasciate in alto.
    fn esc_rise(&mut self, letter: Letter, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        let Some((sent, pwm_max)) = self.esc_sent.zip(self.setup.as_ref().map(|s| s.pwm_max))
        else {
            return self.begin_stop(StopReason::EscNotRaised { letter }, target, now);
        };
        let upto = Letter::ALL.get(..=letter.index()).unwrap_or(&Letter::ALL);
        if !self.outputs_at(upto, pwm_max, Some(sent), now) {
            if now.saturating_duration_since(sent) >= ESC_RISE_WAIT {
                return self.begin_stop(StopReason::EscNotRaised { letter }, target, now);
            }
            return Vec::new();
        }
        let next = Letter::ALL.get(letter.index() + 1).copied();
        let Some(next) = next else {
            // Tutte e quattro al massimo: si rinnova D, che riscrive lo
            // stesso valore e non cambia nessuna uscita.
            self.esc_sent = None;
            // Di difesa, come in `begin_session`: il segno si fissa solo con
            // gli ESC tenuti, e l'uscita da lì lo azzera (`clear_steps`).
            self.off_max_seen = false;
            self.held = esc_command(letter, pwm_max).into_iter().collect();
            self.view.phase = MotorPhase::EscMax {
                letter,
                at_max: true,
            };
            self.view.esc_max_since = Some(now);
            return Vec::new();
        };
        let Ok(cmd) = esc_command(next, pwm_max) else {
            return self.begin_stop(StopReason::EscNotRaised { letter: next }, target, now);
        };
        self.view.phase = MotorPhase::EscMax {
            letter: next,
            at_max: false,
        };
        self.esc_sent = Some(now);
        self.last_renew = Some(now);
        self.deadline = Some(hold_deadline(now));
        vec![motor_command(target, &cmd)]
    }

    /// Gli ESC tenuti al massimo: il rinnovo ogni `RENEW` riscrive D al
    /// massimo, e parte solo se un SERVO_OUTPUT_RAW fresco arrivato dopo il
    /// rinnovo precedente mostra le quattro uscite al massimo. Altrimenti la
    /// prova può non essere più quella di prima (dopo un timeout della scheda
    /// un rinnovo sarebbe un avvio che alza solo D): STOP (`EscNotAtMax`).
    /// Fra due rinnovi, ogni lettura con un'uscita fuori dal massimo dà lo
    /// STOP alla prima `tick`, anche se una lettura arrivata dopo nello stesso
    /// giro è di nuovo al massimo (`off_max_seen`, fissato da `on_servo`):
    /// `at_max` è stato fissato da una lettura arrivata dopo il comando di D,
    /// quindi ogni lettura arrivata da allora è di dopo.
    fn esc_hold(&mut self, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        let fresh = self
            .servo
            .is_some_and(|(_, at)| now.saturating_duration_since(at) <= SERVO_FRESH);
        if self.off_max_seen || (fresh && !self.outputs_at_max(now)) {
            return self.begin_stop(StopReason::EscNotAtMax, target, now);
        }
        if !self.renew_due(now) {
            return Vec::new();
        }
        let at_max = self
            .setup
            .as_ref()
            .is_some_and(|s| self.outputs_at(&Letter::ALL, s.pwm_max, self.last_renew, now));
        if !at_max {
            return self.begin_stop(StopReason::EscNotAtMax, target, now);
        }
        if !self.ack_fresh(now) {
            return self.begin_stop(StopReason::AckNotSeen, target, now);
        }
        self.renew(target, now)
    }

    /// Il motore tenuto: il rinnovo ogni `RENEW` parte solo se un
    /// SERVO_OUTPUT_RAW fresco arrivato dopo il comando precedente mostra
    /// l'uscita della lettera al valore comandato. Altrimenti STOP
    /// (`OutputNotSeen`): dopo un timeout della scheda il rinnovo sarebbe un
    /// avvio nuovo.
    fn hold_renew(&mut self, letter: Letter, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        if !self.renew_due(now) {
            return Vec::new();
        }
        let seen = self
            .hold_pwm
            .is_some_and(|pwm| self.outputs_at(&[letter], pwm, self.last_renew, now));
        if !seen {
            return self.begin_stop(StopReason::OutputNotSeen { letter }, target, now);
        }
        if !self.ack_fresh(now) {
            return self.begin_stop(StopReason::AckNotSeen, target, now);
        }
        self.renew(target, now)
    }

    /// L'ultimo COMMAND_ACK ACCEPTED è arrivato meno di `ACK_FRESH` fa.
    fn ack_fresh(&self, now: Instant) -> bool {
        self.accepted_at
            .is_some_and(|t| now.saturating_duration_since(t) < ACK_FRESH)
    }

    /// È passato `RENEW` dall'ultimo comando tenuto.
    fn renew_due(&self, now: Instant) -> bool {
        self.last_renew
            .is_none_or(|t| now.saturating_duration_since(t) >= RENEW)
    }

    /// La discesa degli ESC: lo STOP rimandato ogni `STOP_RETRY` finché un
    /// SERVO_OUTPUT_RAW arrivato dopo il primo STOP mostra le quattro uscite
    /// a `MOT_PWM_MIN`; poi `Stopping`, che aspetta la conferma della scheda
    /// come ogni STOP, e finisce `EscAtMin`. Non viste entro `ESC_MIN_WAIT`:
    /// `Stopping` lo stesso, e la fine è `EscMinNotSeen`.
    fn esc_descent(&mut self, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        let (Some((sends, since)), Some(pwm_min)) =
            (self.descent, self.setup.as_ref().map(|s| s.pwm_min))
        else {
            return self.begin_stop(StopReason::EscMinNotSeen, target, now);
        };
        let at_min = self.outputs_at(&Letter::ALL, pwm_min, Some(since), now);
        if at_min || now.saturating_duration_since(since) >= ESC_MIN_WAIT {
            let reason = if at_min {
                StopReason::EscAtMin
            } else {
                StopReason::EscMinNotSeen
            };
            self.descent = None;
            self.view.phase = MotorPhase::Stopping { sends, since };
            self.count_stopping();
            self.view.disarmed_after_stop = false;
            self.pending = Some(reason);
            self.confirmed_at = None;
            return Vec::new();
        }
        if self
            .last_stop
            .is_some_and(|t| now.saturating_duration_since(t) < STOP_RETRY)
        {
            return Vec::new();
        }
        self.descent_stop(target, now)
    }

    /// Il comando tenuto, rinnovato ogni `RENEW` (i controlli delle uscite li
    /// fa chi chiama). Senza un comando tenuto non parte niente e il timeout
    /// della scheda resta quello dell'ultimo comando.
    fn renew(&mut self, target: (u8, u8), now: Instant) -> Vec<MavMessage> {
        if !self.renew_due(now) || self.held.is_empty() {
            return Vec::new();
        }
        self.last_renew = Some(now);
        self.deadline = Some(hold_deadline(now));
        self.held.iter().map(|c| motor_command(target, c)).collect()
    }

    /// Il passo della rampa: 1 % di (MAX − MIN) in più ogni `RAMP_STEP`; oltre
    /// `THROTTLE_MAX_PCT`, STOP (`RampTop`). Come un rinnovo, il passo parte
    /// solo se un SERVO_OUTPUT_RAW fresco arrivato dopo il passo precedente
    /// mostra l'uscita della lettera a `pwm`; altrimenti STOP
    /// (`OutputNotSeen`).
    fn ramp_step(
        &mut self,
        letter: Letter,
        pwm: u16,
        target: (u8, u8),
        now: Instant,
    ) -> Vec<MavMessage> {
        let Some((step, at)) = self.ramp else {
            return Vec::new();
        };
        if now.saturating_duration_since(at) < RAMP_STEP {
            return Vec::new();
        }
        if !self.outputs_at(&[letter], pwm, self.last_renew, now) {
            return self.begin_stop(StopReason::OutputNotSeen { letter }, target, now);
        }
        if !self.ack_fresh(now) {
            return self.begin_stop(StopReason::AckNotSeen, target, now);
        }
        let next = step.saturating_add(1);
        let cmd = self
            .setup
            .as_ref()
            .filter(|_| f32::from(next) <= THROTTLE_MAX_PCT)
            .and_then(|s| ramp_pwm(s, next))
            .and_then(|pwm| {
                let t = hold_seconds().ok()?;
                let cmd = MotorTestCommand::new(letter, Throttle::Pwm(pwm), t, 1).ok()?;
                Some((pwm, cmd))
            });
        let Some((pwm, cmd)) = cmd else {
            return self.begin_stop(StopReason::RampTop, target, now);
        };
        self.ramp = Some((next, now));
        self.view.phase = MotorPhase::Ramp { letter, pwm };
        self.last_renew = Some(now);
        self.deadline = Some(hold_deadline(now));
        vec![motor_command(target, &cmd)]
    }

    /// Fine della prova con `reason`, confermata dalla scheda (disarmata, o
    /// un ACK che dice che non c'è una prova in corso): niente più rinnovi, i
    /// motori non girano, e la frequenza di
    /// SERVO_OUTPUT_RAW torna quella della base alla prossima `tick`.
    fn finish(&mut self, reason: StopReason) {
        self.view.phase = MotorPhase::Stopped(reason);
        // Da una scheda non ancora riconosciuta il dubbio resta: lo toglie
        // `tick` quando lo è.
        if self.proven {
            self.view.spin_unknown = false;
        }
        self.clear_steps();
        self.pending = None;
        self.view.armed_by_test = false;
        self.start_ack_due = false;
        if std::mem::take(&mut self.rate_raised) {
            self.restore_due = true;
        }
    }

    /// La conferma dello STOP in `Stopping`, a `now`.
    fn confirm(&mut self, reason: StopReason, now: Instant) {
        self.finish(reason);
        self.confirmed_at = Some(now);
    }

    /// Un avvio non partito: la macchina torna `before`. `rate_sent` dice che
    /// il 511 a `SERVO_HZ` era già partito: la frequenza della base torna
    /// alla prossima `tick`.
    pub(crate) fn undo_start(&mut self, before: MotorCal, rate_sent: bool) {
        *self = before;
        if rate_sent && !self.rate_raised {
            self.restore_due = true;
        }
    }

    /// Una prova può essere in corso: fase attiva, o collegamento caduto con
    /// i motori che possono girare.
    fn may_run(&self) -> bool {
        self.busy().is_some()
    }

    /// I secondi che mancano a `deadline` più `LOSS_MARGIN` da `now`, da 0.
    fn remaining(&self, now: Instant) -> Option<f32> {
        self.deadline.map(|d| {
            (d + LOSS_MARGIN)
                .saturating_duration_since(now)
                .as_secs_f32()
        })
    }

    /// Il collegamento è passato a `Lost`: niente più rinnovi né STOP finché
    /// non torna. Con una prova che poteva essere in corso, la fase è
    /// `Stopped(LinkLost)`, con i secondi entro cui la scheda la chiude da
    /// sola, e non si sa se i motori girano (`spin_unknown`) finché la scheda
    /// non conferma lo STOP che `tick` le manda appena il collegamento torna,
    /// e non è riconosciuta come la stessa. Al ritorno la base chiede di
    /// nuovo le frequenze dei messaggi: niente da rimettere. Lo stesso con
    /// uno STOP confermato da meno di `REARM_WATCH`: la conferma può essere
    /// falsa (un heartbeat disarmato vecchio con una latenza alta), e
    /// l'heartbeat armato che la smentirebbe non arriva più; uno STOP al
    /// ritorno è innocuo. In quel caso la fase tiene il suo motivo (per
    /// esempio `EscAtMin`), che lo STOP al ritorno conserva.
    pub fn on_link_lost(&mut self, now: Instant) {
        self.proven = false;
        self.rate_raised = false;
        self.restore_due = false;
        let recent = self
            .confirmed_at
            .is_some_and(|t| now.saturating_duration_since(t) <= REARM_WATCH);
        if !self.may_run() && !recent {
            return;
        }
        self.view.remaining_after_loss = self.remaining(now);
        // Una prova già confermata ferma tiene il suo esito (una calibrazione
        // riuscita resta riuscita): lo STOP al ritorno lo conserva.
        let reason = match self.view.phase {
            MotorPhase::Stopped(r) if recent => r,
            _ => StopReason::LinkLost,
        };
        self.view.phase = MotorPhase::Stopped(reason);
        self.view.spin_unknown = true;
        // Finché non si sa, un armamento visto al ritorno non si attribuisce
        // alla prova: il guscio lo mostra.
        self.view.armed_by_test = false;
        self.start_ack_due = false;
        self.stop_owed = true;
        self.clear_steps();
        self.pending = None;
    }

    /// Lo STOP fuori dalle richieste (Collega, Scollega, collegamento
    /// fallito, chiusura dell'applicazione), se una prova può essere in
    /// corso; `None` altrimenti. La fase non cambia: chi lo chiama chiude
    /// subito dopo (`on_link_reset`).
    pub fn stop_now(&mut self, target: (u8, u8)) -> Option<MavMessage> {
        self.may_run()
            .then(|| stop_message(self.stop_target(target)))
    }

    /// Il collegamento ricomincia (Collega, Scollega, fallito): lo STOP, se
    /// serviva, è già partito (`stop_now`), senza una conferma possibile su
    /// questo collegamento. La prova finisce `Stopped(LinkReset)` con i
    /// secondi entro cui la scheda la chiude da sola; il resto torna da capo
    /// (anche i PWM di partenza: la scheda dopo può essere un'altra).
    pub fn on_link_reset(&mut self, now: Instant) {
        let ran = self.may_run();
        let remaining = self.remaining(now);
        *self = MotorCal::default();
        if ran {
            self.view.phase = MotorPhase::Stopped(StopReason::LinkReset);
            self.view.remaining_after_loss = remaining;
        }
    }

    /// Risponde un'altra scheda, o una di cui non si può dimostrare che sia
    /// la stessa. Niente di quella di prima vale per la nuova. Se una prova
    /// poteva essere in corso partono `STOP_BURST` STOP al bersaglio
    /// dell'avvio: trattenerli quando la scheda è in realtà la stessa è la
    /// scelta pericolosa, mentre a una scheda senza prova in corso uno STOP è
    /// al più un disarmo a terra (in volo è rifiutato) e una con un altro
    /// SYSID non lo tratta. La scheda di prima chiude comunque la prova da
    /// sola al suo timeout, il più breve che serve al passo (2 s per i
    /// comandi tenuti), che la vista dice in
    /// `remaining_after_loss`.
    pub fn on_board_changed(&mut self, now: Instant) -> Vec<MavMessage> {
        let ran = self.may_run();
        let remaining = self.remaining(now);
        let target = self.target;
        *self = MotorCal::default();
        if !ran {
            return Vec::new();
        }
        self.view.phase = MotorPhase::Stopped(StopReason::BoardChanged);
        self.view.remaining_after_loss = remaining;
        target
            .map(|t| vec![stop_message(t); STOP_BURST])
            .unwrap_or_default()
    }

    /// L'intervallo di SERVO_OUTPUT_RAW da tenere in ogni nuova richiesta dei
    /// flussi: id e frequenza (`SERVO_HZ`) mentre la prova l'ha alzato,
    /// `None` quando vale quella della base.
    pub fn servo_rate(&self) -> Option<(u32, f32)> {
        self.rate_raised.then_some((SERVO_OUTPUT_RAW_ID, SERVO_HZ))
    }

    /// L'orologio della scheda dice che è ripartita, ma chi risponde lo dirà
    /// solo la versione (il riavvio tenuto del worker). Una prova che poteva
    /// essere in corso è finita nella scheda ripartita, o era di un'altra:
    /// i rinnovi non partono (`tick` senza l'identità dimostrata manda solo
    /// lo STOP), e non si sa se i motori girano finché la scheda non è
    /// riconosciuta. Così la sessione resta aperta anche con lo STOP
    /// confermato prima della versione, e la chiude il motivo vero:
    /// `on_board_restart` (la stessa) o `on_board_changed` (un'altra, con gli
    /// STOP al bersaglio di prima).
    pub fn on_restart_held(&mut self) {
        if self.may_run() {
            self.view.spin_unknown = true;
        }
    }

    /// La scheda si è riavviata: la prova era del processo di prima. La
    /// sessione finisce `Stopped(BoardRestarted)`; se una prova poteva essere
    /// in corso, è la stessa scheda e le si manda lo STOP alla prossima
    /// `tick` con il collegamento vivo, e finché non lo conferma, riconosciuta
    /// di nuovo, non si sa se i motori girano: che le uscite non restino
    /// all'ultimo valore dopo il riavvio non è verificato
    /// (`Docs/Calibrazione_ESC.md`, "Da verificare al banco"). La scheda ha
    /// perso le frequenze dei messaggi, che la base chiede di nuovo. Restano
    /// i PWM di partenza (stessa scheda, stessi ESC).
    pub fn on_board_restart(&mut self) {
        let ran = self.may_run();
        let start_pwm = self.view.start_pwm;
        let target = self.target;
        *self = MotorCal::default();
        self.view.start_pwm = start_pwm;
        if ran {
            self.target = target;
            self.view.phase = MotorPhase::Stopped(StopReason::BoardRestarted);
            self.view.spin_unknown = true;
            self.stop_owed = true;
        }
    }
}

/// Il gas di un comando: percentuale se i parametri RC passano, altrimenti il
/// PWM equivalente (decisione 7). Fuori dai limiti, `OutOfRange`.
fn throttle(setup: &MotorSetup, pct: f32) -> Result<Throttle, CalError> {
    if !(THROTTLE_MIN_PCT..=THROTTLE_MAX_PCT).contains(&pct) {
        return Err(CalError::OutOfRange(GAS_LIMITS));
    }
    if setup.percent_ok {
        Ok(Throttle::Percent(pct))
    } else {
        percent_to_pwm(pct, setup.pwm_min, setup.pwm_max)
            .map(Throttle::Pwm)
            .ok_or(CalError::OutOfRange(PWM_LIMITS))
    }
}

/// Il PWM del passo `step` della rampa: `step` % di (MAX − MIN) sopra MIN,
/// troncato come il firmware.
fn ramp_pwm(setup: &MotorSetup, step: u8) -> Option<u16> {
    percent_to_pwm(f32::from(step), setup.pwm_min, setup.pwm_max)
}

/// Il comando degli ESC per `letter` al PWM `pwm`, un motore solo: con
/// `param5` = 4 i motori girerebbero in sequenza, non insieme.
fn esc_command(letter: Letter, pwm: u16) -> Result<MotorTestCommand, CalError> {
    MotorTestCommand::new(letter, Throttle::Pwm(pwm), hold_seconds()?, 1)
        .map_err(|_| CalError::OutOfRange(PWM_LIMITS))
}

/// Il timeout dei comandi tenuti, `HOLD_TIMEOUT_S`, come `SequenceSeconds`.
fn hold_seconds() -> Result<SequenceSeconds, CalError> {
    SequenceSeconds::new(HOLD_TIMEOUT_S).map_err(|_| CalError::OutOfRange(SECONDS_LIMITS))
}

/// Quando la scheda chiude da sola un comando tenuto mandato a `now`.
fn hold_deadline(now: Instant) -> Instant {
    now + Duration::from_secs_f32(HOLD_TIMEOUT_S)
}

/// `MAV_CMD_DO_MOTOR_TEST` con i parametri di `cmd`.
fn motor_command(target: (u8, u8), cmd: &MotorTestCommand) -> MavMessage {
    command_long(target, MavCmd::MAV_CMD_DO_MOTOR_TEST, cmd.params())
}

/// Lo STOP: `calc::motors::stop_command`, gas 0 e timeout 0.
fn stop_message(target: (u8, u8)) -> MavMessage {
    motor_command(target, &stop_command())
}

/// `m` è lo STOP della prova motori, per qualunque bersaglio: il worker lo
/// manda anche nel silenzio della prova al banco.
pub fn is_stop(m: &MavMessage) -> bool {
    matches!(m, MavMessage::COMMAND_LONG(c)
        if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST
            && [c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7]
                == stop_command().params())
}

/// SERVO_OUTPUT_RAW torna alla frequenza della base.
fn restore_rate(target: (u8, u8)) -> MavMessage {
    match base_rate(SERVO_OUTPUT_RAW_ID) {
        Some(hz) => interval_command(target, SERVO_OUTPUT_RAW_ID, hz),
        None => default_interval_command(target, SERVO_OUTPUT_RAW_ID),
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use mavlink::dialects::ardupilotmega::COMMAND_LONG_DATA;

    use super::*;
    use crate::calc::motors::StartError;
    use crate::sim::bench_params;

    const TARGET: (u8, u8) = (1, 1);
    const MOTOR_TEST: MavCmd = MavCmd::MAV_CMD_DO_MOTOR_TEST;
    const INTERVAL: MavCmd = MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL;
    const STOP: [f32; 7] = [1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0];

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn wall() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(1_764_547_200)
    }

    fn bench() -> HashMap<String, f32> {
        bench_params().into_iter().collect()
    }

    fn with(mut p: HashMap<String, f32>, values: &[(&str, f32)]) -> HashMap<String, f32> {
        for (name, value) in values {
            p.insert((*name).to_string(), *value);
        }
        p
    }

    /// Il banco: MIN 1000, MAX 2000, A su OUT1, B su OUT4, C su OUT2, D su
    /// OUT3, parametri RC che passano.
    fn setup() -> Result<MotorSetup, CalError> {
        Ok(MotorSetup {
            pwm_min: 1000,
            pwm_max: 2000,
            outputs: [1, 4, 2, 3],
            percent_ok: true,
            safe_disarm: Some(0.0),
        })
    }

    fn long(m: &MavMessage) -> &COMMAND_LONG_DATA {
        match m {
            MavMessage::COMMAND_LONG(c) => c,
            other => panic!("atteso COMMAND_LONG, arrivato {other:?}"),
        }
    }

    fn params(c: &COMMAND_LONG_DATA) -> [f32; 7] {
        [
            c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7,
        ]
    }

    /// I parametri dei `MAV_CMD_DO_MOTOR_TEST` di `out`.
    fn tests(out: &[MavMessage]) -> Vec<[f32; 7]> {
        out.iter()
            .map(long)
            .filter(|c| c.command == MOTOR_TEST)
            .map(params)
            .collect()
    }

    /// Gli intervalli chiesti in `out`: (messaggio, µs).
    fn intervals(out: &[MavMessage]) -> Vec<(f32, f32)> {
        out.iter()
            .map(long)
            .filter(|c| c.command == INTERVAL)
            .map(|c| (c.param1, c.param2))
            .collect()
    }

    fn ask(c: &mut MotorCal, r: MotorRequest, at: Instant) -> Result<Vec<MavMessage>, CalError> {
        c.request(&r, &setup(), TARGET, at, wall())
    }

    /// Una richiesta accettata, senza l'ACK della scheda.
    fn ok_raw(c: &mut MotorCal, r: MotorRequest, at: Instant) -> Vec<MavMessage> {
        ask(c, r, at).expect("richiesta rifiutata")
    }

    /// Una richiesta accettata. Un avvio di `Hold`, rampa o ESC è
    /// riconosciuto subito dalla scheda con un ACK ACCEPTED, come fa il
    /// firmware per ogni comando di prova che tratta.
    fn ok(c: &mut MotorCal, r: MotorRequest, at: Instant) -> Vec<MavMessage> {
        let start = matches!(
            r,
            MotorRequest::Hold { .. } | MotorRequest::Ramp { .. } | MotorRequest::EscMax
        );
        let out = ok_raw(c, r, at);
        if start && !tests(&out).is_empty() {
            c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), at);
        }
        out
    }

    fn ack(result: MavResult) -> COMMAND_ACK_DATA {
        COMMAND_ACK_DATA {
            command: MOTOR_TEST,
            result,
            ..COMMAND_ACK_DATA::DEFAULT
        }
    }

    fn hold(c: &mut MotorCal, at: Instant) -> Vec<MavMessage> {
        ok(
            c,
            MotorRequest::Hold {
                letter: Letter::B,
                throttle_pct: 10.0,
            },
            at,
        )
    }

    /// `tick` ogni 50 ms da `from` a `to` compresi, con il collegamento vivo
    /// e la scheda riconosciuta, senza segnali di vita: i messaggi, con
    /// l'istante in ms.
    fn run(c: &mut MotorCal, t0: Instant, from: u64, to: u64) -> Vec<(u64, MavMessage)> {
        let mut out = Vec::new();
        for n in (from..=to).step_by(50) {
            for m in c.tick(Some(TARGET), true, true, t0 + ms(n)) {
                out.push((n, m));
            }
        }
        out
    }

    /// Il comando degli ESC della lettera `letter` a `pwm`.
    fn esc(letter: Letter, pwm: f32) -> [f32; 7] {
        [f32::from(letter.seq()), 1.0, pwm, 2.0, 1.0, 1.0, 0.0]
    }

    /// Le uscite 1-8 del banco (A su OUT1, B su OUT4, C su OUT2, D su OUT3)
    /// con le lettere `up` a 2000 e le altre a 1000.
    fn esc_raw(up: &[Letter]) -> [u16; 8] {
        const OUTPUTS: [usize; 4] = [1, 4, 2, 3];
        let mut raw = [1000; 8];
        for l in up {
            raw[OUTPUTS[l.index()] - 1] = 2000;
        }
        raw
    }

    /// Un segnale di vita e un `tick` a `n` ms, con il collegamento vivo e il
    /// cancello aperto: i 209 mandati.
    fn alive_tick(c: &mut MotorCal, t0: Instant, n: u64) -> Vec<[f32; 7]> {
        let sent = alive_tick_raw(c, t0, n);
        // La scheda riconosce ogni comando che non è uno STOP.
        if sent.iter().any(|p| *p != STOP) {
            c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), t0 + ms(n));
        }
        sent
    }

    /// Come `alive_tick`, ma la scheda non manda l'ACK.
    fn alive_tick_raw(c: &mut MotorCal, t0: Instant, n: u64) -> Vec<[f32; 7]> {
        ok_raw(c, MotorRequest::KeepAlive, t0 + ms(n));
        tests(&c.tick(Some(TARGET), true, true, t0 + ms(n)))
    }

    /// `alive_tick` ogni 50 ms da `from` a `to` compresi: i 209, con
    /// l'istante in ms.
    fn alive_run(c: &mut MotorCal, t0: Instant, from: u64, to: u64) -> Vec<(u64, [f32; 7])> {
        let mut out = Vec::new();
        for n in (from..=to).step_by(50) {
            for p in alive_tick(c, t0, n) {
                out.push((n, p));
            }
        }
        out
    }

    /// EscMax a `t0` e la salita, con una lettura di SERVO_OUTPUT_RAW dopo
    /// ogni comando: A a 0, B a 150, C a 300, D a 450 ms; a 600 ms le quattro
    /// uscite sono viste al massimo. Ultima lettura a 550 ms.
    fn raise_all(c: &mut MotorCal, t0: Instant) {
        let out = ok(c, MotorRequest::EscMax, t0);
        assert_eq!(tests(&out), vec![esc(Letter::A, 2000.0)]);
        let mut n = 0;
        for i in 1..=4 {
            n += 100;
            c.on_servo(esc_raw(&Letter::ALL[..i]), t0 + ms(n));
            n += 50;
            let sent = alive_tick(c, t0, n);
            match Letter::ALL.get(i) {
                Some(&l) => assert_eq!(sent, vec![esc(l, 2000.0)], "{n} ms"),
                None => assert!(sent.is_empty(), "{n} ms: {sent:?}"),
            }
        }
        assert_eq!(
            c.view().phase,
            MotorPhase::EscMax {
                letter: Letter::D,
                at_max: true
            }
        );
    }

    #[test]
    fn setup_from_the_bench_params() {
        assert_eq!(MotorSetup::from_params(&bench()), setup());
        // Parametri RC che non passano: la percentuale no, il PWM sì.
        let p = with(bench(), &[("RC3_MIN", 1350.0)]);
        assert!(!MotorSetup::from_params(&p).expect("setup").percent_ok);
        let mut p = bench();
        p.remove("MOT_PWM_MAX");
        p.remove("RC3_TRIM");
        assert_eq!(
            MotorSetup::from_params(&p),
            Err(CalError::MissingParam("MOT_PWM_MAX".to_string()))
        );
        p.insert("MOT_PWM_MAX".to_string(), 2000.0);
        assert_eq!(
            MotorSetup::from_params(&p),
            Err(CalError::MissingParam("RC3_TRIM".to_string()))
        );
        let p = with(bench(), &[("MOT_PWM_MIN", 2000.0)]);
        assert_eq!(
            MotorSetup::from_params(&p),
            Err(CalError::OutOfRange(PWM_LIMITS))
        );
        let p = with(bench(), &[("FRAME_TYPE", 0.0)]);
        assert_eq!(MotorSetup::from_params(&p), Err(CalError::NotQuadX));
        let mut p = bench();
        p.remove("SERVO7_FUNCTION");
        assert_eq!(
            MotorSetup::from_params(&p),
            Err(CalError::MissingParam("SERVO7_FUNCTION".to_string()))
        );
    }

    #[test]
    fn limits() {
        let t0 = Instant::now();
        let hold = |throttle_pct| MotorRequest::Hold {
            letter: Letter::A,
            throttle_pct,
        };
        for throttle_pct in [25.0, 21.0, 4.0, f32::NAN] {
            let mut c = MotorCal::default();
            assert!(
                matches!(
                    ask(&mut c, hold(throttle_pct), t0),
                    Err(CalError::OutOfRange(_))
                ),
                "{throttle_pct} %"
            );
            assert_eq!(c.view().phase, MotorPhase::Idle);
        }
        // I bordi passano.
        for throttle_pct in [5.0, 20.0] {
            let mut c = MotorCal::default();
            assert!(ask(&mut c, hold(throttle_pct), t0).is_ok());
        }
    }

    #[test]
    fn pwm_fallback_when_rc_params_fail() {
        let t0 = Instant::now();
        let pwm_setup = setup().map(|s| MotorSetup {
            percent_ok: false,
            ..s
        });
        // Il motore singolo in PWM.
        let mut c = MotorCal::default();
        let r = MotorRequest::Hold {
            letter: Letter::C,
            throttle_pct: 15.0,
        };
        let out = c
            .request(&r, &pwm_setup, TARGET, t0, wall())
            .expect("avvio");
        assert_eq!(tests(&out), vec![[3.0, 1.0, 1150.0, 2.0, 1.0, 1.0, 0.0]]);
    }

    #[test]
    fn stop_is_resent_until_disarmed() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        let out = ok(&mut c, MotorRequest::Stop, t0 + ms(200));
        assert_eq!(tests(&out), vec![STOP]);
        let at = t0 + ms(200);
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopping {
                sends: 1,
                since: at
            }
        );
        // Un ACK ACCEPTED non conferma: può essere di un rinnovo.
        c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), t0 + ms(250));
        c.on_heartbeat(true, t0 + ms(260));
        let sent: Vec<u64> = run(&mut c, t0, 250, 1250)
            .into_iter()
            .filter(|(_, m)| is_stop(m))
            .map(|(n, _)| n)
            .collect();
        assert_eq!(sent, vec![500, 800, 1100]);
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopping {
                sends: 4,
                since: at
            }
        );
        // Niente segnale di vita in `Stopping`: lo STOP continua lo stesso.
        assert_eq!(c.busy(), Some(Flow::Motors));
        c.on_heartbeat(false, t0 + ms(1400));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(c.view().disarmed_after_stop);
        assert_eq!(c.busy(), None);
        assert!(tests(&c.tick(Some(TARGET), true, true, t0 + ms(2000))).is_empty());

        // Un ACK FAILED dopo il primo STOP: non c'era una prova in corso.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        ok(&mut c, MotorRequest::Stop, t0 + ms(100));
        c.on_ack(&ack(MavResult::MAV_RESULT_FAILED), t0 + ms(150));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(!c.view().disarmed_after_stop);

        // A riposo lo STOP parte solo con la scheda armata.
        let mut c = MotorCal::default();
        assert!(ok(&mut c, MotorRequest::Stop, t0).is_empty());
        assert_eq!(c.view().phase, MotorPhase::Idle);
        c.on_heartbeat(true, t0);
        assert_eq!(tests(&ok(&mut c, MotorRequest::Stop, t0)), vec![STOP]);
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        // Un secondo STOP parte subito.
        assert_eq!(
            tests(&ok(&mut c, MotorRequest::Stop, t0 + ms(10))),
            vec![STOP]
        );
        assert!(matches!(
            c.view().phase,
            MotorPhase::Stopping { sends: 2, .. }
        ));
        // Senza collegamento nessun invio.
        assert!(c.tick(None, true, true, t0 + ms(1000)).is_empty());
    }

    #[test]
    fn start_refused_when_a_motor_has_no_output() {
        let t0 = Instant::now();
        let starts = [
            MotorRequest::Hold {
                letter: Letter::A,
                throttle_pct: 10.0,
            },
            MotorRequest::EscMax,
            MotorRequest::Ramp { letter: Letter::D },
        ];
        let without = with(bench(), &[("SERVO4_FUNCTION", 0.0)]);
        let several = with(bench(), &[("SERVO5_FUNCTION", 36.0)]);
        for (p, error) in [
            (
                without,
                StartError::MotorWithoutOutput {
                    letter: Letter::B,
                    motor: 4,
                },
            ),
            (
                several,
                StartError::MotorOnSeveralOutputs {
                    letter: Letter::B,
                    motor: 4,
                    outputs: vec![4, 5],
                },
            ),
        ] {
            let s = MotorSetup::from_params(&p);
            assert_eq!(s, Err(CalError::MotorStart(error.clone())));
            for r in &starts {
                let mut c = MotorCal::default();
                let out = c.request(r, &s, TARGET, t0, wall());
                assert_eq!(out, Err(CalError::MotorStart(error.clone())), "{r:?}");
                assert_eq!(c.view().phase, MotorPhase::Idle);
            }
        }
    }

    #[test]
    fn keepalive_lapse_stops_motors() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        // B vista al 10 % (1100 µs): i rinnovi partono finché c'è il segnale
        // di vita.
        let mut out = Vec::new();
        for n in (50..=1100).step_by(50) {
            c.on_servo(b_raw(1100), t0 + ms(n - 10));
            out.extend(run(&mut c, t0, n, n));
        }
        let stop_at: Vec<u64> = out
            .iter()
            .filter(|(_, m)| is_stop(m))
            .map(|(n, _)| *n)
            .collect();
        assert_eq!(stop_at, vec![1000]);
        // Il rinnovo a 0,5 s; nessuno né insieme allo STOP né dopo.
        assert_eq!(out.len(), 2);
        assert_eq!(
            out.first().map(|(n, m)| (*n, params(long(m)))),
            Some((500, HOLD_B))
        );
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        c.on_heartbeat(false, t0 + ms(2200));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::KeepAliveLapsed)
        );

        // Con un segnale ogni 100 ms: nessuno STOP in 5 s, un rinnovo ogni
        // mezzo secondo.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        let mut renewals = Vec::new();
        for n in (50..=5000).step_by(50) {
            c.on_servo(b_raw(1100), t0 + ms(n - 10));
            if n % 100 == 0 {
                ok(&mut c, MotorRequest::KeepAlive, t0 + ms(n));
            }
            for m in c.tick(Some(TARGET), true, true, t0 + ms(n)) {
                assert!(!is_stop(&m), "STOP a {n} ms");
                renewals.push((n, params(long(&m))));
                c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), t0 + ms(n));
            }
        }
        let expected: Vec<(u64, [f32; 7])> = (1..=10).map(|s| (s * 500, HOLD_B)).collect();
        assert_eq!(renewals, expected);
        assert_eq!(c.view().phase, MotorPhase::Hold { letter: Letter::B });
        // «Lascia»: STOP.
        let out = ok(&mut c, MotorRequest::Release, t0 + ms(5010));
        assert_eq!(tests(&out), vec![STOP]);
    }

    #[test]
    fn esc_max_raises_one_letter_at_a_time() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        let out = ok(&mut c, MotorRequest::EscMax, t0);
        assert_eq!(intervals(&out), vec![(36.0, 100_000.0)]);
        assert_eq!(tests(&out), vec![esc(Letter::A, 2000.0)]);
        // Una lettura arrivata non dopo il comando non vale, e nemmeno una
        // con A al minimo.
        c.on_servo(esc_raw(&[Letter::A]), t0);
        assert!(alive_tick(&mut c, t0, 50).is_empty());
        c.on_servo(esc_raw(&[]), t0 + ms(100));
        assert!(alive_tick(&mut c, t0, 150).is_empty());
        c.on_servo(esc_raw(&[Letter::A]), t0 + ms(200));
        assert_eq!(alive_tick(&mut c, t0, 250), vec![esc(Letter::B, 2000.0)]);
        assert_eq!(
            c.view().phase,
            MotorPhase::EscMax {
                letter: Letter::B,
                at_max: false
            }
        );
        // La discesa solo con le quattro viste al massimo.
        assert_eq!(
            ask(&mut c, MotorRequest::EscDescend, t0 + ms(260)),
            Err(CalError::NotActive)
        );
        // Una lettura con B al massimo arrivata dopo il suo comando: C.
        c.on_servo(esc_raw(&[Letter::A, Letter::B]), t0 + ms(300));
        assert_eq!(alive_tick(&mut c, t0, 350), vec![esc(Letter::C, 2000.0)]);
        // B è scesa: C da sola non basta.
        c.on_servo(esc_raw(&[Letter::A, Letter::C]), t0 + ms(400));
        assert!(alive_tick(&mut c, t0, 450).is_empty());
        c.on_servo(esc_raw(&[Letter::A, Letter::B, Letter::C]), t0 + ms(500));
        assert_eq!(alive_tick(&mut c, t0, 550), vec![esc(Letter::D, 2000.0)]);
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(600));
        assert!(alive_tick(&mut c, t0, 650).is_empty());
        assert_eq!(
            c.view().phase,
            MotorPhase::EscMax {
                letter: Letter::D,
                at_max: true
            }
        );
        // Il rinnovo: D di nuovo al massimo, 0,5 s dopo il suo comando, con
        // le quattro uscite al massimo. Non cambia nessuna uscita.
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(1000));
        assert!(alive_tick(&mut c, t0, 1000).is_empty());
        assert_eq!(alive_tick(&mut c, t0, 1050), vec![esc(Letter::D, 2000.0)]);
    }

    /// Il tempo al massimo della pagina viene dal worker: dalla `tick` che ha
    /// visto le quattro uscite al massimo, tenuto nella discesa, tolto da una
    /// sessione nuova.
    #[test]
    fn the_view_says_since_when_the_four_outputs_are_at_max() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        let since = c.view().esc_max_since;
        assert_eq!(since, Some(t0 + ms(600)));
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(700));
        ok(&mut c, MotorRequest::EscDescend, t0 + ms(720));
        assert_eq!(c.view().esc_max_since, since);
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        ok(&mut c, MotorRequest::Stop, t0 + ms(800));
        c.on_heartbeat(false, t0 + ms(2100));
        ok(&mut c, MotorRequest::EscMax, t0 + ms(2200));
        assert_eq!(c.view().esc_max_since, None);
    }

    #[test]
    fn esc_rise_stops_when_a_letter_is_not_seen() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        ok(&mut c, MotorRequest::EscMax, t0);
        c.on_servo(esc_raw(&[Letter::A]), t0 + ms(100));
        assert_eq!(alive_tick(&mut c, t0, 150), vec![esc(Letter::B, 2000.0)]);
        for n in (200..=1100).step_by(100) {
            c.on_servo(esc_raw(&[Letter::A]), t0 + ms(n));
        }
        assert!(alive_tick(&mut c, t0, 1100).is_empty());
        assert_eq!(alive_tick(&mut c, t0, 1150), vec![STOP]);
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        c.on_heartbeat(false, t0 + ms(2400));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::EscNotRaised { letter: Letter::B })
        );
        // Lo stesso se una lettera già salita scende.
        let mut c = MotorCal::default();
        ok(&mut c, MotorRequest::EscMax, t0);
        c.on_servo(esc_raw(&[Letter::A]), t0 + ms(100));
        assert_eq!(alive_tick(&mut c, t0, 150), vec![esc(Letter::B, 2000.0)]);
        c.on_servo(esc_raw(&[Letter::B]), t0 + ms(200));
        let sent = alive_run(&mut c, t0, 200, 1150);
        assert_eq!(sent, vec![(1150, STOP)]);
    }

    #[test]
    fn esc_renewal_needs_the_four_outputs_at_max() {
        let t0 = Instant::now();
        // D è scesa: il rinnovo non parte, parte lo STOP.
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&[Letter::A, Letter::B, Letter::C]), t0 + ms(1400));
        assert_eq!(alive_tick(&mut c, t0, 1450), vec![STOP]);
        c.on_heartbeat(false, t0 + ms(2700));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::EscNotAtMax));
        // Senza una lettura fresca, lo stesso.
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        assert_eq!(alive_tick(&mut c, t0, 1600), vec![STOP]);
    }

    #[test]
    fn an_output_below_max_during_the_hold_stops_at_once() {
        let t0 = Instant::now();
        // A, B e C scese a MIN fra due rinnovi (la scheda ha chiuso la prova
        // e un rinnovo l'ha riaperta con la sola D): lo STOP alla `tick`
        // dopo la lettura, non al rinnovo.
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&[Letter::D]), t0 + ms(640));
        assert_eq!(alive_tick(&mut c, t0, 650), vec![STOP]);
        assert_eq!(c.pending, Some(StopReason::EscNotAtMax));
    }

    /// Conta ogni lettura arrivata fra due giri, non solo l'ultima: D scesa in
    /// una lettura e di nuovo al massimo in quella dopo, trattate tutte e due
    /// prima della `tick` (lo smaltimento della coda del worker), danno lo
    /// STOP lo stesso; e la discesa chiesta non parte.
    #[test]
    fn an_output_below_max_counts_even_if_a_later_reading_is_at_max() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&[Letter::A, Letter::B, Letter::C]), t0 + ms(640));
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(645));
        assert_eq!(alive_tick(&mut c, t0, 650), vec![STOP]);
        assert_eq!(c.pending, Some(StopReason::EscNotAtMax));
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&[Letter::A, Letter::B, Letter::C]), t0 + ms(640));
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(645));
        let out = ok(&mut c, MotorRequest::EscDescend, t0 + ms(650));
        assert_eq!(tests(&out), vec![STOP]);
        assert_eq!(c.pending, Some(StopReason::EscNotAtMax));
    }

    /// La discesa parte dal massimo, quando la pagina la chiede. Con le
    /// quattro uscite al massimo
    /// in un SERVO_OUTPUT_RAW fresco, la discesa (lo STOP) subito; con una
    /// lettura vecchia lo STOP lo stesso, con il suo motivo: mai un rifiuto
    /// che lasci le uscite al massimo.
    #[test]
    fn the_descent_starts_from_the_max() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        let out = ok(&mut c, MotorRequest::EscDescend, t0 + ms(1700));
        assert_eq!(tests(&out), vec![STOP]);
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        assert_eq!(c.pending, Some(StopReason::EscNotAtMax));
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(650));
        let out = ok(&mut c, MotorRequest::EscDescend, t0 + ms(700));
        assert_eq!(tests(&out), vec![STOP]);
        assert_eq!(c.view().phase, MotorPhase::EscMin);
    }

    #[test]
    fn the_descent_sends_the_stop_and_waits_for_min() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        // Prima della fase giusta, no.
        assert_eq!(
            ask(&mut c, MotorRequest::EscDescend, t0),
            Err(CalError::NotActive)
        );
        ok(&mut c, MotorRequest::EscMax, t0);
        assert_eq!(
            ask(&mut c, MotorRequest::EscDescend, t0),
            Err(CalError::NotActive)
        );
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(650));
        let beeps = t0 + ms(1500);
        let out = ok(&mut c, MotorRequest::EscDescend, beeps);
        assert_eq!(tests(&out), vec![STOP]);
        assert_eq!(c.view().phase, MotorPhase::EscMin);
        // Un heartbeat disarmato non chiude la discesa: le uscite al minimo
        // non sono ancora viste. Lo STOP si rimanda.
        c.on_heartbeat(false, t0 + ms(1600));
        assert_eq!(c.view().phase, MotorPhase::EscMin);
        assert_eq!(alive_run(&mut c, t0, 1550, 1800), vec![(1800, STOP)]);
        // Una lettura al minimo dopo lo STOP: si aspetta la conferma.
        c.on_servo(esc_raw(&[]), t0 + ms(1900));
        assert!(alive_tick(&mut c, t0, 1950).is_empty());
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopping {
                sends: 2,
                since: beeps
            }
        );
        c.on_heartbeat(false, t0 + ms(2700));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::EscAtMin));
        assert!(c.view().disarmed_after_stop);
        assert_eq!(c.busy(), None);

        // Le uscite al minimo mai viste: lo STOP confermato non basta.
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(650));
        ok(&mut c, MotorRequest::EscDescend, beeps);
        let stops = alive_run(&mut c, t0, 1550, 3450);
        assert!(stops.iter().all(|(_, p)| *p == STOP), "{stops:?}");
        assert_eq!(c.view().phase, MotorPhase::EscMin);
        alive_tick(&mut c, t0, 3500);
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        c.on_heartbeat(false, t0 + ms(3600));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::EscMinNotSeen)
        );
    }

    #[test]
    fn a_stop_during_the_descent_keeps_the_descent() {
        // Uno STOP della pagina durante la discesa (o una seconda barra
        // spaziatrice) non cambia l'esito: la discesa è già lo STOP. Lo STOP
        // parte subito, e la discesa finisce come senza.
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(650));
        let beeps = t0 + ms(1500);
        ok(&mut c, MotorRequest::EscDescend, beeps);
        assert_eq!(
            tests(&ok(&mut c, MotorRequest::Stop, t0 + ms(1550))),
            vec![STOP]
        );
        assert_eq!(c.view().phase, MotorPhase::EscMin);
        c.on_servo(esc_raw(&[]), t0 + ms(1600));
        assert!(alive_tick(&mut c, t0, 1650).is_empty());
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopping {
                sends: 2,
                since: beeps
            }
        );
        c.on_heartbeat(false, t0 + ms(2800));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::EscAtMin));
    }

    #[test]
    fn the_max_is_held_at_most_esc_max_hold() {
        // Le quattro uscite al massimo da 600 ms, senza la discesa: a
        // 600 ms + `ESC_MAX_HOLD` parte lo STOP con il suo motivo.
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        let end = 600 + ESC_MAX_HOLD.as_millis() as u64;
        let mut sent = Vec::new();
        for n in (650..=end).step_by(50) {
            c.on_servo(esc_raw(&Letter::ALL), t0 + ms(n - 10));
            for p in alive_tick(&mut c, t0, n) {
                if p == STOP {
                    sent.push(n);
                }
            }
        }
        assert_eq!(sent, vec![end]);
        assert_eq!(c.pending, Some(StopReason::EscMaxTooLong));
        c.on_heartbeat(false, t0 + ms(end + 1300));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::EscMaxTooLong)
        );
    }

    #[test]
    fn esc_max_needs_mot_safe_disarm_at_zero() {
        let t0 = Instant::now();
        for (value, error) in [
            (None, CalError::MissingParam("MOT_SAFE_DISARM".to_string())),
            (Some(1.0), CalError::EscSafeDisarm),
        ] {
            let s = setup().map(|s| MotorSetup {
                safe_disarm: value,
                ..s
            });
            let mut c = MotorCal::default();
            assert_eq!(
                c.request(&MotorRequest::EscMax, &s, TARGET, t0, wall()),
                Err(error)
            );
            assert_eq!(c.view().phase, MotorPhase::Idle);
            // Le altre prove non lo guardano.
            let hold = MotorRequest::Hold {
                letter: Letter::B,
                throttle_pct: 10.0,
            };
            assert!(c.request(&hold, &s, TARGET, t0, wall()).is_ok());
        }
        // Dai parametri: letto, o `None` se manca.
        let mut p = bench();
        assert_eq!(
            MotorSetup::from_params(&p).map(|s| s.safe_disarm),
            Ok(Some(0.0))
        );
        p.remove("MOT_SAFE_DISARM");
        assert_eq!(MotorSetup::from_params(&p).map(|s| s.safe_disarm), Ok(None));
    }

    /// Le uscite 1-8 a 1000, con l'uscita `out` (da 1) al PWM della rampa in
    /// corso.
    fn ramp_raw(c: &MotorCal, out: usize) -> [u16; 8] {
        let mut raw = [1000; 8];
        if let (MotorPhase::Ramp { pwm, .. }, Some(v)) = (c.view().phase, raw.get_mut(out - 1)) {
            *v = pwm;
        }
        raw
    }

    #[test]
    fn ramp_steps_and_reads_start_pwm() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        let out = ok(&mut c, MotorRequest::Ramp { letter: Letter::A }, t0);
        assert_eq!(tests(&out), vec![[1.0, 1.0, 1000.0, 2.0, 1.0, 1.0, 0.0]]);
        let mut pwms = Vec::new();
        for n in (50..=1000).step_by(50) {
            c.on_servo(ramp_raw(&c, 1), t0 + ms(n - 10));
            ok(&mut c, MotorRequest::KeepAlive, t0 + ms(n));
            for p in tests(&c.tick(Some(TARGET), true, true, t0 + ms(n))) {
                pwms.push((n, p[2]));
            }
        }
        assert_eq!(pwms, vec![(500, 1010.0), (1000, 1020.0)]);
        assert_eq!(
            c.view().phase,
            MotorPhase::Ramp {
                letter: Letter::A,
                pwm: 1020
            }
        );
        c.on_servo([1030, 1000, 1000, 1000, 0, 0, 0, 0], t0 + ms(1400));
        let out = ok(&mut c, MotorRequest::Spinning, t0 + ms(1450));
        assert_eq!(tests(&out), vec![STOP]);
        assert_eq!(c.view().start_pwm, [Some(1030), None, None, None]);
        c.on_heartbeat(false, t0 + ms(2650));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::StartPwmRead {
                letter: Letter::A,
                pwm: 1030
            })
        );

        // Senza «Gira»: fino al 20 % (1200), poi STOP.
        let mut c = MotorCal::default();
        ok(&mut c, MotorRequest::Ramp { letter: Letter::C }, t0);
        let mut last = None;
        let mut stop_at = None;
        for n in (50..=11_000).step_by(50) {
            c.on_servo(ramp_raw(&c, 2), t0 + ms(n - 10));
            ok(&mut c, MotorRequest::KeepAlive, t0 + ms(n));
            for m in c.tick(Some(TARGET), true, true, t0 + ms(n)) {
                if is_stop(&m) {
                    stop_at.get_or_insert(n);
                } else if long(&m).command == MOTOR_TEST {
                    last = Some(long(&m).param3);
                    c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), t0 + ms(n));
                }
            }
        }
        assert_eq!(last, Some(1200.0));
        assert_eq!(stop_at, Some(10_500));
        c.on_heartbeat(false, t0 + ms(11_700));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::RampTop));
    }

    #[test]
    fn servo_rate_restored_after_stop() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        ok(&mut c, MotorRequest::Stop, t0 + ms(100));
        assert!(intervals(&c.tick(Some(TARGET), true, true, t0 + ms(150))).is_empty());
        c.on_heartbeat(false, t0 + ms(1300));
        let out = c.tick(Some(TARGET), true, true, t0 + ms(1350));
        assert_eq!(intervals(&out), vec![(36.0, 200_000.0)]);
        // Una volta sola.
        assert!(c.tick(Some(TARGET), true, true, t0 + ms(1400)).is_empty());
        // Un avvio rifiutato dalla scheda la rimette anche lui.
        let out = hold(&mut c, t0 + ms(1500));
        assert_eq!(intervals(&out), vec![(36.0, 100_000.0)]);
        c.on_ack(&ack(MavResult::MAV_RESULT_FAILED), t0 + ms(1550));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::Refused(MavResult::MAV_RESULT_FAILED))
        );
        assert_eq!(
            intervals(&c.tick(Some(TARGET), true, true, t0 + ms(1600))),
            vec![(36.0, 200_000.0)]
        );
    }

    #[test]
    fn follow_ups_need_their_phase_and_starts_need_rest() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        for r in [
            MotorRequest::KeepAlive,
            MotorRequest::Release,
            MotorRequest::EscDescend,
            MotorRequest::Spinning,
        ] {
            assert_eq!(ask(&mut c, r, t0), Err(CalError::NotActive));
        }
        hold(&mut c, t0);
        assert_eq!(
            ask(&mut c, MotorRequest::EscMax, t0),
            Err(CalError::Busy(Flow::Motors))
        );
        assert_eq!(
            ask(&mut c, MotorRequest::Spinning, t0),
            Err(CalError::NotActive)
        );
        // I seguiti e lo STOP non guardano i parametri.
        let unread = Err(CalError::MissingParam("MOT_PWM_MIN".to_string()));
        assert!(c
            .request(&MotorRequest::KeepAlive, &unread, TARGET, t0, wall())
            .is_ok());
        let out = c
            .request(&MotorRequest::Release, &unread, TARGET, t0, wall())
            .expect("STOP");
        assert_eq!(tests(&out), vec![STOP]);
    }

    #[test]
    fn lost_link_leaves_the_spin_unknown_until_the_board_says_so() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(200));
        c.on_link_lost(t0 + ms(1000));
        let v = c.view();
        assert_eq!(v.phase, MotorPhase::Stopped(StopReason::LinkLost));
        assert!(v.spin_unknown);
        // 1 s al timeout del comando (2 s dall'avvio), più `LOSS_MARGIN`.
        assert_eq!(v.remaining_after_loss, Some(2.0));
        assert_eq!(c.busy(), Some(Flow::Motors));
        // Niente parte senza collegamento, e la frequenza non si rimette.
        assert!(c.tick(None, false, true, t0 + ms(1100)).is_empty());
        // La scheda torna armata, non ancora riconosciuta: lo STOP parte lo
        // stesso, rimandato fino alla conferma.
        c.on_heartbeat(true, t0 + ms(6000));
        assert_eq!(
            tests(&c.tick(Some(TARGET), false, true, t0 + ms(6050))),
            vec![STOP]
        );
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        assert_eq!(
            tests(&c.tick(Some(TARGET), false, true, t0 + ms(6350))),
            vec![STOP]
        );
        // Troppo presto: l'heartbeat può essere di prima dello STOP.
        c.on_heartbeat(false, t0 + ms(6500));
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        c.on_heartbeat(false, t0 + ms(7250));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::LinkLost));
        // Confermato, ma da una scheda non ancora riconosciuta: il dubbio
        // resta, senza altri STOP, finché la scheda non è riconosciuta.
        assert!(c.view().spin_unknown);
        assert!(c.tick(Some(TARGET), false, true, t0 + ms(7300)).is_empty());
        assert_eq!(c.busy(), Some(Flow::Motors));
        assert!(c.tick(Some(TARGET), true, true, t0 + ms(7350)).is_empty());
        assert!(!c.view().spin_unknown);
        assert_eq!(c.busy(), None);

        // Torna disarmata: un heartbeat da solo non basta, lo STOP parte lo
        // stesso e la sua conferma chiude il dubbio.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_link_lost(t0 + ms(500));
        assert_eq!(c.view().remaining_after_loss, Some(2.5));
        c.on_heartbeat(false, t0 + ms(4000));
        assert!(c.view().spin_unknown);
        assert_eq!(
            tests(&c.tick(Some(TARGET), true, true, t0 + ms(4050))),
            vec![STOP]
        );
        c.on_ack(&ack(MavResult::MAV_RESULT_FAILED), t0 + ms(4100));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::LinkLost));
        assert!(!c.view().spin_unknown);
    }

    #[test]
    fn identity_in_doubt_stops_a_running_test() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        ok(&mut c, MotorRequest::KeepAlive, t0 + ms(400));
        // Nessun rinnovo verso una scheda non riconosciuta: lo STOP.
        let out = c.tick(Some(TARGET), false, true, t0 + ms(500));
        assert_eq!(tests(&out), vec![STOP]);
        c.on_heartbeat(false, t0 + ms(1700));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::LinkLost));
    }

    #[test]
    fn reset_board_change_and_restart_end_the_session() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        assert_eq!(c.stop_now(TARGET), None);
        hold(&mut c, t0);
        let stop = c.stop_now(TARGET).expect("STOP");
        assert!(is_stop(&stop));
        c.on_link_reset(t0 + ms(500));
        let v = c.view();
        assert_eq!(v.phase, MotorPhase::Stopped(StopReason::LinkReset));
        assert_eq!(v.remaining_after_loss, Some(2.5));
        assert_eq!(c.busy(), None);

        let mut c = MotorCal::default();
        hold(&mut c, t0);
        // Tre STOP al bersaglio della prova, poi niente.
        let out = c.on_board_changed(t0 + ms(1000));
        assert_eq!(tests(&out), vec![STOP; STOP_BURST]);
        assert!(out
            .iter()
            .all(|m| (long(m).target_system, long(m).target_component) == TARGET));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::BoardChanged)
        );
        assert_eq!(c.view().remaining_after_loss, Some(2.0));
        assert!(c.tick(Some(TARGET), true, true, t0 + ms(1100)).is_empty());
        // A riposo niente.
        assert!(MotorCal::default().on_board_changed(t0).is_empty());

        // Il riavvio durante lo STOP della rampa: i PWM letti restano, e lo
        // STOP parte quando la stessa scheda è riconosciuta.
        let mut c = MotorCal::default();
        ok(&mut c, MotorRequest::Ramp { letter: Letter::B }, t0);
        c.on_servo([1000, 1000, 1000, 1050, 0, 0, 0, 0], t0 + ms(100));
        ok(&mut c, MotorRequest::Spinning, t0 + ms(200));
        c.on_board_restart();
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::BoardRestarted)
        );
        assert_eq!(c.view().start_pwm[1], Some(1050));
        assert_eq!(c.busy(), Some(Flow::Motors));
        c.on_heartbeat(false, t0 + ms(5000));
        // Lo STOP parte appena c'è il collegamento, anche prima della
        // scheda riconosciuta.
        assert_eq!(
            tests(&c.tick(Some(TARGET), false, true, t0 + ms(5050))),
            vec![STOP]
        );
        assert!(c.tick(Some(TARGET), true, true, t0 + ms(5100)).is_empty());
        c.on_heartbeat(false, t0 + ms(6300));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::BoardRestarted)
        );
        assert_eq!(c.busy(), None);
        // A riposo, niente da fermare.
        let mut c = MotorCal::default();
        c.on_board_restart();
        assert_eq!(c.view().phase, MotorPhase::Idle);
    }

    #[test]
    fn the_stop_is_recognised_for_any_target() {
        assert!(is_stop(&stop_message((7, 9))));
        let zero = MotorTestCommand::new(
            Letter::A,
            Throttle::Percent(0.0),
            SequenceSeconds::new(1.0).expect("T"),
            1,
        )
        .expect("comando");
        assert!(!is_stop(&motor_command(TARGET, &zero)));
        assert!(!is_stop(&restore_rate(TARGET)));
    }

    #[test]
    fn an_old_disarmed_heartbeat_does_not_confirm_the_stop() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        // Lo STOP parte prima del primo heartbeat armato; un heartbeat
        // disarmato generato prima che la scheda trattasse l'avvio arriva
        // dopo: non conferma niente.
        ok(&mut c, MotorRequest::Stop, t0 + ms(50));
        c.on_heartbeat(false, t0 + ms(300));
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        assert_eq!(c.busy(), Some(Flow::Motors));
        // Lo STOP si è perso: si rimanda, e la prova arma la scheda.
        let sent: Vec<u64> = run(&mut c, t0, 100, 1200)
            .into_iter()
            .filter(|(_, m)| is_stop(m))
            .map(|(n, _)| n)
            .collect();
        assert_eq!(sent, vec![350, 650, 950]);
        c.on_heartbeat(true, t0 + ms(1000));
        // Un heartbeat disarmato 1,2 s dopo il primo STOP conferma.
        c.on_heartbeat(false, t0 + ms(1250));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(c.view().disarmed_after_stop);
    }

    #[test]
    fn an_armed_heartbeat_after_the_confirmation_stops_again() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        ok(&mut c, MotorRequest::Stop, t0 + ms(200));
        c.on_heartbeat(false, t0 + ms(1400));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(tests(&c.tick(Some(TARGET), true, true, t0 + ms(1450))).is_empty());
        // Di nuovo armata entro 5 s dalla conferma: la prova gira ancora.
        c.on_heartbeat(true, t0 + ms(2400));
        assert!(!c.view().disarmed_after_stop);
        assert_eq!(c.busy(), Some(Flow::Motors));
        assert_eq!(
            tests(&c.tick(Some(TARGET), true, true, t0 + ms(2450))),
            vec![STOP]
        );
        let since = t0 + ms(2450);
        assert_eq!(c.view().phase, MotorPhase::Stopping { sends: 1, since });
        c.on_heartbeat(false, t0 + ms(2900));
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        assert_eq!(
            tests(&c.tick(Some(TARGET), true, true, t0 + ms(2900))),
            vec![STOP]
        );
        // Disarmata dopo lo STOP e oltre la fine prevista più `LOSS_MARGIN`:
        // la prova è finita per forza, niente più STOP; la conferma arriva con
        // l'heartbeat dopo `STOP_CONFIRM_AFTER`.
        assert!(tests(&c.tick(Some(TARGET), true, true, t0 + ms(3300))).is_empty());
        c.on_heartbeat(false, t0 + ms(3700));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(c.view().disarmed_after_stop);
        // Oltre 5 s dalla conferma l'armato è dell'operatore.
        c.on_heartbeat(true, t0 + ms(8800));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(c.tick(Some(TARGET), true, true, t0 + ms(8850)).is_empty());
    }

    #[test]
    fn renewals_ramp_and_esc_descent_need_the_gate() {
        let t0 = Instant::now();
        // Il rinnovo non parte senza heartbeat fresco o senza le eliche
        // confermate: parte lo STOP.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        ok(&mut c, MotorRequest::KeepAlive, t0 + ms(900));
        assert_eq!(
            tests(&c.tick(Some(TARGET), true, false, t0 + ms(1000))),
            vec![STOP]
        );
        c.on_heartbeat(false, t0 + ms(2200));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::GateLost));
        // Il passo della rampa.
        let mut c = MotorCal::default();
        ok(&mut c, MotorRequest::Ramp { letter: Letter::B }, t0);
        ok(&mut c, MotorRequest::KeepAlive, t0 + ms(400));
        assert_eq!(
            tests(&c.tick(Some(TARGET), true, false, t0 + ms(500))),
            vec![STOP]
        );
        // Il passo della salita degli ESC.
        let mut c = MotorCal::default();
        ok(&mut c, MotorRequest::EscMax, t0);
        c.on_servo(esc_raw(&[Letter::A]), t0 + ms(100));
        assert_eq!(
            tests(&c.tick(Some(TARGET), true, false, t0 + ms(150))),
            vec![STOP]
        );
        // Il rinnovo degli ESC al massimo.
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(1400));
        ok(&mut c, MotorRequest::KeepAlive, t0 + ms(1400));
        assert_eq!(
            tests(&c.tick(Some(TARGET), true, false, t0 + ms(1450))),
            vec![STOP]
        );
    }

    #[test]
    fn the_time_left_counts_from_the_last_accepted_ack() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        // La scheda conta da quando riceve: l'ACK ACCEPTED a 400 ms sposta
        // la fine a 2,4 s.
        c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), t0 + ms(400));
        c.on_link_lost(t0 + ms(500));
        let left = c.view().remaining_after_loss.expect("tempo");
        assert!((left - 2.9).abs() < 1e-3, "{left}");
    }

    #[test]
    fn a_lost_link_soon_after_a_confirmation_owes_a_stop() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        ok(&mut c, MotorRequest::Stop, t0 + ms(100));
        // Conferma a 1,3 s (forse falsa, con una latenza alta), Lost a 2 s.
        c.on_heartbeat(false, t0 + ms(1300));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        c.on_link_lost(t0 + ms(2000));
        // La fase tiene il motivo dello STOP confermato.
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(c.view().spin_unknown);
        assert_eq!(c.busy(), Some(Flow::Motors));
        // Al ritorno lo STOP, senza aspettare l'identità.
        assert_eq!(
            tests(&c.tick(Some(TARGET), false, true, t0 + ms(9000))),
            vec![STOP]
        );
        // Una conferma più vecchia di `REARM_WATCH`: niente di dovuto.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        ok(&mut c, MotorRequest::Stop, t0 + ms(100));
        c.on_heartbeat(false, t0 + ms(1300));
        c.on_link_lost(t0 + ms(6400));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert_eq!(c.busy(), None);
        assert!(c.tick(Some(TARGET), false, true, t0 + ms(9000)).is_empty());
    }

    #[test]
    fn an_unsent_start_restores_the_servo_rate_it_raised() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        let before = c.clone();
        hold(&mut c, t0);
        // Il 511 a 10 Hz è partito, il comando del motore no.
        c.undo_start(before, true);
        assert_eq!(c.view().phase, MotorPhase::Idle);
        assert_eq!(
            intervals(&c.tick(Some(TARGET), true, true, t0 + ms(50))),
            intervals(&[restore_rate(TARGET)])
        );
        assert!(c.tick(Some(TARGET), true, true, t0 + ms(100)).is_empty());
        // Senza il 511 partito niente da rimettere.
        let mut c = MotorCal::default();
        let before = c.clone();
        hold(&mut c, t0);
        c.undo_start(before, false);
        assert!(c.tick(Some(TARGET), true, true, t0 + ms(50)).is_empty());
    }

    /// Le uscite 1-8 del banco con B (OUT4) a `pwm` e le altre a 1000.
    fn b_raw(pwm: u16) -> [u16; 8] {
        let mut raw = [1000; 8];
        raw[3] = pwm;
        raw
    }

    /// B tenuto al 10 %: 1100 µs con MIN 1000 e MAX 2000.
    const HOLD_B: [f32; 7] = [2.0, 0.0, 10.0, 2.0, 1.0, 1.0, 0.0];

    #[test]
    fn renewals_every_half_second_tolerate_a_lost_one() {
        // Un rinnovo perso lascia fra i due intorno meno del timeout, con
        // mezzo secondo di margine.
        let timeout = Duration::from_secs_f32(HOLD_TIMEOUT_S);
        assert!(2 * (RENEW + ms(50)) + ms(500) <= timeout);
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        let mut sent = Vec::new();
        for n in (50..=2050).step_by(50) {
            c.on_servo(b_raw(1100), t0 + ms(n - 10));
            for p in alive_tick(&mut c, t0, n) {
                sent.push((n, p));
            }
        }
        assert_eq!(
            sent,
            vec![
                (500, HOLD_B),
                (1000, HOLD_B),
                (1500, HOLD_B),
                (2000, HOLD_B)
            ]
        );
    }

    #[test]
    fn a_renewal_needs_a_fresh_accepted_ack() {
        let t0 = Instant::now();
        let no_ack = Some(StopReason::AckNotSeen);
        // Letture regolari, ACK mai arrivati dopo quello dell'avvio: i rinnovi
        // a 0,5 e 1,0 s (età 0,5 e 1,0 s), a 1,5 s (età 1,5 s) lo STOP.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        let mut sent = Vec::new();
        for n in (50..=1500).step_by(50) {
            c.on_servo(b_raw(1100), t0 + ms(n - 10));
            for p in alive_tick_raw(&mut c, t0, n) {
                sent.push((n, p));
            }
        }
        assert_eq!(sent, vec![(500, HOLD_B), (1000, HOLD_B), (1500, STOP)]);
        assert_eq!(c.pending, no_ack);
        // Senza nemmeno l'ACK dell'avvio: STOP al primo rinnovo.
        let mut c = MotorCal::default();
        ok_raw(
            &mut c,
            MotorRequest::Hold {
                letter: Letter::B,
                throttle_pct: 10.0,
            },
            t0,
        );
        c.on_servo(b_raw(1100), t0 + ms(300));
        assert_eq!(alive_run(&mut c, t0, 50, 500), vec![(500, STOP)]);
        assert_eq!(c.pending, no_ack);
        // Un ACK perso (quello del rinnovo a 1,0 s): i rinnovi continuano.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        let mut sent = Vec::new();
        for n in (50..=3000).step_by(50) {
            c.on_servo(b_raw(1100), t0 + ms(n - 10));
            let out = if n == 1000 {
                alive_tick_raw(&mut c, t0, n)
            } else {
                alive_tick(&mut c, t0, n)
            };
            sent.extend(out.into_iter().map(|p| (n, p)));
        }
        let expected: Vec<(u64, [f32; 7])> = (1..=6).map(|s| (s * 500, HOLD_B)).collect();
        assert_eq!(sent, expected);
    }

    #[test]
    fn a_hold_renewal_needs_its_output_seen_after_the_last_command() {
        let t0 = Instant::now();
        let not_seen = Some(StopReason::OutputNotSeen { letter: Letter::B });
        // Mai vista: al rinnovo lo STOP.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        assert!(alive_run(&mut c, t0, 50, 450).is_empty());
        assert_eq!(alive_tick(&mut c, t0, 500), vec![STOP]);
        assert_eq!(c.pending, not_seen);
        // Vista dopo l'avvio: il rinnovo parte. La stessa lettura, più
        // vecchia del rinnovo, non fa partire il successivo.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_servo(b_raw(1100), t0 + ms(300));
        assert_eq!(alive_run(&mut c, t0, 50, 950), vec![(500, HOLD_B)]);
        assert_eq!(alive_tick(&mut c, t0, 1000), vec![STOP]);
        assert_eq!(c.pending, not_seen);
        // Al minimo: la scheda ha chiuso la prova, un rinnovo la riavvierebbe.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_servo(b_raw(1000), t0 + ms(300));
        assert_eq!(alive_run(&mut c, t0, 50, 500), vec![(500, STOP)]);
        assert_eq!(c.pending, not_seen);
    }

    #[test]
    fn a_ramp_step_needs_the_previous_one_seen() {
        let t0 = Instant::now();
        let ramp = |pwm: f32| [1.0, 1.0, pwm, 2.0, 1.0, 1.0, 0.0];
        let mut c = MotorCal::default();
        let out = ok(&mut c, MotorRequest::Ramp { letter: Letter::A }, t0);
        assert_eq!(tests(&out), vec![ramp(1000.0)]);
        // A (OUT1) a 1000 dopo l'avvio: il passo a 1010 parte; poi A di
        // nuovo a 1000, non a 1010: STOP.
        c.on_servo([1000; 8], t0 + ms(200));
        assert_eq!(alive_run(&mut c, t0, 50, 950), vec![(500, ramp(1010.0))]);
        c.on_servo([1000; 8], t0 + ms(950));
        assert_eq!(alive_tick(&mut c, t0, 1000), vec![STOP]);
        assert_eq!(
            c.pending,
            Some(StopReason::OutputNotSeen { letter: Letter::A })
        );
    }

    #[test]
    fn a_held_test_closed_by_the_board_owes_a_stop() {
        let t0 = Instant::now();
        // ESC: i rinnovi a +0,95, +1,45 e +1,95 s persi, le letture ancora
        // al massimo; la scheda chiude la prova a +2,45 s (tutte le uscite a
        // MIN) e lo dice l'heartbeat disarmato a +2,47 s. Non è una fine:
        // lo STOP parte ed è confermato.
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(700));
        for n in (650..=2450).step_by(50) {
            c.on_servo(esc_raw(&Letter::ALL), t0 + ms(n - 10));
            alive_tick(&mut c, t0, n);
        }
        c.on_heartbeat(false, t0 + ms(2470));
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        assert_eq!(c.pending, Some(StopReason::BoardTimedOut));
        assert_eq!(alive_tick(&mut c, t0, 2500), vec![STOP]);
        c.on_heartbeat(false, t0 + ms(3700));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::BoardTimedOut)
        );
        // Un motore tenuto e la rampa, lo stesso.
        for start in [
            MotorRequest::Hold {
                letter: Letter::B,
                throttle_pct: 10.0,
            },
            MotorRequest::Ramp { letter: Letter::A },
        ] {
            let mut c = MotorCal::default();
            ok(&mut c, start, t0);
            c.on_heartbeat(true, t0 + ms(100));
            c.on_heartbeat(false, t0 + ms(400));
            assert_eq!(c.pending, Some(StopReason::BoardTimedOut));
            assert_eq!(alive_tick(&mut c, t0, 450), vec![STOP]);
        }
    }

    #[test]
    fn the_descent_waits_for_the_four_outputs_held_at_max() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        ok(&mut c, MotorRequest::EscMax, t0);
        let mut n = 0;
        for i in 1..=3 {
            n += 100;
            c.on_servo(esc_raw(&Letter::ALL[..i]), t0 + ms(n));
            n += 50;
            assert_eq!(alive_tick(&mut c, t0, n).len(), 1, "{n} ms");
        }
        // D comandata a 450 ms e vista a 550, prima della `tick` che la
        // registra: la discesa non vale ancora.
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(550));
        assert_eq!(
            ask(&mut c, MotorRequest::EscDescend, t0 + ms(560)),
            Err(CalError::NotActive)
        );
        assert!(alive_tick(&mut c, t0, 600).is_empty());
        assert_eq!(
            tests(&ok(&mut c, MotorRequest::EscDescend, t0 + ms(610))),
            vec![STOP]
        );
    }

    #[test]
    fn a_lost_link_keeps_the_outcome_of_a_confirmed_calibration() {
        let t0 = Instant::now();
        let at_min = MotorPhase::Stopped(StopReason::EscAtMin);
        let mut c = MotorCal::default();
        raise_all(&mut c, t0);
        c.on_servo(esc_raw(&Letter::ALL), t0 + ms(650));
        ok(&mut c, MotorRequest::EscDescend, t0 + ms(800));
        c.on_servo(esc_raw(&[]), t0 + ms(900));
        assert!(alive_tick(&mut c, t0, 950).is_empty());
        c.on_heartbeat(false, t0 + ms(2100));
        assert_eq!(c.view().phase, at_min);
        // Lost a +1 s dalla conferma: lo STOP è dovuto, l'esito resta.
        c.on_link_lost(t0 + ms(3100));
        assert_eq!(c.view().phase, at_min);
        assert!(c.view().spin_unknown);
        assert_eq!(
            tests(&c.tick(Some(TARGET), false, true, t0 + ms(5000))),
            vec![STOP]
        );
        c.on_heartbeat(false, t0 + ms(6300));
        assert_eq!(c.view().phase, at_min);
        c.tick(Some(TARGET), true, true, t0 + ms(6350));
        assert!(!c.view().spin_unknown);
    }

    #[test]
    fn mot_pwm_max_beyond_the_firmware_limit_is_refused() {
        let p = with(bench(), &[("MOT_PWM_MAX", 2201.0)]);
        assert_eq!(
            MotorSetup::from_params(&p),
            Err(CalError::OutOfRange(PWM_LIMITS))
        );
        let p = with(bench(), &[("MOT_PWM_MAX", 2200.0)]);
        assert!(MotorSetup::from_params(&p).is_ok());
    }

    /// L'armamento della prova lo dice il worker: dall'ACK ACCEPTED
    /// dell'avvio (anche arrivato dopo lo STOP) alla fine della sessione. Un
    /// avvio solo mandato, un avvio rifiutato, un collegamento perso o uno
    /// STOP confermato non lo danno: un armamento lì è vero.
    #[test]
    fn the_test_owns_the_arming_from_the_accepted_start_to_the_end() {
        let t0 = Instant::now();
        let start = MotorRequest::Hold {
            letter: Letter::B,
            throttle_pct: 10.0,
        };
        // Avvio mandato, ACK non ancora arrivato: l'armamento della prova
        // comincia dal primo heartbeat armato (l'avvio esige la scheda
        // disarmata) o dall'ACK.
        let mut c = MotorCal::default();
        ok_raw(&mut c, start.clone(), t0);
        assert!(!c.view().armed_by_test);
        c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), t0 + ms(30));
        assert!(c.view().armed_by_test);
        // In `Stopping` resta della prova fino alla conferma.
        ok(&mut c, MotorRequest::Stop, t0 + ms(100));
        c.on_heartbeat(true, t0 + ms(600));
        assert!(c.view().armed_by_test);
        c.on_heartbeat(false, t0 + ms(1400));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(!c.view().armed_by_test);
        // Riarmata entro `REARM_WATCH`: si torna a `Stopping`, e in ogni
        // `Stopping` l'armamento è della prova (la conferma può essere falsa,
        // o l'armato è il giro dato da un nostro STOP).
        c.on_heartbeat(true, t0 + ms(1500));
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        assert!(c.view().armed_by_test);

        // L'avvio rifiutato con la scheda armata (da altri): mai della prova.
        let mut c = MotorCal::default();
        ok_raw(&mut c, start.clone(), t0);
        c.on_heartbeat(true, t0 + ms(20));
        c.on_ack(&ack(MavResult::MAV_RESULT_FAILED), t0 + ms(30));
        assert!(!c.view().armed_by_test);

        // STOP prima dell'ACK dell'avvio: l'ACK ACCEPTED che arriva dopo è
        // quello dell'avvio, e la prova arma la scheda.
        let mut c = MotorCal::default();
        ok_raw(&mut c, start.clone(), t0);
        ok(&mut c, MotorRequest::Stop, t0 + ms(10));
        c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), t0 + ms(30));
        assert!(c.view().armed_by_test);
        // L'ACK dello STOP non lo cambia; la conferma sì.
        c.on_ack(&ack(MavResult::MAV_RESULT_ACCEPTED), t0 + ms(40));
        assert!(c.view().armed_by_test);
        c.on_heartbeat(false, t0 + ms(1300));
        assert!(!c.view().armed_by_test);

        // Collegamento perso con la prova armata: non si sa, e un armamento al
        // ritorno non si attribuisce alla prova.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        assert!(c.view().armed_by_test);
        c.on_link_lost(t0 + ms(500));
        assert!(c.view().spin_unknown);
        assert!(!c.view().armed_by_test);
        c.on_heartbeat(true, t0 + ms(900));
        assert!(!c.view().armed_by_test);
        // Lo STOP dovuto al ritorno è un `Stopping`: l'armamento è della prova.
        assert_eq!(
            tests(&c.tick(Some(TARGET), false, true, t0 + ms(950))),
            vec![STOP]
        );
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        assert!(c.view().armed_by_test);

        // Lo stesso dopo un riavvio con la prova in corso.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_board_restart();
        assert!(!c.view().armed_by_test);
        assert_eq!(
            tests(&c.tick(Some(TARGET), false, true, t0 + ms(800))),
            vec![STOP]
        );
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        assert!(c.view().armed_by_test);
        c.on_heartbeat(false, t0 + ms(2100));
        assert!(!c.view().armed_by_test);
    }

    /// Un ACK dell'avvio perso: il primo heartbeat armato della sessione,
    /// partita con la scheda disarmata, dice l'armamento della prova.
    #[test]
    fn a_lost_start_ack_still_gives_the_arming_to_the_test() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        c.on_heartbeat(false, t0);
        ok_raw(
            &mut c,
            MotorRequest::Hold {
                letter: Letter::B,
                throttle_pct: 10.0,
            },
            t0 + ms(10),
        );
        assert!(!c.view().armed_by_test);
        c.on_heartbeat(true, t0 + ms(400));
        assert!(c.view().armed_by_test);
        ok(&mut c, MotorRequest::Stop, t0 + ms(450));
        c.on_heartbeat(false, t0 + ms(1700));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(!c.view().armed_by_test);
    }

    /// La fine prevista conta dall'ultimo comando mandato, non dall'ultimo
    /// ACK: rinnovi con l'ACK perso allungano il timeout della scheda, e gli
    /// STOP continuano fino a quel timeout più `LOSS_MARGIN` anche con un
    /// disarmo visto (che può essere di un heartbeat vecchio).
    #[test]
    fn the_expected_end_counts_from_the_last_command_sent() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        let mut renewals = Vec::new();
        for n in (50..=1050).step_by(50) {
            c.on_servo(b_raw(1100), t0 + ms(n - 10));
            renewals.extend(alive_tick_raw(&mut c, t0, n).into_iter().map(|p| (n, p)));
        }
        assert_eq!(renewals, vec![(500, HOLD_B), (1000, HOLD_B)]);
        ok(&mut c, MotorRequest::Stop, t0 + ms(1100));
        c.on_heartbeat(false, t0 + ms(1300));
        let sent: Vec<u64> = run(&mut c, t0, 1150, 5000)
            .into_iter()
            .filter(|(_, m)| is_stop(m))
            .map(|(n, _)| n)
            .collect();
        // Ultimo rinnovo a 1,0 s, timeout 2 s, margine 1 s: STOP fino a 4 s
        // escluso (contando dall'ACK a t0 si fermerebbero a 3 s).
        assert_eq!(sent.last(), Some(&3800), "{sent:?}");
    }

    /// Riarmata da altri prima del disarmo che conferma lo STOP: gli STOP
    /// continuano finché la scheda può avere ancora la prova (`deadline` più
    /// `LOSS_MARGIN`), poi la sessione finisce `RearmedByOther`, senza altri
    /// STOP e senza restare occupata.
    #[test]
    fn a_board_rearmed_by_others_closes_the_stop_in_bounded_time() {
        let t0 = Instant::now();
        let mut c = MotorCal::default();
        // Hold: ACK a t0, fine prevista t0 + 2 s, chiusa per forza a t0 + 3 s.
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        ok(&mut c, MotorRequest::Stop, t0 + ms(200));
        // Disarmata prima di `STOP_CONFIRM_AFTER` (niente conferma), poi armata
        // di nuovo dal radiocomando.
        c.on_heartbeat(false, t0 + ms(700));
        c.on_heartbeat(true, t0 + ms(1000));
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        let sent: Vec<u64> = run(&mut c, t0, 1000, 4000)
            .into_iter()
            .filter(|(_, m)| is_stop(m))
            .map(|(n, _)| n)
            .collect();
        assert_eq!(sent.last(), Some(&2800), "{sent:?}");
        // Un heartbeat armato troppo vicino all'ultimo STOP può essere il giro
        // armato dato dal nostro STOP: non decide.
        c.on_heartbeat(true, t0 + ms(3500));
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));
        c.on_heartbeat(true, t0 + ms(4100));
        assert_eq!(
            c.view().phase,
            MotorPhase::Stopped(StopReason::RearmedByOther)
        );
        assert_eq!(c.busy(), None);
        assert!(!c.view().armed_by_test);
        // Gli heartbeat armati dopo non la riaprono.
        c.on_heartbeat(true, t0 + ms(4200));
        assert!(run(&mut c, t0, 4200, 6000).iter().all(|(_, m)| !is_stop(m)));

        // A prova finita per forza e disarmata: la conferma, senza altri STOP.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        ok(&mut c, MotorRequest::Stop, t0 + ms(200));
        c.on_heartbeat(false, t0 + ms(700));
        c.on_heartbeat(true, t0 + ms(1000));
        run(&mut c, t0, 1000, 3200);
        c.on_heartbeat(false, t0 + ms(4100));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));

        // Senza un disarmo visto la scheda può avere ancora la prova: gli STOP
        // continuano anche oltre la fine prevista.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        ok(&mut c, MotorRequest::Stop, t0 + ms(200));
        c.on_heartbeat(true, t0 + ms(3500));
        assert!(run(&mut c, t0, 3500, 4000).iter().any(|(_, m)| is_stop(m)));
        assert!(matches!(c.view().phase, MotorPhase::Stopping { .. }));

        // Uno STOP confermato e la scheda riarmata dopo che la prova è chiusa
        // per forza: niente `Stopping` di nuovo, l'esito resta.
        let mut c = MotorCal::default();
        hold(&mut c, t0);
        c.on_heartbeat(true, t0 + ms(100));
        ok(&mut c, MotorRequest::Stop, t0 + ms(200));
        c.on_heartbeat(false, t0 + ms(1500));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        c.on_heartbeat(true, t0 + ms(3100));
        assert_eq!(c.view().phase, MotorPhase::Stopped(StopReason::User));
        assert!(run(&mut c, t0, 3100, 4000).iter().all(|(_, m)| !is_stop(m)));
    }
}
