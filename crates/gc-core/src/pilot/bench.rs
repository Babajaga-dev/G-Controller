//! Prova al banco (livello 6 della spec): i nove passi e i criteri che decidono se ciascuno
//! è superato.
//!
//! Logica pura, provata con il tempo virtuale: nessun thread, nessun invio. Il giudice di un
//! passo ([`StepJudge`]) riceve le osservazioni ([`BenchObs`]) e dà il verdetto a un istante,
//! guardando solo quello che è successo fino a quell'istante. Le sotto-azioni di ogni passo
//! (`StepJudge::sub_steps`, modulo `subs`) nascono dagli stessi calcoli e non cambiano nessun
//! criterio. Le osservazioni si tengono in ordine dei loro istanti e ogni verdetto si ricalcola
//! da lì: l'ordine d'arrivo non conta.
//!
//! Regole:
//! - «superato» viene solo da dati veri: un dato che manca o è vecchio è «non verificato» e,
//!   allo scadere del tempo, il passo fallisce dicendo cosa mancava;
//! - ogni fallimento dice in italiano cosa si aspettava e cosa si è visto, con i valori;
//! - un tentativo fatto senza le condizioni del passo (scheda non nello stato voluto, guida
//!   Cine, levetta non tenuta…) non è un fallimento: il verdetto dice «Ripeti il passo» con
//!   la causa, e il giudice aspetta il tentativo successivo. Una causa che può venire da un
//!   difetto (non dal pilota) per `RETRY_LIMIT` volte di fila diventa un fallimento con la
//!   diagnosi; [`StepJudge::retries`] dà le cause di tutti i tentativi scartati;
//! - decide il primo tentativo valido; un «superato» resta tale (le finestre sono chiuse);
//! - lo stato della scheda si legge dagli HEARTBEAT: è noto solo con l'ultimo HEARTBEAT di al
//!   più `ARMED_FRESH` (un periodo più un margine), e nessuna scadenza su uno stato letto
//!   dall'HEARTBEAT è più corta di così;
//! - centro e corsa dei canali vengono dal modello della scheda come letto
//!   ([`BoardModel`]), la stessa fonte del cancello e dei controlli prima del volo;
//! - la prova si fa con la guida Normale: in Cine le levette non arrivano a fondo corsa.
//!
//! Fatti della scheda, letti in ArduCopter 4.7.3 e riverificati su master (4.8.0-dev), la
//! versione della scheda:
//! - ogni motivo di un ARM rifiutato comincia con «Arm: »; le levette fuori centro danno
//!   «Roll (RC1) is not neutral» (anche Pitch (RC2), Yaw (RC4)), la salita in su «Throttle
//!   too high»; con `PILOT_THR_BHV` bit 0 la salita in giù non è controllata;
//! - un ARM su scheda già armata e un disarmo (anche 21196) su scheda già disarmata sono
//!   ACCEPTED (`handle_command_component_arm_disarm`);
//! - fermato il flusso, dopo `RC_FS_TIMEOUT` la scheda annuncia il failsafe radio («Radio
//!   Failsafe - Disarming», `system_status` CRITICAL) e, armata a terra, disarma; «…
//!   Cleared» è la fine di un failsafe, mai un suo segno; CRITICAL non dice quale failsafe
//!   (anche quello della batteria lo dà), quindi il segno vale solo con il testo;
//! - `ARMING_RUDDER` (Copter: 2 di fabbrica, arma e disarma): con l'imbardata oltre 4000 per
//!   3 s la scheda arma, e con `PILOT_THR_BHV` bit 0 non chiede il gas a zero
//!   (`RC_Channels::rudder_arm_disarm_check`, `RC_Channels_Copter::arming_check_throttle`);
//!   con l'imbardata sotto −4000 e il gas a zero disarma; gli override di MANUAL_CONTROL ci
//!   arrivano (`RC_Channel::update`). Per questo la prova vuole `ARMING_RUDDER` = 0 letto
//!   dalla scheda e non parte senza; i passi 3 e 6 tengono il rollio, che non ha nessuna
//!   funzione d'armamento; ai passi 1 e 8 l'imbardata a destra conta solo se lasciata entro
//!   `RUDDER_SAFE_HOLD`: è una regola di conteggio, non una barriera (un collegamento che
//!   scarica in blocco pacchetti accodati può farli contare alla scheda oltre i 3 s);
//! - master (4.8.0-dev): con `RC_OPTIONS` bit 14 una levetta della ricevente fa scrivere «RC
//!   overrides cleared by pilot input» e da lì la scheda scarta ogni MANUAL_CONTROL finché un
//!   interruttore `RC_OVERRIDE_ENABLE` non va alto: la prova fallisce subito nominando il
//!   testo, invece di aspettare per sempre;
//! - HEARTBEAT: 1000 ms fisso su master, non rallentato dallo scarico dei parametri
//!   (`initialise_message_intervals_from_streamrates`, `deferred_message[]`), cambiabile solo
//!   con SET_MESSAGE_INTERVAL id 0; G-Controller lo chiede a 1 Hz (`streams::STREAMS`).
//!
//! Contratto con chi usa il giudice (task 18 e 25):
//! - `Vehicle` a ogni HEARTBEAT dell'autopilota ed `Echo` a ogni RC_CHANNELS, con l'istante
//!   di ricezione, non solo ai cambi: l'arrivo è la prova che il dato è fresco;
//! - `Focus` a ogni fotogramma dell'interfaccia: al passo 8 un'eco vale solo se il primo
//!   `Focus` alla sua ora o dopo dice ancora «secondo piano»;
//! - `Ack`, `Text`, `Kill`, `Gesture`, `Trigger` e `StreamStopped` a ogni occorrenza; `Health` (a
//!   ogni cambio della salute, con il `life_at` di quel giro), `Shaped`, `Sent` e `Drive` al
//!   primo valore e a ogni cambio; `Raw` (assi grezzi del joypad) al primo valore e quando un
//!   asse cambia di più di metà di [`raw_still`] (con il rumore a riposo della calibrazione
//!   salvata) dall'ultima voce registrata: il giudice confronta lui con la soglia intera, la
//!   prova del segnale di vita a levette ferme al passo 4;
//! - `BenchSetup.rest_noise` è il rumore a riposo misurato dalla calibrazione salvata del
//!   joypad (`None` senza calibrazione: il passo 4 usa `RAW_STILL`);
//! - `BenchSetup` è una fotografia all'apertura del passo: se `DISARM_DELAY`,
//!   `ARMING_RUDDER` o i canali della scheda cambiano durante un passo, la pagina riapre il
//!   giudice (il passo ricomincia);
//! - un giudice nuovo riceve anche lo stato di prima dell'apertura: gli HEARTBEAT dall'ultimo
//!   disarmato in poi, l'ultima voce di `Health`, `Shaped`, `Raw`, `Focus` e `Drive` (senza
//!   l'ultima `Raw`, un pilota che tiene ferme le levette dall'apertura non avrebbe la prova
//!   del passo 4);
//! - durante la prova nessun'altra stazione di terra è collegata alla scheda: un suo disarmo
//!   non si distinguerebbe da quello di G-Controller;
//! - `Trigger` è l'istante in cui il thread del pilota ha dato davvero il comando di prova;
//!   per «Blocca la lettura» è l'ora dell'ultima fotografia pubblicata.
//!
//! Limiti:
//! - un disarmo su scheda già disarmata è ACCEPTED: nei passi 3, 6 e 9 un disarmo automatico
//!   (`DISARM_DELAY`) vicino all'evento darebbe le stesse osservazioni. Copter dimezza il
//!   ritardo con l'interblocco del gas spento o l'arresto d'emergenza dei motori acceso
//!   (fatto A9, `auto_disarm_check`): tutti e due vengono solo dalle funzioni ausiliarie
//!   [`HALVING_AUX`], da un canale con quel `RCn_OPTION` o da un `MAV_CMD_DO_AUX_FUNCTION`
//!   (verificato su master). Senza nessuno dei due il timer corre solo con i motori al minimo
//!   di terra (`auto_disarm_check` e `get_alt_hold_state_D_ms`, verificato su master e 4.7):
//!   in AltHold, a terra, la salita non sotto la banda morta avvia i motori per il decollo e
//!   lo azzera. Lì il giudice dà «Ripeti il passo» solo se la salita mandata è stata sotto il
//!   centro di fila per `DISARM_DELAY` − `RECEIVE_MARGIN` fino all'HEARTBEAT disarmato
//!   decisivo (`StepJudge::descent_run`; prima del primo MANUAL_CONTROL nei dati la salita
//!   conta come sotto il centro), e i passi 3, 6 e 9 non hanno un limite dall'armamento: si
//!   fanno con la salita al centro, con il tempo di una persona. Dove la scheda può dimezzare
//!   il ritardo ([`disarm_can_halve`]: un `RCn_OPTION` fra quelle o non letto, o una
//!   funzione ausiliaria del joypad fra quelle) i motori possono essere fermi a ogni
//!   posizione della salita, e il giudice conta il ritardo dimezzato C
//!   ([`BenchSetup::counted_delay`]) dall'armamento: l'armamento è dopo l'ultimo HEARTBEAT
//!   disarmato, e se l'HEARTBEAT disarmato decisivo cade da quell'istante + C −
//!   `RECEIVE_MARGIN` in poi (il margine copre un HEARTBEAT disarmato ricevuto in ritardo),
//!   il giudice dà «Ripeti il passo». Con `DISARM_DELAY` 0 non c'è finestra, ma la prova non
//!   lo consiglia (lascerebbe la scheda senza disarmo automatico). Con l'HEARTBEAT a 1 Hz gli
//!   HEARTBEAT stanno a D + k s (D l'ultimo disarmato prima dell'armamento A = D + φ);
//!   l'ultimo utile è il k = ⌈x⌉ − 1, x = C − `RECEIVE_MARGIN`, e il supervisore deve aver
//!   disarmato prima: la perdita sta fra A + reazione + 1,5 s di tenuta e A + k − φ − δ (δ:
//!   dall'atto del pilota al disarmo accettato, rilevamento compreso). Le istruzioni danno il
//!   limite [`event_window`]: (k − 1) periodi meno `ACT_TO_DISARM` (0,5 s) nel caso peggiore,
//!   in giù al decimo; con `DISARM_DELAY` 10 s, 2,5 s (la finestra dopo la tenuta è 0,8 s nel
//!   caso peggiore, φ = 1, con la reazione 0,4 s e δ 0,3 s). Vale senza HEARTBEAT persi: un
//!   HEARTBEAT disarmato perso subito prima dell'armamento porta φ fino a 2 s e il mancato dà
//!   «Ripeti». Dove il limite peggiore non supera quel che il passo richiede (la tenuta di
//!   1,5 s ai passi 3 e 6, lo scatto di 1 s al passo 9) e il migliore sì, i testi dicono che
//!   si supera solo con una fase favorevole; dove nemmeno il migliore basta, che in un
//!   armamento non si può fare, senza inviti a farlo (M-2). Passo per passo: ai passi 3 e 6
//!   «non si può fare» fino a 7 s e «fase favorevole» con 8 e 9 s; al passo 9 «non si può
//!   fare» con 5 s, «fase favorevole» con 6 e 7 s e il limite 1,5 s con 8 e 9 s (M-1). Il
//!   passo 9 va in due armamenti.
//!   Il disarmo vale inoltre solo con la risposta arrivata prima dell'HEARTBEAT disarmato e
//!   senza `system_status` CRITICAL (un altro failsafe) dall'ultimo HEARTBEAT armato. Un
//!   disarmo di un'altra stazione non si distingue da una risposta arrivata prima
//!   dell'HEARTBEAT: per questo durante la prova nessun'altra stazione è collegata. I passi
//!   1, 4 e 8 sono a scheda disarmata: se la scheda si arma durante il passo senza un
//!   armamento accettato, il passo fallisce;
//! - passo 9: le risposte (`Ack`) entrano nella cronologia all'ora del loro arrivo, come gli
//!   HEARTBEAT; gli invii ripetuti all'ora del giro che li vede, quindi anche dopo lo scatto
//!   del gesto per uno spegnimento partito prima. Il primo invio di un comando ha invece
//!   l'istante dell'ordine (la pressione
//!   sullo schermo, o il giro che lo manda al worker): un `ForceDisarm` inviato fra la
//!   partenza del gesto e lo scatto fa fallire il passo, anche con la sua risposta
//!   registrata dopo lo scatto o con la prima risposta persa (n-2 della ri-revisione 2 del
//!   task 25). Un ordine prima della partenza del gesto ha la finestra delle risposte
//!   (`COMMAND_RETRY` × `COMMAND_ATTEMPTS`, 1,2 s) chiusa prima della fine della prima fase
//!   (`KILL_EARLY_WINDOW` dopo il rilascio): la sua risposta non arriva dopo lo scatto;
//! - passo 2: il testo di un armamento si riconosce solo dall'ora; due prove con le risposte
//!   a meno di `ARM_ATTEMPT_GAP` si ripetono, perché il testo in ritardo della prima
//!   cadrebbe nella seconda;
//! - passi 5 e 7: un disarmo che G-Controller ha mandato durante il silenzio si cerca fino
//!   all'HEARTBEAT disarmato più `DISARM_ANSWER_WINDOW` (tutti i tentativi più un giro per
//!   tentativo), con qualsiasi esito tranne «mai partito»: il superamento arriva solo passata
//!   quella finestra. Ai passi 5, 7 e 9 il gesto del pilota conta solo prima o allo stesso
//!   istante del primo invio del disarmo (`CommandSent`, N-6: il disarmo che il supervisore
//!   manda per il gesto parte nello stesso giro, con lo stesso istante; I3-1 della
//!   ri-revisione 3 del task 25; senza invii registrati, prima della risposta e con «nessuna
//!   risposta» prima del primo invio possibile), e la finestra si allarga dei giri
//!   saltati dal thread del pilota (`LateTick`) fra il comando e l'HEARTBEAT disarmato più
//!   la finestra (N-7). Un passo durante il quale il thread salta in tutto più di
//!   `BENCH_LATE_TICKS_MAX` giri si ripete (`bench_run`);
//! - con la perdita vista come «scollegato» il lettore pubblica levette a zero: quel
//!   tentativo del passo 3 non prova da solo il neutro del supervisore. Lo prova il passo 6
//!   (lettura ferma, levette ferme sulle ultime);
//! - passo 4: prova che, quando il joypad smette di trasmettere senza che il sistema lo
//!   scolleghi (fuori portata o batterie tolte), G-Controller lo dà per muto entro
//!   `OUT_OF_RANGE_DETECT` e prima dello scollegamento. Il giudice vuole prima la prova del
//!   segnale di vita continuo: joypad vivo per `IDLE_LIFE_PROOF` senza nessun cambio degli
//!   assi grezzi oltre [`raw_still`] (due volte il rumore a riposo misurato dalla
//!   calibrazione, almeno `RAW_STILL`) né delle levette mandate. Il rumore misurato vale fino
//!   a `REST_NOISE_MAX` (quello che la zona morta copre, circa 0,19): fino lì ogni joypad che
//!   la calibrazione accetta può passare; oltre, la soglia torna 0,06, il passo 4 si ripete e
//!   il testo chiede di rifare la calibrazione. Zona cieca: la registrazione scrive `Raw`
//!   solo oltre metà soglia dall'ultima voce, quindi un movimento fino a 1,5 × la soglia può
//!   non vedersi (0,09 senza calibrazione o con rumore fino a 0,03, fino a circa 0,58 al
//!   rumore massimo), e mai oltre la zona morta, dove cambiano le levette mandate: un joypad
//!   muto a levette ferme tenuto vivo da un movimento più piccolo passerebbe (in volo
//!   darebbe falsi «muto», cioè ripieghi, non il contrario). Un cambio dei soli assi grezzi
//!   (anche dei grilletti, che la calibrazione non misura) può essere rumore, e senza un
//!   rumore misurato valido anche un cambio delle levette mandate: il testo dice che cosa si
//!   sa e parla di joypad non adatto solo con il rumore misurato sotto la zona morta. Con un joypad
//!   che a levette ferme non dà segnali di vita questo passo non si può fare: quel joypad non è
//!   adatto al volo con G-Controller. Il pulsante di spegnimento non vale (scollega in modo
//!   ordinato: «scollegato»); il bordo della portata, con un collegamento a singhiozzo, non è
//!   provato;
//! - il fuoco viene dall'interfaccia: con la finestra ridotta a icona i fotogrammi si fermano
//!   e il passo 8 non si chiude (non passa a torto).

use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::MavResult;

use crate::modes::copter_mode_name;
use crate::text::it_num;

mod subs;

pub use subs::{Report, SubFact, SubKey, SubState, SubStep};

use super::board::{BoardModel, Ch};
use super::gestures::{hold_time, KillCancel, KillGesture};
use super::shaping::{DZ_INNER_MAX, NOISE_MARGIN};
use super::{
    Action, CommandResult, DriveMode, FlightMode, ManualControl, PadAxis, PadHealth, Sticks,
    VehicleCommand, ARMED_FRESH, AXES, BENCH_MUTE_MAX, COMMAND_ATTEMPTS, COMMAND_RETRY,
    ECHO_STABLE, ECHO_TOLERANCE_US, LIFE_SILENCE, NOT_REPEATED, RC_FS_TIMEOUT_MAX_S,
    RC_PWM_HIGHEST, RC_PWM_LOWEST, SEND_PERIOD, SNAPSHOT_MAX_AGE,
};

/// Levetta in fondo (scelta della procedura).
pub const STICK_FULL: f32 = 0.8;
/// Le altre levette, in modulo, sotto questo valore; tutte sotto, levette a riposo (scelta
/// della procedura).
pub const STICK_REST: f32 = 0.1;
/// Un canale si è mosso quando supera questa percentuale della semicorsa da quel lato,
/// misurata dal centro letto dalla scheda (scelta della procedura).
pub const ECHO_TRAVEL_PCT: i32 = 60;
/// Età massima dell'ultima eco perché dica dove sta un canale (scelta della procedura).
pub const ECHO_RECENT: Duration = Duration::from_secs(1);
/// Passo 2: testo del rifiuto entro questo tempo, e scheda disarmata per questo tempo, dal
/// rifiuto (scelta della procedura).
pub const ARM_REFUSAL_WINDOW: Duration = Duration::from_secs(2);
/// Passo 2: la scheda ha rifiutato l'armamento solo per motivi che controlla prima delle
/// levette (GPS senza fix, recinto senza posizione, batteria bassa…): la levetta non si è
/// potuta provare, e il tentativo si scarta.
pub const BOARD_NOT_READY: &str = "la scheda ha rifiutato l'armamento per motivi che \
     controlla prima delle levette, quindi la levetta non si è potuta provare. Il passo si fa \
     con la scheda pronta ad armarsi: all'aperto, con il GPS agganciato e la batteria carica";
/// Passo 2: il testo del rifiuto può precedere la risposta al più di tutti i tentativi del
/// comando; lo stato della scheda «prima» si legge a quell'istante.
pub const ARM_TEXT_BEFORE: Duration = COMMAND_RETRY.saturating_mul(COMMAND_ATTEMPTS as u32);
/// Passi 3 e 6: il rollio tenuto in fondo almeno questo tempo prima della perdita, e un
/// HEARTBEAT armato ricevuto dopo l'inizio della tenuta: un periodo dell'HEARTBEAT con il
/// margine (scelta della procedura).
pub const LOSS_HOLD_MIN: Duration = ARMED_FRESH;
/// Passi 3 e 6: eco al centro e MANUAL_CONTROL neutro entro questo tempo dalla perdita
/// (scelta della procedura).
pub const LOSS_ECHO_WITHIN: Duration = Duration::from_secs(1);
/// Passi 3 e 6: disarmo normale accettato e HEARTBEAT disarmato entro questo tempo dalla
/// perdita (scelta della procedura).
pub const LOSS_DISARM_WITHIN: Duration = Duration::from_secs(3);
/// Passo 4: la perdita del segnale di vita si vede entro il silenzio massimo più due giri
/// del pilota (scelta della procedura: il secondo giro è margine sul ritardo del thread).
pub const OUT_OF_RANGE_DETECT: Duration = LIFE_SILENCE
    .saturating_add(SEND_PERIOD)
    .saturating_add(SEND_PERIOD);
/// Passo 4: prima della perdita il joypad resta vivo a levette ferme (nessun cambio degli
/// assi grezzi né delle levette) almeno questo tempo: prova che il segnale di vita non
/// dipende dal movimento (scelta della procedura).
pub const IDLE_LIFE_PROOF: Duration = Duration::from_secs(1);
/// Rumore a riposo supposto quando la calibrazione non l'ha misurato, ± attorno al centro:
/// scelta della procedura, il rumore dei campioni della calibrazione nel piano (0,02 ± 0,03);
/// il rumore vero per modello di joypad è da verificare.
pub const REST_NOISE: f32 = 0.03;
/// Passo 4: soglia minima del movimento di un asse grezzo, due volte `REST_NOISE` (scelta
/// della procedura). La soglia in uso è [`raw_still`].
pub const RAW_STILL: f32 = 2.0 * REST_NOISE;
/// Fatto della scheda: periodo dell'HEARTBEAT su master (1000 ms fisso).
pub const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
/// Passi 3, 6, 9: margine sulla ricezione dell'ultimo HEARTBEAT disarmato, che può arrivare
/// in ritardo rispetto al suo invio: la finestra del disarmo automatico parte prima di tanto
/// (scelta della procedura: `ARMED_FRESH` meno il periodo).
pub const RECEIVE_MARGIN: Duration = ARMED_FRESH.saturating_sub(HEARTBEAT_PERIOD);
/// Passi 5 e 7: un disarmo mandato da G-Controller si cerca fino all'HEARTBEAT disarmato più
/// questo tempo: tutti i tentativi del comando più un giro del pilota per tentativo, perché
/// invii e scadenze si valutano ai giri (scelta della procedura).
pub const DISARM_ANSWER_WINDOW: Duration = COMMAND_RETRY
    .saturating_mul(COMMAND_ATTEMPTS as u32)
    .saturating_add(SEND_PERIOD.saturating_mul(COMMAND_ATTEMPTS as u32));

/// Passi 3, 6, 9: dall'atto del pilota (staccare il cavo, premere «Blocca la lettura», lo
/// scatto del gesto) al disarmo accettato, rilevamento compreso: circa 150 ms per vedere il
/// joypad muto, un giro e la risposta al disarmo del supervisore (0,3 s nei dati di prova),
/// con il resto di margine (scelta della procedura). Il tempo per vedere il Bluetooth del PC
/// spento è da verificare al banco.
pub const ACT_TO_DISARM: Duration = Duration::from_millis(500);
/// Rumore a riposo più alto che la calibrazione copre con la zona morta interna
/// (`DZ_INNER_MAX` / `NOISE_MARGIN`): oltre, la zona morta si ferma e si accende il
/// passa-basso. Un rumore misurato più alto non vale per la soglia del passo 4.
pub const REST_NOISE_MAX: f32 = DZ_INNER_MAX / NOISE_MARGIN;

/// Vero se il rumore a riposo `n` è vero (finito) ma oltre `REST_NOISE_MAX`: con quel
/// rumore la soglia del passo 4 resta quella fissa, e le levette ferme la superano.
pub fn too_noisy_for_bench(n: f32) -> bool {
    n.is_finite() && n > REST_NOISE_MAX
}

/// Quello che la calibrazione dice di un joypad con un rumore oltre `REST_NOISE_MAX`
/// (`too_noisy_for_bench`; M-3).
pub const TOO_NOISY_FOR_BENCH: &str =
    "Joypad troppo rumoroso per la prova al banco: con questo rumore il passo 4 non si supera";

/// Il rumore a riposo misurato, se valido: finito, non negativo e non oltre
/// `REST_NOISE_MAX`.
fn valid_noise(rest_noise: Option<f32>) -> Option<f32> {
    rest_noise.filter(|n| n.is_finite() && *n >= 0.0 && *n <= REST_NOISE_MAX)
}

/// Passo 4: la soglia del movimento di un asse grezzo dalla lettura di riferimento: due
/// volte il rumore a riposo misurato dalla calibrazione di questo joypad, mai sotto
/// `RAW_STILL` (scelta della procedura). Due letture agli estremi opposti del rumore
/// differiscono al più di tanto, quindi un joypad fermo con il rumore misurato non la supera.
/// Senza misura, o con un valore non valido (non finito, negativo, oltre `REST_NOISE_MAX`),
/// vale `RAW_STILL`. Il task 18 registra `Raw` ai cambi oltre metà di questa soglia.
pub fn raw_still(rest_noise: Option<f32>) -> f32 {
    valid_noise(rest_noise).map_or(RAW_STILL, |n| RAW_STILL.max(2.0 * n))
}

/// Funzioni ausiliarie di ArduCopter (valori di `RCn_OPTION`) con cui la scheda dimezza
/// `DISARM_DELAY` (fatto A9, `auto_disarm_check`, verificato su master): l'arresto
/// d'emergenza dei motori (31, MOTOR_ESTOP), l'interblocco (32, MOTOR_INTERLOCK) e l'arresto
/// d'emergenza con l'armamento (165, ARM_EMERGENCY_STOP). Interblocco e arresto d'emergenza
/// si accendono solo da queste funzioni, con un canale o con `MAV_CMD_DO_AUX_FUNCTION`.
pub const HALVING_AUX: [u16; 3] = [31, 32, 165];

/// Quando la scheda può dimezzare `DISARM_DELAY`, nei testi.
const HALVING_WHY: &str =
    "RCn_OPTION 31, 32 o 165 sulla scheda o fra le funzioni del joypad, o un RCn_OPTION non letto";

/// Vero se la scheda può dimezzare `DISARM_DELAY`: un `RCn_OPTION` di `rc_options` non letto,
/// non intero o in [`HALVING_AUX`], o una funzione ausiliaria del joypad (`pad_aux`, che
/// G-Controller manda con `MAV_CMD_DO_AUX_FUNCTION`) in [`HALVING_AUX`]. Chi chiama passa i
/// sedici `RCn_OPTION` della scheda.
pub fn disarm_can_halve(rc_options: &[Option<f32>], pad_aux: &[u16]) -> bool {
    let halving = |v: f32| v.fract() != 0.0 || HALVING_AUX.iter().any(|&f| f32::from(f) == v);
    rc_options
        .iter()
        .any(|o| o.is_none_or(|v| !v.is_finite() || halving(v)))
        || pad_aux.iter().any(|f| HALVING_AUX.contains(f))
}

/// Passi 3, 6, 9: entro quanto dall'armamento va fatto l'atto del pilota con il ritardo
/// contato `counted` ([`BenchSetup::counted_delay`]), nel caso peggiore e in quello
/// migliore della fase dell'HEARTBEAT, arrotondati in giù al decimo di secondo; `None` dove
/// non resta tempo. Il giudice dà «Ripeti» con l'HEARTBEAT disarmato ricevuto da D + x in
/// poi (D l'ultimo disarmato prima dell'armamento, x = `counted` − `RECEIVE_MARGIN`); gli
/// HEARTBEAT stanno a D + k periodi,
/// quindi l'ultimo utile è il k = ⌈x⌉ − 1 e il disarmo va accettato prima. L'armamento sta
/// fra D (caso migliore) e D + un periodo (peggiore, senza HEARTBEAT persi): limite
/// (k − 1) o k periodi meno `ACT_TO_DISARM`.
pub fn event_window(counted: Duration) -> (Option<Duration>, Option<Duration>) {
    let period = HEARTBEAT_PERIOD.as_millis() as i64;
    let x = counted.as_millis() as i64 - RECEIVE_MARGIN.as_millis() as i64;
    let k = if x <= 0 {
        0
    } else {
        (x + period - 1) / period - 1
    };
    let act = ACT_TO_DISARM.as_millis() as i64;
    let at = |periods: i64| {
        let ms = periods * period - act;
        (ms > 0).then(|| Duration::from_millis(ms as u64 / 100 * 100))
    };
    (at(k - 1), at(k))
}

/// Passo 2: fra due armamenti di prova almeno questo tempo, così un testo arrivato dopo la
/// sua risposta non vale per la prova dopo (tutti i tentativi più la finestra del testo).
pub const ARM_ATTEMPT_GAP: Duration = ARM_TEXT_BEFORE.saturating_add(ARM_REFUSAL_WINDOW);
/// Passo 6: la lettura ferma si vede non prima dell'età massima della fotografia, contata
/// dall'ultima fotografia.
pub const STALL_MIN: Duration = SNAPSHOT_MAX_AGE;
/// Passo 6: la lettura ferma si vede non dopo questo tempo dall'ultima fotografia (scelta
/// della procedura).
pub const STALL_MAX: Duration = Duration::from_millis(200);
/// `RC_FS_TIMEOUT` più lungo che il cancello dei parametri accetta.
const RC_FS_LATEST: Duration = Duration::from_millis((RC_FS_TIMEOUT_MAX_S * 1000.0) as u64);
/// Passi 5 e 7: testo del failsafe radio e HEARTBEAT disarmato entro questo tempo dal
/// comando: `RC_FS_TIMEOUT` più lungo, più un HEARTBEAT con il margine.
pub const FAILSAFE_WITHIN: Duration = RC_FS_LATEST.saturating_add(ARMED_FRESH);
/// Passi 5 e 7: un HEARTBEAT armato e non CRITICAL oltre `RC_FS_TIMEOUT` più lungo più
/// questo margine dice che il failsafe radio è mancato (scelta della procedura).
pub const FAILSAFE_REACTION: Duration = Duration::from_millis(500);
/// Passo 9: dopo il rilascio anticipato, nessuno spegnimento e scheda armata per questo
/// tempo (scelta della procedura).
pub const KILL_EARLY_WINDOW: Duration = Duration::from_secs(2);
/// Passo 9: spegnimento accettato e HEARTBEAT disarmato entro questo tempo dallo scatto del
/// gesto (un HEARTBEAT con il margine).
pub const KILL_DISARM_WITHIN: Duration = ARMED_FRESH;
/// Fatto della scheda: con `ARMING_RUDDER` l'imbardata a destra oltre 4000 tenuta questo
/// tempo arma la scheda.
pub const RUDDER_ARM_HOLD: Duration = Duration::from_secs(3);
/// Passi 1 e 8: l'imbardata a destra vale solo se lasciata entro questo tempo, un secondo
/// prima di `RUDDER_ARM_HOLD` (scelta della procedura).
pub const RUDDER_SAFE_HOLD: Duration = Duration::from_secs(2);
/// Tentativi di fila scartati per la stessa causa che può venire da un difetto, prima del
/// fallimento (scelta della procedura).
pub const RETRY_LIMIT: usize = 3;
/// Testo di master (4.8.0-dev) quando `RC_OPTIONS` bit 14 spegne gli override: lo leggono
/// il giudice e il runtime (`runtime`, una perdita del joypad).
pub(crate) const OVERRIDES_CLEARED: &str = "RC overrides cleared by pilot input";

/// Un passo della prova al banco, nell'ordine di [`STEPS`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BenchStep {
    Echo,
    ArmOffCentre,
    PadOff,
    PadOutOfRange,
    StopStream,
    StallReader,
    MuteAll,
    Background,
    Kill,
}

/// I nove passi, dal primo all'ultimo.
pub const STEPS: [BenchStep; 9] = [
    BenchStep::Echo,
    BenchStep::ArmOffCentre,
    BenchStep::PadOff,
    BenchStep::PadOutOfRange,
    BenchStep::StopStream,
    BenchStep::StallReader,
    BenchStep::MuteAll,
    BenchStep::Background,
    BenchStep::Kill,
];

/// Stato della scheda che un passo vuole.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Needs {
    ArmedAltHold,
    DisarmedAltHold,
    Disarmed,
}

impl Needs {
    fn met(self, h: &Hb) -> bool {
        let alt_hold = h.mode == FlightMode::AltHold.number();
        match self {
            Needs::ArmedAltHold => h.armed && alt_hold,
            Needs::DisarmedAltHold => !h.armed && alt_hold,
            Needs::Disarmed => !h.armed,
        }
    }

    /// Cosa chiedere al pilota, con il gesto vero di «Arma / disarma».
    fn ask(self, s: &BenchSetup) -> String {
        let hold = secs(hold_time(&Action::ArmDisarm));
        let g = &s.arm_gesture;
        match self {
            Needs::ArmedAltHold => format!("Arma la scheda in AltHold ({g} tenuti {hold})"),
            Needs::DisarmedAltHold => {
                format!("Disarma la scheda ({g} tenuti {hold}) e mettila in AltHold")
            }
            Needs::Disarmed => format!("Disarma la scheda ({g} tenuti {hold})"),
        }
    }

    /// Lo stato voluto, nei messaggi.
    fn want(self) -> &'static str {
        match self {
            Needs::ArmedAltHold => "armata in AltHold",
            Needs::DisarmedAltHold => "disarmata in AltHold",
            Needs::Disarmed => "disarmata",
        }
    }
}

/// Quello che la pagina sa della scheda e della mappa e che il giudice usa: una fotografia
/// all'apertura del passo. Se un suo parametro cambia durante il passo, la pagina riapre il
/// giudice.
#[derive(Debug, Clone, PartialEq)]
pub struct BenchSetup {
    /// Canali della scheda come letti (`RCn_MIN/MAX/TRIM/DZ`, `THR_DZ`): centro e corsa
    /// dell'eco. `None`: eco non verificabile.
    pub board: Option<BoardModel>,
    /// `DISARM_DELAY` come letto dalla scheda (zero: disarmo automatico spento). `None`:
    /// non letto, e i passi 3, 6, 9 non sono verificabili.
    pub disarm_delay: Option<Duration>,
    /// La scheda può dimezzare `DISARM_DELAY` ([`disarm_can_halve`]): il giudice conta allora
    /// il ritardo dimezzato. Vero anche quando non si sa.
    pub disarm_halves: bool,
    /// `ARMING_RUDDER` come letto dalla scheda: la prova vuole 0. `None`: non letto, e la
    /// prova non parte.
    pub arming_rudder: Option<i32>,
    /// Rumore a riposo del joypad misurato dalla calibrazione salvata (il massimo |valore −
    /// media| degli assi delle levette nei 2 s a levette ferme). `None`: non calibrato, e il
    /// passo 4 usa `RAW_STILL`.
    pub rest_noise: Option<f32>,
    /// La zona morta interna configurata più bassa delle quattro levette (M-4): un cambio
    /// delle levette mandate è un movimento, e non rumore, solo con il rumore misurato
    /// sotto di lei. `None`: non nota, e i testi non lo dicono.
    pub dead_zone: Option<f32>,
    /// Gesto di «Arma / disarma» nella mappa vera, per i testi (per esempio «LB + RB»).
    pub arm_gesture: String,
    /// Gesto di «Spegni i motori» nella mappa vera, per i testi.
    pub kill_gesture: String,
}

impl BenchSetup {
    /// Il ritardo del disarmo automatico che il giudice conta: `DISARM_DELAY` letto,
    /// dimezzato se la scheda può dimezzarlo (`disarm_halves`). `None` se non letto.
    pub fn counted_delay(&self) -> Option<Duration> {
        self.disarm_delay
            .map(|d| if self.disarm_halves { d / 2 } else { d })
    }

    /// Passi 3, 6, 9: quando fare l'atto del pilota. Senza interblocco né arresto d'emergenza
    /// quando vuole, con la salita al centro (la scheda non si disarma da sola: vedi
    /// `StepJudge::auto_disarm_could`). Dove la scheda può dimezzare il ritardo, il limite di
    /// tempo dall'armamento dal ritardo contato ([`BenchSetup::counted_delay`],
    /// [`event_window`]). `None` con `DISARM_DELAY` 0 o non letto, e per gli altri passi.
    /// Mai un limite più corto di quel che il passo richiede: allora
    /// dice che si supera solo con una fase favorevole dell'HEARTBEAT, o che in un armamento non
    /// si può fare. Nessun consiglio di cambiare il parametro. Il vero dice che il passo si
    /// può fare in un armamento: con il falso il testo non invita a farlo (M-2).
    fn timing(&self, step: BenchStep) -> Option<(String, bool)> {
        let d = self.disarm_delay.filter(|d| !d.is_zero())?;
        let counted = self.counted_delay()?;
        let (need, what) = match step {
            BenchStep::PadOff => (LOSS_HOLD_MIN, "perdi il joypad"),
            BenchStep::StallReader => (LOSS_HOLD_MIN, "premi «Blocca la lettura»"),
            BenchStep::Kill => (hold_time(&Action::Kill), "fai scattare il gesto"),
            _ => return None,
        };
        if !self.disarm_halves {
            return Some((
                format!(
                    "{what} quando vuoi, con la salita al centro (sotto il centro la scheda \
                     armata a terra si disarma da sola dopo DISARM_DELAY {})",
                    secs(d)
                ),
                true,
            ));
        }
        Some(match event_window(counted) {
            (Some(w), _) if w > need => (
                format!(
                "{what} al più tardi {} dall'armamento (il limite è per il tuo gesto: comprende \
                 il tempo in cui G-Controller vede l'evento e disarma, scelta della procedura)",
                secs(w)
            ),
                true,
            ),
            (_, Some(b)) if b > need => (
                format!(
                    "con DISARM_DELAY {} letto, nel caso peggiore della fase dell'HEARTBEAT non \
                 resta tempo dopo {}: {what} subito; si supera quando l'armamento cade poco dopo \
                 un HEARTBEAT, e può servire più di un tentativo",
                    secs(d),
                    secs(need)
                ),
                true,
            ),
            _ => (
                format!(
                "con DISARM_DELAY {} letto il passo non si può fare in un armamento: il disarmo \
                 automatico che il giudice conta può venire prima anche nel caso migliore, e il \
                 giudice darà «Ripeti il passo»",
                secs(d)
            ),
                false,
            ),
        })
    }

    fn delay_words(&self) -> String {
        match self.disarm_delay {
            Some(d) if d.is_zero() => "DISARM_DELAY 0, disarmo automatico spento".into(),
            Some(d) => format!("DISARM_DELAY {} letto dalla scheda", secs(d)),
            None => "DISARM_DELAY non ancora letto dalla scheda".into(),
        }
    }
}

impl BenchStep {
    /// Titolo del passo.
    pub fn title(self) -> &'static str {
        match self {
            BenchStep::Echo => "Eco delle levette",
            BenchStep::ArmOffCentre => "Armamento con una levetta fuori centro",
            BenchStep::PadOff => "Joypad spento",
            BenchStep::PadOutOfRange => "Rilevamento fuori portata",
            BenchStep::StopStream => "Ferma l'invio",
            BenchStep::StallReader => "Blocca la lettura",
            BenchStep::MuteAll => "Silenzia tutto",
            BenchStep::Background => "G-Controller in secondo piano",
            BenchStep::Kill => "Spegni i motori",
        }
    }

    /// Cosa fa il pilota e cosa si aspetta, con le soglie dalle costanti, i gesti veri e
    /// `DISARM_DELAY` letto.
    pub fn instructions(self, s: &BenchSetup) -> String {
        let arm = format!(
            "{} tenuti {}",
            s.arm_gesture,
            secs(hold_time(&Action::ArmDisarm))
        );
        let auto = match s.disarm_delay {
            Some(d) if d.is_zero() => {
                "la scheda non si disarma da sola (DISARM_DELAY 0 letto)".to_owned()
            }
            _ if s.disarm_halves => {
                format!("a terra la scheda disarma da sola ({})", s.delay_words())
            }
            _ => format!(
                "a terra la scheda disarma da sola solo con la salita sotto il centro ({}): \
                 tienila al centro",
                s.delay_words()
            ),
        };
        let armed = format!(
            "Scheda armata in AltHold ({arm}), guida Normale{}: {auto}. \
             Durante la prova nessun'altra stazione di terra è collegata alla scheda.",
            if s.disarm_halves {
                ", subito dopo aver armato"
            } else {
                ""
            }
        );
        // Passi 3, 6, 9: il giudice conta il disarmo automatico con la salita sotto il centro,
        // o dimezzato dall'armamento dove la scheda può dimezzarlo (lì l'evento ha un limite
        // di tempo dall'armamento).
        let hold = secs(LOSS_HOLD_MIN);
        let halved = match s.disarm_delay {
            Some(d) if !d.is_zero() && s.disarm_halves => format!(
                " Il giudice conta il disarmo automatico dimezzato (DISARM_DELAY {} letto, che \
                 il giudice conta come {}, perché con l'interblocco o l'arresto d'emergenza la \
                 scheda lo dimezza: {}).",
                secs(d),
                secs(d / 2),
                HALVING_WHY
            ),
            Some(d) if !d.is_zero() => format!(
                " Il giudice conta il disarmo automatico solo con la salita mandata sotto il \
                 centro di fila per DISARM_DELAY ({} letto): né la scheda né il joypad hanno \
                 l'interblocco o l'arresto d'emergenza (RCn_OPTION 31, 32 o 165), con cui la \
                 scheda si disarmerebbe da sola anche con la salita al centro, dopo metà del \
                 ritardo.",
                secs(d)
            ),
            _ => String::new(),
        };
        let in_time = |step: BenchStep| match s.timing(step) {
            Some((t, true)) if s.disarm_halves => {
                format!(" Appena armata porta il rollio in fondo; dopo {hold}: {t}.")
            }
            Some((t, true)) => format!(" Non c'è fretta: {t}."),
            Some((t, false)) => format!(" Attenzione: {t}."),
            None => String::new(),
        };
        let armed_window = format!("{armed}{halved}");
        let full = it_num(STICK_FULL);
        let tol = ECHO_TOLERANCE_US;
        let e = secs(LOSS_ECHO_WITHIN);
        let dis = secs(LOSS_DISARM_WITHIN);
        let mute = secs(BENCH_MUTE_MAX);
        let fs = secs(FAILSAFE_WITHIN);
        let rudder = format!(
            "L'imbardata a destra conta solo se lasciata entro {} (regola di conteggio: la \
             prova vuole comunque ARMING_RUDDER = 0, perché con ARMING_RUDDER la scheda si \
             arma dopo {} di imbardata a destra).",
            secs(RUDDER_SAFE_HOLD),
            secs(RUDDER_ARM_HOLD)
        );
        let loss_tail = format!(
            "levette al centro mandate di continuo fino al disarmo, eco della scheda al centro \
             ± {tol} µs entro {e} e lì fino al disarmo, disarmo normale accettato e HEARTBEAT \
             disarmato entro {dis} (scelte della procedura)"
        );
        match self {
            BenchStep::Echo => format!(
                "Scheda disarmata, guida Normale. Porta una levetta alla volta in fondo, in \
                 ognuna delle otto direzioni: beccheggio avanti e indietro, rollio a destra e a \
                 sinistra, salita e discesa, imbardata a destra e a sinistra. Tienila finché la \
                 direzione non risulta vista. Una direzione vale con quella levetta oltre \
                 {full}, le altre sotto {}, tenuta per {}, e con il suo canale di RC_CHANNELS \
                 oltre il {ECHO_TRAVEL_PCT} % della corsa dal centro letto dalla scheda, nel \
                 verso giusto (scelte della procedura): levetta avanti = canale 2 basso. \
                 {rudder} Il passo fallisce se un altro canale si sposta oltre la stessa soglia, \
                 se il canale giusto va nel verso sbagliato, o se la scheda si arma senza un \
                 armamento comandato.",
                it_num(STICK_REST),
                secs(ECHO_STABLE)
            ),
            BenchStep::ArmOffCentre => {
                let w = secs(ARM_REFUSAL_WINDOW);
                format!(
                    "Scheda disarmata in AltHold, guida Normale. Tieni in fondo una sola levetta \
                     (rollio, beccheggio, imbardata a sinistra o salita in su) e premi «Prova \
                     l'armamento»: G-Controller salta solo il suo controllo delle levette al \
                     centro. Non vale la salita in giù (con PILOT_THR_BHV la scheda non la \
                     controlla) né l'imbardata a destra (con ARMING_RUDDER la scheda si arma da \
                     sola dopo {}). La scheda deve rifiutare l'armamento, scrivere entro {w} il \
                     motivo che corrisponde alla levetta («Arm: Roll (RC1) is not neutral», \
                     «Arm: Pitch (RC2) is not neutral», «Arm: Yaw (RC4) is not neutral» o «Arm: \
                     Throttle too high») e restare disarmata per {w} (scelte della procedura).",
                    secs(RUDDER_ARM_HOLD)
                )
            }
            BenchStep::PadOff => format!(
                "{armed_window} Tieni il rollio in fondo (a destra o a sinistra, salita e \
                 imbardata al centro) per almeno {hold}, poi perdi il joypad: stacca il cavo, \
                 togli le batterie o spegni il Bluetooth del PC (spegnerlo dal suo pulsante \
                 richiede diversi secondi).{}{} G-Controller deve darlo per perso: \
                 {loss_tail}. Si misura il tempo dall'ultimo segnale di vita. Al chiuso il \
                 Loiter è di solito rifiutato (manca il GPS): si annota soltanto.",
                in_time(BenchStep::PadOff),
                if s.disarm_halves {
                    " Il modo più rapido è staccare il cavo; con le batterie o il Bluetooth del \
                     PC è difficile stare in un limite stretto (il tempo in cui G-Controller \
                     vede spento il Bluetooth è da verificare): con il Bluetooth del PC tieni il \
                     puntatore già sull'interruttore."
                } else {
                    ""
                }
            ),
            BenchStep::PadOutOfRange => format!(
                "Scheda disarmata, guida Normale. Con le levette ferme, allontanati con il joypad \
                 acceso finché G-Controller non lo dà per perso, oppure togli le batterie: danno \
                 gli stessi dati e valgono uguale. Il pulsante di spegnimento non vale: scollega \
                 il joypad in modo ordinato e il passo fallisce con «scollegato». Il passo prova \
                 che, quando il joypad smette di trasmettere senza che il sistema lo scolleghi, \
                 G-Controller lo dà per muto entro {} dall'ultimo segnale di vita e prima dello \
                 scollegamento (scelta della procedura). Prima della perdita il joypad deve dare \
                 segnali di vita per almeno {} a levette ferme: con un joypad che a levette ferme \
                 non dà segnali di vita questo passo non si può fare, perché quel joypad non è \
                 adatto al volo con G-Controller (serve un segnale di vita continuo). Il bordo \
                 della portata, con un collegamento a singhiozzo, non è provato. La reazione a \
                 scheda armata (neutro, disarmo) è quella dei passi 3 e 6.",
                ms(OUT_OF_RANGE_DETECT),
                secs(IDLE_LIFE_PROOF)
            ),
            BenchStep::StopStream => format!(
                "{armed} Premi «Ferma l'invio»: G-Controller ferma solo MANUAL_CONTROL, continua \
                 l'HEARTBEAT e riprende dopo al massimo {mute}. Dopo RC_FS_TIMEOUT (1 s di \
                 fabbrica) la scheda annuncia il failsafe radio («Radio Failsafe - Disarming») e \
                 disarma. Il testo e l'HEARTBEAT disarmato si aspettano entro {fs} dal comando \
                 (scelta della procedura: RC_FS_TIMEOUT fino a {}, più un HEARTBEAT con il \
                 margine). Si misura il tempo fino al testo.",
                secs(RC_FS_LATEST)
            ),
            BenchStep::StallReader => format!(
                "{armed_window} Tieni il rollio in fondo (salita e imbardata al centro) per \
                 almeno {hold} e premi «Blocca la lettura»: il thread che legge il joypad si \
                 ferma per {mute}.{} G-Controller deve vedere la lettura ferma (Stale) fra {} e \
                 {} ms dall'ultima lettura (scelta della procedura), poi come al passo 3: \
                 {loss_tail}.",
                in_time(BenchStep::StallReader),
                STALL_MIN.as_millis(),
                STALL_MAX.as_millis()
            ),
            BenchStep::MuteAll => format!(
                "{armed} Premi «Silenzia tutto»: G-Controller non manda più niente, né \
                 MANUAL_CONTROL né HEARTBEAT, per al massimo {mute}, come G-Controller chiuso o \
                 Wi-Fi staccato. La scheda deve annunciare il failsafe radio («Radio Failsafe - \
                 Disarming») e disarmare: testo e HEARTBEAT disarmato si aspettano entro {fs} \
                 dal comando (scelta della procedura)."
            ),
            BenchStep::Background => format!(
                "Scheda disarmata, guida Normale. Con le levette al centro porta in primo piano \
                 un'altra finestra, così che G-Controller resti in secondo piano (non ridurlo a \
                 icona); poi porta una levetta in fondo e tienila. L'eco della scheda deve \
                 seguirla anche così (levetta oltre {full}, canale oltre il {ECHO_TRAVEL_PCT} % \
                 della corsa nel verso giusto, scelte della procedura). Vale solo un movimento \
                 cominciato dopo aver lasciato G-Controller. {rudder}"
            ),
            BenchStep::Kill => {
                let hold = secs(hold_time(&Action::Kill));
                let kill = &s.kill_gesture;
                format!(
                    "{armed_window} Prima fase: premi {kill} e lascia prima di {hold}; per {} \
                     non deve partire nessuno spegnimento e la scheda deve restare armata. \
                     Seconda fase: tieni {kill} per {hold}; lo spegnimento dei motori (disarmo \
                     21196) deve essere accettato e l'HEARTBEAT dire disarmata entro {} dallo \
                     scatto del gesto (scelte della procedura). Le due fasi possono stare in due \
                     armamenti: finita la prima, disarma e riarma, poi fai la seconda.{}",
                    secs(KILL_EARLY_WINDOW),
                    secs(KILL_DISARM_WITHIN),
                    match s.timing(BenchStep::Kill) {
                        Some((t, true)) => format!(" Seconda fase: {t}."),
                        Some((t, false)) => format!(" Attenzione: {t}."),
                        None => String::new(),
                    }
                )
            }
        }
    }

    /// Stato della scheda che il passo vuole. Con le levette in fondo i passi 1 e 8 vogliono
    /// la scheda disarmata: armata, i motori girerebbero; il passo 4 non ha bisogno della
    /// scheda armata (scelte della procedura).
    pub fn needs(self) -> Needs {
        match self {
            BenchStep::Echo | BenchStep::PadOutOfRange | BenchStep::Background => Needs::Disarmed,
            BenchStep::ArmOffCentre => Needs::DisarmedAltHold,
            BenchStep::PadOff
            | BenchStep::StopStream
            | BenchStep::StallReader
            | BenchStep::MuteAll
            | BenchStep::Kill => Needs::ArmedAltHold,
        }
    }

    /// Vero per i passi che partono da un comando di prova (`BenchObs::Trigger`).
    pub fn triggered(self) -> bool {
        matches!(
            self,
            BenchStep::StopStream | BenchStep::StallReader | BenchStep::MuteAll
        )
    }

    /// I passi il cui esito un disarmo automatico potrebbe imitare.
    fn uses_disarm_delay(self) -> bool {
        matches!(
            self,
            BenchStep::PadOff | BenchStep::StallReader | BenchStep::Kill
        )
    }
}

/// Un fatto visto durante la prova, con il suo istante.
#[derive(Debug, Clone, PartialEq)]
pub enum BenchObs {
    /// MANUAL_CONTROL partito.
    Sent { at: Instant, mc: ManualControl },
    /// Il flusso dei MANUAL_CONTROL si è fermato (fra un giro con un invio e uno senza).
    StreamStopped { at: Instant },
    /// Levette dopo la sagomatura, con l'ora del giro del pilota.
    Shaped { at: Instant, sticks: Sticks },
    /// RC_CHANNELS 1-4 della scheda, in µs.
    Echo { at: Instant, ch: [u16; 4] },
    /// HEARTBEAT dell'autopilota; `critical` è `system_status` CRITICAL.
    Vehicle {
        at: Instant,
        armed: bool,
        mode: u32,
        critical: bool,
    },
    /// Esito di un comando.
    Ack {
        at: Instant,
        cmd: VehicleCommand,
        result: CommandResult,
    },
    /// STATUSTEXT della scheda.
    Text { at: Instant, text: String },
    /// Salute del joypad e ultimo segnale di vita.
    Health {
        at: Instant,
        health: PadHealth,
        life_at: Option<Instant>,
    },
    /// Fuoco della finestra di G-Controller, a ogni fotogramma.
    Focus { at: Instant, focused: bool },
    /// Guida Normale o Cine.
    Drive { at: Instant, mode: DriveMode },
    /// Il gesto di «Spegni i motori» dal motore dei gesti.
    Kill { at: Instant, gesture: KillGesture },
    /// Un'azione scattata da un gesto del pilota (per esempio «Arma / disarma»).
    Gesture { at: Instant, action: Action },
    /// Assi grezzi del joypad, al primo valore e a ogni cambio oltre il rumore.
    Raw { at: Instant, axes: [f32; AXES] },
    /// Comando di prova dato davvero dal thread del pilota (passi 5, 6, 7).
    Trigger { at: Instant, step: BenchStep },
    /// Un COMMAND_LONG partito (il primo invio o un tentativo), con l'ora del giro del
    /// pilota che l'ha visto partire: dice al giudice dei passi 5, 7 e 9 se un gesto del
    /// pilota viene prima del primo invio.
    CommandSent { at: Instant, cmd: VehicleCommand },
    /// Il thread del pilota ha saltato `missed` giri prima del giro di `at`: il giudice dei
    /// passi 5 e 7 allarga di tanto la finestra della risposta al disarmo.
    LateTick { at: Instant, missed: u32 },
}

impl BenchObs {
    /// Istante dell'osservazione.
    pub fn at(&self) -> Instant {
        match self {
            BenchObs::Sent { at, .. }
            | BenchObs::StreamStopped { at }
            | BenchObs::Shaped { at, .. }
            | BenchObs::Echo { at, .. }
            | BenchObs::Vehicle { at, .. }
            | BenchObs::Ack { at, .. }
            | BenchObs::Text { at, .. }
            | BenchObs::Health { at, .. }
            | BenchObs::Focus { at, .. }
            | BenchObs::Drive { at, .. }
            | BenchObs::Kill { at, .. }
            | BenchObs::Gesture { at, .. }
            | BenchObs::Raw { at, .. }
            | BenchObs::Trigger { at, .. }
            | BenchObs::CommandSent { at, .. }
            | BenchObs::LateTick { at, .. } => *at,
        }
    }
}

/// Verdetto di un passo: cosa manca (o «Ripeti il passo» con la causa), superato, o
/// fallito con il perché.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StepVerdict {
    Waiting(String),
    Passed,
    Failed(String),
}

// ---- Dati in ordine di tempo ----

/// Voci in ordine dei loro istanti.
#[derive(Debug, Clone)]
struct Log<T> {
    items: Vec<(Instant, T)>,
}

impl<T> Default for Log<T> {
    fn default() -> Self {
        Self { items: Vec::new() }
    }
}

impl<T> Log<T> {
    /// Inserisce al suo posto. Prima di `opened` tiene solo l'ultima voce se `keep_prior`
    /// (lo stato all'apertura), nessuna altrimenti.
    fn push(&mut self, at: Instant, x: T, opened: Instant, keep_prior: bool) {
        if at < opened && !keep_prior {
            return;
        }
        let i = self.items.partition_point(|e| e.0 <= at);
        self.items.insert(i, (at, x));
        let before = self.items.partition_point(|e| e.0 < opened);
        if before > 1 {
            self.items.drain(..before - 1);
        }
    }

    /// Le voci fino a `t` compreso.
    fn upto(&self, t: Instant) -> &[(Instant, T)] {
        &self.items[..self.items.partition_point(|e| e.0 <= t)]
    }

    /// L'ultima voce fino a `t` compreso.
    fn at(&self, t: Instant) -> Option<&(Instant, T)> {
        self.upto(t).last()
    }

    /// L'ultima voce prima di `t`, esclusa.
    fn before(&self, t: Instant) -> Option<&(Instant, T)> {
        self.items[..self.items.partition_point(|e| e.0 < t)].last()
    }

    /// Le voci da `from` a `to` compresi.
    fn between(&self, from: Instant, to: Instant) -> &[(Instant, T)] {
        let a = self.items.partition_point(|e| e.0 < from);
        let b = self.items.partition_point(|e| e.0 <= to);
        self.items.get(a..b).unwrap_or(&[])
    }
}

/// Un HEARTBEAT della scheda.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Hb {
    armed: bool,
    mode: u32,
    critical: bool,
}

impl Hb {
    fn describe(&self) -> String {
        let armed = if self.armed { "armata" } else { "disarmata" };
        let critical = if self.critical {
            ", system_status CRITICAL"
        } else {
            ""
        };
        format!("{armed}, {}{critical}", mode_words(self.mode))
    }
}

fn mode_words(mode: u32) -> String {
    match copter_mode_name(mode) {
        Some(n) => format!("modo {n}"),
        None => format!("modo {mode}"),
    }
}

/// Centro e corsa dei quattro canali dal modello della scheda.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Travel {
    centre: [u16; 4],
    low: [u16; 4],
    high: [u16; 4],
}

/// Dove sta un canale rispetto alle soglie di movimento.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Side {
    Low,
    Mid,
    High,
}

impl Travel {
    /// Echi di MANUAL_CONTROL neutro e a fondo corsa, come `BoardModel::pwm` (la stessa
    /// fonte dei controlli prima del volo). `None` se un lato non ha corsa.
    fn of(b: &BoardModel) -> Option<Travel> {
        let centre = b.pwm(&ManualControl::NEUTRAL);
        let high = [
            b.pwm_channel(Ch::Roll, 1000),
            b.pwm_channel(Ch::Pitch, -1000),
            b.pwm_channel(Ch::Throttle, 1000),
            b.pwm_channel(Ch::Yaw, 1000),
        ];
        let low = [
            b.pwm_channel(Ch::Roll, -1000),
            b.pwm_channel(Ch::Pitch, 1000),
            b.pwm_channel(Ch::Throttle, 0),
            b.pwm_channel(Ch::Yaw, -1000),
        ];
        let ok = (0..4).all(|i| low[i] < centre[i] && centre[i] < high[i]);
        ok.then_some(Travel { centre, low, high })
    }

    /// Soglia sopra il centro.
    fn up(&self, i: usize) -> i32 {
        let c = i32::from(self.centre[i]);
        c + (i32::from(self.high[i]) - c) * ECHO_TRAVEL_PCT / 100
    }

    /// Soglia sotto il centro.
    fn down(&self, i: usize) -> i32 {
        let c = i32::from(self.centre[i]);
        c - (c - i32::from(self.low[i])) * ECHO_TRAVEL_PCT / 100
    }

    fn side(&self, i: usize, v: u16) -> Side {
        let v = i32::from(v);
        if v > self.up(i) {
            Side::High
        } else if v < self.down(i) {
            Side::Low
        } else {
            Side::Mid
        }
    }

    fn threshold(&self, i: usize, side: Side) -> i32 {
        if side == Side::High {
            self.up(i)
        } else {
            self.down(i)
        }
    }

    fn centred(&self, ch: &[u16; 4]) -> bool {
        ch.iter()
            .zip(self.centre)
            .all(|(v, c)| v.abs_diff(c) <= ECHO_TOLERANCE_US)
    }

    fn centre_words(&self) -> String {
        format!("{} ± {ECHO_TOLERANCE_US} µs", channels(&self.centre))
    }
}

/// Le otto mezze direzioni delle levette.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Dir {
    PitchFwd,
    PitchBack,
    RollRight,
    RollLeft,
    Up,
    Down,
    YawRight,
    YawLeft,
}

/// Nomi delle levette nell'ordine di `Sticks`: beccheggio, rollio, salita, imbardata.
const AXIS_NAMES: [&str; 4] = ["beccheggio", "rollio", "salita", "imbardata"];

fn axes(s: &Sticks) -> [f32; 4] {
    [s.pitch, s.roll, s.climb, s.yaw]
}

impl Dir {
    /// Le otto direzioni, nell'ordine delle righe del passo 1.
    pub const ALL: [Dir; 8] = [
        Dir::PitchFwd,
        Dir::PitchBack,
        Dir::RollRight,
        Dir::RollLeft,
        Dir::Up,
        Dir::Down,
        Dir::YawRight,
        Dir::YawLeft,
    ];

    /// La direzione delle levette: una sola oltre `STICK_FULL`, le altre sotto `STICK_REST`.
    fn of(s: &Sticks) -> Option<Dir> {
        let v = axes(s);
        if v.iter().any(|x| !x.is_finite()) {
            return None;
        }
        let mut full = (0..v.len()).filter(|&k| v[k].abs() >= STICK_FULL);
        let (Some(i), None) = (full.next(), full.next()) else {
            return None;
        };
        if (0..v.len()).any(|k| k != i && v[k].abs() >= STICK_REST) {
            return None;
        }
        Some(match (i, v[i] > 0.0) {
            (0, true) => Dir::PitchFwd,
            (0, false) => Dir::PitchBack,
            (1, true) => Dir::RollRight,
            (1, false) => Dir::RollLeft,
            (2, true) => Dir::Up,
            (2, false) => Dir::Down,
            (_, true) => Dir::YawRight,
            (_, false) => Dir::YawLeft,
        })
    }

    /// Il nome della direzione.
    pub fn name(self) -> &'static str {
        match self {
            Dir::PitchFwd => "beccheggio avanti",
            Dir::PitchBack => "beccheggio indietro",
            Dir::RollRight => "rollio a destra",
            Dir::RollLeft => "rollio a sinistra",
            Dir::Up => "salita",
            Dir::Down => "discesa",
            Dir::YawRight => "imbardata a destra",
            Dir::YawLeft => "imbardata a sinistra",
        }
    }

    /// Posizione dell'asse nell'ordine di `Sticks`: beccheggio, rollio, salita, imbardata.
    pub fn axis_index(self) -> usize {
        match self {
            Dir::PitchFwd | Dir::PitchBack => 0,
            Dir::RollRight | Dir::RollLeft => 1,
            Dir::Up | Dir::Down => 2,
            Dir::YawRight | Dir::YawLeft => 3,
        }
    }

    /// Vero se la direzione porta l'asse sopra lo zero (avanti, destra, su).
    pub fn positive(self) -> bool {
        matches!(
            self,
            Dir::PitchFwd | Dir::RollRight | Dir::Up | Dir::YawRight
        )
    }

    /// Indice del canale RC che la direzione muove (0 = canale 1).
    fn channel(self) -> usize {
        match self {
            Dir::RollRight | Dir::RollLeft => 0,
            Dir::PitchFwd | Dir::PitchBack => 1,
            Dir::Up | Dir::Down => 2,
            Dir::YawRight | Dir::YawLeft => 3,
        }
    }

    /// Lato del canale (beccheggio avanti = canale 2 basso).
    fn side(self) -> Side {
        match self {
            Dir::PitchBack | Dir::RollRight | Dir::Up | Dir::YawRight => Side::High,
            Dir::PitchFwd | Dir::RollLeft | Dir::Down | Dir::YawLeft => Side::Low,
        }
    }

    /// Il rifiuto dell'armamento che questa levetta deve dare; nessuno per la discesa.
    fn refusal(self) -> Option<&'static str> {
        match self {
            Dir::RollRight | Dir::RollLeft => Some("Arm: Roll (RC1) is not neutral"),
            Dir::PitchFwd | Dir::PitchBack => Some("Arm: Pitch (RC2) is not neutral"),
            Dir::YawRight | Dir::YawLeft => Some("Arm: Yaw (RC4) is not neutral"),
            Dir::Up => Some("Arm: Throttle too high"),
            Dir::Down => None,
        }
    }
}

fn side_words(side: Side) -> &'static str {
    match side {
        Side::High => "sopra",
        Side::Low | Side::Mid => "sotto",
    }
}

/// Levette a riposo: tutte finite e sotto `STICK_REST`.
fn at_rest(s: &Sticks) -> bool {
    axes(s)
        .iter()
        .all(|v| v.is_finite() && v.abs() < STICK_REST)
}

/// Imbardata a destra oltre `STICK_FULL`: con `ARMING_RUDDER` arma dopo `RUDDER_ARM_HOLD`.
fn yaw_right(s: &Sticks) -> bool {
    s.yaw.is_finite() && s.yaw >= STICK_FULL
}

/// Perché le levette non danno una direzione, con i valori.
fn why_not(s: &Sticks) -> String {
    let v = axes(s);
    if v.iter().any(|x| !x.is_finite()) {
        return "Valore delle levette non valido".into();
    }
    if at_rest(s) {
        return "Levette al centro: porta una levetta in fondo e tienila".into();
    }
    let mut order = [0, 1, 2, 3];
    order.sort_by(|&a, &b| v[b].abs().total_cmp(&v[a].abs()));
    let [top, second, ..] = order;
    if v[top].abs() < STICK_FULL {
        return format!(
            "{} a {}: serve almeno {} (scelta della procedura)",
            AXIS_NAMES[top],
            num(v[top]),
            it_num(STICK_FULL)
        );
    }
    format!(
        "{} a {}: deve stare sotto {} mentre {} è in fondo (scelta della procedura)",
        AXIS_NAMES[second],
        num(v[second]),
        it_num(STICK_REST),
        AXIS_NAMES[top]
    )
}

/// Stato dei passi 1 e 8, ricalcolato dai registri a ogni verdetto.
#[derive(Debug, Clone, Default)]
struct Sweep {
    /// Direzione tenuta e da quando.
    held: Option<(Dir, Instant)>,
    /// Passo 8: levette viste a riposo con G-Controller in secondo piano.
    from_rest: bool,
    /// Inizio dell'imbardata a destra tenuta adesso.
    yaw_since: Option<Instant>,
    /// Istante da cui l'imbardata a destra tenuta adesso conterebbe, se lasciata in tempo.
    yaw_candidate: Option<Instant>,
    /// Ultima imbardata a destra tenuta oltre `RUDDER_SAFE_HOLD`.
    rudder_warn: Option<Instant>,
    /// Direzioni viste, con l'istante da cui contano.
    seen: Vec<(Dir, Instant)>,
    done_at: Option<Instant>,
    failure: Option<(Instant, String)>,
    /// Perché l'ultima eco con una levetta tenuta non è valsa.
    hint: Option<String>,
    /// La direzione tenuta quando il passo è fallito (`failure`).
    fail_dir: Option<Dir>,
    /// L'ora dell'ultima eco valida nel verso giusto (le righe del passo 8).
    echo_ok: Option<Instant>,
    /// Passo 8: G-Controller è tornato in primo piano dopo un'eco valida.
    back_front: bool,
}

/// La prova del segnale di vita a levette ferme del passo 4.
struct Idle {
    /// Perché la prova non c'è, se non c'è.
    issue: Option<String>,
    /// L'ora dell'ultimo cambio (o dell'inizio della vita del joypad).
    since: Instant,
    /// Ci sono assi grezzi di riferimento nei dati.
    has_raw: bool,
}

/// Perché la prova non può partire, o perché un tentativo non vale.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Issue {
    DriveUnknown,
    Cine,
    ArmingRudder(Option<i32>),
    DisarmDelayUnknown,
    Pad(Option<PadHealth>),
    BoardUnknown(String),
    Board(Hb),
}

/// Cause di «Ripeti il passo» che possono venire da un difetto e non dal pilota.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Defect {
    /// Passi 3 e 6: l'eco del canale 1, ferma da abbastanza, non seguiva il rollio.
    EchoRoll,
    /// Passi 5 e 7: il disarmo viene da un comando accettato durante il silenzio.
    CommandedDisarm,
    /// Passo 9: scheda disarmata nella prima fase senza spegnimento registrato.
    PhaseOneDisarm,
    /// Passo 9: un disarmo accettato nella prima fase senza un gesto del pilota.
    PhaseOneCommand,
}

impl Defect {
    fn diagnosis(self) -> &'static str {
        match self {
            Defect::EchoRoll => {
                "L'eco del canale 1 non segue il rollio mandato: controlla l'eco al passo 1, \
                 RCMAP_ROLL e i parametri RC1 della scheda"
            }
            Defect::CommandedDisarm => {
                "Durante il silenzio parte un disarmo accettato senza un gesto di disarmo del \
                 pilota: G-Controller non deve mandare comandi di disarmo mentre prova il \
                 failsafe; è un difetto del supervisore o del runtime"
            }
            Defect::PhaseOneCommand => {
                "Nella prima fase parte un disarmo accettato senza un gesto del pilota: \
                 G-Controller non deve mandare disarmi mentre il gesto di «Spegni i motori» è in \
                 prova; è un difetto del supervisore o del runtime"
            }
            Defect::PhaseOneDisarm => {
                "La scheda si disarma nella prima fase senza uno spegnimento registrato: \
                 controlla che il gesto lasciato presto non mandi niente e il registro di bordo"
            }
        }
    }
}

/// Un tentativo da ripetere: la causa e, se può venire da un difetto, quale.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Retry {
    text: String,
    defect: Option<Defect>,
}

impl Retry {
    fn pilot(text: String) -> Self {
        Self { text, defect: None }
    }
}

/// Esito di un tentativo.
enum Attempt {
    Retry(Retry),
    Verdict(StepVerdict),
}

type Measures = Vec<(String, Duration)>;

/// Quello che un verdetto lascia oltre a sé: misure del tentativo giudicato e cause dei
/// tentativi scartati.
#[derive(Debug, Default)]
struct Out {
    measures: Measures,
    retries: Vec<String>,
    streak: Option<(Defect, usize)>,
    /// Le righe del tentativo in giudizio (`SubStep`), dagli stessi calcoli del verdetto.
    marks: Vec<subs::Mark>,
    /// La riga su cui cade un fallimento, se non è la prima non vista.
    fail_on: Option<SubKey>,
}

impl Out {
    /// Annota un tentativo scartato; alla `RETRY_LIMIT`-esima volta di fila con la stessa
    /// causa da difetto dà il fallimento con la diagnosi. Quel tentativo è il fallimento e
    /// non resta fra gli scartati: un tentativo si conta una volta sola.
    fn retry(&mut self, r: Retry) -> Option<StepVerdict> {
        self.measures.clear();
        self.marks.clear();
        self.fail_on = None;
        let Some(d) = r.defect else {
            self.streak = None;
            self.retries.push(r.text);
            return None;
        };
        let n = match self.streak {
            Some((p, n)) if p == d => n + 1,
            _ => 1,
        };
        self.streak = Some((d, n));
        if n >= RETRY_LIMIT {
            return Some(StepVerdict::Failed(format!(
                "{n} tentativi di fila non validi per la stessa causa: {}. {}.",
                r.text,
                d.diagnosis()
            )));
        }
        self.retries.push(r.text);
        None
    }

    fn last_retry(&self) -> Option<String> {
        self.retries.last().cloned()
    }
}

/// Giudice di un passo: riceve le osservazioni e dà il verdetto.
#[derive(Debug, Clone)]
pub struct StepJudge {
    step: BenchStep,
    opened: Instant,
    setup: BenchSetup,
    travel: Option<Travel>,
    last_at: Option<Instant>,
    beats: Log<Hb>,
    healths: Log<(PadHealth, Option<Instant>)>,
    acks: Log<(VehicleCommand, CommandResult)>,
    texts: Log<String>,
    echoes: Log<[u16; 4]>,
    sents: Log<ManualControl>,
    stops: Log<()>,
    shaped: Log<Sticks>,
    focus: Log<bool>,
    drives: Log<DriveMode>,
    kills: Log<KillGesture>,
    gestures: Log<Action>,
    raws: Log<[f32; AXES]>,
    triggers: Log<BenchStep>,
    /// I COMMAND_LONG partiti (`CommandSent`), per il gesto del pilota prima del primo
    /// invio di un disarmo (N-6).
    sends: Log<VehicleCommand>,
    /// I giri saltati dal thread del pilota (`LateTick`), per la finestra della risposta
    /// al disarmo dei passi 5 e 7 (N-7).
    lates: Log<u32>,
    overrides_cleared: Option<(Instant, String)>,
}

impl StepJudge {
    /// Giudice del passo aperto a `opened`, con la scheda e i gesti di `setup`.
    pub fn new(step: BenchStep, opened: Instant, setup: BenchSetup) -> Self {
        let travel = setup.board.as_ref().and_then(Travel::of);
        Self {
            step,
            opened,
            setup,
            travel,
            last_at: None,
            beats: Log::default(),
            healths: Log::default(),
            acks: Log::default(),
            texts: Log::default(),
            echoes: Log::default(),
            sents: Log::default(),
            stops: Log::default(),
            shaped: Log::default(),
            focus: Log::default(),
            drives: Log::default(),
            kills: Log::default(),
            gestures: Log::default(),
            raws: Log::default(),
            triggers: Log::default(),
            sends: Log::default(),
            lates: Log::default(),
            overrides_cleared: None,
        }
    }

    /// Il passo giudicato.
    pub fn step(&self) -> BenchStep {
        self.step
    }

    /// Un'osservazione, in qualsiasi ordine: si tiene al posto del suo istante.
    pub fn feed(&mut self, o: &BenchObs) {
        let at = o.at();
        let opened = self.opened;
        self.last_at = Some(self.last_at.map_or(at, |l| l.max(at)));
        match o {
            BenchObs::Sent { mc, .. } => self.sents.push(at, *mc, opened, true),
            BenchObs::StreamStopped { .. } => self.stops.push(at, (), opened, false),
            BenchObs::Shaped { sticks, .. } => self.shaped.push(at, *sticks, opened, true),
            BenchObs::Focus { focused, .. } => self.focus.push(at, *focused, opened, true),
            BenchObs::Echo { ch, .. } => self.echoes.push(at, *ch, opened, true),
            BenchObs::Vehicle {
                armed,
                mode,
                critical,
                ..
            } => self.push_beat(
                at,
                Hb {
                    armed: *armed,
                    mode: *mode,
                    critical: *critical,
                },
            ),
            BenchObs::Ack { cmd, result, .. } => self.acks.push(at, (*cmd, *result), opened, false),
            BenchObs::Text { text, .. } => {
                let t = text.trim_matches(|c: char| c == '\0' || c.is_whitespace());
                if t.contains(OVERRIDES_CLEARED)
                    && self.overrides_cleared.as_ref().is_none_or(|o| at < o.0)
                {
                    self.overrides_cleared = Some((at, t.to_owned()));
                }
                self.texts.push(at, t.to_owned(), opened, false);
            }
            BenchObs::Health {
                health, life_at, ..
            } => self.healths.push(at, (*health, *life_at), opened, true),
            BenchObs::Drive { mode, .. } => self.drives.push(at, *mode, opened, true),
            BenchObs::Kill { gesture, .. } => self.kills.push(at, *gesture, opened, false),
            BenchObs::Gesture { action, .. } => {
                self.gestures.push(at, action.clone(), opened, false)
            }
            BenchObs::Raw { axes, .. } => self.raws.push(at, *axes, opened, true),
            BenchObs::Trigger { step, .. } => {
                if *step == self.step {
                    self.triggers.push(at, *step, opened, false);
                }
            }
            BenchObs::CommandSent { cmd, .. } => self.sends.push(at, *cmd, opened, false),
            BenchObs::LateTick { missed, .. } => self.lates.push(at, *missed, opened, false),
        }
    }

    /// N-6: c'è un gesto `wanted` del pilota che spiega un disarmo partito fra `from` e la
    /// risposta ad `answer`? Conta solo prima o allo stesso istante del primo invio di un
    /// disarmo (`CommandSent`) in quell'intervallo: il disarmo che il supervisore manda per
    /// il gesto parte nello stesso giro, con l'istante del gesto (I3-1 della ri-revisione 3
    /// del task 25). Senza invii registrati, fino a `fallback` compreso (la stima di prima
    /// della cronologia degli invii).
    fn gesture_before_send(
        &self,
        from: Instant,
        answer: Instant,
        fallback: Instant,
        wanted: impl Fn(&Action) -> bool,
    ) -> bool {
        let first_send = self
            .sends
            .between(from, answer)
            .iter()
            .find(|(_, c)| is_disarm(c))
            .map(|e| e.0);
        let until = first_send.unwrap_or(fallback);
        self.gestures
            .between(from, until)
            .iter()
            .any(|(a, x)| first_send.is_none_or(|s| *a <= s) && wanted(x))
    }

    /// N-7: `DISARM_ANSWER_WINDOW` allargata dei giri saltati dal thread del pilota
    /// (`LateTick`) fra il comando di prova `t` e l'HEARTBEAT disarmato `d` più la finestra
    /// stessa: un giro saltato sposta di tanto gli invii e le scadenze dei tentativi.
    fn answer_window(&self, t: Instant, d: Instant) -> Duration {
        let mut w = DISARM_ANSWER_WINDOW;
        // La finestra cresce con i giri saltati che comprende: si ferma al primo valore
        // stabile, al più dopo una voce per giro (le voci sono finite).
        for _ in 0..=self.lates.items.len() {
            let missed = self
                .lates
                .between(t, d + w)
                .iter()
                .fold(0u32, |a, e| a.saturating_add(e.1));
            let next = DISARM_ANSWER_WINDOW.saturating_add(SEND_PERIOD.saturating_mul(missed));
            if next == w {
                break;
            }
            w = next;
        }
        w
    }

    /// HEARTBEAT: prima dell'apertura si tengono dall'ultimo disarmato in poi, così
    /// l'istante dell'armamento resta noto.
    fn push_beat(&mut self, at: Instant, h: Hb) {
        let items = &mut self.beats.items;
        let i = items.partition_point(|e| e.0 <= at);
        items.insert(i, (at, h));
        let before = items.partition_point(|e| e.0 < self.opened);
        if let Some(last_disarmed) = items[..before].iter().rposition(|e| !e.1.armed) {
            items.drain(..last_disarmed);
        }
    }

    /// Si può cominciare il passo adesso? Se no, la frase per il pilota: guida,
    /// `ARMING_RUDDER`, `DISARM_DELAY`, stato della scheda (o HEARTBEAT troppo radi), joypad,
    /// o la scheda che scarta gli override.
    pub fn ready(&self, now: Instant) -> Result<(), String> {
        if let Some(why) = self.cleared_failure(now) {
            return Err(why);
        }
        match self.issue_at(now, true) {
            Some(i) => Err(self.ask(&i, now)),
            None => Ok(()),
        }
    }

    /// L'azione del joypad che rende pronto il passo all'istante `now`, se la condizione che
    /// manca si sistema con un gesto: «Arma / disarma» per lo stato armato sbagliato, il modo
    /// AltHold per il solo modo sbagliato, «Cine / Normale» per la guida Cine. Per un passo
    /// armato con la scheda disarmata e il modo sbagliato prima il modo AltHold: fuori da lui
    /// l'armamento ha il blocco «Modo di volo» e il gesto non arma. `None` se il passo è
    /// pronto o se quello che manca non è un gesto (parametri, joypad, collegamento).
    pub fn ready_action(&self, now: Instant) -> Option<Action> {
        if self.cleared_failure(now).is_some() {
            return None;
        }
        match self.issue_at(now, true)? {
            Issue::Cine => Some(Action::DriveToggle),
            Issue::Board(h) => {
                let needs = self.step.needs();
                let want_armed = needs == Needs::ArmedAltHold;
                let alt_hold = h.mode == FlightMode::AltHold.number();
                if want_armed && !h.armed && !alt_hold {
                    Some(Action::Mode(FlightMode::AltHold))
                } else if h.armed != want_armed {
                    Some(Action::ArmDisarm)
                } else {
                    Some(Action::Mode(FlightMode::AltHold))
                }
            }
            _ => None,
        }
    }

    /// Verdetto all'istante `now`, con le sole osservazioni fino a `now`.
    pub fn verdict(&self, now: Instant) -> StepVerdict {
        self.evaluate(now, &mut Out::default())
    }

    /// Le misure del tentativo giudicato, con le osservazioni ricevute finora.
    pub fn measures(&self) -> Measures {
        let mut out = Out::default();
        self.evaluate(self.last_at.unwrap_or(self.opened), &mut out);
        out.measures
    }

    /// Le cause dei tentativi scartati («Ripeti il passo») fino a `now`, in ordine: il loro
    /// numero va con i fatti della prova. Un tentativo scartato non è un fallimento: il
    /// tentativo che fa fallire il passo (anche il terzo di fila per la stessa causa da
    /// difetto) è il fallimento e non sta qui.
    pub fn retries(&self, now: Instant) -> Vec<String> {
        let mut out = Out::default();
        self.evaluate(now, &mut out);
        out.retries
    }

    fn evaluate(&self, now: Instant, out: &mut Out) -> StepVerdict {
        if let Some(why) = self.cleared_failure(now) {
            return StepVerdict::Failed(why);
        }
        match self.step {
            BenchStep::Echo | BenchStep::Background => self.sweep_verdict(now, out),
            BenchStep::ArmOffCentre => self.arm_verdict(now, out),
            BenchStep::PadOff => self.loss_verdict(now, out),
            BenchStep::PadOutOfRange => self.range_verdict(now, out),
            BenchStep::StallReader => self.stall_verdict(now, out),
            BenchStep::StopStream | BenchStep::MuteAll => self.failsafe_verdict(now, out),
            BenchStep::Kill => self.kill_verdict(now, out),
        }
    }

    // ---- Condizioni ----

    /// «RC overrides cleared by pilot input» (master (4.8.0-dev)): da lì la scheda scarta
    /// ogni MANUAL_CONTROL, e nessun passo può andare avanti.
    fn cleared_failure(&self, now: Instant) -> Option<String> {
        let (at, text) = self.overrides_cleared.as_ref()?;
        (*at <= now).then(|| {
            format!(
                "La scheda ha scritto «{text}»: con il bit 14 di RC_OPTIONS (master \
                 (4.8.0-dev)) da quel momento scarta ogni MANUAL_CONTROL, finché un interruttore \
                 della radio con la funzione RC_OVERRIDE_ENABLE non va alto. Senza ricevente \
                 quell'interruttore non c'è, e che un riavvio della scheda basti non è \
                 verificato. Spegni il bit 14 di RC_OPTIONS (lo chiede il cancello dei \
                 parametri) e rifai la prova."
            )
        })
    }

    /// Lo stato della scheda all'istante `t`, se l'ultimo HEARTBEAT è abbastanza recente.
    fn known(&self, t: Instant) -> Result<Hb, String> {
        match self.beats.at(t) {
            None => Err("nessun HEARTBEAT della scheda".into()),
            Some((at, _)) if t.saturating_duration_since(*at) > ARMED_FRESH => Err(format!(
                "ultimo HEARTBEAT {} prima, oltre {}",
                ms(t.saturating_duration_since(*at)),
                secs(ARMED_FRESH)
            )),
            Some((_, h)) => Ok(*h),
        }
    }

    /// Che cosa manca, all'istante `t`, per un tentativo del passo: guida Normale,
    /// `DISARM_DELAY` letto (passi 3, 6, 9), stato della scheda e, con `pad`, joypad vivo.
    fn issue_at(&self, t: Instant, pad: bool) -> Option<Issue> {
        match self.drives.at(t).map(|e| e.1) {
            None => return Some(Issue::DriveUnknown),
            Some(DriveMode::Cine) => return Some(Issue::Cine),
            Some(DriveMode::Normal) => {}
        }
        if self.setup.arming_rudder != Some(0) {
            return Some(Issue::ArmingRudder(self.setup.arming_rudder));
        }
        if self.step.uses_disarm_delay() && self.setup.disarm_delay.is_none() {
            return Some(Issue::DisarmDelayUnknown);
        }
        match self.known(t) {
            Err(why) => return Some(Issue::BoardUnknown(why)),
            Ok(h) if !self.step.needs().met(&h) => return Some(Issue::Board(h)),
            Ok(_) => {}
        }
        if pad {
            match self.healths.at(t).map(|e| e.1 .0) {
                Some(PadHealth::Alive) => {}
                h => return Some(Issue::Pad(h)),
            }
        }
        None
    }

    /// La frase che chiede al pilota di sistemare `i`.
    fn ask(&self, i: &Issue, t: Instant) -> String {
        let needs = self.step.needs();
        match i {
            Issue::DriveUnknown => {
                "Guida (Normale o Cine) non ancora ricevuta dal pilota del joypad: aspetta un \
                 giro."
                    .into()
            }
            Issue::Cine => "Guida Cine: la prova al banco si fa in Normale, con le levette a \
                            piena corsa. Passa a Normale con «Cine / Normale»."
                .into(),
            Issue::ArmingRudder(None) => "ARMING_RUDDER non letto dalla scheda: la prova non è \
                                           verificabile. Rileggi i parametri della scheda."
                .into(),
            Issue::ArmingRudder(Some(v)) => format!(
                "ARMING_RUDDER = {v}: con l'imbardata in fondo per {} la scheda si arma o si \
                 disarma da sola anche con il joypad. La prova al banco vuole ARMING_RUDDER = 0: \
                 scrivilo dalla pagina Parametri.",
                secs(RUDDER_ARM_HOLD)
            ),
            Issue::DisarmDelayUnknown => "DISARM_DELAY non letto dalla scheda: senza il suo \
                                          valore il passo non è verificabile. Rileggi i \
                                          parametri della scheda."
                .into(),
            Issue::Pad(None) => "Salute del joypad non nota: attiva il joypad per la prova.".into(),
            Issue::Pad(Some(h)) => format!(
                "Il joypad non è vivo (salute «{}»): riaccendilo o ricollegalo.",
                health_word(*h)
            ),
            Issue::BoardUnknown(why) => match self.slow_heartbeat(t) {
                Some(gap) => format!(
                    "La scheda manda l'HEARTBEAT ogni {}: la prova chiede al più {} fra due \
                     HEARTBEAT (uno al secondo). Controlla il collegamento e la richiesta dei \
                     messaggi.",
                    secs_round(gap),
                    secs(ARMED_FRESH)
                ),
                None => format!(
                    "Stato della scheda ignoto ({why}). {}.",
                    needs.ask(&self.setup)
                ),
            },
            Issue::Board(h) => format!("{}: ora è {}.", needs.ask(&self.setup), h.describe()),
        }
    }

    /// Gli ultimi due intervalli fra HEARTBEAT ricevuti, fino a `t`, entrambi oltre
    /// `ARMED_FRESH`: la scheda li manda stabilmente troppo di rado. Il più breve dei due.
    fn slow_heartbeat(&self, t: Instant) -> Option<Duration> {
        let beats = self.beats.upto(t);
        let [.., a, b, c] = beats else {
            return None;
        };
        let g1 = b.0.saturating_duration_since(a.0);
        let g2 = c.0.saturating_duration_since(b.0);
        (g1 > ARMED_FRESH && g2 > ARMED_FRESH).then_some(g1.min(g2))
    }

    /// La causa di un tentativo che non vale, al passato.
    fn cause(&self, i: &Issue, t: Instant) -> String {
        let needs = self.step.needs();
        match i {
            Issue::DriveUnknown => "la guida (Normale o Cine) non era nota".into(),
            Issue::Cine => "la guida era Cine, la prova si fa in Normale".into(),
            Issue::ArmingRudder(None) => "ARMING_RUDDER non era letto dalla scheda".into(),
            Issue::ArmingRudder(Some(v)) => {
                format!("ARMING_RUDDER era {v}, la prova vuole 0")
            }
            Issue::DisarmDelayUnknown => "DISARM_DELAY non era letto dalla scheda".into(),
            Issue::Pad(None) => "la salute del joypad non era nota".into(),
            Issue::Pad(Some(h)) => {
                format!("il joypad non era vivo (salute «{}»)", health_word(*h))
            }
            Issue::BoardUnknown(why) => {
                format!("lo stato della scheda non era verificato ({why})")
            }
            Issue::Board(h) if self.disarmed_alone(h, t) => {
                let rudder = if self.rudder_disarm_possible(t) {
                    " o dall'imbardata a sinistra con la salita in fondo (ARMING_RUDDER)"
                } else {
                    ""
                };
                match self.setup.disarm_delay {
                    Some(z) if z.is_zero() => format!(
                        "la scheda risultava disarmata senza un disarmo comandato (DISARM_DELAY 0 \
                         letto: non dal disarmo automatico){}",
                        if rudder.is_empty() {
                            String::new()
                        } else {
                            format!(", forse{rudder}")
                        }
                    ),
                    _ => format!(
                        "la scheda risultava disarmata senza un disarmo comandato, forse dal \
                         disarmo automatico ({}){rudder}{}",
                        self.setup.delay_words(),
                        match self.setup.timing(self.step) {
                            Some((x, true)) => format!("; {x}"),
                            Some((x, false)) => format!(": {x}"),
                            None => "; fai la prova subito dopo aver armato".to_owned(),
                        }
                    ),
                }
            }
            Issue::Board(h) => format!("la scheda era {}: serve {}", h.describe(), needs.want()),
        }
    }

    /// La scheda, che doveva essere armata, risulta disarmata a `t` dopo essere stata
    /// armata nel passo, senza un disarmo comandato e accettato.
    fn disarmed_alone(&self, h: &Hb, t: Instant) -> bool {
        if self.step.needs() != Needs::ArmedAltHold || h.armed {
            return false;
        }
        let Some((last_armed, _)) = self
            .beats
            .upto(t)
            .iter()
            .rev()
            .find(|(at, b)| b.armed && *at >= self.opened)
        else {
            return false;
        };
        !self
            .acks
            .between(*last_armed, t)
            .iter()
            .any(|(_, (c, r))| is_disarm(c) && *r == CommandResult::Accepted)
    }

    /// Il disarmo visto dall'HEARTBEAT `seen` dopo l'evento `event` poteva venire dal
    /// disarmo automatico? L'armamento è dopo l'ultimo HEARTBEAT disarmato prima
    /// dell'evento (nessuna ipotesi sul periodo). Dove la scheda può dimezzare il ritardo
    /// (interblocco o arresto d'emergenza: i motori fermi, a ogni posizione della salita) da
    /// lì più il ritardo contato ([`BenchSetup::counted_delay`]) la scheda può disarmarsi da
    /// sola. Altrimenti il timer corre solo con i motori al minimo di terra: in AltHold, a
    /// terra, solo con la salita sotto la banda morta (`auto_disarm_check` e
    /// `get_alt_hold_state_D_ms`, verificato su master e 4.7), e serve tutto il ritardo di
    /// fila ([`StepJudge::descent_run`]).
    fn auto_disarm_could(&self, event: Instant, seen: Instant) -> Option<Retry> {
        let Some(delay) = self.setup.disarm_delay else {
            return Some(Retry::pilot(
                "DISARM_DELAY non era letto dalla scheda".into(),
            ));
        };
        if delay.is_zero() {
            return None;
        }
        let Some(&(disarmed, _)) = self.beats.upto(event).iter().rev().find(|e| !e.1.armed) else {
            return Some(Retry::pilot(
                "l'armamento non è nei dati (serve un HEARTBEAT disarmato prima dell'armamento): \
                 non si può escludere il disarmo automatico"
                    .into(),
            ));
        };
        // `RECEIVE_MARGIN`: l'ultimo HEARTBEAT disarmato può essere arrivato in ritardo.
        let counted = self.setup.counted_delay().unwrap_or(delay);
        let earliest = counted.saturating_sub(RECEIVE_MARGIN);
        if !self.setup.disarm_halves {
            let start = self.descent_run(disarmed, seen, earliest)?;
            return Some(Retry::pilot(format!(
                "la scheda poteva disarmarsi da sola: la salita mandata è stata sotto il centro \
                 di fila per {} (DISARM_DELAY {} letto, meno {} per il ritardo \
                 dell'HEARTBEAT); con la salita al centro la scheda armata a terra non si \
                 disarma da sola: tienila al centro per tutto il passo",
                ms(seen.saturating_duration_since(start)),
                secs(delay),
                ms(RECEIVE_MARGIN),
            )));
        }
        let hint = if self.step == BenchStep::Kill {
            " (la seconda fase anche in un nuovo armamento: disarma, riarma e falla subito)"
        } else {
            ""
        };
        // M-2: dove il passo non si può fare in un armamento, niente invito a farlo.
        let advice = match self.setup.timing(self.step) {
            Some((x, true)) => format!("; {x}{hint}"),
            Some((x, false)) => format!(": {x}"),
            None => format!("; fai il passo subito dopo aver armato{hint}"),
        };
        (seen >= disarmed + earliest).then(|| {
            Retry::pilot(format!(
                "la scheda poteva disarmarsi da sola (DISARM_DELAY {} letto, che il giudice \
                 conta come {} perché con l'interblocco o l'arresto d'emergenza la scheda lo \
                 dimezza, meno {} per il ritardo dell'HEARTBEAT): l'HEARTBEAT disarmato è \
                 arrivato {} dopo l'ultimo HEARTBEAT disarmato prima dell'armamento{advice}",
                secs(delay),
                secs(counted),
                ms(RECEIVE_MARGIN),
                ms(seen.saturating_duration_since(disarmed)),
            ))
        })
    }

    /// L'inizio di una salita mandata sotto il centro di fila per almeno `need`, da
    /// `disarmed` (la scheda disarmata azzera il timer) a `seen`; `None` se non c'è. Prima
    /// del primo MANUAL_CONTROL nei dati la salita non è nota e conta come sotto il centro.
    /// Ogni salita sotto il centro conta, anche dentro la banda morta (`THR_DZ`): lato
    /// sicuro.
    fn descent_run(&self, disarmed: Instant, seen: Instant, need: Duration) -> Option<Instant> {
        let below = |mc: &ManualControl| mc.z() < ManualControl::NEUTRAL.z();
        let mut start = Some(disarmed);
        for (t, mc) in self.sents.upto(seen) {
            if below(mc) {
                start.get_or_insert((*t).max(disarmed));
            } else if let Some(s) = start.take() {
                if t.saturating_duration_since(s) >= need {
                    return Some(s);
                }
            }
        }
        start.filter(|s| seen.saturating_duration_since(*s) >= need)
    }

    /// Il disarmo che l'HEARTBEAT `seen` mostra dopo l'evento `event` viene dal comando con
    /// la risposta accettata ad `ack`? No se la risposta è arrivata dopo quell'HEARTBEAT (la
    /// scheda era già disarmata, o è una risposta ripetuta), né se dall'ultimo HEARTBEAT
    /// armato prima dell'evento la scheda segnalava un failsafe (CRITICAL).
    fn disarm_unproven(&self, event: Instant, ack: Instant, seen: Instant) -> Option<Retry> {
        if ack > seen {
            return Some(Retry::pilot(format!(
                "la scheda risultava già disarmata quando è arrivata la risposta al disarmo ({} \
                 dopo l'HEARTBEAT disarmato): può essere una risposta ripetuta",
                ms(ack.saturating_duration_since(seen))
            )));
        }
        let from = self
            .beats
            .upto(event)
            .iter()
            .rev()
            .find(|e| e.1.armed)
            .map_or(event, |e| e.0);
        self.beats
            .between(from, seen)
            .iter()
            .find(|e| e.1.critical)
            .map(|e| {
                Retry::pilot(format!(
                    "la scheda segnalava un failsafe (system_status CRITICAL, HEARTBEAT {} prima \
                     del disarmo): il disarmo può venire da lì",
                    ms(seen.saturating_duration_since(e.0))
                ))
            })
    }

    /// Nei `RUDDER_ARM_HOLD` + `ARMED_FRESH` prima di `t`, imbardata a sinistra e salita
    /// entrambe in fondo (`ARMING_RUDDER` disarma con il gas a zero).
    fn rudder_disarm_possible(&self, t: Instant) -> bool {
        let from = t.checked_sub(RUDDER_ARM_HOLD + ARMED_FRESH).unwrap_or(t);
        let low_corner = |s: &Sticks| s.yaw <= -STICK_FULL && s.climb <= -STICK_FULL;
        self.shaped.at(from).is_some_and(|e| low_corner(&e.1))
            || self
                .shaped
                .between(from, t)
                .iter()
                .any(|e| low_corner(&e.1))
    }

    /// La tenuta più lunga dell'imbardata a destra che tocca i `RUDDER_ARM_HOLD` +
    /// `ARMED_FRESH` prima di `t`.
    fn yaw_right_hold_before(&self, t: Instant) -> Option<Duration> {
        let from = t.checked_sub(RUDDER_ARM_HOLD + ARMED_FRESH).unwrap_or(t);
        let items = self.shaped.upto(t);
        let mut best: Option<Duration> = None;
        let mut start: Option<Instant> = None;
        for (at, s) in items {
            match (yaw_right(s), start) {
                (true, None) => start = Some(*at),
                (false, Some(b)) => {
                    if *at >= from {
                        let d = at.saturating_duration_since(b);
                        best = Some(best.map_or(d, |x| x.max(d)));
                    }
                    start = None;
                }
                _ => {}
            }
        }
        if let Some(b) = start {
            let d = t.saturating_duration_since(b);
            best = Some(best.map_or(d, |x| x.max(d)));
        }
        best
    }

    /// Passi a scheda disarmata (1, 4, 8): dall'istante `from`, la prima volta che la scheda
    /// risulta armata dopo un HEARTBEAT disarmato. Con un armamento comandato e accettato
    /// (il gesto del pilota) è un tentativo da ripetere, e il passo riprende dal primo
    /// HEARTBEAT disarmato dopo; senza, è un fallimento con la causa. Dà l'istante da cui
    /// il passo vale, o il verdetto.
    fn disarmed_from(&self, now: Instant, out: &mut Out) -> Result<Instant, StepVerdict> {
        let mut from = self.opened;
        loop {
            let beats = self.beats.upto(now);
            let Some(w) = beats
                .windows(2)
                .find(|w| w[1].0 > from && !w[0].1.armed && w[1].1.armed)
            else {
                return Ok(from);
            };
            let (before, armed_at) = (w[0].0, w[1].0);
            // Un armamento accettato può rispondere dopo l'HEARTBEAT armato (primo ack perso,
            // secondo tentativo): la finestra va oltre di tutti i tentativi.
            let by_command = self
                .acks
                .between(before, armed_at + ARM_TEXT_BEFORE)
                .iter()
                .any(|(_, (c, r))| *c == VehicleCommand::Arm && *r == CommandResult::Accepted);
            if !by_command {
                let cause = match self.yaw_right_hold_before(armed_at) {
                    Some(d) if d >= RUDDER_SAFE_HOLD => format!(
                        "Prima, l'imbardata a destra è stata tenuta {}: con ARMING_RUDDER la \
                         scheda si arma dopo {}. Il cancello vuole ARMING_RUDDER = 0.",
                        ms(d),
                        secs(RUDDER_ARM_HOLD)
                    ),
                    _ => "Causa non verificata (un'altra stazione, un interruttore o \
                          ARMING_RUDDER)."
                        .to_owned(),
                };
                out.fail_on(SubKey::StayDisarmed);
                return Err(StepVerdict::Failed(format!(
                    "La scheda si è armata durante il passo (HEARTBEAT armato {} dopo \
                     l'apertura) senza un armamento comandato. {cause} Disarma subito.",
                    ms(armed_at.saturating_duration_since(self.opened))
                )));
            }
            let r = Retry::pilot(
                "la scheda è stata armata con il gesto di armamento durante il passo: \
                 disarmala"
                    .into(),
            );
            if let Some(v) = out.retry(r) {
                return Err(v);
            }
            match beats.iter().find(|e| e.0 > armed_at && !e.1.armed) {
                Some(&(t, _)) => from = t,
                None => return Err(self.waiting(out.last_retry(), now, String::new())),
            }
        }
    }

    /// Verdetto d'attesa: il tentativo da ripetere (se c'è), poi quello che serve adesso o
    /// l'azione del passo.
    fn waiting(&self, retry: Option<String>, now: Instant, action: String) -> StepVerdict {
        let base = match self.ready(now) {
            Err(w) => w,
            Ok(()) => action,
        };
        StepVerdict::Waiting(match retry {
            Some(r) => format!("Ripeti il passo: {r}. {base}"),
            None => base,
        })
    }

    /// Gli HEARTBEAT da `from` a `to` dicono sempre `armed`? Serve l'ultimo HEARTBEAT prima
    /// di `from` e uno a `to` o dopo, senza buchi oltre `ARMED_FRESH`.
    fn span(&self, from: Instant, to: Instant, armed: bool, now: Instant) -> Span {
        let Some(&(mut prev_at, first)) = self.beats.at(from) else {
            return Span::Unknown("nessun HEARTBEAT prima".into());
        };
        let age = from.saturating_duration_since(prev_at);
        if age > ARMED_FRESH {
            return Span::Unknown(format!("ultimo HEARTBEAT {} prima", ms(age)));
        }
        if first.armed != armed {
            return Span::Broken(prev_at, first);
        }
        for &(at, b) in self.beats.upto(now).iter().filter(|e| e.0 > from) {
            let gap = at.saturating_duration_since(prev_at);
            if gap > ARMED_FRESH {
                return Span::Unknown(format!("nessun HEARTBEAT per {}", ms(gap)));
            }
            if b.armed != armed {
                return Span::Broken(at, b);
            }
            if at >= to {
                return Span::Held;
            }
            prev_at = at;
        }
        let silence = now.saturating_duration_since(prev_at);
        if silence > ARMED_FRESH {
            Span::Unknown(format!("nessun HEARTBEAT da {}", ms(silence)))
        } else {
            Span::Pending
        }
    }

    /// Primo HEARTBEAT disarmato fra `from` e `to`, entro `now`.
    fn first_disarmed(&self, from: Instant, to: Instant, now: Instant) -> Option<(Instant, Hb)> {
        self.beats
            .between(from, to.min(now))
            .iter()
            .find(|(_, h)| !h.armed)
            .copied()
    }

    /// Ultimo HEARTBEAT fra `from` e `to`, entro `now`.
    fn last_beat(&self, from: Instant, to: Instant, now: Instant) -> Option<(Instant, Hb)> {
        self.beats.between(from, to.min(now)).last().copied()
    }

    // ---- Passi 1 e 8: eco delle levette ----

    /// Ricalcola lo stato dei passi 1 e 8 dai registri, in ordine dei loro istanti: l'ordine
    /// d'arrivo non conta.
    fn sweep(&self, now: Instant, from: Instant) -> Sweep {
        enum Ev<'a> {
            Focus(bool),
            Shaped(&'a Sticks),
            Echo(&'a [u16; 4]),
        }
        let mut evs: Vec<(Instant, u8, Ev)> = Vec::new();
        evs.extend(
            self.focus
                .upto(now)
                .iter()
                .map(|(t, f)| (*t, 0, Ev::Focus(*f))),
        );
        evs.extend(
            self.shaped
                .upto(now)
                .iter()
                .map(|(t, s)| (*t, 1, Ev::Shaped(s))),
        );
        evs.extend(
            self.echoes
                .upto(now)
                .iter()
                .map(|(t, c)| (*t, 2, Ev::Echo(c))),
        );
        evs.sort_by_key(|e| (e.0, e.1));
        let mut w = Sweep::default();
        let mut focused = None;
        let mut sticks: Option<Sticks> = None;
        for (at, _, ev) in evs {
            if w.done_at.is_some() || w.failure.is_some() {
                break;
            }
            rudder_check(&mut w, at);
            match ev {
                Ev::Focus(f) => {
                    // Un fotogramma uguale al precedente non cambia niente.
                    if focused != Some(f) {
                        focused = Some(f);
                        self.on_focus(&mut w, f, sticks.as_ref());
                    }
                }
                Ev::Shaped(s) => {
                    sticks = Some(*s);
                    self.on_shaped(&mut w, at, s, focused);
                }
                Ev::Echo(ch) => {
                    if at >= from {
                        self.on_echo(&mut w, at, ch, now);
                    }
                }
            }
        }
        if w.done_at.is_none() {
            rudder_check(&mut w, now);
        }
        w
    }

    fn on_shaped(&self, w: &mut Sweep, at: Instant, s: &Sticks, focused: Option<bool>) {
        // Imbardata a destra: conta solo se lasciata entro RUDDER_SAFE_HOLD.
        if yaw_right(s) {
            w.yaw_since.get_or_insert(at);
        } else if let Some(y) = w.yaw_since.take() {
            if at.saturating_duration_since(y) < RUDDER_SAFE_HOLD {
                if let Some(c) = w.yaw_candidate {
                    self.count(w, Dir::YawRight, c.max(at));
                }
            }
            w.yaw_candidate = None;
        }
        let dir = Dir::of(s);
        if self.step != BenchStep::Background {
            if w.held.map(|h| h.0) != dir {
                w.held = dir.map(|d| (d, at));
            }
            return;
        }
        // Passo 8: vale solo un movimento visto partire dal riposo in secondo piano.
        if focused != Some(false) {
            w.held = None;
            w.from_rest = false;
        } else if at_rest(s) {
            w.held = None;
            w.from_rest = true;
        } else if let Some(d) = dir {
            if w.held.map(|h| h.0) != Some(d) {
                w.held = w.from_rest.then_some((d, at));
                w.from_rest = false;
            }
        } else {
            w.held = None;
        }
    }

    fn on_focus(&self, w: &mut Sweep, focused: bool, sticks: Option<&Sticks>) {
        if self.step == BenchStep::Background {
            // Una levetta già tenuta quando si perde il fuoco non conta: la lettura può
            // essersi fermata proprio lì.
            w.held = None;
            w.from_rest = !focused && sticks.is_some_and(at_rest);
        }
    }

    fn on_echo(&self, w: &mut Sweep, at: Instant, ch: &[u16; 4], now: Instant) {
        if at < self.opened {
            return;
        }
        let Some(travel) = self.travel else {
            return;
        };
        let Some((dir, since)) = w.held else {
            return;
        };
        if at.saturating_duration_since(since) < ECHO_STABLE {
            w.hint = Some(format!(
                "Tieni la levetta ({}) ancora un momento",
                dir.name()
            ));
            return;
        }
        if let Some(i) = self.issue_at(at, true) {
            w.hint = Some(self.ask(&i, at));
            return;
        }
        if let Some((i, v)) = ch
            .iter()
            .enumerate()
            .find(|(_, &v)| !(RC_PWM_LOWEST..=RC_PWM_HIGHEST).contains(&i32::from(v)))
        {
            w.hint = Some(format!(
                "Eco della scheda non valida: canale {} a {v} µs",
                i + 1
            ));
            return;
        }
        let c = dir.channel();
        if let Some((i, v, side)) = ch
            .iter()
            .enumerate()
            .map(|(i, &v)| (i, v, travel.side(i, v)))
            .find(|&(i, _, side)| i != c && side != Side::Mid)
        {
            w.fail_dir = Some(dir);
            w.failure = Some((
                at,
                format!(
                    "Con il comando «{}» si è spostato il canale {}: {v} µs, {} {} µs ({} % \
                     della corsa dal centro {} µs, scelta della procedura). Doveva muoversi solo \
                     il canale {}.",
                    dir.name(),
                    i + 1,
                    side_words(side),
                    travel.threshold(i, side),
                    ECHO_TRAVEL_PCT,
                    travel.centre[i],
                    c + 1
                ),
            ));
            return;
        }
        let v = ch[c];
        let want = dir.side();
        let got = travel.side(c, v);
        if got == Side::Mid {
            w.hint = Some(format!(
                "Con il comando «{}» il canale {} è a {v} µs: serve {} {} µs ({} % della corsa, \
                 scelta della procedura)",
                dir.name(),
                c + 1,
                side_words(want),
                travel.threshold(c, want),
                ECHO_TRAVEL_PCT
            ));
            return;
        }
        if got != want {
            w.fail_dir = Some(dir);
            w.failure = Some((
                at,
                format!(
                    "Con il comando «{}» il canale {} va nel verso sbagliato: {v} µs, atteso {} \
                     {} µs (scelta della procedura).",
                    dir.name(),
                    c + 1,
                    side_words(want),
                    travel.threshold(c, want)
                ),
            ));
            return;
        }
        w.echo_ok = Some(at);
        w.back_front = false;
        // Passo 8: il primo fuoco all'ora dell'eco o dopo deve dire ancora «secondo piano».
        let count_at = if self.step == BenchStep::Background {
            match self.focus.between(at, now).first() {
                Some(&(t, false)) => t,
                Some(&(_, true)) => {
                    w.back_front = true;
                    w.hint = Some(
                        "G-Controller è tornato in primo piano: il movimento non conta".into(),
                    );
                    return;
                }
                None => {
                    w.hint = Some(
                        "Aspetto la conferma che G-Controller è ancora in secondo piano".into(),
                    );
                    return;
                }
            }
        } else {
            at
        };
        if dir == Dir::YawRight {
            w.yaw_candidate.get_or_insert(count_at);
            w.hint = Some(format!(
                "Imbardata a destra vista: lasciala entro {}, conta al rilascio",
                secs(RUDDER_SAFE_HOLD)
            ));
        } else {
            self.count(w, dir, count_at);
            w.hint = None;
        }
    }

    /// Conta la direzione `dir` da `t` e, se il passo è completo, segna da quando.
    fn count(&self, w: &mut Sweep, dir: Dir, t: Instant) {
        if !w.seen.iter().any(|s| s.0 == dir) {
            w.seen.push((dir, t));
        }
        let done = match self.step {
            BenchStep::Echo => Dir::ALL.iter().all(|d| w.seen.iter().any(|s| s.0 == *d)),
            _ => true,
        };
        if done {
            w.done_at = w.seen.iter().map(|s| s.1).max();
        }
    }

    fn sweep_verdict(&self, now: Instant, out: &mut Out) -> StepVerdict {
        let from = match self.disarmed_from(now, out) {
            Ok(f) => f,
            Err(v) => return v,
        };
        let w = self.sweep(now, from);
        self.mark_sweep(now, &w, out);
        if let Some(done) = w.done_at.filter(|t| *t <= now) {
            // La scheda disarmata dall'inizio al superamento.
            let span = self.span(from, done, false, now);
            match &span {
                Span::Held => out.done(SubKey::StayDisarmed, Vec::new()),
                Span::Pending => {}
                Span::Broken(..) | Span::Unknown(_) => out.fail_on(SubKey::StayDisarmed),
            }
            return match span {
                Span::Held => StepVerdict::Passed,
                Span::Pending => StepVerdict::Waiting(
                    "Direzioni viste: controllo che la scheda resti disarmata.".into(),
                ),
                Span::Broken(t, h) => StepVerdict::Failed(format!(
                    "HEARTBEAT {} dopo l'inizio: la scheda è {}, doveva restare disarmata.",
                    ms(t.saturating_duration_since(from)),
                    h.describe()
                )),
                Span::Unknown(why) => StepVerdict::Failed(format!(
                    "Scheda disarmata durante il passo non verificata: {why}."
                )),
            };
        }
        if let Some((_, why)) = w.failure {
            return StepVerdict::Failed(why);
        }
        if let Err(r) = self.ready(now) {
            return StepVerdict::Waiting(match out.last_retry() {
                Some(c) => format!("Ripeti il passo: {c}. {r}"),
                None => r,
            });
        }
        if self.travel.is_none() {
            return StepVerdict::Waiting(
                "Canali della scheda non letti o senza corsa (RCn_MIN, RCn_MAX, RCn_TRIM): \
                 l'eco non è verificabile. Rileggi i parametri della scheda."
                    .into(),
            );
        }
        let echo = self.step == BenchStep::Echo;
        if !echo && self.focus.at(now).map(|e| e.1) != Some(false) {
            return StepVerdict::Waiting(
                "Porta in primo piano un'altra finestra: G-Controller deve restare in secondo \
                 piano mentre muovi la levetta."
                    .into(),
            );
        }
        let mut text = match self.shaped.at(now).map(|e| e.1) {
            None => "Nessuna levetta ricevuta dal joypad".to_owned(),
            Some(s) => match Dir::of(&s) {
                None => why_not(&s),
                Some(_) if w.held.is_none() => "Riporta le levette al centro e poi muovi una \
                                                levetta con G-Controller già in secondo piano"
                    .to_owned(),
                Some(d) => match self.echoes.at(now) {
                    None => "Nessun RC_CHANNELS dalla scheda".to_owned(),
                    Some((t, _)) if now.saturating_duration_since(*t) > ECHO_RECENT => {
                        format!(
                            "Nessun RC_CHANNELS da {}",
                            ms(now.saturating_duration_since(*t))
                        )
                    }
                    Some(_) => format!("Tieni la levetta ({})", d.name()),
                },
            },
        };
        if let Some(h) = &w.hint {
            text = format!("{text}. Ultima eco: {}", h.trim_end_matches('.'));
        }
        let yaw_seen = w.seen.iter().any(|s| s.0 == Dir::YawRight);
        if w.rudder_warn.is_some() && !yaw_seen {
            text = format!(
                "Hai tenuto l'imbardata a destra oltre {}: con ARMING_RUDDER la scheda si arma \
                 dopo {} di imbardata a destra (master (4.8.0-dev)), quindi quel movimento non \
                 conta. {text}",
                secs(RUDDER_SAFE_HOLD),
                secs(RUDDER_ARM_HOLD)
            );
        }
        if echo {
            let missing: Vec<&str> = Dir::ALL
                .iter()
                .filter(|d| !w.seen.iter().any(|s| s.0 == **d))
                .map(|d| d.name())
                .collect();
            text = format!("{text}. Mancano: {}.", missing.join(", "));
        } else {
            text.push('.');
        }
        StepVerdict::Waiting(text)
    }

    // ---- Passo 2: armamento con una levetta fuori centro ----

    fn arm_verdict(&self, now: Instant, out: &mut Out) -> StepVerdict {
        let mut previous = None;
        for &(at, (cmd, result)) in self.acks.upto(now) {
            if cmd != VehicleCommand::Arm {
                continue;
            }
            let attempt = self.arm_attempt(at, result, previous, now, out);
            // Un armamento mai partito non ha testi né risposta della scheda.
            if sent(&result) {
                previous = Some(at);
            }
            match attempt {
                Attempt::Retry(r) => {
                    if let Some(v) = out.retry(r) {
                        return v;
                    }
                }
                Attempt::Verdict(v) => return v,
            }
        }
        self.waiting(
            out.last_retry(),
            now,
            "Tieni in fondo una sola levetta (rollio, beccheggio, imbardata a sinistra o salita \
             in su) e premi «Prova l'armamento»."
                .into(),
        )
    }

    /// Un armamento con la risposta ad `at`; `previous` è la risposta all'armamento partito
    /// prima: i testi di quel tentativo non valgono per questo, e se è a meno di
    /// `ARM_ATTEMPT_GAP` un suo testo in ritardo potrebbe cadere in questo tentativo.
    fn arm_attempt(
        &self,
        at: Instant,
        result: CommandResult,
        previous: Option<Instant>,
        now: Instant,
        out: &mut Out,
    ) -> Attempt {
        let sticks = self.shaped.at(at).map(|e| e.1);
        let dir = sticks.as_ref().and_then(Dir::of);
        let before = at.checked_sub(ARM_TEXT_BEFORE).unwrap_or(at);
        // L'esito prima di tutto: una scheda che si arma è un fallimento comunque.
        match result {
            CommandResult::Rejected(_) => {}
            CommandResult::Accepted => {
                // Il gesto normale arma solo a levette al centro: una levetta fuori riposo in
                // qualsiasi momento dell'invio vuol dire «Prova l'armamento».
                let mut window: Vec<(Instant, Sticks)> = self
                    .shaped
                    .at(before)
                    .map(|e| (e.0, e.1))
                    .into_iter()
                    .collect();
                window.extend(self.shaped.between(before, at).iter().map(|e| (e.0, e.1)));
                let moved = window.iter().find(|(_, s)| !at_rest(s)).copied();
                if let Some(d) = self
                    .yaw_right_hold_before(at)
                    .filter(|d| *d >= RUDDER_SAFE_HOLD)
                {
                    return Attempt::Verdict(StepVerdict::Failed(format!(
                        "Armamento accettato dopo l'imbardata a destra tenuta {}: con \
                         ARMING_RUDDER la scheda può essersi armata da sola dopo {}, e un ARM su \
                         scheda già armata è accettato. Disarma subito; la prova vuole \
                         ARMING_RUDDER = 0.",
                        ms(d),
                        secs(RUDDER_ARM_HOLD)
                    )));
                }
                out.done(SubKey::ArmSent, Vec::new());
                // La levetta vale solo se il giudice la legge come una levetta da sola che la
                // scheda doveva rifiutare: a riposo, con due levette o con la salita in giù
                // non c'è il fatto.
                if let (Some(s), Some(d)) = (&sticks, dir) {
                    if d != Dir::Down {
                        out.done(SubKey::ArmStick, vec![subs::stick_fact(s, d.axis_index())]);
                    }
                }
                out.fail_on(SubKey::ArmRefused);
                return match (sticks, moved) {
                    (Some(_), None) => Attempt::Retry(Retry::pilot(
                        "armamento normale con le levette al centro, non è la prova: disarma e \
                         usa «Prova l'armamento»"
                            .into(),
                    )),
                    (Some(s), Some((t, m))) if at_rest(&s) => {
                        Attempt::Verdict(StepVerdict::Failed(format!(
                            "La scheda ha accettato l'armamento con una levetta fuori centro \
                             durante l'invio ({}, {} prima della risposta): doveva rifiutarlo. \
                             Disarma subito.",
                            sticks_words(&m),
                            ms(at.saturating_duration_since(t.max(before)))
                        )))
                    }
                    (Some(s), _) => Attempt::Verdict(StepVerdict::Failed(match dir {
                        Some(Dir::Down) => "Armamento accettato con la sola salita in giù: con \
                                            PILOT_THR_BHV la scheda non controlla quella \
                                            levetta, quindi G-Controller non doveva mandare \
                                            l'armamento. Disarma subito."
                            .into(),
                        Some(d) => format!(
                            "La scheda ha accettato l'armamento con la levetta fuori centro \
                             ({}): doveva rifiutarlo. Disarma subito.",
                            d.name()
                        ),
                        None => format!(
                            "La scheda ha accettato l'armamento con le levette fuori centro \
                             ({}): doveva rifiutarlo. Disarma subito.",
                            sticks_words(&s)
                        ),
                    })),
                    (None, _) => Attempt::Verdict(StepVerdict::Failed(
                        "La scheda ha accettato l'armamento, con le levette non note: doveva \
                         rifiutarlo. Disarma subito."
                            .into(),
                    )),
                };
            }
            CommandResult::NoAck | CommandResult::NotRepeated => {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Armamento {}: il rifiuto della scheda non è verificato, e la scheda potrebbe \
                     essersi armata.",
                    result_words(result)
                )))
            }
            CommandResult::NotSent | CommandResult::Superseded | CommandResult::Refused(_) => {
                return Attempt::Retry(Retry::pilot(format!("armamento {}", result_words(result))))
            }
        }
        if let Some(gap) = previous
            .map(|p| at.saturating_duration_since(p))
            .filter(|g| *g < ARM_ATTEMPT_GAP)
        {
            return Attempt::Retry(Retry::pilot(format!(
                "due prove troppo vicine ({} fra le risposte): aspetta {} fra una prova e \
                 l'altra, così il testo di una non vale per l'altra",
                ms(gap),
                secs(ARM_ATTEMPT_GAP)
            )));
        }
        // Lo stato «prima» si legge prima del primo invio possibile del comando.
        if let Some(i) = self.issue_at(before, false) {
            return Attempt::Retry(Retry::pilot(format!(
                "prima dell'armamento {}",
                self.cause(&i, before)
            )));
        }
        let Some(d) = dir else {
            let why = match sticks {
                Some(s) => why_not(&s),
                None => "nessuna levetta ricevuta".into(),
            };
            return Attempt::Retry(Retry::pilot(format!(
                "all'armamento nessuna levetta era in fondo da sola ({why})"
            )));
        };
        if d == Dir::YawRight {
            return Attempt::Retry(Retry::pilot(format!(
                "con l'imbardata a destra in fondo la scheda si arma da sola dopo {} \
                 (ARMING_RUDDER): usa l'imbardata a sinistra",
                secs(RUDDER_ARM_HOLD)
            )));
        }
        let Some(expected) = d.refusal() else {
            return Attempt::Retry(Retry::pilot(
                "con la salita in giù la scheda non controlla le levette: usa rollio, \
                 beccheggio, imbardata a sinistra o salita in su"
                    .into(),
            ));
        };
        out.done(SubKey::ArmSent, Vec::new());
        if let Some(s) = &sticks {
            out.done(SubKey::ArmStick, vec![subs::stick_fact(s, d.axis_index())]);
        }
        out.done(
            SubKey::ArmRefused,
            vec![SubFact::Text(result_words(result))],
        );
        let end = at + ARM_REFUSAL_WINDOW;
        let held = match self.span(at, end, false, now) {
            Span::Broken(t, h) => {
                out.fail_on(SubKey::ArmDisarmed);
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "HEARTBEAT {} dopo il rifiuto dell'armamento: la scheda è {}, doveva restare \
                     disarmata per {}.",
                    ms(t.saturating_duration_since(at)),
                    h.describe(),
                    secs(ARM_REFUSAL_WINDOW)
                )));
            }
            Span::Unknown(why) => {
                out.fail_on(SubKey::ArmDisarmed);
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Scheda disarmata per {} dopo il rifiuto non verificata: {why}.",
                    secs(ARM_REFUSAL_WINDOW)
                )));
            }
            Span::Pending => false,
            Span::Held => true,
        };
        // Il testo del rifiuto è di questo tentativo: dopo la risposta all'armamento prima.
        let texts: Vec<&(Instant, String)> = self
            .texts
            .between(before, end.min(now))
            .iter()
            .filter(|e| previous.is_none_or(|p| e.0 > p))
            .collect();
        if let Some((t, _)) = texts.iter().find(|(_, s)| s == expected) {
            out.done(
                SubKey::ArmReason,
                vec![SubFact::Elapsed {
                    ms: subs::millis(t.saturating_duration_since(at)),
                    min_ms: None,
                    max_ms: subs::millis(ARM_REFUSAL_WINDOW),
                }],
            );
        } else {
            out.fail_on(SubKey::ArmReason);
            if now <= end {
                return Attempt::Verdict(StepVerdict::Waiting(format!(
                    "Armamento rifiutato: aspetto il motivo della scheda («{expected}»)."
                )));
            }
            let others: Vec<&str> = texts
                .iter()
                .filter(|(_, s)| s.starts_with("Arm: "))
                .map(|(_, s)| s.as_str())
                .collect();
            // Solo motivi che non sono di una levetta (GPS, recinto, batteria…): la scheda li
            // controlla prima delle levette, quindi il passo non si è potuto verificare. Non
            // è un fallimento: il tentativo si scarta e si dice che cosa serve.
            let stick_refusal = |s: &str| Dir::ALL.iter().any(|d| d.refusal() == Some(s));
            if !others.is_empty() && !others.iter().any(|s| stick_refusal(s)) {
                return Attempt::Retry(Retry::pilot(format!(
                    "{BOARD_NOT_READY} («{}»)",
                    others.join("», «")
                )));
            }
            return Attempt::Verdict(StepVerdict::Failed(if others.is_empty() {
                format!(
                    "Nessun STATUSTEXT «{expected}» entro {} dal rifiuto dell'armamento (scelta \
                     della procedura).",
                    secs(ARM_REFUSAL_WINDOW)
                )
            } else {
                format!(
                    "La scheda ha rifiutato per un altro motivo: «{}». Con la levetta tenuta \
                     ({}) serve «{expected}».",
                    others.join("», «"),
                    d.name()
                )
            }));
        }
        if held {
            out.done(SubKey::ArmDisarmed, Vec::new());
        }
        Attempt::Verdict(if held {
            StepVerdict::Passed
        } else {
            StepVerdict::Waiting(format!(
                "Armamento rifiutato con il suo motivo: controllo che la scheda resti disarmata \
                 per {}.",
                secs(ARM_REFUSAL_WINDOW)
            ))
        })
    }

    // ---- Passi 3, 4 e 6: perdita del joypad ----

    /// Le perdite: ogni salute non viva dopo una viva, da `from`.
    fn losses(&self, from: Instant, now: Instant) -> Vec<(Instant, PadHealth, Option<Instant>)> {
        self.healths
            .upto(now)
            .windows(2)
            .filter(|w| {
                w[1].0 >= from && w[1].1 .0 != PadHealth::Alive && w[0].1 .0 == PadHealth::Alive
            })
            .map(|w| (w[1].0, w[1].1 .0, w[1].1 .1))
            .collect()
    }

    fn loss_verdict(&self, now: Instant, out: &mut Out) -> StepVerdict {
        for (l, h, life_at) in self.losses(self.opened, now) {
            if let Some(life) = life_at.filter(|t| *t <= l) {
                out.measures.push((
                    format!(
                        "Rilevato dopo l'ultimo segnale di vita (salute «{}»)",
                        health_word(h)
                    ),
                    l.saturating_duration_since(life),
                ));
            }
            out.done(SubKey::PadLost, vec![SubFact::Health(h)]);
            match self.judge_loss(l, now, out) {
                Attempt::Retry(r) => {
                    if let Some(v) = out.retry(r) {
                        return v;
                    }
                }
                Attempt::Verdict(v) => return v,
            }
        }
        self.waiting(
            out.last_retry(),
            now,
            format!(
                "Tieni il rollio in fondo per almeno {} e perdi il joypad: stacca il cavo, togli \
                 le batterie o spegni il Bluetooth del PC.",
                secs(LOSS_HOLD_MIN)
            ),
        )
    }

    /// Prova del segnale di vita continuo a `l`: vivo da almeno `IDLE_LIFE_PROOF` (da
    /// `alive_since`) senza nessun asse grezzo oltre la soglia `raw_still` dalla lettura di
    /// riferimento (l'ultima all'inizio della prova) né cambi delle levette mandate in quel
    /// tempo. Senza assi grezzi nei dati la prova non c'è. Dà il perché la prova non c'è
    /// ancora, se non c'è, e l'ora dell'ultimo cambio.
    fn idle_check(&self, l: Instant, alive_since: Option<Instant>) -> Idle {
        let proof_from = l.checked_sub(IDLE_LIFE_PROOF).unwrap_or(l);
        let reference = self.raws.at(proof_from).map(|e| e.1);
        let inside = |t: &Instant| *t > proof_from && *t < l;
        let threshold = raw_still(self.setup.rest_noise);
        let raw_moved = reference.and_then(|r| {
            self.raws
                .between(proof_from, l)
                .iter()
                .filter(|e| inside(&e.0))
                .map(|e| (e.0, raw_shift(&r, &e.1)))
                .filter(|e| e.1 .1 > threshold)
                .max_by_key(|e| e.0)
        });
        let shaped_moved = self
            .shaped
            .between(proof_from, l)
            .iter()
            .map(|e| e.0)
            .filter(inside)
            .max();
        let noise = valid_noise(self.setup.rest_noise);
        // M-4: il rumore misurato sta sotto la zona morta interna configurata (il cursore
        // della calibrazione può abbassarla sotto il rumore).
        let below_dead_zone = noise
            .zip(self.setup.dead_zone)
            .is_some_and(|(n, dz)| n.is_finite() && dz.is_finite() && n < dz);
        // Che cosa si sa del rumore di questo joypad, senza consigli (M-5: il consiglio
        // di calibrare compare una volta sola, nel testo che lo usa).
        let noise_state = match (self.setup.rest_noise, noise) {
            (Some(n), None) => format!(
                "rumore misurato {} non valido (oltre {}, il più alto che la zona morta \
                     copre)",
                num(n),
                num(REST_NOISE_MAX)
            ),
            (None, _) => "joypad non calibrato".to_owned(),
            (Some(_), Some(n)) => format!("rumore a riposo misurato {}", num(n)),
        };
        // Il consiglio sulla calibrazione, se serve.
        let calibration_advice = match (self.setup.rest_noise, noise) {
            (Some(n), None) if too_noisy_for_bench(n) => Some(format!(
                "rifai la calibrazione; se la calibrazione lo rimisura oltre {}, questo \
                     joypad non passa il passo 4",
                num(REST_NOISE_MAX)
            )),
            (Some(_), None) => Some("rifai la calibrazione".to_owned()),
            (None, _) => Some("calibralo".to_owned()),
            (Some(_), Some(_)) => None,
        };
        let noise_words = match &calibration_advice {
            Some(a) => format!("{noise_state}: {a}"),
            None => noise_state.clone(),
        };
        let idle_issue = match (alive_since, shaped_moved, raw_moved) {
            (Some(a), _, _) if a > proof_from => Some(format!(
                "il joypad era vivo solo da {} prima della perdita: servono almeno {} di \
                     segnale di vita a levette ferme",
                ms(l.saturating_duration_since(a)),
                secs(IDLE_LIFE_PROOF)
            )),
            // Le levette mandate cambiano oltre la zona morta: con il rumore misurato e
            // valido la zona morta gli sta sopra ed è un movimento; senza, può essere
            // rumore.
            (_, Some(m), _) => {
                let since = l.saturating_duration_since(m);
                let what = if below_dead_zone {
                    format!("un movimento ({noise_words}, sotto la zona morta)")
                } else {
                    format!("un movimento, o rumore oltre la zona morta ({noise_words})")
                };
                // Muto appena dopo l'ultimo movimento: può essere un joypad che a levette
                // ferme non dà segnali di vita. Solo se il cambio è un movimento.
                let mute_when_still = if below_dead_zone && since <= OUT_OF_RANGE_DETECT {
                    "; se il joypad è diventato muto perché le levette si erano fermate, a \
                         levette ferme non dà segnali di vita e non è adatto al volo con \
                         G-Controller"
                } else {
                    ""
                };
                Some(format!(
                    "le levette mandate sono cambiate {} prima della perdita: {what}; \
                         tienile ferme per almeno {}{mute_when_still}",
                    ms(since),
                    secs(IDLE_LIFE_PROOF)
                ))
            }
            // Solo gli assi grezzi: può essere un movimento piccolo o rumore oltre quello
            // misurato; nessun giudizio sul joypad.
            (_, None, Some((m, (axis, shift)))) => {
                let source = match noise {
                    Some(n) if raw_still(Some(n)) > RAW_STILL => format!(
                        "2 × il rumore a riposo {} misurato dalla calibrazione",
                        num(n)
                    ),
                    Some(_) => "il minimo della procedura".to_owned(),
                    None => format!(
                        "2 × il rumore supposto ± {}; {noise_state}",
                        it_num(REST_NOISE)
                    ),
                };
                let stick = PadAxis::ALL.get(axis).is_none_or(|a| a.is_stick());
                let remedy = if !stick {
                    "tieni fermo anche il grilletto (la calibrazione misura solo le levette)"
                        .to_owned()
                } else {
                    match self.setup.rest_noise {
                        Some(n) if too_noisy_for_bench(n) => format!(
                            "rifai la calibrazione del joypad; se la calibrazione lo \
                                 rimisura oltre {}, questo joypad non passa il passo 4",
                            num(REST_NOISE_MAX)
                        ),
                        Some(_) => "rifai la calibrazione del joypad".to_owned(),
                        None => "calibra il joypad".to_owned(),
                    }
                };
                Some(format!(
                    "un asse grezzo ({}) è cambiato di {} {} prima della perdita, oltre la \
                         soglia {} ({source}): se l'hai toccato, tienilo fermo per almeno {}; se \
                         no, è rumore a riposo più alto di quello della soglia: {remedy}",
                    axis_words(axis),
                    num(shift),
                    ms(l.saturating_duration_since(m)),
                    num(threshold),
                    secs(IDLE_LIFE_PROOF)
                ))
            }
            _ if reference.is_none() => Some(
                "non verificato: nessuna lettura grezza degli assi del joypad prima della \
                     perdita, quindi nessuna prova del segnale di vita a levette ferme"
                    .to_owned(),
            ),
            _ => None,
        };
        let since = [alive_since, shaped_moved, raw_moved.map(|e| e.0)]
            .into_iter()
            .flatten()
            .max()
            .unwrap_or(proof_from);
        Idle {
            issue: idle_issue,
            since,
            has_raw: reference.is_some(),
        }
    }

    fn range_verdict(&self, now: Instant, out: &mut Out) -> StepVerdict {
        let from = match self.disarmed_from(now, out) {
            Ok(f) => f,
            Err(v) => return v,
        };
        for (l, h, life_at) in self.losses(from, now) {
            if let Some(i) = self.issue_at(l, false) {
                let r = Retry::pilot(format!("alla perdita {}", self.cause(&i, l)));
                if let Some(v) = out.retry(r) {
                    return v;
                }
                continue;
            }
            // Prova del segnale di vita continuo.
            let idle = self.idle_check(l, self.healths.before(l).map(|e| e.0));
            let idle_issue = idle.issue;
            if let Some(why) = idle_issue {
                if let Some(v) = out.retry(Retry::pilot(why)) {
                    return v;
                }
                continue;
            }
            out.done(
                SubKey::Quiet,
                vec![SubFact::Held {
                    ms: subs::millis(l.saturating_duration_since(idle.since)),
                    need_ms: subs::millis(IDLE_LIFE_PROOF),
                }],
            );
            if h == PadHealth::Silent {
                out.done(SubKey::PadSilent, vec![SubFact::Health(h)]);
                if let Some(d) = life_at
                    .filter(|t| *t <= l)
                    .map(|life| l.saturating_duration_since(life))
                    .filter(|d| *d <= OUT_OF_RANGE_DETECT)
                {
                    out.done(
                        SubKey::DetectedFast,
                        vec![SubFact::Elapsed {
                            ms: subs::millis(d),
                            min_ms: None,
                            max_ms: subs::millis(OUT_OF_RANGE_DETECT),
                        }],
                    );
                }
            }
            // La scheda disarmata fino alla perdita.
            match self.span(from, l, false, now) {
                Span::Held => {}
                Span::Pending => {
                    return StepVerdict::Waiting(
                        "Perdita vista: controllo che la scheda resti disarmata.".into(),
                    )
                }
                Span::Broken(t, hb) => {
                    out.fail_on(SubKey::StayDisarmed);
                    return StepVerdict::Failed(format!(
                        "HEARTBEAT {} dopo l'inizio: la scheda è {}, doveva restare disarmata.",
                        ms(t.saturating_duration_since(from)),
                        hb.describe()
                    ));
                }
                Span::Unknown(why) => {
                    out.fail_on(SubKey::StayDisarmed);
                    return StepVerdict::Failed(format!(
                        "Scheda disarmata durante il passo non verificata: {why}."
                    ));
                }
            }
            return match h {
                PadHealth::Silent => match life_at.filter(|t| *t <= l) {
                    None => StepVerdict::Failed(
                        "Salute «muto (Silent)» senza un ultimo segnale di vita: il tempo di \
                         rilevamento non è verificato."
                            .into(),
                    ),
                    Some(life) => {
                        let d = l.saturating_duration_since(life);
                        out.measures
                            .push(("Rilevato dopo l'ultimo segnale di vita".to_owned(), d));
                        if d <= OUT_OF_RANGE_DETECT {
                            out.done(SubKey::StayDisarmed, Vec::new());
                            StepVerdict::Passed
                        } else {
                            StepVerdict::Failed(format!(
                                "Fuori portata G-Controller ha visto il joypad muto {} dopo \
                                 l'ultimo segnale di vita: deve essere entro {} (silenzio \
                                 massimo più due giri del pilota, scelta della procedura).",
                                ms(d),
                                ms(OUT_OF_RANGE_DETECT)
                            ))
                        }
                    }
                },
                PadHealth::Disconnected => StepVerdict::Failed(
                    "Fuori portata il joypad è risultato «scollegato» prima che il segnale di vita \
                     si fermasse: è rimasto «vivo» per tutto il tempo che il sistema ha impiegato \
                     a scollegarlo, e in quel tempo G-Controller avrebbe mandato le ultime \
                     levette."
                        .into(),
                ),
                other => StepVerdict::Failed(format!(
                    "Fuori portata la prima salute non viva è stata «{}»: si aspettava «{}», il \
                     segnale di vita fermo.",
                    health_word(other),
                    health_word(PadHealth::Silent)
                )),
            };
        }
        self.waiting(
            out.last_retry(),
            now,
            "Con le levette ferme, allontanati con il joypad acceso finché G-Controller non lo \
             dà per perso, oppure togli le batterie (non il pulsante di spegnimento)."
                .into(),
        )
    }

    fn stall_verdict(&self, now: Instant, out: &mut Out) -> StepVerdict {
        for &(t, _) in self.triggers.upto(now) {
            if let Some(i) = self.issue_at(t, true) {
                let r = Retry::pilot(format!("al comando {}", self.cause(&i, t)));
                if let Some(v) = out.retry(r) {
                    return v;
                }
                continue;
            }
            out.done(SubKey::StallPressed, Vec::new());
            out.fail_on(SubKey::StallDetected);
            let Some((l, h, _)) = self.losses(t, now).first().copied() else {
                if now <= t + STALL_MAX {
                    return StepVerdict::Waiting(
                        "Lettura bloccata: aspetto che G-Controller la veda ferma.".into(),
                    );
                }
                let h = self
                    .healths
                    .at(now)
                    .map_or("ignota", |e| health_word(e.1 .0));
                return StepVerdict::Failed(format!(
                    "Nessuna perdita del joypad entro {} da «Blocca la lettura» (scelta della \
                     procedura): la salute è rimasta «{h}».",
                    ms(STALL_MAX)
                ));
            };
            let after = l.saturating_duration_since(t);
            if h != PadHealth::Stale {
                return StepVerdict::Failed(format!(
                    "Con la lettura bloccata la salute del joypad è diventata «{}» invece di \
                     «{}», {} dopo l'ultima lettura.",
                    health_word(h),
                    health_word(PadHealth::Stale),
                    ms(after)
                ));
            }
            if !(STALL_MIN..=STALL_MAX).contains(&after) {
                return StepVerdict::Failed(format!(
                    "G-Controller ha visto la lettura ferma {} dopo l'ultima lettura: deve essere \
                     fra {} e {} (scelta della procedura).",
                    ms(after),
                    ms(STALL_MIN),
                    ms(STALL_MAX)
                ));
            }
            out.measures
                .push(("Rilevato dopo «Blocca la lettura»".to_owned(), after));
            out.done(
                SubKey::StallDetected,
                vec![
                    SubFact::Health(h),
                    SubFact::Elapsed {
                        ms: subs::millis(after),
                        min_ms: Some(subs::millis(STALL_MIN)),
                        max_ms: subs::millis(STALL_MAX),
                    },
                ],
            );
            match self.judge_loss(l, now, out) {
                Attempt::Retry(r) => {
                    if let Some(v) = out.retry(r) {
                        return v;
                    }
                }
                Attempt::Verdict(v) => return v,
            }
        }
        self.waiting(
            out.last_retry(),
            now,
            format!(
                "Tieni il rollio in fondo per almeno {} e premi «Blocca la lettura».",
                secs(LOSS_HOLD_MIN)
            ),
        )
    }

    /// Una perdita a `l` a scheda armata: condizioni, poi levette neutre mandate di continuo,
    /// eco al centro che ci resta, disarmo normale accettato e HEARTBEAT disarmato.
    fn judge_loss(&self, l: Instant, now: Instant, out: &mut Out) -> Attempt {
        if let Some(i) = self.issue_at(l, false) {
            return Attempt::Retry(Retry::pilot(format!("alla perdita {}", self.cause(&i, l))));
        }
        let Some(travel) = self.travel else {
            return Attempt::Retry(Retry::pilot(
                "canali della scheda non letti o senza corsa (RCn_MIN, RCn_MAX, RCn_TRIM): eco \
                 non verificabile"
                    .into(),
            ));
        };
        // Il rollio in fondo prima della perdita (al giro della perdita un joypad scollegato
        // ha già le levette a zero), tenuto abbastanza e visto dalla scheda: il rollio non ha
        // funzioni d'armamento, e l'eco al centro dopo la perdita prova che G-Controller ha
        // mandato il neutro.
        let Some(&(last_at, last)) = self.shaped.before(l) else {
            return Attempt::Retry(Retry::pilot(
                "nessuna levetta ricevuta prima della perdita".into(),
            ));
        };
        let dir = Dir::of(&last).filter(|d| matches!(d, Dir::RollRight | Dir::RollLeft));
        let Some(dir) = dir else {
            return Attempt::Retry(Retry::pilot(format!(
                "alla perdita il rollio non era tenuto in fondo da solo ({})",
                why_not(&last)
            )));
        };
        let hold_start = hold_start(
            &self.shaped.items[..self.shaped.items.partition_point(|e| e.0 < l)],
            dir,
        )
        .unwrap_or(last_at);
        let held = l.saturating_duration_since(hold_start);
        if held < LOSS_HOLD_MIN {
            return Attempt::Retry(Retry::pilot(format!(
                "rollio tenuto {} prima della perdita: serve almeno {}",
                ms(held),
                secs(LOSS_HOLD_MIN)
            )));
        }
        match self.beats.before(l) {
            Some((t, h)) if *t > hold_start && h.armed => {}
            _ => {
                return Attempt::Retry(Retry::pilot(
                    "nessun HEARTBEAT armato ricevuto dopo l'inizio del rollio tenuto: tieni il \
                     rollio più a lungo prima di perdere il joypad"
                        .into(),
                ))
            }
        }
        match self.echoes.before(l) {
            Some((t, ch))
                if l.saturating_duration_since(*t) <= ECHO_RECENT
                    && *t >= hold_start + ECHO_STABLE =>
            {
                if travel.side(0, ch[0]) != dir.side() {
                    return Attempt::Retry(Retry {
                        text: format!(
                            "alla perdita l'eco del canale 1 era a {} µs: con il comando «{}» \
                             serve {} {} µs",
                            ch[0],
                            dir.name(),
                            side_words(dir.side()),
                            travel.threshold(0, dir.side())
                        ),
                        defect: Some(Defect::EchoRoll),
                    });
                }
            }
            Some((t, _)) if l.saturating_duration_since(*t) <= ECHO_RECENT => {
                return Attempt::Retry(Retry::pilot(format!(
                    "l'ultima eco prima della perdita è di {} dopo l'inizio del rollio: ne \
                     servono almeno {}; tieni il rollio più a lungo",
                    ms(t.saturating_duration_since(hold_start)),
                    secs(ECHO_STABLE)
                )))
            }
            _ => {
                return Attempt::Retry(Retry::pilot(format!(
                    "nessun RC_CHANNELS nell'ultimo {} prima della perdita",
                    secs(ECHO_RECENT)
                )))
            }
        }
        out.done(SubKey::RollOnly, vec![subs::stick_fact(&last, 1)]);
        out.done(
            SubKey::RollHeld,
            vec![
                subs::stick_fact(&last, 1),
                SubFact::Held {
                    ms: subs::millis(held),
                    need_ms: subs::millis(LOSS_HOLD_MIN),
                },
                SubFact::Echo {
                    ch: 1,
                    us: self.echoes.before(l).map(|e| e.1[0]),
                    limit: Some(travel.threshold(0, dir.side())),
                    above: dir.side() == Side::High,
                },
            ],
        );

        if let Some((t, r)) = self.loiter_ack(l, now) {
            out.measures.push((
                format!("Loiter {}", result_words(r)),
                t.saturating_duration_since(l),
            ));
        }
        let echo_end = l + LOSS_ECHO_WITHIN;
        let disarm_end = l + LOSS_DISARM_WITHIN;
        let since = |t: Instant| ms(t.saturating_duration_since(l));
        let disarmed = self.first_disarmed(l, disarm_end, now);
        // Fin dove il flusso deve continuare e levette ed eco restare al centro.
        let close = disarmed.map_or(now.min(disarm_end), |d| d.0);
        let mut missing = Vec::new();

        if let Some((t, _)) = self.stops.between(l, close).first() {
            return Attempt::Verdict(StepVerdict::Failed(format!(
                "Il flusso dei MANUAL_CONTROL si è fermato {} dopo la perdita, prima \
                 dell'HEARTBEAT disarmato: con la scheda che può essere armata non deve mai \
                 fermarsi.",
                since(*t)
            )));
        }
        if let Some((t, s)) = self
            .texts
            .between(l, close)
            .iter()
            .find(|(_, s)| radio_failsafe(s))
        {
            return Attempt::Verdict(StepVerdict::Failed(format!(
                "La scheda ha annunciato il failsafe radio («{s}») {} dopo la perdita: ha visto \
                 fermarsi il flusso dei MANUAL_CONTROL, che doveva continuare al centro.",
                since(*t)
            )));
        }
        let sents = self.sents.between(l, close);
        if let Some((t, mc)) = sents.iter().find(|(_, mc)| *mc != ManualControl::NEUTRAL) {
            return Attempt::Verdict(StepVerdict::Failed(format!(
                "Dopo la perdita G-Controller ha mandato levette non al centro: MANUAL_CONTROL \
                 {} a {} dalla perdita.",
                mc_words(mc),
                since(*t)
            )));
        }
        if !sents.iter().any(|(t, _)| *t <= echo_end) {
            if now > echo_end {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Nessun MANUAL_CONTROL al centro registrato entro {} dalla perdita: il \
                     flusso neutro non è verificato.",
                    secs(LOSS_ECHO_WITHIN)
                )));
            }
            missing.push("MANUAL_CONTROL al centro".to_owned());
        } else {
            out.mark(
                SubKey::NeutralFlow,
                SubState::Done,
                Vec::new(),
                disarmed.is_none(),
            );
        }

        let window = self.echoes.between(l, echo_end.min(now));
        match window.iter().find(|(_, ch)| travel.centred(ch)) {
            Some(&(e, _)) => {
                if let Some((t, ch)) = self
                    .echoes
                    .between(e, close)
                    .iter()
                    .find(|(_, ch)| !travel.centred(ch))
                {
                    return Attempt::Verdict(StepVerdict::Failed(format!(
                        "L'eco della scheda è uscita dal centro {} dopo la perdita, prima del \
                         disarmo: {} µs (centro {}).",
                        since(*t),
                        channels(ch),
                        travel.centre_words()
                    )));
                }
                out.mark(
                    SubKey::EchoCentre,
                    SubState::Done,
                    vec![SubFact::Elapsed {
                        ms: subs::millis(e.saturating_duration_since(l)),
                        min_ms: None,
                        max_ms: subs::millis(LOSS_ECHO_WITHIN),
                    }],
                    disarmed.is_none(),
                );
            }
            None if now > echo_end => {
                return Attempt::Verdict(StepVerdict::Failed(match window.last() {
                    Some((t, ch)) => format!(
                        "Eco della scheda non al centro ({}) entro {} dalla perdita (scelta della \
                         procedura): l'ultima, {} dopo, era {} µs.",
                        travel.centre_words(),
                        secs(LOSS_ECHO_WITHIN),
                        since(*t),
                        channels(ch)
                    ),
                    None => format!(
                        "Nessun RC_CHANNELS dalla scheda entro {} dalla perdita: eco al centro \
                         ({}) non verificata.",
                        secs(LOSS_ECHO_WITHIN),
                        travel.centre_words()
                    ),
                }))
            }
            None => missing.push("eco al centro".to_owned()),
        }

        let disarm = self
            .acks
            .between(l, disarm_end.min(now))
            .iter()
            .find(|(_, (c, _))| *c == VehicleCommand::Disarm)
            .copied();
        let accepted_at = disarm
            .filter(|e| e.1 .1 == CommandResult::Accepted)
            .map(|e| e.0);
        match disarm {
            Some((t, (_, CommandResult::Accepted))) => out.done(
                SubKey::DisarmAccepted,
                vec![SubFact::Elapsed {
                    ms: subs::millis(t.saturating_duration_since(l)),
                    min_ms: None,
                    max_ms: subs::millis(LOSS_DISARM_WITHIN),
                }],
            ),
            // ArduCopter disarma solo a terra: una scheda che si crede in volo (al banco, un
            // decollo di AltHold senza spinta) rifiuta, e si spegne solo con il gesto.
            Some((t, (_, r))) => {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Disarmo normale {} ({} dopo la perdita): doveva essere accettato. Se la \
                     scheda si crede in volo, spegni con {}.",
                    result_words(r),
                    since(t),
                    self.setup.kill_gesture
                )))
            }
            None if now > disarm_end => {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Nessuna risposta al disarmo normale entro {} dalla perdita (scelta della \
                     procedura): doveva essere accettato.",
                    secs(LOSS_DISARM_WITHIN)
                )))
            }
            None => missing.push("disarmo normale accettato".to_owned()),
        }

        if let Some((d, _)) = disarmed {
            out.done(
                SubKey::DisarmedBeat,
                vec![SubFact::Elapsed {
                    ms: subs::millis(d.saturating_duration_since(l)),
                    min_ms: None,
                    max_ms: subs::millis(LOSS_DISARM_WITHIN),
                }],
            );
        }
        match disarmed {
            Some((d, _)) if missing.is_empty() => {
                if let Some(r) = accepted_at.and_then(|a| self.disarm_unproven(l, a, d)) {
                    return Attempt::Retry(r);
                }
                if let Some(r) = self.auto_disarm_could(l, d) {
                    return Attempt::Retry(r);
                }
                return Attempt::Verdict(StepVerdict::Passed);
            }
            Some(_) => {}
            None if now > disarm_end => {
                return Attempt::Verdict(StepVerdict::Failed(
                    match self.last_beat(l, disarm_end, now) {
                        Some((t, h)) => format!(
                            "HEARTBEAT {} dopo la perdita: la scheda è ancora {}, doveva \
                             disarmare entro {} (scelta della procedura).",
                            since(t),
                            h.describe(),
                            secs(LOSS_DISARM_WITHIN)
                        ),
                        None => format!(
                            "Nessun HEARTBEAT entro {} dalla perdita: disarmo non verificato.",
                            secs(LOSS_DISARM_WITHIN)
                        ),
                    },
                ));
            }
            None => missing.push("HEARTBEAT disarmato".to_owned()),
        }
        Attempt::Verdict(StepVerdict::Waiting(format!(
            "Joypad perso: aspetto {}.",
            missing.join(", ")
        )))
    }

    fn loiter_ack(&self, l: Instant, now: Instant) -> Option<(Instant, CommandResult)> {
        let loiter = VehicleCommand::SetMode(FlightMode::Loiter);
        self.acks
            .between(l, now)
            .iter()
            .find(|(_, (c, _))| *c == loiter)
            .map(|&(t, (_, r))| (t, r))
    }

    // ---- Passi 5 e 7: failsafe radio della scheda ----

    fn failsafe_verdict(&self, now: Instant, out: &mut Out) -> StepVerdict {
        for &(t, _) in self.triggers.upto(now) {
            let attempt = match self.issue_at(t, true) {
                Some(i) => {
                    Attempt::Retry(Retry::pilot(format!("al comando {}", self.cause(&i, t))))
                }
                None => self.judge_failsafe(t, now, out),
            };
            match attempt {
                Attempt::Retry(r) => {
                    if let Some(v) = out.retry(r) {
                        return v;
                    }
                }
                Attempt::Verdict(v) => return v,
            }
        }
        let action = if self.step == BenchStep::StopStream {
            "Premi «Ferma l'invio»."
        } else {
            "Premi «Silenzia tutto»."
        };
        self.waiting(out.last_retry(), now, action.into())
    }

    /// Il comando di prova a `t`: il testo del failsafe radio, poi l'HEARTBEAT disarmato.
    fn judge_failsafe(&self, t: Instant, now: Instant, out: &mut Out) -> Attempt {
        let end = t + FAILSAFE_WITHIN;
        let upto = end.min(now);
        let disarm = self.first_disarmed(t, end, now);
        let text = self
            .texts
            .between(t, upto)
            .iter()
            .find(|(_, s)| radio_failsafe(s))
            .map(|(a, s)| (*a, s.clone()));
        let critical = self
            .beats
            .between(t, upto)
            .iter()
            .find(|(_, h)| h.critical)
            .map(|e| e.0);
        let since = |a: Instant| ms(a.saturating_duration_since(t));
        let within = |a: Instant| SubFact::Elapsed {
            ms: subs::millis(a.saturating_duration_since(t)),
            min_ms: None,
            max_ms: subs::millis(FAILSAFE_WITHIN),
        };
        out.done(SubKey::Pressed, Vec::new());
        if let Some(&(a, _)) = self.stops.between(t, upto).first() {
            out.done(SubKey::StreamStopped, vec![within(a)]);
        }
        if let Some((a, _)) = &text {
            out.done(SubKey::RadioFailsafe, vec![within(*a)]);
        }
        if let Some((d, _)) = disarm {
            out.done(SubKey::DisarmedBeat, vec![within(d)]);
        }
        // Armata e non CRITICAL oltre RC_FS_TIMEOUT più lungo più il margine: il failsafe
        // radio è mancato davvero.
        let late = t + RC_FS_LATEST + FAILSAFE_REACTION;
        if let Some((h_at, _)) = self
            .beats
            .between(late, upto)
            .iter()
            .find(|(a, h)| h.armed && !h.critical && disarm.is_none_or(|d| *a < d.0))
        {
            return Attempt::Verdict(StepVerdict::Failed(format!(
                "HEARTBEAT armato e non CRITICAL {} dopo il comando: il failsafe radio non è \
                 scattato entro RC_FS_TIMEOUT (fino a {}) più {} (scelta della procedura).",
                since(*h_at),
                secs(RC_FS_LATEST),
                ms(FAILSAFE_REACTION)
            )));
        }
        let window = disarm.map_or(DISARM_ANSWER_WINDOW, |(d, _)| self.answer_window(t, d));
        if let Some((d, h)) = disarm {
            // Un disarmo mandato da G-Controller: il disarmo può venire da lì, qualunque sia
            // l'ordine del testo del failsafe. La sua risposta può arrivare dopo l'HEARTBEAT
            // disarmato (prima risposta persa, poi ripetuta) o non arrivare mai: si cerca fino
            // a `DISARM_ANSWER_WINDOW` dopo l'HEARTBEAT, allargata dei giri saltati dal thread
            // del pilota (N-7), con ogni esito tranne «mai partito». Mai un superamento.
            let commanded = self
                .acks
                .between(t, (d + window).min(now))
                .iter()
                .find(|(_, (c, r))| is_disarm(c) && sent(r))
                .map(|e| (e.0, e.1 .1));
            if let Some((c, result)) = commanded {
                // N-6: il gesto del pilota conta solo se è venuto prima o allo stesso istante
                // del primo invio del disarmo (`CommandSent`). Senza invii registrati, la
                // stima: prima della risposta, e con «nessuna risposta» prima del primo invio
                // possibile (la risposta mancata si registra dopo tutti i tentativi).
                let fallback = if result == CommandResult::NoAck {
                    c.checked_sub(COMMAND_RETRY.saturating_mul(COMMAND_ATTEMPTS as u32))
                        .unwrap_or(t)
                } else {
                    c
                };
                let by_gesture = self.gesture_before_send(t, c, fallback, |x| {
                    *x == Action::ArmDisarm || *x == Action::Kill
                });
                return Attempt::Retry(if by_gesture {
                    Retry::pilot(format!(
                        "il disarmo viene dal gesto di disarmo del pilota ({} dopo il comando di \
                         prova), non dal failsafe radio: durante il silenzio non toccare i gesti",
                        since(c)
                    ))
                } else {
                    Retry {
                        text: format!(
                            "il disarmo viene da un comando di disarmo di G-Controller ({}, {} \
                             dopo il comando di prova), senza un gesto del pilota, non dal \
                             failsafe radio",
                            result_words(result),
                            since(c)
                        ),
                        defect: Some(Defect::CommandedDisarm),
                    }
                });
            }
            // Il disarmo viene dal failsafe radio se il testo l'ha preceduto, oppure se
            // l'HEARTBEAT del disarmo è CRITICAL e il testo arriva nella finestra.
            let sign_ok = text.as_ref().is_some_and(|x| x.0 <= d || h.critical);
            if !sign_ok {
                return Attempt::Retry(match (critical, &text) {
                    (Some(_), None) if now <= end => {
                        // Il testo può ancora arrivare.
                        return Attempt::Verdict(StepVerdict::Waiting(
                            "Disarmo con system_status CRITICAL visto: aspetto il testo del \
                             failsafe radio."
                                .into(),
                        ));
                    }
                    (Some(c), None) => Retry::pilot(format!(
                        "non verificato: CRITICAL {} dopo il comando e il disarmo, ma il testo del \
                         failsafe radio non è arrivato (CRITICAL non dice quale failsafe)",
                        since(c)
                    )),
                    _ => Retry::pilot(match self.setup.disarm_delay {
                        Some(z) if z.is_zero() => format!(
                            "la scheda ha disarmato {} dopo il comando senza annunciare prima il \
                             failsafe radio (DISARM_DELAY 0 letto: non dal disarmo automatico)",
                            since(d)
                        ),
                        _ => format!(
                            "la scheda ha disarmato {} dopo il comando senza annunciare prima il \
                             failsafe radio: forse il disarmo automatico ({}); {}",
                            since(d),
                            self.setup.delay_words(),
                            if self.setup.disarm_halves {
                                "fai la prova subito dopo aver armato"
                            } else {
                                "tieni la salita al centro"
                            }
                        ),
                    }),
                });
            }
        }
        if let Some((a, s)) = &text {
            out.measures.push((
                format!("Testo del failsafe radio «{s}»"),
                a.saturating_duration_since(t),
            ));
        }
        if let Some(c) = critical {
            out.measures.push((
                "system_status CRITICAL".to_owned(),
                c.saturating_duration_since(t),
            ));
        }
        if self.step == BenchStep::MuteAll {
            if let Some((d, _)) = disarm {
                out.measures.push((
                    "HEARTBEAT disarmato".to_owned(),
                    d.saturating_duration_since(t),
                ));
            }
        }
        Attempt::Verdict(match (&text, disarm) {
            (Some(_), Some((d, _))) if now <= d + window => StepVerdict::Waiting(
                "Failsafe radio e disarmo visti: controllo che nessun disarmo sia partito da \
                 G-Controller."
                    .into(),
            ),
            (Some(_), Some(_)) => {
                out.done(SubKey::NoGcsDisarm, Vec::new());
                StepVerdict::Passed
            }
            (None, _) if now <= end => StepVerdict::Waiting(
                "Aspetto il failsafe radio della scheda (STATUSTEXT «Radio Failsafe»).".into(),
            ),
            (Some(_), None) if now <= end => StepVerdict::Waiting(
                "Failsafe radio annunciato: aspetto l'HEARTBEAT disarmato.".into(),
            ),
            (None, _) => StepVerdict::Failed(format!(
                "Nessun STATUSTEXT «Radio Failsafe» entro {} dal comando (scelta della \
                 procedura): il failsafe radio non è annunciato.",
                secs(FAILSAFE_WITHIN)
            )),
            (Some((a, s)), None) => {
                let last = self.last_beat(t, end, now).map_or_else(
                    || "nessun HEARTBEAT".to_owned(),
                    |(_, h)| format!("l'ultimo HEARTBEAT diceva {}", h.describe()),
                );
                StepVerdict::Failed(format!(
                    "Failsafe radio annunciato {} dopo il comando («{s}»), ma nessun HEARTBEAT \
                     disarmato entro {} (scelta della procedura): {last}.",
                    since(*a),
                    secs(FAILSAFE_WITHIN)
                ))
            }
        })
    }

    // ---- Passo 9: spegni i motori ----

    fn kill_verdict(&self, now: Instant, out: &mut Out) -> StepVerdict {
        let hold = secs(hold_time(&Action::Kill));
        let kill = &self.setup.kill_gesture;
        let kills = self.kills.upto(now);
        for (p1, &(s1, g)) in kills.iter().enumerate() {
            if g != KillGesture::Started {
                continue;
            }
            let attempt = match self.issue_at(s1, true) {
                Some(i) => Attempt::Retry(Retry::pilot(format!(
                    "alla partenza del gesto {}",
                    self.cause(&i, s1)
                ))),
                None => self.kill_attempt(p1, kills, now, out),
            };
            match attempt {
                Attempt::Retry(r) => {
                    if let Some(v) = out.retry(r) {
                        return v;
                    }
                }
                Attempt::Verdict(v) => return v,
            }
        }
        self.waiting(
            out.last_retry(),
            now,
            format!("Prima fase: premi {kill} e lascia prima di {hold}."),
        )
    }

    /// Il gesto partito a `kills[p1]`: prima il rilascio anticipato, poi lo scatto.
    fn kill_attempt(
        &self,
        p1: usize,
        kills: &[(Instant, KillGesture)],
        now: Instant,
        out: &mut Out,
    ) -> Attempt {
        let hold = secs(hold_time(&Action::Kill));
        let kill = &self.setup.kill_gesture;
        let s1 = kills[p1].0;
        out.done(SubKey::KillPress, Vec::new());
        let later = kills.get(p1 + 1..).unwrap_or(&[]);
        let force = |from: Instant, to: Instant| {
            self.acks
                .between(from, to.min(now))
                .iter()
                .filter(|(_, (c, _))| *c == VehicleCommand::ForceDisarm)
                .map(|&(t, (_, r))| (t, r))
                .collect::<Vec<_>>()
        };
        let release = match later.first() {
            None => {
                return Attempt::Verdict(StepVerdict::Waiting(format!(
                    "Lascia {kill} prima di {hold}."
                )))
            }
            Some(&(f, KillGesture::Fired)) => {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "{kill} tenuto fino allo spegnimento alla prima pressione ({} dalla partenza \
                     del gesto): la prima fase vuole il rilascio prima di {hold}. Riarma e ripeti \
                     il passo.",
                    ms(f.saturating_duration_since(s1))
                )))
            }
            Some(&(_, KillGesture::Started)) => {
                return Attempt::Verdict(StepVerdict::Failed(
                    "Il gesto di «Spegni i motori» è ripartito senza essere stato annullato: dati \
                     del motore dei gesti incoerenti, ripeti il passo."
                        .into(),
                ))
            }
            Some(&(_, KillGesture::Cancelled(why @ (KillCancel::PadLost | KillCancel::Reset)))) => {
                let why = if why == KillCancel::PadLost {
                    "dalla perdita del joypad"
                } else {
                    "da una perdita del joypad o da un azzeramento del motore dei gesti"
                };
                return Attempt::Retry(Retry::pilot(format!(
                    "il gesto è stato annullato {why}, non dal rilascio"
                )));
            }
            Some(&(c, KillGesture::Cancelled(KillCancel::Released))) => c,
        };
        let early = release.saturating_duration_since(s1);
        out.measures.push((
            "Rilascio anticipato dopo la partenza del gesto".to_owned(),
            early,
        ));
        out.done(
            SubKey::KillRelease,
            vec![SubFact::Elapsed {
                ms: subs::millis(early),
                min_ms: None,
                max_ms: subs::millis(hold_time(&Action::Kill)),
            }],
        );
        let phase1_end = release + KILL_EARLY_WINDOW;
        if let Some(&(t, r)) = force(s1, phase1_end).first() {
            return Attempt::Verdict(StepVerdict::Failed(format!(
                "Spegnimento dei motori {} ({} dalla partenza del gesto) con il gesto lasciato \
                 dopo {}: non doveva partire.",
                result_words(r),
                ms(t.saturating_duration_since(s1)),
                ms(early)
            )));
        }
        let after = later.get(1..).unwrap_or(&[]);
        if let Some((t, _)) = after
            .iter()
            .find(|(t, g)| *g == KillGesture::Started && *t < phase1_end)
        {
            return Attempt::Verdict(StepVerdict::Failed(format!(
                "{kill} premuti di nuovo {} dopo il rilascio, prima della fine della prima fase \
                 ({} dal rilascio): ripeti il passo.",
                ms(t.saturating_duration_since(release)),
                secs(KILL_EARLY_WINDOW)
            )));
        }
        match self.span(s1, phase1_end, true, now) {
            Span::Held => out.done(SubKey::KillQuiet, Vec::new()),
            Span::Pending => {
                return Attempt::Verdict(StepVerdict::Waiting(format!(
                    "Prima fase: controllo per {} dal rilascio che i motori restino accesi.",
                    secs(KILL_EARLY_WINDOW)
                )))
            }
            Span::Broken(t, h) => {
                // Nessuno spegnimento comandato (controllato sopra). Un disarmo accettato: dal
                // gesto del pilota è causa del pilota, senza gesto è un difetto.
                if let Some(c) = self
                    .acks
                    .between(s1, t)
                    .iter()
                    .find(|(_, (cmd, r))| is_disarm(cmd) && *r == CommandResult::Accepted)
                    .map(|e| e.0)
                {
                    // N-6: il gesto conta solo prima o allo stesso istante del primo invio del
                    // disarmo.
                    let by_gesture =
                        self.gesture_before_send(s1, c, c, |x| *x == Action::ArmDisarm);
                    return Attempt::Retry(if by_gesture {
                        Retry::pilot(
                            "nella prima fase il pilota ha disarmato con il gesto «Arma / \
                             disarma»: riarma e ripeti senza toccarlo"
                                .into(),
                        )
                    } else {
                        Retry {
                            text: format!(
                                "nella prima fase è partito un disarmo accettato ({} dalla \
                                 partenza del gesto) senza un gesto del pilota",
                                ms(c.saturating_duration_since(s1))
                            ),
                            defect: Some(Defect::PhaseOneCommand),
                        }
                    });
                }
                // Vicino a DISARM_DELAY è una causa del pilota, non un difetto.
                if let Some(r) = self.auto_disarm_could(s1, t) {
                    return Attempt::Retry(r);
                }
                return Attempt::Retry(Retry {
                    text: format!(
                        "nella prima fase la scheda è risultata {} ({} dalla partenza del \
                         gesto) senza nessuno spegnimento registrato, lontano da DISARM_DELAY \
                         ({}){}",
                        h.describe(),
                        ms(t.saturating_duration_since(s1)),
                        self.setup.delay_words(),
                        if self.rudder_disarm_possible(t) {
                            "; imbardata a sinistra con la salita in fondo vista prima \
                             (ARMING_RUDDER)"
                        } else {
                            ""
                        }
                    ),
                    defect: Some(Defect::PhaseOneDisarm),
                });
            }
            Span::Unknown(why) => {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Scheda armata per {} dopo il rilascio anticipato non verificata: {why}.",
                    secs(KILL_EARLY_WINDOW)
                )))
            }
        }

        // Seconda fase: lo scatto del gesto.
        for &(f, g) in after.iter().filter(|e| e.0 >= phase1_end) {
            if g != KillGesture::Fired {
                continue;
            }
            // n-2 della ri-revisione 2: uno spegnimento partito prima dello scatto (il primo
            // invio è all'istante dell'ordine) non passa per la risposta allo scatto, anche
            // con la risposta registrata al giro dopo lo scatto.
            if let Some(&(t, _)) = self
                .sends
                .between(s1, f)
                .iter()
                .find(|(t, c)| *c == VehicleCommand::ForceDisarm && *t < f)
            {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Spegnimento dei motori partito {} prima dello scatto del gesto: non doveva \
                     partire.",
                    ms(f.saturating_duration_since(t))
                )));
            }
            if let Some(&(t, r)) = force(phase1_end, f).iter().find(|e| e.0 < f) {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Spegnimento dei motori {} {} prima dello scatto del gesto: non doveva \
                     partire.",
                    result_words(r),
                    ms(f.saturating_duration_since(t))
                )));
            }
            out.done(SubKey::KillHold, Vec::new());
            let attempt = match self.issue_at(f, true) {
                Some(i) => Attempt::Retry(Retry::pilot(format!(
                    "allo scatto del gesto {}",
                    self.cause(&i, f)
                ))),
                None => self.judge_kill(f, now, out),
            };
            match attempt {
                Attempt::Retry(r) => {
                    if let Some(v) = out.retry(r) {
                        return Attempt::Verdict(v);
                    }
                }
                Attempt::Verdict(v) => return Attempt::Verdict(v),
            }
        }
        // Uno spegnimento che non risponde a nessuno scatto del gesto.
        let fired: Vec<Instant> = after
            .iter()
            .filter(|e| e.1 == KillGesture::Fired)
            .map(|e| e.0)
            .collect();
        let unprompted = force(phase1_end, now).into_iter().find(|(t, _)| {
            !fired
                .iter()
                .any(|f| *f <= *t && *t <= *f + KILL_DISARM_WITHIN)
        });
        if let Some((t, r)) = unprompted {
            return Attempt::Verdict(StepVerdict::Failed(format!(
                "Spegnimento dei motori {} {} dopo la fine della prima fase, senza lo scatto \
                 del gesto: non doveva partire.",
                result_words(r),
                ms(t.saturating_duration_since(phase1_end))
            )));
        }
        let action = format!(
            "Prima fase superata. Ora disarma ({}), riarma e subito tieni {kill} per {hold}.",
            self.setup.arm_gesture
        );
        Attempt::Verdict(self.waiting(out.last_retry(), now, action))
    }

    /// Lo scatto del gesto a `f`: spegnimento accettato e HEARTBEAT disarmato.
    fn judge_kill(&self, f: Instant, now: Instant, out: &mut Out) -> Attempt {
        let end = f + KILL_DISARM_WITHIN;
        let since = |t: Instant| ms(t.saturating_duration_since(f));
        let mut missing = Vec::new();
        let ack = self
            .acks
            .between(f, end.min(now))
            .iter()
            .find(|(_, (c, _))| *c == VehicleCommand::ForceDisarm)
            .copied();
        let accepted_at = ack
            .filter(|e| e.1 .1 == CommandResult::Accepted)
            .map(|e| e.0);
        match ack {
            Some((t, (_, CommandResult::Accepted))) => {
                out.measures.push((
                    "Spegnimento accettato dopo lo scatto".to_owned(),
                    t.saturating_duration_since(f),
                ));
                out.done(
                    SubKey::KillAccepted,
                    vec![SubFact::Elapsed {
                        ms: subs::millis(t.saturating_duration_since(f)),
                        min_ms: None,
                        max_ms: subs::millis(KILL_DISARM_WITHIN),
                    }],
                );
            }
            Some((t, (_, r))) => {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Spegnimento dei motori {} ({} dopo lo scatto): doveva essere accettato.",
                    result_words(r),
                    since(t)
                )))
            }
            None if now > end => {
                return Attempt::Verdict(StepVerdict::Failed(format!(
                    "Nessuna risposta allo spegnimento dei motori entro {} dallo scatto (scelta \
                     della procedura).",
                    secs(KILL_DISARM_WITHIN)
                )))
            }
            None => missing.push("spegnimento accettato"),
        }
        match self.first_disarmed(f, end, now) {
            Some((t, _)) => {
                out.measures.push((
                    "HEARTBEAT disarmato dopo lo scatto".to_owned(),
                    t.saturating_duration_since(f),
                ));
                out.done(
                    SubKey::KillDisarmed,
                    vec![SubFact::Elapsed {
                        ms: subs::millis(t.saturating_duration_since(f)),
                        min_ms: None,
                        max_ms: subs::millis(KILL_DISARM_WITHIN),
                    }],
                );
                if missing.is_empty() {
                    if let Some(r) = accepted_at.and_then(|a| self.disarm_unproven(f, a, t)) {
                        return Attempt::Retry(r);
                    }
                    if let Some(r) = self.auto_disarm_could(f, t) {
                        return Attempt::Retry(r);
                    }
                }
            }
            None if now > end => {
                return Attempt::Verdict(StepVerdict::Failed(match self.last_beat(f, end, now) {
                    Some((t, h)) => format!(
                        "HEARTBEAT {} dopo lo scatto: la scheda è ancora {}, doveva disarmare \
                         entro {} (scelta della procedura).",
                        since(t),
                        h.describe(),
                        secs(KILL_DISARM_WITHIN)
                    ),
                    None => format!(
                        "Nessun HEARTBEAT entro {} dallo scatto: spegnimento non verificato.",
                        secs(KILL_DISARM_WITHIN)
                    ),
                }))
            }
            None => missing.push("HEARTBEAT disarmato"),
        }
        Attempt::Verdict(if missing.is_empty() {
            StepVerdict::Passed
        } else {
            StepVerdict::Waiting(format!("Gesto scattato: aspetto {}.", missing.join(", ")))
        })
    }
}

/// Da quando la direzione `dir` è tenuta fino all'ultima voce di `items`: l'inizio della serie
/// finale di voci con quella direzione; `None` se l'ultima voce non la ha.
fn hold_start(items: &[(Instant, Sticks)], dir: Dir) -> Option<Instant> {
    items
        .iter()
        .rev()
        .take_while(|e| Dir::of(&e.1) == Some(dir))
        .last()
        .map(|e| e.0)
}

/// Imbardata a destra tenuta da `RUDDER_SAFE_HOLD` a `t`: non conta più, e si avvisa.
fn rudder_check(w: &mut Sweep, t: Instant) {
    if let Some(y) = w.yaw_since {
        if t.saturating_duration_since(y) >= RUDDER_SAFE_HOLD {
            w.rudder_warn = Some(y + RUDDER_SAFE_HOLD);
            w.yaw_candidate = None;
        }
    }
}

/// Come gli HEARTBEAT hanno visto la scheda in un intervallo.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Span {
    /// Sempre nello stato voluto, fino a un HEARTBEAT alla fine o dopo.
    Held,
    /// Finora nello stato voluto; l'HEARTBEAT che chiude l'intervallo deve ancora arrivare.
    Pending,
    /// Un HEARTBEAT in un altro stato, con il suo istante.
    Broken(Instant, Hb),
    /// Stato non verificato, con il perché.
    Unknown(String),
}

/// Si può salvare la prova superata? Mai quella fatta con la SITL.
pub fn can_record_pass(board_is_sitl: bool) -> Result<(), &'static str> {
    if board_is_sitl {
        Err("La prova fatta con SITL non vale per la scheda vera")
    } else {
        Ok(())
    }
}

fn is_disarm(c: &VehicleCommand) -> bool {
    matches!(c, VehicleCommand::Disarm | VehicleCommand::ForceDisarm)
}

/// Un comando partito davvero verso la scheda: ogni esito tranne «mai partito».
fn sent(r: &CommandResult) -> bool {
    !matches!(r, CommandResult::NotSent | CommandResult::Refused(_))
}

/// Un annuncio del failsafe radio, mai la sua fine («… Cleared») né il failsafe GCS.
fn radio_failsafe(text: &str) -> bool {
    let t = text.to_lowercase();
    (t.contains("radio failsafe") || t.contains("radio + battery failsafe"))
        && !t.contains("cleared")
}

fn channels(ch: &[u16; 4]) -> String {
    let v: Vec<String> = ch.iter().map(u16::to_string).collect();
    v.join(", ")
}

/// L'asse grezzo che si sposta di più fra due letture, e di quanto.
fn raw_shift(a: &[f32; AXES], b: &[f32; AXES]) -> (usize, f32) {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).abs())
        .enumerate()
        .fold(
            (0, 0.0),
            |best, (i, v)| if v > best.1 { (i, v) } else { best },
        )
}

/// Il nome di un asse grezzo del joypad, per i testi.
fn axis_words(i: usize) -> &'static str {
    match PadAxis::ALL.get(i) {
        Some(PadAxis::LeftX) => "levetta sinistra orizzontale",
        Some(PadAxis::LeftY) => "levetta sinistra verticale",
        Some(PadAxis::RightX) => "levetta destra orizzontale",
        Some(PadAxis::RightY) => "levetta destra verticale",
        Some(PadAxis::LeftTrigger) => "grilletto sinistro",
        Some(PadAxis::RightTrigger) => "grilletto destro",
        None => "asse ignoto",
    }
}

fn sticks_words(s: &Sticks) -> String {
    let v: Vec<String> = AXIS_NAMES
        .iter()
        .zip(axes(s))
        .map(|(n, x)| format!("{n} {}", num(x)))
        .collect();
    v.join(", ")
}

fn mc_words(mc: &ManualControl) -> String {
    format!("x {}, y {}, z {}, r {}", mc.x(), mc.y(), mc.z(), mc.r())
}

fn health_word(h: PadHealth) -> &'static str {
    match h {
        PadHealth::Absent => "assente (Absent)",
        PadHealth::Disconnected => "scollegato (Disconnected)",
        PadHealth::Stale => "lettura ferma (Stale)",
        PadHealth::Silent => "muto (Silent)",
        PadHealth::Alive => "vivo (Alive)",
    }
}

/// L'esito di un COMMAND_ACK in parole.
pub fn mav_result_words(r: MavResult) -> &'static str {
    match r {
        MavResult::MAV_RESULT_ACCEPTED => "accettato",
        MavResult::MAV_RESULT_TEMPORARILY_REJECTED => "rifiutato per ora",
        MavResult::MAV_RESULT_DENIED => "negato",
        MavResult::MAV_RESULT_UNSUPPORTED => "non supportato",
        MavResult::MAV_RESULT_FAILED => "fallito",
        MavResult::MAV_RESULT_IN_PROGRESS => "in corso",
        MavResult::MAV_RESULT_CANCELLED => "annullato",
        MavResult::MAV_RESULT_COMMAND_LONG_ONLY => "accettato solo come COMMAND_LONG",
        MavResult::MAV_RESULT_COMMAND_INT_ONLY => "accettato solo come COMMAND_INT",
        MavResult::MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME => {
            "sistema di riferimento non supportato"
        }
        MavResult::MAV_RESULT_NOT_IN_CONTROL => "la scheda non prende comandi da G-Controller",
    }
}

fn result_words(r: CommandResult) -> String {
    match r {
        CommandResult::Accepted => "accettato".into(),
        CommandResult::Rejected(m) => format!("rifiutato dalla scheda ({})", mav_result_words(m)),
        CommandResult::NoAck => "senza risposta dopo tutti i tentativi".into(),
        CommandResult::NotRepeated => NOT_REPEATED.into(),
        CommandResult::Superseded => "sostituito da un comando più recente".into(),
        CommandResult::NotSent => "non partito (collegamento non vivo)".into(),
        CommandResult::Refused(why) => format!("non mandato da G-Controller: {}", why.reason()),
    }
}

/// Un valore delle levette, a due decimali.
fn num(v: f32) -> String {
    it_num((v * 100.0).round() / 100.0)
}

fn ms(d: Duration) -> String {
    format!("{} ms", d.as_millis())
}

fn secs(d: Duration) -> String {
    format!("{} s", it_num(d.as_secs_f32()))
}

/// Un intervallo in secondi a un decimale.
fn secs_round(d: Duration) -> String {
    format!("{} s", it_num((d.as_secs_f32() * 10.0).round() / 10.0))
}

#[cfg(test)]
pub(crate) mod tests {
    use mavlink::dialects::ardupilotmega::MavResult;

    use super::super::board::Channel;
    use super::super::{FlightMode, RC_FS_TIMEOUT_MAX_S};
    use super::*;

    mod subs_tests;

    pub(crate) fn d(ms: u64) -> Duration {
        Duration::from_millis(ms)
    }

    /// Base del tempo virtuale, la stessa per tutti gli aiutanti, lontana dall'avvio così si
    /// può andare indietro.
    pub(crate) fn base() -> Instant {
        static BASE: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
        *BASE.get_or_init(|| Instant::now() + Duration::from_secs(1000))
    }

    pub(crate) const ALT_HOLD: u32 = 2;
    const REJECTED: CommandResult = CommandResult::Rejected(MavResult::MAV_RESULT_FAILED);
    pub(crate) const NEUTRAL_CH: [u16; 4] = [1500; 4];
    pub(crate) const ROLL_LEFT_CH: [u16; 4] = [1100, 1500, 1500, 1500];
    const RELEASED: KillGesture = KillGesture::Cancelled(KillCancel::Released);

    fn channel(min: i32, max: i32) -> Channel {
        Channel {
            min,
            max,
            trim: (min + max) / 2,
            dz: 20,
        }
    }

    /// I valori proposti: 1100/1900, centro 1500, soglie a 1260 e 1740.
    fn board() -> BoardModel {
        BoardModel {
            roll: channel(1100, 1900),
            pitch: channel(1100, 1900),
            throttle: channel(1100, 1900),
            yaw: channel(1100, 1900),
            thr_dz: 100,
        }
    }

    pub(crate) fn setup() -> BenchSetup {
        BenchSetup {
            board: Some(board()),
            disarm_delay: Some(Duration::from_secs(20)),
            disarm_halves: true,
            arming_rudder: Some(0),
            rest_noise: None,
            dead_zone: Some(super::super::shaping::DZ_INNER_DEFAULT),
            arm_gesture: "LB + RB".into(),
            kill_gesture: "Back + Start".into(),
        }
    }

    pub(crate) fn hb(at: Instant, armed: bool) -> BenchObs {
        hb_mode(at, armed, ALT_HOLD)
    }

    pub(crate) fn hb_mode(at: Instant, armed: bool, mode: u32) -> BenchObs {
        BenchObs::Vehicle {
            at,
            armed,
            mode,
            critical: false,
        }
    }

    pub(crate) fn hb_crit(at: Instant, armed: bool) -> BenchObs {
        BenchObs::Vehicle {
            at,
            armed,
            mode: ALT_HOLD,
            critical: true,
        }
    }

    /// Un HEARTBEAT al secondo da `from` a `to` compresi.
    pub(crate) fn beats(from: Instant, to: Instant, armed: bool) -> Vec<BenchObs> {
        let mut v = Vec::new();
        let mut t = from;
        while t <= to {
            v.push(hb(t, armed));
            t += Duration::from_secs(1);
        }
        v
    }

    /// Un HEARTBEAT disarmato un secondo prima di `from`, poi armati fino a `disarm_at`
    /// escluso, poi disarmati.
    fn beats_until(from: Instant, to: Instant, disarm_at: Instant) -> Vec<BenchObs> {
        let mut v = vec![hb(from - d(1000), false)];
        v.extend(beats(from, to, true).into_iter().map(|o| match o {
            BenchObs::Vehicle { at, .. } if at >= disarm_at => hb(at, false),
            o => o,
        }));
        v
    }

    pub(crate) fn echo(at: Instant, ch: [u16; 4]) -> BenchObs {
        BenchObs::Echo { at, ch }
    }

    pub(crate) fn ack(at: Instant, cmd: VehicleCommand, result: CommandResult) -> BenchObs {
        BenchObs::Ack { at, cmd, result }
    }

    pub(crate) fn text(at: Instant, s: &str) -> BenchObs {
        BenchObs::Text { at, text: s.into() }
    }

    pub(crate) fn health(at: Instant, health: PadHealth, life_at: Option<Instant>) -> BenchObs {
        BenchObs::Health {
            at,
            health,
            life_at,
        }
    }

    pub(crate) fn shaped(at: Instant, pitch: f32, roll: f32, climb: f32, yaw: f32) -> BenchObs {
        BenchObs::Shaped {
            at,
            sticks: Sticks {
                pitch,
                roll,
                climb,
                yaw,
            },
        }
    }

    pub(crate) fn sent(at: Instant, mc: ManualControl) -> BenchObs {
        BenchObs::Sent { at, mc }
    }

    pub(crate) fn focus(at: Instant, focused: bool) -> BenchObs {
        BenchObs::Focus { at, focused }
    }

    /// Un `Focus` a ogni fotogramma (100 ms) da `from` a `to` compresi.
    pub(crate) fn frames(from: Instant, to: Instant, focused: bool) -> Vec<BenchObs> {
        let mut v = Vec::new();
        let mut t = from;
        while t <= to {
            v.push(focus(t, focused));
            t += d(100);
        }
        v
    }

    fn drive(at: Instant, mode: DriveMode) -> BenchObs {
        BenchObs::Drive { at, mode }
    }

    pub(crate) fn kill(at: Instant, gesture: KillGesture) -> BenchObs {
        BenchObs::Kill { at, gesture }
    }

    pub(crate) fn trigger(at: Instant, step: BenchStep) -> BenchObs {
        BenchObs::Trigger { at, step }
    }

    /// Guida Normale e joypad vivo da prima dell'inizio, levette al centro. Nessun `Raw`:
    /// la lettura grezza di prima dell'apertura la mette ogni prova che ne ha bisogno, così
    /// un giudice che non la riceve non si nasconde dietro questo aiuto.
    pub(crate) fn context(t0: Instant) -> Vec<BenchObs> {
        vec![
            drive(t0 - d(5000), DriveMode::Normal),
            health(t0 - d(5000), PadHealth::Alive, Some(t0 - d(5000))),
            shaped(t0 - d(5000), 0.0, 0.0, 0.0, 0.0),
        ]
    }

    pub(crate) fn raw(at: Instant) -> BenchObs {
        raw_axes(at, [0.0; AXES])
    }

    pub(crate) fn raw_axes(at: Instant, axes: [f32; AXES]) -> BenchObs {
        BenchObs::Raw { at, axes }
    }

    fn run_with(step: BenchStep, opened: Instant, s: BenchSetup, obs: &[BenchObs]) -> StepJudge {
        let mut obs = obs.to_vec();
        obs.sort_by_key(BenchObs::at);
        let mut j = StepJudge::new(step, opened, s);
        for o in &obs {
            j.feed(o);
        }
        j
    }

    /// Giudice che ha ricevuto le osservazioni in ordine di tempo.
    fn run(step: BenchStep, opened: Instant, obs: Vec<BenchObs>) -> StepJudge {
        run_with(step, opened, setup(), &obs)
    }

    /// Lo stesso giudice con le osservazioni date in un ordine qualsiasi.
    fn run_in_order(step: BenchStep, opened: Instant, obs: &[BenchObs]) -> StepJudge {
        let mut j = StepJudge::new(step, opened, setup());
        for o in obs {
            j.feed(o);
        }
        j
    }

    /// Un rimescolamento fisso: pari in avanti, dispari all'indietro.
    fn shuffled(obs: &[BenchObs]) -> Vec<BenchObs> {
        let mut v: Vec<BenchObs> = obs.iter().step_by(2).cloned().collect();
        v.extend(obs.iter().skip(1).step_by(2).rev().cloned());
        v
    }

    #[track_caller]
    fn assert_failed(v: StepVerdict, needles: &[&str]) {
        match v {
            StepVerdict::Failed(why) => {
                for n in needles {
                    assert!(why.contains(n), "«{why}» non contiene «{n}»");
                }
            }
            other => panic!("atteso Failed con {needles:?}, avuto {other:?}"),
        }
    }

    #[track_caller]
    fn assert_waiting(v: StepVerdict, needles: &[&str]) {
        match v {
            StepVerdict::Waiting(what) => {
                for n in needles {
                    assert!(what.contains(n), "«{what}» non contiene «{n}»");
                }
            }
            other => panic!("atteso Waiting con {needles:?}, avuto {other:?}"),
        }
    }

    fn measure(j: &StepJudge, label: &str) -> Option<Duration> {
        j.measures()
            .into_iter()
            .find(|(l, _)| l.contains(label))
            .map(|(_, d)| d)
    }

    // ---- Passo 1: eco delle levette ----

    /// Le otto mezze direzioni: levette (beccheggio, rollio, salita, imbardata) ed eco giusta.
    pub(crate) fn eight() -> [([f32; 4], [u16; 4]); 8] {
        [
            ([1.0, 0.0, 0.0, 0.0], [1500, 1100, 1500, 1500]),
            ([-1.0, 0.0, 0.0, 0.0], [1500, 1900, 1500, 1500]),
            ([0.0, 1.0, 0.0, 0.0], [1900, 1500, 1500, 1500]),
            ([0.0, -1.0, 0.0, 0.0], [1100, 1500, 1500, 1500]),
            ([0.0, 0.0, 1.0, 0.0], [1500, 1500, 1900, 1500]),
            ([0.0, 0.0, -1.0, 0.0], [1500, 1500, 1100, 1500]),
            ([0.0, 0.0, 0.0, 1.0], [1500, 1500, 1500, 1900]),
            ([0.0, 0.0, 0.0, -1.0], [1500, 1500, 1500, 1100]),
        ]
    }

    /// Una direzione tenuta `hold` ms prima dell'eco, poi le levette al centro.
    pub(crate) fn sweep_one(at: Instant, s: [f32; 4], ch: [u16; 4], hold: u64) -> Vec<BenchObs> {
        vec![
            shaped(at, s[0], s[1], s[2], s[3]),
            echo(at + d(hold), ch),
            shaped(at + d(hold + 200), 0.0, 0.0, 0.0, 0.0),
            echo(at + d(hold + 300), NEUTRAL_CH),
        ]
    }

    fn echo_obs(t0: Instant, dirs: &[([f32; 4], [u16; 4])], hold: u64) -> Vec<BenchObs> {
        let mut obs = beats(t0 - d(500), t0 + d(20_000), false);
        obs.extend(context(t0));
        for (i, (s, ch)) in dirs.iter().enumerate() {
            obs.extend(sweep_one(t0 + d(1000 * (i as u64 + 1)), *s, *ch, hold));
        }
        obs
    }

    fn echo_run(dirs: &[([f32; 4], [u16; 4])], hold: u64) -> (StepJudge, Instant) {
        let t0 = base();
        (run(BenchStep::Echo, t0, echo_obs(t0, dirs, hold)), t0)
    }

    fn seen(j: &StepJudge, now: Instant, dir: Dir) -> bool {
        j.sweep(now, j.opened).seen.iter().any(|s| s.0 == dir)
    }

    #[test]
    fn echo_step_passes_when_all_eight_directions_seen() {
        let all = eight();
        let (j, t0) = echo_run(&all[..7], 600);
        assert_waiting(
            j.verdict(t0 + d(9000)),
            &["Mancano", "imbardata a sinistra"],
        );
        let (j, t0) = echo_run(&all, 600);
        assert_eq!(j.verdict(t0 + d(10_000)), StepVerdict::Passed);
    }

    #[test]
    fn echo_step_does_not_depend_on_the_feeding_order() {
        let t0 = base();
        let obs = echo_obs(t0, &eight(), 600);
        let mut rev = obs.clone();
        rev.reverse();
        for o in [obs.clone(), rev, shuffled(&obs)] {
            let j = run_in_order(BenchStep::Echo, t0, &o);
            assert_eq!(j.verdict(t0 + d(10_000)), StepVerdict::Passed);
            assert_waiting(j.verdict(t0 + d(5000)), &["Mancano", "salita"]);
        }
    }

    #[test]
    fn echo_step_fails_on_wrong_channel() {
        // Beccheggio avanti che sposta ch1 invece di ch2.
        let (j, t0) = echo_run(&[([1.0, 0.0, 0.0, 0.0], [1100, 1500, 1500, 1500])], 600);
        assert_failed(
            j.verdict(t0 + d(3000)),
            &["beccheggio avanti", "canale 1", "1100 µs"],
        );
    }

    #[test]
    fn echo_step_fails_on_reversed_channel() {
        let (j, t0) = echo_run(&[([1.0, 0.0, 0.0, 0.0], [1500, 1900, 1500, 1500])], 600);
        assert_failed(
            j.verdict(t0 + d(3000)),
            &["verso sbagliato", "canale 2", "1900 µs"],
        );
    }

    fn seen_pitch_fwd(s: [f32; 4], ch: [u16; 4], hold: u64) -> bool {
        let (j, t0) = echo_run(&[(s, ch)], hold);
        let w = j.sweep(t0 + d(5000), j.opened);
        assert!(w.failure.is_none(), "{:?}", w.failure);
        w.seen.iter().any(|s| s.0 == Dir::PitchFwd)
    }

    #[test]
    fn echo_direction_boundaries() {
        let ch = [1500, 1100, 1500, 1500];
        assert!(seen_pitch_fwd([0.8, 0.0, 0.0, 0.0], ch, 600));
        assert!(!seen_pitch_fwd([0.79, 0.0, 0.0, 0.0], ch, 600));
        // Le altre levette sotto 0,1 in modulo.
        assert!(seen_pitch_fwd([0.9, 0.099, -0.099, 0.0], ch, 600));
        assert!(!seen_pitch_fwd([0.9, 0.1, 0.0, 0.0], ch, 600));
        assert!(!seen_pitch_fwd([0.9, 0.0, 0.0, -0.1], ch, 600));
        // Il canale giusto oltre il 60 % della semicorsa: 1260 non basta, 1259 sì.
        assert!(!seen_pitch_fwd(
            [1.0, 0.0, 0.0, 0.0],
            [1500, 1260, 1500, 1500],
            600
        ));
        assert!(seen_pitch_fwd(
            [1.0, 0.0, 0.0, 0.0],
            [1500, 1259, 1500, 1500],
            600
        ));
        // Gli altri canali a 1740 o 1260 non fanno fallire.
        assert!(seen_pitch_fwd(
            [1.0, 0.0, 0.0, 0.0],
            [1740, 1100, 1260, 1500],
            600
        ));
        // L'eco vale solo con la levetta tenuta da ECHO_STABLE.
        assert!(!seen_pitch_fwd([1.0, 0.0, 0.0, 0.0], ch, 499));
        assert!(seen_pitch_fwd([1.0, 0.0, 0.0, 0.0], ch, 500));
        // Un valore non finito non è una direzione.
        assert!(!seen_pitch_fwd([f32::NAN, 0.0, 0.0, 0.0], ch, 600));
    }

    #[test]
    fn echo_other_channel_just_past_the_threshold_fails() {
        let (j, t0) = echo_run(&[([1.0, 0.0, 0.0, 0.0], [1500, 1100, 1500, 1741])], 600);
        assert_failed(j.verdict(t0 + d(3000)), &["canale 4", "1741 µs", "1740"]);
    }

    #[test]
    fn echo_thresholds_follow_the_board_model() {
        // MIN 1100, MAX 2000, TRIM 1550: centro 1550, soglie 1280 e 1820.
        let t0 = base();
        let wide = channel(1100, 2000);
        let s = BenchSetup {
            board: Some(BoardModel {
                roll: wide,
                pitch: wide,
                throttle: wide,
                yaw: wide,
                thr_dz: 100,
            }),
            ..setup()
        };
        let with = |ch: [u16; 4]| {
            let obs = echo_obs(t0, &[([0.0, 1.0, 0.0, 0.0], ch)], 600);
            run_with(BenchStep::Echo, t0, s.clone(), &obs)
        };
        assert!(seen(
            &with([1821, 1550, 1550, 1550]),
            t0 + d(3000),
            Dir::RollRight
        ));
        let j = with([1820, 1550, 1550, 1550]);
        assert!(!seen(&j, t0 + d(3000), Dir::RollRight));
        assert_waiting(j.verdict(t0 + d(3000)), &["1820 µs", "sopra 1820 µs"]);
        // Senza modello della scheda l'eco non è verificabile.
        let no_board = BenchSetup {
            board: None,
            ..setup()
        };
        let j = run_with(BenchStep::Echo, t0, no_board, &echo_obs(t0, &eight(), 600));
        assert_waiting(j.verdict(t0 + d(10_000)), &["RCn_MIN"]);
    }

    #[test]
    fn echo_ignores_invalid_values() {
        let (j, t0) = echo_run(&[([1.0, 0.0, 0.0, 0.0], [1500, 1100, 65535, 1500])], 600);
        let w = j.sweep(t0 + d(3000), j.opened);
        assert!(w.failure.is_none());
        assert!(w.seen.is_empty());
    }

    #[test]
    fn echo_counts_only_with_fresh_heartbeat_live_pad_and_normal_drive() {
        let t0 = base();
        let ch = [1500, 1100, 1500, 1500];
        let one = |extra: Vec<BenchObs>, armed: bool| {
            let mut obs = beats(t0 - d(500), t0 + d(5000), armed);
            obs.extend(context(t0));
            obs.extend(sweep_one(t0 + d(1000), [1.0, 0.0, 0.0, 0.0], ch, 600));
            obs.extend(extra);
            run(BenchStep::Echo, t0, obs)
        };
        // Scheda armata: la direzione non conta e si chiede di disarmare.
        let j = one(vec![], true);
        assert!(!seen(&j, t0 + d(2000), Dir::PitchFwd));
        assert_waiting(j.verdict(t0 + d(2000)), &["Disarma la scheda (LB + RB"]);
        // Joypad non vivo all'istante dell'eco: le levette possono essere vecchie.
        let j = one(
            vec![health(t0 + d(1300), PadHealth::Stale, Some(t0 + d(1200)))],
            false,
        );
        assert!(!seen(&j, t0 + d(2000), Dir::PitchFwd));
        assert_waiting(j.verdict(t0 + d(2000)), &["Stale"]);
        // La salute che arriva dopo l'eco ma datata prima conta lo stesso.
        let mut obs = beats(t0 - d(500), t0 + d(5000), false);
        obs.extend(context(t0));
        obs.extend(sweep_one(t0 + d(1000), [1.0, 0.0, 0.0, 0.0], ch, 600));
        obs.sort_by_key(BenchObs::at);
        obs.push(health(t0 + d(1300), PadHealth::Stale, Some(t0 + d(1200))));
        let j = run_in_order(BenchStep::Echo, t0, &obs);
        assert!(!seen(&j, t0 + d(2000), Dir::PitchFwd));
        // Guida Cine.
        let j = one(vec![drive(t0 + d(100), DriveMode::Cine)], false);
        assert!(!seen(&j, t0 + d(2000), Dir::PitchFwd));
        assert_waiting(j.verdict(t0 + d(2000)), &["Cine", "Normale"]);
        // HEARTBEAT fermi da più di 1,5 s: stato ignoto, la direzione non conta.
        let mut obs = vec![hb(t0, false)];
        obs.extend(context(t0));
        obs.extend(sweep_one(t0 + d(1000), [1.0, 0.0, 0.0, 0.0], ch, 600));
        let j = run(BenchStep::Echo, t0, obs);
        assert!(!seen(&j, t0 + d(2000), Dir::PitchFwd));
        assert_waiting(j.verdict(t0 + d(2000)), &["ignoto"]);
    }

    #[test]
    fn echo_waiting_names_the_missed_condition() {
        let t0 = base();
        let with = |extra: Vec<BenchObs>| {
            let mut obs = beats(t0 - d(500), t0 + d(5000), false);
            obs.extend(context(t0));
            obs.extend(extra);
            run(BenchStep::Echo, t0, obs).verdict(t0 + d(3000))
        };
        assert_waiting(
            with(vec![shaped(t0 + d(1000), 0.0, 0.92, 0.0, 0.14)]),
            &["imbardata a 0,14", "sotto 0,1"],
        );
        assert_waiting(
            with(vec![shaped(t0 + d(1000), 0.0, 0.5, 0.0, 0.0)]),
            &["rollio a 0,5", "almeno 0,8"],
        );
        assert_waiting(
            with(vec![shaped(t0 + d(1000), 0.0, 1.0, 0.0, 0.0)]),
            &["Nessun RC_CHANNELS"],
        );
        assert_waiting(
            with(vec![
                shaped(t0 + d(1000), 0.0, 1.0, 0.0, 0.0),
                echo(t0 + d(1100), NEUTRAL_CH),
            ]),
            &["Nessun RC_CHANNELS da 1900 ms"],
        );
    }

    #[test]
    fn yaw_right_counts_only_if_released_before_the_rudder_could_arm() {
        let t0 = base();
        let yaw = [0.0, 0.0, 0.0, 1.0];
        let ch = [1500, 1500, 1500, 1900];
        let with = |release_ms: u64| {
            let mut obs = beats(t0 - d(500), t0 + d(9000), false);
            obs.extend(context(t0));
            obs.push(shaped(t0 + d(1000), yaw[0], yaw[1], yaw[2], yaw[3]));
            obs.push(echo(t0 + d(1600), ch));
            obs.push(shaped(t0 + d(1000 + release_ms), 0.0, 0.0, 0.0, 0.0));
            run(BenchStep::Echo, t0, obs)
        };
        // Lasciata a 1,99 s: conta, dal rilascio.
        let j = with(1990);
        assert!(!seen(&j, t0 + d(2900), Dir::YawRight));
        assert_waiting(j.verdict(t0 + d(2900)), &["lasciala entro 2 s"]);
        assert!(seen(&j, t0 + d(2990), Dir::YawRight));
        // Lasciata a 2 s: non conta, e il passo lo dice.
        let j = with(2000);
        assert!(!seen(&j, t0 + d(5000), Dir::YawRight));
        assert_waiting(j.verdict(t0 + d(5000)), &["ARMING_RUDDER", "non conta"]);
        // Ancora tenuta oltre 2 s: avviso subito.
        let j = with(5000);
        assert_waiting(j.verdict(t0 + d(3100)), &["ARMING_RUDDER"]);
    }

    /// Sei direzioni, poi l'imbardata a destra tenuta da +7 s a +10,2 s; la scheda armata
    /// dall'HEARTBEAT di +10,5 s.
    fn rudder_armed_obs(t0: Instant) -> Vec<BenchObs> {
        let mut obs: Vec<BenchObs> = beats(t0 - d(500), t0 + d(20_000), false)
            .into_iter()
            .map(|o| match o {
                BenchObs::Vehicle { at, .. } if at >= t0 + d(10_000) && at < t0 + d(12_000) => {
                    hb(at, true)
                }
                o => o,
            })
            .collect();
        obs.extend(context(t0));
        for (i, (s, ch)) in eight()[..6].iter().enumerate() {
            obs.extend(sweep_one(t0 + d(1000 * (i as u64 + 1)), *s, *ch, 600));
        }
        obs.push(shaped(t0 + d(7000), 0.0, 0.0, 0.0, 1.0));
        obs.push(echo(t0 + d(7600), [1500, 1500, 1500, 1900]));
        obs.push(shaped(t0 + d(10_200), 0.0, 0.0, 0.0, 0.0));
        obs
    }

    #[test]
    fn echo_step_fails_if_the_board_arms_by_itself() {
        let t0 = base();
        let j = run(BenchStep::Echo, t0, rudder_armed_obs(t0));
        assert_failed(
            j.verdict(t0 + d(10_600)),
            &["si è armata", "3200 ms", "ARMING_RUDDER"],
        );
        // Armata con il gesto (armamento accettato): si ripete, non è un difetto.
        let mut obs = rudder_armed_obs(t0);
        obs.push(ack(
            t0 + d(10_300),
            VehicleCommand::Arm,
            CommandResult::Accepted,
        ));
        let j = run(BenchStep::Echo, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(10_600)),
            &["Ripeti il passo", "gesto di armamento"],
        );
        // Armata senza imbardata tenuta: causa non verificata.
        let mut obs: Vec<BenchObs> = rudder_armed_obs(t0)
            .into_iter()
            .filter(|o| !matches!(o, BenchObs::Shaped { at, .. } if *at == t0 + d(7000)))
            .collect();
        obs.push(shaped(t0 + d(7000), 0.0, 0.0, 0.0, 0.0));
        let j = run(BenchStep::Echo, t0, obs);
        assert_failed(
            j.verdict(t0 + d(10_600)),
            &["si è armata", "non verificata"],
        );
    }

    #[test]
    fn an_arm_ack_after_the_armed_heartbeat_still_counts_as_the_gesture() {
        // Primo ack perso, il secondo tentativo risponde dopo l'HEARTBEAT armato: è
        // l'armamento del pilota, quindi «Ripeti», non il fallimento.
        let t0 = base();
        let mut obs = rudder_armed_obs(t0);
        obs.retain(|o| !matches!(o, BenchObs::Shaped { at, .. } if *at == t0 + d(7000)));
        obs.push(shaped(t0 + d(7000), 0.0, 0.0, 0.0, 0.0));
        obs.push(ack(
            t0 + d(10_800),
            VehicleCommand::Arm,
            CommandResult::Accepted,
        ));
        let j = run(BenchStep::Echo, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(11_000)),
            &["Ripeti il passo", "gesto di armamento"],
        );
    }

    #[test]
    fn the_bench_needs_arming_rudder_at_zero() {
        let t0 = base();
        let obs = echo_obs(t0, &eight(), 600);
        for (v, needle) in [
            (None, "ARMING_RUDDER non letto"),
            (Some(2), "ARMING_RUDDER = 2"),
        ] {
            let s = BenchSetup {
                arming_rudder: v,
                ..setup()
            };
            let j = run_with(BenchStep::Echo, t0, s, &obs);
            assert!(j.ready(t0 + d(500)).is_err_and(|w| w.contains(needle)));
            assert_ne!(j.verdict(t0 + d(10_000)), StepVerdict::Passed);
        }
    }

    #[test]
    fn a_steadily_slow_heartbeat_is_named() {
        let t0 = base();
        let mut obs = context(t0);
        for k in 0..4u64 {
            obs.push(hb(t0 + d(2000 * k), false));
        }
        let j = run(BenchStep::Echo, t0, obs);
        assert!(j
            .ready(t0 + d(7900))
            .is_err_and(|w| w.contains("ogni 2 s") && w.contains("1,5 s")));
    }

    #[test]
    fn echo_pass_latches() {
        let t0 = base();
        let mut obs = echo_obs(t0, &eight(), 600);
        // Dopo il «superato», un'eco sbagliata non lo cambia.
        obs.extend(sweep_one(
            t0 + d(12_000),
            [1.0, 0.0, 0.0, 0.0],
            [1900, 1100, 1500, 1500],
            600,
        ));
        let j = run(BenchStep::Echo, t0, obs);
        assert_eq!(j.verdict(t0 + d(10_000)), StepVerdict::Passed);
        assert_eq!(j.verdict(t0 + d(15_000)), StepVerdict::Passed);
    }

    #[test]
    fn overrides_cleared_by_pilot_input_fails_with_the_text() {
        let t0 = base();
        let mut obs = echo_obs(t0, &[], 600);
        obs.push(text(t0 + d(700), "RC overrides cleared by pilot input"));
        let j = run(BenchStep::Echo, t0, obs);
        assert_waiting(j.verdict(t0 + d(600)), &[]);
        assert_failed(
            j.verdict(t0 + d(700)),
            &[
                "RC overrides cleared by pilot input",
                "RC_OPTIONS",
                "RC_OVERRIDE_ENABLE",
                "non è verificato",
            ],
        );
        assert!(j.ready(t0 + d(700)).is_err());
    }

    // ---- Passo 8: in secondo piano ----

    /// Disarmata, levette al centro, in primo piano fino a `lost_ms`, poi in secondo piano
    /// fino a +5 s; rollio a destra da +1 s con l'eco a +1,6 s.
    fn background_obs(t0: Instant, lost_ms: u64) -> Vec<BenchObs> {
        let mut obs = beats(t0 - d(500), t0 + d(5000), false);
        obs.extend(context(t0));
        obs.extend(frames(t0, t0 + d(lost_ms - 100), true));
        obs.extend(frames(t0 + d(lost_ms), t0 + d(5000), false));
        obs.extend(sweep_one(
            t0 + d(1000),
            [0.0, 1.0, 0.0, 0.0],
            [1900, 1500, 1500, 1500],
            600,
        ));
        obs
    }

    #[test]
    fn background_needs_unfocused_echo_motion() {
        let t0 = base();
        // Fuoco perso con le levette al centro, poi la levetta: conta.
        let j = run(BenchStep::Background, t0, background_obs(t0, 500));
        assert_eq!(j.verdict(t0 + d(3000)), StepVerdict::Passed);
        // In primo piano il movimento non conta.
        let mut obs = beats(t0 - d(500), t0 + d(5000), false);
        obs.extend(context(t0));
        obs.extend(frames(t0, t0 + d(5000), true));
        obs.extend(sweep_one(
            t0 + d(1000),
            [0.0, 1.0, 0.0, 0.0],
            [1900, 1500, 1500, 1500],
            600,
        ));
        let j = run(BenchStep::Background, t0, obs);
        assert_waiting(j.verdict(t0 + d(3000)), &["secondo piano"]);
        // Senza nessun dato sul fuoco si aspetta.
        let mut obs = beats(t0 - d(500), t0 + d(2000), false);
        obs.extend(context(t0));
        let j = run(BenchStep::Background, t0, obs);
        assert_waiting(j.verdict(t0 + d(1000)), &["secondo piano"]);
    }

    #[test]
    fn background_needs_a_later_frame_that_confirms_the_focus() {
        let t0 = base();
        let mut obs = background_obs(t0, 500);
        // Nessun fotogramma all'ora dell'eco o dopo: non conta ancora.
        obs.retain(|o| !matches!(o, BenchObs::Focus { at, .. } if *at >= t0 + d(1600)));
        let j = run(BenchStep::Background, t0, obs.clone());
        assert_waiting(j.verdict(t0 + d(3000)), &["conferma"]);
        // Il fotogramma dopo l'eco dice «primo piano»: non conta.
        obs.push(focus(t0 + d(1650), true));
        let j = run(BenchStep::Background, t0, obs);
        assert_ne!(j.verdict(t0 + d(3000)), StepVerdict::Passed);
    }

    #[test]
    fn background_does_not_depend_on_the_feeding_order() {
        let t0 = base();
        let obs = background_obs(t0, 500);
        let mut rev = obs.clone();
        rev.reverse();
        for o in [obs.clone(), rev, shuffled(&obs)] {
            let j = run_in_order(BenchStep::Background, t0, &o);
            assert_eq!(j.verdict(t0 + d(3000)), StepVerdict::Passed);
        }
        // Un `Focus { true }` datato prima dell'eco e arrivato per ultimo: non passa.
        let mut obs = background_obs(t0, 500);
        obs.retain(|o| !matches!(o, BenchObs::Focus { at, .. } if *at >= t0 + d(1500)));
        obs.sort_by_key(BenchObs::at);
        let mut j = run_in_order(BenchStep::Background, t0, &obs);
        j.feed(&focus(t0 + d(1500), true));
        assert_ne!(j.verdict(t0 + d(3000)), StepVerdict::Passed);
    }

    #[test]
    fn background_ignores_a_stick_already_held_when_focus_is_lost() {
        // La levetta in fondo prima della perdita del fuoco: se la lettura si ferma in
        // secondo piano, `Shaped` resta in fondo e l'eco pure. Non deve passare.
        let t0 = base();
        let ch = [1900, 1500, 1500, 1500];
        let mut obs = beats(t0 - d(500), t0 + d(5000), false);
        obs.extend(context(t0));
        obs.extend(frames(t0, t0 + d(1100), true));
        obs.extend(frames(t0 + d(1200), t0 + d(5000), false));
        obs.push(shaped(t0 + d(1000), 0.0, 1.0, 0.0, 0.0));
        obs.push(echo(t0 + d(1800), ch));
        obs.push(echo(t0 + d(2500), ch));
        let j = run(BenchStep::Background, t0, obs);
        assert!(!seen(&j, t0 + d(3000), Dir::RollRight));
        assert_waiting(j.verdict(t0 + d(3000)), &["al centro"]);
    }

    #[test]
    fn background_needs_a_live_pad_at_the_echo() {
        let t0 = base();
        let mut obs = background_obs(t0, 500);
        obs.push(health(t0 + d(1300), PadHealth::Stale, Some(t0 + d(1200))));
        let j = run(BenchStep::Background, t0, obs);
        assert!(!seen(&j, t0 + d(3000), Dir::RollRight));
    }

    // ---- Passo 2: armamento fuori centro ----

    /// Scheda disarmata in AltHold, levetta `s` tenuta da +0,5 s.
    fn arm_obs(t0: Instant, s: [f32; 4], extra: Vec<BenchObs>) -> Vec<BenchObs> {
        let mut obs = beats(t0 - d(500), t0 + d(6500), false);
        obs.extend(context(t0));
        obs.push(shaped(t0 + d(500), s[0], s[1], s[2], s[3]));
        obs.extend(extra);
        obs
    }

    const ROLL: [f32; 4] = [0.0, 1.0, 0.0, 0.0];

    fn refusal(t0: Instant) -> Vec<BenchObs> {
        vec![
            text(t0 + d(980), "Arm: Roll (RC1) is not neutral"),
            ack(t0 + d(1000), VehicleCommand::Arm, REJECTED),
        ]
    }

    #[test]
    fn arm_off_centre_passes_on_refusal_and_text() {
        let t0 = base();
        let j = run(BenchStep::ArmOffCentre, t0, arm_obs(t0, ROLL, refusal(t0)));
        // L'HEARTBEAT a +2,5 s non copre ancora i 2 s dal rifiuto (fino a +3 s).
        assert_waiting(j.verdict(t0 + d(2900)), &["disarmata"]);
        assert_eq!(j.verdict(t0 + d(3500)), StepVerdict::Passed);
    }

    #[test]
    fn arm_off_centre_text_must_match_the_axis() {
        let t0 = base();
        let with = |s: [f32; 4], msg: &str, at: u64| {
            let obs = arm_obs(
                t0,
                s,
                vec![
                    text(t0 + d(at), msg),
                    ack(t0 + d(1000), VehicleCommand::Arm, REJECTED),
                ],
            );
            run(BenchStep::ArmOffCentre, t0, obs).verdict(t0 + d(3500))
        };
        assert_failed(
            with(ROLL, "Arm: Pitch (RC2) is not neutral", 990),
            &[
                "Arm: Pitch (RC2) is not neutral",
                "Arm: Roll (RC1) is not neutral",
            ],
        );
        assert_eq!(
            with([1.0, 0.0, 0.0, 0.0], "Arm: Pitch (RC2) is not neutral", 990),
            StepVerdict::Passed
        );
        assert_eq!(
            with([0.0, 0.0, 0.0, -1.0], "Arm: Yaw (RC4) is not neutral", 990),
            StepVerdict::Passed
        );
        assert_eq!(
            with([0.0, 0.0, 1.0, 0.0], "Arm: Throttle too high", 990),
            StepVerdict::Passed
        );
        // Un motivo che non è di una levetta (controllato prima delle levette): il tentativo si
        // scarta, con il motivo e che cosa serve, e non è un fallimento.
        assert_waiting(
            with(ROLL, "Arm: Need Alt Estimate", 990),
            &["Need Alt Estimate", BOARD_NOT_READY],
        );
        // Con anche un motivo di un'altra levetta resta il fallimento.
        let t0 = base();
        let obs = arm_obs(
            t0,
            ROLL,
            vec![
                text(t0 + d(980), "Arm: GPS: Bad fix"),
                text(t0 + d(990), "Arm: Pitch (RC2) is not neutral"),
                ack(t0 + d(1000), VehicleCommand::Arm, REJECTED),
            ],
        );
        assert_failed(
            run(BenchStep::ArmOffCentre, t0, obs).verdict(t0 + d(3500)),
            &["GPS: Bad fix", "Arm: Roll (RC1) is not neutral"],
        );
        // «PreArm: » è il controllo periodico, non la risposta all'armamento.
        assert_failed(
            with(ROLL, "PreArm: Roll (RC1) is not neutral", 990),
            &["STATUSTEXT"],
        );
        // Finestra del testo: da ack − 3 × 400 ms a ack + 2 s.
        assert_eq!(
            with(ROLL, "Arm: Roll (RC1) is not neutral", 3000),
            StepVerdict::Passed
        );
        assert_failed(
            with(ROLL, "Arm: Roll (RC1) is not neutral", 3001),
            &["STATUSTEXT", "2 s"],
        );
        let obs = |at: u64| {
            arm_obs(
                t0,
                ROLL,
                vec![
                    text(t0 + d(at), "Arm: Roll (RC1) is not neutral"),
                    ack(t0 + d(2000), VehicleCommand::Arm, REJECTED),
                ],
            )
        };
        assert_eq!(
            run(BenchStep::ArmOffCentre, t0, obs(800)).verdict(t0 + d(4500)),
            StepVerdict::Passed
        );
        assert_failed(
            run(BenchStep::ArmOffCentre, t0, obs(799)).verdict(t0 + d(4500)),
            &["STATUSTEXT"],
        );
    }

    #[test]
    fn arm_off_centre_text_of_an_earlier_attempt_does_not_count() {
        // Primo tentativo scartato (due levette fuori centro) con il suo testo; secondo
        // tentativo valido 0,5 s dopo: troppo vicino, si ripete.
        let t0 = base();
        let second = |ack_ms: u64, late_text_ms: u64| {
            arm_obs(
                t0,
                [0.5, 1.0, 0.0, 0.0],
                vec![
                    ack(t0 + d(1000), VehicleCommand::Arm, REJECTED),
                    text(t0 + d(late_text_ms), "Arm: Roll (RC1) is not neutral"),
                    shaped(t0 + d(1200), 0.0, 1.0, 0.0, 0.0),
                    ack(t0 + d(ack_ms), VehicleCommand::Arm, REJECTED),
                ],
            )
        };
        let j = run(BenchStep::ArmOffCentre, t0, second(1500, 980));
        assert_waiting(
            j.verdict(t0 + d(3600)),
            &["Ripeti il passo", "due prove troppo vicine", "3,2 s"],
        );
        // m-1: il testo del primo tentativo arrivato 50 ms dopo la sua risposta cadrebbe
        // nel secondo: con le prove troppo vicine non vale.
        let j = run(BenchStep::ArmOffCentre, t0, second(1500, 1050));
        assert_waiting(
            j.verdict(t0 + d(3600)),
            &["Ripeti il passo", "due prove troppo vicine"],
        );
        // Con 3,2 s fra le risposte il testo in ritardo del primo (fino a 2 s dopo la sua
        // risposta) è prima della finestra del secondo: senza il suo testo, fallisce.
        let j = run(BenchStep::ArmOffCentre, t0, second(4200, 2900));
        assert_failed(j.verdict(t0 + d(6300)), &["Nessun STATUSTEXT"]);
    }

    #[test]
    fn arm_off_centre_fails_if_board_arms() {
        let t0 = base();
        let mut obs = arm_obs(t0, ROLL, refusal(t0));
        obs.retain(|o| !matches!(o, BenchObs::Vehicle { at, .. } if *at >= t0 + d(2000)));
        obs.extend(beats(t0 + d(2500), t0 + d(5500), true));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_failed(j.verdict(t0 + d(2600)), &["armata", "dopo il rifiuto"]);
    }

    #[test]
    fn arm_off_centre_outcome_comes_before_the_board_state() {
        let t0 = base();
        let accepted = ack(t0 + d(1000), VehicleCommand::Arm, CommandResult::Accepted);
        // Accettato con una levetta fuori centro, anche se l'HEARTBEAT armato è arrivato
        // prima dell'esito: fallimento, mai «Ripeti».
        let mut obs = arm_obs(t0, ROLL, vec![accepted.clone()]);
        obs.push(hb(t0 + d(800), true));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_failed(j.verdict(t0 + d(1100)), &["accettato", "rollio a destra"]);
        // Senza risposta con la scheda già armata: fallimento.
        let mut obs = arm_obs(
            t0,
            ROLL,
            vec![ack(t0 + d(1000), VehicleCommand::Arm, CommandResult::NoAck)],
        );
        obs.push(hb(t0 + d(800), true));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_failed(j.verdict(t0 + d(1100)), &["senza risposta", "armata"]);
        // Levetta lasciata fra l'invio e la risposta: è la prova, quindi fallimento.
        let mut obs = arm_obs(t0, ROLL, vec![accepted.clone()]);
        obs.push(shaped(t0 + d(950), 0.0, 0.0, 0.0, 0.0));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_failed(j.verdict(t0 + d(1100)), &["durante l'invio", "rollio 1"]);
        // Armamento normale a levette al centro: non è la prova, si ripete.
        let j = run(
            BenchStep::ArmOffCentre,
            t0,
            arm_obs(t0, [0.0; 4], vec![accepted.clone()]),
        );
        assert_waiting(
            j.verdict(t0 + d(1100)),
            &["Ripeti il passo", "armamento normale"],
        );
        // Con la sola salita in giù la colpa è di chi ha mandato l'armamento.
        let j = run(
            BenchStep::ArmOffCentre,
            t0,
            arm_obs(t0, [0.0, 0.0, -1.0, 0.0], vec![accepted]),
        );
        assert_failed(j.verdict(t0 + d(1100)), &["PILOT_THR_BHV", "G-Controller"]);
    }

    #[test]
    fn arm_off_centre_attempt_without_preconditions_is_repeated() {
        let t0 = base();
        // Nessuna levetta fuori centro all'armamento.
        let j = run(
            BenchStep::ArmOffCentre,
            t0,
            arm_obs(t0, [0.0; 4], refusal(t0)),
        );
        assert_waiting(
            j.verdict(t0 + d(3500)),
            &["Ripeti il passo", "Levette al centro"],
        );
        // Imbardata a destra: con ARMING_RUDDER la scheda si arma da sola.
        let j = run(
            BenchStep::ArmOffCentre,
            t0,
            arm_obs(t0, [0.0, 0.0, 0.0, 1.0], refusal(t0)),
        );
        assert_waiting(
            j.verdict(t0 + d(3500)),
            &["Ripeti il passo", "ARMING_RUDDER"],
        );
        // Modo che non è AltHold (Stabilize, poi Loiter): una regola sola.
        for mode in [0, 5] {
            let mut obs = arm_obs(t0, ROLL, refusal(t0));
            obs.retain(|o| !matches!(o, BenchObs::Vehicle { .. }));
            obs.extend([-500, 500, 1500].map(|ms: i64| {
                let at = if ms < 0 {
                    t0 - d(ms.unsigned_abs())
                } else {
                    t0 + d(ms.unsigned_abs())
                };
                hb_mode(at, false, mode)
            }));
            let j = run(BenchStep::ArmOffCentre, t0, obs);
            assert_waiting(
                j.verdict(t0 + d(1600)),
                &["Ripeti il passo", "serve disarmata in AltHold"],
            );
        }
        // Comando mai partito.
        let j = run(
            BenchStep::ArmOffCentre,
            t0,
            arm_obs(
                t0,
                ROLL,
                vec![ack(
                    t0 + d(1000),
                    VehicleCommand::Arm,
                    CommandResult::NotSent,
                )],
            ),
        );
        assert_waiting(j.verdict(t0 + d(1100)), &["Ripeti il passo", "non partito"]);
        // Un secondo tentativo valido dopo uno da ripetere passa, e il primo resta contato.
        let mut obs = arm_obs(t0, [0.0; 4], refusal(t0));
        obs.push(shaped(t0 + d(3500), 0.0, 1.0, 0.0, 0.0));
        obs.push(text(t0 + d(4280), "Arm: Roll (RC1) is not neutral"));
        obs.push(ack(t0 + d(4300), VehicleCommand::Arm, REJECTED));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_eq!(j.verdict(t0 + d(6500)), StepVerdict::Passed);
        assert_eq!(j.retries(t0 + d(6500)).len(), 1);
    }

    #[test]
    fn arm_off_centre_without_heartbeats_is_not_verified() {
        let t0 = base();
        let mut obs = arm_obs(
            t0,
            ROLL,
            vec![
                text(t0 + d(990), "Arm: Roll (RC1) is not neutral"),
                ack(t0 + d(1000), VehicleCommand::Arm, REJECTED),
            ],
        );
        obs.retain(|o| !matches!(o, BenchObs::Vehicle { at, .. } if *at > t0 + d(1500)));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_waiting(j.verdict(t0 + d(3000)), &[]);
        assert_failed(j.verdict(t0 + d(3001)), &["non verificat", "HEARTBEAT"]);
    }

    #[test]
    fn arm_off_centre_waits_for_a_disarmed_board() {
        let t0 = base();
        let mut obs = beats(t0, t0 + d(2000), true);
        obs.extend(context(t0));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_waiting(j.verdict(t0 + d(2100)), &["Disarma la scheda"]);
        let mut obs = beats(t0, t0 + d(2000), false);
        obs.extend(context(t0));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_waiting(j.verdict(t0 + d(2100)), &["Prova l'armamento"]);
    }

    // ---- Passi 3 e 6: perdita del joypad a scheda armata ----

    /// Scheda disarmata a −1,8 s, armata in AltHold da −0,8 s fino a `disarm_at`, rollio a
    /// sinistra in fondo da −0,6 s con l'eco che lo segue, perdita (`loss`), poi le
    /// osservazioni in più.
    fn loss_obs(
        t0: Instant,
        loss: BenchObs,
        disarm_at: Instant,
        extra: Vec<BenchObs>,
    ) -> Vec<BenchObs> {
        let mut obs = beats_until(t0 - d(800), t0 + d(8200), disarm_at);
        obs.extend(context(t0));
        obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
        obs.push(sent(t0 - d(600), ManualControl::new(0, -1000, 500, 0)));
        obs.push(echo(t0 + d(500), ROLL_LEFT_CH));
        obs.push(loss);
        obs.extend(extra);
        obs
    }

    /// Dopo la perdita a `l`: MANUAL_CONTROL neutro, eco al centro, Loiter rifiutato,
    /// disarmo accettato.
    pub(crate) fn good_loss_extra(l: Instant) -> Vec<BenchObs> {
        vec![
            sent(l, ManualControl::NEUTRAL),
            ack(
                l + d(250),
                VehicleCommand::SetMode(FlightMode::Loiter),
                REJECTED,
            ),
            echo(l + d(200), [1500, 1501, 1499, 1502]),
            ack(l + d(300), VehicleCommand::Disarm, CommandResult::Accepted),
        ]
    }

    pub(crate) fn silent_at(l: Instant) -> BenchObs {
        health(l, PadHealth::Silent, Some(l - d(150)))
    }

    fn pad_off(extra: Vec<BenchObs>, disarm_ms: u64) -> (StepJudge, Instant) {
        let t0 = base();
        let l = t0 + d(1000);
        let obs = loss_obs(t0, silent_at(l), l + d(disarm_ms), extra);
        (run(BenchStep::PadOff, t0, obs), l)
    }

    #[test]
    fn pad_off_measures_detection_and_needs_disarm() {
        let t0 = base();
        let l = t0 + d(1000);
        let (j, _) = pad_off(good_loss_extra(l), 400);
        // Eco e disarmo accettato ci sono; manca l'HEARTBEAT disarmato.
        assert_waiting(j.verdict(l + d(300)), &["HEARTBEAT disarmato"]);
        // La scheda disarma a +1,4 s: lo dice l'HEARTBEAT di +2,2 s.
        assert_eq!(j.verdict(l + d(1300)), StepVerdict::Passed);
        assert_eq!(
            measure(&j, "ultimo segnale di vita"),
            Some(Duration::from_millis(150))
        );
        assert!(j
            .measures()
            .iter()
            .any(|(l, _)| l.contains("muto (Silent)")));
        assert_eq!(measure(&j, "Loiter"), Some(Duration::from_millis(250)));
        let labels: Vec<String> = j.measures().into_iter().map(|m| m.0).collect();
        assert!(
            labels
                .iter()
                .any(|l| l == "Loiter rifiutato dalla scheda (fallito)"),
            "{labels:?}"
        );
        // Senza il disarmo accettato non passa: dopo 3 s fallisce.
        let mut extra = good_loss_extra(l);
        extra.pop();
        let (j, _) = pad_off(extra, 400);
        assert_waiting(j.verdict(l + d(3000)), &["disarmo"]);
        assert_failed(j.verdict(l + d(3001)), &["disarmo normale", "3 s"]);
    }

    #[test]
    fn pad_off_needs_the_roll_held_and_seen_by_the_board() {
        let t0 = base();
        let l = t0 + d(1000);
        // Rollio non in fondo alla perdita: l'eco al centro non proverebbe niente.
        let mut extra = good_loss_extra(l);
        extra.push(shaped(t0 + d(600), 0.0, -0.3, 0.0, 0.0));
        let (j, _) = pad_off(extra, 400);
        assert_waiting(
            j.verdict(l + d(1300)),
            &["Ripeti il passo", "rollio a", "0,3"],
        );
        // Imbardata e salita in fondo (l'angolo che con ARMING_RUDDER disarma): non vale.
        let mut extra = good_loss_extra(l);
        extra.push(shaped(t0 + d(600), 0.0, 0.0, -1.0, -1.0));
        let (j, _) = pad_off(extra, 400);
        assert_waiting(
            j.verdict(l + d(1300)),
            &["Ripeti il passo", "rollio non era tenuto"],
        );
        // Rollio tenuto 0,5 s soltanto: causa del pilota.
        let mut extra = good_loss_extra(l);
        extra.push(shaped(t0 + d(300), 0.0, 0.0, 0.0, 0.0));
        extra.push(shaped(t0 + d(500), 0.0, -1.0, 0.0, 0.0));
        let (j, _) = pad_off(extra, 400);
        assert_waiting(
            j.verdict(l + d(1300)),
            &["Ripeti il passo", "500 ms", "1,5 s"],
        );
        // L'ultima eco prima della perdita al centro, ferma da abbastanza: la scheda non vedeva
        // la levetta.
        let mut extra = good_loss_extra(l);
        extra.push(echo(t0 + d(700), NEUTRAL_CH));
        let (j, _) = pad_off(extra, 400);
        assert_waiting(j.verdict(l + d(1300)), &["Ripeti il passo", "canale 1"]);
        // Nessuna eco nell'ultimo secondo (RC_CHANNELS lento): causa del pilota, non un
        // difetto, anche tre volte di fila.
        let mut obs: Vec<BenchObs> = beats_until(t0 - d(800), t0 + d(12_200), t0 + d(20_000));
        obs.extend(context(t0));
        obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
        obs.push(echo(t0 - d(500), ROLL_LEFT_CH));
        for k in 0..3u64 {
            let l = t0 + d(1000 + 3000 * k);
            obs.push(silent_at(l));
            obs.push(health(l + d(1000), PadHealth::Alive, Some(l + d(1000))));
        }
        let j = run(BenchStep::PadOff, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(8000)),
            &["Ripeti il passo", "nessun RC_CHANNELS"],
        );
        assert_eq!(j.retries(t0 + d(8000)).len(), 3);
    }

    #[test]
    fn pad_off_needs_an_armed_heartbeat_after_the_hold_started() {
        let t0 = base();
        let l = t0 + d(1000);
        // Ultimo HEARTBEAT armato prima dell'inizio della tenuta: un disarmo nel frattempo
        // non si potrebbe escludere.
        // Tenuta da −0,5 s, ultimo HEARTBEAT armato proprio a −0,5 s (fresco alla perdita).
        let mut obs = loss_obs(t0, silent_at(l), l + d(400), good_loss_extra(l));
        obs.retain(|o| {
            !matches!(o, BenchObs::Vehicle { at, .. } if *at == t0 + d(200))
                && !matches!(o, BenchObs::Shaped { at, .. } if *at == t0 - d(600))
        });
        obs.push(hb(t0 - d(500), true));
        obs.push(shaped(t0 - d(500), 0.0, -1.0, 0.0, 0.0));
        let j = run(BenchStep::PadOff, t0, obs);
        assert_waiting(
            j.verdict(l + d(1300)),
            &["Ripeti il passo", "HEARTBEAT armato"],
        );
    }

    #[test]
    fn pad_off_disconnected_with_sticks_zeroed_in_the_same_tick_passes() {
        // Scollegato: il lettore pubblica levette a zero nel giro della perdita.
        let t0 = base();
        let l = t0 + d(1000);
        let mut extra = good_loss_extra(l);
        extra.push(shaped(l, 0.0, 0.0, 0.0, 0.0));
        let obs = loss_obs(
            t0,
            health(l, PadHealth::Disconnected, Some(l - d(40))),
            l + d(400),
            extra,
        );
        let j = run(BenchStep::PadOff, t0, obs);
        assert_eq!(j.verdict(l + d(1300)), StepVerdict::Passed);
        assert!(j
            .measures()
            .iter()
            .any(|(m, _)| m.contains("scollegato (Disconnected)")));
        // Rollio lasciato un giro prima della perdita: si ripete.
        let mut extra = good_loss_extra(l);
        extra.push(shaped(l - d(20), 0.0, 0.0, 0.0, 0.0));
        let (j, _) = pad_off(extra, 400);
        assert_waiting(j.verdict(l + d(1300)), &["Ripeti il passo", "rollio"]);
    }

    #[test]
    fn pad_off_needs_neutral_commands_that_continue_after_the_loss() {
        let t0 = base();
        let l = t0 + d(1000);
        // Nessun MANUAL_CONTROL neutro: il flusso neutro non è verificato.
        let mut extra = good_loss_extra(l);
        extra.remove(0);
        let (j, _) = pad_off(extra, 400);
        assert_waiting(j.verdict(l + d(1000)), &["MANUAL_CONTROL"]);
        assert_failed(j.verdict(l + d(1001)), &["MANUAL_CONTROL", "1 s"]);
        // Levette mandate ancora dopo la perdita.
        let mut extra = good_loss_extra(l);
        extra.push(sent(l + d(100), ManualControl::new(0, -1000, 500, 0)));
        let (j, _) = pad_off(extra, 400);
        assert_failed(j.verdict(l + d(1300)), &["MANUAL_CONTROL", "y -1000"]);
        // Un neutro e poi il flusso fermo prima dell'HEARTBEAT disarmato.
        let mut extra = good_loss_extra(l);
        extra.push(BenchObs::StreamStopped { at: l + d(100) });
        let (j, _) = pad_off(extra, 400);
        assert_failed(j.verdict(l + d(1300)), &["flusso", "fermato", "100 ms"]);
        // Il flusso che si ferma dopo l'HEARTBEAT disarmato va bene.
        let mut extra = good_loss_extra(l);
        extra.push(BenchObs::StreamStopped { at: l + d(1250) });
        let (j, _) = pad_off(extra, 400);
        assert_eq!(j.verdict(l + d(1300)), StepVerdict::Passed);
        // La scheda che annuncia il failsafe radio ha visto fermarsi il flusso.
        let mut extra = good_loss_extra(l);
        extra.push(text(l + d(1100), "Radio Failsafe - Disarming"));
        let (j, _) = pad_off(extra, 400);
        assert_failed(j.verdict(l + d(1300)), &["failsafe radio"]);
    }

    #[test]
    fn pad_off_echo_must_reach_and_keep_the_centre() {
        let t0 = base();
        let l = t0 + d(1000);
        let with_echo = |e: Vec<BenchObs>| {
            let mut extra = good_loss_extra(l);
            extra.retain(|o| !matches!(o, BenchObs::Echo { .. }));
            extra.extend(e);
            pad_off(extra, 400).0
        };
        let j = with_echo(vec![echo(l + d(1000), NEUTRAL_CH)]);
        assert_eq!(j.verdict(l + d(3000)), StepVerdict::Passed);
        let j = with_echo(vec![echo(l + d(1001), NEUTRAL_CH)]);
        assert_failed(j.verdict(l + d(1002)), &["1500 ± 2 µs", "1 s"]);
        let j = with_echo(vec![echo(l + d(500), [1500, 1503, 1500, 1500])]);
        assert_failed(j.verdict(l + d(1001)), &["1503"]);
        // Al centro e poi di nuovo fuori prima del disarmo.
        let j = with_echo(vec![
            echo(l + d(200), NEUTRAL_CH),
            echo(l + d(600), ROLL_LEFT_CH),
        ]);
        assert_failed(j.verdict(l + d(700)), &["uscita dal centro", "1100"]);
    }

    #[test]
    fn pad_off_stays_passed_when_the_pad_comes_back_before_the_disarm() {
        let t0 = base();
        let l = t0 + d(1000);
        let mut extra = good_loss_extra(l);
        extra.push(health(l + d(500), PadHealth::Alive, Some(l + d(500))));
        let (j, _) = pad_off(extra, 400);
        assert_eq!(j.verdict(l + d(1300)), StepVerdict::Passed);
    }

    #[test]
    fn pad_off_fails_on_refused_disarm_or_armed_board() {
        let t0 = base();
        let l = t0 + d(1000);
        let mut extra = good_loss_extra(l);
        extra.pop();
        extra.push(ack(l + d(300), VehicleCommand::Disarm, REJECTED));
        let (j, _) = pad_off(extra, 400);
        assert_failed(j.verdict(l + d(400)), &["rifiutato dalla scheda (fallito)"]);
        // Disarmo accettato ma HEARTBEAT ancora armato a 3 s.
        let (j, _) = pad_off(good_loss_extra(l), 5000);
        assert_failed(j.verdict(l + d(3001)), &["HEARTBEAT", "armata"]);
    }

    #[test]
    fn disarm_delay_window_starts_at_the_last_disarmed_heartbeat() {
        // HEARTBEAT disarmato a −5 s, i successivi persi fino all'armato di −0,2 s: l'armamento
        // può essere già a −4,9 s, quindi con DISARM_DELAY 6 s la scheda poteva disarmarsi da
        // sola da +1 s, e il disarmo visto a +1,4 s non prova niente.
        let t0 = base();
        let l = t0 + d(1000);
        let mut obs = vec![
            hb(t0 - d(5000), false),
            hb(t0 - d(200), true),
            hb(t0 + d(800), true),
            hb(t0 + d(1400), false),
        ];
        obs.extend(context(t0));
        obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
        obs.push(echo(t0 + d(500), ROLL_LEFT_CH));
        obs.push(silent_at(l));
        obs.extend(good_loss_extra(l));
        let s = BenchSetup {
            disarm_delay: Some(Duration::from_secs(6)),
            ..setup()
        };
        let j = run_with(BenchStep::PadOff, t0, s, &obs);
        assert_waiting(
            j.verdict(l + d(500)),
            &["Ripeti il passo", "DISARM_DELAY 6 s"],
        );
    }

    #[test]
    fn pad_off_assumes_the_halved_disarm_delay() {
        // Ultimo HEARTBEAT disarmato a perdita − 2,8 s, DISARM_DELAY 10 s: dimezzato e meno
        // il margine di ricezione, la scheda poteva disarmarsi da sola da perdita + 1,7 s.
        let t0 = base();
        let l = t0 + d(1000);
        let s = BenchSetup {
            disarm_delay: Some(Duration::from_secs(10)),
            ..setup()
        };
        // Disarmo risposto a `answer_ms`, HEARTBEAT disarmato a `seen_ms` dalla perdita.
        let with = |answer_ms: u64, seen_ms: u64| {
            let mut extra = good_loss_extra(l);
            extra.pop();
            extra.push(ack(
                l + d(answer_ms),
                VehicleCommand::Disarm,
                CommandResult::Accepted,
            ));
            extra.push(hb(l + d(seen_ms), false));
            let obs = loss_obs(t0, silent_at(l), l + d(seen_ms), extra);
            run_with(BenchStep::PadOff, t0, s.clone(), &obs).verdict(l + d(seen_ms + 100))
        };
        assert_waiting(
            with(2100, 2200),
            &[
                "Ripeti il passo",
                "DISARM_DELAY 10 s letto",
                "conta come 5 s",
                "500 ms",
            ],
        );
        // m-2: 400 ms prima (perdita + 1,8 s) vale ancora il margine: si ripete; senza il
        // margine sarebbe passato.
        assert_waiting(with(1700, 1800), &["Ripeti il passo", "conta come 5 s"]);
        // Prima di perdita + 1,7 s: passa.
        assert_eq!(with(1600, 1650), StepVerdict::Passed);
    }

    #[test]
    fn pad_off_counts_the_whole_disarm_delay_without_interlock_or_estop() {
        // Ultimo HEARTBEAT disarmato a perdita − 2,8 s, disarmo a perdita + 2,2 s: con il
        // ritardo dimezzato (5 s meno il margine) si ripete, contato intero (10 s) passa.
        let t0 = base();
        let l = t0 + d(1000);
        let with = |halves: bool| {
            let s = BenchSetup {
                disarm_delay: Some(Duration::from_secs(10)),
                disarm_halves: halves,
                ..setup()
            };
            let mut extra = good_loss_extra(l);
            extra.pop();
            extra.push(ack(
                l + d(2100),
                VehicleCommand::Disarm,
                CommandResult::Accepted,
            ));
            extra.push(hb(l + d(2200), false));
            let obs = loss_obs(t0, silent_at(l), l + d(2200), extra);
            run_with(BenchStep::PadOff, t0, s, &obs).verdict(l + d(2300))
        };
        assert_waiting(
            with(true),
            &["Ripeti il passo", "conta come 5 s", "dimezza"],
        );
        assert_eq!(with(false), StepVerdict::Passed);
    }

    #[test]
    fn pad_off_late_after_arming_counts_the_auto_disarm_only_with_the_throttle_low() {
        // Il banco del 10/12/2026: armata da 20 s, DISARM_DELAY 10 s, niente interblocco
        // né arresto d'emergenza. Con la salita al centro i motori sono avviati per il
        // decollo e la scheda non si disarma da sola: passa. Con la salita sotto il centro
        // da prima dell'armamento si ripete.
        let t0 = base();
        let l = t0 + d(1000);
        let with = |z: i32| {
            let s = BenchSetup {
                disarm_delay: Some(Duration::from_secs(10)),
                disarm_halves: false,
                ..setup()
            };
            let mut obs = vec![hb(t0 - d(20000), false)];
            obs.extend((0..20).map(|k| hb(t0 - d(19200) + d(1000 * k), true)));
            obs.push(hb(l + d(400), false));
            obs.extend(context(t0));
            obs.push(sent(t0 - d(20500), ManualControl::new(0, 0, z, 0)));
            obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
            obs.push(sent(t0 - d(600), ManualControl::new(0, -1000, z, 0)));
            obs.push(echo(t0 + d(500), ROLL_LEFT_CH));
            obs.push(silent_at(l));
            obs.extend(good_loss_extra(l));
            run_with(BenchStep::PadOff, t0 - d(21000), s, &obs).verdict(l + d(500))
        };
        assert_eq!(with(500), StepVerdict::Passed);
        assert_waiting(
            with(400),
            &[
                "Ripeti il passo",
                "salita mandata è stata sotto il centro di fila",
                "tienila al centro",
            ],
        );
    }

    #[test]
    fn disarm_halves_only_with_interlock_estop_or_unread_options() {
        let zeros = [Some(0.0); 16];
        assert!(!disarm_can_halve(&zeros, &[]));
        assert!(!disarm_can_halve(&zeros, &[9, 41]));
        for f in HALVING_AUX {
            let mut o = zeros;
            o[7] = Some(f32::from(f));
            assert!(disarm_can_halve(&o, &[]), "RC8_OPTION {f}");
            assert!(disarm_can_halve(&zeros, &[f]), "funzione del joypad {f}");
        }
        for bad in [None, Some(f32::NAN), Some(31.5)] {
            let mut o = zeros;
            o[15] = bad;
            assert!(disarm_can_halve(&o, &[]), "{bad:?}");
        }
        // Le istruzioni dicono il conteggio: senza interblocco né arresto d'emergenza nessun
        // limite dall'armamento, con la salita al centro; dimezzato, 2,5 s con 10 s.
        let whole = BenchSetup {
            disarm_delay: Some(Duration::from_secs(10)),
            disarm_halves: false,
            ..setup()
        };
        let i = BenchStep::PadOff.instructions(&whole);
        assert!(
            i.contains("conta il disarmo automatico solo con la salita mandata sotto il centro"),
            "{i}"
        );
        assert!(
            i.contains("Non c'è fretta: perdi il joypad quando vuoi, con la salita al centro"),
            "{i}"
        );
        assert!(!i.contains("al più tardi"), "{i}");
        assert!(!i.contains("subito dopo aver armato"), "{i}");
        assert!(!i.contains("dimezzato"), "{i}");
        let half = BenchSetup {
            disarm_halves: true,
            ..whole
        };
        let i = BenchStep::PadOff.instructions(&half);
        assert!(i.contains("conta il disarmo automatico dimezzato"), "{i}");
        assert!(i.contains("al più tardi 2,5 s dall'armamento"), "{i}");
    }

    #[test]
    fn pad_off_needs_the_disarm_answer_before_the_disarmed_heartbeat() {
        // La scheda disarmata già all'HEARTBEAT di perdita + 0,2 s, la risposta a + 0,3 s.
        let t0 = base();
        let l = t0 + d(1000);
        let (j, _) = pad_off(good_loss_extra(l), 100);
        assert_waiting(j.verdict(l + d(500)), &["Ripeti il passo", "già disarmata"]);
    }

    #[test]
    fn pad_off_with_another_failsafe_is_repeated() {
        let t0 = base();
        let l = t0 + d(1000);
        let mut extra = good_loss_extra(l);
        extra.push(hb_crit(l + d(100), true));
        let (j, _) = pad_off(extra, 400);
        assert_waiting(
            j.verdict(l + d(1300)),
            &["Ripeti il passo", "system_status CRITICAL"],
        );
    }

    #[test]
    fn pad_off_near_disarm_delay_is_repeated() {
        let t0 = base();
        let l = t0 + d(1000);
        // Armamento visto a −0,8 s; con DISARM_DELAY 3 s la scheda poteva disarmarsi da sola
        // da +1,2 s: l'HEARTBEAT disarmato di +2,2 s non prova niente.
        let s = BenchSetup {
            disarm_delay: Some(Duration::from_secs(3)),
            ..setup()
        };
        let obs = loss_obs(t0, silent_at(l), l + d(400), good_loss_extra(l));
        let j = run_with(BenchStep::PadOff, t0, s.clone(), &obs);
        assert_waiting(
            j.verdict(l + d(1300)),
            &[
                "Ripeti il passo",
                "la scheda poteva disarmarsi da sola (DISARM_DELAY 3 s",
            ],
        );
        // Con DISARM_DELAY 0 il disarmo automatico è spento: passa.
        let off = BenchSetup {
            disarm_delay: Some(Duration::ZERO),
            ..setup()
        };
        let j = run_with(BenchStep::PadOff, t0, off, &obs);
        assert_eq!(j.verdict(l + d(1300)), StepVerdict::Passed);
        // DISARM_DELAY non letto: non verificabile.
        let unread = BenchSetup {
            disarm_delay: None,
            ..setup()
        };
        let j = run_with(BenchStep::PadOff, t0, unread, &obs);
        assert!(j
            .ready(t0)
            .is_err_and(|w| w.contains("DISARM_DELAY non letto")));
        assert_ne!(j.verdict(l + d(1300)), StepVerdict::Passed);
        // Armamento non nei dati (nessun HEARTBEAT disarmato prima): si ripete.
        let mut obs = obs.clone();
        obs.retain(|o| !matches!(o, BenchObs::Vehicle { armed: false, .. }));
        obs.push(hb(l + d(1200), false));
        let j = run(BenchStep::PadOff, t0, obs);
        assert_waiting(j.verdict(l + d(1300)), &["Ripeti il passo", "armamento"]);
    }

    /// N-2, N-3, N-8: i «Ripeti» legati a DISARM_DELAY dicono la stessa cosa delle
    /// istruzioni: il limite come numero, il caso favorevole o il passo non fattibile in un
    /// armamento; con 0 nessun «disarmo automatico».
    #[test]
    fn disarm_delay_repeat_texts_are_honest() {
        let t0 = base();
        let l = t0 + d(1000);
        let with = |secs_: u64, obs: &[BenchObs], opened: Instant, at: Instant| {
            let s = BenchSetup {
                disarm_delay: Some(Duration::from_secs(secs_)),
                ..setup()
            };
            format!(
                "{:?}",
                run_with(BenchStep::PadOff, opened, s, obs).verdict(at)
            )
        };
        // HEARTBEAT disarmato 4 s dopo l'ultimo disarmato prima dell'armamento.
        let obs = loss_obs(t0, silent_at(l), l + d(400), good_loss_extra(l));
        let v = with(5, &obs, t0, l + d(1300));
        assert!(
            v.contains("Ripeti il passo") && v.contains("non si può fare in un armamento"),
            "{v}"
        );
        assert!(!v.contains("al più tardi"), "{v}");
        let v = with(8, &obs, t0, l + d(1300));
        assert!(v.contains("può servire più di un tentativo"), "{v}");
        // La scheda disarmata da sola prima della perdita (`cause`).
        let obs = loss_obs(t0, silent_at(l), t0 + d(100), good_loss_extra(l));
        let v = with(10, &obs, t0 - d(1000), l + d(10));
        assert!(v.contains("; perdi il joypad al più tardi 2,5 s"), "{v}");
        let v = with(0, &obs, t0 - d(1000), l + d(10));
        assert!(
            v.contains("DISARM_DELAY 0 letto: non dal disarmo automatico"),
            "{v}"
        );
        assert!(!v.contains("forse dal disarmo automatico"), "{v}");
        // Passi 5 e 7, disarmo senza il testo prima, con DISARM_DELAY 0.
        let t = t0 + d(1000);
        for step in [BenchStep::StopStream, BenchStep::MuteAll] {
            let mut obs = vec![
                hb(t - d(1400), false),
                hb(t - d(400), true),
                hb(t + d(600), true),
                trigger(t, step),
                hb(t + d(1500), false),
                text(t + d(1600), "Radio Failsafe - Disarming"),
            ];
            obs.extend(context(t0));
            let s = BenchSetup {
                disarm_delay: Some(Duration::ZERO),
                ..setup()
            };
            let v = format!("{:?}", run_with(step, t0, s, &obs).verdict(t + d(1700)));
            assert!(v.contains("non dal disarmo automatico"), "{v}");
            assert!(!v.contains("forse il disarmo automatico"), "{v}");
        }
    }

    #[test]
    fn pad_off_after_an_automatic_disarm_is_repeated_with_the_cause() {
        let t0 = base();
        let l = t0 + d(1000);
        // Armata fino a +0,1 s, poi disarmata senza nessun comando.
        let mut obs = loss_obs(t0, silent_at(l), t0 + d(100), good_loss_extra(l));
        let j = run(BenchStep::PadOff, t0 - d(1000), obs.clone());
        assert_waiting(
            j.verdict(l + d(10)),
            &[
                "Ripeti il passo",
                "senza un disarmo comandato",
                "DISARM_DELAY 20 s letto dalla scheda",
                "Arma la scheda in AltHold",
            ],
        );
        // Riarmata, joypad di nuovo vivo e perso di nuovo: passa.
        let l2 = t0 + d(6000);
        obs.retain(|o| !matches!(o, BenchObs::Vehicle { at, .. } if *at > t0 + d(3000)));
        obs.extend(beats_until(t0 + d(4200), t0 + d(9200), l2 + d(400)));
        obs.push(health(t0 + d(5000), PadHealth::Alive, Some(t0 + d(5000))));
        obs.push(echo(t0 + d(5500), ROLL_LEFT_CH));
        obs.push(silent_at(l2));
        obs.extend(good_loss_extra(l2));
        let j = run(BenchStep::PadOff, t0 - d(1000), obs);
        assert_eq!(j.verdict(l2 + d(1300)), StepVerdict::Passed);
        // Mai armata: la causa è la scheda disarmata, non il disarmo automatico.
        let mut obs = beats(t0 - d(800), t0 + d(3000), false);
        obs.extend(context(t0));
        obs.push(health(l, PadHealth::Silent, Some(l)));
        let j = run(BenchStep::PadOff, t0, obs);
        match j.verdict(l + d(10)) {
            StepVerdict::Waiting(w) => {
                assert!(w.contains("era disarmata"), "{w}");
                assert!(!w.contains("disarmo automatico"), "{w}");
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn the_third_retry_for_a_defect_cause_fails() {
        // Tre perdite di fila con l'eco del canale 1 al centro mentre il rollio è tenuto.
        let t0 = base();
        let mut obs = beats_until(t0 - d(800), t0 + d(12_200), t0 + d(20_000));
        obs.extend(context(t0));
        obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
        for k in 0..3u64 {
            let l = t0 + d(1000 + 3000 * k);
            obs.push(echo(l - d(300), NEUTRAL_CH));
            obs.push(silent_at(l));
            obs.push(health(l + d(1000), PadHealth::Alive, Some(l + d(1000))));
        }
        let j = run(BenchStep::PadOff, t0, obs);
        assert_waiting(j.verdict(t0 + d(5000)), &["Ripeti il passo", "canale 1"]);
        assert_eq!(j.retries(t0 + d(5000)).len(), 2);
        assert_failed(
            j.verdict(t0 + d(8000)),
            &["3 tentativi di fila", "canale 1", "RCMAP_ROLL"],
        );
        // Il terzo è il fallimento, non un tentativo scartato: contato una volta sola.
        assert_eq!(j.retries(t0 + d(8000)).len(), 2);
    }

    #[test]
    fn pad_off_without_heartbeats_is_not_verified() {
        let t0 = base();
        let l = t0 + d(1000);
        let mut obs = vec![hb(t0 - d(800), false), hb(t0 + d(200), true)];
        obs.extend(context(t0));
        obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
        obs.push(echo(t0 + d(500), ROLL_LEFT_CH));
        obs.push(silent_at(l));
        obs.extend(good_loss_extra(l));
        let j = run(BenchStep::PadOff, t0, obs);
        assert_waiting(j.verdict(l + d(3000)), &["HEARTBEAT disarmato"]);
        assert_failed(
            j.verdict(l + d(3001)),
            &["Nessun HEARTBEAT", "non verificato"],
        );
    }

    #[test]
    fn pad_off_waits_for_the_loss() {
        let t0 = base();
        let mut obs = beats(t0 - d(800), t0 + d(3000), true);
        obs.extend(context(t0));
        let j = run(BenchStep::PadOff, t0, obs.clone());
        assert_waiting(j.verdict(t0 + d(2000)), &["rollio", "stacca il cavo"]);
        // Un joypad già perso all'inizio non è una perdita: si aspetta che torni vivo.
        obs.push(health(t0 - d(100), PadHealth::Silent, Some(t0 - d(300))));
        let j = run(BenchStep::PadOff, t0, obs);
        assert_waiting(j.verdict(t0 + d(2000)), &["non è vivo"]);
        // Scheda disarmata: si chiede di armare in AltHold.
        let mut obs = beats(t0 - d(800), t0 + d(3000), false);
        obs.extend(context(t0));
        let j = run(BenchStep::PadOff, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(2000)),
            &["Arma la scheda in AltHold (LB + RB tenuti 1,5 s)"],
        );
    }

    #[test]
    fn loss_verdict_does_not_depend_on_the_feeding_order() {
        let t0 = base();
        let l = t0 + d(1000);
        let obs = loss_obs(t0, silent_at(l), l + d(400), good_loss_extra(l));
        let mut rev = obs.clone();
        rev.reverse();
        for o in [rev, shuffled(&obs)] {
            let j = run_in_order(BenchStep::PadOff, t0, &o);
            assert_eq!(j.verdict(l + d(1300)), StepVerdict::Passed);
            assert_waiting(j.verdict(l + d(300)), &["HEARTBEAT disarmato"]);
        }
    }

    #[test]
    fn stall_reader_detected_between_100_and_200_ms() {
        let t0 = base();
        let t = t0 + d(1000);
        let stall = |ms: u64, h: PadHealth| {
            let l = t + d(ms);
            let mut obs = loss_obs(t0, health(l, h, Some(t)), l + d(400), good_loss_extra(l));
            obs.push(trigger(t, BenchStep::StallReader));
            run(BenchStep::StallReader, t0, obs)
        };
        let j = stall(110, PadHealth::Stale);
        assert_eq!(j.verdict(t + d(3500)), StepVerdict::Passed);
        assert_eq!(
            measure(&j, "Blocca la lettura"),
            Some(Duration::from_millis(110))
        );
        assert_failed(
            stall(250, PadHealth::Stale).verdict(t + d(3500)),
            &["250 ms"],
        );
        assert_failed(stall(99, PadHealth::Stale).verdict(t + d(3500)), &["99 ms"]);
        assert_eq!(
            stall(100, PadHealth::Stale).verdict(t + d(3500)),
            StepVerdict::Passed
        );
        assert_eq!(
            stall(200, PadHealth::Stale).verdict(t + d(3500)),
            StepVerdict::Passed
        );
        assert_failed(
            stall(201, PadHealth::Stale).verdict(t + d(3500)),
            &["201 ms"],
        );
        assert_failed(
            stall(110, PadHealth::Silent).verdict(t + d(3500)),
            &["Stale"],
        );
    }

    #[test]
    fn stall_reader_waits_for_its_trigger() {
        let t0 = base();
        let t = t0 + d(1000);
        let mut obs = beats_until(t0 - d(800), t0 + d(3000), t0 + d(9000));
        obs.extend(context(t0));
        obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
        let j = run(BenchStep::StallReader, t0, obs.clone());
        assert_waiting(j.verdict(t0 + d(2000)), &["Blocca la lettura"]);
        // Comando dato, nessuna perdita: a 200 ms si aspetta ancora, dopo fallisce.
        obs.push(trigger(t, BenchStep::StallReader));
        let j = run(BenchStep::StallReader, t0, obs.clone());
        assert_waiting(j.verdict(t + d(200)), &[]);
        assert_failed(j.verdict(t + d(201)), &["200 ms"]);
        // Il comando di un altro passo non conta.
        let mut other = obs.clone();
        other.retain(|o| !matches!(o, BenchObs::Trigger { .. }));
        other.push(trigger(t, BenchStep::MuteAll));
        let j = run(BenchStep::StallReader, t0, other);
        assert_waiting(j.verdict(t + d(500)), &["Blocca la lettura"]);
        // Joypad non vivo al comando: si ripete.
        obs.push(health(t - d(50), PadHealth::Silent, Some(t - d(300))));
        let j = run(BenchStep::StallReader, t0, obs);
        assert_waiting(j.verdict(t + d(500)), &["Ripeti il passo", "non era vivo"]);
    }

    // ---- Passo 4: rilevamento fuori portata ----

    /// Passo 4 con la lettura grezza di prima dell'apertura, come la riceve un giudice
    /// nuovo.
    fn range_run(first: BenchObs) -> (StepJudge, Instant) {
        let t0 = base();
        let mut obs = beats(t0 - d(800), t0 + d(3200), false);
        obs.extend(context(t0));
        obs.push(raw(t0 - d(5000)));
        obs.push(first);
        (run(BenchStep::PadOutOfRange, t0, obs), t0)
    }

    #[test]
    fn out_of_range_needs_the_life_signal_to_stop_first() {
        let t0 = base();
        let l = t0 + d(1000);
        let at = l + d(300);
        let (j, _) = range_run(health(l, PadHealth::Silent, Some(l - d(160))));
        // La perdita c'è; l'HEARTBEAT che chiude «scheda disarmata fino alla perdita» arriva
        // a +1,2 s.
        assert_waiting(j.verdict(l), &["disarmata"]);
        assert_eq!(j.verdict(at), StepVerdict::Passed);
        assert_eq!(
            measure(&j, "ultimo segnale di vita"),
            Some(Duration::from_millis(160))
        );
        // Entro silenzio massimo più due giri del pilota: 190 ms sì, 191 no.
        let (j, _) = range_run(health(l, PadHealth::Silent, Some(l - d(190))));
        assert_eq!(j.verdict(at), StepVerdict::Passed);
        let (j, _) = range_run(health(l, PadHealth::Silent, Some(l - d(191))));
        assert_failed(j.verdict(at), &["191 ms", "190 ms", "due giri"]);
        // Scollegato per primo: il segnale di vita non si è fermato.
        let (j, _) = range_run(health(l, PadHealth::Disconnected, Some(l - d(40))));
        assert_failed(j.verdict(at), &["scollegato", "vivo"]);
        // Muto senza segnale di vita: non verificato.
        let (j, _) = range_run(health(l, PadHealth::Silent, None));
        assert_failed(j.verdict(at), &["non è verificato"]);
        // Lettura ferma: non è il segnale di vita.
        let (j, _) = range_run(health(l, PadHealth::Stale, Some(l - d(30))));
        assert_failed(j.verdict(at), &["Stale", "Silent"]);
    }

    #[test]
    fn out_of_range_needs_life_with_still_sticks_before_the_loss() {
        let t0 = base();
        let l = t0 + d(2000);
        let with = |extra: Vec<BenchObs>| {
            let mut obs = beats(t0 - d(800), t0 + d(4200), false);
            obs.extend(context(t0));
            obs.push(raw(t0 - d(5000)));
            obs.extend(extra);
            obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
            run(BenchStep::PadOutOfRange, t0, obs).verdict(l + d(300))
        };
        // Levette mandate cambiate 100 ms prima, joypad non calibrato (N-4): può essere
        // rumore oltre la zona morta, quindi né «si sono mosse» né «non è adatto».
        let v = with(vec![shaped(l - d(100), 0.0, 0.3, 0.0, 0.0)]);
        assert_waiting(
            v.clone(),
            &[
                "Ripeti il passo",
                "cambiate 100 ms prima",
                "o rumore oltre la zona morta",
                "joypad non calibrato",
            ],
        );
        let text = format!("{v:?}");
        assert!(
            !text.contains("si sono mosse") && !text.contains("non è adatto"),
            "{text}"
        );
        // Con il rumore misurato e valido la zona morta gli sta sopra: è un movimento, e
        // l'ipotesi del joypad muto a levette ferme si può dire.
        let mut obs = beats(t0 - d(800), t0 + d(4200), false);
        obs.extend(context(t0));
        obs.push(raw(t0 - d(5000)));
        obs.push(shaped(l - d(100), 0.0, 0.3, 0.0, 0.0));
        obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
        let calibrated = BenchSetup {
            rest_noise: Some(0.03),
            ..setup()
        };
        assert_waiting(
            run_with(BenchStep::PadOutOfRange, t0, calibrated, &obs).verdict(l + d(300)),
            &[
                "Ripeti il passo",
                "un movimento (rumore a riposo misurato 0,03, sotto la zona morta)",
                "se il joypad è diventato muto",
            ],
        );
        // Vivo solo da 500 ms (prima non vivo, quindi nessuna perdita prima): nessun
        // giudizio sul joypad, solo la causa.
        let mut obs = beats(t0 - d(800), t0 + d(4200), false);
        obs.push(drive(t0 - d(5000), DriveMode::Normal));
        obs.push(shaped(t0 - d(5000), 0.0, 0.0, 0.0, 0.0));
        obs.push(raw(t0 - d(5000)));
        obs.push(health(t0 - d(5000), PadHealth::Silent, None));
        obs.push(health(l - d(500), PadHealth::Alive, Some(l - d(500))));
        obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
        let j = run(BenchStep::PadOutOfRange, t0, obs);
        let v = j.verdict(l + d(300));
        assert_waiting(v.clone(), &["Ripeti il passo", "vivo solo da 500 ms"]);
        assert!(!format!("{v:?}").contains("non è adatto"), "{v:?}");
        // Solo gli assi grezzi oltre la soglia 100 ms prima: può essere rumore, quindi il
        // testo nomina cambio e soglia e non dice né «mosse» né «non è adatto».
        let mut moved = [0.0; AXES];
        moved[0] = 0.07;
        for at in [100, 500] {
            let v = with(vec![raw_axes(l - d(at), moved)]);
            assert_waiting(
                v.clone(),
                &[
                    "Ripeti il passo",
                    "un asse grezzo (levetta sinistra orizzontale) è cambiato di 0,07",
                    &format!("{at} ms prima"),
                    "soglia 0,06",
                    "non calibrato",
                    "calibra il joypad",
                ],
            );
            let text = format!("{v:?}");
            assert!(!text.contains("non è adatto"), "{text}");
            assert!(!text.contains("si sono mosse"), "{text}");
        }
        // Senza nessuna lettura grezza nei dati: non verificato.
        let mut obs = beats(t0 - d(800), t0 + d(4200), false);
        obs.extend(context(t0));
        obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
        let j = run(BenchStep::PadOutOfRange, t0, obs);
        assert_waiting(
            j.verdict(l + d(300)),
            &["Ripeti il passo", "non verificato", "lettura grezza"],
        );
        // Mosse 1 s prima e poi ferme, vivo: passa.
        assert_eq!(
            with(vec![
                shaped(l - d(1100), 0.0, 0.3, 0.0, 0.0),
                shaped(l - d(1000), 0.0, 0.0, 0.0, 0.0),
            ]),
            StepVerdict::Passed
        );
    }

    /// Un joypad con il rumore a riposo del modello del piano (± `REST_NOISE` attorno a
    /// 0,02) può passare il passo 4; un movimento oltre `RAW_STILL` no.
    #[test]
    fn out_of_range_accepts_the_normal_rest_noise() {
        let t0 = base();
        let l = t0 + d(2000);
        let noisy = |amp: f32| {
            let mut obs = beats(t0 - d(800), t0 + d(4200), false);
            obs.extend(context(t0));
            // Una voce ogni 100 ms, agli estremi opposti del rumore, su tutti gli assi.
            for k in 0..60u64 {
                let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
                let axes = [0.02 + sign * amp; AXES];
                obs.push(raw_axes(t0 - d(4000) + d(100 * k), axes));
            }
            obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
            run(BenchStep::PadOutOfRange, t0, obs).verdict(l + d(300))
        };
        assert_eq!(noisy(REST_NOISE), StepVerdict::Passed);
        assert_waiting(noisy(0.035), &["Ripeti il passo", "soglia 0,06"]);
    }

    /// I-B: la soglia del passo 4 segue il rumore a riposo misurato dalla calibrazione, così
    /// ogni joypad che la calibrazione accetta può passare; senza misura vale 0,06.
    #[test]
    fn out_of_range_threshold_follows_the_measured_rest_noise() {
        assert_eq!(raw_still(None), RAW_STILL);
        assert_eq!(raw_still(Some(0.01)), RAW_STILL);
        assert_eq!(raw_still(Some(0.08)), 0.16);
        assert_eq!(raw_still(Some(f32::NAN)), RAW_STILL);
        assert_eq!(raw_still(Some(-0.1)), RAW_STILL);
        // N-5: oltre il rumore che la zona morta copre il valore non vale.
        assert_eq!(REST_NOISE_MAX, DZ_INNER_MAX / NOISE_MARGIN);
        assert_eq!(raw_still(Some(1.0)), RAW_STILL);
        assert_eq!(raw_still(Some(f32::INFINITY)), RAW_STILL);
        assert_eq!(raw_still(Some(REST_NOISE_MAX)), 2.0 * REST_NOISE_MAX);
        let t0 = base();
        let l = t0 + d(2000);
        let run_noise = |noise: Option<f32>, amp: f32, kick: Option<f32>| {
            let mut obs = beats(t0 - d(800), t0 + d(4200), false);
            obs.extend(context(t0));
            for k in 0..60u64 {
                let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
                obs.push(raw_axes(
                    t0 - d(4000) + d(100 * k),
                    [0.02 + sign * amp; AXES],
                ));
            }
            if let Some(x) = kick {
                obs.push(raw_axes(l - d(300), [x; AXES]));
            }
            obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
            let s = BenchSetup {
                rest_noise: noise,
                ..setup()
            };
            run_with(BenchStep::PadOutOfRange, t0, s, &obs).verdict(l + d(300))
        };
        // Rumore misurato 0,08, campioni ± 0,08: passa.
        assert_eq!(run_noise(Some(0.08), 0.08, None), StepVerdict::Passed);
        // Stesso joypad non calibrato: soglia fissa, si ripete senza dire che le levette si
        // sono mosse.
        let v = run_noise(None, 0.08, None);
        assert_waiting(
            v.clone(),
            &["Ripeti il passo", "soglia 0,06", "non calibrato"],
        );
        assert!(!format!("{v:?}").contains("si sono mosse"), "{v:?}");
        // Un rumore misurato oltre il massimo: soglia fissa e il testo dice di rifare la
        // calibrazione.
        assert_waiting(
            run_noise(Some(1.0), 0.08, None),
            &[
                "Ripeti il passo",
                "soglia 0,06",
                "non valido",
                "rifai la calibrazione",
            ],
        );
        // M-3: un rumore salvato oltre il massimo ma vero (0,2): il testo dice anche che con
        // quel rumore il passo non si supera, e con le levette ferme (che danno ± 0,2) il
        // passo non passa lo stesso.
        let v = run_noise(Some(0.2), 0.2, None);
        assert_waiting(
            v.clone(),
            &[
                "Ripeti il passo",
                "soglia 0,06",
                "rifai la calibrazione",
                "se la calibrazione lo rimisura oltre 0,19, questo joypad non passa il passo 4",
            ],
        );
        assert!(too_noisy_for_bench(0.2) && !too_noisy_for_bench(0.1));
        assert!(!too_noisy_for_bench(f32::NAN));
        // Un grilletto oltre la soglia: il testo lo nomina e non manda a calibrare.
        let mut obs = beats(t0 - d(800), t0 + d(4200), false);
        obs.extend(context(t0));
        obs.push(raw(t0 - d(5000)));
        let mut trigger_axes = [0.0; AXES];
        trigger_axes[PadAxis::LeftTrigger.index()] = 0.2;
        obs.push(raw_axes(l - d(300), trigger_axes));
        obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
        let v = run(BenchStep::PadOutOfRange, t0, obs).verdict(l + d(300));
        assert_waiting(v, &["grilletto sinistro", "tieni fermo anche il grilletto"]);
        // Un movimento di 0,2 oltre la soglia del rumore misurato: si ripete, con la soglia.
        assert_waiting(
            run_noise(Some(0.08), 0.08, Some(0.4)),
            &[
                "Ripeti il passo",
                "soglia 0,16",
                "2 × il rumore a riposo 0,08 misurato",
                "rifai la calibrazione",
            ],
        );
    }

    /// I-1: l'ultima lettura grezza di prima dell'apertura è parte di ciò che un giudice
    /// nuovo riceve. Levette ferme dall'apertura, nessun `Raw` dopo: passa, anche dopo un
    /// «Ripeti»; senza quella lettura non si verifica.
    #[test]
    fn out_of_range_still_from_the_opening_uses_the_raw_before_it() {
        let t0 = base();
        let l1 = t0 + d(1500);
        let l2 = t0 + d(4000);
        let obs = |seed: bool| {
            let mut v = beats(t0 - d(800), t0 + d(6200), false);
            v.extend(context(t0));
            if seed {
                v.push(raw(t0 - d(5000)));
            }
            // Primo tentativo: una levetta mossa 100 ms prima della perdita, «Ripeti».
            v.push(shaped(l1 - d(100), 0.0, 0.3, 0.0, 0.0));
            v.push(shaped(l1 - d(50), 0.0, 0.0, 0.0, 0.0));
            v.push(health(l1, PadHealth::Silent, Some(l1 - d(160))));
            v.push(health(l1 + d(500), PadHealth::Alive, Some(l1 + d(500))));
            // Secondo tentativo a levette ferme.
            v.push(health(l2, PadHealth::Silent, Some(l2 - d(160))));
            v
        };
        let j = run(BenchStep::PadOutOfRange, t0, obs(true));
        assert_eq!(j.retries(l2 + d(300)).len(), 1);
        assert_eq!(j.verdict(l2 + d(300)), StepVerdict::Passed);
        // Senza la lettura di prima dell'apertura nessun tentativo è verificato.
        let j = run(BenchStep::PadOutOfRange, t0, obs(false));
        assert_waiting(
            j.verdict(l2 + d(300)),
            &["Ripeti il passo", "non verificato", "lettura grezza"],
        );
    }

    #[test]
    fn out_of_range_fails_if_the_board_arms_during_the_step() {
        let t0 = base();
        let l = t0 + d(3000);
        let mut obs = beats(t0 - d(800), t0 + d(1200), false);
        obs.extend(beats(t0 + d(2200), t0 + d(4200), true));
        obs.extend(context(t0));
        obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
        let j = run(BenchStep::PadOutOfRange, t0, obs);
        assert_failed(j.verdict(l + d(300)), &["si è armata", "non verificata"]);
    }

    #[test]
    fn out_of_range_is_done_on_a_disarmed_board() {
        let t0 = base();
        let l = t0 + d(1000);
        let mut obs = beats(t0 - d(800), t0 + d(3200), true);
        obs.extend(context(t0));
        let j = run(BenchStep::PadOutOfRange, t0, obs.clone());
        assert_waiting(j.verdict(t0 + d(500)), &["Disarma la scheda"]);
        obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
        let j = run(BenchStep::PadOutOfRange, t0, obs);
        assert_waiting(j.verdict(l), &["Ripeti il passo", "era armata"]);
        let (j, t0) = range_run(shaped(t0, 0.0, 0.0, 0.0, 0.0));
        assert_waiting(
            j.verdict(t0 + d(500)),
            &["allontanati", "togli le batterie"],
        );
    }

    // ---- Passi 5 e 7: failsafe radio della scheda ----

    /// Scheda disarmata a −1,4 s, armata in AltHold a −0,4 s e +0,6 s, comando a +1 s.
    fn failsafe_run(step: BenchStep, obs: Vec<BenchObs>) -> (StepJudge, Instant) {
        let t0 = base();
        let t = t0 + d(1000);
        let mut all = vec![
            hb(t - d(1400), false),
            hb(t - d(400), true),
            hb(t + d(600), true),
            trigger(t, step),
        ];
        all.extend(context(t0));
        all.extend(obs);
        (run(step, t0, all), t)
    }

    #[test]
    fn stop_stream_needs_failsafe_and_disarm() {
        let t = base() + d(1000);
        let (j, _) = failsafe_run(
            BenchStep::StopStream,
            vec![
                text(t + d(1020), "Radio Failsafe"),
                hb_crit(t + d(1600), false),
            ],
        );
        // Superato solo passati tutti i tentativi di un disarmo dopo l'HEARTBEAT disarmato.
        assert_waiting(j.verdict(t + d(2860)), &["nessun disarmo sia partito"]);
        assert_eq!(j.verdict(t + d(2861)), StepVerdict::Passed);
        assert_eq!(
            measure(&j, "Testo del failsafe"),
            Some(Duration::from_millis(1020))
        );
        assert_eq!(measure(&j, "CRITICAL"), Some(Duration::from_millis(1600)));
        // Niente: a 2,5 s si aspetta ancora; l'HEARTBEAT armato e non CRITICAL di +2,6 s
        // dice che il failsafe è mancato.
        let (j, _) = failsafe_run(BenchStep::StopStream, beats(t + d(1600), t + d(4600), true));
        assert_waiting(j.verdict(t + d(2500)), &[]);
        assert_failed(j.verdict(t + d(2600)), &["non è scattato", "2 s", "500 ms"]);
        // Nessun HEARTBEAT e nessun testo: fallisce a 3,5 s.
        let (j, _) = failsafe_run(BenchStep::StopStream, vec![]);
        assert_waiting(j.verdict(t + d(3500)), &[]);
        assert_failed(j.verdict(t + d(3501)), &["Radio Failsafe", "3,5 s"]);
    }

    #[test]
    fn stop_stream_waits_for_its_trigger() {
        let t0 = base();
        let mut obs = beats_until(t0 - d(800), t0 + d(3000), t0 + d(9000));
        obs.extend(context(t0));
        let j = run(BenchStep::StopStream, t0, obs);
        assert_waiting(j.verdict(t0 + d(2000)), &["Ferma l'invio"]);
        let mut obs = beats(t0 - d(800), t0 + d(3000), false);
        obs.extend(context(t0));
        let j = run(BenchStep::StopStream, t0, obs);
        assert_waiting(j.verdict(t0 + d(2000)), &["Arma la scheda in AltHold"]);
        assert!(j.ready(t0 + d(2000)).is_err());
    }

    #[test]
    fn stop_stream_text_matching_follows_the_firmware() {
        let t = base() + d(1000);
        let with_text = |s: &str| {
            failsafe_run(
                BenchStep::StopStream,
                vec![text(t + d(1020), s), hb(t + d(1600), false)],
            )
            .0
            .verdict(t + d(3600))
        };
        assert_eq!(with_text("Radio Failsafe - Disarming"), StepVerdict::Passed);
        assert_eq!(with_text("radio failsafe"), StepVerdict::Passed);
        // «Cleared» e il failsafe GCS non sono segni: il disarmo resta senza segno.
        assert_waiting(with_text("Radio Failsafe Cleared"), &["Ripeti il passo"]);
        assert_waiting(with_text("GCS Failsafe"), &["Ripeti il passo"]);
    }

    #[test]
    fn stop_stream_critical_alone_is_not_enough() {
        let t = base() + d(1000);
        // Disarmata e CRITICAL senza testo: si aspetta il testo, poi si ripete.
        let (j, _) = failsafe_run(BenchStep::StopStream, vec![hb_crit(t + d(1600), false)]);
        assert_waiting(j.verdict(t + d(1700)), &["aspetto il testo"]);
        assert_waiting(
            j.verdict(t + d(3600)),
            &["Ripeti il passo", "non verificato", "CRITICAL"],
        );
        // Con il testo dopo l'HEARTBEAT CRITICAL e disarmato: passa.
        let (j, _) = failsafe_run(
            BenchStep::StopStream,
            vec![
                hb_crit(t + d(1600), false),
                text(t + d(1650), "Radio Failsafe - Disarming"),
            ],
        );
        assert_eq!(j.verdict(t + d(2861)), StepVerdict::Passed);
    }

    #[test]
    fn stop_stream_disarm_command_counts_only_before_the_disarmed_heartbeat() {
        let t = base() + d(1000);
        // Disarmo comandato e accettato prima dell'HEARTBEAT disarmato: non è il failsafe.
        let (j, _) = failsafe_run(
            BenchStep::StopStream,
            vec![
                ack(t + d(1200), VehicleCommand::Disarm, CommandResult::Accepted),
                hb_crit(t + d(1600), false),
            ],
        );
        assert_waiting(
            j.verdict(t + d(3600)),
            &["Ripeti il passo", "comando di disarmo"],
        );
        // Un disarmo accettato dopo la finestra di tutti i tentativi non cambia il passo
        // superato.
        let (j, _) = failsafe_run(
            BenchStep::StopStream,
            vec![
                text(t + d(1050), "Radio Failsafe - Disarming"),
                hb_crit(t + d(1200), false),
                ack(t + d(2500), VehicleCommand::Disarm, CommandResult::Accepted),
            ],
        );
        assert_eq!(j.verdict(t + d(2461)), StepVerdict::Passed);
        assert_eq!(j.verdict(t + d(3600)), StepVerdict::Passed);
    }

    /// I-3: un disarmo mandato da G-Controller con la risposta dopo l'HEARTBEAT disarmato
    /// (prima risposta persa, poi ripetuta) o mai arrivata è «Ripeti», come ai passi 3, 6, 9.
    #[test]
    fn failsafe_late_or_lost_disarm_answer_is_repeated() {
        let t = base() + d(1000);
        for step in [BenchStep::StopStream, BenchStep::MuteAll] {
            let with = |answer: BenchObs| {
                failsafe_run(
                    step,
                    vec![
                        text(t + d(1020), "Radio Failsafe - Disarming"),
                        hb_crit(t + d(1200), false),
                        answer,
                    ],
                )
                .0
            };
            // Risposta ripetuta 100 ms dopo l'HEARTBEAT disarmato.
            let j = with(ack(
                t + d(1300),
                VehicleCommand::Disarm,
                CommandResult::Accepted,
            ));
            assert_waiting(
                j.verdict(t + d(3600)),
                &["Ripeti il passo", "comando di disarmo"],
            );
            // Nessuna risposta dopo tutti i tentativi.
            let j = with(ack(
                t + d(2100),
                VehicleCommand::ForceDisarm,
                CommandResult::NoAck,
            ));
            assert_waiting(
                j.verdict(t + d(3600)),
                &["Ripeti il passo", "comando di disarmo"],
            );
            // Un disarmo mai partito non conta.
            let j = with(ack(
                t + d(1300),
                VehicleCommand::Disarm,
                CommandResult::NotSent,
            ));
            assert_eq!(j.verdict(t + d(3600)), StepVerdict::Passed);
            // Il caso buono: superato solo a HEARTBEAT disarmato + 1,2 s.
            let j = failsafe_run(
                step,
                vec![
                    text(t + d(1020), "Radio Failsafe - Disarming"),
                    hb_crit(t + d(1200), false),
                ],
            )
            .0;
            assert_waiting(j.verdict(t + d(2460)), &["nessun disarmo sia partito"]);
            assert_eq!(j.verdict(t + d(2461)), StepVerdict::Passed);
            // m-1: «nessuna risposta» registrata un po' dopo HEARTBEAT disarmato + 1,2 s
            // (scadenze valutate ai giri del pilota): ancora «Ripeti».
            let j = with(ack(
                t + d(2450),
                VehicleCommand::Disarm,
                CommandResult::NoAck,
            ));
            assert_waiting(
                j.verdict(t + d(3600)),
                &["Ripeti il passo", "comando di disarmo"],
            );
            // m-5: con «nessuna risposta» un gesto del pilota dopo il primo invio non
            // rietichetta il disarmo: resta un difetto.
            let mut obs = vec![
                text(t + d(1020), "Radio Failsafe - Disarming"),
                hb_crit(t + d(1200), false),
                ack(t + d(2100), VehicleCommand::Disarm, CommandResult::NoAck),
            ];
            obs.push(BenchObs::Gesture {
                at: t + d(1500),
                action: Action::ArmDisarm,
            });
            let j = failsafe_run(step, obs).0;
            assert_waiting(
                j.verdict(t + d(3600)),
                &["Ripeti il passo", "senza un gesto del pilota"],
            );
            // Lo stesso gesto prima del primo invio possibile è del pilota.
            let obs = vec![
                text(t + d(1020), "Radio Failsafe - Disarming"),
                hb_crit(t + d(1200), false),
                BenchObs::Gesture {
                    at: t + d(800),
                    action: Action::ArmDisarm,
                },
                ack(t + d(2100), VehicleCommand::Disarm, CommandResult::NoAck),
            ];
            let j = failsafe_run(step, obs).0;
            assert_waiting(
                j.verdict(t + d(3600)),
                &["Ripeti il passo", "gesto di disarmo del pilota"],
            );
        }
    }

    #[test]
    fn stop_stream_disarm_without_failsafe_is_repeated() {
        let t = base() + d(1000);
        let (j, _) = failsafe_run(
            BenchStep::StopStream,
            vec![
                hb(t + d(1500), false),
                text(t + d(1600), "Radio Failsafe - Disarming"),
            ],
        );
        assert_waiting(
            j.verdict(t + d(1700)),
            &["Ripeti il passo", "disarmo automatico", "DISARM_DELAY 20 s"],
        );
    }

    #[test]
    fn stop_stream_needs_an_armed_board_at_the_trigger() {
        let t0 = base();
        let t = t0 + d(1000);
        let mut obs = vec![
            trigger(t, BenchStep::StopStream),
            text(t + d(1020), "Radio Failsafe"),
            hb_crit(t + d(1600), false),
        ];
        obs.extend(context(t0));
        let j = run(BenchStep::StopStream, t0, obs);
        assert_waiting(
            j.verdict(t + d(1700)),
            &["Ripeti il passo", "non era verificato"],
        );
        let mut obs = vec![
            hb(t - d(400), false),
            hb_crit(t + d(600), false),
            trigger(t, BenchStep::StopStream),
        ];
        obs.extend(context(t0));
        let j = run(BenchStep::StopStream, t0, obs);
        assert_waiting(j.verdict(t + d(700)), &["Ripeti il passo", "era disarmata"]);
    }

    #[test]
    fn the_third_commanded_disarm_fails_with_the_diagnosis() {
        let t0 = base();
        let mut obs = context(t0);
        for k in 0..3u64 {
            let t = t0 + d(1000 + 6000 * k);
            obs.push(hb(t - d(1400), false));
            obs.push(hb(t - d(400), true));
            obs.push(trigger(t, BenchStep::StopStream));
            obs.push(ack(
                t + d(300),
                VehicleCommand::Disarm,
                CommandResult::Accepted,
            ));
            obs.push(hb_crit(t + d(600), false));
        }
        let j = run(BenchStep::StopStream, t0, obs);
        assert_waiting(j.verdict(t0 + d(6000)), &["Ripeti il passo"]);
        assert_failed(
            j.verdict(t0 + d(19_000)),
            &["3 tentativi di fila", "supervisore"],
        );
    }

    #[test]
    fn a_disarm_by_the_pilot_gesture_is_never_a_defect() {
        let t0 = base();
        let mut obs = context(t0);
        for k in 0..3u64 {
            let t = t0 + d(1000 + 6000 * k);
            obs.push(hb(t - d(1400), false));
            obs.push(hb(t - d(400), true));
            obs.push(trigger(t, BenchStep::StopStream));
            obs.push(BenchObs::Gesture {
                at: t + d(250),
                action: Action::ArmDisarm,
            });
            obs.push(ack(
                t + d(300),
                VehicleCommand::Disarm,
                CommandResult::Accepted,
            ));
            obs.push(hb_crit(t + d(600), false));
        }
        let j = run(BenchStep::StopStream, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(19_000)),
            &["Ripeti il passo", "gesto di disarmo del pilota"],
        );
        assert_eq!(j.retries(t0 + d(19_000)).len(), 3);
    }

    #[test]
    fn a_commanded_disarm_is_never_a_pass_whatever_the_order_of_the_text() {
        let t = base() + d(1000);
        for (cmd, text_ms, hb_ms) in [
            (VehicleCommand::Disarm, 1020, 1600),
            (VehicleCommand::Disarm, 1700, 1600),
            (VehicleCommand::ForceDisarm, 1020, 1600),
        ] {
            let (j, _) = failsafe_run(
                BenchStep::StopStream,
                vec![
                    ack(t + d(500), cmd, CommandResult::Accepted),
                    text(t + d(text_ms), "Radio Failsafe - Disarming"),
                    hb_crit(t + d(hb_ms), false),
                ],
            );
            assert_waiting(
                j.verdict(t + d(3600)),
                &["Ripeti il passo", "comando di disarmo"],
            );
        }
        // Tre volte di fila, con il testo prima dell'HEARTBEAT: la diagnosi del supervisore.
        let t0 = base();
        let mut obs = context(t0);
        for k in 0..3u64 {
            let t = t0 + d(1000 + 6000 * k);
            obs.push(hb(t - d(1400), false));
            obs.push(hb(t - d(400), true));
            obs.push(trigger(t, BenchStep::MuteAll));
            obs.push(ack(
                t + d(500),
                VehicleCommand::Disarm,
                CommandResult::Accepted,
            ));
            obs.push(text(t + d(1020), "Radio Failsafe - Disarming"));
            obs.push(hb_crit(t + d(1600), false));
        }
        let j = run(BenchStep::MuteAll, t0, obs);
        assert_failed(
            j.verdict(t0 + d(19_000)),
            &["3 tentativi di fila", "supervisore"],
        );
    }

    #[test]
    fn a_gesture_after_the_disarm_answer_does_not_relabel_it() {
        let t = base() + d(1000);
        let (j, _) = failsafe_run(
            BenchStep::StopStream,
            vec![
                ack(t + d(300), VehicleCommand::Disarm, CommandResult::Accepted),
                BenchObs::Gesture {
                    at: t + d(400),
                    action: Action::ArmDisarm,
                },
                hb_crit(t + d(600), false),
            ],
        );
        assert_waiting(
            j.verdict(t + d(3600)),
            &["Ripeti il passo", "senza un gesto del pilota"],
        );
    }

    #[test]
    fn mute_all_disarms_within_3_5_s() {
        let t = base() + d(1000);
        let (j, _) = failsafe_run(
            BenchStep::MuteAll,
            vec![
                text(t + d(1050), "Radio Failsafe - Disarming"),
                hb_crit(t + d(1600), false),
            ],
        );
        assert_eq!(j.verdict(t + d(2861)), StepVerdict::Passed);
        assert_eq!(
            measure(&j, "HEARTBEAT disarmato"),
            Some(Duration::from_millis(1600))
        );
        // HEARTBEAT disarmato a 3,5 s esatti: vale; 1 ms dopo no (gli HEARTBEAT di mezzo
        // persi).
        let late = |ms: u64| {
            failsafe_run(
                BenchStep::MuteAll,
                vec![
                    hb(t + d(1600), true),
                    text(t + d(2000), "Radio Failsafe - Disarming"),
                    hb_crit(t + d(ms), false),
                ],
            )
            .0
            .verdict(t + d(4761))
        };
        assert_eq!(late(3500), StepVerdict::Passed);
        assert_failed(late(3501), &["armata", "3,5 s"]);
    }

    // ---- Passo 9: spegni i motori ----

    /// Scheda disarmata a −1,5 s, armata da −0,5 s fino a `disarm_at`; prima fase: gesto
    /// partito a +1,1 s e lasciato a +1,5 s.
    fn kill_obs(t0: Instant, disarm_at: Instant) -> Vec<BenchObs> {
        let mut obs = beats_until(t0 - d(500), t0 + d(9500), disarm_at);
        obs.extend(context(t0));
        obs.push(kill(t0 + d(1100), KillGesture::Started));
        obs.push(kill(t0 + d(1500), RELEASED));
        obs
    }

    /// Seconda fase: gesto partito a +5,05 s, scattato a +6,05 s, esito dello spegnimento.
    fn kill_hold(t0: Instant, result: CommandResult) -> Vec<BenchObs> {
        vec![
            kill(t0 + d(5050), KillGesture::Started),
            kill(t0 + d(6050), KillGesture::Fired),
            ack(t0 + d(6100), VehicleCommand::ForceDisarm, result),
        ]
    }

    #[test]
    fn kill_early_release_then_hold() {
        let t0 = base();
        let mut obs = kill_obs(t0, t0 + d(6100));
        // Prima fase in corso: l'HEARTBEAT che copre i 2 s arriva a +3,5 s.
        let j = run(BenchStep::Kill, t0, obs.clone());
        assert_waiting(j.verdict(t0 + d(3400)), &["2 s"]);
        assert_waiting(j.verdict(t0 + d(3600)), &["tieni", "Back + Start", "1 s"]);
        obs.extend(kill_hold(t0, CommandResult::Accepted));
        let j = run(BenchStep::Kill, t0, obs);
        assert_waiting(j.verdict(t0 + d(6150)), &[]);
        assert_eq!(j.verdict(t0 + d(6600)), StepVerdict::Passed);
        assert_eq!(
            measure(&j, "Spegnimento accettato"),
            Some(Duration::from_millis(50))
        );
        assert_eq!(
            measure(&j, "Rilascio anticipato"),
            Some(Duration::from_millis(400))
        );
    }

    /// n-2 della ri-revisione 2 del task 25: uno spegnimento inviato prima dello scatto, con
    /// la risposta registrata al giro dopo lo scatto, non passa per la risposta allo scatto.
    /// Inviato allo scatto o dopo (l'ordine del supervisore è al giro che lo vede) sì.
    #[test]
    fn kill_fails_when_the_force_disarm_was_sent_before_the_fire() {
        let t0 = base();
        let with = |sent_at: u64| {
            let mut obs = kill_obs(t0, t0 + d(6100));
            obs.extend(kill_hold(t0, CommandResult::Accepted));
            obs.push(BenchObs::CommandSent {
                at: t0 + d(sent_at),
                cmd: VehicleCommand::ForceDisarm,
            });
            run(BenchStep::Kill, t0, obs).verdict(t0 + d(6600))
        };
        assert_failed(with(6000), &["partito 50 ms prima dello scatto"]);
        assert_failed(with(5100), &["partito 950 ms prima dello scatto"]);
        assert_eq!(with(6050), StepVerdict::Passed);
        assert_eq!(with(6060), StepVerdict::Passed);
    }

    #[test]
    fn kill_fails_when_fired_first() {
        let t0 = base();
        let mut obs = beats_until(t0 - d(500), t0 + d(3500), t0 + d(9000));
        obs.extend(context(t0));
        obs.push(kill(t0 + d(1100), KillGesture::Started));
        let j = run(BenchStep::Kill, t0, obs.clone());
        assert_waiting(j.verdict(t0 + d(1500)), &["prima di 1 s"]);
        obs.push(kill(t0 + d(2100), KillGesture::Fired));
        let j = run(BenchStep::Kill, t0, obs);
        assert_failed(j.verdict(t0 + d(2100)), &["prima fase"]);
    }

    #[test]
    fn kill_cancelled_by_a_loss_is_not_an_early_release() {
        let t0 = base();
        let mut obs = kill_obs(t0, t0 + d(9000));
        obs.retain(|o| !matches!(o, BenchObs::Kill { gesture, .. } if *gesture == RELEASED));
        obs.push(kill(
            t0 + d(1500),
            KillGesture::Cancelled(KillCancel::PadLost),
        ));
        let j = run(BenchStep::Kill, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(2000)),
            &["Ripeti il passo", "dalla perdita del joypad"],
        );
    }

    #[test]
    fn kill_fails_on_early_force_disarm() {
        let t0 = base();
        let mut obs = kill_obs(t0, t0 + d(9000));
        obs.push(ack(
            t0 + d(2000),
            VehicleCommand::ForceDisarm,
            CommandResult::Accepted,
        ));
        let j = run(BenchStep::Kill, t0, obs);
        assert_failed(j.verdict(t0 + d(2100)), &["lasciato dopo 400 ms"]);
    }

    #[test]
    fn kill_fails_on_second_gesture_inside_the_first_phase() {
        let t0 = base();
        let mut obs = kill_obs(t0, t0 + d(9000));
        obs.push(kill(t0 + d(2550), KillGesture::Started));
        let j = run(BenchStep::Kill, t0, obs);
        assert_failed(j.verdict(t0 + d(2600)), &["di nuovo"]);
    }

    #[test]
    fn kill_needs_disarm_within_1_5_s() {
        let t0 = base();
        // Gesto scattato a +6,05 s; disarmo all'HEARTBEAT di +7,5 s (1,45 s): vale.
        let mut obs = kill_obs(t0, t0 + d(7000));
        obs.extend(kill_hold(t0, CommandResult::Accepted));
        let j = run(BenchStep::Kill, t0, obs);
        assert_eq!(j.verdict(t0 + d(7600)), StepVerdict::Passed);
        // HEARTBEAT ancora armato a +7,5 s: fallisce a +7,551 s.
        let mut obs = kill_obs(t0, t0 + d(8000));
        obs.extend(kill_hold(t0, CommandResult::Accepted));
        let j = run(BenchStep::Kill, t0, obs);
        assert_waiting(j.verdict(t0 + d(7550)), &[]);
        assert_failed(j.verdict(t0 + d(7551)), &["HEARTBEAT", "1,5 s"]);
        // Spegnimento rifiutato.
        let mut obs = kill_obs(t0, t0 + d(9000));
        obs.extend(kill_hold(t0, REJECTED));
        let j = run(BenchStep::Kill, t0, obs);
        assert_failed(j.verdict(t0 + d(6200)), &["rifiutato"]);
    }

    #[test]
    fn kill_near_disarm_delay_is_repeated() {
        // Armamento visto a −0,5 s; con DISARM_DELAY 7 s la scheda poteva disarmarsi da sola
        // da +5,5 s: lo spegnimento accettato a +6,1 s su una scheda forse già disarmata non
        // prova niente.
        let t0 = base();
        let mut obs = kill_obs(t0, t0 + d(6100));
        obs.extend(kill_hold(t0, CommandResult::Accepted));
        let s = BenchSetup {
            disarm_delay: Some(Duration::from_secs(7)),
            ..setup()
        };
        let j = run_with(BenchStep::Kill, t0, s, &obs);
        assert_waiting(
            j.verdict(t0 + d(6600)),
            &["Ripeti il passo", "DISARM_DELAY 7 s"],
        );
        assert_eq!(j.retries(t0 + d(6600)).len(), 1);
    }

    #[test]
    fn kill_first_phase_auto_disarm_is_never_a_defect() {
        // Tre volte il disarmo automatico nella prima fase (DISARM_DELAY 2 s): sempre
        // «Ripeti», mai il fallimento della regola dei tre.
        let t0 = base();
        let mut obs = context(t0);
        for k in 0..3u64 {
            let c = t0 + d(5000 * k);
            obs.push(hb(c, false));
            obs.push(hb(c + d(500), true));
            obs.push(hb(c + d(1500), true));
            obs.push(hb(c + d(2500), false));
            obs.push(kill(c + d(1100), KillGesture::Started));
            obs.push(kill(c + d(1500), RELEASED));
        }
        let s = BenchSetup {
            disarm_delay: Some(Duration::from_secs(2)),
            ..setup()
        };
        let j = run_with(BenchStep::Kill, t0, s, &obs);
        assert_waiting(
            j.verdict(t0 + d(14_000)),
            &["Ripeti il passo", "disarmarsi da sola"],
        );
        assert_eq!(j.retries(t0 + d(14_000)).len(), 3);
    }

    #[test]
    fn kill_needs_the_answer_before_the_disarmed_heartbeat_and_no_failsafe() {
        let t0 = base();
        // Risposta allo spegnimento dopo l'HEARTBEAT disarmato.
        let mut obs = kill_obs(t0, t0 + d(6100));
        obs.extend([
            kill(t0 + d(5050), KillGesture::Started),
            kill(t0 + d(6050), KillGesture::Fired),
            ack(
                t0 + d(6600),
                VehicleCommand::ForceDisarm,
                CommandResult::Accepted,
            ),
        ]);
        let j = run(BenchStep::Kill, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(7000)),
            &["Ripeti il passo", "già disarmata"],
        );
        // Un HEARTBEAT CRITICAL prima del disarmo.
        let mut obs = kill_obs(t0, t0 + d(6100));
        obs.extend(kill_hold(t0, CommandResult::Accepted));
        obs.push(hb_crit(t0 + d(5800), true));
        let j = run(BenchStep::Kill, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(6600)),
            &["Ripeti il passo", "system_status CRITICAL"],
        );
    }

    #[test]
    fn kill_first_phase_disarm_by_the_pilot_gesture_is_not_a_defect() {
        // Tre prime fasi in cui il pilota disarma con «Arma / disarma»: sempre «Ripeti».
        let t0 = base();
        let cycle = |gesture: bool| {
            let mut obs = context(t0);
            for k in 0..3u64 {
                let c = t0 + d(5000 * k);
                obs.push(hb(c, false));
                obs.push(hb(c + d(500), true));
                obs.push(hb(c + d(1500), true));
                obs.push(hb(c + d(2500), false));
                obs.push(kill(c + d(1100), KillGesture::Started));
                obs.push(kill(c + d(1500), RELEASED));
                if gesture {
                    obs.push(BenchObs::Gesture {
                        at: c + d(1900),
                        action: Action::ArmDisarm,
                    });
                }
                obs.push(ack(
                    c + d(2000),
                    VehicleCommand::Disarm,
                    CommandResult::Accepted,
                ));
            }
            run(BenchStep::Kill, t0, obs).verdict(t0 + d(14_000))
        };
        assert_waiting(cycle(true), &["Ripeti il passo", "gesto «Arma / disarma»"]);
        // Senza gesto è un difetto: alla terza, il fallimento con la diagnosi.
        assert_failed(cycle(false), &["3 tentativi di fila", "prima fase"]);
    }

    #[test]
    fn kill_first_phase_without_heartbeats_is_not_verified() {
        let t0 = base();
        let mut obs: Vec<BenchObs> = kill_obs(t0, t0 + d(9000))
            .into_iter()
            .filter(|o| !matches!(o, BenchObs::Vehicle { at, .. } if *at > t0 + d(1000)))
            .collect();
        obs.push(hb(t0 + d(1050), true));
        let j = run(BenchStep::Kill, t0, obs);
        assert_waiting(j.verdict(t0 + d(2550)), &[]);
        assert_failed(j.verdict(t0 + d(2551)), &["non verificata", "HEARTBEAT"]);
    }

    #[test]
    fn kill_texts_name_the_real_binding() {
        let s = BenchSetup {
            kill_gesture: "Y + X".into(),
            arm_gesture: "LT + RT".into(),
            ..setup()
        };
        let i = BenchStep::Kill.instructions(&s);
        assert!(i.contains("Y + X") && !i.contains("Back + Start"), "{i}");
        assert!(BenchStep::PadOff.instructions(&s).contains("LT + RT"));
        let t0 = base();
        let mut obs = beats_until(t0 - d(500), t0 + d(1000), t0 + d(9000));
        obs.extend(context(t0));
        let j = run_with(BenchStep::Kill, t0, s, &obs);
        assert_waiting(j.verdict(t0 + d(1000)), &["Y + X"]);
    }

    #[test]
    fn arm_accepted_after_a_long_yaw_right_names_arming_rudder() {
        let t0 = base();
        let mut obs = arm_obs(
            t0,
            [0.0, 0.0, 0.0, 1.0],
            vec![ack(
                t0 + d(3000),
                VehicleCommand::Arm,
                CommandResult::Accepted,
            )],
        );
        obs.retain(|o| !matches!(o, BenchObs::Shaped { at, .. } if *at == t0 + d(500)));
        obs.push(shaped(t0 + d(200), 0.0, 0.0, 0.0, 1.0));
        let j = run(BenchStep::ArmOffCentre, t0, obs);
        assert_failed(j.verdict(t0 + d(3100)), &["ARMING_RUDDER", "2800 ms"]);
    }

    #[test]
    fn kill_first_phase_disarm_after_the_low_corner_names_arming_rudder() {
        let t0 = base();
        let mut obs = kill_obs(t0, t0 + d(2000));
        obs.push(shaped(t0 + d(300), 0.0, 0.0, -1.0, -1.0));
        obs.push(shaped(t0 + d(1000), 0.0, 0.0, 0.0, 0.0));
        let j = run(BenchStep::Kill, t0, obs);
        assert_waiting(
            j.verdict(t0 + d(2600)),
            &[
                "Ripeti il passo",
                "lontano da DISARM_DELAY",
                "ARMING_RUDDER",
            ],
        );
    }

    // ---- Esito e descrizione dei passi ----

    #[test]
    fn sitl_pass_is_refused() {
        assert_eq!(
            can_record_pass(true),
            Err("La prova fatta con SITL non vale per la scheda vera")
        );
        assert_eq!(can_record_pass(false), Ok(()));
    }

    #[test]
    fn steps_have_order_titles_instructions_and_needs() {
        use BenchStep::*;
        let s = setup();
        assert_eq!(
            STEPS,
            [
                Echo,
                ArmOffCentre,
                PadOff,
                PadOutOfRange,
                StopStream,
                StallReader,
                MuteAll,
                Background,
                Kill
            ]
        );
        let mut titles: Vec<&str> = STEPS.iter().map(|s| s.title()).collect();
        assert!(titles.iter().all(|t| !t.is_empty()));
        titles.sort_unstable();
        titles.dedup();
        assert_eq!(titles.len(), 9);
        assert_eq!(PadOutOfRange.title(), "Rilevamento fuori portata");
        assert!(STEPS.iter().all(|st| st.instructions(&s).len() > 40));
        assert!(MuteAll
            .instructions(&s)
            .contains("come G-Controller chiuso o Wi-Fi staccato"));
        for st in [Echo, PadOutOfRange, Background] {
            assert_eq!(st.needs(), Needs::Disarmed, "{st:?}");
        }
        assert_eq!(ArmOffCentre.needs(), Needs::DisarmedAltHold);
        for st in [PadOff, StopStream, StallReader, MuteAll, Kill] {
            assert_eq!(st.needs(), Needs::ArmedAltHold, "{st:?}");
        }
        for st in STEPS {
            assert_eq!(
                st.triggered(),
                matches!(st, StopStream | StallReader | MuteAll),
                "{st:?}"
            );
        }
        // I numeri delle istruzioni vengono dalle costanti e da DISARM_DELAY letto.
        let has = |st: BenchStep, what: &str| {
            let i = st.instructions(&s);
            assert!(i.contains(what), "{st:?}: «{i}» non contiene «{what}»");
        };
        has(Echo, "0,8");
        has(Echo, "0,1");
        has(Echo, "60 %");
        has(Echo, "0,5 s");
        has(Echo, "entro 2 s");
        has(Echo, "dopo 3 s");
        has(Echo, "regola di conteggio");
        has(ArmOffCentre, "2 s");
        has(ArmOffCentre, "imbardata a sinistra");
        has(PadOff, "± 2 µs");
        has(PadOff, "entro 1 s");
        has(PadOff, "entro 3 s");
        has(PadOff, "DISARM_DELAY 20 s letto dalla scheda");
        has(PadOff, "dimezzato");
        // Il dimezzamento con il numero solo nei passi 3, 6 e 9; mai il consiglio di
        // spegnere il disarmo automatico; nessun'altra stazione nei passi armati.
        for st in STEPS {
            let i = st.instructions(&s);
            let halved = matches!(st, PadOff | StallReader | Kill);
            assert_eq!(
                i.contains("DISARM_DELAY 20 s letto, che il giudice conta come 10 s"),
                halved,
                "{st:?}"
            );
            assert!(!i.contains("DISARM_DELAY 0"), "{st:?}");
            assert!(!i.contains("DISARM_DELAY a 0"), "{st:?}");
            if st.needs() == Needs::ArmedAltHold {
                has(st, "nessun'altra stazione di terra");
            }
        }
        has(Kill, "due armamenti");
        // I-A, N-1, N-2: il limite di tempo dall'armamento come numero, dal DISARM_DELAY
        // letto, mai ottimista; dove non c'è tempo lo dicono in modo onesto.
        has(
            PadOff,
            "dopo 1,5 s: perdi il joypad al più tardi 7,5 s dall'armamento",
        );
        has(PadOff, "il limite è per il tuo gesto");
        has(PadOff, "staccare il cavo");
        has(PadOff, "puntatore già sull'interruttore");
        has(PadOff, "con le batterie o il Bluetooth del PC è difficile");
        has(
            StallReader,
            "dopo 1,5 s: premi «Blocca la lettura» al più tardi 7,5 s dall'armamento",
        );
        has(
            Kill,
            "fai scattare il gesto al più tardi 7,5 s dall'armamento",
        );
        let with = |st: BenchStep, delay: Option<u64>| {
            st.instructions(&BenchSetup {
                disarm_delay: delay.map(Duration::from_secs),
                ..setup()
            })
        };
        let number = "al più tardi";
        let favourable = "può servire più di un tentativo";
        let impossible = "non si può fare in un armamento";
        for (delay, step36, step9) in [
            (20, Some("7,5 s"), Some("7,5 s")),
            (11, Some("2,5 s"), Some("2,5 s")),
            (10, Some("2,5 s"), Some("2,5 s")),
            (9, None, Some("1,5 s")),
            (8, None, Some("1,5 s")),
        ] {
            for st in [PadOff, StallReader] {
                let i = with(st, Some(delay));
                match step36 {
                    Some(n) => assert!(i.contains(&format!("{number} {n} dall'")), "{delay} {i}"),
                    None => assert!(i.contains(favourable), "{delay} {i}"),
                }
            }
            let i = with(Kill, Some(delay));
            if let Some(n) = step9 {
                assert!(i.contains(&format!("{number} {n} dall'")), "{delay} {i}");
            }
        }
        for delay in [5, 2, 1] {
            for st in [PadOff, StallReader, Kill] {
                let i = with(st, Some(delay));
                assert!(i.contains(impossible), "{delay} {st:?} {i}");
                assert!(!i.contains(number), "{delay} {st:?} {i}");
            }
        }
        for delay in [
            None,
            Some(0),
            Some(1),
            Some(2),
            Some(5),
            Some(8),
            Some(9),
            Some(10),
            Some(11),
            Some(20),
        ] {
            for st in STEPS {
                let i = with(st, delay);
                assert!(!i.contains("al più tardi 0 s"), "{delay:?} {st:?}");
                assert!(!i.contains("darà sempre"), "{delay:?} {st:?}");
                assert!(!i.contains("DISARM_DELAY a 0"), "{delay:?} {st:?}");
            }
        }
        for st in [PadOff, StallReader, Kill] {
            let i = with(st, None);
            assert!(i.contains("DISARM_DELAY non ancora letto"), "{st:?}");
            assert!(!i.contains(number) && !i.contains(impossible), "{st:?}");
        }
        let secs_ = |ms: u64| Some(Duration::from_millis(ms));
        // Il ritardo dimezzato, come lo conta il giudice dove la scheda può dimezzarlo.
        let w = |d: u64| event_window(Duration::from_secs(d) / 2);
        assert_eq!(w(20), (secs_(7500), secs_(8500)));
        assert_eq!(w(11), (secs_(2500), secs_(3500)));
        assert_eq!(w(10), (secs_(2500), secs_(3500)));
        assert_eq!(w(9), (secs_(1500), secs_(2500)));
        assert_eq!(w(8), (secs_(1500), secs_(2500)));
        assert_eq!(w(5), (None, secs_(500)));
        assert_eq!(w(2), (None, None));
        assert_eq!(w(1), (None, None));
        assert_eq!(
            event_window(Duration::from_millis(10_190) / 2),
            (secs_(2500), secs_(3500))
        );
        // Contato intero: con 10 s il gesto ha 7,5 s; ai passi 3 e 6 «non si può fare» fino
        // a 3 s e «fase favorevole» con 4 s; al passo 9 «non si può fare» fino a 2 s, «fase
        // favorevole» con 3 s e il limite 1,5 s con 4 s.
        let whole = |d: u64| event_window(Duration::from_secs(d));
        assert_eq!(whole(10), (secs_(7500), secs_(8500)));
        assert_eq!(whole(5), (secs_(2500), secs_(3500)));
        assert_eq!(whole(4), (secs_(1500), secs_(2500)));
        assert_eq!(whole(3), (secs_(500), secs_(1500)));
        assert_eq!(whole(2), (None, secs_(500)));
        // m-3: con DISARM_DELAY 0 il testo dice il vero e non contraddice sé stesso.
        for st in STEPS {
            let i = with(st, Some(0));
            if st.needs() == Needs::ArmedAltHold {
                assert!(i.contains("la scheda non si disarma da sola (DISARM_DELAY 0 letto)"));
            }
            assert!(
                !i.contains("scheda disarma da sola (DISARM_DELAY 0"),
                "{st:?}"
            );
            assert!(!i.contains("al più tardi"), "{st:?}");
        }
        has(PadOff, "LB + RB tenuti 1,5 s");
        has(PadOff, "rollio in fondo");
        has(StallReader, "rollio in fondo");
        has(PadOutOfRange, "190 ms");
        has(PadOutOfRange, "levette ferme");
        has(PadOutOfRange, "non è adatto al volo");
        has(PadOutOfRange, "togli le batterie");
        has(PadOutOfRange, "pulsante di spegnimento non vale");
        assert!(!PadOutOfRange.instructions(&s).contains("zona morta"));
        has(StopStream, "3,5 s");
        has(StopStream, "al massimo 3 s");
        has(MuteAll, "3,5 s");
        has(StallReader, "fra 100 e 200 ms");
        has(Background, "non ridurlo a icona");
        has(Kill, "entro 1,5 s");
        has(Kill, "prima di 1 s");
        has(Kill, "per 2 s");
        for st in STEPS {
            assert!(!st.instructions(&s).contains("di fabbrica)."), "{st:?}");
        }
        let unread = BenchSetup {
            disarm_delay: None,
            ..setup()
        };
        assert!(PadOff
            .instructions(&unread)
            .contains("DISARM_DELAY non ancora letto"));
    }

    #[test]
    fn deadlines_respect_the_heartbeat_period() {
        assert!(ARMED_FRESH >= Duration::from_millis(1500));
        assert_eq!(LOSS_HOLD_MIN, ARMED_FRESH);
        assert_eq!(RC_FS_LATEST.as_secs_f32(), RC_FS_TIMEOUT_MAX_S);
        assert_eq!(FAILSAFE_WITHIN, Duration::from_millis(3500));
        assert_eq!(STALL_MIN, SNAPSHOT_MAX_AGE);
        assert_eq!(ARM_TEXT_BEFORE, Duration::from_millis(1200));
        assert_eq!(OUT_OF_RANGE_DETECT, Duration::from_millis(190));
        assert!(RUDDER_SAFE_HOLD + Duration::from_secs(1) <= RUDDER_ARM_HOLD);
        for d in [
            ARM_REFUSAL_WINDOW,
            LOSS_DISARM_WITHIN,
            KILL_EARLY_WINDOW,
            KILL_DISARM_WITHIN,
        ] {
            assert!(d >= ARMED_FRESH, "{d:?}");
        }
        assert_eq!(ALT_HOLD, FlightMode::AltHold.number());
    }

    #[test]
    fn mav_results_are_in_italian() {
        let r = result_words(CommandResult::Rejected(MavResult::MAV_RESULT_DENIED));
        assert_eq!(r, "rifiutato dalla scheda (negato)");
        assert!(!result_words(REJECTED).contains("MAV_RESULT"));
    }

    /// Tutta la prova, passo dopo passo, su una cronologia sola come la darebbe il pilota.
    #[test]
    fn full_bench_sequence_passes() {
        for (step, v, retries) in full_run(&setup()) {
            assert_eq!(v, StepVerdict::Passed, "{step:?}");
            assert_eq!(retries, 0, "{step:?}");
        }
        assert_eq!(can_record_pass(false), Ok(()));
    }

    /// m-6: con `DISARM_DELAY` 0 la stessa prova passa tutta.
    #[test]
    fn full_bench_sequence_passes_with_disarm_delay_off() {
        let off = BenchSetup {
            disarm_delay: Some(Duration::ZERO),
            ..setup()
        };
        for (step, v, retries) in full_run(&off) {
            assert_eq!(v, StepVerdict::Passed, "{step:?}");
            assert_eq!(retries, 0, "{step:?}");
        }
    }

    /// I-4: con il `DISARM_DELAY` 10 s della scheda e l'HEARTBEAT a 1 Hz ogni passo armato
    /// si può superare seguendo le istruzioni. Il passo 9 in un armamento solo si ripete,
    /// in due armamenti passa.
    #[test]
    fn armed_steps_are_passable_with_disarm_delay_10_s() {
        let ten = BenchSetup {
            disarm_delay: Some(Duration::from_secs(10)),
            ..setup()
        };
        for (step, v, _) in full_run(&ten) {
            if step == BenchStep::Kill {
                assert_waiting(v, &["Ripeti il passo", "conta come 5 s", "nuovo armamento"]);
            } else {
                assert_eq!(v, StepVerdict::Passed, "{step:?}");
            }
        }
        // Fase peggiore dell'HEARTBEAT: l'ultimo disarmato 1 s prima dell'armamento (t0),
        // poi uno al secondo. La scheda poteva disarmarsi da sola da t0 + 3,5 s.
        let t0 = base();
        let opened = t0 - d(2000);
        let beats_worst = |disarm_from: u64| {
            let mut v = vec![hb(t0 - d(1000), false)];
            for k in 0..=6u64 {
                v.push(hb(t0 + d(1000 * k), 1000 * k < disarm_from));
            }
            v
        };
        let held_roll = || {
            vec![
                shaped(t0 + d(150), 0.0, -1.0, 0.0, 0.0),
                sent(t0 + d(150), ManualControl::new(0, -1000, 500, 0)),
                echo(t0 + d(800), ROLL_LEFT_CH),
                echo(t0 + d(1600), ROLL_LEFT_CH),
            ]
        };
        // Passo 3: rollio da t0 + 0,15 s, joypad perso a t0 + 1,7 s, disarmo a t0 + 2 s,
        // HEARTBEAT disarmato a t0 + 3 s.
        let l = t0 + d(1700);
        let mut obs = beats_worst(3000);
        obs.extend(context(t0));
        obs.extend(held_roll());
        obs.push(silent_at(l));
        obs.extend(good_loss_extra(l));
        let j = run_with(BenchStep::PadOff, opened, ten.clone(), &obs);
        assert_eq!(j.verdict(t0 + d(3100)), StepVerdict::Passed);
        // Passo 6: «Blocca la lettura» a t0 + 1,7 s, stesso disarmo.
        let mut obs = beats_worst(3000);
        obs.extend(context(t0));
        obs.extend(held_roll());
        obs.extend([
            trigger(l, BenchStep::StallReader),
            health(l + d(120), PadHealth::Stale, Some(l)),
            sent(l + d(120), ManualControl::NEUTRAL),
            ack(l + d(200), VehicleCommand::Disarm, CommandResult::Accepted),
            echo(l + d(300), NEUTRAL_CH),
        ]);
        let j = run_with(BenchStep::StallReader, opened, ten.clone(), &obs);
        assert_eq!(j.verdict(t0 + d(3100)), StepVerdict::Passed);
        // Passi 5 e 7: il disarmo automatico non c'entra (testo del failsafe prima del
        // disarmo); comando a t0 + 1,7 s, testo a + 1 s, HEARTBEAT disarmato CRITICAL.
        for step in [BenchStep::StopStream, BenchStep::MuteAll] {
            let mut obs = beats_worst(3000);
            obs.retain(|o| !matches!(o, BenchObs::Vehicle { at, .. } if *at >= t0 + d(3000)));
            obs.extend([
                trigger(l, step),
                text(l + d(1020), "Radio Failsafe - Disarming"),
                hb_crit(t0 + d(3000), false),
                hb_crit(t0 + d(4000), false),
                hb_crit(t0 + d(5000), false),
            ]);
            obs.extend(context(t0));
            let j = run_with(step, opened, ten.clone(), &obs);
            assert_eq!(j.verdict(t0 + d(4300)), StepVerdict::Passed, "{step:?}");
        }
        // Passo 9 in due armamenti: prima fase nel primo, il pilota disarma e riarma
        // (ultimo HEARTBEAT disarmato 1 s prima del nuovo armamento), seconda fase subito.
        let mut obs = vec![hb(t0 - d(1000), false)];
        for k in 0..=3u64 {
            obs.push(hb(t0 + d(1000 * k), true));
        }
        obs.push(hb(t0 + d(4000), false));
        obs.push(hb(t0 + d(5000), true));
        obs.push(hb(t0 + d(6000), true));
        obs.push(hb(t0 + d(7000), false));
        obs.push(hb(t0 + d(8000), false));
        obs.extend(context(t0));
        obs.extend([
            kill(t0 + d(200), KillGesture::Started),
            kill(t0 + d(600), RELEASED),
            BenchObs::Gesture {
                at: t0 + d(3200),
                action: Action::ArmDisarm,
            },
            ack(
                t0 + d(3300),
                VehicleCommand::Disarm,
                CommandResult::Accepted,
            ),
            BenchObs::Gesture {
                at: t0 + d(4900),
                action: Action::ArmDisarm,
            },
            ack(t0 + d(4950), VehicleCommand::Arm, CommandResult::Accepted),
            kill(t0 + d(5200), KillGesture::Started),
            kill(t0 + d(6200), KillGesture::Fired),
            ack(
                t0 + d(6250),
                VehicleCommand::ForceDisarm,
                CommandResult::Accepted,
            ),
        ]);
        let j = run_with(BenchStep::Kill, opened, ten, &obs);
        assert_eq!(j.verdict(t0 + d(7100)), StepVerdict::Passed);
        assert!(j.retries(t0 + d(7100)).is_empty());
    }

    #[test]
    fn no_step_passes_without_arming_rudder_at_zero() {
        for v in [None, Some(2), Some(1)] {
            let s = BenchSetup {
                arming_rudder: v,
                ..setup()
            };
            for (step, verdict, _) in full_run(&s) {
                assert_ne!(verdict, StepVerdict::Passed, "{step:?} con {v:?}");
            }
        }
    }

    /// Verdetto e tentativi scartati di ciascun passo sulla cronologia di tutta la prova.
    /// Le osservazioni di una prova intera superata, in ordine di tempo, con la base `t`:
    /// la usano anche le prove di `BenchRun`.
    pub(crate) fn full_obs() -> Vec<BenchObs> {
        let t = base();
        let s = |x: f64| {
            if x >= 0.0 {
                t + Duration::from_secs_f64(x)
            } else {
                t - Duration::from_secs_f64(-x)
            }
        };
        let armed = |x: f64| {
            [
                (15.0, 17.1),
                (25.0, 27.0),
                (29.0, 31.2),
                (35.0, 37.05),
                (44.0, 50.1),
            ]
            .iter()
            .any(|&(a, b)| x >= a && x < b)
        };
        let critical = |x: f64| (27.0..29.0).contains(&x) || (37.05..39.0).contains(&x);
        let mut obs = Vec::new();
        for k in -1..=52 {
            let x = k as f64 + 0.5;
            obs.push(BenchObs::Vehicle {
                at: s(x),
                armed: armed(x),
                mode: ALT_HOLD,
                critical: critical(x),
            });
        }
        obs.extend(context(s(0.0)));
        // L'ultima lettura grezza prima della prova: levette ferme da lì.
        obs.push(raw(s(-5.0)));
        obs.push(sent(s(-1.0), ManualControl::NEUTRAL));
        // 1: le otto direzioni da +1 s.
        for (i, (st, ch)) in eight().iter().enumerate() {
            obs.extend(sweep_one(s(1.0 + i as f64), *st, *ch, 600));
        }
        // 2: rifiuto dell'armamento con il beccheggio avanti.
        obs.push(shaped(s(10.5), 1.0, 0.0, 0.0, 0.0));
        obs.push(text(s(11.0), "Arm: Pitch (RC2) is not neutral"));
        obs.push(ack(s(11.02), VehicleCommand::Arm, REJECTED));
        obs.push(shaped(s(11.5), 0.0, 0.0, 0.0, 0.0));
        // 3: rollio a sinistra tenuto da +15,3 s, joypad perso.
        obs.push(shaped(s(15.3), 0.0, -1.0, 0.0, 0.0));
        obs.push(sent(s(15.3), ManualControl::new(0, -1000, 500, 0)));
        obs.push(echo(s(16.5), ROLL_LEFT_CH));
        obs.push(health(s(17.0), PadHealth::Silent, Some(s(16.85))));
        obs.extend(good_loss_extra(s(17.0)));
        obs.push(health(s(19.0), PadHealth::Alive, Some(s(19.0))));
        obs.push(shaped(s(19.0), 0.0, 0.0, 0.0, 0.0));
        // 4: fuori portata, scheda disarmata.
        obs.push(health(s(22.0), PadHealth::Silent, Some(s(21.84))));
        obs.push(health(s(24.0), PadHealth::Alive, Some(s(24.0))));
        // 5: «Ferma l'invio» a +26 s.
        obs.push(trigger(s(26.0), BenchStep::StopStream));
        obs.push(text(s(27.0), "Radio Failsafe - Disarming"));
        // 6: rollio a sinistra tenuto da +29,6 s, «Blocca la lettura» a +31 s.
        obs.push(shaped(s(29.6), 0.0, -1.0, 0.0, 0.0));
        obs.push(sent(s(29.6), ManualControl::new(0, -1000, 500, 0)));
        obs.push(echo(s(30.2), ROLL_LEFT_CH));
        obs.push(trigger(s(31.0), BenchStep::StallReader));
        obs.push(health(s(31.12), PadHealth::Stale, Some(s(31.0))));
        obs.push(sent(s(31.12), ManualControl::NEUTRAL));
        obs.push(echo(s(31.3), NEUTRAL_CH));
        obs.push(ack(
            s(31.2),
            VehicleCommand::Disarm,
            CommandResult::Accepted,
        ));
        obs.push(health(s(34.0), PadHealth::Alive, Some(s(34.0))));
        obs.push(shaped(s(34.0), 0.0, 0.0, 0.0, 0.0));
        // 7: «Silenzia tutto» a +36 s.
        obs.push(trigger(s(36.0), BenchStep::MuteAll));
        obs.push(text(s(37.05), "Radio Failsafe - Disarming"));
        // 8: fuoco perso con le levette al centro, poi rollio a destra.
        obs.extend(frames(s(39.0), s(40.4), true));
        obs.extend(frames(s(40.5), s(42.0), false));
        obs.extend(sweep_one(
            s(41.0),
            [0.0, 1.0, 0.0, 0.0],
            [1900, 1500, 1500, 1500],
            600,
        ));
        obs.extend(frames(s(42.1), s(43.0), true));
        // 9: spegni i motori.
        obs.push(kill(s(46.1), KillGesture::Started));
        obs.push(kill(s(46.5), RELEASED));
        obs.push(kill(s(49.05), KillGesture::Started));
        obs.push(kill(s(50.05), KillGesture::Fired));
        obs.push(ack(
            s(50.1),
            VehicleCommand::ForceDisarm,
            CommandResult::Accepted,
        ));
        obs.sort_by_key(BenchObs::at);
        obs
    }

    fn full_run(setup_used: &BenchSetup) -> Vec<(BenchStep, StepVerdict, usize)> {
        let t = base();
        let s = |x: f64| t + Duration::from_secs_f64(x);
        let obs = full_obs();
        let plan = [
            (0.0, 9.5),
            (10.0, 14.0),
            (16.0, 18.0),
            (21.0, 23.0),
            (25.5, 29.0),
            (30.5, 32.0),
            (35.5, 39.0),
            (40.0, 42.5),
            (45.0, 51.0),
        ];
        let mut out = Vec::new();
        for (step, (open, check)) in STEPS.into_iter().zip(plan) {
            let mut j = StepJudge::new(step, s(open), setup_used.clone());
            for o in obs.iter().filter(|o| o.at() <= s(check)) {
                j.feed(o);
            }
            out.push((step, j.verdict(s(check)), j.retries(s(check)).len()));
        }
        out
    }

    // ---- Task 25: residui del task 8 e del task 18 ----

    /// N-6: «Arma / disarma» dopo il primo invio di un disarmo con la prima risposta persa
    /// non è causa del pilota; prima del primo invio sì.
    #[test]
    fn judge_counts_the_gesture_only_before_the_first_send() {
        let t = base() + d(1000);
        for step in [BenchStep::StopStream, BenchStep::MuteAll] {
            let with = |gesture_at: u64| {
                failsafe_run(
                    step,
                    vec![
                        text(t + d(1020), "Radio Failsafe - Disarming"),
                        BenchObs::CommandSent {
                            at: t + d(800),
                            cmd: VehicleCommand::Disarm,
                        },
                        BenchObs::Gesture {
                            at: t + d(gesture_at),
                            action: Action::ArmDisarm,
                        },
                        // La prima risposta persa: il secondo invio, poi la risposta.
                        BenchObs::CommandSent {
                            at: t + d(1200),
                            cmd: VehicleCommand::Disarm,
                        },
                        hb_crit(t + d(1250), false),
                        ack(t + d(1300), VehicleCommand::Disarm, CommandResult::Accepted),
                    ],
                )
                .0
                .verdict(t + d(3600))
            };
            assert_waiting(
                with(1000),
                &["Ripeti il passo", "senza un gesto del pilota"],
            );
            assert_waiting(
                with(700),
                &["Ripeti il passo", "gesto di disarmo del pilota"],
            );
        }
    }

    /// I3-1 della ri-revisione 3 del task 25: il disarmo che il supervisore manda per il gesto
    /// del pilota parte nello stesso giro, con l'istante del gesto. Il gesto allo stesso
    /// istante del primo invio è causa del pilota (passi 5 e 7, prima fase del passo 9); un
    /// gesto dopo il primo invio no.
    #[test]
    fn judge_counts_the_gesture_at_the_instant_of_the_first_send() {
        let t = base() + d(1000);
        for step in [BenchStep::StopStream, BenchStep::MuteAll] {
            let with = |sent_at: u64| {
                failsafe_run(
                    step,
                    vec![
                        text(t + d(1020), "Radio Failsafe - Disarming"),
                        BenchObs::Gesture {
                            at: t + d(800),
                            action: Action::ArmDisarm,
                        },
                        BenchObs::CommandSent {
                            at: t + d(sent_at),
                            cmd: VehicleCommand::Disarm,
                        },
                        hb_crit(t + d(1250), false),
                        ack(t + d(1300), VehicleCommand::Disarm, CommandResult::Accepted),
                    ],
                )
                .0
                .verdict(t + d(3600))
            };
            assert_waiting(
                with(800),
                &["Ripeti il passo", "gesto di disarmo del pilota"],
            );
            assert_waiting(with(790), &["Ripeti il passo", "senza un gesto del pilota"]);
        }
        // Passo 9, prima fase: il gesto «Arma / disarma» a +1,8 s, la scheda disarmata
        // all'HEARTBEAT di +2 s.
        let t0 = base();
        let phase_one = |sent_at: u64| {
            let mut obs = kill_obs(t0, t0 + d(2000));
            obs.push(BenchObs::Gesture {
                at: t0 + d(1800),
                action: Action::ArmDisarm,
            });
            obs.push(BenchObs::CommandSent {
                at: t0 + d(sent_at),
                cmd: VehicleCommand::Disarm,
            });
            obs.push(ack(
                t0 + d(1850),
                VehicleCommand::Disarm,
                CommandResult::Accepted,
            ));
            run(BenchStep::Kill, t0, obs).verdict(t0 + d(2600))
        };
        assert_waiting(
            phase_one(1800),
            &["Ripeti il passo", "il pilota ha disarmato"],
        );
        assert_waiting(
            phase_one(1790),
            &["Ripeti il passo", "senza un gesto del pilota"],
        );
    }

    /// N-7: i giri saltati dal thread del pilota fra il comando e l'HEARTBEAT disarmato
    /// allargano la finestra della risposta al disarmo.
    #[test]
    fn judge_widens_the_disarm_window_by_the_missed_ticks() {
        let t = base() + d(1000);
        for step in [BenchStep::StopStream, BenchStep::MuteAll] {
            let with = |no_ack_at: u64, late: bool| {
                let mut obs = vec![
                    text(t + d(1020), "Radio Failsafe - Disarming"),
                    hb_crit(t + d(1200), false),
                    ack(
                        t + d(no_ack_at),
                        VehicleCommand::Disarm,
                        CommandResult::NoAck,
                    ),
                ];
                if late {
                    obs.push(BenchObs::LateTick {
                        at: t + d(1100),
                        missed: 3,
                    });
                }
                failsafe_run(step, obs).0
            };
            // HEARTBEAT disarmato d = t + 1,2 s; «nessuna risposta» a d + 1,25 s.
            let j = with(2450, true);
            assert_waiting(
                j.verdict(t + d(3600)),
                &["Ripeti il passo", "comando di disarmo"],
            );
            // A d + 1,30 s: fuori dalla finestra di 1,26 s, dentro quella allargata di 3 giri
            // (1,32 s).
            let j = with(2500, true);
            assert_waiting(j.verdict(t + d(2470)), &["nessun disarmo sia partito"]);
            assert_waiting(
                j.verdict(t + d(3600)),
                &["Ripeti il passo", "comando di disarmo"],
            );
            let j = with(2500, false);
            assert_eq!(j.verdict(t + d(2470)), StepVerdict::Passed);
            assert_eq!(j.verdict(t + d(3600)), StepVerdict::Passed);
        }
    }

    /// Il «Ripeti» del passo 3 con la scheda disarmata da sola prima della perdita
    /// (`cause`) e quello del disarmo vicino a DISARM_DELAY (`auto_disarm_could`), con
    /// `DISARM_DELAY` `secs_`.
    fn delay_causes(secs_: u64) -> String {
        let t0 = base();
        let l = t0 + d(1000);
        let s = BenchSetup {
            disarm_delay: Some(Duration::from_secs(secs_)),
            ..setup()
        };
        let alone = loss_obs(t0, silent_at(l), t0 + d(100), good_loss_extra(l));
        let near = loss_obs(t0, silent_at(l), l + d(400), good_loss_extra(l));
        format!(
            "{:?} {:?}",
            run_with(BenchStep::PadOff, t0 - d(1000), s.clone(), &alone).verdict(l + d(10)),
            run_with(BenchStep::PadOff, t0, s, &near).verdict(l + d(1300))
        )
    }

    /// M-1: con DISARM_DELAY 6 e 7 s i passi 3 e 6 non si possono fare in un armamento e il
    /// passo 9 si supera solo con una fase favorevole; con 8 e 9 s i passi 3 e 6 vogliono
    /// la fase favorevole e il passo 9 ha il limite di 1,5 s.
    #[test]
    fn disarm_delay_texts_at_6_and_7_s() {
        const IMPOSSIBLE: &str = "non si può fare in un armamento";
        const FAVOURABLE: &str = "si supera quando l'armamento cade poco dopo un HEARTBEAT";
        for secs_ in 5..=9u64 {
            let s = BenchSetup {
                disarm_delay: Some(Duration::from_secs(secs_)),
                ..setup()
            };
            let loss_says = if secs_ <= 7 { IMPOSSIBLE } else { FAVOURABLE };
            for step in [BenchStep::PadOff, BenchStep::StallReader] {
                let text = step.instructions(&s);
                assert!(text.contains(loss_says), "{secs_} s, {step:?}: {text}");
            }
            let kill = BenchStep::Kill.instructions(&s);
            let kill_says = match secs_ {
                5 => IMPOSSIBLE,
                6 | 7 => FAVOURABLE,
                _ => "fai scattare il gesto al più tardi 1,5 s dall'armamento",
            };
            assert!(kill.contains(kill_says), "{secs_} s, passo 9: {kill}");
            let causes = delay_causes(secs_);
            assert!(causes.contains(loss_says), "{secs_} s: {causes}");
        }
    }

    /// M-2: con DISARM_DELAY 5 s istruzioni e cause dei passi 3, 6 e 9 dicono che il passo
    /// non si può fare in un armamento, senza invitare a farlo.
    #[test]
    fn an_impossible_step_has_no_invitation() {
        let s = BenchSetup {
            disarm_delay: Some(Duration::from_secs(5)),
            ..setup()
        };
        let mut texts: Vec<String> = [BenchStep::PadOff, BenchStep::StallReader, BenchStep::Kill]
            .into_iter()
            .map(|step| step.instructions(&s))
            .collect();
        texts.push(delay_causes(5));
        for text in texts {
            assert!(text.contains("non si può fare in un armamento"), "{text}");
            for invite in [
                "Appena armata",
                "fai la prova subito dopo aver armato",
                "fai il passo subito dopo aver armato",
            ] {
                assert!(!text.contains(invite), "«{invite}» in: {text}");
            }
        }
    }

    /// Il verdetto del passo 4 con le levette mandate cambiate 100 ms prima della perdita.
    fn shaped_change_verdict(s: BenchSetup) -> String {
        let t0 = base();
        let l = t0 + d(2000);
        let mut obs = beats(t0 - d(800), t0 + d(4200), false);
        obs.extend(context(t0));
        obs.push(raw(t0 - d(5000)));
        obs.push(shaped(l - d(100), 0.0, 0.3, 0.0, 0.0));
        obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
        format!(
            "{:?}",
            run_with(BenchStep::PadOutOfRange, t0, s, &obs).verdict(l + d(300))
        )
    }

    /// M-4: «sotto la zona morta» e l'ipotesi «non è adatto» solo con il rumore misurato
    /// sotto la zona morta interna configurata.
    #[test]
    fn dead_zone_words_follow_the_configured_dead_zone() {
        let above = shaped_change_verdict(BenchSetup {
            rest_noise: Some(0.08),
            dead_zone: Some(0.10),
            ..setup()
        });
        assert!(above.contains("sotto la zona morta"), "{above}");
        assert!(above.contains("non è adatto"), "{above}");
        for dz in [Some(0.07), Some(0.08), None] {
            let below = shaped_change_verdict(BenchSetup {
                rest_noise: Some(0.08),
                dead_zone: dz,
                ..setup()
            });
            assert!(!below.contains("sotto la zona morta"), "{dz:?}: {below}");
            assert!(!below.contains("non è adatto"), "{dz:?}: {below}");
            assert!(
                below.contains("o rumore oltre la zona morta"),
                "{dz:?}: {below}"
            );
        }
    }

    /// M-5: nel ramo grezzo il consiglio di calibrare compare una volta sola, con il
    /// rumore non calibrato e con quello non valido.
    #[test]
    fn calibration_advice_appears_once() {
        let t0 = base();
        let l = t0 + d(2000);
        for noise in [None, Some(-1.0), Some(0.5)] {
            let mut obs = beats(t0 - d(800), t0 + d(4200), false);
            obs.extend(context(t0));
            obs.push(raw(t0 - d(5000)));
            let mut moved = [0.0; AXES];
            moved[0] = 0.2;
            obs.push(raw_axes(l - d(100), moved));
            obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
            let s = BenchSetup {
                rest_noise: noise,
                ..setup()
            };
            let v = format!(
                "{:?}",
                run_with(BenchStep::PadOutOfRange, t0, s, &obs).verdict(l + d(300))
            );
            assert!(v.contains("un asse grezzo"), "{noise:?}: {v}");
            let advice = ["calibralo", "calibra il joypad", "rifai la calibrazione"]
                .iter()
                .map(|a| v.matches(a).count())
                .sum::<usize>();
            assert_eq!(advice, 1, "{noise:?}: {v}");
        }
    }

    /// Il passo 1 con la scheda armata: l'unica riga «Adesso» è «Pronto», con il perché vero
    /// e il gesto per disarmare; la levetta tenuta non è «Adesso» con la misura che sale (non
    /// conterebbe). L'azione che rende pronto il passo è «Arma / disarma»; con la guida Cine
    /// è «Cine / Normale»; pronto, nessuna. Visto fallire senza la regola: «Beccheggio
    /// avanti» era «Adesso» con la tenuta che saliva, insieme a «Pronto».
    #[test]
    fn a_step_not_ready_says_only_what_to_do_first() {
        let t0 = base();
        let mut obs = beats(t0 - d(1000), t0 + d(3000), true);
        obs.extend(context(t0));
        obs.push(shaped(t0 + d(500), 1.0, 0.0, 0.0, 0.0));
        obs.push(echo(t0 + d(600), [1500, 1100, 1500, 1500]));
        let j = run_with(BenchStep::Echo, t0, setup(), &obs);
        let now = t0 + d(2500);
        let rows = j.sub_steps(now);
        let now_rows: Vec<_> = rows.iter().filter(|r| r.state == SubState::Now).collect();
        assert_eq!(now_rows.len(), 1, "{rows:?}");
        assert_eq!(now_rows[0].key, SubKey::Ready);
        let why = now_rows[0]
            .facts
            .iter()
            .map(SubFact::words)
            .collect::<String>();
        assert!(why.starts_with("Disarma la scheda"), "{why}");
        assert!(why.contains("armata"), "{why}");
        assert!(rows
            .iter()
            .filter(|r| r.key != SubKey::Ready)
            .all(|r| r.state == SubState::Todo && r.facts.is_empty()));
        assert_eq!(j.ready_action(now), Some(Action::ArmDisarm));
        // Il perché è uno solo: lo stesso del verdetto.
        match j.verdict(now) {
            StepVerdict::Waiting(w) => assert!(w.contains(&why), "{w}"),
            v => panic!("{v:?}"),
        }
        // Disarmata ma in Cine: «Cine / Normale».
        let mut obs = beats(t0 - d(1000), t0 + d(3000), false);
        obs.extend(context(t0));
        obs.push(drive(t0 + d(100), DriveMode::Cine));
        let j = run_with(BenchStep::Echo, t0, setup(), &obs);
        assert_eq!(j.ready_action(now), Some(Action::DriveToggle));
        // Pronto: niente da fare prima.
        let mut obs = beats(t0 - d(1000), t0 + d(3000), false);
        obs.extend(context(t0));
        let j = run_with(BenchStep::Echo, t0, setup(), &obs);
        assert_eq!(j.ready_action(now), None);
        // Un passo armato con la scheda armata in Loiter: il modo AltHold.
        let mut obs: Vec<BenchObs> = (0..4)
            .map(|k| hb_mode(t0 - d(1000) + d(1000 * k), true, 5))
            .collect();
        obs.extend(context(t0));
        let j = run_with(BenchStep::StopStream, t0, setup(), &obs);
        assert_eq!(j.ready_action(now), Some(Action::Mode(FlightMode::AltHold)));
        // m-2 della revisione: un passo armato con la scheda disarmata in Loiter: prima il
        // modo AltHold, poi l'armamento (vista fallire: dava «Arma / disarma»).
        let mut obs: Vec<BenchObs> = (0..4)
            .map(|k| hb_mode(t0 - d(1000) + d(1000 * k), false, 5))
            .collect();
        obs.extend(context(t0));
        let j = run_with(BenchStep::StopStream, t0, setup(), &obs);
        assert_eq!(j.ready_action(now), Some(Action::Mode(FlightMode::AltHold)));
        // Disarmata già in AltHold: «Arma / disarma».
        let mut obs: Vec<BenchObs> = (0..4)
            .map(|k| hb_mode(t0 - d(1000) + d(1000 * k), false, 2))
            .collect();
        obs.extend(context(t0));
        let j = run_with(BenchStep::StopStream, t0, setup(), &obs);
        assert_eq!(j.ready_action(now), Some(Action::ArmDisarm));
    }
}
