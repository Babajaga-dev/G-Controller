//! Il lato della scheda della calibrazione di bordo della bussola nel veicolo
//! finto, come ArduCopter lo mostra alla GCS: stessi comandi, stessi ACK,
//! stessi messaggi (MAG_CAL_PROGRESS, MAG_CAL_REPORT), stessi parametri
//! scritti, mai più permissivo né più veloce della scheda, salvo le
//! semplificazioni elencate sotto. I fatti sono letti su ArduPilot `master`
//! (4.8.0-dev, la versione della scheda) in
//! `libraries/AP_Compass/AP_Compass_Calibration.cpp` (`handle_mag_cal_command`,
//! `_start_calibration_mask`, `start_calibration_all`, `_start_calibration`,
//! `_cancel_calibration`, `_accept_calibration_mask`, `_accept_calibration`,
//! `cal_update`, `send_mag_cal_progress`, `send_mag_cal_report`,
//! `is_calibrating`), `libraries/AP_Compass/CompassCalibrator.cpp` (`start`,
//! `stop`, `update`, `pull_sample`, `accept_sample`, `thin_samples`,
//! `update_completion_mask`, `set_status`, `update_cal_status`),
//! `libraries/AP_Compass/CompassCalibrator.h` (`COMPASS_CAL_NUM_SAMPLES` 300),
//! `libraries/AP_Arming/AP_Arming.cpp` (`compass_checks`) e
//! `libraries/AP_Param/AP_Param.cpp` (`save_sync`, che annuncia il valore
//! salvato alla GCS).
//!
//! Che cosa fa, come la scheda:
//! - **Bussole:** quelle dei parametri, per priorità (`calc::compass::compass_slots`,
//!   al più tre). Una priorità parte solo se la sua bussola c'è (un
//!   `COMPASS_DEV_ID*` uguale al `COMPASS_PRIOn_ID`, la «sana»), è usata
//!   (`COMPASS_USE*`), `COMPASS_ENABLE` non è 0 e `COMPASS_LEARN` non è 3.
//!   I parametri del banco ne hanno una, la priorità 0.
//! - **START** (`MAV_CMD_DO_START_MAG_CAL`): FAILED senza testo con `param1`
//!   fuori da 0–255; da armata FAILED con «Disarm to allow compass
//!   calibration» (NOTICE) e nient'altro; ogni altro FAILED con «Compass
//!   calibration failed to start» (NOTICE). `param2`
//!   retry, `param3` autosave, `param4` il ritardo in secondi, `param5` il
//!   riavvio automatico. Con una maschera, per ogni bit da 0 a 2: una bussola
//!   che non parte annulla tutta la maschera (anche quelle già partite) e dà
//!   FAILED; senza nessuna bussola partita (bit oltre il 2) FAILED. Con 0 parte
//!   ogni bussola che può, e FAILED solo se nessuna parte. Ogni avvio riuscito
//!   scrive `COMPASS_LEARN` = 0, annunciato. Un calibratore in corso
//!   (RUNNING_STEP_ONE/TWO) non riparte, ma l'ACK è ACCEPTED; uno in attesa o
//!   in uno stato finale riceve la richiesta di WAITING_TO_START, applicata
//!   al suo prossimo `update` (il rapporto vecchio resta fino ad allora).
//! - **Attesa e campioni:** WAITING_TO_START finché non passano `param4`
//!   secondi (solo al primo tentativo), poi RUNNING_STEP_ONE al primo
//!   campione. A ogni campione (`set_mag_sample_period`, 100 ms di default)
//!   il campo nel corpo viene dall'assetto simulato (`SimState::motion`, la
//!   stessa fonte della telemetria) meno l'offset di ferro duro del finto;
//!   si tiene se dista almeno `radius · 2 sin(θ/2)` da ogni campione tenuto
//!   (`accept_sample`, θ ≈ 6,3° per 300 campioni). Il raggio è 200 mG
//!   prima del primo fit (`reset_state`), quello del campo del banco (WMM2025, `telemetry::bench_field`) dopo:
//!   nel passo uno la soglia è circa 2,2° sul campo vero, nel passo due
//!   6,3°. Ogni campione tenuto accende il suo settore (`calc::geodesic`)
//!   nella maschera. **Il progresso viene solo da direzioni nuove:** fermo, il
//!   finto tiene un campione solo, e un settore.
//! - **Passi:** a 300 campioni, dopo il fit del passo uno (almeno
//!   `STEP_ONE_FIT`), RUNNING_STEP_TWO: i campioni si mescolano e si
//!   sfoltiscono con il raggio nuovo (`thin_samples`, la maschera si rifà
//!   da quelli rimasti), poi si raccolgono di nuovo fino a 300. Dopo il fit
//!   del passo due (almeno `STEP_TWO_FIT`) il rapporto.
//!   `completion_pct` è quello di `update_cal_status`: 33,3 · n / 300 nel
//!   passo uno, 33,3 + 65,7 · (n − sfoltiti) / (300 − sfoltiti) nel passo due.
//! - **Rapporto:** SUCCESS con i numeri fissi del finto (fitness 8,4, ofs
//!   (62, −48, 35), diag (1,02; 0,99; 1,01), offdiag (0,01; −0,02; 0,005),
//!   fiducia 12,5, orientamento NONE → NONE, scala 1,03); con
//!   `fail_next_mag_cal(s)` il prossimo calibratore che finisce ha lo stato
//!   `s` e fitness 22. Con retry, uno stato di fallimento resta 500 ms
//!   (`COMPASS_CAL_RETRY_REPORT_HOLD_MS`) e poi riparte un tentativo nuovo.
//! - **Messaggi:** MAG_CAL_PROGRESS per ogni calibratore in 1–3,
//!   MAG_CAL_REPORT per ogni calibratore in 4–10, ripetuto finché non si
//!   ferma; `cal_mask` = i calibratori non in NOT_STARTED. Partono alla
//!   frequenza di SET_MESSAGE_INTERVAL (191, 192: positivo l'intervallo, da
//!   1 a 999 µs 1 ms, 0
//!   torna al default, −1 spegne, un altro negativo non cambia niente),
//!   altrimenti a quella del flusso
//!   EXTRA3 (`MAV1_EXTRA3` Hz, 2 al banco; 0 niente).
//! - **ACCEPT** (`_accept_calibration_mask`): `param1` fuori da 0–255 FAILED,
//!   0 vale 0xFF. Per ogni calibratore della maschera: già salvato o fermo
//!   (NOT_STARTED) → vero senza scrivere; SUCCESS → scrive e vero; altrimenti
//!   falso; poi `stop()`, sempre. FAILED se almeno uno è falso. La scrittura
//!   va nell'istanza dietro la priorità: `COMPASS_OFS*_X/Y/Z`,
//!   `COMPASS_DEV_ID*` (l'ID rilevato, `save_offsets`), `COMPASS_DIA*`,
//!   `COMPASS_ODI*` e `COMPASS_SCALE*`; `COMPASS_ORIENT*` solo se cambia
//!   (`set_and_save_ifchanged`: mai, il finto ritrova l'orientamento dichiarato),
//!   ognuno annunciato con PARAM_VALUE
//!   dopo l'ACK. Un bit senza calibratore non conta.
//! - **CANCEL:** `param1` fuori da 0–255 FAILED, 0 vale tutte; per ogni
//!   calibratore della maschera «non salvato» e `stop()`, in ogni stato; ACK
//!   ACCEPTED.
//! - **`stop()` e START differiti:** la richiesta si applica al prossimo
//!   `update` del calibratore (qui il prossimo campione): fino ad allora i
//!   messaggi dicono lo stato di prima, e un rapporto può ancora partire.
//! - **Nessun timeout:** il calibratore va avanti anche a collegamento perso,
//!   e i rapporti finali si ripetono finché qualcuno non lo ferma.
//! - **Armare:** mentre un calibratore è in 1–3, «PreArm: Compass calibration
//!   running»; dal primo START riuscito dall'accensione
//!   (`_cal_requires_reboot`), a calibrazione ferma, «PreArm: Compass
//!   calibrated requires reboot», anche dopo un CANCEL. Tutti e due vengono
//!   prima del resto di `compass_checks`, che ritorna al primo: intanto
//!   «Compass not calibrated» non si dice. Senza quei due, `compass_checks`
//!   su Copter chiama sempre `Compass::configured`: «PreArm: Compass not
//!   calibrated» si dice finché una bussola usata (`COMPASS_USE*`) e
//!   rilevata ha gli offset tutti a zero, calcolato dai parametri
//!   (`compass_not_calibrated`). Da armata campioni e fit continuano
//!   (`update` non guarda l'armamento); solo `cal_update` (autosave e
//!   riavvio automatico) ritorna subito.
//! - **Autosave e riavvio automatico** (`cal_update`): con autosave un
//!   SUCCESS si salva da solo; con il riavvio automatico, quando ogni
//!   calibratore è SUCCESS, la scheda riparte 1 s dopo.
//! - **Riavvio:** la sessione è in RAM e si perde, insieme agli intervalli
//!   chiesti; i parametri scritti restano.
//!
//! Semplificazioni, ognuna con il suo lato:
//! - il fit non c'è: i numeri del rapporto sono fissi e il passo uno ha
//!   sempre il raggio del campo e l'offset vero (la maschera dopo lo
//!   sfoltimento è quella del campo corretto). Il lato permissivo: la scheda
//!   può fallire per il fit (un campo disturbato, pochi settori); il percorso
//!   del fallimento si prova con `fail_next_mag_cal`. I numeri del rapporto
//!   non sono quelli dei campioni (le diagonali del finto sono 1);
//! - il generatore del rimescolamento dello sfoltimento è del finto (la
//!   scheda usa `get_random16`): quanti campioni restano cambia di poco;
//! - i campioni arrivano ogni `set_mag_sample_period` (100 ms di default),
//!   la scheda a ogni lettura della bussola (decine di hertz, non
//!   verificato): il lato lento, salvo che un test lo accorci;
//! - i fit durano almeno `STEP_ONE_FIT` e `STEP_TWO_FIT` (10 e 35 passi di
//!   `update`, uno ogni millisecondo almeno: non verificato quanto durino
//!   davvero sul Pi), e passano al primo campione dopo: mai più veloci della
//!   scheda;
//! - le richieste differite (`stop()`, START) e la fine della sospensione
//!   si applicano al prossimo campione (al giro dopo, se nessun campione era
//!   in programma), dove la scheda le applica al prossimo `update` (circa
//!   1 ms): durante una raccolta un avanzamento o un rapporto in più può
//!   partire, il lato lento;
//! - gli scenari dei test: fit riuscito (di fabbrica), fit fallito
//!   (`fail_next_mag_cal`, anche per una sola di due bussole), nessun
//!   rapporto (il drone fermo, `SimMotion::Still`, non arriva mai a 300
//!   campioni), un'altra GCS che fa ripartire una bussola prima
//!   dell'«Accetta» (`restart_mag_cal_before_next_accept`);
//! - `completion_pct` del passo due sotto zero (più di 150 campioni
//!   sfoltiti) è 0: sulla scheda è la conversione di un `float` negativo in
//!   `uint8_t`, non definita (non verificato al banco);
//! - con la maschera 0 non c'è `_reset_compass_id` (che riscrive i
//!   `COMPASS_PRIOn_ID`): G-Controller non la manda;
//! - l'avvio non controlla il cambio delle priorità senza riavvio né
//!   `COMPASS_OPTIONS` «CAL_REQUIRE_GPS»: il lato permissivo, il banco ha
//!   `COMPASS_OPTIONS` 0 e le priorità non cambiano nel finto;
//! - `Compass::configured` guarda anche il `COMPASS_DEV_ID*` salvato contro
//!   quello rilevato: nel finto un `COMPASS_DEV_ID*` che non è più quello
//!   della priorità vale «senza istanza», cioè non configurata, come sulla
//!   scheda; il bit COMPASS di `ARMING_CHECK` non c'è e `COMPASS_ENABLE` 0 non
//!   toglie il testo (non verificato, il lato severo);
//! - `param1` NaN di START vale 0 (tutte le bussole), come `uint8_t(NaN)` su
//!   ARM; ACCEPT e CANCEL con NaN: FAILED (non verificato, il lato che manda
//!   di meno);
//! - un `COMPASS_ORIENT*` che il protocollo non nomina (CUSTOM, 100 e oltre)
//!   nel rapporto si dice NONE;
//! - gli annunci dei parametri sono `float` con l'indice 65535, anche dove la
//!   scheda dichiara un intero (`COMPASS_DEV_ID*`, `COMPASS_LEARN`,
//!   `COMPASS_ORIENT*`); partono dopo l'ACK, come quelli della coda di
//!   salvataggio della scheda (`save_io_handler`);
//! - `param5` (riavvio automatico) conta se non è 0: sulla scheda arriva
//!   convertito in `packet.x` di COMMAND_INT (non verificato come si
//!   arrotonda); G-Controller manda 0;
//! - il fit non usa il thread del calibratore: dura il minimo detto sopra.
//!
//! Da confermare al banco: la frequenza dei campioni e la durata dei fit;
//! `completion_pct` del passo due con molti campioni sfoltiti.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MagCalStatus, MavCmd, MavMessage, MavResult, MavSensorOrientation, MavSeverity,
    COMMAND_ACK_DATA, COMMAND_LONG_DATA, MAG_CAL_PROGRESS_DATA, MAG_CAL_REPORT_DATA,
};

use super::accel::{notify, text, ACCEL_NEEDED, ACCEL_REBOOT};
use super::motion::pose_at;
use super::telemetry::bench_field_mgauss;
use super::{fixed_step, set_param, Responder, SimState};
use crate::calc::compass::{compass_slots, CompassSlot};
use crate::calc::geodesic::section;
use crate::calc::{norm, sub, V3};
use crate::calib::mag::SAVED_PARAMS;
use crate::checks::ParamLookup;

/// Il motivo del banco per cui la scheda non si arma (vedi le
/// semplificazioni sull'origine).
pub(super) const COMPASS_NEEDED: &str = "PreArm: Compass not calibrated";
/// `compass_checks` con un calibratore in 1–3 (`is_calibrating`).
pub(super) const CAL_RUNNING: &str = "PreArm: Compass calibration running";
/// `compass_checks` dopo il primo START riuscito dall'accensione
/// (`compass_cal_requires_reboot`).
pub(super) const CAL_REBOOT: &str = "PreArm: Compass calibrated requires reboot";
/// Lo START da armata (`handle_mag_cal_command`, NOTICE).
const DISARM_TO_CAL: &str = "Disarm to allow compass calibration";
/// Ogni START rifiutato (`handle_mag_cal_command`, NOTICE).
const FAILED_TO_START: &str = "Compass calibration failed to start";

/// `COMPASS_MAX_INSTANCES`: i calibratori, uno per priorità.
const MAX_INSTANCES: u8 = 3;
/// `COMPASS_CAL_NUM_SAMPLES` (`CompassCalibrator.h`).
pub(super) const NUM_SAMPLES: usize = 300;
/// Il raggio prima del primo fit (`reset_state`), in mG.
const INITIAL_RADIUS: f64 = 200.0;
/// Ogni quanto arriva un campione, se il test non dice altro (non
/// verificato: la scheda campiona a ogni lettura della bussola).
pub(super) const DEFAULT_SAMPLE: Duration = Duration::from_millis(100);
/// Il fit del passo uno: 10 passi di `update`, uno ogni millisecondo almeno
/// (non verificato quanto duri sul Pi).
pub(super) const STEP_ONE_FIT: Duration = Duration::from_millis(10);
/// Il fit del passo due: 35 passi di `update` (non verificato come sopra).
pub(super) const STEP_TWO_FIT: Duration = Duration::from_millis(35);
/// Il periodo minimo di SET_MESSAGE_INTERVAL: sotto il millisecondo diventa 1 ms.
const MIN_INTERVAL: Duration = Duration::from_millis(1);
/// `COMPASS_CAL_RETRY_REPORT_HOLD_MS`.
const RETRY_HOLD: Duration = Duration::from_millis(500);
/// L'attesa di `cal_update` prima del riavvio automatico.
const AUTOREBOOT_WAIT: Duration = Duration::from_secs(1);
const PROGRESS_ID: f32 = 191.0;
const REPORT_ID: f32 = 192.0;
/// La frequenza del flusso EXTRA3, in Hz, dove viaggiano i due messaggi.
const STREAM_RATE: &str = "MAV1_EXTRA3";

/// L'offset di ferro duro del finto (mG): il campo letto è quello vero meno
/// questo, e il rapporto lo restituisce.
const OFS: [f32; 3] = [62.0, -48.0, 35.0];
const DIAG: [f32; 3] = [1.02, 0.99, 1.01];
const OFFDIAG: [f32; 3] = [0.01, -0.02, 0.005];
/// `sqrtf(_fitness)` del rapporto riuscito, in mG.
const FITNESS: f32 = 8.4;
/// La fitness di un rapporto fallito con `fail_next_mag_cal`.
const FAILED_FITNESS: f32 = 22.0;
const CONFIDENCE: f32 = 12.5;
const SCALE: f32 = 1.03;

/// Le regolazioni dei test, condivise fra `FakeVehicle` e il risponditore.
#[derive(Debug, Clone)]
pub(super) struct MagHooks {
    /// Ogni quanto arriva un campione della bussola.
    pub(super) sample: Duration,
    /// Il prossimo calibratore che finisce il passo due ha questo stato
    /// (uno di fallimento, 5–10; un altro stato non conta).
    pub(super) fail_next: Option<MagCalStatus>,
    /// Le bussole che un'altra GCS fa ripartire subito prima del prossimo
    /// ACCEPT (vedi `FakeVehicle::restart_mag_cal_before_next_accept`).
    pub(super) restart_before_accept: u8,
}

impl Default for MagHooks {
    fn default() -> Self {
        MagHooks {
            sample: DEFAULT_SAMPLE,
            fail_next: None,
            restart_before_accept: 0,
        }
    }
}

pub(super) type SharedMagHooks = Arc<Mutex<MagHooks>>;

/// Gli stati 1–3: calibrazione in corso (`is_calibrating`).
fn in_progress(st: MagCalStatus) -> bool {
    matches!(
        st,
        MagCalStatus::MAG_CAL_WAITING_TO_START
            | MagCalStatus::MAG_CAL_RUNNING_STEP_ONE
            | MagCalStatus::MAG_CAL_RUNNING_STEP_TWO
    )
}

/// I due passi della raccolta (`running()`).
fn collecting(st: MagCalStatus) -> bool {
    matches!(
        st,
        MagCalStatus::MAG_CAL_RUNNING_STEP_ONE | MagCalStatus::MAG_CAL_RUNNING_STEP_TWO
    )
}

/// Gli stati di fallimento, 5–10.
fn failure(st: MagCalStatus) -> bool {
    !in_progress(st)
        && !matches!(
            st,
            MagCalStatus::MAG_CAL_NOT_STARTED | MagCalStatus::MAG_CAL_SUCCESS
        )
}

/// La distanza minima fra due campioni con il raggio `radius`
/// (`accept_sample`).
fn min_distance(radius: f64) -> f64 {
    let faces = (2 * NUM_SAMPLES - 4) as f64;
    let a = 4.0 * PI / (3.0 * faces) + PI / 3.0;
    let theta = 0.5 * (a.cos() / (1.0 - a.cos())).acos();
    radius * 2.0 * (theta / 2.0).sin()
}

/// Un calibratore (`CompassCalibrator`), per una priorità.
#[derive(Debug, Clone)]
struct Calibrator {
    status: MagCalStatus,
    /// La richiesta differita di `start()` o `stop()`.
    requested: Option<MagCalStatus>,
    attempt: u8,
    started: Instant,
    delay: Duration,
    retry: bool,
    /// I campioni tenuti, grezzi (mG).
    samples: Vec<V3>,
    thinned: usize,
    /// Dopo il fit del passo uno: raggio del campo e offset vero.
    fitted: bool,
    /// Quando i campioni sono arrivati a `NUM_SAMPLES`: il fit parte da lì.
    full_since: Option<Instant>,
    mask: [u8; 10],
    fitness: f32,
    /// Il tentativo nuovo dopo un fallimento con retry.
    retry_at: Option<Instant>,
    /// `_cal_saved` della priorità.
    saved: bool,
}

impl Calibrator {
    fn new(now: Instant) -> Calibrator {
        Calibrator {
            status: MagCalStatus::MAG_CAL_NOT_STARTED,
            requested: None,
            attempt: 1,
            started: now,
            delay: Duration::ZERO,
            retry: false,
            samples: Vec::new(),
            thinned: 0,
            fitted: false,
            full_since: None,
            mask: [0; 10],
            fitness: 0.0,
            retry_at: None,
            saved: false,
        }
    }

    /// `start()`: niente su un calibratore che raccoglie, altrimenti la
    /// richiesta di WAITING_TO_START.
    fn start(&mut self, retry: bool, delay: Duration, now: Instant) {
        if collecting(self.status) {
            return;
        }
        self.retry = retry;
        self.delay = delay;
        self.attempt = 1;
        self.started = now;
        self.requested = Some(MagCalStatus::MAG_CAL_WAITING_TO_START);
    }

    fn stop(&mut self) {
        self.requested = Some(MagCalStatus::MAG_CAL_NOT_STARTED);
    }

    /// Ha bisogno dei passi di `update`: in corso, o con qualcosa in attesa.
    fn active(&self) -> bool {
        in_progress(self.status) || self.requested.is_some() || self.retry_at.is_some()
    }

    /// `reset_state` e il buffer liberato.
    fn reset(&mut self) {
        self.samples.clear();
        self.thinned = 0;
        self.fitted = false;
        self.full_since = None;
        self.mask = [0; 10];
        self.retry_at = None;
    }

    /// `set_status` per NOT_STARTED e WAITING_TO_START (che prova subito
    /// RUNNING_STEP_ONE).
    fn set_status(&mut self, st: MagCalStatus, now: Instant) {
        self.reset();
        self.status = st;
        if st == MagCalStatus::MAG_CAL_WAITING_TO_START {
            self.try_step_one(now);
        }
    }

    /// RUNNING_STEP_ONE, se il ritardo del primo tentativo è passato.
    fn try_step_one(&mut self, now: Instant) {
        if self.status == MagCalStatus::MAG_CAL_WAITING_TO_START
            && !(self.attempt == 1 && now.saturating_duration_since(self.started) < self.delay)
        {
            self.status = MagCalStatus::MAG_CAL_RUNNING_STEP_ONE;
        }
    }

    fn radius(&self) -> f64 {
        if self.fitted {
            bench_field_mgauss()
        } else {
            INITIAL_RADIUS
        }
    }

    /// Il campione con i parametri di adesso (`update_completion_mask`).
    fn corrected(&self, v: V3) -> V3 {
        if self.fitted {
            [
                v[0] + f64::from(OFS[0]),
                v[1] + f64::from(OFS[1]),
                v[2] + f64::from(OFS[2]),
            ]
        } else {
            v
        }
    }

    /// `accept_sample`: lontano da ogni campione tenuto, tranne `skip`.
    fn accept(&self, v: V3, skip: Option<usize>) -> bool {
        let min = min_distance(self.radius());
        self.samples
            .iter()
            .enumerate()
            .filter(|(i, _)| Some(*i) != skip)
            .all(|(_, s)| norm(sub(v, *s)) >= min)
    }

    fn mark(&mut self, v: V3) {
        if let Some(sec) = section(self.corrected(v)) {
            if let Some(byte) = self.mask.get_mut(sec / 8) {
                *byte |= 1 << (sec % 8);
            }
        }
    }

    /// `thin_samples`: rimescola, poi toglie ogni campione troppo vicino agli
    /// altri con il raggio nuovo, mettendo al suo posto l'ultimo; la maschera
    /// si rifà da quelli rimasti.
    fn thin(&mut self, rng: &mut u32) {
        self.thinned = 0;
        for i in (1..self.samples.len()).rev() {
            let j = usize::from(random16(rng)) % (i + 1);
            self.samples.swap(i, j);
        }
        let mut i = 0;
        while let Some(&v) = self.samples.get(i) {
            if !self.accept(v, Some(i)) {
                self.samples.swap_remove(i);
                self.thinned += 1;
            }
            i += 1;
        }
        self.mask = [0; 10];
        for v in self.samples.clone() {
            self.mark(v);
        }
    }

    /// Un passo di `update` con il campione `raw`: `pull_sample`, la
    /// richiesta differita, il fit.
    fn update(&mut self, raw: V3, now: Instant, fail: &mut Option<MagCalStatus>, rng: &mut u32) {
        self.try_step_one(now);
        if collecting(self.status) && self.samples.len() < NUM_SAMPLES && self.accept(raw, None) {
            self.mark(raw);
            self.samples.push(raw);
            if self.samples.len() == NUM_SAMPLES {
                self.full_since = Some(now);
            }
        }
        // Come `CompassCalibrator::update`: prima la richiesta differita (che
        // azzera il retry), poi il retry.
        if let Some(st) = self.requested.take() {
            self.set_status(st, now);
        }
        if self.retry_at.is_some_and(|at| now >= at) {
            self.attempt = self.attempt.saturating_add(1);
            self.set_status(MagCalStatus::MAG_CAL_WAITING_TO_START, now);
        }
        let Some(full) = self.full_since.filter(|_| collecting(self.status)) else {
            return;
        };
        match self.status {
            MagCalStatus::MAG_CAL_RUNNING_STEP_ONE if now >= full + STEP_ONE_FIT => {
                self.fitted = true;
                self.full_since = None;
                self.thin(rng);
                self.status = MagCalStatus::MAG_CAL_RUNNING_STEP_TWO;
            }
            MagCalStatus::MAG_CAL_RUNNING_STEP_TWO if now >= full + STEP_TWO_FIT => {
                self.full_since = None;
                self.samples.clear();
                match fail.take() {
                    Some(st) if failure(st) => {
                        self.status = st;
                        self.fitness = FAILED_FITNESS;
                        if self.retry {
                            self.retry_at = Some(now + RETRY_HOLD);
                        }
                    }
                    _ => {
                        self.status = MagCalStatus::MAG_CAL_SUCCESS;
                        self.fitness = FITNESS;
                    }
                }
            }
            _ => {}
        }
    }

    /// `completion_pct` di `update_cal_status`.
    fn completion_pct(&self) -> u8 {
        let n = self.samples.len() as f32;
        let total = NUM_SAMPLES as f32;
        let pct = match self.status {
            MagCalStatus::MAG_CAL_RUNNING_STEP_ONE => 33.3 * n / total,
            MagCalStatus::MAG_CAL_RUNNING_STEP_TWO => {
                let thinned = self.thinned as f32;
                33.3 + 65.7 * ((n - thinned) / (total - thinned))
            }
            MagCalStatus::MAG_CAL_SUCCESS => 100.0,
            _ => 0.0,
        };
        // Sotto zero 0 (vedi le semplificazioni), come `as` in Rust.
        pct as u8
    }
}

/// `get_random16` del finto: un xorshift a 32 bit.
fn random16(state: &mut u32) -> u16 {
    let mut x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    (x >> 16) as u16
}

/// L'intervallo di uno dei due messaggi.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Interval {
    /// Quello del flusso EXTRA3.
    Stream,
    Every(Duration),
    Off,
}

/// Il ritmo di uno dei due messaggi.
#[derive(Debug, Clone, Copy)]
struct Rate {
    interval: Interval,
    next: Option<Instant>,
}

impl Rate {
    fn new() -> Rate {
        Rate {
            interval: Interval::Stream,
            next: None,
        }
    }

    /// SET_MESSAGE_INTERVAL con `param2` in µs.
    /// Come `GCS_MAVLINK::set_message_interval`: −1 spegne, un altro valore
    /// negativo è rifiutato e lascia l'intervallo com'era, da 1 a 999 µs
    /// diventa 1 ms, 0 è il ritmo del flusso. Il valore si tronca a intero
    /// prima (`(int32_t)packet.param2`): −1,5 è −1.
    fn set(&mut self, interval_us: f32) {
        if interval_us.is_nan() {
            return;
        }
        let us = interval_us as i32;
        self.interval = if us == -1 {
            Interval::Off
        } else if us < 0 {
            return;
        } else if us >= 1 {
            Interval::Every(Duration::from_micros(u64::from(us.unsigned_abs())).max(MIN_INTERVAL))
        } else {
            Interval::Stream
        };
        self.next = None;
    }

    fn period(&self, s: &SimState) -> Option<Duration> {
        match self.interval {
            Interval::Every(d) => Some(d),
            Interval::Off => None,
            Interval::Stream => {
                let hz = s
                    .params
                    .iter()
                    .find_map(|(n, v)| (n == STREAM_RATE).then_some(*v))
                    .filter(|hz| hz.is_finite() && *hz > 0.0)?;
                Duration::try_from_secs_f32(1.0 / hz).ok()
            }
        }
    }

    /// È il momento di mandare: il passo va avanti.
    fn fire(&mut self, period: Option<Duration>, now: Instant) -> bool {
        let Some(p) = period.filter(|p| !p.is_zero()) else {
            self.next = None;
            return false;
        };
        let next = *self.next.get_or_insert(now);
        if now >= next {
            self.next = Some(fixed_step(next, p, now));
            true
        } else {
            false
        }
    }
}

/// La calibrazione della bussola della scheda finta.
pub(super) struct MagSim {
    hooks: SharedMagHooks,
    /// Per priorità; `None` finché quella priorità non è mai partita.
    cals: [Option<Calibrator>; MAX_INSTANCES as usize],
    autosave: bool,
    autoreboot: bool,
    /// `_cal_thread_started`: il primo START riuscito dall'accensione.
    thread_started: bool,
    /// `_cal_requires_reboot`.
    requires_reboot: bool,
    /// `_cal_has_run` di `cal_update`.
    has_run: bool,
    reboot_at: Option<Instant>,
    next_sample: Option<Instant>,
    progress: Rate,
    report: Rate,
    rng: u32,
}

impl MagSim {
    pub(super) fn new(hooks: SharedMagHooks) -> MagSim {
        MagSim {
            hooks,
            cals: [None, None, None],
            autosave: false,
            autoreboot: false,
            thread_started: false,
            requires_reboot: false,
            has_run: false,
            reboot_at: None,
            next_sample: None,
            progress: Rate::new(),
            report: Rate::new(),
            rng: 0x9e37_79b9,
        }
    }

    fn hooks(&self) -> std::sync::MutexGuard<'_, MagHooks> {
        self.hooks.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn active(&self) -> bool {
        self.cals.iter().flatten().any(Calibrator::active) || self.cal_update_pending()
    }

    /// `cal_update` ha ancora qualcosa da fare (fermata da armata): il
    /// salvataggio di un SUCCESS o il riavvio automatico.
    fn cal_update_pending(&self) -> bool {
        let success = |c: &&Calibrator| c.status == MagCalStatus::MAG_CAL_SUCCESS;
        let unsaved = self.cals.iter().flatten().filter(success).any(|c| !c.saved);
        let all_success = {
            let mut present = self.cals.iter().flatten().peekable();
            present.peek().is_some() && present.all(|c| c.status == MagCalStatus::MAG_CAL_SUCCESS)
        };
        (self.autosave && unsaved)
            || (self.autoreboot && self.has_run && self.reboot_at.is_none() && all_success)
    }

    fn calibrating(&self) -> bool {
        self.cals.iter().flatten().any(|c| in_progress(c.status))
    }

    /// `_get_cal_mask`.
    fn cal_mask(&self) -> u8 {
        (0u8..)
            .zip(&self.cals)
            .filter(|(_, c)| {
                c.as_ref()
                    .is_some_and(|c| c.status != MagCalStatus::MAG_CAL_NOT_STARTED)
            })
            .fold(0, |m, (p, _)| m | (1 << p))
    }

    /// `_start_calibration(p)`: vero se la priorità `p` parte (o calibra già).
    fn start_one(
        &mut self,
        p: u8,
        retry: bool,
        delay: Duration,
        s: &mut SimState,
        now: Instant,
        out: &mut Vec<MavMessage>,
    ) -> bool {
        let empty = BTreeMap::new();
        let lookup = s.lookup(&empty);
        let slot = compass_slots(&lookup).into_iter().find(|c| c.priority == p);
        let enabled = lookup.value("COMPASS_ENABLE") != Some(0.0);
        let learn_inflight = lookup.value("COMPASS_LEARN") == Some(3.0);
        let ok = slot.is_some_and(|c| c.instance.is_some() && c.used == Some(true));
        if !(ok && enabled && !learn_inflight) {
            return false;
        }
        let Some(entry) = self.cals.get_mut(usize::from(p)) else {
            return false;
        };
        if !self.thread_started {
            self.thread_started = true;
            self.requires_reboot = true;
        }
        let cal = entry.get_or_insert_with(|| Calibrator::new(now));
        cal.saved = false;
        cal.start(retry, delay, now);
        write(s, "COMPASS_LEARN", 0.0, out);
        true
    }

    fn command_start(
        &mut self,
        c: &COMMAND_LONG_DATA,
        s: &mut SimState,
        now: Instant,
    ) -> Vec<MavMessage> {
        let refused = |texts: &[&str]| {
            let mut out = vec![ack(c.command, MavResult::MAV_RESULT_FAILED)];
            out.extend(
                texts
                    .iter()
                    .map(|t| text(MavSeverity::MAV_SEVERITY_NOTICE, t)),
            );
            out
        };
        // `hal.util->get_soft_armed()`: armata dal pilota o dalla prova motori
        // (`SimState::soft_armed`).
        if s.soft_armed() {
            // I due rami escono prima del «failed to start» di master.
            return refused(&[DISARM_TO_CAL]);
        }
        // `packet.param1 < 0 || > 255` è falso con NaN, e `uint8_t(NaN)` su
        // ARM dà 0: tutte le bussole.
        let Some(mask) = mask_param(if c.param1.is_nan() { 0.0 } else { c.param1 }) else {
            return refused(&[]);
        };
        let retry = c.param2 != 0.0;
        self.autosave = c.param3 != 0.0;
        self.autoreboot = c.param5 != 0.0;
        let delay = Duration::try_from_secs_f32(c.param4).unwrap_or(Duration::ZERO);
        let mut writes = Vec::new();
        let mut started = false;
        let mut ok = true;
        for p in 0..MAX_INSTANCES {
            if mask != 0 && mask & (1 << p) == 0 {
                continue;
            }
            if self.start_one(p, retry, delay, s, now, &mut writes) {
                started = true;
            } else if mask != 0 {
                self.cancel_mask(mask);
                ok = false;
                break;
            }
        }
        if !(ok && started) {
            let mut out = refused(&[FAILED_TO_START]);
            out.extend(writes);
            return out;
        }
        let mut out = vec![ack(c.command, MavResult::MAV_RESULT_ACCEPTED)];
        out.extend(writes);
        out
    }

    /// `_cancel_calibration_mask`.
    fn cancel_mask(&mut self, mask: u8) {
        for (p, cal) in (0u8..).zip(self.cals.iter_mut()) {
            if let Some(cal) = cal.as_mut().filter(|_| mask & (1 << p) != 0) {
                cal.saved = false;
                cal.stop();
            }
        }
    }

    /// `_accept_calibration(p)`.
    fn accept_one(&mut self, p: u8, s: &mut SimState, out: &mut Vec<MavMessage>) -> bool {
        let Some(cal) = self.cals.get_mut(usize::from(p)).and_then(Option::as_mut) else {
            return false;
        };
        if cal.saved || cal.status == MagCalStatus::MAG_CAL_NOT_STARTED {
            return true;
        }
        if cal.status != MagCalStatus::MAG_CAL_SUCCESS {
            return false;
        }
        cal.saved = true;
        save_calibration(p, s, out);
        true
    }

    fn command_accept(
        &mut self,
        c: &COMMAND_LONG_DATA,
        s: &mut SimState,
        now: Instant,
    ) -> Vec<MavMessage> {
        let Some(mask) = mask_param(c.param1) else {
            return vec![ack(c.command, MavResult::MAV_RESULT_FAILED)];
        };
        let mask = if mask == 0 { 0xFF } else { mask };
        let mut writes = Vec::new();
        self.other_gcs_start(s, now, &mut writes);
        let mut ok = true;
        for p in 0..MAX_INSTANCES {
            let present = self.cals.get(usize::from(p)).is_some_and(Option::is_some);
            if mask & (1 << p) == 0 || !present {
                continue;
            }
            if !self.accept_one(p, s, &mut writes) {
                ok = false;
            }
            if let Some(cal) = self.cals.get_mut(usize::from(p)).and_then(Option::as_mut) {
                cal.stop();
            }
        }
        let result = if ok {
            MavResult::MAV_RESULT_ACCEPTED
        } else {
            MavResult::MAV_RESULT_FAILED
        };
        let mut out = vec![ack(c.command, result)];
        out.extend(writes);
        out
    }

    /// Il gancio `restart_mag_cal_before_next_accept`: lo START di un'altra
    /// GCS arrivato almeno un `update` prima dell'ACCEPT, con il suo primo
    /// avanzamento non ancora partito.
    fn other_gcs_start(&mut self, s: &mut SimState, now: Instant, out: &mut Vec<MavMessage>) {
        let mask = std::mem::take(&mut self.hooks().restart_before_accept);
        if mask != 0 {
            // Lo START dell'altra GCS assegna autosave e riavvio automatico
            // (`_start_calibration_mask`): qui retry, autosave e riavvio a 0.
            self.autosave = false;
            self.autoreboot = false;
        }
        for p in (0..MAX_INSTANCES).filter(|p| mask & (1 << p) != 0) {
            if self.start_one(p, false, Duration::ZERO, s, now, out) {
                if let Some(cal) = self.cals.get_mut(usize::from(p)).and_then(Option::as_mut) {
                    if let Some(st) = cal.requested.take() {
                        cal.set_status(st, now);
                    }
                }
            }
        }
    }

    fn command_cancel(&mut self, c: &COMMAND_LONG_DATA) -> Vec<MavMessage> {
        let Some(mask) = mask_param(c.param1) else {
            return vec![ack(c.command, MavResult::MAV_RESULT_FAILED)];
        };
        self.cancel_mask(if mask == 0 { 0xFF } else { mask });
        vec![ack(c.command, MavResult::MAV_RESULT_ACCEPTED)]
    }

    /// `cal_update`: autosave e riavvio automatico.
    fn cal_update(&mut self, s: &mut SimState, now: Instant, out: &mut Vec<MavMessage>) {
        if self.autosave {
            for p in 0..MAX_INSTANCES {
                let success = self
                    .cals
                    .get(usize::from(p))
                    .and_then(Option::as_ref)
                    .is_some_and(|c| c.status == MagCalStatus::MAG_CAL_SUCCESS && !c.saved);
                if success {
                    self.accept_one(p, s, out);
                }
            }
        }
        if self.calibrating() {
            self.has_run = true;
            return;
        }
        let present: Vec<&Calibrator> = self.cals.iter().flatten().collect();
        let all_success = !present.is_empty()
            && present
                .iter()
                .all(|c| c.status == MagCalStatus::MAG_CAL_SUCCESS);
        if all_success && self.autoreboot && self.has_run && self.reboot_at.is_none() {
            self.reboot_at = Some(now + AUTOREBOOT_WAIT);
        }
    }

    /// I motivi di `compass_checks` che dipendono dalla calibrazione, al posto
    /// giusto fra i testi del banco (dopo quelli degli accelerometri).
    fn sync_prearm(&self, s: &mut SimState) {
        s.prearm.retain(|t| *t != CAL_RUNNING && *t != CAL_REBOOT);
        let reason = if self.calibrating() {
            CAL_RUNNING
        } else if self.requires_reboot {
            CAL_REBOOT
        } else {
            return;
        };
        let at = s
            .prearm
            .iter()
            .position(|t| *t != ACCEL_NEEDED && *t != ACCEL_REBOOT)
            .unwrap_or(s.prearm.len());
        s.prearm.insert(at, reason);
    }
}

/// `param1` di un comando della bussola: la maschera, `None` fuori da 0–255.
fn mask_param(p: f32) -> Option<u8> {
    (0.0..=255.0).contains(&p).then_some(p as u8)
}

fn ack(command: MavCmd, result: MavResult) -> MavMessage {
    MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
        command,
        result,
        ..COMMAND_ACK_DATA::DEFAULT
    })
}

/// `set_and_save` di un parametro che la scheda ha, annunciato
/// (`save_sync`).
fn write(s: &mut SimState, name: &str, value: f32, out: &mut Vec<MavMessage>) {
    if s.params.iter().any(|(n, _)| n == name) {
        set_param(&mut s.params, name, value);
        let count = u16::try_from(s.params.len()).unwrap_or(u16::MAX);
        out.push(notify(name, value, count));
    }
}

/// La scrittura di `_accept_calibration` per la priorità `p`, nell'istanza
/// dietro la priorità, nell'ordine dei salvataggi della scheda.
fn save_calibration(p: u8, s: &mut SimState, out: &mut Vec<MavMessage>) {
    let empty = BTreeMap::new();
    let lookup = s.lookup(&empty);
    let Some(CompassSlot {
        dev_id,
        instance: Some(instance),
        ..
    }) = compass_slots(&lookup).into_iter().find(|c| c.priority == p)
    else {
        return;
    };
    let Some(names) = SAVED_PARAMS.chunks(12).nth(usize::from(instance)) else {
        return;
    };
    let named = |i: usize| names.get(i).copied();
    let mut writes: Vec<(&str, f32)> = Vec::new();
    writes.extend((0..3).filter_map(|i| Some((named(i)?, OFS[i]))));
    writes.extend(named(11).map(|n| (n, dev_id as f32)));
    writes.extend((0..3).filter_map(|i| Some((named(3 + i)?, DIAG[i]))));
    writes.extend((0..3).filter_map(|i| Some((named(6 + i)?, OFFDIAG[i]))));
    writes.extend(named(9).map(|n| (n, SCALE)));
    for (name, value) in writes {
        write(s, name, value, out);
    }
}

/// La scheda di fabbrica del simulatore ha già la bussola calibrata: i valori
/// che `save_calibration` scrive per la bussola in uso (la priorità 1, istanza
/// 0), cioè l'offset di ferro duro che il finto sottrae al campo (`OFS`), la
/// diagonale, la fuori diagonale e il fattore di scala. `COMPASS_DEV_ID` e la
/// priorità sono già quelli del dump, e `COMPASS_ORIENT` non cambia. L'offset
/// è lo scarto simulato; diagonale, fuori diagonale e scala sono numeri scelti
/// del finto, senza un errore simulato corrispondente, e il campo in telemetria
/// resta quello con lo scarto (come il campo di una bussola vera dopo la
/// correzione, la verità per la pagina).
pub(super) fn calibrate_at_factory(params: &mut Vec<(String, f32)>) {
    let Some(names) = SAVED_PARAMS.chunks(12).next() else {
        return;
    };
    let values = OFS.iter().chain(&DIAG).chain(&OFFDIAG).chain([&SCALE]);
    for (name, value) in names.iter().zip(values) {
        super::put_param(params, name, *value);
    }
}

/// `Rotation` di ArduPilot per valore (0–40), come l'enum del protocollo.
const ROTATIONS: [MavSensorOrientation; 41] = {
    use MavSensorOrientation::*;
    [
        MAV_SENSOR_ROTATION_NONE,
        MAV_SENSOR_ROTATION_YAW_45,
        MAV_SENSOR_ROTATION_YAW_90,
        MAV_SENSOR_ROTATION_YAW_135,
        MAV_SENSOR_ROTATION_YAW_180,
        MAV_SENSOR_ROTATION_YAW_225,
        MAV_SENSOR_ROTATION_YAW_270,
        MAV_SENSOR_ROTATION_YAW_315,
        MAV_SENSOR_ROTATION_ROLL_180,
        MAV_SENSOR_ROTATION_ROLL_180_YAW_45,
        MAV_SENSOR_ROTATION_ROLL_180_YAW_90,
        MAV_SENSOR_ROTATION_ROLL_180_YAW_135,
        MAV_SENSOR_ROTATION_PITCH_180,
        MAV_SENSOR_ROTATION_ROLL_180_YAW_225,
        MAV_SENSOR_ROTATION_ROLL_180_YAW_270,
        MAV_SENSOR_ROTATION_ROLL_180_YAW_315,
        MAV_SENSOR_ROTATION_ROLL_90,
        MAV_SENSOR_ROTATION_ROLL_90_YAW_45,
        MAV_SENSOR_ROTATION_ROLL_90_YAW_90,
        MAV_SENSOR_ROTATION_ROLL_90_YAW_135,
        MAV_SENSOR_ROTATION_ROLL_270,
        MAV_SENSOR_ROTATION_ROLL_270_YAW_45,
        MAV_SENSOR_ROTATION_ROLL_270_YAW_90,
        MAV_SENSOR_ROTATION_ROLL_270_YAW_135,
        MAV_SENSOR_ROTATION_PITCH_90,
        MAV_SENSOR_ROTATION_PITCH_270,
        MAV_SENSOR_ROTATION_PITCH_180_YAW_90,
        MAV_SENSOR_ROTATION_PITCH_180_YAW_270,
        MAV_SENSOR_ROTATION_ROLL_90_PITCH_90,
        MAV_SENSOR_ROTATION_ROLL_180_PITCH_90,
        MAV_SENSOR_ROTATION_ROLL_270_PITCH_90,
        MAV_SENSOR_ROTATION_ROLL_90_PITCH_180,
        MAV_SENSOR_ROTATION_ROLL_270_PITCH_180,
        MAV_SENSOR_ROTATION_ROLL_90_PITCH_270,
        MAV_SENSOR_ROTATION_ROLL_180_PITCH_270,
        MAV_SENSOR_ROTATION_ROLL_270_PITCH_270,
        MAV_SENSOR_ROTATION_ROLL_90_PITCH_180_YAW_90,
        MAV_SENSOR_ROTATION_ROLL_90_YAW_270,
        MAV_SENSOR_ROTATION_ROLL_90_PITCH_68_YAW_293,
        MAV_SENSOR_ROTATION_PITCH_315,
        MAV_SENSOR_ROTATION_ROLL_90_PITCH_315,
    ]
};

/// L'orientamento di partenza e di arrivo del rapporto della priorità `p`
/// (`_start_calibration` con `COMPASS_AUTO_ROT` ≠ 0: una bussola esterna
/// calibra con `COMPASS_ORIENTn`, e una scheda montata come dichiarato
/// ritrova la stessa; una interna, o senza controllo, NONE). Un valore che
/// il protocollo non nomina (CUSTOM e oltre) si dice NONE (vedi i limiti).
fn report_orientation(p: u8, s: &SimState) -> MavSensorOrientation {
    let empty = BTreeMap::new();
    let lookup = s.lookup(&empty);
    let slot = compass_slots(&lookup).into_iter().find(|c| c.priority == p);
    let value = slot
        .filter(|c| c.external == Some(true))
        .and_then(|c| c.instance)
        .filter(|_| auto_rot(s))
        .and_then(|i| {
            SAVED_PARAMS
                .chunks(12)
                .nth(usize::from(i))?
                .get(10)
                .copied()
        })
        .and_then(|name| lookup.value(name));
    value
        .filter(|v| *v >= 0.0)
        .and_then(|v| ROTATIONS.get(v as usize).copied())
        .unwrap_or(MavSensorOrientation::MAV_SENSOR_ROTATION_NONE)
}

/// `compass_checks` su Copter (`AP_Arming.cpp`) e `Compass::configured`
/// (`AP_Compass.cpp`), calcolati dai parametri. `compass_checks` esce subito,
/// senza testi, se la priorità 0 non è usata per l'imbardata
/// (`use_for_yaw(0)`: `COMPASS_USE` 0, o `COMPASS_LEARN` 3). Altrimenti ogni
/// bussola usata (`COMPASS_USE*` non 0, il predefinito è 1) deve essere
/// configurata: senza istanza (il suo `COMPASS_DEV_ID*` non è più quello della
/// priorità) o con gli offset tutti a zero non lo è. `COMPASS_ENABLE` non
/// entra: non verificato, e così si dice il testo (il lato severo).
pub(super) fn compass_not_calibrated(s: &SimState) -> bool {
    let empty = BTreeMap::new();
    let lookup = s.lookup(&empty);
    let slots = compass_slots(&lookup);
    let primary_unused = slots
        .iter()
        .any(|c| c.priority == 0 && c.used == Some(false));
    if primary_unused || lookup.value("COMPASS_LEARN") == Some(3.0) {
        return false;
    }
    slots
        .into_iter()
        .filter(|c| c.used != Some(false))
        .any(|c| {
            let names = c
                .instance
                .and_then(|i| SAVED_PARAMS.chunks(12).nth(usize::from(i)));
            names.is_none_or(|names| {
                names
                    .iter()
                    .take(3)
                    .all(|n| lookup.value(n).is_none_or(|v| v == 0.0))
            })
        })
}

fn progress(p: u8, cal: &Calibrator, cal_mask: u8) -> MavMessage {
    MavMessage::MAG_CAL_PROGRESS(MAG_CAL_PROGRESS_DATA {
        compass_id: p,
        cal_mask,
        cal_status: cal.status,
        attempt: cal.attempt,
        completion_pct: cal.completion_pct(),
        completion_mask: cal.mask,
        ..MAG_CAL_PROGRESS_DATA::DEFAULT
    })
}

/// `COMPASS_AUTO_ROT` ≠ 0: `_check_orientation`, e con lui `calculate_orientation`.
fn auto_rot(s: &SimState) -> bool {
    let empty = BTreeMap::new();
    s.lookup(&empty)
        .value("COMPASS_AUTO_ROT")
        .is_some_and(|r| r != 0.0)
}

fn report(p: u8, cal: &Calibrator, cal_mask: u8, s: &SimState) -> MavMessage {
    let orientation = report_orientation(p, s);
    MavMessage::MAG_CAL_REPORT(MAG_CAL_REPORT_DATA {
        fitness: cal.fitness,
        ofs_x: OFS[0],
        ofs_y: OFS[1],
        ofs_z: OFS[2],
        diag_x: DIAG[0],
        diag_y: DIAG[1],
        diag_z: DIAG[2],
        offdiag_x: OFFDIAG[0],
        offdiag_y: OFFDIAG[1],
        offdiag_z: OFFDIAG[2],
        compass_id: p,
        cal_mask,
        cal_status: cal.status,
        autosaved: u8::from(cal.saved),
        // `_orientation_confidence` si calcola solo con `COMPASS_AUTO_ROT` ≠ 0.
        orientation_confidence: if auto_rot(s) { CONFIDENCE } else { 0.0 },
        old_orientation: orientation,
        new_orientation: orientation,
        scale_factor: SCALE,
    })
}

/// Il campo che la bussola legge adesso (mG): quello vero nel corpo, dal
/// movimento simulato, meno l'offset di ferro duro.
fn raw_field(s: &SimState) -> V3 {
    let field = pose_at(&s.motion, s.t).mag_mgauss();
    let ofs = OFS.map(f64::from);
    sub(field, ofs)
}

impl Responder for MagSim {
    fn handle(
        &mut self,
        m: &MavMessage,
        s: &mut SimState,
        now: Instant,
    ) -> Option<Vec<MavMessage>> {
        let MavMessage::COMMAND_LONG(c) = m else {
            return None;
        };
        let out = match c.command {
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL => {
                // Il messaggio è della telemetria: l'ACK resta quello generico.
                if c.param1 == PROGRESS_ID {
                    self.progress.set(c.param2);
                } else if c.param1 == REPORT_ID {
                    self.report.set(c.param2);
                }
                return None;
            }
            MavCmd::MAV_CMD_DO_START_MAG_CAL => self.command_start(c, s, now),
            MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL => self.command_accept(c, s, now),
            MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL => self.command_cancel(c),
            _ => return None,
        };
        self.sync_prearm(s);
        Some(out)
    }

    fn due(&mut self, s: &mut SimState, now: Instant) -> Vec<MavMessage> {
        let mut out = Vec::new();
        if self.reboot_at.is_some_and(|at| now >= at) {
            self.reboot_at = None;
            // Un riavvio come quello chiesto con il comando: con ESC_CALIBRATION 2 o 3
            // la scheda resta nella calibrazione degli ESC (`motors::boot_pause`).
            s.reboot = Some(super::motors::boot_pause(s));
        }
        if !self.active() {
            self.next_sample = None;
        } else {
            let (period, mut fail) = {
                let h = self.hooks();
                (h.sample, h.fail_next)
            };
            let next = *self.next_sample.get_or_insert(now);
            if now >= next {
                self.next_sample = Some(fixed_step(next, period, now));
                let raw = raw_field(s);
                let before = fail;
                for cal in self.cals.iter_mut().flatten() {
                    cal.update(raw, now, &mut fail, &mut self.rng);
                }
                if fail != before {
                    self.hooks().fail_next = fail;
                }
                // Armata dal pilota o dalla prova motori (`SimState::soft_armed`).
                if !s.soft_armed() {
                    self.cal_update(s, now, &mut out);
                }
            }
        }
        self.sync_prearm(s);
        let mask = self.cal_mask();
        if self.progress.fire(self.progress.period(s), now) {
            for (p, cal) in (0u8..).zip(&self.cals) {
                if let Some(cal) = cal.as_ref().filter(|c| in_progress(c.status)) {
                    out.push(progress(p, cal, mask));
                }
            }
        }
        if self.report.fire(self.report.period(s), now) {
            for (p, cal) in (0u8..).zip(&self.cals) {
                let final_state = |c: &&Calibrator| {
                    !in_progress(c.status) && c.status != MagCalStatus::MAG_CAL_NOT_STARTED
                };
                if let Some(cal) = cal.as_ref().filter(final_state) {
                    out.push(report(p, cal, mask, s));
                }
            }
        }
        out
    }

    fn next_due(&self) -> Option<Instant> {
        let any = |f: fn(MagCalStatus) -> bool| self.cals.iter().flatten().any(|c| f(c.status));
        let finished = |st| !in_progress(st) && st != MagCalStatus::MAG_CAL_NOT_STARTED;
        [
            self.active().then_some(self.next_sample).flatten(),
            self.reboot_at,
            any(in_progress).then_some(self.progress.next).flatten(),
            any(finished).then_some(self.report.next).flatten(),
        ]
        .into_iter()
        .flatten()
        .min()
    }

    /// La sessione è in RAM: si perde, con gli intervalli chiesti e il
    /// bisogno del riavvio. I parametri scritti restano.
    fn reboot(&mut self, s: &mut SimState) {
        let hooks = self.hooks.clone();
        *self = MagSim::new(hooks);
        s.prearm.retain(|t| *t != CAL_RUNNING && *t != CAL_REBOOT);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::geodesic::covered_count;
    use crate::sim::{bench_params, simulator_params, SimMotion};

    // Il risponditore con istanti virtuali: nessun thread, nessun orologio
    // vero. Campioni ogni 10 ms, un giro ogni 10 ms.

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    const TUMBLE: SimMotion = SimMotion::Tumble { speed: 10.0 };

    fn command(command: MavCmd, params: [f32; 7]) -> MavMessage {
        let [param1, param2, param3, param4, param5, param6, param7] = params;
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1,
            param2,
            param3,
            param4,
            param5,
            param6,
            param7,
            command,
            ..COMMAND_LONG_DATA::DEFAULT
        })
    }

    /// START della maschera, con retry, autosave, ritardo (s) e riavvio.
    fn start(mask: f32, retry: f32, autosave: f32, delay: f32, reboot: f32) -> MavMessage {
        command(
            MavCmd::MAV_CMD_DO_START_MAG_CAL,
            [mask, retry, autosave, delay, reboot, 0.0, 0.0],
        )
    }

    fn accept(mask: f32) -> MavMessage {
        command(
            MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL,
            [mask, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    fn cancel(mask: f32) -> MavMessage {
        command(
            MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL,
            [mask, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    fn interval(id: f32, us: f32) -> MavMessage {
        command(
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
            [id, us, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Due bussole: la priorità 1 su una seconda bussola, nell'istanza 1.
    fn two_compasses() -> Vec<(String, f32)> {
        let mut params = bench_params();
        for (n, v) in [
            ("COMPASS_DEV_ID2", 1_000_001.0),
            ("COMPASS_PRIO2_ID", 1_000_001.0),
        ] {
            set_param(&mut params, n, v);
        }
        params
    }

    struct Board {
        sim: MagSim,
        s: SimState,
        t0: Instant,
        hooks: SharedMagHooks,
    }

    impl Board {
        /// I parametri del banco, `motion`, campioni ogni 10 ms.
        fn new(motion: SimMotion) -> Board {
            Self::with_params(bench_params(), motion)
        }

        fn with_params(params: Vec<(String, f32)>, motion: SimMotion) -> Board {
            let hooks = Arc::new(Mutex::new(MagHooks {
                sample: ms(10),
                ..MagHooks::default()
            }));
            let mut s = SimState::new(params);
            s.motion = motion;
            Board {
                sim: MagSim::new(hooks.clone()),
                s,
                t0: Instant::now(),
                hooks,
            }
        }

        fn hooks(&self) -> std::sync::MutexGuard<'_, MagHooks> {
            self.hooks.lock().unwrap_or_else(PoisonError::into_inner)
        }

        fn at(&mut self, at: u64) -> Instant {
            self.s.t = at as f64 / 1000.0;
            self.t0 + ms(at)
        }

        fn handle(&mut self, at: u64, m: &MavMessage) -> Vec<MavMessage> {
            let now = self.at(at);
            self.sim
                .handle(m, &mut self.s, now)
                .expect("comando della bussola")
        }

        /// SET_MESSAGE_INTERVAL: è della telemetria, il risponditore lo legge
        /// e non risponde.
        fn set_interval(&mut self, at: u64, id: f32, us: f32) {
            let now = self.at(at);
            assert!(self
                .sim
                .handle(&interval(id, us), &mut self.s, now)
                .is_none());
        }

        /// Un giro ogni 10 ms da `from` incluso a `to` escluso.
        fn run(&mut self, from: u64, to: u64) -> Vec<(u64, MavMessage)> {
            let mut out = Vec::new();
            for at in (from..to).step_by(10) {
                let now = self.at(at);
                out.extend(self.sim.due(&mut self.s, now).into_iter().map(|m| (at, m)));
            }
            out
        }

        fn cal(&self, p: usize) -> &Calibrator {
            self.sim.cals[p].as_ref().expect("calibratore")
        }

        fn param(&self, name: &str) -> Option<f32> {
            self.s
                .params
                .iter()
                .find_map(|(n, v)| (n == name).then_some(*v))
        }

        /// Gira finché la priorità `p` non ha uno stato finale: l'istante.
        fn until_final(&mut self, p: usize, from: u64) -> u64 {
            let mut at = from;
            while in_progress(self.cal(p).status) || self.cal(p).requested.is_some() {
                self.run(at, at + 10);
                at += 10;
                assert!(at < from + 120_000, "calibrazione senza fine");
            }
            at
        }

        /// Gira finché la priorità `p` non ha `NUM_SAMPLES` campioni:
        /// l'istante del giro che ha preso l'ultimo.
        fn until_full(&mut self, p: usize, from: u64) -> u64 {
            let mut at = from;
            while self.cal(p).samples.len() < NUM_SAMPLES {
                self.run(at, at + 10);
                at += 10;
                assert!(at < from + 120_000, "campioni senza fine");
            }
            at - 10
        }
    }

    fn result(out: &[MavMessage]) -> Option<MavResult> {
        out.iter().find_map(|m| match m {
            MavMessage::COMMAND_ACK(a) => Some(a.result),
            _ => None,
        })
    }

    fn written(out: &[MavMessage]) -> Vec<String> {
        out.iter()
            .filter_map(|m| match m {
                MavMessage::PARAM_VALUE(p) => p.param_id.to_str().ok().map(str::to_string),
                _ => None,
            })
            .collect()
    }

    fn statuses(out: &[(u64, MavMessage)]) -> Vec<(u64, MagCalStatus)> {
        out.iter()
            .filter_map(|(at, m)| match m {
                MavMessage::MAG_CAL_PROGRESS(p) => Some((*at, p.cal_status)),
                _ => None,
            })
            .collect()
    }

    fn reports(out: &[(u64, MavMessage)]) -> Vec<u64> {
        out.iter()
            .filter_map(|(at, m)| matches!(m, MavMessage::MAG_CAL_REPORT(_)).then_some(*at))
            .collect()
    }

    #[test]
    fn the_sample_distance_follows_the_radius() {
        // θ ≈ 6,3°: 200 mG prima del fit, il campo del banco (WMM2025) dopo.
        assert!((min_distance(200.0) - 21.98).abs() < 0.05);
        // La distanza è proporzionale al raggio: 0,1099 mG per mG di campo.
        let field = bench_field_mgauss();
        assert!((min_distance(field) - field * min_distance(1.0)).abs() < 1e-9);
        let theta = 2.0 * (min_distance(1.0) / 2.0).asin();
        assert!((theta.to_degrees() - 6.30).abs() < 0.01);
    }

    #[test]
    fn start_waits_its_delay_then_runs_at_the_first_sample() {
        let mut b = Board::new(TUMBLE);
        let out = b.handle(0, &start(1.0, 0.0, 0.0, 2.0, 0.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        // La richiesta è differita: il calibratore è ancora fermo.
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_NOT_STARTED);
        let seen = statuses(&b.run(0, 2500));
        assert!(seen
            .iter()
            .filter(|(at, _)| *at < 2000)
            .all(|(_, s)| *s == MagCalStatus::MAG_CAL_WAITING_TO_START));
        let first_run = seen
            .iter()
            .find(|(_, s)| *s == MagCalStatus::MAG_CAL_RUNNING_STEP_ONE)
            .map(|(at, _)| *at);
        assert!(first_run.is_some_and(|at| at >= 2000), "{seen:?}");
        // Di default due al secondo (`MAV1_EXTRA3` 2).
        assert_eq!(seen.len(), 5);
    }

    #[test]
    fn a_second_start_while_collecting_does_not_restart() {
        let mut b = Board::new(TUMBLE);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        b.run(0, 500);
        let n = b.cal(0).samples.len();
        assert!(n > 10);
        let out = b.handle(500, &start(1.0, 0.0, 0.0, 4.0, 0.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        b.run(500, 520);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_RUNNING_STEP_ONE);
        assert!(b.cal(0).samples.len() >= n);
    }

    #[test]
    fn step_two_waits_the_fit_thins_and_ends_after_its_fit() {
        let mut b = Board::new(TUMBLE);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let full = b.until_full(0, 0);
        let step_one_mask = covered_count(&b.cal(0).mask);
        assert_eq!(b.cal(0).completion_pct(), 33);
        // Il fit del passo uno dura almeno 10 ms: al giro dopo, non prima.
        b.run(full + 10, full + 20);
        let cal = b.cal(0);
        assert_eq!(cal.status, MagCalStatus::MAG_CAL_RUNNING_STEP_TWO);
        assert!(cal.thinned > 0 && cal.samples.len() == NUM_SAMPLES - cal.thinned);
        // Lo sfoltimento rifà la maschera dai campioni rimasti.
        assert!(covered_count(&cal.mask) <= step_one_mask);
        let n = cal.samples.len() as f32;
        let t = cal.thinned as f32;
        let want = (33.3 + 65.7 * ((n - t) / (300.0 - t))) as u8;
        assert_eq!(cal.completion_pct(), want);
        let full = b.until_full(0, full + 20);
        b.run(full + 10, full + 40);
        // 35 passi di `update`: non prima di 35 ms.
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_RUNNING_STEP_TWO);
        b.run(full + 40, full + 50);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_SUCCESS);
        assert_eq!(b.cal(0).fitness, FITNESS);
    }

    #[test]
    fn progress_only_while_calibrating_and_reports_only_at_the_end() {
        let mut b = Board::new(TUMBLE);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        let sent = b.run(end, end + 3000);
        assert!(statuses(&sent).is_empty());
        // A 2 Hz, finché qualcuno non lo ferma.
        assert_eq!(reports(&sent).len(), 6);
    }

    #[test]
    fn stop_is_applied_at_the_next_sample() {
        let mut b = Board::new(TUMBLE);
        // L'avanzamento a ogni giro, i campioni ogni 100 ms.
        b.set_interval(0, 191.0, 10_000.0);
        b.hooks().sample = ms(100);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        b.run(0, 1010);
        // Il campione di 1000 ms è passato: CANCEL a 1010.
        let out = b.handle(1010, &cancel(1.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_RUNNING_STEP_ONE);
        // Fino al campione di 1100 ms gli avanzamenti dicono ancora «in corso».
        let seen = statuses(&b.run(1010, 1500));
        assert!(
            !seen.is_empty() && seen.iter().all(|(at, _)| *at < 1100),
            "{seen:?}"
        );
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_NOT_STARTED);
    }

    #[test]
    fn accept_stops_the_reports() {
        let mut b = Board::new(TUMBLE);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        let out = b.handle(end, &accept(1.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert!(reports(&b.run(end, end + 2000)).is_empty());
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_NOT_STARTED);
    }

    #[test]
    fn accept_writes_the_instance_behind_the_priority() {
        // Priorità 0 sulla bussola dell'istanza 1 (esterna), priorità 1
        // sull'istanza 0 (interna).
        let mut params = bench_params();
        for (n, v) in [
            ("COMPASS_DEV_ID2", 1_000_001.0),
            ("COMPASS_PRIO1_ID", 1_000_001.0),
            ("COMPASS_PRIO2_ID", 658_953.0),
            ("COMPASS_EXTERNAL", 0.0),
            ("COMPASS_EXTERN2", 1.0),
        ] {
            set_param(&mut params, n, v);
        }
        let mut b = Board::with_params(params, TUMBLE);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        let out = b.handle(end, &accept(1.0));
        assert_eq!(
            written(&out),
            [
                "COMPASS_OFS2_X",
                "COMPASS_OFS2_Y",
                "COMPASS_OFS2_Z",
                "COMPASS_DEV_ID2",
                "COMPASS_DIA2_X",
                "COMPASS_DIA2_Y",
                "COMPASS_DIA2_Z",
                "COMPASS_ODI2_X",
                "COMPASS_ODI2_Y",
                "COMPASS_ODI2_Z",
                "COMPASS_SCALE2",
            ]
        );
        assert_eq!(b.param("COMPASS_OFS2_X"), Some(62.0));
        assert_eq!(b.param("COMPASS_OFS_X"), Some(0.0));
        // L'ACK parte prima degli annunci.
        assert!(matches!(out.first(), Some(MavMessage::COMMAND_ACK(_))));
    }

    #[test]
    fn an_internal_compass_keeps_its_orientation() {
        let mut params = bench_params();
        set_param(&mut params, "COMPASS_EXTERNAL", 0.0);
        let mut b = Board::with_params(params, TUMBLE);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        let names = written(&b.handle(end, &accept(1.0)));
        assert!(names.contains(&"COMPASS_SCALE".to_string()));
        assert!(!names.contains(&"COMPASS_ORIENT".to_string()));
    }

    #[test]
    fn accept_failed_with_one_compass_saved() {
        let mut b = Board::with_params(two_compasses(), TUMBLE);
        b.hooks().fail_next = Some(MagCalStatus::MAG_CAL_FAILED_DIAG_SCALING);
        b.handle(0, &start(3.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0).max(b.until_final(1, 0));
        // Il gancio prende il primo che finisce: le due bussole hanno gli
        // stessi campioni e finiscono nello stesso giro, prima la priorità 0.
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_FAILED_DIAG_SCALING);
        assert_eq!(b.cal(1).status, MagCalStatus::MAG_CAL_SUCCESS);
        let out = b.handle(end, &accept(3.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_FAILED));
        let names = written(&out);
        assert!(names.contains(&"COMPASS_OFS2_X".to_string()));
        assert!(!names.contains(&"COMPASS_OFS_X".to_string()));
        b.run(end, end + 20);
        assert!(b
            .sim
            .cals
            .iter()
            .flatten()
            .all(|c| c.status == MagCalStatus::MAG_CAL_NOT_STARTED));
    }

    #[test]
    fn another_gcs_start_before_accept_fails_it() {
        let mut b = Board::with_params(two_compasses(), TUMBLE);
        b.handle(0, &start(3.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0).max(b.until_final(1, 0));
        b.hooks().restart_before_accept = 2;
        let out = b.handle(end, &accept(3.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_FAILED));
        let names = written(&out);
        assert!(names.contains(&"COMPASS_OFS_X".to_string()));
        assert!(!names.contains(&"COMPASS_OFS2_X".to_string()));
        assert_eq!(b.hooks().restart_before_accept, 0);
    }

    #[test]
    fn retry_holds_the_failure_500_ms_then_tries_again() {
        let mut b = Board::new(TUMBLE);
        b.hooks().fail_next = Some(MagCalStatus::MAG_CAL_FAILED);
        b.handle(0, &start(1.0, 1.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_FAILED);
        b.run(end, end + 480);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_FAILED);
        b.run(end + 480, end + 520);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_RUNNING_STEP_ONE);
        assert_eq!(b.cal(0).attempt, 2);
    }

    #[test]
    fn autosave_saves_and_autoreboot_reboots_a_second_later() {
        let mut b = Board::new(TUMBLE);
        b.handle(0, &start(1.0, 0.0, 1.0, 0.0, 1.0));
        let end = b.until_final(0, 0);
        assert!(b.cal(0).saved);
        assert_eq!(b.param("COMPASS_OFS_X"), Some(62.0));
        b.run(end, end + 980);
        assert_eq!(b.s.reboot, None);
        b.run(end + 980, end + 1010);
        assert_eq!(b.s.reboot, Some(crate::sim::REBOOT_PAUSE));
    }

    /// Unione dei task 17 e 20: il riavvio dopo la bussola è un riavvio come quello del
    /// comando, e con ESC_CALIBRATION 3 la scheda resta nella calibrazione degli ESC.
    /// Vista fallire con `REBOOT_PAUSE` fisso.
    #[test]
    fn the_autoreboot_enters_the_esc_calibration_like_any_reboot() {
        let mut b = Board::new(TUMBLE);
        set_param(&mut b.s.params, "ESC_CALIBRATION", 3.0);
        b.handle(0, &start(1.0, 0.0, 1.0, 0.0, 1.0));
        let end = b.until_final(0, 0);
        b.run(end, end + 1010);
        assert_eq!(b.s.reboot, Some(crate::sim::ESC_BLIND));
    }

    /// Unione dei task 17 e 20: la scheda armata dalla prova motori
    /// (`SimState::test_armed`, `hal.util->get_soft_armed()`) rifiuta l'avvio e non
    /// salva, come armata dal pilota. Vista fallire con `s.copter.armed`.
    #[test]
    fn the_motor_test_arms_the_board_for_the_compass_too() {
        let mut b = Board::new(TUMBLE);
        b.s.test_armed = true;
        let out = b.handle(0, &start(1.0, 0.0, 1.0, 0.0, 0.0));
        assert!(out.iter().any(|m| matches!(m, MavMessage::STATUSTEXT(t)
            if t.text.to_str().is_ok_and(|x| x == DISARM_TO_CAL))));
        b.s.test_armed = false;
        b.handle(0, &start(1.0, 0.0, 1.0, 0.0, 0.0));
        b.run(0, 200);
        b.s.test_armed = true;
        let end = b.until_final(0, 200);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_SUCCESS);
        assert!(!b.cal(0).saved);
        b.s.test_armed = false;
        b.run(end, end + 20);
        assert!(b.cal(0).saved);
    }

    #[test]
    fn prearm_texts_follow_the_calibration() {
        let mut b = Board::new(TUMBLE);
        assert!(b.s.prearm_texts().contains(&COMPASS_NEEDED));
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        b.run(0, 20);
        let texts = b.s.prearm_texts();
        assert!(texts.contains(&CAL_RUNNING) && !texts.contains(&COMPASS_NEEDED));
        // Dopo il CANCEL: niente salvato, ma il riavvio serve lo stesso.
        b.handle(20, &cancel(1.0));
        b.run(20, 40);
        let texts = b.s.prearm_texts();
        assert!(texts.contains(&CAL_REBOOT) && !texts.contains(&CAL_RUNNING));
        assert!(!texts.contains(&COMPASS_NEEDED));
        b.sim.reboot(&mut b.s);
        assert!(b.s.prearm_texts().contains(&COMPASS_NEEDED));
        // Salvato e ripartito: il motivo del banco non c'è più.
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        b.handle(end, &accept(1.0));
        b.sim.reboot(&mut b.s);
        let texts = b.s.prearm_texts();
        assert!(![COMPASS_NEEDED, CAL_RUNNING, CAL_REBOOT]
            .iter()
            .any(|t| texts.contains(t)));
    }

    #[test]
    fn an_armed_board_keeps_collecting_but_does_not_autosave() {
        let mut b = Board::new(TUMBLE);
        b.handle(0, &start(1.0, 0.0, 1.0, 0.0, 0.0));
        b.run(0, 200);
        let n = b.cal(0).samples.len();
        b.s.copter.armed = true;
        b.run(200, 1200);
        // `update` di ogni calibratore non guarda l'armamento.
        assert!(b.cal(0).samples.len() > n);
        let end = b.until_final(0, 1200);
        // Solo `cal_update` (autosave, riavvio) ritorna da armata.
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_SUCCESS);
        assert!(!b.cal(0).saved);
        b.s.copter.armed = false;
        b.run(end, end + 20);
        assert!(b.cal(0).saved);
    }

    #[test]
    fn compass_not_calibrated_follows_every_used_compass() {
        let mut b = Board::with_params(two_compasses(), TUMBLE);
        b.handle(0, &start(3.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0).max(b.until_final(1, 0));
        // Salva solo la priorità 1: l'altra bussola usata resta senza offset.
        let out = b.handle(end, &accept(2.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        b.sim.reboot(&mut b.s);
        assert!(b.s.prearm_texts().contains(&COMPASS_NEEDED));
        // Salvata anche la priorità 0: ogni bussola usata è configurata.
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        b.handle(end, &accept(1.0));
        b.sim.reboot(&mut b.s);
        assert!(!b.s.prearm_texts().contains(&COMPASS_NEEDED));
    }

    /// La bussola di fabbrica del simulatore ha già i valori che il calibratore
    /// salva: configurata alla prima lettura, e rifare la calibrazione dà gli
    /// stessi numeri (il finto sottrae `OFS` al campo, e `OFS` è quello salvato).
    #[test]
    fn the_factory_compass_is_calibrated_and_can_be_calibrated_again() {
        let fresh = Board::with_params(simulator_params(), TUMBLE);
        assert!(!compass_not_calibrated(&fresh.s));
        assert!(compass_not_calibrated(&Board::new(TUMBLE).s));
        for (name, want) in SAVED_PARAMS.iter().zip(OFS.iter().chain(&DIAG)) {
            assert_eq!(fresh.param(name), Some(*want), "{name}");
        }
        let mut b = Board::with_params(simulator_params(), TUMBLE);
        let before = b.s.params.clone();
        b.handle(0, &start(1.0, 0.0, 1.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_SUCCESS);
        b.handle(end, &accept(1.0));
        assert_eq!(b.s.params, before);
        b.sim.reboot(&mut b.s);
        assert!(!b.s.prearm_texts().contains(&COMPASS_NEEDED));
    }

    #[test]
    fn an_unused_compass_does_not_need_calibrating() {
        let mut params = two_compasses();
        set_param(&mut params, "COMPASS_USE2", 0.0);
        let mut b = Board::with_params(params, TUMBLE);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        b.handle(end, &accept(1.0));
        b.sim.reboot(&mut b.s);
        assert!(!b.s.prearm_texts().contains(&COMPASS_NEEDED));
    }

    #[test]
    fn an_unchanged_orientation_is_reported_and_never_written() {
        // Esterna, `COMPASS_AUTO_ROT` 2, `COMPASS_ORIENT` 8: la scheda
        // calibra con quell'orientamento e ritrova lo stesso.
        let mut params = bench_params();
        set_param(&mut params, "COMPASS_ORIENT", 8.0);
        let mut b = Board::with_params(params, TUMBLE);
        b.set_interval(0, 192.0, 10_000.0);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        let seen = b.run(end, end + 100);
        let report = seen
            .iter()
            .find_map(|(_, m)| match m {
                MavMessage::MAG_CAL_REPORT(r) => Some(r),
                _ => None,
            })
            .expect("un rapporto");
        assert_eq!(
            report.old_orientation,
            MavSensorOrientation::MAV_SENSOR_ROTATION_ROLL_180
        );
        assert_eq!(report.new_orientation, report.old_orientation);
        let names = written(&b.handle(end + 100, &accept(1.0)));
        assert!(names.contains(&"COMPASS_OFS_X".to_string()));
        assert!(!names.contains(&"COMPASS_ORIENT".to_string()));
        assert_eq!(b.param("COMPASS_ORIENT"), Some(8.0));
    }

    #[test]
    fn a_refused_start_says_only_what_the_board_says() {
        let mut b = Board::new(TUMBLE);
        let texts = |out: &[MavMessage]| -> Vec<String> {
            out.iter()
                .filter_map(|m| match m {
                    MavMessage::STATUSTEXT(t) => t.text.to_str().ok().map(str::to_string),
                    _ => None,
                })
                .collect()
        };
        // `param1` fuori da 0–255: nessun testo.
        for bad in [-1.0, 256.0] {
            assert!(texts(&b.handle(0, &start(bad, 0.0, 0.0, 0.0, 0.0))).is_empty());
        }
        // Da armata: solo «Disarm to allow compass calibration».
        b.s.copter.armed = true;
        let out = b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        assert_eq!(texts(&out), [DISARM_TO_CAL]);
        b.s.copter.armed = false;
        // Una priorità che non parte: il testo di «failed to start».
        let out = b.handle(0, &start(2.0, 0.0, 0.0, 0.0, 0.0));
        assert_eq!(texts(&out), [FAILED_TO_START]);
    }

    #[test]
    fn set_message_interval_follows_the_board() {
        let mut r = Rate::new();
        r.set(-1.0);
        assert_eq!(r.interval, Interval::Off);
        // Un altro valore negativo è rifiutato e l'intervallo resta.
        r.set(-5.0);
        assert_eq!(r.interval, Interval::Off);
        r.set(100_000.0);
        assert_eq!(r.interval, Interval::Every(ms(100)));
        r.set(-2.0);
        assert_eq!(r.interval, Interval::Every(ms(100)));
        // Un valore con la virgola si tronca prima (`(int32_t)param2`): −1,5
        // è −1 e spegne, −0,5 è 0 e torna al flusso.
        r.set(-1.5);
        assert_eq!(r.interval, Interval::Off);
        r.set(-0.5);
        assert_eq!(r.interval, Interval::Stream);
        r.set(100_000.0);
        // Sotto il millisecondo diventa 1 ms; 0 è il ritmo del flusso.
        r.set(500.0);
        assert_eq!(r.interval, Interval::Every(ms(1)));
        r.set(0.0);
        assert_eq!(r.interval, Interval::Stream);
    }

    #[test]
    fn a_start_during_the_retry_pause_waits_its_delay() {
        let mut b = Board::new(TUMBLE);
        b.hooks().fail_next = Some(MagCalStatus::MAG_CAL_FAILED);
        b.handle(0, &start(1.0, 1.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        // Il retry scade proprio nel giro in cui arriva lo START con ritardo.
        b.run(end, end + 490);
        b.handle(end + 490, &start(1.0, 1.0, 0.0, 2.0, 0.0));
        b.run(end + 490, end + 1500);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_WAITING_TO_START);
        assert_eq!(b.cal(0).attempt, 1);
        b.run(end + 1500, end + 2600);
        assert_eq!(b.cal(0).status, MagCalStatus::MAG_CAL_RUNNING_STEP_ONE);
        assert_eq!(b.cal(0).attempt, 1);
    }

    #[test]
    fn a_used_compass_the_board_cannot_configure_stays_not_calibrated() {
        // Calibrata e salvata: configurata.
        let mut b = Board::new(TUMBLE);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        let end = b.until_final(0, 0);
        b.handle(end, &accept(1.0));
        b.sim.reboot(&mut b.s);
        assert!(!b.s.prearm_texts().contains(&COMPASS_NEEDED));
        // Il `COMPASS_DEV_ID` non è più quello della priorità: niente istanza,
        // `Compass::configured` ritorna falso.
        set_param(&mut b.s.params, "COMPASS_DEV_ID", 12_345.0);
        assert!(b.s.prearm_texts().contains(&COMPASS_NEEDED));
        // `COMPASS_USE` mancante: il predefinito è 1, la bussola è usata.
        let mut b = Board::new(TUMBLE);
        b.s.params.retain(|(n, _)| n != "COMPASS_USE");
        assert!(b.s.prearm_texts().contains(&COMPASS_NEEDED));
    }

    #[test]
    fn compass_checks_leave_early_without_the_primary_for_yaw() {
        // `COMPASS_LEARN` 3: `use_for_yaw(0)` è falso, nessun «not calibrated».
        let mut b = Board::with_params(two_compasses(), TUMBLE);
        assert!(b.s.prearm_texts().contains(&COMPASS_NEEDED));
        set_param(&mut b.s.params, "COMPASS_LEARN", 3.0);
        assert!(!b.s.prearm_texts().contains(&COMPASS_NEEDED));
        // La priorità 0 non usata: lo stesso, anche per l'altra bussola.
        let mut b = Board::with_params(two_compasses(), TUMBLE);
        set_param(&mut b.s.params, "COMPASS_USE", 0.0);
        assert!(!b.s.prearm_texts().contains(&COMPASS_NEEDED));
    }

    #[test]
    fn the_orientation_confidence_exists_only_with_auto_rot() {
        let confidence = |auto_rot: f32| {
            let mut params = bench_params();
            set_param(&mut params, "COMPASS_AUTO_ROT", auto_rot);
            let mut b = Board::with_params(params, TUMBLE);
            b.set_interval(0, 192.0, 10_000.0);
            b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
            let end = b.until_final(0, 0);
            b.run(end, end + 100)
                .into_iter()
                .find_map(|(_, m)| match m {
                    MavMessage::MAG_CAL_REPORT(r) => Some(r.orientation_confidence),
                    _ => None,
                })
                .expect("un rapporto")
        };
        assert_eq!(confidence(2.0), CONFIDENCE);
        assert_eq!(confidence(0.0), 0.0);
    }

    #[test]
    fn a_nan_mask_starts_every_compass_as_the_board_does() {
        let mut b = Board::new(TUMBLE);
        let out = b.handle(0, &start(f32::NAN, 0.0, 0.0, 0.0, 0.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert!(b.sim.cals[0].is_some());
    }

    #[test]
    fn another_gcs_start_resets_autosave_and_autoreboot() {
        let mut b = Board::with_params(two_compasses(), TUMBLE);
        b.handle(0, &start(3.0, 0.0, 1.0, 0.0, 1.0));
        b.run(0, 50);
        assert!(b.sim.autosave && b.sim.autoreboot);
        b.hooks().restart_before_accept = 2;
        b.handle(50, &accept(3.0));
        assert!(!b.sim.autosave && !b.sim.autoreboot);
    }

    #[test]
    fn mask_zero_starts_every_usable_compass_and_bad_params_fail() {
        let mut b = Board::new(TUMBLE);
        let out = b.handle(0, &start(0.0, 0.0, 0.0, 0.0, 0.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(written(&out), ["COMPASS_LEARN"]);
        assert!(b.sim.cals[1].is_none());
        for bad in [-1.0, 256.0, f32::NAN] {
            if !bad.is_nan() {
                let out = b.handle(0, &start(bad, 0.0, 0.0, 0.0, 0.0));
                assert_eq!(result(&out), Some(MavResult::MAV_RESULT_FAILED));
            }
            let out = b.handle(0, &accept(bad));
            assert_eq!(result(&out), Some(MavResult::MAV_RESULT_FAILED));
            let out = b.handle(0, &cancel(bad));
            assert_eq!(result(&out), Some(MavResult::MAV_RESULT_FAILED));
        }
        // Una bussola non usata non parte: FAILED.
        set_param(&mut b.s.params, "COMPASS_USE", 0.0);
        b.sim.reboot(&mut b.s);
        let out = b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        assert_eq!(result(&out), Some(MavResult::MAV_RESULT_FAILED));
    }

    #[test]
    fn reboot_forgets_the_session_and_the_intervals() {
        let mut b = Board::new(TUMBLE);
        b.set_interval(0, 191.0, -1.0);
        b.handle(0, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        assert!(statuses(&b.run(0, 1000)).is_empty());
        b.sim.reboot(&mut b.s);
        assert!(b.sim.cals.iter().all(Option::is_none));
        assert!(b.sim.next_due().is_none());
        b.handle(1000, &start(1.0, 0.0, 0.0, 0.0, 0.0));
        assert_eq!(statuses(&b.run(1000, 2000)).len(), 2);
    }
}
