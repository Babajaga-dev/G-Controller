//! La scheda «Prova al banco» della pagina del joypad (task 25): i requisiti con il loro
//! stato, i nove passi con il passo corrente aperto, i dati dal vivo e, alla fine, «Salva
//! la prova superata». Passi e criteri sono del nucleo (`gc_core::pilot::bench` e
//! `BenchRun`): qui si mostrano e si guidano, con un giudizio solo.
//!
//! La scheda non arma, non manda comandi e non fa girare i motori da sola: ogni azione è un
//! gesto esplicito dell'utente, e i pulsanti che fanno hanno la guardia dei clic. La prova
//! legge la cronologia del runtime (`PilotStatus::timeline`) con il suo numero e il fuoco
//! della finestra a ogni fotogramma della pagina del joypad, anche con un'altra scheda
//! davanti ([`BenchTab::follow`]); durante la prova la pagina chiede il ridisegno anche
//! senza fuoco (ridotta a icona i fotogrammi si fermano e il passo 8 non si chiude).
//!
//! La prova vale per il joypad, la configurazione e la scheda fissati all'avvio
//! (`BenchIdentity`): un cambio a metà la fa ricominciare dal passo 1, e il salvataggio
//! porta quelli fissati al runtime, che rifiuta se adesso sono altri. Con il joypad finto o
//! con il simulatore la prova si fa ma non si salva, e la scheda lo dice prima di cominciare.
//! Una prova salvata che torna indietro (una voce della cronologia arrivata in ritardo
//! rimette in dubbio un passo superato) si toglie dal file subito, e la scheda lo dice; se il
//! file non si scrive, la rimozione si ritenta ogni [`WITHDRAW_RETRY`] finché non riesce.
//!
//! Con un'altra pagina davanti ([`BenchTab::watch`]) la prova finita continua a leggere la
//! cronologia, e quella in corso ne tiene le voci in coda per il ritorno sulla pagina del
//! joypad: nessuna voce si perde finché G-Controller disegna fotogrammi.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use eframe::egui::{self, vec2, Color32, Label, Layout, RichText, Sense, Ui};
use gc_core::checks::ParamLookup;
use gc_core::modes::copter_mode_name;
use gc_core::params::Download;
use gc_core::pilot::bench::{
    disarm_can_halve, raw_still, too_noisy_for_bench, BenchObs, BenchSetup, BenchStep, StepVerdict,
    RAW_STILL, STEPS, TOO_NOISY_FOR_BENCH,
};
use gc_core::pilot::bench_run::{BenchIdentity, BenchRun, PassMeta, Pause, AWAY_RUN, RESTARTED};
use gc_core::pilot::config::{ConfigError, PadConfig, PassFacts, StepProgress};
use gc_core::pilot::runtime::{
    PilotHandle, PilotStatus, ARM_OVERRIDDEN, NO_SDL_MAPPING, PILOT_STARTING,
};
use gc_core::pilot::safety::{ArmedEntry, BENCH_ARM_REFUSED};
use gc_core::pilot::shaping::AttitudeDead;
use gc_core::pilot::{
    Action, Activation, ButtonMap, DriveMode, FlightMode, Gesture, Intent, PadHealth, PadStyle,
    ARMED_FRESH, SEND_PERIOD,
};
use gc_core::text::it_num;

use super::activation::{self, Activator, Step};
use super::drawing::label_in;
use super::flight::{command_lines, health_look, NOTICES_SHOWN};
use super::ui::{self as jui, Columns};
use super::JoypadView;
use crate::banner::ClickGuard;
use crate::calib_ui::{self, TagKind};
use crate::fmt::MISSING;
use crate::pages::PageCx;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, CHIP_HEIGHT, PANEL_GAP};

/// I pulsanti della scheda.
pub const START: &str = "Inizia la prova";
/// Il requisito dell'attivazione con il joypad attivato per il volo: «Inizia la prova» fa da
/// sé «Disattiva» e «Attiva per la prova», con gli stessi blocchi e la stessa conferma.
pub const FLIGHT_SWITCHES: &str =
    "attivato per il volo: «Inizia la prova» lo passa da solo alla prova";
pub const RESTART: &str = "Ricomincia dal passo 1";
pub const RESTART_QUESTION: &str = "Ricominciare dal passo 1? I passi superati si rifanno, \
     anche quelli salvati; i tentativi scartati e falliti restano nei conti, con il tentativo in corso fra gli scartati.";
pub const RESTART_YES: &str = "Sì, ricomincia";
/// Rifà solo il passo corrente, fallito o fermo; i passi già superati restano.
pub const RETRY: &str = "Ripeti solo questo passo";
/// Il dettaglio di un passo «Da fare» durante la prova: un clic lo fa adesso, fuori
/// dall'ordine (il passo 2, per esempio, si fa solo all'aperto).
pub const CHOOSE_STEP: &str = "clic per fare adesso questo passo";
pub const SAVE: &str = "Salva la prova superata";
/// I passi superati non si sono salvati: G-Controller ritenta da solo.
pub const STEPS_NOT_SAVED: &str = "I passi superati non sono salvati, G-Controller ritenta da solo";

/// I passi superati ripresi dal file all'avvio della prova, a parole.
pub fn resumed_words(n: usize) -> String {
    let what = if n == 1 {
        "1 passo già superato".to_owned()
    } else {
        format!("{n} passi già superati")
    };
    format!("Ripresi {what} con questo joypad e questa configurazione")
}
pub const ACTIVATE: &str = "Attiva per la prova";
pub const ACTIVATE_QUESTION: &str = "Attivare il joypad per la prova con l'effetto scritto sopra?";
pub const ACTIVATE_YES: &str = "Sì, attiva per la prova";
pub const CANCEL: &str = "Annulla";
pub const DEACTIVATE: &str = "Disattiva";
pub const PROPS_OFF: &str = "Ho tolto le eliche";
/// I pulsanti di prova dei passi 2, 5, 6 e 7.
pub const TRY_ARM: &str = "Prova l'armamento";
pub const STOP_STREAM: &str = "Ferma l'invio";
pub const STALL_READER: &str = "Blocca la lettura";
pub const MUTE_ALL: &str = "Silenzia tutto";

/// Il passo fermo durante uno scarico dei parametri, e la sua ripresa.
pub const DOWNLOADING: &str =
    "Scarico dei parametri in corso: nessun passo parte (RC_CHANNELS rallenta a un quarto)";
pub const AFTER_DOWNLOAD: &str = "Ripeti il passo: lo scarico dei parametri è finito";
/// Perché i pulsanti di prova sono spenti senza il joypad attivato per la prova.
pub const NOT_ACTIVE: &str = "Il joypad non è attivato per la prova";
/// Il passo fermo con il joypad non più attivato per la prova, e la sua ripresa.
pub const NOT_ACTIVE_RUN: &str =
    "Il joypad non è più attivato per la prova: riattivalo per la prova, il passo ricomincia";
pub const ACTIVE_AGAIN: &str = "Ripeti il passo: il joypad è di nuovo attivato per la prova";
/// Perché i pulsanti di prova sono spenti senza la casella delle eliche.
pub const PROPS_ON: &str = "Conferma prima che le eliche sono tolte";
/// La prova salvata tolta dal file perché un passo superato è tornato in dubbio.
pub const WITHDRAWN: &str = "Un passo superato è tornato in dubbio dopo il salvataggio (una \
     voce della cronologia è arrivata in ritardo): la prova non vale";
/// Il joypad finto o il simulatore: la prova si fa ma non si salva.
pub const NOT_SAVED: &str = "Joypad finto o simulatore: la prova si può fare ma non si salva";

/// Il titolo che apre le istruzioni lunghe del passo, con le soglie e i tempi.
pub const THRESHOLDS: &str = "Soglie e tempi";

/// Le chiavi della guardia dei pulsanti che fanno.
const KEY_ACTIVATE: &str = "banco-attiva";
const KEY_ACTIVATE_YES: &str = "banco-attiva-sì";
const KEY_DEACTIVATE: &str = "banco-disattiva";
const KEY_STEP: &str = "banco-passo";
const KEY_SAVE: &str = "banco-salva";
const KEY_PROPS: &str = "banco-eliche";
/// Durante la prova il ridisegno si chiede anche senza fuoco, ogni tanto.
const REPAINT: Duration = Duration::from_millis(50);
/// Ogni quanto si ritenta di togliere dal file una prova smentita, finché non riesce (n4-3
/// della ri-revisione 4 del task 25): un blocco momentaneo del file (antivirus,
/// sincronizzazione) si risolve da solo senza martellare il disco.
pub const WITHDRAW_RETRY: Duration = Duration::from_secs(5);
/// Fin dove la prova in corso tiene in coda le voci della cronologia con un'altra pagina
/// davanti (n4-1 della ri-revisione 4 del task 25): oltre, la coda si butta e al ritorno la
/// prova ricomincia dal passo 1, perché una voce buttata poteva smentire un passo superato.
pub const BACKLOG_SPAN: Duration = Duration::from_secs(300);

/// Perché la prova è ricominciata dal passo 1 dopo una coda buttata (`BACKLOG_SPAN`).
pub fn backlog_lost_words() -> String {
    format!(
        "{RESTARTED}: con la pagina del joypad non a schermo per più di {} min durante la prova, le \
         voci della cronologia da riguardare erano troppe",
        BACKLOG_SPAN.as_secs() / 60
    )
}

/// Le voci della cronologia con il loro numero.
fn numbered(s: &PilotStatus) -> impl Iterator<Item = (u64, &BenchObs)> {
    (first_seq(s)..).zip(s.timeline.iter())
}

/// Il numero della prima voce della cronologia, o di quella che verrà con la cronologia vuota.
fn first_seq(s: &PilotStatus) -> u64 {
    s.timeline_seq.saturating_sub(s.timeline.len() as u64)
}

/// Le uscite della scheda verso il runtime del pilota.
pub trait BenchControls {
    fn send(&self, i: Intent);
    fn record_bench_pass(
        &self,
        facts: PassFacts,
        tested: &BenchIdentity,
    ) -> Result<(), ConfigError>;
    fn withdraw_bench_pass(&self, tested: &BenchIdentity) -> Result<bool, ConfigError>;
    fn record_bench_steps(
        &self,
        progress: StepProgress,
        tested: &BenchIdentity,
    ) -> Result<(), ConfigError>;
    fn bench_steps(&self, tested: &BenchIdentity) -> Result<Option<StepProgress>, ConfigError>;
}

impl BenchControls for PilotHandle {
    fn send(&self, i: Intent) {
        PilotHandle::send(self, i);
    }
    fn record_bench_pass(
        &self,
        facts: PassFacts,
        tested: &BenchIdentity,
    ) -> Result<(), ConfigError> {
        PilotHandle::record_bench_pass(self, facts, tested)
    }
    fn withdraw_bench_pass(&self, tested: &BenchIdentity) -> Result<bool, ConfigError> {
        PilotHandle::withdraw_bench_pass(self, tested)
    }
    fn record_bench_steps(
        &self,
        progress: StepProgress,
        tested: &BenchIdentity,
    ) -> Result<(), ConfigError> {
        PilotHandle::record_bench_steps(self, progress, tested)
    }
    fn bench_steps(&self, tested: &BenchIdentity) -> Result<Option<StepProgress>, ConfigError> {
        PilotHandle::bench_steps(self, tested)
    }
}

/// Quello che la scheda legge in un giro oltre allo stato del pilota: i parametri della
/// scheda, lo scarico, i dati della prova salvata, l'ora e il fuoco del fotogramma.
#[derive(Debug, Clone)]
pub struct BenchFacts {
    /// `DISARM_DELAY` letto, in secondi.
    pub disarm_delay: Option<f32>,
    /// La scheda può dimezzare `DISARM_DELAY` (`disarm_can_halve`, dai sedici `RCn_OPTION`
    /// letti e dalle funzioni ausiliarie del joypad).
    pub disarm_halves: bool,
    /// `ARMING_RUDDER` letto.
    pub arming_rudder: Option<f32>,
    /// Uno scarico dei parametri è in corso.
    pub downloading: bool,
    /// La scheda per i fatti della prova: «MAV_SYSID 1 · ArduCopter …».
    pub board: String,
    /// La versione di SDL, o «finto» con il joypad finto.
    pub sdl_version: String,
    /// L'ora del fotogramma.
    pub now: Instant,
    /// La finestra ha il fuoco.
    pub focused: bool,
    /// Il joypad, la configurazione e la scheda per cui varrebbe la prova adesso
    /// (`PilotHandle::bench_identity`), o perché non si sa.
    pub identity: Result<BenchIdentity, String>,
    /// Il joypad finto o il collegamento al simulatore: la prova non si salva.
    pub not_saved: bool,
}

impl BenchFacts {
    pub fn read(ui: &Ui, cx: &PageCx) -> BenchFacts {
        let pad_aux: Vec<u16> = cx.profile.aux.iter().map(|a| a.function).collect();
        let (disarm_delay, disarm_halves, arming_rudder, downloading, sysid) = cx.gcs.read(|g| {
            let options: Vec<Option<f32>> = (1..=16)
                .map(|n| g.params.value(&format!("RC{n}_OPTION")))
                .collect();
            (
                g.params.value("DISARM_DELAY"),
                disarm_can_halve(&options, &pad_aux),
                g.params.value("ARMING_RUDDER"),
                matches!(g.params.state(), Download::Running { .. }),
                g.params.value("MAV_SYSID"),
            )
        });
        let firmware = cx.vehicle.map_or_else(
            || crate::chrome::firmware_text(None, None),
            |v| crate::chrome::firmware_text(v.copter, v.firmware),
        );
        let sysid = sysid
            .filter(|v| v.is_finite() && v.fract() == 0.0)
            .map_or_else(|| MISSING.to_string(), it_num);
        let sdl_version = if cx.fake_pad.is_some() {
            "finto".to_string()
        } else {
            let (a, b, c) = gc_pad::linked_version();
            format!("{a}.{b}.{c}")
        };
        BenchFacts {
            disarm_delay,
            disarm_halves,
            arming_rudder,
            downloading,
            board: format!("MAV_SYSID {sysid} · {firmware}"),
            sdl_version,
            now: cx.now,
            focused: ui.input(|i| i.focused),
            identity: cx
                .pilot
                .bench_identity(cx.pilot_status)
                .map_err(str::to_string),
            not_saved: cx.fake_pad.is_some() || cx.pilot_status.on_simulator,
        }
    }
}

/// Il gesto dell'azione `a` nella mappa, in breve («LB + RB»); «nessun gesto» senza.
pub fn gesture_words(map: Option<&ButtonMap>, a: &Action, style: Option<PadStyle>) -> String {
    let g = map.and_then(|m| {
        m.bindings
            .iter()
            .find(|b| &b.action == a)
            .map(|b| b.gesture)
    });
    let l = |b| label_in(b, style);
    match g {
        None => "nessun gesto".to_string(),
        Some(Gesture::Press(b)) => l(b),
        Some(Gesture::DoublePress(b)) => format!("doppia {}", l(b)),
        Some(Gesture::Hold(b)) => format!("{} tenuto", l(b)),
        Some(Gesture::Combo(a, b)) => crate::fmt::together(&l(a), &l(b)),
    }
}

/// La zona morta interna configurata più bassa delle quattro levette.
pub fn lowest_dead_zone(c: &PadConfig) -> f32 {
    let s = &c.shaping;
    let attitude = match s.attitude_dead() {
        AttitudeDead::Radial(r) => r,
        AttitudeDead::Axial { pitch, roll } => pitch.min(roll),
    };
    attitude.min(s.climb_dead()).min(s.yaw_dead())
}

/// La fotografia per il giudice: canali come letti, `DISARM_DELAY` e `ARMING_RUDDER`
/// letti, il rumore a riposo e la zona morta della calibrazione salvata, i gesti veri.
pub fn bench_setup(s: &PilotStatus, config: Option<&PadConfig>, f: &BenchFacts) -> BenchSetup {
    let style = s
        .snapshot
        .as_ref()
        .and_then(|x| x.pad.as_ref())
        .map(|p| p.style);
    let map = config.map(|c| &c.buttons);
    BenchSetup {
        board: s.board,
        disarm_delay: f
            .disarm_delay
            .filter(|v| v.is_finite() && *v >= 0.0)
            .map(Duration::from_secs_f32),
        disarm_halves: f.disarm_halves,
        arming_rudder: f
            .arming_rudder
            .filter(|v| v.is_finite() && v.fract() == 0.0 && v.abs() < 1e6)
            .map(|v| v as i32),
        rest_noise: config.and_then(|c| c.shaping.rest_noise),
        dead_zone: config.map(lowest_dead_zone),
        arm_gesture: gesture_words(map, &Action::ArmDisarm, style),
        kill_gesture: gesture_words(map, &Action::Kill, style),
    }
}

/// Lo stato di un requisito.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReqState {
    Ok,
    Fail,
    Warn,
    Info,
}

/// Un requisito della prova con il suo stato e il dettaglio; `blocks`: senza, la prova
/// non parte.
#[derive(Debug, Clone, PartialEq)]
pub struct Req {
    pub label: &'static str,
    pub state: ReqState,
    pub detail: String,
    pub blocks: bool,
}

impl Req {
    fn new(label: &'static str, ok: bool, detail: String) -> Req {
        Req {
            label,
            state: if ok { ReqState::Ok } else { ReqState::Fail },
            detail,
            blocks: true,
        }
    }
}

/// I requisiti della prova, nell'ordine in cui si mostrano.
pub fn requirements(v: &JoypadView, setup: &BenchSetup, f: &BenchFacts) -> Vec<Req> {
    let s = v.status;
    let mut out = Vec::new();
    // Cancello e joypad vivo.
    let failing = s.gate.iter().find(|g| !g.ok);
    let gate = match (s.gate.is_empty(), failing) {
        (true, _) => (false, PILOT_STARTING.to_string()),
        (false, Some(g)) => (
            false,
            format!("{}: letto {}, richiesto {}", g.id, g.read, g.want),
        ),
        (false, None) if s.health != PadHealth::Alive => {
            (false, format!("joypad «{}»", health_look_word(s.health)))
        }
        (false, None) => (true, "cancello superato, joypad vivo".to_string()),
    };
    out.push(Req::new(
        "Cancello dei parametri e joypad vivo",
        gate.0,
        format!(
            "{}. Il cancello vuole anche il bit 14 di RC_OPTIONS spento: se la scheda scrive \
             «RC overrides cleared by pilot input» la prova fallisce con quel testo.",
            gate.1
        ),
    ));
    // Mappa di SDL.
    let mapping = if s.bench_blockers.iter().any(|b| b == NO_SDL_MAPPING) {
        (false, NO_SDL_MAPPING.to_string())
    } else if v.selected.is_none() {
        (false, "Nessun joypad scelto".to_string())
    } else {
        (true, "presente".to_string())
    };
    out.push(Req::new("Mappa di SDL del joypad", mapping.0, mapping.1));
    // Per che cosa vale la prova: si fissa all'avvio.
    out.push(match &f.identity {
        Ok(id) => Req::new(
            "Joypad e scheda riconosciuti",
            true,
            format!(
                "la prova vale per questo joypad, la sua configurazione di adesso e la scheda \
                 (sistema {}): un cambio durante la prova la fa ricominciare dal passo 1",
                id.board.system
            ),
        ),
        Err(why) => Req::new("Joypad e scheda riconosciuti", false, why.clone()),
    });
    out.push(if f.not_saved {
        Req {
            label: "Joypad vero e scheda vera",
            state: ReqState::Warn,
            detail: NOT_SAVED.to_string(),
            blocks: false,
        }
    } else {
        Req::new(
            "Joypad vero e scheda vera",
            true,
            "la prova superata si può salvare".to_string(),
        )
    });
    // DISARM_DELAY.
    let delay = match setup.disarm_delay {
        None => (
            false,
            "non letto: i passi 3, 6 e 9 non sono verificabili".to_string(),
        ),
        Some(d) if d.is_zero() => (
            true,
            "0 letto: la scheda non si disarma da sola e resta senza disarmo automatico (non \
             è il valore consigliato); i passi 3, 6 e 9 non hanno un limite dall'armamento"
                .to_string(),
        ),
        Some(d) if setup.disarm_halves => (
            true,
            format!(
                "{} s letto: i passi 3 e 6 si fanno subito dopo l'armamento e il passo 9 in due \
                 armamenti; il limite di ciascuno è nelle istruzioni del passo",
                it_num(d.as_secs_f32())
            ),
        ),
        Some(d) => (
            true,
            format!(
                "{} s letto: con la salita al centro la scheda non si disarma da sola, e i \
                 passi 3, 6 e 9 non hanno un limite dall'armamento",
                it_num(d.as_secs_f32())
            ),
        ),
    };
    out.push(Req::new(
        "DISARM_DELAY letto dalla scheda",
        delay.0,
        delay.1,
    ));
    // Rumore a riposo della calibrazione.
    out.push(match setup.rest_noise {
        None => Req {
            label: "Rumore a riposo della calibrazione",
            state: ReqState::Info,
            detail: format!(
                "joypad non calibrato: il passo 4 usa la soglia fissa {} (scelta della \
                 procedura)",
                it_num(RAW_STILL)
            ),
            blocks: false,
        },
        Some(n) if too_noisy_for_bench(n) => Req {
            label: "Rumore a riposo della calibrazione",
            state: ReqState::Warn,
            detail: format!("rumore misurato {}: {TOO_NOISY_FOR_BENCH}", it_num(n)),
            blocks: false,
        },
        Some(n) => Req {
            label: "Rumore a riposo della calibrazione",
            state: ReqState::Ok,
            detail: format!(
                "rumore misurato {}: la soglia del passo 4 è {} (scelta della procedura)",
                it_num(n),
                it_num(raw_still(Some(n)))
            ),
            blocks: false,
        },
    });
    out.push(Req {
        label: "Nessun'altra stazione di terra collegata",
        state: ReqState::Info,
        detail: "da controllare a mano: durante la prova nessun'altra stazione di terra è \
                 collegata alla scheda. G-Controller scarta le risposte indirizzate a un'altra \
                 stazione, ma non distingue una stazione con i suoi stessi numeri (255/190, \
                 quelli di fabbrica di Mission Planner) né una risposta in MAVLink 1, che non \
                 dice a chi è indirizzata: un loro disarmo sembrerebbe quello di G-Controller"
            .to_string(),
        blocks: false,
    });
    // ARMING_RUDDER.
    let rudder = match setup.arming_rudder {
        None => (false, "non letto: non verificato".to_string()),
        Some(0) => (true, "0 letto dalla scheda".to_string()),
        Some(x) => (
            false,
            format!(
                "{x} letto: la prova vuole 0 (con ARMING_RUDDER l'imbardata arma e disarma la \
                 scheda)"
            ),
        ),
    };
    out.push(Req::new("ARMING_RUDDER = 0", rudder.0, rudder.1));
    out.push(Req::new(
        "Eliche tolte",
        s.props_off,
        if s.props_off {
            "confermato".to_string()
        } else {
            format!("conferma con la casella «{PROPS_OFF}»")
        },
    ));
    const ACTIVE: &str = "Joypad attivato per la prova";
    out.push(match s.activation {
        Some(Activation::Bench) => Req::new(ACTIVE, true, "attivato per la prova".to_string()),
        // Il passaggio lo fa «Inizia la prova» (`BenchTab::start`): non blocca la partenza,
        // salvo i motivi per cui il passaggio adesso non si fa.
        Some(Activation::Flight) => match activation::switch_blocker(s, Activation::Bench) {
            Some(why) => Req::new(ACTIVE, false, why),
            None => Req {
                label: ACTIVE,
                state: ReqState::Info,
                detail: FLIGHT_SWITCHES.to_string(),
                blocks: false,
            },
        },
        None => Req::new(
            ACTIVE,
            false,
            activate_blocker(v).unwrap_or_else(|| format!("premi «{ACTIVATE}»")),
        ),
    });
    out.push(Req::new(
        "Guida Normale",
        s.drive == DriveMode::Normal,
        match s.drive {
            DriveMode::Normal => "Normale".to_string(),
            DriveMode::Cine => {
                "Cine: in Cine le levette non arrivano a fondo corsa, passa a Normale".to_string()
            }
        },
    ));
    out.push(Req::new(
        "Nessuno scarico dei parametri",
        !f.downloading,
        if f.downloading {
            DOWNLOADING.to_string()
        } else {
            "nessuno scarico in corso".to_string()
        },
    ));
    out
}

fn health_look_word(h: PadHealth) -> &'static str {
    match h {
        PadHealth::Alive => "vivo",
        PadHealth::Stale => "lettura ferma",
        PadHealth::Silent => "muto",
        PadHealth::Disconnected => "scollegato",
        PadHealth::Absent => "assente",
    }
}

/// Perché «Attiva per la prova» adesso non varrebbe: quello che pubblica il runtime e, in
/// più, la mappa di SDL vuota che il runtime mette fra i blocchi del banco.
pub fn activate_blocker(v: &JoypadView) -> Option<String> {
    let s = v.status;
    s.bench_activate_blocker.clone().or_else(|| {
        s.bench_blockers
            .iter()
            .find(|b| *b == NO_SDL_MAPPING)
            .cloned()
    })
}

/// Il primo requisito che blocca la partenza, a parole.
pub fn start_blocker(reqs: &[Req]) -> Option<String> {
    reqs.iter()
        .find(|r| r.blocks && r.state == ReqState::Fail)
        .map(|r| format!("{}: {}", r.label, r.detail))
}

/// Il verdetto in attesa `w` senza il perché del passo non pronto `ready`, che la pagina dice
/// già nell'avviso giallo: quello che resta, senza punti e spazi ai bordi; vuoto se non resta
/// niente.
pub fn without_ready(w: &str, ready: &str) -> String {
    w.replace(ready, "")
        .trim_matches(|c: char| c == '.' || c.is_whitespace())
        .to_owned()
}

/// Il pulsante di prova del passo, con il suo intento.
pub fn step_button(step: BenchStep) -> Option<(&'static str, Intent)> {
    match step {
        BenchStep::ArmOffCentre => Some((TRY_ARM, Intent::BenchArmOffCentre)),
        BenchStep::StopStream => Some((STOP_STREAM, Intent::BenchStopStream)),
        BenchStep::StallReader => Some((STALL_READER, Intent::BenchStallReader)),
        BenchStep::MuteAll => Some((MUTE_ALL, Intent::BenchMuteAll)),
        _ => None,
    }
}

/// Perché il pulsante di prova del passo è spento, se lo è: senza l'attivazione per la
/// prova, senza la casella delle eliche, durante uno scarico dei parametri, con il passo
/// fermo (dati persi, PC lento, attivazione persa) o con la condizione del giudice che
/// manca. Il pulsante manda davvero l'intento alla scheda: con il passo che non giudica,
/// nessuno lo vedrebbe (I-2 della revisione del task 25).
pub fn step_blocker(
    s: &PilotStatus,
    f: &BenchFacts,
    held: Option<&str>,
    ready: Option<&str>,
) -> Option<String> {
    if s.activation != Some(Activation::Bench) {
        Some(NOT_ACTIVE.to_string())
    } else if !s.props_off {
        Some(PROPS_ON.to_string())
    } else if f.downloading {
        Some(DOWNLOADING.to_string())
    } else if let Some(h) = held {
        Some(h.to_string())
    } else {
        ready.map(str::to_string)
    }
}

/// La pastiglia di un passo: icona, colore e parola.
fn step_look(t: &Tokens, v: Option<&StepVerdict>) -> (Icon, Color32, &'static str) {
    match v {
        Some(StepVerdict::Passed) => (Icon::Check, t.ok, "Superato"),
        Some(StepVerdict::Failed(_)) => (Icon::Cross, t.bad, "Fallito"),
        Some(StepVerdict::Waiting(_)) => (Icon::Dash, t.tx2, "In corso"),
        None => (Icon::Dash, t.tx2, "Da fare"),
    }
}

fn req_look(t: &Tokens, s: ReqState) -> (Icon, Color32, &'static str) {
    match s {
        ReqState::Ok => (Icon::Check, t.ok, "Ok"),
        ReqState::Fail => (Icon::Cross, t.bad, "Da sistemare"),
        ReqState::Warn => (Icon::Alert, t.warn, "Attenzione"),
        ReqState::Info => (Icon::Dash, t.tx2, "Info"),
    }
}

/// Quello che la colonna principale legge in un giro.
#[derive(Clone, Copy)]
struct Frame<'a> {
    v: &'a JoypadView<'a>,
    f: &'a BenchFacts,
    setup: &'a BenchSetup,
    reqs: &'a [Req],
}

/// La scheda «Prova al banco».
#[derive(Default)]
pub struct BenchTab {
    run: Option<BenchRun>,
    /// La domanda di «Attiva per la prova» con l'effetto che dice.
    activate_ask: Option<ArmedEntry>,
    /// Com'è andato «Salva la prova superata»: la data, o l'errore a parole.
    saved: Option<Result<String, String>>,
    /// La prova salvata tornata in dubbio: com'è andata la sua rimozione dal file, a parole
    /// (n-1 della ri-revisione 2 del task 25).
    withdrawn: Option<Result<String, String>>,
    /// Le rimozioni dal file non riuscite, da ritentare (n4-3 della ri-revisione 4 del task
    /// 25); l'ultima è quella che `withdrawn` racconta.
    retries: Vec<WithdrawRetry>,
    /// Le voci della cronologia lette da `watch` con una prova in corso, con il loro numero,
    /// nell'ordine: la prova le riceve al primo fotogramma della pagina del joypad, prima
    /// della cronologia (n4-1 della ri-revisione 4 del task 25).
    backlog: VecDeque<(u64, BenchObs)>,
    /// La pagina del joypad ha seguito la prova (`advance`) dopo l'ultimo `watch`: lo
    /// consuma `watch` (n7-1 della ri-revisione 7 del task 25). Un `watch` senza il segno
    /// ferma il passo in corso per `Pause::Away`.
    followed: bool,
    /// Le voci in coda coprivano più di `BACKLOG_SPAN` e sono state buttate: al ritorno la
    /// prova ricomincia dal passo 1, ferma per `Pause::Gap` finché non arriva una voce. Si
    /// consuma lì: l'attesa la tiene la prova, come valore.
    backlog_lost: bool,
    /// La domanda di «Ricomincia dal passo 1».
    restart_ask: bool,
    /// Il joypad era attivato per la prova all'ultimo `watch`, che gira a ogni giro anche
    /// fuori dalla pagina (n9-1 della ri-revisione 9 del task 25): con l'attivazione per il
    /// volo una prova lasciata a metà non trattiene l'armamento.
    bench_active: bool,
    /// L'ultimo clic su «Prova l'armamento» del passo 2: gli avvisi del supervisore venuti
    /// dopo che lo riguardano (`arm_try_refusal`) si leggono accanto al pulsante. Si dimentica
    /// fuori dal passo 2, con il pulsante spento (il motivo vero è già accanto) e con «Ripeti
    /// il passo»: un rifiuto vale solo per il tentativo del suo clic.
    arm_try: Option<ArmTry>,
    /// Il passaggio dal volo alla prova di «Inizia la prova» (`activation::Activator`, lo
    /// stesso della scheda Volo).
    activator: Activator,
    /// «Inizia la prova» premuto con il joypad attivato per il volo: la prova parte al primo
    /// giro con il joypad attivato per la prova, se i requisiti sono a posto; si lascia con il
    /// passaggio fermato o finito senza l'attivazione per la prova.
    start_after_switch: bool,
    /// I passi superati che il file tiene per la prova in corso, per titolo: a ogni cambio
    /// dei passi superati della prova si salvano (`sync_steps`), così la prova li riprende
    /// alla riapertura di G-Controller (09/12/2026).
    steps_saved: Vec<String>,
    /// «Ricomincia dal passo 1» chiesto: i passi salvati si tolgono dal file. Senza, una
    /// prova senza passi superati non tocca il file.
    clear_saved: bool,
    /// Il salvataggio dei passi non è riuscito: il perché, e da quando si ritenta.
    steps_failed: Option<(String, Instant)>,
    /// Quanti passi superati la prova ha ripreso dal file all'avvio.
    resumed: usize,
    guard: ClickGuard,
}

/// Un clic su «Prova l'armamento»: gli avvisi del supervisore con un'ora dopo `after` sono
/// venuti dopo il clic. `None`: tutti.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArmTry {
    pub after: Option<Instant>,
}

impl ArmTry {
    /// Il clic fatto a `click` (l'ora del fotogramma, lo stesso orologio degli avvisi), non lo
    /// stato pubblicato, che può essere indietro di un giro. Il giro del pilota che legge
    /// l'intento può aver preso la sua ora poco prima del clic (`now`, poi la coda degli
    /// intenti): il segno sta un `SEND_PERIOD` prima. Un rifiuto di un clic precedente
    /// conterebbe solo con due clic a meno di due giri (40 ms) l'uno dall'altro.
    pub fn at(click: Instant) -> ArmTry {
        ArmTry {
            after: click.checked_sub(SEND_PERIOD),
        }
    }
}

/// Perché «Arma fuori centro» del clic `c` non ha armato, con le parole del supervisore:
/// l'avviso più recente venuto dopo il clic che dice il rifiuto (`BENCH_ARM_REFUSED`, con il
/// motivo) o l'Arm annullato da un comando diretto chiesto dopo (`ARM_OVERRIDDEN`). `None`
/// senza un avviso così: l'Arm è partito, o il supervisore non ha ancora letto il clic.
pub fn arm_try_refusal(s: &PilotStatus, c: ArmTry) -> Option<&str> {
    s.notices
        .iter()
        .rev()
        .take_while(|(at, _)| c.after.is_none_or(|a| *at > a))
        .map(|(_, n)| n.as_str())
        .find(|n| n.starts_with(BENCH_ARM_REFUSED) || n.starts_with(ARM_OVERRIDDEN))
}

/// Una prova smentita che non si è potuta togliere dal file: si ritenta da `next`.
struct WithdrawRetry {
    /// La data della prova salvata, per le parole.
    date: String,
    tested: BenchIdentity,
    next: Instant,
}

impl WithdrawRetry {
    /// La prova di `id`: stesso joypad e stessa impronta (`withdraw_bench_pass` non guarda la
    /// scheda).
    fn is(&self, id: &BenchIdentity) -> bool {
        self.tested.guid == id.guid && self.tested.fingerprint == id.fingerprint
    }
}

impl BenchTab {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx, v: &JoypadView) {
        let f = BenchFacts::read(ui, cx);
        self.draw(ui, cx.tokens, v, &f, cx.pilot);
    }

    /// A ogni giro all'ora `now`, qualunque pagina sia a schermo e anche con la finestra ridotta
    /// a icona (`Joypad::poll`, da `GcApp::logic`: n5-2 della ri-revisione 5 del task 25):
    /// - una prova finita legge le voci nuove della cronologia, così una voce in ritardo che
    ///   riapre un passo superato toglie la prova salvata anche con un'altra pagina davanti,
    ///   prima che esca dalla cronologia (n3-3 della ri-revisione 3 del task 25);
    /// - una prova in corso mette le voci nuove in coda (`backlog`) senza darle al giudice:
    ///   la segue la pagina del joypad (`follow`, `draw`) con il fuoco del fotogramma, e al
    ///   ritorno riceve la coda nell'ordine e con l'ora di ogni voce. Così una voce in ritardo
    ///   arrivata con un'altra pagina davanti rimette in dubbio il passo superato che smentisce
    ///   anche se è già uscita dalla cronologia (n4-1 della ri-revisione 4). eframe chiama
    ///   `logic` prima di ogni `ui`: con la pagina a schermo la coda è quella di un giro, e
    ///   il disegno che segue la dà al giudice come le altre voci. Solo un `watch` senza il
    ///   disegno dopo il `watch` di prima è un'uscita dalla pagina (n7-1 della ri-revisione
    ///   7): il passo in corso si ferma lì per `Pause::Away`, con i conti di quell'istante, e
    ///   al ritorno si rifà (regola dei fermi, giro 9);
    /// - una rimozione dal file non riuscita si ritenta ogni `WITHDRAW_RETRY` (n4-3).
    pub fn watch(&mut self, s: &PilotStatus, ctl: &dyn BenchControls, now: Instant) {
        let followed = std::mem::take(&mut self.followed);
        self.bench_active = s.activation == Some(Activation::Bench);
        self.retry_withdraw(ctl, now);
        match self.run.as_ref().map(BenchRun::current) {
            Some(None) => self.feed_timeline(s, ctl, now),
            Some(Some(_)) => {
                if let Some(run) = self.run.as_mut().filter(|_| !followed) {
                    run.pause(Pause::Away, AWAY_RUN);
                }
                self.hold_back(s);
            }
            None => {}
        }
        self.sync_steps(ctl, now);
    }

    /// Salva i passi superati della prova se sono cambiati dall'ultimo salvataggio: un passo
    /// superato, un passo tornato in dubbio, la prova ricominciata. Se il file non si scrive
    /// (o il runtime rifiuta: joypad finto, simulatore, parametri non ancora letti) si ritenta
    /// ogni `WITHDRAW_RETRY`.
    fn sync_steps(&mut self, ctl: &dyn BenchControls, now: Instant) {
        let Some(run) = self.run.as_ref() else {
            return;
        };
        if self.steps_failed.as_ref().is_some_and(|(_, at)| now < *at) {
            return;
        }
        let progress = run.progress();
        let titles: Vec<String> = progress.passed.iter().map(|p| p.step.clone()).collect();
        // Nessun passo superato toglie quelli salvati solo con «Ricomincia dal passo 1»: una
        // ripartenza automatica (dati persi) non cancella il file (prova al banco del 09/12).
        if titles == self.steps_saved || (titles.is_empty() && !self.clear_saved) {
            return;
        }
        match ctl.record_bench_steps(progress, run.identity()) {
            Ok(()) => {
                self.steps_saved = titles;
                self.steps_failed = None;
                self.clear_saved = false;
            }
            Err(e) => self.steps_failed = Some((e.to_string(), now + WITHDRAW_RETRY)),
        }
    }

    /// La prova appena partita (o ricominciata per un altro joypad o un'altra configurazione)
    /// riprende i passi superati salvati per lei, se ce ne sono e se la prova si salva.
    fn resume_steps(&mut self, f: &BenchFacts, ctl: &dyn BenchControls) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        let saved = if f.not_saved {
            None
        } else {
            ctl.bench_steps(run.identity()).ok().flatten()
        };
        self.resumed = saved.as_ref().map_or(0, |p| run.restore(p));
        self.steps_saved = run.progress().passed.into_iter().map(|p| p.step).collect();
        self.steps_failed = None;
    }

    /// Una prova al banco in corso (non finita) con il joypad attivato per la prova
    /// all'ultimo `watch`: l'armamento non porta alla schermata di volo (`Page::holds_on_arm`,
    /// n8-1 della ri-revisione 8 del task 25). Con il joypad attivato per il volo, o non
    /// attivato, il passo è già fermo (`Pause::Inactive`) e trattenere non salva niente: una
    /// prova lasciata a metà non tiene un armamento di volo lontano dalla sua schermata (n9-1
    /// della ri-revisione 9).
    pub fn holds_on_arm(&self) -> bool {
        self.bench_active && self.run.as_ref().is_some_and(|r| r.current().is_some())
    }

    /// `watch` ha lavoro: una prova (in corso o finita) o una rimozione da ritentare.
    pub fn watching(&self) -> bool {
        self.run.is_some() || !self.retries.is_empty()
    }

    /// Mette in coda le voci della cronologia che la prova in corso non ha ancora, dopo
    /// quelle già in coda. Una coda che copre più di `BACKLOG_SPAN` si butta: la prova
    /// ricomincerà dal passo 1.
    fn hold_back(&mut self, s: &PilotStatus) {
        let Some(run) = self.run.as_ref() else {
            return;
        };
        if self.backlog_lost {
            return;
        }
        let next = self
            .backlog
            .back()
            .map(|(q, _)| q.saturating_add(1))
            .or(run.cursor());
        for (seq, o) in numbered(s) {
            if next.is_none_or(|c| seq >= c) {
                let too_long = self
                    .backlog
                    .front()
                    .is_some_and(|(_, f)| o.at().saturating_duration_since(f.at()) > BACKLOG_SPAN);
                if too_long {
                    self.backlog.clear();
                    self.backlog_lost = true;
                    return;
                }
                self.backlog.push_back((seq, o.clone()));
            }
        }
    }

    /// Ritenta, se è l'ora, le rimozioni dal file non riuscite. Le parole a schermo seguono
    /// l'ultima, se ci sono ancora (una corsa ricominciata non le porta: n3-2).
    fn retry_withdraw(&mut self, ctl: &dyn BenchControls, now: Instant) {
        let last = self.retries.len().saturating_sub(1);
        let mut words = None;
        let mut i = 0;
        self.retries.retain_mut(|r| {
            let this = i;
            i += 1;
            if now < r.next {
                return true;
            }
            let res = ctl.withdraw_bench_pass(&r.tested);
            let failed = res.is_err();
            if this == last {
                words = Some(withdraw_words(&r.date, res));
            }
            r.next = now + WITHDRAW_RETRY;
            failed
        });
        if let Some(w) = words {
            if matches!(self.withdrawn, Some(Err(_))) {
                self.withdrawn = Some(w);
            }
        }
    }

    /// Con un'altra scheda della pagina del joypad davanti, la prova in corso continua a
    /// leggere la cronologia e il fuoco a ogni fotogramma (M-f della revisione del task 25).
    pub fn follow(&mut self, ui: &Ui, cx: &PageCx, v: &JoypadView) {
        if self.run.is_some() {
            let f = BenchFacts::read(ui, cx);
            self.follow_with(ui, v, &f, cx.pilot);
        }
    }

    /// `follow` con i fatti `f` e le uscite `ctl`.
    pub fn follow_with(
        &mut self,
        ui: &Ui,
        v: &JoypadView,
        f: &BenchFacts,
        ctl: &dyn BenchControls,
    ) {
        if self.run.is_none() {
            return;
        }
        let setup = bench_setup(v.status, v.config, f);
        self.advance(v.status, f, &setup, ctl);
        ui.ctx().request_repaint_after(REPAINT);
    }

    /// Il disegno, con i fatti `f` e le uscite `ctl`.
    pub fn draw(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        v: &JoypadView,
        f: &BenchFacts,
        ctl: &dyn BenchControls,
    ) {
        self.guard.begin(ui);
        let setup = bench_setup(v.status, v.config, f);
        self.advance(v.status, f, &setup, ctl);
        let (now, frame) = (ui.input(|i| i.time), ui.ctx().cumulative_frame_nr());
        let mut sink = |i: Intent| ctl.send(i);
        if let Step::Confirm(e) = self.activator.step(v.status, now, frame, &mut sink) {
            // Il secondo passo ha un effetto: la domanda di «Attiva per la prova».
            self.activate_ask = Some(e);
            self.start_after_switch = false;
        }
        let reqs = requirements(v, &setup, f);
        if self.start_after_switch {
            if v.status.activation == Some(Activation::Bench) {
                self.start_after_switch = false;
                if start_blocker(&reqs).is_none() {
                    self.begin(v, f, &setup, ctl);
                }
            } else if !self.activator.pending() {
                self.start_after_switch = false;
            }
        }
        if self.run.is_some() || self.start_after_switch {
            ui.ctx().request_repaint_after(REPAINT);
        }
        let fr = Frame {
            v,
            f,
            setup: &setup,
            reqs: &reqs,
        };
        let cols: Columns = jui::columns(v.width);
        if cols.two {
            let main = (ui.available_width() - cols.side - PANEL_GAP).max(0.0);
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.allocate_ui_with_layout(
                    vec2(main, 0.0),
                    Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_width(main);
                        self.main(ui, t, &fr, ctl);
                    },
                );
                ui.add_space(PANEL_GAP);
                ui.allocate_ui_with_layout(
                    vec2(cols.side, 0.0),
                    Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_width(cols.side);
                        self.live(ui, t, v);
                    },
                );
            });
        } else {
            self.main(ui, t, &fr, ctl);
            ui.add_space(PANEL_GAP);
            self.live(ui, t, v);
        }
    }

    /// La prova in corso legge le voci nuove della cronologia (`feed_timeline`), il fuoco
    /// del fotogramma, lo scarico dei parametri e i parametri della scheda. I fermi non
    /// contati del passo seguono una regola sola (`Pause`, giro 9 del task 25): ogni causa
    /// comincia e finisce per conto suo, come valore, e il passo riparte quando sono finite
    /// tutte; la pagina a schermo finisce l'uscita (`Pause::Away`) e, con una voce oltre il
    /// buco, la coda buttata (`Pause::Gap`).
    fn advance(
        &mut self,
        s: &PilotStatus,
        f: &BenchFacts,
        setup: &BenchSetup,
        ctl: &dyn BenchControls,
    ) {
        self.followed = true;
        self.feed_timeline(s, ctl, f.now);
        let Some(run) = self.run.as_mut() else {
            return;
        };
        run.feed_focus(f.now, f.focused);
        // Un altro joypad, un'altra configurazione o un'altra scheda: dal passo 1 (C-1).
        // Non saperlo adesso (il joypad scollegato dai passi 3 e 6, la scheda da
        // riconfermare) non è un cambio: il salvataggio vuole comunque gli stessi. La corsa
        // nuova non ha salvato niente: il salvataggio e la rimozione di quella di prima non
        // sono suoi (n3-2 della ri-revisione 3 del task 25).
        if f.identity
            .as_ref()
            .is_ok_and(|id| run.check_identity(id, setup))
        {
            self.saved = None;
            self.withdrawn = None;
            self.resume_steps(f, ctl);
        }
        let Some(run) = self.run.as_mut() else {
            return;
        };
        let active = s.activation == Some(Activation::Bench);
        if f.downloading {
            run.pause(Pause::Download, DOWNLOADING);
        }
        if !active {
            // M-c: senza l'attivazione per la prova il passo aspetta; conta solo un tentativo
            // già cominciato, che il fermo interrompe (regola dei fermi, giro 10).
            run.pause(Pause::Inactive, NOT_ACTIVE_RUN);
        }
        if !f.downloading && active {
            run.set_setup(setup.clone());
        }
        if !f.downloading {
            run.resume(Pause::Download, AFTER_DOWNLOAD);
        }
        if active {
            run.resume(Pause::Inactive, ACTIVE_AGAIN);
        }
        run.resume(Pause::Away, AWAY_RUN);
        if run.paused(Pause::Gap) {
            run.resume(Pause::Gap, &backlog_lost_words());
        }
    }

    /// La prova legge le voci in coda (`backlog`) e poi quelle nuove della cronologia. Dopo
    /// un'uscita dalla pagina il passo in corso è fermo (`Pause::Away`) e le riceve fermo, in
    /// un tempo lineare (n4-1 e n7-1); altrimenti la coda è quella di un giro, con la pagina
    /// a schermo, e va al giudice come la cronologia.
    /// Una prova finita che una voce in ritardo riporta indietro, se era salvata, si toglie
    /// dal file (`ctl`); se il file non si scrive, si ritenta da `now` + `WITHDRAW_RETRY`.
    fn feed_timeline(&mut self, s: &PilotStatus, ctl: &dyn BenchControls, now: Instant) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        // Le voci buttate potevano smentire un passo superato in questa corsa: dal passo 1, con
        // la cronologia che riprende dalla sua prima voce, tenendo i passi salvati nel file.
        // Le voci buttate e quelle uscite nel
        // frattempo non sono un buco del passo 1 (n5-1), che resta fermo per `Pause::Gap`
        // fino a una voce oltre il buco (n7-2) e poi si apre dopo l'ultima, come dopo
        // «Ripeti solo questo passo» (n6-1).
        if std::mem::take(&mut self.backlog_lost) {
            let (id, setup) = (run.identity().clone(), run.setup().clone());
            run.restart_after_gap(id, setup, backlog_lost_words(), first_seq(s));
            run.seed(&s.timeline_base);
            // I passi già salvati nel file restano: si riprendono come all'avvio, senza
            // istante del superamento, e l'avviso conta quelli ripresi adesso (prova al banco
            // del 09/12: il file svuotato e «Ripresi 2 passi» con tutti i passi da fare).
            let saved = ctl.bench_steps(run.identity()).ok().flatten();
            self.resumed = saved.as_ref().map_or(0, |p| run.restore(p));
        }
        // m-1 della revisione: finché la prova non ha letto una voce della cronologia, lo
        // stato di prima si ridà a ogni giro. Una voce che il runtime ha spostato nella base
        // fra il clic e la prima lettura arriva così lo stesso; le voci più vecchie non
        // sostituiscono quelle tenute (`BenchRun::seed`).
        if run.cursor().is_none() {
            run.seed(&s.timeline_base);
        }
        let finished = run.current().is_none();
        for (seq, o) in self.backlog.drain(..) {
            run.feed(seq, &o);
        }
        for (seq, o) in numbered(s) {
            if run.cursor().is_none_or(|c| seq >= c) {
                run.feed(seq, o);
            }
        }
        // n-1: una voce in ritardo ha riaperto un passo superato della prova finita. La prova
        // già salvata non vale più: si toglie dal file prima di qualunque altra cosa.
        if finished && run.current().is_some() {
            if let Some(Ok(date)) = self.saved.take() {
                let tested = run.identity().clone();
                let r = ctl.withdraw_bench_pass(&tested);
                self.retries.retain(|x| !x.is(&tested));
                if r.is_err() {
                    self.retries.push(WithdrawRetry {
                        date: date.clone(),
                        tested,
                        next: now + WITHDRAW_RETRY,
                    });
                }
                self.withdrawn = Some(withdraw_words(&date, r));
            }
        }
    }

    /// La colonna principale: requisiti, passi e salvataggio.
    fn main(&mut self, ui: &mut Ui, t: &Tokens, fr: &Frame, ctl: &dyn BenchControls) {
        let Frame { v, f, reqs, .. } = *fr;
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        widgets::titled_panel(
            ui,
            t,
            "Requisiti",
            "prima di cominciare, e per tutta la prova",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    let column = req_column(ui, t);
                    for r in reqs {
                        let (icon, color, word) = req_look(t, r.state);
                        chip_row(ui, t, column, (icon, color, word), r.label, &r.detail);
                    }
                    self.controls(ui, t, v, ctl);
                    guide(ui, t, v);
                    self.start(ui, t, fr, ctl);
                });
            },
        );
        self.steps(ui, t, v, f, ctl);
        self.save(ui, t, f, ctl);
    }

    /// La casella delle eliche, «Attiva per la prova» e «Disattiva».
    fn controls(&mut self, ui: &mut Ui, t: &Tokens, v: &JoypadView, ctl: &dyn BenchControls) {
        let s = v.status;
        let props = RichText::new(PROPS_OFF)
            .font(Face::Semibold.font(13.0))
            .color(t.tx);
        // La casella dice una cosa che vale per la sicurezza: con la guardia dei clic, perché
        // i testi sopra possono spostarla sotto il puntatore.
        let mut on = s.props_off;
        let r = ui.add(egui::Checkbox::new(&mut on, props));
        if self
            .guard
            .take(ui, KEY_PROPS, r.rect, true, on != s.props_off)
        {
            ctl.send(Intent::ConfirmPropsOff(on));
        }
        let blocker = activate_blocker(v);
        let effect = s.bench_activate_effect.filter(|_| blocker.is_none());
        if self.activate_ask.is_some() && self.activate_ask != effect {
            self.activate_ask = None;
        }
        if let Some(e) = effect {
            widgets::notice(ui, t, t.warn, Icon::Alert, &e.text(), false);
        }
        if let Some(confirmed) = self.activate_ask {
            body(ui, t, ACTIVATE_QUESTION);
            let key = (&mut self.guard, KEY_ACTIVATE_YES);
            if calib_ui::guarded_button(ui, t, key, ACTIVATE_YES, None, true, None) {
                self.activate_ask = None;
                ctl.send(Intent::Activate(Activation::Bench, Some(confirmed)));
            }
            if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                self.activate_ask = None;
            }
        } else {
            let key = (&mut self.guard, KEY_ACTIVATE);
            if calib_ui::guarded_button(ui, t, key, ACTIVATE, None, true, blocker.as_deref()) {
                match effect {
                    Some(e) => self.activate_ask = Some(e),
                    None => ctl.send(Intent::Activate(Activation::Bench, None)),
                }
            }
        }
        let key = (&mut self.guard, KEY_DEACTIVATE);
        let why = s.deactivate_blocker.as_deref();
        if calib_ui::guarded_button(ui, t, key, DEACTIVATE, None, false, why) {
            ctl.send(Intent::Deactivate);
        }
    }

    /// «Inizia la prova» (spento con il primo requisito che manca) o «Ricomincia dal passo
    /// 1». Con il joypad attivato per il volo «Inizia la prova» lo passa prima alla prova
    /// (`Activator::start_switch`) e la prova parte quando il passaggio è finito (`draw`).
    fn start(&mut self, ui: &mut Ui, t: &Tokens, fr: &Frame, ctl: &dyn BenchControls) {
        let Frame { v, f, setup, reqs } = *fr;
        if let Some(run) = self.run.as_mut() {
            // M-a: con la domanda, e i conti dei tentativi restano.
            if self.restart_ask {
                body(ui, t, RESTART_QUESTION);
                if calib_ui::action_button(ui, t, RESTART_YES, None, false, None) {
                    let id = f
                        .identity
                        .clone()
                        .unwrap_or_else(|_| run.identity().clone());
                    run.restart(id, setup.clone(), None);
                    self.restart_ask = false;
                    self.resumed = 0;
                    self.clear_saved = true;
                    self.saved = None;
                    self.withdrawn = None;
                }
                if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                    self.restart_ask = false;
                }
            } else if calib_ui::action_button(ui, t, RESTART, None, false, None) {
                self.restart_ask = true;
            }
            if self.resumed > 0 {
                let text = resumed_words(self.resumed);
                widgets::notice(ui, t, t.ok, Icon::Check, &text, false);
            }
            if let Some((e, _)) = self.steps_failed.as_ref().filter(|_| !f.not_saved) {
                let text = format!("{STEPS_NOT_SAVED}: {e}");
                widgets::notice(ui, t, t.bad, Icon::Cross, &text, false);
            }
        } else {
            if let Some(line) = self.activator.stopped() {
                widgets::notice(ui, t, t.warn, Icon::Alert, &line, false);
            }
            let why = start_blocker(reqs);
            if calib_ui::action_button(ui, t, START, None, true, why.as_deref()) {
                let s = v.status;
                if s.activation == Some(Activation::Flight) {
                    let (now, frame) = (ui.input(|i| i.time), ui.ctx().cumulative_frame_nr());
                    let mut sink = |i: Intent| ctl.send(i);
                    self.activator
                        .start_switch(s, Activation::Bench, now, frame, &mut sink);
                    self.start_after_switch = true;
                } else {
                    self.begin(v, f, setup, ctl);
                }
            }
        }
    }

    /// La prova comincia dal passo 1, o dal primo non superato fra quelli salvati.
    fn begin(
        &mut self,
        v: &JoypadView,
        f: &BenchFacts,
        setup: &BenchSetup,
        ctl: &dyn BenchControls,
    ) {
        if let Ok(id) = &f.identity {
            // Lo stato fermo da oltre la cronologia (guida, salute, levette) la prova lo
            // riceve da qui, prima delle voci della cronologia.
            let mut run = BenchRun::new(f.now, setup.clone(), id.clone());
            run.seed(&v.status.timeline_base);
            self.run = Some(run);
            self.saved = None;
            self.withdrawn = None;
            // Le voci in coda erano della corsa di prima.
            self.backlog.clear();
            self.backlog_lost = false;
            self.resume_steps(f, ctl);
        }
    }

    /// I nove passi con la pastiglia; il passo corrente aperto.
    fn steps(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        v: &JoypadView,
        f: &BenchFacts,
        ctl: &dyn BenchControls,
    ) {
        widgets::titled_panel(
            ui,
            t,
            "Passi",
            "i nove passi della prova, nell'ordine",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    let column = step_column(ui, t);
                    let results = self.run.as_ref().map(BenchRun::results).unwrap_or_default();
                    // A prova in corso, un passo «Da fare» si sceglie con un clic.
                    let running = self.run.as_ref().is_some_and(|r| r.current().is_some());
                    let mut chosen = None;
                    for (i, step) in STEPS.iter().enumerate() {
                        let verdict = results.iter().find(|r| r.0 == *step).map(|r| &r.1);
                        let title = format!("{}. {}", i + 1, step.title());
                        let choosable = running && verdict.is_none();
                        let detail = if choosable { CHOOSE_STEP } else { "" };
                        let row = chip_row(ui, t, column, step_look(t, verdict), &title, detail);
                        if choosable {
                            let row = row.on_hover_cursor(egui::CursorIcon::PointingHand);
                            if row.clicked() {
                                chosen = Some(*step);
                            }
                        }
                        let current = self.run.as_ref().and_then(BenchRun::current);
                        if current == Some(*step) {
                            self.current(ui, t, v, f, *step, ctl);
                        }
                    }
                    if let (Some(step), Some(run)) = (chosen, self.run.as_mut()) {
                        run.select(step);
                        self.arm_try = None;
                    }
                    if self.run.is_none() {
                        note(
                            ui,
                            t,
                            &format!("Premi «{START}» quando i requisiti sono a posto."),
                        );
                    }
                    note(
                        ui,
                        t,
                        &format!(
                            "Durante la prova resta nella pagina del joypad: i passi si giudicano \
                             qui. Quello che arriva mentre sei su un'altra pagina si guarda al \
                             ritorno; fuori per più di {} min la prova ricomincia dal passo 1.",
                            BACKLOG_SPAN.as_secs() / 60
                        ),
                    );
                });
            },
        );
    }

    /// Il passo corrente: istruzioni, condizione, pulsante di prova, verdetto, «Ripeti solo
    /// questo passo», misure e tentativi scartati.
    fn current(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        v: &JoypadView,
        f: &BenchFacts,
        step: BenchStep,
        ctl: &dyn BenchControls,
    ) {
        let Some(run) = self.run.as_mut() else {
            return;
        };
        let verdict = run.poll();
        let clock = run.clock();
        let instructions = step.instructions(run.setup());
        // Il passo fermo non riceve più voci: il suo giudice vede la scheda com'era al fermo
        // (prova al banco del 09/12: «Stato della scheda ignoto, ultimo HEARTBEAT 37 s prima»
        // con la scheda armata e viva). Fermo, conta solo il perché del fermo e «Ripeti».
        let held = run.held().map(str::to_string);
        let live = held.is_none();
        let ready = run
            .judge()
            .filter(|_| live)
            .and_then(|j| j.ready(clock).err());
        let ready_action = run
            .judge()
            .filter(|_| live)
            .and_then(|j| j.ready_action(clock));
        // Una valutazione sola per giro: verdetto già dato, tentativi scartati, misure, righe.
        let (retries, measures, rows, notes) = run
            .judge()
            .map(|j| {
                let r = j.report(clock);
                (r.retries, r.measures, r.subs, r.notes)
            })
            .unwrap_or_default();
        let setup = run.setup();
        let pad = v.status.snapshot.as_ref().and_then(|x| x.pad.as_ref());
        let style = pad.map(|p| p.style);
        let style_note = pad.and_then(|p| subs::style_note(&p.name, p.style));
        let label = |b| label_in(b, style);
        let cue = live
            .then(|| {
                cue::cue(&cue::CueInput {
                    step,
                    rows: &rows,
                    notes: &notes,
                    axis_map: v.config.map(|c| &c.shaping.map),
                    buttons: v.config.map(|c| &c.buttons),
                    label: &label,
                    progress: &v.status.progress,
                    ready_action,
                })
            })
            .flatten();
        let mut retry = false;
        let indent = jui::chip_column(ui, t) + 10.0;
        ui.horizontal_top(|ui| {
            ui.add_space(indent);
            ui.vertical(|ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing.y = 8.0;
                if let Some(c) = &cue {
                    subs::figure_block(ui, t, c);
                }
                if let Some(n) = style_note {
                    note(ui, t, n);
                }
                subs::list(ui, t, step, setup, &rows);
                subs::notes(ui, t, step, setup, &notes);
                egui::CollapsingHeader::new(
                    RichText::new(THRESHOLDS)
                        .font(Face::Body.font(13.0))
                        .color(t.tx2),
                )
                .id_salt(("banco-soglie", step as u8))
                .show(ui, |ui| body(ui, t, &instructions));
                if let Some(why) = &ready {
                    widgets::notice(ui, t, t.warn, Icon::Alert, why, false);
                }
                if let Some((label, intent)) = step_button(step) {
                    let blocked = step_blocker(v.status, f, held.as_deref(), ready.as_deref());
                    let key = (&mut self.guard, KEY_STEP);
                    if calib_ui::guarded_button(ui, t, key, label, None, true, blocked.as_deref()) {
                        if step == BenchStep::ArmOffCentre {
                            self.arm_try = Some(ArmTry::at(f.now));
                        }
                        ctl.send(intent);
                    }
                    if blocked.is_some() {
                        self.arm_try = None;
                    }
                }
                if step != BenchStep::ArmOffCentre {
                    self.arm_try = None;
                }
                // Il rifiuto del clic accanto al pulsante, non solo fra gli avvisi del
                // supervisore: senza, il clic rifiutato sembrava non fare nulla.
                if let Some(why) = self.arm_try.and_then(|c| arm_try_refusal(v.status, c)) {
                    widgets::notice(ui, t, t.bad, Icon::Cross, why, false);
                }
                let (tone, glyph, text) = match &verdict {
                    StepVerdict::Passed => (t.ok, Icon::Check, "Superato".to_string()),
                    StepVerdict::Failed(w) => (t.bad, Icon::Cross, format!("Fallito: {w}")),
                    StepVerdict::Waiting(w) => (t.tx2, Icon::Dash, w.clone()),
                };
                // Il perché del passo non pronto è già nell'avviso sopra: non si ripete; resta
                // solo quello che il verdetto dice in più (la nota della riapertura, il
                // tentativo scartato).
                let text = match (&verdict, ready.as_deref()) {
                    (StepVerdict::Waiting(w), Some(r)) => without_ready(w, r),
                    _ => text,
                };
                if !text.is_empty() {
                    widgets::notice(ui, t, tone, glyph, &text, false);
                }
                // Subito sotto il verdetto, in evidenza con il passo fallito: rifà solo questo
                // passo e tiene quelli già superati.
                let failed = matches!(verdict, StepVerdict::Failed(_));
                let no_retry = f.downloading.then_some(DOWNLOADING);
                retry = calib_ui::action_button(ui, t, RETRY, None, failed, no_retry);
                for (what, d) in &measures {
                    pair(ui, t, what, &format!("{} ms", d.as_millis()));
                }
                if !retries.is_empty() {
                    note(ui, t, "Tentativi scartati:");
                    for r in &retries {
                        note(ui, t, &format!("· {r}"));
                    }
                }
            });
        });
        if retry {
            run.retry();
            self.arm_try = None;
        }
    }

    /// Alla fine, «Salva la prova superata» e il suo esito.
    fn save(&mut self, ui: &mut Ui, t: &Tokens, f: &BenchFacts, ctl: &dyn BenchControls) {
        let Some(run) = self.run.as_ref() else {
            return;
        };
        if let Some(w) = &self.withdrawn {
            let (tone, glyph, text) = match w {
                Ok(text) => (t.warn, Icon::Alert, text),
                Err(text) => (t.bad, Icon::Cross, text),
            };
            widgets::titled_panel(
                ui,
                t,
                "Prova salvata",
                "tornata in dubbio",
                |_| {},
                |ui| {
                    widgets::panel_body(ui, 14, |ui| {
                        widgets::notice(ui, t, tone, glyph, text, false);
                    });
                },
            );
        }
        if run.current().is_some() {
            return;
        }
        let date = jui::today();
        let meta = PassMeta {
            date: date.clone(),
            gc_version: env!("CARGO_PKG_VERSION").to_string(),
            sdl_version: f.sdl_version.clone(),
            board: f.board.clone(),
        };
        let facts = run.pass(meta);
        widgets::titled_panel(
            ui,
            t,
            "Prova superata",
            "i nove passi superati",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    for (step, d, fails) in run.attempts() {
                        pair(
                            ui,
                            t,
                            step.title(),
                            &format!("{d} tentativi scartati, {fails} falliti"),
                        );
                    }
                    let key = (&mut self.guard, KEY_SAVE);
                    let blocked = if f.not_saved {
                        Some(NOT_SAVED)
                    } else {
                        facts.is_none().then_some("Mancano dei passi")
                    };
                    if calib_ui::guarded_button(ui, t, key, SAVE, None, true, blocked) {
                        if let Some(facts) = facts.clone() {
                            self.saved = Some(
                                ctl.record_bench_pass(facts, run.identity())
                                    .map(|()| date.clone())
                                    .map_err(|e| e.to_string()),
                            );
                            if matches!(self.saved, Some(Ok(_))) {
                                self.withdrawn = None;
                                // La prova nuova nel file è valida: una rimozione ritentata
                                // della stessa coppia la toglierebbe a torto (n4-3).
                                self.retries.retain(|r| !r.is(run.identity()));
                            }
                        }
                    }
                    match &self.saved {
                        Some(Ok(d)) => widgets::notice(
                            ui,
                            t,
                            t.ok,
                            Icon::Check,
                            &format!("Prova al banco salvata il {d}"),
                            false,
                        ),
                        Some(Err(e)) => widgets::notice(
                            ui,
                            t,
                            t.bad,
                            Icon::Cross,
                            &format!("La prova non è salvata: {e}"),
                            false,
                        ),
                        None => false,
                    };
                });
            },
        );
    }

    /// I dati dal vivo e gli avvisi del supervisore.
    fn live(&self, ui: &mut Ui, t: &Tokens, v: &JoypadView) {
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        let s = v.status;
        widgets::titled_panel(
            ui,
            t,
            "Dal vivo",
            "",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 6.0;
                    ui.horizontal(|ui| {
                        ui.add(Label::new(
                            RichText::new("Joypad:")
                                .font(Face::Body.font(13.0))
                                .color(t.tx2),
                        ));
                        let (icon, color, word) = health_look(t, s.health);
                        widgets::chip(ui, color, icon, word);
                    });
                    for (name, value) in live_rows(v) {
                        pair(ui, t, name, &value);
                    }
                });
            },
        );
        let notices: Vec<String> = s
            .notices
            .iter()
            .rev()
            .take(NOTICES_SHOWN)
            .map(|(_, n)| n.clone())
            .collect();
        widgets::titled_panel(
            ui,
            t,
            "Avvisi del supervisore",
            "",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 6.0;
                    if notices.is_empty() {
                        note(ui, t, "Nessun avviso");
                    }
                    for n in &notices {
                        body(ui, t, n);
                    }
                });
            },
        );
        if let Some(run) = &self.run {
            let lines: Vec<String> = run
                .attempts()
                .into_iter()
                .filter(|(_, d, f)| *d > 0 || *f > 0)
                .map(|(s, d, f)| format!("{}: {d} scartati, {f} falliti", s.title()))
                .collect();
            widgets::titled_panel(
                ui,
                t,
                "Tentativi",
                "scartati e falliti, per passo",
                |_| {},
                |ui| {
                    widgets::panel_body(ui, 14, |ui| {
                        ui.spacing_mut().item_spacing.y = 6.0;
                        if lines.is_empty() {
                            note(ui, t, "Nessun tentativo scartato o fallito");
                        }
                        for l in &lines {
                            body(ui, t, l);
                        }
                    });
                },
            );
        }
    }
}

/// Che cosa dire della prova salvata il `date` e tornata in dubbio, con l'esito della sua
/// rimozione dal file: `Ok` se nel file non resta una prova «superata» di questa corsa.
pub fn withdraw_words(date: &str, r: Result<bool, ConfigError>) -> Result<String, String> {
    match r {
        Ok(true) => Ok(format!(
            "{WITHDRAWN}: la prova salvata il {date} è tolta dal file. Rifai i passi e salvala \
             di nuovo."
        )),
        Ok(false) => Ok(format!(
            "{WITHDRAWN}: la prova salvata il {date} non è più nel file, niente da togliere. \
             Rifai i passi e salvala di nuovo."
        )),
        Err(e) => Err(format!(
            "{WITHDRAWN}, ma la prova salvata il {date} non si è potuta togliere dal file \
             ({e}): finché G-Controller resta aperto non vale, ma il file può dirla ancora \
             superata e al prossimo avvio potrebbe valere di nuovo. G-Controller ritenta da \
             solo ogni \
             {} s. Rifai i passi e salvala di nuovo.",
            WITHDRAW_RETRY.as_secs()
        )),
    }
}

/// Le righe dei dati dal vivo: modo, armamento e `system_status` dell'HEARTBEAT, ultimo
/// STATUSTEXT, ultimo esito di comando, mandato ed eco. Un dato che manca o è vecchio è
/// «—».
pub fn live_rows(v: &JoypadView) -> Vec<(&'static str, String)> {
    let s = v.status;
    let mode = v.mode.map_or_else(
        || MISSING.to_string(),
        |m| copter_mode_name(m).map_or_else(|| format!("modo {m}"), str::to_string),
    );
    let armed = match s.armed {
        Some(true) => "armata",
        Some(false) => "disarmata",
        None => MISSING,
    };
    // L'ultimo HEARTBEAT della cronologia, se non più vecchio di `ARMED_FRESH` rispetto
    // all'ultima voce: CRITICAL è l'unico system_status che la cronologia porta.
    let newest = s.timeline.iter().map(|o| o.at()).max();
    let critical = s
        .timeline
        .iter()
        .rev()
        .find_map(|o| match o {
            gc_core::pilot::bench::BenchObs::Vehicle { at, critical, .. } => Some((*at, *critical)),
            _ => None,
        })
        .filter(|(at, _)| newest.is_some_and(|n| n.saturating_duration_since(*at) <= ARMED_FRESH))
        .map_or(
            MISSING,
            |(_, c)| if c { "CRITICAL" } else { "non CRITICAL" },
        );
    let command = command_lines(s, v.mode)
        .into_iter()
        .next()
        .unwrap_or_else(|| "Nessun comando mandato".to_string());
    let sent = s.sent.map_or_else(
        || MISSING.to_string(),
        |m| format!("x {} · y {} · z {} · r {}", m.x(), m.y(), m.z(), m.r()),
    );
    let echo = s.echo_rc.map_or_else(
        || MISSING.to_string(),
        |c| format!("{} · {} · {} · {} µs", c[0], c[1], c[2], c[3]),
    );
    vec![
        ("Modo", mode),
        ("Scheda", armed.to_string()),
        ("system_status", critical.to_string()),
        (
            "Ultimo messaggio della scheda",
            v.last_text.clone().unwrap_or_else(|| MISSING.to_string()),
        ),
        ("Ultimo comando", command),
        ("Mandato (MANUAL_CONTROL)", sent),
        ("Eco (RC_CHANNELS 1-4)", echo),
    ]
}

/// La guida per AltHold e per armare, con i gesti veri.
fn guide(ui: &mut Ui, t: &Tokens, v: &JoypadView) {
    let style = v
        .status
        .snapshot
        .as_ref()
        .and_then(|x| x.pad.as_ref())
        .map(|p| p.style);
    let map = v.config.map(|c| &c.buttons);
    let alt = gesture_words(map, &Action::Mode(FlightMode::AltHold), style);
    let arm = gesture_words(map, &Action::ArmDisarm, style);
    note(
        ui,
        t,
        &format!(
            "AltHold: {alt}. Armare e disarmare: {arm}, tenuti. I passi 3, 5, 6, 7 e 9 vogliono la \
             scheda armata in AltHold, gli altri disarmata."
        ),
    );
    ui.horizontal_wrapped(|ui| {
        note(ui, t, "Soglie e tempi dei passi:");
        calib_ui::procedure_tag(ui, t, TagKind::Choice);
    });
}

/// La larghezza della colonna delle pastiglie dei requisiti.
fn req_column(ui: &Ui, t: &Tokens) -> f32 {
    [ReqState::Ok, ReqState::Fail, ReqState::Warn, ReqState::Info]
        .into_iter()
        .map(|s| widgets::chip_width(ui, req_look(t, s).2))
        .fold(0.0, f32::max)
}

/// La larghezza della colonna delle pastiglie dei passi.
fn step_column(ui: &Ui, t: &Tokens) -> f32 {
    let failed = StepVerdict::Failed(String::new());
    let waiting = StepVerdict::Waiting(String::new());
    [
        Some(&StepVerdict::Passed),
        Some(&failed),
        Some(&waiting),
        None,
    ]
    .into_iter()
    .map(|v| widgets::chip_width(ui, step_look(t, v).2))
    .fold(0.0, f32::max)
}

/// Una riga: la pastiglia in una colonna fissa, il nome e, se c'è, il dettaglio. La
/// risposta è quella della riga intera, che si può cliccare.
fn chip_row(
    ui: &mut Ui,
    t: &Tokens,
    column: f32,
    (icon, color, word): (Icon, Color32, &str),
    label: &str,
    detail: &str,
) -> egui::Response {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        let (rect, _) = ui.allocate_exact_size(vec2(column, CHIP_HEIGHT), Sense::hover());
        let painter = ui.painter().clone();
        widgets::paint_chip(ui, &painter, rect.left_center(), color, icon, word);
        ui.vertical(|ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 2.0;
            ui.add(
                Label::new(
                    RichText::new(label)
                        .font(Face::Semibold.font(13.0))
                        .color(t.tx),
                )
                .wrap()
                .selectable(false),
            );
            if !detail.is_empty() {
                ui.add(
                    Label::new(
                        RichText::new(detail)
                            .font(Face::Body.font(12.5))
                            .color(t.tx2),
                    )
                    .wrap()
                    .selectable(false),
                );
            }
        });
    })
    .response
    .interact(Sense::click())
}

/// Un testo che va a capo.
fn body(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(t.tx)).wrap());
}

/// Una nota in testo 2.
fn note(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(Label::new(RichText::new(text).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
}

/// «nome: valore», che va a capo.
fn pair(ui: &mut Ui, t: &Tokens, name: &str, value: &str) {
    ui.add(
        Label::new(
            RichText::new(format!("{name}: {value}"))
                .font(Face::Body.font(12.5))
                .color(t.tx),
        )
        .wrap(),
    );
}

pub(crate) mod cue;
pub(crate) mod figure;
mod subs;

#[cfg(test)]
mod guided_tests;
#[cfg(test)]
mod tests;
