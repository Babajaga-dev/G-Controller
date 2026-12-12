//! La zona degli avvisi: una striscia in un posto fisso sopra la pagina, sotto la barra
//! in alto, in tutte le pagine, sempre alta uguale (`strip_height`), solo quando c'è un
//! avviso; non prende spazio, e la pagina non si sposta mai. Dice quello che il runtime
//! del pilota sa (`PilotStatus`) e gli avvisi del guscio, e porta i pulsanti di
//! emergenza del joypad: RTL, Land, Loiter e «Spegni i motori». Ogni fascia ha l'icona e la parola del suo tono (mai il solo
//! colore); i testi vengono dallo stato vero, e un dato che manca è «—».
//!
//! La striscia (`strip`) mostra su una riga la voce più importante, «Avvisi (N)» che
//! apre l'elenco, e a destra i comandi d'emergenza delle fasce, sempre nello stesso
//! posto: contano da destra, e il testo prende quello che resta. L'elenco e la domanda
//! di conferma (`overlay`) stanno sotto la striscia, sopra la pagina, senza spostarla:
//! la conferma non compare mai dove stava il pulsante che l'ha aperta. I pulsanti che
//! aprono soltanto una domanda (RTL, Land, «Spegni i motori») prendono sempre il primo
//! clic; quelli che fanno (le conferme, Loiter, «Ho visto»), appena comparsi o spostati
//! sotto il puntatore, non prendono un clic cominciato prima di `CLICK_GUARD`, e lo
//! dicono a parole (`REFUSED`) accanto a sé; comparsi altrove, prendono subito il primo
//! clic. La domanda muore solo quando la sua azione non è più offerta, o con la
//! risposta. Il guscio disegna striscia ed elenco nello strato più alto, sopra le
//! finestre delle pagine: i pulsanti rispondono sempre.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use eframe::egui::{
    self, vec2, Align, Color32, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText,
    ScrollArea, Stroke, Ui,
};
use gc_core::pilot::config::PadConfig;
use gc_core::pilot::gestures::button_name;
use gc_core::pilot::runtime::{KillFollowUp, PilotHandle, PilotStatus, WeakPilot};
use gc_core::pilot::safety::{FallbackKind, SafetyState};
use gc_core::pilot::{
    Action, CommandId, FlightMode, Gesture, Intent, PadBattery, PadHealth, BATTERY_ALARM,
    BATTERY_ARM_MIN,
};

use crate::fmt::{self, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon};

/// Ogni quanto suona l'allarme con una fascia di tono `Bad` (decisione 24 del piano
/// del joypad).
pub const BEEP_EVERY: Duration = Duration::from_secs(2);
/// Ogni quanto il thread dell'allarme legge lo stato del pilota.
const ALARM_POLL: Duration = Duration::from_millis(100);
/// Lo spazio fra due fasce.
pub const BANNER_GAP: f32 = 8.0;
/// Un pulsante della fascia che fa (una conferma, Loiter, «Ho visto»), comparso o
/// spostato sotto il puntatore, accetta solo un clic la cui pressione comincia almeno
/// tanto dopo: un clic pensato per quello che c'era prima sotto il puntatore non lo
/// prende. Comparso altrove, il puntatore ci deve arrivare: il primo clic vale subito.
/// Con la tastiera conta il tasto, almeno tanto dopo la comparsa o lo spostamento,
/// dovunque sia il puntatore. Si misura nel tempo del giro che elabora la pressione (o
/// il tasto): dopo uno stallo dell'interfaccia di più di 0,4 s, una pressione fatta
/// prima dello stallo arriva con un tempo tardivo e passa. I pulsanti che aprono
/// soltanto una domanda non hanno guardia. La stessa guardia vale per i pulsanti che
/// fanno delle finestre delle pagine spostate dalla fascia (`app::window_guard`).
pub const CLICK_GUARD: f64 = 0.4;
/// Le parole di un clic scartato dalla guardia, accanto al pulsante scartato.
pub const REFUSED: &str = "Clic non preso: premi di nuovo";
/// Per quanto restano le parole di un clic scartato (secondi del tempo del giro), se
/// un clic preso non le toglie prima.
pub(crate) const REFUSED_FOR: f64 = 3.0;
/// Il lato dell'icona accanto alle parole di `REFUSED`.
const REFUSED_ICON: f32 = 14.0;
/// L'altezza dei pulsanti della fascia e del posto della domanda di conferma.
const BUTTON_HEIGHT: f32 = 28.0;
/// Il margine sopra e sotto la riga della striscia.
const STRIP_PAD: i8 = 6;
/// Il lato dell'icona del tono nella striscia.
const SUMMARY_ICON: f32 = 16.0;

/// Il tono di una fascia: avviso o allarme.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BannerTone {
    Warn,
    Bad,
}

impl BannerTone {
    /// La parola del tono, sempre accanto all'icona.
    pub fn word(self) -> &'static str {
        match self {
            BannerTone::Warn => "Avviso",
            BannerTone::Bad => "Allarme",
        }
    }

    fn color(self, t: &Tokens) -> Color32 {
        match self {
            BannerTone::Warn => t.warn,
            BannerTone::Bad => t.bad,
        }
    }
}

/// I pulsanti di emergenza che una fascia vuole.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Actions {
    None,
    /// Solo «Spegni i motori».
    Kill,
    /// RTL, Land, Loiter e «Spegni i motori».
    All,
}

/// Da dove viene una fascia.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BannerKind {
    /// Il segno dell'arresto non confermato.
    KillMark,
    /// Il thread del pilota fermo.
    Fault,
    /// Il flusso che non arriva alla scheda.
    Stream,
    /// La procedura di perdita.
    Safety,
    /// La batteria del joypad.
    Battery,
    /// Le levette neutre.
    Neutral,
    /// Il joypad fermo che sta per spegnersi (`pad_idle`).
    PadIdle,
}

/// Una fascia: tono, titolo, dettaglio, «Ho visto» per un arresto non confermato e i
/// pulsanti di emergenza che vuole (stanno nella riga dei comandi, `area`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BannerModel {
    pub tone: BannerTone,
    pub kind: BannerKind,
    pub title: String,
    pub detail: String,
    /// «Ho visto» toglie il segno dell'arresto non confermato con questo numero.
    pub ack: Option<CommandId>,
    pub actions: Actions,
}

/// La domanda di conferma.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ask {
    Rtl,
    Land,
    Kill,
}

/// Il posto di un pulsante che fa (o di una finestra di una pagina, `app::window_guard`)
/// fra un giro e l'altro, per la guardia di `CLICK_GUARD`: l'unico stato e l'unica
/// regola delle guardie dei clic.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Spot {
    /// Il posto dell'ultimo spostamento (o della comparsa); `None` se non è noto.
    rect: Option<Rect>,
    /// Il tempo del giro dell'ultimo spostamento o della comparsa; `None`: fermo da
    /// quando si conosce.
    since: Option<f64>,
    /// È comparso o si è spostato sotto il puntatore.
    under: bool,
}

impl Spot {
    /// Comparso in `rect` al giro `now`, con il puntatore in `hover`.
    pub(crate) fn appeared(rect: Rect, now: f64, hover: Option<Pos2>) -> Spot {
        Spot {
            rect: Some(rect),
            since: Some(now),
            under: hover.is_some_and(|at| rect.contains(at)),
        }
    }

    /// Il posto `rect` di questo giro `now`, con il puntatore in `hover`: più di mezzo
    /// punto lontano da quello dell'ultimo spostamento (tutti e due noti) è uno
    /// spostamento di adesso. Un posto non noto si dimentica: quello dopo vale come
    /// fermo.
    pub(crate) fn follow(&mut self, rect: Option<Rect>, now: f64, hover: Option<Pos2>) {
        match (self.rect, rect) {
            (Some(old), Some(new)) => {
                if (old.min - new.min).length() > 0.5 || (old.max - new.max).length() > 0.5 {
                    self.rect = Some(new);
                    self.since = Some(now);
                    self.under = hover.is_some_and(|at| new.contains(at));
                }
            }
            (_, new) => self.rect = new,
        }
    }

    /// La regola: il clic vale se il posto non è comparso né si è spostato sotto il
    /// puntatore, o, con il puntatore (`pointer`), se la pressione (`press_at`) è
    /// cominciata almeno `CLICK_GUARD` dopo; con la tastiera, se il tasto è premuto,
    /// nel giro di adesso `now`, almeno `CLICK_GUARD` dopo.
    pub(crate) fn steady(&self, press_at: Option<f64>, pointer: bool, now: f64) -> bool {
        self.since.is_none_or(|since| {
            if pointer {
                !self.under || press_at.is_some_and(|p| p >= since + CLICK_GUARD)
            } else {
                now >= since + CLICK_GUARD
            }
        })
    }
}

/// Un pulsante della fascia al suo posto, e se è disegnato in questo giro.
#[derive(Debug, Clone)]
struct Placed {
    key: String,
    spot: Spot,
    seen: bool,
}

/// Lo stato dell'area delle fasce fra un giro e l'altro.
#[derive(Debug, Clone, Default)]
pub struct BandState {
    /// La domanda di conferma aperta: muore solo quando la sua azione non è più offerta,
    /// con la risposta o con «Annulla».
    pub pending: Option<Ask>,
    /// L'elenco sotto la striscia è aperto («Avvisi (N)»).
    pub open: bool,
    /// Il tempo del giro dell'ultima pressione del puntatore.
    press_at: Option<f64>,
    /// L'ultimo clic scartato dalla guardia (`REFUSED`): il tempo del giro e il
    /// pulsante, accanto al quale stanno le parole.
    refused: Option<(f64, String)>,
    placed: Vec<Placed>,
}

impl BandState {
    /// Il pulsante `key` sta in `rect` nel giro di adesso `now`, con il puntatore in
    /// `hover`: il suo posto, comparso in questo giro se non c'era in quello prima.
    fn place(&mut self, key: &str, rect: Rect, now: f64, hover: Option<Pos2>) -> Spot {
        match self.placed.iter_mut().find(|p| p.key == key) {
            Some(p) => {
                p.spot.follow(Some(rect), now, hover);
                p.seen = true;
                p.spot
            }
            None => {
                let spot = Spot::appeared(rect, now, hover);
                self.placed.push(Placed {
                    key: key.to_string(),
                    spot,
                    seen: true,
                });
                spot
            }
        }
    }

    /// Il clic sul pulsante `key`, al posto `spot`, vale per la regola della guardia
    /// (`Spot::steady`), con il puntatore (`pointer`) o con la tastiera. Uno scartato si
    /// annota per le parole di `REFUSED`; uno preso le toglie.
    fn accepts(&mut self, key: &str, spot: Spot, pointer: bool, now: f64) -> bool {
        let ok = spot.steady(self.press_at, pointer, now);
        self.refused = (!ok).then(|| (now, key.to_string()));
        ok
    }

    /// Le parole di un clic scartato sul pulsante `key` vanno mostrate al tempo del
    /// giro `now`.
    fn says_refused(&self, key: &str, now: f64) -> bool {
        self.refused
            .as_ref()
            .is_some_and(|(at, k)| k == key && now - at < REFUSED_FOR)
    }
}

/// La guardia di `CLICK_GUARD` per i pulsanti che fanno fuori dalla fascia, nelle
/// pagine («Attiva il joypad», «Riparti»): la fascia che compare stringe la pagina
/// dall'alto e sposta i suoi pulsanti, anche sotto il puntatore. La stessa regola dei
/// pulsanti della fascia (`BandState::accepts`), con il suo stato.
#[derive(Debug, Clone, Default)]
pub struct ClickGuard(BandState);

impl ClickGuard {
    /// A inizio giro, prima dei pulsanti: la pressione del puntatore, e via i pulsanti
    /// non disegnati nel giro prima.
    pub fn begin(&mut self, ui: &Ui) {
        let st = &mut self.0;
        if ui.input(|i| i.pointer.any_pressed()) {
            st.press_at = Some(ui.input(|i| i.time));
        }
        st.placed.retain(|p| p.seen);
        for p in &mut st.placed {
            p.seen = false;
        }
    }

    /// Il clic `clicked` sul pulsante `key`, disegnato in `rect` in questo giro, acceso
    /// (`enabled`) o spento, vale. Un pulsante che passa da spento ad acceso vale come
    /// comparso in quel giro: il pilota che preme sul pulsante spento proprio mentre
    /// l'ultimo blocco cade non lo preme davvero.
    pub fn take(&mut self, ui: &Ui, key: &str, rect: Rect, enabled: bool, clicked: bool) -> bool {
        let (now, pointer, hover) =
            ui.input(|i| (i.time, i.pointer.any_released(), i.pointer.hover_pos()));
        let placed = self.0.place(&format!("{key}:{enabled}"), rect, now, hover);
        clicked && self.0.accepts(key, placed, pointer, now)
    }

    /// Un clic sul pulsante `key` è stato appena scartato: le parole di `REFUSED` vanno
    /// accanto a lui.
    pub fn says_refused(&self, ui: &Ui, key: &str) -> bool {
        self.0.says_refused(key, ui.input(|i| i.time))
    }

    /// La guardia con un clic su `key` scartato al tempo del giro 0: le prove di disegno.
    #[cfg(test)]
    pub(crate) fn refused(key: &str) -> ClickGuard {
        ClickGuard(BandState {
            refused: Some((0.0, key.to_string())),
            ..BandState::default()
        })
    }
}

/// Le uscite della fascia verso il pilota. `PilotHandle` le manda davvero; le prove
/// le annotano.
pub trait PilotControls {
    fn send(&self, i: Intent);
    fn acknowledge_kill(&self, id: CommandId);
}

impl PilotControls for PilotHandle {
    fn send(&self, i: Intent) {
        PilotHandle::send(self, i);
    }
    fn acknowledge_kill(&self, id: CommandId) {
        PilotHandle::acknowledge_kill(self, id);
    }
}

/// Lo stato d'armamento detto dall'HEARTBEAT, a parole.
fn armed_word(armed: Option<bool>) -> &'static str {
    match armed {
        Some(true) => "armata",
        Some(false) => "disarmata",
        None => "ignoto",
    }
}

/// La frase che ogni fascia dell'arresto porta.
fn heartbeat_line(armed: Option<bool>) -> String {
    format!(
        "Lo stato vero dei motori è quello dell'HEARTBEAT: {}",
        armed_word(armed)
    )
}

/// Il modo per la fascia: «Modo <nome>», o «Modo —» senza un HEARTBEAT.
fn mode_line(mode: Option<&str>) -> String {
    format!("Modo {}", mode.unwrap_or(MISSING))
}

/// Il conto alla rovescia del ripiego, con il ripiego che il runtime pubblica
/// (`PilotStatus::planned_fallback`): il guscio non lo indovina. Senza (collegamento
/// non `Connected`) il ripiego è «—».
fn countdown_line(s: &PilotStatus) -> String {
    let secs = fmt::num(s.countdown.map(|d| d.as_secs_f64()), 1);
    match s.planned_fallback {
        Some(FallbackKind::AlreadyReturning) => {
            "la scheda sta già rientrando: nessun ripiego".into()
        }
        Some(FallbackKind::Rtl) => format!("RTL tra {secs} s"),
        Some(FallbackKind::Land) => format!("Land tra {secs} s"),
        None => format!("ripiego tra {secs} s: {MISSING}"),
    }
}

/// Il ripiego chiesto, a parole.
fn fallback_text(kind: FallbackKind) -> &'static str {
    match kind {
        FallbackKind::Rtl => "RTL mandato",
        FallbackKind::Land => "Land mandato",
        FallbackKind::AlreadyReturning => "la scheda sta già rientrando",
    }
}

/// Il pulsante di «Riprendi il comando» nella mappa del joypad, per la fascia; «—»
/// senza una configurazione o senza il gesto.
pub fn resume_hint(config: Option<&PadConfig>) -> String {
    let gesture = config.and_then(|c| {
        c.buttons
            .bindings
            .iter()
            .find(|b| b.action == Action::Resume)
            .map(|b| b.gesture)
    });
    match gesture {
        Some(Gesture::Hold(b) | Gesture::Press(b) | Gesture::DoublePress(b)) => {
            button_name(b).to_string()
        }
        Some(Gesture::Combo(a, b)) => crate::fmt::together(button_name(a), button_name(b)),
        None => MISSING.to_string(),
    }
}

/// La fascia dell'arresto non confermato, finché il segno c'è.
fn kill_mark(s: &PilotStatus) -> Option<BannerModel> {
    let mark = s.kill_unconfirmed?;
    let follow = s
        .kill_follow_up
        .filter(|(id, _)| *id == mark.id)
        .map(|(_, f)| f);
    let heartbeat = heartbeat_line(s.armed);
    let (tone, title, detail) = match follow {
        Some(f @ KillFollowUp::MotorsOff { .. }) => (BannerTone::Warn, f.text(), heartbeat),
        Some(f) => (
            BannerTone::Bad,
            mark.text().to_string(),
            format!("{} · {heartbeat}", f.text()),
        ),
        None => (BannerTone::Bad, mark.text().to_string(), heartbeat),
    };
    Some(BannerModel {
        tone,
        kind: BannerKind::KillMark,
        title,
        detail,
        ack: Some(mark.id),
        actions: Actions::Kill,
    })
}

/// La fascia dello stato della procedura di perdita.
fn safety_banner(s: &PilotStatus, mode: Option<&str>, resume_hint: &str) -> Option<BannerModel> {
    let mapping = if s.mapping_changed {
        "La mappa del joypad è cambiata · "
    } else {
        ""
    };
    let (tone, title, detail) = match s.state {
        SafetyState::Lost { .. } => (
            BannerTone::Bad,
            "Joypad perso".to_string(),
            format!("{mapping}{} · {}", mode_line(mode), countdown_line(s)),
        ),
        SafetyState::Fallback { kind, .. } => (
            BannerTone::Bad,
            format!("Joypad perso: {}", fallback_text(kind)),
            format!("{mapping}{}", mode_line(mode)),
        ),
        SafetyState::AwaitResume { kind, .. } => {
            let after = match kind {
                Some(k) => fallback_text(k).to_string(),
                None => countdown_line(s),
            };
            (
                BannerTone::Warn,
                "Joypad di nuovo vivo".to_string(),
                format!(
                    "Tieni premuto «Riprendi il comando» ({resume_hint}, 1 s) con le levette \
                     al centro · {} · {after}",
                    mode_line(mode)
                ),
            )
        }
        SafetyState::Off | SafetyState::Ready | SafetyState::Command | SafetyState::Ramp { .. } => {
            return None
        }
    };
    Some(BannerModel {
        tone,
        kind: BannerKind::Safety,
        title,
        detail,
        ack: None,
        actions: Actions::All,
    })
}

/// La fascia della batteria del joypad vivo, con la scheda armata o d'armamento
/// ignoto e il joypad attivato: sotto il 20 % avviso, sotto il 10 % allarme.
fn battery_banner(s: &PilotStatus) -> Option<BannerModel> {
    if s.armed == Some(false) || s.state == SafetyState::Off || s.health != PadHealth::Alive {
        return None;
    }
    let PadBattery::Percent { pct, .. } = s.snapshot.as_ref()?.battery else {
        return None;
    };
    let (tone, title, actions) = if pct < BATTERY_ALARM {
        (
            BannerTone::Bad,
            format!("Batteria del joypad {pct} %: rientra"),
            Actions::All,
        )
    } else if pct < BATTERY_ARM_MIN {
        (
            BannerTone::Warn,
            format!("Batteria del joypad {pct} %"),
            Actions::None,
        )
    } else {
        return None;
    };
    Some(BannerModel {
        tone,
        kind: BannerKind::Battery,
        title,
        detail: format!(
            "Allarme sotto il {BATTERY_ALARM} %, avviso sotto il {BATTERY_ARM_MIN} % \
             (scelta della procedura)"
        ),
        ack: None,
        actions,
    })
}

/// Le fasce, dalla più importante: l'arresto non confermato, il thread del pilota
/// fermo, il flusso che non arriva, la perdita del joypad, la batteria, le levette
/// neutre. Con il thread del pilota fermo restano solo il segno dell'arresto (letto
/// dal worker) e la fascia del thread fermo: le altre dipendono dal thread e non
/// direbbero più il vero (un conto alla rovescia che non scade più).
pub fn banners(s: &PilotStatus, mode: Option<&str>, resume_hint: &str) -> Vec<BannerModel> {
    let mut out: Vec<BannerModel> = Vec::new();
    out.extend(kill_mark(s));
    if let Some(fault) = &s.fault {
        out.push(BannerModel {
            tone: BannerTone::Bad,
            kind: BannerKind::Fault,
            title: "Pilota fermo: riavvia G-Controller".into(),
            detail: format!(
                "{fault} · Joypad fermo: nessun ripiego da G-Controller, decide il failsafe \
                 della scheda"
            ),
            ack: None,
            actions: Actions::All,
        });
        return out;
    }
    if let Some(why) = &s.stream_blocked {
        out.push(BannerModel {
            tone: BannerTone::Bad,
            kind: BannerKind::Stream,
            title: "Il flusso del joypad non arriva alla scheda".into(),
            detail: why.clone(),
            ack: None,
            actions: Actions::All,
        });
    }
    out.extend(safety_banner(s, mode, resume_hint));
    out.extend(battery_banner(s));
    if let Some(why) = &s.neutral_hold {
        out.push(BannerModel {
            tone: BannerTone::Warn,
            kind: BannerKind::Neutral,
            title: "Levette neutre".into(),
            detail: why.clone(),
            ack: None,
            actions: Actions::None,
        });
    }
    out
}

/// I pulsanti della riga dei comandi: quelli di tutte le fasce insieme.
pub fn emergency(models: &[BannerModel]) -> Actions {
    models
        .iter()
        .map(|m| m.actions)
        .max()
        .unwrap_or(Actions::None)
}

/// La domanda `ask` ha ancora la sua azione fra i pulsanti `wanted`.
fn offered(ask: Ask, wanted: Actions) -> bool {
    match ask {
        Ask::Rtl | Ask::Land => wanted == Actions::All,
        Ask::Kill => wanted != Actions::None,
    }
}

/// C'è almeno una fascia di tono `Bad`: l'allarme suona.
pub fn alarming(s: &PilotStatus) -> bool {
    banners(s, None, "")
        .iter()
        .any(|m| m.tone == BannerTone::Bad)
}

/// Il suono d'allarme: `MessageBeep(MB_ICONHAND)` di Windows. Fuori da Windows, e
/// nelle prove, niente.
pub fn alarm_beep() {
    #[cfg(all(windows, not(test)))]
    // SAFETY: `MessageBeep` prende solo un numero e non tocca memoria nostra.
    unsafe {
        windows_sys::Win32::System::Diagnostics::Debug::MessageBeep(
            windows_sys::Win32::UI::WindowsAndMessaging::MB_ICONHAND,
        );
    }
}

/// Il ritmo dell'allarme: suona subito quando compare una fascia di tono `Bad`, poi
/// ogni `BEEP_EVERY`, finché ce n'è una; una volta per scadenza, qualunque sia il
/// numero delle letture.
#[derive(Debug, Default)]
pub struct BeepClock {
    next: Option<Instant>,
}

impl BeepClock {
    /// `true` se a `now` si suona.
    pub fn due(&mut self, bad: bool, now: Instant) -> bool {
        if !bad {
            self.next = None;
            return false;
        }
        match self.next {
            Some(next) if now < next => false,
            _ => {
                self.next = Some(now + BEEP_EVERY);
                true
            }
        }
    }
}

/// Il thread dell'allarme, «gc-allarme»: legge lo stato del pilota ogni
/// `ALARM_POLL` e suona con `BeepClock`, sull'orologio vero. Non dipende dai giri
/// dell'interfaccia: suona anche con la finestra ridotta a icona, e anche con il
/// thread del pilota fermo (la fascia del thread fermo è un allarme). Tiene il pilota
/// con una maniglia debole: non tiene vivo «gc-pilot» alla chiusura, e finisce da solo
/// quando il pilota non c'è più. Si ferma e si unisce quando cade.
pub struct AlarmThread {
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl AlarmThread {
    /// Avvia il thread su `pilot`, con il suono `beep`. Se il thread non parte, niente
    /// suono: la fascia lo dice lo stesso a schermo.
    pub fn spawn(pilot: WeakPilot, beep: fn()) -> AlarmThread {
        let stop = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&stop);
        let join = thread::Builder::new()
            .name("gc-allarme".into())
            .spawn(move || {
                let mut clock = BeepClock::default();
                while !flag.load(Ordering::Relaxed) {
                    // La maniglia vera solo per la lettura: fra una lettura e l'altra il
                    // pilota può finire.
                    let Some(bad) = pilot.upgrade().map(|p| alarming(&p.status())) else {
                        break;
                    };
                    if clock.due(bad, Instant::now()) {
                        beep();
                    }
                    thread::sleep(ALARM_POLL);
                }
            })
            .ok();
        AlarmThread { stop, join }
    }
}

#[cfg(test)]
impl AlarmThread {
    /// Il thread è finito (o non è partito).
    fn finished(&self) -> bool {
        self.join.as_ref().is_none_or(JoinHandle::is_finished)
    }
}

impl Drop for AlarmThread {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

/// Un pulsante della fascia, alto come quello degli avvisi; `danger` è «Spegni i
/// motori», pieno nel colore dell'allarme (l'unico pulsante rosso: DESIGN.md).
fn button(ui: &mut Ui, t: &Tokens, text: &str, danger: bool) -> egui::Response {
    let label = RichText::new(text).font(Face::Semibold.font(12.5));
    let b = if danger {
        egui::Button::new(label.color(t.bad_ink)).fill(t.bad)
    } else {
        egui::Button::new(label)
    };
    ui.add(b.min_size(vec2(0.0, BUTTON_HEIGHT)))
}

/// L'altezza di un pulsante della fascia (`button`): almeno `BUTTON_HEIGHT` e l'altezza
/// minima dei widget del tema, di più se la riga del testo con i margini del pulsante
/// non ci sta.
fn button_height(ui: &Ui) -> f32 {
    let row = ui
        .ctx()
        .fonts_mut(|f| f.row_height(&Face::Semibold.font(12.5)));
    let spacing = ui.spacing();
    (row + 2.0 * spacing.button_padding.y)
        .max(spacing.interact_size.y)
        .max(BUTTON_HEIGHT)
}

/// Un pulsante che fa, con la sua guardia (`CLICK_GUARD`): comparso o spostato al suo
/// posto (`key`) sotto il puntatore, vale il clic solo se la pressione comincia almeno
/// `CLICK_GUARD` dopo; con la tastiera, il tasto.
fn guarded(
    ui: &mut Ui,
    t: &Tokens,
    st: &mut BandState,
    key: &str,
    text: &str,
    danger: bool,
) -> bool {
    let (now, pointer, hover) =
        ui.input(|i| (i.time, i.pointer.any_released(), i.pointer.hover_pos()));
    let r = button(ui, t, text, danger);
    let placed = st.place(key, r.rect, now, hover);
    r.clicked() && st.accepts(key, placed, pointer, now)
}

/// Le parole di un clic scartato sul pulsante `key` (`REFUSED`), con l'icona, nella
/// riga del pulsante, dopo di lui.
fn refused_sign(ui: &mut Ui, t: &Tokens, st: &BandState, key: &str) {
    if st.says_refused(key, ui.input(|i| i.time)) {
        refused_words(ui, t);
    }
}

/// L'icona e le parole di `REFUSED`, nella riga di `ui`.
pub(crate) fn refused_words(ui: &mut Ui, t: &Tokens) {
    widgets::icon(ui, Icon::Alert, REFUSED_ICON, t.warn);
    ui.add(egui::Label::new(
        RichText::new(REFUSED)
            .font(Face::Semibold.font(12.5))
            .color(t.tx),
    ));
}

/// La larghezza di `refused_words` con lo spazio `gap` fra icona e parole.
pub(crate) fn refused_words_width(ui: &Ui, t: &Tokens, gap: f32) -> f32 {
    let words = ui
        .painter()
        .layout_no_wrap(REFUSED.to_string(), Face::Semibold.font(12.5), t.tx)
        .size()
        .x;
    REFUSED_ICON + gap + words
}

/// L'altezza della striscia degli avvisi: un pulsante con i margini e il bordo.
/// Sempre la stessa con lo stesso stile, che ci siano avvisi o no.
pub fn strip_height(ui: &Ui) -> f32 {
    button_height(ui) + 2.0 * f32::from(STRIP_PAD) + 2.0
}

/// Quello che i pulsanti d'emergenza chiedono, detto passandoci sopra.
fn ask_hint(wanted: Actions) -> &'static str {
    match wanted {
        Actions::All => "RTL, Land e «Spegni i motori» chiedono conferma; Loiter parte subito",
        _ => "«Spegni i motori» chiede conferma",
    }
}

/// La striscia degli avvisi, alta `strip_height`: a sinistra i comandi d'emergenza
/// RTL, Land e Loiter, all'estrema destra «Spegni i motori» (come vogliono le fasce),
/// accanto «Avvisi (N)», con `count` le voci di tutto l'elenco, che apre l'elenco
/// (`overlay`); in mezzo, su una riga, la prima voce (la fascia più importante,
/// altrimenti `notice`, il primo avviso del guscio), intera o niente (`summary`). I
/// pulsanti d'emergenza stanno sempre allo stesso posto: contano dai due bordi, e il
/// testo prende quello che resta.
pub fn strip(
    ui: &mut Ui,
    t: &Tokens,
    models: &[BannerModel],
    notice: Option<&str>,
    count: usize,
    pilot: &dyn PilotControls,
    st: &mut BandState,
) {
    if ui.input(|i| i.pointer.any_pressed()) {
        st.press_at = Some(ui.input(|i| i.time));
    }
    // Via i pulsanti non disegnati nel giro prima (striscia ed elenco).
    st.placed.retain(|p| p.seen);
    for p in &mut st.placed {
        p.seen = false;
    }
    let wanted = emergency(models);
    st.pending = st.pending.filter(|ask| offered(*ask, wanted));
    if count == 0 {
        st.open = false;
    }
    let first = models.first();
    let tone = first.map(|m| m.tone).or(notice.map(|_| BannerTone::Warn));
    let (fill, line) = match tone {
        Some(tone) => {
            let c = tone.color(t);
            (c.gamma_multiply(0.14), c.gamma_multiply(0.5))
        }
        None => (t.panel, t.line),
    };
    let hint = ask_hint(wanted);
    let mut open = None;
    Frame::new()
        .fill(fill)
        .stroke(Stroke::new(1.0, line))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(12, STRIP_PAD))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            let size = vec2(ui.available_width(), button_height(ui));
            ui.allocate_ui_with_layout(size, Layout::left_to_right(Align::Center), |ui| {
                ui.spacing_mut().item_spacing = vec2(8.0, 0.0);
                if wanted == Actions::All {
                    if widgets::tip(button(ui, t, "RTL", false), hint).clicked() {
                        open = Some(Ask::Rtl);
                    }
                    if widgets::tip(button(ui, t, "Land", false), hint).clicked() {
                        open = Some(Ask::Land);
                    }
                    if guarded(ui, t, st, LOITER, "Loiter", false) {
                        pilot.send(Intent::SetMode(FlightMode::Loiter));
                    }
                    refused_sign(ui, t, st, LOITER);
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if wanted != Actions::None
                        && widgets::tip(button(ui, t, "Spegni i motori", true), hint).clicked()
                    {
                        open = Some(Ask::Kill);
                    }
                    if count > 0 {
                        let label = if st.open {
                            "Nascondi".to_string()
                        } else {
                            format!("Avvisi ({count})")
                        };
                        if button(ui, t, &label, false).clicked() {
                            st.open = !st.open;
                        }
                    }
                    ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                        summary(ui, t, first, notice);
                    });
                });
            });
        });
    if let Some(ask) = open {
        st.pending = Some(ask);
    }
}

/// La larghezza di `text` su una riga, senza a capo.
fn line_width(ui: &Ui, text: RichText) -> f32 {
    egui::WidgetText::from(text)
        .into_galley(
            ui,
            Some(egui::TextWrapMode::Extend),
            f32::INFINITY,
            egui::TextStyle::Body,
        )
        .size()
        .x
}

/// Il testo della prima voce nella striscia: titolo e dettaglio, o solo il titolo, il
/// primo che sta intero in `width`; nessuno se non ci sta neanche il titolo (mai un testo
/// accorciato: la voce intera è nell'elenco).
fn summary_text(ui: &Ui, t: &Tokens, title: &str, detail: &str, width: f32) -> Option<RichText> {
    let full = (!detail.is_empty()).then(|| format!("{title} · {detail}"));
    full.into_iter()
        .chain(std::iter::once(title.to_string()))
        .map(|text| {
            RichText::new(text)
                .font(Face::Semibold.font(13.0))
                .color(t.tx)
        })
        .find(|text| line_width(ui, text.clone()) <= width)
}

/// La prima voce della striscia su una riga: icona e parola del tono, poi il testo di
/// `summary_text`. Quello che non ci sta intero non si disegna.
fn summary(ui: &mut Ui, t: &Tokens, first: Option<&BannerModel>, notice: Option<&str>) {
    let gap = ui.spacing().item_spacing.x;
    let (tone, title, detail) = match (first, notice) {
        (Some(m), _) => (m.tone, m.title.as_str(), m.detail.as_str()),
        (None, Some(n)) => (BannerTone::Warn, n, ""),
        (None, None) => return,
    };
    let c = tone.color(t);
    let word = widgets::spaced(&tone.word().to_uppercase(), Face::Bold, 12.0, 0.06, c);
    let head = SUMMARY_ICON + gap + line_width(ui, word.clone());
    if head > ui.available_width() {
        return;
    }
    widgets::icon(ui, Icon::Alert, SUMMARY_ICON, c);
    ui.label(word);
    let room = ui.available_width() - gap;
    if let Some(text) = summary_text(ui, t, title, detail, room) {
        ui.label(text);
    }
}

/// L'elenco sotto la striscia c'è: una domanda di conferma aperta, o «Avvisi (N)»
/// aperto.
pub fn overlay_open(st: &BandState) -> bool {
    st.pending.is_some() || st.open
}

/// L'elenco sotto la striscia, sopra la pagina, alto al più `max_height` (oltre
/// scorre): la domanda di conferma aperta, poi, con «Avvisi (N)» aperto, ogni fascia per
/// intero («Ho visto» per l'arresto non confermato) e `more`, gli avvisi del guscio.
pub fn overlay(
    ui: &mut Ui,
    t: &Tokens,
    models: &[BannerModel],
    pilot: &dyn PilotControls,
    st: &mut BandState,
    max_height: f32,
    more: impl FnOnce(&mut Ui),
) {
    ScrollArea::vertical()
        .id_salt("elenco-degli-avvisi")
        .max_height(max_height)
        .auto_shrink([false, true])
        .content_margin(Margin::ZERO)
        .show_settled(ui, |ui| list(ui, t, models, pilot, st, more));
}

/// Il contenuto di `overlay`.
fn list(
    ui: &mut Ui,
    t: &Tokens,
    models: &[BannerModel],
    pilot: &dyn PilotControls,
    st: &mut BandState,
    more: impl FnOnce(&mut Ui),
) {
    ui.spacing_mut().item_spacing.y = BANNER_GAP;
    if st.pending.is_some() {
        Frame::new()
            .fill(t.panel)
            .stroke(Stroke::new(1.0, t.line))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing = vec2(8.0, 6.0);
                ui.horizontal(|ui| {
                    ui.set_min_height(BUTTON_HEIGHT);
                    confirm(ui, t, pilot, st);
                });
            });
    }
    if st.open {
        for m in models {
            draw(ui, t, m, Some((pilot, &mut *st)));
        }
        more(ui);
    }
}

/// La domanda di conferma aperta, con il pulsante che fa e «Annulla».
fn confirm(ui: &mut Ui, t: &Tokens, pilot: &dyn PilotControls, st: &mut BandState) {
    let Some(ask) = st.pending else {
        return;
    };
    let (text, yes, key, intent, danger) = match ask {
        Ask::Rtl => (
            "Confermi RTL?",
            "Sì, RTL",
            "si-rtl",
            Intent::SetMode(FlightMode::Rtl),
            false,
        ),
        Ask::Land => (
            "Confermi Land?",
            "Sì, Land",
            "si-land",
            Intent::SetMode(FlightMode::Land),
            false,
        ),
        Ask::Kill => (
            "I motori si fermano anche in volo: il drone cade",
            "Sì, spegni i motori",
            YES_KILL,
            Intent::Kill,
            true,
        ),
    };
    ui.add(egui::Label::new(
        RichText::new(text)
            .font(Face::Semibold.font(13.0))
            .color(t.tx),
    ));
    if guarded(ui, t, st, key, yes, danger) {
        pilot.send(intent);
        st.pending = None;
    }
    if button(ui, t, "Annulla", false).clicked() {
        st.pending = None;
    }
    refused_sign(ui, t, st, key);
}

/// La chiave della guardia di Loiter.
const LOITER: &str = "loiter";
/// La chiave della guardia di «Sì, spegni i motori».
const YES_KILL: &str = "si-spegni";

/// La chiave della guardia di «Ho visto» per il segno dell'arresto `id`.
fn seen_key(id: CommandId) -> String {
    format!("ho-visto-{}", id.0)
}

/// Disegna la fascia `m` per intero; con `controls` anche «Ho visto», che toglie il
/// segno dell'arresto.
pub fn draw(
    ui: &mut Ui,
    t: &Tokens,
    m: &BannerModel,
    controls: Option<(&dyn PilotControls, &mut BandState)>,
) {
    let tone = m.tone.color(t);
    Frame::new()
        .fill(tone.gamma_multiply(0.14))
        .stroke(Stroke::new(1.0, tone.gamma_multiply(0.5)))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(12, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing = vec2(8.0, 6.0);
            ui.horizontal(|ui| {
                widgets::icon(ui, Icon::Alert, 16.0, tone);
                ui.label(widgets::spaced(
                    &m.tone.word().to_uppercase(),
                    Face::Bold,
                    12.0,
                    0.06,
                    tone,
                ));
                let title = RichText::new(&m.title)
                    .font(Face::Semibold.font(14.0))
                    .color(tone);
                ui.add(egui::Label::new(title).wrap());
            });
            let detail = RichText::new(&m.detail)
                .font(Face::Body.font(13.0))
                .color(t.tx);
            ui.add(egui::Label::new(detail).wrap());
            if let (Some(id), Some((pilot, st))) = (m.ack, controls) {
                let key = seen_key(id);
                ui.horizontal(|ui| {
                    if guarded(ui, t, st, &key, "Ho visto", false) {
                        pilot.acknowledge_kill(id);
                    }
                    refused_sign(ui, t, st, &key);
                });
            }
        });
}

#[cfg(test)]
pub(crate) mod tests {
    use std::cell::RefCell;
    use std::sync::atomic::AtomicUsize;
    use std::time::{Duration, Instant};

    use eframe::egui::style::ScrollStyle;
    use eframe::egui::{Event, Pos2, UiBuilder};
    use gc_core::link::{Gcs, KillCause, KillUnconfirmed};
    use gc_core::pilot::config::PadStore;
    use gc_core::pilot::input::PadSlot;
    use gc_core::pilot::runtime::{PilotRuntime, PilotStepper, RuntimeOptions};
    use gc_core::pilot::{PadBus, PadInfo, PadSnapshot, PadStyle, AXES};

    use super::*;
    use crate::testkit;
    use crate::theme::{self, ThemeKind};

    /// Un runtime del pilota a passi, mai fatto girare: lo stato è quello di partenza.
    pub(crate) fn stepped_pilot() -> (PilotHandle, PilotStepper) {
        PilotRuntime::stepped(
            Gcs::start(Box::new(|| {})),
            PadSlot::new(),
            PadStore::in_memory(),
            RuntimeOptions {
                sim: true,
                aux: Vec::new(),
                fake_pad: false,
            },
        )
    }

    /// Lo stato di partenza del runtime: nessuna fascia.
    pub(crate) fn quiet() -> PilotStatus {
        stepped_pilot().0.status()
    }

    /// Le uscite annotate.
    #[derive(Default)]
    pub(crate) struct Recorder {
        pub(crate) sent: RefCell<Vec<Intent>>,
        pub(crate) acked: RefCell<Vec<CommandId>>,
    }

    impl PilotControls for Recorder {
        fn send(&self, i: Intent) {
            self.sent.borrow_mut().push(i);
        }
        fn acknowledge_kill(&self, id: CommandId) {
            self.acked.borrow_mut().push(id);
        }
    }

    const MODE: Option<&str> = Some("AltHold");

    /// Il joypad perso in volo, con il ripiego che il runtime annuncia: RTL.
    pub(crate) fn lost() -> PilotStatus {
        PilotStatus {
            state: SafetyState::Lost {
                since: Instant::now(),
            },
            countdown: Some(Duration::from_millis(3200)),
            planned_fallback: Some(FallbackKind::Rtl),
            armed: Some(true),
            ..quiet()
        }
    }

    pub(crate) fn mark(cause: KillCause, id: u32) -> KillUnconfirmed {
        KillUnconfirmed {
            id: CommandId(id),
            at: Instant::now(),
            cause,
        }
    }

    pub(crate) fn with_battery(pct: u8, armed: Option<bool>) -> PilotStatus {
        let now = Instant::now();
        PilotStatus {
            state: SafetyState::Command,
            health: PadHealth::Alive,
            armed,
            snapshot: Some(PadSnapshot {
                pad: Some(PadInfo {
                    guid: "03000000".into(),
                    name: "Joypad di prova".into(),
                    style: PadStyle::Xbox,
                    bus: PadBus::Wired,
                    sensors: false,
                    sdl_mapping: String::new(),
                }),
                taken_at: now,
                life_at: Some(now),
                life_hz: 200.0,
                axes: [0.0; AXES],
                buttons: 0,
                battery: PadBattery::Percent {
                    pct,
                    charging: false,
                },
                disconnected_at: None,
                twins: false,
            }),
            ..quiet()
        }
    }

    fn one(s: &PilotStatus, mode: Option<&str>) -> BannerModel {
        let all = banners(s, mode, "A / ✕");
        assert_eq!(all.len(), 1, "{all:?}");
        all.into_iter().next().unwrap_or_else(|| unreachable!())
    }

    #[test]
    fn banner_texts() {
        let b = one(&lost(), MODE);
        assert_eq!(b.tone, BannerTone::Bad);
        assert_eq!(b.kind, BannerKind::Safety);
        assert_eq!(b.title, "Joypad perso");
        assert_eq!(b.detail, "Modo AltHold · RTL tra 3,2 s");
        assert_eq!(b.actions, Actions::All);
        // Il ripiego è quello che il runtime pubblica: Land, o niente in un rientro.
        let land = PilotStatus {
            planned_fallback: Some(FallbackKind::Land),
            ..lost()
        };
        assert_eq!(one(&land, MODE).detail, "Modo AltHold · Land tra 3,2 s");
        let back = PilotStatus {
            planned_fallback: Some(FallbackKind::AlreadyReturning),
            ..lost()
        };
        assert!(one(&back, Some("RTL")).detail.contains("già rientrando"));
        // Senza collegamento il modo è «—».
        assert!(one(&lost(), None).detail.starts_with("Modo — · "));
        let fallback = PilotStatus {
            state: SafetyState::Fallback {
                since: Instant::now(),
                kind: FallbackKind::Rtl,
            },
            ..quiet()
        };
        let b = one(&fallback, MODE);
        assert_eq!(b.tone, BannerTone::Bad);
        assert_eq!(b.title, "Joypad perso: RTL mandato");
        assert_eq!(b.detail, "Modo AltHold");
        let back = PilotStatus {
            state: SafetyState::AwaitResume {
                since: Instant::now(),
                kind: Some(FallbackKind::Land),
            },
            ..quiet()
        };
        let b = one(&back, MODE);
        assert_eq!(b.tone, BannerTone::Warn);
        assert_eq!(b.title, "Joypad di nuovo vivo");
        assert!(
            b.detail
                .contains("«Riprendi il comando» (A / ✕, 1 s) con le levette al centro"),
            "{}",
            b.detail
        );
        assert!(b.detail.ends_with("Land mandato"), "{}", b.detail);
        // La batteria del joypad, con la scheda armata.
        let b = one(&with_battery(18, Some(true)), MODE);
        assert_eq!(b.tone, BannerTone::Warn);
        assert_eq!(b.title, "Batteria del joypad 18 %");
        assert_eq!(b.actions, Actions::None);
        let b = one(&with_battery(8, Some(true)), MODE);
        assert_eq!(b.tone, BannerTone::Bad);
        assert_eq!(b.title, "Batteria del joypad 8 %: rientra");
        // Armamento ignoto vale come armata; disarmata e pronta, niente.
        assert_eq!(banners(&with_battery(8, None), MODE, "").len(), 1);
        let ready = PilotStatus {
            state: SafetyState::Ready,
            ..with_battery(8, Some(false))
        };
        assert!(banners(&ready, MODE, "").is_empty());
        assert!(banners(&with_battery(20, Some(true)), MODE, "").is_empty());
        assert!(banners(&quiet(), MODE, "").is_empty());
    }

    /// Revisione del task 19, I3: il guscio non indovina il ripiego. Senza quello del
    /// runtime (collegamento giù) la fascia non dice né RTL né Land.
    #[test]
    fn the_planned_fallback_comes_only_from_the_runtime() {
        for armed in [true, false] {
            let s = PilotStatus {
                planned_fallback: None,
                armed: Some(armed),
                ..lost()
            };
            let d = one(&s, None).detail;
            assert_eq!(d, "Modo — · ripiego tra 3,2 s: —");
            assert!(!d.contains("RTL") && !d.contains("Land"), "{d}");
        }
    }

    #[test]
    fn resume_hint_names_the_buttons() {
        let config = PadConfig::defaults("03000000", "Joypad di prova");
        assert_eq!(resume_hint(Some(&config)), "A / ✕");
        assert_eq!(resume_hint(None), "—");
    }

    /// L'area delle fasce in un contesto di prova, giro dopo giro, con il tempo del
    /// giro dato: le fasce di `models`, lo stato dell'area e le uscite annotate.
    struct Bench {
        ctx: egui::Context,
        time: f64,
        /// Il bordo sinistro dell'area: spostarlo sposta tutti i pulsanti.
        left: f32,
        models: Vec<BannerModel>,
        st: BandState,
        pilot: Recorder,
    }

    impl Bench {
        fn new(models: Vec<BannerModel>) -> Bench {
            Bench {
                ctx: testkit::context(ThemeKind::Dark, 1.0),
                time: 0.0,
                left: 0.0,
                models,
                st: BandState::default(),
                pilot: Recorder::default(),
            }
        }

        /// Un giro con gli eventi dati, 1/60 s dopo il giro di prima: i testi disegnati.
        fn frame(&mut self, events: Vec<Event>) -> Vec<testkit::Drawn> {
            self.time += 1.0 / 60.0;
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(700.0, 900.0))),
                time: Some(self.time),
                events,
                ..Default::default()
            };
            let t = theme::tokens(ThemeKind::Dark);
            let room = Rect::from_min_max(Pos2::new(self.left, 0.0), Pos2::new(700.0, 900.0));
            let Self {
                models, st, pilot, ..
            } = self;
            let mut output = self.ctx.run_ui(input, |ui| {
                ui.scope_builder(UiBuilder::new().max_rect(room), |ui| {
                    strip(ui, &t, models, None, models.len(), pilot, st);
                    overlay(ui, &t, models, pilot, st, f32::INFINITY, |_| {});
                });
            });
            output.textures_delta.clear();
            testkit::shapes(&output.shapes).texts
        }

        /// Giri senza eventi per `secs` secondi del tempo del giro.
        fn wait(&mut self, secs: f64) {
            let until = self.time + secs;
            while self.time < until {
                self.frame(Vec::new());
            }
        }

        /// Il posto del testo `text`, che c'è al più una volta.
        fn find(&mut self, text: &str) -> Option<Rect> {
            let drawn = self.frame(Vec::new());
            let found: Vec<_> = drawn.iter().filter(|d| d.text == text).collect();
            match found.as_slice() {
                [d] => Some(d.rect),
                [] => None,
                _ => panic!("«{text}» c'è {} volte", found.len()),
            }
        }

        fn texts(&mut self) -> Vec<String> {
            self.frame(Vec::new()).into_iter().map(|d| d.text).collect()
        }

        /// Pressione e rilascio in `at`, in due giri, con il puntatore che resta lì.
        fn press_release(&mut self, at: Pos2) {
            let button = |pressed| Event::PointerButton {
                pos: at,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            };
            self.frame(vec![Event::PointerMoved(at), button(true)]);
            self.frame(vec![button(false)]);
        }

        /// Il centro del pulsante `text`, con il puntatore portato lì e la guardia
        /// passata.
        fn reach(&mut self, text: &str) -> Pos2 {
            let at = self
                .find(text)
                .unwrap_or_else(|| panic!("manca «{text}»"))
                .center();
            self.frame(vec![Event::PointerMoved(at)]);
            self.wait(CLICK_GUARD + 0.05);
            at
        }

        /// Un clic sul pulsante `text` dopo la guardia; poi il puntatore se ne va.
        fn click(&mut self, text: &str) {
            let at = self.reach(text);
            self.press_release(at);
            self.frame(vec![Event::PointerGone]);
        }

        /// Un doppio clic sul pulsante `text`: premi, lascia, premi, lascia, a 50 ms
        /// l'uno dall'altro, nello stesso punto.
        fn double_click(&mut self, text: &str) {
            let at = self.reach(text);
            for pressed in [true, false, true, false] {
                self.time += 0.05 - 1.0 / 60.0;
                self.frame(vec![Event::PointerButton {
                    pos: at,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                }]);
            }
            self.frame(vec![Event::PointerGone]);
        }

        /// Un tasto premuto e lasciato in due giri.
        fn key(&mut self, key: egui::Key) {
            for pressed in [true, false] {
                self.frame(vec![Event::Key {
                    key,
                    physical_key: None,
                    pressed,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                }]);
            }
        }

        fn asked(&self) -> Option<Ask> {
            self.st.pending
        }
    }

    #[test]
    fn banner_kill_mark() {
        let s = PilotStatus {
            kill_unconfirmed: Some(mark(KillCause::NoAnswer, 7)),
            armed: None,
            ..quiet()
        };
        let b = one(&s, MODE);
        assert_eq!(b.tone, BannerTone::Bad);
        assert_eq!(b.kind, BannerKind::KillMark);
        assert_eq!(b.title, "Arresto non confermato: la scheda non ha risposto");
        assert_eq!(
            b.detail,
            "Lo stato vero dei motori è quello dell'HEARTBEAT: ignoto"
        );
        assert_eq!(b.ack, Some(CommandId(7)));
        assert_eq!(b.actions, Actions::Kill);
        // Il seguito dello stesso arresto: motori spenti, avviso, la fascia resta.
        let off = PilotStatus {
            kill_follow_up: Some((CommandId(7), KillFollowUp::MotorsOff { after_return: true })),
            armed: Some(false),
            ..s.clone()
        };
        let b = one(&off, MODE);
        assert_eq!(b.tone, BannerTone::Warn);
        assert_eq!(b.title, "Motori spenti dopo il ritorno della scheda");
        assert!(b.detail.contains("HEARTBEAT: disarmata"), "{}", b.detail);
        assert_eq!(b.ack, Some(CommandId(7)));
        // Un seguito di un altro arresto non cambia niente.
        let other = PilotStatus {
            kill_follow_up: Some((CommandId(3), KillFollowUp::MotorsOff { after_return: true })),
            ..s.clone()
        };
        assert_eq!(one(&other, MODE), one(&s, MODE));
        // «Ho visto», nell'elenco aperto, manda la presa visione con l'id del segno.
        let mut bench = Bench::new(vec![one(&s, MODE)]);
        bench.click("Avvisi (1)");
        bench.click("Ho visto");
        assert_eq!(*bench.pilot.acked.borrow(), [CommandId(7)]);
        assert!(bench.pilot.sent.borrow().is_empty());
    }

    /// Revisione del task 19, I4: con il thread del pilota fermo restano solo il segno
    /// dell'arresto e la fascia del thread fermo, che dice a parole che G-Controller non
    /// farà nessun ripiego; nessun conto alla rovescia, flusso, batteria o levette.
    #[test]
    fn banner_pilot_thread_stopped() {
        let fault = "thread del pilota fermato da un errore interno: prova";
        let s = PilotStatus {
            fault: Some(fault.into()),
            stream_blocked: Some("l'identità della scheda non è confermata".into()),
            neutral_hold: Some("ARMING_SKIPCHK da rileggere".into()),
            ..lost()
        };
        let b = one(&s, MODE);
        assert_eq!(b.tone, BannerTone::Bad);
        assert_eq!(b.kind, BannerKind::Fault);
        assert_eq!(
            b.detail,
            format!(
                "{fault} · Joypad fermo: nessun ripiego da G-Controller, decide il failsafe \
                 della scheda"
            )
        );
        assert!(!b.detail.contains(" tra "), "{}", b.detail);
        assert_eq!(b.actions, Actions::All);
        let battery = PilotStatus {
            fault: Some(fault.into()),
            ..with_battery(8, Some(true))
        };
        assert_eq!(one(&battery, MODE).kind, BannerKind::Fault);
        // Con anche il segno dell'arresto: due fasce, l'arresto per prima.
        let both = PilotStatus {
            kill_unconfirmed: Some(mark(KillCause::LinkLost, 4)),
            ..s.clone()
        };
        let all = banners(&both, MODE, "");
        assert_eq!(all.len(), 2);
        assert_eq!(all[0].kind, BannerKind::KillMark);
        assert_eq!(all[1].detail, b.detail);
        assert_eq!(emergency(&all), Actions::All);
        // «Spegni i motori» chiede conferma, poi manda `Intent::Kill`.
        let mut bench = Bench::new(vec![b]);
        bench.click("Spegni i motori");
        assert_eq!(bench.asked(), Some(Ask::Kill));
        assert!(bench.pilot.sent.borrow().is_empty());
        assert!(bench
            .texts()
            .contains(&"I motori si fermano anche in volo: il drone cade".to_string()));
        bench.click("Sì, spegni i motori");
        assert_eq!(*bench.pilot.sent.borrow(), [Intent::Kill]);
        assert_eq!(bench.asked(), None);
    }

    #[test]
    fn the_mode_buttons_confirm_rtl_and_land_but_not_loiter() {
        let mut bench = Bench::new(vec![one(&lost(), MODE)]);
        bench.click("Loiter");
        assert_eq!(
            *bench.pilot.sent.borrow(),
            [Intent::SetMode(FlightMode::Loiter)]
        );
        bench.click("RTL");
        assert_eq!(bench.asked(), Some(Ask::Rtl));
        assert!(bench.texts().contains(&"Confermi RTL?".to_string()));
        bench.click("Annulla");
        assert_eq!(bench.asked(), None);
        assert_eq!(bench.pilot.sent.borrow().len(), 1);
        bench.click("Land");
        bench.click("Sì, Land");
        assert_eq!(
            bench.pilot.sent.borrow().last(),
            Some(&Intent::SetMode(FlightMode::Land))
        );
        assert_eq!(bench.asked(), None);
    }

    /// Revisione del task 19, I1: con la domanda su RTL o Land aperta «Spegni i motori»
    /// resta al suo posto e apre la sua domanda; la conferma non compare mai dove stava
    /// un pulsante che apre una domanda.
    #[test]
    fn the_kill_stays_in_place_during_a_confirmation() {
        let mut bench = Bench::new(vec![one(&lost(), MODE)]);
        let kill = bench.find("Spegni i motori").expect("Spegni i motori");
        let openers: Vec<Rect> = ["RTL", "Land", "Spegni i motori"]
            .iter()
            .map(|w| bench.find(w).expect("pulsante"))
            .collect();
        for (opener, yes) in [
            ("RTL", "Sì, RTL"),
            ("Land", "Sì, Land"),
            ("Spegni i motori", "Sì, spegni i motori"),
        ] {
            bench.click(opener);
            assert_eq!(bench.find("Spegni i motori"), Some(kill), "{opener}");
            let confirm = bench.find(yes).expect("conferma");
            for o in &openers {
                assert!(!confirm.intersects(*o), "{yes} sopra {o:?}");
            }
            bench.click("Annulla");
        }
        bench.click("RTL");
        bench.click("Spegni i motori");
        assert_eq!(bench.asked(), Some(Ask::Kill));
        assert!(bench.pilot.sent.borrow().is_empty());
    }

    /// Revisione del task 19, I2: le fasce cambiano fra due giri con il puntatore fermo.
    /// I pulsanti della riga restano dove sono: un clic su RTL resta RTL anche se intanto
    /// compare il segno dell'arresto, e «Ho visto» non finisce sotto il puntatore. Una
    /// domanda muore con la sua azione, e solo con lei (revisione 2, N1). RTL, che apre
    /// soltanto una domanda, prende il clic anche appena comparso sotto il puntatore.
    #[test]
    fn the_buttons_keep_their_place_when_the_bands_change() {
        let marked = PilotStatus {
            kill_unconfirmed: Some(mark(KillCause::NoAnswer, 5)),
            ..lost()
        };
        let words = ["RTL", "Land", "Loiter", "Spegni i motori"];
        let mut bench = Bench::new(banners(&lost(), MODE, ""));
        let before: Vec<Rect> = words.iter().map(|w| bench.find(w).expect(w)).collect();
        let rtl = bench.reach("RTL");
        bench.models = banners(&marked, MODE, "");
        bench.press_release(rtl);
        assert!(
            bench.pilot.acked.borrow().is_empty(),
            "«Ho visto» al posto di RTL"
        );
        assert_eq!(bench.asked(), Some(Ask::Rtl));
        let after: Vec<Rect> = words.iter().map(|w| bench.find(w).expect(w)).collect();
        assert_eq!(after, before);
        bench.st.open = true;
        let ack = bench.find("Ho visto").expect("Ho visto");
        assert!(before.iter().all(|b| !b.intersects(ack)));
        // Il joypad torna: resta solo il segno con «Spegni i motori», e la domanda su
        // RTL muore con la sua azione.
        bench.models = banners(
            &PilotStatus {
                kill_unconfirmed: Some(mark(KillCause::NoAnswer, 5)),
                ..quiet()
            },
            MODE,
            "",
        );
        let texts = bench.texts();
        assert_eq!(bench.asked(), None);
        assert!(!texts.contains(&"Confermi RTL?".to_string()));
        assert_eq!(bench.find("Spegni i motori"), Some(before[3]));
        // Una domanda d'arresto resta quando cambiano le fasce, finché l'arresto c'è.
        bench.click("Spegni i motori");
        assert_eq!(bench.asked(), Some(Ask::Kill));
        bench.models = banners(&marked, MODE, "");
        bench.frame(Vec::new());
        assert_eq!(bench.asked(), Some(Ask::Kill));
        // La riga compare sotto il puntatore fermo: RTL apre la sua domanda al primo
        // clic, e niente parte.
        let mut bench = Bench::new(banners(
            &PilotStatus {
                neutral_hold: Some("ARMING_SKIPCHK da rileggere".into()),
                ..quiet()
            },
            MODE,
            "",
        ));
        bench.frame(Vec::new());
        bench.models = banners(&lost(), MODE, "");
        let rtl = bench.find("RTL").expect("RTL").center();
        bench.frame(vec![Event::PointerMoved(rtl)]);
        bench.press_release(rtl);
        assert_eq!(bench.asked(), Some(Ask::Rtl), "primo clic perso");
        assert!(bench.pilot.sent.borrow().is_empty());
    }

    /// Revisione del task 19, I2: un doppio clic su ogni pulsante della fascia non
    /// conferma mai niente: RTL, Land e «Spegni i motori» aprono solo la domanda,
    /// Loiter manda solo Loiter, «Ho visto» solo la presa visione. A proteggere qui è la
    /// geometria, non la guardia: la conferma sta nella riga sotto, mai sotto il pulsante
    /// che l'ha aperta (la guardia la provano `an_early_click_on_an_executing_button_is_refused_and_said`
    /// e `the_keyboard_works_without_the_mouse`).
    #[test]
    fn a_double_click_confirms_nothing() {
        let s = PilotStatus {
            kill_unconfirmed: Some(mark(KillCause::NoAnswer, 6)),
            ..lost()
        };
        for word in ["RTL", "Land", "Loiter", "Spegni i motori", "Ho visto"] {
            let mut bench = Bench::new(banners(&s, MODE, ""));
            bench.st.open = true;
            bench.double_click(word);
            let sent = bench.pilot.sent.borrow().clone();
            let loiter = [Intent::SetMode(FlightMode::Loiter)];
            assert!(
                sent.is_empty() || (word == "Loiter" && sent.iter().all(|i| loiter.contains(i))),
                "{word}: {sent:?}"
            );
        }
        // Anche sulla conferma, che dopo il primo clic sparisce: niente di più.
        let mut bench = Bench::new(banners(&s, MODE, ""));
        bench.click("RTL");
        bench.double_click("Sì, RTL");
        assert_eq!(
            *bench.pilot.sent.borrow(),
            [Intent::SetMode(FlightMode::Rtl)]
        );
    }

    /// Revisione 2 del task 19, N1: la domanda di conferma muore solo quando la sua
    /// azione non è più offerta. La batteria del joypad che oscilla fra 9 e 10 % a ogni
    /// giro e il flusso bloccato che compare fra la pressione e il rilascio non la
    /// toccano: «Sì, spegni i motori» manda l'arresto.
    #[test]
    fn a_confirmation_lives_while_its_action_is_offered() {
        let flicker = |pct: u8, blocked: bool| {
            let lost = lost();
            let s = PilotStatus {
                state: lost.state,
                countdown: lost.countdown,
                planned_fallback: lost.planned_fallback,
                stream_blocked: blocked.then(|| "il flusso è fermo nel worker".to_string()),
                ..with_battery(pct, Some(true))
            };
            banners(&s, MODE, "")
        };
        let mut bench = Bench::new(flicker(10, false));
        bench.click("Spegni i motori");
        assert_eq!(bench.asked(), Some(Ask::Kill));
        for n in 0..40 {
            bench.models = flicker(if n % 2 == 0 { 9 } else { 10 }, n % 7 == 3);
            bench.frame(Vec::new());
            assert_eq!(bench.asked(), Some(Ask::Kill), "giro {n}");
        }
        let at = bench
            .find("Sì, spegni i motori")
            .expect("Sì, spegni i motori")
            .center();
        let button = |pressed| Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        bench.frame(vec![Event::PointerMoved(at), button(true)]);
        bench.models = flicker(9, true);
        bench.frame(vec![button(false)]);
        assert_eq!(*bench.pilot.sent.borrow(), [Intent::Kill]);
    }

    /// Revisione 2 del task 19, guardia: i pulsanti che aprono soltanto una domanda (RTL,
    /// Land, «Spegni i motori») prendono il primo clic, anche appena comparsi sotto il
    /// puntatore fermo: il primo clic del pilota nel momento peggiore vale sempre.
    #[test]
    fn the_openers_take_the_first_click() {
        for (word, ask) in [
            ("RTL", Ask::Rtl),
            ("Land", Ask::Land),
            ("Spegni i motori", Ask::Kill),
        ] {
            let mut bench = Bench::new(banners(
                &PilotStatus {
                    neutral_hold: Some("ARMING_SKIPCHK da rileggere".into()),
                    ..quiet()
                },
                MODE,
                "",
            ));
            bench.frame(Vec::new());
            bench.models = banners(&lost(), MODE, "");
            let at = bench.find(word).expect(word).center();
            bench.press_release(at);
            assert_eq!(bench.asked(), Some(ask), "{word}");
            assert!(bench.pilot.sent.borrow().is_empty(), "{word}");
        }
    }

    /// Revisione 2 del task 19, guardia, e revisione 3, I1: i pulsanti che fanno (le
    /// conferme e Loiter), comparsi o spostati sotto il puntatore, non prendono un clic
    /// cominciato meno di `CLICK_GUARD` dopo, e lo dicono a parole accanto a sé, nella
    /// loro riga; il clic dopo vale. Comparsi o spostati altrove, prendono subito il
    /// primo clic: il «Sì, spegni i motori» voluto e veloce del pilota vale.
    #[test]
    fn an_early_click_on_an_executing_button_is_refused_and_said() {
        const SAID: &str = "Clic non preso: premi di nuovo";
        let said = |bench: &mut Bench| bench.find(SAID);
        // «Spegni i motori», poi il puntatore che arriva sul «Sì» e lo preme 0,1 s dopo
        // la sua comparsa: l'arresto parte.
        let mut bench = Bench::new(banners(&lost(), MODE, ""));
        bench.click("Spegni i motori");
        let yes = bench
            .find("Sì, spegni i motori")
            .expect("Sì, spegni i motori")
            .center();
        bench.wait(0.1);
        bench.frame(vec![Event::PointerMoved(yes)]);
        bench.press_release(yes);
        assert_eq!(
            *bench.pilot.sent.borrow(),
            [Intent::Kill],
            "conferma veloce persa"
        );
        assert_eq!(said(&mut bench), None);
        // La domanda aperta con la tastiera (Tab fino a «Spegni i motori», Invio), con
        // il puntatore fermo dove compare il «Sì», e un clic subito: scartato, con le
        // parole nella riga della domanda, dopo «Annulla».
        let mut bench = Bench::new(banners(&lost(), MODE, ""));
        bench.frame(vec![Event::PointerMoved(yes)]);
        bench.wait(CLICK_GUARD + 0.05);
        for _ in 0..4 {
            bench.key(egui::Key::Tab);
        }
        bench.key(egui::Key::Enter);
        assert_eq!(bench.asked(), Some(Ask::Kill));
        assert_eq!(
            bench.find("Sì, spegni i motori").map(|r| r.center()),
            Some(yes)
        );
        bench.press_release(yes);
        assert!(bench.pilot.sent.borrow().is_empty(), "preso nella guardia");
        assert_eq!(bench.asked(), Some(Ask::Kill));
        let sign = said(&mut bench).expect("nessun segno");
        let cancel = bench.find("Annulla").expect("Annulla");
        assert!(
            sign.left() > cancel.right() && (sign.center().y - cancel.center().y).abs() < 4.0,
            "segno {sign:?} fuori dalla riga della domanda ({cancel:?})"
        );
        bench.click("Sì, spegni i motori");
        assert_eq!(*bench.pilot.sent.borrow(), [Intent::Kill]);
        // Loiter spostato sotto il puntatore fermo (l'area si sposta di 10 pt) e
        // cliccato subito: scartato, con le parole dopo Loiter, nella sua riga.
        let mut bench = Bench::new(banners(&lost(), MODE, ""));
        let at = bench.reach("Loiter");
        bench.left = 10.0;
        let moved = bench.find("Loiter").expect("Loiter");
        assert!(moved.contains(at));
        bench.press_release(at);
        assert!(
            bench.pilot.sent.borrow().is_empty(),
            "Loiter spostato preso"
        );
        let sign = said(&mut bench).expect("nessun segno");
        assert!(
            sign.left() > moved.right() && (sign.center().y - moved.center().y).abs() < 4.0,
            "segno {sign:?} lontano da Loiter ({moved:?})"
        );
        bench.click("Loiter");
        assert_eq!(
            *bench.pilot.sent.borrow(),
            [Intent::SetMode(FlightMode::Loiter)]
        );
        assert_eq!(said(&mut bench), None, "segno rimasto");
        // Loiter spostato altrove (40 pt, lontano dal puntatore): il puntatore ci arriva
        // e il primo clic vale.
        let mut bench = Bench::new(banners(&lost(), MODE, ""));
        let at = bench.reach("Loiter");
        bench.left = 40.0;
        let moved = bench.find("Loiter").expect("Loiter");
        assert!(!moved.contains(at));
        bench.press_release(moved.center());
        assert_eq!(
            *bench.pilot.sent.borrow(),
            [Intent::SetMode(FlightMode::Loiter)]
        );
    }

    /// Revisione 2 del task 19, guardia: con la tastiera (Tab fino a Loiter, poi Invio)
    /// la guardia si misura dal giro del tasto, senza clic del mouse: vale dopo la
    /// guardia, non vale subito dopo uno spostamento.
    #[test]
    fn the_keyboard_works_without_the_mouse() {
        let mut bench = Bench::new(banners(&lost(), MODE, ""));
        bench.wait(CLICK_GUARD + 0.05);
        for _ in 0..3 {
            bench.key(egui::Key::Tab);
        }
        bench.key(egui::Key::Enter);
        assert_eq!(
            *bench.pilot.sent.borrow(),
            [Intent::SetMode(FlightMode::Loiter)]
        );
        bench.left = 40.0;
        bench.frame(Vec::new());
        bench.key(egui::Key::Enter);
        assert_eq!(bench.pilot.sent.borrow().len(), 1, "preso nella guardia");
        bench.wait(CLICK_GUARD + 0.05);
        bench.key(egui::Key::Enter);
        assert_eq!(bench.pilot.sent.borrow().len(), 2);
    }

    #[test]
    fn the_handle_sends_the_kill_from_the_banner() {
        let (handle, mut stepper) = stepped_pilot();
        let at = Instant::now();
        stepper.set_clock(at);
        PilotControls::send(&handle, Intent::Kill);
        stepper.step(at);
        assert_eq!(stepper.kill_press_times(), [at]);
    }

    #[test]
    fn banner_stream_blocked_and_neutral_hold() {
        let s = PilotStatus {
            stream_blocked: Some("l'identità della scheda non è confermata".into()),
            ..quiet()
        };
        let b = one(&s, MODE);
        assert_eq!(b.tone, BannerTone::Bad);
        assert_eq!(b.detail, "l'identità della scheda non è confermata");
        let s = PilotStatus {
            neutral_hold: Some("ARMING_SKIPCHK da rileggere".into()),
            ..quiet()
        };
        let b = one(&s, MODE);
        assert_eq!(b.tone, BannerTone::Warn);
        assert_eq!(b.title, "Levette neutre");
        assert_eq!(b.detail, "ARMING_SKIPCHK da rileggere");
        assert_eq!(b.actions, Actions::None);
        assert!(banners(&quiet(), MODE, "").is_empty());
    }

    #[test]
    fn the_alarm_beeps_every_two_seconds_while_bad() {
        let t0 = Instant::now();
        let at = |ms| t0 + Duration::from_millis(ms);
        let mut clock = BeepClock::default();
        assert!(!clock.due(false, at(0)));
        assert!(clock.due(true, at(1000)));
        assert!(!clock.due(true, at(2900)));
        assert!(clock.due(true, at(3000)));
        assert!(!clock.due(true, at(4000)));
        // Finita la fascia, la prossima suona subito.
        assert!(!clock.due(false, at(4500)));
        assert!(clock.due(true, at(4600)));
    }

    static BEEPS: AtomicUsize = AtomicUsize::new(0);

    fn count_beep() {
        BEEPS.fetch_add(1, Ordering::SeqCst);
    }

    /// Revisione del task 19, I7: l'allarme segue lo stato del runtime, senza giri
    /// dell'interfaccia. Con il runtime a passi: niente finché tutto va, poi il thread
    /// del pilota si ferma (un allarme) e suona subito e ogni 2 s, una volta per
    /// scadenza anche con dieci letture al secondo. Il thread dell'allarme suona da
    /// solo e si unisce quando cade.
    #[test]
    fn the_alarm_follows_the_runtime_without_frames() {
        let (handle, mut stepper) = stepped_pilot();
        let t0 = Instant::now();
        stepper.step(t0);
        let mut clock = BeepClock::default();
        assert!(!clock.due(alarming(&handle.status()), t0));
        stepper.crash_next();
        assert!(!stepper.step(t0 + Duration::from_millis(20)));
        let mut beeps = Vec::new();
        for ms in (100..=4100).step_by(100) {
            if clock.due(alarming(&handle.status()), t0 + Duration::from_millis(ms)) {
                beeps.push(ms);
            }
        }
        assert_eq!(beeps, [100, 2100, 4100]);
        let alarm = AlarmThread::spawn(handle.downgrade(), count_beep);
        let deadline = Instant::now() + Duration::from_secs(10);
        while BEEPS.load(Ordering::SeqCst) == 0 {
            assert!(Instant::now() < deadline, "l'allarme non suona");
            thread::yield_now();
        }
        drop(alarm);
        // Con il suono vero (nelle prove non fa niente) il thread parte e si unisce.
        let pilot = stepped_pilot().0;
        drop(AlarmThread::spawn(pilot.downgrade(), alarm_beep));
    }

    fn no_beep() {}

    /// Revisione 2 del task 19, m4: alla chiusura l'allarme non tiene vivo «gc-pilot».
    /// Caduta la maniglia del pilota, il thread del pilota finisce (il joypad che teneva
    /// non è più di nessuno) anche con l'allarme ancora acceso, e l'allarme finisce da
    /// solo: tutti e due i thread finiscono.
    #[test]
    fn both_threads_end_when_the_pilot_is_dropped() {
        let slot = PadSlot::new();
        let pilot = PilotRuntime::start(
            Gcs::start(Box::new(|| {})),
            Arc::clone(&slot),
            PadStore::in_memory(),
            RuntimeOptions {
                sim: true,
                aux: Vec::new(),
                fake_pad: false,
            },
        );
        let alarm = AlarmThread::spawn(pilot.downgrade(), no_beep);
        assert!(!alarm.finished());
        drop(pilot);
        let deadline = Instant::now() + Duration::from_secs(10);
        while Arc::strong_count(&slot) > 1 || !alarm.finished() {
            assert!(
                Instant::now() < deadline,
                "thread vivi: gc-pilot {}, gc-allarme {}",
                Arc::strong_count(&slot) > 1,
                !alarm.finished()
            );
            thread::sleep(Duration::from_millis(5));
        }
        drop(alarm);
    }

    /// Uno stato della fascia per le prove di disegno: lo stato del pilota, la domanda
    /// di conferma aperta, se l'elenco è aperto e il pulsante con un clic appena
    /// scartato dalla guardia (le parole di `REFUSED` accanto).
    pub(crate) struct Case {
        pub(crate) name: &'static str,
        pub(crate) status: PilotStatus,
        pub(crate) ask: Option<Ask>,
        pub(crate) open: bool,
        pub(crate) refused: Option<String>,
    }

    impl Case {
        /// Lo stato dell'area come dopo i clic: la domanda e l'elenco aperti, e il clic
        /// scartato al tempo del giro 0 (le parole restano `REFUSED_FOR`).
        pub(crate) fn band_state(&self) -> BandState {
            BandState {
                pending: self.ask,
                open: self.open,
                refused: self.refused.clone().map(|key| (0.0, key)),
                ..BandState::default()
            }
        }
    }

    /// Ogni stato della fascia, con le domande di conferma aperte, i clic scartati dalla
    /// guardia e, per il caso peggiore, con l'elenco aperto.
    pub(crate) fn every_state() -> Vec<Case> {
        let mut cases: Vec<Case> = closed_states()
            .into_iter()
            .map(|(name, status, ask)| Case {
                name,
                status,
                ask,
                open: false,
                refused: None,
            })
            .collect();
        let everything = cases
            .iter()
            .find(|c| c.name == "tutto insieme")
            .map(|c| c.status.clone())
            .unwrap_or_else(|| unreachable!());
        for (name, ask) in [
            ("tutto insieme, aperto", None),
            ("tutto insieme, aperto, conferma arresto", Some(Ask::Kill)),
        ] {
            cases.push(Case {
                name,
                status: everything.clone(),
                ask,
                open: true,
                refused: None,
            });
        }
        // Le parole di un clic scartato accanto a ogni pulsante che fa, nel caso più
        // largo: Loiter nella striscia, «Sì, spegni i motori» nella riga della domanda,
        // «Ho visto» nella prima fascia dell'elenco aperto (il segno dell'arresto 2).
        for (name, ask, open, key) in [
            (
                "tutto insieme, Loiter scartato",
                None,
                false,
                LOITER.to_string(),
            ),
            (
                "tutto insieme, conferma arresto scartata",
                Some(Ask::Kill),
                false,
                YES_KILL.to_string(),
            ),
            (
                "tutto insieme, «Ho visto» scartato",
                None,
                true,
                seen_key(CommandId(2)),
            ),
        ] {
            cases.push(Case {
                name,
                status: everything.clone(),
                ask,
                open,
                refused: Some(key),
            });
        }
        cases
    }

    /// Ogni stato della fascia con l'elenco chiuso.
    fn closed_states() -> Vec<(&'static str, PilotStatus, Option<Ask>)> {
        let now = Instant::now();
        let long = "il worker scarta il flusso: la scheda collegata non è quella \
                    dell'attivazione, e l'identità va confermata di nuovo prima di riprendere";
        let mut cases = vec![
            ("perso", lost(), None),
            ("perso, conferma RTL", lost(), Some(Ask::Rtl)),
            ("perso, conferma Land", lost(), Some(Ask::Land)),
            ("perso, conferma arresto", lost(), Some(Ask::Kill)),
            (
                "perso senza collegamento",
                PilotStatus {
                    planned_fallback: None,
                    ..lost()
                },
                None,
            ),
            (
                "ripiego",
                PilotStatus {
                    state: SafetyState::Fallback {
                        since: now,
                        kind: FallbackKind::AlreadyReturning,
                    },
                    mapping_changed: true,
                    ..quiet()
                },
                None,
            ),
            (
                "attesa della ripresa",
                PilotStatus {
                    state: SafetyState::AwaitResume {
                        since: now,
                        kind: None,
                    },
                    countdown: Some(Duration::from_millis(4100)),
                    planned_fallback: Some(FallbackKind::Land),
                    ..quiet()
                },
                None,
            ),
            ("batteria bassa", with_battery(18, Some(true)), None),
            ("batteria scarica", with_battery(8, None), None),
            (
                "levette neutre",
                PilotStatus {
                    neutral_hold: Some(long.into()),
                    ..quiet()
                },
                None,
            ),
            (
                "pilota fermo",
                PilotStatus {
                    kill_unconfirmed: Some(mark(KillCause::LinkReopened, 3)),
                    fault: Some("thread del pilota fermato da un errore interno: indice".into()),
                    ..quiet()
                },
                Some(Ask::Kill),
            ),
        ];
        for (name, cause) in [
            ("arresto senza risposta", KillCause::NoAnswer),
            ("arresto con la scheda cambiata", KillCause::BoardChanged),
            ("arresto dopo una chiusura da qui", KillCause::UserReset),
        ] {
            cases.push((
                name,
                PilotStatus {
                    kill_unconfirmed: Some(mark(cause, 9)),
                    kill_follow_up: Some((
                        CommandId(9),
                        KillFollowUp::NotResent("la pressione è di più di 5 s fa"),
                    )),
                    ..quiet()
                },
                None,
            ));
        }
        // Il caso peggiore vero: arresto, flusso bloccato, joypad perso, batteria
        // scarica e levette neutre, con il joypad vivo (la batteria si legge).
        let lost = lost();
        let everything = PilotStatus {
            kill_unconfirmed: Some(mark(KillCause::LinkReopened, 2)),
            kill_follow_up: Some((CommandId(2), KillFollowUp::MotorsOff { after_return: true })),
            stream_blocked: Some(long.into()),
            neutral_hold: Some(long.into()),
            state: lost.state,
            countdown: lost.countdown,
            planned_fallback: lost.planned_fallback,
            ..with_battery(7, Some(true))
        };
        for (name, ask) in [
            ("tutto insieme", None),
            ("tutto insieme, conferma RTL", Some(Ask::Rtl)),
            ("tutto insieme, conferma arresto", Some(Ask::Kill)),
        ] {
            cases.push((name, everything.clone(), ask));
        }
        cases
    }

    /// La striscia e, sotto, l'elenco come li disegna il guscio, in una finestra alta
    /// `size.y`: l'elenco alto al più quello che resta. Dà il posto della striscia.
    pub(crate) fn draw_zone(
        ui: &mut Ui,
        t: &Tokens,
        models: &[BannerModel],
        pilot: &dyn PilotControls,
        st: &mut BandState,
    ) -> Rect {
        let top = ui.cursor().top();
        strip(ui, t, models, None, models.len(), pilot, st);
        let strip_rect = Rect::from_min_max(
            egui::pos2(ui.min_rect().left(), top),
            egui::pos2(ui.min_rect().right(), ui.min_rect().bottom()),
        );
        if overlay_open(st) {
            ui.add_space(BANNER_GAP);
            let room = ui.available_height();
            overlay(ui, t, models, pilot, st, room, |_| {});
        }
        strip_rect
    }

    /// I testi di un disegno senza le righe dell'elenco tagliate dal suo bordo (scorrono:
    /// si vedono intere scorrendo); tutti gli altri restano. Il ritaglio di fuori è quello
    /// di «Spegni i motori», nella striscia.
    pub(crate) fn without_scrolled_cuts(texts: &mut Vec<testkit::Drawn>) {
        let Some(outer) = texts
            .iter()
            .find(|d| d.text == "Spegni i motori")
            .map(|d| d.clip)
        else {
            return;
        };
        texts.retain(|d| d.clip == outer || d.clip.expand(0.5).contains_rect(d.rect));
    }

    /// La striscia (e l'elenco, quando è aperto) di ogni stato, nell'area della pagina
    /// più stretta (binario largo), alle due finestre, nei due temi e a tutte le scale:
    /// nessun testo accorciato, tagliato o sovrapposto, nessun testo sopra un'icona o a
    /// cavallo di un pulsante; la striscia è sempre alta `strip_height`, e «Spegni i
    /// motori» c'è sempre quando una fascia lo vuole.
    #[test]
    fn every_banner_state_draws_whole() {
        let pilot = Recorder::default();
        for c in every_state() {
            let name = c.name;
            let models = banners(&c.status, MODE, "Start / Options + Back / Create");
            assert!(!models.is_empty(), "{name}");
            for size in testkit::SIZES {
                for kind in [ThemeKind::Dark, ThemeKind::Light] {
                    let t = theme::tokens(kind);
                    for ppp in testkit::SCALES {
                        let ctx = testkit::context(kind, ppp);
                        let mut st = c.band_state();
                        let case = testkit::case(size, kind, ppp, name);
                        let mut strip_rect = Rect::NOTHING;
                        let mut height = 0.0;
                        let mut shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                            height = strip_height(ui);
                            strip_rect = draw_zone(ui, &t, &models, &pilot, &mut st);
                        });
                        assert!(
                            (strip_rect.height() - height).abs() < 0.5,
                            "{case}: striscia alta {} invece di {height}",
                            strip_rect.height()
                        );
                        without_scrolled_cuts(&mut shot.texts);
                        testkit::check(&shot, &case);
                        assert_eq!(
                            shot.texts.iter().any(|d| d.text == REFUSED),
                            c.refused.is_some(),
                            "{case}: parole del clic scartato"
                        );
                        if emergency(&models) != Actions::None {
                            assert!(
                                shot.texts.iter().any(|d| d.text == "Spegni i motori"),
                                "{case}: manca «Spegni i motori»"
                            );
                        }
                        if c.open {
                            assert!(
                                shot.texts.iter().any(|d| d.text == "Nascondi"),
                                "{case}: manca «Nascondi»"
                            );
                        }
                    }
                }
            }
        }
        assert!(pilot.sent.borrow().is_empty());
    }

    /// La striscia è sempre alta uguale: con una fascia, con tutte, con la domanda aperta
    /// e con l'elenco aperto. Nell'elenco aperto ogni fascia è intera.
    #[test]
    fn the_strip_keeps_its_height_and_the_list_opens_below() {
        let everything = every_state()
            .into_iter()
            .find(|c| c.name == "tutto insieme")
            .map(|c| c.status)
            .unwrap_or_else(|| unreachable!());
        let all = banners(&everything, MODE, "");
        assert_eq!(all.len(), 5);
        let one = banners(&lost(), MODE, "");
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let pilot = Recorder::default();
        let size = testkit::SIZES[0];
        let draw = |models: &[BannerModel], st: &mut BandState| {
            let mut rect = Rect::NOTHING;
            let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                rect = draw_zone(ui, &t, models, &pilot, st);
            });
            (shot, rect)
        };
        let has = |shot: &testkit::Shot, text: &str| shot.texts.iter().any(|d| d.text == text);
        let (shot, base) = draw(&one, &mut BandState::default());
        assert!(has(&shot, "Avvisi (1)"));
        let mut st = BandState::default();
        let (shot, rect) = draw(&all, &mut st);
        assert_eq!(rect, base);
        assert!(has(&shot, "Avvisi (5)"));
        assert!(has(&shot, "Spegni i motori"));
        assert!(
            !has(&shot, &all[4].title),
            "l'ultima fascia sta nell'elenco"
        );
        st.pending = Some(Ask::Kill);
        let (shot, rect) = draw(&all, &mut st);
        assert_eq!(rect, base);
        assert!(has(&shot, "Sì, spegni i motori"));
        st.pending = None;
        st.open = true;
        let (shot, rect) = draw(&all, &mut st);
        assert_eq!(rect, base);
        assert!(has(&shot, "Nascondi"));
        for m in &all[..2] {
            assert!(has(&shot, &m.title), "manca «{}»", m.title);
        }
    }
}
