//! Gesti dei pulsanti del joypad: riconoscimento (pressione, doppia, tenuta,
//! combinazione), mappa predefinita e controllo dei conflitti.
//!
//! Logica pura: il tempo arriva da fuori, con gli istanti dei fronti e di `tick`.
//! Tempi e gesti sono «scelte della procedura» (`Joypad_Sicurezza.md`, «Gesti e
//! classi di rischio»): l'interfaccia li mostra e non li cambia.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use super::types::{
    Action, Binding, ButtonEdge, ButtonMap, FlightMode, Gesture, GestureKind, PadButton, RiskClass,
};
use super::LIFE_SILENCE;

/// Durata massima di una pressione semplice: tenuto più a lungo, il rilascio non vale.
pub const PRESS_MAX: Duration = Duration::from_secs(1);
/// Tempo massimo fra il primo rilascio e la seconda pressione di una doppia.
pub const DOUBLE_WINDOW: Duration = Duration::from_millis(300);
/// Tempo massimo fra le pressioni dei due pulsanti di una combinazione.
pub const COMBO_WINDOW: Duration = Duration::from_millis(300);

/// Azioni che ogni mappa deve avere, nell'ordine in cui si segnalano.
const REQUIRED: [Action; 3] = [Action::Kill, Action::ArmDisarm, Action::Resume];

/// Tempo di tenuta di un'azione: tenute e combinazioni scattano dopo questo tempo.
/// Zero per le azioni che vanno solo su pressioni.
pub fn hold_time(a: &Action) -> Duration {
    match a {
        Action::ArmDisarm | Action::Takeoff => Duration::from_millis(1500),
        Action::Kill
        | Action::Resume
        | Action::Mode(FlightMode::Rtl | FlightMode::Land | FlightMode::SmartRtl) => {
            Duration::from_secs(1)
        }
        Action::Mode(_) | Action::DriveToggle | Action::Aux { .. } => Duration::ZERO,
    }
}

/// Gesti ammessi per un'azione, dalla sua classe di rischio.
pub fn allowed(a: &Action) -> &'static [GestureKind] {
    match a.class() {
        RiskClass::Critical => &[GestureKind::Combo],
        RiskClass::High => &[GestureKind::Hold, GestureKind::Combo],
        RiskClass::Medium => &[GestureKind::Press],
        RiskClass::Low => &[GestureKind::Press, GestureKind::DoublePress],
    }
}

/// L'unico profilo pronto: la tabella «Pulsanti predefiniti» della spec.
pub fn default_map() -> ButtonMap {
    use PadButton::*;
    let b = |action, gesture| Binding { action, gesture };
    ButtonMap {
        bindings: vec![
            b(
                Action::ArmDisarm,
                Gesture::Combo(LeftShoulder, RightShoulder),
            ),
            b(Action::Kill, Gesture::Combo(Back, Start)),
            b(Action::Resume, Gesture::Hold(South)),
            b(Action::Mode(FlightMode::Rtl), Gesture::Hold(East)),
            b(Action::Mode(FlightMode::Land), Gesture::Hold(West)),
            b(Action::Mode(FlightMode::Loiter), Gesture::Press(North)),
            b(Action::Mode(FlightMode::AltHold), Gesture::Press(DpadUp)),
            b(Action::Mode(FlightMode::PosHold), Gesture::Press(DpadLeft)),
            b(Action::Mode(FlightMode::Brake), Gesture::Press(DpadRight)),
            b(Action::DriveToggle, Gesture::Press(DpadDown)),
        ],
    }
}

/// Un problema della mappa dei pulsanti: una mappa con problemi non si salva.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MapIssue {
    /// Manca un'azione obbligatoria.
    MissingRequired(Action),
    /// Il gesto non è fra quelli ammessi per la classe dell'azione.
    NotAllowed(Binding),
    /// Due azioni hanno lo stesso gesto.
    SameGesture(Binding, Binding),
    /// Un pulsante ha insieme la pressione semplice e la doppia.
    PressAndDouble(PadButton),
    /// Un pulsante di una combinazione ha anche un gesto suo.
    ComboButtonInUse { combo: Binding, button: PadButton },
    /// Una combinazione con lo stesso pulsante due volte.
    ComboOfOneButton(Binding),
    /// Un'altra combinazione usa un pulsante della combinazione di «Spegni i motori»:
    /// potrebbe partire al suo posto.
    KillButtonShared {
        kill: Binding,
        other: Binding,
        button: PadButton,
    },
}

impl MapIssue {
    /// Il problema in italiano, per l'editor delle mappe.
    pub fn text(&self) -> String {
        match self {
            MapIssue::MissingRequired(a) => {
                format!("{}: l'azione è obbligatoria, assegnale un gesto", a.name())
            }
            MapIssue::NotAllowed(b) => {
                let serve = match b.action.class() {
                    RiskClass::Critical => "una combinazione di due pulsanti",
                    RiskClass::High => "una tenuta o una combinazione di due pulsanti",
                    RiskClass::Medium => "una pressione semplice",
                    RiskClass::Low => "una pressione semplice o doppia",
                };
                format!("{}: serve {serve}", b.action.name())
            }
            MapIssue::SameGesture(a, b) => format!(
                "{} e {} hanno lo stesso gesto: {}",
                a.action.name(),
                b.action.name(),
                gesture_text(&a.gesture)
            ),
            MapIssue::PressAndDouble(p) => format!(
                "{}: non può avere insieme la pressione semplice e la doppia",
                button_name(*p)
            ),
            MapIssue::ComboButtonInUse { combo, button } => format!(
                "{} sta nella combinazione di {}: non può avere azioni sue",
                button_name(*button),
                combo.action.name()
            ),
            MapIssue::ComboOfOneButton(b) => format!(
                "{}: la combinazione vuole due pulsanti diversi",
                b.action.name()
            ),
            MapIssue::KillButtonShared {
                kill,
                other,
                button,
            } => format!(
                "{} sta nella combinazione di {k} e in quella di {}: i pulsanti di {k} \
                 sono solo suoi",
                button_name(*button),
                other.action.name(),
                k = kill.action.name()
            ),
        }
    }
}

/// Nome del pulsante, con le scritte Xbox e PlayStation (anche per la fascia del guscio).
pub fn button_name(b: PadButton) -> &'static str {
    match b {
        PadButton::South => "A / ✕",
        PadButton::East => "B / ○",
        PadButton::West => "X / □",
        PadButton::North => "Y / △",
        PadButton::Back => "Back / Create",
        PadButton::Guide => "Guide / PS",
        PadButton::Start => "Start / Options",
        PadButton::LeftStick => "L3",
        PadButton::RightStick => "R3",
        PadButton::LeftShoulder => "LB / L1",
        PadButton::RightShoulder => "RB / R1",
        PadButton::DpadUp => "croce su",
        PadButton::DpadDown => "croce giù",
        PadButton::DpadLeft => "croce sinistra",
        PadButton::DpadRight => "croce destra",
        PadButton::Misc1 => "Misc",
        PadButton::Touchpad => "touchpad",
        PadButton::LeftTrigger => "LT / L2",
        PadButton::RightTrigger => "RT / R2",
    }
}

/// Il gesto in italiano.
fn gesture_text(g: &Gesture) -> String {
    match *g {
        Gesture::Press(b) => format!("pressione di {}", button_name(b)),
        Gesture::DoublePress(b) => format!("doppia pressione di {}", button_name(b)),
        Gesture::Hold(b) => format!("{} tenuto", button_name(b)),
        Gesture::Combo(a, b) => format!("{} e {} insieme", button_name(a), button_name(b)),
    }
}

/// Il gesto con la combinazione in ordine fisso: `Combo(a, b)` e `Combo(b, a)` sono
/// lo stesso gesto.
fn normalized(g: Gesture) -> Gesture {
    match g {
        Gesture::Combo(a, b) if b < a => Gesture::Combo(b, a),
        other => other,
    }
}

/// Pulsante di un gesto di un pulsante solo; `None` per le combinazioni.
fn single_button(g: &Gesture) -> Option<PadButton> {
    match *g {
        Gesture::Press(b) | Gesture::DoublePress(b) | Gesture::Hold(b) => Some(b),
        Gesture::Combo(..) => None,
    }
}

/// Controlla la mappa con le regole dell'editor; vuoto se la mappa va bene.
pub fn validate(map: &ButtonMap) -> Vec<MapIssue> {
    let bs = &map.bindings;
    let mut issues: Vec<MapIssue> = REQUIRED
        .iter()
        .filter(|r| !bs.iter().any(|b| &b.action == *r))
        .cloned()
        .map(MapIssue::MissingRequired)
        .collect();
    for b in bs {
        if let Gesture::Combo(x, y) = b.gesture {
            if x == y {
                issues.push(MapIssue::ComboOfOneButton(b.clone()));
            }
        }
        if !allowed(&b.action).contains(&b.gesture.kind()) {
            issues.push(MapIssue::NotAllowed(b.clone()));
        }
    }
    for (i, a) in bs.iter().enumerate() {
        for b in &bs[i + 1..] {
            if normalized(a.gesture) == normalized(b.gesture) {
                issues.push(MapIssue::SameGesture(a.clone(), b.clone()));
            }
        }
    }
    for p in PadButton::ALL {
        let ha = |g: Gesture| bs.iter().any(|b| b.gesture == g);
        if ha(Gesture::Press(p)) && ha(Gesture::DoublePress(p)) {
            issues.push(MapIssue::PressAndDouble(p));
        }
    }
    for combo in bs {
        let Gesture::Combo(x, y) = combo.gesture else {
            continue;
        };
        let pulsanti = if x == y { vec![x] } else { vec![x, y] };
        for p in pulsanti {
            if bs.iter().any(|b| single_button(&b.gesture) == Some(p)) {
                issues.push(MapIssue::ComboButtonInUse {
                    combo: combo.clone(),
                    button: p,
                });
            }
        }
    }
    // I pulsanti della combinazione di «Spegni i motori» sono solo suoi: un'altra
    // combinazione su uno di essi potrebbe partire al suo posto. Lo stesso gesto
    // esatto è già `SameGesture`.
    for kill in bs.iter().filter(|b| b.action == Action::Kill) {
        let Gesture::Combo(x, y) = kill.gesture else {
            continue;
        };
        for other in bs.iter().filter(|b| b.action != Action::Kill) {
            if !matches!(other.gesture, Gesture::Combo(..))
                || normalized(other.gesture) == normalized(kill.gesture)
            {
                continue;
            }
            let suoi = other.gesture.buttons();
            let pulsanti = if x == y { vec![x] } else { vec![x, y] };
            for p in pulsanti.into_iter().filter(|p| suoi.contains(p)) {
                issues.push(MapIssue::KillButtonShared {
                    kill: kill.clone(),
                    other: other.clone(),
                    button: p,
                });
            }
        }
    }
    issues
}

/// Le associazioni che il motore usa: quelle senza problemi. Una mappa che non ha
/// passato `validate` non fa mai scattare un gesto non ammesso o ambiguo.
/// Un'eccezione: «Spegni i motori» su una combinazione valida di due pulsanti non si
/// spegne mai; se un problema la nomina, cadono solo le altre associazioni.
fn usable(map: &ButtonMap) -> Vec<Binding> {
    let issues = validate(map);
    map.bindings
        .iter()
        .filter(|b| {
            let g = normalized(b.gesture);
            !issues.iter().any(|i| match i {
                MapIssue::MissingRequired(_) => false,
                MapIssue::NotAllowed(x) | MapIssue::ComboOfOneButton(x) => x == *b,
                // Su un gesto doppio si spengono tutte le azioni tranne «Spegni i motori».
                MapIssue::SameGesture(x, _) => {
                    normalized(x.gesture) == g && b.action != Action::Kill
                }
                MapIssue::PressAndDouble(p) => {
                    b.gesture == Gesture::Press(*p) || b.gesture == Gesture::DoublePress(*p)
                }
                MapIssue::ComboButtonInUse { button, .. } => {
                    single_button(&b.gesture) == Some(*button)
                }
                // Si spegne l'altra combinazione, mai «Spegni i motori».
                MapIssue::KillButtonShared { other, .. } => other == *b,
            })
        })
        .cloned()
        .collect()
}

/// Avanzamento di una tenuta o di una combinazione in corso, da 0 a 1.
#[derive(Debug, Clone, PartialEq)]
pub struct GestureProgress {
    pub action: Action,
    /// Il gesto dell'associazione in corso: un'azione può averne più d'uno, e la corona va
    /// sui pulsanti di questo.
    pub gesture: Gesture,
    pub fraction: f32,
}

/// Il gesto di «Spegni i motori» visto dal motore, qualunque sia l'associazione: lo legge
/// la prova al banco (passo 9) dalla cronologia del pilota.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KillGesture {
    /// La combinazione è partita: i due pulsanti giù entro `COMBO_WINDOW`.
    Started,
    /// Tolta prima di scattare, con il perché.
    Cancelled(KillCancel),
    /// Scattata: «Spegni i motori» va alla scheda.
    Fired,
}

/// Perché una combinazione di «Spegni i motori» partita non è scattata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KillCancel {
    /// Uno dei due pulsanti è stato lasciato.
    Released,
    /// Perdita del joypad (silenzio oltre `LIFE_SILENCE` o motore che non osservava).
    PadLost,
    /// Azzeramento, nuova mappa, fronte indietro nel tempo o «giù» doppio.
    Reset,
}

/// Un pulsante premuto, visto premere dal motore.
#[derive(Debug, Clone, Copy)]
struct Held {
    down: Instant,
    /// Non può più dare gesti fino al rilascio. Cause: un fronte indietro nel tempo,
    /// un secondo «giù» senza rilascio, una perdita (silenzio del joypad oltre
    /// `LIFE_SILENCE`, primo tick dopo `new`, o tick distanti più di `LIFE_SILENCE`)
    /// mentre era giù, o un «giù» datato dentro una perdita.
    spent: bool,
    /// Speso da una perdita: il suo rilascio può essere andato perso, quindi un «giù»
    /// datato dopo la perdita è una pressione nuova.
    lost: bool,
    /// Ha fatto parte di una combinazione partita.
    in_combo: bool,
    /// La sua tenuta è già scattata.
    hold_fired: bool,
    /// È la seconda pressione di una doppia.
    second: bool,
}

/// Una combinazione partita: i due pulsanti giù entro `COMBO_WINDOW`.
#[derive(Debug, Clone, Copy)]
struct ActiveCombo {
    /// Posizione dell'associazione in `GestureEngine::bindings`.
    binding: usize,
    start: Instant,
    fired: bool,
}

/// Riconosce i gesti dai fronti dei pulsanti e li trasforma in azioni.
///
/// Un gesto scatta solo se il motore l'ha visto per intero:
/// - un pulsante già giù all'avvio, a `reset` o a `set_map` non dà niente fino al rilascio;
/// - un secondo fronte «giù» per un pulsante già giù, un fronte indietro nel tempo o
///   una perdita (silenzio del joypad oltre `LIFE_SILENCE`, primo `tick`, o `tick`
///   distanti più di `LIFE_SILENCE`) rendono muti i pulsanti giù fino al rilascio;
///   `muted` dice quali sono, insieme ai pulsanti giù mai visti premere, per il
///   «rilascia e ripremi» a schermo;
/// - il motore ricorda l'ultimo istante non osservato: un «giù» datato fino a quell'istante
///   nasce muto; un «giù» datato dopo, su un pulsante reso muto dalla perdita, è una
///   pressione nuova (il rilascio si considera perso).
///
/// Contratto con il lettore del joypad: non inventa mai fronti «giù» per i pulsanti già
/// premuti al collegamento o al ricollegamento; il motore vede solo i cambi veri.
///
/// Un pulsante sta in una sola combinazione alla volta: parte la prima combinazione
/// completata (a parità, la prima della mappa), e i suoi pulsanti non ne avviano altre
/// finché non si rilasciano.
pub struct GestureEngine {
    bindings: Vec<Binding>,
    held: BTreeMap<PadButton, Held>,
    /// Rilascio di una prima pressione breve, in attesa della seconda.
    last_tap: BTreeMap<PadButton, Instant>,
    combos: Vec<ActiveCombo>,
    last_edge: Option<Instant>,
    last_tick: Option<Instant>,
    /// Ultimo istante non osservato (fine dell'ultima perdita).
    blind_until: Option<Instant>,
    /// Eventi di «Spegni i motori» non ancora letti, in ordine.
    kill_events: KillLog,
}

/// Eventi di «Spegni i motori» tenuti al più fra due letture (scelta della procedura). Chi
/// usa il motore li svuota a ogni giro con `drain_kill_events` (contratto); il limite è solo
/// una difesa, e scarta i più vecchi.
pub const KILL_EVENTS_MAX: usize = 32;

/// Coda degli eventi di «Spegni i motori»: istanti mai all'indietro, al più
/// `KILL_EVENTS_MAX` voci.
#[derive(Debug, Default)]
struct KillLog {
    events: Vec<(Instant, KillGesture)>,
    last: Option<Instant>,
}

impl KillLog {
    /// Annota l'evento all'istante `at`, o all'ultimo istante annotato se `at` è prima (un
    /// fronte arrivato fuori ordine): gli eventi restano in ordine.
    fn push(&mut self, at: Instant, g: KillGesture) {
        let at = self.last.map_or(at, |l| l.max(at));
        self.last = Some(at);
        if self.events.len() >= KILL_EVENTS_MAX {
            self.events.remove(0);
        }
        self.events.push((at, g));
    }
}

/// Toglie le combinazioni per cui `drop` è vero; per quelle di «Spegni i motori» non
/// scattate annota l'annullamento con il perché.
fn drop_combos(
    combos: &mut Vec<ActiveCombo>,
    bindings: &[Binding],
    events: &mut KillLog,
    drop: impl Fn(&ActiveCombo) -> bool,
    at: Instant,
    reason: KillCancel,
) {
    combos.retain(|c| {
        if !drop(c) {
            return true;
        }
        if !c.fired && bindings[c.binding].action == Action::Kill {
            events.push(at, KillGesture::Cancelled(reason));
        }
        false
    });
}

impl GestureEngine {
    /// Motore per la mappa data. Le associazioni con un problema di `validate` sono
    /// spente: non scattano mai. Fa eccezione «Spegni i motori» su una combinazione
    /// valida di due pulsanti, che resta sempre attiva: si spengono le altre. Il
    /// chiamante mostra al pilota il risultato di `validate` e non vola con una mappa
    /// che ha problemi.
    pub fn new(map: ButtonMap) -> Self {
        Self {
            bindings: usable(&map),
            held: BTreeMap::new(),
            last_tap: BTreeMap::new(),
            combos: Vec::new(),
            last_edge: None,
            last_tick: None,
            blind_until: None,
            kill_events: KillLog::default(),
        }
    }

    /// Cambia la mappa all'istante `at` e dimentica i gesti in corso; il ricordo delle
    /// perdite resta.
    pub fn set_map(&mut self, map: ButtonMap, at: Instant) {
        // Annulla con la mappa vecchia, che sa quali combinazioni sono «Spegni i motori».
        self.reset(at);
        self.bindings = usable(&map);
    }

    /// Dimentica all'istante `at` i gesti in corso e i pulsanti premuti; il ricordo delle
    /// perdite resta.
    pub fn reset(&mut self, at: Instant) {
        drop_combos(
            &mut self.combos,
            &self.bindings,
            &mut self.kill_events,
            |_| true,
            at,
            KillCancel::Reset,
        );
        self.held.clear();
        self.last_tap.clear();
        self.last_edge = None;
    }

    /// Gli eventi di «Spegni i motori» dall'ultima lettura, in ordine: partito (all'istante
    /// del fronte), annullato con il perché, scattato (all'istante del `tick`). Un istante
    /// non va mai indietro: un evento datato prima dell'ultimo prende l'istante dell'ultimo.
    ///
    /// Contratto: chi usa il motore li legge a ogni giro, dopo `feed`, `tick` e `reset`;
    /// fra due letture se ne tengono al più `KILL_EVENTS_MAX`, i più recenti.
    pub fn drain_kill_events(&mut self) -> Vec<(Instant, KillGesture)> {
        std::mem::take(&mut self.kill_events.events)
    }

    /// I pulsanti della mappa giù nella fotografia del joypad (`down`, una maschera di
    /// `PadButton::bit`) che non daranno gesti finché non si rilasciano: resi muti (dopo
    /// una perdita, un «giù» doppio o un fronte indietro nel tempo) o mai visti premere, perché erano già giù quando il motore ha
    /// cominciato a osservare (avvio, `reset`, `set_map`, o i fronti non passati al motore).
    /// `moved`: i pulsanti con un fronte passato in questo giro, che la fotografia può non
    /// mostrare ancora; per loro vale solo quello che il motore ha visto. I pulsanti che
    /// nessuna associazione usa non danno gesti comunque, e non si elencano.
    pub fn muted(&self, down: u32, moved: &[PadButton]) -> Vec<PadButton> {
        PadButton::ALL
            .into_iter()
            .filter(|b| down & b.bit() != 0)
            .filter(|b| {
                self.bindings
                    .iter()
                    .any(|x| x.gesture.buttons().contains(b))
            })
            .filter(|b| match self.held.get(b) {
                Some(h) => h.spent,
                None => !moved.contains(b),
            })
            .collect()
    }

    fn has(&self, g: Gesture) -> bool {
        self.bindings.iter().any(|b| b.gesture == g)
    }

    fn action_of(&self, g: Gesture) -> Option<Action> {
        self.bindings
            .iter()
            .find(|b| b.gesture == g)
            .map(|b| b.action.clone())
    }

    /// Un fronte: pressioni semplici e doppie scattano qui, al rilascio.
    pub fn feed(&mut self, e: &ButtonEdge) -> Vec<Action> {
        if self.last_edge.is_some_and(|t| e.at < t) {
            // Tempo all'indietro: nessuna durata è affidabile.
            self.spend_all(false, e.at);
            self.last_edge = Some(e.at);
            if e.pressed {
                self.held.entry(e.button).or_insert(Held {
                    down: e.at,
                    spent: true,
                    lost: false,
                    in_combo: false,
                    hold_fired: false,
                    second: false,
                });
            } else {
                self.held.remove(&e.button);
            }
            return Vec::new();
        }
        self.last_edge = Some(e.at);
        if e.pressed {
            self.press(e.button, e.at);
            Vec::new()
        } else {
            self.release(e.button, e.at)
        }
    }

    /// Annulla all'istante `at` tutto ciò che è in corso: i pulsanti giù restano muti
    /// fino al rilascio. `lost` dice che la causa è una perdita.
    fn spend_all(&mut self, lost: bool, at: Instant) {
        for h in self.held.values_mut() {
            h.spent = true;
            h.lost |= lost;
        }
        self.last_tap.clear();
        let reason = if lost {
            KillCancel::PadLost
        } else {
            KillCancel::Reset
        };
        drop_combos(
            &mut self.combos,
            &self.bindings,
            &mut self.kill_events,
            |_| true,
            at,
            reason,
        );
    }

    /// Toglie all'istante `at` le combinazioni in corso che usano `button`.
    fn drop_combos_of(&mut self, button: PadButton, at: Instant, reason: KillCancel) {
        let bindings = &self.bindings;
        drop_combos(
            &mut self.combos,
            bindings,
            &mut self.kill_events,
            |c| bindings[c.binding].gesture.buttons().contains(&button),
            at,
            reason,
        );
    }

    fn press(&mut self, button: PadButton, at: Instant) {
        let blind = self.blind_until.is_some_and(|b| at <= b);
        if let Some(h) = self.held.get_mut(&button) {
            if h.lost && !blind {
                // Muto per una perdita e ripremuto dopo: il rilascio è andato perso.
                self.held.remove(&button);
            } else {
                // Un secondo «giù» senza rilascio: lo stato del pulsante non è affidabile.
                h.spent = true;
                self.drop_combos_of(button, at, KillCancel::Reset);
                return;
            }
        }
        if blind {
            // Premuto mentre il motore non osservava: muto fino al rilascio.
            self.held.insert(
                button,
                Held {
                    down: at,
                    spent: true,
                    lost: true,
                    in_combo: false,
                    hold_fired: false,
                    second: false,
                },
            );
            return;
        }
        let second = self
            .last_tap
            .remove(&button)
            .is_some_and(|r| at.saturating_duration_since(r) <= DOUBLE_WINDOW);
        let mut held = Held {
            down: at,
            spent: false,
            lost: false,
            in_combo: false,
            hold_fired: false,
            second,
        };
        for (i, b) in self.bindings.iter().enumerate() {
            let Gesture::Combo(x, y) = b.gesture else {
                continue;
            };
            let partner = if x == button {
                y
            } else if y == button {
                x
            } else {
                continue;
            };
            let Some(p) = self.held.get_mut(&partner) else {
                continue;
            };
            if p.spent || p.in_combo || at.saturating_duration_since(p.down) > COMBO_WINDOW {
                continue;
            }
            p.in_combo = true;
            held.in_combo = true;
            self.combos.push(ActiveCombo {
                binding: i,
                start: at,
                fired: false,
            });
            if b.action == Action::Kill {
                self.kill_events.push(at, KillGesture::Started);
            }
            // Una sola combinazione per pulsante: la prima della mappa.
            break;
        }
        self.held.insert(button, held);
    }

    fn release(&mut self, button: PadButton, at: Instant) -> Vec<Action> {
        let Some(h) = self.held.remove(&button) else {
            return Vec::new();
        };
        self.drop_combos_of(button, at, KillCancel::Released);
        let short = !h.spent
            && !h.in_combo
            && !h.hold_fired
            && at.saturating_duration_since(h.down) < PRESS_MAX;
        if !short {
            return Vec::new();
        }
        if h.second {
            return self
                .action_of(Gesture::DoublePress(button))
                .into_iter()
                .collect();
        }
        if self.has(Gesture::DoublePress(button)) {
            self.last_tap.insert(button, at);
        }
        self.action_of(Gesture::Press(button)).into_iter().collect()
    }

    /// Fa scattare tenute e combinazioni. Il tempo conta fino ad `alive_until`
    /// (l'ultimo segnale di vita del joypad, mai oltre `now`).
    ///
    /// Un silenzio del joypad oltre `LIFE_SILENCE` (`now − alive_until`), due `tick`
    /// distanti più di `LIFE_SILENCE` (il motore non osservava) o il primo `tick` dopo
    /// `new` (nessun riferimento: una stazione riavviata in volo) è una perdita: i gesti
    /// in corso si annullano, i pulsanti giù restano muti fino al rilascio e `now`
    /// diventa l'ultimo istante non osservato, così anche i «giù» datati fin lì che
    /// arrivano in ritardo nascono muti. Un gesto toccato da un blackout non si
    /// completa mai. Un silenzio più breve continua a contare (errore limitato a
    /// `LIFE_SILENCE`).
    ///
    /// Il chiamante passa con `feed` tutti i fronti in coda prima di chiamare `tick`.
    pub fn tick(&mut self, now: Instant, alive_until: Instant) -> Vec<Action> {
        // Il primo tick non ha un tick prima: il motore non osservava, è una perdita.
        let gap = self
            .last_tick
            .is_none_or(|p| now.saturating_duration_since(p) > LIFE_SILENCE);
        self.last_tick = Some(now);
        if gap || now.saturating_duration_since(alive_until) > LIFE_SILENCE {
            self.spend_all(true, now);
            self.blind_until = Some(self.blind_until.map_or(now, |b| b.max(now)));
            return Vec::new();
        }
        let alive = alive_until.min(now);
        let mut out = Vec::new();
        for (i, b) in self.bindings.iter().enumerate() {
            match b.gesture {
                Gesture::Hold(p) => {
                    let Some(h) = self.held.get_mut(&p) else {
                        continue;
                    };
                    if !h.spent
                        && !h.in_combo
                        && !h.hold_fired
                        && alive.saturating_duration_since(h.down) >= hold_time(&b.action)
                    {
                        h.hold_fired = true;
                        out.push(b.action.clone());
                    }
                }
                Gesture::Combo(..) => {
                    for c in self.combos.iter_mut().filter(|c| c.binding == i) {
                        if !c.fired
                            && alive.saturating_duration_since(c.start) >= hold_time(&b.action)
                        {
                            c.fired = true;
                            out.push(b.action.clone());
                            if b.action == Action::Kill {
                                self.kill_events.push(now, KillGesture::Fired);
                            }
                        }
                    }
                }
                Gesture::Press(_) | Gesture::DoublePress(_) => {}
            }
        }
        out
    }

    /// Tenute e combinazioni in corso, per la corona che si riempie.
    pub fn progress(&self, alive_until: Instant) -> Vec<GestureProgress> {
        // Tenute e combinazioni hanno sempre un tempo (`allowed`); con un tempo nullo
        // la divisione darebbe infinito o NaN, e `min` li riporta comunque a 1.
        let fraction = |start: Instant, a: &Action| {
            (alive_until.saturating_duration_since(start).as_secs_f32()
                / hold_time(a).as_secs_f32())
            .min(1.0)
        };
        let mut out = Vec::new();
        for (i, b) in self.bindings.iter().enumerate() {
            match b.gesture {
                Gesture::Hold(p) => {
                    if let Some(h) = self.held.get(&p) {
                        if !h.spent && !h.in_combo && !h.hold_fired {
                            out.push(GestureProgress {
                                action: b.action.clone(),
                                gesture: b.gesture,
                                fraction: fraction(h.down, &b.action),
                            });
                        }
                    }
                }
                Gesture::Combo(..) => {
                    for c in self.combos.iter().filter(|c| c.binding == i && !c.fired) {
                        out.push(GestureProgress {
                            action: b.action.clone(),
                            gesture: b.gesture,
                            fraction: fraction(c.start, &b.action),
                        });
                    }
                }
                Gesture::Press(_) | Gesture::DoublePress(_) => {}
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pilot::types::{AuxPosition, FlightMode, Gesture, RiskClass};
    use crate::pilot::LIFE_SILENCE;
    use PadButton::*;

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    /// Base del tempo virtuale: nessun orologio vero oltre a questo punto di partenza.
    fn t0() -> Instant {
        Instant::now()
    }

    fn down(button: PadButton, at: Instant) -> ButtonEdge {
        ButtonEdge {
            button,
            pressed: true,
            at,
        }
    }

    fn up(button: PadButton, at: Instant) -> ButtonEdge {
        ButtonEdge {
            button,
            pressed: false,
            at,
        }
    }

    fn bind(action: Action, gesture: Gesture) -> Binding {
        Binding { action, gesture }
    }

    /// Anticipo del tick di avvio rispetto all'inizio della prova.
    const PRIME: Duration = Duration::from_millis(5);

    /// Motore già in osservazione: il primo tick (una perdita, per regola) cade a
    /// `t − PRIME`, prima di ogni fronte della prova.
    fn primed(t: Instant, map: ButtonMap) -> GestureEngine {
        let mut e = GestureEngine::new(map);
        assert_eq!(e.tick(t - PRIME, t - PRIME), vec![]);
        e
    }

    /// Almeno un pulsante giù è muto fino al rilascio.
    fn spent(e: &GestureEngine) -> bool {
        e.held.values().any(|h| h.spent)
    }

    fn engine(t: Instant) -> GestureEngine {
        primed(t, default_map())
    }

    /// Il tempo passa fino a `now` con il joypad vivo e osservato: `tick` ogni 5 ms
    /// dall'ultimo tick (`alive_until = now`), poi uno esattamente a `now`. Le azioni
    /// di tutti i tick, in ordine.
    fn tick(e: &mut GestureEngine, now: Instant) -> Vec<Action> {
        let mut out = vec![];
        if let Some(mut k) = e.last_tick {
            k += ms(5);
            while k < now {
                out.extend(e.tick(k, k));
                k += ms(5);
            }
        }
        out.extend(e.tick(now, now));
        out
    }

    const AUX: Action = Action::Aux {
        function: 9,
        position: AuxPosition::High,
    };

    /// La mappa predefinita più un binding di prova.
    fn default_plus(b: Binding) -> ButtonMap {
        let mut m = default_map();
        m.bindings.push(b);
        m
    }

    /// Tutte le azioni, per i controlli che devono valere per ognuna.
    fn all_actions() -> Vec<Action> {
        let mut v = vec![
            Action::ArmDisarm,
            Action::Kill,
            Action::Resume,
            Action::DriveToggle,
            Action::Takeoff,
            AUX,
        ];
        v.extend(FlightMode::ALL.map(Action::Mode));
        v
    }

    #[test]
    fn default_map_matches_the_spec_table() {
        let attesi = vec![
            bind(
                Action::ArmDisarm,
                Gesture::Combo(LeftShoulder, RightShoulder),
            ),
            bind(Action::Kill, Gesture::Combo(Back, Start)),
            bind(Action::Resume, Gesture::Hold(South)),
            bind(Action::Mode(FlightMode::Rtl), Gesture::Hold(East)),
            bind(Action::Mode(FlightMode::Land), Gesture::Hold(West)),
            bind(Action::Mode(FlightMode::Loiter), Gesture::Press(North)),
            bind(Action::Mode(FlightMode::AltHold), Gesture::Press(DpadUp)),
            bind(Action::Mode(FlightMode::PosHold), Gesture::Press(DpadLeft)),
            bind(Action::Mode(FlightMode::Brake), Gesture::Press(DpadRight)),
            bind(Action::DriveToggle, Gesture::Press(DpadDown)),
        ];
        let m = default_map();
        assert_eq!(m.bindings.len(), attesi.len());
        for b in &attesi {
            assert!(m.bindings.contains(b), "manca {b:?}");
        }
        assert!(!m.bindings.iter().any(|b| b.action == Action::Takeoff));
        assert!(validate(&m).is_empty(), "{:?}", validate(&m));
    }

    #[test]
    fn hold_times_and_allowed_gestures_follow_the_risk_class() {
        use GestureKind::*;
        let s = Duration::from_secs;
        assert_eq!(hold_time(&Action::ArmDisarm), ms(1500));
        assert_eq!(hold_time(&Action::Takeoff), ms(1500));
        for a in [
            Action::Kill,
            Action::Resume,
            Action::Mode(FlightMode::Rtl),
            Action::Mode(FlightMode::Land),
            Action::Mode(FlightMode::SmartRtl),
        ] {
            assert_eq!(hold_time(&a), s(1), "{a:?}");
        }
        for a in [
            Action::Mode(FlightMode::Loiter),
            Action::Mode(FlightMode::AltHold),
            Action::DriveToggle,
            AUX,
        ] {
            assert_eq!(hold_time(&a), Duration::ZERO, "{a:?}");
        }
        for a in all_actions() {
            let attesi: &[GestureKind] = match a.class() {
                RiskClass::Critical => &[Combo],
                RiskClass::High => &[Hold, Combo],
                RiskClass::Medium => &[Press],
                RiskClass::Low => &[Press, DoublePress],
            };
            assert_eq!(allowed(&a), attesi, "{a:?}");
            // Un gesto lento ha sempre un tempo, un gesto rapido mai.
            let lento = allowed(&a).iter().any(|k| matches!(k, Hold | Combo));
            assert_eq!(lento, hold_time(&a) > Duration::ZERO, "{a:?}");
        }
    }

    #[test]
    fn press_acts_on_release() {
        let t = t0();
        let mut e = engine(t);
        assert_eq!(e.feed(&down(DpadUp, t)), vec![]);
        assert_eq!(tick(&mut e, t + ms(100)), vec![]);
        assert_eq!(
            e.feed(&up(DpadUp, t + ms(200))),
            vec![Action::Mode(FlightMode::AltHold)]
        );
        assert_eq!(tick(&mut e, t + ms(300)), vec![]);
    }

    #[test]
    fn press_held_too_long_is_ignored() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(DpadUp, t));
        assert_eq!(e.feed(&up(DpadUp, t + ms(1200))), vec![]);
    }

    #[test]
    fn press_released_on_the_threshold() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(DpadUp, t));
        assert_eq!(
            e.feed(&up(DpadUp, t + ms(999))),
            vec![Action::Mode(FlightMode::AltHold)]
        );
        // «Meno di PRESS_MAX»: a 1 s esatto non vale più.
        e.feed(&down(DpadUp, t + ms(2000)));
        assert_eq!(e.feed(&up(DpadUp, t + ms(2000) + PRESS_MAX)), vec![]);
    }

    #[test]
    fn hold_fires_once_after_its_duration() {
        let t = t0();
        let mut e = engine(t);
        assert_eq!(e.feed(&down(East, t)), vec![]);
        assert_eq!(tick(&mut e, t + ms(990)), vec![]);
        let p = e.progress(t + ms(990));
        assert_eq!(p.len(), 1, "{p:?}");
        assert_eq!(p[0].action, Action::Mode(FlightMode::Rtl));
        assert!((p[0].fraction - 0.99).abs() < 1e-3, "{p:?}");
        assert_eq!(
            tick(&mut e, t + ms(1000)),
            vec![Action::Mode(FlightMode::Rtl)]
        );
        assert_eq!(tick(&mut e, t + ms(1500)), vec![]);
        assert_eq!(e.progress(t + ms(1500)), vec![]);
        // Il rilascio dopo la tenuta non dà altro.
        assert_eq!(e.feed(&up(East, t + ms(1600))), vec![]);
        // Una nuova pressione è un nuovo gesto.
        e.feed(&down(East, t + ms(2000)));
        assert_eq!(
            tick(&mut e, t + ms(3000)),
            vec![Action::Mode(FlightMode::Rtl)]
        );
    }

    #[test]
    fn hold_released_early_cancels() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(East, t));
        assert_eq!(tick(&mut e, t + ms(500)), vec![]);
        assert_eq!(e.feed(&up(East, t + ms(600))), vec![]);
        assert_eq!(tick(&mut e, t + ms(2000)), vec![]);
        assert_eq!(e.progress(t + ms(2000)), vec![]);
    }

    #[test]
    fn combo_needs_both_within_300_ms() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t + ms(250)));
        // Il tempo si conta dalla seconda pressione.
        assert_eq!(tick(&mut e, t + ms(1249)), vec![]);
        assert_eq!(tick(&mut e, t + ms(1250)), vec![Action::Kill]);
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);

        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t + ms(400)));
        assert_eq!(tick(&mut e, t + ms(5000)), vec![]);
        assert_eq!(e.progress(t + ms(5000)), vec![]);

        // 300 ms esatti valgono, e l'ordine dei due pulsanti non conta.
        let mut e = engine(t);
        e.feed(&down(Start, t));
        e.feed(&down(Back, t + COMBO_WINDOW));
        assert_eq!(tick(&mut e, t + ms(1300)), vec![Action::Kill]);
        let mut e = engine(t);
        e.feed(&down(Start, t));
        e.feed(&down(Back, t + COMBO_WINDOW + ms(1)));
        assert_eq!(tick(&mut e, t + ms(5000)), vec![]);
    }

    #[test]
    fn combo_needs_the_first_button_still_held() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&up(Back, t + ms(100)));
        e.feed(&down(Start, t + ms(200)));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
    }

    #[test]
    fn arm_combo_needs_one_and_a_half_seconds() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(LeftShoulder, t));
        e.feed(&down(RightShoulder, t + ms(100)));
        assert_eq!(tick(&mut e, t + ms(1599)), vec![]);
        let p = e.progress(t + ms(850));
        assert_eq!(p.len(), 1);
        assert_eq!(p[0].action, Action::ArmDisarm);
        assert!((p[0].fraction - 0.5).abs() < 1e-3, "{p:?}");
        assert_eq!(tick(&mut e, t + ms(1600)), vec![Action::ArmDisarm]);
        assert_eq!(tick(&mut e, t + ms(4000)), vec![]);
    }

    #[test]
    fn kill_released_at_half_second_does_nothing() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t));
        assert_eq!(tick(&mut e, t + ms(400)), vec![]);
        assert_eq!(e.feed(&up(Back, t + ms(500))), vec![]);
        assert_eq!(tick(&mut e, t + ms(2000)), vec![]);
        // Ripremere solo Back, con Start ancora giù da 2 s, non riparte.
        e.feed(&down(Back, t + ms(2100)));
        assert_eq!(tick(&mut e, t + ms(5000)), vec![]);
    }

    #[test]
    fn hold_does_not_complete_on_a_frozen_pad() {
        let t = t0();
        let vita = t + ms(600);
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t));
        e.feed(&down(East, t));
        let mut now = t;
        while now <= t + ms(3000) {
            assert_eq!(e.tick(now, vita.min(now)), vec![], "a {now:?}");
            now += ms(5);
        }
        assert_eq!(e.progress(vita), vec![]);
        // La vita che torna non completa niente: il gesto non è stato visto per intero.
        assert_eq!(e.tick(t + ms(3005), t + ms(3005)), vec![]);
        assert_eq!(e.progress(t + ms(3005)), vec![]);
        // Serve rilasciare e ripremere.
        for b in [Back, Start, East] {
            assert_eq!(e.feed(&up(b, t + ms(3010))), vec![]);
        }
        for b in [Back, Start, East] {
            e.feed(&down(b, t + ms(3100)));
        }
        assert_eq!(
            tick(&mut e, t + ms(4100)),
            vec![Action::Kill, Action::Mode(FlightMode::Rtl)]
        );
    }

    #[test]
    fn release_during_a_stall_never_fires_kill() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t));
        assert_eq!(tick(&mut e, t + ms(200)), vec![]);
        // Il joypad tace: la vita resta a 200 ms mentre l'ora corre.
        let mut now = t + ms(205);
        while now <= t + ms(1200) {
            assert_eq!(e.tick(now, t + ms(200)), vec![], "a {now:?}");
            now += ms(5);
        }
        // Il collegamento torna e un tick passa prima dei rilasci in coda.
        assert_eq!(tick(&mut e, t + ms(1300)), vec![]);
        assert_eq!(e.feed(&up(Back, t + ms(700))), vec![]);
        assert_eq!(e.feed(&up(Start, t + ms(700))), vec![]);
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
    }

    #[test]
    fn a_stall_up_to_life_silence_keeps_counting() {
        let t = t0();
        // La vita sempre 150 ms indietro: la tenuta continua e scatta a 1 s di vita.
        let mut e = engine(t);
        e.feed(&down(East, t));
        let mut now = t;
        while now < t + ms(1000) + LIFE_SILENCE {
            assert_eq!(e.tick(now, t.max(now - LIFE_SILENCE)), vec![], "a {now:?}");
            now += ms(5);
        }
        assert_eq!(
            e.tick(t + ms(1000) + LIFE_SILENCE, t + ms(1000)),
            vec![Action::Mode(FlightMode::Rtl)]
        );
        // Un millisecondo in più è una perdita: la tenuta si annulla.
        // Il motore osserva fino al silenzio: conta solo il silenzio del joypad.
        let mut e = engine(t);
        e.feed(&down(East, t));
        assert_eq!(tick(&mut e, t + ms(700)), vec![]);
        assert_eq!(e.tick(t + ms(750), t + ms(700)), vec![]);
        assert_eq!(e.tick(t + ms(851), t + ms(700)), vec![]);
        assert_eq!(tick(&mut e, t + ms(2000)), vec![]);
        assert_eq!(e.progress(t + ms(2000)), vec![]);
        // Anche l'attesa della seconda pressione di una doppia si annulla.
        let mut e = primed(t, default_plus(bind(AUX, Gesture::DoublePress(Touchpad))));
        e.feed(&down(Touchpad, t));
        e.feed(&up(Touchpad, t + ms(50)));
        assert_eq!(tick(&mut e, t + ms(100)), vec![]);
        assert_eq!(e.tick(t + ms(150), t + ms(100)), vec![]);
        assert_eq!(e.tick(t + ms(251), t + ms(100)), vec![]);
        e.feed(&down(Touchpad, t + ms(260)));
        assert_eq!(e.feed(&up(Touchpad, t + ms(300))), vec![]);
    }

    #[test]
    fn a_duplicate_down_edge_spends_the_button() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(East, t));
        e.feed(&down(East, t + ms(500)));
        assert_eq!(tick(&mut e, t + ms(2000)), vec![]);
        assert_eq!(e.progress(t + ms(2000)), vec![]);
        assert_eq!(e.feed(&up(East, t + ms(2100))), vec![]);

        let mut e = engine(t);
        e.feed(&down(DpadUp, t));
        e.feed(&down(DpadUp, t + ms(50)));
        assert_eq!(e.feed(&up(DpadUp, t + ms(100))), vec![]);

        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t + ms(100)));
        e.feed(&down(Start, t + ms(200)));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        assert_eq!(e.progress(t + ms(3000)), vec![]);
        // Dopo il rilascio il pulsante torna normale.
        e.feed(&up(Back, t + ms(3100)));
        e.feed(&up(Start, t + ms(3100)));
        e.feed(&down(Back, t + ms(3200)));
        e.feed(&down(Start, t + ms(3200)));
        assert_eq!(tick(&mut e, t + ms(4200)), vec![Action::Kill]);
    }

    #[test]
    fn combos_sharing_a_button_only_the_first_runs() {
        let mappa = default_plus(bind(Action::Resume, Gesture::Combo(RightShoulder, Guide)));
        assert!(validate(&mappa).is_empty(), "{:?}", validate(&mappa));
        let t = t0();

        let mut e = primed(t, mappa.clone());
        e.feed(&down(LeftShoulder, t));
        e.feed(&down(RightShoulder, t + ms(100)));
        e.feed(&down(Guide, t + ms(200)));
        assert_eq!(e.progress(t + ms(300)).len(), 1);
        assert_eq!(tick(&mut e, t + ms(3000)), vec![Action::ArmDisarm]);

        let mut e = primed(t, mappa.clone());
        e.feed(&down(RightShoulder, t));
        e.feed(&down(Guide, t + ms(100)));
        e.feed(&down(LeftShoulder, t + ms(200)));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![Action::Resume]);

        // Due combinazioni pronte allo stesso fronte: vale la prima della mappa.
        let mut e = primed(t, mappa);
        e.feed(&down(LeftShoulder, t));
        e.feed(&down(Guide, t + ms(50)));
        e.feed(&down(RightShoulder, t + ms(100)));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![Action::ArmDisarm]);
    }

    /// Mappa predefinita con Arma / disarma spostata su Back + LB.
    fn arm_on_back(first: bool) -> ButtonMap {
        let mut m = default_map();
        m.bindings.retain(|b| b.action != Action::ArmDisarm);
        let arma = bind(Action::ArmDisarm, Gesture::Combo(Back, LeftShoulder));
        if first {
            m.bindings.insert(0, arma);
        } else {
            m.bindings.push(arma);
        }
        m
    }

    #[test]
    fn kill_combo_buttons_belong_to_kill_alone() {
        for first in [true, false] {
            let m = arm_on_back(first);
            assert_eq!(
                validate(&m),
                vec![MapIssue::KillButtonShared {
                    kill: bind(Action::Kill, Gesture::Combo(Back, Start)),
                    other: bind(Action::ArmDisarm, Gesture::Combo(Back, LeftShoulder)),
                    button: Back,
                }],
                "prima: {first}"
            );
            let t = t0();
            // Tutti e tre insieme: Spegni i motori a 1 s, Arma / disarma mai.
            let mut e = primed(t, m.clone());
            e.feed(&down(Back, t));
            e.feed(&down(LeftShoulder, t));
            e.feed(&down(Start, t));
            assert_eq!(tick(&mut e, t + ms(999)), vec![], "prima: {first}");
            assert_eq!(tick(&mut e, t + ms(1000)), vec![Action::Kill]);
            assert_eq!(tick(&mut e, t + ms(3000)), vec![], "prima: {first}");
            // Back già premuto con LB: Start fa partire comunque Spegni i motori.
            let mut e = primed(t, m);
            e.feed(&down(LeftShoulder, t));
            e.feed(&down(Back, t + ms(50)));
            e.feed(&down(Start, t + ms(100)));
            assert_eq!(tick(&mut e, t + ms(3000)), vec![Action::Kill]);
        }
    }

    #[test]
    fn a_stall_before_the_press_is_not_counted() {
        let t = t0();
        let mut e = engine(t);
        assert_eq!(tick(&mut e, t + ms(200)), vec![]);
        // Il joypad tace da 200 ms, senza pulsanti giù.
        let mut now = t + ms(205);
        while now <= t + ms(1295) {
            assert_eq!(e.tick(now, t + ms(200)), vec![], "a {now:?}");
            now += ms(5);
        }
        // I fronti di 300 ms arrivano a 1,3 s, con la vita che torna.
        e.feed(&down(Back, t + ms(300)));
        e.feed(&down(Start, t + ms(300)));
        assert_eq!(tick(&mut e, t + ms(1300)), vec![]);
        // I rilasci arrivano un giro dopo: era un colpo breve.
        assert_eq!(e.feed(&up(Back, t + ms(400))), vec![]);
        assert_eq!(e.feed(&up(Start, t + ms(400))), vec![]);
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        // Una pressione vista per intero funziona.
        e.feed(&down(Back, t + ms(3100)));
        e.feed(&down(Start, t + ms(3100)));
        assert_eq!(tick(&mut e, t + ms(4099)), vec![]);
        assert_eq!(tick(&mut e, t + ms(4100)), vec![Action::Kill]);
    }

    #[test]
    fn late_down_edges_after_a_stall_are_spent_until_released() {
        let t = t0();
        let mut e = engine(t);
        assert_eq!(tick(&mut e, t + ms(200)), vec![]);
        let mut now = t + ms(205);
        while now <= t + ms(1295) {
            assert_eq!(e.tick(now, t + ms(200)), vec![], "a {now:?}");
            now += ms(5);
        }
        e.feed(&down(Back, t + ms(300)));
        e.feed(&down(Start, t + ms(300)));
        e.feed(&down(East, t + ms(300)));
        // La vita torna e i pulsanti restano giù: niente, né subito né dopo.
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        assert_eq!(e.progress(t + ms(3000)), vec![]);
        for b in [Back, Start, East] {
            assert_eq!(e.feed(&up(b, t + ms(3010))), vec![]);
        }
        for b in [Back, Start, East] {
            e.feed(&down(b, t + ms(3100)));
        }
        assert_eq!(
            tick(&mut e, t + ms(4100)),
            vec![Action::Kill, Action::Mode(FlightMode::Rtl)]
        );
    }

    #[test]
    fn a_gap_between_ticks_is_a_loss() {
        let t = t0();
        // Il motore non ha osservato fra 0 e 1,3 s.
        let mut e = engine(t);
        assert_eq!(e.tick(t, t), vec![]);
        e.feed(&down(Back, t + ms(300)));
        e.feed(&down(Start, t + ms(300)));
        assert_eq!(e.tick(t + ms(1300), t + ms(1300)), vec![]);
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        // Un fronte di quel periodo arrivato dopo il tick è speso anch'esso.
        let mut e = engine(t);
        assert_eq!(e.tick(t, t), vec![]);
        assert_eq!(e.tick(t + ms(1300), t + ms(1300)), vec![]);
        e.feed(&down(East, t + ms(1200)));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        // Rilascio e nuova pressione: funziona.
        e.feed(&up(East, t + ms(3010)));
        e.feed(&down(East, t + ms(3100)));
        assert_eq!(
            tick(&mut e, t + ms(4100)),
            vec![Action::Mode(FlightMode::Rtl)]
        );
        // Tick distanti 150 ms esatti: il motore osserva ancora.
        let mut e = engine(t);
        e.feed(&down(East, t));
        let mut out = vec![];
        let mut now = t;
        while now <= t + ms(1050) {
            out.extend(e.tick(now, now));
            now += LIFE_SILENCE;
        }
        assert_eq!(out, vec![Action::Mode(FlightMode::Rtl)]);
    }

    #[test]
    fn kill_works_on_the_first_try_after_a_blackout_with_lost_releases() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t));
        assert_eq!(tick(&mut e, t + ms(200)), vec![]);
        let mut now = t + ms(205);
        while now <= t + ms(1200) {
            assert_eq!(e.tick(now, t + ms(200)), vec![], "a {now:?}");
            now += ms(5);
        }
        // I rilasci sono andati persi; la vita torna.
        assert_eq!(tick(&mut e, t + ms(1300)), vec![]);
        // Un «giù» doppio datato dentro la perdita resta speso.
        e.feed(&down(Back, t + ms(1000)));
        assert_eq!(tick(&mut e, t + ms(1400)), vec![]);
        // Il pilota ripreme dopo la perdita: Spegni i motori al primo tentativo.
        e.feed(&down(Back, t + ms(1500)));
        e.feed(&down(Start, t + ms(1500)));
        assert_eq!(tick(&mut e, t + ms(2499)), vec![]);
        assert_eq!(tick(&mut e, t + ms(2500)), vec![Action::Kill]);
    }

    #[test]
    fn same_gesture_as_kill_switches_off_the_other_action_only() {
        // Kill prima o dopo nella mappa: vale sempre Kill, l'altra azione mai.
        for first in [false, true] {
            let mut mappa = default_plus(bind(Action::Resume, Gesture::Combo(Start, Back)));
            if first {
                mappa.bindings.reverse();
            }
            let issues = validate(&mappa);
            assert_eq!(issues.len(), 1, "{issues:?}");
            assert!(matches!(issues[0], MapIssue::SameGesture(..)), "{issues:?}");
            let t = t0();
            let mut e = primed(t, mappa);
            e.feed(&down(Back, t));
            e.feed(&down(Start, t));
            assert_eq!(tick(&mut e, t + ms(999)), vec![], "prima: {first}");
            assert_eq!(tick(&mut e, t + ms(1000)), vec![Action::Kill]);
            assert_eq!(tick(&mut e, t + ms(3000)), vec![], "prima: {first}");
        }
    }

    #[test]
    fn kill_survives_two_other_actions_on_its_gesture() {
        for kill_last in [false, true] {
            let mut mappa = default_map();
            mappa
                .bindings
                .push(bind(Action::Resume, Gesture::Combo(Start, Back)));
            mappa
                .bindings
                .push(bind(Action::Takeoff, Gesture::Combo(Back, Start)));
            if kill_last {
                let i = mappa
                    .bindings
                    .iter()
                    .position(|b| b.action == Action::Kill)
                    .expect("Kill nella mappa predefinita");
                let kill = mappa.bindings.remove(i);
                mappa.bindings.push(kill);
            }
            let issues = validate(&mappa);
            assert_eq!(issues.len(), 3, "{issues:?}");
            let t = t0();
            let mut e = primed(t, mappa);
            e.feed(&down(Back, t));
            e.feed(&down(Start, t));
            assert_eq!(tick(&mut e, t + ms(999)), vec![], "ultima: {kill_last}");
            assert_eq!(tick(&mut e, t + ms(1000)), vec![Action::Kill]);
            assert_eq!(tick(&mut e, t + ms(3000)), vec![], "ultima: {kill_last}");
        }
    }

    #[test]
    fn kill_survives_other_issues_on_its_buttons() {
        // Due altre combinazioni su Back e su Start, e un gesto proprio su Back.
        let mut mappa = default_map();
        mappa.bindings.retain(|b| b.action != Action::ArmDisarm);
        mappa.bindings.insert(
            0,
            bind(Action::ArmDisarm, Gesture::Combo(Back, LeftShoulder)),
        );
        mappa
            .bindings
            .push(bind(Action::Takeoff, Gesture::Combo(Start, RightShoulder)));
        mappa.bindings.push(bind(AUX, Gesture::Press(Back)));
        let issues = validate(&mappa);
        assert_eq!(issues.len(), 4, "{issues:?}");
        let t = t0();
        let mut e = primed(t, mappa);
        for b in [LeftShoulder, Back, Start, RightShoulder] {
            e.feed(&down(b, t));
        }
        assert_eq!(tick(&mut e, t + ms(999)), vec![]);
        assert_eq!(tick(&mut e, t + ms(1000)), vec![Action::Kill]);
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        for b in [LeftShoulder, Back, Start, RightShoulder] {
            assert_eq!(e.feed(&up(b, t + ms(3100))), vec![]);
        }
    }

    #[test]
    fn bindings_with_issues_are_off_in_the_engine() {
        // Due azioni non critiche con lo stesso gesto: nessuna delle due scatta.
        let mappa = default_plus(bind(
            Action::Mode(FlightMode::SmartRtl),
            Gesture::Hold(East),
        ));
        let issues = validate(&mappa);
        assert_eq!(issues.len(), 1, "{issues:?}");
        assert!(matches!(issues[0], MapIssue::SameGesture(..)), "{issues:?}");
        let t = t0();
        let mut e = primed(t, mappa);
        e.feed(&down(East, t));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
    }

    /// Esegue il gesto su un motore nuovo e dice che cosa scatta.
    fn perform(map: &ButtonMap, b: &Binding) -> Vec<Action> {
        let t = t0();
        let mut e = primed(t, map.clone());
        let mut out = vec![];
        match b.gesture {
            Gesture::Press(p) => {
                e.feed(&down(p, t));
                out.extend(e.feed(&up(p, t + ms(100))));
            }
            Gesture::DoublePress(p) => {
                e.feed(&down(p, t));
                e.feed(&up(p, t + ms(100)));
                e.feed(&down(p, t + ms(200)));
                out.extend(e.feed(&up(p, t + ms(300))));
            }
            Gesture::Hold(p) => {
                e.feed(&down(p, t));
                out.extend(tick(&mut e, t + hold_time(&b.action)));
            }
            Gesture::Combo(x, y) => {
                e.feed(&down(x, t));
                e.feed(&down(y, t));
                out.extend(tick(&mut e, t + hold_time(&b.action)));
            }
        }
        out
    }

    #[test]
    fn with_a_clean_map_every_binding_is_live() {
        for mappa in [
            default_map(),
            default_plus(bind(AUX, Gesture::DoublePress(Touchpad))),
            default_plus(bind(Action::Takeoff, Gesture::Hold(RightStick))),
        ] {
            assert!(validate(&mappa).is_empty(), "{:?}", validate(&mappa));
            for b in &mappa.bindings {
                assert_eq!(perform(&mappa, b), vec![b.action.clone()], "{b:?}");
            }
        }
    }

    #[test]
    fn alive_until_never_runs_ahead_of_now() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(East, t));
        assert_eq!(tick(&mut e, t + ms(495)), vec![]);
        assert_eq!(e.tick(t + ms(500), t + ms(5000)), vec![]);
        assert_eq!(
            tick(&mut e, t + ms(1000)),
            vec![Action::Mode(FlightMode::Rtl)]
        );
    }

    #[test]
    fn double_press_within_300_ms() {
        let mappa = default_plus(bind(AUX, Gesture::DoublePress(Touchpad)));
        assert!(validate(&mappa).is_empty(), "{:?}", validate(&mappa));
        let t = t0();

        let mut e = primed(t, mappa.clone());
        assert_eq!(e.feed(&down(Touchpad, t)), vec![]);
        assert_eq!(e.feed(&up(Touchpad, t + ms(100))), vec![]);
        assert_eq!(e.feed(&down(Touchpad, t + ms(300))), vec![]);
        assert_eq!(e.feed(&up(Touchpad, t + ms(400))), vec![AUX]);
        // Una terza pressione è l'inizio di una nuova doppia.
        e.feed(&down(Touchpad, t + ms(500)));
        assert_eq!(e.feed(&up(Touchpad, t + ms(600))), vec![]);

        let mut e = primed(t, mappa.clone());
        e.feed(&down(Touchpad, t));
        e.feed(&up(Touchpad, t + ms(100)));
        e.feed(&down(Touchpad, t + ms(500)));
        assert_eq!(e.feed(&up(Touchpad, t + ms(600))), vec![]);
        // La seconda pressione, troppo tardi, diventa la prima di una nuova doppia.
        e.feed(&down(Touchpad, t + ms(800)));
        assert_eq!(e.feed(&up(Touchpad, t + ms(900))), vec![AUX]);

        // 300 ms esatti valgono, 301 no.
        let mut e = primed(t, mappa.clone());
        e.feed(&down(Touchpad, t));
        e.feed(&up(Touchpad, t + ms(100)));
        e.feed(&down(Touchpad, t + ms(100) + DOUBLE_WINDOW));
        assert_eq!(e.feed(&up(Touchpad, t + ms(450))), vec![AUX]);
        let mut e = primed(t, mappa.clone());
        e.feed(&down(Touchpad, t));
        e.feed(&up(Touchpad, t + ms(100)));
        e.feed(&down(Touchpad, t + ms(401)));
        assert_eq!(e.feed(&up(Touchpad, t + ms(450))), vec![]);

        // Anche le due pressioni di una doppia devono essere brevi.
        let mut e = primed(t, mappa);
        e.feed(&down(Touchpad, t));
        e.feed(&up(Touchpad, t + ms(100)));
        e.feed(&down(Touchpad, t + ms(200)));
        assert_eq!(e.feed(&up(Touchpad, t + ms(1200))), vec![]);
    }

    #[test]
    fn buttons_held_before_the_engine_starts_never_fire() {
        let t = t0();
        // Rilasci di pulsanti mai visti premuti: niente.
        let mut e = engine(t);
        assert_eq!(e.feed(&up(DpadUp, t + ms(100))), vec![]);
        assert_eq!(e.feed(&up(Touchpad, t + ms(150))), vec![]);
        // Back già giù prima dell'avvio: Start da solo non fa la combinazione.
        e.feed(&down(Start, t + ms(200)));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        assert_eq!(e.progress(t + ms(3000)), vec![]);
    }

    #[test]
    fn a_button_held_across_reset_or_a_new_map_does_not_fire() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(East, t));
        e.feed(&down(DpadUp, t));
        e.feed(&down(Back, t));
        e.reset(t);
        assert_eq!(tick(&mut e, t + ms(2000)), vec![]);
        assert_eq!(e.progress(t + ms(2000)), vec![]);
        assert_eq!(e.feed(&up(DpadUp, t + ms(300))), vec![]);
        e.feed(&down(Start, t + ms(2100)));
        assert_eq!(tick(&mut e, t + ms(4000)), vec![]);

        let mut e = engine(t);
        e.feed(&down(East, t));
        e.feed(&down(North, t));
        e.set_map(default_map(), t);
        assert_eq!(tick(&mut e, t + ms(2000)), vec![]);
        assert_eq!(e.feed(&up(North, t + ms(300))), vec![]);
        // Dopo il rilascio il pulsante torna a funzionare.
        e.feed(&up(East, t + ms(2100)));
        e.feed(&down(East, t + ms(2200)));
        assert_eq!(
            tick(&mut e, t + ms(3200)),
            vec![Action::Mode(FlightMode::Rtl)]
        );
    }

    #[test]
    fn time_going_backwards_cancels_what_is_in_progress() {
        let t = t0() + ms(10_000);
        // Un rilascio «prima» della pressione non è una pressione breve.
        let mut e = engine(t);
        e.feed(&down(DpadUp, t));
        assert_eq!(e.feed(&up(DpadUp, t - ms(500))), vec![]);

        // Un fronte indietro nel tempo annulla le tenute e le combinazioni in corso.
        let mut e = engine(t);
        e.feed(&down(East, t));
        e.feed(&down(Back, t));
        e.feed(&down(Start, t));
        e.feed(&down(North, t - ms(100)));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        assert_eq!(e.feed(&up(North, t)), vec![]);
        assert_eq!(e.progress(t + ms(3000)), vec![]);

        // Un `tick` molto indietro non completa niente; il tick dopo, avanti di più di
        // `LIFE_SILENCE`, è una perdita e annulla la tenuta.
        let mut e = engine(t);
        e.feed(&down(West, t));
        assert_eq!(e.tick(t + ms(100), t + ms(100)), vec![]);
        assert_eq!(e.tick(t - ms(5000), t - ms(5000)), vec![]);
        assert_eq!(e.tick(t + ms(1000), t + ms(1000)), vec![]);
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
        // Rilascio e nuova pressione: funziona.
        e.feed(&up(West, t + ms(3010)));
        e.feed(&down(West, t + ms(3100)));
        assert_eq!(
            tick(&mut e, t + ms(4100)),
            vec![Action::Mode(FlightMode::Land)]
        );

        // Un passo indietro entro `LIFE_SILENCE` non rovina la tenuta.
        let mut e = engine(t);
        e.feed(&down(West, t));
        assert_eq!(tick(&mut e, t + ms(500)), vec![]);
        assert_eq!(e.tick(t + ms(400), t + ms(400)), vec![]);
        assert_eq!(e.tick(t + ms(500), t + ms(500)), vec![]);
        assert_eq!(tick(&mut e, t + ms(999)), vec![]);
        assert_eq!(
            tick(&mut e, t + ms(1000)),
            vec![Action::Mode(FlightMode::Land)]
        );
    }

    #[test]
    fn the_first_tick_is_a_loss() {
        // Stazione riavviata in volo: arrivano fronti vecchi prima del primo tick.
        let t = t0();
        let mut e = GestureEngine::new(default_map());
        e.feed(&down(Back, t));
        e.feed(&down(Start, t));
        e.feed(&down(East, t));
        assert_eq!(e.tick(t + ms(2000), t + ms(2000)), vec![]);
        assert!(spent(&e));
        // Un fronte vecchio arrivato dopo il primo tick è muto anch'esso.
        e.feed(&down(West, t + ms(1500)));
        assert_eq!(tick(&mut e, t + ms(4000)), vec![]);
        assert_eq!(e.progress(t + ms(4000)), vec![]);
        // Rilascio e nuova pressione: funziona.
        for b in [Back, Start, East, West] {
            assert_eq!(e.feed(&up(b, t + ms(4010))), vec![]);
        }
        assert!(!spent(&e));
        for b in [Back, Start, West] {
            e.feed(&down(b, t + ms(4100)));
        }
        assert_eq!(
            tick(&mut e, t + ms(5100)),
            vec![Action::Kill, Action::Mode(FlightMode::Land)]
        );
    }

    #[test]
    fn a_tick_gap_just_over_life_silence_cancels_a_hold() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(East, t));
        assert_eq!(e.tick(t, t), vec![]);
        let dopo = t + LIFE_SILENCE + ms(1);
        assert_eq!(e.tick(dopo, dopo), vec![]);
        assert_eq!(tick(&mut e, t + ms(2000)), vec![]);
        assert!(spent(&e));

        let mut e = engine(t);
        e.feed(&down(East, t));
        assert_eq!(e.tick(t, t), vec![]);
        assert_eq!(e.tick(t + LIFE_SILENCE, t + LIFE_SILENCE), vec![]);
        assert!(!spent(&e));
        assert_eq!(
            tick(&mut e, t + ms(1000)),
            vec![Action::Mode(FlightMode::Rtl)]
        );
    }

    #[test]
    fn reset_and_set_map_keep_the_memory_of_a_loss() {
        for nuova_mappa in [false, true] {
            let t = t0();
            let mut e = engine(t);
            assert_eq!(e.tick(t, t), vec![]);
            // Perdita da 0 a 1 s.
            assert_eq!(e.tick(t + ms(1000), t), vec![]);
            if nuova_mappa {
                e.set_map(default_map(), t + ms(1000));
            } else {
                e.reset(t + ms(1000));
            }
            e.feed(&down(Back, t + ms(500)));
            e.feed(&down(Start, t + ms(500)));
            assert!(spent(&e), "set_map: {nuova_mappa}");
            assert_eq!(tick(&mut e, t + ms(3000)), vec![], "set_map: {nuova_mappa}");
        }
    }

    #[test]
    fn a_held_button_is_spent_by_a_double_down_or_a_loss() {
        let t = t0();
        let mut e = engine(t);
        assert!(!spent(&e));
        e.feed(&down(East, t));
        assert!(!spent(&e));
        e.feed(&down(East, t + ms(10)));
        assert!(spent(&e));
        e.feed(&up(East, t + ms(20)));
        assert!(!spent(&e));
        // Un pulsante giù durante una perdita.
        e.feed(&down(DpadUp, t + ms(30)));
        assert_eq!(e.tick(t + ms(500), t + ms(30)), vec![]);
        assert!(spent(&e));
        e.feed(&up(DpadUp, t + ms(600)));
        assert!(!spent(&e));
    }

    #[test]
    fn muted_lists_the_bound_buttons_down_that_will_not_give_gestures() {
        let t = t0();
        let mask = |bs: &[PadButton]| bs.iter().fold(0, |m, b| m | b.bit());
        let mut e = engine(t);
        // Giù prima che il motore osservasse: muto; con il fronte in questo giro no; Guida
        // non ha azioni e non si elenca.
        assert_eq!(e.muted(mask(&[East, North, Guide]), &[North]), vec![East]);
        e.feed(&down(North, t));
        assert_eq!(e.muted(mask(&[East, North]), &[]), vec![East]);
        // Un «giù» doppio lo rende muto; il rilascio lo toglie.
        e.feed(&down(North, t + ms(10)));
        assert_eq!(e.muted(mask(&[North]), &[]), vec![North]);
        e.feed(&up(North, t + ms(20)));
        assert_eq!(e.muted(0, &[]), vec![]);
        // Tenuto attraverso un azzeramento: muto fino al rilascio.
        e.feed(&down(West, t + ms(30)));
        assert_eq!(e.muted(mask(&[West]), &[]), vec![]);
        e.reset(t + ms(40));
        assert_eq!(e.muted(mask(&[West]), &[]), vec![West]);
        assert_eq!(e.feed(&up(West, t + ms(50))), vec![]);
        assert_eq!(e.muted(0, &[]), vec![]);
    }

    #[test]
    fn dangerous_actions_never_fire_from_a_short_press() {
        let t = t0();
        let pericolose = [
            Action::ArmDisarm,
            Action::Kill,
            Action::Resume,
            Action::Takeoff,
            Action::Mode(FlightMode::Rtl),
            Action::Mode(FlightMode::Land),
            Action::Mode(FlightMode::SmartRtl),
        ];
        for a in pericolose {
            for g in [
                Gesture::Press(South),
                Gesture::DoublePress(South),
                Gesture::Hold(South),
            ] {
                if allowed(&a).contains(&g.kind()) {
                    continue;
                }
                let mappa = ButtonMap {
                    bindings: vec![bind(a.clone(), g)],
                };
                assert!(
                    validate(&mappa).contains(&MapIssue::NotAllowed(bind(a.clone(), g))),
                    "{a:?} {g:?}"
                );
                // Anche se la mappa arriva al motore, il gesto non vale.
                let mut e = primed(t, mappa);
                let mut uscite = vec![];
                for i in 0..4u64 {
                    let s = t + ms(i * 3000);
                    uscite.extend(e.feed(&down(South, s)));
                    uscite.extend(tick(&mut e, s + ms(50)));
                    uscite.extend(e.feed(&up(South, s + ms(100))));
                    uscite.extend(e.feed(&down(South, s + ms(200))));
                    uscite.extend(tick(&mut e, s + ms(2500)));
                    uscite.extend(e.feed(&up(South, s + ms(2600))));
                }
                assert_eq!(uscite, vec![], "{a:?} {g:?}");
            }
        }

        // Con la mappa predefinita, un colpo breve su ogni pulsante dà solo azioni medie.
        let mut e = engine(t);
        for (i, b) in PadButton::ALL.into_iter().enumerate() {
            let s = t + ms(i as u64 * 1000);
            let mut uscite = e.feed(&down(b, s));
            uscite.extend(tick(&mut e, s + ms(100)));
            uscite.extend(e.feed(&up(b, s + ms(150))));
            uscite.extend(tick(&mut e, s + ms(900)));
            for a in uscite {
                assert_eq!(a.class(), RiskClass::Medium, "{b:?} → {a:?}");
            }
        }
    }

    #[test]
    fn combo_buttons_have_no_press_of_their_own() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(DpadUp, t));
        e.feed(&down(Back, t));
        e.feed(&down(Start, t + ms(100)));
        // Un'altra pressione in corso non disturba la combinazione e viceversa.
        assert_eq!(
            e.feed(&up(DpadUp, t + ms(200))),
            vec![Action::Mode(FlightMode::AltHold)]
        );
        assert_eq!(e.feed(&up(Start, t + ms(300))), vec![]);
        assert_eq!(e.feed(&up(Back, t + ms(350))), vec![]);

        // Un binding proprio su un pulsante di combinazione è un conflitto e il motore lo ignora.
        let mappa = default_plus(bind(AUX, Gesture::Press(LeftShoulder)));
        let mut e = primed(t, mappa);
        e.feed(&down(LeftShoulder, t));
        assert_eq!(e.feed(&up(LeftShoulder, t + ms(100))), vec![]);
        e.feed(&down(LeftShoulder, t + ms(200)));
        e.feed(&down(RightShoulder, t + ms(300)));
        assert_eq!(tick(&mut e, t + ms(1800)), vec![Action::ArmDisarm]);
        assert_eq!(e.feed(&up(LeftShoulder, t + ms(1900))), vec![]);
    }

    #[test]
    fn conflicting_gestures_fire_nothing() {
        let t = t0();
        let mappa = default_plus(bind(Action::DriveToggle, Gesture::Press(DpadUp)));
        let mut e = primed(t, mappa);
        e.feed(&down(DpadUp, t));
        assert_eq!(e.feed(&up(DpadUp, t + ms(100))), vec![]);

        let mappa = default_plus(bind(AUX, Gesture::DoublePress(North)));
        let mut e = primed(t, mappa);
        e.feed(&down(North, t));
        assert_eq!(e.feed(&up(North, t + ms(100))), vec![]);
        e.feed(&down(North, t + ms(200)));
        assert_eq!(e.feed(&up(North, t + ms(300))), vec![]);
    }

    #[test]
    fn kill_on_single_press_is_refused() {
        let mut m = default_map();
        m.bindings.retain(|b| b.action != Action::Kill);
        m.bindings.push(bind(Action::Kill, Gesture::Press(Guide)));
        let issues = validate(&m);
        assert_eq!(
            issues,
            vec![MapIssue::NotAllowed(bind(
                Action::Kill,
                Gesture::Press(Guide)
            ))]
        );
        assert_eq!(
            issues[0].text(),
            "Spegni i motori: serve una combinazione di due pulsanti"
        );
    }

    #[test]
    fn missing_kill_is_refused() {
        let mut m = default_map();
        m.bindings.retain(|b| b.action != Action::Kill);
        assert_eq!(validate(&m), vec![MapIssue::MissingRequired(Action::Kill)]);

        let vuota = ButtonMap { bindings: vec![] };
        assert_eq!(
            validate(&vuota),
            vec![
                MapIssue::MissingRequired(Action::Kill),
                MapIssue::MissingRequired(Action::ArmDisarm),
                MapIssue::MissingRequired(Action::Resume),
            ]
        );
    }

    #[test]
    fn same_gesture_twice_is_a_conflict() {
        let doppione = bind(Action::DriveToggle, Gesture::Press(DpadUp));
        let m = default_plus(doppione.clone());
        assert_eq!(
            validate(&m),
            vec![MapIssue::SameGesture(
                bind(Action::Mode(FlightMode::AltHold), Gesture::Press(DpadUp)),
                doppione
            )]
        );
        // Una combinazione è la stessa in qualunque ordine.
        let rovescia = bind(Action::Resume, Gesture::Combo(Start, Back));
        let m = default_plus(rovescia.clone());
        assert_eq!(
            validate(&m),
            vec![MapIssue::SameGesture(
                bind(Action::Kill, Gesture::Combo(Back, Start)),
                rovescia
            )]
        );
    }

    #[test]
    fn press_and_double_on_same_button_conflict() {
        let m = default_plus(bind(AUX, Gesture::DoublePress(North)));
        assert_eq!(validate(&m), vec![MapIssue::PressAndDouble(North)]);
    }

    #[test]
    fn combo_button_with_own_action_conflict() {
        let propria = bind(AUX, Gesture::Press(LeftShoulder));
        let m = default_plus(propria);
        assert_eq!(
            validate(&m),
            vec![MapIssue::ComboButtonInUse {
                combo: bind(
                    Action::ArmDisarm,
                    Gesture::Combo(LeftShoulder, RightShoulder)
                ),
                button: LeftShoulder,
            }]
        );
    }

    #[test]
    fn combo_of_one_button_is_refused() {
        let mut m = default_map();
        m.bindings.retain(|b| b.action != Action::Kill);
        let storta = bind(Action::Kill, Gesture::Combo(Guide, Guide));
        m.bindings.push(storta.clone());
        assert_eq!(
            validate(&m),
            vec![MapIssue::ComboOfOneButton(storta.clone())]
        );
        let t = t0();
        let mut e = primed(t, m);
        e.feed(&down(Guide, t));
        assert_eq!(tick(&mut e, t + ms(3000)), vec![]);
    }

    #[test]
    fn issues_read_in_italian() {
        let casi = [
            (
                MapIssue::MissingRequired(Action::Resume),
                "Riprendi il comando: l'azione è obbligatoria, assegnale un gesto",
            ),
            (
                MapIssue::NotAllowed(bind(Action::ArmDisarm, Gesture::Press(South))),
                "Arma / disarma: serve una tenuta o una combinazione di due pulsanti",
            ),
            (
                MapIssue::NotAllowed(bind(Action::Mode(FlightMode::Loiter), Gesture::Hold(South))),
                "Modo Loiter: serve una pressione semplice",
            ),
            (
                MapIssue::NotAllowed(bind(AUX, Gesture::Hold(South))),
                "Funzione 9 (alto): serve una pressione semplice o doppia",
            ),
            (
                MapIssue::SameGesture(
                    bind(Action::Mode(FlightMode::AltHold), Gesture::Press(DpadUp)),
                    bind(Action::DriveToggle, Gesture::Press(DpadUp)),
                ),
                "Modo AltHold e Cine / Normale hanno lo stesso gesto: pressione di croce su",
            ),
            (
                MapIssue::PressAndDouble(North),
                "Y / △: non può avere insieme la pressione semplice e la doppia",
            ),
            (
                MapIssue::ComboButtonInUse {
                    combo: bind(Action::Kill, Gesture::Combo(Back, Start)),
                    button: Back,
                },
                "Back / Create sta nella combinazione di Spegni i motori: non può avere azioni sue",
            ),
            (
                MapIssue::ComboOfOneButton(bind(Action::Kill, Gesture::Combo(Guide, Guide))),
                "Spegni i motori: la combinazione vuole due pulsanti diversi",
            ),
            (
                MapIssue::KillButtonShared {
                    kill: bind(Action::Kill, Gesture::Combo(Back, Start)),
                    other: bind(Action::ArmDisarm, Gesture::Combo(Back, LeftShoulder)),
                    button: Back,
                },
                "Back / Create sta nella combinazione di Spegni i motori e in quella di \
                 Arma / disarma: i pulsanti di Spegni i motori sono solo suoi",
            ),
        ];
        for (issue, testo) in casi {
            assert_eq!(issue.text(), testo);
        }
    }

    // ---- Eventi di «Spegni i motori» ----

    use KillCancel::*;
    use KillGesture::*;

    #[test]
    fn kill_events_for_an_early_release() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t + ms(100)));
        assert_eq!(tick(&mut e, t + ms(500)), vec![]);
        e.feed(&up(Start, t + ms(600)));
        assert_eq!(
            e.drain_kill_events(),
            vec![(t + ms(100), Started), (t + ms(600), Cancelled(Released))]
        );
        assert_eq!(e.drain_kill_events(), vec![]);
    }

    #[test]
    fn kill_events_for_a_full_hold() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t + ms(100)));
        assert_eq!(tick(&mut e, t + ms(1100)), vec![Action::Kill]);
        // Lasciato dopo lo scatto: nessun annullamento.
        e.feed(&up(Back, t + ms(1200)));
        assert_eq!(
            e.drain_kill_events(),
            vec![(t + ms(100), Started), (t + ms(1100), Fired)]
        );
    }

    #[test]
    fn kill_events_say_why_the_gesture_was_cancelled() {
        // Perdita del joypad: il segnale di vita tace oltre LIFE_SILENCE.
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(Back, t));
        e.feed(&down(Start, t + ms(100)));
        assert_eq!(tick(&mut e, t + ms(300)), vec![]);
        let now = t + ms(300) + LIFE_SILENCE + ms(10);
        assert_eq!(e.tick(now, t + ms(300)), vec![]);
        assert_eq!(
            e.drain_kill_events(),
            vec![(t + ms(100), Started), (now, Cancelled(PadLost))]
        );
        // Azzeramento e nuova mappa.
        for nuova_mappa in [false, true] {
            let mut e = engine(t);
            e.feed(&down(Back, t));
            e.feed(&down(Start, t + ms(100)));
            if nuova_mappa {
                e.set_map(default_map(), t + ms(400));
            } else {
                e.reset(t + ms(400));
            }
            assert_eq!(
                e.drain_kill_events(),
                vec![(t + ms(100), Started), (t + ms(400), Cancelled(Reset))],
                "set_map: {nuova_mappa}"
            );
        }
        // Fronte indietro nel tempo: l'annullamento prende l'istante più recente visto, così
        // gli eventi restano in ordine.
        let mut e = engine(t);
        e.feed(&down(Back, t + ms(100)));
        e.feed(&down(Start, t + ms(200)));
        e.feed(&up(DpadUp, t + ms(150)));
        assert_eq!(
            e.drain_kill_events(),
            vec![(t + ms(200), Started), (t + ms(200), Cancelled(Reset))]
        );
    }

    #[test]
    fn kill_events_are_monotone_and_bounded() {
        // Senza `drain_kill_events` la coda non cresce oltre KILL_EVENTS_MAX: restano le
        // voci più recenti, in ordine di tempo.
        let t = t0();
        let mut e = engine(t);
        for k in 0..100u64 {
            let at = t + ms(1000 * k);
            e.feed(&down(Back, at));
            e.feed(&down(Start, at + ms(50)));
            e.feed(&up(Start, at + ms(300)));
            e.feed(&up(Back, at + ms(310)));
            let _ = tick(&mut e, at + ms(320));
        }
        let ev = e.drain_kill_events();
        assert_eq!(ev.len(), KILL_EVENTS_MAX);
        assert!(ev.windows(2).all(|w| w[0].0 <= w[1].0));
        assert_eq!(ev.last(), Some(&(t + ms(99_300), Cancelled(Released))));
    }

    #[test]
    fn other_combinations_give_no_kill_events() {
        let t = t0();
        let mut e = engine(t);
        e.feed(&down(LeftShoulder, t));
        e.feed(&down(RightShoulder, t + ms(100)));
        assert_eq!(tick(&mut e, t + ms(1700)), vec![Action::ArmDisarm]);
        e.feed(&up(LeftShoulder, t + ms(1800)));
        assert_eq!(e.drain_kill_events(), vec![]);
    }
}
