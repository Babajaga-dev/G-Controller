//! La vista di addestramento nella schermata di volo (piano del volo, task 28), solo con
//! il simulatore: nel rettangolo della mappa il drone finto in un campo artificiale
//! (`scene3d`), con l'esercizio, il modo richiesto e quello attuale, il tempo, il
//! giudizio che si forma e, alla fine, il risultato con «Ricomincia» e «Esercizio
//! successivo».
//!
//! **Da dove viene quello che si vede.** Posizione e assetto sono quelli della telemetria
//! che la stazione riceve dal finto (`Status::data`: GLOBAL_POSITION_INT in metri attorno
//! a casa con `flight::geo::offset_m`, ATTITUDE con lo scorrimento del task 3), con le
//! stesse regole di freschezza della mappa; mai lo stato interno del finto. Il giudizio
//! (`gc_core::training::Exercise`) riceve gli stessi campioni, uno per ogni posizione
//! arrivata. Quello che non si sa non si disegna: con casa, posizione, quota o assetto
//! ignoti o scaduti il drone non c'è, resta l'ombra tratteggiata dell'ultima posizione
//! nota e la ragione detta in parole.
//!
//! **L'ambiente** (selettore «Ambiente: Campo / Giardino», `environment_combo`): il campo
//! artificiale di sempre o il «Giardino», un giardino con alberi, panchina, lampioni,
//! recinzione, auto e palazzi, tutto con gli urti (`gc_core::training::environment`).
//! Vale per tutti gli esercizi e per il volo libero (il primo esercizio, la sola piazzola).
//! Come «Ricomincia» rimette il finto sulla piazzola, quindi si cambia solo da disarmati
//! (da armati o con l'armamento non noto è spento, con la ragione scritta: gli stessi
//! pulsanti e la stessa regola degli altri selettori). Il mondo è `world_in(env, id)`, lo
//! stesso per il giudizio, per la scena, per il finto (`simpanel`) e per il consiglio del
//! figurino; il confine è `World::bound_half`. La scelta si salva con le preferenze della
//! schermata di volo (`FlightPrefs::training_env`).
//!
//! **Il figurino del joypad** (in alto a destra, `HintBox`): un riquadro piccolo con il
//! joypad dell'utente e una frase corta che consigliano che cosa premere o muovere adesso,
//! secondo l'esercizio in corso. La logica è pura e provata in `gc_core::training::hint`
//! (fase, meta del passo `Exercise::goal`, posizione, prua, armamento e modo); qui e in
//! `advice` diventa la figura nella mappa vera delle levette e dei gesti del joypad
//! scelto (`Status::pad`). È solo un consiglio: non blocca, non nasconde e non ritarda
//! nessun comando, e la pagina continua a non mandare niente al veicolo.
//!
//! **Dove sta il figurino** (`HintBox`; a `app::MIN_SIZE` e sopra mai assente, sotto dove
//! non c'è posto niente parole piuttosto che sovrapporle a «Ricomincia»): il riquadro
//! intero (titolo, figura, tutte le righe) a destra, nel posto libero più in alto, se la mappa è abbastanza larga
//! accanto alla colonna di sinistra o se nel vuoto fra le sue due pile c'è l'altezza (e
//! se i segni della scena, ombra, urto e drone, lasciano il posto); si disegna dopo la
//! colonna e prima dei segni, che lo evitano. Altrimenti (la finestra minima) tutte le
//! parole, con il titolo, stanno in un'etichetta nella colonna di sinistra, sotto lo
//! stato, e la colonna rinuncia prima ai pezzi opzionali (selettori, riga dei modi) che
//! alle parole. Nessuna riga si toglie mai: le righe «posizione non nota» e «prua non
//! nota» spiegano le frecce che mancano.
//!
//! **Le due linguette del figurino** (`keymap::Tab`): «Consiglio joypad», quello sopra, e
//! «Mappa tasti» (`keymap`), che cosa fa ogni tasto di chi pilota, con il tasto premuto
//! acceso dal vivo. Un clic sull'altra linguetta la sceglie; la scelta vale finché l'app
//! resta aperta. La mappa sta solo nel riquadro intero: dove restano le sole parole (la
//! finestra minima) sono quelle del consiglio, perché la mappa, più alta, toglierebbe dalla
//! colonna il riquadro dei punteggi.
//!
//! **Che cosa la vista chiede al finto** (mai al collegamento: la pagina non manda niente
//! al veicolo, `draw` non riceve `Gcs`): la memoria di questo file non parla con nessuno,
//! tiene una richiesta (`Memory::take_pick`) che `simpanel` esegue sul `FakeVehicle`
//! (le levette in volo, il mondo dell'esercizio, la piazzola). La vista funziona solo con
//! la vista 3D disponibile; fuori dall'addestramento il finto resta com'era.
//!
//! **Costanti della scelta del programma**, da non presentare come fatti del drone vero:
//! `CRASH_VZ_MPS` 3,0 m/s, `DRONE_RADIUS_M` 0,35 m e `CONTACT_SINK_M` 0,05 m (core), e
//! qui `SETTLE` (l'attesa della posizione dalla piazzola dopo «Ricomincia»). Il modo
//! richiesto è quello di fabbrica degli esercizi (`DEFAULT_MODE`, AltHold), cambiabile dal
//! selettore del modo (`MODES`: AltHold, Stabilize, Loiter; con Loiter valgono anche
//! decollo e atterraggio in AltHold, `mode_counts`); l'ordine definitivo dei modi
//! lo decide il proprietario (domanda 4 del piano).

use std::time::{Duration, Instant};

use eframe::egui::{
    self, pos2, vec2, Button, Color32, ComboBox, CornerRadius, CursorIcon, Painter, Pos2, Rect,
    RichText, Sense, Shape, Stroke, StrokeKind, Ui, UiBuilder, Vec2,
};
use gc_core::calc::motors::quad_map;
use gc_core::figure::{AXIS_TIPS, UNIT_M};
use gc_core::flight::geo::offset_m;
use gc_core::flight::view::{Fix, FlightData, FlightParams};
use gc_core::link::Shared;
use gc_core::modes::copter_mode_name;
use gc_core::training::camera::{eye_in, look_around, CameraKind, Eye, Look};
use gc_core::training::exercise::{mode_counts, DEFAULT_MODE};
use gc_core::training::hint::{self, Held};
use gc_core::training::{
    syllabus, world_in, Environment, Exercise, ExerciseId, Fail, Phase, Route, Sample, World,
    DRONE_RADIUS_M, P3,
};

use super::advice::{self, Advice};
use super::keymap::{self, Tab};
use super::map::{self, Tag, TagLook, EDGE, PAD_X, PAD_Y, STACK_GAP, TAG_FONT};
use super::Status;
use crate::chrome::mode_text;
use crate::drone::Att as BodyAtt;
use crate::fmt::{num, MISSING};
use crate::pages::joypad::bench::figure::{paint_mini, MINI_HEIGHT, MINI_WIDTH};
use crate::quad::LiveOutputs;
use crate::scene3d::{self, DronePose, Scene, SceneStyle, ViewState};
use crate::theme::{Face, Tokens};
use crate::widgets::Icon;
use crate::widgets::ShowSettled;

/// L'etichetta della vista: il mondo che si vede è finto, e senza vento (la
/// semplificazione dichiarata del finto, il lato permissivo), e porta il nome dell'ambiente
/// scelto: resta scritto anche dove il selettore cede (la finestra minima da armati).
pub(crate) fn world_tag(env: Environment) -> String {
    format!("Ambiente simulato: {} · senza vento", env.title())
}
pub(crate) const RESTART: &str = "Ricomincia";
pub(crate) const NEXT: &str = "Esercizio successivo";
/// Perché «Ricomincia», «Esercizio successivo» e il selettore sono spenti da armati.
pub(crate) const DISARM_FIRST: &str = "Disarma prima di ricominciare";
/// Lo stesso, con l'armamento che non si sa: non si sposta un drone che potrebbe volare.
pub(crate) const ARMED_UNKNOWN: &str = "Armamento non noto: non si ricomincia";
pub(crate) const RESULT: &str = "Risultato nel simulatore";

/// Dopo «Ricomincia» la posizione che arriva è ancora quella di prima per qualche
/// istante: il nuovo giudizio la guarda solo dopo questo tempo (scelta del programma),
/// altrimenti un ritorno dentro un solido sarebbe un urto.
const SETTLE: Duration = Duration::from_secs(1);
/// La vista chiede un quadro ogni tanto per muoversi (60 al secondo, task 16).
const FRAME: Duration = Duration::from_millis(16);
/// Al più questa larghezza per le etichette e i riquadri: sulle mappe larghe la scena
/// resta libera.
const COLUMN_MAX: f32 = 300.0;
/// L'altezza dei pulsanti e dei selettori sopra la scena.
const CONTROL_H: f32 = 28.0;
/// Il raggio della freccia «fuori vista» e del segno dell'urto.
const MARK_R: f32 = 13.0;
/// Quanto resta fra due righe dei punteggi.
const ROW_GAP: f32 = 2.0;
/// Il titolo del riquadro del figurino: dice che è un consiglio.
pub(crate) const HINT_TITLE: &str = "Consiglio joypad";
/// La larghezza del riquadro del figurino: la figura intera e i margini.
const HINT_W: f32 = MINI_WIDTH + 2.0 * PAD_X;
/// Fra il titolo, la figura e le parole del figurino.
const HINT_GAP: f32 = 4.0;
/// Fra le due linguette del titolo del figurino («Consiglio joypad», «Mappa tasti»).
const TAB_GAP: f32 = 12.0;
/// Le larghezze, dalla più larga, a cui il figurino ridotto a sole parole prova a stare.
const HINT_WORDS_W: [f32; 3] = [COLUMN_MAX, 220.0, 160.0];
/// Di quanto scende, a ogni prova, la ricerca di un posto libero per le sole parole.
const HINT_SCAN: f32 = 4.0;
/// L'etichetta accanto alla punta del muso (l'asse X del figurino, `AXIS_TIPS`).
const NOSE_LABEL: &str = "X avanti";
/// Il drone è «grande abbastanza» per l'etichetta del muso quando la punta del muso cade
/// ad almeno due raggi di freccia dal suo centro, sullo schermo: più vicina, l'etichetta
/// coprirebbe il drone stesso e non si scrive.
pub(crate) const NOSE_MIN: f32 = 2.0 * MARK_R;
/// I numeri dei modi di ArduCopter che il selettore offre oltre ad AltHold (il core
/// nomina solo `DEFAULT_MODE`): Stabilize e Loiter.
pub(crate) const MODE_STABILIZE: u32 = 0;
pub(crate) const MODE_LOITER: u32 = 5;
/// I modi in cui si fa un esercizio, nell'ordine del piano (domanda 4): prima AltHold,
/// poi Stabilize, Loiter come variante.
const MODES: [u32; 3] = [DEFAULT_MODE, MODE_STABILIZE, MODE_LOITER];

/// I gradi di giro dello sguardo per pixel di trascinamento. Scelta del programma.
const LOOK_DEG_PER_PX: f32 = 0.3;
/// Il fattore di zoom per scatto di rotella. Scelta del programma.
const LOOK_ZOOM_STEP: f32 = 1.15;

/// La telecamera scelta.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum View {
    /// Di fabbrica: dal posto del pilota, la difficoltà vera del volo a vista.
    Pilot,
    Chase,
    Top,
}

impl View {
    pub(crate) const ALL: [View; 3] = [View::Pilot, View::Chase, View::Top];

    pub(crate) fn name(self) -> &'static str {
        match self {
            View::Pilot => "Dal posto del pilota",
            View::Chase => "Inseguimento",
            View::Top => "Dall'alto",
        }
    }

    fn camera(self) -> CameraKind {
        match self {
            View::Pilot => CameraKind::PilotSpot,
            View::Chase => CameraKind::Chase,
            View::Top => CameraKind::TopDown,
        }
    }
}

/// Quello che la pagina legge dallo stato condiviso, oltre alla fotografia del volo:
/// l'ora del quadro, quando è arrivata la posizione e se le eliche girano.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Feed {
    pub(crate) now: Instant,
    /// L'arrivo dell'ultima posizione, per dare al giudizio un campione per posizione.
    pub(crate) position_at: Option<Instant>,
    /// Armato con un'uscita comandata sopra `MOT_PWM_MIN` (`scene3d::props_spinning`).
    pub(crate) props_spinning: bool,
}

impl Feed {
    /// Lo stato di `s` a `now`, con la fotografia `data` e le soglie `params` già lette.
    pub(crate) fn read(s: &Shared, data: &FlightData, params: &FlightParams, now: Instant) -> Feed {
        let outputs = match s.vehicle.servo.zip(s.vehicle.servo_at) {
            Some((values, at)) => LiveOutputs::Received {
                values,
                age: now.saturating_duration_since(at),
            },
            None => LiveOutputs::Missing,
        };
        Feed {
            now,
            position_at: s.vehicle.flight.position.map(|p| p.at),
            props_spinning: scene3d::props_spinning(
                data.armed,
                &quad_map(&s.params),
                outputs,
                params.mot_pwm_min,
                params.mot_pwm_max,
            ),
        }
    }

    /// Un quadro a `now` senza posizione né eliche (le prove e la pagina senza stato).
    #[cfg(test)]
    pub(crate) fn idle(now: Instant) -> Feed {
        Feed {
            now,
            position_at: None,
            props_spinning: false,
        }
    }
}

/// Una prova finita di questa sessione.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Finished {
    id: ExerciseId,
}

/// Che cosa il pilota ha chiesto di cominciare: l'esercizio, il modo in cui si fa e
/// l'ambiente in cui si vola (Campo o Giardino).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Pick {
    pub(crate) id: ExerciseId,
    pub(crate) mode: u32,
    pub(crate) env: Environment,
}

/// Dove sta il drone secondo la telemetria e che cosa se ne disegna.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Pose {
    /// La posizione viva (nord, est, giù), se casa, posizione e quota sono note e fresche.
    pub(crate) pos: Option<P3>,
    /// Il drone da disegnare: posizione viva e assetto fresco.
    pub(crate) drone: Option<DronePose>,
    /// Senza drone, l'ultima posizione nota sulla terra (anche viva): l'ombra tratteggiata.
    pub(crate) ghost: Option<P3>,
    /// Perché il drone non c'è, in parole.
    pub(crate) hidden: Option<String>,
    /// La rotta in gradi, se l'assetto è fresco.
    pub(crate) heading_deg: Option<f32>,
}

/// Dove sta il drone e che cosa si può disegnare, dai dati del volo `status`.
pub(crate) fn pose(status: &Status) -> Pose {
    let data = &status.data;
    let from_home = |at| {
        data.home
            .and_then(|home| offset_m(home, at))
            .map(|[n, e]| (n as f32, e as f32))
    };
    let (live, last) = match data.fix {
        Fix::Live(at) => (from_home(at), None),
        Fix::Last { at, age, .. } => (None, from_home(at).map(|ne| (ne, age))),
        Fix::None => (None, None),
    };
    let alt = data.rel_alt.filter(|a| a.is_finite());
    let pos = live.zip(alt).map(|((n, e), a)| P3::new(n, e, -a));
    let att = match data.attitude {
        gc_core::flight::view::Att::Fresh { drawn, .. } => {
            Some(BodyAtt::from_euler(drawn.roll, drawn.pitch, drawn.yaw))
        }
        _ => None,
    };
    let drone = pos.zip(att).map(|(pos, att)| DronePose {
        pos,
        att,
        props_spinning: status.feed.props_spinning,
    });
    let hidden = if drone.is_some() {
        None
    } else if data.home.is_none() {
        Some("casa non nota".to_string())
    } else if let Some((_, age)) = last {
        Some(format!(
            "posizione scaduta, ultima nota {} s fa",
            age.as_secs()
        ))
    } else if live.is_none() {
        Some("posizione non nota".to_string())
    } else if pos.is_none() {
        Some("quota non nota".to_string())
    } else {
        Some(match data.attitude {
            gc_core::flight::view::Att::Stale { age } => {
                format!("assetto scaduto da {} s", age.as_secs())
            }
            _ => "assetto non noto".to_string(),
        })
    };
    let ghost = match (drone.is_some(), live, last) {
        (true, ..) => None,
        (false, Some((n, e)), _) | (false, None, Some(((n, e), _))) => Some(P3::new(n, e, 0.0)),
        (false, None, None) => None,
    };
    Pose {
        pos,
        drone,
        ghost,
        hidden,
        heading_deg: data.heading_deg,
    }
}

/// Quello che la vista di addestramento tiene fra un quadro e l'altro.
pub(crate) struct Memory {
    id: ExerciseId,
    /// L'ambiente in cui si vola: il mondo è quello di `world_in(env, id)`.
    env: Environment,
    world: World,
    exercise: Exercise,
    want: u32,
    view: View,
    /// L'occhio della telecamera, senza lo sguardo del mouse: è quello che si smorza.
    eye: Option<Eye>,
    /// Lo sguardo del mouse: trascinare col tasto sinistro gira, la rotella zooma, il
    /// doppio clic torna alla telecamera.
    look: Look,
    /// I punti della rotella non ancora diventati uno scatto (`map::wheel_steps`).
    wheel_points: f32,
    last_frame: Option<Instant>,
    epoch: Option<Instant>,
    fed_at: Option<Instant>,
    settle_until: Option<Instant>,
    session: Vec<Finished>,
    recorded: bool,
    hooked: bool,
    pick: Option<Pick>,
    /// L'ultima fase scritta nel registro di debug (`phase_change`).
    logged_phase: Option<String>,
    /// La memoria dell'isteresi del figurino fra un quadro e l'altro.
    held: Held,
    /// La linguetta del figurino: il consiglio o la mappa dei tasti.
    tab: Tab,
    /// Solo prove: l'ultima scena chiesta alla scheda video.
    #[cfg(test)]
    last: Option<Drawn>,
}

/// Solo prove: la scena dell'ultimo quadro.
#[cfg(test)]
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Drawn {
    pub(crate) pose: Pose,
    pub(crate) eye: Eye,
    pub(crate) route_next: Option<[f32; 2]>,
    pub(crate) phase: Phase,
    /// Il consiglio del figurino di questo quadro.
    pub(crate) advice: Advice,
}

impl Default for Memory {
    fn default() -> Memory {
        Memory::in_env(Environment::default())
    }
}

impl Memory {
    /// La memoria che parte nell'ambiente `env` (quello salvato nelle preferenze), con il
    /// primo esercizio, che è il volo libero (la sola piazzola).
    pub(crate) fn in_env(env: Environment) -> Memory {
        let id = syllabus()[0];
        let world = world_in(env, id);
        Memory {
            id,
            env,
            exercise: Exercise::new(id, &world).with_mode(DEFAULT_MODE),
            world,
            want: DEFAULT_MODE,
            view: View::Pilot,
            eye: None,
            look: Look::default(),
            wheel_points: 0.0,
            last_frame: None,
            epoch: None,
            fed_at: None,
            settle_until: None,
            session: Vec::new(),
            recorded: false,
            hooked: false,
            pick: None,
            logged_phase: None,
            held: Held::default(),
            tab: Tab::default(),
            #[cfg(test)]
            last: None,
        }
    }
}

impl Memory {
    /// L'ambiente in cui si vola adesso.
    pub(crate) fn env(&self) -> Environment {
        self.env
    }

    /// Il mondo dell'esercizio in corso: lo stesso che il finto deve avere.
    pub(crate) fn world(&self) -> &World {
        &self.world
    }

    /// Il finto ha le levette in volo e il mondo di questa vista.
    pub(crate) fn hooked(&self) -> bool {
        self.hooked
    }

    pub(crate) fn set_hooked(&mut self, on: bool) {
        self.hooked = on;
    }

    /// Che cosa il pilota ha chiesto di cominciare (lo stesso esercizio, per ricominciare, o
    /// un altro, e il modo), una volta sola. Chi lo esegue sul finto (`simpanel`) dà poi
    /// `begin`; il modo scelto vale solo da allora, così una piazzola rifiutata non lo
    /// cambia.
    pub(crate) fn take_pick(&mut self) -> Option<Pick> {
        self.pick.take()
    }

    /// La fase del giudizio, a parole del registro di debug, se è cambiata dall'ultima
    /// volta che l'ha chiesta.
    pub(crate) fn phase_change(&mut self) -> Option<String> {
        let now = format!("{:?}", self.exercise.phase());
        if self.logged_phase.as_ref() == Some(&now) {
            return None;
        }
        self.logged_phase = Some(now.clone());
        Some(now)
    }

    /// Un giudizio nuovo per `id` nel suo mondo, quello di `env`, e nel modo `mode`, dopo
    /// che il finto è stato rimesso sulla piazzola: la posizione di prima non conta più,
    /// la nuova si guarda da `SETTLE`.
    pub(crate) fn begin(&mut self, id: ExerciseId, mode: u32, env: Environment, now: Instant) {
        self.id = id;
        self.want = mode;
        self.env = env;
        self.world = world_in(env, id);
        self.exercise = Exercise::new(id, &self.world).with_mode(mode);
        self.recorded = false;
        self.settle_until = Some(now + SETTLE);
        self.eye = None;
        self.held = Held::default();
    }

    /// Il finto non c'è più (un altro collegamento): le sue levette e il suo mondo sono
    /// andati con lui; la prova riparte da capo alla prossima volta.
    pub(crate) fn forget(&mut self, now: Instant) {
        self.hooked = false;
        self.begin(self.id, self.want, self.env, now);
    }

    /// L'esercizio in corso.
    pub(crate) fn id(&self) -> ExerciseId {
        self.id
    }

    #[cfg(test)]
    pub(crate) fn exercise(&self) -> &Exercise {
        &self.exercise
    }

    #[cfg(test)]
    pub(crate) fn last(&self) -> Option<&Drawn> {
        self.last.as_ref()
    }

    /// La telecamera scelta.
    #[cfg(test)]
    pub(crate) fn chosen_view(&self) -> View {
        self.view
    }

    /// Il modo richiesto dell'esercizio in corso.
    #[cfg(test)]
    pub(crate) fn want(&self) -> u32 {
        self.want
    }

    #[cfg(test)]
    pub(crate) fn request_for_tests(&mut self, pick: Pick) {
        self.pick = Some(pick);
    }

    #[cfg(test)]
    pub(crate) fn with_view(mut self, view: View) -> Memory {
        self.view = view;
        self
    }

    #[cfg(test)]
    pub(crate) fn with_tab(mut self, tab: Tab) -> Memory {
        self.tab = tab;
        self
    }

    #[cfg(test)]
    pub(crate) fn with_exercise(mut self, id: ExerciseId, exercise: Exercise) -> Memory {
        self.id = id;
        self.world = world_in(self.env, id);
        self.exercise = exercise;
        self
    }

    /// Un campione per ogni posizione arrivata; senza una posizione viva, un campione
    /// senza posizione (il giudizio va in pausa dopo `POSITION_STALE_S` e lo dice).
    fn feed(&mut self, status: &Status, pose: &Pose) {
        let feed = &status.feed;
        let epoch = *self.epoch.get_or_insert(feed.now);
        let secs = |at: Instant| at.saturating_duration_since(epoch).as_secs_f64();
        if self.settle_until.is_some_and(|until| feed.now < until) {
            return;
        }
        let data = &status.data;
        let t = match (pose.pos, feed.position_at) {
            (Some(_), Some(at)) => {
                if self.fed_at == Some(at) {
                    return;
                }
                self.fed_at = Some(at);
                secs(at)
            }
            _ => secs(feed.now),
        };
        self.exercise.feed(&Sample {
            t,
            pos: pose.pos,
            yaw_deg: pose.heading_deg,
            mode: data.custom_mode,
            armed: data.armed,
            // La scheda finta non manda EXTENDED_SYS_STATE: «a terra» lo dice la posizione.
            landed: None,
        });
        if self.exercise.phase().is_closed() && !self.recorded {
            self.recorded = true;
            self.session.push(Finished { id: self.id });
        }
    }

    /// Le prove finite in questa sessione per l'esercizio in corso.
    fn attempts(&self) -> usize {
        self.session.iter().filter(|f| f.id == self.id).count()
    }

    /// Il consiglio del figurino per questo quadro: la logica pura di `hint` sulla fase, la
    /// meta del passo e la telemetria, poi detto nel joypad dell'utente (`advice`).
    fn advise(&mut self, status: &Status, pose: &Pose) -> Advice {
        let data = &status.data;
        let (hint, held) = hint::advise(
            &hint::Input {
                phase: self.exercise.phase(),
                want: self.want,
                goal: self.exercise.goal(),
                pos: pose.pos,
                yaw_deg: pose.heading_deg,
                armed: data.armed,
                mode: data.custom_mode,
            },
            self.held,
        );
        self.held = held;
        advice::advice(&hint, &status.pad)
    }

    /// La vista di addestramento nel rettangolo `rect`: il giudizio riceve i campioni, la
    /// scena si disegna con la telecamera scelta e sopra le scritte, i selettori, il
    /// risultato e i pulsanti. Chiede un quadro ogni `FRAME`: la scena si muove.
    pub(crate) fn view(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        rect: Rect,
        status: &Status,
        view3d: &mut ViewState,
    ) {
        if rect.width() < 1.0 || rect.height() < 1.0 {
            return;
        }
        ui.ctx().request_repaint_after(FRAME);
        let pose = pose(status);
        self.feed(status, &pose);
        // Il consiglio si calcola anche sotto la mappa dei tasti: l'isteresi resta al passo,
        // e le sole parole sono sempre le sue.
        let advice = self.advise(status, &pose);
        let keys = (self.tab == Tab::Keys).then(|| keymap::keys(&status.pad, status.pad_live));
        let now = status.feed.now;
        let dt = self.last_frame.map_or(0.0, |last| {
            now.saturating_duration_since(last).as_secs_f32()
        });
        self.last_frame = Some(now);
        let aspect = rect.width() / rect.height();
        let next = eye_in(
            &self.world,
            self.view.camera(),
            pose.pos.or(pose.ghost),
            pose.heading_deg,
            self.eye.as_ref(),
            dt,
            aspect,
        );
        self.eye = Some(next);
        self.steer(ui, rect);
        let next = look_around(&self.world, next, self.look);
        let route = self.exercise.route();
        let scene = Scene {
            world: &self.world,
            drone: pose.drone,
            eye: next,
            route: Some(&route),
            style: SceneStyle::new(t),
            grid: self.env == Environment::Field,
        };
        let painter = ui.painter_at(rect);
        // Sotto la scena il suo stesso fondo: si vede anche nel quadro in cui la scheda
        // video rifiuta la vista, prima del testo che lo dice.
        painter.rect_filled(rect, CornerRadius::ZERO, t.sky);
        painter.add(view3d.show(rect, &scene));
        #[cfg(test)]
        {
            self.last = Some(Drawn {
                pose: pose.clone(),
                eye: next,
                route_next: route.next.map(|m| m.at),
                phase: self.exercise.phase().clone(),
                advice: advice.clone(),
            });
        }
        let ov = Overlay::new(ui, t, rect);
        let frame = Frame {
            status,
            pose: &pose,
            route: &route,
            eye: next,
            advice: &advice,
            keys: keys.as_ref(),
        };
        self.overlay(ui, t, &ov, &frame);
    }

    /// Il mouse sulla scena: trascinare col tasto sinistro gira lo sguardo attorno al
    /// bersaglio, la rotella zooma, il doppio clic torna alla telecamera. La scena si
    /// registra prima delle scritte e dei pulsanti, che le stanno sopra e restano loro.
    fn steer(&mut self, ui: &Ui, rect: Rect) {
        let r = ui.interact(
            rect,
            ui.scope_id().with("addestramento-scena"),
            Sense::click_and_drag(),
        );
        if r.double_clicked() {
            self.look = Look::default();
        }
        if r.dragged_by(egui::PointerButton::Primary) {
            let d = r.drag_delta();
            self.look
                .turn(-d.x * LOOK_DEG_PER_PX, d.y * LOOK_DEG_PER_PX);
            ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
        } else if r.hovered() {
            ui.ctx().set_cursor_icon(CursorIcon::Grab);
        }
        if r.hovered() {
            let steps = ui.input(|i| map::wheel_steps(&i.events, &mut self.wheel_points));
            if steps != 0 {
                self.look.zoom_by(LOOK_ZOOM_STEP.powi(steps));
            }
        }
    }

    /// Le scritte, i selettori e i pulsanti sopra la scena, poi i segni (ombra, urto,
    /// quota, freccia) che si mettono dove non coprono niente. Dall'alto: l'etichetta del
    /// mondo, i selettori dell'esercizio, della vista e del modo, il modo richiesto e
    /// quello attuale (una riga, con l'icona che dice se coincidono), lo stato; dal basso:
    /// il tempo, la nota del drone che non si vede, la ragione dei comandi spenti, i
    /// pulsanti e il riquadro dei punteggi. Quando lo spazio non basta si rinuncia,
    /// nell'ordine, al selettore della vista, a quello dell'esercizio, a quello del modo
    /// e alla riga dei modi, finché il riquadro dei punteggi ci sta intero; se ancora non
    /// basta, le sue righe scorrono (sempre righe intere).
    fn overlay(&mut self, ui: &mut Ui, t: &Tokens, ov: &Overlay, frame: &Frame) {
        let Frame { status, pose, .. } = *frame;
        let data = &status.data;
        let phase = self.exercise.phase().clone();
        let closed = phase.is_closed();
        let reason = match data.armed {
            Some(false) => None,
            Some(true) => Some(DISARM_FIRST),
            None => Some(ARMED_UNKNOWN),
        };
        let enabled = reason.is_none();
        let world_tag = ov.tag(ui, &world_tag(self.env), Icon::Info, None);
        let want_text = mode_text(Some(true), want_name(self.want), Some(self.want))
            .unwrap_or_else(|| MISSING.to_string());
        let now_text = mode_text(
            data.copter,
            data.custom_mode.and_then(copter_mode_name),
            data.custom_mode,
        )
        .unwrap_or_else(|| MISSING.to_string());
        let in_mode = data.custom_mode.is_some_and(|m| mode_counts(self.want, m));
        let (mode_icon, mode_tone) = if in_mode {
            (Icon::Check, t.ok)
        } else {
            (Icon::Alert, t.warn)
        };
        let mode_tag = ov.tag(
            ui,
            &format!("Modo richiesto: {want_text} · attuale: {now_text}"),
            mode_icon,
            Some(mode_tone),
        );
        let (state_icon, state_tone, state_text) = state_of(t, &phase);
        let state_tag = ov.tag(ui, &state_text, state_icon, Some(state_tone));
        let air = num(Some(f64::from(self.exercise.air_s())), 1);
        let time_tag = ov.tag(ui, &format!("Tempo di volo: {air} s"), Icon::Clock, None);
        let hidden_tag = pose.hidden.as_ref().map(|why| {
            ov.tag(
                ui,
                &format!("Drone non visibile: {why}"),
                Icon::Alert,
                Some(t.warn),
            )
        });
        let reason_tag = reason.map(|why| ov.tag(ui, why, Icon::Lock, Some(t.warn)));
        let restart_w = ov.button_width(ui, RESTART);
        let next_w = ov.button_width(ui, NEXT);
        let list = syllabus();
        let next_id = list
            .iter()
            .position(|id| *id == self.id)
            .and_then(|i| list.get(i + 1))
            .copied()
            .filter(|_| closed);
        let panel = Panel::new(ui, ov, self);
        let combo_w = ov.combo_width(ui);

        // Quanto sta in basso, dal fondo, senza il riquadro dei punteggi.
        let mut bottom = time_tag.size.y + STACK_GAP + CONTROL_H;
        if let Some(h) = &hidden_tag {
            bottom += STACK_GAP + h.size.y;
        }
        if let Some(r) = &reason_tag {
            bottom += STACK_GAP + r.size.y;
        }
        // Quanto sta in alto, con `extra` per le parole del figurino se stanno nella
        // colonna; i cinque pezzi a cui si rinuncia, nell'ordine: il selettore della
        // vista, quello dell'esercizio, quello del modo, quello dell'ambiente, la riga dei
        // modi (l'ambiente è il penultimo: è la scelta nuova, e la riga dei modi ripete
        // quello che il selettore del modo già dice).
        let top = |keep: &[bool; 5], extra: f32| {
            let mut h = world_tag.size.y + STACK_GAP + state_tag.size.y + extra;
            let items = [CONTROL_H, CONTROL_H, CONTROL_H, CONTROL_H, mode_tag.size.y];
            for (on, h_item) in keep.iter().zip(items) {
                if *on {
                    h += STACK_GAP + h_item;
                }
            }
            h
        };
        let room = ov.rect.height() - 2.0 * EDGE;
        let left =
            |keep: &[bool; 5], extra: f32| room - top(keep, extra) - 2.0 * STACK_GAP - bottom;
        let fit = |extra: f32| {
            let mut keep = [
                combo_w.is_some(),
                combo_w.is_some(),
                combo_w.is_some(),
                combo_w.is_some(),
                true,
            ];
            for slot in 0..keep.len() {
                if panel.height() > left(&keep, extra) {
                    keep[slot] = false;
                }
            }
            keep
        };
        // Il figurino: intero a destra se ci sta, accanto alla colonna di sinistra (la più
        // larga delle sue righe) o nel vuoto fra le due pile; altrimenti le sue parole
        // stanno nella colonna, sotto lo stato, e la colonna rinuncia ai pezzi opzionali
        // prima di perderle.
        let hint = HintBox::new(ui, ov, frame, self.tab);
        let plain = fit(0.0);
        let column_w = [
            Some(world_tag.size.x),
            Some(mode_tag.size.x),
            Some(state_tag.size.x),
            Some(time_tag.size.x),
            hidden_tag.as_ref().map(|h| h.size.x),
            reason_tag.as_ref().map(|r| r.size.x),
            combo_w,
            Some(restart_w + next_id.map_or(0.0, |_| STACK_GAP + next_w)),
            (panel.height() > 0.0).then_some(panel.width),
        ]
        .into_iter()
        .flatten()
        .fold(0.0, f32::max);
        // Un posto a destra per il riquadro intero esiste se è largo abbastanza e se, accanto
        // alla colonna o nel vuoto fra le sue due pile, c'è un'altezza libera dai segni
        // della scena (gli stessi che `place` evita).
        let clear = scene_clear(ov, frame, &phase);
        let (box_w, box_h) = (HINT_W, hint.height());
        let right = ov.rect.right() - EDGE;
        let spot_ok = |y: f32| {
            let r = Rect::from_min_size(pos2(right - box_w, y), vec2(box_w, box_h));
            !clear.iter().any(|c| c.intersects(r.expand(4.0)))
        };
        let wide = ov.rect.width() >= 2.0 * EDGE + box_w;
        let first = ov.rect.top() + EDGE;
        let beside = wide
            && ov.rect.width() >= 2.0 * EDGE + column_w + STACK_GAP + box_w
            && room >= box_h
            && spot_ok(first);
        let gap_top = first + top(&plain, 0.0) + STACK_GAP;
        let gap_bottom = ov.rect.bottom()
            - EDGE
            - bottom
            - panel.height_within(left(&plain, 0.0)).unwrap_or(0.0)
            - 2.0 * STACK_GAP;
        let between = wide && {
            let mut y = gap_top;
            let mut found = false;
            while y + box_h <= gap_bottom {
                if spot_ok(y) {
                    found = true;
                    break;
                }
                y += HINT_SCAN;
            }
            found
        };
        let mut words = (!(beside || between)).then(|| hint.words(ui, ov, ov.column));
        let mut extra = words.as_ref().map_or(0.0, |w| STACK_GAP + w.size.y);
        let mut keep = fit(extra);
        // Sotto la finestra minima, dove nemmeno senza i pezzi opzionali le parole stanno
        // nella colonna senza toccare le altre scritte, non si disegnano (mai sopra una
        // scritta o un pulsante).
        if left(&keep, extra) < 0.0 && left(&plain, 0.0) >= 0.0 {
            words = None;
            extra = 0.0;
            keep = plain;
        }
        let panel_height = panel.height_within(left(&keep, extra));

        let painter = ui.painter_at(ov.rect);
        let x = ov.rect.left() + EDGE;
        // Dall'alto.
        let mut y = ov.put(&painter, &world_tag, pos2(x, ov.rect.top() + EDGE)) + STACK_GAP;
        if let (Some(w), true) = (combo_w, keep[1]) {
            let r = Rect::from_min_size(pos2(x, y), vec2(w, CONTROL_H));
            if let Some(id) = self.exercise_combo(ui, ov, r, enabled) {
                self.pick = Some(Pick {
                    id,
                    mode: self.want,
                    env: self.env,
                });
            }
            y = r.bottom() + STACK_GAP;
        }
        if let (Some(w), true) = (combo_w, keep[3]) {
            let r = Rect::from_min_size(pos2(x, y), vec2(w, CONTROL_H));
            if let Some(env) = self.environment_combo(ui, ov, r, enabled) {
                self.pick = Some(Pick {
                    id: self.id,
                    mode: self.want,
                    env,
                });
            }
            y = r.bottom() + STACK_GAP;
        }
        if let (Some(w), true) = (combo_w, keep[0]) {
            let r = Rect::from_min_size(pos2(x, y), vec2(w, CONTROL_H));
            self.view_combo(ui, ov, r);
            y = r.bottom() + STACK_GAP;
        }
        if let (Some(w), true) = (combo_w, keep[2]) {
            let r = Rect::from_min_size(pos2(x, y), vec2(w, CONTROL_H));
            if let Some(mode) = self.mode_combo(ui, ov, r, enabled) {
                self.pick = Some(Pick {
                    id: self.id,
                    mode,
                    env: self.env,
                });
            }
            y = r.bottom() + STACK_GAP;
        }
        if keep[4] {
            y = ov.put(&painter, &mode_tag, pos2(x, y)) + STACK_GAP;
        }
        y = ov.put(&painter, &state_tag, pos2(x, y));
        if let Some(tag) = &words {
            ov.put(&painter, tag, pos2(x, y + STACK_GAP));
        }
        // Dal basso.
        let mut y = ov.rect.bottom() - EDGE - time_tag.size.y;
        ov.put(&painter, &time_tag, pos2(x, y));
        if let Some(h) = &hidden_tag {
            y -= STACK_GAP + h.size.y;
            ov.put(&painter, h, pos2(x, y));
        }
        if let Some(r) = &reason_tag {
            y -= STACK_GAP + r.size.y;
            ov.put(&painter, r, pos2(x, y));
        }
        y -= STACK_GAP + CONTROL_H;
        let restart = Rect::from_min_size(pos2(x, y), vec2(restart_w, CONTROL_H));
        if ov.button(ui, restart, RESTART, enabled) {
            self.pick = Some(Pick {
                id: self.id,
                mode: self.want,
                env: self.env,
            });
        }
        if let Some(id) = next_id {
            let r = Rect::from_min_size(
                pos2(restart.right() + STACK_GAP, y),
                vec2(next_w, CONTROL_H),
            );
            if ov.button(ui, r, NEXT, enabled) {
                self.pick = Some(Pick {
                    id,
                    mode: self.want,
                    env: self.env,
                });
            }
        }
        if let Some(height) = panel_height.filter(|h| *h > 0.0) {
            y -= STACK_GAP + height;
            panel.paint(ui, &painter, ov, pos2(x, y), height);
        }
        if words.is_none() {
            if let Some(tab) = hint.place(ui, t, ov, &clear) {
                self.tab = tab;
            }
        }
        self.marks(ui, t, ov, frame, &phase);
    }

    /// Il selettore degli esercizi: dà quello scelto, se è un altro.
    fn exercise_combo(
        &self,
        ui: &mut Ui,
        ov: &Overlay,
        rect: Rect,
        enabled: bool,
    ) -> Option<ExerciseId> {
        let mut picked = None;
        ov.combo(
            ui,
            rect,
            "addestramento-esercizio",
            self.id.title(),
            enabled,
            |ui| {
                for id in syllabus() {
                    if ui.selectable_label(*id == self.id, id.title()).clicked() && *id != self.id {
                        picked = Some(*id);
                    }
                }
            },
        );
        picked
    }

    /// Il selettore dell'ambiente (Campo o Giardino): dà quello scelto, se è un altro. Cambiare
    /// l'ambiente rimette il finto sulla piazzola e fa ricominciare la prova (il mondo è
    /// un altro), quindi è spento negli stessi casi dei pulsanti: da armati, o con
    /// l'armamento non noto, e la ragione è scritta sotto («Disarma prima di
    /// ricominciare»).
    fn environment_combo(
        &self,
        ui: &mut Ui,
        ov: &Overlay,
        rect: Rect,
        enabled: bool,
    ) -> Option<Environment> {
        let mut picked = None;
        ov.combo(
            ui,
            rect,
            "addestramento-ambiente",
            &environment_label(self.env),
            enabled,
            |ui| {
                for env in Environment::ALL {
                    if ui
                        .selectable_label(env == self.env, environment_label(env))
                        .clicked()
                        && env != self.env
                    {
                        picked = Some(env);
                    }
                }
            },
        );
        picked
    }

    /// Il selettore del modo richiesto: dà quello scelto, se è un altro. Il giudizio
    /// ricomincia nel modo nuovo (come per un altro esercizio: il finto torna sulla
    /// piazzola), quindi è spento negli stessi casi.
    fn mode_combo(&self, ui: &mut Ui, ov: &Overlay, rect: Rect, enabled: bool) -> Option<u32> {
        let mut picked = None;
        ov.combo(
            ui,
            rect,
            "addestramento-modo",
            &mode_label(self.want),
            enabled,
            |ui| {
                for mode in MODES {
                    if ui
                        .selectable_label(mode == self.want, mode_label(mode))
                        .clicked()
                        && mode != self.want
                    {
                        picked = Some(mode);
                    }
                }
            },
        );
        picked
    }

    /// Il selettore della vista; la telecamera cambia subito (stacco voluto).
    fn view_combo(&mut self, ui: &mut Ui, ov: &Overlay, rect: Rect) {
        let mut chosen = None;
        let current = self.view;
        ov.combo(
            ui,
            rect,
            "addestramento-vista",
            current.name(),
            true,
            |ui| {
                for view in View::ALL {
                    if ui.selectable_label(view == current, view.name()).clicked() {
                        chosen = Some(view);
                    }
                }
            },
        );
        if let Some(view) = chosen.filter(|v| *v != current) {
            self.view = view;
            self.eye = None;
            self.look = Look::default();
        }
    }

    /// I segni sulla scena: l'ombra tratteggiata dell'ultima posizione nota, il punto
    /// dell'urto, la quota accanto al drone e la freccia verso la prossima meta quando non
    /// si vede. Ognuno sta dove non copre una scritta.
    fn marks(&self, ui: &Ui, t: &Tokens, ov: &Overlay, frame: &Frame, phase: &Phase) {
        let Frame {
            pose, route, eye, ..
        } = *frame;
        let painter = ui.painter_at(ov.rect);
        let aspect = ov.rect.width() / ov.rect.height();
        let screen = |p: P3| scene3d::project(&eye, aspect, p).map(|u| ov.at(u));
        if let Some(ring) = pose.ghost.and_then(|g| ghost_ring(&screen, g)) {
            let stroke = Stroke::new(2.0, t.train_plumb);
            painter.extend(Shape::dashed_line(&ring, stroke, 5.0, 4.0));
        }
        if let Phase::Failed(Fail::Crash { at }) = phase {
            if let Some(p) = screen(*at).filter(|p| ov.rect.contains(*p)) {
                painter.circle_filled(p, MARK_R - 3.0, ov.look.fill);
                let arm = (MARK_R - 6.0) * 0.7;
                let stroke = Stroke::new(2.5, t.bad);
                painter.line_segment([p + vec2(-arm, -arm), p + vec2(arm, arm)], stroke);
                painter.line_segment([p + vec2(-arm, arm), p + vec2(arm, -arm)], stroke);
            }
        }
        if let Some(drone) = &pose.drone {
            if let Some(p) = screen(drone.pos).filter(|p| ov.rect.contains(*p)) {
                let text = format!("{} m", num(Some(f64::from(-drone.pos.d)), 1));
                ov.beside(ui, &painter, &text, p, Vec2::X);
                // «X avanti» accanto alla punta del muso, solo se il drone è grande
                // abbastanza da non coprirsi con la scritta.
                let tip = screen(nose_tip(drone)).filter(|q| ov.rect.contains(*q));
                if let Some(q) = tip.filter(|q| (*q - p).length() >= NOSE_MIN) {
                    // Il corpo del drone è un posto preso: l'etichetta del muso non ci
                    // cade sopra nemmeno dal lato del centro (il disco di `body_radius`;
                    // la quota è già messa).
                    ov.body.set(Some((p, body_radius((q - p).length()))));
                    ov.beside(ui, &painter, NOSE_LABEL, q, q - p);
                }
            }
        }
        if let Some(next) = route.next {
            let target = P3::new(next.at[0], next.at[1], 0.0);
            let seen = scene3d::project(&eye, aspect, target)
                .is_some_and(|u| (0.0..=1.0).contains(&u.x) && (0.0..=1.0).contains(&u.y));
            if !seen {
                if let Some(dir) = scene3d::direction(&eye, target) {
                    ov.arrow(&painter, t, dir);
                }
            }
        }
    }
}

/// Quello che un quadro della vista ha già deciso: i dati, la posa, il percorso e l'occhio.
#[derive(Clone, Copy)]
struct Frame<'a> {
    status: &'a Status,
    pose: &'a Pose,
    route: &'a Route,
    eye: Eye,
    advice: &'a Advice,
    /// La mappa dei tasti, con la linguetta «Mappa tasti».
    keys: Option<&'a Advice>,
}

/// I posti della scena che il figurino non copre: l'ombra tratteggiata, il segno
/// dell'urto e il drone con il suo muso. Sono segni della scena, non scritte: i segni si
/// disegnano dopo il figurino e non lo evitano, quindi è lui a lasciarli liberi.
fn scene_clear(ov: &Overlay, frame: &Frame, phase: &Phase) -> Vec<Rect> {
    let Frame { pose, eye, .. } = *frame;
    let aspect = ov.rect.width() / ov.rect.height();
    let screen = |p: P3| scene3d::project(&eye, aspect, p).map(|u| ov.at(u));
    let mut clear = Vec::new();
    if let Some(ring) = pose.ghost.and_then(|g| ghost_ring(&screen, g)) {
        clear.push(Rect::from_points(&ring).expand(MARK_R));
    }
    if let Phase::Failed(Fail::Crash { at }) = phase {
        if let Some(p) = screen(*at) {
            clear.push(Rect::from_center_size(p, Vec2::splat(2.0 * MARK_R)));
        }
    }
    if let Some(drone) = &pose.drone {
        if let Some(p) = screen(drone.pos) {
            let reach = screen(nose_tip(drone)).map_or(0.0, |q| (q - p).length());
            clear.push(Rect::from_center_size(
                p,
                Vec2::splat(2.0 * (reach + 2.0 * MARK_R)),
            ));
        }
    }
    clear
}

/// Il riquadro del figurino: le due linguette del titolo («Consiglio joypad» e «Mappa
/// tasti», `keymap::Tab`), la figura piccola del joypad e le parole della linguetta
/// scelta, tutte le righe (mai una di meno: le righe «posizione non nota» e «prua non
/// nota» spiegano l'assenza di una freccia). La linguetta scelta è in grassetto e
/// sottolineata, mai solo col colore; un clic sull'altra la sceglie.
struct HintBox<'a> {
    /// Il consiglio: le sole parole sono sempre le sue.
    advice: &'a Advice,
    /// Quello che mostra il riquadro intero: il consiglio o la mappa dei tasti.
    shown: &'a Advice,
    tab: Tab,
    tabs: [(Tab, std::sync::Arc<egui::Galley>); 2],
    rows: Vec<std::sync::Arc<egui::Galley>>,
}

impl<'a> HintBox<'a> {
    fn new(ui: &Ui, ov: &Overlay, frame: &Frame<'a>, tab: Tab) -> HintBox<'a> {
        let (advice, shown) = (frame.advice, frame.keys.unwrap_or(frame.advice));
        let painter = ui.painter();
        let ink = ov.look.ink;
        let tabs = [Tab::Advice, Tab::Keys].map(|t| {
            let face = if t == tab { Face::Semibold } else { Face::Body };
            (
                t,
                painter.layout_no_wrap(t.title().to_owned(), face.font(TAG_FONT), ink),
            )
        });
        let rows = shown
            .lines
            .iter()
            .map(|line| painter.layout(line.clone(), Face::Body.font(TAG_FONT), ink, MINI_WIDTH))
            .collect();
        HintBox {
            advice,
            shown,
            tab,
            tabs,
            rows,
        }
    }

    /// L'altezza della riga delle linguette.
    fn title_h(&self) -> f32 {
        self.tabs
            .iter()
            .map(|(_, g)| g.size().y)
            .fold(0.0, f32::max)
    }

    fn height(&self) -> f32 {
        let text: f32 = self.rows.iter().map(|g| g.size().y).sum();
        2.0 * PAD_Y
            + self.title_h()
            + 2.0 * HINT_GAP
            + MINI_HEIGHT
            + text
            + ROW_GAP * self.rows.len().saturating_sub(1) as f32
    }

    /// Le sole parole del consiglio, in un'etichetta larga al più `wrap`: il titolo e ogni
    /// riga a capo.
    fn words(&self, ui: &Ui, ov: &Overlay, wrap: f32) -> Tag {
        let text = format!("{HINT_TITLE}\n{}", self.advice.lines.join("\n"));
        Tag::new(
            ui,
            &text,
            Face::Medium.font(TAG_FONT),
            ov.look.ink,
            Some((Icon::Info, ov.look.ink)),
            wrap,
        )
    }

    /// Il riquadro intero con l'angolo in alto a sinistra in `at`; dà dove sta ogni
    /// linguetta.
    fn paint(&self, painter: &Painter, t: &Tokens, ov: &Overlay, at: Pos2) -> [(Tab, Rect); 2] {
        let ink = ov.look.ink;
        let rect = Rect::from_min_size(at, vec2(HINT_W, self.height()));
        painter.rect(
            rect,
            CornerRadius::same(6),
            ov.look.fill,
            ov.look.stroke,
            StrokeKind::Inside,
        );
        let inner = rect.shrink2(vec2(PAD_X, PAD_Y));
        let mut x = inner.left();
        let places = self.tabs.clone().map(|(tab, g)| {
            let r = Rect::from_min_size(pos2(x, inner.top()), g.size());
            painter.galley(r.min, g, ink);
            if tab == self.tab {
                painter.hline(r.x_range(), r.bottom(), Stroke::new(1.5, ink));
            }
            x = r.right() + TAB_GAP;
            (tab, r)
        });
        let fig = Rect::from_min_size(
            pos2(inner.left(), inner.top() + self.title_h() + HINT_GAP),
            vec2(inner.width(), MINI_HEIGHT),
        );
        // La figura sta su un fondo pieno: i suoi colori sono quelli della pagina, non
        // quelli delle etichette semitrasparenti.
        painter.rect_filled(fig, CornerRadius::same(4), t.panel);
        paint_mini(painter, fig, t, &self.shown.figure);
        let mut y = fig.bottom() + HINT_GAP;
        for g in &self.rows {
            painter.galley(pos2(inner.left(), y), g.clone(), ink);
            y += g.size().y + ROW_GAP;
        }
        ov.taken.borrow_mut().push(rect);
        places
    }

    /// Il riquadro a destra, nel posto libero più in alto (da `EDGE` dal bordo in giù, a
    /// passi di `HINT_SCAN`, senza coprire scritte né segni della scena). Se non c'è un
    /// posto, tutte le parole in un'etichetta nel primo posto libero lungo il bordo
    /// destro. Niente se non c'è nemmeno quello: a `MIN_SIZE` (1000×640, il minimo della
    /// finestra) e sopra non succede, perché `overlay` riserva le parole nella colonna di
    /// sinistra quando il riquadro non ci sta; sotto, dove neanche la colonna le tiene,
    /// niente parole piuttosto che sovrapporle a «Ricomincia». Dà la linguetta scelta con
    /// un clic in questo quadro, se c'è.
    fn place(&self, ui: &Ui, t: &Tokens, ov: &Overlay, clear: &[Rect]) -> Option<Tab> {
        let painter = ui.painter_at(ov.rect);
        let free =
            |rect: Rect| ov.is_free(rect) && !clear.iter().any(|c| c.intersects(rect.expand(2.0)));
        let (right, top) = (ov.rect.right() - EDGE, ov.rect.top() + EDGE);
        let scan = |size: Vec2| {
            let last = ov.rect.bottom() - EDGE - size.y;
            let mut y = top;
            while y <= last {
                let at = pos2(right - size.x, y);
                if free(Rect::from_min_size(at, size)) {
                    return Some(at);
                }
                y += HINT_SCAN;
            }
            None
        };
        if let Some(at) = scan(vec2(HINT_W, self.height())) {
            let places = self.paint(&painter, t, ov, at);
            return places
                .into_iter()
                .find(|(tab, r)| *tab != self.tab && switched(ui, *r, *tab))
                .map(|(tab, _)| tab);
        }
        for w in HINT_WORDS_W {
            let tag = self.words(ui, ov, w.min(ov.column));
            if let Some(at) = scan(tag.size) {
                ov.put(&painter, &tag, at);
                return None;
            }
        }
        None
    }
}

/// Vero se in `rect` c'è stato un clic che porta alla linguetta `to` (la manina sopra).
fn switched(ui: &Ui, rect: Rect, to: Tab) -> bool {
    ui.interact(
        rect,
        ui.scope_id().with(("figurino-linguetta", to)),
        Sense::click(),
    )
    .on_hover_cursor(CursorIcon::PointingHand)
    .clicked()
}

/// Il raggio del posto preso dal corpo del drone sullo schermo, data la lunghezza del
/// muso: la punta e la sua etichetta restano fuori, il resto del disegno è dentro.
pub(crate) fn body_radius(nose_len: f32) -> f32 {
    (nose_len - MARK_R).max(0.0)
}

/// Quanti punti ha l'ombra tratteggiata.
const GHOST_POINTS: usize = 24;

/// L'anello dell'ombra attorno a `g` sulla terra, chiuso, in punti dello schermo; `None`
/// se un punto non si proietta. Lo disegnano `marks` e lo lascia libero il figurino.
fn ghost_ring(screen: &impl Fn(P3) -> Option<Pos2>, g: P3) -> Option<Vec<Pos2>> {
    (0..=GHOST_POINTS)
        .map(|i| {
            let a = std::f32::consts::TAU * i as f32 / GHOST_POINTS as f32;
            screen(P3::new(
                g.n + DRONE_RADIUS_M * a.cos(),
                g.e + DRONE_RADIUS_M * a.sin(),
                0.0,
            ))
        })
        .collect()
}

/// Le parole di un ambiente nel selettore e nelle sue voci.
pub(crate) fn environment_label(env: Environment) -> String {
    format!("Ambiente: {}", env.title())
}

/// Il nome del modo richiesto: con Loiter decollo e atterraggio si fanno in AltHold
/// (`mode_counts`), quindi si dice «AltHold e Loiter».
fn want_name(mode: u32) -> Option<&'static str> {
    if mode == MODE_LOITER {
        Some("AltHold e Loiter")
    } else {
        copter_mode_name(mode)
    }
}

/// Le parole di un modo nel selettore e nelle sue voci.
fn mode_label(mode: u32) -> String {
    format!("Modo: {}", want_name(mode).unwrap_or(MISSING))
}

/// La punta del muso del drone nel mondo: la punta dell'asse X del figurino (`AXIS_TIPS`)
/// portata dall'assetto, in metri attorno al suo centro.
fn nose_tip(drone: &DronePose) -> P3 {
    let tip = AXIS_TIPS[0][0] * UNIT_M;
    let d = drone.att.apply([tip, 0.0, 0.0]);
    P3::new(drone.pos.n + d[0], drone.pos.e + d[1], drone.pos.d + d[2])
}

/// Icona, tono e parole dello stato della prova.
pub(crate) fn state_of(t: &Tokens, phase: &Phase) -> (Icon, Color32, String) {
    match phase {
        Phase::WaitingMode { .. } => (Icon::Clock, t.tx2, "In attesa del modo richiesto".into()),
        Phase::Running { .. } => (Icon::Flight, t.acc, "Prova in corso".into()),
        Phase::Done(r) if r.complete => (Icon::Check, t.ok, "Prova completa".into()),
        Phase::Done(_) => (Icon::Alert, t.warn, "Prova non completa".into()),
        Phase::Failed(f @ Fail::LinkStale) => (Icon::Alert, t.warn, f.text().into()),
        Phase::Failed(f) => (Icon::Cross, t.bad, f.text().into()),
    }
}

/// La disposizione sopra la scena: il rettangolo, i colori delle etichette, la larghezza
/// della colonna e i posti già presi (le scritte e i comandi), perché i segni non li
/// coprano.
struct Overlay {
    rect: Rect,
    look: TagLook,
    column: f32,
    taken: std::cell::RefCell<Vec<Rect>>,
    /// Il corpo del drone sullo schermo (centro e raggio), quando c'è da evitarlo.
    body: std::cell::Cell<Option<(Pos2, f32)>>,
}

impl Overlay {
    fn new(ui: &Ui, t: &Tokens, rect: Rect) -> Overlay {
        Overlay {
            rect,
            look: TagLook::of(ui, t),
            column: (rect.width() - 2.0 * EDGE).clamp(1.0, COLUMN_MAX),
            taken: std::cell::RefCell::new(Vec::new()),
            body: std::cell::Cell::new(None),
        }
    }

    /// Da coordinate unitarie della scena a punti della pagina.
    fn at(&self, unit: Pos2) -> Pos2 {
        self.rect.min + vec2(unit.x * self.rect.width(), unit.y * self.rect.height())
    }

    fn tag(&self, ui: &Ui, text: &str, icon: Icon, tone: Option<Color32>) -> Tag {
        Tag::new(
            ui,
            text,
            Face::Medium.font(TAG_FONT),
            self.look.ink,
            Some((icon, tone.unwrap_or(self.look.ink))),
            self.column,
        )
    }

    /// Disegna `tag` con l'angolo in `at` e lo segna come preso; dà il suo bordo basso.
    fn put(&self, painter: &Painter, tag: &Tag, at: Pos2) -> f32 {
        let rect = tag.paint(painter, &self.look, at);
        self.taken.borrow_mut().push(rect);
        rect.bottom()
    }

    fn is_free(&self, rect: Rect) -> bool {
        let wide = rect.expand(2.0);
        let off_body = self
            .body
            .get()
            .is_none_or(|(centre, radius)| (rect.clamp(centre) - centre).length() >= radius);
        self.rect.shrink(2.0).contains_rect(rect)
            && off_body
            && !self.taken.borrow().iter().any(|o| o.intersects(wide))
    }

    /// Una scritta senza icona accanto a `at`, nel posto libero più vicino: dalla parte di
    /// `toward` (destra o sinistra), poi dall'altra, poi sopra, poi sotto (centrata, poi con il
    /// bordo sul punto); se nessuno è libero non si scrive (mai sopra un'altra scritta).
    fn beside(&self, ui: &Ui, painter: &Painter, text: &str, at: Pos2, toward: Vec2) {
        let tag = Tag::new(
            ui,
            text,
            Face::Medium.font(TAG_FONT),
            self.look.ink,
            None,
            self.column,
        );
        let (w, h) = (tag.size.x, tag.size.y);
        let gap = MARK_R + 2.0;
        let right = pos2(at.x + gap, at.y - h / 2.0);
        let left = pos2(at.x - gap - w, at.y - h / 2.0);
        let sides = if toward.x >= 0.0 {
            [right, left]
        } else {
            [left, right]
        };
        // In ultimo sopra e sotto con il bordo sulla punta, dalla parte di `toward`: più
        // lontano dal centro, dove il corpo del drone non arriva.
        let flush = if toward.x >= 0.0 { at.x } else { at.x - w };
        for corner in sides.into_iter().chain([
            pos2(at.x - w / 2.0, at.y - gap - h),
            pos2(at.x - w / 2.0, at.y + gap),
            pos2(flush, at.y - gap - h),
            pos2(flush, at.y + gap),
        ]) {
            if self.is_free(Rect::from_min_size(corner, tag.size)) {
                self.put(painter, &tag, corner);
                return;
            }
        }
    }

    /// La freccia verso la meta che non si vede: sul bordo, dalla parte di `dir` (x a
    /// destra, y in basso); se lì c'è una scritta scivola lungo il bordo.
    fn arrow(&self, painter: &Painter, t: &Tokens, dir: Vec2) {
        let inner = self.rect.shrink(MARK_R + 4.0);
        if inner.width() <= 0.0 || inner.height() <= 0.0 {
            return;
        }
        let centre = self.rect.center();
        let steps = [
            0.0_f32, 10.0, -10.0, 20.0, -20.0, 30.0, -30.0, 45.0, -45.0, 60.0, -60.0,
        ];
        let turn = |deg: f32| {
            let (s, c) = deg.to_radians().sin_cos();
            vec2(dir.x * c - dir.y * s, dir.x * s + dir.y * c)
        };
        let spots = steps
            .into_iter()
            .chain((3..=18).flat_map(|k| [10.0 * k as f32, -10.0 * k as f32]));
        for deg in spots {
            let p = edge_point(centre, turn(deg), inner);
            let area = Rect::from_center_size(p, Vec2::splat(2.0 * MARK_R));
            if !self.is_free(area) {
                continue;
            }
            painter.circle_filled(p, MARK_R, self.look.fill);
            let tip = p + dir * (MARK_R - 3.0);
            let back = p - dir * (MARK_R - 5.0);
            let side = vec2(-dir.y, dir.x) * (MARK_R - 5.0);
            painter.add(Shape::convex_polygon(
                vec![tip, back + side, back - side],
                t.train_next,
                Stroke::NONE,
            ));
            self.taken.borrow_mut().push(area);
            return;
        }
    }

    /// La larghezza di un pulsante con `label`.
    fn button_width(&self, ui: &Ui, label: &str) -> f32 {
        let galley = ui.painter().layout_no_wrap(
            label.to_owned(),
            Face::Semibold.font(TAG_FONT),
            Color32::PLACEHOLDER,
        );
        galley.size().x + 2.0 * ui.spacing().button_padding.x + 2.0
    }

    /// Un pulsante nel posto `rect`, spento se `enabled` è falso; dice se è stato premuto.
    fn button(&self, ui: &mut Ui, rect: Rect, label: &str, enabled: bool) -> bool {
        self.taken.borrow_mut().push(rect);
        let text = RichText::new(label).font(Face::Semibold.font(TAG_FONT));
        ui.scope_builder(UiBuilder::new().max_rect(rect), |ui| {
            ui.add_enabled(enabled, Button::new(text).min_size(rect.size()))
                .clicked()
        })
        .inner
    }

    /// La larghezza dei selettori: la più larga delle scelte con lo spazio della
    /// freccia; `None` se non ci sta nella colonna (la mappa è molto stretta).
    fn combo_width(&self, ui: &Ui) -> Option<f32> {
        let longest = syllabus()
            .iter()
            .map(|id| id.title().to_owned())
            .chain(View::ALL.map(|v| v.name().to_owned()))
            .chain(MODES.map(mode_label))
            .chain(Environment::ALL.map(environment_label))
            .map(|name| {
                ui.painter()
                    .layout_no_wrap(name, Face::Medium.font(TAG_FONT), Color32::PLACEHOLDER)
                    .size()
                    .x
            })
            .fold(0.0, f32::max);
        let s = ui.spacing();
        let w = longest + 2.0 * s.button_padding.x + s.icon_width + s.item_spacing.x + 6.0;
        (w <= self.column).then_some(w)
    }

    /// Un selettore a tendina nel posto `rect`, con il fondo delle etichette.
    fn combo(
        &self,
        ui: &mut Ui,
        rect: Rect,
        salt: &str,
        current: &str,
        enabled: bool,
        options: impl FnOnce(&mut Ui),
    ) {
        self.taken.borrow_mut().push(rect);
        ui.painter_at(self.rect).rect(
            rect,
            CornerRadius::same(6),
            self.look.fill,
            self.look.stroke,
            StrokeKind::Inside,
        );
        ui.scope_builder(UiBuilder::new().max_rect(rect), |ui| {
            ui.spacing_mut().interact_size.y = CONTROL_H;
            ui.add_enabled_ui(enabled, |ui| {
                ComboBox::from_id_salt(salt)
                    .selected_text(RichText::new(current).font(Face::Medium.font(TAG_FONT)))
                    .width(rect.width())
                    .show_ui(ui, options);
            });
        });
    }
}

/// Il punto dove il raggio da `centre` verso `dir` esce dal rettangolo `inner`.
fn edge_point(centre: Pos2, dir: Vec2, inner: Rect) -> Pos2 {
    let reach = |d: f32, c: f32, lo: f32, hi: f32| {
        if d > 1e-6 {
            (hi - c) / d
        } else if d < -1e-6 {
            (lo - c) / d
        } else {
            f32::INFINITY
        }
    };
    let t = reach(dir.x, centre.x, inner.left(), inner.right()).min(reach(
        dir.y,
        centre.y,
        inner.top(),
        inner.bottom(),
    ));
    if t.is_finite() {
        centre + dir * t
    } else {
        centre
    }
}

/// Il riquadro dei punteggi: il giudizio che si forma o il risultato, a capo fra le
/// parole, scorrevole se non ci sta.
struct Panel {
    rows: Vec<std::sync::Arc<egui::Galley>>,
    width: f32,
}

impl Panel {
    fn new(ui: &Ui, ov: &Overlay, memory: &Memory) -> Panel {
        let phase = memory.exercise.phase();
        // I punteggi così come li dà il giudizio, una riga ciascuno.
        let scored = |pairs: &[(String, String)]| {
            pairs
                .iter()
                .map(|(n, v)| (Face::Body, format!("{n}: {v}")))
                .collect::<Vec<_>>()
        };
        let title = || {
            (
                Face::Semibold,
                format!(
                    "{RESULT} (prova {} in questa sessione)",
                    memory.attempts().max(1)
                ),
            )
        };
        let mut lines: Vec<(Face, String)> = Vec::new();
        match phase {
            Phase::WaitingMode { .. } => {}
            Phase::Done(r) => {
                lines.push(title());
                if let (true, Some(secs)) = (r.complete, r.elapsed_s) {
                    lines.push((
                        Face::Medium,
                        format!("Tempo della prova: {} s", num(Some(f64::from(secs)), 1)),
                    ));
                }
                lines.extend(scored(&r.scores));
                if let Some(note) = r.note {
                    lines.push((Face::Medium, note.to_string()));
                }
            }
            closed if closed.is_closed() => {
                lines.push(title());
                lines.extend(scored(&memory.exercise.scores()));
            }
            _ => {
                lines.push((Face::Semibold, "Giudizio in corso".to_string()));
                lines.extend(scored(&memory.exercise.scores()));
            }
        }
        let wrap = (ov.column - 2.0 * PAD_X).max(1.0);
        let rows = lines
            .into_iter()
            .map(|(face, text)| {
                ui.painter()
                    .layout(text, face.font(TAG_FONT), ov.look.ink, wrap)
            })
            .collect();
        Panel {
            rows,
            width: ov.column,
        }
    }

    /// L'altezza intera del riquadro (0 se non c'è niente da scrivere).
    fn height(&self) -> f32 {
        if self.rows.is_empty() {
            return 0.0;
        }
        let text: f32 = self.rows.iter().map(|g| g.size().y).sum();
        text + ROW_GAP * (self.rows.len() - 1) as f32 + 2.0 * PAD_Y
    }

    /// L'altezza del riquadro in `room` punti: intera se ci sta; altrimenti la più alta che
    /// mostra righe intere (almeno il titolo), perché nessuna riga sia tagliata a metà, e le
    /// altre scorrono. `None` se nemmeno il titolo ci sta.
    fn height_within(&self, room: f32) -> Option<f32> {
        let natural = self.height();
        if natural <= room {
            return Some(natural);
        }
        let mut h = 2.0 * PAD_Y;
        let mut best = None;
        for (i, g) in self.rows.iter().enumerate() {
            h += g.size().y + if i > 0 { ROW_GAP } else { 0.0 };
            if h > room {
                break;
            }
            best = Some(h);
        }
        best
    }

    /// Disegna il riquadro con l'angolo in `at`, alto `height`: se è più basso del
    /// naturale le righe scorrono.
    fn paint(&self, ui: &mut Ui, painter: &Painter, ov: &Overlay, at: Pos2, height: f32) {
        let rect = Rect::from_min_size(at, vec2(self.width, height));
        painter.rect(
            rect,
            CornerRadius::same(6),
            ov.look.fill,
            ov.look.stroke,
            StrokeKind::Inside,
        );
        ov.taken.borrow_mut().push(rect);
        let inner = rect.shrink2(vec2(PAD_X, PAD_Y));
        let ink = ov.look.ink;
        if height + 0.5 >= self.height() {
            let mut y = inner.top();
            for g in &self.rows {
                painter.galley(pos2(inner.left(), y), g.clone(), ink);
                y += g.size().y + ROW_GAP;
            }
            return;
        }
        ui.scope_builder(UiBuilder::new().max_rect(inner), |ui| {
            egui::ScrollArea::vertical()
                .auto_shrink([false, false])
                .max_width(inner.width())
                .max_height(inner.height())
                .min_scrolled_width(inner.width())
                .min_scrolled_height(inner.height())
                .content_margin(egui::Margin::ZERO)
                .show_settled(ui, |ui| {
                    // Il contenuto intero in un colpo solo e le righe messe a mano: i
                    // posti sono quelli del conto di `height_within`, senza arrotondamenti.
                    let content = self.height() - 2.0 * PAD_Y;
                    let (all, _) =
                        ui.allocate_exact_size(vec2(inner.width(), content), Sense::hover());
                    let mut y = all.top();
                    for g in &self.rows {
                        let row = Rect::from_min_size(pos2(all.left(), y), g.size());
                        if ui.is_rect_visible(row) {
                            ui.painter().galley(row.min, g.clone(), ink);
                        }
                        y += g.size().y + ROW_GAP;
                    }
                });
        });
    }
}
