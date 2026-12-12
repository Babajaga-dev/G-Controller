//! Le azioni di volo della schermata (piano del volo, task 32): «Arma», «Disarma»,
//! «Decolla» con la quota e «Atterra», nel riquadro fisso sotto gli strumenti. Qui le
//! parti pure: i limiti della quota del decollo, il «a terra» detto dall'HEARTBEAT, i
//! motivi dei pulsanti che non passano dal pilota (`disarm_offer`, `land_offer`) e la
//! pressione tenuta (`Hold`). Niente disegno e niente invii: «Arma» e «Decolla» sono
//! intenti al supervisore del pilota (`pilot::Intent::Arm`, `pilot::Intent::GuidedTakeoff`),
//! che li fa passare dallo stesso cancello del joypad; «Disarma» e «Atterra» partono dalla
//! maniglia del pilota come «Spegni i motori» e i modi della fascia.
//!
//! Fatti del firmware, letti su ArduPilot master (ArduCopter, la scheda ha V4.8.0-dev) il
//! 04/12/2026 (commit e87d40e):
//! - `GCS_MAVLINK_Copter::vehicle_system_status` (`ArduCopter/GCS_Mavlink.cpp`): il
//!   `system_status` dell'HEARTBEAT è CRITICAL con un failsafe qualunque
//!   (`Copter::any_failsafe_triggered`), STANDBY con `ap.land_complete`, BOOT prima
//!   dell'inizializzazione, ACTIVE altrimenti. Quindi STANDBY vuol dire a terra e ACTIVE
//!   in volo; con CRITICAL (o BOOT) l'HEARTBEAT non dice se è a terra, ma dice perché
//!   (`ground_unknown_words`);
//! - `GCS_MAVLINK_Copter::handle_MAV_CMD_NAV_TAKEOFF`: la quota è `param7` in metri sopra
//!   casa (da COMMAND_LONG il frame è `MAV_FRAME_GLOBAL_RELATIVE_ALT`,
//!   `GCS_MAVLINK::try_command_long_as_command_int`, `GCS_Common.cpp`: NAV_TAKEOFF non è
//!   fra i comandi con una posizione, `command_long_stores_location`); risponde FAILED
//!   quando `Mode::do_user_takeoff_U_m` (`ArduCopter/takeoff.cpp`) rifiuta: motori non
//!   armati, `land_complete` falso, modo senza decollo dell'utente (`has_user_takeoff`),
//!   quota non sopra la quota attuale sopra casa («can't takeoff downwards»);
//! - in Guided `ModeGuided::has_user_takeoff` è sempre vero (`ArduCopter/mode.h`), e
//!   `ModeGuided::do_user_takeoff_start_m` (`ArduCopter/mode_guided.cpp`) prende la quota
//!   sopra casa (sopra il terreno solo con un telemetro sano, che la scheda non ha) e sale
//!   con le velocità di `wp_nav` (`wp_and_spline_init_m`, `WP_SPD_UP`); il firmware non
//!   mette un tetto alla quota da COMMAND_LONG oltre a quello della posizione intera
//!   (`LOCATION_ALT_MAX_M`, solo per i comandi con una posizione).
//!
//! I limiti della quota (`TAKEOFF_ALT_MIN_M`, `TAKEOFF_ALT_MAX_M`) e la tenuta
//! (`HOLD_FOR`) sono **scelte del programma**, dette tali a schermo e in `DESIGN.md`.

use std::time::Duration;

/// La quota del decollo di fabbrica, in metri sopra casa (richiesta del proprietario).
pub const TAKEOFF_ALT_DEFAULT_M: f32 = 2.0;
/// La quota del decollo più bassa che il campo accetta, in metri sopra casa. Scelta del
/// programma: il firmware vuole solo una quota sopra quella attuale; sotto 1 m il drone
/// resterebbe nell'effetto suolo.
pub const TAKEOFF_ALT_MIN_M: f32 = 1.0;
/// La quota del decollo più alta che il campo accetta, in metri sopra casa. Scelta del
/// programma, prudente: il firmware non ha un tetto, ma il collegamento è un Wi-Fi di
/// portata limitata e i primi voli si fanno bassi.
pub const TAKEOFF_ALT_MAX_M: f32 = 20.0;
/// Quanto tenere premuto «Arma» e «Decolla» (scelta del programma: come la tenuta di
/// LB + RB del joypad, `Joypad_Sicurezza.md`, «Pulsanti predefiniti»).
pub const HOLD_FOR: Duration = Duration::from_millis(1500);

/// `MAV_STATE_BOOT`, `MAV_STATE_STANDBY`, `MAV_STATE_ACTIVE` e `MAV_STATE_CRITICAL`.
const BOOT: u8 = 1;
const STANDBY: u8 = 3;
const ACTIVE: u8 = 4;
const CRITICAL: u8 = 5;
/// Il numero del modo Land in ArduCopter (`Mode::Number::LAND`, `ArduCopter/mode.h`).
const LAND: u32 = 9;

/// La quota del decollo `alt_m` dentro i limiti del campo, `None` fuori (o non finita).
pub fn takeoff_alt(alt_m: f32) -> Option<f32> {
    (alt_m.is_finite() && (TAKEOFF_ALT_MIN_M..=TAKEOFF_ALT_MAX_M).contains(&alt_m)).then_some(alt_m)
}

/// A terra secondo il `system_status` dell'HEARTBEAT (`vehicle_system_status`): STANDBY
/// a terra, ACTIVE in volo, ogni altro valore (CRITICAL con un failsafe, BOOT) e nessun
/// HEARTBEAT fresco non lo dicono.
pub fn on_ground(system_status: Option<u8>) -> Option<bool> {
    match system_status {
        Some(STANDBY) => Some(true),
        Some(ACTIVE) => Some(false),
        _ => None,
    }
}

/// Perché il suolo non è noto, dal `system_status` dell'HEARTBEAT fresco: un failsafe
/// (CRITICAL), l'avvio della scheda (BOOT), o nessun fatto.
pub fn ground_unknown_words(system_status: Option<u8>) -> &'static str {
    match system_status {
        Some(CRITICAL) => GROUND_FAILSAFE,
        Some(BOOT) => GROUND_BOOTING,
        _ => GROUND_UNKNOWN,
    }
}

/// Le parole di `ground_unknown_words`.
pub const GROUND_FAILSAFE: &str = "failsafe attivo (CRITICAL), motivo nei messaggi";
pub const GROUND_BOOTING: &str = "la scheda si sta avviando (BOOT)";
pub const GROUND_UNKNOWN: &str = "non si sa se è a terra";

/// Perché un pulsante è spento: le parole accanto a lui.
pub const LINK_NOT_ALIVE: &str = "collegamento non vivo";
pub const ALREADY_DISARMED: &str = "già disarmato";
pub const NOTHING_TO_LAND: &str = "disarmato, niente da far atterrare";
pub const ALREADY_LANDING: &str = "già in Land";
/// La parola di «Disarma» e «Atterra» accesi con l'armamento non noto: vale come armato,
/// il lato sicuro (un Land a scheda disarmata non fa niente, il disarmo normale in volo lo
/// rifiuta la scheda).
pub const ARMED_UNKNOWN_AS_ARMED: &str = "armamento non noto, vale come armato";

/// I fatti per «Disarma» e «Atterra»: il collegamento vivo (`Connected`), l'armamento e il
/// modo dell'HEARTBEAT, e il suo `system_status`, presente solo con l'HEARTBEAT fresco.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardFacts {
    pub link_up: bool,
    pub armed: Option<bool>,
    pub mode: Option<u32>,
    pub system_status: Option<u8>,
}

impl BoardFacts {
    /// L'armamento, solo con l'HEARTBEAT fresco.
    fn armed(&self) -> Option<bool> {
        self.armed.filter(|_| self.system_status.is_some())
    }

    /// Il modo, solo con l'HEARTBEAT fresco.
    pub fn mode(&self) -> Option<u32> {
        self.mode.filter(|_| self.system_status.is_some())
    }

    /// A terra secondo l'HEARTBEAT fresco (`on_ground`).
    pub fn on_ground(&self) -> Option<bool> {
        on_ground(self.system_status)
    }
}

/// Un pulsante acceso, con la parola da dire accanto (`Some`) o senza.
pub type Offer = Result<Option<&'static str>, &'static str>;

/// «Disarma»: acceso con il collegamento vivo e la scheda armata o d'armamento non noto
/// (ignoto vale armato, `ARMED_UNKNOWN_AS_ARMED`); `Err` con il motivo, altrimenti.
pub fn disarm_offer(f: &BoardFacts) -> Offer {
    if !f.link_up {
        return Err(LINK_NOT_ALIVE);
    }
    match f.armed() {
        Some(true) => Ok(None),
        Some(false) => Err(ALREADY_DISARMED),
        None => Ok(Some(ARMED_UNKNOWN_AS_ARMED)),
    }
}

/// «Atterra»: acceso con il collegamento vivo e la scheda armata e non già in Land, o
/// d'armamento non noto (ignoto vale armato: ripetere Land non fa danni); `Err` con il
/// motivo, altrimenti.
pub fn land_offer(f: &BoardFacts) -> Offer {
    if !f.link_up {
        return Err(LINK_NOT_ALIVE);
    }
    match f.armed() {
        None => Ok(Some(ARMED_UNKNOWN_AS_ARMED)),
        Some(false) => Err(NOTHING_TO_LAND),
        Some(true) if f.mode() == Some(LAND) => Err(ALREADY_LANDING),
        Some(true) => Ok(None),
    }
}

/// Come va una pressione tenuta in questo giro.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HoldStep {
    /// Nessuna pressione che conta (anche una pressione da rilasciare).
    Idle,
    /// Tenuto: la parte di `HOLD_FOR` già passata, da 0 a 1.
    Progress(f32),
    /// Tenuto per tutto `HOLD_FOR`: l'azione parte, una volta sola.
    Fire,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum HoldState {
    #[default]
    Idle,
    Holding(Duration),
    /// Partita o rifiutata: niente finché non si rilascia.
    Spent,
}

/// La pressione tenuta di un pulsante: vale solo se cominciata sul pulsante acceso
/// (`began`, il giro della pressione, con la guardia del clic già passata), dura finché
/// il pulsante resta premuto e acceso, e parte una volta sola dopo `HOLD_FOR`. Una
/// pressione cominciata altrove, o su un pulsante spento, non diventa mai una tenuta, nemmeno
/// se il pulsante si accende mentre è giù; rilasciata prima, non parte niente.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Hold {
    state: HoldState,
}

impl Hold {
    /// Il giro di adesso, all'ora `now` (il tempo dei giri dell'interfaccia, monotono):
    /// `pressed` il pulsante è premuto, `enabled` è acceso, `began` la pressione è
    /// cominciata in questo giro su di lui (valida per la guardia).
    pub fn step(&mut self, now: Duration, pressed: bool, enabled: bool, began: bool) -> HoldStep {
        if !pressed {
            self.state = HoldState::Idle;
            return HoldStep::Idle;
        }
        match self.state {
            HoldState::Idle if began && enabled => {
                self.state = HoldState::Holding(now);
                HoldStep::Progress(0.0)
            }
            HoldState::Idle | HoldState::Spent => {
                self.state = HoldState::Spent;
                HoldStep::Idle
            }
            HoldState::Holding(_) if !enabled => {
                self.state = HoldState::Spent;
                HoldStep::Idle
            }
            HoldState::Holding(since) => {
                let held = now.saturating_sub(since);
                if held >= HOLD_FOR {
                    self.state = HoldState::Spent;
                    HoldStep::Fire
                } else {
                    HoldStep::Progress(held.as_secs_f32() / HOLD_FOR.as_secs_f32())
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    #[test]
    fn the_takeoff_altitude_stays_within_the_program_limits() {
        assert_eq!(takeoff_alt(TAKEOFF_ALT_DEFAULT_M), Some(2.0));
        assert_eq!(takeoff_alt(1.0), Some(1.0));
        assert_eq!(takeoff_alt(20.0), Some(20.0));
        for bad in [0.0, 0.99, 20.01, -2.0, f32::NAN, f32::INFINITY] {
            assert_eq!(takeoff_alt(bad), None, "{bad}");
        }
    }

    /// STANDBY è `land_complete`, ACTIVE è in volo; CRITICAL (un failsafe) e BOOT non
    /// dicono niente del suolo, come nessun HEARTBEAT fresco.
    #[test]
    fn only_standby_and_active_say_where_the_drone_is() {
        assert_eq!(on_ground(Some(3)), Some(true));
        assert_eq!(on_ground(Some(4)), Some(false));
        for other in [Some(0), Some(1), Some(2), Some(5), Some(6), Some(7), None] {
            assert_eq!(on_ground(other), None, "{other:?}");
        }
    }

    /// Senza HEARTBEAT fresco il suolo non è noto, con il perché: un failsafe o l'avvio.
    #[test]
    fn the_unknown_ground_says_why() {
        assert_eq!(ground_unknown_words(Some(5)), GROUND_FAILSAFE);
        assert_eq!(ground_unknown_words(Some(1)), GROUND_BOOTING);
        for other in [None, Some(0), Some(2), Some(6)] {
            assert_eq!(ground_unknown_words(other), GROUND_UNKNOWN, "{other:?}");
        }
    }

    #[test]
    fn disarm_and_land_follow_the_heartbeat_with_their_reasons() {
        let f = |fresh: bool, armed, mode| BoardFacts {
            link_up: true,
            armed,
            mode,
            system_status: fresh.then_some(4),
        };
        assert_eq!(disarm_offer(&f(true, Some(true), Some(5))), Ok(None));
        assert_eq!(land_offer(&f(true, Some(true), Some(5))), Ok(None));
        assert_eq!(land_offer(&f(true, Some(true), None)), Ok(None));
        assert_eq!(
            disarm_offer(&f(true, Some(false), Some(5))),
            Err(ALREADY_DISARMED)
        );
        assert_eq!(
            land_offer(&f(true, Some(false), Some(5))),
            Err(NOTHING_TO_LAND)
        );
        assert_eq!(
            land_offer(&f(true, Some(true), Some(9))),
            Err(ALREADY_LANDING)
        );
        // Ignoto (o un HEARTBEAT scaduto, anche con il modo vecchio in Land) vale armato:
        // acceso, con la parola (revisione del task 32, I3).
        for facts in [
            f(false, Some(true), Some(5)),
            f(true, None, Some(5)),
            f(false, Some(false), Some(9)),
        ] {
            assert_eq!(disarm_offer(&facts), Ok(Some(ARMED_UNKNOWN_AS_ARMED)));
            assert_eq!(land_offer(&facts), Ok(Some(ARMED_UNKNOWN_AS_ARMED)));
        }
        // Senza il collegamento vivo spenti, con quel motivo.
        let down = BoardFacts {
            link_up: false,
            ..f(false, None, None)
        };
        assert_eq!(disarm_offer(&down), Err(LINK_NOT_ALIVE));
        assert_eq!(land_offer(&down), Err(LINK_NOT_ALIVE));
    }

    #[test]
    fn a_hold_fires_once_after_the_whole_time() {
        let t0 = Duration::ZERO;
        let mut h = Hold::default();
        assert_eq!(h.step(t0, true, true, true), HoldStep::Progress(0.0));
        assert_eq!(
            h.step(t0 + ms(750), true, true, false),
            HoldStep::Progress(0.5)
        );
        let HoldStep::Progress(p) = h.step(t0 + ms(1499), true, true, false) else {
            panic!("ancora in corso a 1,499 s");
        };
        assert!((p - 1499.0 / 1500.0).abs() < 1e-4, "{p}");
        assert_eq!(h.step(t0 + ms(1500), true, true, false), HoldStep::Fire);
        // Tenuto ancora: niente di più, fino al rilascio.
        assert_eq!(h.step(t0 + ms(4000), true, true, false), HoldStep::Idle);
        assert_eq!(h.step(t0 + ms(4100), false, true, false), HoldStep::Idle);
        assert_eq!(
            h.step(t0 + ms(4200), true, true, true),
            HoldStep::Progress(0.0)
        );
    }

    #[test]
    fn a_hold_released_early_or_on_a_button_that_goes_off_does_nothing() {
        let t0 = Duration::ZERO;
        let mut h = Hold::default();
        h.step(t0, true, true, true);
        assert_eq!(h.step(t0 + ms(1000), false, true, false), HoldStep::Idle);
        assert_eq!(
            h.step(t0 + ms(2000), true, true, false),
            HoldStep::Idle,
            "non ricomincia"
        );
        h.step(t0 + ms(2100), false, true, false);
        h.step(t0 + ms(3000), true, true, true);
        // Il pulsante si spegne a metà: la tenuta finisce e non riprende.
        assert_eq!(h.step(t0 + ms(3500), true, false, false), HoldStep::Idle);
        assert_eq!(h.step(t0 + ms(5000), true, true, false), HoldStep::Idle);
    }

    /// Una pressione cominciata su un pulsante spento, o non in questo giro, non diventa
    /// una tenuta quando il pulsante si accende.
    #[test]
    fn a_press_that_did_not_begin_on_the_lit_button_never_holds() {
        let t0 = Duration::ZERO;
        let mut h = Hold::default();
        assert_eq!(h.step(t0, true, false, true), HoldStep::Idle);
        for n in 1..40 {
            assert_eq!(h.step(t0 + ms(100 * n), true, true, false), HoldStep::Idle);
        }
        let mut late = Hold::default();
        assert_eq!(late.step(t0, true, true, false), HoldStep::Idle);
        assert_eq!(late.step(t0 + ms(2000), true, true, false), HoldStep::Idle);
    }
}
