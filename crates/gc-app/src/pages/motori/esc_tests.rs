//! Le prove della calibrazione degli ESC (scheda «Calibrazione ESC»): i passi
//! dalla vista del worker e dalle conferme dell'operatore, la discesa a tempo, il
//! registro, i pulsanti solo al loro momento e solo con il clic voluto, le
//! frasi dopo ogni arresto. La disposizione di ogni stato la prova la spazzata
//! della pagina (`esc_cases` sta in `cases`).

use std::path::PathBuf;

use gc_core::calc::motors::EscRecord;
use gc_core::calib::esc_register;
use gc_core::calib::motors::MotorCal;
use gc_core::checks::EscRegisterFact;
use gc_core::link::Command;

use super::super::esc::{
    board_of, esc_step, save, session_board, start_spread_text, today, EscStep, EscStop, EscStore,
    NoBoard, Saved, BATTERY, BOARD_AT_START_UNKNOWN, BOARD_CHANGED, BOARD_NO_UID,
    BOARD_UNCONFIRMED, CALIBRATE_ANYWAY, CALIBRATION_OK, CLOSED, CONNECT_NOW, DESCENT_AFTER,
    LEFT_POWERED, LEFT_UNPOWERED, NEW_CALIBRATION, NOT_CALIBRATED, NOT_FRESH, NOT_NEEDED,
    NOT_READ_HOW, PROTECT, REDO, RUN_SMOOTHLY, SIM_NOT_SAVED, SIM_REGISTER, START_MAX, TOO_EARLY,
};
use super::super::safety::live;
use super::super::{TABS, TABS_LOCKED};
use super::*;

/// Le conferme dei passi 1-3 date: il passo è quello delle uscite al massimo.
fn confirmed() -> EscLocal {
    EscLocal {
        need_ok: true,
        nobody_near: true,
        props: true,
        esc_off: true,
        protocol_ok: true,
        ..EscLocal::default()
    }
}

/// Una sessione degli ESC che la pagina segue (la sua `started_at`).
fn in_session(local: EscLocal) -> EscLocal {
    EscLocal {
        session: Some(wall()),
        esc_session: true,
        ..local
    }
}

/// La scheda del banco con la fase `phase` della calibrazione e le uscite
/// date; la conferma «ESC spenti» consumata dall'avvio.
fn esc_running(phase: MotorPhase, high: &[(u8, u16)]) -> MotorSnapshot {
    let mut s = running(phase, high);
    s.esc.unpowered = false;
    s
}

fn esc_case(name: &str, snap: MotorSnapshot, esc: EscLocal) -> Case {
    Case {
        tab: Tab::Esc,
        esc,
        ..case(name, snap)
    }
}

/// Tutte e quattro le uscite al massimo.
const ALL_MAX: [(u8, u16); 4] = [(1, 2000), (2, 2000), (3, 2000), (4, 2000)];

/// La scheda delle prove nel registro, e un'altra.
const BOARD: &str = "00000000000000AB";
const OTHER_BOARD: &str = "00000000000000CD";

/// I parametri del banco che una calibrazione registra.
fn esc_params() -> HashMap<String, f32> {
    [
        ("MOT_PWM_TYPE", 2.0),
        ("RC_SPEED", 1600.0),
        ("MOT_PWM_MIN", 1000.0),
        ("MOT_PWM_MAX", 2000.0),
    ]
    .into_iter()
    .map(|(n, v)| (n.to_string(), v))
    .collect()
}

/// Ogni stato della calibrazione degli ESC: ogni passo, ogni esito, ogni
/// arresto prima della discesa, e il caso peggiore.
pub(super) fn esc_cases() -> Vec<Case> {
    let mut all = vec![
        esc_case("ESC: serve?", ready(), EscLocal::default()),
        esc_case("ESC: non collegata", offline(), EscLocal::default()),
    ];
    let need = |name: &str, need: NeedView, last: Option<&str>| {
        let mut s = ready();
        s.esc.need = need;
        s.esc.last_date = last.map(str::to_string);
        esc_case(name, s, EscLocal::default())
    };
    all.push(need(
        "ESC: non serve",
        NeedView::UpToDate,
        Some("2026-12-01"),
    ));
    all.push(need(
        "ESC: parametri cambiati",
        NeedView::Changed(vec![
            "MOT_PWM_TYPE da 0 a 2".to_string(),
            "RC_SPEED da 490 a 1600".to_string(),
            "MOT_PWM_MIN da 1100 a 1000".to_string(),
            "MOT_PWM_MAX da 1900 a 2000".to_string(),
        ]),
        Some("2026-11-18"),
    ));
    all.push(need(
        "ESC: parametri non letti",
        NeedView::Unread(
            "Parametri degli ESC non letti: MOT_PWM_TYPE, RC_SPEED, MOT_PWM_MIN, MOT_PWM_MAX"
                .to_string(),
        ),
        Some("2026-12-01"),
    ));
    // Il caso peggiore: tutti e tre i casi insieme, con la frase più lunga.
    all.push(need(
        "ESC: parametri in dubbio",
        NeedView::Unread(
            "Parametri degli ESC non letti: MOT_PWM_TYPE; Scrittura in corso: RC_SPEED (aspetta la risposta della scheda); Valori incerti sulla scheda: MOT_PWM_MIN, MOT_PWM_MAX (rileggi i parametri)"
                .to_string(),
        ),
        Some("2026-12-01"),
    ));
    all.push(need(
        "ESC: registro rifiutato",
        NeedView::Refused(
            "il registro non è valido: expected value at line 1 column 1 in \
             C:\\Users\\operatore\\AppData\\Roaming\\G-Controller\\calibrazioni\\esc.json"
                .to_string(),
        ),
        None,
    ));
    for (name, why) in [
        ("ESC: scheda non confermata", BOARD_UNCONFIRMED),
        ("ESC: scheda senza UID", BOARD_NO_UID),
        ("ESC: simulatore, registro", SIM_REGISTER),
    ] {
        all.push(need(name, NeedView::NotRead(why), None));
    }
    let mut unsafe_board = ready();
    unsafe_board.esc.unpowered = false;
    unsafe_board.board.props_removed = false;
    all.push(esc_case(
        "ESC: sicurezza",
        unsafe_board,
        EscLocal {
            need_ok: true,
            ..EscLocal::default()
        },
    ));
    let mut wrong = ready();
    wrong.esc.pwm_type = Some(0.0);
    wrong.esc.rc_speed = Some(490.0);
    all.push(esc_case(
        "ESC: protocollo sbagliato",
        wrong,
        EscLocal {
            protocol_ok: false,
            ..confirmed()
        },
    ));
    all.push(esc_case("ESC: pronta", ready(), confirmed()));
    let mut safe_disarm = ready();
    safe_disarm.esc.safe_disarm = Some(1.0);
    all.push(esc_case("ESC: MOT_SAFE_DISARM 1", safe_disarm, confirmed()));
    all.push(esc_case(
        "ESC: salita, C comandata",
        esc_running(
            MotorPhase::EscMax {
                letter: Letter::C,
                at_max: false,
            },
            &[(1, 2000), (4, 2000)],
        ),
        in_session(confirmed()),
    ));
    let mut at_max = esc_running(
        MotorPhase::EscMax {
            letter: Letter::D,
            at_max: true,
        },
        &ALL_MAX,
    );
    at_max.view.esc_max_since = Some(ago(3400));
    all.push(esc_case(
        "ESC: al massimo",
        at_max.clone(),
        in_session(confirmed()),
    ));
    all.push(esc_case(
        "ESC: batteria collegata",
        at_max.clone(),
        in_session(EscLocal {
            powered_at: Some(ago(1000)),
            ..confirmed()
        }),
    ));
    let mut stale = at_max.clone();
    stale.servo = Some((outputs(&ALL_MAX), ago(1500)));
    all.push(esc_case(
        "ESC: al massimo, uscite vecchie",
        stale,
        in_session(confirmed()),
    ));
    let descending = EscLocal {
        descent: true,
        ..confirmed()
    };
    all.push(esc_case(
        "ESC: discesa",
        esc_running(MotorPhase::EscMin, &ALL_MAX),
        in_session(descending.clone()),
    ));
    let at_min = || {
        let mut s = esc_running(MotorPhase::Stopped(StopReason::EscAtMin), &[]);
        s.board.armed = Some(false);
        s.view.armed_by_test = false;
        s.view.disarmed_after_stop = true;
        s
    };
    // «Calibrazione ok?»: senza risposta, «Sì» o «No».
    let answered = |ok: Option<bool>| {
        in_session(EscLocal {
            calibration_ok: ok,
            ..descending.clone()
        })
    };
    all.push(esc_case(
        "ESC: al minimo, la domanda",
        at_min(),
        answered(None),
    ));
    all.push(esc_case(
        "ESC: al minimo, non ok",
        at_min(),
        answered(Some(false)),
    ));
    // Dopo la discesa il worker ha chiuso la sessione (un cambio o un riavvio
    // della scheda): a riposo, senza sessione.
    let mut closed = at_min();
    closed.view.phase = MotorPhase::Idle;
    closed.view.started_at = None;
    all.push(esc_case("ESC: chiusa dalla scheda", closed, answered(None)));
    all.push(esc_case(
        "ESC: registrata",
        at_min(),
        in_session(EscLocal {
            saved: Some(Saved::Date("2026-12-03".to_string())),
            ..answered(Some(true))
        }),
    ));
    all.push(esc_case(
        "ESC: non registrata",
        at_min(),
        in_session(EscLocal {
            saved: Some(Saved::Failed(format!(
                "il file non si legge o non si scrive: {} (Accesso negato. (os error 5))",
                long_path().display()
            ))),
            ..answered(Some(true))
        }),
    ));
    all.push(esc_case(
        "ESC: simulatore",
        at_min(),
        in_session(EscLocal {
            saved: Some(Saved::Simulator),
            ..answered(Some(true))
        }),
    ));
    let mut not_seen = at_min();
    not_seen.view.phase = MotorPhase::Stopped(StopReason::EscMinNotSeen);
    all.push(esc_case("ESC: minimo non visto", not_seen, answered(None)));
    let verify = EscLocal {
        outcome_done: true,
        ..answered(Some(true))
    };
    let mut ramp = esc_running(
        MotorPhase::Ramp {
            letter: Letter::B,
            pwm: 1080,
        },
        &[(4, 1080)],
    );
    ramp.view.start_pwm = [Some(1104), None, None, None];
    all.push(esc_case(
        "ESC: verifica, rampa B",
        ramp,
        in_session(verify.clone()),
    ));
    let mut read = at_min();
    read.view.phase = MotorPhase::Stopped(StopReason::StartPwmRead {
        letter: Letter::D,
        pwm: 1137,
    });
    read.view.start_pwm = [Some(1104), Some(1112), Some(1096), Some(1137)];
    all.push(esc_case(
        "ESC: verifica, risposta No",
        read.clone(),
        in_session(EscLocal {
            regular: Some(false),
            ..verify.clone()
        }),
    ));
    let mut similar = read;
    similar.view.start_pwm = [Some(1104), Some(1112), Some(1096), Some(1110)];
    all.push(esc_case(
        "ESC: verifica, partenze simili",
        similar,
        in_session(verify.clone()),
    ));
    let protect = EscLocal {
        verified: true,
        ..verify
    };
    all.push(esc_case(
        "ESC: protezione",
        at_min(),
        in_session(protect.clone()),
    ));
    let mut done = at_min();
    done.esc.esc_calibration = Some(9.0);
    all.push(esc_case("ESC: protetta", done, in_session(protect)));
    for r in reasons() {
        for max_reached in [false, true] {
            let mut s = stopped(r);
            s.esc.unpowered = false;
            all.push(esc_case(
                &format!("ESC fermata ({max_reached}): {r:?}"),
                s,
                in_session(EscLocal {
                    esc_off: false,
                    stop: Some(EscStop {
                        reason: r,
                        max_reached,
                        remaining: Some(9.0),
                    }),
                    ..confirmed()
                }),
            ));
        }
    }
    all.push(worst_case());
    all
}

/// Un percorso lungo, per i testi più lunghi.
fn long_path() -> PathBuf {
    PathBuf::from(
        "C:\\Users\\operatore-con-un-nome-lungo\\AppData\\Roaming\\G-Controller\\calibrazioni\\esc.json",
    )
}

/// Tutto quello che può allungare la scheda degli ESC insieme: l'arresto con
/// il collegamento perso, i motori in dubbio, le condizioni che mancano, i
/// messaggi lunghi e un rifiuto.
fn worst_case() -> Case {
    // Il modo PWM del caso peggiore della prova: la mappa del banco (con un
    // motore su più uscite nessun avvio parte comunque, per i parametri).
    let mut c = super::everything_at_once().remove(1);
    c.snap.view.phase = MotorPhase::Stopped(StopReason::LinkLost);
    c.snap.view.remaining_after_loss = Some(99.9);
    c.snap.esc = EscSnap {
        unpowered: false,
        pwm_type: Some(0.0),
        rc_speed: Some(490.0),
        safe_disarm: None,
        ..esc_snap()
    };
    Case {
        name: "ESC: tutto insieme".to_string(),
        tab: Tab::Esc,
        esc: in_session(EscLocal {
            esc_off: false,
            props: false,
            stop: Some(EscStop {
                reason: StopReason::LinkLost,
                max_reached: true,
                remaining: Some(99.9),
            }),
            ..confirmed()
        }),
        ..c
    }
}

/// Un clic sul testo `label` nella pagina nello stato `c`: la pagina dopo e
/// le richieste dei giri.
fn click_on(c: &Case, label: &str) -> (Motori, Vec<Actions>) {
    let at = place(c, label);
    let mut page = page_of(c);
    let ins = vec![
        (vec![Event::PointerMoved(at)], true),
        (vec![button(at, true)], true),
        (vec![button(at, false)], true),
        (Vec::new(), true),
    ];
    let actions = frames(c, &mut page, ins);
    (page, actions)
}

fn commands(actions: &[Actions]) -> Vec<Command> {
    actions.iter().flat_map(|a| a.commands.clone()).collect()
}

/// Un file del registro tutto suo nella cartella temporanea.
fn temp_register(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("gc-esc-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("cartella temporanea");
    dir.join("esc.json")
}

// ---- Le prove della consegna ----

/// Il passo viene dalla fase del worker quando una procedura gira; a riposo
/// dalle conferme dell'operatore, nell'ordine.
#[test]
fn steps_follow_the_view() {
    let local = confirmed();
    let max = |at_max| MotorPhase::EscMax {
        letter: Letter::B,
        at_max,
    };
    assert_eq!(esc_step(&view(max(false)), &local), EscStep::Max);
    assert_eq!(esc_step(&view(max(true)), &local), EscStep::Battery);
    assert_eq!(
        esc_step(&view(MotorPhase::EscMin), &local),
        EscStep::Outcome
    );
    let idle = view(MotorPhase::Idle);
    assert_eq!(esc_step(&idle, &EscLocal::default()), EscStep::Need);
    let need_ok = EscLocal {
        need_ok: true,
        ..EscLocal::default()
    };
    assert_eq!(esc_step(&idle, &need_ok), EscStep::Safety);
    let safe = EscLocal {
        protocol_ok: false,
        ..confirmed()
    };
    assert_eq!(esc_step(&idle, &safe), EscStep::Protocol);
    assert_eq!(esc_step(&idle, &local), EscStep::Max);
    // Fermata prima della discesa: «ESC spenti» è stata consumata, di nuovo
    // il passo della sicurezza.
    let stopped = view(MotorPhase::Stopped(StopReason::User));
    let consumed = EscLocal {
        esc_off: false,
        ..confirmed()
    };
    assert_eq!(esc_step(&stopped, &consumed), EscStep::Safety);
    let descended = EscLocal {
        descent: true,
        ..consumed
    };
    assert_eq!(esc_step(&stopped, &descended), EscStep::Outcome);
}

/// Il confronto dei PWM di partenza: simili entro il 3 % della corsa, diversi
/// oltre, con il motore più lontano; niente senza i quattro o senza la corsa.
#[test]
fn start_pwms_are_compared_by_g_controller() {
    let all = |d| [Some(1104), Some(1112), Some(1096), Some(d)];
    let (ok, text) = start_spread_text(&all(1110), Some(1000.0), Some(2000.0)).expect("quattro");
    assert!(ok, "{text}");
    assert!(
        text.starts_with("Partenze simili: da 1096 a 1112 µs"),
        "{text}"
    );
    let (ok, text) = start_spread_text(&all(1137), Some(1000.0), Some(2000.0)).expect("quattro");
    assert!(!ok, "{text}");
    assert!(text.contains("il più lontano è il motore D"), "{text}");
    // 30 µs su 1000 è il bordo: simili.
    let edge = [Some(1100), Some(1100), Some(1100), Some(1130)];
    assert!(
        start_spread_text(&edge, Some(1000.0), Some(2000.0))
            .expect("quattro")
            .0
    );
    assert!(
        start_spread_text(&[Some(1100), None, None, None], Some(1000.0), Some(2000.0)).is_none()
    );
    assert!(start_spread_text(&all(1110), None, Some(2000.0)).is_none());
    assert!(start_spread_text(&all(1110), Some(2000.0), Some(1000.0)).is_none());
    // Nella verifica, il confronto e la sola domanda «Girano tutti in modo
    // regolare?».
    let shown = texts(&by_name("ESC: verifica, partenze simili"));
    assert!(has(&shown, RUN_SMOOTHLY), "{shown:?}");
    assert!(has(&shown, "Partenze simili"), "{shown:?}");
    assert!(!has(&shown, "stessa velocità"), "{shown:?}");
    let shown = texts(&by_name("ESC: verifica, risposta No"));
    assert!(has(&shown, "il più lontano è il motore D"), "{shown:?}");
}

/// Con un registro uguale ai parametri il passo 1 dice «non serve rifarla» e
/// «Avanti» resta spento, salvo un ESC nuovo dichiarato.
#[test]
fn need_says_when_not_needed() {
    let c = by_name("ESC: non serve");
    let shown = texts(&c);
    assert!(has(&shown, NOT_NEEDED), "{shown:?}");
    assert!(has(&shown, "2026-12-01"), "{shown:?}");
    let (page, _) = click_on(&c, "Avanti");
    assert!(!page.esc.local.need_ok);
    let declared = Case {
        esc: EscLocal {
            new_esc: true,
            ..EscLocal::default()
        },
        ..by_name("ESC: non serve")
    };
    let (page, _) = click_on(&declared, "Avanti");
    assert!(page.esc.local.need_ok);
    // Senza registrazione serve.
    let (page, _) = click_on(&by_name("ESC: serve?"), "Avanti");
    assert!(page.esc.local.need_ok);
}

/// «Sì» a «Calibrazione ok?»: la pagina chiede la registrazione una volta; la
/// voce scritta ha i parametri della scheda e la data di oggi.
#[test]
fn record_saved_after_calibration_ok() {
    let c = by_name("ESC: al minimo, la domanda");
    let (page, actions) = click_on(&c, "Sì");
    assert_eq!(page.esc.local.calibration_ok, Some(true));
    assert_eq!(actions.iter().filter(|a| a.save).count(), 1);
    let path = temp_register("salvata");
    let mut store = EscStore::load(Some(path.clone()));
    let params = esc_params();
    assert_eq!(
        save(&mut store, &params, &today(), Ok(BOARD.to_string()), false),
        Saved::Date(today())
    );
    let register = esc_register::load(&path).expect("registro");
    let latest = register.latest_for(BOARD).expect("una voce");
    assert_eq!(latest.mot_pwm_type, 2.0);
    assert_eq!(latest.date, today());
    assert_eq!(latest.board.as_deref(), Some(BOARD));
    assert_eq!(
        store.need(Ok(BOARD), false, &params),
        (NeedView::UpToDate, Some(today()))
    );
}

/// Un registro guasto: il passo 1 ne dice il motivo, e il file resta byte per
/// byte com'era, anche dopo una calibrazione riuscita.
#[test]
fn refused_register_is_shown_and_kept() {
    let path = temp_register("guasto");
    let broken = b"{\"schema\": 1, \"records\": [ tronc";
    std::fs::write(&path, broken).expect("scritto");
    let mut store = EscStore::load(Some(path.clone()));
    let (need, last) = store.need(Ok(BOARD), false, &esc_params());
    assert_eq!(last, None);
    let NeedView::Refused(why) = need else {
        panic!("non rifiutato: {need:?}");
    };
    let mut s = ready();
    s.esc.need = NeedView::Refused(why.clone());
    let shown = texts(&esc_case("guasto", s, EscLocal::default()));
    assert!(has(&shown, &why), "{shown:?}");
    assert!(has(&shown, "Il file resta com'è"), "{shown:?}");
    let record = EscRecord {
        mot_pwm_type: 2.0,
        rc_speed: 1600.0,
        mot_pwm_min: 1000.0,
        mot_pwm_max: 2000.0,
        date: "2026-12-03".to_string(),
        board: Some(BOARD.to_string()),
    };
    assert!(store.append(record).is_err());
    assert_eq!(std::fs::read(&path).expect("letto"), broken);
    // Senza cartella dei dati: «non disponibile», con il motivo.
    let none = EscStore::load(None);
    assert!(matches!(
        none.need(Ok(BOARD), false, &esc_params()).0,
        NeedView::Refused(_)
    ));
}

/// Quello che la Panoramica legge del registro: la voce della scheda collegata
/// e di nessun'altra, mai con il simulatore o senza scheda confermata, e un
/// registro rifiutato non è «nessuna calibrazione».
#[test]
fn the_overview_fact_follows_board_and_simulator() {
    let path = temp_register("fatto");
    let mut store = EscStore::load(Some(path));
    let params = esc_params();
    assert_eq!(
        save(&mut store, &params, &today(), Ok(BOARD.to_string()), false),
        Saved::Date(today())
    );
    let EscRegisterFact::Latest(Some(record)) = store.fact(Ok(BOARD), false) else {
        panic!("la voce della scheda non c'è");
    };
    assert_eq!(record.date, today());
    assert!(matches!(
        store.fact(Ok("altra"), false),
        EscRegisterFact::Latest(None)
    ));
    assert!(matches!(
        store.fact(Ok(BOARD), true),
        EscRegisterFact::NotRead(SIM_REGISTER)
    ));
    assert!(matches!(
        store.fact(Err(NoBoard::Unconfirmed), false),
        EscRegisterFact::NotRead(BOARD_UNCONFIRMED)
    ));
    assert!(matches!(
        store.fact(Err(NoBoard::NoUid), false),
        EscRegisterFact::NotRead(BOARD_NO_UID)
    ));
    let refused = temp_register("fatto-guasto");
    std::fs::write(&refused, b"{ tronc").expect("scritto");
    assert!(matches!(
        EscStore::load(Some(refused)).fact(Ok(BOARD), false),
        EscRegisterFact::Refused(_)
    ));
}

/// Il passo 1 dice per ogni parametro senza valore il suo caso, con le parole
/// del pezzo della Panoramica (`checks::esc_without_value`): un valore in dubbio
/// non è mai «non letto».
#[test]
fn step_one_says_doubt_not_unread() {
    use gc_core::checks::{Doubt, ParamLookup};
    use mavlink::dialects::ardupilotmega::MavParamType;
    struct Doubted(HashMap<String, f32>, Vec<(&'static str, Doubt)>);
    impl ParamLookup for Doubted {
        fn value(&self, name: &str) -> Option<f32> {
            self.0
                .get(name)
                .copied()
                .filter(|_| self.doubt(name).is_none())
        }
        fn kind(&self, name: &str) -> Option<MavParamType> {
            self.0
                .contains_key(name)
                .then_some(MavParamType::MAV_PARAM_TYPE_REAL32)
                .filter(|_| self.doubt(name).is_none())
        }
        fn all_read(&self) -> bool {
            true
        }
        fn doubt(&self, name: &str) -> Option<Doubt> {
            self.1.iter().find(|(n, _)| *n == name).map(|(_, d)| *d)
        }
    }
    let path = temp_register("dubbio");
    let mut store = EscStore::load(Some(path));
    let params = esc_params();
    assert_eq!(
        save(&mut store, &params, &today(), Ok(BOARD.to_string()), false),
        Saved::Date(today())
    );
    let lookup = Doubted(
        params.clone(),
        vec![
            ("RC_SPEED", Doubt::Writing),
            ("MOT_PWM_MIN", Doubt::Uncertain),
        ],
    );
    let (need, _) = store.need(Ok(BOARD), false, &lookup);
    let NeedView::Unread(text) = &need else {
        panic!("non «Unread»: {need:?}");
    };
    assert!(text.contains("Scrittura in corso: RC_SPEED"), "{text}");
    assert!(
        text.contains("Valore incerto sulla scheda: MOT_PWM_MIN"),
        "{text}"
    );
    assert!(!text.contains("non letti"), "{text}");
    let mut s = ready();
    s.esc.need = need;
    let shown = texts(&esc_case("dubbio", s, EscLocal::default()));
    assert!(has(&shown, "Scrittura in corso: RC_SPEED"), "{shown:?}");
    assert!(!has(&shown, "non letti"), "{shown:?}");
}

// ---- Le mani dell'operatore ----

/// Un passo dopo non si preme prima del suo momento: i pulsanti di ogni passo
/// ci sono solo nel loro passo.
#[test]
fn a_wrong_order_cannot_be_clicked() {
    let buttons = [START_MAX, BATTERY, PROTECT];
    for (name, only) in [
        ("ESC: pronta", Some(START_MAX)),
        ("ESC: salita, C comandata", Some(START_MAX)),
        ("ESC: al massimo", Some(BATTERY)),
        ("ESC: al massimo, uscite vecchie", None),
        ("ESC: batteria collegata", None),
        ("ESC: discesa", None),
        ("ESC: al minimo, la domanda", None),
        ("ESC: protezione", Some(PROTECT)),
        ("ESC: sicurezza", None),
    ] {
        let shown = texts(&by_name(name));
        for b in buttons {
            assert_eq!(
                shown.iter().any(|t| t == b),
                Some(b) == only,
                "{name}: «{b}»"
            );
        }
    }
}

/// Il passo 4 parte solo con un clic del puntatore sul suo pulsante: Invio, la
/// barra spaziatrice e Tab non lo premono; manda `EscMax` e lo segna come suo.
#[test]
fn the_outputs_go_to_max_only_with_a_click() {
    let c = by_name("ESC: pronta");
    let mut page = page_of(&c);
    let keys = vec![
        (vec![key(Key::Tab)], true),
        (vec![key(Key::Enter)], true),
        (vec![key(Key::Space)], true),
    ];
    assert!(requests(&frames(&c, &mut page, keys)).is_empty());
    let (page, actions) = click_on(&c, START_MAX);
    assert_eq!(requests(&actions), vec![MotorRequest::EscMax]);
    assert!(page.esc.local.asked_esc);
    // MOT_SAFE_DISARM a 1: spento, con il motivo.
    let c = by_name("ESC: MOT_SAFE_DISARM 1");
    assert!(has(&texts(&c), "Manca: MOT_SAFE_DISARM a 0"));
    let (_, actions) = click_on(&c, START_MAX);
    assert!(requests(&actions).iter().all(|r| !is_start(r)));
}

/// «Batteria collegata» prende il primo clic, una volta anche con un doppio
/// clic, e non scende subito: la discesa la dà il tempo fisso. Con le uscite
/// vecchie non c'è. Un tasto è lo STOP.
#[test]
fn the_battery_click_starts_the_fixed_wait() {
    let c = by_name("ESC: al massimo");
    let shown = texts(&c);
    assert!(has(&shown, "3,4 s"), "{shown:?}");
    assert!(has(&shown, CONNECT_NOW), "{shown:?}");
    assert!(!has(&shown, "Ho sentito"), "{shown:?}");
    let (page, actions) = click_on(&c, BATTERY);
    assert!(page.esc.local.powered_at.is_some());
    assert!(!requests(&actions).contains(&MotorRequest::EscDescend));
    let at = place(&c, BATTERY);
    let mut page = page_of(&c);
    let double = vec![
        (vec![Event::PointerMoved(at)], true),
        (vec![button(at, true)], true),
        (vec![button(at, false)], true),
        (vec![button(at, true)], true),
        (vec![button(at, false)], true),
    ];
    let sent = requests(&frames(&c, &mut page, double));
    assert!(!sent.contains(&MotorRequest::EscDescend), "{sent:?}");
    assert!(page.esc.local.powered_at.is_some());
    let mut page = page_of(&c);
    let keys = requests(&frames(&c, &mut page, vec![(vec![key(Key::Enter)], true)]));
    assert!(keys.contains(&MotorRequest::Stop), "{keys:?}");
    assert!(!keys.contains(&MotorRequest::EscDescend));
}

/// Dopo «Batteria collegata» la pagina dice fra quanto scende e, passato
/// `DESCENT_AFTER`, chiede la discesa da sola, una volta.
#[test]
fn the_descent_comes_by_itself_after_the_battery() {
    let c = by_name("ESC: batteria collegata");
    let shown = texts(&c);
    assert!(
        has(&shown, "Batteria collegata: uscite al minimo fra"),
        "{shown:?}"
    );
    assert!(has(&shown, "1,5 s"), "{shown:?}");
    let mut page = page_of(&c);
    let early = requests(&frames(&c, &mut page, vec![(Vec::new(), true); 2]));
    assert!(!early.contains(&MotorRequest::EscDescend), "{early:?}");
    let due = Case {
        esc: EscLocal {
            powered_at: Some(now() - DESCENT_AFTER),
            ..c.esc.clone()
        },
        ..by_name("ESC: batteria collegata")
    };
    let mut page = page_of(&due);
    let ctx = crate::testkit::context(ThemeKind::Dark, 1.0);
    let descents = |a: &Actions| {
        a.requests
            .iter()
            .filter(|r| **r == MotorRequest::EscDescend)
            .count()
    };
    let (_, first) = one_frame(&mut page, &ctx, step(&due.snap, Vec::new(), 0.0));
    assert_eq!(descents(&first), 1, "{:?}", first.requests);
    assert!(page.esc.local.descent_asked);
    for k in 1..3 {
        let (_, later) = one_frame(
            &mut page,
            &ctx,
            step(&due.snap, Vec::new(), f64::from(k) / 60.0),
        );
        assert_eq!(descents(&later), 0, "{:?}", later.requests);
    }
}

/// La barra spaziatrice è sempre lo STOP, anche con le quattro uscite al
/// massimo e dopo «Batteria collegata»: mai la discesa.
#[test]
fn the_space_bar_is_always_the_stop() {
    for name in ["ESC: al massimo", "ESC: batteria collegata"] {
        let c = by_name(name);
        let mut page = page_of(&c);
        let space = requests(&frames(&c, &mut page, vec![(vec![key(Key::Space)], true)]));
        assert!(space.contains(&MotorRequest::Stop), "{name}: {space:?}");
        assert!(
            !space.contains(&MotorRequest::EscDescend),
            "{name}: {space:?}"
        );
    }
}

/// L'esito: la sola domanda «Calibrazione ok?». «No» non registra, dice di
/// staccare la batteria e propone di rifare; le uscite al minimo non viste lo
/// dicono.
#[test]
fn calibration_ok_is_the_only_question() {
    let c = by_name("ESC: al minimo, la domanda");
    let shown = texts(&c);
    assert!(has(&shown, CALIBRATION_OK), "{shown:?}");
    assert!(!shown.iter().any(|t| t.contains("bip")), "{shown:?}");
    let (page, actions) = click_on(&c, "No");
    assert_eq!(page.esc.local.calibration_ok, Some(false));
    assert!(actions.iter().all(|a| !a.save));
    assert!(has(
        &texts(&by_name("ESC: al minimo, non ok")),
        NOT_CALIBRATED
    ));
    let (page, _) = click_on(&by_name("ESC: al minimo, non ok"), REDO);
    assert!(!page.esc.local.descent && page.esc.local.calibration_ok.is_none());
    assert!(page.esc.local.need_ok);
    assert!(has(
        &texts(&by_name("ESC: minimo non visto")),
        "Le uscite al minimo non si sono viste in SERVO_OUTPUT_RAW"
    ));
}

/// Dopo ogni arresto prima della discesa la pagina dice come possono essere
/// rimasti gli ESC e che cosa fare: con le uscite già viste al massimo la
/// batteria può essere collegata.
#[test]
fn every_stop_says_how_the_escs_are_left() {
    for r in reasons() {
        for (max_reached, advice) in [(false, LEFT_UNPOWERED), (true, LEFT_POWERED)] {
            let c = by_name(&format!("ESC fermata ({max_reached}): {r:?}"));
            let shown = texts(&c);
            assert!(has(&shown, advice), "{r:?} {max_reached}: {shown:?}");
            assert!(has(&shown, &reason_text(r, Some(9.0))), "{r:?}: {shown:?}");
        }
    }
}

/// Le schede: spente con il motivo mentre un motore può essere comandato; il
/// passaggio alla calibrazione ritira la conferma delle eliche.
#[test]
fn the_tabs_switch_only_at_rest_and_ask_for_the_props_again() {
    let (page, actions) = click_on(&by_name("pronta"), TABS[1]);
    assert_eq!(page.tab, Tab::Esc);
    assert_eq!(
        commands(&actions),
        vec![Command::Calib(CalRequest::PropsRemoved(false))]
    );
    let held = by_name("motore C tenuto");
    assert!(has(&texts(&held), TABS_LOCKED));
    let (page, _) = click_on(&held, TABS[1]);
    assert_eq!(page.tab, Tab::Test);
}

/// Le conferme della sicurezza vanno al worker (eliche, ESC spenti) o restano
/// nella pagina (nessuno vicino).
#[test]
fn the_safety_confirmations_go_where_they_belong() {
    let c = by_name("ESC: sicurezza");
    let (_, actions) = click_on(&c, "Ho tolto le eliche");
    assert_eq!(
        commands(&actions),
        vec![Command::Calib(CalRequest::PropsRemoved(true))]
    );
    let (_, actions) = click_on(&c, "Gli ESC sono spenti: la batteria degli ESC è staccata");
    assert_eq!(
        commands(&actions),
        vec![Command::Calib(CalRequest::EscUnpowered(true))]
    );
    let (page, _) = click_on(&c, "Nessuno è vicino al drone");
    assert!(page.esc.local.nobody_near);
}

/// La verifica e la protezione: la rampa e «Gira» al worker, la scrittura di
/// `ESC_CALIBRATION` = 9 come scrittura normale dei parametri.
#[test]
fn verify_ramps_and_protect_writes_the_parameter() {
    let (_, actions) = click_on(&by_name("ESC: verifica, rampa B"), "Gira");
    assert!(requests(&actions).contains(&MotorRequest::Spinning));
    let (_, actions) = click_on(&by_name("ESC: verifica, risposta No"), "Rampa A");
    assert!(requests(&actions).contains(&MotorRequest::Ramp { letter: Letter::A }));
    let (_, actions) = click_on(&by_name("ESC: protezione"), PROTECT);
    assert_eq!(
        commands(&actions),
        vec![Command::SetParam {
            name: "ESC_CALIBRATION".to_string(),
            value: 9.0
        }]
    );
    assert!(has(
        &texts(&by_name("ESC: protetta")),
        "ESC_CALIBRATION vale 9"
    ));
}

/// Un pulsante che fa, spostato sotto il puntatore fermo (sopra compare la
/// frase dell'arresto), non prende un clic cominciato subito: solo uno
/// cominciato dopo la guardia.
#[test]
fn a_button_moved_under_the_pointer_takes_no_early_click() {
    let c = by_name("ESC: pronta");
    let after = Case {
        esc: EscLocal {
            stop: Some(EscStop {
                reason: StopReason::User,
                max_reached: false,
                remaining: None,
            }),
            ..confirmed()
        },
        ..by_name("ESC: pronta")
    };
    let before_at = place(&c, START_MAX);
    let at = place(&after, START_MAX);
    assert!(at.y > before_at.y + 10.0, "{before_at:?} {at:?}");
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = page_of(&c);
    let mut time = 0.0;
    let mut go = |page: &mut Motori, events: Vec<Event>, dt: f64| {
        time += dt;
        one_frame(page, &ctx, step(&c.snap, events, time)).1
    };
    go(&mut page, vec![Event::PointerMoved(at)], 0.1);
    go(&mut page, Vec::new(), 0.1);
    page.esc.local.stop = after.esc.stop;
    let mut sent = Vec::new();
    for events in [Vec::new(), vec![button(at, true)], vec![button(at, false)]] {
        sent.extend(go(&mut page, events, 1.0 / 60.0).requests);
    }
    assert!(!sent.contains(&MotorRequest::EscMax), "{sent:?}");
    go(&mut page, Vec::new(), 1.0);
    let mut sent = Vec::new();
    for events in [vec![button(at, true)], vec![button(at, false)]] {
        sent.extend(go(&mut page, events, 0.1).requests);
    }
    assert!(sent.contains(&MotorRequest::EscMax), "{sent:?}");
}

/// L'avviso di cambio scheda del guscio sopra la pagina (70 px, misurato dal
/// task 24): con le schede in cima le prove partono ancora a 1360×860; a
/// 1000×640 no, e la pagina lo dice (`WINDOW_TOO_SMALL`) sopra il disegno,
/// nella parte visibile, nelle due schede; lo STOP resta. Senza l'avviso
/// partono a ogni misura (la spazzata).
#[test]
fn under_the_shell_notice_the_drawing_fits_only_at_1360() {
    let gcs = Gcs::start(Box::new(|| {}));
    for ppp in [1.0, 2.0] {
        let ctx = testkit::context(ThemeKind::Light, ppp);
        for (size, fits) in [(SIZES[0], false), (SIZES[1], true)] {
            for name in ["pronta", "ESC: pronta"] {
                let c = by_name(name);
                let what = format!("{size:?} ×{ppp} {name}");
                let page_h = inputs(&c.snap, size.y).page_h - 70.0;
                assert_eq!(
                    fits_at(&c, &ctx, ThemeKind::Light, size, &gcs, page_h),
                    fits,
                    "{what}"
                );
                let shot = drawn_at(&c, &ctx, ThemeKind::Light, size, &gcs, page_h);
                let view_bottom = body_bottom(&shot, shot.area.top() + page_h);
                let said = shot.texts.iter().any(|d| {
                    d.text.contains(WINDOW_TOO_SMALL)
                        && d.clip.expand(0.5).contains_rect(d.rect)
                        && d.rect.bottom() <= view_bottom + 0.5
                });
                assert_eq!(said, !fits, "{what}: il motivo nella vista");
                stop_frame(&shot, &what);
            }
        }
    }
}

// ---- Il giro di correzione 1 ----

/// Passo 5 (0.3.8): la discesa non la dà l'operatore ai bip. La pagina dice di
/// collegare e confermare, e che le uscite scendono da sole: nessuna parola
/// sui bip da aspettare o da contare.
#[test]
fn the_battery_step_says_the_descent_is_automatic() {
    let shown = texts(&by_name("ESC: al massimo"));
    assert!(has(&shown, CONNECT_NOW), "{shown:?}");
    for wrong in ["Ho sentito", "Due bip: il prossimo", "Cosa sentirai"] {
        assert!(!has(&shown, wrong), "«{wrong}»: {shown:?}");
    }
    assert_eq!(
        esc_step(
            &view(MotorPhase::EscMax {
                letter: Letter::D,
                at_max: true
            }),
            &confirmed()
        )
        .name(),
        "Batteria collegata"
    );
}

/// Il massimo tenuto ha un tetto nel worker (I1): la pagina dice fra quanto
/// parte lo STOP automatico, dal tempo del worker.
#[test]
fn the_max_shows_when_the_automatic_stop_comes() {
    let shown = texts(&by_name("ESC: al massimo"));
    assert!(has(&shown, "STOP automatico fra"), "{shown:?}");
    assert!(shown.iter().any(|t| t == "26,6 s"), "{shown:?}");
    let c = by_name("ESC fermata (true): EscMaxTooLong");
    assert!(has(&texts(&c), LEFT_POWERED));
}

/// La batteria collegata troppo presto (I2): durante la salita la pagina dice
/// che cosa fare; dopo un arresto non afferma che gli ESC erano spenti, e se
/// le uscite erano al massimo lo prende dal worker.
#[test]
fn a_battery_plugged_too_early_is_handled() {
    assert!(has(&texts(&by_name("ESC: salita, C comandata")), TOO_EARLY));
    assert!(!LEFT_UNPOWERED.contains("erano spenti"));
    assert!(LEFT_UNPOWERED.contains("se l'hai collegata, staccala"));
    let mut local = in_session(confirmed());
    let mut s = esc_running(MotorPhase::Stopped(StopReason::User), &[]);
    s.view.esc_max_since = Some(ago(2000));
    local.follow(&s.view, &s, false);
    assert!(local.stop.is_some_and(|st| st.max_reached), "{local:?}");
    let mut local = in_session(confirmed());
    s.view.esc_max_since = None;
    local.follow(&s.view, &s, false);
    assert!(local.stop.is_some_and(|st| !st.max_reached), "{local:?}");
}

/// «Nessuno è vicino» si dà di nuovo a ogni tentativo (I3): dopo un arresto
/// prima della discesa la casella è vuota.
#[test]
fn nobody_near_is_asked_again_at_each_attempt() {
    let mut local = EscLocal {
        asked_esc: true,
        ..confirmed()
    };
    let s = esc_running(MotorPhase::Stopped(StopReason::User), &[]);
    local.follow(&s.view, &s, false);
    assert!(local.esc_session && local.stop.is_some(), "{local:?}");
    assert!(!local.nobody_near);
    assert_eq!(esc_step(&s.view, &local), EscStep::Safety);
}

/// Una calibrazione fatta con il simulatore non va nel registro (I4): l'esito
/// resta a schermo, e si va avanti.
#[test]
fn a_simulated_calibration_is_not_registered() {
    let path = temp_register("simulatore");
    let mut store = EscStore::load(Some(path.clone()));
    let params = esc_params();
    assert_eq!(
        save(&mut store, &params, &today(), Ok(BOARD.to_string()), true),
        Saved::Simulator
    );
    assert!(!path.exists());
    // Il simulatore non legge nemmeno il registro vero.
    save(&mut store, &params, &today(), Ok(BOARD.to_string()), false);
    assert_eq!(
        store.need(Ok(BOARD), true, &params),
        (NeedView::NotRead(SIM_REGISTER), None)
    );
    let c = by_name("ESC: simulatore");
    assert!(has(&texts(&c), SIM_NOT_SAVED));
    let (page, _) = click_on(&c, "Avanti");
    assert!(page.esc.local.outcome_done);
}

/// Con le uscite vecchie il passo 5 non dice di collegare (I5): aspetta e dice
/// che le uscite non arrivano.
#[test]
fn stale_outputs_never_say_connect() {
    let shown = texts(&by_name("ESC: al massimo, uscite vecchie"));
    assert!(!has(&shown, CONNECT_NOW), "{shown:?}");
    assert!(!shown.iter().any(|t| t == BATTERY), "{shown:?}");
    assert!(has(&shown, NOT_FRESH), "{shown:?}");
}

/// Il secondo clic di un doppio clic scartato lo dice (M1), come la guardia:
/// sul «Sì» della verifica, che resta nello stesso posto, il secondo non vale.
#[test]
fn a_discarded_double_click_says_so() {
    let c = by_name("ESC: verifica, partenze simili");
    let at = place(&c, "Sì");
    let mut page = page_of(&c);
    let ins = [
        vec![Event::PointerMoved(at)],
        vec![button(at, true)],
        vec![button(at, false)],
        vec![button(at, true)],
        vec![button(at, false)],
        // Il riquadro delle parole si misura in un giro e si disegna in quello
        // dopo.
        Vec::new(),
        Vec::new(),
    ]
    .into_iter()
    .enumerate()
    .map(|(k, events)| step(&c.snap, events, (k as f64 + 2.0) / 60.0))
    .collect();
    let out = run(&mut page, ins);
    assert_eq!(page.esc.local.regular, Some(true));
    assert!(
        out.iter()
            .any(|(shot, _)| shot.texts.iter().any(|d| d.text == crate::banner::REFUSED)),
        "nessun «{}»",
        crate::banner::REFUSED
    );
}

/// Dalla protezione si torna a una calibrazione nuova (M4).
#[test]
fn a_new_calibration_from_the_last_step() {
    let (page, _) = click_on(&by_name("ESC: protezione"), NEW_CALIBRATION);
    let idle = view(MotorPhase::Idle);
    assert_eq!(esc_step(&idle, &page.esc.local), EscStep::Safety);
    assert!(page.esc.local.need_ok && !page.esc.local.nobody_near);
}

/// Con il registro rifiutato si calibra lo stesso (M6), senza dichiarare un
/// ESC nuovo.
#[test]
fn a_refused_register_lets_you_calibrate_anyway() {
    let c = by_name("ESC: registro rifiutato");
    let (page, _) = click_on(&c, CALIBRATE_ANYWAY);
    assert!(page.esc.local.need_ok && !page.esc.local.new_esc);
}

// ---- Il giro di correzione 2 ----

/// Il registro è per scheda: una scheda non vede le voci di un'altra né quelle
/// senza scheda, e senza la scheda confermata le calibrazioni passate sono
/// «non lette», mai «non serve». La registrazione vuole la scheda.
#[test]
fn past_calibrations_are_per_board() {
    let path = temp_register("per-scheda");
    let old = concat!(
        r#"{"schema": 1, "records": [{"mot_pwm_type": 2.0, "rc_speed": 1600.0, "#,
        r#""mot_pwm_min": 1000.0, "mot_pwm_max": 2000.0, "date": "2026-11-18"}]}"#
    );
    std::fs::write(&path, old).expect("scritto");
    let params = esc_params();
    let mut store = EscStore::load(Some(path.clone()));
    // La voce senza scheda non è di nessuna.
    assert_eq!(
        store.need(Ok(BOARD), false, &params),
        (NeedView::NoRecord, None)
    );
    // Senza la scheda niente si registra, e il file resta com'è.
    let unknown = save(
        &mut store,
        &params,
        "2026-12-03",
        session_board(Some(&Ok(BOARD.to_string())), Err(NoBoard::Unconfirmed)),
        false,
    );
    assert_eq!(
        unknown,
        Saved::Failed("identità della scheda non confermata".to_string())
    );
    assert_eq!(std::fs::read_to_string(&path).expect("letto"), old);
    assert_eq!(
        save(
            &mut store,
            &params,
            "2026-12-03",
            Ok(BOARD.to_string()),
            false
        ),
        Saved::Date("2026-12-03".to_string())
    );
    assert_eq!(
        store.need(Ok(BOARD), false, &params),
        (NeedView::UpToDate, Some("2026-12-03".to_string()))
    );
    assert_eq!(
        store.need(Ok(OTHER_BOARD), false, &params),
        (NeedView::NoRecord, None)
    );
    for why in [NoBoard::Unconfirmed, NoBoard::NoUid] {
        assert_eq!(
            store.need(Err(why), false, &params),
            (NeedView::NotRead(why.need_text()), None)
        );
    }
    // A schermo: «non lette», mai «non serve rifarla»; si calibra lo stesso.
    let c = by_name("ESC: scheda non confermata");
    let shown = texts(&c);
    assert!(has(&shown, BOARD_UNCONFIRMED), "{shown:?}");
    assert!(
        has(&shown, "Ultima calibrazione registrata: non letta"),
        "{shown:?}"
    );
    assert!(has(&shown, NOT_READ_HOW), "{shown:?}");
    assert!(!has(&shown, NOT_NEEDED), "{shown:?}");
    let (page, _) = click_on(&c, CALIBRATE_ANYWAY);
    assert!(page.esc.local.need_ok);
    assert!(has(&texts(&by_name("ESC: scheda senza UID")), BOARD_NO_UID));
}

/// La scheda del registro dal collegamento: solo collegata e con l'identità
/// confermata, con la chiave di `esc_register::board_key` (su Linux `uid` è 0
/// e la scheda sta in `uid2`).
#[test]
fn the_board_comes_from_the_confirmed_identity() {
    use gc_core::link::{BoardIdentity, BoardUid, LinkState, Shared};
    let mut uid2 = [0u8; 18];
    uid2[0] = 0x3A;
    let with = |uid: BoardUid, confirmed: bool| {
        let mut s = Shared::default();
        s.link.state = LinkState::Connected;
        s.link.identity_confirmed = confirmed;
        s.link.board = Some(BoardIdentity {
            system: 1,
            component: 1,
            uid,
        });
        board_of(&s)
    };
    let known = BoardUid::Known { uid: 0, uid2 };
    assert_eq!(
        with(known, true).as_deref(),
        Ok("3A0000000000000000000000000000000000")
    );
    assert_eq!(with(known, false), Err(NoBoard::Unconfirmed));
    assert_eq!(with(BoardUid::NotReported, true), Err(NoBoard::NoUid));
    assert_eq!(with(BoardUid::Unknown, true), Err(NoBoard::Unconfirmed));
    assert_eq!(board_of(&Shared::default()), Err(NoBoard::Unconfirmed));
}

// ---- Il giro di correzione 3 ----

/// Il testo di `EscNotAtMax` vale nei due casi (R3-3): al rinnovo e alla
/// discesa chiesta con una lettura vecchia.
#[test]
fn the_not_at_max_text_holds_for_both_origins() {
    let text = reason_text(StopReason::EscNotAtMax, None);
    assert!(!text.contains("rinnovo"), "{text}");
    assert!(text.contains("SERVO_OUTPUT_RAW"), "{text}");
}

/// La scheda della registrazione è quella dell'inizio della sessione (R3-4):
/// la pagina la prende quando manda `EscMax`, e al salvataggio una scheda
/// diversa, o non più nota, non scrive niente e lo dice.
#[test]
fn the_register_board_is_the_one_of_the_start() {
    let (page, _) = click_on(&by_name("ESC: pronta"), START_MAX);
    assert_eq!(page.esc.local.board, Some(Ok(BOARD.to_string())));
    let start = Ok(BOARD.to_string());
    assert_eq!(
        session_board(Some(&start), Ok(BOARD.to_string())),
        Ok(BOARD.to_string())
    );
    assert_eq!(
        session_board(Some(&start), Ok(OTHER_BOARD.to_string())),
        Err(BOARD_CHANGED.to_string())
    );
    assert_eq!(
        session_board(Some(&Err(NoBoard::NoUid)), Ok(BOARD.to_string())),
        Err(NoBoard::NoUid.save_text().to_string())
    );
    assert_eq!(
        session_board(None, Ok(BOARD.to_string())),
        Err(BOARD_AT_START_UNKNOWN.to_string())
    );
    let path = temp_register("scheda-cambiata");
    let mut store = EscStore::load(Some(path.clone()));
    let board = session_board(Some(&start), Ok(OTHER_BOARD.to_string()));
    assert_eq!(
        save(&mut store, &esc_params(), "2026-12-03", board, false),
        Saved::Failed(BOARD_CHANGED.to_string())
    );
    assert!(!path.exists());
    // La scheda presa all'avvio resta quando la pagina vede la sessione.
    let mut local = EscLocal {
        asked_esc: true,
        board: Some(start.clone()),
        ..confirmed()
    };
    let s = esc_running(
        MotorPhase::EscMax {
            letter: Letter::A,
            at_max: false,
        },
        &[],
    );
    local.follow(&s.view, &s, false);
    assert!(local.esc_session);
    assert_eq!(local.board, Some(start));
}

/// Il worker vero della calibrazione (`MotorCal`) sul banco, portato dalle
/// richieste, dalle letture e dalle conferme come lo porta il collegamento.
#[derive(Clone)]
struct Bench {
    cal: MotorCal,
    t0: Instant,
    ms: u64,
    /// Le viste dopo ogni passo: la pagina le segue nell'ordine.
    views: Vec<MotorView>,
}

/// Il bersaglio della scheda del banco.
const TARGET: (u8, u8) = (1, 1);

impl Bench {
    fn new() -> Bench {
        Bench {
            cal: MotorCal::default(),
            t0: now(),
            ms: 0,
            views: Vec::new(),
        }
    }

    fn at(&self) -> Instant {
        self.t0 + Duration::from_millis(self.ms)
    }

    fn ask(&mut self, r: MotorRequest) -> bool {
        let params: HashMap<String, f32> = gc_core::sim::bench_params().into_iter().collect();
        let setup = MotorSetup::from_params(&params);
        self.cal
            .request(&r, &setup, TARGET, self.at(), wall())
            .is_ok()
    }

    /// La scheda riconosce il comando di prova appena mandato.
    fn ack(&mut self) {
        use mavlink::dialects::ardupilotmega::{MavCmd, MavResult, COMMAND_ACK_DATA};
        let ack = COMMAND_ACK_DATA {
            command: MavCmd::MAV_CMD_DO_MOTOR_TEST,
            result: MavResult::MAV_RESULT_ACCEPTED,
            ..COMMAND_ACK_DATA::DEFAULT
        };
        self.cal.on_ack(&ack, self.at());
    }

    /// Un segnale di vita e un giro del worker; i comandi della salita la
    /// scheda li riconosce.
    fn tick(&mut self) {
        self.ask(MotorRequest::KeepAlive);
        let sent = self.cal.tick(Some(TARGET), true, true, self.at());
        if !sent.is_empty() && matches!(self.cal.view().phase, MotorPhase::EscMax { .. }) {
            self.ack();
        }
    }

    /// SERVO_OUTPUT_RAW con le lettere `up` al massimo (A su OUT1, B su OUT4,
    /// C su OUT2, D su OUT3).
    fn servo(&mut self, up: &[Letter]) {
        const OUTPUTS: [usize; 4] = [1, 4, 2, 3];
        let mut raw = [1000; 8];
        for l in up {
            raw[OUTPUTS[l.index()] - 1] = 2000;
        }
        self.cal.on_servo(raw, self.at());
    }

    fn wait(&mut self, ms: u64) {
        self.ms += ms;
    }

    fn seen(&mut self, phase: impl Fn(&MotorPhase) -> bool) {
        let view = self.cal.view();
        assert!(phase(&view.phase), "{view:?}");
        self.views.push(view);
    }

    fn rise(mut self) -> Bench {
        assert!(self.ask(MotorRequest::EscMax));
        self.ack();
        self.seen(|p| matches!(p, MotorPhase::EscMax { at_max: false, .. }));
        self
    }

    fn at_max(mut self) -> Bench {
        self = self.rise();
        for i in 1..=4 {
            self.wait(100);
            self.servo(&Letter::ALL[..i]);
            self.wait(50);
            self.tick();
        }
        self.seen(|p| matches!(p, MotorPhase::EscMax { at_max: true, .. }));
        self
    }

    fn descent(mut self) -> Bench {
        self = self.at_max();
        self.wait(100);
        self.servo(&Letter::ALL);
        assert!(self.ask(MotorRequest::EscDescend));
        self.seen(|p| *p == MotorPhase::EscMin);
        self
    }

    fn at_min(mut self) -> Bench {
        self = self.descent();
        self.wait(100);
        self.servo(&[]);
        self.tick();
        self.wait(1300);
        self.cal.on_heartbeat(false, self.at());
        self.seen(|p| *p == MotorPhase::Stopped(StopReason::EscAtMin));
        self
    }

    fn min_not_seen(mut self) -> Bench {
        self = self.descent();
        for _ in 0..45 {
            self.wait(50);
            self.tick();
        }
        self.wait(100);
        self.cal.on_heartbeat(false, self.at());
        self.seen(|p| *p == MotorPhase::Stopped(StopReason::EscMinNotSeen));
        self
    }

    fn stopped_at_max(mut self) -> Bench {
        self = self.at_max();
        assert!(self.ask(MotorRequest::Stop));
        self.wait(1300);
        self.cal.on_heartbeat(false, self.at());
        self.seen(|p| *p == MotorPhase::Stopped(StopReason::User));
        self
    }
}

/// Che cosa succede alla scheda.
#[derive(Debug, Clone, Copy)]
enum BoardEvent {
    /// Risponde un'altra scheda (o una che non si dimostra la stessa).
    Changed,
    /// Un riavvio più corto di Lost: l'orologio, poi la versione.
    ShortReboot,
    /// Un riavvio più lungo di Lost: la perdita, il ritorno, la versione.
    LongReboot,
    /// Il collegamento perso, e non ancora tornato.
    LinkLost,
}

impl Bench {
    fn event(mut self, e: BoardEvent) -> MotorView {
        self.wait(200);
        let at = self.at();
        match e {
            BoardEvent::Changed => {
                self.cal.on_board_changed(at);
            }
            BoardEvent::ShortReboot => {
                self.cal.on_restart_held();
                self.cal.on_board_restart();
            }
            BoardEvent::LongReboot => {
                self.cal.on_link_lost(at);
                self.cal.on_restart_held();
                self.cal.on_board_restart();
            }
            BoardEvent::LinkLost => self.cal.on_link_lost(at),
        }
        self.cal.view()
    }
}

/// Ogni fase della calibrazione per ogni cosa che può succedere alla scheda
/// (R3-2): un cambio, un riavvio corto o lungo, il collegamento perso, con le
/// viste del worker vero. La pagina segue il worker: dice che cosa è
/// successo, non resta mai su «Uscite verso il minimo» senza una discesa in
/// corso, ha sempre una via d'uscita, e niente si registra.
#[test]
fn every_phase_follows_a_board_change_or_reboot() {
    type Answers = fn(&mut EscLocal);
    type Reach = fn(Bench) -> Bench;
    let none: Answers = |_| {};
    let recorded: Answers = |l| {
        l.calibration_ok = Some(true);
        l.saved = Some(Saved::Date("2026-12-03".to_string()));
    };
    // La sessione chiusa dopo la discesa: «Rifai» torna alla sicurezza.
    let c = by_name("ESC: chiusa dalla scheda");
    assert!(has(&texts(&c), CLOSED));
    let (page, actions) = click_on(&c, REDO);
    assert!(!page.esc.local.descent && page.esc.local.need_ok);
    assert!(actions.iter().all(|a| !a.save));
    let states: [(&str, Reach, Answers); 7] = [
        ("salita", Bench::rise, none),
        ("al massimo", Bench::at_max, none),
        ("discesa", Bench::descent, none),
        ("al minimo, la domanda", Bench::at_min, none),
        ("al minimo, registrata", Bench::at_min, recorded),
        ("minimo non visto", Bench::min_not_seen, none),
        ("fermata al massimo", Bench::stopped_at_max, none),
    ];
    let snap = |view: &MotorView| {
        let mut s = esc_running(view.phase, &[]);
        s.view = view.clone();
        s
    };
    for (state, reach, answers) in states {
        let bench = reach(Bench::new());
        let mut local = EscLocal {
            asked_esc: true,
            board: Some(Ok(BOARD.to_string())),
            ..confirmed()
        };
        for view in &bench.views {
            local.follow(view, &snap(view), false);
        }
        answers(&mut local);
        let descended = local.descent;
        let recorded = matches!(local.saved, Some(Saved::Date(_)));
        let max_seen = bench.views.iter().any(|v| v.esc_max_since.is_some());
        for e in [
            BoardEvent::Changed,
            BoardEvent::ShortReboot,
            BoardEvent::LongReboot,
            BoardEvent::LinkLost,
        ] {
            let what = format!("{state} · {e:?}");
            let after = bench.clone().event(e);
            let c = esc_case(&what, snap(&after), local.clone());
            let shown = texts(&c);
            let lowering = matches!(
                after.phase,
                MotorPhase::EscMin | MotorPhase::Stopping { .. }
            );
            assert_eq!(
                has(&shown, "Uscite verso il minimo"),
                lowering,
                "{what}: {shown:?}"
            );
            let ways = [REDO, "Avanti", "Sì", "Ho tolto le eliche", START_MAX];
            assert!(
                live(&after) || ways.iter().any(|w| shown.iter().any(|t| t == w)),
                "{what}: nessuna via d'uscita: {shown:?}"
            );
            // La registrazione chiesta si vede nello stesso giro.
            assert!(
                !has(&shown, "Registrazione della calibrazione"),
                "{what}: {shown:?}"
            );
            if recorded {
                assert!(has(&shown, "registrata il 2026-12-03"), "{what}: {shown:?}");
                assert!(!has(&shown, CLOSED), "{what}: {shown:?}");
            } else if descended && after.phase == MotorPhase::Idle {
                assert!(has(&shown, CLOSED), "{what}: {shown:?}");
            } else if !descended {
                let advice = if max_seen {
                    LEFT_POWERED
                } else {
                    LEFT_UNPOWERED
                };
                assert!(has(&shown, advice), "{what}: {shown:?}");
            }
        }
    }
}
