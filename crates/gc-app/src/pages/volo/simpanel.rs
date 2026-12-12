//! I guasti finti del simulatore (piano del volo, task 16 e 32): le parole e le azioni che
//! la parte del simulatore del riquadro «Azioni di volo» (`actions`) chiede al veicolo
//! finto, e il loro effetto (`apply`). Parlano solo al finto (`FakeVehicle`), mai al
//! collegamento: niente di questo è un messaggio MAVLink. Il decollo e l'atterraggio del
//! simulatore non sono qui: sono i pulsanti del riquadro, gli stessi comandi MAVLink del
//! drone vero. Qui si eseguono anche le richieste della vista di addestramento
//! (`drive_training`, `release_training`).

use std::time::{Duration, Instant};

use gc_core::sim::FakeVehicle;

use super::training;

/// La frase della parte del simulatore.
pub(crate) const NOTE: &str = "Solo il simulatore: qui niente arriva a un drone vero.";
pub(crate) const GPS_LOST: &str = "GPS perso";
pub(crate) const FAILSAFE: &str = "Failsafe";
pub(crate) const BATTERY_LOW: &str = "Batteria bassa";
pub(crate) const EKF_OVER: &str = "EKF oltre la soglia";
pub(crate) const LINK_PAUSE: &str = "Pausa del collegamento 5 s";

/// Quanto dura la pausa del collegamento: il drone continua a volare, solo non si sente.
const PAUSE: Duration = Duration::from_secs(5);
/// La varianza della bussola che l'interruttore dà al finto: sopra `FS_EKF_THRESH`
/// (0,8 nei parametri del finto), finita.
const OVER_VARIANCE: f32 = 0.9;

/// Gli interruttori dei guasti finti: il finto non li dice, la pagina li tiene.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SimToggles {
    pub(crate) gps_lost: bool,
    pub(crate) failsafe: bool,
    pub(crate) battery_low: bool,
    pub(crate) ekf_over: bool,
}

impl SimToggles {
    /// Quanti guasti sono accesi.
    pub(crate) fn count(&self) -> usize {
        [
            self.gps_lost,
            self.failsafe,
            self.battery_low,
            self.ekf_over,
        ]
        .into_iter()
        .filter(|on| *on)
        .count()
    }

    /// Gli interruttori, nell'ordine in cui si mostrano: la parola, lo stato e l'azione
    /// che lo dice al finto.
    pub(crate) fn switches(&mut self) -> [Switch<'_>; 4] {
        [
            (GPS_LOST, &mut self.gps_lost, SimAction::GpsLost),
            (FAILSAFE, &mut self.failsafe, SimAction::Failsafe),
            (BATTERY_LOW, &mut self.battery_low, SimAction::BatteryLow),
            (EKF_OVER, &mut self.ekf_over, SimAction::EkfOver),
        ]
    }
}

/// Quello che la parte del simulatore chiede al finto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SimAction {
    GpsLost(bool),
    Failsafe(bool),
    BatteryLow(bool),
    EkfOver(bool),
    DropLink,
}

/// Un interruttore dei guasti finti: la parola, lo stato e l'azione che lo dice al finto.
pub(crate) type Switch<'a> = (&'static str, &'a mut bool, fn(bool) -> SimAction);

/// Il clic sul pannello a parole, per il registro di debug.
fn words(action: SimAction) -> String {
    let state = |on: bool| if on { "acceso" } else { "spento" };
    match action {
        SimAction::GpsLost(on) => format!("perdita del GPS {}", state(on)),
        SimAction::Failsafe(on) => format!("failsafe {}", state(on)),
        SimAction::BatteryLow(on) => format!("batteria scarica {}", state(on)),
        SimAction::EkfOver(on) => format!("varianza dell'EKF {}", state(on)),
        SimAction::DropLink => format!("caduta del collegamento per {:?}", PAUSE),
    }
}

/// Dà al finto un'azione della parte del simulatore.
pub(crate) fn apply(sim: &FakeVehicle, action: SimAction) {
    if let Some(log) = sim.debug_log() {
        log.event(&format!(
            "clic sul pannello del simulatore: {}",
            words(action)
        ));
    }
    match action {
        SimAction::GpsLost(on) => sim.set_gps_lost(on),
        SimAction::Failsafe(on) => sim.set_failsafe(on),
        SimAction::BatteryLow(on) => sim.set_battery_low(on),
        SimAction::EkfOver(true) => sim.set_ekf_variance(OVER_VARIANCE),
        SimAction::EkfOver(false) => sim.clear_ekf_variance(),
        SimAction::DropLink => sim.drop_link(PAUSE),
    }
}

/// Quello che la vista di addestramento chiede al finto, a ogni quadro in cui si disegna
/// (mai al collegamento: niente di questo è un messaggio MAVLink). La prima volta accende
/// il volo con le levette e dà il mondo dell'esercizio (`set_sticks_flight`, `set_world`:
/// di fabbrica il finto non li ha, e fuori dall'addestramento resta com'era); poi esegue
/// la richiesta del pilota (`Memory::take_pick`): rimette il finto sulla piazzola
/// (`place_on_pad`, rifiutata da armato), dà il mondo del nuovo esercizio nell'ambiente
/// scelto (Campo o Giardino, `world_in`) e il giudizio riparte, nel modo scelto. Se la
/// piazzola è rifiutata la richiesta cade e la prova in corso resta.
pub(crate) fn drive_training(sim: &FakeVehicle, memory: &mut training::Memory, now: Instant) {
    let log = sim.debug_log();
    let say = |text: String| {
        if let Some(log) = &log {
            log.event(&text);
        }
    };
    if !memory.hooked() {
        sim.set_sticks_flight(true);
        sim.set_world(Some(memory.world().clone()));
        memory.set_hooked(true);
        say("addestramento: levette e mondo dell'esercizio accesi".to_string());
    }
    if let Some(pick) = memory.take_pick() {
        let same = pick.id == memory.id() && pick.env == memory.env();
        if sim.place_on_pad() {
            sim.set_world(Some(gc_core::training::world_in(pick.env, pick.id)));
            memory.begin(pick.id, pick.mode, pick.env, now);
            say(format!(
                "{} esercizio {:?}, modo {}, ambiente {}: drone rimesso sulla piazzola",
                if same { "Ricomincia" } else { "nuovo" },
                pick.id,
                pick.mode,
                pick.env.title()
            ));
        } else {
            say(format!(
                "richiesta dell'esercizio {:?} caduta: la piazzola è rifiutata (scheda armata)",
                pick.id
            ));
        }
    }
    if let Some(phase) = memory.phase_change() {
        say(format!("fase dell'ambiente simulato: {phase}"));
    }
}

/// L'addestramento è lasciato (un'altra pagina, la finestra a icona, una scheda vera):
/// spegne le levette e toglie il mondo, solo se li ha accesi questa vista. Il volo a
/// copione torna com'era.
pub(crate) fn release_training(sim: &FakeVehicle, memory: &mut training::Memory) {
    if memory.hooked() {
        sim.set_sticks_flight(false);
        sim.set_world(None);
        memory.set_hooked(false);
    }
}
