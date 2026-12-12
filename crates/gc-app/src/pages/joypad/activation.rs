//! L'attivazione del joypad per il volo, comune alla scheda «Volo» della pagina Joypad
//! (`flight::FlightTab`) e al pulsante rapido della Schermata di volo
//! (`volo::actions`, riga dell'attivazione): che cosa il pulsante offre adesso (`offer`), e
//! gli intenti che manda (`Activator`). Le regole sono quelle del runtime: gli intenti
//! sono gli stessi dei pulsanti «Attiva il joypad» e «Disattiva»
//! (`Intent::Activate(Activation::Flight, …)`, `Intent::Deactivate`), i motivi sono quelli
//! che il runtime pubblica (`PilotStatus::activate_blocker`, `deactivate_blocker`,
//! `flight_blockers`), l'effetto da confermare è `PilotStatus::activate_effect`. Qui niente
//! si decide da sé: si mostra e si manda.
//!
//! Il passaggio da un'attivazione all'altra (dalla prova al banco al volo, o dal volo alla
//! prova da «Inizia la prova» della scheda Prova al banco) è «Disattiva» e poi l'attivazione
//! nuova. Il secondo passo parte solo se chi l'ha chiesto ha **visto**, giro dopo giro senza
//! buchi, il joypad passare a spento entro `SWITCH_WAIT` dal clic. Scaduto il tempo, o con un
//! giro saltato (la pagina lasciata, la finestra ridotta a icona), il passaggio si lascia
//! cadere e lo si dice («Passaggio fermato: …»): un'attivazione non parte mai lontano dal
//! clic né senza un gesto.

use gc_core::pilot::runtime::PilotStatus;
use gc_core::pilot::safety::ArmedEntry;
use gc_core::pilot::{Activation, Intent};

/// Quanto si aspetta (secondi del tempo del giro), dal clic del passaggio, di vedere il
/// joypad spento dopo «Disattiva»; oltre, il passaggio si lascia.
pub(crate) const SWITCH_WAIT: f64 = 3.0;
/// Dopo un intento d'attivazione o di disattivazione mandato, un'altra pressione dello
/// stesso pulsante non manda niente finché lo stato del pilota non dice l'attivazione
/// cambiata, al più per tanto (secondi del tempo del giro): un doppio clic manda un
/// intento solo.
pub(crate) const HOLD_FOR: f64 = 1.0;

/// L'inizio della riga del passaggio lasciato a metà.
pub(crate) const SWITCH_STOPPED: &str = "Passaggio fermato";
/// Il perché del passaggio lasciato: il joypad non si è spento in tempo.
pub(crate) const SWITCH_TIMED_OUT: &str = "il joypad non si è spento entro 3 s da «Disattiva»";
/// Il perché del passaggio lasciato: la pagina non è stata a schermo fino alla fine.
pub(crate) const SWITCH_LEFT: &str = "la pagina è stata lasciata prima della fine";
/// Il perché del passaggio lasciato: un'altra attivazione è arrivata nel frattempo.
pub(crate) const SWITCH_OTHER: &str = "il joypad è stato attivato in un altro modo";

/// Il perché del passaggio lasciato nella Schermata di volo: l'attivazione per il volo ha un
/// effetto da confermare, e la domanda è nella pagina Joypad.
pub(crate) const SWITCH_CONFIRM: &str =
    "la scheda è armata o di stato ignoto, l'attivazione si conferma nella pagina Joypad";

/// Il perché del passaggio lasciato con meno parole, per una riga stretta; `None` per i
/// motivi del runtime, che non hanno una forma corta.
pub(crate) fn stop_short(why: &str) -> Option<&'static str> {
    match why {
        w if w == SWITCH_TIMED_OUT => Some("non spento entro 3 s"),
        w if w == SWITCH_LEFT => Some("pagina lasciata"),
        w if w == SWITCH_OTHER => Some("attivato in un altro modo"),
        w if w == SWITCH_CONFIRM => Some("da confermare nella pagina Joypad"),
        _ => None,
    }
}

/// Il pulsante premuto, per la trattenuta del doppio clic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Press {
    Activate,
    Deactivate,
    Switch,
}

/// Quello che il pulsante dell'attivazione per il volo offre adesso.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Offer {
    /// Il joypad non è attivato: «Attiva il joypad», spento con il motivo del runtime;
    /// con un effetto (scheda armata o d'armamento ignoto) il clic va confermato.
    Activate {
        blocker: Option<String>,
        effect: Option<ArmedEntry>,
    },
    /// Attivato per la prova al banco: «Passa all'attivazione per il volo», spento con il
    /// motivo (`switch_blocker`).
    Switch { blocker: Option<String> },
}

/// Che cosa offre il pulsante dell'attivazione per il volo; `None` con il joypad già
/// attivato per il volo.
pub(crate) fn offer(s: &PilotStatus) -> Option<Offer> {
    match s.activation {
        Some(Activation::Flight) => None,
        Some(Activation::Bench) => Some(Offer::Switch {
            blocker: switch_blocker(s, Activation::Flight),
        }),
        None => Some(Offer::Activate {
            blocker: s.activate_blocker.clone(),
            effect: s.activate_effect.filter(|_| s.activate_blocker.is_none()),
        }),
    }
}

/// Perché il passaggio all'attivazione `to` adesso non si fa: prima «Disattiva» (il suo
/// motivo, per esempio da armati), poi il primo blocco dell'attivazione `to`, che il runtime
/// pubblica anche mentre il joypad è attivato nell'altro modo.
pub(crate) fn switch_blocker(s: &PilotStatus, to: Activation) -> Option<String> {
    if let Some(w) = s.deactivate_blocker.as_deref() {
        return Some(format!("Il passaggio comincia da «Disattiva»: {w}"));
    }
    match to {
        Activation::Flight => s
            .flight_blockers
            .first()
            .map(|b| format!("Non si attiva per il volo: {b}")),
        Activation::Bench => s
            .bench_blockers
            .first()
            .map(|b| format!("Non si attiva per la prova: {b}")),
    }
}

/// L'altra attivazione: quella da cui parte il passaggio verso `to`.
fn other(to: Activation) -> Activation {
    match to {
        Activation::Flight => Activation::Bench,
        Activation::Bench => Activation::Flight,
    }
}

/// Il passaggio in corso: l'attivazione d'arrivo, l'ora del clic e il giro dell'ultima volta
/// che lo si è seguito.
#[derive(Debug, Clone, Copy)]
struct Switching {
    to: Activation,
    at: f64,
    frame: u64,
}

/// Gli intenti dell'attivazione, con la trattenuta del doppio clic e il passaggio da
/// un'attivazione all'altra. Ogni pagina che ha il pulsante ne tiene uno e chiama
/// `step` a ogni suo giro, prima del disegno.
#[derive(Debug, Default)]
pub(crate) struct Activator {
    /// L'ultima pressione che ha mandato, con l'attivazione di allora e l'ora del giro.
    hold: Option<(Press, Option<Activation>, f64)>,
    switch: Option<Switching>,
    /// Il passaggio lasciato a metà: il perché, con l'attivazione di quando si è fermato;
    /// sparisce quando l'attivazione cambia o alla prossima pressione.
    stopped: Option<(String, Option<Activation>)>,
}

/// Che cosa vuole il passo di un giro da chi lo chiama.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Step {
    Nothing,
    /// Il passaggio è arrivato al secondo passo, che ha questo effetto da confermare: la
    /// pagina apre la sua domanda, o se non la ha lo dice con `stop`.
    Confirm(ArmedEntry),
}

impl Activator {
    /// Il lavoro di un giro: `now` è l'ora del giro, `frame` il suo numero
    /// (`Context::cumulative_frame_nr`). Lascia la trattenuta scaduta e porta avanti il
    /// passaggio: con il joypad visto spento, senza blocchi né effetto, manda
    /// l'attivazione d'arrivo.
    pub(crate) fn step(
        &mut self,
        s: &PilotStatus,
        now: f64,
        frame: u64,
        sink: &mut dyn FnMut(Intent),
    ) -> Step {
        if self
            .hold
            .is_some_and(|(_, before, at)| s.activation != before || now >= at + HOLD_FOR)
        {
            self.hold = None;
        }
        if self
            .stopped
            .as_ref()
            .is_some_and(|(_, at)| *at != s.activation)
        {
            self.stopped = None;
        }
        let Some(sw) = self.switch else {
            return Step::Nothing;
        };
        // Prima la scadenza e il giro saltato, sempre: il secondo passo non parte mai
        // lontano dal clic, né dopo un tratto in cui il passaggio non si è visto.
        if frame > sw.frame.saturating_add(1) {
            return self.stop(SWITCH_LEFT.into(), s);
        }
        if now >= sw.at + SWITCH_WAIT {
            return self.stop(SWITCH_TIMED_OUT.into(), s);
        }
        let (blocker, effect) = match sw.to {
            Activation::Flight => (&s.activate_blocker, s.activate_effect),
            Activation::Bench => (&s.bench_activate_blocker, s.bench_activate_effect),
        };
        match s.activation {
            Some(a) if a == other(sw.to) => {
                self.switch = Some(Switching { frame, ..sw });
                Step::Nothing
            }
            Some(_) => self.stop(SWITCH_OTHER.into(), s),
            None => {
                if let Some(why) = blocker.clone() {
                    return self.stop(why, s);
                }
                self.switch = None;
                match effect {
                    Some(effect) => Step::Confirm(effect),
                    None => {
                        self.hold = None;
                        self.press(Press::Activate, s, now, Intent::Activate(sw.to, None), sink);
                        Step::Nothing
                    }
                }
            }
        }
    }

    /// Lascia il passaggio e lo dice con `why`.
    pub(crate) fn stop(&mut self, why: String, s: &PilotStatus) -> Step {
        self.switch = None;
        self.stopped = Some((why, s.activation));
        Step::Nothing
    }

    /// Il perché del passaggio lasciato a metà, se c'è.
    pub(crate) fn stopped_why(&self) -> Option<String> {
        self.stopped.as_ref().map(|(why, _)| why.clone())
    }

    /// La riga del passaggio lasciato a metà, se c'è.
    pub(crate) fn stopped(&self) -> Option<String> {
        self.stopped
            .as_ref()
            .map(|(why, _)| format!("{SWITCH_STOPPED}: {why}"))
    }

    /// Un passaggio è in corso (le prove).
    #[cfg(test)]
    pub(crate) fn switching(&self) -> bool {
        self.switch.is_some()
    }

    /// Un passaggio è in corso, o il suo ultimo passo («Attiva») è appena partito e lo stato
    /// del pilota non dice ancora l'attivazione cambiata (`HOLD_FOR`).
    pub(crate) fn pending(&self) -> bool {
        self.switch.is_some() || self.hold.is_some_and(|(k, _, _)| k == Press::Activate)
    }

    /// Manda `intent` dalla pressione `p`, se una pressione appena mandata dallo stesso
    /// pulsante non lo trattiene (`HOLD_FOR`). «Attiva il joypad» e «Disattiva» premuti a
    /// mano lasciano il passaggio in corso: il gesto nuovo vale più di quello di prima.
    pub(crate) fn press(
        &mut self,
        p: Press,
        s: &PilotStatus,
        now: f64,
        intent: Intent,
        sink: &mut dyn FnMut(Intent),
    ) {
        if p != Press::Switch {
            self.switch = None;
        }
        if self.hold.is_some_and(|(k, _, _)| k == p) {
            return;
        }
        self.stopped = None;
        self.hold = Some((p, s.activation, now));
        sink(intent);
    }

    /// Il passaggio all'attivazione `to` («Passa all'attivazione per il volo», o «Inizia la
    /// prova» con il joypad attivato per il volo): con il joypad attivato nell'altro modo e
    /// senza un passaggio già in corso, manda «Disattiva»; il secondo passo lo fa `step`.
    pub(crate) fn start_switch(
        &mut self,
        s: &PilotStatus,
        to: Activation,
        now: f64,
        frame: u64,
        sink: &mut dyn FnMut(Intent),
    ) {
        if self.switch.is_some() || s.activation != Some(other(to)) {
            return;
        }
        self.switch = Some(Switching { to, at: now, frame });
        self.press(Press::Switch, s, now, Intent::Deactivate, sink);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::banner::tests::quiet;

    fn bench() -> PilotStatus {
        let mut s = quiet();
        s.activation = Some(Activation::Bench);
        s.activate_blocker = Some(gc_core::pilot::safety::ALREADY_ACTIVE.into());
        s.deactivate_blocker = None;
        s
    }

    fn off() -> PilotStatus {
        let mut s = quiet();
        s.activation = None;
        s.activate_blocker = None;
        s.activate_effect = None;
        s
    }

    /// Le uscite di un passo.
    fn run(a: &mut Activator, s: &PilotStatus, now: f64, frame: u64) -> (Step, Vec<Intent>) {
        let mut sent = Vec::new();
        let step = a.step(s, now, frame, &mut |i| sent.push(i));
        (step, sent)
    }

    fn start(a: &mut Activator, s: &PilotStatus, now: f64, frame: u64) -> Vec<Intent> {
        let mut sent = Vec::new();
        a.start_switch(s, Activation::Flight, now, frame, &mut |i| sent.push(i));
        sent
    }

    /// Il passaggio seguito giro per giro: «Disattiva», il joypad visto spento, poi
    /// l'attivazione per il volo, una volta.
    #[test]
    fn the_switch_followed_frame_by_frame_activates_once() {
        let mut a = Activator::default();
        assert_eq!(start(&mut a, &bench(), 0.0, 1), [Intent::Deactivate]);
        assert_eq!(run(&mut a, &bench(), 0.1, 2).1, []);
        assert_eq!(
            run(&mut a, &off(), 0.2, 3).1,
            [Intent::Activate(Activation::Flight, None)]
        );
        assert!(!a.switching());
        assert_eq!(run(&mut a, &off(), 0.3, 4).1, []);
    }

    /// I-1 della revisione: un clic, nessun giro per 10 s, poi il joypad spento: nessun
    /// intento, e il perché. Vista fallire con il passo di prima (la scadenza valeva solo
    /// con il joypad ancora attivato).
    #[test]
    fn a_switch_not_followed_never_activates_later() {
        let mut a = Activator::default();
        start(&mut a, &bench(), 0.0, 1);
        let (_, sent) = run(&mut a, &off(), 10.0, 600);
        assert_eq!(sent, []);
        assert!(!a.switching());
        assert_eq!(
            a.stopped(),
            Some(format!("{SWITCH_STOPPED}: {SWITCH_LEFT}"))
        );
        // Anche seguito giro per giro, oltre `SWITCH_WAIT` il joypad spento non basta.
        let mut a = Activator::default();
        start(&mut a, &bench(), 0.0, 1);
        let mut frame = 1;
        let mut now = 0.0;
        while now < SWITCH_WAIT {
            frame += 1;
            now += 0.5;
            assert_eq!(run(&mut a, &bench(), now, frame).1, []);
        }
        assert_eq!(
            a.stopped(),
            Some(format!("{SWITCH_STOPPED}: {SWITCH_TIMED_OUT}"))
        );
        assert_eq!(run(&mut a, &off(), now + 0.1, frame + 1).1, []);
    }

    /// I-1 della revisione: «Disattiva» rifiutato, la pagina lasciata, poi il joypad spento
    /// altrove: tornando nessun intento.
    #[test]
    fn a_refused_deactivate_then_off_elsewhere_sends_nothing() {
        let mut a = Activator::default();
        start(&mut a, &bench(), 0.0, 1);
        assert_eq!(run(&mut a, &bench(), 0.1, 2).1, []);
        // La pagina non gira (giri 3..9); il joypad si spegne dalla prova al banco.
        assert_eq!(run(&mut a, &off(), 0.4, 10).1, []);
        assert_eq!(run(&mut a, &off(), 0.5, 11).1, []);
        assert!(a.stopped().is_some());
    }

    /// m-5 della revisione: con un blocco per il volo il passaggio è spento con il primo
    /// blocco; fermato dopo «Disattiva» lo dice, e la riga sparisce quando l'attivazione
    /// cambia.
    #[test]
    fn the_switch_says_its_blocker_and_why_it_stopped() {
        let mut s = bench();
        s.flight_blockers = vec!["Joypad vivo: Nessun joypad".into()];
        assert_eq!(
            offer(&s),
            Some(Offer::Switch {
                blocker: Some("Non si attiva per il volo: Joypad vivo: Nessun joypad".into())
            })
        );
        s.deactivate_blocker = Some(gc_core::pilot::safety::DEACTIVATE_ARMED.into());
        assert!(matches!(
            offer(&s),
            Some(Offer::Switch { blocker: Some(b) }) if b.contains("Disattiva")
        ));
        let mut a = Activator::default();
        start(&mut a, &bench(), 0.0, 1);
        let mut blocked = off();
        blocked.activate_blocker = Some("Joypad vivo: Nessun joypad".into());
        assert_eq!(run(&mut a, &blocked, 0.1, 2).1, []);
        assert_eq!(
            a.stopped(),
            Some(format!("{SWITCH_STOPPED}: Joypad vivo: Nessun joypad"))
        );
        run(&mut a, &bench(), 0.2, 3);
        assert_eq!(a.stopped(), None, "l'attivazione è cambiata");
    }

    /// L'offerta nei tre stati: non attivato (con blocco ed effetto), prova al banco, volo.
    #[test]
    fn the_offer_follows_the_activation() {
        let mut s = off();
        assert_eq!(
            offer(&s),
            Some(Offer::Activate {
                blocker: None,
                effect: None
            })
        );
        s.activate_blocker = Some("x".into());
        s.activate_effect = Some(crate::pages::joypad::flight::tests::EFFECT);
        assert_eq!(
            offer(&s),
            Some(Offer::Activate {
                blocker: Some("x".into()),
                effect: None
            })
        );
        s.activate_blocker = None;
        assert_eq!(
            offer(&s),
            Some(Offer::Activate {
                blocker: None,
                effect: Some(crate::pages::joypad::flight::tests::EFFECT)
            })
        );
        assert_eq!(offer(&bench()), Some(Offer::Switch { blocker: None }));
        let mut flying = off();
        flying.activation = Some(Activation::Flight);
        assert_eq!(offer(&flying), None);
    }

    /// Un «Disattiva» a mano non porta mai a un'attivazione, nemmeno premuto dopo il
    /// passaggio con il suo «Disattiva» rifiutato e con la pagina seguita giro per giro (il
    /// caso del simulatore della revisione, I-1): il gesto nuovo lascia il passaggio.
    #[test]
    fn a_manual_deactivate_never_reactivates() {
        let mut a = Activator::default();
        let mut sent = start(&mut a, &bench(), 0.0, 1);
        sent.extend(run(&mut a, &bench(), 0.05, 2).1);
        a.press(
            Press::Deactivate,
            &bench(),
            0.1,
            Intent::Deactivate,
            &mut |i| sent.push(i),
        );
        for k in 0u32..100 {
            let (_, out) = run(&mut a, &off(), 0.2 + 0.01 * f64::from(k), 3 + u64::from(k));
            sent.extend(out);
        }
        assert_eq!(sent, [Intent::Deactivate, Intent::Deactivate]);
    }
}
