//! Col simulatore interno il joypad scelto si attiva per il volo da solo (decisione del
//! proprietario, 08/12/2026): lo stesso `Intent::Activate(Activation::Flight, None)` del
//! pulsante «Attiva il joypad», con gli stessi blocchi del runtime. Qui c'è solo il «quando»;
//! il «se si può» resta del runtime, che pubblica i blocchi e rifiuta da sé.
//!
//! Regole, tutte sui fatti pubblicati:
//! - solo col collegamento al simulatore interno dell'app (`ConnPanel::simulating`) e con il
//!   runtime che lo vede (`PilotStatus::on_simulator`); con la scheda vera nulla cambia;
//! - solo con un joypad scelto, la scheda letta disarmata (mai armata né d'armamento ignoto),
//!   nessun blocco d'attivazione (`activate_blocker`) e nessun effetto dell'attivazione
//!   (`activate_effect`, che c'è solo con la scheda armata o ignota);
//! - una volta per collegamento e per joypad: un'attivazione già in corso (per il volo o per
//!   la prova al banco, fatta dall'utente) consuma la volta, così chi disattiva a mano o
//!   lavora al banco non si vede riattivare in ciclo; la volta di ogni joypad si ricorda per
//!   tutto il collegamento, anche passando a un altro joypad e tornando;
//! - non manda mai armamento, disarmo o altri comandi, e non tocca i comandi d'emergenza.

use std::collections::BTreeSet;

use gc_core::pilot::runtime::PilotStatus;
use gc_core::pilot::{Activation, Intent};

/// Lo stato dell'attivazione automatica col simulatore.
#[derive(Debug, Default)]
pub(crate) struct SimFlight {
    /// I joypad (GUID) per cui la volta di questo collegamento è già usata.
    used_for: BTreeSet<String>,
}

impl SimFlight {
    /// L'intento da mandare a questo giro, se c'è: `on_sim_link` dice se il collegamento è
    /// il simulatore interno, `selected` il joypad scelto, `s` lo stato del pilota.
    pub(crate) fn decide(
        &mut self,
        on_sim_link: bool,
        selected: Option<&str>,
        s: &PilotStatus,
    ) -> Option<Intent> {
        if !on_sim_link {
            // Fine del collegamento al simulatore: il prossimo ha la sua volta.
            self.used_for.clear();
            return None;
        }
        let guid = selected?;
        if self.used_for.contains(guid) {
            return None;
        }
        if s.activation.is_some() {
            // Attivato già (dall'utente, al banco o per il volo): la volta è usata.
            self.used_for.insert(guid.to_owned());
            return None;
        }
        let free = s.on_simulator
            && s.armed == Some(false)
            && s.activate_blocker.is_none()
            && s.activate_effect.is_none();
        if !free {
            return None;
        }
        self.used_for.insert(guid.to_owned());
        Some(Intent::Activate(Activation::Flight, None))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PAD: &str = "030000005e040000130b000011050000";
    const OTHER: &str = "030000005e040000e002000000007801";

    /// Il simulatore pronto: disarmato, senza blocchi né effetto, non attivato.
    fn free() -> PilotStatus {
        let mut s = crate::banner::tests::quiet();
        s.on_simulator = true;
        s.armed = Some(false);
        s.activate_blocker = None;
        s.activate_effect = None;
        s.activation = None;
        s
    }

    const FLIGHT: Intent = Intent::Activate(Activation::Flight, None);

    #[test]
    fn it_activates_once_on_the_simulator_with_the_runtime_free() {
        let mut a = SimFlight::default();
        let s = free();
        assert_eq!(a.decide(true, Some(PAD), &s), Some(FLIGHT));
        // Una volta sola, anche se il runtime non l'ha ancora fatta.
        assert_eq!(a.decide(true, Some(PAD), &s), None);
    }

    #[test]
    fn never_with_the_real_board_or_without_a_pad() {
        let mut a = SimFlight::default();
        let s = free();
        assert_eq!(a.decide(false, Some(PAD), &s), None);
        assert_eq!(a.decide(true, None, &s), None);
        let mut real = free();
        real.on_simulator = false;
        assert_eq!(a.decide(true, Some(PAD), &real), None);
    }

    #[test]
    fn never_armed_unknown_blocked_or_with_an_effect() {
        let mut a = SimFlight::default();
        for (what, s) in [
            ("armata", {
                let mut s = free();
                s.armed = Some(true);
                s
            }),
            ("ignota", {
                let mut s = free();
                s.armed = None;
                s
            }),
            ("bloccata", {
                let mut s = free();
                s.activate_blocker = Some("Joypad vivo: Nessun joypad".into());
                s
            }),
            ("con un effetto", {
                let mut s = free();
                s.activate_effect = Some(gc_core::pilot::safety::ArmedEntry {
                    loiter: true,
                    fallback: gc_core::pilot::safety::FallbackKind::Rtl,
                });
                s
            }),
        ] {
            assert_eq!(a.decide(true, Some(PAD), &s), None, "{what}");
        }
        // Tolto il motivo, parte: aspettare non consuma la volta.
        assert_eq!(a.decide(true, Some(PAD), &free()), Some(FLIGHT));
    }

    #[test]
    fn a_manual_activation_or_deactivation_is_never_undone() {
        // L'utente attiva per la prova al banco: la volta è usata, e dopo «Disattiva» niente.
        let mut a = SimFlight::default();
        let mut bench = free();
        bench.activation = Some(Activation::Bench);
        assert_eq!(a.decide(true, Some(PAD), &bench), None);
        assert_eq!(a.decide(true, Some(PAD), &free()), None);
        // Attivato da solo e poi disattivato a mano: non si riattiva.
        let mut a = SimFlight::default();
        assert_eq!(a.decide(true, Some(PAD), &free()), Some(FLIGHT));
        let mut on = free();
        on.activation = Some(Activation::Flight);
        assert_eq!(a.decide(true, Some(PAD), &on), None);
        for _ in 0..10 {
            assert_eq!(a.decide(true, Some(PAD), &free()), None);
        }
    }

    #[test]
    fn a_new_pad_choice_or_a_new_connection_has_its_own_turn() {
        let mut a = SimFlight::default();
        assert_eq!(a.decide(true, Some(PAD), &free()), Some(FLIGHT));
        assert_eq!(a.decide(true, Some(OTHER), &free()), Some(FLIGHT));
        assert_eq!(a.decide(true, Some(OTHER), &free()), None);
        // m-6 della revisione: tornando al primo joypad, disattivato a mano, niente (vista
        // fallire: si ricordava solo l'ultimo).
        assert_eq!(a.decide(true, Some(PAD), &free()), None);
        // Scollegato e ricollegato: una volta nuova.
        assert_eq!(a.decide(false, Some(OTHER), &free()), None);
        assert_eq!(a.decide(true, Some(OTHER), &free()), Some(FLIGHT));
    }
}
