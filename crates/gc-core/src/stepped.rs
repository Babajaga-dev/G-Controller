//! Gancio dei test: la GCS e il veicolo finto collegati in memoria e fatti girare a
//! passi sulla stessa ora (`Gcs::stepped`, `FakeVehicle::stepped`), senza thread. Le
//! prove che guidano anche il pilota o l'interfaccia fanno andare quest'ora con la loro.

use std::time::{Duration, Instant};

use crate::link::{Gcs, LinkStepper};
use crate::sim::{FakeVehicle, SimStepper};
use crate::transport::memory_pair;

/// Il passo dell'ora: quello delle letture del joypad (`pilot::READ_PERIOD`), così fra
/// due giri del pilota o dell'interfaccia la scheda e la GCS si parlano più volte, come
/// in tempo vero.
pub const NET_STEP: Duration = crate::pilot::READ_PERIOD;

/// Il worker e il finto a passi, con la loro ora, che non torna mai indietro.
pub struct SteppedNet {
    link: LinkStepper,
    sim: SimStepper,
    now: Instant,
}

impl SteppedNet {
    /// La GCS collegata al finto con i parametri `params` (e `setup` chiamata prima che
    /// parta, come `FakeVehicle::with_setup`), all'ora `now`. Con `simulator` il
    /// collegamento è al simulatore (`LinkStats::simulator`).
    pub fn start(
        params: Vec<(String, f32)>,
        setup: impl FnOnce(&FakeVehicle),
        simulator: bool,
        now: Instant,
    ) -> (Gcs, FakeVehicle, SteppedNet) {
        let (ours, theirs) = memory_pair();
        let (vehicle, sim) = FakeVehicle::stepped(theirs, params, setup, now);
        let (gcs, link) = Gcs::stepped(ours, Box::new(|| {}), simulator, now);
        (gcs, vehicle, SteppedNet { link, sim, now })
    }

    /// L'ora dell'ultimo passo.
    pub fn now(&self) -> Instant {
        self.now
    }

    /// Passi di `NET_STEP` fino a `end` (niente se `end` è già passata).
    pub fn run_to(&mut self, end: Instant) {
        while self.now < end {
            self.now = (self.now + NET_STEP).min(end);
            self.turn();
        }
    }

    /// Un giro della scheda e uno della GCS all'ora di adesso: quello che è già in coda
    /// parte senza far passare il tempo.
    pub fn turn(&mut self) {
        self.sim.step(self.now);
        self.link.step(self.now);
    }
}
