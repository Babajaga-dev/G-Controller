//! La media di una lettura della scheda, che riparte quando cambia ciò che la
//! rende: una lettura fatta con i moltiplicatori di prima non vale più per
//! tarare quelli di adesso.

use std::time::Instant;

use gc_core::calc::battery::{AverageError, Averager, Mean, MIN_SAMPLES, WINDOW};

/// Una lettura (tensione o corrente) con la sua media di 5 s.
#[derive(Debug, Clone)]
pub struct Feed {
    avg: Averager,
    /// I parametri con cui la scheda produce questa lettura, come letti
    /// l'ultima volta (a bit, così un NaN non sembra cambiare a ogni giro).
    basis: Option<Vec<Option<u32>>>,
    /// I messaggi non più nuovi di questo istante sono di prima del cambio:
    /// la media non li riprende.
    floor: Option<Instant>,
}

impl Default for Feed {
    fn default() -> Feed {
        Feed {
            avg: Averager::new(WINDOW, MIN_SAMPLES),
            basis: None,
            floor: None,
        }
    }
}

impl Feed {
    /// Un giro della pagina: `basis` sono i parametri che rendono la lettura
    /// (`None` = non letto) e `sample` l'ultimo messaggio della scheda
    /// (`Battery::volt_sample` o `current_sample`, mai un valore con un
    /// istante inventato; `None` se la lettura manca). Dà `true` se la media è
    /// ripartita perché `basis` è cambiata.
    pub fn step(
        &mut self,
        basis: &[Option<f32>],
        now: Instant,
        sample: Option<(Instant, f32)>,
    ) -> bool {
        let bits: Vec<Option<u32>> = basis.iter().map(|v| v.map(f32::to_bits)).collect();
        let reset = self.basis.as_ref().is_some_and(|b| *b != bits);
        if reset {
            self.avg = Averager::new(WINDOW, MIN_SAMPLES);
            self.floor = Some(now);
        }
        if reset || self.basis.is_none() {
            self.basis = Some(bits);
        }
        match sample {
            None => self.avg.push(None),
            Some((at, v)) => {
                if self.floor.is_none_or(|floor| at > floor) {
                    self.avg.push(Some((at, v)));
                }
            }
        }
        reset
    }

    pub fn mean(&self, now: Instant) -> Result<Mean, AverageError> {
        self.avg.mean(now)
    }
}
