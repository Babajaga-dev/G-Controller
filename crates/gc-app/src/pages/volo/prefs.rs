//! Dove la schermata di volo tiene le sue preferenze (`flight::prefs`, task 16): il file
//! nella cartella dei dati dell'utente, accanto a quelli di eframe, letto una volta
//! all'apertura e scritto da un thread suo («gc-prefs»), mai dal thread
//! dell'interfaccia. Quando scrivere lo dice `flight::prefs::Saver`; alla chiusura le
//! preferenze non ancora scritte si scrivono subito.
//!
//! Nelle prove non esiste nessuna strada verso la cartella dell'utente: `Prefs::user`
//! fuori da `cfg(test)` è il file vero, nelle prove solo memoria; le prove del file
//! usano una cartella temporanea (`Prefs::open`).

use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread::JoinHandle;
use std::time::Instant;

use eframe::egui;
use gc_core::flight::prefs::{self, FlightPrefs, Saver, Step};

/// La nota di un file delle preferenze che non si è potuto usare.
pub(crate) const UNREADABLE: &str = "Preferenze della schermata di volo illeggibili: misure \
                                     dei divisori e zoom della mappa ai valori \
                                     iniziali. Il file si riscrive subito con i valori iniziali.";
/// La nota di una scrittura non riuscita.
pub(crate) const NOT_SAVED: &str = "Preferenze della schermata di volo non salvate: il file \
                                    non si è potuto scrivere. Riprovo al prossimo cambio.";

/// Il thread che scrive: riceve le preferenze, scrive sempre le ultime arrivate e
/// risponde con l'esito.
struct Writer {
    tx: Option<Sender<FlightPrefs>>,
    done: Receiver<bool>,
    thread: Option<JoinHandle<()>>,
}

impl Writer {
    fn start(dir: PathBuf, ctx: egui::Context) -> Option<Writer> {
        let (tx, rx) = mpsc::channel::<FlightPrefs>();
        let (done_tx, done) = mpsc::channel();
        let thread = std::thread::Builder::new()
            .name("gc-prefs".into())
            .spawn(move || {
                while let Ok(mut p) = rx.recv() {
                    // Solo le ultime: quelle di mezzo sono già vecchie.
                    while let Ok(next) = rx.try_recv() {
                        p = next;
                    }
                    let ok = prefs::save(&dir, &p).is_ok();
                    if done_tx.send(ok).is_err() {
                        return;
                    }
                    ctx.request_repaint();
                }
            })
            .ok()?;
        Some(Writer {
            tx: Some(tx),
            done,
            thread: Some(thread),
        })
    }

    /// Ferma il thread dopo l'ultima scrittura chiesta.
    fn stop(&mut self) {
        self.tx = None;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Le preferenze della pagina, quelle di adesso e la loro scrittura.
pub(crate) struct Prefs {
    /// Le preferenze di adesso: la pagina le cambia (divisori, zoom, livello).
    pub(crate) current: FlightPrefs,
    saver: Saver,
    /// La cartella del file; `None`: solo memoria.
    dir: Option<PathBuf>,
    writer: Option<Writer>,
    /// Quello da dire una volta: il file illeggibile o una scrittura non riuscita;
    /// sparisce alla prima scrittura riuscita.
    note: Option<&'static str>,
    /// Il file era illeggibile e i valori iniziali non sono ancora stati riscritti: si
    /// riscrivono al primo quadro, senza aspettare un cambio dell'utente.
    repair: bool,
}

impl Prefs {
    /// Le preferenze lette da `dir` (`None`: solo memoria, i valori iniziali).
    pub(crate) fn open(dir: Option<PathBuf>) -> Prefs {
        let dir_is_some = dir.is_some();
        let (current, why) = dir
            .as_deref()
            .map_or((FlightPrefs::default(), None), prefs::load);
        let unreadable = why.is_some();
        Prefs {
            current,
            saver: Saver::new(current),
            dir,
            writer: None,
            note: why.map(|_| UNREADABLE),
            repair: unreadable && dir_is_some,
        }
    }

    /// Le preferenze dell'utente, dalla cartella dei dati di G-Controller
    /// (`%APPDATA%\G-Controller\data`).
    #[cfg(not(test))]
    pub(crate) fn user() -> Prefs {
        Prefs::open(eframe::storage_dir(crate::APP_ID))
    }

    /// Nelle prove: solo memoria, mai la cartella dell'utente.
    #[cfg(test)]
    pub(crate) fn user() -> Prefs {
        Prefs::open(None)
    }

    /// Le preferenze con la nota del file illeggibile, solo memoria (le prove della
    /// fascia).
    #[cfg(test)]
    pub(crate) fn unreadable() -> Prefs {
        let mut p = Prefs::open(None);
        p.note = Some(UNREADABLE);
        p
    }

    /// Quello da dire nella fascia, se c'è.
    pub(crate) fn note(&self) -> Option<&'static str> {
        self.note
    }

    /// Il lavoro di un quadro: legge gli esiti delle scritture e, se è il momento, dà
    /// le preferenze al thread; altrimenti chiede un quadro per quando lo sarà. `busy`
    /// è un trascinamento in corso. Non aspetta mai il disco.
    pub(crate) fn tick(&mut self, ctx: &egui::Context, now: Instant, busy: bool) {
        if let Some(w) = &self.writer {
            while let Ok(ok) = w.done.try_recv() {
                self.note = if ok { None } else { Some(NOT_SAVED) };
            }
        }
        // Il file illeggibile si sostituisce subito con i valori iniziali (una scrittura):
        // la nota sparisce alla sua riuscita, e non ricompare a ogni avvio.
        if std::mem::take(&mut self.repair) {
            self.send(ctx, FlightPrefs::default());
        }
        match self.saver.step(now, self.current, busy) {
            Step::Idle => {}
            Step::Wait(d) => ctx.request_repaint_after(d),
            Step::Write(p) => self.send(ctx, p),
        }
    }

    fn send(&mut self, ctx: &egui::Context, p: FlightPrefs) {
        let Some(dir) = &self.dir else {
            return;
        };
        if self.writer.is_none() {
            self.writer = Writer::start(dir.clone(), ctx.clone());
        }
        let sent = self
            .writer
            .as_ref()
            .and_then(|w| w.tx.as_ref())
            .is_some_and(|tx| tx.send(p).is_ok());
        if !sent {
            self.note = Some(NOT_SAVED);
        }
    }
}

impl Drop for Prefs {
    /// Alla chiusura: il thread finisce le scritture chieste, poi le preferenze non
    /// ancora date si scrivono qui, senza aspettare la quiete.
    fn drop(&mut self) {
        if let Some(w) = &mut self.writer {
            w.stop();
        }
        if let (Some(dir), Some(p)) = (&self.dir, self.saver.pending()) {
            let _ = prefs::save(dir, &p);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate::tiles::fake::TempDir;

    fn moved() -> FlightPrefs {
        FlightPrefs {
            map_w: Some(0.3),
            hud_h: Some(0.45),
            zoom: 12,
            takeoff_alt_m: 4.5,
            training_env: gc_core::training::Environment::Garden,
        }
    }

    /// Le preferenze cambiate si scrivono dal thread dopo la quiete e si rileggono
    /// all'apertura dopo; quelle cambiate e non ancora scritte si scrivono alla
    /// chiusura. Solo nella cartella temporanea della prova.
    #[test]
    fn preferences_are_written_by_their_thread_and_read_back() {
        let dir = TempDir::new("volo-prefs");
        let ctx = egui::Context::default();
        let t0 = Instant::now();
        {
            let mut p = Prefs::open(Some(dir.path().to_path_buf()));
            assert_eq!(p.current, FlightPrefs::default());
            p.current = moved();
            p.tick(&ctx, t0, false);
            p.tick(&ctx, t0 + Duration::from_secs(1), false);
        }
        let again = Prefs::open(Some(dir.path().to_path_buf()));
        assert_eq!(again.current, moved());
        assert_eq!(again.note(), None);
        drop(again);
        {
            let mut p = Prefs::open(Some(dir.path().to_path_buf()));
            p.current.zoom = 9;
            p.tick(&ctx, t0, false);
        }
        let last = Prefs::open(Some(dir.path().to_path_buf()));
        assert_eq!(last.current.zoom, 9);
    }

    /// Un file illeggibile dà i valori iniziali e la nota, una volta: il file si
    /// riscrive subito con i valori iniziali, senza aspettare un cambio dell'utente, e
    /// la prima scrittura riuscita toglie la nota (all'avvio dopo il file è leggibile).
    #[test]
    fn an_unreadable_file_is_said_once() {
        let dir = TempDir::new("volo-prefs");
        std::fs::write(dir.path().join(prefs::FILE), "{guasto").unwrap_or_else(|e| panic!("{e}"));
        let ctx = egui::Context::default();
        let mut p = Prefs::open(Some(dir.path().to_path_buf()));
        assert_eq!(p.current, FlightPrefs::default());
        assert_eq!(p.note(), Some(UNREADABLE));
        // Nessun cambio dell'utente: il primo quadro riscrive il file.
        let deadline = Instant::now() + crate::testkit::WAIT_LIMIT;
        while p.note().is_some() && Instant::now() < deadline {
            p.tick(&ctx, Instant::now(), false);
            std::thread::yield_now();
        }
        assert_eq!(p.note(), None);
        drop(p);
        let again = Prefs::open(Some(dir.path().to_path_buf()));
        assert_eq!(again.current, FlightPrefs::default());
        assert_eq!(again.note(), None, "il file riscritto si legge");
    }

    /// Una scrittura chiesta dall'utente toglie la nota come una riparazione.
    #[test]
    fn a_change_also_clears_the_note() {
        let dir = TempDir::new("volo-prefs");
        std::fs::write(dir.path().join(prefs::FILE), "{guasto").unwrap_or_else(|e| panic!("{e}"));
        let ctx = egui::Context::default();
        let mut p = Prefs::open(Some(dir.path().to_path_buf()));
        let t0 = Instant::now();
        p.current = moved();
        p.tick(&ctx, t0, false);
        p.tick(&ctx, t0 + Duration::from_secs(1), false);
        let deadline = Instant::now() + crate::testkit::WAIT_LIMIT;
        while p.note().is_some() && Instant::now() < deadline {
            p.tick(&ctx, Instant::now(), false);
            std::thread::yield_now();
        }
        assert_eq!(p.note(), None);
        drop(p);
        assert_eq!(Prefs::open(Some(dir.path().to_path_buf())).current, moved());
    }
}
