//! Il joypad scelto ricordato fra un avvio e l'altro: il GUID dell'ultimo joypad che
//! l'utente ha scelto nel menu sta nel file `flight::prefs::PAD_FILE`, accanto alle altre
//! preferenze (`%APPDATA%\G-Controller\data`), scritto atomico alla scelta. All'avvio, se
//! quel joypad è collegato si sceglie lui, altrimenti il primo dell'elenco come prima
//! (`first_pick`). Ricordarlo non lo attiva: l'attivazione resta un gesto dell'utente con
//! le regole del runtime.
//!
//! Si ricorda solo una scelta dell'utente nel menu dei joypad, che arriva come evento
//! (`chosen`, da `Handoff::PadChosen`): anche scegliere apposta il joypad già scelto lo
//! ricorda. La scelta automatica dell'avvio non sostituisce il ricordato, «Nessuno» non lo
//! cancella, e il joypad finto (`FAKE_GUID`) non si ricorda mai. Con `--sim` il ricordo si
//! legge e non si scrive, come l'archivio dei joypad (decisione 17): il simulatore non
//! cambia la scelta del joypad vero.
//!
//! Un file che non si legge, o una scelta che non si scrive, lo dice la nota (`note`),
//! accanto al menu dei joypad della pagina Joypad → Volo; la nota sparisce alla prima
//! scrittura riuscita. All'avvio con il file illeggibile si sceglie il primo, come prima.
//!
//! Nelle prove non esiste nessuna strada verso la cartella dell'utente: `PadMemory::user`
//! nelle prove è solo memoria; le prove del file usano una cartella temporanea
//! (`PadMemory::open`).

use std::path::PathBuf;

use gc_core::flight::prefs;
use gc_core::pilot::fake::FAKE_GUID;
use gc_core::pilot::PadInfo;

use super::first_pick;

/// La nota del file del joypad ricordato che non si legge.
pub(crate) const UNREADABLE_PAD: &str =
    "Il file del joypad ricordato non si legge: all'avvio si è scelto il primo collegato";
/// La nota di una scelta che non si è potuta scrivere.
pub(crate) const NOT_SAVED_PAD: &str = "Il joypad scelto non si è potuto ricordare: al \
                                        prossimo avvio si sceglierà il primo collegato";

/// Il joypad ricordato, dove si scrive e la nota da dire.
#[derive(Debug)]
pub(crate) struct PadMemory {
    /// La cartella del file; `None`: solo memoria.
    dir: Option<PathBuf>,
    /// Si scrive (falso con `--sim`: si legge soltanto).
    write: bool,
    /// Il GUID ricordato.
    remembered: Option<String>,
    /// Il file illeggibile o la scrittura non riuscita.
    note: Option<&'static str>,
}

impl PadMemory {
    /// Il ricordo letto da `dir` (`None`: solo memoria, nessun ricordo); `write` falso: non
    /// si scrive mai.
    pub(crate) fn open(dir: Option<PathBuf>, write: bool) -> PadMemory {
        let (remembered, why) = dir.as_deref().map_or((None, None), prefs::load_chosen_pad);
        PadMemory {
            dir,
            write,
            remembered,
            note: why.map(|_| UNREADABLE_PAD),
        }
    }

    /// Il ricordo dell'utente, nella cartella dei dati di G-Controller; con `--sim` (`sim`)
    /// in sola lettura.
    #[cfg(not(test))]
    pub(crate) fn user(sim: bool) -> PadMemory {
        PadMemory::open(eframe::storage_dir(crate::APP_ID), !sim)
    }

    /// Nelle prove: solo memoria, mai la cartella dell'utente.
    #[cfg(test)]
    pub(crate) fn user(sim: bool) -> PadMemory {
        PadMemory::open(None, !sim)
    }

    /// Il joypad da scegliere all'avvio, senza una scelta (`selected`): il ricordato se è
    /// fra i collegati `pads`, altrimenti il primo; `None` con una scelta già fatta o
    /// senza joypad.
    pub(crate) fn pick(&self, selected: Option<&str>, pads: &[PadInfo]) -> Option<String> {
        if selected.is_some() {
            return None;
        }
        let remembered = self.remembered.as_deref().and_then(|g| {
            pads.iter()
                .find(|p| p.guid.eq_ignore_ascii_case(g))
                .map(|p| p.guid.clone())
        });
        remembered.or_else(|| first_pick(None, pads))
    }

    /// L'utente ha scelto il joypad `guid` nel menu (anche quello già scelto): si ricorda
    /// e si scrive subito (un file piccolo). Il joypad finto non si ricorda; con `--sim`
    /// non si scrive.
    pub(crate) fn chosen(&mut self, guid: &str) {
        if guid.eq_ignore_ascii_case(FAKE_GUID) {
            return;
        }
        if self.remembered.as_deref() == Some(guid) && self.note.is_none() {
            return;
        }
        self.remembered = Some(guid.to_owned());
        if let (Some(dir), true) = (&self.dir, self.write) {
            self.note = match prefs::save_chosen_pad(dir, guid) {
                Ok(()) => None,
                Err(_) => Some(NOT_SAVED_PAD),
            };
        }
    }

    /// La nota da dire accanto al menu dei joypad, se c'è.
    pub(crate) fn note(&self) -> Option<&'static str> {
        self.note
    }

    /// Il GUID ricordato (le prove).
    #[cfg(test)]
    pub(crate) fn remembered(&self) -> Option<&str> {
        self.remembered.as_deref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tiles::fake::TempDir;

    fn pad(guid: &str) -> PadInfo {
        PadInfo {
            guid: guid.into(),
            name: "Joypad".into(),
            style: gc_core::pilot::PadStyle::Xbox,
            bus: gc_core::pilot::PadBus::Wired,
            sensors: false,
            sdl_mapping: String::new(),
        }
    }

    /// La scelta dell'utente si scrive e il prossimo avvio la rilegge e la sceglie se è
    /// collegata; scegliere apposta il joypad già scelto lo ricorda (m2-9). Solo nella
    /// cartella temporanea della prova.
    #[test]
    fn the_chosen_pad_is_remembered_across_starts() {
        let dir = TempDir::new("joypad-ricordato");
        let pads = [pad("a"), pad("b")];
        {
            let mut m = PadMemory::open(Some(dir.path().to_path_buf()), true);
            assert_eq!(
                m.pick(None, &pads).as_deref(),
                Some("a"),
                "senza ricordo il primo"
            );
            assert_eq!(m.remembered(), None, "la scelta automatica non si ricorda");
            m.chosen("b");
            assert_eq!(m.note(), None);
        }
        let mut m = PadMemory::open(Some(dir.path().to_path_buf()), true);
        assert_eq!(m.remembered(), Some("b"));
        assert_eq!(m.pick(None, &pads).as_deref(), Some("b"));
        assert_eq!(m.pick(Some("a"), &pads), None, "una scelta c'è già");
        // Il ricordato «z» non c'è, si sceglie «a»; l'utente sceglie «a» apposta.
        m.chosen("z");
        let mut m = PadMemory::open(Some(dir.path().to_path_buf()), true);
        assert_eq!(m.pick(None, &pads).as_deref(), Some("a"));
        m.chosen("a");
        let m = PadMemory::open(Some(dir.path().to_path_buf()), true);
        assert_eq!(m.remembered(), Some("a"), "la scelta apposta si ricorda");
    }

    /// Il ricordato non collegato: si sceglie il primo, e il ricordo resta.
    #[test]
    fn a_remembered_pad_not_connected_falls_back_to_the_first() {
        let dir = TempDir::new("joypad-ricordato");
        prefs::save_chosen_pad(dir.path(), "z").unwrap_or_else(|e| panic!("{e}"));
        let m = PadMemory::open(Some(dir.path().to_path_buf()), true);
        let pads = [pad("a"), pad("b")];
        assert_eq!(m.pick(None, &pads).as_deref(), Some("a"));
        assert_eq!(m.remembered(), Some("z"));
        assert_eq!(m.pick(None, &[]), None, "nessun joypad");
        // Il GUID in maiuscole o minuscole è lo stesso joypad.
        assert_eq!(m.pick(None, &[pad("a"), pad("Z")]).as_deref(), Some("Z"));
    }

    /// m2-5: con `--sim` si legge e non si scrive; il joypad finto non si ricorda mai.
    #[test]
    fn the_simulator_never_changes_the_remembered_pad() {
        let dir = TempDir::new("joypad-ricordato");
        prefs::save_chosen_pad(dir.path(), "vero").unwrap_or_else(|e| panic!("{e}"));
        let mut m = PadMemory::open(Some(dir.path().to_path_buf()), false);
        assert_eq!(m.remembered(), Some("vero"), "con --sim si legge");
        m.chosen("altro");
        let again = PadMemory::open(Some(dir.path().to_path_buf()), true);
        assert_eq!(again.remembered(), Some("vero"), "con --sim non si scrive");
        let mut m = PadMemory::open(Some(dir.path().to_path_buf()), true);
        m.chosen(FAKE_GUID);
        assert_eq!(m.remembered(), Some("vero"), "il finto non si ricorda");
        let again = PadMemory::open(Some(dir.path().to_path_buf()), true);
        assert_eq!(again.remembered(), Some("vero"));
    }

    /// m2-2: il file guasto e la scrittura non riuscita lo dicono; la prima scrittura
    /// riuscita toglie la nota.
    #[test]
    fn an_unreadable_or_unwritten_file_is_said() {
        let dir = TempDir::new("joypad-ricordato");
        std::fs::write(dir.path().join(prefs::PAD_FILE), "{guasto")
            .unwrap_or_else(|e| panic!("{e}"));
        let mut m = PadMemory::open(Some(dir.path().to_path_buf()), true);
        assert_eq!(m.note(), Some(UNREADABLE_PAD));
        assert_eq!(m.pick(None, &[pad("a")]).as_deref(), Some("a"));
        m.chosen("a");
        assert_eq!(m.note(), None, "riscritto");
        // Un file al posto della cartella: la scrittura non riesce.
        let file = dir.path().join("un-file");
        std::fs::write(&file, "x").unwrap_or_else(|e| panic!("{e}"));
        let mut m = PadMemory::open(Some(file), true);
        assert_eq!(m.note(), None);
        m.chosen("b");
        assert_eq!(m.note(), Some(NOT_SAVED_PAD));
        assert_eq!(m.remembered(), Some("b"), "vale fino alla chiusura");
    }
}
