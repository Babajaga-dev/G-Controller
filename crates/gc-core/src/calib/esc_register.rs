//! Registro delle calibrazioni degli ESC: un file JSON nella cartella dei dati
//! dell'utente, con il percorso dato da chi chiama. Tiene ogni calibrazione
//! riuscita ([`EscRecord`]), dalla più vecchia alla più nuova, ciascuna con la
//! sua scheda ([`board_key`]): l'ultima della scheda collegata dice a
//! `calc::motors::esc_need` se serve ricalibrare. Una scheda non vede mai le
//! voci di un'altra, e una voce senza scheda (scritta prima che il registro la
//! tenesse) non è di nessuna: per ogni scheda vale «nessuna calibrazione».
//!
//! La scheda è l'UID di AUTOPILOT_VERSION. Su Linux ArduPilot manda `uid` a 0
//! e in `uid2` i primi 18 caratteri di `/etc/machine-id` (poi
//! `/var/lib/dbus/machine-id`, poi il nome dell'host), unico per installazione
//! (ArduPilot master, `libraries/GCS_MAVLink/GCS_Common.cpp`
//! `GCS_MAVLINK::send_autopilot_version` e `libraries/AP_HAL_Linux/Util.cpp`
//! `Util::get_system_id_unformatted`, riletti dalla revisione 2 del task 25).
//! Limite: una scheda SD clonata porta lo stesso machine-id, e due droni con
//! la stessa SD clonata sono una scheda sola per il registro; una SD
//! riflashata è invece una scheda nuova, e chiede una calibrazione in più.
//!
//! Il file è `{"schema": 1, "records": [...]}`. Un file guasto, troncato, con
//! campi sconosciuti, con una voce non valida o di uno schema diverso si
//! rifiuta tutto, con il motivo: mai letto a metà. [`append`] non sovrascrive
//! mai un file che [`load`] rifiuta, nemmeno di uno schema più recente. Le
//! scritture sono atomiche (`fsutil::write_atomic`: un `.tmp` nella stessa
//! cartella, portato sul disco, poi rinominato). [`load`] toglie gli avanzi dei
//! `.tmp` del registro lasciati da una scrittura interrotta (solo quelli dal
//! nome `<file>.<pid>-<n>.tmp`, come fa l'archivio del joypad).
//!
//! Il registro presume una sola istanza di G-Controller per cartella: con due,
//! vince l'ultima scrittura, e una che legge mentre l'altra scrive le toglie il
//! `.tmp` (quella scrittura fallisce con `Io`, il file di prima resta intatto e
//! riprovare funziona).

use std::fmt;
use std::fs;
use std::io;
use std::path::Path;
use std::sync::atomic::AtomicU64;

use serde::{Deserialize, Serialize};

use crate::calc::motors::EscRecord;
use crate::fsutil;
use crate::link::BoardUid;

/// Versione dello schema del file del registro.
pub const SCHEMA: u64 = 1;

/// Contatore dei file temporanei del registro in questo processo.
static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Il registro letto: le calibrazioni, dalla più vecchia alla più nuova.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct EscRegister {
    records: Vec<EscRecord>,
}

/// Il file come sta sul disco.
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct RegisterFile {
    schema: u64,
    records: Vec<EscRecord>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RegisterError {
    /// Il file non si legge o non si scrive.
    Io(String),
    /// Il file non è un registro valido: guasto, troncato, con campi
    /// sconosciuti o con una voce non valida.
    Corrupt(String),
    /// Il file è di uno schema più recente di [`SCHEMA`]: di una versione più
    /// nuova di G-Controller.
    Future { found: u64 },
    /// La voce da aggiungere non è valida (`EscRecord::check`).
    InvalidRecord(String),
    /// Il registro non si scrive in JSON.
    Encode(String),
}

impl fmt::Display for RegisterError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RegisterError::Io(e) => write!(f, "registro degli ESC: {e}"),
            RegisterError::Corrupt(e) => write!(f, "registro degli ESC non valido: {e}"),
            RegisterError::Future { found } => write!(
                f,
                "registro degli ESC dello schema {found}, più recente di {SCHEMA}: \
                 è di una versione più nuova di G-Controller"
            ),
            RegisterError::InvalidRecord(e) => {
                write!(f, "calibrazione degli ESC non registrabile: {e}")
            }
            RegisterError::Encode(e) => write!(f, "registro degli ESC non scrivibile: {e}"),
        }
    }
}

impl EscRegister {
    pub fn records(&self) -> &[EscRecord] {
        &self.records
    }

    /// L'ultima calibrazione registrata della scheda `board` ([`board_key`]).
    pub fn latest_for(&self, board: &str) -> Option<&EscRecord> {
        self.records
            .iter()
            .rev()
            .find(|r| r.board.as_deref() == Some(board))
    }

    /// Il registro dal testo del file; tutto o niente.
    pub fn from_json(text: &str) -> Result<EscRegister, RegisterError> {
        let value: serde_json::Value = serde_json::from_str(text)
            .map_err(|e| RegisterError::Corrupt(format!("JSON non valido: {e}")))?;
        let schema = match value.get("schema") {
            None => return Err(RegisterError::Corrupt("manca lo schema".to_string())),
            Some(s) => s.as_u64().ok_or_else(|| {
                RegisterError::Corrupt(format!("schema {s} non è un intero positivo"))
            })?,
        };
        if schema > SCHEMA {
            return Err(RegisterError::Future { found: schema });
        }
        if schema != SCHEMA {
            return Err(RegisterError::Corrupt(format!(
                "schema {schema} sconosciuto"
            )));
        }
        let file: RegisterFile =
            serde_json::from_value(value).map_err(|e| RegisterError::Corrupt(e.to_string()))?;
        for (i, r) in file.records.iter().enumerate() {
            r.check()
                .map_err(|e| RegisterError::Corrupt(format!("voce {}: {e}", i + 1)))?;
        }
        Ok(EscRegister {
            records: file.records,
        })
    }

    /// Il testo del file.
    pub fn to_json(&self) -> Result<String, RegisterError> {
        let file = RegisterFile {
            schema: SCHEMA,
            records: self.records.clone(),
        };
        serde_json::to_string_pretty(&file).map_err(|e| RegisterError::Encode(e.to_string()))
    }
}

/// La scheda di una voce del registro: l'UID di AUTOPILOT_VERSION come lo
/// scrive la barra in alto, `uid` in esadecimale se c'è, altrimenti i 18 byte
/// di `uid2`. `None` finché l'UID non è arrivato o se la scheda non ne dà uno:
/// allora il registro non si legge e non si scrive.
pub fn board_key(uid: BoardUid) -> Option<String> {
    match uid {
        BoardUid::Known { uid, .. } if uid != 0 => Some(format!("{uid:016X}")),
        BoardUid::Known { uid2, .. } => Some(uid2.iter().map(|b| format!("{b:02X}")).collect()),
        BoardUid::Unknown | BoardUid::NotReported => None,
    }
}

/// La cartella e il nome del file del registro.
fn split(path: &Path) -> Result<(&Path, &str), RegisterError> {
    let name = path
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| RegisterError::Io(format!("{}: manca il nome del file", path.display())))?;
    let dir = path
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    Ok((dir, name))
}

/// Legge il registro da `path`, dopo aver tolto gli avanzi dei suoi `.tmp`. Un
/// file che non c'è è un registro vuoto; ogni altro problema è un errore, e il
/// registro non si usa.
pub fn load(path: &Path) -> Result<EscRegister, RegisterError> {
    let (dir, name) = split(path)?;
    fsutil::remove_orphan_tmps(dir, |target| target == name);
    match fs::read(path) {
        Ok(bytes) => {
            let text = String::from_utf8(bytes)
                .map_err(|_| RegisterError::Corrupt("il testo non è UTF-8".to_string()))?;
            EscRegister::from_json(&text)
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(EscRegister::default()),
        Err(e) => Err(RegisterError::Io(format!("{}: {e}", path.display()))),
    }
}

/// Aggiunge `record` al registro in `path` e lo riscrive in modo atomico; dà il
/// registro scritto. Rifiuta una voce non valida e un registro che [`load`]
/// rifiuta, che resta com'è.
pub fn append(path: &Path, record: EscRecord) -> Result<EscRegister, RegisterError> {
    record.check().map_err(RegisterError::InvalidRecord)?;
    let mut register = load(path)?;
    register.records.push(record);
    let text = register.to_json()?;
    let (dir, name) = split(path)?;
    fsutil::write_atomic(dir, name, text.as_bytes(), &TMP_COUNTER)
        .map_err(|e| RegisterError::Io(e.to_string()))?;
    Ok(register)
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU32, Ordering};

    use super::*;

    static CONTATORE: AtomicU32 = AtomicU32::new(0);

    /// Cartella di prova sotto `temp_dir`, con il pid e un contatore nel nome;
    /// si toglie alla fine del test.
    struct Cartella(PathBuf);

    impl Cartella {
        fn nuova() -> Cartella {
            let n = CONTATORE.fetch_add(1, Ordering::SeqCst);
            let p = std::env::temp_dir()
                .join(format!("gc-core-esc-register-{}-{n}", std::process::id()));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).expect("cartella di prova");
            Cartella(p)
        }

        fn file(&self) -> PathBuf {
            self.0.join("esc.json")
        }

        fn nomi(&self) -> Vec<String> {
            let mut v: Vec<String> = fs::read_dir(&self.0)
                .expect("lettura della cartella")
                .map(|e| e.expect("voce").file_name().to_string_lossy().into_owned())
                .collect();
            v.sort();
            v
        }
    }

    impl Drop for Cartella {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    /// La scheda delle voci delle prove.
    const SCHEDA: &str = "00000000000000AB";

    fn voce(pwm_type: f32, date: &str) -> EscRecord {
        EscRecord {
            mot_pwm_type: pwm_type,
            rc_speed: 1600.0,
            mot_pwm_min: 1000.0,
            mot_pwm_max: 2000.0,
            date: date.to_string(),
            board: Some(SCHEDA.to_string()),
        }
    }

    /// Una voce di un'altra scheda, e una senza scheda.
    fn voce_di(board: Option<&str>, date: &str) -> EscRecord {
        EscRecord {
            board: board.map(str::to_string),
            ..voce(2.0, date)
        }
    }

    #[test]
    fn a_board_sees_only_its_own_records() {
        let d = Cartella::nuova();
        append(&d.file(), voce(0.0, "2026-11-18")).expect("prima");
        let r = append(&d.file(), voce_di(Some("00000000000000CD"), "2026-12-01")).expect("altra");
        assert_eq!(r.latest_for(SCHEDA), Some(&voce(0.0, "2026-11-18")));
        assert_eq!(
            r.latest_for("00000000000000CD"),
            Some(&voce_di(Some("00000000000000CD"), "2026-12-01"))
        );
        assert_eq!(r.latest_for("00000000000000EF"), None);
    }

    /// Un registro scritto prima che le voci tenessero la scheda: si legge, e
    /// le sue voci non sono di nessuna scheda.
    #[test]
    fn records_without_a_board_belong_to_no_board() {
        let vecchio = concat!(
            r#"{"schema": 1, "records": [{"mot_pwm_type": 2.0, "rc_speed": 1600.0, "#,
            r#""mot_pwm_min": 1000.0, "mot_pwm_max": 2000.0, "date": "2026-12-01"}]}"#
        );
        let r = EscRegister::from_json(vecchio).expect("letto");
        assert_eq!(r.records(), [voce_di(None, "2026-12-01")]);
        assert_eq!(r.latest_for(SCHEDA), None);
        // Riscritto con una voce nuova, la vecchia resta senza scheda.
        let testo = EscRegister {
            records: vec![voce_di(None, "2026-12-01"), voce(2.0, "2026-12-02")],
        }
        .to_json()
        .expect("json");
        let r = EscRegister::from_json(&testo).expect("riletto");
        assert_eq!(r.records()[0].board, None);
        assert_eq!(r.latest_for(SCHEDA), Some(&voce(2.0, "2026-12-02")));
    }

    /// La chiave dall'UID: su Linux `uid` è 0 e la scheda sta in `uid2`.
    #[test]
    fn the_board_key_comes_from_the_uid() {
        let mut uid2 = [0u8; 18];
        uid2[0] = 0x3A;
        uid2[17] = 0x0F;
        assert_eq!(
            board_key(BoardUid::Known { uid: 0, uid2 }).as_deref(),
            Some("3A000000000000000000000000000000000F")
        );
        assert_eq!(
            board_key(BoardUid::Known {
                uid: 0xAB,
                uid2: [0; 18]
            })
            .as_deref(),
            Some(SCHEDA)
        );
        assert_eq!(board_key(BoardUid::Unknown), None);
        assert_eq!(board_key(BoardUid::NotReported), None);
    }

    /// Scrive `testo` nel registro, prova ad aggiungere una voce e controlla
    /// che il file sia rimasto com'era.
    fn rifiutato(testo: &str) -> RegisterError {
        let d = Cartella::nuova();
        fs::write(d.file(), testo).expect("scrittura");
        let letto = load(&d.file()).expect_err("rifiutato");
        let aggiunto = append(&d.file(), voce(2.0, "2026-12-01")).expect_err("rifiutato");
        assert_eq!(letto, aggiunto);
        assert_eq!(fs::read_to_string(d.file()).expect("lettura"), testo);
        assert_eq!(d.nomi(), ["esc.json"], "niente .tmp");
        letto
    }

    #[test]
    fn missing_file_is_an_empty_register() {
        let d = Cartella::nuova();
        let r = load(&d.file()).expect("vuoto");
        assert_eq!(r.latest_for(SCHEDA), None);
        assert!(r.records().is_empty());
    }

    #[test]
    fn append_then_load() {
        let d = Cartella::nuova();
        append(&d.file(), voce(0.0, "2026-11-18")).expect("prima");
        let scritto = append(&d.file(), voce(2.0, "2026-12-01")).expect("seconda");
        let letto = load(&d.file()).expect("lettura");
        assert_eq!(letto, scritto);
        assert_eq!(letto.records().len(), 2);
        assert_eq!(letto.latest_for(SCHEDA), Some(&voce(2.0, "2026-12-01")));
        assert_eq!(d.nomi(), ["esc.json"], "niente .tmp rimasti");
    }

    #[test]
    fn append_creates_the_folder() {
        let d = Cartella::nuova();
        let path = d.0.join("sotto").join("esc.json");
        append(&path, voce(2.0, "2026-12-01")).expect("scritto");
        assert_eq!(load(&path).expect("letto").records().len(), 1);
    }

    #[test]
    fn invalid_record_is_not_appended() {
        let d = Cartella::nuova();
        append(&d.file(), voce(2.0, "2026-12-01")).expect("prima");
        let prima = fs::read_to_string(d.file()).expect("lettura");
        let r = append(&d.file(), voce(2.0, "  "));
        assert!(matches!(&r, Err(RegisterError::InvalidRecord(_))), "{r:?}");
        let mut nan = voce(2.0, "2026-12-01");
        nan.rc_speed = f32::NAN;
        assert!(append(&d.file(), nan).is_err());
        assert_eq!(fs::read_to_string(d.file()).expect("lettura"), prima);
    }

    #[test]
    fn corrupt_files_are_refused_whole() {
        let buono = EscRegister {
            records: vec![voce(0.0, "2026-11-18"), voce(2.0, "2026-12-01")],
        }
        .to_json()
        .expect("json");
        assert!(EscRegister::from_json(&buono).is_ok());
        // Troncato in ogni punto: mai letto a metà.
        for n in 0..buono.trim_end().len() {
            if !buono.is_char_boundary(n) {
                continue;
            }
            let r = EscRegister::from_json(&buono[..n]);
            assert!(matches!(r, Err(RegisterError::Corrupt(_))), "{n}: {r:?}");
        }
        assert!(matches!(rifiutato(""), RegisterError::Corrupt(_)));
        assert!(matches!(
            rifiutato(&buono[..buono.len() / 2]),
            RegisterError::Corrupt(_)
        ));
        // Un campo sconosciuto, nel file o in una voce.
        let extra = buono.replacen("\"schema\"", "\"altro\": 1,\n  \"schema\"", 1);
        assert!(matches!(rifiutato(&extra), RegisterError::Corrupt(_)));
        let extra = buono.replacen("\"date\"", "\"note\": \"x\",\n      \"date\"", 1);
        assert!(matches!(rifiutato(&extra), RegisterError::Corrupt(_)));
        // Una voce non valida guasta tutto il registro.
        let rotta = buono.replacen("2026-12-01", "", 1);
        let e = rifiutato(&rotta);
        assert!(
            matches!(&e, RegisterError::Corrupt(m) if m.contains("voce 2")),
            "{e:?}"
        );
        let rotta = buono.replacen("\"mot_pwm_min\": 1000.0", "\"mot_pwm_min\": 2000.0", 1);
        assert!(matches!(rifiutato(&rotta), RegisterError::Corrupt(_)));
        // Senza schema, con uno schema strano o di tipo sbagliato.
        for testo in [
            "{\"records\": []}",
            "{\"schema\": 0, \"records\": []}",
            "{\"schema\": -1, \"records\": []}",
            "{\"schema\": 1.5, \"records\": []}",
            "{\"schema\": \"1\", \"records\": []}",
            "{\"schema\": 1}",
            "[]",
        ] {
            assert!(
                matches!(rifiutato(testo), RegisterError::Corrupt(_)),
                "{testo}"
            );
        }
        // Non UTF-8.
        let d = Cartella::nuova();
        fs::write(d.file(), [0xff, 0xfe, b'{']).expect("scrittura");
        assert!(matches!(load(&d.file()), Err(RegisterError::Corrupt(_))));
    }

    #[test]
    fn load_removes_only_its_own_orphan_tmps() {
        let d = Cartella::nuova();
        append(&d.file(), voce(2.0, "2026-12-01")).expect("scritto");
        let pid = std::process::id();
        for nome in [
            format!("esc.json.{pid}-7.tmp"),
            "esc.json.1-0.tmp".to_string(),
            "altro.json.1-0.tmp".to_string(),
            "esc.json.x-0.tmp".to_string(),
            "esc.json.tmp".to_string(),
            "note.txt".to_string(),
        ] {
            fs::write(d.0.join(nome), "avanzo").expect("scrittura");
        }
        assert_eq!(load(&d.file()).expect("letto").records().len(), 1);
        assert_eq!(
            d.nomi(),
            [
                "altro.json.1-0.tmp",
                "esc.json",
                "esc.json.tmp",
                "esc.json.x-0.tmp",
                "note.txt"
            ]
        );
    }

    #[test]
    fn errors_read_well() {
        assert_eq!(
            RegisterError::InvalidRecord("data mancante".to_string()).to_string(),
            "calibrazione degli ESC non registrabile: data mancante"
        );
        assert!(RegisterError::Encode("x".to_string())
            .to_string()
            .contains("non scrivibile"));
    }

    #[test]
    fn future_schema_is_refused_and_kept() {
        let futuro = "{\"schema\": 2, \"records\": [], \"nuovo\": true}";
        assert_eq!(rifiutato(futuro), RegisterError::Future { found: 2 });
        assert!(RegisterError::Future { found: 2 }
            .to_string()
            .contains("più recente"));
    }

    #[test]
    fn current_schema_round_trips() {
        let r = EscRegister {
            records: vec![voce(2.0, "2026-12-01")],
        };
        let testo = r.to_json().expect("json");
        assert!(testo.contains("\"schema\": 1"), "{testo}");
        assert_eq!(EscRegister::from_json(&testo), Ok(r));
        let vuoto = EscRegister::from_json("{\"schema\": 1, \"records\": []}").expect("vuoto");
        assert_eq!(vuoto.latest_for(SCHEDA), None);
    }
}
