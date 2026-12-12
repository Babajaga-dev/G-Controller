//! Il profilo della scheda: dati letti da un file TOML incorporato.

use std::collections::HashSet;
use std::fmt;

use serde::Deserialize;

use crate::pilot::AuxPosition;

const EMBEDDED: &str = include_str!("../../../profile/seacontroller.toml");

/// Dichiara i pezzi che `checks` sa controllare da un solo elenco
/// `Variante = "id"`: ne vengono `PieceKind`, `PieceKind::ALL` e
/// `PieceKind::id`. `checks` fa un `match` completo su `PieceKind`: un pezzo
/// nuovo senza il suo controllo non compila.
macro_rules! piece_kinds {
    ($($kind:ident = $id:literal),+ $(,)?) => {
        /// Il controllo di un pezzo, scelto dal suo `id` nel profilo.
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub enum PieceKind {
            $($kind),+
        }

        impl PieceKind {
            /// Tutti, nell'ordine dell'elenco.
            pub const ALL: &'static [PieceKind] = &[$(PieceKind::$kind),+];

            /// L'`id` del pezzo nel profilo.
            pub fn id(self) -> &'static str {
                match self {
                    $(PieceKind::$kind => $id),+
                }
            }
        }
    };
}

piece_kinds! {
    Telaio = "telaio",
    Accel = "accel",
    Bussola = "bussola",
    Joypad = "joypad",
    Esc = "esc",
    Batteria = "batteria",
    Failsafe = "failsafe",
    Iniziali = "iniziali",
    Notch = "notch",
}

impl PieceKind {
    /// Il pezzo con questo `id`; `None` se `checks` non lo sa controllare.
    pub fn from_id(id: &str) -> Option<PieceKind> {
        Self::ALL.iter().copied().find(|k| k.id() == id)
    }
}

/// Perché il profilo non si carica.
#[derive(Debug)]
pub enum ProfileError {
    /// Il testo non è TOML valido o non ha la forma del profilo.
    Toml(toml::de::Error),
    /// Un pezzo con un `id` che non è di `PieceKind`.
    UnknownPiece(String),
    /// Un parametro di un pezzo senza il suo `[[recommended]]`.
    MissingRecommended { piece: String, param: String },
    /// Un `[[group_label]]` con prefisso o etichetta vuoti; porta il prefisso.
    EmptyGroupLabel(String),
    /// Un prefisso con più di un `[[group_label]]`.
    RepeatedGroupLabel(String),
    /// Un `[[pilot_aux]]` con l'etichetta vuota; porta la funzione.
    EmptyAuxLabel(u16),
    /// Due `[[pilot_aux]]` con la stessa funzione e la stessa posizione; porta la
    /// funzione.
    RepeatedAux(u16),
    /// Un `[[recommended]]` con `verify = true` senza « · da verificare» in fondo
    /// alla fonte, o il contrario; porta il parametro.
    VerifyMark(String),
    /// Un dato del telaio che non può essere vero: elica non positiva, zero celle.
    Airframe(&'static str),
    /// Una geometria dei sensori che non può essere vera: fonte vuota, offset non
    /// finito o fuori dalla scheda.
    SensorOffsets(&'static str),
    /// Un parametro del pezzo «joypad» con il consigliato senza `kind`; porta il
    /// parametro.
    MissingKind(String),
    /// Un consigliato con `kind = "da_verificare"` senza `verify = true`; porta il
    /// parametro.
    KindWithoutVerify(String),
    /// Un consigliato con `kind` fuori dai parametri del pezzo «joypad»; porta il
    /// parametro.
    KindOutsideJoypad(String),
}

impl fmt::Display for ProfileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ProfileError::Toml(e) => write!(f, "Profilo non valido: {e}"),
            ProfileError::UnknownPiece(id) => {
                write!(f, "Profilo non valido: il pezzo {id} non ha un controllo")
            }
            ProfileError::MissingRecommended { piece, param } => write!(
                f,
                "Profilo non valido: il pezzo {piece} controlla {param}, che non ha un valore consigliato"
            ),
            ProfileError::EmptyGroupLabel(prefix) => write!(
                f,
                "Profilo non valido: group_label con prefisso o etichetta vuoti: {prefix:?}"
            ),
            ProfileError::RepeatedGroupLabel(prefix) => {
                write!(f, "Profilo non valido: group_label ripetuto: {prefix}")
            }
            ProfileError::EmptyAuxLabel(function) => write!(
                f,
                "Profilo non valido: pilot_aux con l'etichetta vuota: funzione {function}"
            ),
            ProfileError::RepeatedAux(function) => write!(
                f,
                "Profilo non valido: pilot_aux ripetuto: funzione {function} nella stessa posizione"
            ),
            ProfileError::VerifyMark(param) => write!(
                f,
                "Profilo non valido: {param}: «verify = true» e «{TO_VERIFY_MARK}» in fondo alla fonte vanno insieme"
            ),
            ProfileError::Airframe(why) => write!(f, "Profilo non valido: telaio: {why}"),
            ProfileError::SensorOffsets(why) => {
                write!(f, "Profilo non valido: sensor_offsets: {why}")
            }
            ProfileError::MissingKind(param) => write!(
                f,
                "Profilo non valido: {param}: un parametro del pezzo joypad vuole «kind»"
            ),
            ProfileError::KindOutsideJoypad(param) => write!(
                f,
                "Profilo non valido: {param}: «kind» vale solo per i parametri del pezzo joypad"
            ),
            ProfileError::KindWithoutVerify(param) => write!(
                f,
                "Profilo non valido: {param}: «kind = \"da_verificare\"» vuole «verify = true»"
            ),
        }
    }
}

impl std::error::Error for ProfileError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            ProfileError::Toml(e) => Some(e),
            ProfileError::UnknownPiece(_)
            | ProfileError::MissingRecommended { .. }
            | ProfileError::EmptyGroupLabel(_)
            | ProfileError::RepeatedGroupLabel(_)
            | ProfileError::EmptyAuxLabel(_)
            | ProfileError::RepeatedAux(_)
            | ProfileError::VerifyMark(_)
            | ProfileError::Airframe(_)
            | ProfileError::SensorOffsets(_)
            | ProfileError::MissingKind(_)
            | ProfileError::KindWithoutVerify(_)
            | ProfileError::KindOutsideJoypad(_) => None,
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
pub struct Board {
    pub name: String,
    pub frame: String,
    pub battery: String,
    /// Un limite del sensore di corrente detto come fatto, con la sua fonte; la
    /// pagina Batteria lo mostra accanto alla corrente.
    #[serde(default)]
    pub current_note: Option<String>,
}

/// La chimica delle celle della batteria: dà la tensione massima e minima di una
/// cella (la tendina di Mission Planner, `ConfigInitialParams.cs`).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub enum Chemistry {
    LiPo,
    #[serde(rename = "LiPoHV")]
    LiPoHv,
    LiIon,
}

impl Chemistry {
    /// Il nome come sta sulla tendina di Mission Planner.
    pub fn name(self) -> &'static str {
        match self {
            Chemistry::LiPo => "LiPo",
            Chemistry::LiPoHv => "LiPoHV",
            Chemistry::LiIon => "LiIon",
        }
    }

    /// La tensione di una cella piena e di una scarica, in V: (massima, minima).
    pub fn cell_volts(self) -> (f32, f32) {
        match self {
            Chemistry::LiPo => (4.2, 3.3),
            Chemistry::LiPoHv => (4.35, 3.3),
            Chemistry::LiIon => (4.1, 2.8),
        }
    }
}

/// Il telaio e la batteria della scheda: da qui le pagine di configurazione
/// calcolano i parametri iniziali e le soglie. Un campo sconosciuto rifiuta il
/// profilo.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Airframe {
    /// Il diametro dell'elica in pollici.
    pub prop_in: f32,
    /// Le celle in serie della batteria.
    pub cells: u8,
    pub chemistry: Chemistry,
    pub source: String,
}

/// Dove stanno i sensori della scheda rispetto al punto O, il centro della piastra
/// del montaggio alla quota della faccia superiore della FC: X avanti, Y a destra,
/// Z in giù, in cm. La pagina Telaio li somma alla posizione di O rispetto al
/// baricentro e propone `INS_POS1_*`, `INS_POS2_*` e `GPS1_POS_*`. Un campo
/// sconosciuto rifiuta il profilo.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SensorOffsets {
    /// Da dove vengono i numeri (documento e coordinate), come ogni valore del profilo.
    pub source: String,
    /// La prima IMU (ICM-45686, `INS_POS1_*`).
    pub imu1: [f32; 3],
    /// La seconda IMU (LSM6DSV16X, `INS_POS2_*`).
    pub imu2: [f32; 3],
    /// L'antenna GNSS di bordo (`GPS1_POS_*`).
    pub gnss: [f32; 3],
}

/// Un sensore più lontano di così dal punto O è un offset sbagliato (cm). Il tetto
/// è una scelta, non un fatto del firmware: i sensori stanno dentro l'ingombro
/// della scheda e del case, a pochi cm da O (il più lontano oggi sta a 3,89 cm), e
/// 20 cm prende anche l'errore di virgola (38,9 al posto di 3,89).
pub const SENSOR_OFFSET_MAX_CM: f32 = 20.0;

#[derive(Debug, Clone, Deserialize)]
pub struct SensorSpec {
    pub key: String,
    pub label: String,
    pub chip: String,
    pub source: String,
    #[serde(default)]
    pub note: Option<String>,
}

/// La scritta in fondo alla fonte di un consigliato ancora da verificare: va sempre
/// insieme a `verify = true` (lo controlla `Profile::from_toml`).
pub const TO_VERIFY_MARK: &str = " · da verificare";

/// Un valore consigliato. Un campo sconosciuto rifiuta il profilo: un `verify`
/// scritto male non deve passare in silenzio.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Recommended {
    pub param: String,
    pub value: f32,
    pub why: String,
    pub source: String,
    /// Il consigliato è ancora da verificare: un pezzo che confronta il parametro
    /// con questo valore non lo dà per buono, anche se uguale (`checks`).
    #[serde(default)]
    pub verify: bool,
    /// Il tipo del consigliato come proposta della pagina del joypad (la colonna «Tipo»
    /// di `Joypad_Sicurezza.md`): obbligatorio per ogni parametro del pezzo «joypad» e
    /// vietato negli altri (`Profile::from_toml`).
    #[serde(default)]
    pub kind: Option<ProposalKind>,
}

/// Il tipo di un consigliato del pezzo «Joypad e modi di volo», scritto nel profilo.
/// Un valore sconosciuto rifiuta il profilo.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub enum ProposalKind {
    /// Di sicurezza: la pagina lo propone e, se diverso, lo sceglie in partenza.
    #[serde(rename = "sicurezza")]
    Safety,
    /// Una scelta della procedura: proposto, non scelto in partenza.
    #[serde(rename = "procedura")]
    Procedure,
    /// Da verificare (va con `verify = true`): proposto, non scelto in partenza.
    #[serde(rename = "da_verificare")]
    ToVerify,
    /// Non si propone (per esempio `THR_DZ`, compensato da G-Controller).
    #[serde(rename = "nessuno")]
    NotProposed,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Group {
    pub name: String,
    pub params: Vec<String>,
}

/// Il nome italiano che il profilo dà a un gruppo di parametri dei metadati: è il
/// nostro modo di chiamarlo, non un dato della scheda.
#[derive(Debug, Clone, Deserialize)]
pub struct GroupLabel {
    /// La chiave del gruppo nei metadati, per esempio `"BATT_"`.
    pub prefix: String,
    pub label: String,
}

#[derive(Debug, Clone, Deserialize)]
pub struct PieceSpec {
    pub id: String,
    pub number: u8,
    pub title: String,
    /// Il titolo breve della barra laterale, l'inizio del titolo: il completo sta
    /// nella Panoramica.
    pub short: String,
    /// Il titolo breve della barra in alto, quando quello della barra laterale non
    /// basta a stringerla (DESIGN.md, Barra in alto): a parole intere. Senza, vale
    /// `short`.
    #[serde(default)]
    pub bar_short: Option<String>,
    pub plan_ref: String,
    /// I parametri consigliati che il pezzo controlla, ognuno con il suo
    /// `[[recommended]]` (lo verifica `Profile::from_toml`).
    #[serde(default)]
    pub params: Vec<String>,
}

impl PieceSpec {
    /// Il titolo breve della barra in alto.
    pub fn bar_title(&self) -> &str {
        self.bar_short.as_deref().unwrap_or(&self.short)
    }

    /// Il controllo del pezzo; `None` per un `id` sconosciuto, possibile solo
    /// in un profilo che non è passato da `Profile::from_toml`.
    pub fn kind(&self) -> Option<PieceKind> {
        PieceKind::from_id(&self.id)
    }
}

/// Una funzione ausiliaria della scheda che il joypad può comandare con
/// `MAV_CMD_DO_AUX_FUNCTION` (decisione 16 del piano del joypad). Il guscio ne
/// passa le funzioni al runtime del pilota (`RuntimeOptions.aux`, task 19).
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
pub struct AuxSpec {
    /// Il numero della funzione di ArduCopter (i valori di `RCx_OPTION`).
    pub function: u16,
    pub label: String,
    pub position: AuxPosition,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Profile {
    pub board: Board,
    pub airframe: Airframe,
    #[serde(rename = "sensor")]
    pub sensors: Vec<SensorSpec>,
    pub recommended: Vec<Recommended>,
    #[serde(rename = "group")]
    pub groups: Vec<Group>,
    #[serde(rename = "piece")]
    pub pieces: Vec<PieceSpec>,
    /// Facoltativo: i nomi dei gruppi dei metadati.
    #[serde(rename = "group_label", default)]
    pub group_labels: Vec<GroupLabel>,
    /// Le funzioni ausiliarie della scheda, `[[pilot_aux]]`: vuoto se non ne ha.
    #[serde(rename = "pilot_aux", default)]
    pub aux: Vec<AuxSpec>,
    /// Facoltativo: la geometria dei sensori della scheda. Senza, la pagina Telaio
    /// non sa calcolare le posizioni e non le propone.
    #[serde(default)]
    pub sensor_offsets: Option<SensorOffsets>,
}

impl Profile {
    /// Legge il profilo e ne verifica la coerenza: ogni pezzo ha un controllo
    /// (`PieceKind`) e ogni parametro di un pezzo ha il suo consigliato; ogni
    /// `[[group_label]]` ha prefisso ed etichetta non vuoti (il gruppo `""` dei
    /// metadati ha già il suo nome nell'interfaccia), e un prefisso compare una
    /// volta sola; ogni `[[pilot_aux]]` ha un'etichetta non vuota, e una coppia di
    /// funzione e posizione compare una volta sola; l'elica è più di 0 pollici e le
    /// celle almeno una; un consigliato ha `verify = true` se e solo se la sua fonte
    /// finisce con `TO_VERIFY_MARK`; ogni parametro del pezzo «joypad» ha il
    /// consigliato con `kind`, che gli altri consigliati non hanno, e
    /// `kind = "da_verificare"` va con `verify = true`. I campi sono pubblici:
    /// `checks::evaluate` regge anche un profilo che non passa da qui, e dice che
    /// cosa non va.
    pub fn from_toml(text: &str) -> Result<Profile, ProfileError> {
        let profile: Profile = toml::from_str(text).map_err(ProfileError::Toml)?;
        if !profile.airframe.prop_in.is_finite() || profile.airframe.prop_in <= 0.0 {
            return Err(ProfileError::Airframe(
                "l'elica deve essere più di 0 pollici",
            ));
        }
        if profile.airframe.cells == 0 {
            return Err(ProfileError::Airframe("le celle devono essere almeno 1"));
        }
        for piece in &profile.pieces {
            if piece.kind().is_none() {
                return Err(ProfileError::UnknownPiece(piece.id.clone()));
            }
            if let Some(param) = piece
                .params
                .iter()
                .find(|name| profile.recommended_for(name).is_none())
            {
                return Err(ProfileError::MissingRecommended {
                    piece: piece.id.clone(),
                    param: param.clone(),
                });
            }
        }
        let mut seen = HashSet::new();
        for g in &profile.group_labels {
            if g.prefix.is_empty() || g.label.trim().is_empty() {
                return Err(ProfileError::EmptyGroupLabel(g.prefix.clone()));
            }
            if !seen.insert(g.prefix.as_str()) {
                return Err(ProfileError::RepeatedGroupLabel(g.prefix.clone()));
            }
        }
        if let Some(rec) = profile
            .recommended
            .iter()
            .find(|r| r.verify != r.source.ends_with(TO_VERIFY_MARK))
        {
            return Err(ProfileError::VerifyMark(rec.param.clone()));
        }
        let joypad: Vec<&str> = profile
            .pieces
            .iter()
            .filter(|p| p.kind() == Some(PieceKind::Joypad))
            .flat_map(|p| p.params.iter().map(String::as_str))
            .collect();
        if let Some(rec) = profile
            .recommended
            .iter()
            .find(|r| r.kind.is_some() && !joypad.contains(&r.param.as_str()))
        {
            return Err(ProfileError::KindOutsideJoypad(rec.param.clone()));
        }
        for param in &joypad {
            if profile
                .recommended_for(param)
                .is_some_and(|r| r.kind.is_none())
            {
                return Err(ProfileError::MissingKind(param.to_string()));
            }
        }
        if let Some(rec) = profile
            .recommended
            .iter()
            .find(|r| r.kind == Some(ProposalKind::ToVerify) && !r.verify)
        {
            return Err(ProfileError::KindWithoutVerify(rec.param.clone()));
        }
        let mut seen = HashSet::new();
        for a in &profile.aux {
            if a.label.trim().is_empty() {
                return Err(ProfileError::EmptyAuxLabel(a.function));
            }
            if !seen.insert((a.function, a.position)) {
                return Err(ProfileError::RepeatedAux(a.function));
            }
        }
        if let Some(geo) = &profile.sensor_offsets {
            if geo.source.trim().is_empty() {
                return Err(ProfileError::SensorOffsets("la fonte è vuota"));
            }
            for v in geo.imu1.iter().chain(&geo.imu2).chain(&geo.gnss) {
                if !v.is_finite() {
                    return Err(ProfileError::SensorOffsets("un offset non è finito"));
                }
                if v.abs() > SENSOR_OFFSET_MAX_CM {
                    return Err(ProfileError::SensorOffsets(
                        "un offset è oltre 20 cm: il sensore non starebbe sulla scheda",
                    ));
                }
            }
        }
        Ok(profile)
    }

    /// Il profilo compilato nel programma; il file è verificato dai test.
    pub fn embedded() -> Profile {
        Profile::from_toml(EMBEDDED).expect("profile/seacontroller.toml non valido")
    }

    pub fn recommended_for(&self, param: &str) -> Option<&Recommended> {
        self.recommended.iter().find(|r| r.param == param)
    }

    /// Il nome italiano del gruppo dei metadati `prefix`, se il profilo ne dà uno.
    pub fn group_label(&self, prefix: &str) -> Option<&str> {
        self.group_labels
            .iter()
            .find(|g| g.prefix == prefix)
            .map(|g| g.label.as_str())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Il profilo incorporato con gli a capo `\n`: il file nella copia di lavoro può
    /// averli `\r\n` (git con `core.autocrlf` su Windows), e le prove che cambiano un
    /// blocco di più righe lo cercano con `\n`.
    fn embedded_lf() -> String {
        EMBEDDED.replace("\r\n", "\n")
    }

    /// Il profilo incorporato con in fondo le righe `extra`.
    fn with(extra: &str) -> Result<Profile, ProfileError> {
        Profile::from_toml(&format!(
            "{EMBEDDED}
{extra}"
        ))
    }

    #[test]
    fn embedded_profile_has_the_airframe() {
        let profile = Profile::embedded();
        assert_eq!(profile.airframe.prop_in, 10.0);
        assert_eq!(profile.airframe.cells, 3);
        assert_eq!(profile.airframe.chemistry, Chemistry::LiPo);
        assert_eq!(profile.airframe.chemistry.cell_volts(), (4.2, 3.3));
        assert!(profile.airframe.source.contains("Analisi_Telaio_F450.md"));
        assert_eq!(Chemistry::LiPoHv.cell_volts(), (4.35, 3.3));
        assert_eq!(Chemistry::LiIon.cell_volts(), (4.1, 2.8));
        // I nomi sono quelli della tendina di Mission Planner.
        assert_eq!(Chemistry::LiPo.name(), "LiPo");
        assert_eq!(Chemistry::LiPoHv.name(), "LiPoHV");
        assert_eq!(Chemistry::LiIon.name(), "LiIon");
        assert!(profile
            .board
            .current_note
            .as_deref()
            .is_some_and(|n| n.contains("XT60")));
    }

    #[test]
    fn airframe_rejects_zero_cells_and_props() {
        let zero_cells = EMBEDDED.replace("cells = 3", "cells = 0");
        assert!(matches!(
            Profile::from_toml(&zero_cells),
            Err(ProfileError::Airframe(_))
        ));
        for bad in ["0.0", "-1.0", "nan", "inf"] {
            let prop = EMBEDDED.replace("prop_in = 10.0", &format!("prop_in = {bad}"));
            assert!(
                matches!(Profile::from_toml(&prop), Err(ProfileError::Airframe(_))),
                "{bad}"
            );
        }
        assert!(Profile::from_toml(EMBEDDED).is_ok());
    }

    #[test]
    fn embedded_profile_has_the_sensor_offsets_with_their_source() {
        let geo = Profile::embedded()
            .sensor_offsets
            .expect("il profilo della scheda ha la geometria dei sensori");
        assert_eq!(geo.imu1, [-0.54, 1.08, -0.04]);
        assert_eq!(geo.imu2, [3.89, 1.82, -0.04]);
        assert_eq!(geo.gnss, [0.21, -1.08, -0.35]);
        for cite in ["FC_Board_Manual.PcbDoc", "genera_case_fc.py"] {
            assert!(geo.source.contains(cite), "la fonte cita {cite}");
        }
    }

    #[test]
    fn sensor_offsets_are_optional_and_checked() {
        let text = embedded_lf();
        let start = text.find("[sensor_offsets]").expect("la sezione");
        let end = start + text[start..].find("# --- Batteria").expect("la fine");
        let cut = format!("{}{}", &text[..start], &text[end..]);
        assert!(Profile::from_toml(&cut)
            .expect("senza la sezione il profilo vale")
            .sensor_offsets
            .is_none());
        for (from, to) in [
            ("imu1 = [-0.54,", "imu1 = [nan,"),
            ("imu2 = [3.89,", "imu2 = [inf,"),
            ("gnss = [0.21,", "gnss = [20.1,"),
            ("imu1 = [-0.54,", "imu1 = [-20.1,"),
            // La virgola sbagliata: 38,9 al posto di 3,89.
            ("imu2 = [3.89,", "imu2 = [38.9,"),
        ] {
            let bad = embedded_lf().replace(from, to);
            assert!(
                matches!(
                    Profile::from_toml(&bad),
                    Err(ProfileError::SensorOffsets(_))
                ),
                "{to}"
            );
        }
        let silent = embedded_lf().replace("source = \"Altium", "source = \"  \" # Altium");
        assert!(matches!(
            Profile::from_toml(&silent),
            Err(ProfileError::SensorOffsets(_))
        ));
        let typo = embedded_lf().replace("gnss = [", "gnns = [");
        assert!(matches!(
            Profile::from_toml(&typo),
            Err(ProfileError::Toml(_))
        ));
    }

    #[test]
    fn airframe_rejects_unknown_fields() {
        let typo = EMBEDDED.replace("cells = 3", "cells = 3\ncelle = 4");
        let err = Profile::from_toml(&typo).unwrap_err();
        assert!(matches!(err, ProfileError::Toml(_)), "{err}");
        assert!(err.to_string().contains("celle"), "{err}");
    }

    #[test]
    fn group_labels_are_optional_and_found_by_prefix() {
        let profile = Profile::embedded();
        assert_eq!(profile.group_label("BATT_"), Some("Batteria"));
        assert_eq!(profile.group_label("NOPE_"), None);
        // I nomi dei gruppi stanno in fondo al file: senza, il profilo è valido.
        let before = EMBEDDED.split("[[group_label]]").next().unwrap();
        let bare = Profile::from_toml(before).unwrap();
        assert!(bare.group_labels.is_empty());
    }

    #[test]
    fn a_repeated_or_empty_group_label_is_refused() {
        let twice = with(
            "[[group_label]]
prefix = \"BATT_\"
label = \"Ancora\"
",
        );
        let err = twice.unwrap_err();
        assert!(
            matches!(&err, ProfileError::RepeatedGroupLabel(p) if p == "BATT_"),
            "{err}"
        );
        assert!(
            err.to_string().contains("group_label ripetuto: BATT_"),
            "{err}"
        );
        let empty = with(
            "[[group_label]]
prefix = \"X_\"
label = \" \"
",
        );
        assert!(
            matches!(&empty, Err(ProfileError::EmptyGroupLabel(p)) if p == "X_"),
            "{empty:?}"
        );
        let no_prefix = with(
            "[[group_label]]
prefix = \"\"
label = \"Generali\"
",
        );
        assert!(
            matches!(&no_prefix, Err(ProfileError::EmptyGroupLabel(p)) if p.is_empty()),
            "{no_prefix:?}"
        );
    }

    #[test]
    fn the_verify_flag_and_the_source_mark_go_together() {
        let rec = |source: &str, verify: &str| {
            format!(
                "[[recommended]]
param = \"X_TEST\"
value = 1
why = \"prova\"
source = \"{source}\"
{verify}
"
            )
        };
        let flag_only = with(&rec("Spec", "verify = true")).unwrap_err();
        assert!(
            matches!(&flag_only, ProfileError::VerifyMark(p) if p == "X_TEST"),
            "{flag_only}"
        );
        assert_eq!(
            flag_only.to_string(),
            "Profilo non valido: X_TEST: «verify = true» e « · da verificare» in fondo alla \
             fonte vanno insieme"
        );
        let mark_only = with(&rec("Spec · da verificare", "")).unwrap_err();
        assert!(
            matches!(mark_only, ProfileError::VerifyMark(_)),
            "{mark_only}"
        );
        let both = with(&rec("Spec · da verificare", "verify = true")).unwrap();
        assert!(both.recommended_for("X_TEST").is_some_and(|r| r.verify));
        // Un campo sconosciuto (per esempio `verify` scritto male) rifiuta il profilo.
        let typo = with(&rec("Spec", "verfy = true")).unwrap_err();
        assert!(matches!(typo, ProfileError::Toml(_)), "{typo}");
    }

    /// Il tipo di un consigliato del pezzo «joypad» è obbligatorio, con un valore
    /// conosciuto; «da_verificare» va con `verify = true`.
    #[test]
    fn a_joypad_recommendation_needs_its_kind() {
        let text = embedded_lf();
        let p = Profile::embedded();
        let spd = p.recommended_for("PILOT_SPD_UP").and_then(|r| r.kind);
        assert_eq!(spd, Some(ProposalKind::Procedure));
        let without = text.replacen(
            "param = \"THR_DZ\"\nvalue = 100\nwhy = \"Zona morta del gas, compensata da G-Controller\"\nsource = \"Joypad_Sicurezza.md\"\nkind = \"nessuno\"",
            "param = \"THR_DZ\"\nvalue = 100\nwhy = \"Zona morta del gas, compensata da G-Controller\"\nsource = \"Joypad_Sicurezza.md\"",
            1,
        );
        assert_ne!(without, text, "la riga del tipo di THR_DZ non c'è");
        let err = Profile::from_toml(&without).unwrap_err();
        assert!(
            matches!(&err, ProfileError::MissingKind(p) if p == "THR_DZ"),
            "{err}"
        );
        let typo = text.replacen("kind = \"nessuno\"", "kind = \"nesuno\"", 1);
        assert!(matches!(
            Profile::from_toml(&typo),
            Err(ProfileError::Toml(_))
        ));
        // PILOT_SPD_UP (del pezzo joypad, senza `verify`) da verificare.
        let unflagged = text.replacen(
            "source = \"Joypad_Sicurezza.md · scelta della procedura\"\nkind = \"procedura\"",
            "source = \"Joypad_Sicurezza.md · scelta della procedura\"\nkind = \"da_verificare\"",
            1,
        );
        assert_ne!(unflagged, text, "la riga del tipo di PILOT_SPD_UP non c'è");
        let err = Profile::from_toml(&unflagged).unwrap_err();
        assert!(
            matches!(&err, ProfileError::KindWithoutVerify(p) if p == "PILOT_SPD_UP"),
            "{err}"
        );
    }

    /// `kind` vale solo per i parametri del pezzo «joypad»: su un altro consigliato
    /// rifiuta il profilo.
    #[test]
    fn a_kind_outside_the_joypad_piece_is_refused() {
        let text = embedded_lf();
        let rec = "[[recommended]]\nparam = \"X_TEST\"\nvalue = 1\nwhy = \"prova\"\n\
                   source = \"Spec\"\nkind = \"sicurezza\"\n";
        let err = with(rec).unwrap_err();
        assert!(
            matches!(&err, ProfileError::KindOutsideJoypad(p) if p == "X_TEST"),
            "{err}"
        );
        assert_eq!(
            err.to_string(),
            "Profilo non valido: X_TEST: «kind» vale solo per i parametri del pezzo joypad"
        );
        // FS_THR_ENABLE è un consigliato di sicurezza, ma non del pezzo joypad.
        let fs = text.replacen(
            "param = \"FS_THR_ENABLE\"\nvalue = 1\n",
            "param = \"FS_THR_ENABLE\"\nkind = \"sicurezza\"\nvalue = 1\n",
            1,
        );
        assert_ne!(fs, text, "la riga di FS_THR_ENABLE non c'è");
        assert!(matches!(
            Profile::from_toml(&fs),
            Err(ProfileError::KindOutsideJoypad(p)) if p == "FS_THR_ENABLE"
        ));
    }

    #[test]
    fn an_empty_or_repeated_pilot_aux_is_refused() {
        let aux = |label: &str, position: &str| {
            format!(
                "[[pilot_aux]]
function = 9
label = \"{label}\"
position = \"{position}\"
"
            )
        };
        let empty = with(&aux(" ", "High"));
        let err = empty.unwrap_err();
        assert!(matches!(err, ProfileError::EmptyAuxLabel(9)), "{err}");
        assert_eq!(
            err.to_string(),
            "Profilo non valido: pilot_aux con l'etichetta vuota: funzione 9"
        );
        let twice = with(&format!(
            "{}{}",
            aux("Scatta", "High"),
            aux("Ancora", "High")
        ));
        let err = twice.unwrap_err();
        assert!(matches!(err, ProfileError::RepeatedAux(9)), "{err}");
        assert_eq!(
            err.to_string(),
            "Profilo non valido: pilot_aux ripetuto: funzione 9 nella stessa posizione"
        );
        // La stessa funzione in due posizioni è lecita.
        let both = with(&format!("{}{}", aux("Su", "High"), aux("Giù", "Low"))).unwrap();
        assert_eq!(both.aux.len(), 2);
    }
}
