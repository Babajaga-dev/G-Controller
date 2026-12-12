//! File dei parametri (`.parm`): lettura, scrittura e confronto con la scheda.
//! Una riga per parametro, `NOME,VALORE`; in lettura bastano anche tabulazione o
//! spazi come separatore. Separatori ripetuti o in coda alla riga si ignorano
//! (`A,,1`, `A,1,` e `A , 1` valgono `A,1`).

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use super::{same_value, ParamStore};

/// Il difetto di una riga del file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParseErrorKind {
    /// Non è `NOME VALORE` con un valore numerico.
    Malformed,
    /// Il valore è un numero, ma NaN o infinito: un `.parm` non li ha.
    NotFinite,
    /// Il parametro è già apparso, alla riga `first_line`.
    Duplicate { name: String, first_line: usize },
}

/// Una riga del file che non va bene: numero (da 1), testo della riga e difetto.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParseError {
    pub line: usize,
    pub content: String,
    pub kind: ParseErrorKind,
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.kind {
            ParseErrorKind::Malformed | ParseErrorKind::NotFinite => {
                write!(f, "Riga {} non valida: {}", self.line, self.content)
            }
            ParseErrorKind::Duplicate { name, first_line } => write!(
                f,
                "Riga {}: {} ripetuto (c'è già alla riga {})",
                self.line, name, first_line
            ),
        }
    }
}

impl std::error::Error for ParseError {}

/// Legge un file `.parm`. Righe vuote e commenti (`#`) si saltano; la fine riga
/// può essere `\n` o `\r\n`; un BOM UTF-8 iniziale si ignora. Il valore deve essere
/// un numero finito e ogni nome può comparire una volta sola. Alla prima riga che
/// non va bene si ferma con il suo difetto (`parse_param_file_lossy` le dice tutte).
pub fn parse_param_file(text: &str) -> Result<Vec<(String, f32)>, ParseError> {
    let (good, bad) = parse_param_file_lossy(text);
    match bad.into_iter().next() {
        Some(first) => Err(first),
        None => Ok(good),
    }
}

/// Come `parse_param_file`, ma senza fermarsi: le righe buone e, in ordine, il
/// difetto di ogni riga che non va bene. Un nome ripetuto tiene la prima riga.
/// Per chi deve poter scartare una riga e dirlo (la memoria della scheda finta).
pub fn parse_param_file_lossy(text: &str) -> (Vec<(String, f32)>, Vec<ParseError>) {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let mut good = Vec::new();
    let mut bad = Vec::new();
    let mut first_seen: BTreeMap<&str, usize> = BTreeMap::new();
    for (i, raw) in text.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let error = |kind| ParseError {
            line: i + 1,
            content: line.to_string(),
            kind,
        };
        let mut fields = line
            .split(|c: char| c == ',' || c.is_whitespace())
            .filter(|f| !f.is_empty());
        let (name, value) = match (fields.next(), fields.next(), fields.next()) {
            (Some(name), Some(value), None) => match value.parse::<f32>() {
                Ok(v) if v.is_finite() => (name, v),
                Ok(_) => {
                    bad.push(error(ParseErrorKind::NotFinite));
                    continue;
                }
                Err(_) => {
                    bad.push(error(ParseErrorKind::Malformed));
                    continue;
                }
            },
            _ => {
                bad.push(error(ParseErrorKind::Malformed));
                continue;
            }
        };
        if let Some(&first_line) = first_seen.get(name) {
            bad.push(error(ParseErrorKind::Duplicate {
                name: name.to_string(),
                first_line,
            }));
            continue;
        }
        first_seen.insert(name, i + 1);
        good.push((name.to_string(), value));
    }
    (good, bad)
}

/// Scrive un file `.parm`: `NOME,VALORE` per riga, in ordine alfabetico. Il valore
/// è la rappresentazione più corta di `f32` che si rilegge identica. I valori non
/// finiti (NaN, infinito) si omettono: `parse_param_file` non li accetta.
pub fn write_param_file<'a>(it: impl Iterator<Item = (&'a str, f32)>) -> String {
    let mut items: Vec<_> = it.filter(|(_, value)| value.is_finite()).collect();
    items.sort_by(|a, b| a.0.cmp(b.0));
    items
        .into_iter()
        .map(|(name, value)| format!("{name},{value}\n"))
        .collect()
}

/// Differenze tra la scheda e un file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Diff {
    /// Nome, valore sulla scheda, valore nel file; nell'ordine del file.
    pub changed: Vec<(String, f32, f32)>,
    /// Sulla scheda ma non nel file, in ordine alfabetico.
    pub only_board: Vec<String>,
    /// Nel file ma non sulla scheda, nell'ordine del file.
    pub only_file: Vec<String>,
}

/// Confronta il file con la scheda. Due valori sono uguali secondo `same_value`,
/// con il tipo del parametro sulla scheda.
pub fn compare(board: &ParamStore, file: &[(String, f32)]) -> Diff {
    let mut diff = Diff::default();
    for (name, wanted) in file {
        match board.get(name) {
            None => diff.only_file.push(name.clone()),
            Some(p) if !same_value(*wanted, p.value, p.kind) => {
                diff.changed.push((name.clone(), p.value, *wanted));
            }
            Some(_) => {}
        }
    }
    let in_file: BTreeSet<&str> = file.iter().map(|(n, _)| n.as_str()).collect();
    diff.only_board = board
        .iter()
        .filter(|p| !in_file.contains(p.name.as_str()))
        .map(|p| p.name.clone())
        .collect();
    diff
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::BASELINE_PARAMS;
    use mavlink::dialects::ardupilotmega::{MavParamType, PARAM_VALUE_DATA};
    use mavlink::types::CharArray;
    use std::time::Instant;

    fn board(params: &[(&str, f32, MavParamType)]) -> ParamStore {
        let mut s = ParamStore::new();
        let now = Instant::now();
        for (i, (name, value, kind)) in params.iter().enumerate() {
            s.on_param_value(
                &PARAM_VALUE_DATA {
                    param_value: *value,
                    param_count: params.len() as u16,
                    param_index: i as u16,
                    param_id: CharArray::from(*name),
                    param_type: *kind,
                },
                now,
            );
        }
        s
    }

    #[test]
    fn parses_baseline_file() {
        let params = parse_param_file(BASELINE_PARAMS).unwrap();
        assert_eq!(params.len(), 1000);
        let acc = params.iter().find(|(n, _)| n == "INS_ACC_ID").unwrap();
        assert_eq!(acc.1, 4063750.0);
    }

    #[test]
    fn accepts_comma_tab_crlf_comments() {
        let params = parse_param_file("# c\r\nA,1\r\nB\t2.5\r\n\r\nC 3").unwrap();
        assert_eq!(
            params,
            vec![("A".into(), 1.0), ("B".into(), 2.5), ("C".into(), 3.0)]
        );
    }

    #[test]
    fn reports_bad_line() {
        let err = parse_param_file("A,1\nB,x\n").unwrap_err();
        assert_eq!(
            err,
            ParseError {
                line: 2,
                content: "B,x".into(),
                kind: ParseErrorKind::Malformed,
            }
        );
        assert_eq!(err.to_string(), "Riga 2 non valida: B,x");
        for bad in ["A", "A,1,2", "A,nan", "A,inf"] {
            assert_eq!(parse_param_file(bad).unwrap_err().line, 1, "{bad}");
        }
    }

    #[test]
    fn the_lossy_reading_keeps_the_good_lines_and_reports_every_bad_one() {
        let (good, bad) = parse_param_file_lossy("A,1\nB,nan\nC,x\nA,3\nD,inf\nE,5\n");
        assert_eq!(good, vec![("A".to_string(), 1.0), ("E".to_string(), 5.0)]);
        let lines: Vec<(usize, &ParseErrorKind)> = bad.iter().map(|e| (e.line, &e.kind)).collect();
        assert_eq!(
            lines,
            vec![
                (2, &ParseErrorKind::NotFinite),
                (3, &ParseErrorKind::Malformed),
                (
                    4,
                    &ParseErrorKind::Duplicate {
                        name: "A".into(),
                        first_line: 1
                    }
                ),
                (5, &ParseErrorKind::NotFinite),
            ]
        );
        // La lettura rigorosa dà la prima di queste, con le stesse parole.
        let first = parse_param_file("A,1\nB,nan\nC,x\n").unwrap_err();
        assert_eq!(first.line, 2);
        assert_eq!(first.to_string(), "Riga 2 non valida: B,nan");
    }

    #[test]
    fn rejects_duplicate_name() {
        let err = parse_param_file("# c\nA,1\nB,2\n\nA,3\n").unwrap_err();
        assert_eq!(
            err,
            ParseError {
                line: 5,
                content: "A,3".into(),
                kind: ParseErrorKind::Duplicate {
                    name: "A".into(),
                    first_line: 2
                },
            }
        );
        assert_eq!(err.to_string(), "Riga 5: A ripetuto (c'è già alla riga 2)");
    }

    #[test]
    fn strips_utf8_bom() {
        let params = parse_param_file("\u{feff}A,1\nB,2\n").unwrap();
        assert_eq!(params, vec![("A".into(), 1.0), ("B".into(), 2.0)]);
    }

    #[test]
    fn ignores_repeated_and_trailing_separators() {
        let params = parse_param_file("A,,1\nB,2,\nC , 3\n D\t\t4 \n").unwrap();
        assert_eq!(
            params,
            vec![
                ("A".into(), 1.0),
                ("B".into(), 2.0),
                ("C".into(), 3.0),
                ("D".into(), 4.0)
            ]
        );
    }

    #[test]
    fn write_skips_non_finite_values() {
        let text = write_param_file(
            [
                ("B", f32::NAN),
                ("A", 1.0),
                ("C", f32::INFINITY),
                ("D", f32::NEG_INFINITY),
                ("E", 2.5),
            ]
            .into_iter(),
        );
        assert_eq!(text, "A,1\nE,2.5\n");
        assert_eq!(
            parse_param_file(&text).unwrap(),
            vec![("A".into(), 1.0), ("E".into(), 2.5)]
        );
    }

    #[test]
    fn roundtrip() {
        let original = parse_param_file(BASELINE_PARAMS).unwrap();
        let text = write_param_file(original.iter().map(|(n, v)| (n.as_str(), *v)));
        let mut sorted = original.clone();
        sorted.sort_by(|a, b| a.0.cmp(&b.0));
        assert_eq!(parse_param_file(&text).unwrap(), sorted);
        assert_eq!(
            write_param_file([("B", 2.5), ("A", 1.0)].into_iter()),
            "A,1\nB,2.5\n"
        );
    }

    #[test]
    fn compare_lists_changes() {
        let real = MavParamType::MAV_PARAM_TYPE_REAL32;
        let int = MavParamType::MAV_PARAM_TYPE_INT8;
        let store = board(&[
            ("SAME", 1.0, real),
            ("DIFF", 1.0, real),
            ("INT", 3.0, int),
            ("ONLY_BOARD", 7.0, real),
        ]);
        let file: Vec<(String, f32)> = vec![
            ("SAME".into(), 1.0),
            ("DIFF".into(), 2.0),
            ("INT".into(), 3.4),
            ("ONLY_FILE".into(), 5.0),
        ];
        assert_eq!(
            compare(&store, &file),
            Diff {
                changed: vec![("DIFF".into(), 1.0, 2.0)],
                only_board: vec!["ONLY_BOARD".into()],
                only_file: vec!["ONLY_FILE".into()],
            }
        );
    }

    #[test]
    fn compare_orders_lists() {
        let real = MavParamType::MAV_PARAM_TYPE_REAL32;
        let store = board(&[
            ("Y_BOARD", 1.0, real),
            ("A_BOARD", 1.0, real),
            ("M_BOTH", 1.0, real),
            ("C_BOTH", 1.0, real),
        ]);
        let file: Vec<(String, f32)> = vec![
            ("Z_FILE".into(), 1.0),
            ("M_BOTH".into(), 2.0),
            ("B_FILE".into(), 1.0),
            ("C_BOTH".into(), 3.0),
        ];
        assert_eq!(
            compare(&store, &file),
            Diff {
                changed: vec![("M_BOTH".into(), 1.0, 2.0), ("C_BOTH".into(), 1.0, 3.0)],
                only_board: vec!["A_BOARD".into(), "Y_BOARD".into()],
                only_file: vec!["Z_FILE".into(), "B_FILE".into()],
            }
        );
    }

    #[test]
    fn empty_file_lists_every_board_param() {
        let real = MavParamType::MAV_PARAM_TYPE_REAL32;
        let store = board(&[("B", 1.0, real), ("A", 2.0, real)]);
        let file = parse_param_file("").unwrap();
        assert!(file.is_empty());
        assert_eq!(
            compare(&store, &file),
            Diff {
                changed: Vec::new(),
                only_board: vec!["A".into(), "B".into()],
                only_file: Vec::new(),
            }
        );
    }
}
