//! Il controllo dei letterali di testo nei sorgenti di un crate, per le prove
//! (`spaced_literals`): un a capo dentro un letterale seguito da un rientro
//! (una riga spezzata senza `\` alla fine, che lascia nel testo l'a capo e
//! gli spazi del rientro), un a capo vero che riprende alla colonna 0 in una
//! stringa normale, o tre spazi di fila. egui li disegna: un buco largo o un
//! a capo strano nella frase. Ogni crate lo chiama su sé stesso, con la sua
//! lista dei letterali ammessi, ognuno con il suo perché e quanti casi
//! ammette (`not_allowed`).

use std::fs;
use std::path::{Path, PathBuf};

/// Un letterale sospetto: il file (relativo alla radice data), la riga dove
/// comincia, che cosa ha e il suo inizio.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Spaced {
    pub file: String,
    pub line: usize,
    pub what: &'static str,
    pub excerpt: String,
}

/// Un a capo senza `\` seguito da un rientro.
pub const BROKEN_LINE: &str = "a capo con rientro senza \\";
/// Un a capo vero, senza rientro, in una stringa normale (non grezza).
pub const REAL_NEWLINE: &str = "a capo vero senza \\";
/// Tre spazi di fila.
pub const THREE_SPACES: &str = "tre spazi di fila";

/// Un letterale ammesso: il file (relativo alla radice), un pezzo dell'inizio
/// del letterale (senza spazi, perché la lista non sia lei stessa un caso) e
/// quanti casi ammette, esatti: uno in più o in meno è un errore.
pub type Allowed = (&'static str, &'static str, usize);

/// Quello che non va nei casi `hits` con la lista `allowed`: ogni caso che
/// nessuna voce ammette, e ogni voce con un numero di casi diverso dal suo.
pub fn not_allowed(hits: &[Spaced], allowed: &[Allowed]) -> Vec<String> {
    let admits =
        |h: &Spaced, (file, piece, _): &Allowed| h.file == *file && h.excerpt.contains(piece);
    let mut out: Vec<String> = hits
        .iter()
        .filter(|h| !allowed.iter().any(|a| admits(h, a)))
        .map(|h| format!("{h:?}"))
        .collect();
    for a in allowed {
        let n = hits.iter().filter(|h| admits(h, a)).count();
        if n != a.2 {
            out.push(format!("{} «{}»: {n} casi, ammessi {}", a.0, a.1, a.2));
        }
    }
    out
}

/// I letterali sospetti di ogni file `.rs` sotto `root` (le cartelle
/// `target` escluse), nell'ordine dei file. Un file che non si legge è un
/// errore.
pub fn spaced_literals(root: &Path) -> Result<Vec<Spaced>, String> {
    let mut files = Vec::new();
    collect(root, &mut files)?;
    files.sort();
    let mut out = Vec::new();
    for path in files {
        let text = fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let name = path
            .strip_prefix(root)
            .unwrap_or(&path)
            .to_string_lossy()
            .replace('\\', "/");
        out.extend(scan(&text).into_iter().map(|(line, what, excerpt)| Spaced {
            file: name.clone(),
            line,
            what,
            excerpt,
        }));
    }
    Ok(out)
}

fn collect(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), String> {
    let entries = fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    for entry in entries {
        let path = entry.map_err(|e| format!("{}: {e}", dir.display()))?.path();
        if path.is_dir() {
            if path.file_name().is_some_and(|n| n != "target") {
                collect(&path, out)?;
            }
        } else if path.extension().is_some_and(|e| e == "rs") {
            out.push(path);
        }
    }
    Ok(())
}

/// I letterali sospetti di un sorgente: (riga, che cosa, inizio). Salta i
/// commenti (di riga e a blocchi, annidati), i caratteri e le etichette di
/// durata; guarda le stringhe normali, di byte e grezze.
pub fn scan(src: &str) -> Vec<(usize, &'static str, String)> {
    let c: Vec<char> = src.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    let mut line = 1;
    let ident = |k: usize| {
        c.get(k)
            .is_some_and(|ch| ch.is_alphanumeric() || *ch == '_')
    };
    while let Some(&ch) = c.get(i) {
        let next = c.get(i + 1).copied();
        match ch {
            '\n' => {
                line += 1;
                i += 1;
            }
            '/' if next == Some('/') => {
                while c.get(i).is_some_and(|ch| *ch != '\n') {
                    i += 1;
                }
            }
            '/' if next == Some('*') => {
                let mut depth = 0;
                while let Some(&ch) = c.get(i) {
                    let after = c.get(i + 1).copied();
                    if ch == '/' && after == Some('*') {
                        depth += 1;
                        i += 2;
                    } else if ch == '*' && after == Some('/') {
                        depth -= 1;
                        i += 2;
                        if depth == 0 {
                            break;
                        }
                    } else {
                        line += usize::from(ch == '\n');
                        i += 1;
                    }
                }
            }
            '\'' => {
                // Un carattere ('a', '\'', '"') o un'etichetta di durata ('a).
                if next == Some('\\') {
                    // L'apice, la barra e il carattere dopo (anche un apice).
                    i += 3;
                    while c.get(i).is_some_and(|ch| *ch != '\'') {
                        i += 1;
                    }
                    i += 1;
                } else if c.get(i + 2) == Some(&'\'') {
                    i += 3;
                } else {
                    i += 1;
                }
            }
            '"' => {
                let (end, lines, found) = plain(&c, i + 1);
                report(&mut out, line, &found, &c, i, end);
                line += lines;
                i = end;
            }
            'r' if !ident(i.wrapping_sub(1))
                || (i > 0 && c.get(i - 1) == Some(&'b') && !ident(i.wrapping_sub(2))) =>
            {
                let mut k = i + 1;
                while c.get(k) == Some(&'#') {
                    k += 1;
                }
                if c.get(k) != Some(&'"') {
                    i += 1;
                    continue;
                }
                let hashes = k - i - 1;
                let (end, lines, found) = raw(&c, k + 1, hashes);
                report(&mut out, line, &found, &c, i, end);
                line += lines;
                i = end;
            }
            _ => i += 1,
        }
    }
    out
}

fn report(
    out: &mut Vec<(usize, &'static str, String)>,
    line: usize,
    found: &[&'static str],
    c: &[char],
    from: usize,
    to: usize,
) {
    if found.is_empty() {
        return;
    }
    let excerpt: String = c
        .get(from..to)
        .unwrap_or_default()
        .iter()
        .take(60)
        .collect();
    for what in found {
        out.push((line, *what, excerpt.clone()));
    }
}

/// Le cose trovate in un testo: dopo un a capo, un rientro; tre spazi.
fn look(text: &[char]) -> Vec<&'static str> {
    let mut found = Vec::new();
    if text
        .windows(2)
        .any(|w| w[0] == '\n' && (w[1] == ' ' || w[1] == '\t'))
    {
        found.push(BROKEN_LINE);
    }
    if text.windows(3).any(|w| w.iter().all(|ch| *ch == ' ')) {
        found.push(THREE_SPACES);
    }
    found
}

/// Una stringa normale da `start` (dopo la virgoletta): la fine (dopo la
/// virgoletta di chiusura), gli a capo del sorgente e le cose trovate nel
/// testo, con le continuazioni `\` tolte come fa il compilatore; in più un
/// a capo vero senza rientro (`REAL_NEWLINE`), che nelle stringhe grezze è
/// voluto.
fn plain(c: &[char], start: usize) -> (usize, usize, Vec<&'static str>) {
    let mut text = Vec::new();
    let mut lines = 0;
    let mut i = start;
    while let Some(&ch) = c.get(i) {
        match ch {
            '"' => {
                let mut found = look(&text);
                // Un a capo vero che riprende alla colonna 0 (o in fondo).
                let col0 = text
                    .iter()
                    .enumerate()
                    .any(|(k, ch)| *ch == '\n' && !matches!(text.get(k + 1), Some(' ' | '\t')));
                if col0 {
                    found.push(REAL_NEWLINE);
                }
                return (i + 1, lines, found);
            }
            '\\' if c.get(i + 1) == Some(&'\n') || c.get(i + 1) == Some(&'\r') => {
                i += 1;
                while c.get(i).is_some_and(|ch| ch.is_whitespace()) {
                    lines += usize::from(c.get(i) == Some(&'\n'));
                    i += 1;
                }
            }
            '\\' => {
                // Un escape vale come un carattere che non è uno spazio.
                text.push('\\');
                i += 2;
            }
            _ => {
                lines += usize::from(ch == '\n');
                if ch != '\r' {
                    text.push(ch);
                }
                i += 1;
            }
        }
    }
    (i, lines, look(&text))
}

/// Una stringa grezza da `start` (dopo la virgoletta), chiusa da `"` e
/// `hashes` cancelletti.
fn raw(c: &[char], start: usize, hashes: usize) -> (usize, usize, Vec<&'static str>) {
    let mut i = start;
    while let Some(&ch) = c.get(i) {
        if ch == '"' && (1..=hashes).all(|k| c.get(i + k) == Some(&'#')) {
            let text: Vec<char> = c
                .get(start..i)
                .unwrap_or_default()
                .iter()
                .copied()
                .filter(|ch| *ch != '\r')
                .collect();
            let lines = text.iter().filter(|ch| **ch == '\n').count();
            return (i + 1 + hashes, lines, look(&text));
        }
        i += 1;
    }
    (i, 0, Vec::new())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// I sorgenti delle prove si costruiscono qui: scritti come letterali,
    /// sarebbero loro stessi dei letterali sospetti.
    fn sp(n: usize) -> String {
        " ".repeat(n)
    }

    fn found(src: &str) -> Vec<(usize, &'static str)> {
        scan(src).into_iter().map(|(l, w, _)| (l, w)).collect()
    }

    /// I letterali ammessi di gc-core, ognuno con il suo perché e i suoi casi
    /// (`Allowed`).
    const ALLOWED: &[Allowed] = &[
        // Il registro scritto da `to_json` ha il rientro di sei spazi delle
        // voci: il campo in più va dentro una voce, con lo stesso rientro.
        ("src/calib/esc_register.rs", r#"\"note\":"#, 1),
        // Un JSON dei metadati su più righe: il rientro e gli a capo sono del
        // JSON (a capo con rientro, a capo vero).
        ("src/params/meta.rs", "FORMAT_VERSION", 2),
        // Due pezzi di JSON dei metadati su più righe: il rientro è del JSON
        // (a capo con rientro, tre spazi).
        ("tests/meta.rs", r#"r#""Values":"#, 2),
        ("tests/meta.rs", r#"r#""Range":"#, 2),
        // Le righe TOML aggiunte al profilo nelle prove: gli a capo sono del
        // TOML, che non va a schermo.
        ("src/profile.rs", "{EMBEDDED}", 1),
        ("src/profile.rs", "[[group_label]]", 3),
        ("src/profile.rs", "[[recommended]]", 1),
        ("src/profile.rs", "[[pilot_aux]]", 1),
        // Due righe di coefficienti guaste del file WMM nelle prove: le colonne
        // del file sono a larghezza fissa, con gli spazi del formato COF.
        ("src/calc/wmm.rs", "-29351.8", 2),
    ];

    /// Nessun letterale di gc-core ha un a capo con rientro senza `\`, un a
    /// capo vero o tre spazi di fila, fuori da `ALLOWED`.
    #[test]
    fn gc_core_has_no_spaced_literals() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let hits = spaced_literals(root).expect("sorgenti");
        let wrong = not_allowed(&hits, ALLOWED);
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// Una voce della lista ammette esattamente i suoi casi: uno in più (un
    /// letterale nuovo nello stesso file con lo stesso inizio) o in meno è
    /// un errore, e un caso di un altro file non passa.
    #[test]
    fn an_allowed_entry_admits_exactly_its_count() {
        let hit = |file: &str, excerpt: &str| Spaced {
            file: file.to_string(),
            line: 1,
            what: THREE_SPACES,
            excerpt: excerpt.to_string(),
        };
        let allowed: &[Allowed] = &[("a.rs", "rollio", 2)];
        let two = [hit("a.rs", "rollio x"), hit("a.rs", "rollio y")];
        assert!(not_allowed(&two, allowed).is_empty());
        let three = [two[0].clone(), two[1].clone(), hit("a.rs", "rollio z")];
        assert_eq!(not_allowed(&three, allowed).len(), 1);
        assert_eq!(not_allowed(&two[..1], allowed).len(), 1);
        let other = [two[0].clone(), two[1].clone(), hit("b.rs", "rollio")];
        assert_eq!(not_allowed(&other, allowed).len(), 1);
    }

    #[test]
    fn a_broken_line_and_three_spaces_are_found() {
        let q = '"';
        // A capo senza `\` e rientro: il caso del task 25.
        let src = format!("let a = 1;\nlet s = {q}uno\n{}due{q};\n", sp(8));
        assert_eq!(found(&src), [(2, BROKEN_LINE), (2, THREE_SPACES)]);
        // Con `\` il rientro non entra nel testo.
        let src = format!("let s = {q}uno \\\n{}due{q};\n", sp(8));
        assert!(found(&src).is_empty());
        // Tre spazi in una riga sola; due no.
        let src = format!("f({q}a{}b{q});\nf({q}a{}b{q});\n", sp(3), sp(2));
        assert_eq!(found(&src), [(1, THREE_SPACES)]);
        // A capo vero senza rientro (alla colonna 0, o in fondo): anche lui
        // resta nel testo.
        let src = format!("f({q}a\nb{q});\n");
        assert_eq!(found(&src), [(1, REAL_NEWLINE)]);
        let src = format!("f({q}a\n{q});\n");
        assert_eq!(found(&src), [(1, REAL_NEWLINE)]);
        // Le righe contano anche dopo le continuazioni.
        let src = format!("f({q}a \\\n{}b{q});\nf({q}x{}y{q});\n", sp(4), sp(3));
        assert_eq!(found(&src), [(3, THREE_SPACES)]);
    }

    #[test]
    fn comments_chars_and_lifetimes_are_skipped() {
        let q = '"';
        let src = format!(
            "// {q}a{}b{q}\n/* {q}a{}b{q} /* annidato */ {q}c{}d{q} */\n\
             let c = '{q}'; let e = '\\''; fn f<'a>(x: &'a str) {{}}\nf({q}x{}y{q});\n",
            sp(3),
            sp(3),
            sp(3),
            sp(3)
        );
        assert_eq!(found(&src), [(4, THREE_SPACES)]);
    }

    #[test]
    fn raw_and_byte_strings_are_looked_at() {
        let q = '"';
        let src = format!(
            "f(r#{q}a{}b{q}#);\nf(br{q}x\n{}y{q});\nf(b{q}c{}d{q});\n",
            sp(3),
            sp(2),
            sp(3)
        );
        assert_eq!(
            found(&src),
            [(1, THREE_SPACES), (2, BROKEN_LINE), (4, THREE_SPACES)]
        );
        // Un identificatore che finisce con `r` non apre una stringa grezza.
        let src = format!("let for_r = 1; f(writer{q}{q});");
        assert!(found(&src).is_empty());
    }
}
