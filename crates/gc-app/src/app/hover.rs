//! Lo sfarfallio con il puntatore che si muove: l'applicazione intera, senza
//! finestra, con il puntatore portato giro dopo giro su tutta la finestra (il
//! binario e le sue voci, il riquadro di collegamento, la barra in alto con le pill e
//! la scelta del tema, il corpo di ogni pagina), in ogni stato del collegamento, nei
//! due temi e alle due finestre.
//!
//! Fra un giro e il successivo di un puro movimento del puntatore può cambiare solo
//! il widget sotto il puntatore (il colore dell'evidenza, la cornice del pulsante):
//! ogni altra forma resta dov'è, grande com'è. E nessun disegno si vede per un solo
//! giro: il giro del movimento è uguale al giro dopo, fermo.

use eframe::egui::epaint::ClippedShape;
use eframe::egui::{pos2, vec2, Event, FullOutput, Pos2, Rect, Shape, Vec2};

use super::frames::{
    clock_free, counts_seconds, first_difference, link_states, pages, print, single_texts, Run,
};
use crate::theme::ThemeKind;

/// Le forme di un disegno senza i colori: tipo, posto e grandezza (per un testo, le
/// sue parole), e il ritaglio, ciascuna con il suo rettangolo. Una forma senza niente
/// da vedere (riempimento e bordo trasparenti) non ha posto: comparire è avere un
/// posto.
fn geometry(output: &FullOutput) -> Vec<(String, Rect)> {
    fn walk(clip: Rect, shape: &Shape, out: &mut Vec<(String, Rect)>) {
        match shape {
            Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(clip, s, out)),
            Shape::Text(t) => {
                let rect = t.galley.rect.translate(t.pos.to_vec2());
                let text = clock_free(t.galley.text());
                // Un testo che conta i secondi cambia larghezza con le sue cifre: conta
                // solo dove comincia, come in `frames::print`.
                let key = if counts_seconds(t.galley.text()) {
                    format!("testo {text:?} {:?} {clip:?}", rect.min)
                } else {
                    format!("testo {text:?} {rect:?} {clip:?}")
                };
                out.push((key, rect));
            }
            other => {
                let rect = other.visual_bounding_rect();
                let kind = format!("{other:?}");
                let kind = kind.split(['(', ' ', '{']).next().unwrap_or("");
                out.push((format!("{kind} {rect:?} {clip:?}"), rect));
            }
        }
    }
    let mut out = Vec::new();
    for ClippedShape {
        clip_rect, shape, ..
    } in &output.shapes
    {
        walk(*clip_rect, shape, &mut out);
    }
    out
}

/// Le forme di `a` che non sono in `b`, contate con le ripetizioni.
fn missing_from(a: &[(String, Rect)], b: &[(String, Rect)]) -> Vec<(String, Rect)> {
    let mut rest: Vec<Option<&String>> = b.iter().map(|(k, _)| Some(k)).collect();
    let mut out = Vec::new();
    for (key, rect) in a {
        match rest.iter().position(|r| *r == Some(key)) {
            Some(i) => rest[i] = None,
            None => out.push((key.clone(), *rect)),
        }
    }
    out
}

/// Le forme cambiate fra due disegni: sparite e comparse.
fn changed(a: &[(String, Rect)], b: &[(String, Rect)]) -> Vec<(String, Rect)> {
    let mut out = missing_from(a, b);
    out.extend(missing_from(b, a));
    out
}

/// Quanto lontano dal puntatore sta ancora l'evidenza del widget che ha sotto.
const NEAR: f32 = 12.0;

/// Il percorso del puntatore: righe a passo `step` su tutta la finestra, una avanti
/// e una indietro, come una mano che passa sull'interfaccia.
fn path(size: Vec2, step: f32) -> Vec<Pos2> {
    let mut out = Vec::new();
    let mut y = 3.0;
    let mut forward = true;
    while y < size.y {
        let mut row = Vec::new();
        let mut x = 3.0;
        while x < size.x {
            row.push(pos2(x, y));
            x += step;
        }
        if !forward {
            row.reverse();
        }
        out.extend(row);
        forward = !forward;
        y += step;
    }
    out
}

/// Quello che il passo del puntatore da `from` ad `at` cambia lontano dal puntatore:
/// le forme sparite e comparse fra `before` e `moved` che non sono sotto il puntatore
/// e non cambiano anche da sole fra `moved` e `still`, e le scritte fisse spostate.
/// Con `fixed` contano tutte le forme; da collegati solo i rettangoli (pannelli,
/// evidenze, barre di scorrimento) e le scritte fisse, non i disegni dei dati (il
/// drone, i grafici) né i valori.
fn far_changes(
    (before, moved, still): (&FullOutput, &FullOutput, &FullOutput),
    (from, at): (Option<Pos2>, Pos2),
    fixed: bool,
) -> Vec<String> {
    let alone = changed(&geometry(moved), &geometry(still));
    // Il widget sotto il puntatore: la zona sensibile di una riga può essere più larga
    // della sua evidenza dipinta (le voci del binario hanno 10 px di margine ai lati),
    // quindi una forma conta come sua fino a `NEAR` dal puntatore.
    let under = |r: &Rect| {
        let r = r.expand(NEAR);
        r.contains(at) || from.is_some_and(|p| r.contains(p))
    };
    let far = |(key, rect): &(String, Rect)| {
        !under(rect) && alone.iter().all(|(k, _)| k != key) && (fixed || key.starts_with("Rect "))
    };
    let (old_geo, new_geo) = (geometry(before), geometry(moved));
    let mut out: Vec<String> = Vec::new();
    for (key, _) in missing_from(&old_geo, &new_geo).into_iter().filter(far) {
        out.push(format!("sparita {key}"));
    }
    for (key, _) in missing_from(&new_geo, &old_geo).into_iter().filter(far) {
        out.push(format!("comparsa {key}"));
    }
    let (old, new) = (single_texts(before), single_texts(moved));
    for (text, rect) in &new {
        if let Some(was) = old.get(text) {
            if (was.min - rect.min).length() >= 0.01 {
                out.push(format!("«{text}» da {was:?} a {rect:?}"));
            }
        }
    }
    out
}

/// Quanti giri uguali di fila dicono che il disegno si è fermato.
const SETTLED: usize = 30;

/// Giri senza puntatore finché il disegno resta uguale per `SETTLED` giri: lo
/// scorrimento del binario verso la voce scelta, in fondo all'elenco, dura più di un
/// secondo, e rallentando cambia il disegno solo ogni tanto (la sfumatura in fondo
/// all'elenco sparisce quando arriva).
fn settle(run: &mut Run, case: &str) {
    let mut last = print(&run.frame(vec![Event::PointerGone]));
    let mut same = 0;
    for _ in 0..600 {
        let now = print(&run.frame(Vec::new()));
        same = if now == last { same + 1 } else { 0 };
        if same == SETTLED {
            return;
        }
        last = now;
    }
    panic!("{case}: il disegno non si ferma");
}

/// Da collegati, un cambio lontano dal puntatore è suo solo se lo segue: per due
/// volte se ne va riportando il puntatore in `from` e torna riportandolo in `at`.
/// Un cambio dei dati (il collegamento che rallenta sotto il carico delle prove, un
/// valore che arriva) non fa questo avanti e indietro con il puntatore.
fn follows_the_pointer(
    run: &mut Run,
    before: &FullOutput,
    (from, at): (Option<Pos2>, Pos2),
) -> bool {
    let compare = |out: &FullOutput| far_changes((before, out, out), (from, at), false);
    for _ in 0..2 {
        match from {
            Some(p) => run.frame(vec![Event::PointerMoved(p)]),
            None => run.frame(vec![Event::PointerGone]),
        };
        let back = run.frame(Vec::new());
        if !compare(&back).is_empty() {
            return false;
        }
        run.frame(vec![Event::PointerMoved(at)]);
        let again = run.frame(Vec::new());
        if compare(&again).is_empty() {
            return false;
        }
    }
    true
}

/// Il puntatore passa lungo `path(size, step)` sulla pagina `page`. Con `fixed` i
/// dati non cambiano da soli: il giro del movimento è uguale al giro dopo, fermo,
/// anche nei colori, e niente lontano dal puntatore cambia (`far_changes`). Da
/// collegati i dati arrivano quando vogliono, anche fra il giro prima e quello del
/// movimento: un cambio lontano conta solo se è del puntatore, cioè se se ne va
/// riportando il puntatore dov'era.
fn sweep(run: &mut Run, page: &str, step: f32, fixed: bool, case: &str) {
    run.open(page);
    // L'avviso del firewall compare da solo dopo 5 s di attesa del drone: è già lì
    // prima del primo passo, così non arriva a metà del percorso.
    run.app.conn.set_waited(std::time::Duration::from_secs(6));
    for _ in 0..5 {
        run.frame(Vec::new());
    }
    if fixed {
        settle(run, &format!("{case} {page}"));
    }
    let mut before = run.frame(vec![Event::PointerGone]);
    let mut from: Option<Pos2> = None;
    for at in path(run.size, step) {
        let moved = run.frame(vec![Event::PointerMoved(at)]);
        let still = run.frame(Vec::new());
        if fixed {
            let (m, s) = (print(&moved), print(&still));
            assert!(
                m == s,
                "{case} {page}: il giro del puntatore in {at:?} si vede una volta sola, {}",
                first_difference(&m, &s)
            );
        }
        let wrong = far_changes((&before, &moved, &still), (from, at), fixed);
        let of_the_pointer =
            !wrong.is_empty() && (fixed || follows_the_pointer(run, &before, (from, at)));
        assert!(
            !of_the_pointer,
            "{case} {page}: il puntatore da {from:?} a {at:?} cambia forme lontane: {wrong:#?}"
        );
        before = if wrong.is_empty() {
            still
        } else {
            // Rifatto il passo dopo il ritorno: il disegno di partenza è quello di adesso.
            run.frame(vec![Event::PointerMoved(at)]);
            run.frame(Vec::new())
        };
        from = Some(at);
    }
}

/// La Panoramica, la pagina che si apre all'avvio, con il guscio intorno: il
/// puntatore a passi fitti, in ogni stato del collegamento senza dati che cambiano,
/// nei due temi e alle due finestre.
#[test]
fn the_pointer_moving_on_the_overview_changes_only_what_it_hovers() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            let mut run = Run::new(kind, size).with_tooltips();
            link_states(&mut run, |run, link| {
                let case = format!("{kind:?} {size:?} {}", link.name);
                sweep(run, "panoramica", 53.0, true, &case);
            });
        }
    }
}

/// Le altre pagine, a passi più larghi, nel tema `kind`.
fn other_pages(kind: ThemeKind) {
    for size in crate::testkit::SIZES {
        let mut run = Run::new(kind, size).with_tooltips();
        let pages: Vec<String> = pages(&run)
            .into_iter()
            .filter(|p| p != "panoramica")
            .collect();
        link_states(&mut run, |run, link| {
            for page in &pages {
                let case = format!("{kind:?} {size:?} {}", link.name);
                sweep(run, page, 97.0, true, &case);
            }
        });
    }
}

#[test]
fn the_pointer_moving_on_the_other_pages_changes_only_what_it_hovers_dark() {
    other_pages(ThemeKind::Dark);
}

#[test]
fn the_pointer_moving_on_the_other_pages_changes_only_what_it_hovers_light() {
    other_pages(ThemeKind::Light);
}

/// Da collegati, con i parametri letti e la telemetria che arriva: le forme che il
/// movimento cambia stanno sotto il puntatore o cambiano anche da sole, e nessuna
/// scritta fissa si sposta. Ogni pagina, nei due temi e alle due finestre.
#[test]
fn the_pointer_moving_while_connected_changes_only_what_it_hovers() {
    use gc_core::link::LinkState;
    use gc_core::params::Download;
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            let (run, fake) = Run::with_bench(kind, size, gc_core::sim::baseline_params(), |_| {});
            let mut run = run.with_tooltips();
            run.until(|s| *s == LinkState::Connected);
            let mut ready = false;
            for _ in 0..3000 {
                run.frame(Vec::new());
                ready = run
                    .app
                    .gcs
                    .read(|s| matches!(s.params.state(), Download::Complete));
                if ready {
                    break;
                }
            }
            assert!(ready, "parametri letti");
            let case = format!("{kind:?} {size:?} collegato");
            sweep(&mut run, "panoramica", 53.0, false, &case);
            for page in pages(&run).iter().filter(|p| *p != "panoramica") {
                sweep(&mut run, page, 97.0, false, &case);
            }
            drop(fake);
        }
    }
}

/// Il percorso va avanti su una riga e indietro sulla successiva.
#[test]
fn the_path_covers_the_window_back_and_forth() {
    let p = path(vec2(100.0, 60.0), 50.0);
    assert_eq!(
        p,
        vec![
            pos2(3.0, 3.0),
            pos2(53.0, 3.0),
            pos2(53.0, 53.0),
            pos2(3.0, 53.0)
        ]
    );
}

/// I testi di un disegno con il loro posto.
fn texts(output: &FullOutput) -> Vec<(String, Rect)> {
    geometry(output)
        .into_iter()
        .filter_map(|(key, rect)| key.starts_with("testo ").then_some((key, rect)))
        .collect()
}

/// Il tooltip del binario stretto in un disegno: il testo nuovo rispetto a `quiet`
/// (il disegno senza puntatore) che comincia vicino al bordo del binario. Un testo
/// nuovo dentro la colonna del binario è un errore: il tooltip non copre le sue icone.
fn rail_tip(now: &FullOutput, quiet: &[(String, Rect)], case: &str) -> Option<(String, Rect)> {
    let rail = super::RAIL_NARROW;
    let mut tip = None;
    for (key, rect) in missing_from(&texts(now), quiet) {
        assert!(
            rect.min.x >= rail,
            "{case}: il tooltip copre il binario: {key}"
        );
        if rect.min.x < rail + 30.0 {
            tip = Some((key, rect));
        }
    }
    tip.map(|(key, rect)| {
        let text = key
            .strip_prefix("testo \"")
            .and_then(|k| k.split("\" ").next())
            .unwrap_or(&key)
            .to_string();
        (text, rect)
    })
}

/// Il passo del puntatore lungo il binario, in punti.
const RAIL_STEP: f32 = 4.0;

/// Con la schermata di volo il binario è stretto e le sue icone dicono il nome in un
/// tooltip. Il puntatore scende lungo il binario, piano e poi di corsa (a ogni giro un
/// passo, come una mano vera):
/// - il tooltip sta accanto al binario, mai sopra le sue icone;
/// - ogni voce di `narrow_entries`, il punto e il pulsante del collegamento dicono il
///   loro tooltip;
/// - di corsa, passando da una voce alla successiva il tooltip passa da una all'altra
///   senza un giro vuoto in mezzo (un riquadro che sparisce per un giro e ricompare è
///   un lampo) e senza saltare più del passo fra le voci; lo stesso risalendo;
/// - dopo il primo tooltip, aperto con il ritardo di egui, nel tempo di grazia ogni
///   passo sotto una voce mostra subito il tooltip di quella voce, anche dopo un tratto
///   morto più corto della grazia (il margine fra il punto e il pulsante);
/// - i titoli, scendendo lungo il binario, escono nell'ordine di `narrow_entries`,
///   seguiti dal punto e dal pulsante.
#[test]
fn a_narrow_rail_tooltip_stays_beside_the_rail() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        // Ogni finestra alla scala 100 % e a quella 150 %, in un tema e nell'altro in
        // modo alterno: la prova scende e risale passo per passo e costa.
        for (i, size) in crate::testkit::SIZES.into_iter().enumerate() {
            let ppp = if (i == 0) == (kind == ThemeKind::Dark) {
                1.0
            } else {
                1.5
            };
            narrow_rail_tooltips(kind, size, ppp);
        }
    }
}

/// Un caso di `a_narrow_rail_tooltip_stays_beside_the_rail`.
fn narrow_rail_tooltips(kind: ThemeKind, size: Vec2, ppp: f32) {
    let case = format!("{kind:?} {size:?} a {ppp}");
    let mut run = Run::scaled(kind, size, ppp).with_tooltips();
    run.open("volo");
    settle(&mut run, "volo");
    let quiet = texts(&run.frame(vec![Event::PointerGone]));
    let screen = Rect::from_min_size(Pos2::ZERO, size);
    let ys: Vec<f32> = (0..)
        .map(|i| 2.0 + RAIL_STEP * i as f32)
        .take_while(|y| *y < size.y - 2.0)
        .collect();
    // Piano: ogni passo aspetta, e quello che c'è sotto il puntatore è il tooltip vero
    // di quel punto (con tutto il tempo che serve a egui).
    let mut truth: Vec<Option<String>> = Vec::new();
    run.frame(vec![Event::PointerMoved(pos2(32.0, ys[0]))]);
    for y in &ys {
        run.frame(vec![Event::PointerMoved(pos2(32.0, *y))]);
        run.wait(0.1);
        let mut tip = rail_tip(&run.frame(Vec::new()), &quiet, &case);
        if tip.is_none() {
            // Il primo tooltip dopo un tratto morto vuole il ritardo di egui.
            run.wait(0.5);
            tip = rail_tip(&run.frame(Vec::new()), &quiet, &case);
        }
        if let Some((_, rect)) = &tip {
            assert!(screen.contains_rect(*rect), "{case} y={y}: fuori finestra");
        }
        truth.push(tip.map(|(text, _)| text));
    }
    let seen: std::collections::BTreeSet<&str> =
        truth.iter().flatten().map(String::as_str).collect();
    for e in crate::app::narrow_entries(&run.app.nav) {
        assert!(
            seen.contains(e.title.as_str()),
            "{case}: manca «{}»",
            e.title
        );
    }
    // Scendendo lungo il binario i tooltip escono nell'ordine delle voci, poi il punto e
    // il pulsante: la voce A col testo della B non passa.
    let mut order: Vec<&str> = Vec::new();
    for title in truth.iter().flatten().map(String::as_str) {
        if order.last() != Some(&title) {
            order.push(title);
        }
    }
    let titles: Vec<&str> = crate::app::narrow_entries(&run.app.nav)
        .iter()
        .map(|e| e.title.as_str())
        .collect();
    assert_eq!(
        order.get(..titles.len()),
        Some(titles.as_slice()),
        "{case}: l'ordine dei tooltip scendendo non è quello del binario: {order:?}"
    );
    let others: Vec<&&str> = seen
        .iter()
        .filter(|t| !run.app.nav.iter().any(|e| e.title == **t))
        .collect();
    assert_eq!(others.len(), 2, "{case}: punto e pulsante: {others:?}");
    assert!(
        others.iter().any(|t| t.ends_with(" · clic: collegamento")),
        "{case}: il pulsante del collegamento non ha il suo tooltip"
    );
    // Di corsa, giù e su.
    for down in [true, false] {
        let order: Vec<usize> = if down {
            (0..ys.len()).collect()
        } else {
            (0..ys.len()).rev().collect()
        };
        // Fuori dal binario e di nuovo dentro, sulla prima voce, con il ritardo.
        run.frame(vec![Event::PointerGone]);
        run.wait(0.6);
        let first = order[order.iter().position(|i| truth[*i].is_some()).unwrap_or(0)];
        run.frame(vec![Event::PointerMoved(pos2(32.0, ys[first]))]);
        run.wait(1.0);
        let mut last_tip: Option<(String, Rect)> = None;
        let mut idle = 0.0;
        for i in order {
            let y = ys[i];
            let now = rail_tip(
                &run.frame(vec![Event::PointerMoved(pos2(32.0, y))]),
                &quiet,
                &case,
            );
            idle = if now.is_some() {
                0.0
            } else {
                idle + 1.0 / 60.0
            };
            if let Some(want) = &truth[i] {
                // Sotto un widget: dopo un tratto morto più corto della grazia il tooltip
                // c'è subito; dopo uno più lungo il ritardo è quello di egui.
                if last_tip.is_some() && idle < 0.15 {
                    let tip = now.as_ref().map(|(t, _)| t);
                    assert_eq!(
                        tip,
                        Some(want),
                        "{case} y={y} {}: tooltip sbagliato o giro senza tooltip",
                        if down { "giù" } else { "su" }
                    );
                }
            }
            if let (Some((_, a)), Some((_, b))) = (&last_tip, &now) {
                assert!(
                    (a.min.y - b.min.y).abs() <= crate::widgets::NAV_ROW + 1.0,
                    "{case} y={y}: il tooltip salta da {a:?} a {b:?}"
                );
            }
            if now.is_some() {
                last_tip = now;
            }
        }
    }
}

/// Il tooltip aperto in un disegno: il testo (fra `want`), quanto sta scritto e il
/// riquadro (il più piccolo nuovo che contiene il testo). `None`: nessun tooltip.
fn wide_tip(now: &FullOutput, quiet: &[(String, Rect)], want: &[String]) -> Option<(String, Rect)> {
    let count = |texts: &[(String, Rect)], text: &str| {
        let key = format!("testo {text:?} ");
        texts.iter().filter(|(k, _)| k.starts_with(&key)).count()
    };
    let shown = texts(now);
    let quiet_texts: Vec<(String, Rect)> = quiet
        .iter()
        .filter(|(k, _)| k.starts_with("testo "))
        .cloned()
        .collect();
    let text = want
        .iter()
        .find(|text| count(&shown, text) > count(&quiet_texts, text))?;
    let key = format!("testo {text:?} ");
    let (_, written) = shown.iter().find(|(k, _)| k.starts_with(&key))?;
    let geo = geometry(now);
    let frame = missing_from(&geo, quiet)
        .into_iter()
        .filter(|(k, r)| k.starts_with("Rect ") && r.contains_rect(*written))
        .map(|(_, r)| r)
        .min_by(|a, b| a.area().total_cmp(&b.area()))?;
    Some((text.clone(), frame))
}

/// La voce numerata del binario largo sotto il puntatore in un disegno: l'evidenza
/// (un rettangolo nuovo rispetto a `quiet`, alto `NAV_ROW` a 10 punti dal bordo) e il
/// numero scritto nella sua riga.
fn hovered_row(out: &FullOutput, quiet: &[(String, Rect)]) -> Option<(Rect, u32)> {
    let row = missing_from(&geometry(out), quiet)
        .into_iter()
        .map(|(_, r)| r)
        .find(|r| {
            (r.height() - crate::widgets::NAV_ROW).abs() < 1.0
                && (r.min.x - 10.0).abs() < 1.0
                && r.width() > 150.0
        })?;
    let number = texts(out).into_iter().find_map(|(key, r)| {
        let text = key.strip_prefix("testo \"")?.split("\" ").next()?;
        if r.min.x < super::RAIL_WIDTH && row.y_range().contains(r.center().y) {
            text.parse::<u32>().ok()
        } else {
            None
        }
    })?;
    Some((row, number))
}

/// Le voci numerate del binario largo che si raggiungono tutte, dall'alto: il puntatore
/// scende per l'elenco un passo ogni 17 punti. Al più `most` voci.
fn wide_rows(run: &mut Run, quiet: &[(String, Rect)], most: usize) -> Vec<Rect> {
    let mut rows: Vec<Rect> = Vec::new();
    let mut y = 50.0;
    while y < run.size.y - 2.0 && rows.len() < most {
        y += 17.0;
        let out = run.frame(vec![Event::PointerMoved(pos2(100.0, y))]);
        let Some((row, _)) = hovered_row(&out, quiet) else {
            continue;
        };
        if rows.iter().any(|r| (r.min.y - row.min.y).abs() < 1.0) {
            continue;
        }
        // Una voce in parte sotto il collegamento non si raggiunge tutta: si scarta.
        let low = run.frame(vec![Event::PointerMoved(pos2(100.0, row.max.y - 1.5))]);
        if hovered_row(&low, quiet).is_some_and(|(r, _)| (r.min.y - row.min.y).abs() < 1.0) {
            rows.push(row);
        }
    }
    rows.sort_by(|a, b| a.min.y.total_cmp(&b.min.y));
    rows
}

/// Con i pezzi letti le voci numerate del binario largo dicono il loro stato in un
/// tooltip. Il puntatore sta fermo sulla prima voce numerata in vista (il tooltip si
/// apre) e poi scende un passo a giro fino alla quarta e risale; lo stesso con le ultime quattro
/// voci in vista (in fondo l'elenco, nella finestra bassa, lascia il riquadro vicino al
/// fondo della finestra). A ogni giro, sotto
/// una voce numerata:
/// - il tooltip c'è ed è quello della voce sotto il puntatore (un giro senza tooltip
///   fra due voci è un lampo);
/// - il riquadro sta dentro la finestra, con bordo sinistro e larghezza uguali per
///   tutte le voci (`RAIL_TIP_WIDTH`: cambia solo il testo, non la forma) e la cima
///   che salta al più di una voce fra un giro e il successivo.
#[test]
fn a_wide_rail_tooltip_follows_the_row_with_a_fixed_box() {
    for size in crate::testkit::SIZES {
        wide_rail_tooltips(ThemeKind::Dark, size);
    }
}

/// Lo stesso nel tema chiaro.
#[test]
#[ignore = "lenta: il simulatore con giri veri, la lancia il coordinatore all'unione"]
fn a_wide_rail_tooltip_follows_the_row_with_a_fixed_box_light() {
    for size in crate::testkit::SIZES {
        wide_rail_tooltips(ThemeKind::Light, size);
    }
}

/// Un caso di `a_wide_rail_tooltip_follows_the_row_with_a_fixed_box`.
fn wide_rail_tooltips(kind: ThemeKind, size: Vec2) {
    let case = format!("{kind:?} {size:?}");
    let mut run = super::frames::simulating(kind, size, 1.0, "panoramica").with_tooltips();
    // Con il simulatore i dati arrivano sempre: il disegno non si ferma, e il tooltip si
    // riconosce dal suo testo (lo stato del pezzo), non da un disegno fermo.
    run.wait(0.5);
    let t = crate::theme::tokens(kind);
    let state = |id: &str| -> Option<String> {
        let pieces = run.app.pieces.as_ref()?;
        let r = pieces.iter().find(|p| p.id == id)?;
        Some(format!(
            "{}: {}",
            crate::widgets::status_look(&t, r.status).word,
            r.detail
        ))
    };
    let by_number: Vec<(u32, String)> = run
        .app
        .nav
        .iter()
        .filter_map(|e| Some((u32::from(e.number?), state(&e.id)?)))
        .collect();
    let want: Vec<String> = by_number.iter().map(|(_, text)| text.clone()).collect();
    // L'elenco scorre alla fine, dove stanno le voci numerate anche nella finestra bassa.
    run.app.rail.first = usize::MAX;
    run.wait(0.2);
    let quiet = geometry(&run.frame(vec![Event::PointerGone]));
    let all = wide_rows(&mut run, &quiet, usize::MAX);
    assert!(all.len() >= 2, "{case}: meno di due voci numerate in vista");
    // Le prime quattro voci e le ultime quattro: in fondo il riquadro, più alto della
    // voce, può ribaltarsi in alto (`RectAlign::RIGHT_END`) e deve stare nella finestra.
    let ends = [
        &all[..all.len().min(4)],
        &all[all.len().saturating_sub(4)..],
    ];
    let screen = Rect::from_min_size(Pos2::ZERO, size);
    let mut boxed: Option<Rect> = None;
    for (rows, down) in ends.into_iter().flat_map(|r| [(r, true), (r, false)]) {
        let way = if down { "giù" } else { "su" };
        let (top, bottom) = (rows[0].center().y, rows[rows.len() - 1].center().y);
        let (from, to) = if down { (top, bottom) } else { (bottom, top) };
        run.frame(vec![Event::PointerGone]);
        run.wait(0.6);
        run.frame(vec![Event::PointerMoved(pos2(100.0, from))]);
        run.wait(1.0);
        let steps = ((to - from).abs() / RAIL_STEP).ceil() as usize;
        let mut before: Option<Rect> = None;
        for n in 0..=steps {
            let y = from + (to - from) * n as f32 / steps as f32;
            let out = run.frame(vec![Event::PointerMoved(pos2(100.0, y))]);
            let Some((text, frame)) = wide_tip(&out, &quiet, &want) else {
                panic!("{case} y={y} {way}: giro senza tooltip");
            };
            let (_, number) = hovered_row(&out, &quiet).unwrap_or((Rect::NOTHING, 0));
            let tip = by_number.iter().find(|(n, _)| *n == number).map(|(_, t)| t);
            assert_eq!(
                Some(&text),
                tip,
                "{case} y={y} {way}: tooltip di un'altra voce"
            );
            assert!(
                screen.contains_rect(frame),
                "{case} y={y} {way}: fuori finestra {frame:?}"
            );
            let fixed = *boxed.get_or_insert(frame);
            assert!(
                (frame.min.x - fixed.min.x).abs() < 0.5
                    && (frame.width() - fixed.width()).abs() < 0.5,
                "{case} y={y} {way}: il riquadro cambia bordo o larghezza: {fixed:?} poi {frame:?}"
            );
            if let Some(b) = before {
                assert!(
                    (frame.min.y - b.min.y).abs() <= crate::widgets::NAV_ROW + 1.0,
                    "{case} y={y} {way}: il riquadro salta da {b:?} a {frame:?}"
                );
            }
            before = Some(frame);
        }
    }
}

/// Il puntatore che entra nella finestra da fuori (`PointerGone` prima) e va da `from`
/// a `to` a `speed` punti a giro: i punti del percorso.
fn glide(from: Pos2, to: Pos2, speed: f32) -> Vec<Pos2> {
    let steps = ((to - from).length() / speed).ceil().max(1.0) as usize;
    (0..=steps)
        .map(|n| from + (to - from) * (n as f32 / steps as f32))
        .collect()
}

/// I testi di un disegno, ordinati, senza il posto: quello che si legge.
fn words(output: &FullOutput) -> Vec<String> {
    let mut words: Vec<String> = crate::testkit::shapes(&output.shapes)
        .texts
        .into_iter()
        .map(|d| clock_free(&d.text))
        .collect();
    words.sort();
    words
}

/// Il puntatore entra da fuori e attraversa di passaggio, un passo a giro: lungo il
/// percorso `points` nessuna forma lontana dal puntatore cambia (`far_changes`), il
/// giro del movimento è uguale al giro dopo fermo, e nessun testo nuovo compare (il
/// tooltip vuole il puntatore fermo per il ritardo di egui; sulle voci del binario e
/// sulla pagina l'unico effetto del puntatore è l'evidenza, che non ha testo).
fn crossing(run: &mut Run, page: &str, points: &[Pos2], case: &str) {
    run.open(page);
    run.app.conn.set_waited(std::time::Duration::from_secs(6));
    for _ in 0..5 {
        run.frame(Vec::new());
    }
    settle(run, &format!("{case} {page}"));
    let quiet = words(&run.frame(vec![Event::PointerGone]));
    run.frame(vec![Event::PointerGone]);
    let mut before = run.frame(vec![Event::PointerGone]);
    let mut from: Option<Pos2> = None;
    for at in points {
        let moved = run.frame(vec![Event::PointerMoved(*at)]);
        assert_eq!(
            words(&moved),
            quiet,
            "{case} {page}: un testo nuovo o sparito di passaggio in {at:?}"
        );
        let still = run.frame(Vec::new());
        let (m, s) = (print(&moved), print(&still));
        assert!(
            m == s,
            "{case} {page}: il giro del puntatore in {at:?} si vede una volta sola, {}",
            first_difference(&m, &s)
        );
        let wrong = far_changes((&before, &moved, &still), (from, *at), true);
        assert!(
            wrong.is_empty(),
            "{case} {page}: da {from:?} a {at:?} cambia lontano dal puntatore: {wrong:#?}"
        );
        before = still;
        from = Some(*at);
    }
}

/// Entrando da fuori, nei due temi: attraverso il binario largo verso la pagina, e
/// direttamente sulla pagina del joypad (il riquadro «Prima del volo»). La finestra
/// minima nel tema scuro e quella di partenza nel chiaro: il passo è largo, i giri
/// pochi.
#[test]
fn the_pointer_entering_from_outside_flashes_nothing() {
    for (kind, size) in [
        (ThemeKind::Dark, crate::testkit::SIZES[0]),
        (ThemeKind::Light, crate::testkit::SIZES[1]),
    ] {
        let case = format!("{kind:?} {size:?}");
        let mut run = Run::new(kind, size).with_tooltips();
        let mut path = glide(pos2(1.0, 90.0), pos2(150.0, 520.0), 30.0);
        path.extend(glide(pos2(150.0, 520.0), pos2(700.0, 520.0), 30.0));
        crossing(&mut run, "panoramica", &path, &case);
        let mut path = glide(pos2(1.0, 300.0), pos2(700.0, 300.0), 40.0);
        path.extend(glide(pos2(700.0, 300.0), pos2(700.0, 560.0), 40.0));
        crossing(&mut run, crate::pages::joypad::ID, &path, &case);
    }
}

/// Le forme di un disegno per cercare i lampi: i testi con il loro posto (senza
/// l'orologio) e i rettangoli arrotondati a 4 punti, così un'animazione lenta (la barra
/// di scorrimento che compare) non conta come una forma nuova a ogni giro.
fn flash_shapes(output: &FullOutput) -> Vec<String> {
    geometry(output)
        .into_iter()
        .map(|(key, rect)| {
            if key.starts_with("testo ") {
                key
            } else {
                let q = |v: f32| (v / 4.0).round() as i32;
                format!(
                    "{} {} {} {} {}",
                    key.split(' ').next().unwrap_or(""),
                    q(rect.min.x),
                    q(rect.min.y),
                    q(rect.max.x),
                    q(rect.max.y)
                )
            }
        })
        .collect()
}

/// Entrare da fuori finestra cambia anche il fuoco (`WindowFocused`, letto per il joypad
/// e le fasce) e, con un joypad che appare o sparisce, la fascia d'allarme compare,
/// cambia o sparisce nello stesso giro (lo stato del pilota lo impone `status_override`:
/// il fuoco non lo cambia davvero). Due difese:
/// - il banco lascia a egui fino a 6 passate e le conta: eframe ne concede 2, e una
///   richiesta di rifare il giro oltre la seconda è rifiutata e lascia a schermo il giro
///   a metà; nessun giro dell'ingresso (né dei tre dopo) deve farne più di 2;
/// - nessun testo o rettangolo compare o sparisce per un solo giro: dal giro prima
///   dell'ingresso a quello assestato, un giro non è mai diverso fra due giri uguali.
///
/// I giri dell'ingresso e dei dopo stanno fermi col puntatore, così l'evidenza di una
/// voce non conta come forma nuova.
#[test]
fn entering_with_a_focus_change_and_a_band_leaves_no_half_frame() {
    use crate::banner::tests::{lost, quiet, with_battery};
    // La disposizione non cambia da un tema all'altro: il tema scuro basta.
    let kind = ThemeKind::Dark;
    for size in crate::testkit::SIZES {
        for page in ["panoramica", crate::pages::joypad::ID] {
            let mut run = Run::new(kind, size).with_tooltips();
            let case = format!("{kind:?} {size:?} {page}");
            run.ctx.options_mut(|o| {
                if let Ok(six) = 6.try_into() {
                    o.max_passes = six;
                }
            });
            run.app.status_override = Some(quiet());
            run.open(page);
            settle(&mut run, &case);
            // Tutti i sei passaggi fra niente, una fascia e due fasce, in un giro solo:
            // ogni passaggio parte da dove è finito il precedente, già assestato.
            let states = [
                ("niente", quiet()),
                ("joypad perso", lost()),
                ("batteria", with_battery(18, Some(true))),
            ];
            let walk = [0, 1, 2, 0, 2, 1, 0];
            for pair in walk.windows(2) {
                let ((from_name, _), (to_name, to)) = (&states[pair[0]], &states[pair[1]]);
                run.frame(vec![Event::WindowFocused(false), Event::PointerGone]);
                let mut frames = vec![run.frame(vec![Event::PointerGone])];
                run.app.status_override = Some(to.clone());
                let label = format!("{case} {from_name} -> {to_name}");
                let mut events = vec![
                    Event::WindowFocused(true),
                    Event::PointerMoved(pos2(120.0, 300.0)),
                ];
                for n in 0..4 {
                    let out = run.frame(std::mem::take(&mut events));
                    let passes = out.platform_output.num_completed_passes;
                    assert!(
                        passes <= 2,
                        "{label}, giro {n}: {passes} passate, eframe ne concede 2: {:?}",
                        out.platform_output.request_discard_reasons
                    );
                    frames.push(out);
                }
                frames.push(settle_frame(&mut run, &label));
                let shapes: Vec<Vec<String>> = frames.iter().map(flash_shapes).collect();
                // Un lampo è un giro diverso fra due giri uguali (A, B, A): la fascia
                // che scende per più giri (A, B, C) è un'animazione e non conta.
                for k in 1..shapes.len() - 1 {
                    let set = |j: usize| -> std::collections::BTreeSet<&String> {
                        shapes[j].iter().collect()
                    };
                    assert!(
                            set(k) == set(k - 1) || set(k - 1) != set(k + 1),
                            "{label}, giro {}: un disegno diverso fra due uguali: compare o sparisce per un giro solo",
                            k - 1
                        );
                }
            }
        }
    }
}

/// Giri fermi fino al disegno assestato: la fascia e la barra di scorrimento animano in
/// 0,2 s, quaranta giri bastano, e gli ultimi due devono essere uguali.
fn settle_frame(run: &mut Run, case: &str) -> FullOutput {
    for _ in 0..20 {
        run.frame(Vec::new());
    }
    let (a, b) = (run.frame(Vec::new()), run.frame(Vec::new()));
    let (pa, pb) = (print(&a), print(&b));
    assert!(
        pa == pb,
        "{case}: il disegno non si ferma, {}",
        first_difference(&pa, &pb)
    );
    b
}
