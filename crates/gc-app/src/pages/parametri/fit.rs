//! Testi interi: la pagina non accorcia mai un testo con i puntini e non lo spezza a
//! metà di una parola (DESIGN.md, Tabella dei parametri). Un testo o sta su una riga,
//! o va a capo tra due parole nello spazio che ha, o lascia il posto a una forma
//! breve intera scelta da chi lo mostra.

use std::sync::Arc;

use eframe::egui::text::LayoutJob;
use eframe::egui::{Color32, FontId, Galley, Painter};

/// Le righe di `galley` vanno a capo solo tra due parole (o dove il testo ha un a
/// capo suo): nessuna parola è spezzata.
pub fn breaks_between_words(galley: &Galley) -> bool {
    galley.rows.windows(2).all(|pair| {
        pair[0].ends_with_newline
            || pair[0].row.text().ends_with(char::is_whitespace)
            || pair[1].row.text().starts_with(char::is_whitespace)
    })
}

/// Il testo su una riga sola, intero, largo quanto serve.
pub fn whole(painter: &Painter, text: &str, font: FontId, color: Color32) -> Arc<Galley> {
    painter.layout_no_wrap(text.to_string(), font, color)
}

/// `job` composto nella larghezza `width`, a capo solo tra parole e in al più `rows`
/// righe; `None` se così non ci sta.
pub fn wrapped_job(
    painter: &Painter,
    mut job: LayoutJob,
    width: f32,
    rows: usize,
) -> Option<Arc<Galley>> {
    job.wrap.max_width = width.max(1.0);
    job.wrap.max_rows = usize::MAX;
    job.wrap.break_anywhere = false;
    let galley = painter.layout_job(job);
    let fits = galley.rows.len() <= rows
        && !galley.elided
        && breaks_between_words(&galley)
        && galley.size().x <= width + 0.5;
    fits.then_some(galley)
}

/// Il testo nella larghezza `width`, a capo solo tra parole, in al più `rows` righe;
/// `None` se così non ci sta.
pub fn wrapped(
    painter: &Painter,
    text: &str,
    font: FontId,
    color: Color32,
    width: f32,
    rows: usize,
) -> Option<Arc<Galley>> {
    let job = LayoutJob::simple(text.to_string(), font, color, width.max(1.0));
    wrapped_job(painter, job, width, rows)
}

/// Il testo nella larghezza `width`, a capo tra parole su quante righe servono. Una
/// parola più larga di `width` (non succede con i testi della pagina, che hanno lo
/// spazio per la parola più lunga) resta intera e sporge: le prove la trovano.
pub fn paragraph(
    painter: &Painter,
    text: &str,
    font: FontId,
    color: Color32,
    width: f32,
) -> Arc<Galley> {
    wrapped(painter, text, font.clone(), color, width, usize::MAX)
        .unwrap_or_else(|| whole(painter, text, font, color))
}

#[cfg(test)]
mod tests {
    use eframe::egui;

    use super::*;
    use crate::theme::{self, Face};

    #[test]
    fn a_text_wraps_only_between_words_or_gives_up() {
        let ctx = egui::Context::default();
        theme::install_fonts(&ctx);
        // Il primo passo applica i caratteri, il secondo misura.
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                let painter = ui.painter();
                let font = Face::Body.font(13.0);
                let text = "4 · Analog Voltage and Current";
                let one = whole(painter, text, font.clone(), Color32::WHITE);
                // Ci sta su una riga: una riga.
                let g = wrapped(painter, text, font.clone(), Color32::WHITE, one.size().x, 1);
                assert_eq!(g.map(|g| g.rows.len()), Some(1));
                // Metà larghezza: due righe, tra due parole.
                // Più stretta: più righe, ognuna tra due parole, e non meno.
                let half = one.size().x * 0.6;
                let g = wrapped(
                    painter,
                    text,
                    font.clone(),
                    Color32::WHITE,
                    half,
                    usize::MAX,
                )
                .expect("a capo tra parole");
                let rows = g.rows.len();
                assert!(rows >= 2);
                assert!(breaks_between_words(&g));
                assert!(g.size().x <= half + 0.5);
                let fewer = wrapped(painter, text, font.clone(), Color32::WHITE, half, rows - 1);
                assert!(fewer.is_none());
                // Una parola più larga dello spazio non si spezza: niente.
                let word = whole(painter, "Analog", font.clone(), Color32::WHITE)
                    .size()
                    .x;
                assert!(wrapped(painter, text, font, Color32::WHITE, word - 2.0, 9).is_none());
            });
            output.textures_delta.clear();
        }
    }
}
