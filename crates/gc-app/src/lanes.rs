//! Le due corsie dei grafici di Stato: una serie di campioni per ognuna, con la
//! stessa scala, la linea neutra e la lettura al passaggio del mouse.

use std::collections::VecDeque;

use eframe::egui::{pos2, vec2, Align2, Sense, Shape, Stroke, Ui};

use crate::fmt::{num, MISSING};
use crate::theme::{Face, Tokens};

/// Quanto indietro arrivano i grafici e le variazioni, in tempo della scheda.
const WINDOW_MS: u64 = 10_000;
/// Metri di quota per ettopascal di pressione, vicino al livello del mare.
const M_PER_HPA: f32 = -8.43;

const GRAPH_HEIGHT: f32 = 290.0;
const LEFT: f32 = 50.0;
const RIGHT: f32 = 10.0;
const TOP: f32 = 4.0;
const AXIS: f32 = 24.0;
const GAP: f32 = 8.0;
const LINE_WIDTH: f32 = 1.5;

/// Una serie di campioni con l'istante di ognuno sulla scheda, in ms.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Lane {
    pub values: VecDeque<f32>,
    pub at_ms: VecDeque<u64>,
}

impl Lane {
    /// Svuota la corsia: il suo sensore non manda più campioni.
    pub fn clear(&mut self) {
        self.values.clear();
        self.at_ms.clear();
    }

    fn pop_front(&mut self) {
        self.values.pop_front();
        self.at_ms.pop_front();
    }

    /// Variazione: deviazione standard dei punti, ma solo da due punti in su
    /// (con uno solo "0" direbbe che il segnale è fermo, e non lo si sa).
    pub fn spread(&self) -> Option<f32> {
        (self.values.len() >= 2).then(|| Lanes::stats(&self.values).1)
    }

    /// Il punto il cui istante è più vicino a `at_ms`.
    fn nearest(&self, at_ms: u64) -> Option<usize> {
        (0..self.at_ms.len()).min_by_key(|&k| self.at_ms[k].abs_diff(at_ms))
    }
}

/// Le due corsie di un grafico: ognuna ha i suoi campioni e i suoi istanti, perché
/// i due sensori non arrivano insieme e uno può tacere. Un punto per campione
/// nuovo, mai uno per fotogramma: altrimenti i valori si ripeterebbero e la
/// variazione degli ultimi 10 s sarebbe falsa.
#[derive(Debug, Clone, PartialEq)]
pub struct Lanes {
    pub a: Lane,
    pub b: Lane,
    /// Punti al massimo per corsia, qualunque sia la frequenza dei campioni.
    pub cap: usize,
}

impl Lanes {
    pub fn new(cap: usize) -> Lanes {
        Lanes {
            a: Lane::default(),
            b: Lane::default(),
            cap,
        }
    }

    /// La corsia 0 (`a`) o 1 (`b`).
    pub fn lane(&self, index: usize) -> &Lane {
        if index == 0 {
            &self.a
        } else {
            &self.b
        }
    }

    fn lane_mut(&mut self, index: usize) -> &mut Lane {
        if index == 0 {
            &mut self.a
        } else {
            &mut self.b
        }
    }

    pub fn clear(&mut self) {
        self.a.clear();
        self.b.clear();
    }

    /// L'istante più recente tra le due corsie: la finestra finisce lì.
    pub fn newest(&self) -> Option<u64> {
        self.a.at_ms.back().max(self.b.at_ms.back()).copied()
    }

    /// Aggiunge un punto a una corsia.
    /// Se il tempo della scheda di quella corsia torna indietro, la scheda si è
    /// riavviata e le due corsie ripartono da zero.
    /// Poi, in tutte e due le corsie, si tolgono i punti più vecchi di 10 s
    /// rispetto al campione più recente, così una corsia che tace si svuota da sola.
    pub fn push(&mut self, index: usize, at_ms: u64, value: f32) {
        if self
            .lane(index)
            .at_ms
            .back()
            .is_some_and(|&last| at_ms < last)
        {
            self.clear();
        }
        let cap = self.cap;
        let lane = self.lane_mut(index);
        lane.values.push_back(value);
        lane.at_ms.push_back(at_ms);
        while lane.at_ms.len() > cap {
            lane.pop_front();
        }
        let Some(newest) = self.newest() else { return };
        for lane in [&mut self.a, &mut self.b] {
            while lane
                .at_ms
                .front()
                .is_some_and(|&first| newest - first > WINDOW_MS)
            {
                lane.pop_front();
            }
        }
    }

    /// Media e deviazione standard della popolazione (zero se non ci sono punti).
    pub fn stats(v: &VecDeque<f32>) -> (f32, f32) {
        if v.is_empty() {
            return (0.0, 0.0);
        }
        let n = v.len() as f32;
        let mean = v.iter().sum::<f32>() / n;
        let var = v.iter().map(|x| (x - mean) * (x - mean)).sum::<f32>() / n;
        (mean, var.sqrt())
    }

    /// Da serie di pressioni in hPa a quote in m rispetto alla media della
    /// finestra di ogni corsia: `Δh ≈ −8,43 m/hPa × Δp`.
    pub fn altitude(&self) -> Lanes {
        let relative = |lane: &Lane| {
            let (mean, _) = Lanes::stats(&lane.values);
            Lane {
                values: lane.values.iter().map(|p| M_PER_HPA * (p - mean)).collect(),
                at_ms: lane.at_ms.clone(),
            }
        };
        Lanes {
            a: relative(&self.a),
            b: relative(&self.b),
            cap: self.cap,
        }
    }
}

/// Posizione orizzontale di un istante: la finestra finisce a destra sul campione più recente.
fn x_at(at_ms: u64, newest: u64, left: f32, width: f32) -> f32 {
    let back = newest.saturating_sub(at_ms) as f32 / WINDOW_MS as f32;
    left + width - back * width
}

/// Due corsie con la stessa scala `±limit` e una linea neutra da 1,5 px per
/// ciascuna. Sopra ogni corsia stanno due righe: il nome intero del sensore e
/// "varia X unità"; al passaggio del mouse, a destra della seconda riga, il
/// valore del campione più vicino, mentre nella corsia compaiono una riga
/// verticale e un punto. Nessun testo sta sulle linee e la forma delle righe non
/// cambia mai. Senza campioni il grafico dice "Nessun dato in arrivo".
pub fn draw_lanes(
    ui: &mut Ui,
    lanes: &Lanes,
    limit: f32,
    unit: &str,
    names: [&str; 2],
    decimals: usize,
    t: &Tokens,
) {
    let (rect, response) =
        ui.allocate_exact_size(vec2(ui.available_width(), GRAPH_HEIGHT), Sense::hover());
    let painter = ui.painter_at(rect);
    let Some(newest) = lanes.newest() else {
        painter.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "Nessun dato in arrivo",
            Face::Body.font(13.0),
            t.tx3,
        );
        return;
    };
    let plot_w = rect.width() - LEFT - RIGHT;
    let x0 = rect.left() + LEFT;
    let name_galleys =
        names.map(|n| painter.layout(n.to_string(), Face::Semibold.font(12.5), t.tx, plot_w));
    let spread_galleys = [&lanes.a, &lanes.b].map(|lane| {
        let spread = lane.spread().map_or_else(
            || MISSING.to_string(),
            |s| num(Some(f64::from(s)), decimals + 1),
        );
        painter.layout_no_wrap(
            format!("varia {spread} {unit}"),
            Face::Semibold.font(12.5),
            t.tx,
        )
    });
    let tallest = |heights: Vec<f32>| heights.into_iter().fold(0.0, f32::max);
    let strip = tallest(name_galleys.iter().map(|g| g.size().y).collect())
        + tallest(spread_galleys.iter().map(|g| g.size().y).collect())
        + 8.0;
    let lane_h = (rect.height() - TOP - AXIS - GAP - 2.0 * strip) / 2.0;
    // Il campione più vicino al mouse, nel tempo della scheda.
    let hover_ms = response
        .hover_pos()
        .filter(|p| p.x >= x0 && p.x <= x0 + plot_w)
        .map(|p| {
            let back_ms = ((x0 + plot_w - p.x) / plot_w * WINDOW_MS as f32) as u64;
            newest.saturating_sub(back_ms)
        });

    for (j, name) in name_galleys.into_iter().enumerate() {
        let lane = lanes.lane(j);
        let strip_top = rect.top() + TOP + j as f32 * (strip + lane_h + GAP);
        let top = strip_top + strip;
        let mid = top + lane_h / 2.0;
        let y_of = |v: f32| mid - v.clamp(-limit, limit) / limit * (lane_h / 2.0);
        for v in [limit, 0.0, -limit] {
            let y = y_of(v).round() + 0.5;
            painter.line_segment(
                [pos2(x0, y), pos2(x0 + plot_w, y)],
                Stroke::new(1.0, t.line),
            );
            painter.text(
                pos2(x0 - 6.0, y),
                Align2::RIGHT_CENTER,
                num(Some(f64::from(v)), decimals),
                Face::Num.font(11.0),
                t.tx3,
            );
        }
        let points = lane
            .at_ms
            .iter()
            .zip(lane.values.iter())
            .map(|(&at, &v)| pos2(x_at(at, newest, x0, plot_w), y_of(v)))
            .collect();
        painter.add(Shape::line(points, Stroke::new(LINE_WIDTH, t.tx)));

        let name_h = name.size().y;
        painter.galley(pos2(x0, strip_top), name, t.tx);
        let spread = &spread_galleys[j];
        let row_y = strip_top + name_h + 2.0;
        painter.galley(pos2(x0, row_y), spread.clone(), t.tx);
        let Some(i) = hover_ms.and_then(|at| lane.nearest(at)) else {
            continue;
        };
        let x = x_at(lane.at_ms[i], newest, x0, plot_w).round() + 0.5;
        painter.line_segment(
            [pos2(x, top), pos2(x, top + lane_h)],
            Stroke::new(1.0, t.tx2),
        );
        painter.circle_filled(pos2(x, y_of(lane.values[i])), 3.5, t.tx);
        let readout = painter.layout_no_wrap(
            format!(
                "{} {unit}",
                num(Some(f64::from(lane.values[i])), decimals + 1)
            ),
            Face::Num.font(12.0),
            t.tx,
        );
        painter.galley(
            pos2(
                x0 + plot_w - readout.size().x,
                row_y + (spread.size().y - readout.size().y) / 2.0,
            ),
            readout,
            t.tx,
        );
    }

    // A metà della fascia dell'asse: il testo sta tutto dentro il grafico.
    let axis_y = rect.bottom() - AXIS / 2.0;
    painter.text(
        pos2(x0, axis_y),
        Align2::LEFT_CENTER,
        "−10 s",
        Face::Num.font(11.0),
        t.tx3,
    );
    painter.text(
        pos2(x0 + plot_w, axis_y),
        Align2::RIGHT_CENTER,
        "ora",
        Face::Num.font(11.0),
        t.tx3,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    fn deque(v: &[f32]) -> VecDeque<f32> {
        v.iter().copied().collect()
    }

    #[test]
    fn stats_mean_and_std() {
        let (mean, std) = Lanes::stats(&deque(&[1.0, 2.0, 3.0, 4.0]));
        assert!((mean - 2.5).abs() < 1e-6, "{mean}");
        assert!((std - 1.118).abs() < 1e-3, "{std}");
        assert_eq!(Lanes::stats(&VecDeque::new()), (0.0, 0.0));
    }

    #[test]
    fn spread_needs_two_points() {
        let mut lanes = Lanes::new(10);
        assert_eq!(lanes.a.spread(), None);
        lanes.push(0, 0, 3.0);
        assert_eq!(lanes.a.spread(), None);
        lanes.push(0, 40, 5.0);
        assert!((lanes.a.spread().expect("due punti") - 1.0).abs() < 1e-6);
    }

    #[test]
    fn push_keeps_only_the_last_10_seconds_of_samples() {
        let mut lanes = Lanes::new(1000);
        for k in 0..=500u64 {
            lanes.push(0, k * 40, k as f32);
            lanes.push(1, k * 40, -(k as f32));
        }
        // 40 ms tra un campione e l'altro: 10 s sono 250 intervalli, 251 punti.
        assert_eq!(lanes.a.at_ms.len(), 251);
        assert_eq!(lanes.a.at_ms.front(), Some(&10_000));
        assert_eq!(lanes.a.at_ms.back(), Some(&20_000));
        assert_eq!(lanes.a.values.front(), Some(&250.0));
        assert_eq!(lanes.b.values.back(), Some(&-500.0));
    }

    #[test]
    fn push_never_exceeds_the_cap() {
        let mut lanes = Lanes::new(5);
        for k in 0..20u64 {
            lanes.push(0, k, k as f32);
        }
        assert_eq!(lanes.a.values.len(), 5);
        assert_eq!(lanes.a.values.front(), Some(&15.0));
    }

    #[test]
    fn a_silent_lane_empties_while_the_other_goes_on() {
        let mut lanes = Lanes::new(1000);
        lanes.push(1, 1_000, 7.0);
        for k in 0..=300u64 {
            lanes.push(0, 1_000 + k * 40, 0.0);
        }
        // La corsia b non riceve più nulla da 12 s: è fuori dalla finestra.
        assert!(lanes.b.at_ms.is_empty());
        assert_eq!(lanes.b.spread(), None);
        assert_eq!(lanes.newest(), Some(13_000));
        assert!(!lanes.a.at_ms.is_empty());
    }

    #[test]
    fn a_board_restart_clears_both_lanes() {
        let mut lanes = Lanes::new(100);
        lanes.push(0, 50_000, 1.0);
        lanes.push(1, 50_001, 9.0);
        lanes.push(0, 50_040, 2.0);
        lanes.push(0, 300, 3.0);
        assert_eq!(lanes.a.at_ms, VecDeque::from([300]));
        assert_eq!(lanes.a.values, VecDeque::from([3.0]));
        assert!(lanes.b.at_ms.is_empty());
    }

    #[test]
    fn altitude_is_relative_to_each_lane_mean() {
        let mut lanes = Lanes::new(10);
        lanes.push(0, 0, 1000.0);
        lanes.push(0, 40, 1001.0);
        lanes.push(1, 0, 1010.0);
        lanes.push(1, 40, 1010.0);
        let alt = lanes.altitude();
        // Media 1000,5 hPa: ±0,5 hPa sono ∓4,215 m. Una corsia ferma resta a zero.
        assert!(
            (alt.a.values[0] - 4.215).abs() < 1e-3,
            "{}",
            alt.a.values[0]
        );
        assert!(
            (alt.a.values[1] + 4.215).abs() < 1e-3,
            "{}",
            alt.a.values[1]
        );
        assert!(alt.b.values.iter().all(|h| h.abs() < 1e-4));
        assert_eq!(alt.a.at_ms, lanes.a.at_ms);
    }

    #[test]
    fn nearest_picks_the_closest_sample_in_time() {
        let mut lanes = Lanes::new(10);
        for at in [100, 140, 180] {
            lanes.push(0, at, 0.0);
        }
        assert_eq!(lanes.a.nearest(150), Some(1));
        assert_eq!(lanes.a.nearest(1_000), Some(2));
        assert_eq!(Lane::default().nearest(5), None);
    }

    #[test]
    fn x_at_puts_the_newest_sample_at_the_right_edge() {
        assert_eq!(x_at(20_000, 20_000, 50.0, 400.0), 450.0);
        assert_eq!(x_at(10_000, 20_000, 50.0, 400.0), 50.0);
    }
}
