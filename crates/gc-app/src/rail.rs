//! L'elenco del binario quando non ci sta tutto (DESIGN.md, Navigation): scorre a
//! voci intere, così nessuna voce resta tagliata a metà sopra il collegamento, e la
//! voce della pagina scelta si porta in vista quando cambia la pagina o lo spazio.

/// Dove è arrivato l'elenco del binario.
#[derive(Debug, Default)]
pub struct Rail {
    /// La prima voce in vista.
    pub first: usize,
    /// La rotella non ancora diventata un passo di una voce.
    wheel: f32,
    /// La pagina e lo spazio con cui la voce scelta è stata portata in vista.
    shown: Option<(String, f32)>,
}

impl Rail {
    /// Porta in vista la voce `selected` della pagina `page` quando cambia la pagina
    /// o lo spazio `room` (la finestra si è stretta, il collegamento è cresciuto):
    /// la voce scelta non resta mai fuori dall'elenco per un cambio di misure. Tra
    /// un cambio e l'altro l'utente scorre come vuole.
    pub fn follow(&mut self, heights: &[f32], room: f32, page: &str, selected: Option<usize>) {
        let now = Some((page.to_string(), room));
        if self.shown == now {
            return;
        }
        if let Some(index) = selected {
            self.first = reveal(heights, room, self.first, index);
        }
        self.shown = now;
    }

    /// La rotella sopra l'elenco: una voce per `step` di scorrimento (in giù con
    /// `delta` negativo).
    pub fn wheel(&mut self, delta: f32, step: f32) {
        self.wheel += delta;
        while self.wheel <= -step {
            self.wheel += step;
            self.first += 1;
        }
        while self.wheel >= step {
            self.wheel -= step;
            self.first = self.first.saturating_sub(1);
        }
    }

    /// Il puntatore non è sull'elenco: la rotella avanzata non vale più.
    pub fn rest(&mut self) {
        self.wheel = 0.0;
    }
}

/// Le voci in vista: da `first` a `end` escluso, alte `height` in tutto.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Window {
    pub first: usize,
    pub end: usize,
    pub height: f32,
}

/// La prima voce più in basso da cui le voci che restano ci stanno tutte in `room`.
fn last_first(heights: &[f32], room: f32) -> usize {
    let mut used = 0.0;
    let mut first = heights.len();
    while first > 0 && used + heights[first - 1] <= room {
        used += heights[first - 1];
        first -= 1;
    }
    first.min(heights.len().saturating_sub(1))
}

/// Le voci intere che ci stanno in `room` a partire da `first` (spostata in su se
/// in fondo avanzerebbe spazio). Almeno una voce si mostra sempre.
pub fn window(heights: &[f32], room: f32, first: usize) -> Window {
    let first = first.min(last_first(heights, room));
    let mut end = first;
    let mut height = 0.0;
    while end < heights.len() && (end == first || height + heights[end] <= room) {
        height += heights[end];
        end += 1;
    }
    Window { first, end, height }
}

/// La prima voce perché `index` sia in vista: quella di adesso se lo è già,
/// altrimenti quella che la porta in cima o in fondo.
pub fn reveal(heights: &[f32], room: f32, first: usize, index: usize) -> usize {
    let now = window(heights, room, first);
    if index < now.first {
        return index;
    }
    let mut first = now.first;
    while first < index && window(heights, room, first).end <= index {
        first += 1;
    }
    first
}

/// Dove comincia la voce `index`, dall'alto dell'elenco.
pub fn top(heights: &[f32], index: usize) -> f32 {
    heights[..index].iter().sum()
}

/// La voce che comincia più vicino a `offset`.
pub fn nearest(heights: &[f32], offset: f32) -> usize {
    (0..heights.len())
        .min_by(|a, b| {
            let da = (top(heights, *a) - offset).abs();
            let db = (top(heights, *b) - offset).abs();
            da.total_cmp(&db)
        })
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Due titoli di gruppo e voci da 34, come nel binario.
    const LIST: [f32; 6] = [42.0, 34.0, 34.0, 36.0, 34.0, 34.0];

    #[test]
    fn only_whole_entries_are_shown() {
        let w = window(&LIST, 120.0, 0);
        assert_eq!((w.first, w.end, w.height), (0, 3, 110.0));
        // Tutto ci sta: dall'inizio, anche se si chiedeva più giù.
        let all: f32 = LIST.iter().sum();
        assert_eq!(window(&LIST, all, 3).first, 0);
        // In fondo non avanza spazio: la prima voce sale finché ci stanno.
        let w = window(&LIST, 110.0, 5);
        assert_eq!((w.first, w.end), (3, 6));
    }

    #[test]
    fn the_chosen_entry_is_brought_into_view() {
        // In vista c'è già: non si muove niente.
        assert_eq!(reveal(&LIST, 120.0, 0, 2), 0);
        // Sotto: l'elenco sale finché è l'ultima in vista.
        let first = reveal(&LIST, 120.0, 0, 5);
        let w = window(&LIST, 120.0, first);
        assert!(w.first <= 5 && 5 < w.end);
        // Sopra: va in cima.
        assert_eq!(reveal(&LIST, 120.0, 4, 1), 1);
    }

    #[test]
    fn the_chosen_entry_comes_back_into_view_when_the_room_shrinks() {
        let mut rail = Rail::default();
        // Ultima voce scelta con tutto lo spazio: l'elenco parte dall'inizio.
        let all: f32 = LIST.iter().sum();
        rail.follow(&LIST, all, "filtro", Some(5));
        assert_eq!(rail.first, 0);
        // La finestra si stringe: la voce scelta torna in vista.
        rail.follow(&LIST, 110.0, "filtro", Some(5));
        let w = window(&LIST, 110.0, rail.first);
        assert!(w.first <= 5 && 5 < w.end, "{w:?}");
        // Stessa pagina e stesso spazio: l'utente scorre e l'elenco resta dove lo
        // ha portato.
        rail.first = 0;
        rail.follow(&LIST, 110.0, "filtro", Some(5));
        assert_eq!(rail.first, 0);
    }

    #[test]
    fn the_wheel_moves_one_entry_per_step() {
        let mut rail = Rail::default();
        rail.wheel(-50.0, 34.0);
        assert_eq!(rail.first, 1);
        rail.wheel(-20.0, 34.0);
        assert_eq!(rail.first, 2);
        rail.wheel(100.0, 34.0);
        assert_eq!(rail.first, 0);
        rail.rest();
        rail.wheel(-30.0, 34.0);
        assert_eq!(rail.first, 0);
    }

    #[test]
    fn a_dragged_bar_lands_on_the_nearest_entry() {
        assert_eq!(top(&LIST, 3), 110.0);
        assert_eq!(nearest(&LIST, 100.0), 3);
        assert_eq!(nearest(&LIST, 50.0), 1);
        assert_eq!(nearest(&LIST, 0.0), 0);
    }
}
