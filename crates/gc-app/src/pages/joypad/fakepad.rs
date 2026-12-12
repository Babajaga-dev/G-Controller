//! Il pannello «Joypad finto», solo con `--sim` senza `--sdl`: due dischi per le
//! levette, i 19 pulsanti (premuti finché il mouse li tiene), i guasti da provocare e la
//! batteria. Comanda il joypad finto (`FakePadHandle`), che il lettore legge come un
//! joypad vero.

use eframe::egui::{self, vec2, Button, Label, RichText, Sense, Slider, Stroke, Ui};
use gc_core::pilot::fake::FakePadHandle;
use gc_core::pilot::gestures::button_name;
use gc_core::pilot::runtime::{PilotStatus, FAKE_PAD_SIM_ONLY};
use gc_core::pilot::{PadAxis, PadBattery, PadButton};

use crate::calib_ui::{self, SIM_PAD};
use crate::fields;
use crate::theme::{Face, Tokens};

/// Il lato di un disco delle levette.
pub const DISC: f32 = 96.0;
/// La batteria del joypad finto all'avvio (`fake_pad`).
const START_BATTERY: u8 = 80;
/// Il pannello spento con un collegamento a una scheda vera.
pub const FAKE_PAD_OFF: &str =
    "Comandi del joypad finto spenti: il collegamento è a una scheda vera, non al simulatore";

/// Le uscite del pannello verso il joypad finto. `FakePadHandle` le fa davvero; le
/// prove le annotano.
pub trait FakeControls {
    fn set_axis(&self, a: PadAxis, v: f32);
    fn set_button(&self, b: PadButton, down: bool);
    fn set_silent(&self, on: bool);
    fn set_connected(&self, on: bool);
    fn set_twin(&self, on: bool);
    fn set_life_on_change_only(&self, on: bool);
    fn set_battery(&self, b: PadBattery);
}

impl FakeControls for FakePadHandle {
    fn set_axis(&self, a: PadAxis, v: f32) {
        FakePadHandle::set_axis(self, a, v);
    }
    fn set_button(&self, b: PadButton, down: bool) {
        FakePadHandle::set_button(self, b, down);
    }
    fn set_silent(&self, on: bool) {
        FakePadHandle::set_silent(self, on);
    }
    fn set_connected(&self, on: bool) {
        FakePadHandle::set_connected(self, on);
    }
    fn set_twin(&self, on: bool) {
        FakePadHandle::set_twin(self, on);
    }
    fn set_life_on_change_only(&self, on: bool) {
        FakePadHandle::set_life_on_change_only(self, on);
    }
    fn set_battery(&self, b: PadBattery) {
        FakePadHandle::set_battery(self, b);
    }
}

/// Un valore di una levetta con il segno sempre scritto, la virgola e il «−»: le cifre
/// hanno sempre la stessa larghezza («+0,00», «−0,35»).
pub fn signed(v: f32) -> String {
    let v = if v.abs() < 0.005 { 0.0 } else { v };
    format!("{v:+.2}").replace('-', "−").replace('.', ",")
}

/// Il pannello e quello che ricorda: il joypad finto non si legge indietro.
pub struct FakePanel {
    /// Le levette sinistra e destra (x, y come SDL: y in alto negativa).
    sticks: [egui::Vec2; 2],
    /// I pulsanti tenuti.
    held: u32,
    silent: bool,
    unplugged: bool,
    twin: bool,
    change_only: bool,
    battery: u8,
}

impl Default for FakePanel {
    fn default() -> Self {
        Self {
            sticks: [egui::Vec2::ZERO; 2],
            held: 0,
            silent: false,
            unplugged: false,
            twin: false,
            change_only: false,
            battery: START_BATTERY,
        }
    }
}

impl FakePanel {
    pub fn new() -> Self {
        Self::default()
    }

    /// Il pannello per il joypad finto `pad`, con lo stato del pilota `s`. Con un
    /// collegamento vero (`real_link`: collegato, e non al simulatore) è spento, con il
    /// motivo: non deve sembrare che comandi qualcosa.
    pub fn ui(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        s: &PilotStatus,
        real_link: bool,
        pad: &dyn FakeControls,
    ) {
        calib_ui::sim_panel(ui, t, SIM_PAD, |ui| {
            ui.spacing_mut().item_spacing.y = 10.0;
            if !s.on_simulator {
                ui.add(
                    Label::new(
                        RichText::new(FAKE_PAD_SIM_ONLY)
                            .font(Face::Body.font(12.5))
                            .color(t.tx2),
                    )
                    .wrap(),
                );
            }
            if real_link {
                ui.add(
                    Label::new(
                        RichText::new(FAKE_PAD_OFF)
                            .font(Face::Semibold.font(12.5))
                            .color(t.tx),
                    )
                    .wrap(),
                );
            }
            ui.add_enabled_ui(!real_link, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 24.0;
                    for (i, (name, x, y)) in [
                        ("Levetta sinistra", PadAxis::LeftX, PadAxis::LeftY),
                        ("Levetta destra", PadAxis::RightX, PadAxis::RightY),
                    ]
                    .into_iter()
                    .enumerate()
                    {
                        ui.vertical(|ui| {
                            ui.spacing_mut().item_spacing.y = 4.0;
                            ui.add(Label::new(
                                RichText::new(name)
                                    .font(Face::Semibold.font(12.5))
                                    .color(t.tx),
                            ));
                            if let Some(v) = disc(ui, t, self.sticks[i]) {
                                self.sticks[i] = v;
                                pad.set_axis(x, v.x);
                                pad.set_axis(y, v.y);
                            }
                            let v = self.sticks[i];
                            ui.add(Label::new(
                                RichText::new(format!("x {}  y {}", signed(v.x), signed(v.y)))
                                    .font(Face::Num.font(12.0))
                                    .color(t.tx2),
                            ));
                        });
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = vec2(6.0, 6.0);
                    for b in PadButton::ALL {
                        let on = self.held & b.bit() != 0;
                        let text = RichText::new(button_name(b)).font(Face::Body.font(12.5));
                        let r = ui.add(Button::selectable(on, text).sense(Sense::click_and_drag()));
                        let down = r.is_pointer_button_down_on();
                        if down != on {
                            self.held ^= b.bit();
                            press(pad, b, down);
                        }
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 16.0;
                    if let Some(on) = calib_ui::checkbox(ui, !real_link, self.silent, "Zittisci") {
                        self.silent = on;
                        pad.set_silent(on);
                    }
                    if let Some(on) = calib_ui::checkbox(ui, !real_link, self.unplugged, "Scollega")
                    {
                        self.unplugged = on;
                        pad.set_connected(!on);
                    }
                    if let Some(on) =
                        calib_ui::checkbox(ui, !real_link, self.twin, "Gemello con lo stesso GUID")
                    {
                        self.twin = on;
                        pad.set_twin(on);
                    }
                    if let Some(on) = calib_ui::checkbox(
                        ui,
                        !real_link,
                        self.change_only,
                        "Segnale solo ai cambiamenti",
                    ) {
                        self.change_only = on;
                        pad.set_life_on_change_only(on);
                    }
                });
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    ui.add(Label::new(
                        RichText::new("Batteria")
                            .font(Face::Body.font(13.0))
                            .color(t.tx2),
                    ));
                    let mut value = f32::from(self.battery);
                    let slider = Slider::new(&mut value, 0.0..=100.0)
                        .step_by(1.0)
                        .show_value(false);
                    fields::slider(ui, t, true, slider);
                    let shown = self.battery.to_string();
                    fields::value_field(ui, t, "batteria-finta", &mut value, 0.0..=100.0, &shown);
                    ui.label(RichText::new("%").font(Face::Body.font(12.5)).color(t.tx2));
                    // Dentro 0..=100 per il cursore e per il campo: il giro dà un intero.
                    let pct = value.round() as u8;
                    if pct != self.battery {
                        self.battery = pct;
                        pad.set_battery(PadBattery::Percent {
                            pct,
                            charging: false,
                        });
                    }
                });
            });
        });
    }
}

/// Un pulsante premuto o lasciato: i grilletti sono assi (il lettore ne fa i pulsanti
/// virtuali oltre 0,6), gli altri pulsanti veri.
fn press(pad: &dyn FakeControls, b: PadButton, down: bool) {
    let value = if down { 1.0 } else { 0.0 };
    match b {
        PadButton::LeftTrigger => pad.set_axis(PadAxis::LeftTrigger, value),
        PadButton::RightTrigger => pad.set_axis(PadAxis::RightTrigger, value),
        other => pad.set_button(other, down),
    }
}

/// Un disco trascinabile: dentro il cerchio la levetta segue il puntatore, lasciata
/// torna al centro come una molla. Il valore nuovo, se cambia.
fn disc(ui: &mut Ui, t: &Tokens, now: egui::Vec2) -> Option<egui::Vec2> {
    let (rect, r) = ui.allocate_exact_size(vec2(DISC, DISC), Sense::drag());
    let radius = DISC / 2.0 - 6.0;
    let wanted = if r.dragged() {
        r.interact_pointer_pos().map(|p| {
            let v = (p - rect.center()) / radius;
            if v.length() > 1.0 {
                v.normalized()
            } else {
                v
            }
        })
    } else {
        Some(egui::Vec2::ZERO)
    };
    let next = wanted.unwrap_or(now);
    let painter = ui.painter();
    painter.circle_stroke(rect.center(), radius, Stroke::new(1.0, t.line));
    painter.line_segment(
        [
            rect.center() - vec2(radius, 0.0),
            rect.center() + vec2(radius, 0.0),
        ],
        Stroke::new(1.0, t.line),
    );
    painter.line_segment(
        [
            rect.center() - vec2(0.0, radius),
            rect.center() + vec2(0.0, radius),
        ],
        Stroke::new(1.0, t.line),
    );
    painter.circle_filled(rect.center() + next * radius, 9.0, t.acc);
    (next != now).then_some(next)
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;

    use eframe::egui::{Event, Pos2, Rect};

    use super::*;
    use crate::banner::tests::quiet;
    use crate::testkit;
    use crate::theme::{self, ThemeKind};

    /// Le uscite annotate.
    #[derive(Default)]
    struct Rec(RefCell<Vec<String>>);

    impl FakeControls for Rec {
        fn set_axis(&self, a: PadAxis, v: f32) {
            if v != 0.0 {
                self.0.borrow_mut().push(format!("{a:?} {v}"));
            }
        }
        fn set_button(&self, b: PadButton, down: bool) {
            self.0.borrow_mut().push(format!("{b:?} {down}"));
        }
        fn set_silent(&self, on: bool) {
            self.0.borrow_mut().push(format!("zitto {on}"));
        }
        fn set_connected(&self, on: bool) {
            self.0.borrow_mut().push(format!("collegato {on}"));
        }
        fn set_twin(&self, on: bool) {
            self.0.borrow_mut().push(format!("gemello {on}"));
        }
        fn set_life_on_change_only(&self, on: bool) {
            self.0.borrow_mut().push(format!("ai cambiamenti {on}"));
        }
        fn set_battery(&self, b: PadBattery) {
            self.0.borrow_mut().push(format!("{b:?}"));
        }
    }

    /// Un clic su «Zittisci» e uno sul primo pulsante, con il collegamento vero o no:
    /// le uscite e se il pannello dice di essere spento.
    fn click_with(real_link: bool) -> (Vec<String>, bool) {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let t = theme::tokens(ThemeKind::Dark);
        let s = quiet();
        let rec = Rec::default();
        let mut panel = FakePanel::new();
        let mut time = 0.0;
        let mut frame = |events: Vec<Event>| {
            time += 1.0 / 60.0;
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(800.0, 1200.0))),
                time: Some(time),
                events,
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| panel.ui(ui, &t, &s, real_link, &rec));
            out.textures_delta.clear();
            testkit::shapes(&out.shapes)
        };
        let shown = frame(Vec::new());
        let off = shown.texts.iter().any(|d| d.text == FAKE_PAD_OFF);
        for text in ["Zittisci", button_name(PadButton::ALL[0])] {
            let at = shown
                .texts
                .iter()
                .find(|d| d.text == text)
                .map(|d| d.rect.center())
                .unwrap_or_else(|| panic!("«{text}» non c'è"));
            let button = |pressed| Event::PointerButton {
                pos: at,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            };
            frame(vec![Event::PointerMoved(at), button(true)]);
            frame(vec![button(false)]);
            frame(vec![Event::PointerGone]);
        }
        let out = rec.0.borrow().clone();
        (out, off)
    }

    /// Revisione del task 20, m3: con un collegamento vero il pannello è spento e lo dice;
    /// senza, i suoi comandi arrivano al joypad finto.
    #[test]
    fn the_panel_is_off_on_a_real_link() {
        let (out, off) = click_with(true);
        assert!(off, "il pannello non dice di essere spento");
        assert!(out.is_empty(), "spento ha comandato: {out:?}");
        let (out, off) = click_with(false);
        assert!(!off);
        assert!(out.iter().any(|o| o == "zitto true"), "{out:?}");
    }

    #[test]
    fn stick_values_have_a_sign_and_a_fixed_width() {
        assert_eq!(signed(0.0), "+0,00");
        assert_eq!(signed(-0.001), "+0,00");
        assert_eq!(signed(-0.35), "−0,35");
        assert_eq!(signed(1.0), "+1,00");
        let widths: Vec<usize> = [0.0, -0.35, 1.0, -1.0, 0.5]
            .iter()
            .map(|v| signed(*v).chars().count())
            .collect();
        assert!(widths.iter().all(|w| *w == 5), "{widths:?}");
    }
}
