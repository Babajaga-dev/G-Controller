//! L'avviso del joypad fermo: il Pro Controller in Bluetooth si spegne da solo dopo circa
//! 5 min senza tocchi, anche con l'app aperta e anche con la micro-vibrazione (prova del
//! sonno del 09/12/2026: 4 min 54 s da fermo, `Docs/Joypad_Sicurezza.md`). Nessun comando
//! noto lo tiene sveglio, quindi l'app avvisa prima: una fascia in tutte le pagine dopo
//! `WARN_AFTER` senza tocchi, che sparisce al primo tocco.
//!
//! Vale solo per i joypad Nintendo in Bluetooth: per gli altri non c'è una misura, e un
//! tempo inventato non si mostra.

use std::time::{Duration, Instant};

use gc_core::pilot::runtime::PilotStatus;
use gc_core::pilot::{PadBus, PadHealth, PadSnapshot};

use crate::banner::{Actions, BannerKind, BannerModel, BannerTone};

/// Dopo quanto tempo da fermo compare l'avviso: un minuto prima dello spegnimento misurato.
pub const WARN_AFTER: Duration = Duration::from_secs(4 * 60);
/// Una levetta o un grilletto oltre questa soglia vale come un tocco.
pub const TOUCH: f32 = 0.25;
/// Un buco più lungo fra due giri (finestra ridotta a icona) fa ripartire il tempo da
/// fermo: un tocco fatto intanto non si è visto, e l'avviso non dice un tempo non visto.
const GAP: Duration = Duration::from_secs(1);
/// Le parole nel nome che dicono un joypad Nintendo.
const NINTENDO: [&str; 4] = ["Nintendo", "Switch", "Pro Controller", "Joy-Con"];

/// Il joypad scelto c'è e non è scollegato.
pub fn present(s: &PilotStatus) -> bool {
    matches!(
        s.health,
        PadHealth::Alive | PadHealth::Silent | PadHealth::Stale
    )
}

/// Un pulsante premuto o una levetta mossa nella fotografia.
pub fn touched(snap: &PadSnapshot) -> bool {
    snap.buttons != 0 || snap.axes.iter().any(|a| a.abs() > TOUCH)
}

/// Il joypad si spegne da fermo dopo il tempo misurato: Nintendo, in Bluetooth.
fn sleeps(name: &str, bus: PadBus) -> bool {
    bus == PadBus::Wireless && NINTENDO.iter().any(|w| name.contains(w))
}

/// Da quando il joypad scelto è fermo.
#[derive(Debug, Default)]
pub struct PadIdle {
    /// L'ultimo tocco, o il primo giro con il joypad; `None` senza un joypad che si spegne.
    since: Option<Instant>,
    /// Il GUID del joypad seguito: un altro joypad riparte da capo.
    guid: Option<String>,
    /// L'ultimo giro.
    last: Option<Instant>,
}

impl PadIdle {
    /// Un giro dell'app.
    pub fn follow(&mut self, s: &PilotStatus, now: Instant) {
        let gap = self
            .last
            .is_none_or(|l| now.saturating_duration_since(l) > GAP);
        self.last = Some(now);
        let snap = s.snapshot.as_ref().filter(|_| present(s));
        let Some((snap, pad)) = snap.and_then(|x| x.pad.as_ref().map(|p| (x, p))) else {
            *self = PadIdle {
                last: self.last,
                ..PadIdle::default()
            };
            return;
        };
        if !sleeps(&pad.name, pad.bus) {
            *self = PadIdle {
                last: self.last,
                ..PadIdle::default()
            };
            return;
        }
        if gap || touched(snap) || self.guid.as_deref() != Some(pad.guid.as_str()) {
            self.since = Some(now);
            self.guid = Some(pad.guid.clone());
        }
    }

    /// La fascia, dopo `WARN_AFTER` da fermo.
    pub fn banner(&self, now: Instant) -> Option<BannerModel> {
        let still = now.saturating_duration_since(self.since?);
        (still >= WARN_AFTER).then(|| BannerModel {
            tone: BannerTone::Warn,
            kind: BannerKind::PadIdle,
            title: format!(
                "Joypad fermo da {} min: tocca un tasto",
                still.as_secs() / 60
            ),
            detail: "In Bluetooth il Pro Controller si spegne da solo dopo circa 5 min da \
                     fermo (prova del sonno, 4 min 54 s)"
                .into(),
            ack: None,
            actions: Actions::None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::banner::tests::quiet;
    use gc_core::pilot::{PadInfo, PadStyle};

    fn status(name: &str, bus: PadBus, buttons: u32, now: Instant) -> PilotStatus {
        let mut s = quiet();
        s.health = PadHealth::Alive;
        let snap = s.snapshot.get_or_insert_with(|| PadSnapshot {
            pad: None,
            taken_at: now,
            life_at: Some(now),
            life_hz: 0.0,
            axes: Default::default(),
            buttons: 0,
            battery: gc_core::pilot::PadBattery::Unknown,
            disconnected_at: None,
            twins: false,
        });
        snap.pad = Some(PadInfo {
            guid: "pro".into(),
            name: name.into(),
            style: PadStyle::Xbox,
            bus,
            sensors: false,
            sdl_mapping: String::new(),
        });
        snap.buttons = buttons;
        snap.axes = Default::default();
        s
    }

    /// Segue il joypad ogni 100 ms da `from` a `to` secondi.
    fn run(idle: &mut PadIdle, s: &PilotStatus, t0: Instant, from: u64, to: u64) {
        for ms in (from * 1000..=to * 1000).step_by(100) {
            idle.follow(s, t0 + Duration::from_millis(ms));
        }
    }

    #[test]
    fn the_warning_comes_after_four_minutes_still_and_goes_at_a_touch() {
        let t0 = Instant::now();
        let still = status("Pro Controller", PadBus::Wireless, 0, t0);
        let mut idle = PadIdle::default();
        run(&mut idle, &still, t0, 0, 239);
        assert_eq!(idle.banner(t0 + Duration::from_secs(239)), None);
        run(&mut idle, &still, t0, 239, 240);
        let b = idle.banner(t0 + Duration::from_secs(240));
        assert_eq!(
            b.map(|b| b.title),
            Some("Joypad fermo da 4 min: tocca un tasto".into())
        );
        idle.follow(
            &status("Pro Controller", PadBus::Wireless, 1, t0),
            t0 + Duration::from_millis(240_100),
        );
        assert_eq!(idle.banner(t0 + Duration::from_millis(240_100)), None);
    }

    #[test]
    fn no_warning_on_cable_or_for_other_pads() {
        let t0 = Instant::now();
        for s in [
            status("Pro Controller", PadBus::Wired, 0, t0),
            status("Xbox Wireless Controller", PadBus::Wireless, 0, t0),
        ] {
            let mut idle = PadIdle::default();
            run(&mut idle, &s, t0, 0, 300);
            assert_eq!(idle.banner(t0 + Duration::from_secs(300)), None);
        }
    }

    #[test]
    fn a_gap_in_the_turns_restarts_the_clock() {
        let t0 = Instant::now();
        let still = status("Pro Controller", PadBus::Wireless, 0, t0);
        let mut idle = PadIdle::default();
        run(&mut idle, &still, t0, 0, 100);
        // Finestra a icona per 3 min: un tocco intanto non si sarebbe visto.
        run(&mut idle, &still, t0, 280, 300);
        assert_eq!(idle.banner(t0 + Duration::from_secs(300)), None);
    }

    #[test]
    fn a_gone_pad_has_no_warning() {
        let t0 = Instant::now();
        let mut s = status("Pro Controller", PadBus::Wireless, 0, t0);
        let mut idle = PadIdle::default();
        run(&mut idle, &s, t0, 0, 250);
        s.health = PadHealth::Disconnected;
        idle.follow(&s, t0 + Duration::from_millis(250_100));
        assert_eq!(idle.banner(t0 + Duration::from_millis(250_100)), None);
    }
}
