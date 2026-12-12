//! Formato dei numeri a schermo: virgola decimale, vero segno meno, trattino se manca il dato.

use std::time::SystemTime;

use chrono::{DateTime, Local};
use gc_core::pilot::bench::mav_result_words;
use gc_core::text::it_fixed;
use mavlink::dialects::ardupilotmega::MavResult;

pub const MISSING: &str = "—";

/// Il risultato di un ACK in parole, con il nome che la scheda gli dà accanto:
/// «rifiutato per ora (MAV_RESULT_TEMPORARILY_REJECTED)».
pub fn mav_result(r: MavResult) -> String {
    format!("{} ({r:?})", mav_result_words(r))
}

/// Un numero con `decimals` cifre decimali fisse. `None` e i valori non finiti
/// diventano "—"; uno zero negativo dopo l'arrotondamento non porta il segno.
/// Lo scrive `gc_core::text::it_fixed`, uno solo per tutta l'applicazione.
pub fn num(v: Option<f64>, decimals: usize) -> String {
    it_fixed(v, decimals)
}

/// Un numero con la sua unità ("1005,03 hPa"); senza il dato, solo "—".
pub fn with_unit(v: Option<f64>, decimals: usize, unit: &str) -> String {
    v.map_or_else(
        || MISSING.to_string(),
        |v| format!("{} {unit}", num(Some(v), decimals)),
    )
}

/// Due pulsanti da premere insieme, a parole: «− e + insieme». Con le scritte Nintendo
/// «− + +» non si leggeva (prova al banco del 09/12).
pub fn together(a: &str, b: &str) -> String {
    format!("{a} e {b} insieme")
}

/// Ora locale HH:MM:SS di un istante.
pub fn clock(at: SystemTime) -> String {
    DateTime::<Local>::from(at).format("%H:%M:%S").to_string()
}

/// L'ora locale di `at` e, quando il giorno locale non è quello di `now`, prima la
/// data "gg/mm": una riga di ieri alle 23:58 non si confonde con una di oggi.
pub fn stamp(at: SystemTime, now: SystemTime) -> String {
    let local = DateTime::<Local>::from(at);
    if local.date_naive() == DateTime::<Local>::from(now).date_naive() {
        clock(at)
    } else {
        local.format("%d/%m %H:%M:%S").to_string()
    }
}

/// Lo `stamp` più largo: la colonna dell'ora con la data.
pub const STAMP_WIDEST: &str = "88/88 88:88:88";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_ack_result_is_in_words_with_the_board_name_beside() {
        assert_eq!(
            mav_result(MavResult::MAV_RESULT_TEMPORARILY_REJECTED),
            "rifiutato per ora (MAV_RESULT_TEMPORARILY_REJECTED)"
        );
        assert_eq!(
            mav_result(MavResult::MAV_RESULT_DENIED),
            "negato (MAV_RESULT_DENIED)"
        );
    }

    #[test]
    fn num_uses_comma_and_minus() {
        assert_eq!(num(Some(-0.42), 2), "−0,42");
        assert_eq!(num(None, 1), "—");
        assert_eq!(num(Some(1005.03), 2), "1005,03");
    }

    #[test]
    fn with_unit_writes_the_unit_or_a_dash() {
        assert_eq!(with_unit(Some(1005.03), 2, "hPa"), "1005,03 hPa");
        assert_eq!(with_unit(Some(-0.5), 1, "g"), "−0,5 g");
        assert_eq!(with_unit(None, 2, "hPa"), "—");
    }

    #[test]
    fn clock_is_hours_minutes_seconds() {
        let text = clock(SystemTime::now());
        let parts: Vec<&str> = text.split(':').collect();
        assert_eq!(parts.len(), 3, "{text}");
        assert!(
            parts
                .iter()
                .all(|p| p.len() == 2 && p.parse::<u8>().is_ok()),
            "{text}"
        );
    }

    #[test]
    fn stamp_writes_the_date_only_for_another_day() {
        use chrono::TimeZone;
        let local = |d: u32, h: u32, m: u32, s: u32| -> SystemTime {
            Local
                .with_ymd_and_hms(2026, 11, d, h, m, s)
                .earliest()
                .map(SystemTime::from)
                .unwrap_or(SystemTime::UNIX_EPOCH)
        };
        // Attraverso la mezzanotte: la riga di ieri porta la data.
        let now = local(30, 0, 2, 0);
        assert_eq!(stamp(local(29, 23, 58, 12), now), "29/11 23:58:12");
        assert_eq!(stamp(local(30, 0, 1, 5), now), "00:01:05");
        // Lo stesso giorno, a qualunque ora.
        assert_eq!(stamp(local(30, 23, 59, 59), local(30, 0, 0, 0)), "23:59:59");
        // Un giorno lontano, con giorno e mese a una cifra: la data, a due.
        assert_eq!(stamp(local(1, 0, 0, 1), now), "01/11 00:00:01");
        assert_eq!(STAMP_WIDEST.len(), "29/11 23:58:12".len());
    }

    #[test]
    fn num_has_no_negative_zero_and_hides_non_finite() {
        assert_eq!(num(Some(-0.001), 2), "0,00");
        assert_eq!(num(Some(-0.04), 1), "0,0");
        assert_eq!(num(Some(-0.0), 1), "0,0");
        assert_eq!(num(Some(f64::from(-0.0004_f32.to_degrees())), 1), "0,0");
        assert_eq!(num(Some(-0.06), 1), "−0,1");
        assert_eq!(num(Some(12.0), 0), "12");
        assert_eq!(num(Some(f64::NAN), 1), "—");
        assert_eq!(num(Some(f64::INFINITY), 1), "—");
    }
}
