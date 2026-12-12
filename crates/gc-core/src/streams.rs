//! Richiesta dei flussi di telemetria e della versione del firmware.

use std::time::Duration;

use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage, COMMAND_LONG_DATA};

/// Id del messaggio AUTOPILOT_VERSION.
const AUTOPILOT_VERSION_ID: f32 = 148.0;
/// Id del messaggio HEARTBEAT.
const HEARTBEAT_ID: u32 = 0;

/// Messaggi richiesti alla scheda: id MAVLink e frequenza in Hz. Solo quelli
/// che `Vehicle` legge: NAV_CONTROLLER_OUTPUT (62) non si chiede, il suo
/// `alt_error` serve solo all'obiettivo di quota, che arriva dopo la verifica
/// al banco del segno (task 20 del piano del volo). L'HEARTBEAT è a 1 Hz fisso
/// su master (4.8.0-dev) e si cambia solo con SET_MESSAGE_INTERVAL id 0: si
/// chiede lo stesso, perché la prova al banco conta su quel periodo e lo vuole
/// chiesto, non presunto.
pub const STREAMS: &[(u32, f32)] = &[
    (0, 1.0),    // HEARTBEAT
    (1, 2.0),    // SYS_STATUS
    (30, 20.0),  // ATTITUDE: 20 Hz per l'orizzonte della schermata di volo
    (24, 5.0),   // GPS_RAW_INT
    (27, 25.0),  // RAW_IMU
    (116, 25.0), // SCALED_IMU2
    (29, 5.0),   // SCALED_PRESSURE
    (137, 5.0),  // SCALED_PRESSURE2
    (147, 2.0),  // BATTERY_STATUS
    (65, 5.0),   // RC_CHANNELS
    (36, 5.0),   // SERVO_OUTPUT_RAW
    (242, 0.5),  // HOME_POSITION
    (33, 5.0),   // GLOBAL_POSITION_INT
    (193, 2.0),  // EKF_STATUS_REPORT
];

/// Per quanti periodi del suo flusso un valore vale senza un messaggio che lo
/// confermi.
const VALID_PERIODS: u32 = 12;

/// Il minimo di quella durata: con flussi veloci pochi messaggi in ritardo
/// sul Wi-Fi non fanno sparire i valori.
const MIN_VALID: Duration = Duration::from_secs(3);

/// Quanto vale, senza conferme, un valore portato dal messaggio `id`: dodici
/// periodi della frequenza chiesta in `STREAMS` (6 s a 2 Hz), mai meno di 3 s
/// (5 Hz e oltre: 3 s). Un messaggio che non è in `STREAMS` vale 3 s, e così
/// l'HEARTBEAT (id 0): senza heartbeat per 3 s il collegamento è già `Lost`, e
/// il suo `system_status` non deve sopravvivergli.
///
/// Il perché del margine: mentre manda i parametri ArduPilot allunga di 4
/// volte gli intervalli dei flussi (`get_reschedule_interval_ms`, da
/// verificare al banco), e lo scaricamento c'è a ogni collegamento. A un
/// quarto della frequenza un flusso a 5 Hz arriva ogni 0,8 s e uno a 2 Hz ogni
/// 2 s: con dodici periodi, e almeno 3 s, un messaggio perso in quei secondi
/// non fa sparire il valore (0,8 s × 2 = 1,6 s sotto 3 s; 2 s × 2 = 4 s sotto
/// 6 s). Lo stesso vale per i dati lenti dei grafici, che con sei periodi
/// scadevano fra un messaggio e l'altro.
pub fn valid_for(id: u32) -> Duration {
    if id == HEARTBEAT_ID {
        return MIN_VALID;
    }
    STREAMS
        .iter()
        .find(|&&(i, _)| i == id)
        .map_or(MIN_VALID, |&(_, hz)| {
            Duration::from_secs_f32(VALID_PERIODS as f32 / hz).max(MIN_VALID)
        })
}

fn command(target: (u8, u8), command: MavCmd, param1: f32, param2: f32) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1,
        param2,
        command,
        target_system: target.0,
        target_component: target.1,
        ..COMMAND_LONG_DATA::DEFAULT
    })
}

/// Un MAV_CMD_SET_MESSAGE_INTERVAL per voce di `STREAMS`, con l'intervallo in µs.
pub fn interval_commands(target: (u8, u8)) -> Vec<MavMessage> {
    interval_commands_with(target, &[])
}

/// Come `interval_commands`, con la frequenza di `overrides` (id, Hz) al posto
/// di quella di `STREAMS` per i messaggi che nomina: un comando per messaggio,
/// mai due che si contraddicono.
pub fn interval_commands_with(target: (u8, u8), overrides: &[(u32, f32)]) -> Vec<MavMessage> {
    STREAMS
        .iter()
        .map(|&(id, hz)| {
            let hz = overrides
                .iter()
                .find(|&&(o, _)| o == id)
                .map_or(hz, |&(_, o)| o);
            interval_command(target, id, hz)
        })
        .collect()
}

/// MAV_CMD_SET_MESSAGE_INTERVAL per il messaggio `msg_id` a `hz` volte al
/// secondo (`hz` > 0), con l'intervallo in µs.
pub fn interval_command(target: (u8, u8), msg_id: u32, hz: f32) -> MavMessage {
    command(
        target,
        MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        msg_id as f32,
        1e6 / hz,
    )
}

/// MAV_CMD_SET_MESSAGE_INTERVAL con intervallo 0: il messaggio `msg_id`
/// torna alla frequenza di default della scheda.
pub fn default_interval_command(target: (u8, u8), msg_id: u32) -> MavMessage {
    command(
        target,
        MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        msg_id as f32,
        0.0,
    )
}

/// La frequenza in Hz chiesta per `msg_id` all'ingresso in Connected
/// (`STREAMS`); `None` per un messaggio che G-Controller non chiede.
pub fn base_rate(msg_id: u32) -> Option<f32> {
    STREAMS
        .iter()
        .find(|&&(id, _)| id == msg_id)
        .map(|&(_, hz)| hz)
}

/// MAV_CMD_REQUEST_MESSAGE per AUTOPILOT_VERSION.
pub fn version_request(target: (u8, u8)) -> MavMessage {
    command(
        target,
        MavCmd::MAV_CMD_REQUEST_MESSAGE,
        AUTOPILOT_VERSION_ID,
        0.0,
    )
}

/// Il metodo vecchio, usato se la scheda non conferma i comandi di intervallo.
/// Il dialetto lo dà per superato: qui serve proprio per questo.
#[allow(deprecated)]
pub fn legacy_stream_request(target: (u8, u8)) -> MavMessage {
    use mavlink::dialects::ardupilotmega::{MavDataStream, REQUEST_DATA_STREAM_DATA};
    MavMessage::REQUEST_DATA_STREAM(REQUEST_DATA_STREAM_DATA {
        req_message_rate: 4,
        target_system: target.0,
        target_component: target.1,
        req_stream_id: MavDataStream::MAV_DATA_STREAM_ALL,
        start_stop: 1,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};

    fn interval_of(msgs: &[MavMessage], id: u32) -> f32 {
        msgs.iter()
            .find_map(|m| match m {
                MavMessage::COMMAND_LONG(c) if c.param1 == id as f32 => Some(c.param2),
                _ => None,
            })
            .expect("messaggio non richiesto")
    }

    #[test]
    fn values_stay_valid_twelve_periods_and_at_least_three_seconds() {
        let ms = |id| valid_for(id).as_millis();
        // 2 Hz: 6 s.
        assert_eq!((ms(1), ms(147)), (6000, 6000));
        // 5 Hz: 2,4 s, portati al minimo di 3 s.
        assert_eq!(
            (ms(24), ms(29), ms(137), ms(65), ms(36)),
            (3000, 3000, 3000, 3000, 3000)
        );
        // 20 e 25 Hz: 0,6 e 0,48 s, portati al minimo.
        assert_eq!((ms(30), ms(27), ms(116)), (3000, 3000, 3000));
        // I flussi della schermata di volo: 5 Hz (3 s) e 2 Hz (6 s).
        assert_eq!((ms(33), ms(193)), (3000, 6000));
        // 0,5 Hz: 24 s.
        assert_eq!(ms(242), 24_000);
        // Un messaggio che non si chiede vale il minimo.
        assert_eq!(ms(74), 3000);
    }

    #[test]
    fn only_the_messages_that_are_read_are_requested() {
        // VFR_HUD (74) non lo legge nessuno: non si chiede. HOME_POSITION (242)
        // la legge il controllo del GPS del pilota (`Vehicle::gps_good`).
        let ids: Vec<u32> = STREAMS.iter().map(|&(id, _)| id).collect();
        assert_eq!(
            ids,
            [0, 1, 30, 24, 27, 116, 29, 137, 147, 65, 36, 242, 33, 193]
        );
    }

    #[test]
    fn interval_commands_use_microseconds() {
        let msgs = interval_commands((1, 1));
        assert_eq!(msgs.len(), STREAMS.len());
        assert_eq!(interval_of(&msgs, 27), 40_000.0);
        for m in &msgs {
            let MavMessage::COMMAND_LONG(c) = m else {
                panic!("atteso COMMAND_LONG")
            };
            assert_eq!(c.command, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
            assert_eq!((c.target_system, c.target_component), (1, 1));
        }
    }

    #[test]
    fn interval_commands_include_home_position() {
        let msgs = interval_commands((1, 1));
        assert_eq!(interval_of(&msgs, 242), 2_000_000.0);
    }

    #[test]
    fn single_interval_commands() {
        let MavMessage::COMMAND_LONG(c) = interval_command((1, 1), 36, 10.0) else {
            panic!("atteso COMMAND_LONG")
        };
        assert_eq!(c.command, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
        assert_eq!((c.param1, c.param2), (36.0, 100_000.0));
        let MavMessage::COMMAND_LONG(c) = default_interval_command((1, 1), 191) else {
            panic!("atteso COMMAND_LONG")
        };
        assert_eq!(c.command, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
        assert_eq!((c.param1, c.param2), (191.0, 0.0));
    }

    #[test]
    fn streams_ask_for_the_heartbeat_at_1_hz() {
        // HEARTBEAT a 1 Hz chiesto e non presunto: la prova al banco conta su quel periodo.
        assert!(STREAMS.contains(&(0, 1.0)));
        assert_eq!(interval_of(&interval_commands((1, 1)), 0), 1_000_000.0);
        // Chiesto o no, il `system_status` dell'HEARTBEAT vale 3 s: la sua assenza è già
        // `Lost`.
        assert_eq!(valid_for(0), MIN_VALID);
    }

    #[test]
    fn base_rate_comes_from_streams() {
        assert_eq!(base_rate(36), Some(5.0));
        assert_eq!(base_rate(191), None);
    }

    #[test]
    fn attitude_is_asked_at_20_hz() {
        let msgs = interval_commands((1, 1));
        assert_eq!(interval_of(&msgs, 30), 50_000.0);
    }

    #[test]
    fn flight_streams_are_asked() {
        let msgs = interval_commands((1, 1));
        assert_eq!(interval_of(&msgs, 33), 200_000.0);
        assert_eq!(interval_of(&msgs, 193), 500_000.0);
        // L'obiettivo di quota non c'è ancora: NAV_CONTROLLER_OUTPUT no.
        assert!(!STREAMS.iter().any(|&(id, _)| id == 62));
    }

    #[test]
    fn version_request_asks_for_autopilot_version() {
        let MavMessage::COMMAND_LONG(c) = version_request((1, 1)) else {
            panic!("atteso COMMAND_LONG")
        };
        assert_eq!(c.command, MavCmd::MAV_CMD_REQUEST_MESSAGE);
        assert_eq!(c.param1, 148.0);
    }
}
