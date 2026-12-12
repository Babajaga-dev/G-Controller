//! La scheda finta del simulatore: «configurata» (i valori consigliati del profilo sopra
//! quelli di fabbrica) e «nuova» (solo quelli di fabbrica), vista dai controlli del drone
//! vero (`checks`, il cancello del joypad), che qui non hanno casi speciali: la scheda
//! configurata li supera da sola quando dipendono solo dai parametri.

use std::collections::HashMap;
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use gc_core::checks::{evaluate, EscRegisterFact, PieceReport, PieceStatus, PilotFacts};
use gc_core::link::{Command, Gcs, LinkState};
use gc_core::params::Download;
use gc_core::pilot::preflight::gate;
use gc_core::profile::Profile;
use gc_core::sim::{not_modelled, simulator_board, FakeVehicle, SimBoard, SimMemory};
use mavlink::dialects::ardupilotmega::{
    MavMessage, MavParamType, PARAM_REQUEST_READ_DATA, PARAM_SET_DATA,
};
use mavlink::types::CharArray;

mod common;
use common::bare::Bare;
use common::{listening_gcs, realtime, wait_for, LONG_WAIT};

fn reports(board: SimBoard) -> Vec<PieceReport> {
    let params: HashMap<String, f32> = simulator_board(board).into_iter().collect();
    evaluate(
        &Profile::embedded(),
        &params,
        &PilotFacts::default(),
        EscRegisterFact::NotRead("le calibrazioni passate non si leggono nel simulatore"),
    )
}

fn status(reports: &[PieceReport], id: &str) -> PieceStatus {
    reports
        .iter()
        .find(|r| r.id == id)
        .unwrap_or_else(|| panic!("pezzo {id} assente"))
        .status
}

/// I pezzi che dipendono solo dai parametri sono tutti fatti; gli altri sono onesti:
/// il notch si fa dopo il primo volo (`AfterFlight`), gli ESC non si leggono nel
/// simulatore, il joypad vuole la prova al banco con un joypad.
#[test]
fn the_configured_board_passes_every_check_that_depends_on_parameters_only() {
    let r = reports(SimBoard::Configured);
    for id in [
        "telaio", "accel", "bussola", "batteria", "failsafe", "iniziali",
    ] {
        assert_eq!(status(&r, id), PieceStatus::Done, "{id}: {:?}", r);
    }
    assert_eq!(status(&r, "notch"), PieceStatus::AfterFlight);
    assert_eq!(status(&r, "esc"), PieceStatus::InDoubt);
    assert_eq!(status(&r, "joypad"), PieceStatus::Partial);
    let joypad = &r.iter().find(|x| x.id == "joypad").unwrap().detail;
    assert_eq!(
        joypad,
        "Nessun joypad scelto: la prova al banco si fa con il joypad"
    );
}

#[test]
fn the_configured_board_passes_the_joypad_parameter_gate() {
    let params: HashMap<String, f32> = simulator_board(SimBoard::Configured).into_iter().collect();
    let wrong: Vec<String> = gate(&params)
        .iter()
        .filter(|i| !i.ok)
        .map(|i| i.text())
        .collect();
    assert!(wrong.is_empty(), "{wrong:?}");
}

/// La scheda nuova è quella di fabbrica del finto: i pezzi di configurazione sono da
/// fare e il cancello lo dice, per esercitarsi.
#[test]
fn the_new_board_is_the_factory_one() {
    let r = reports(SimBoard::New);
    for id in ["batteria", "failsafe", "iniziali"] {
        assert_ne!(status(&r, id), PieceStatus::Done, "{id}");
    }
    let params: HashMap<String, f32> = simulator_board(SimBoard::New).into_iter().collect();
    let wrong = gate(&params).iter().filter(|i| !i.ok).count();
    assert!(wrong > 0);
    // Gli accelerometri e la bussola restano calibrati: sono la scheda fabbricata, come
    // il simulatore parte da sempre.
    assert_eq!(status(&r, "accel"), PieceStatus::Done);
    assert_eq!(status(&r, "bussola"), PieceStatus::Done);
}

/// I consigliati che il finto non modella (`not_modelled`, che il riquadro «Azioni di volo»
/// del simulatore elenca): con la scheda configurata sono questi tre, veri e detti come
/// tali; con quella di fabbrica nessuno. `FS_GCS_ENABLE` 1 non c'è: il finto lo modella
/// (rientro), come il 5 (atterraggio); ogni altro valore sì.
#[test]
fn the_values_the_fake_does_not_model_are_said_for_the_configured_board_only() {
    let names_of = |params: &HashMap<String, f32>| -> Vec<&'static str> {
        let mut names: Vec<&str> = not_modelled(params).iter().map(|n| n.name).collect();
        names.sort_unstable();
        names
    };
    let board = |b| -> HashMap<String, f32> { simulator_board(b).into_iter().collect() };
    assert_eq!(
        names_of(&board(SimBoard::Configured)),
        ["BATT_CRT_VOLT", "LOIT_SPEED_MS", "PILOT_SPD_UP"]
    );
    assert_eq!(names_of(&board(SimBoard::New)), Vec::<&str>::new());
    let mut params = board(SimBoard::New);
    for (value, said) in [
        (0.0, false),
        (1.0, false),
        (5.0, false),
        (2.0, true),
        (7.0, true),
    ] {
        params.insert("FS_GCS_ENABLE".into(), value);
        assert_eq!(
            names_of(&params).contains(&"FS_GCS_ENABLE"),
            said,
            "{value}"
        );
    }
}

// --- Il veicolo finto con la sua memoria su file ---

/// Il tetto dello scaricamento dei mille parametri del finto e del riavvio.
const READY: Duration = Duration::from_secs(60);

/// Una cartella di prova sotto `temp_dir` (mai `%APPDATA%`), tolta alla fine.
struct Scratch(PathBuf);

impl Scratch {
    fn new() -> Scratch {
        static N: AtomicUsize = AtomicUsize::new(0);
        let n = N.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("gc-core-sim-scheda-{}-{n}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        Scratch(dir)
    }

    fn file(&self) -> PathBuf {
        self.0.join("scheda.parm")
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// Il simulatore con la memoria in `path`, e la GCS collegata con lo scaricamento finito.
fn simulator(path: &std::path::Path) -> (Gcs, FakeVehicle) {
    realtime();
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::try_simulator(listen, SimMemory::File(path.to_path_buf())).unwrap();
    ready(&gcs);
    (gcs, vehicle)
}

fn ready(gcs: &Gcs) {
    assert!(
        wait_for(gcs, READY, |s| {
            s.link.state == LinkState::Connected
                && *s.params.state() == Download::Complete
                && s.link.identity_confirmed
        }),
        "il finto non è pronto: {:?}",
        gcs.read(|s| (s.link.state.clone(), s.params.state().clone()))
    );
}

fn param(gcs: &Gcs, name: &str) -> Option<f32> {
    gcs.read(|s| s.params.get(name).map(|p| p.value))
}

/// Scrive `name` e aspetta che il file lo abbia (la scheda lo salva dopo la scrittura).
fn write_and_wait_for_file(gcs: &Gcs, file: &std::path::Path, name: &str, value: f32) {
    gcs.send(Command::SetParam {
        name: name.into(),
        value,
    });
    wait_for_line(file, &format!("{name},{value}\n"));
}

#[test]
fn the_simulator_starts_configured_without_a_file_and_writes_nothing() {
    let dir = Scratch::new();
    let (gcs, vehicle) = simulator(&dir.file());
    assert_eq!(param(&gcs, "FS_GCS_ENABLE"), Some(1.0));
    assert_eq!(param(&gcs, "BATT_CAPACITY"), Some(5000.0));
    assert!(vehicle.board_notes().is_empty());
    assert!(!dir.file().exists(), "senza cambiamenti il file non c'è");
}

/// Il simulatore con la memoria in `path`, senza la GCS vera: solo MAVLink a mano.
fn bare_simulator(path: &std::path::Path) -> Bare {
    realtime();
    let path = path.to_path_buf();
    Bare::with_vehicle(|listen| {
        FakeVehicle::try_simulator(listen, SimMemory::File(path)).expect("simulatore")
    })
}

/// Scrive `name` con PARAM_SET e dà il valore che la scheda risponde.
fn set_param(bare: &Bare, name: &str, value: f32) -> f32 {
    bare.send(MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: value,
        target_system: 1,
        target_component: 1,
        param_id: CharArray::from(name),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    }));
    reply_value(bare, name).expect("la scheda non risponde alla scrittura")
}

/// Il valore di `name` che la scheda dà a PARAM_REQUEST_READ (la richiesta si ripete
/// finché la scheda, magari appena riavviata, risponde).
fn read_param(bare: &Bare, name: &str) -> f32 {
    let end = Instant::now() + READY;
    while Instant::now() < end {
        bare.send(MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
            param_index: -1,
            target_system: 1,
            target_component: 1,
            param_id: CharArray::from(name),
        }));
        if let Some(value) = reply_value(bare, name) {
            return value;
        }
    }
    panic!("{name} non letto");
}

/// Il primo PARAM_VALUE di `name` entro un attimo.
fn reply_value(bare: &Bare, name: &str) -> Option<f32> {
    let end = Instant::now() + Duration::from_millis(500);
    while let Some(m) = bare.next(end) {
        if let MavMessage::PARAM_VALUE(v) = m {
            if v.param_id.to_str().ok() == Some(name) {
                return Some(v.param_value);
            }
        }
    }
    None
}

/// Aspetta che il file abbia la riga `line`.
fn wait_for_line(file: &std::path::Path, line: &str) {
    let saved = Instant::now() + READY;
    while !fs::read_to_string(file).is_ok_and(|t| t.contains(line)) {
        assert!(Instant::now() < saved, "il file non ha {line:?}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn a_written_parameter_comes_back_at_the_next_start_and_survives_a_reboot() {
    let dir = Scratch::new();
    {
        let bare = bare_simulator(&dir.file());
        assert_eq!(set_param(&bare, "BATT_CAPACITY", 4200.0), 4200.0);
        wait_for_line(&dir.file(), "BATT_CAPACITY,4200\n");
        // Il riavvio della scheda finta tiene i parametri, come una scheda vera.
        bare.vehicle.reboot_board();
        bare.vehicle.end_pause();
        assert_eq!(read_param(&bare, "BATT_CAPACITY"), 4200.0);
        assert_eq!(read_param(&bare, "FS_GCS_ENABLE"), 1.0);
    }
    // Un altro avvio, dallo stesso file: com'era.
    let bare = bare_simulator(&dir.file());
    assert_eq!(read_param(&bare, "BATT_CAPACITY"), 4200.0);
    assert_eq!(read_param(&bare, "FS_GCS_ENABLE"), 1.0);
    assert!(bare.vehicle.board_notes().is_empty());
}

/// Il file della 0.2.10 ha la radio di fabbrica sui quattro canali di volo: il
/// simulatore la ritrova calibrata, e un valore cambiato dall'utente resta com'è.
#[test]
fn a_file_with_the_factory_radio_gets_the_calibrated_one_and_a_changed_value_stays() {
    let factory = |max2: f32| {
        (1..=4)
            .map(|ch| {
                let max = if ch == 2 { max2 } else { 1900.0 };
                format!("RC{ch}_MIN,1100\nRC{ch}_MAX,{max}\nRC{ch}_TRIM,1500\n")
            })
            .collect::<String>()
    };
    let dir = Scratch::new();
    fs::write(dir.file(), factory(1900.0)).unwrap();
    let bare = bare_simulator(&dir.file());
    assert_eq!(read_param(&bare, "RC1_MIN"), 1000.0);
    assert_eq!(read_param(&bare, "RC4_MAX"), 2000.0);
    assert_eq!(read_param(&bare, "RC3_TRIM"), 1500.0);
    drop(bare);
    let dir = Scratch::new();
    fs::write(dir.file(), factory(1950.0)).unwrap();
    let bare = bare_simulator(&dir.file());
    assert_eq!(read_param(&bare, "RC2_MAX"), 1950.0);
    assert_eq!(read_param(&bare, "RC1_MIN"), 1100.0);
}

/// Il file con la radio di fabbrica sui quattro canali di volo, con `label` come
/// prima riga se c'è.
fn factory_radio_file(label: Option<&str>) -> String {
    let rows: String = (1..=4)
        .map(|ch| format!("RC{ch}_MIN,1100\nRC{ch}_MAX,1900\nRC{ch}_TRIM,1500\n"))
        .collect();
    label.map_or(rows.clone(), |l| format!("# scheda: {l}\n{rows}"))
}

/// Una scheda nuova salvata con la radio di fabbrica resta com'è alla riapertura;
/// una etichettata configurata, o senza etichetta (la 0.2.10), si calibra.
#[test]
fn only_a_new_labelled_file_keeps_the_factory_radio() {
    for (label, min, notes) in [
        (Some("nuova"), 1100.0, 0),
        (Some("configurata"), 1000.0, 0),
        (None, 1000.0, 0),
        (Some("strana"), 1100.0, 1),
    ] {
        let dir = Scratch::new();
        fs::write(dir.file(), factory_radio_file(label)).unwrap();
        let bare = bare_simulator(&dir.file());
        assert_eq!(read_param(&bare, "RC1_MIN"), min, "{label:?}");
        assert_eq!(bare.vehicle.board_notes().len(), notes, "{label:?}");
    }
}

/// Un file senza etichetta (la 0.2.10) si rilegge e, al primo salvataggio, prende
/// l'etichetta della scheda configurata.
#[test]
fn an_unlabelled_file_is_labelled_configured_at_its_first_save() {
    let dir = Scratch::new();
    fs::write(dir.file(), factory_radio_file(None)).unwrap();
    let bare = bare_simulator(&dir.file());
    assert_eq!(set_param(&bare, "BATT_CAPACITY", 4200.0), 4200.0);
    wait_for_line(&dir.file(), "# scheda: configurata\n");
    wait_for_line(&dir.file(), "BATT_CAPACITY,4200\n");
}

/// `reset_board` scrive l'etichetta della scheda nuova, e la riapertura la ritrova.
#[test]
fn the_board_label_follows_reset_board_and_comes_back_at_the_next_start() {
    for (board, word, min) in [
        (SimBoard::New, "nuova", 1100.0),
        (SimBoard::Configured, "configurata", 1000.0),
    ] {
        let dir = Scratch::new();
        {
            let bare = bare_simulator(&dir.file());
            // Prima la scheda nuova, poi quella voluta: il cambio si vede nel file.
            bare.vehicle.reset_board(SimBoard::New).unwrap();
            wait_for_line(&dir.file(), "# scheda: nuova\n");
            bare.vehicle.end_pause();
            bare.vehicle.reset_board(board).unwrap();
            wait_for_line(&dir.file(), &format!("# scheda: {word}\n"));
            bare.vehicle.end_pause();
        }
        let bare = bare_simulator(&dir.file());
        assert_eq!(read_param(&bare, "RC1_MIN"), min, "{word}");
        assert!(bare.vehicle.board_notes().is_empty());
    }
}

/// Una raffica di 60 PARAM_SET in 300 ms su una cartella lenta (150 ms a scrittura): senza
/// l'accorpamento ognuna fermerebbe il ciclo del finto per 150 ms, e l'ultima risposta
/// arriverebbe dopo 9 s; accorpate le scritture sono due o tre e tutte le 60 risposte
/// (PARAM_VALUE) arrivano entro `ALL_ANSWERED`. L'ultimo valore arriva sul file.
#[test]
fn a_burst_of_parameter_writes_on_a_slow_folder_is_answered_at_once_and_lands_the_last_value() {
    const ALL_ANSWERED: Duration = Duration::from_millis(3000);
    let dir = Scratch::new();
    let bare = bare_simulator(&dir.file());
    bare.vehicle.slow_board_writes(Duration::from_millis(150));
    let start = Instant::now();
    for round in 0..15u32 {
        for i in 0..4u32 {
            let value = 1000.0 + (round * 4 + i) as f32;
            bare.send(MavMessage::PARAM_SET(PARAM_SET_DATA {
                param_value: value,
                target_system: 1,
                target_component: 1,
                param_id: CharArray::from("BATT_CAPACITY"),
                param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
            }));
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let mut answers = 0;
    while answers < 60 {
        let Some(m) = bare.next(start + ALL_ANSWERED) else {
            break;
        };
        answers += usize::from(
            matches!(&m, MavMessage::PARAM_VALUE(v) if v.param_id.to_str().ok() == Some("BATT_CAPACITY")),
        );
    }
    assert_eq!(answers, 60, "risposte entro {ALL_ANSWERED:?}");
    wait_for_line(&dir.file(), "BATT_CAPACITY,1059\n");
}

/// Fra la richiesta di una scheda nuova e l'inizio del riavvio ce n'è sempre una delle due
/// cose da vedere, `reset_pending` o `paused` (l'etichetta «Scheda riavviata» dell'interfaccia
/// ne dipende), anche mentre il ciclo scrive il file su una cartella lenta (due scritture da
/// 200 ms: la scheda di prima e quella nuova). Le si legge in quest'ordine: `reset_pending`
/// falso vuol dire pausa già messa.
#[test]
fn between_the_reset_request_and_the_restart_one_of_the_two_is_always_true() {
    let dir = Scratch::new();
    let bare = bare_simulator(&dir.file());
    bare.vehicle.slow_board_writes(Duration::from_millis(200));
    // Un cambiamento in attesa, perché il cambio di scheda scriva davvero.
    assert_eq!(set_param(&bare, "BATT_CAPACITY", 4200.0), 4200.0);
    assert_eq!(set_param(&bare, "BATT_CAPACITY", 4300.0), 4300.0);
    bare.vehicle.reset_board(SimBoard::New).expect("disarmata");
    let end = Instant::now() + READY;
    let mut gaps = 0u32;
    let mut slow = false;
    loop {
        let pending = bare.vehicle.reset_pending();
        let paused = bare.vehicle.paused();
        if paused {
            break;
        }
        slow |= pending;
        gaps += u32::from(!pending);
        assert!(Instant::now() < end, "il riavvio non comincia");
    }
    assert_eq!(gaps, 0, "un buco fra la richiesta e la pausa");
    assert!(slow, "la richiesta non è mai stata in attesa");
    assert!(!bare.vehicle.reset_pending());
}

#[test]
fn a_damaged_file_is_said_by_the_vehicle_and_kept_aside() {
    let dir = Scratch::new();
    fs::write(dir.file(), b"BATT_CAPACITY,1\nquesta riga no\n").unwrap();
    let (gcs, vehicle) = simulator(&dir.file());
    assert_eq!(param(&gcs, "BATT_CAPACITY"), Some(5000.0));
    let notes = vehicle.board_notes();
    assert_eq!(notes.len(), 1, "{notes:?}");
    assert!(notes[0].contains("scheda.parm.rovinato"), "{notes:?}");
    assert_eq!(
        fs::read(dir.0.join("scheda.parm.rovinato")).unwrap(),
        b"BATT_CAPACITY,1\nquesta riga no\n"
    );
}

#[test]
fn without_a_memory_nothing_is_written_and_a_missing_folder_is_said() {
    realtime();
    let (gcs, listen) = listening_gcs();
    let vehicle = FakeVehicle::try_simulator(listen, SimMemory::Off).unwrap();
    ready(&gcs);
    assert!(vehicle.board_notes().is_empty());
    drop(vehicle);
    let (gcs, listen) = listening_gcs();
    let vehicle =
        FakeVehicle::try_simulator(listen, SimMemory::Unavailable("manca la cartella".into()))
            .unwrap();
    ready(&gcs);
    assert_eq!(vehicle.board_notes(), ["manca la cartella"]);
}

/// «Scheda nuova» e «Scheda configurata»: i valori, il file, il riavvio con lo
/// scaricamento nuovo; da armata no.
#[test]
fn a_new_or_configured_board_replaces_the_parameters_and_the_file_follows() {
    let dir = Scratch::new();
    let (gcs, vehicle) = simulator(&dir.file());
    write_and_wait_for_file(&gcs, &dir.file(), "BATT_CAPACITY", 4200.0);

    // La GCS riscarica i parametri come dopo un riavvio vero: il valore nuovo arriva
    // con lo scaricamento finito.
    aged(&gcs, &vehicle);
    vehicle.reset_board(SimBoard::New).unwrap();
    restarted(&gcs, &vehicle, "FS_GCS_ENABLE", 0.0);
    // Con l'identità confermata prima (`ready`) la GCS conta un riavvio, come per una
    // scheda vera che torna con lo stesso UID, e non un'altra scheda.
    assert_eq!(gcs.read(|s| (s.link.reboots, s.link.board_changes)), (1, 0));
    assert_eq!(param(&gcs, "BATT_CAPACITY"), Some(3300.0));
    let file = fs::read_to_string(dir.file()).unwrap();
    assert!(file.contains("FS_GCS_ENABLE,0\n") && file.contains("BATT_CAPACITY,3300\n"));

    aged(&gcs, &vehicle);
    vehicle.reset_board(SimBoard::Configured).unwrap();
    restarted(&gcs, &vehicle, "FS_GCS_ENABLE", 1.0);
    assert_eq!(param(&gcs, "BATT_CAPACITY"), Some(5000.0));
    let file = fs::read_to_string(dir.file()).unwrap();
    assert!(file.contains("FS_GCS_ENABLE,1\n") && file.contains("BATT_CAPACITY,5000\n"));
}

/// La scheda accesa da più di 30 s, e la GCS lo ha visto sul suo orologio. La GCS
/// riconosce un riavvio solo dal `time_boot_ms` che torna sotto il massimo visto
/// (`BootClock`), e il primo valore del nuovo avvio arriva dopo la ripresa
/// dell'heartbeat e le nuove richieste dei flussi: con la scheda accesa da un secondo
/// o due, come il finto dopo lo scaricamento, sotto carico quel valore è già oltre il
/// massimo di prima e il riavvio non si vede (`reboots` resta 0, vista così per 65 s).
/// Una scheda con 30 s di accensione ha il massimo molto sopra, come la vera dopo
/// uno scaricamento; il riavvio riparte da 0.
fn aged(gcs: &Gcs, vehicle: &FakeVehicle) {
    vehicle.power_on_earlier(Duration::from_secs(30));
    assert!(
        wait_for(gcs, LONG_WAIT, |s| s.vehicle.baro[0]
            .is_some_and(|b| b.at_ms >= 30_000)),
        "l'orologio della scheda non ha visto i 30 s"
    );
}

/// La scheda ha preso la richiesta di una scheda nuova e ha finito di riavviarsi, la GCS
/// l'ha vista e ha scaricato i parametri: `name` vale `value`.
fn restarted(gcs: &Gcs, vehicle: &FakeVehicle, name: &str, value: f32) {
    let end = Instant::now() + READY;
    while vehicle.reset_pending() || vehicle.paused() {
        assert!(Instant::now() < end, "la scheda non finisce di riavviarsi");
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(
        wait_for(gcs, READY, |s| s.link.reboots + s.link.board_changes > 0),
        "la GCS non ha visto il riavvio"
    );
    redownloaded(gcs, name, value);
}

/// La GCS ha scaricato i parametri e `name` vale `value`.
fn redownloaded(gcs: &Gcs, name: &str, value: f32) {
    assert!(
        wait_for(gcs, READY, |s| *s.params.state() == Download::Complete
            && s.link.identity_confirmed
            && s.params.get(name).is_some_and(|p| p.value == value)),
        "{name} non è {value}: {:?}",
        gcs.read(|s| (
            s.link.reboots,
            s.link.board_changes,
            s.params.state().clone()
        ))
    );
}

#[test]
fn an_armed_board_is_not_replaced() {
    let dir = Scratch::new();
    let (gcs, vehicle) = simulator(&dir.file());
    // Armata solo per il flag: senza il failsafe radio non si disarma da sola. Il cambio
    // vale dal prossimo giro del finto, mentre l'armo vale subito: se il giro non l'ha
    // ancora preso, il modello armato vedrebbe `FS_THR_ENABLE` ancora acceso e si
    // disarmerebbe. Si arma solo quando la rilettura lo mostra cambiato.
    vehicle.set_board_param("FS_THR_ENABLE", 0.0);
    gcs.send(Command::RequestParams);
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| *s.params.state() == Download::Complete
            && s.params
                .get("FS_THR_ENABLE")
                .is_some_and(|p| p.value == 0.0)),
        "FS_THR_ENABLE non è 0"
    );
    vehicle.set_armed(true);
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| s.vehicle.armed),
        "la scheda non risulta armata"
    );
    let refusal = vehicle.reset_board(SimBoard::New).unwrap_err();
    assert!(refusal.contains("armata"), "{refusal}");
    assert_eq!(vehicle.can_reset_board(), Err(refusal));
    assert_eq!(param(&gcs, "FS_GCS_ENABLE"), Some(1.0));
    vehicle.set_armed(false);
    assert!(
        wait_for(&gcs, LONG_WAIT, |s| !s.vehicle.armed),
        "la scheda non risulta disarmata"
    );
    assert_eq!(vehicle.can_reset_board(), Ok(()));
}
