# G-Controller, calibrazioni assistite: piano di sviluppo

> **Registro dello sviluppo.** Questo piano è stato eseguito e resta come registro: il codice cita le sue decisioni e i suoi task, e le caselle dei passi non sono state spuntate. Il software com'è oggi (0.4.8) è descritto in [Analisi_G-Controller.md](Analisi_G-Controller.md), [PRODUCT.md](../PRODUCT.md), [DESIGN.md](../DESIGN.md) e nelle specifiche dei pezzi; le prove ancora da fare sulla scheda sono nelle liste `Verifica_*.md`.

> **Per chi esegue il piano (agente):** SOTTO-SKILL RICHIESTA: superpowers:subagent-driven-development (consigliata) oppure superpowers:executing-plans, un task alla volta. I passi usano le caselle (`- [ ]`) per tenere il conto.

**Obiettivo:** costruire tre pezzi di configurazione guidati solo da dati veri e provabili con `gc-app --sim`:
- **Accelerometri** (pezzo `accel`): sei pose verificate dal vivo su tutte e due le IMU, livello, giroscopi, verifica dopo il riavvio;
- **Bussola** (pezzo `bussola`): calibrazione di bordo con la sfera degli 80 settori, il suggerimento "verso dove" calcolato, il rapporto, l'"Accetta" esplicito e la verifica dopo il riavvio;
- **ESC e motori** (pezzo `esc`): calibrazione degli ESC con la prova motori in modo PWM, prova motori in sequenza seguita su SERVO_OUTPUT_RAW (il ripiego con `ESC_CALIBRATION` = 3 non si costruisce).

**Architettura:**
- `gc-core::calc`: calcoli puri (pose, griglia geodetica, bussole e rapporto, WMM2025, verifiche, mappa dei motori). Niente I/O, tutto provato con i test.
- `gc-core::calib`: una macchina a stati pura per procedura (accelerometri, bussola, motori) e i controlli di sicurezza. Il worker di `link.rs` le guida: riceve `Command::Calib`, controlla collegamento, disarmo ed eliche **nel momento dell'invio**, pubblica `Shared::calib`.
- `gc-core::sim`: il veicolo finto emula ogni procedura con un `Responder` per procedura.
- `gc-app`: una pagina per pezzo, che legge `Shared::calib` e manda richieste; i disegni (pose, sfera, quad) stanno in moduli propri.

**Tecnologie:** come la base: Rust stable, `mavlink` 0.21 (dialetto ardupilotmega), `eframe`/`egui` 0.37, `crossbeam-channel`, `serde`. Nessuna dipendenza nuova: i coefficienti del WMM2025 (NOAA, pubblico dominio) si incorporano nel progetto.

**Spec:** [Calibrazione_Bussola_Accelerometri.md](Calibrazione_Bussola_Accelerometri.md), [Calibrazione_ESC.md](Calibrazione_ESC.md), [Ricerche/Calibrazioni_assistite.md](Ricerche/Calibrazioni_assistite.md) (il "Riepilogo pratico per calibrazione" in fondo), [Analisi_G-Controller.md](Analisi_G-Controller.md) §4 e §8, [`../PRODUCT.md`](../PRODUCT.md), [`../DESIGN.md`](../DESIGN.md), bozze in [Bozze/G-Controller_bozze.html](Bozze/G-Controller_bozze.html) (schermate Accelerometri e Bussola: il disegno delle posizioni è piaciuto molto e si tiene). Base già costruita: [Piano_Base_G-Controller.md](Piano_Base_G-Controller.md).

## Vincoli globali

- **Sicurezza prima di tutto (scelta dell'utente).** Ogni calibrazione, prova motori o azione sugli ESC parte solo da disarmato, dopo la conferma esplicita "eliche tolte" e con i controlli dal vivo. Il worker rifiuta l'avvio se il collegamento non è `Connected`, se l'ultimo heartbeat ha più di 2 s (scelta della procedura) o se il drone è armato, con lo stesso schema della scrittura dei parametri: il controllo si fa nel worker al momento dell'invio, non solo nell'interfaccia.
- **Motori che girano.** Ogni passo che fa girare un motore ha un timeout breve: comandi singoli e calibrazione ESC con timeout 2 s rinnovato ogni mezzo secondo, e solo con le uscite viste al valore comandato dopo il rinnovo precedente e un ACK ACCEPTED di meno di 1,2 s; sequenza con T da 1 a 3 s per motore; gas al massimo 20 % (scelte della procedura). Lo STOP (gas 0, timeout 0) è sempre visibile e non è mai bloccato da nessun controllo, come "Annulla" della bussola.
- **Valori in dubbio.** Chi legge i parametri con `checks::ParamLookup` (motori, ESC, bussola, verifica degli accelerometri: `MapError::Missing`, `RcCheck::Unread`, `EscRecordError::Unread`, `EscNeed::Unread`, `PartialCheck::Unread`, `CaltempRecord::Unread`) riceve `None` anche per un valore con una scrittura aperta o incerto: quando una pagina li collega, i suoi testi usano `ParamLookup::doubt` per dirli «in dubbio» (scrittura in corso; valore incerto, rileggi i parametri), mai «non letto».
- **Solo dati veri.** Ogni valore a schermo viene da un messaggio MAVLink, da un parametro o da un calcolo su di essi; senza dato si mostra "—". Ogni soglia scelta da G-Controller porta l'etichetta "tolleranza della procedura" o "scelta della procedura"; ogni risposta dell'utente su suoni, verso dei motori, ESC spenti o livella porta l'etichetta "osservazione dell'operatore". La posizione GPS non si mostra mai e non si scrive in nessun registro: serve solo al calcolo del WMM.
- **Colori.** Ciano (scuro) o blu (chiaro) = impostato o selezionato; magenta = obiettivo o consigliato; verde, ambra e rosso = solo stato, sempre con icona ed etichetta. Nessun testo sovrapposto o tagliato: si controlla a 1360×860 (default), 1000×860 e 1000×640 (minimo), in tutti e due i temi. Le righe si misurano con i galley di egui e vanno a capo invece di tagliare.
- **Debito tecnico zero.** Niente TODO, niente codice morto, documenti allineati a ogni task. Il **controllo completo** (da `G-Controller/`) è `cargo test --workspace`, `cargo clippy --workspace --all-targets -- -D warnings` e `cargo fmt --check`, tutti puliti a fine task.
- **Veicolo finto.** Ogni procedura è emulata dal finto (`--sim`): scambio di `MAV_CMD_ACCELCAL_VEHICLE_POS` con i valori di riuscita e fallimento, livello e giroscopi, MAG_CAL_PROGRESS e MAG_CAL_REPORT con una maschera che si riempie mentre l'assetto simulato ruota, prova motori con SERVO_OUTPUT_RAW che segue. Ogni pagina si prova con `cargo run -p gc-app -- --sim` prima di chiudere il task. Le prove sulla scheda vera stanno nel task 27.
- **Un solo canale verso la scheda.** Ogni comando MAVLink del core passa dal worker esistente (`Command::Calib`), mai da un socket a parte.
- **Lingua e numeri** come nella base: italiano, virgola decimale, segno meno "−" (U+2212), "—" per un valore che manca.
- **Download:** il solo file nuovo da scaricare è quello dei coefficienti del WMM2025 (task 8), **dopo aver chiesto all'utente** (nome, fonte, dimensione). Fatto il 03/12/2026 con il permesso del proprietario, dal sito di NOAA NCEI (`crates/gc-core/data/wmm/LEGGIMI.md`).
- **Git:** si lavora sul ramo `g-controller-base` (o su un ramo per gruppo parallelo, vedi Parallelismo). Si committa a fine task solo se l'utente ha autorizzato i commit per questa esecuzione, sempre con `git add` dei percorsi espliciti, mai `git add -A`. Il push lo fa l'utente.

## Punti di attenzione (Review Focus)

Cinque casi che la spec implica e che nessun test di base esercita; ognuno ha il suo test nel task che possiede il codice.
1. **Il collegamento cade a metà procedura** (Wi-Fi). Ci si aspetta che la posa richiesta resti e che G-Controller si riagganci quando la scheda richiede la stessa posa; con i motori, che i rinnovi si fermino subito e che la pagina dica entro quanto si fermano da soli. Test: `lost_link_keeps_the_requested_pose` (task 11), `lost_link_stops_renewals` (task 18).
2. **La scheda si riavvia durante una calibrazione** (watchdog di systemd). Ci si aspetta "Interrotta: la scheda si è riavviata", non un'attesa infinita. Test: `board_restart_interrupts_the_session` (task 11), `board_restart_interrupts_mag_cal` (task 15).
3. **Si lascia la pagina, la finestra perde il fuoco o si preme un tasto** mentre i motori sono comandati. Ci si aspetta lo stop immediato, anche se l'interfaccia si blocca. Test: `keepalive_lapse_stops_motors` (task 18), `leaving_losing_focus_or_any_key_stops` (task 24).
4. **Il drone viene armato da altro** (script, joypad futuro) durante una calibrazione. Ci si aspetta che nessuna conferma o "Accetta" parta più. Test: `armed_mid_session_refuses_confirm` (task 11), `armed_refuses_accept` (task 15).
5. **Parametri della bussola insoliti:** nessuna bussola usata (maschera vuota), o un firmware che chiama il flusso `SR0_EXTRA3` invece di `MAV1_EXTRA3`. Ci si aspetta un avvio rifiutato con il motivo, e la frequenza letta con tutti e due i nomi. Test: `empty_mask_is_refused` (task 15), `extra3_rate_reads_either_name` (task 7).

## Decisioni prese senza l'utente

L'utente ha autorizzato il lavoro in autonomia. Dove serviva una scelta è stata presa quella più sicura e tecnicamente solida; ognuna è da confermare alla revisione del piano.
1. **Struttura per il lavoro in parallelo.** Il task 1 dichiara i moduli di `calc` e il task 4 i moduli `sphere` e `quad`: i file nascono con il solo commento `//!` del modulo e li riempie il loro task, così i task paralleli non toccano lo stesso file. Il task 4 registra anche le tre pagine (`accel`, `bussola`, `esc`) con il corpo "Questa schermata arriva dopo" di oggi (`pages::coming_later`); i task 16, 21 e 24 lo sostituiscono.
2. **`MAV1_EXTRA3`, non `SR0_EXTRA3`.** La scheda monta ArduCopter V4.8.0-dev (detto dal proprietario il 01/12/2026). Lì il parametro del flusso EXTRA3 del primo canale MAVLink è `MAV1_EXTRA3` (2 Hz nel dump del 18/11), e il flusso porta MAG_CAL_PROGRESS e MAG_CAL_REPORT (`STREAM_EXTRA3_msgs` in `GCS_MAVLink_Parameters.cpp`, `master` letto il 01/12/2026, uguale nella 4.7.3). G-Controller legge `MAV1_EXTRA3` e, se manca, il vecchio `SR0_EXTRA3`.
3. **Maschera delle bussole per priorità.** Il firmware avvia la calibrazione per indice di priorità. La maschera ha il bit della priorità (da 0, dopo aver chiuso i buchi dell'elenco `COMPASS_PRIOn_ID` come fa `init()`) per ogni bussola con il `COMPASS_USE` della stessa priorità letto e diverso da zero; un parametro che manca toglie la bussola dalla maschera, e con maschera 0 il comando non parte (per il firmware 0 vuol dire "tutte"). Il chip e il bus si leggono dal `DEV_ID`; interna o esterna da `COMPASS_EXTERNAL`/`COMPASS_EXTERN2`/`COMPASS_EXTERN3` dell'istanza con quel `DEV_ID`, che è il flag da cui il firmware fa dipendere la soglia (`COMPASS_CAL_FIT` per la priorità 0 esterna, il doppio altrimenti). Il dump del 18/11 (dati di prova) ha `COMPASS_EXTERNAL` 1; dal 19/11 la IST8310 è dichiarata interna, con soglia doppia (32 col valore predefinito). La pagina legge i parametri di oggi.
4. **Esito della scheda e calcolo di G-Controller.** L'esito è quello della scheda: una frase per codice 4-10 (`board_sentence`), e "Accetta" solo con SUCCESS. Accanto, separati e con la loro provenienza ("calcolato da G-Controller sui numeri del rapporto"), i tre criteri del fit giudicati sui numeri con il limite usato, nell'ordine di `master` (offset, diagonale, fitness). Le cause da spiegare sono la causa del codice della scheda (6-10) più **ogni** altro criterio fuori limite, senza sceglierne uno; "altro" se non ce n'è. Quando il calcolo non coincide con l'esito (SUCCESS con un criterio fuori, o il criterio del codice 8, 9, 10 trovato rispettato: limiti cambiati dopo l'avvio o arrotondamento sul bordo) la riga lo dice, "Il calcolo di G-Controller non coincide con l'esito della scheda: vale la scheda.", e l'esito non cambia. Il consiglio (`advice`) è di G-Controller e lo dice. Le alternative si mostrano dopo **due** fallimenti consecutivi con una causa in comune. Le fasce 8/15/25 di QGroundControl non si mostrano.
5. **"Eliche tolte" per tutte le calibrazioni**, non solo per motori ed ESC, come chiede la regola dell'utente; il worker la pretende per ogni avvio e per ogni riavvio chiesto da G-Controller. Vale finché si resta sulla pagina, il collegamento resta `Connected` e la scheda non si riavvia: ogni riavvio riconosciuto la consuma. Ogni avvio e ogni riavvio vogliono anche nessuna scrittura dei parametri aperta (`WriteOpen`). E nessun flusso del joypad attivo nel worker (`PilotStream`, `Readiness::pilot_stream`: un MANUAL_CONTROL partito e non ancora fermato da `ManualPause` o da un cambio di scheda; aggiunto all'unione dei task 18 e 20 nella linea unica, 0.2.2): mentre il pilota comanda la scheda non comincia nessuna procedura, e il runtime del pilota a sua volta non si attiva con una procedura in corso o le eliche confermate.
6. **Numeri della sicurezza dei motori** (scelte della procedura): timeout 2 s rinnovato ogni 0,5 s (un quarto del timeout: fino a due rinnovi persi di fila lasciano almeno 0,5 s di margine, al terzo la scheda chiude la prova da sola; il rinnovo parte solo con un COMMAND_ACK ACCEPTED arrivato meno di 1,2 s prima, altrimenti STOP (`AckNotSeen`), così il residuo dipende dal tempo di andata e ritorno e non da tre pacchetti persi); T da 1 a 3 s; gas da 5 a 20 %; la pagina manda un segnale di vita (`KeepAlive`) a ogni frame e il worker ferma i motori se manca da 1 s; STOP rimandato ogni 300 ms (`STOP_RETRY`) finché l'heartbeat dice disarmato o arriva un ACK diverso da ACCEPTED, mai fermato da un ACK ACCEPTED (può essere di un rinnovo di Hold o EscMax); fino ad allora «Arresto richiesto, in attesa della conferma della scheda»; uno STOP a riposo parte solo se la scheda risulta armata; T di default 2 s (`SEQUENCE_SECONDS_DEFAULT`). "A terra" vuol dire "disarmato" (ArduCopter disarmato è a terra). SERVO_OUTPUT_RAW si chiede a 10 Hz durante i motori e torna a 5 Hz dopo.
7. **Sequenza in modo PWM se i parametri RC non passano.** Il modo predefinito è la percentuale (verificata al banco il 01/12). Se `RCn_*` non passano il controllo del firmware, la stessa sequenza parte in modo PWM con il valore equivalente `MOT_PWM_MIN + (MAX − MIN) × %`, dichiarato a schermo.
8. **PWM di partenza:** rampa in modo PWM per un motore alla volta, a passi dell'1 % di (MAX − MIN) ogni 0,5 s, fino al 20 %; al clic "Gira" si legge l'uscita in SERVO_OUTPUT_RAW e ci si ferma.
9. **Frequenze delle IMU.** La base chiede già RAW_IMU e SCALED_IMU2 a 25 Hz, dentro i 20-50 Hz della spec: la calibrazione non le cambia (niente da rimettere dopo) e mostra la frequenza misurata come condizione (≥ 20 Hz). MAG_CAL_PROGRESS si chiede a 5 Hz e MAG_CAL_REPORT a 1 Hz all'avvio della bussola, e alla fine tornano alla frequenza della scheda (intervallo 0). Ritardo di avvio della bussola: 4 s.
10. **Tenuta della posa 1,3 s** (spec, costanti di PX4) al posto di 1 s di DESIGN.md; **sei tessere** "Da fare / Ora / Fatta" al posto delle sette della bozza (il livello è una calibrazione a parte); la sagoma dal vivo è ciano e segue la gravità grezza dell'IMU 1, l'obiettivo è magenta tratteggiato. Il task 4 aggiorna DESIGN.md.
11. **Dove si controlla cosa.** Sicurezza (collegamento, disarmo, eliche) e posa (angolo, immobilità, separazione, livella) si controllano nel worker prima di ogni eco: un doppio clic o un'interfaccia sbagliata non possono confermare una posa storta. La stabilità termica abilita solo il pulsante (interfaccia).
12. **Una richiesta della posa 1 mentre si aspetta l'ACK** vale come ACK perso: la sessione parte. Senza nessuna richiesta per 5 s col collegamento vivo, la sessione è "interrotta".
13. **WMM2025 scritto in G-Controller** dai coefficienti ufficiali (nessun crate nuovo).
14. **Tolleranze delle verifiche dopo il riavvio** (della procedura, da tarare al banco): bussola |ΔI| ≤ 3° (spec), dispersione di |B| ≤ 10 % e dell'inclinazione ≤ 6° durante il giro lento, prua contro rotta GPS ≤ 10° camminando ad almeno 1 m/s; accelerometri rifatti: angolo ≤ 3° e | |a| − 1000 mG | ≤ 30 mG. Rollio e beccheggio di ATTITUDE sul piano si mostrano senza verdetto (la spec non dà una soglia).
15. **Profilo:** `AHRS_ORIENTATION` consigliato 4 (FC montata con la freccia J5 verso la coda, 01/12), già nel profilo dall'ondata di correzioni della base. Il finto di `--sim` parte con lo stato del 01/12 (`AHRS_ORIENTATION` 4, `MOT_PWM_TYPE` 2, `RC_SPEED` 1600) sopra la baseline, e con l'ID del secondo accelerometro (`INS_ACC2_ID`, a 0 nel dump del 18/11): manda SCALED_IMU2, quindi ha due IMU.
16. **Registro della calibrazione ESC** in un file JSON nella cartella dei dati dell'utente (`calib::esc_register`, task 9), non nella persistenza di eframe: un registro guasto si rifiuta con il motivo e non si sovrascrive. Valori di `MOT_PWM_TYPE`, `RC_SPEED`, `MOT_PWM_MIN`, `MOT_PWM_MAX`, data e scheda (l'UID di AUTOPILOT_VERSION, `esc_register::board_key`; revisione 2 del task 25): una scheda vede solo le sue voci, e senza l'identità confermata le calibrazioni passate sono «non lette». La Panoramica lo usa per il pezzo `esc` e la pagina per "Serve davvero?".
17. **Sfera:** una sola proiezione ortografica ruotata con l'assetto vero (rollio, beccheggio e imbardata), con la camera fissa della bozza. Il campo terrestre resta fermo e i settori gli passano sotto mentre si gira il drone.
18. **STOP:** rosso pieno con testo bianco e icona (come la pill "Armato") solo mentre un motore è comandato, che è uno stato; neutro ma sempre attivo negli altri momenti.
19. **Tasti.** Nella pagina dei motori qualsiasi tasto ferma i motori; solo nel passo dei due bip della calibrazione ESC (le quattro uscite al massimo) la barra spaziatrice vuol dire "Ho sentito i due bip", cioè la discesa, che è lo STOP.
20. **Ripiego `ESC_CALIBRATION` = 3:** non costruito nella pagina (revisione del task 25): dopo il riavvio la scheda resta cieca fino allo spegnimento e il massimo non si ferma con lo STOP. La procedura resta scritta in `Calibrazione_ESC.md`.

## Dipendenze, esclusioni e dopo questo piano

- **Fuori da questo piano:**
  - CompassMot. Si fa con le eliche montate (girate e spostate) e il drone legato, con il gas dei canali virtuali del joypad. È un task successivo, dopo il piano del joypad: modo sul gas con `BATT_MONITOR` = 3, STOP con gas zero e COMMAND_ACK (Calibrazione_Bussola_Accelerometri.md, CompassMot).
  - Calibrazione della radio. Il joypad Bluetooth sostituisce la ricevente, in un piano a parte.
- **Dipende dal piano del joypad:**
  - la prova motori in percentuale ha bisogno di `RCn_*` validi; il piano del joypad li accorda. Fino ad allora vale la decisione 7;
  - il blocco delle azioni del joypad mentre una pagina di calibrazione è aperta. Questo piano dà `CalState::busy()` e `CalState::props_removed`, che il piano del joypad legge.

## Parallelismo

I gruppi partono in ordine; i task di un gruppo non toccano gli stessi file e possono girare insieme su rami separati, da unire a fine gruppo. Fra parentesi i task da cui dipendono.

| Gruppo | Task | Note |
|---|---|---|
| G1 | 1, 2, 3 | 1 core (`calc`, `calib`, `link.rs`), 2 finto, 3 `drone.rs` |
| G2 | 4 (2), 5, 6, 7, 8, 9 (1) | 4 interfaccia comune; 5-9 un file di `calc` ciascuno |
| G3 | 10 (5), 11 (1, 5), 12 (4, 6), 13 (4, 9) | 11 è il primo task di `calib` |
| G4 | 14 (2, 11), 15 (7, 11) | 14 finto, 15 `calib/mag.rs` e `link.rs` |
| G5 | 16 (3, 4, 14), 17 (6, 14, 15), 18 (9, 15) | |
| G6 | 19 (10, 16), 20 (17, 18), 21 (12, 15, 17) | pagine Accelerometri e Bussola in file diversi |
| G7 | 22 (19), 23 (8, 21), 24 (13, 18, 20) | tre pagine, tre cartelle |
| G8 | 25 (24) | tocca anche `pages/mod.rs` e `app.rs` |
| G9 | 26 (25) | Panoramica e documenti |
| G10 | 27 | al banco, con l'utente |

Proprietà dei file condivisi: `link.rs`, `calib/mod.rs` e `vehicle.rs` sono della catena 1 → 11 → 15 → 18; `sim/mod.rs` della catena 2 → 14 → 17 → 20; `tests/common/mod.rs` solo dei task 2 e 11; `DESIGN.md` solo dei task 4 e 26; `main.rs`, `app.rs` e `pages/mod.rs` solo dei task 4, 25 e 26.

## Struttura dei file

```
G-Controller/
  profile/seacontroller.toml            AHRS_ORIENTATION consigliato 4 (già fatto)
  crates/gc-core/
    data/wmm/WMM2025.COF                coefficienti WMM2025, valori di prova e LEGGIMI.md (task 8)
    src/calc/mod.rs                     vettori (task 1)
    src/calc/pose.rs                    pose, monitor della posa, temperatura, trim (task 5)
    src/calc/geodesic.rs                80 settori, maschera, suggerimento (task 6)
    src/calc/compass.rs                 DEV_ID, maschera, soglie, rapporto, cause (task 7)
    src/calc/wmm.rs                     WMM2025 e verifiche contro il modello (task 8)
    src/calc/mag_check.rs               verifiche della bussola con i soli dati della scheda (task 23)
    src/calc/motors.rs                  Quad X, tempi, comando di stop, parametri RC, voce del registro ESC (task 9)
    src/calib/esc_register.rs           registro degli ESC su disco (task 9)
    src/fsutil.rs                       scrittura atomica e pulizia dei .tmp (task 9)
    src/calc/accel_check.rs             verifica degli accelerometri (task 10)
    src/calib/mod.rs                    controlli, richieste, stato pubblicato (task 1, 11, 15, 18)
    src/calib/accel.rs                  sei pose, livello, giroscopi (task 11)
    src/calib/mag.rs                    bussola di bordo (task 15)
    src/calib/motors.rs                 prova motori ed ESC (task 18)
    src/sim/mod.rs                      FakeVehicle e Responder (task 2, 14)
    src/sim/telemetry.rs                telemetria del finto (task 2)
    src/sim/motion.rs                   movimento simulato (task 2, 14)
    src/sim/accel.rs, mag.rs, motors.rs procedure del finto (task 14, 17, 20)
    tests/common/bare.rs                aiutante "Bare" spostato da tests/sim.rs (task 2)
    tests/common/board.rs               scheda scriptata su memory_pair (task 11)
    tests/calib*.rs, sim_*.rs, e2e_*.rs
  crates/gc-app/src/
    calib_ui.rs                         pezzi comuni delle calibrazioni (task 4)
    drone.rs                            scena della posa (task 3)
    sphere.rs                           sfera della bussola (task 12)
    quad.rs                             Quad X dei motori (task 13)
    pages/accelerometri.rs + accelerometri/   (task 16, 19, 22)
    pages/bussola.rs + bussola/              (task 21, 23)
    pages/motori.rs + motori/                (task 24, 25)
```

---

### Task 1: Fondazione del core: vettori, controlli di sicurezza, riavvio

**File:**
- Modifica: `crates/gc-core/src/lib.rs` (`pub mod calc;`, `pub mod calib;`), `crates/gc-core/src/link.rs`, `crates/gc-core/src/streams.rs`
- Crea: `crates/gc-core/src/calc/mod.rs`; e, con il solo commento `//!` del modulo, `calc/pose.rs`, `calc/geodesic.rs`, `calc/compass.rs`, `calc/wmm.rs`, `calc/accel_check.rs`, `calc/motors.rs`
- Crea: `crates/gc-core/src/calib/mod.rs`
- Test: `crates/gc-core/tests/calib.rs` e test interni a `calc/mod.rs`, `calib/mod.rs`, `streams.rs`

**Interfacce:**
- Consuma: `Gcs`, `Command`, `Shared`, `Worker` (`link.rs`), `FakeVehicle` (base).
- Produce:
  - `calc`: `pub type V3 = [f64; 3]`; `dot(a: V3, b: V3) -> f64`, `cross(a, b) -> V3`, `norm(a) -> f64`, `sub(a, b) -> V3`, `scale(a, k: f64) -> V3`, `unit(a) -> Option<V3>` (`None` sotto 1e-9), `angle_deg(a, b) -> Option<f64>` (acos limitato a [−1, 1]; `None` con un vettore nullo), `wrap_deg(a: f64) -> f64` in (−180, 180].
  - `calib`:
    - `pub const CAL_HEARTBEAT_FRESH: Duration` = 2 s;
    - `pub enum Flow { Accel, Level, Gyro, Mag, Motors }` con `fn label(self) -> &'static str` ("calibrazione degli accelerometri", "calibrazione del livello", "calibrazione dei giroscopi", "calibrazione della bussola", "prova dei motori");
    - `#[derive(Debug, Clone, PartialEq)] pub enum CalError { NotConnected, NoFreshHeartbeat, Armed, PropsNotConfirmed, PropsNeededForReboot, Busy(Flow) }` con `Display` in italiano (per esempio `Armed` → "Il drone è armato: disarma prima di cominciare"; `PropsNeededForReboot` → "Eliche tolte non confermate: al riavvio la scheda può avviare da sola la calibrazione degli ESC e far girare i motori"); i task 11, 15 e 18 aggiungono le loro voci;
    - `pub struct Readiness { pub connected: bool, pub heartbeat_age: Option<Duration>, pub armed: bool, pub props_removed: bool }`;
    - `pub fn start_gate(r: &Readiness) -> Result<(), CalError>`, che controlla in quest'ordine NotConnected, NoFreshHeartbeat, Armed, PropsNotConfirmed;
    - `pub fn action_gate(r: &Readiness) -> Result<(), CalError>`: le prime tre, senza le eliche ("Accetta");
    - `pub fn command_long(target: (u8, u8), command: MavCmd, params: [f32; 7]) -> MavMessage`;
    - `pub fn reboot_command(target: (u8, u8)) -> MavMessage`: comando 246 con param1 = 1;
    - `#[derive(Debug, Clone, PartialEq)] pub enum CalRequest { PropsRemoved(bool), Reboot }` (poi `Accel`, `Mag`, `Motor`);
    - `#[derive(Debug, Clone, PartialEq)] pub struct Refusal { pub at: Instant, pub error: CalError }`;
    - `#[derive(Debug, Clone, Default, PartialEq)] pub struct RebootTrack { pub sent_at: Option<Instant>, pub back: bool }`;
    - `#[derive(Debug, Clone, Default)] pub struct CalState { pub props_removed: bool, pub refusals: VecDeque<Refusal>, pub reboot: RebootTrack }`, al massimo 20 rifiuti, con `pub fn busy(&self) -> Option<Flow>` (dal task 11 accelerometri, livello e giroscopi; ogni task di protocollo aggiunge la sua procedura).
  - `link`: `Command::Calib(CalRequest)`; `Shared::calib: CalState`.
  - `streams`: `pub fn interval_command(target: (u8, u8), msg_id: u32, hz: f32) -> MavMessage` (511, param2 = 1e6/hz); `pub fn default_interval_command(target: (u8, u8), msg_id: u32) -> MavMessage` (param2 = 0, la frequenza di default della scheda); `pub fn base_rate(msg_id: u32) -> Option<f32>` (da `STREAMS`).

**Regole da fissare:**
- `PropsRemoved(true)` vale solo finché il collegamento resta `Connected`: a ogni uscita da `Connected` (Lost, Disconnect, Connect, Failed) torna `false`, e torna `false` con `PropsRemoved(false)`, che il guscio manda a ogni cambio di pagina.
- `Reboot` passa sempre da `start_gate`, eliche tolte comprese, qualunque valore di `ESC_CALIBRATION` si sia letto: al riavvio la scheda può avviare da sola la calibrazione degli ESC, e il valore letto non è una garanzia (il protocollo dei parametri non dà un identificativo alle risposte, e una copia in ritardo o doppia può imitare un cambio vero). Senza le eliche il rifiuto è `PropsNeededForReboot`; con una scrittura dei parametri aperta è `WriteOpen` (il riavvio non parte mai con un valore non confermato). Passati i controlli, il riavvio si registra come mandato (`RebootTrack.sent_at`) solo se `send` ha davvero spedito il comando; se no (silenzio della prova al banco, trasporto chiuso) il rifiuto è `NotSent` e non si registra niente. Un rifiuto va in `refusals` e non manda niente.
- Ogni riavvio della scheda riconosciuto dal worker (`on_reboot`, anche con il collegamento rimasto `Connected`) consuma la conferma "eliche tolte": dopo, ogni avvio e ogni riavvio ne vogliono una nuova.
- **Costi noti dei valori incerti** (task 1b, accettati come la scelta più sicura): ogni risposta che chiude una scrittura si ricorda fino al prossimo scaricamento, perché una sua copia in ritardo può arrivare dopo una scrittura più nuova. Per questo:
  - tornare a un valore già scritto dall'ultimo scaricamento (A, poi B, poi di nuovo A) dà "Confermato" e insieme "Incerto": la risposta ad A non si distingue da una copia della prima. Succede a ogni ritorno e si toglie con "Rileggi i parametri";
  - una scrittura che la scheda rifiuta **senza** `PARAM_ERROR`, rispondendo con un valore già confermato prima, scade dopo 4 s invece di dare "Diverso": registra "Valore riletto in ritardo: X" e poi "Nessuna risposta dalla scheda". Un parametro di sola lettura non è più l'esempio: master manda prima `PARAM_ERROR` (`handle_param_set`, letto su master, la scheda ha la 4.8.0-dev) e l'esito è "Rifiutato dalla scheda" con il motivo e il valore che resta (task F del piano base, 02/12/2026).
- `RebootTrack.back` diventa vero quando, dopo `sent_at`, il worker riconosce un riavvio dal `time_boot_ms` (`on_reboot`) oppure il collegamento torna `Connected` dopo `Lost`.
- `Readiness` si costruisce nel worker al momento del comando, con l'età dell'heartbeat del worker, non con quella pubblicata.
- Profilo: `[[recommended]] AHRS_ORIENTATION` vale già 4, con `why = "Yaw180: freccia J5 della scheda verso la coda"` e `source = "Calibrazione_Bussola_Accelerometri.md, 01/12"`, e `tests/checks.rs` lo segue già (sulla baseline del 18/11 il telaio è `Todo`): il task non li tocca.

- [ ] **Passo 1:** test che devono fallire:
  - in `calc/mod.rs`:
    - `angle_deg([0.,0.,-1000.], [0.,1000.,0.])` vale 90 (entro 1e-9) e `angle_deg([0.;3], [1.,0.,0.]) == None`;
    - `wrap_deg(190.0) == -170.0`, `wrap_deg(-180.0) == 180.0`;
    - `unit([3.,0.,4.]) == Some([0.6, 0.0, 0.8])`.
  - in `calib/mod.rs`, `start_gate_order`:
    - non collegato → `NotConnected`;
    - collegato con heartbeat di 2,1 s → `NoFreshHeartbeat`;
    - heartbeat di 1,9 s e armato → `Armed`;
    - disarmato senza eliche → `PropsNotConfirmed`;
    - tutto vero → `Ok(())`;
    - `action_gate` con le eliche non confermate → `Ok(())`.
  - in `streams.rs`:
    - `interval_command((1,1), 36, 10.0)` ha `param1 == 36.0` e `param2 == 100_000.0`;
    - `default_interval_command((1,1), 191)` ha `param2 == 0.0`;
    - `base_rate(36) == Some(5.0)` e `base_rate(191) == None`.
  - in `tests/calib.rs` (veicolo finto con `listening_gcs`):
    - `reboot_refused_when_armed`: `set_armed(true)`, poi `Calib(Reboot)`. Entro 500 ms l'ultimo rifiuto è `Armed` e il finto non ha ricevuto COMMAND_LONG 246.
    - `reboot_sent_when_disarmed`: con le eliche confermate, il finto riceve un COMMAND_LONG 246 con `param1 == 1.0` e `target_system == 1`.
    - `reboot_needs_props_even_with_esc_calibration_0`: senza le eliche il rifiuto è `PropsNeededForReboot` e il finto non riceve il 246; con le eliche il riavvio parte.
    - `reboot_is_seen_back`: con le eliche confermate e dopo il comando, `pause_heartbeat(3,5 s)`. Lo stato passa per `Lost`, torna `Connected` e `calib.reboot.back == true`.
    - `props_confirmation_drops_with_the_link`: `PropsRemoved(true)` dà `props_removed == true`; con `pause_heartbeat(3,5 s)`, a `Lost` torna `false` e resta `false` al ritorno.
- [ ] **Passo 2:** `cargo test -p gc-core`: FAIL (tipi mancanti).
- [ ] **Passo 3:** implementa con le firme sopra. In `Gcs::send` `Command::Calib(_)` non cambia lo stato del collegamento.
- [ ] **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: fondazione delle calibrazioni nel core`.

### Task 2: Veicolo finto: moduli, movimento e parametri del banco

**File:**
- Sposta: `crates/gc-core/src/sim.rs` → `crates/gc-core/src/sim/mod.rs` (`git mv`)
- Crea: `crates/gc-core/src/sim/telemetry.rs` (ci vanno `Telemetry`, `Stream`, `Pose`, `Noise`, `ImuProfile`), `crates/gc-core/src/sim/motion.rs`
- Crea: `crates/gc-core/tests/common/bare.rs` (l'aiutante `Bare`, spostato da `tests/sim.rs` e reso pubblico); modifica `tests/common/mod.rs` (`pub mod bare;`) e `tests/sim.rs`

**Interfacce:**
- Produce:
  - `pub enum SimMotion { Still { roll_deg: f64, pitch_deg: f64, yaw_deg: f64 }, Tumble { speed: f64 } }`. Il movimento di fabbrica è `SimMotion::default()`: fermo a terra, in piano, prua 212°, senza velocità angolari (il vecchio `Bench` dondolava anche a terra e non c'è più).
  - `pub(crate) fn pose_at(m: &SimMotion, t: f64) -> Pose` in `motion.rs`: assetto e velocità angolari del corpo (rad/s).
  - `FakeVehicle::set_motion(&self, m: SimMotion)`, che vale subito.
  - `pub fn bench_params() -> Vec<(String, f32)>`: `baseline_params()` con `AHRS_ORIENTATION` 4, `MOT_PWM_TYPE` 2 e `RC_SPEED` 1600 (lo stato del 01/12), con gli accelerometri e la bussola non calibrati. `simulator_params()` è lo stesso con i sensori fisici già calibrati: il drone finto del simulatore dell'app nasce calibrato e le calibrazioni si possono rifare.
  - In `tests/common/bare.rs`: `pub struct Bare` con gli stessi metodi di oggi (`start`, `with_params`, `send`, `drain_until_quiet`, `wait_message`, `listen`), e in più `pub fn received(&self, d: Duration) -> Vec<MavMessage>` (tutti i messaggi arrivati in `d`).

**Regole da fissare:**
- `Still`: nessuna velocità angolare. La telemetria (RAW_IMU, SCALED_IMU2, ATTITUDE, campo magnetico) segue l'assetto dato, con gli scarti; il rumore dei sensori (accelerometri, giroscopi, bussola, barometri, posizione, quota e velocità) c'è solo da armato o in volo: disarmato e a terra, con `Still`, il drone sta posato e niente si muove (`sim::telemetry`, `Shake`).
- `Tumble`: rotazione continua data da tre sinusoidi di periodo diverso (forma libera). Con `speed` = 1 porta la direzione "giù" del corpo entro 20° da ciascuno dei sei semiassi entro 120 s e tiene |ω| fra 20 e 120 °/s; `speed` moltiplica il tempo.
- Nessun comportamento cambia per chi non chiama `set_motion`: tutti i test di `tests/sim.rs` passano senza modifiche alle attese.

- [ ] **Passo 1:** test che devono fallire, in `motion.rs`:
  - `still_motion_gives_exact_gravity`: `Still { roll_deg: -90.0, .. }` dà `accel_mg()` = (0, 1000, 0) entro 1e-6 e velocità nulle;
  - `tumble_reaches_every_axis`: campionando `Tumble { speed: 1.0 }` da 0 a 120 s a 10 Hz, la direzione "giù" del corpo arriva entro 20° da +X, −X, +Y, −Y, +Z e −Z, e |ω| resta fra 20 e 120 °/s;
  - `bench_params_carry_the_december_state`: `AHRS_ORIENTATION` = 4, `MOT_PWM_TYPE` = 2, `RC_SPEED` = 1600, e lo stesso numero di voci della baseline.
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** sposta e dividi i file, poi implementa. I test esistenti usano `common::bare::Bare`.
- [ ] **Passo 4:** controllo completo: PASS, compresi tutti i test di `tests/sim.rs` senza cambiare le attese.
- [ ] **Passo 5:** commit `G-Controller: veicolo finto diviso in moduli, con movimento comandabile`.

### Task 3: Disegno delle pose

**File:**
- Modifica: `crates/gc-app/src/drone.rs`

**Interfacce:**
- Consuma: `Camera`, `project`, `draw_drone`, `DroneStyle`, `label_sizes`, `fit_camera` (base).
- Produce:
  - `pub enum Support { Floor, Box, Wall }`: solo il piano d'appoggio, una scatola o un muro accanto al drone, perché nelle pose di fianco e di muso il veicolo si appoggia e non si tiene in mano.
  - `pub struct SceneVector { pub body: [f32; 3], pub color: Color32, pub dashed: bool, pub label: &'static str }`: un vettore nel riferimento del corpo del drone dal vivo, lungo 1 per 1 g, disegnato ruotato con il suo assetto.
  - `pub struct HoldRing { pub fraction: f32, pub ready: bool }`.
  - `pub struct PoseScene { pub target: Option<(f32, f32)>, pub live: Option<(f32, f32)>, pub support: Support, pub vectors: Vec<SceneVector>, pub hold: Option<HoldRing> }`: angoli (rollio, beccheggio) in radianti.
  - `pub fn draw_pose_scene(painter: &Painter, rect: Rect, scene: &PoseScene, t: &Tokens)`.
  - `pub fn draw_thumbnail(painter: &Painter, rect: Rect, att: (f32, f32), color: Color32)`.

**Come appare** (DESIGN.md, Drone vettoriale; bozza, Accelerometri):
- l'obiettivo è il drone tratteggiato in `tgt` (6/5);
- il drone dal vivo è pieno in `acc`, con assi e griglia di terra;
- il piano d'appoggio passa sotto il punto più basso del drone;
- il supporto è disegnato in filetto `line2`;
- le frecce sono da 2 px con la punta da 10 px; quella tratteggiata (IMU 2) è 7/5;
- l'anello di tenuta ha raggio 1,58 volte la scala del drone ed è da 3 px: si riempie in `acc` e diventa `ok` quando `ready`;
- le miniature sono a 1,1 px.

- [ ] **Passo 1:** test che devono fallire:
  - `pose_scene_fits_the_stage`: per i sei assetti delle pose (0,0), (−90°,0), (90°,0), (0,−90°), (0,90°), (180°,0), con il supporto e le tre frecce "gravità attesa", "IMU 1" e "IMU 2", in un'area di 480×300 e in una di 636×480, tutti i rettangoli delle etichette stanno dentro l'area e non si sovrappongono tra loro (misurati con `label_sizes`);
  - `thumbnail_stays_inside`: la miniatura a 46×38 px resta dentro il suo rettangolo per i sei assetti.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa riusando `Projector`, `rotate` e `fit_camera`.
- [ ] **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: scena della posa con supporto, frecce e anello di tenuta`.

### Task 4: Interfaccia comune delle calibrazioni

**File:**
- Crea: `crates/gc-app/src/calib_ui.rs`; con il solo commento `//!` del modulo: `crates/gc-app/src/sphere.rs`, `crates/gc-app/src/quad.rs`
- Crea: `crates/gc-app/src/pages/accelerometri.rs`, `pages/bussola.rs`, `pages/motori.rs`, ognuna con la sua `Page` (id `accel`, `bussola`, `esc`; titoli "Accelerometri", "Bussola", "ESC e motori") e il corpo `pages::coming_later` di oggi
- Modifica: `crates/gc-app/src/main.rs` (moduli e `--sim`, che dà al finto `gc_core::sim::simulator_params()` da conn.rs), `src/app.rs`, `src/pages/mod.rs` (moduli, `registry()`, `Page::on_leave`), `src/widgets.rs` (icone)
- Modifica: `G-Controller/DESIGN.md`

**Interfacce:**
- Consuma: `bench_params` (task 2), `CalRequest::PropsRemoved` (task 1), `widgets::{chip, titled_panel, bar, status_look}`, `PieceStatus`, `StatusText`.
- Produce:
  - `Page::on_leave(&mut self, gcs: &Gcs) -> Vec<Command>`, vuoto di default: i comandi propri della pagina che si lascia. `pub fn leave_page(pages: &mut [Box<dyn Page>], left: &str, gcs: &Gcs) -> Vec<Command>` in `pages/mod.rs` dà quelli di `on_leave` della pagina lasciata e poi `PropsRemoved(false)`, che aggiunge sempre il guscio (nessuna pagina lo manda da sé). Il guscio li manda nell'unico punto dove cambia `current` (clic sulla barra laterale o `goto`), prima che la nuova pagina disegni o mandi qualcosa.
  - `widgets::Icon::Stop` (quadrato pieno) e `widgets::Icon::Restart` (freccia circolare).
  - In `calib_ui.rs`:
    - `pub const SIDE_WIDTH: f32 = 430.0`, `pub const MAIN_MIN: f32 = 480.0`;
    - `pub enum CalLayout { Side { main: f32 }, Stacked }` e `pub fn cal_layout(work_width: f32) -> CalLayout`: due colonne (principale e 430 px, 18 px fra loro) se la principale resta ≥ 480 px, altrimenti una sola colonna che scorre;
    - `pub struct Condition { pub ok: Option<bool>, pub label: String, pub value: String, pub source: &'static str, pub note: Option<&'static str> }`, con `pub fn conditions_panel(ui: &mut Ui, t: &Tokens, title: &str, rows: &[Condition])` e `pub fn first_blocker(rows: &[Condition]) -> Option<&str>` (l'etichetta della prima condizione non vera, da scrivere accanto al pulsante spento);
    - `pub fn action_button(ui: &mut Ui, t: &Tokens, label: &str, icon: Option<Icon>, primary: bool, blocked: Option<&str>) -> bool`: il motivo del pulsante spento scritto accanto, a capo se non ci sta;
    - `pub fn props_switch(ui: &mut Ui, t: &Tokens, gcs: &Gcs, confirmed: bool)`: casella "Ho tolto le eliche", con la nota "Osservazione dell'operatore: vale qui fino a un riavvio della scheda o a una caduta del collegamento";
    - `pub fn procedure_tag(ui: &mut Ui, t: &Tokens, kind: TagKind)` con `pub enum TagKind { Tolerance, Choice, Operator }`: "tolleranza della procedura", "scelta della procedura", "osservazione dell'operatore", in caption `tx2`;
    - `pub fn step_map(ui: &mut Ui, t: &Tokens, steps: &[&str], current: usize, done: &[bool])`: la mappa fissa dei passi, "Passo k di N", con il totale che non cambia;
    - `pub enum Need { Mandatory, Recommended, Done, Unknown }`; `pub fn need(prearm: &[&str], triggers: &[&str], status: Option<PieceStatus>) -> Need`; `pub fn need_chip(ui: &mut Ui, t: &Tokens, n: Need)`. Le pastiglie sono "Obbligatoria" (rossa, croce) solo se un PreArm della scheda contiene una delle frasi, "Consigliata" (ambra, mezzo cerchio) se il pezzo è Todo o Partial, "Fatta" (verde, spunta), "—" (grigia, trattino);
    - `pub const ACCEL_TRIGGERS: &[&str]` = ["3D Accel calibration needed", "Accels calibrated requires reboot", "Accels inconsistent", "Gyros not calibrated", "Gyros inconsistent"]; `pub const MAG_TRIGGERS: &[&str]` = ["Compass not calibrated", "Compass calibrated requires reboot", "Compass offsets too high", "Check mag field"];
    - `pub fn session_texts(texts: &VecDeque<StatusText>, since: SystemTime) -> Vec<&StatusText>` e `pub fn messages_panel(ui: &mut Ui, t: &Tokens, texts: &[&StatusText])` ("Messaggi di ArduPilot", con ora e testo così com'è);
    - `pub fn sim_panel(ui: &mut Ui, t: &Tokens, add: impl FnOnce(&mut Ui))`: il riquadro "Veicolo finto · solo con --sim";
    - `pub fn pressed_key(ctx: &egui::Context) -> Option<egui::Key>`: il primo tasto premuto nel frame, esclusi i modificatori;
    - `pub fn stop_button(ui: &mut Ui, t: &Tokens, live: bool) -> bool`: alto 48 px, a tutta larghezza, testo "STOP" con `Icon::Stop`; rosso pieno con testo bianco solo con `live`.

**DESIGN.md**, nuova sezione "Calibrazioni guidate" e sezioni aggiornate, con le decisioni di questo piano:
- impaginazione a due colonne o in colonna unica (`cal_layout`), con le tre fasce della pagina: mappa dei passi, disegno a proporzioni fisse, istruzione all'imperativo di una riga, riga di supporto e pulsanti;
- condizioni con icona, parola, valore e fonte; etichette di tolleranza e di osservazione; casella delle eliche;
- STOP (decisione 18);
- striscia "Cosa sentirai": suoni nell'ordine del manuale EMAX, il prossimo in magenta, ogni risposta "Sentito" o "Non sentito" segnata come osservazione dell'operatore;
- Drone vettoriale: tenuta 1,3 s; sei tessere "Da fare" (solo contorno), "Ora" (anello magenta) e "Fatta" (spunta verde); a dimensione minima la striscia diventa il testo "Posizione 3 di 6"; sagoma dal vivo ciano; supporti;
- Sfera della bussola: proiezione ortografica ruotata con l'assetto; settore consigliato in magenta; freccia magenta lungo l'arco minimo verso dove si muove quello che si muove (il settore con l'assetto, il cursore senza); etichette dei tre semiassi rivolti all'osservatore (Muso/Coda, Destra/Sinistra, Pancia/Dorso); cursore "sei qui";
- Quad X dei motori: etichette "A · OUT1 · CCW", motore attivo in `acc` con i µs accanto, frecce del verso.

- [ ] **Passo 1:** test che devono fallire, in `calib_ui.rs`:
  - `layout_splits_only_with_room`: `cal_layout(1084.0) == Side { main: 636.0 }` (finestra di 1360 px), `cal_layout(928.0) == Side { main: 480.0 }`, `cal_layout(927.9) == Stacked`, `cal_layout(724.0) == Stacked` (finestra di 1000 px);
  - `need_follows_prearm_then_status`:
    - `need(&["PreArm: 3D Accel calibration needed"], ACCEL_TRIGGERS, Some(Todo)) == Mandatory`;
    - `need(&[], ACCEL_TRIGGERS, Some(Partial)) == Recommended`;
    - `need(&[], ACCEL_TRIGGERS, Some(Done)) == Done`;
    - `need(&[], ACCEL_TRIGGERS, None) == Unknown`;
  - `first_blocker_names_the_first_false_row`: con le righe [ok, None, false, false] dà l'etichetta della terza riga; una riga `None` blocca solo se non c'è una `false` prima di lei.

  Poi, in `pages/mod.rs`, `leaving_a_page_calls_on_leave`: con due pagine di prova che contano le chiamate e un `Gcs::start` senza collegamento, `leave_page` chiama `on_leave` una volta sola, e solo sulla pagina lasciata.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa e aggiorna DESIGN.md.
- [ ] **Passo 4:** controllo completo: PASS. Poi `cargo run -p gc-app -- --sim`:
  - la Panoramica mostra il telaio "Fatto" (stato del 01/12);
  - le voci 2, 3 e 5 aprono le tre pagine con "Questa schermata arriva dopo".
- [ ] **Passo 5:** commit `G-Controller: pezzi comuni delle pagine di calibrazione`.

### Task 5: Pose degli accelerometri: controlli dal vivo

**File:**
- Modifica: `crates/gc-core/src/calc/pose.rs` (con i test)

**Interfacce:**
- Consuma: `calc::{V3, angle_deg, norm, sub, unit}` (task 1).
- Produce:
  - `#[derive(Debug, Clone, Copy, PartialEq, Eq)] pub enum AccelPose { Level = 1, LeftDown = 2, RightDown = 3, NoseDown = 4, NoseUp = 5, Back = 6 }`, con:
    - `pub const ALL: [AccelPose; 6]`;
    - `fn from_param(p: f32) -> Option<AccelPose>` e `fn param(self) -> f32`;
    - `fn expected_mg(self) -> V3`;
    - `fn label(self) -> &'static str` e `fn instruction(self) -> &'static str`;
    - `fn attitude_rad(self) -> (f32, f32)`;
    - `fn support(self) -> bool`: vero per le pose 2-5.
  - `pub const HOLD: Duration` = 1300 ms.
  - `pub struct Tolerances { pub pose_deg: f64, pub level_deg: f64, pub still_mg: f64, pub gyro_rad_s: f64, pub separation_deg: f64, pub disagreement_deg: f64 }` e `pub const PROCEDURE: Tolerances` = 15°, 5°, 25 mG, 0,1 rad/s, 60°, 10°.
  - `pub struct ImuSample { pub at_ms: u64, pub acc_mg: V3, pub gyro_rad_s: V3 }`.
  - `pub struct ImuCheck { pub mean_mg: Option<V3>, pub angle_deg: Option<f64>, pub spread_mg: Option<f64>, pub gyro_rad_s: Option<f64>, pub still_ms: u64, pub separation_deg: Option<f64>, pub angle_ok: bool, pub still_ok: bool, pub separation_ok: bool }`.
  - `pub struct PoseVerdict { pub pose: AccelPose, pub imu: [ImuCheck; 2], pub disagreement_deg: Option<f64>, pub disagree: bool, pub level_checked: bool, pub hold: f32, pub ready: bool }`.
  - `pub struct PoseMonitor`, con:
    - `fn new() -> Self`, `fn push(&mut self, imu: usize, s: ImuSample)` e `fn reset(&mut self)`;
    - `fn means(&self) -> [Option<V3>; 2]`;
    - `fn verdict(&self, pose: AccelPose, confirmed: &[[V3; 2]], level_checked: bool, tol: &Tolerances) -> PoseVerdict`.
  - `pub struct ThermalTrend`, con `fn push(&mut self, at_ms: u64, temp_c: f32)`, `fn slope_c_per_min(&self) -> Option<f64>` e `fn stable(&self) -> Option<bool>` (pendenza < 0,5 °C/min su 60 s; `None` con meno di 60 s di dati) e `fn span(&self) -> Option<ThermalSpan>` (prima e ultima temperatura, durata, campioni, pendenza solo a finestra coperta). Rettifica del 02/12/2026: finestra e soglia sono «scelta della procedura» e la condizione è un consiglio, non un blocco.
  - `pub fn attitude_from_gravity(acc_mg: V3) -> (f64, f64)`: rollio = atan2(−ay, −az), beccheggio = atan2(ax, √(ay² + az²)), in radianti.
  - `pub fn trim_preview_deg(acc_mg: V3) -> (f64, f64)`: la stessa formula in gradi, cioè il trim che calcolerà la scheda.
  - `pub fn parse_trim_ok(text: &str) -> Option<(f32, f32)>`: legge "Trim OK: roll=0.52 pitch=-1.03 yaw=0.00" (il formato di `_calculate_trim`, campi separati da uno spazio).
  - Tutti i tipi derivano `Debug`, `Clone` e `PartialEq`: finiscono nello stato pubblicato (`AccelView`).

**Valori della spec:**
- vettori attesi in mG: in piano (0, 0, −1000); fianco sinistro giù (0, +1000, 0); fianco destro giù (0, −1000, 0); muso giù (−1000, 0, 0); muso su (+1000, 0, 0); a pancia in su (0, 0, +1000);
- `label`: "In piano", "Fianco sinistro giù", "Fianco destro giù", "Muso giù", "Muso su", "A pancia in su";
- `instruction`: "Appoggia il drone in piano, sulle zampe, e non toccarlo"; "Appoggia il drone sul fianco sinistro, contro un supporto, e non toccarlo"; lo stesso per il fianco destro; "Appoggia il drone sul muso, contro un muro, e non toccarlo"; "Appoggia il drone sulla coda, muso in alto, contro un muro, e non toccarlo"; "Capovolgi il drone a pancia in su e non toccarlo".

**Algoritmo del monitor** (per IMU, su tempo della scheda `at_ms`; un campione con `at_ms` non maggiore dell'ultimo si scarta):
- Una **serie** è fatta di campioni consecutivi in cui ogni nuovo campione dista meno di `still_mg` dalla media della serie (calcolata prima di aggiungerlo) e ha |giroscopio| < `gyro_rad_s`.
- Un campione che non rispetta una delle due condizioni apre una serie nuova, che comincia da lui.
- `still_ms` = `at_ms` dell'ultimo campione − `at_ms` del primo della serie.
- `spread_mg` = la massima distanza dalla media fra i campioni della serie negli ultimi 1300 ms.
- `angle_deg` è l'angolo fra la media della serie e `expected_mg`; il limite è `level_deg` per la posa in piano e `pose_deg` per le altre.
- `separation_deg` è il minimo angolo fra la media della serie e i vettori già confermati di quella IMU (`None` se non ce ne sono).
- `ready` vale solo se, per **tutte e due** le IMU, `still_ms` ≥ 1300 e `angle_ok`, e `separation_ok` (o nessuna posa confermata). Per la posa in piano serve anche `level_checked`.
- `hold` = il minimo dei due `still_ms` / 1300, limitato a [0, 1], se tutte e due le IMU hanno `angle_ok`; altrimenti 0.
- `disagree` = angolo fra le due medie > 10°: si segnala ma non blocca.

- [ ] **Passo 1:** test che devono fallire (campioni ogni 40 ms, giroscopio nullo, salvo dove detto):
  - `level_still_becomes_ready_after_1300_ms`: in piano con `level_checked` vero, l'ultimo campione a 1280 ms dà `ready == false`, quello a 1320 ms dà `ready == true`;
  - `a_30_mg_bump_restarts_the_hold`: a 1000 ms un campione IMU 1 vale (30, 0, −1000). A 1320 ms `ready == false`; diventa vero solo da 2300 ms in poi;
  - `pose_tolerance_is_15_degrees`: con `LeftDown` e la media inclinata di 14,9° vale `angle_ok`; con 15,1° no;
  - `level_needs_5_degrees_and_the_spirit_level`: a 4,9° con `level_checked` falso `ready == false`, con vero `true`; a 5,1° `false`;
  - `separation_below_60_degrees_blocks`: con un vettore confermato a 59° dalla media `separation_ok == false`; a 61° `true`;
  - `imu_disagreement_is_flagged_not_blocking`: con `NoseUp`, IMU 1 esatta e IMU 2 inclinata di 11°, tutte e due dentro i 15° dalla posa: `disagree == true`, `ready == true`;
  - `gyro_over_0_1_rad_s_is_never_still`: con il giroscopio a (0,11; 0; 0) su ogni campione, `still_ms == 0`;
  - `attitude_from_gravity_for_each_pose`: dall'`expected_mg` di ogni posa, in gradi, (0, 0), (−90, 0), (90, 0), (0, −90), (0, 90) e (±180, 0);
  - `trim_preview_matches_the_firmware_formula`: (0; 17,452; −999,848) dà rollio −1,00° ± 0,01 e beccheggio 0; (−17,452; 0; −999,848) dà beccheggio −1,00° ± 0,01;
  - `parse_trim_ok`: "Trim OK: roll=0.52 pitch=-1.03" dà `Some((0.52, -1.03))`; "Trim rejected" dà `None`;
  - `thermal_trend_needs_one_minute`: una salita di 0,3 °C/min per 65 s a 1 Hz dà pendenza 0,3 ± 0,01 e `stable() == Some(true)`; una di 0,7 °C/min dà `Some(false)`; 50 s di dati danno `None`;
  - `pose_params_round_trip`: `from_param(4.0) == Some(NoseDown)`; `from_param(16777215.0)`, `from_param(16777216.0)` e `from_param(0.0)` danno `None`.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: controlli dal vivo delle pose degli accelerometri`.

### Task 6: Griglia geodetica degli 80 settori e suggerimento "verso dove"

**File:**
- Modifica: `crates/gc-core/src/calc/geodesic.rs` (con i test)

**Interfacce:**
- Consuma: `calc::{V3, angle_deg, cross, dot, unit}` (task 1).
- Produce:
  - `pub const SECTIONS: usize = 80`;
  - `pub fn section(v: V3) -> Option<usize>`;
  - `pub fn section_center(i: usize) -> Option<V3>`: versore del baricentro del sotto-triangolo, `None` fuori da 0..80;
  - `pub fn covered(mask: &[u8; 10], i: usize) -> bool` e `pub fn covered_count(mask: &[u8; 10]) -> usize`;
  - `pub fn nearest_missing(mask: &[u8; 10], dir: V3) -> Option<usize>`;
  - `pub fn body_direction_words(v: V3) -> Option<String>`: `None` per un vettore nullo o non finito;
  - `pub struct Hint { pub section: usize, pub target: V3, pub angle_deg: f64, pub drone_axis: Option<V3>, pub text: String }`;
  - `pub fn hint(mask: &[u8; 10], field_body: V3) -> Option<Hint>`.

**Regole da fissare:**
- **Numerazione dei settori:** la stessa di ArduPilot. È un porting di `libraries/AP_Math/AP_GeodesicGrid.cpp`: 12 vertici con il rapporto aureo, i 20 triangoli nell'ordine di ArduPilot, i sotto-triangoli dai punti medi, indice = 4 × triangolo + sotto-triangolo. `section` usa lo stesso argomento `inclusive` con cui la chiama `CompassCalibrator::update_completion_mask`.
- **Bit della maschera:** il settore k è il bit `k % 8` del byte `k / 8`, come in `update_completion_mask`.
- **Suggerimento:** `target` è il centro del settore mancante più vicino alla direzione del campo misurato (`field_body`, da RAW_IMU). `angle_deg` è l'angolo fra i due; `drone_axis` = unit(target × field) è l'asse, negli assi del corpo, intorno a cui il DRONE gira di `angle_deg` (regola della mano destra) per portare `target` sul campo: il vettore campo visto dal corpo gira in verso opposto. `drone_axis` è `None` con campo e target paralleli o opposti; i due casi si distinguono con `angle_deg` (circa 0 o circa 180). Maschera e campo devono essere della stessa bussola (RAW_IMU è la bussola 0); il suggerimento è approssimato, perché il firmware mette nei settori il campo grezzo con la stima in corso degli offset e RAW_IMU porta il campo con gli offset salvati: i `///` di `hint` e `Hint` lo dicono.
- **Testo:** "Punta {parole} del drone dove punta il campo magnetico: a nord e, nell'emisfero nord, in basso": il verso conta, il verso opposto copre il settore i + 40. Le parole nominano il semiasse più vicino: +X "il muso", −X "la coda", +Y "il fianco destro", −Y "il fianco sinistro", +Z "la pancia", −Z "il dorso". Il secondo semiasse si aggiunge con " e " se la sua componente è ≥ 0,38 (circa sin 22,5°).
- `hint` restituisce `None` quando la maschera è piena o il campo è nullo o non finito.

- [ ] **Passo 1:** test che devono fallire:
  - `every_center_maps_to_its_section`: `section(section_center(i)?) == Some(i)` per gli 80 settori, con centri unitari; `section` di [0,0,0], di NaN e di ∞ è `None`; `section_center(80) == None`;
  - `matches_ardupilot_cases`: i casi di `libraries/AP_Math/tests/test_geodesic_grid.cpp` di ArduPilot (i 12 vertici con i loro insiemi di settori, i 4 vettori fissi, i 7 vettori per settore), copiati in una tabella nel test con il riferimento al file;
  - `triangles_are_the_ardupilot_ones`: i 20 triangoli coincidono con la tabella del test del firmware, digitata a parte come oracolo indipendente;
  - `inverse_of_first_triangle_matches_the_firmware_table`: i coefficienti degli assi nella base di T_0 coincidono con `_inverses[0]` entro 1e-6, con la derivazione a mano;
  - `hand_derived_sections`: (0, g, 2g+1) → 52 e l'opposto → 12; +X in {24, 25, 27, 40, 41, 43}, +Z in {52, 53, 55, 72, 73, 75};
  - `opposite_directions_are_forty_sections_apart`: section(−centro_i) = (i + 40) % 80;
  - `every_direction_falls_in_exactly_one_section`: 4000 direzioni della spirale di Fibonacci, fuori dai bordi un solo cono le contiene e `section` dà quello; tutti gli 80 settori ricevono direzioni;
  - `mask_bits_follow_ardupilot`: una maschera con `0b0000_0101` nel byte 0 e `0b1000_0000` nel byte 9 copre i settori 0, 2 e 79, e `covered_count == 3`; `covered_count(&[0xFF; 10]) == 80`; `covered(…, 80)` è falso;
  - `nearest_missing_is_the_closest_uncovered_center`: maschera piena tranne i settori 12 e 47; con `dir` = centro del 47 ruotato di 3° il risultato è `Some(47)`; maschera piena, `dir` nullo, ∞ o NaN danno `None`;
  - `nearest_missing_tells_apart_adjacent_sections`: settori adiacenti 52 e 53 scoperti; al 60 % dell'arco fra i centri verso il 53 dà 53, al 40 % dà 52;
  - `nearest_missing_takes_the_first_on_a_tie`: 53 e 73 sono alla stessa distanza esatta da +Z; vince il primo, 53;
  - `direction_words`: [0,0,1] dà "la pancia"; [1,0,0] "il muso"; [−1,0,0] "la coda"; [0,1,0] "il fianco destro"; [0,−1,0] "il fianco sinistro"; [0,0,−1] "il dorso"; unit([1,0,1]) "il muso e la pancia" (tutti in `Some`); la soglia 0,38 del secondo semiasse; [0,0,0] e ∞ danno `None`;
  - `hint_text`: con il solo settore mancante intorno a +Z (il 53) il testo è esattamente "Punta la pancia del drone dove punta il campo magnetico: a nord e, nell'emisfero nord, in basso"; con la maschera piena, il campo nullo o NaN `hint` è `None`;
  - `opposite_sections_give_different_sentences`: per ogni settore i la frase di i + 40 è diversa e tutte e due dicono "dove punta il campo magnetico";
  - `rotations_bring_the_field_onto_the_target`: con Rodrigues, indipendente dalla formula di produzione, il campo ruotato di −`angle_deg` intorno a `drone_axis` (il drone che gira) ritrova `target`, e lo stesso ruotandolo di +`angle_deg` intorno a −`drone_axis`; il verso sbagliato no;
  - `no_axis_when_field_and_target_are_parallel_or_opposite`: campo sul centro dell'unico settore mancante → `angle_deg` circa 0 e `drone_axis` `None`; campo opposto → circa 180 e `None`.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: settori della bussola e suggerimento calcolato`.

### Task 7: Bussole, soglie e rapporto della calibrazione

**File:**
- Modifica: `crates/gc-core/src/calc/compass.rs` (con i test)

**Interfacce:**
- Consuma: `checks::ParamLookup` (base).
- Produce:
  - `pub struct DevId { pub bus_type: u8, pub bus: u8, pub address: u8, pub devtype: u8 }`;
  - `pub fn decode_dev_id(id: u32) -> DevId`: bit 0-2 tipo di bus, 3-7 bus, 8-15 indirizzo, 16-23 tipo;
  - `pub fn chip_name(devtype: u8) -> Option<&'static str>`: solo 0x0A → "IST8310", il chip di bordo (prodotto, principio 2);
  - `pub fn bus_name(bus_type: u8) -> &'static str`: 1 "I2C", 2 "SPI", 3 "DroneCAN", 4 "SITL", 5 "MSP", 6 "seriale", 7 "WSPI", altri "sconosciuto";
  - `pub fn describe_dev_id(id: u32) -> String`: per esempio "IST8310 · I2C bus 1 · 0x0E", e "tipo 0x0B · …" per un chip senza nome; il nome del chip solo su I2C e SPI (su DroneCAN il tipo è il numero del sensore);
  - `pub struct CompassSlot { pub priority: u8, pub dev_id: u32, pub instance: Option<u8>, pub external: Option<bool>, pub used: Option<bool> }`;
  - `pub fn compass_slots(p: &dyn ParamLookup) -> Vec<CompassSlot>`: da `COMPASS_PRIO1..3_ID` ≠ 0 con i buchi chiusi come nel firmware, istanza dal `COMPASS_DEV_ID`/`DEV_ID2`/`DEV_ID3` uguale, `external` da `COMPASS_EXTERNAL`/`EXTERN2`/`EXTERN3` dell'istanza (≠ 0), `used` da `COMPASS_USE`/`USE2`/`USE3` della priorità; un parametro che manca dà `None`;
  - `pub fn cal_mask(slots: &[CompassSlot]) -> u8`: il bit della priorità per ogni bussola con `used == Some(true)`; con 0 il comando non si manda (per il firmware 0 vuol dire "tutte");
  - `pub fn fitness_threshold(cal_fit: f32, slot: &CompassSlot) -> Option<f32>`: `cal_fit` se priorità 0 ed esterna, altrimenti 2 × `cal_fit`; `None` per la priorità 0 senza il flag esterno;
  - `pub struct Limits { pub threshold: Option<f32>, pub threshold_doubled: Option<bool>, pub offs_max: Option<f32>, pub auto_rot: Option<u8>, pub external: Option<bool>, pub orient: Option<u8> }` con `Limits::from_params(p, slot)` (`COMPASS_CAL_FIT`, `COMPASS_OFFS_MAX`, `COMPASS_AUTO_ROT`, il flag esterno della bussola e `COMPASS_ORIENTn` della sua istanza), e `pub fn slot_of(slots, r) -> Option<&CompassSlot>` (la bussola con `priority == compass_id`);
  - `#[derive(Debug, Clone, PartialEq)] pub struct MagReport { pub compass_id: u8, pub status: MagCalStatus, pub autosaved: bool, pub fitness: f32, pub ofs: [f32; 3], pub diag: [f32; 3], pub offdiag: [f32; 3], pub orientation_confidence: f32, pub old_orientation: u8, pub new_orientation: u8, pub scale_factor: f32 }` con `impl From<&MAG_CAL_REPORT_DATA>`: rotazioni grezze di `enum Rotation`, `compass_id` è la priorità;
  - le costanti `OFFS_WIKI_MG = 600.0` (soglia empirica del wiki), `OFFS_EXPECTED_MG = 90.0` (ordine di grandezza di questo drone, 01/12), `DIAG_MIN = 0.2` e `DIAG_MAX = 5.0` (esclusi), `OFFDIAG_MAX = 1.0` (escluso), `CONFIDENCE_MIN = 2.0` (regola del firmware sulla fiducia, solo nel caso di fallimento), `UNKNOWN_LIMIT = "Soglia non nota"`, `COMPUTED_SOURCE`, `ADVICE_SOURCE`, `DISAGREEMENT`;
  - `pub struct ReportCheck { pub threshold: Option<f32>, pub fitness_ok: Option<bool>, pub offset_len: f32, pub offset_ok: Option<bool>, pub offset_over_wiki: bool, pub diag_ok: bool, pub offdiag_ok: bool, pub scale_pct: Option<f32>, pub orientation_changed: Option<bool>, pub orientation_pass: Option<bool> }`: `orientation_pass` è il controllo dell'orientamento superato (SUCCESS), non superato (FAILED_ORIENTATION) o non eseguito (`None`), mai un confronto della fiducia;
  - `pub fn check_report(r: &MagReport, limits: &Limits) -> ReportCheck`: senza limite il giudizio è `None`; `scale_pct` = (scale_factor − 1) × 100, `None` con `scale_factor` = 0 ("nessuna posizione"); orientamento `None` se il firmware non l'ha controllato in quella corsa (`pub fn orientation_checked(r, &Limits) -> bool`: solo SUCCESS o FAILED_ORIENTATION, `COMPASS_AUTO_ROT` noto e ≠ 0, bussola interna oppure esterna con `COMPASS_ORIENTn` noto e fisso, < 44); `pub fn orientation_sentence(r, &ReportCheck) -> String`: superato, non superato o non eseguito, con la fiducia come numero;
  - `pub fn board_sentence(status) -> Option<&'static str>`: una frase per codice 4-10 con quello che ha detto la scheda;
  - `pub struct ComputedCriterion { pub cause, pub ok: Option<bool>, pub limit: String }` e `pub fn computed_criteria(&ReportCheck, &Limits) -> [ComputedCriterion; 3]`: offset, diagonale, fitness con il limite usato;
  - `pub struct Judgement { pub board_success: Option<bool>, pub board_cause: Option<FailureCause>, pub computed_failures: Vec<FailureCause>, pub disagreements: Vec<FailureCause> }` con `fn causes(&self) -> Vec<FailureCause>`, `fn disagrees(&self, cause: FailureCause) -> bool` (la riga di quel criterio porta `DISAGREEMENT`) e `fn any_disagreement(&self) -> bool`, e `pub fn judge(r, &Limits) -> Judgement` (decisione 4: vale la scheda). Disaccordo su un criterio: la scheda l'ha già superato per il suo codice (SUCCESS e 6: tutti e tre; 9: l'offset; 10 con fitness non NaN: offset e diagonale) e il calcolo lo trova fuori, oppure il codice lo nomina (8, 9, 10) e il calcolo lo trova rispettato. Un criterio fuori limite che la scheda non ha giudicato è una causa in più (`computed_failures`);
  - `pub fn limit_word(ok: Option<bool>) -> &'static str`: "Ok", "Fuori limite" o "Soglia non nota";
  - `pub enum FailureCause { Radius, Orientation, ResidualsHigh, Offsets, DiagScaling, Other }`, e `pub fn advice(c: FailureCause) -> &'static str`, il consiglio di G-Controller (`ADVICE_SOURCE`);
  - `pub fn orientation_words(o: u8) -> String`, rotazioni 0-43 e 100-102 di `rotations.h`;
  - `pub struct RepeatTracker` con `fn record(&mut self, causes: &[FailureCause]) -> bool` (vero dal secondo fallimento consecutivo con una causa in comune) e `fn clear(&mut self)`;
  - `pub fn extra3_rate(p: &dyn ParamLookup) -> Option<(&'static str, f32)>`: prima `MAV1_EXTRA3`, poi `SR0_EXTRA3`.

**Testi di `advice`** (dalla spec):
- Radius: "Fix GPS e disturbi";
- Orientation: "AHRS_ORIENTATION o COMPASS_ORIENTx";
- ResidualsHigh: "Disturbi, copertura, cavi che si muovono";
- Offsets: "Parti magnetizzate o COMPASS_OFFS_MAX troppo basso";
- DiagScaling: "Diagonale fuori dai limiti del firmware: disturbi o copertura";
- Other: "Calibrazione fallita: leggi i messaggi della scheda".

- [ ] **Passo 1:** test che devono fallire:
  - `dev_id_of_the_board`: `decode_dev_id(658953)` dà bus_type 1, bus 1, address 0x0E, devtype 0x0A, e `describe_dev_id(658953) == "IST8310 · I2C bus 1 · 0x0E"`;
  - `dump_of_18_11_lists_one_compass_flagged_external`: nel dump del 18/11 (dati di prova; dal 19/11 la bussola è interna) c'è una sola voce (priorità 0, istanza 0, `external == Some(true)`, usata), `cal_mask == 1` e la soglia vale 16 con `COMPASS_CAL_FIT` 16; con `COMPASS_EXTERNAL` 0 vale 32; una voce di priorità 1 vale 32;
  - `check_report_against_the_limits`:
    - fitness 12 contro 16: ok;
    - ofs (60, −50, 40): lunghezza 87,75 ± 0,01, ok, sotto 600;
    - diag (1,02; 0,98; 1,01) ok; offdiag (0,01; −0,02; 0) ok;
    - `scale_factor` 1,03 dà `scale_pct` 3,0 ± 1e-4, e 0 dà `None`;
    - orientamento non cambiato e `orientation_pass == Some(true)`;
  - `judge`: FAILED con fitness 20 contro 16 dà `ResidualsHigh`; FAILED con ofs (1900, 0, 0) e `OFFS_MAX` 1800 dà `Offsets`; FAILED con diag (6, 1, 1) dà `DiagScaling`; FAILED senza nulla fuori limite dà `Other`; FAILED con più numeri fuori limite li dà tutti; ognuno dei codici 6-10 dà la sua causa e il suo consiglio, più gli altri criteri fuori limite; SUCCESS non dà cause;
  - `the_board_verdict_wins`: SUCCESS con la fitness oltre la soglia letta adesso, e il codice 10 con la fitness uguale alla soglia, danno `disagrees(ResidualsHigh)` senza cambiare l'esito; 8 e 9 con i numeri nei limiti danno `disagrees` sul loro criterio; con un limite ignoto nessun disaccordo;
  - `criteria_the_board_already_passed`: 6 con offset 1900 contro 1800 dà `disagrees(Offsets)` e le sole cause `[Orientation]`; 9 con offset fuori dà disaccordo sull'offset; 10 con fitness non NaN dà disaccordo su offset e diagonale, con fitness NaN l'offset è una causa in più; 5, 7 e 8 danno cause in più;
  - `orientation_sentences`: SUCCESS con fiducia 1,13 dà "superato" con la rotazione configurata, «nessuna rotazione (ROTATION_NONE)»; la correzione con una bussola esterna; FAILED_ORIENTATION interna con la rotazione trovata (fiducia 2,04) e senza (1,50); non eseguito;
  - `board_sentences`: una frase per codice 4-10, `None` per 0-3;
  - `computed_criteria_carry_their_limits`: i tre limiti a parole, "(2 × COMPASS_CAL_FIT)" per una bussola interna, "Soglia non nota" senza parametri;
  - `report_belongs_to_the_slot_with_its_priority`: `slot_of` trova la bussola con `priority == compass_id`, `None` se non c'è;
  - `orientation_is_judged_only_when_checked`: bussola esterna con `COMPASS_ORIENT` 101 dà `None`, 43 sì e 44 no; interna sì;
  - `orientation_words`: NONE dà "nessuna"; ROLL_180_YAW_90 dà "rollio 180° · imbardata 90°"; PITCH_270 dà "beccheggio 270°"; CUSTOM dà "personalizzata"; 42 e 43, che il crate `mavlink` non conosce, danno "rollio 45°" e "rollio 315°";
  - `repeat_tracker_after_two`: Radius poi Radius dà vero; Radius poi Orientation dà falso;
  - `extra3_rate_reads_either_name` (punto di attenzione 5): la baseline dà `Some(("MAV1_EXTRA3", 2.0))`; una mappa con solo `SR0_EXTRA3` = 0 dà `Some(("SR0_EXTRA3", 0.0))`; senza nessuno dei due, `None`.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: bussole della scheda e lettura del rapporto di calibrazione`.

### Task 8: Modello WMM2025 e verifiche della bussola dopo il riavvio

**Stato:** fatto il 03/12/2026 (ramo `g-cal-t8`). I dati sono stati scaricati il 03/12/2026 dal sito di NOAA NCEI con il permesso del proprietario; provenienza, impronte SHA-256 e condizioni d'uso di NOAA in `crates/gc-core/data/wmm/LEGGIMI.md`, avviso in `installer/Licenze-terze-parti.txt`.
Le verifiche che non vogliono il modello (inclinazione misurata, giro lento, prua, fascia dell'armamento, tolleranze) le aveva già costruite il task 23 in `calc::mag_check`: all'unione con il task 21b restano solo lì, e `calc::wmm` tiene il modello e i confronti con il modello (`inclination_check`, `magthresh_check`, `POST_CAL.inclination_deg`).


**File:**
- Creati: `crates/gc-core/data/wmm/WMM2025.COF` (incorporato con `include_str!`), `WMM2025_TEST_VALUES.txt` (12 righe, tabella 6 del rapporto tecnico) e `WMM2025_TestValues.txt` (100 righe, dall'archivio dei coefficienti), tutti byte per byte come pubblicati (`.gitattributes`: `-text`), e `LEGGIMI.md`.
- Modificati: `crates/gc-core/src/calc/wmm.rs` (con i test), `installer/terze_parti.py` e `installer/Licenze-terze-parti.txt`.

**Interfacce:**
- Consuma: `calc::{V3, norm, wrap_deg}` (task 1).
- Produce (unità nei nomi: `_nt` nanotesla, `_mgauss` milligauss, 1 mG = 100 nT; `_mg` non si usa, perché negli accelerometri vuol dire milli-g):
  - `pub struct Wmm`, con `fn from_cof(text: &str) -> Result<Wmm, String>`, `fn embedded() -> Option<&'static Wmm>` (`OnceLock`; `None` solo con il file incorporato illeggibile, che i test escludono: niente panico), `epoch()`, `valid_until()`, `model_name()`, `release_date()`, `coefficient_count()`, `coefficients(n, m)` e `fn field(&self, lat_deg, lon_deg, height_km, year) -> Result<MagneticField, OutOfModel>`;
  - `pub fn expected_field(lat_deg, lon_deg, height_km, year) -> Result<MagneticField, OutOfModel>`: lo stesso con il modello incorporato (`OutOfModel::Unavailable` se non si legge);
  - `pub enum OutOfModel { BeforeEpoch, Expired, Altitude, Pole, Invalid, Unavailable }` con `text()`: il motivo a parole («modello scaduto: il WMM2025 vale fino al 2030,0»), mai un'estrapolazione;
  - `pub struct MagneticField { pub north_nt, pub east_nt, pub down_nt, pub horizontal_nt, pub total_nt, pub inclination_deg, pub declination_deg, pub zone: PolarZone }`, con `total_mgauss()` e `ned_mgauss()`;
  - `pub enum PolarZone { Normal, Caution, Blackout }` (H sotto 6000 e 2000 nT, rapporto tecnico §1.8) con `from_horizontal_nt` e `text()` (`None` per `Normal`);
  - `pub const ALTITUDE_RANGE_KM = (−1, 850)`, `POLE_LIMIT_DEG = 89,992`, `BLACKOUT_H_NT`, `CAUTION_H_NT`, `NT_PER_MGAUSS = 100`;
  - `pub fn decimal_year(t: SystemTime) -> f64`;
  - `pub fn measured_inclination_deg(mag_body: V3, roll_rad: f64, pitch_rad: f64) -> Option<f64>`;
  - `pub struct SpinCheck` (`Default`) con `push(mag_body, roll_rad, pitch_rad)`, `stats() -> Option<SpinStats>` e `clear()`;
  - `pub struct SpinStats { pub samples: usize, pub b_mean_mgauss: f64, pub b_spread_pct: f64, pub i_mean_deg: f64, pub i_spread_deg: f64 }` con `checks() -> (Check, Check)` (|B|, inclinazione);
  - `pub struct HeadingCheck` (`Default`) con `push(yaw_deg, cog_deg, speed_m_s)`, `mean_error_deg() -> Option<f64>`, `samples()` e `clear()`;
  - `pub struct PostCalTolerances { pub inclination_deg, pub b_spread_pct, pub i_spread_deg, pub heading_deg, pub walk_speed_m_s }` e `pub const POST_CAL` = 3°, 10 %, 6°, 10°, 1 m/s (decisione 14);
  - `pub const ARMING_FIELD_MGAUSS: (f64, f64) = (185.0, 875.0)` (`AP_ARMING_COMPASS_MAGFIELD_MIN/MAX`, `AP_Arming::compass_checks`, master da4c6314 letto il 03/12/2026);
  - `pub enum Verdict { Ok, Advice, Wrong }` e `pub struct Check { pub value: f64, pub verdict: Verdict }`; `inclination_check(&MagneticField, measured_deg) -> Check` (|ΔI| contro 3°), `heading_check(mean_error_deg) -> Check` (contro 10°), `arming_field_check(b_mgauss) -> Check` (fuori da 185-875 è `Wrong`: la scheda non arma);
  - `pub fn magthresh_check(mag_body, roll_rad, pitch_rad, yaw_rad, &MagneticField, magthresh_mgauss) -> Option<MagthreshCheck>` con `pub struct MagthreshCheck { pub xy_mgauss, pub z_mgauss, pub verdict }`: il controllo prima dell'armamento `ARMING_MAGTHRESH` del firmware (nord ed est contro la soglia, giù contro il doppio; `None` con la soglia 0, che il firmware usa per spegnerlo). Oltre la soglia è `Advice`: la scheda confronta con le sue tabelle `AP_Declination`, e decide il suo PreArm.

**Regole fissate:**
- **Calcolo:** come nel rapporto tecnico WMM2025 (§1.2): coordinate geodetiche → sferiche geocentriche (WGS 84), funzioni di Legendre semi-normalizzate di Schmidt fino al grado 12, variazione secolare dall'epoca, componenti riportate al riferimento geodetico. La quota di GPS_RAW_INT è sul livello del mare: la differenza con l'ellissoide (decine di metri, 1-3 nT secondo NOAA) è trascurabile e si scrive nel commento.
- **Finestre:** anni in [2025,0, 2030,0), quote da −1 a 850 km sull'ellissoide, latitudine entro ±89,992° (dove valgono le tolleranze di NOAA); fuori, `OutOfModel` con il motivo.
- **Giudizi («precisa ma non paranoica»):** `Wrong` solo dove la scheda stessa rifiuta (intensità fuori da 185-875 mG); ogni tolleranza della procedura superata, e il confronto con `ARMING_MAGTHRESH`, è `Advice`.
- **Inclinazione misurata:** si porta il campo nel piano orizzontale con rollio e beccheggio, senza l'imbardata:
  - x = bx·cosθ + (by·sinφ + bz·cosφ)·sinθ;
  - y = by·cosφ − bz·sinφ;
  - z = −bx·sinθ + (by·sinφ + bz·cosφ)·cosθ;
  - I = atan2(z, √(x² + y²)).
- **Giro lento:** `b_spread_pct` = (max − min) di |B| / media × 100; `i_spread_deg` = max − min dell'inclinazione; un campo nullo non conta.
- **Prua:** `HeadingCheck` scarta i campioni sotto `walk_speed_m_s`; l'errore è `wrap_deg(yaw − cog)`, mediato come media circolare (`None` se gli errori si annullano).

- [x] **Passo 1:** test che devono fallire (visti fallire: l'interfaccia non c'era):
  - `cof_parses` e `broken_cof_is_refused`: epoca 2025,0, «WMM-2025», «11/13/2024» e 90 coppie di coefficienti (gradi da 1 a 12); file senza chiusura, con una riga in meno o doppia, un numero illeggibile, un grado o un ordine fuori dal modello: rifiutati;
  - `official_test_values` (12 righe della pagina) e `official_test_values_of_the_coefficient_package` (100 righe): X, Y, Z, H, F entro 0,1 nT, le loro variazioni annue entro 0,1 nT/anno, I e D e le loro variazioni entro 0,01°;
  - `outside_validity_is_refused`: 2024,9 dà `BeforeEpoch`, 2030,0 `Expired`; `altitude_range`; `poles_and_bad_input` (zone nera e di cautela, oltre 89,992°, ingressi non numerici); `expected_field_uses_the_embedded_model`;
  - `decimal_year_of_december_first`: 2026-12-01T00:00:00Z dà 2026,91507 ± 1e-5 (anche un anno bisestile e prima del 1970);
  - `inclination_ignores_heading`: un campo di 476 mG con inclinazione 61,2°, visto da rollio 20°, beccheggio −10° e imbardata 130° (stessa formula di `Pose::mag_mgauss` del finto), dà 61,2° ± 0,01;
  - `spin_spread`: |B| 470, 480, 490 e I 60°, 62°, 61° danno `b_spread_pct` 4,167 ± 0,01 e `i_spread_deg` 2,0;
  - `heading_needs_walking`: un campione a 0,5 m/s non conta; (yaw 10°, cog 355°) a 1,4 m/s e (yaw 5°, cog 0°) a 1,2 m/s danno una media di 10,0° ± 0,01;
  - `inclination_check_against_the_model`, `arming_field_range`, `earth_field_difference_against_magthresh`, `tolerances_of_the_procedure`.
- [x] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** test di `calc::wmm`, clippy e fmt: PASS (la suite completa la fa il coordinatore all'unione).
- [x] **Passo 5:** commit.

**Per chi aggiunge le righe alle pagine (task 21 e 23, sopra i rami della Bussola):** l'anno è `decimal_year(SystemTime::now())`; la quota è quella di GPS_RAW_INT in km; un `Err(e)` si mostra con `e.text()` e i valori «—», mai un numero; `field.zone.text()`, se c'è, va accanto alle righe del WMM.

### Task 9: Motori: Quad X, tempi della sequenza, parametri RC e registro degli ESC

**File:**
- Modifica: `crates/gc-core/src/calc/motors.rs` (con i test)
- Crea: `crates/gc-core/src/calib/esc_register.rs` (il registro su disco) e `crates/gc-core/src/fsutil.rs` (scrittura atomica e pulizia dei `.tmp`, comuni con `pilot/config.rs`)

**Interfacce:**
- Consuma: `checks::ParamLookup` (base).
- Produce:
  - `#[derive(Debug, Clone, Copy, PartialEq, Eq)] pub enum Letter { A, B, C, D }`, con `ALL`, `fn seq(self) -> u8` (1-4) e `fn index(self) -> usize`;
  - `pub enum Spin { Ccw, Cw }`;
  - `pub struct MotorSlot { pub letter: Letter, pub motor: u8, pub outputs: Vec<u8>, pub position: &'static str, pub spin: Spin, pub angle_deg: f32 }`, con `fn output(&self) -> Option<u8>` (l'uscita se è una sola) e `fn label(&self) -> String` ("A · OUT1 · CCW"; "A · senza uscita · CCW" se nessuna uscita, tutte lette, ha la funzione del motore; "B · OUT4+OUT16 · CW" se ne ha più di una);
  - `pub struct QuadMap { pub slots: [MotorSlot; 4] }`, con `fn start_outputs(&self) -> Result<[u8; 4], StartError>`, e `pub enum StartError { MotorWithoutOutput { letter: Letter, motor: u8 }, MotorOnSeveralOutputs { letter: Letter, motor: u8, outputs: Vec<u8> } }` con `Display` ("Il motore B non ha un'uscita: nessun SERVOn_FUNCTION vale 36."): la mappa si disegna, ma nessuna prova parte;
  - `pub enum MapError { NotQuadX { class: f32, kind: f32 }, Missing(&'static str), UnreadOutputs(Vec<u8>) }`, con `Display` ("Uscite non lette (2): SERVO5_FUNCTION, SERVO17_FUNCTION"; tre o più consecutive "da SERVO1_FUNCTION a SERVO32_FUNCTION", "SERVO_32_ENABLE non letto");
  - `pub fn quad_map(p: &dyn ParamLookup) -> Result<QuadMap, MapError>`: la mappa solo con tutti i `SERVOn_FUNCTION` elencati letti, perché il firmware fa girare ogni uscita con la funzione di un motore. Le uscite elencate dipendono da `SERVO_32_ENABLE` letto: 0, SERVO1-16 (SERVO17-32 nascoste; se una è letta lo stesso, tutte); altrimenti SERVO1-32; non letto, `Missing("SERVO_32_ENABLE")`;
  - `pub struct SequenceSeconds` con `fn new(seconds: f32) -> Result<SequenceSeconds, SequenceError>` e `fn get(self) -> f32`: T finito, maggiore di 0, da `SEQUENCE_SECONDS_MIN` = 1 a `SEQUENCE_SECONDS_MAX` = 3 s, di default `SEQUENCE_SECONDS_DEFAULT` = 2 s (scelte della procedura, decisione 6; il limite del firmware è `MOTOR_TEST_TIMEOUT_MAX_S` = 600); `pub enum SequenceError { NotANumber, NotPositive, TooShort, TooLong, NoMotors, PastD { first: Letter, max: u8 }, ThrottleOutOfRange }` con `Display`;
  - `pub fn sequence_schedule(t: SequenceSeconds, first: Letter, count: u8) -> Result<Vec<(f32, f32)>, SequenceError>`: inizio e fine di ogni motore; `count` da 1 ai motori fino a D;
  - `pub enum Throttle { Percent(f32), Pwm(u16) }` e `pub struct MotorTestCommand` (campi privati), costruito solo con `fn new(first: Letter, throttle: Throttle, t: SequenceSeconds, count: u8) -> Result<MotorTestCommand, SequenceError>` (gas da 0 a `THROTTLE_CAP_PCT` % o da 800 a 2200 µs) o con `pub fn stop_command() -> MotorTestCommand` (lo STOP, [1, 0, 0, 0, 1, 1, 0]); `fn params(&self) -> [f32; 7]` e i lettori `seq`, `throttle_type`, `throttle`, `timeout_s`, `count`;
  - `pub fn percent_to_pwm(pct: f32, min: u16, max: u16) -> Option<u16>`: `None` fuori da 0-100 %, per NaN e per un PWM fuori da 800-2200 µs;
  - `pub enum RcCheck { Ok, Refused(Vec<String>), Unread { unread: Vec<String>, refused: Vec<String> } }` e `pub fn rc_params_ok(p: &dyn ParamLookup) -> RcCheck`: con parametri non letti si danno i nomi e, accanto, i rifiuti già certi dai valori letti;
  - `#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)] pub struct EscRecord { pub mot_pwm_type: f32, pub rc_speed: f32, pub mot_pwm_min: f32, pub mot_pwm_max: f32, pub date: String }`, con `fn from_params(p, date) -> Result<EscRecord, EscRecordError>` (`pub enum EscRecordError { Unread(Vec<&'static str>), Invalid(String) }`, con `Display`) e `fn check(&self) -> Result<(), String>`;
  - `pub enum EscNeed { NoRecord, Unread(Vec<&'static str>), Changed(Vec<String>), UpToDate }` e `pub fn esc_need(record: Option<&EscRecord>, p: &dyn ParamLookup) -> EscNeed`;
  - in `calib::esc_register`: `EscRegister` (`records`, `latest_for(board)` dalla revisione 2 del task 25, `from_json`, `to_json`), `board_key(BoardUid)`, `fn load(path) -> Result<EscRegister, RegisterError>` e `fn append(path, record) -> Result<EscRegister, RegisterError>`;
  - `pub fn spin_arm_pwm(p: &dyn ParamLookup) -> Option<u16>`: `MOT_PWM_MIN + MOT_SPIN_ARM × (MAX − MIN)`.

**Valori da fissare:**
- **Quad X** (`FRAME_CLASS` 1, `FRAME_TYPE` 1; ordine di prova di `AP_MotorsMatrix`; le lettere vanno in senso orario dal motore anteriore destro):
  - A = Motor1, 45°, "anteriore destro", CCW;
  - B = Motor4, 135°, "posteriore destro", CW;
  - C = Motor2, −135°, "posteriore sinistro", CCW;
  - D = Motor3, −45°, "anteriore sinistro", CW.

  L'uscita di MotorN è la n di `SERVOn_FUNCTION` = 32 + N (N da 1 a 8, n da 1 a 32).
- **Sequenza:** il motore k parte a (k−1)·1,5·T e gira per T; la prova finisce a 5,5·T (motor_test.cpp: pausa del 50 % fra un motore e l'altro, nessuna dopo l'ultimo).
- **Controllo RC** (`pre_arm_rc_check`): per i canali di `RCMAP_ROLL`, `RCMAP_PITCH`, `RCMAP_THROTTLE` e `RCMAP_YAW` servono `RCn_MIN` ≤ 1300 e `RCn_MAX` ≥ 1700; per ogni canale da 1 a 16, `RCn_MIN` ≤ `RCn_TRIM` ≤ `RCn_MAX`. I messaggi sono "RC3_MIN 1350 > 1300", "RC5_TRIM 900 < RC5_MIN 1100" e simili. Un `RCMAP_*` o un `RCn_*` non letto non si presume mai (correzione della revisione del task 9: prima "1-4 se mancano"): la risposta è `Unread` con i nomi.
- **Registro:** `esc_need` confronta `MOT_PWM_TYPE`, `RC_SPEED`, `MOT_PWM_MIN` e `MOT_PWM_MAX` con il registro: "MOT_PWM_TYPE da 0 a 2".

- [ ] **Passo 1:** test che devono fallire:
  - `baseline_quad_x`: sulla baseline le uscite sono A 1, B 4, C 2, D 3; `slots[0].label() == "A · OUT1 · CCW"` e `slots[1].label() == "B · OUT4 · CW"`; con `FRAME_CLASS` 2 il risultato è `Err(NotQuadX { class: 2.0, kind: 1.0 })`;
  - `schedule_matches_the_bench`: `sequence_schedule(T = 3, A, 4)` dà [(0, 3), (4,5, 7,5), (9, 12), (13,5, 16,5)], come le partenze misurate il 01/12 meno la latenza di 0,2 s;
  - `percent_to_pwm_at_ten_percent`: 10 % fra 1000 e 2000 dà `Some(1100)`;
  - `rc_params`: la baseline passa; con `RC3_MIN` 1350 l'errore contiene "RC3_MIN 1350 > 1300"; con `RC5_TRIM` 900 contiene "RC5_TRIM 900 < RC5_MIN 1100";
  - `esc_need`: senza registro `NoRecord`; con un registro (2, 1600, 1000, 2000) sui `bench_params` `UpToDate`; con un registro con `MOT_PWM_TYPE` 0, `Changed(["MOT_PWM_TYPE da 0 a 2"])`;
  - `spin_arm_pwm_of_the_baseline`: `MOT_SPIN_ARM` 0,1 dà 1100;
  - `esc_record_round_trips_in_json`.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: mappa del Quad X, tempi della prova motori e registro degli ESC`.

### Task 10: Verifica degli accelerometri dopo il riavvio

**File:**
- Modifica: `crates/gc-core/src/calc/accel_check.rs` (con i test)

**Interfacce:**
- Consuma: `calc::pose::{AccelPose, PoseMonitor}` (task 5), `checks::ParamLookup`, `params::meta::MetaDb`.
- Produce:
  - `pub struct AccelParams { pub offs: [f32; 3], pub scal: [f32; 3], pub caltemp: Option<f32> }` e `pub fn read_accel_params(p: &dyn ParamLookup, imu: usize) -> Option<AccelParams>` (IMU 0: `INS_ACCOFFS_*`, `INS_ACCSCAL_*`, `INS_ACC1_CALTEMP`; IMU 1: `INS_ACC2OFFS_*`, `INS_ACC2SCAL_*`, `INS_ACC2_CALTEMP`). Dà `None` se manca un offset o una scala. `caltemp` è `None` se manca il parametro: esiste solo con `HAL_INS_TEMPERATURE_CAL_ENABLE`;
  - `pub fn offsets_within_firmware(offs: [f32; 3]) -> bool`: ogni |offset| ≤ 9,80665 m/s² (1 g);
  - `pub fn scales_within_firmware(scal: [f32; 3]) -> bool`: fra 0,8 e 1,2;
  - `pub fn within_range(v: [f32; 3], range: (f64, f64)) -> bool`: l'intervallo dei metadati, ±3,5 m/s² per `INS_ACCOFFS_X`;
  - `pub enum CaltempRecord { Recorded(f32), NotRecorded, Unread }` con `from_param(Option<f32>)` e `sentence()`. Dice solo se la scheda ha registrato una temperatura di calibrazione, mai se la calibrazione è buona. Le frasi sono «temperatura di calibrazione registrata: … °C», «temperatura di calibrazione non registrata (−300)» e «non letta»;
  - `pub fn partial_param_check(p: &dyn ParamLookup) -> PartialCheck` (`Unread { missing }`, `Findings(Vec<ParamFinding>)`, `NoFindingInReadParams`) con `PARTIAL_CHECK_LABEL`. È la parte di `accel_calibrated_ok_all` che si legge dai parametri: slot usati e inutilizzati, ID, offset, scale. Il valore migliore dice «nessun problema nei parametri letti. Solo la scheda dà il verdetto (PreArm)»;
  - `pub fn arming_accel_difference(a1_ms2: V3, a2_ms2: V3) -> f64`: la formula dell'armamento, con la differenza e la Z dimezzata. Con `pub fn within_arming_threshold(difference: f64, threshold: f64) -> bool` dà un confronto istantaneo; la scheda vuole 10 s di fila;
  - `pub struct VerifyTolerance { pub angle_deg: f64, pub norm_mg: f64 }` e `pub const VERIFY: VerifyTolerance` = 3°, 30 mG (decisione 14);
  - `pub fn verify_reading(pose: AccelPose, mean_mg: V3) -> Option<(f64, f64, bool)>`: angolo, scarto del modulo da 1000 mG (con segno) ed esito. Dà `None` per una media nulla o non finita;
  - `pub enum AccelPrearm { CalibrationNeeded, RequiresReboot, Inconsistent }` con `ALL`, `firmware_text()` (`const`), `from_statustext()` e `sentence()`. È l'unico elenco dei PreArm degli accelerometri: `ACCEL_TRIGGERS` di `calib_ui.rs` lo usa;
  - `pub struct PrearmHeard { pub text: AccelPrearm, pub board_ms: Option<u64> }` con `in_first_10_s()`, e `pub const CONSISTENCY_HOLD_MS: u64 = 10_000`: «Accels inconsistent» esce comunque nei primi 10 s dopo l'avvio;
  - `pub const COMPUTED_SOURCE`, l'etichetta dei calcoli di G-Controller.

- [ ] **Passo 1:** test che devono fallire:
  - `baseline_is_never_calibrated`: sulla baseline gli offset sono dentro tutti i limiti, ma la temperatura è `CaltempRecord::NotRecorded` e il controllo parziale trova gli offset nulli delle due IMU;
  - `caltemp_and_partial_check_can_disagree`: con la temperatura registrata e gli offset nulli, e con −300 e offset validi, i due dati si contraddicono e nessuno dei due è il verdetto;
  - `firmware_limits`: offset (9,9; 0; 0) fuori; scale (0,79; 1; 1) fuori; (1,2; 1; 0,8) dentro;
  - `meta_range_of_the_offsets`: `MetaDb::embedded()` dà per `INS_ACCOFFS_X` l'intervallo (−3,5; 3,5), e `within_range([3.6, 0., 0.], (-3.5, 3.5)) == false`;
  - `arming_formula`:
    - a1 = (0; 0; −9,80665), a2 = (0,3; 0,4; −8,80665): 0,7071 ± 1e-4, sotto `ARMING_ACCTHRESH` 0,75;
    - con a2.x = 0,5: 0,8124 ± 1e-4, sopra;
  - `verify_reading`: muso su (1000, 0, 20) dà angolo 1,146° ± 0,01 e ok; (1000, 0, 60) dà 3,43° e non ok; (1040, 0, 0) dà scarto 40 mG e non ok.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: verifica degli accelerometri dopo il riavvio`.

### Task 11: Protocollo di accelerometri, livello e giroscopi nel worker

**File:**
- Crea: `crates/gc-core/src/calib/accel.rs`
- Modifica: `crates/gc-core/src/calib/mod.rs`, `crates/gc-core/src/link.rs`
- Crea: `crates/gc-core/tests/common/board.rs`; modifica `tests/common/mod.rs` (`pub mod board;`)
- Test: `crates/gc-core/tests/calib_accel.rs` e test interni a `calib/accel.rs`

**Interfacce:**
- Consuma: `start_gate`, `action_gate`, `command_long`, `CalState`, `Flow` (task 1), `AccelPose`, `PoseMonitor`, `PoseVerdict`, `ImuSample`, `PROCEDURE`, `parse_trim_ok` (task 5).
- Produce:
  - `pub enum AccelRequest { Start, Confirm(AccelPose), SetAutoConfirm(bool), SetLevelChecked(bool), StartLevel, StartGyro, Clear }` e `CalRequest::Accel(AccelRequest)`; la richiesta deriva `Debug`, `Clone` e `PartialEq` come `CalRequest`.
  - `pub enum AccelPhase`:
    - `Idle`;
    - `Starting { since: Instant }`;
    - `WaitingFirstPose`;
    - `Pose { pose: AccelPose, echoed_at: Option<Instant>, sampling: bool }`;
    - `Level { since: Instant }` e `Gyro { since: Instant }`;
    - `Finished(AccelOutcome)`.
  - `pub enum AccelOutcome { Success, Failed, Refused(MavResult), NoAck, Interrupted(InterruptCause), Level { result: MavResult, trim_deg: Option<(f32, f32)> }, Gyro(MavResult) }`, con `pub enum InterruptCause { BoardRestart, Silence }` e il suo `fn text(self) -> &'static str` per l'utente.
  - `#[derive(Debug, Clone, Default)] pub struct AccelView { pub phase: AccelPhase, pub done: Vec<AccelPose>, pub reattached: bool, pub verdict: Option<PoseVerdict>, pub auto_confirm: bool, pub level_checked: bool, pub started_at: Option<SystemTime>, pub finished_at: Option<Instant>, pub imu_live: [bool; 2], pub restart_epoch: u32 }`, con `PartialEq`; `AccelPhase` ha `Idle` come default. `imu_live` dice per ciascuna IMU se è arrivato un campione negli ultimi 500 ms (senza, la posa non è pronta); `restart_epoch` è un segno di cambio a ogni riavvio riconosciuto, mai un numero da mostrare (la pagina ci azzera il suo `ThermalTrend`).
  - `pub struct AccelCal`, macchina pura, con:
    - `fn new() -> Self`, `fn view(&self) -> AccelView` e `fn busy(&self) -> Option<Flow>`;
    - `fn start(&mut self, target: (u8, u8), now: Instant) -> Result<MavMessage, CalError>`;
    - `fn start_level(&mut self, target, level_checked: bool, now) -> Result<MavMessage, CalError>`;
    - `fn start_gyro(&mut self, target, now) -> Result<MavMessage, CalError>`;
    - `fn confirm(&mut self, target, pose: AccelPose, ready: bool, now) -> Result<MavMessage, CalError>`;
    - `fn on_command_long(&mut self, c: &COMMAND_LONG_DATA, now)`, `fn on_ack(&mut self, a: &COMMAND_ACK_DATA, now)` e `fn on_text(&mut self, text: &str, now)`;
    - `fn on_board_restart(&mut self, now)` e `fn tick(&mut self, now, connected: bool)`;
    - `set_auto_confirm`, `set_level_checked`, `level_checked`, `clear`, `confirmed_means` e `attach_means` (le medie delle due IMU all'eco, da registrare subito dopo una conferma riuscita: senza, quella posa non conta per la separazione).
  - Le scelte della procedura `ACK_WAIT = 35 s`, `ECHO_LOST_AFTER = 1500 ms`, `SILENCE_LIMIT = 5 s`, `TRIM_AFTER_ACK = 2 s` e `NO_ACK_QUIET = 3 s`, ognuna con il fatto del firmware che la motiva nel suo doc; il fatto `LEVEL_AFTER_LEVEL = 5 s` (task 14b: era `LEVEL_AFTER_ACCEL`, contro il fatto 3 di `firmware-facts.md`). I testi del firmware stanno in `calib::firmware` (task 14b).
  - Nuove voci di `CalError`: `NotRunning`, `WrongPose { requested: Option<AccelPose>, got: AccelPose }`, `AlreadyConfirmed`, `PoseNotVerified`, `LevelNotChecked`, `TooSoon { wait_ms: u64 }`, `LateAckWindow { wait_ms: u64 }`, `WriteOpen`, `TrimPending { wait_ms: u64 }`; nuova voce di `WriteError`: `CalibrationRunning`; nuova voce di `WriteOutcome`: `CalibrationInterrupted`; `Readiness::writes_open`.
  - `CalState::accel: AccelView`; `CalState::busy()` dà la procedura degli accelerometri quando è attiva.
  - In `tests/common/board.rs`: `pub struct ScriptedBoard` e `pub fn scripted_gcs() -> (Gcs, ScriptedBoard)`, su `memory_pair` e `Gcs::start_with`. Ha:
    - `fn send(&self, m: MavMessage)`: sistema 1, componente 1, con la sua sequenza;
    - `fn set_armed(&self, on: bool)`: il suo thread manda un heartbeat ArduCopter ogni 500 ms;
    - `fn pause_heartbeat(&self, d: Duration)`;
    - `fn serve_params(&self, params: Vec<(String, f32)>)`: risponde a PARAM_REQUEST_LIST (si passa per esempio `bench_params()`);
    - `fn imu(&self, at_ms: u64, acc_mg: [i16; 3])`: RAW_IMU e SCALED_IMU2 con giroscopio nullo;
    - `fn expect(&self, timeout: Duration, pred: impl Fn(&MavMessage) -> bool) -> Option<MavMessage>` e `fn commands(&self, within: Duration, cmd: MavCmd) -> Vec<COMMAND_LONG_DATA>`.

**Regole da fissare** (spec, Accelerometri › Comandi):
- **Avvio:** `start` manda `MAV_CMD_PREFLIGHT_CALIBRATION` con param5 = 1 e gli altri parametri a 0, **una volta sola**. Si aspetta l'ACK fino a `ACK_WAIT` senza ripetere; senza ACK l'esito è `Finished(NoAck)`. ACCEPTED porta a `WaitingFirstPose`; un altro risultato a `Finished(Refused(r))`.
- **Richieste della scheda:** si leggono solo i COMMAND_LONG `MAV_CMD_ACCELCAL_VEHICLE_POS` del bersaglio.
  - param1 da 1 a 6 porta a `Pose`. Se la posa cambia, quella di prima va in `done`. Dentro una sessione una richiesta di una posa prima di quella in corso si ignora: il firmware non torna mai indietro.
  - In `Starting`, una richiesta della posa 1 vale come ACK perso (decisione 12).
  - In `Idle` o `Finished`, una richiesta riaggancia la sessione: `Pose` con `reattached = true`.
  - Con 16777215 o 16777216, solo dentro una sessione, la sessione finisce (`Success` o `Failed`; con `Success` anche l'ultima posa va in `done`); fuori sessione questi valori si ignorano.
- **Conferma:**
  - si può confermare solo in `Pose { pose, echoed_at: None }` con la stessa posa (altrimenti `WrongPose`, `AlreadyConfirmed` o `NotRunning`);
  - `ready` falso dà `PoseNotVerified`;
  - l'eco è un COMMAND_LONG `MAV_CMD_ACCELCAL_VEHICLE_POS` con param1 = posa, indirizzato al sistema e al componente della scheda (il bersaglio); mai la vecchia strada del COMMAND_ACK, che ArduPilot intercetta;
  - un ACK ACCEPTED dell'eco porta `sampling = true`; un ACK diverso rimette `echoed_at = None`;
  - la stessa posa richiesta di nuovo più di 1,5 s dopo l'eco rimette `echoed_at = None` e `sampling = false` (eco perso).
- **Livello:** `start_level` manda param5 = 2. È rifiutato senza `level_checked` (`LevelNotChecked`), per 5 s dalla fine di un altro livello e dal riavvio riconosciuto (`TooSoon`, `LEVEL_AFTER_LEVEL`: il firmware rifiuta con TEMPORARILY_REJECTED dopo un livello e dopo l'accensione, **non** dopo le sei pose; task 14b) e per `TRIM_AFTER_ACK` dalla riuscita delle sei pose (`TrimPending`: con `INS_TRIM_OPTION` = 1 la riuscita manda il suo «Trim OK», che il livello prenderebbe per suo). L'esito arriva con l'ACK; lo STATUSTEXT "Trim OK: …" visto durante `Level`, o entro `TRIM_AFTER_ACK` (2 s, scelta della procedura) da un ACK ACCEPTED, dà `trim_deg`. Il testo di un livello non cade sul livello dopo: `LEVEL_AFTER_LEVEL` è più lungo di `TRIM_AFTER_ACK`.
- **Livella:** la conferma vale per una sessione sola: ogni procedura nuova (avvio, ripresa, livello, giroscopi, `Clear`) comincia senza (task 14b).
- **Dopo `NoAck`:** un nuovo avvio (sei pose, livello o giroscopi) è rifiutato per `NO_ACK_QUIET` (3 s, scelta della procedura, `LateAckWindow`): gli ACK si riconoscono solo dal comando, e una risposta in ritardo a quello di prima passerebbe per quella del nuovo.
- **Giroscopi:** `start_gyro` manda param1 = 1 e aspetta l'ACK fino a `ACK_WAIT`.
- **Interruzioni:** con la scheda ripartita (`on_board_restart`, chiamato dal riconoscimento del riavvio del worker) o con `SILENCE_LIMIT` senza richieste a collegamento vivo in `WaitingFirstPose` o `Pose`, l'esito è `Finished(Interrupted(BoardRestart))` o `Finished(Interrupted(Silence))`; il riavvio scarta anche le pose fatte e le loro medie. Il tempo passato senza collegamento non conta. Il riavvio si riconosce anche dal tempo delle IMU tornato indietro di più di 500 ms.
- **Worker:**
  - `Start`, `StartLevel` e `StartGyro` passano da `start_gate` e da `busy()` (`Busy`). `Confirm` passa da `action_gate`: le eliche sono già state confermate all'avvio e la scheda è disarmata;
  - `PoseMonitor` riceve ogni RAW_IMU (IMU 0, `at_ms` = `time_usec`/1000) e ogni SCALED_IMU2 (IMU 1, `at_ms` = `time_boot_ms`), convertiti in mG e rad/s; si azzera quando cambia la posa richiesta;
  - `verdict` si calcola a ogni pubblicazione per la posa richiesta, con le medie delle pose confermate (registrate al momento dell'eco) e `level_checked`;
  - `verdict.ready` vale solo con un campione di tutte e due le IMU arrivato negli ultimi 500 ms (orologio del worker); il monitor si azzera anche al collegamento perso e al riavvio;
  - con `auto_confirm`, a ogni tick con `verdict.ready` si conferma come con il pulsante, con gli stessi controlli; un suo rifiuto si registra una volta per richiesta, e dopo un eco rifiutato dalla scheda si riprova solo dopo `ECHO_LOST_AFTER`;
  - un comando che non parte (`NotSent`) lascia la macchina com'era;
  - durante una procedura degli accelerometri, del livello o dei giroscopi le scritture dei parametri sono rifiutate (`WriteError::CalibrationRunning`); letture e scaricamenti restano permessi. Con una scrittura aperta l'avvio (sei pose, livello, giroscopi, e così il riavvio) è rifiutato da `start_gate` (`CalError::WriteOpen`, `Readiness::writes_open`); in una sessione nata lo stesso (ripresa da una richiesta della scheda) le scritture aperte si congelano come con il drone armato: nessun reinvio, 1 s per la rilettura, poi chiudono con `WriteOutcome::CalibrationInterrupted`;
  - `Clear` rimette `Idle` dopo una fine, ed è rifiutato (`Busy`) mentre una procedura è in corso; `Disconnect` e `Connect` rimettono tutto da capo; `Lost` non tocca la fase, ma azzera il silenzio contato (task 14b);
  - a ogni tick il passaggio Connected → Lost si decide prima delle attese degli accelerometri: `tick_accel` non vede mai un «collegato» vecchio (task 14b).
- **Esito:** riuscita e fallimento vengono dal `param1` 16777215 / 16777216 e dal risultato degli ACK, mai dai testi.

- [ ] **Passo 1:** test della macchina che devono fallire, in `calib/accel.rs`, con istanti espliciti:
  - `ack_wait_is_35_seconds_without_repeat`: `start`, poi `tick` a +34,9 s ancora `Starting`; a +35,1 s `Finished(NoAck)`. Nessun secondo messaggio: `tick` non restituisce comandi;
  - `first_request_counts_as_lost_ack`;
  - `success_outside_session_is_ignored`: in `Idle`, 16777215 lascia `Idle`;
  - `request_while_idle_reattaches`: param1 3 dà `Pose { RightDown }` e `reattached`;
  - `double_confirm_is_refused`: la seconda conferma della stessa posa dà `AlreadyConfirmed`;
  - `echo_cleared_when_request_repeats_after_1500_ms`;
  - `failed_echo_ack_allows_retry`;
  - `level_waits_5_s_after_a_level_and_after_a_restart` e `after_the_six_poses_the_level_waits_only_for_their_trim_text` (task 14b; sostituiscono `level_refused_within_five_seconds`, che legava i 5 s alla fine delle sei pose);
  - `trim_ok_text_is_captured`: in `Level`, "Trim OK: roll=0.52 pitch=-1.03", poi ACK ACCEPTED, dà `Level { result: ACCEPTED, trim_deg: Some((0.52, -1.03)) }`;
  - `board_restart_interrupts_the_session` (punto di attenzione 2): in `Pose`, `on_board_restart` dà `Finished(Interrupted(BoardRestart))`; in `Pose` senza richieste per 5,1 s con `connected` vero, `Finished(Interrupted(Silence))`; con `connected` falso per 10 s, resta `Pose`.
- [ ] **Passo 2:** test del worker che devono fallire, in `tests/calib_accel.rs` (`scripted_gcs`):
  - `start_needs_props_and_disarm`: senza `PropsRemoved(true)` l'avvio dà il rifiuto `PropsNotConfirmed`; armato dà `Armed`; in tutti e due i casi nessun COMMAND_LONG 241;
  - `start_sends_preflight_calibration_once`: arriva un solo 241 con `param5 == 1.0` e `param1 == 0.0`, e nessun altro in 3 s;
  - `session_follows_requests_and_echoes`:
    - ACK ACCEPTED, poi una richiesta della posa 1: `Pose { Level }`;
    - `imu` da 0 a 1400 ms ogni 40 ms a (0, 0, −1000), poi `SetLevelChecked(true)`: `verdict.ready`;
    - `Confirm(Level)`: la scheda riceve un 42429 con `param1 == 1.0` e target (1, 1);
    - un secondo `Confirm(Level)`: rifiuto `AlreadyConfirmed`, e nessun 42429 in 300 ms;
  - `confirm_refused_until_pose_verified`: richiesta la posa 1, IMU a (0, 1000, 0): rifiuto `PoseNotVerified`, nessun eco;
  - `auto_confirm_echoes_when_ready`;
  - `lost_link_keeps_the_requested_pose` (punto di attenzione 1): in `Pose { Level }`, `pause_heartbeat(3,5 s)`: `Lost` con la posa ancora richiesta. Al ritorno la scheda ripete la posa 1: `Pose { Level }` non riagganciata, e la conferma passa;
  - `armed_mid_session_refuses_confirm` (punto di attenzione 4): `set_armed(true)` in `Pose`: `Confirm` dà `Armed` e nessun eco.
- [ ] **Passo 3:** FAIL.
- [ ] **Passo 4:** implementa `calib/accel.rs`, poi i collegamenti nel worker: richieste, COMMAND_LONG, COMMAND_ACK, STATUSTEXT, IMU, tick, riavvio e reset. Pubblica `CalState` quando cambia.
- [ ] **Passo 5:** controllo completo: PASS.
- [ ] **Passo 6:** commit `G-Controller: protocollo di accelerometri, livello e giroscopi`.

### Task 12: Sfera della bussola

**File:**
- Modifica: `crates/gc-app/src/sphere.rs` (con i test)

**Interfacce:**
- Consuma: `calc::geodesic::{section_center, covered, SECTIONS}` (task 6; `section_center` dà `Option<V3>`, sempre `Some` per i in 0..`SECTIONS`), `Tokens`. Non consuma `Hint::drone_axis`: la freccia mostra quello che si muove sullo schermo mentre il drone gira come chiede `hint` (vedi sotto).
- Produce:
  - `pub struct SphereScene { pub mask: Option<[u8; 10]>, pub attitude: Option<(f32, f32, f32)>, pub field_body: Option<[f64; 3]>, pub next: Option<usize> }`;
  - `pub fn draw_sphere(painter: &Painter, rect: Rect, scene: &SphereScene, t: &Tokens)`;
  - `pub fn project_body(v: [f64; 3], attitude: (f32, f32, f32), center: Pos2, radius: f32) -> (Pos2, f32)`: posizione e profondità, positiva davanti.

**Come appare** (DESIGN.md, Sfera della bussola; decisione 17):
- proiezione ortografica: corpo → mondo con rollio, beccheggio e imbardata veri, poi la camera della bozza (225° di azimut, 24° di elevazione); senza assetto il corpo coincide con il mondo;
- fil di ferro: meridiani e paralleli, faccia anteriore `line2`, posteriore `line` al 60 %;
- 80 punti: coperti pieni `acc` (5 px davanti, 3,5 dietro), mancanti contornati `tx3`, il prossimo consigliato pieno `tgt` con anello; quelli dietro al 35 %;
- il cursore "sei qui" è un raggio `tx` con un punto da 6,5 px nella direzione di `field_body`;
- la freccia magenta da 2 px sta lungo l'arco di cerchio massimo fra il cursore e il settore `next`, con la punta, e mostra sempre quello che si muove sullo schermo quando il drone gira come chiede `hint`: con l'assetto la vista è ferma nel mondo, il cursore sta fermo e si muove il settore, quindi la freccia va dal settore al cursore; senza assetto la vista è nel corpo, si muove il cursore e la freccia va dal cursore al settore. La legenda lo dice a parole. Quando cursore e centro di `next` coincidono o sono opposti (angolo sotto 1° o sopra 179°) il cerchio massimo non è unico e la freccia non si disegna: coincidenti vuol dire che il settore sta per coprirsi, opposti che va bene qualsiasi verso, e lo dice il testo di `hint`;
- etichette alle punte degli assi del corpo, per ogni asse il semiasse rivolto all'osservatore (profondità ≥ 0): Muso (+X) o Coda (−X), Destra (+Y) o Sinistra (−Y), Pancia (+Z) o Dorso (−Z); ci sono sempre tre etichette, una per asse, anche senza assetto, e la loro misura si prende sui sei nomi;
- senza maschera il fil di ferro, i punti contornati, le etichette degli assi, la legenda e la scritta "In attesa di MAG_CAL_PROGRESS"; senza assetto una riga a sé lo dice, insieme alle altre.

- [ ] **Passo 1:** test che devono fallire:
  - `front_points_have_positive_depth`: con assetto nullo il punto verso la camera ha profondità > 0 e quello opposto < 0;
  - `attitude_rotates_the_sphere`: con imbardata 90° il punto +X del corpo (muso) cade dove, con assetto nullo, cade il punto +Y;
  - `arc_points_lie_on_the_great_circle`: i punti dell'arco fra due versori hanno norma 1 ± 1e-6 e stanno nel piano dei due; con due versori coincidenti o opposti (0,5° e 179,5° di distanza, e uguali o esattamente opposti) l'arco è vuoto e la freccia non si disegna;
  - `labels_stay_inside`: a 300×300 e a 520×520 le tre etichette degli assi stanno nel rettangolo e non si sovrappongono;
  - `one_label_per_axis_always_in_front`: a ogni assetto della spazzata e senza assetto ci sono tre etichette, una per asse, del semiasse con profondità ≥ 0 (ad assetto nullo e senza assetto: Coda, Sinistra, Dorso);
  - `arrow_shows_what_moves`: con l'assetto la punta della freccia sta dalla parte del cursore, senza assetto dalla parte del settore.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: sfera degli 80 settori della bussola`.

### Task 13: Quad X dei motori

**File:**
- Modifica: `crates/gc-app/src/quad.rs` (con i test)

**Interfacce:**
- Consuma: `calc::motors::{QuadMap, MapError, MotorSlot, Letter, Spin}` (task 9), `Tokens`, `drone::{fill_polygon, loop_line}`.
- Produce (interfaccia dopo la revisione del task 13):
  - `pub const RAW_OUTPUTS: usize = 8`, `pub const OUTPUTS_MAX_AGE: Duration` (1 s, scelta della procedura), `pub const MIN_SIZE: Vec2` (260×250), `pub const SENTENCE_MIN_SIZE: Vec2` (160×48: sotto, niente), `pub const INSUFFICIENT: &str`;
  - `pub enum ThresholdError { Unread(&'static str), Invalid { min: f32, max: f32 } }`;
  - `pub fn reserved_height(painter: &Painter, width: f32, map: &Result<QuadMap, MapError>, mode: OutputMode, t: &Tokens) -> f32`: l'altezza del caso peggiore del modo, da riservare prima che una prova possa partire. Ogni etichetta prende la sua misura più grande fra tutte quelle che può avere: chiesta o no; uscita ferma, non nota o comandata in ogni parola del modo, con i µs di 1-5 cifre. L'avviso prende la misura più alta. Le impaginazioni sono monotone nelle misure, quindi ogni stato ci sta (test a ogni larghezza da 260 a 720 px);
  - `pub enum QuadOutcome { Drawn, Insufficient, TooSmall }`, il risultato di `draw_quad`;
  - `pub enum LiveOutputs { Missing, Received { values: [u16; 8], age: Duration } }` e `pub enum OutputMode { MotorTest, EscCalibration }`;
  - `pub struct QuadScene<'a> { pub map: &'a Result<QuadMap, MapError>, pub outputs: LiveOutputs, pub pwm_min: Option<f32>, pub pwm_max: Option<f32>, pub mode: OutputMode, pub asked: Option<Letter> }`;
  - `pub fn pwm_threshold(min: Option<f32>, max: Option<f32>) -> Result<u16, ThresholdError>`: la soglia è `MOT_PWM_MIN` solo se il firmware lo accetta (`check_mot_pwm_params`: 1 ≤ MIN < MAX, interi);
  - `pub enum LetterOutput { Commanded(u16), Idle, NotVisible }` e `pub fn active_letters(map: &QuadMap, values: [u16; 8], threshold: u16) -> Vec<(Letter, LetterOutput)>`, per ogni lettera nell'ordine della mappa. Le regole:
    - un'uscita sopra la soglia dà `Commanded`, con la più alta;
    - un motore senza uscita è `Idle`;
    - un motore con le sole uscite oltre l'ottava è `NotVisible`, mai `Idle`;
  - `pub fn needed_height(painter: &Painter, width: f32, scene: &QuadScene, t: &Tokens) -> f32`: l'altezza che il disegno chiede in quella larghezza;
  - `pub fn draw_quad(painter: &Painter, rect: Rect, scene: &QuadScene, t: &Tokens) -> QuadOutcome`: sotto `MIN_SIZE` o sotto `needed_height`, solo `INSUFFICIENT`; sotto `SENTENCE_MIN_SIZE`, niente.
  - Uscite non note (mancanti, vecchie, soglia non valida): un avviso in ambra con il triangolo sopra la legenda, e "Uscita non nota" sotto l'etichetta della lettera chiesta; mai disegnate come «ferme».

**Come appare** (DESIGN.md, Quad X dei motori):
- vista dall'alto, muso in alto, bracci a ±45° e ±135° in linea `tx` da 1,6 px, eliche con la lettera e le frecce del verso (CCW o CW); sopra il drone la freccia con "AVANTI";
- etichetta "A · OUT1 · CCW" e "Motore 1", in Barlow Semi Condensed 600 da 11,5 px, sopra e sotto il drone o ai lati;
- uscita comandata in `acc`: "Uscita comandata: 1100 µs" (JetBrains Mono per i µs), o nella calibrazione degli ESC "Uscita al massimo: 2000 µs (calibrazione degli ESC)"; mai "In prova";
- legenda: verso atteso dal firmware e uscite comandate, non misure. Se SERVO_OUTPUT_RAW manca, se le uscite hanno più di 1 s o se la soglia non è valida, nessuna uscita comandata e la frase che lo dice;
- la lettera che si sta chiedendo (`asked`) ha l'anello magenta e "Motore N · Richiesto";
- "Su più uscite", "OUTn non visibile dal vivo", mappa rifiutata in parole con il motivo intero di `MapError`.

- [ ] **Passo 1:** test che devono fallire (dopo la revisione):
  - `active_is_above_pwm_min`: uscite [1100, 1000, 1000, 1000, 0, 0, 0, 0] con soglia 1000 danno A `Commanded(1100)` e le altre `Idle`; uscita 4 a 1100 dà B;
  - `a_letter_is_commanded_idle_or_not_visible` e `the_threshold_is_mot_pwm_min_only_when_the_firmware_accepts_it`;
  - `labels_do_not_overlap`: a 260 px di larghezza, all'altezza che `needed_height` chiede, e a 600×520 le quattro etichette con i µs stanno nel rettangolo e non si sovrappongono;
  - `the_screen_positions_are_the_ones_the_pilot_sees` (posizioni, etichette accanto al loro braccio e versi scritti a mano, nelle due impaginazioni), `arrows_follow_the_map`, `below_the_minimum_size_only_the_sentence`, `the_longest_refusal_is_whole_at_the_height_it_asks`, `every_state_fits_the_reserved_height_of_its_mode`, `the_age_is_rounded_up_to_the_tenth`, `the_numbers_of_the_warning_are_found`, `the_words_of_a_commanded_output`;
  - la riserva: `the_reserve_covers_every_state_at_every_width` (gli stati dei test), `the_reserve_covers_the_real_scenes` (scene vere: µs di 1-5 cifre, le tre parole degli ESC, le età più larghe, i motivi della soglia; la spazzata `#[ignore]` prova ogni età e ogni larghezza), `the_reserve_fits_the_page_areas` (nei due modi la riserva sta nelle aree stimate 692×250 a 1000×640 e 604×360 a 1360×860, nei due temi, al 100 % e al 200 %; le aree vere le misura il task 24);
  - `every_state_is_drawn_clean_and_in_words` e `the_painted_mesh_stays_in_the_rect` (vertici entro un pixel fisico dell'area, nessuna forma tagliata), con le spazzate `#[ignore]`.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: disegno del Quad X con le uscite dal vivo`.

### Task 14: Veicolo finto: accelerometri, livello, giroscopi e riavvio

**File:**
- Crea: `crates/gc-core/src/sim/accel.rs`
- Modifica: `crates/gc-core/src/sim/mod.rs`, `crates/gc-core/src/sim/motion.rs`, `crates/gc-core/src/sim/telemetry.rs`
- Test: `crates/gc-core/tests/sim_accel.rs` (con `common::bare::Bare`), `crates/gc-core/tests/e2e_accel.rs` (`Gcs` con il finto)

**Interfacce:**
- Consuma: `SimMotion`, `pose_at` (task 2), `AccelPose`, `trim_preview_deg` (task 5), `Command::Calib`, `AccelRequest`, `AccelView` (task 11).
- Produce:
  - in `sim/mod.rs`: `pub(crate) trait Responder: Send` con:
    - `fn handle(&mut self, m: &MavMessage, s: &mut SimState, now: Instant) -> Option<Vec<MavMessage>>`: `Some` se il messaggio è suo, e allora niente ACK generico;
    - `fn due(&mut self, s: &mut SimState, now: Instant) -> Vec<MavMessage>`;
    - `fn next_due(&self) -> Option<Instant>`;
    - `fn reboot(&mut self)`.
  - `pub(crate) struct SimState { pub params: Vec<(String, f32)>, pub prearm: Vec<&'static str>, pub motion: SimMotion, pub t: f64, pub servo: [u16; 8], pub armed: bool, pub reboot: Option<Duration> }`, condiviso fra ciclo, telemetria e risponditori. I testi di rifiuto all'armo e le uscite vengono da qui. `armed` è lo stato dato con `set_armed` (deciso al task 14: il nome `test_armed` della prima stesura è del task 20, vedi lì).
  - `SimMotion::pose(p: AccelPose) -> SimMotion`: `Still` nell'assetto della posa.
  - `FakeVehicle::set_cal_timing(&self, gyro: Duration, sample: Duration)`: di default 2 s e 0,5 s.
  - `FakeVehicle::fail_next_accel_cal(&self)`, `lose_next_cal_ack(&self)`, `set_trim_text_delay(&self, Option<Duration>)`.
  - Le pause del finto: `pause_heartbeat(d)` è un riavvio lungo `d` (alla ripresa flussi dimenticati, `time_boot_ms` da 0, sessione e testi "requires reboot" persi); `reboot_board()` è il riavvio comandato, cioè `pause_heartbeat(REBOOT_PAUSE)`; le due cancellano con la stessa funzione (`wipe_for_reboot`). `drop_link(d)` è l'unico silenzio puro: orologio, flussi e sessione restano e alla ripresa la scheda ripete la posa in corso, per il riaggancio. Una scheda con l'orologio ripartito e la sessione viva non esiste: il finto non la mostra mai. Ognuna sostituisce la pausa in corso.

**Comportamento da emulare** (spec, Accelerometri; AP_AccelCal). Il task 14b l'ha riallineato ai fatti letti su `master` (4.8.0-dev): l'elenco completo, con le semplificazioni e il loro lato, è nella doc di `sim/accel.rs`. Le richieste si ripetono quando ne è passato più di 1 s, a passi di 10 Hz: ogni 1,1 s.
- **Armata:** ogni comando di calibrazione ha l'ACK FAILED e lo STATUSTEXT "Disarm to allow calibration" (task 14b; prima era TEMPORARILY_REJECTED).
- **Avvio, PREFLIGHT_CALIBRATION param5 = 1:** dopo `gyro`, ACK ACCEPTED (FAILED se il movimento è `Tumble`). Poi lo STATUSTEXT "Place vehicle level and press any key.", **solo al primo passo** (la scheda lo manda a ogni posa solo finché non ha ricevuto un eco), e la richiesta della posa 1 ogni 1,1 s.
- **Eco con il param1 del passo in corso:** ACK ACCEPTED e registrazione della gravità simulata in quel momento.
  - Se dista meno di 45° da una posa già registrata: 16777216 e "Calibration FAILED" alla fine del campionamento, come `AccelCalibrator::accept_sample` (deciso alla revisione del task 14; la prima stesura diceva "subito").
  - Il firmware non controlla mai la posa: una posa storta lontana almeno 45° dalle altre finisce nei numeri e la calibrazione riesce. Il solo controllo della posa è quello del worker.
  - Altrimenti, dopo `sample`, la richiesta del passo successivo, al passo di un secondo dalla richiesta precedente.
  - Dopo la posa 6: 16777215 e "Calibration successful" (oppure 16777216 e "Calibration FAILED" con `fail_next_accel_cal`).
  - Il valore finale si ripete ogni 1,1 s fino a un avvio nuovo o al riavvio, come la scheda vera; esce non prima di due passi da 100 ms dopo il campione (riuscita) o di uno (fallita).
  - Con la fine fallita: offset a 0 e scale a 1 in RAM, annunciati con PARAM_VALUE (sul filo prima del testo "Calibration FAILED", che passa dalla coda), e "PreArm: 3D Accel calibration needed"; al riavvio tornano i valori salvati (`_acal_event_failure`, task 14b).
  - Con la riuscita il finto imposta:
    - `INS_ACCOFFS_X/Y/Z` = −0,118, 0,078, −0,029 (gli scarti dell'IMU 1 in m/s²);
    - `INS_ACC2OFFS_X/Y/Z` = 0,059, −0,088, 0,049;
    - scale 1,002;
    - `INS_ACC1_CALTEMP` 38,62 e `INS_ACC2_CALTEMP` 37,10;
    - con `INS_TRIM_OPTION` = 1 (default) `AHRS_TRIM_X/Y` dalla posa in piano con "Trim OK: …" prima di "Calibration successful"; oltre 10° il trim va a zero con "trim over maximum of 10 degrees" (task 14b);
    - il testo "PreArm: 3D Accel calibration needed" diventa "PreArm: Accels calibrated requires reboot".
- **Scheda ferma nei giroscopi:** mentre un comando calibra i giroscopi non partono richieste né telemetria (partono heartbeat, parametri, ACK e la coda degli STATUSTEXT, fra cui "Initialising ArduPilot" subito e poi ogni 5 s), e gli altri comandi hanno la risposta subito: un livello TEMPORARILY_REJECTED, giroscopi o avvio l'esito dei giroscopi di prima senza ricalibrare. Con la sessione aperta un secondo avvio o i giroscopi hanno ACCEPTED subito e la sessione resta dov'è (task 14b; prima il finto metteva i comandi in coda e un secondo avvio rifaceva i giroscopi, contro il firmware). I giroscopi che non convergono (`Tumble`) danno FAILED dopo 30,275 s come la scheda, anche nel livello (FAILED subito dopo i giroscopi, senza i 500 ms); `set_gyro_fail_time` li accorcia per i test con l'orologio vero.
- **Destinatario:** un COMMAND_LONG con un sistema di destinazione diverso da 0 e da quello del finto si ignora.
- **Eco con un param1 diverso:** ACK FAILED.
- **Livello, param5 = 2:** rifiutato subito con TEMPORARILY_REJECTED durante le sei pose, entro 5 s da un altro livello e nei primi 5 s dopo l'accensione (orologio della scheda), giudicato all'arrivo del comando e di nuovo al suo turno; mai per la fine delle sei pose (task 14b). Altrimenti dopo `gyro` + 100 ms + 400 ms, con il trim calcolato dalla gravità simulata entro 10°: `AHRS_TRIM_X/Y` (in radianti), ACK ACCEPTED e poi "Trim OK: roll=%.2f pitch=%.2f yaw=0.00" (l'ordine sul filo è da confermare al banco; `set_trim_text_delay(None)` dà l'altro); altrimenti ACK FAILED e "trim over maximum of 10 degrees". Il formato del testo è quello di `_calculate_trim` su `master`: `parse_trim_ok` non accetta più le virgole.
- **Giroscopi, param1 = 1:** dopo `gyro`, ACK ACCEPTED (FAILED con `Tumble`).
- **Riavvio, PREFLIGHT_REBOOT_SHUTDOWN:** come `handle_preflight_reboot` di `master`: un altro componente → DENIED; armata senza param6 = 20190226 → FAILED; param1 1 o 3 → ACK ACCEPTED e poi il riavvio di `reboot_board` (4 s, `REBOOT_PAUSE`), con `reboot()` su ogni risponditore e i testi "requires reboot" che spariscono; ogni altro param1 → UNSUPPORTED (task 14b; prima l'ACK generico ACCEPTED).
- **Parametri (task 14b):** PARAM_SET con NaN o infinito → PARAM_ERROR VALUE_OUT_OF_RANGE e poi il PARAM_VALUE con il valore di adesso; PARAM_SET o PARAM_REQUEST_READ di un nome ignoto → PARAM_ERROR DOES_NOT_EXIST (prima: silenzio).

- [ ] **Passo 1:** test che devono fallire, in `tests/sim_accel.rs` (timing 200 ms e 100 ms):
  - `sim_accel_cal_runs_six_poses`: per ogni richiesta si porta il finto nella posa (`set_motion(SimMotion::pose(p))`) e si fa l'eco; alla fine arrivano 16777215 e "Calibration successful", e il valore si ripete dopo 1,1 s;
  - `sim_two_close_poses_fail`: eco della posa 1, poi della posa 2 senza muovere il finto: 16777216;
  - `sim_place_vehicle_text_only_first_step`;
  - `sim_level_reports_trim`: `Still { roll_deg: 1.0, pitch_deg: -2.0, .. }` dà "Trim OK: roll=1.00 pitch=-2.00 yaw=0.00" (dopo i 5 s dall'accensione, task 14b);
  - `sim_reboot_pauses_and_clears_requires_reboot`.
- [ ] **Passo 2:** test end-to-end che deve fallire, in `tests/e2e_accel.rs`, `gcs_runs_a_full_accel_calibration_on_the_fake`:
  - finto con i `bench_params`; `PropsRemoved(true)`, `SetAutoConfirm(true)`, `SetLevelChecked(true)`, `Start`;
  - a ogni `Pose { pose }` il test porta il finto nella posa;
  - l'esito è `Finished(Success)` e `done` ha le sei pose; il test fallisce solo se niente va avanti per `LONG_WAIT`;
  - poi `Reboot`: `reboot.back` diventa vero entro `REBOOT_PAUSE + LONG_WAIT` e, a parametri `Complete`, `INS_ACCOFFS_X` vale −0,118 ± 1e-3.
- [ ] **Passo 3:** FAIL. **Passo 4:** implementa. **Passo 5:** controllo completo: PASS.
- [ ] **Passo 6:** commit `G-Controller: il veicolo finto emula accelerometri, livello, giroscopi e riavvio`.

### Task 15: Protocollo della bussola nel worker

**File:**
- Crea: `crates/gc-core/src/calib/mag.rs`
- Modifica: `crates/gc-core/src/calib/mod.rs`, `crates/gc-core/src/transport.rs`, `crates/gc-core/src/link.rs`, `crates/gc-core/src/vehicle.rs`, e gli altri `impl Transport`, oggi (ramo `g-cal-t7`): `Broken` in `crates/gc-core/src/link/piloting.rs` (test interni), `Recording` in `crates/gc-core/tests/common/board.rs`, `Recording` in `crates/gc-core/tests/link_pilot.rs`, `Unwakeable` in `crates/gc-core/tests/link.rs`. Altri rami possono averne altri: chi esegue il task cerca ogni `impl Transport` nel workspace prima di cominciare
- Test: `crates/gc-core/tests/calib_mag.rs` e test interni a `calib/mag.rs`, `transport.rs` e `vehicle.rs`

**Interfacce:**
- Consuma: i controlli del task 1, `MagReport` (task 7), `interval_command`, `default_interval_command` (task 1), `ScriptedBoard` (task 11).
- **Lettura tollerante di MAG_CAL_REPORT** (192). Il crate `mavlink` 0.21 non conosce le rotazioni 41-43 di `rotations.h`, che il calibratore può proporre (`auto_rotation_index`), e un valore ignoto in un campo enum fa scartare l'intero messaggio (`ParserError::InvalidEnum`, generato da `mavlink-bindgen`). Oggi `Transport::recv` rende `(MavHeader, MavMessage)` già decodificato: in UDP `MavlinkReader::read_message::<MavMessage>`, in TCP `Connection::recv`, e `next_message` scarta gli errori di decodifica; `memory_pair` porta messaggi tipizzati, che non possono contenere la rotazione 42. Il task aggiunge una via grezza al trasporto, con le funzioni del crate `mavlink-core` 0.21 verificate nel codice:
  - `pub enum Frame { Message(MavHeader, MavMessage), MagCalReport(MavHeader, Vec<u8>) }`;
  - nel trait `Transport` il metodo nuovo `fn recv_frame(&self) -> io::Result<Frame>`, **obbligatorio**: è l'unico metodo di ricezione da implementare. `recv` diventa un metodo con corpo predefinito che chiama `recv_frame` e, per un `MagCalReport`, prova `MavMessage::parse` sul payload e scarta il frame se non riesce, come oggi: chi chiama `recv` (veicolo finto, test) non cambia. Chi implementa sì: ogni `impl Transport` implementa `recv_frame` e non ridefinisce `recv`; i contenitori (`Recording`, `Unwakeable`, `Broken`) delegano `recv_frame` al trasporto che avvolgono, altrimenti un frame grezzo passa da `MavMessage::parse`, dà `InvalidEnum` e sparisce. Il nome è uguale a `MavConnection::recv_frame` del crate, che dà un `MavFrame` ed è un altro tratto su un altro tipo: nessun conflitto, e il nome resta;
  - UDP: `reader.read_raw_message::<MavMessage>(MavlinkVersion::V2)`, che controlla il CRC senza decodificare i campi; con `message_id() == 192` dà `Frame::MagCalReport` col `payload()` copiato, altrimenti `<MavMessage as mavlink::Message>::parse(raw.version(), raw.message_id(), raw.payload())`, saltando gli errori come `next_message`. TCP: lo stesso con `MavConnection::recv_raw`, con il timeout di oggi. L'intestazione viene da `system_id()`, `component_id()` e `sequence()` del frame grezzo;
  - memoria: il canale porta `Frame` e `send` manda `Frame::Message`; `pub fn memory_pair_raw() -> (Arc<dyn Transport>, Arc<dyn Transport>, Sender<Frame>)` dà in più un mittente che consegna frame al primo capo, per i test;
  - `link.rs`: il thread di lettura usa `recv_frame`. Il rapporto arriva per due vie, e tutte e due vanno a `MagCal::on_report`: `Frame::MagCalReport` (UDP, TCP, test grezzo) passa da `decode_mag_cal_report`, e un payload non leggibile si scarta; `MavMessage::MAG_CAL_REPORT` tipizzato (veicolo finto, scheda scriptata in memoria) passa da `MagReport::from`;
  - `tests/common/board.rs`: `scripted_gcs` costruisce la coppia con `memory_pair_raw`, tiene il `Sender<Frame>` nella scheda e offre `pub fn send_raw_report(&self, payload: &[u8])` su `ScriptedBoard`, che consegna `Frame::MagCalReport` alla GCS con l'intestazione della scheda (sistema 1, componente 1, la sua sequenza).

  Il veicolo finto continua a mandare messaggi tipizzati, con rotazioni che il crate conosce.
- Produce:
  - `pub enum MagRequest { Start { mask: u8 }, Accept, Cancel, Clear }` e `CalRequest::Mag(MagRequest)`;
  - `pub enum MagPhase { Idle, Starting { since: Instant }, Running, Reported, Accepting { since: Instant }, Finished(MagOutcome) }`;
  - `pub enum MagOutcome { Accepted, AcceptFailed { maybe_saved: u8 }, AcceptUnknown { maybe_saved: u8 }, Cancelled { accept_sent: bool }, Refused(MavResult), NoAck, Interrupted { accept_sent: bool } }`, con `fn text(self) -> String` (l'esito per la pagina; `accept_sent`: un «Accetta» era partito senza risposta e la scheda può aver salvato; `AcceptFailed` solo con FAILED, il solo risultato del gestore che ferma tutto senza salvare tutto);
  - `pub enum AcceptState { InFlight, Accepted, Failed, NotExecuted(MavResult), Unknown }` e `pub struct AcceptRecord { pub state: AcceptState, pub maybe_saved: u8, pub sent_at: Instant, pub board: BoardIdentity, pub merged: bool }`, con `fn unresolved(&self) -> bool` (`InFlight` o `Unknown`) e `fn warning(&self) -> Option<String>`: l'ultimo «Accetta», con la scheda a cui è partito, che resta oltre «Annulla», «Pulisci» e un nuovo avvio (un ACK in ritardo lo aggiorna), senza risposta conclusiva anche oltre «Collega», «Scollega» e il collegamento UDP caduto (`MagView::earlier_accept`), e si toglie con un'altra scheda; `pub const EARLIER_ACCEPT_WARNING: &str`;
  - `pub const SAVED_PARAMS: [&str; 36]`: per ciascuna delle tre istanze `COMPASS_OFS*_X/Y/Z`, `COMPASS_DIA*_X/Y/Z`, `COMPASS_ODI*_X/Y/Z`, `COMPASS_SCALE*`, `COMPASS_ORIENT*` e `COMPASS_DEV_ID*` (`save_offsets` salva anche l'ID rilevato), quelli che `_accept_calibration` può scrivere (master); `COMPASS_PRIOn_ID` l'«Accetta» non li scrive. `pub const LEARN_PARAM: &str = "COMPASS_LEARN"`: `_start_calibration` lo scrive a 0, e si rilegge alla fine di ogni sessione che ha mandato START;
  - `pub fn save_check(report: &MagReport, listed: &dyn ParamLookup, reread: &BTreeMap<String, f32>) -> SaveCheck` con `pub struct SaveCheck { pub instance: Option<u8>, pub verdict: SaveVerdict, pub skipped: Vec<&'static str> }` e `pub enum SaveVerdict { Saved, Differs(Vec<&'static str>), NotReread(Vec<&'static str>), NoInstance }`: il verdetto «salvati» per la pagina (task 21), regole nel commento della funzione;
  - `#[derive(Debug, Clone, PartialEq)] pub struct MagProgress { pub status: MagCalStatus, pub attempt: u8, pub completion_pct: u8, pub completion_mask: [u8; 10], pub at: Instant }`;
  - `#[derive(Debug, Clone, Default, PartialEq)] pub struct MagView { pub phase: MagPhase, pub mask: u8, pub progress: BTreeMap<u8, MagProgress>, pub reports: BTreeMap<u8, MagReport>, pub reattached: bool, pub stale: bool, pub started_at: Option<SystemTime>, pub accept: Option<AcceptRecord>, pub earlier_accept: Option<AcceptRecord>, pub params_after: BTreeMap<String, f32> }` (`params_after`: i valori di `SAVED_PARAMS` arrivati dopo l'ultima richiesta di rilettura; `earlier_accept`: il segno di un collegamento di prima, che non riguarda la scheda di adesso finché la sua identità non è confermata); `MagPhase` ha `Idle` come default, e `MagRequest` deriva `Debug`, `Clone` e `PartialEq` come `CalRequest`;
  - `pub struct MagCal`, macchina pura, con:
    - `fn start(&mut self, target, mask: u8, now, wall: SystemTime) -> Result<Vec<MavMessage>, CalError>` e `fn accept(&mut self, target, board: BoardIdentity, now) -> Result<MavMessage, CalError>`;
    - `fn cancel(&mut self, target) -> Vec<MavMessage>`;
    - `fn on_progress(&mut self, p: &MAG_CAL_PROGRESS_DATA, now, wall: SystemTime)`, `fn on_report(&mut self, r: MagReport)` e `fn on_param_value(&mut self, name: &str, value: f32)`;
    - `fn on_ack(&mut self, a: &COMMAND_ACK_DATA, target, now) -> Vec<MavMessage>`;
    - `fn on_board_restart(&mut self)`, `fn on_board_changed(&mut self)`, `fn on_link_reset(&mut self)`, `fn on_board_confirmed(&mut self, board: BoardIdentity)`, `fn tick(&mut self, now, connected: bool) -> Vec<MavMessage>` (il silenzio degli avanzamenti si conta solo a collegamento vivo, come `AccelCal::tick`), `fn clear(&mut self) -> Result<(), CalError>`, `fn view(&self) -> MagView` e `fn busy(&self) -> Option<Flow>`; per il worker `fn take_reread(&mut self) -> Vec<&'static str>` (crate): i parametri da rileggere;
  - `MagPhase::flow(&self) -> Option<Flow>` e `pub fn restore_rates(target) -> Vec<MavMessage>` (191 e 192 a intervallo 0);
  - `pub fn decode_mag_cal_report(payload: &[u8]) -> Option<MagReport>`: il payload grezzo di MAG_CAL_REPORT, completato con zeri fino a 54 byte (troncamento di MAVLink 2), con le rotazioni come `u8`; `None` per un `cal_status` che `MagCalStatus` non conosce;
  - il payload di MAG_CAL_REPORT letto da `decode_mag_cal_report`, completato con zeri fino a 54 byte (troncamento di MAVLink 2): 10 `f32` little-endian da 0 a 39 (fitness, ofs x/y/z, diag x/y/z, offdiag x/y/z), `compass_id` 40, `cal_mask` 41, `cal_status` 42, `autosaved` 43, poi le estensioni `orientation_confidence` (`f32`) 44, `old_orientation` 48, `new_orientation` 49, `scale_factor` (`f32`) 50 (i campi base sono ordinati per dimensione, come vuole MAVLink; le estensioni restano nell'ordine di `common.xml`). Un payload più lungo di 54 byte si legge dai primi 54 e il resto si ignora, come vuole MAVLink 2 per i campi che il lettore non conosce: una scheda di sviluppo con un'estensione nuova non deve far sparire il rapporto;
  - le costanti `START_DELAY_S = 4.0`, `PROGRESS_HZ = 5.0` (messaggio 191), `REPORT_HZ = 1.0` (192), `ACK_WAIT = 5 s`, `STALE_AFTER = 3 s`;
  - nuove voci di `CalError`: `NoCompass`, `ReportNotGood` (il `Rejected(MavResult)` del brief non c'è: su master la risposta all'«Accetta» chiude la sessione, vedi le regole);
  - `CalState::mag: MagView`;
  - in `vehicle.rs`: `Vehicle::attitude_rates: Option<[f32; 3]>` (rad/s, da ATTITUDE) e `Vehicle::gps_position: Option<GpsPosition>` con `pub struct GpsPosition { pub lat_deg: f64, pub lon_deg: f64, pub alt_msl_m: f32 }`, solo con il fix 3D. Sono campi nuovi di `Vehicle`, così le strutture `Attitude` e `Gps` non cambiano.

**Regole da fissare** (spec, Bussola › Comandi):
- **Avvio:** `start` con maschera 0 dà `NoCompass`. Altrimenti, in quest'ordine:
  1. `interval_command(191, 5 Hz)`;
  2. `interval_command(192, 1 Hz)`;
  3. `MAV_CMD_DO_CANCEL_MAG_CAL` (param1 = maschera);
  4. `MAV_CMD_DO_START_MAG_CAL` con param1 = maschera, param2 = 0 (retry), param3 = 0 (autosave), param4 = 4 (ritardo), param5 = 0 (riavvio automatico).
- **ACK dello START:** ACCEPTED porta a `Running`; un altro risultato a `Finished(Refused(r))` con le frequenze rimesse, anche se un avanzamento ha già portato a `Running` (l'ACK dello START vale finché non è arrivato). Un MAG_CAL_PROGRESS durante `Starting` vale come ACK perso. Senza niente per `ACK_WAIT`: `Finished(NoAck)`, con CANCEL della maschera (la scheda può calibrare: il calibratore non ha timeout) e le frequenze rimesse.
- **Avanzamento e rapporti:** si tengono per `compass_id`, solo per le bussole della maschera; il rapporto ripetuto ogni secondo sostituisce il precedente, e un rapporto conta solo dopo un avanzamento della stessa bussola nella sessione (su master, fino al giro dopo del calibratore, può partire dopo l'ACK dello START il rapporto della sessione di prima). Quando tutte le bussole della maschera hanno un rapporto con uno stato finale, la fase è `Reported`. In `Idle` un avanzamento riaggancia la sessione: `Running` con la maschera di `cal_mask` e `reattached`.
- **Accetta** (master: `_accept_calibration_mask` ferma **tutti** i calibratori della maschera qualunque sia l'esito; `_accept_calibration` salva solo con SUCCESS e rende vero **senza salvare** per un calibratore fermo o già salvato: un secondo «Accetta» avrebbe ACCEPTED senza salvare niente):
  - passa da `action_gate` (punto di attenzione 4) e solo in `Reported` con tutti i rapporti SUCCESS (`ReportNotGood` altrimenti), una volta sola;
  - manda `MAV_CMD_DO_ACCEPT_MAG_CAL` con param1 = maschera, passa ad `Accepting` e segna `MagView::accept` (`InFlight`, `maybe_saved` = le bussole SUCCESS);
  - un ACK ACCEPTED dà `Finished(Accepted)` («la scheda ha risposto ACCEPTED»: che cosa ha salvato lo dicono i parametri riletti) e rimette le frequenze di 191 e 192 (`default_interval_command`);
  - un ACK FAILED dà `Finished(AcceptFailed { maybe_saved })`, una fine: il testo dice che la scheda ha fermato tutte le bussole, quali possono essere già salvate, di rileggere i parametri prima di volare e di avviare di nuovo per rifare;
  - un altro risultato (DENIED, TEMPORARILY_REJECTED, UNSUPPORTED, COMMAND_INT_ONLY…) vuol dire, su master, che il gestore non è stato raggiunto (`handle_mag_cal_command` dà solo ACCEPTED o FAILED): niente fermato né salvato, `AcceptState::NotExecuted(r)` e la sessione torna `Reported` (da `AcceptUnknown` con le frequenze della procedura chieste di nuovo; da `Cancelled { accept_sent: true }` resta annullata, senza il segno);
  - niente per 5 s dà `Finished(AcceptUnknown { maybe_saved })`: «non si sa se la scheda ha salvato», nessun «Accetta», niente «riprova»; un ACK in ritardo chiude con il suo esito;
  - dopo ACCEPTED, FAILED, e senza risposta, il worker rilegge i `SAVED_PARAMS` che la scheda ha nell'elenco (riletture per nome di `rereads`, subito con l'identità dimostrata, altrimenti alla conferma), e i valori arrivati dopo vanno in `params_after`; senza risposta in 5 s le frequenze tornano quelle della scheda;
  - un «Accetta» nuovo con il segno di uno di prima senza risposta conclusiva somma le bussole (`maybe_saved`, `merged`): un ACK in ritardo del vecchio non si distingue da quello del nuovo.
- **Fini con un «Accetta» in volo:** un ACK in ritardo dopo «Annulla» dà il suo esito alla sessione (`Accepted` o `AcceptFailed`); dopo «Pulisci» o un nuovo avvio aggiorna solo `MagView::accept`; un riavvio dà `Interrupted { accept_sent: true }`, `AcceptState::Unknown` e la rilettura (l'ACK dopo non vale); un'altra scheda dà `Interrupted { accept_sent: true }` senza niente della scheda di prima (rapporti, avanzamenti, `accept`, `params_after`). «Collega», «Scollega» e il collegamento UDP caduto: la sessione finisce (CANCEL se in corso) e il segno senza risposta conclusiva passa in `earlier_accept` come `Unknown`; alla prima identità dimostrata, la stessa scheda (sistema, componente e UID) lo riprende in `accept`, con `Interrupted { accept_sent: true }` se a riposo e la rilettura; un'altra scheda lo toglie.
- **Annulla:** non è mai bloccato. Manda CANCEL (param1 = maschera) e rimette le frequenze: una sessione in corso finisce `Cancelled { accept_sent }`; dopo una fine il comando parte e la fine resta. In `Idle` e dopo una risposta all'«Accetta» non fa niente. Su `master` CANCEL ferma soltanto (`_cancel_calibration`): non avvia e non salva niente. «Scollega» e «Collega» con la bussola in corso mandano CANCEL prima di lasciare la scheda.
- **Rapporti ignorati:** in `Idle`, dopo una fine e prima dell'avanzamento della loro bussola; in `Reported` un avanzamento di una bussola della maschera la rimette a `Running` e toglie il suo rapporto.
- **Interruzioni:** con la scheda ripartita, `Finished(Interrupted)`. `stale` è vero se in `Running` l'ultimo avanzamento ha più di 3 s col collegamento vivo; senza nessun avanzamento dopo l'ACK la scheda può non aver avviato la calibrazione (su master un secondo START non riparte).
- **Worker:** `Start` passa da `start_gate` e `busy()` (anche degli accelerometri; e gli avvii degli accelerometri da `busy()` della bussola). MAG_CAL_PROGRESS, MAG_CAL_REPORT e PARAM_VALUE del bersaglio vanno alla macchina; gli ACK dei comandi 42424, 42425 e 42426 anche. Le scritture dei parametri sono rifiutate (`WriteError::CalibrationRunning`) per tutta la sessione, come per gli accelerometri, e una scrittura aperta si congela.

- [ ] **Passo 1:** test che devono fallire:
  - in `vehicle.rs`: `attitude_carries_body_rates`: ATTITUDE con `rollspeed` 0,5 dà `attitude_rates == Some([0.5, 0.0, 0.0])`; `gps_position_only_with_3d_fix`: fix 2 dà `None`; fix 3 con lat 454384000 dà `lat_deg` 45,4384 ± 1e-7;
  - in `tests/calib_mag.rs` (`scripted_gcs`):
    - `start_sends_intervals_cancel_then_start`: nell'ordine 511 (191, 200000), 511 (192, 1000000), 42426 (param1 1) e 42424 con param1..5 = (1, 0, 0, 4, 0);
    - `empty_mask_is_refused` (punto di attenzione 5): `Start { mask: 0 }` dà il rifiuto `NoCompass` e nessun comando;
    - `start_refused_when_armed`;
    - `progress_and_reports_are_kept_per_compass`: due MAG_CAL_PROGRESS della bussola 0 lasciano una sola voce con l'ultimo `completion_pct`; un rapporto della bussola 2 fuori maschera si ignora;
    - `report_with_unknown_rotation_is_kept`: con `scripted_gcs` e `ScriptedBoard::send_raw_report`, un payload con `new_orientation` 42 arriva alla macchina con `new_orientation == 42`, e lo stesso payload troncato dagli zeri finali si legge uguale;
    - in `calib/mag.rs`, `longer_payload_is_read_by_its_prefix`: un payload di 60 byte dà lo stesso `MagReport` dei suoi primi 54;
    - `typed_report_reaches_the_machine`: un `MAG_CAL_REPORT` tipizzato della scheda scriptata arriva a `MagCal::on_report` come il grezzo;
    - in `transport.rs`, `udp_passes_mag_cal_report_raw`: un frame MAVLink 2 del messaggio 192 con rotazione 43, scritto a mano (intestazione 0xFD, CRC con `MavMessage::extra_crc(192)`) e mandato al socket, esce da `recv_frame` come `MagCalReport` col payload intatto, e un HEARTBEAT come `Message`;
    - `accept_only_after_all_success`: un rapporto `MAG_CAL_FAILED_RADIUS` fa rifiutare `Accept` con `ReportNotGood`;
    - `accept_sends_42425_and_restores_rates`: rapporto SUCCESS, poi `Accept`: arriva un 42425 con param1 1; all'ACK ACCEPTED, 511 (191, 0) e 511 (192, 0), ed esito `Accepted`;
    - `armed_refuses_accept` (punto di attenzione 4);
    - `cancel_is_never_gated`: da armato `Cancel` manda lo stesso 42426;
    - `board_restart_interrupts_mag_cal` (punto di attenzione 2);
    - `stale_progress_is_flagged`.
  - giro di correzioni 1 (revisione del firmware su master), in `tests/calib_mag.rs`: `report_before_its_progress_is_ignored`, `accept_rereads_the_compass_parameters`, `identity_gate_blocks_start_and_accept_not_cancel`, `accel_start_refused_while_mag_runs`, `mag_start_refused_while_accel_runs`, `writes_are_refused_during_mag_cal`, `late_accept_ack_after_reboot_is_not_an_outcome`, `board_change_interrupts_mag_cal`, `disconnect_cancels_a_running_session`, e `accept_only_after_all_success` con la maschera 0b11; in `calib/mag.rs`: `failed_accept_is_final_with_maybe_saved`, `silent_accept_is_unknown_until_a_late_ack`, `accept_in_flight_keeps_the_truth_through_every_ending`, `board_change_forgets_everything_of_the_old_board`, `report_counts_only_after_its_progress`, `start_ack_wait_is_five_seconds_then_cancel`, `start_failed_after_an_early_progress_still_counts`.
  - giro di correzioni 2: in `calib/mag.rs` `accept_not_executed_goes_back_to_reported`, `late_failed_after_unknown_is_accept_failed`, `cancel_in_accept_unknown_sends_and_keeps_the_ending`, `reboot_after_cancel_with_accept_in_flight_is_interrupted`, `in_progress_accept_ack_is_ignored`, `new_accept_keeps_the_compasses_of_an_unanswered_one`, `link_reset_keeps_an_unanswered_accept_for_its_board`, `learn_is_reread_after_a_session_that_sent_start`, `saved_only_when_reread_matches_report`, `diagonals_absent_from_the_firmware_are_skipped`; in `link.rs` `disconnect_keeps_the_accept_warning_for_the_same_board`, `reconnect_to_another_board_drops_the_accept_warning`, `connect_keeps_the_accept_warning_for_the_same_board`, `udp_failure_keeps_the_accept_warning_for_the_same_board`, `udp_failure_then_another_board_drops_the_accept_warning`.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa la macchina, i campi del veicolo e i collegamenti nel worker. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: protocollo della calibrazione della bussola`.

### Task 16: Pagina Accelerometri: le sei pose

**File:**
- Modifica: `crates/gc-app/src/pages/accelerometri.rs`
- Crea: `crates/gc-app/src/pages/accelerometri/conditions.rs`, `accelerometri/stage.rs`, `accelerometri/imu_panel.rs`

**Interfacce:**
- Consuma:
  - `calib_ui::*` (task 4) e `drone::{draw_pose_scene, draw_thumbnail, PoseScene, Support, SceneVector, HoldRing}` (task 3);
  - `AccelPose`, `PoseVerdict`, `ThermalTrend`, `attitude_from_gravity`, `PROCEDURE` (task 5);
  - `CalRequest::{Accel, PropsRemoved, Reboot}`, `AccelView`, `AccelPhase` (task 11);
  - `SimMotion` e `FakeVehicle::set_motion` (task 2, `--sim`).
- Produce:
  - `pub struct Accelerometri`, la `Page` con id `accel`;
  - `fn accel_conditions(s: &AccelSnapshot, recommended_orientation: Option<f32>, thermal: [Option<bool>; 2]) -> Vec<Condition>`;
  - `fn status_line(v: Option<&PoseVerdict>) -> String`;
  - `fn strip_fits(available: f32, widest_tile: f32) -> bool`;
  - `fn tile_state(pose: AccelPose, view: &AccelView) -> TileState`, con `enum TileState { Todo, Now, Done }`;
  - `struct AccelSnapshot`: le copie del frame di `Shared` che servono alla pagina.

**Come appare** (bozza, Accelerometri; spec, Accelerometri; DESIGN.md, Calibrazioni guidate):
- **Intestazione:** `need_chip` con `ACCEL_TRIGGERS` e lo stato del pezzo `accel`.
- **Condizioni** ("Prima di cominciare"), con "Avvia calibrazione accelerometri" spento e il motivo accanto finché una condizione non è vera:
  - collegamento con heartbeat ≤ 2 s;
  - disarmato (HEARTBEAT);
  - IMU 1 da RAW_IMU e IMU 2 da SCALED_IMU2 a ≥ 20 Hz, dalla frequenza misurata, con "tolleranza della procedura";
  - temperatura di ogni IMU "ferma: meno di 0,5 °C/min su 1 min", come consiglio che non blocca l'avvio, con la temperatura di inizio e di fine, il tempo e i campioni (`ThermalTrend`, alimentato in `poll`);
  - `AHRS_ORIENTATION` uguale al consigliato del profilo (4), con il valore letto;
  - eliche tolte (`props_switch`);
  - nessuna scrittura dei parametri aperta (`ParamStore::pending` in `Shared::params`; il worker rifiuta l'avvio con `WriteOpen`).
- **"Fermo"** (`Starting`): "Non muovere il drone: la scheda calibra i giroscopi", "Durante la calibrazione dei giroscopi la scheda non manda i dati delle IMU" (task 14b: la norma dei giroscopi dal vivo non si può mostrare) e il tempo trascorso, fino all'ACK. Durante l'avvio, il livello e i giroscopi le barre del pannello delle IMU dicono «—»: il campione di prima non è attuale anche prima che il veicolo lo faccia scadere (`imu_panel::shown_sample`, test `the_still_stage_says_the_imu_data_stops` e `an_expired_imu_sample_is_a_dash_not_the_last_value`).
- **Pose:** in alto la striscia delle sei tessere (miniatura, "k · etichetta", "Da fare", "Ora" o "Fatta"), o il testo "Posizione k di 6 · etichetta" se `strip_fits` è falso.
- **Zona di disegno:**
  - `draw_pose_scene` con l'obiettivo della posa richiesta e il drone dal vivo da `attitude_from_gravity` della media dell'IMU 1;
  - supporto `Box` per i fianchi, `Wall` per il muso, `Floor` per le altre;
  - frecce "gravità attesa" (`tgt`), "IMU 1" (piena) e "IMU 2" (tratteggiata);
  - anello da `verdict.hold`.
- **Sotto il disegno:** l'istruzione all'imperativo (`AccelPose::instruction`) e la riga di supporto (`status_line`):
  - "Ruota ancora di 34°";
  - "Tieni fermo · 0,6 s";
  - "Posizione giusta · scarto 2,1° · conferma per passare alla posizione successiva".

  Poi i pulsanti:
  - "Annulla (riavvia la FC)", che apre la finestra "Annulla vuol dire riavviare la FC: la calibrazione si interrompe e niente viene salvato" con "Riavvia la FC" e "Continua la calibrazione" (il riavvio vuole la conferma "eliche tolte" ancora attiva, che consuma, e nessuna scrittura dei parametri aperta (`WriteOpen`));
  - "Conferma posizione", principale, acceso solo con `verdict.ready` e mentre non c'è un eco in attesa;
  - la casella "Conferma da sola dopo la tenuta";
  - per la posa in piano, la casella "Ho controllato il piano con la livella" (osservazione dell'operatore).

  Dopo l'eco la zona di disegno dice "Fermo: la scheda sta campionando" finché arriva la richiesta successiva, che è la prova del campione preso.
- **Calibrazione semplice** (param5 = 4): non si offre, perché non stima le scale e un F450 si gira a mano.
- **Colonna di destra:**
  - "Le due IMU, dal vivo": per ogni IMU tre barre (−1,2…1,2 g, atteso in magenta, valore come punto) e le righe "angolo dalla posa", "immobile", "giroscopio", "separazione dalle pose confermate", ognuna con il limite e "tolleranza della procedura"; l'avviso ambra "Le due IMU non sono d'accordo: 11,2°" oltre 10°;
  - "Messaggi di ArduPilot" con i testi della sessione.
- **Esito:**
  - riuscita: "Calibrazione riuscita (dalla scheda)", con il pulsante principale "Riavvia la FC" (`Icon::Restart`) (il riavvio vuole la conferma "eliche tolte" ancora attiva, che consuma, e nessuna scrittura dei parametri aperta (`WriteOpen`));
  - fallimento: lo STATUSTEXT della scheda e "Riprova" (`Clear`);
  - interruzione: "Interrotta: la scheda si è riavviata o non chiede più la posa".
- **Rifiuti:** l'ultimo rifiuto del worker per questa pagina compare sotto i pulsanti, con il testo di `CalError`.
- **Uscita dalla pagina:** `PropsRemoved(false)` lo manda il guscio (`leave_page`).
- **Solo con `--sim`:** `sim_panel` con "Metti il veicolo finto nella posa richiesta" (`SimMotion::pose`), "Inclinalo di 20°" (la stessa posa con 20° in più di rollio) e "Riportalo al banco" (`SimMotion::default()`).

- [ ] **Passo 1:** test che devono fallire:
  - `conditions_on_the_december_board`: con IMU a 25 Hz, disarmato, `AHRS_ORIENTATION` 4 (consigliato 4), temperature stabili ed eliche confermate, tutte vere;
    - armato: "Disarmato" falsa;
    - RAW_IMU a 15 Hz: falsa con valore "15 Hz";
    - `AHRS_ORIENTATION` 0: falsa con valore "0 (consigliato 4)";
  - `status_line_words`:
    - `None` dà "—";
    - angolo 34° fuori tolleranza: "Ruota ancora di 34°";
    - dentro tolleranza e fermo da 700 ms: "Tieni fermo · 0,6 s";
    - `ready` con angolo 2,1°: comincia con "Posizione giusta · scarto 2,1°";
  - `strip_falls_back_to_text`: `strip_fits(1084.0, 170.0)` vero, `strip_fits(724.0, 170.0)` falso;
  - `tile_states`: con `done` = [Level, LeftDown] e la posa 3 richiesta, le tessere valgono Done, Done, Now, Todo, Todo, Todo.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** controllo completo: PASS. Poi `cargo run -p gc-app -- --sim`:
  - spunta le eliche, aspetta le temperature stabili (2 min) e avvia: compare "Fermo" per circa 2 s;
  - per ogni posa, "Metti il veicolo finto nella posa richiesta": l'anello si riempie in 1,3 s e "Conferma posizione" si accende;
  - con "Inclinalo di 20°" il pulsante resta spento e la riga dice di quanto ruotare;
  - un doppio clic su "Conferma posizione" non fa partire due echi (il secondo compare come rifiuto);
  - dopo la sesta posa: "Calibrazione riuscita", poi "Riavvia la FC".
- [ ] **Passo 5:** controllo visivo a 1360×860, 1000×860 e 1000×640, scuro e chiaro: niente testo sovrapposto o tagliato; a 1000 px la colonna destra va sotto; a 1000×640 la striscia è il testo "Posizione k di 6".
- [ ] **Passo 6:** commit `G-Controller: pagina degli accelerometri con le sei pose verificate`.

### Task 16b: pose in 3D con il fantasma dell'assetto

Richiesta del proprietario (03/12, sulla striscia delle sei pose): «anche qui figurini mi servono chiari magari lateralmente con rappresentazione 3d? e si fa vedere il ghost della posizione attuale?». Le miniature a fil di ferro non facevano distinguere «In piano» da «A pancia in su» né «Muso giù» da «Muso su»; mancava una vista che dicesse come girare il drone.

**File:**
- Crea: `crates/gc-core/src/calc/pose_guide.rs`, `crates/gc-app/src/drone/figure.rs`, `crates/gc-app/src/pages/accelerometri/guide.rs`
- Modifica: `calc/pose.rs` (`limit_deg`, una soglia per verdetto e guida), `drone.rs` (`draw_body_with`, `terms_of`, miniature con i segni), `pages/accelerometri.rs`, `accelerometri/stage.rs`, `accelerometri/verify.rs`, `app/frames.rs`

**Interfacce:**
- Produce:
  - `calc::pose::limit_deg(pose, tol) -> f64`: 5° in piano, 15° nelle altre; la usano `PoseMonitor::verdict` e la guida;
  - `calc::pose_guide::pose_guide(acc_mg: Option<V3>, pose, tol) -> PoseGuide { angle_deg, axis, key }`, pura: l'angolo è lo stesso `angle_deg` del verdetto, l'asse (nel corpo) è quello della rotazione più breve dalla gravità misurata a quella attesa ed è sempre perpendicolare alla gravità attesa (mai intorno alla verticale: la rotta non c'entra); `GuideKey::{NoAttitude, InPosition, TurnTo(posa), Lower(parte)}` con la sua frase (`sentence`): oltre 45° (`COARSE_DEG`, scelta della procedura) la posa intera («Gira il drone sul fianco sinistro»), fino a 45° la parte da abbassare («Abbassa ancora il muso»), dentro la soglia «In posizione: tienilo fermo», senza misura «Mancano i dati degli accelerometri»;
  - `drone::figure::{Marks, GuideScene, Turn, draw_guide, guide_camera}` e `pose_scene::draw_thumbnail(painter, rect, att, color, t)`: lo stesso drone di `draw_body` (`draw_body_with` con i segni), mai una copia.
- Consuma: `PoseVerdict` (task 5), `AccelView` (task 11), `stage::{target, live_orientation}` (task 16).

**Disegno:**
- Miniature: dorso della piastra in `sky`, pancia in `ground`, triangolo del muso e due eliche davanti in `warn`, albero con disco sul dorso, pavimento in `line` sotto il punto più basso; inquadratura comune alle sei pose (più grandi di prima), fino a 64 px quando la riga lo permette.
- «Posa in 3D»: in cima la riga della frase (icona, frase, angolo in una cella a destra) e la legenda («posa da raggiungere» piena in `tgt`, «il tuo drone adesso» tratteggiata in `acc`), sotto il riquadro con la posa da raggiungere piena con segni e pavimento, il fantasma tratteggiato e l'arco della rotazione più breve in `acc` (fino a 150°, `ARC_MAX_DEG`; oltre basta la frase). Inquadratura fissa per misura del riquadro (la sfera del drone a ogni assetto e i pavimenti delle sei pose).
- Posa da raggiungere: quella chiesta; prima dell'avvio e dopo una fine non riuscita la prima («In piano»); a sessione riuscita nessuna («Sei posizioni fatte» con la spunta).
- Fantasma: durante la posa la media dell'IMU 1 del verdetto (la misura della conferma) con dati freschi (`imu_live`); fuori dalla posa l'ultimo RAW_IMU del veicolo (che scade da sé); senza collegamento niente. Il fantasma ha la rotta della posa: differisce solo nell'inclinazione.
- Dove: con la colonna di supporto accanto, il pannello «Posa in 3D» in cima alla colonna; impilata (1000×640) durante la posa la guida prende il posto della scena nella zona di disegno (la scena con frecce e anello non ci starebbe accanto), fuori dalla posa il pannello in cima alla colonna di supporto, sotto.

- [x] **Passo 1:** prove che falliscono: core (`no_gravity_no_guide`, `in_the_pose_it_says_hold_it`, `far_away_it_names_the_whole_pose`, `near_the_pose_it_names_the_part_to_lower`, `the_axis_never_turns_the_heading`, `in_position_is_exactly_the_verdict_angle_check` — fallita con la soglia di 15° per tutte —, `every_sentence_is_its_own`); disegno (`the_six_thumbnails_differ_pairwise`, `nose_and_top_are_marked` — fallita con le miniature a fil di ferro —, `the_drone_stays_in_its_sphere`, `the_guide_view_holds_every_attitude`, `the_ghost_and_the_arc_follow_the_core_guide`); pagina (`the_guide_says_where_to_turn`, `the_guide_keeps_its_places`, `the_guide_draws_the_same_frame_for_the_same_input`, gli stati della guida in `phases()` per le due spazzate); applicazione intera (`the_pose_guide_follows_the_fake_drone_pose_by_pose`, fallita con la soglia in piano a 15°).
- [x] **Passo 2:** implementa. **Passo 3:** prove toccate, fmt e clippy.
- [ ] **Passo 4:** al banco con la scheda: girare il drone posa per posa e guardare il fantasma seguire; la spazzata completa (`every_phase_in_every_theme_and_scale`) all'unione.

### Task 17: Veicolo finto: bussola

**File:**
- Crea: `crates/gc-core/src/sim/mag.rs`
- Modifica: `crates/gc-core/src/sim/mod.rs`
- Test: `crates/gc-core/tests/sim_mag.rs`, `crates/gc-core/tests/e2e_mag.rs`

**Interfacce:**
- Consuma: `Responder`, `SimState` (task 14), `section` (task 6), `MagRequest`, `MagView` (task 15).
- Produce: `MagSim` (`Responder`), `FakeVehicle::fail_next_mag_cal(&self, status: MagCalStatus)` e `FakeVehicle::set_mag_sample_period(&self, d: Duration)` (di default 100 ms) e `FakeVehicle::restart_mag_cal_before_next_accept(&self, mask: u8)` (lo START di un'altra GCS prima del prossimo «Accetta»).

**Comportamento da emulare** (le bussole dei parametri, da 1 a 3 per priorità; il banco ne ha una, la priorità 0):
- **START:** ACK ACCEPTED se ogni bussola della maschera parte (0 = tutte quelle che possono, almeno una), FAILED altrimenti (e da armata). Poi `MAG_CAL_WAITING_TO_START` per param4 secondi e `RUNNING_STEP_ONE`.
- **Campioni** (come master, `CompassCalibrator.cpp`; corretto dal task 17): a ogni periodo si calcola il campo nel corpo dall'assetto simulato. Il campione si accetta se dista almeno `radius · 2 sin(θ/2)` (θ ≈ 6,3°) da tutti quelli tenuti, con `radius` 200 mG prima del primo fit e il raggio del campo dopo; ogni campione tenuto accende il suo settore (`section`).
  - passo uno fino a 300 campioni, poi il fit (≥ 10 ms), `RUNNING_STEP_TWO` con lo sfoltimento (`thin_samples`) e di nuovo fino a 300, poi il fit (≥ 35 ms) e il rapporto;
  - `completion_pct` di `update_cal_status`: 33,3·n/300 nel passo uno, 33,3 + 65,7·(n − sfoltiti)/(300 − sfoltiti) nel passo due.
- **Rapporto:** SUCCESS con fitness 8,4, ofs (62, −48, 35), diag (1,02; 0,99; 1,01), offdiag (0,01; −0,02; 0,005), fiducia 12,5 (0 con `COMPASS_AUTO_ROT` 0), orientamento `COMPASS_ORIENTn` → `COMPASS_ORIENTn` per una bussola esterna con `COMPASS_AUTO_ROT` ≠ 0 (altrimenti NONE → NONE; mai scritto), `scale_factor` 1,03, `autosaved` 0. Con `fail_next_mag_cal(s)`: stato `s` e fitness 22.
- **Frequenze:** MAG_CAL_PROGRESS e MAG_CAL_REPORT partono alla frequenza chiesta con SET_MESSAGE_INTERVAL (191 e 192), altrimenti a 2 Hz (`MAV1_EXTRA3`). Il rapporto si ripete finché non arriva ACCEPT o CANCEL.
- **ACCEPT** (come master, `_accept_calibration_mask`): ferma sempre il calibratore; con il rapporto SUCCESS scrive `COMPASS_OFS_X/Y/Z`, `COMPASS_DIA_*`, `COMPASS_ODI_*` e `COMPASS_SCALE` dal rapporto e risponde ACCEPTED, con un rapporto fallito risponde FAILED senza scrivere, e su un calibratore già fermo o già salvato risponde ACCEPTED **senza scrivere niente**; "PreArm: Compass not calibrated" si dice finché una bussola usata non è configurata (`Compass::configured`, dai parametri); niente più rapporti. Test: `sim_accept_failed_stops_the_calibrator`, `sim_second_accept_is_accepted_without_saving`.
- **CANCEL:** ACK e fine.
- **Riavvio:** dimentica la sessione.

- [ ] **Passo 1:** test che devono fallire:
  - in `tests/sim_mag.rs` (periodo 10 ms, `Tumble { speed: 10.0 }`):
    - `sim_mask_fills_while_rotating`: la maschera cresce e arriva ad almeno 45 settori (la scheda chiude a 300 campioni, non a sfera piena: con questo moto circa 55; task 17);
    - `sim_still_vehicle_stays_in_few_sectors`: con `Still` per 3 s, al massimo 2 settori;
    - `sim_report_repeats_until_accept`;
    - `sim_accept_writes_offsets`: dopo ACCEPT `COMPASS_OFS_X` vale 62 alla rilettura;
    - `sim_fail_next_reports_the_status`;
    - `sim_honours_191_interval`.
  - in `tests/e2e_mag.rs`, `gcs_runs_a_mag_calibration_on_the_fake`: eliche, `Start { mask: 1 }`, `Tumble { speed: 10.0 }`; `Reported` con SUCCESS e `covered_count` ≥ 45 (scadenza che riparte a ogni avanzamento); `Accept` dà `Finished(Accepted)`; dopo `Reboot` e i parametri `Complete`, `COMPASS_OFS_X` vale 62.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: il veicolo finto emula la calibrazione della bussola`.

### Task 18: Protocollo della prova motori e degli ESC nel worker

**File:**
- Crea: `crates/gc-core/src/calib/motors.rs`
- Modifica: `crates/gc-core/src/calib/mod.rs`, `crates/gc-core/src/link.rs`, `crates/gc-core/src/vehicle.rs` (SERVO_OUTPUT_RAW, vedi sotto)
- Test: `crates/gc-core/tests/calib_motors.rs` e test interni a `calib/motors.rs` e `vehicle.rs`

**Interfacce:**
- Consuma: i controlli del task 1, `quad_map`, `rc_params_ok`, `percent_to_pwm`, `SequenceSeconds`, `sequence_schedule`, `stop_command`, `MotorTestCommand`, `Letter`, `SEQUENCE_SECONDS_MIN`/`MAX` (task 9), `interval_command`, `base_rate` (task 1), `ScriptedBoard` (task 11).
- Produce:
  - `pub enum MotorRequest`:
    - `Sequence { throttle_pct: f32, seconds: f32 }`;
    - `Hold { letter: Letter, throttle_pct: f32 }` e `Release`;
    - `EscMax` e `EscTwoBeeps` (`EscPowered` tolto dalla revisione 2 del task 25: la discesa la dà l'operatore ai due bip);
    - `Ramp { letter: Letter }` e `Spinning`;
    - `KeepAlive` e `Stop`.

    È inviata con `CalRequest::Motor(MotorRequest)`.
  - `pub struct MotorSetup { pub pwm_min: u16, pub pwm_max: u16, pub outputs: [u8; 4], pub percent_ok: bool, pub safe_disarm: Option<f32> }` (`safe_disarm`: `MOT_SAFE_DISARM` come letto, `None` se non letto; lo guarda solo `EscMax`) con `fn from_params(p: &dyn ParamLookup) -> Result<MotorSetup, CalError>`: `percent_ok` è vero solo con `RcCheck::Ok`; con `RcCheck::Unread` si dà `MissingParam` con i nomi. `outputs` viene da `QuadMap::start_outputs`: un motore senza uscita o su più uscite dà `CalError::MotorStart(StartError)`, e ogni `MapError` si traduce: `UnreadOutputs` e `Missing` in `MissingParam` con i nomi, `NotQuadX` in `NotQuadX`.
  - `pub enum MotorPhase`:
    - `Idle`;
    - `Sequence { started: Instant, seconds: f32, pwm_mode: bool }`;
    - `Hold { letter: Letter }`;
    - `EscMax { letter: Letter, at_max: bool }` (l'ultima lettera comandata; `at_max` con le quattro uscite viste al massimo), e `EscMin` (STOP della discesa partito, uscite al minimo non ancora viste);
    - `Ramp { letter: Letter, pwm: u16 }`;
    - `Stopping { sends: u32, since: Instant }`: STOP mandato, in attesa della conferma della scheda;
    - `Stopped(StopReason)`.
  - `pub enum StopReason { User, Finished, KeepAliveLapsed, LinkLost, LinkReset, RampTop, StartPwmRead { letter: Letter, pwm: u16 }, Refused(MavResult), BoardTimedOut, OutputNotSeen { letter: Letter }, AckNotSeen, Overrun, NotStarted, BoardRestarted, BoardChanged, GateLost, EscNotRaised { letter: Letter }, EscNotAtMax, EscAtMin, EscMinNotSeen, EscMaxTooLong, RearmedByOther }`.
  - `#[derive(Debug, Clone)] pub struct LetterObs { pub expected_output: u8, pub seen_output: Option<u8>, pub pwm: Option<u16> }`.
  - `#[derive(Debug, Clone, Default)] pub struct MotorView { pub phase: MotorPhase, pub letters: Vec<LetterObs>, pub start_pwm: [Option<u16>; 4], pub disarmed_after_stop: bool, pub started_at: Option<SystemTime>, pub remaining_after_loss: Option<f32> }`; `MotorPhase` ha `Idle` come default, e `MotorRequest` deriva `Debug`, `Clone` e `PartialEq`.
  - `pub struct MotorCal`, macchina pura, con:
    - `fn request(&mut self, r: &MotorRequest, setup: &MotorSetup, target, now) -> Result<Vec<MavMessage>, CalError>`;
    - `fn on_servo(&mut self, raw: [u16; 8], now) -> Vec<MavMessage>`, `fn on_ack(&mut self, a: &COMMAND_ACK_DATA, now)` e `fn on_heartbeat(&mut self, armed: bool, now)`;
    - `fn tick(&mut self, target, now) -> Vec<MavMessage>`;
    - `fn on_link_lost(&mut self, now)`, `fn stop_now(&mut self, target) -> Option<MavMessage>`, `fn view(&self) -> MotorView` e `fn busy(&self) -> Option<Flow>`.
  - Le costanti (decisione 6): `THROTTLE_MIN_PCT = 5.0`, `THROTTLE_MAX_PCT = 20.0`, `SEQUENCE_SECONDS_MIN`/`MAX` (1 e 3 s, dal task 9), `HOLD_TIMEOUT_S = 2.0`, `RENEW = 500 ms`, `KEEPALIVE = 1 s`, `RAMP_STEP = 500 ms`, `STOP_RETRY = 300 ms`, `SERVO_HZ = 10.0`, `AT_MAX_TOLERANCE_US = 2` (vale anche per il minimo); dalle revisioni `STOP_CONFIRM_AFTER = 1,2 s`, `REARM_WATCH = 5 s`, `STOP_BURST = 3`, `LOSS_MARGIN = 1 s`, `SEQUENCE_OVERRUN = 3 s`, `SERVO_FRESH = 1 s`, `ESC_RISE_WAIT = 1 s`, `ESC_MIN_WAIT = 2 s`, `ESC_MAX_HOLD = 30 s` (nessuna discesa automatica: `ESC_AUTO_MIN` tolto dalla revisione 2 del task 25).
  - Nuove voci di `CalError`: `OutOfRange(&'static str)`, `MissingParam(String)`, `NotQuadX`, `MotorStart(calc::motors::StartError)` (con il `Display` di `StartError`), `EscNotUnpowered`, `EscSafeDisarm`, `NotActive`.
  - `CalState::motors: MotorView`.

**Comandi** (`MAV_CMD_DO_MOTOR_TEST`, param1-7):
- **Sequenza:** [1, 0 (percentuale), %, T, 4, 1 (SEQUENCE), 0], costruito con `MotorTestCommand::new` (T da `SequenceSeconds`, di default `SEQUENCE_SECONDS_DEFAULT`) e i tempi da `sequence_schedule`. Se `percent_ok` è falso: [1, 1 (PWM), `percent_to_pwm(%)`, T, 4, 1, 0] e `pwm_mode = true` (decisione 7); `percent_to_pwm` che dà `None` è `OutOfRange`.
- **Hold:** [seq, 0 o 1, % o pwm, 2, 1, 1, 0], rinnovato ogni mezzo secondo, solo se un SERVO_OUTPUT_RAW fresco arrivato dopo il rinnovo precedente mostra l'uscita della lettera al PWM comandato (± 2 µs); altrimenti STOP (`OutputNotSeen`). Lo stesso controllo vale per ogni passo della rampa, con il PWM del passo prima. In più, in ogni fase tenuta (Hold, rampa, ESC al massimo), rinnovi e passi partono solo se l'ultimo COMMAND_ACK ACCEPTED del comando di prova è arrivato meno di `ACK_FRESH` = 1,2 s prima (il primo conta dall'ACK dell'avvio); altrimenti STOP (`AckNotSeen`).
- **EscMax** (corretto dopo la revisione del task 20, che ha letto il firmware su master: la prova è una sola, un comando nuovo la riscrive e scrive solo l'uscita della sua lettera, e più comandi nello stesso giro di ricezione scrivono solo l'ultimo; quattro comandi di fila alzerebbero solo D):
  - vuole `MOT_SAFE_DISARM` letto (`MissingParam`) e a 0 (`EscSafeDisarm`);
  - [seq, 1, `pwm_max`, 2, 1, 1, 0] una lettera alla volta, da A a D: la lettera dopo parte solo quando un SERVO_OUTPUT_RAW arrivato dopo il comando mostra al massimo le uscite da A a quella lettera; non vista entro `ESC_RISE_WAIT`, STOP (`EscNotRaised`);
  - con le quattro al massimo si rinnova ogni mezzo secondo solo D al massimo, che riscrive lo stesso valore, e solo con le quattro uscite al massimo in un SERVO_OUTPUT_RAW fresco arrivato dopo il rinnovo precedente; altrimenti STOP (`EscNotAtMax`). Fra due rinnovi una lettura fresca con un'uscita fuori dal massimo dà lo STOP subito (`EscNotAtMax`), anche se una lettura arrivata dopo nello stesso giro è di nuovo al massimo (`off_max_seen`, fissato da `on_servo`).
- **EscMin:** è lo STOP. Con `MOT_SAFE_DISARM` 0 la scheda porta le quattro uscite a `MOT_PWM_MIN` nello stesso giro. Lo STOP si rimanda ogni `STOP_RETRY` finché un SERVO_OUTPUT_RAW arrivato dopo il primo STOP mostra le quattro uscite al minimo; poi `Stopping`, con la conferma di ogni STOP, e la fine `EscAtMin`. Non viste entro `ESC_MIN_WAIT`: `Stopping` lo stesso, e la fine `EscMinNotSeen`.
- **Rampa:** [seq, 1, pwm, 2, 1, 1, 0], con pwm da `pwm_min` in su di 1 % di (MAX − MIN) ogni 0,5 s; arrivato al 20 %, stop con `RampTop`.
- **Stop:** `stop_command()` del task 9, cioè [1, 0, 0, 0, 1, 1, 0]: gas 0, timeout 0 e un motore, così la prova si ferma al giro dopo invece di passare al motore successivo. La fase passa a `Stopping` e lo stop si rimanda ogni `STOP_RETRY` (300 ms) finché il collegamento è vivo. Diventa `Stopped` solo con un heartbeat disarmato, o con un ACK del 209 diverso da ACCEPTED (FAILED o TEMPORARILY_REJECTED: la prova che non c'era una prova in corso, non un allarme; può seguire il testo "Motor Test: RC not calibrated"). Un ACK ACCEPTED da solo non conferma niente: COMMAND_ACK non dice a quale comando risponde, e può essere di un rinnovo di Hold o EscMax mandato poco prima.
- **SERVO_OUTPUT_RAW:** al primo comando di una fase si manda `interval_command(36, 10 Hz)`; a `Stopped`, `interval_command(36, base_rate(36))`.
- **SERVO_OUTPUT_RAW in `vehicle.rs`** (dalla revisione del task 13; il task 18 chiude la catena che possiede `vehicle.rs`, quindi aggiunge `crates/gc-core/src/vehicle.rs` ai suoi file):
  - si tiene solo il messaggio con `port == 0`. Con `SERVO_32_ENABLE` ArduPilot manda un secondo messaggio con `port = 1` per le uscite 17-32: preso per OUT1-8, darebbe uscite comandate false;
  - con le uscite si tiene l'istante in cui sono arrivate (`Vehicle::servo_at: Option<Instant>`, sull'orologio monotono del worker), da cui la pagina calcola l'età per `quad::LiveOutputs`;
  - si valuta di leggere anche `servo9_raw` … `servo16_raw` (estensioni di MAVLink 2), e se si fa si allarga `quad::RAW_OUTPUTS`;
  - test: un messaggio con `port = 1` non cambia `servo`; quello con `port = 0` sì, e aggiorna `servo_at`.

**Regole da fissare:**
- **Avvii** (Sequence, Hold da fermo, EscMax, Ramp): `start_gate` (eliche comprese), `busy()`, `MotorSetup` valido (un motore senza uscita o su più uscite dà `MotorStart`) e limiti di gas e T (`OutOfRange`).
- **Seguiti** (KeepAlive, Release, EscTwoBeeps, Spinning): solo con una fase attiva (`NotActive` altrimenti), **senza** il controllo dell'armato, perché è la prova stessa che arma la scheda.
- **Stop:** mai bloccato. Da `Idle` o `Stopped` si manda solo se l'ultimo heartbeat dice armato. Finché non arriva la conferma (heartbeat disarmato o ACK diverso da ACCEPTED) la vista resta `Stopping` e la pagina scrive «Arresto richiesto, in attesa della conferma della scheda». Lo STOP è sempre `stop_command()`, mai un disarmo: un DISARM MAVLink non ferma la prova (ACK senza effetto), e la perdita del collegamento nemmeno, perché il firmware spegne i failsafe del gas e della GCS e solo il timeout T chiude la prova (`Docs/Calibrazione_ESC.md`, "Che cosa ferma una prova motori").
- **Segnale di vita:** ogni richiesta della pagina conta come segnale di vita. Senza segnale per `KEEPALIVE` con una fase attiva, stop con `KeepAliveLapsed`.
- **ESC:**
  - `EscTwoBeeps` è rifiutato (`NotActive`) finché la `tick` non ha visto le quattro uscite al massimo (`EscMax { at_max: true }`); se SERVO_OUTPUT_RAW non mostra adesso le uscite di A, B, C e D a `pwm_max` ± 2 µs, o una lettura arrivata dopo il massimo ne ha mostrata una fuori, è lo STOP con `EscNotAtMax`, mai un rifiuto che lasci le uscite in alto; altrimenti la discesa (lo STOP, `EscMin`) parte subito. Nessuna discesa parte da sola: senza i due bip il massimo dura al più `ESC_MAX_HOLD`, poi STOP con `EscMaxTooLong` (revisione 2 del task 25); ritirare «ESC spenti» in `EscMax` manda lo STOP;
  - durante tutta la prova la scheda si dice armata: l'heartbeat disarmato durante la salita o il massimo vuol dire che la scheda ha chiuso la prova da sola mentre un rinnovo poteva essere in volo: STOP mandato e confermato, con il motivo `BoardTimedOut` (lo stesso per `Hold` e la rampa; `Finished` resta solo per la sequenza); durante `EscMin` non chiude niente, la discesa finisce solo con le uscite viste al minimo.
- **Uscite viste:** la prima uscita che sale sopra `pwm_min` durante una sequenza è di A, la seconda diversa di B, e così via; `seen_output` e `pwm` si confrontano con `expected_output`.
- **Fine della sequenza:** quando la scheda passa da armata a disarmata: `Stopped(Finished)`. A 5,5·T + 3 s dall'avvio con l'heartbeat ancora armato la fase non è `Finished`: si manda lo stop e si passa a `Stopping`, come sopra.
- **Spinning:** in `Ramp` legge l'uscita della lettera dall'ultimo SERVO_OUTPUT_RAW, la mette in `start_pwm` e ferma: `Stopped(StartPwmRead)`.
- **Collegamento:**
  - a `Lost` la fase diventa `Stopped(LinkLost)`: niente più rinnovi; per una sequenza `remaining_after_loss` = fine prevista − adesso, in secondi;
  - con `Disconnect` o `Connect` e una fase attiva, prima di chiudere si manda uno stop (`LinkReset`).

- [ ] **Passo 1:** test della macchina che devono fallire, in `calib/motors.rs`, con istanti espliciti:
  - `sequence_is_one_command`: `Sequence { throttle_pct: 10.0, seconds: 3.0 }` dà 511 (36, 100000) e un solo 209 con [1, 0, 10, 3, 4, 1, 0];
  - `limits`: `Sequence { throttle_pct: 25.0, seconds: 3.0 }` dà `OutOfRange`, e così 4 %, T = 3,5 s, T = 0,9 s e T NaN (da `SequenceSeconds::new`);
  - `pwm_fallback_when_rc_params_fail`: con `percent_ok` falso il comando è [1, 1, 1100, 3, 4, 1, 0];
  - `stop_is_resent_until_disarmed`: senza conferma uno stop a 0, 300, 600, 900 ms e così via, con la fase `Stopping`; un ACK ACCEPTED non lo ferma; un heartbeat disarmato porta a `Stopped`; un ACK FAILED dopo il primo stop porta a `Stopped` senza allarme;
  - `start_refused_when_a_motor_has_no_output`: con `SERVO4_FUNCTION` 0, `Sequence`, `Hold`, `EscMax` e `Ramp` danno `MotorStart(MotorWithoutOutput { letter: B, motor: 4 })` e nessun 209; lo stesso con Motor4 su due uscite (`MotorOnSeveralOutputs`);
  - `keepalive_lapse_stops_motors` (punto di attenzione 3): un `Hold` senza segnale per 1,1 s manda lo stop; con un `KeepAlive` ogni 100 ms e l'uscita vista nessuno stop in 5 s e un rinnovo ogni mezzo secondo;
  - `esc_max_raises_one_letter_at_a_time`: `EscMax` (MAX 2000) dà un solo 209 [1, 1, 2000, 2, 1, 1, 0]; B, C e D partono solo dopo una lettura, arrivata dopo il comando, con le lettere fino a quella prima al massimo; il rinnovo è D al massimo ogni mezzo secondo;
  - `esc_rise_stops_when_a_letter_is_not_seen`, `esc_renewal_needs_the_four_outputs_at_max`, `esc_max_needs_mot_safe_disarm_at_zero`;
  - `two_beeps_from_the_max_start_the_descent`: dal massimo, con le quattro uscite viste adesso, la discesa subito; con un SERVO_OUTPUT_RAW più vecchio di 1 s lo STOP con `EscNotAtMax`; `the_max_is_held_at_most_esc_max_hold`: senza i due bip nessuna discesa, e lo STOP a `ESC_MAX_HOLD`;
  - `two_beeps_sends_the_stop_and_waits_for_min`: lo STOP subito, rimandato finché le quattro uscite si vedono al minimo; poi la conferma e `Stopped(EscAtMin)`; senza le uscite al minimo `Stopped(EscMinNotSeen)`;
  - `sequence_tracks_outputs`: uscite che salgono nell'ordine 1, 4, 2, 3 danno tutte le lettere corrispondenti; l'ordine 1, 2 dà a B `seen_output` 2 contro 4 attesa;
  - `ramp_steps_and_reads_start_pwm`: `Ramp { A }` comanda 1000, 1010 e 1020 a 0, 0,5 e 1,0 s; con SERVO uscita 1 a 1030, `Spinning` dà `start_pwm[0] == Some(1030)` e lo stop; senza `Spinning`, a 1200 `Stopped(RampTop)`;
  - `servo_rate_restored_after_stop`: a `Stopped` 511 (36, 200000).
- [ ] **Passo 2:** test del worker che devono fallire, in `tests/calib_motors.rs` (`scripted_gcs` con `serve_params` dei `bench_params`):
  - `start_refused_without_props_or_when_armed`;
  - `continuation_allowed_while_armed_by_the_test`: dopo `Sequence`, con la scheda che si dichiara armata, `KeepAlive` non dà rifiuti;
  - `stop_from_idle_only_when_armed`: `Stop` a riposo da disarmato non manda niente; da armato manda lo stop;
  - `lost_link_stops_renewals` (punto di attenzione 1): durante `Hold`, `pause_heartbeat(3,5 s)`: dopo `Lost` nessun 209 nuovo, e fase `Stopped(LinkLost)`;
  - `disconnect_during_motor_phase_sends_stop_first`.
- [ ] **Passo 3:** FAIL. **Passo 4:** implementa. **Passo 5:** controllo completo: PASS.
- [ ] **Passo 6:** commit `G-Controller: protocollo della prova motori e della calibrazione degli ESC`.

### Task 19: Pagina Accelerometri: verifica dopo il riavvio

**File:**
- Crea: `crates/gc-app/src/pages/accelerometri/verify.rs`
- Modifica: `crates/gc-app/src/pages/accelerometri.rs`

**Interfacce:**
- Consuma: `calc::accel_check::*` (task 10), `PoseMonitor` (task 5), `RebootTrack` (task 1), `table::{Row, Verdict, table}` (base).
- Produce (in `verify.rs`): `fn verify_rows(params: &dyn ParamLookup, meta: &MetaDb, imu_ms2: [Option<V3>; 2], temps: [Option<f32>; 2]) -> Vec<Row>` (i calcoli); `fn verdict_rows(heard: &[PrearmHeard], prearm_ok: Option<bool>) -> Vec<Row>` (il verdetto della scheda, che `verify_rows` non riceve); `fn prearm_heard(prearm: &[String], board_texts: &[StatusText]) -> Vec<PrearmHeard>`; `fn attitude_row(att: Option<Attitude>) -> Row`; `fn boot(s: &AccelSnapshot) -> Boot` (il riavvio provato dall'orologio della scheda); `fn waiting(s: &AccelSnapshot) -> Option<String>` (perché la verifica non si può ancora fare); `ParamCopy` (i soli parametri della verifica, con i loro dubbi, copiati a ogni giro); `Redo` (le sei pose rifatte). In `stage.rs` la striscia diventa `strip` con le parole delle tessere (`TileWords`) e `drawing` diventa pubblica. In gc-core (giro di correzioni 1): `calc::accel_check::{AccelSlot, ACCEL_SLOTS, AXES, read_vector}` pubblici (i nomi degli slot, una sola copia); `StatusText::board_ms` e `Vehicle::board_clock()` (l'orologio della scheda all'arrivo di un testo e l'ultimo visto, da ATTITUDE, SCALED_IMU2, SCALED_PRESSURE, SCALED_PRESSURE2, azzerato a ogni `restart` e `resume`); nel finto `bench_params` porta `INS_ACC2_ID` (due IMU). In `testkit.rs` un testo si misura per righe (`Drawn::rows`, senza il rientro della prima riga).

**Come appare** (spec, Accelerometri › Dopo la calibrazione):
- **Quando:** la sezione compare dopo una calibrazione riuscita, quando `reboot.back` è vero (o la scheda si è riavviata da sé, `restarted_after_success`) e la scheda non chiede un altro riavvio; la tabella c'è solo a collegamento vivo, con l'identità della scheda confermata, il riavvio provato (`boot`: `restarted_after_success`, o un `time_boot_ms` arrivato dopo il comando e minore del tempo passato dal comando; `back` da solo lo segna anche un ritorno dopo un silenzio) e i parametri di nuovo `Complete` (il worker li riscarica a ogni ritorno). Prima, "Non ancora verificabile" con quello che manca (collegamento, identità, "Riavvio non provato", "Riavvio non avvenuto" con "Riavvia la FC", parametri "N di M", scaricamento incompleto con "Rileggi i parametri"). Prima del riavvio, "Riavvia la FC" (il riavvio vuole la conferma "eliche tolte" ancora attiva, che consuma, e nessuna scrittura dei parametri aperta (`WriteOpen`)) e la riga "La scheda chiede un riavvio (PreArm: Accels calibrated requires reboot)" se il PreArm c'è.
- **Tabella:**
  - in cima, il verdetto: il PreArm della scheda (`AccelPrearm::sentence`), con la sua provenienza. Se non ne è arrivato nessuno, la riga dice "nessun PreArm ricevuto", **mai** "Ok". Un testo può mancare per molti motivi:
    - i controlli si fermano al primo fallito, e "Gyros not healthy", "Gyros not calibrated" e "Accels not healthy" vengono prima;
    - il bit INS di `ARMING_SKIPCHK` li salta;
    - i PreArm si mostrano solo ogni 30 s, e mai con `DISABLE_PREARM_DISPLAY` di `ARMING_OPTIONS`;
    - `master` toglie il controllo della coerenza con `AP_ARMING_IMU_CONSISTENCY_CHECK_TIME_MS` a 0;
    - con il drone armato i PreArm non arrivano;
    - il primo giro di PreArm può non essere ancora arrivato. Con il bit dei controlli d'armamento di SYS_STATUS acceso la riga lo dice, sempre senza esito.
  - "Accels inconsistent" arrivato nei primi 10 s dopo l'avvio (`PrearmHeard::in_first_10_s`, con `StatusText::board_ms`, l'orologio della scheda al suo ultimo arrivo) si mostra con la frase di `sentence` e il valore "testo di routine dei primi 10 s", senza esito; dopo, "Incoerenti" rosso; senza l'orologio della scheda, "Da verificare" ambra con il motivo (mai rosso, mai "Ok");
  - i calcoli stanno accanto al verdetto, con `COMPUTED_SOURCE`, e non sono mai l'Ok della calibrazione:
    - per IMU: offset contro 1 g (limite del firmware) e contro ±3,5 m/s² (metadati); scale contro 0,8-1,2;
    - `CaltempRecord::sentence` accanto alla temperatura attuale;
    - il controllo parziale (`partial_param_check`) con `PARTIAL_CHECK_LABEL`;
  - "non letto" per ogni `None`: `read_accel_params`, `caltemp`, `verify_reading`, la temperatura attuale, la differenza senza le due IMU; e per `PartialCheck::Unread`, con il parametro che manca;
  - differenza fra le IMU dal vivo con la formula dell'armamento, contro `ARMING_ACCTHRESH` letto dalla scheda, mai un valore predefinito. Accanto c'è la nota che la scheda vuole 10 s di fila e questo numero è istantaneo. RAW_IMU e SCALED_IMU2 dopo il riavvio portano valori calibrati in mG; si passa a m/s² con × 9,80665 / 1000;
  - rollio e beccheggio di ATTITUDE, senza verdetto, con la nota "sullo stesso piano della posa in piano" ("è un'indicazione, nessuna soglia").
- **"Rifai le sei pose":** le sei tessere e il disegno del task 16, senza comandi alla scheda. Una tessera è "Letta" quando la posa resta ferma 1,3 s con `verify_reading` ok (3°, 30 mG, tolleranza della procedura) su tutte e due le IMU, in ordine; le altre "In corso" e "Da leggere". Si valuta solo quando da tutte e due le IMU è arrivato un campione nuovo dall'ultima valutazione; un'IMU senza campione fa ripartire le serie e le righe lo dicono per tutte e due; il collegamento perso dimentica anche le pose lette; un riavvio riconosciuto o l'uscita dalla pagina fermano tutto. Una scheda con una IMU sola non arriva qui: le condizioni delle sei pose vogliono RAW_IMU e SCALED_IMU2.

- [ ] **Passo 1:** test che devono fallire:
  - `verify_rows_after_the_fake_calibration`: con i parametri che il finto scrive alla riuscita (task 14), tutte le righe di offset e scale sono "Ok", e la differenza fra le IMU a (0; 0; −9,80665) e (0,3; 0,4; −8,80665) vale "0,71 m/s²" con esito Ok contro 0,75;
  - `uncalibrated_baseline_is_said`: con la baseline, la riga della temperatura di calibrazione dice "Temperatura di calibrazione non registrata (−300)." e il controllo parziale elenca gli offset nulli. Nessuna riga dice "Ok" per la calibrazione;
  - `no_prearm_is_not_ok`: senza PreArm la riga del verdetto dice "nessun PreArm ricevuto", e con un parametro mancante la sua riga dice "non letto".
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** controllo completo: PASS. Poi `--sim`: calibrazione completa, "Riavvia la FC"; dopo circa 4 s compare la verifica con gli offset del finto; "Rifai le sei pose" segna "Letta" su ogni posa.
- [ ] **Passo 5:** controllo visivo alle tre misure nei due temi.
- [ ] **Passo 6:** commit `G-Controller: verifica degli accelerometri dopo il riavvio`.

### Task 20: Veicolo finto: prova motori ed ESC

**File:**
- Crea: `crates/gc-core/src/sim/motors.rs`
- Modifica: `crates/gc-core/src/sim/mod.rs`, `crates/gc-core/src/sim/telemetry.rs`
- Test: `crates/gc-core/tests/sim_motors.rs`, `crates/gc-core/tests/e2e_motors.rs`

**Interfacce:**
- Consuma: `Responder`, `SimState` (task 14), `quad_map`, `rc_params_ok` (task 9: solo `RcCheck::Ok` passa), `MotorRequest`, `MotorView` (task 18).
- Produce: `MotorSim` (`Responder`); SERVO_OUTPUT_RAW del finto prende le uscite da `SimState::servo`.

**Comportamento da emulare** (`ArduCopter/motor_test.cpp`):
- **Nessun rifiuto per "già armato":** il firmware non ne ha (prima revisione del task 9), e il finto nemmeno.
- **Stop senza prova in corso:** come il firmware, è una richiesta di avvio: con i parametri RC che non passano ACK FAILED e "Motor Test: RC not calibrated", niente armato; altrimenti una prova di durata zero ("starting motor test", armato per un giro, "finished motor test"), senza uscite comandate.
- **Percentuale con i parametri RC che non passano:** ACK FAILED e "Motor Test: RC not calibrated".
- **Avvio:** al primo comando accettato "starting motor test" e armato nell'heartbeat (`test_armed`). Il task 20 aggiunge `test_armed` a `SimState`, di proprietà della scheda (lo imposta la prova motori, non il test); le calibrazioni e il riavvio del task 14 rifiutano con `armed || test_armed`.
- **Uscite:**
  - in percentuale `MOT_PWM_MIN + (MAX − MIN) × %`; in PWM il valore; fuori da 800-2200 la prova si ferma;
  - si scrive solo l'uscita della lettera del comando, e le altre tengono l'ultimo valore, come dedotto dal codice;
  - con più motori: T acceso, T/2 a `MOT_PWM_MIN`, poi il successivo;
  - allo scadere con un solo motore, o con timeout 0, la prova si ferma: uscite a `MOT_PWM_MIN` (con `MOT_SAFE_DISARM` 0; a 1 niente impulsi), tutte e quattro nello stesso giro, disarmato, "finished motor test".
- **Riavvio con `ESC_CALIBRATION` = 3:** il parametro torna a 0 e la scheda resta cieca nel ciclo bloccante: 5 s al massimo, poi il minimo. Master non ne esce mai (`while(1)`); il ritorno è del watchdog di systemd, se c'è. Il finto torna dopo `ESC_BLIND` (20 s, non verificato) o, con `set_esc_blind(None)`, solo quando il test lo spegne. Durante la pausa non parte niente.
- **Ganci per i guasti:** `lose_motor_commands(after, count)` perde in rete dei DO_MOTOR_TEST (la scheda non li vede); `set_esc_blind`. Il finto non si cambia per far passare il protocollo: modella la scheda.

- [ ] **Passo 1:** test che devono fallire:
  - in `tests/sim_motors.rs`:
    - `sim_sequence_raises_outputs_1_4_2_3`: sequenza al 10 % con T = 1 s; le uscite salgono a 1100 nell'ordine 1, 4, 2, 3, e la prova finisce entro 5,5 s + 0,5 s;
    - `sim_pwm_commands_keep_other_outputs`: quattro comandi PWM a 2000, in giri diversi, lasciano le uscite 1-4 a 2000 insieme; nello stesso giro di ricezione sale solo l'ultima lettera;
    - `sim_stop_disarms_at_once`;
    - `sim_stop_without_test_moves_nothing`: uno stop a riposo con i parametri RC che non passano dà FAILED e "Motor Test: RC not calibrated"; con quelli buoni una prova di durata zero, uscite ferme;
    - `sim_percent_refused_with_bad_rc_params`;
    - `sim_esc_calibration_3_blinds_the_board_until_it_is_switched_off`: con `set_esc_blind(None)` massimo, minimo e poi ancora cieca finché il test non finisce la pausa.
  - in `tests/e2e_motors.rs`:
    - `gcs_runs_the_sequence_on_the_fake`: `Sequence { 10, 1 }`; le lettere risultano tutte corrispondenti e la fase finisce in `Stopped(Finished)`;
    - `gcs_runs_the_esc_steps_on_the_fake`: `EscMax` alza le uscite una lettera alla volta e i rinnovi le tengono a 2000 senza scendere; ai due bip lo STOP porta le quattro a 1000 e la scheda disarmata, e la fase finisce `Stopped(EscAtMin)`;
    - `gcs_stops_the_escs_when_an_output_does_not_rise`: il comando di B perso in rete → `Stopped(EscNotRaised { B })`, niente in alto;
    - `gcs_notices_the_fake_timing_out_after_lost_renewals`: due rinnovi persi → la scheda scade al minimo, la GCS si ferma con `EscNotAtMax` senza rialzare niente;
    - `gcs_refuses_the_escs_with_mot_safe_disarm_set`: `MOT_SAFE_DISARM` 1 → `EscSafeDisarm`, nessun comando alla scheda;
    - `gcs_reboots_into_the_esc_auto_calibration_on_the_fake`: con `set_esc_blind(None)` la GCS resta senza collegamento con gli ESC al massimo; spenta la scheda, torna con `ESC_CALIBRATION` 0.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** controllo completo: PASS.
- [ ] **Passo 5:** commit `G-Controller: il veicolo finto emula prova motori e calibrazione degli ESC`.

### Task 21: Pagina Bussola: calibrazione e rapporto

**File:**
- Modifica: `crates/gc-app/src/pages/bussola.rs`
- Crea: `crates/gc-app/src/pages/bussola/conditions.rs`, `bussola/progress.rs`, `bussola/report.rs`

**Interfacce:**
- Consuma:
  - `calib_ui::*` (task 4) e `sphere::{draw_sphere, SphereScene}` (task 12);
  - `geodesic::{hint, covered_count}` (task 6) e `compass::*` (task 7). Della `Hint` la pagina usa `section` (il `next` della sfera), `text` e `angle_deg` (accanto al testo, come riscontro di quanto manca); `drone_axis` (la rotazione del drone, `Option`) oggi non lo usa nessun elemento della pagina e non si disegna. Con `drone_axis` `None`: `angle_deg` vicino a 0 vuol dire che il settore è già sotto il campo e sta per coprirsi (resta il testo); vicino a 180 la pagina aggiunge "gira il drone di mezzo giro, in qualunque verso";
  - `CalRequest::{Mag, PropsRemoved, Reboot}`, `MagView` (task 15) e `Vehicle::attitude_rates` (task 15);
  - `FakeVehicle::{set_motion, fail_next_mag_cal}` (`--sim`).
- Produce:
  - `pub struct Bussola`, la `Page` con id `bussola`;
  - `fn mag_conditions(s: &MagSnapshot, slots: &[CompassSlot], extra3: Option<(&str, f32)>, outdoors: bool) -> Vec<Condition>`;
  - `fn pace(rate_dps: f32) -> Pace`, con `enum Pace { Slow, Good, Fast }` e la fascia 30-90 °/s;
  - `fn progress_text(p: &MagProgress) -> String`;
  - `fn report_rows(r: &MagReport, check: &ReportCheck, judgement: &Judgement, slot: Option<&CompassSlot>, limits: &Limits) -> Vec<Row>`, con `slot` e `limits` della bussola `slot_of(slots, r)`; un limite `None` dà "Soglia non nota" (`limit_word`), mai un giudizio. Con `slot_of` `None` l'intestazione dice "—" e "bussola non identificata", e i limiti sono tutti ignoti.

**Come appare** (bozza, Bussola; spec, Bussola):
- **Intestazione:** `need_chip` con `MAG_TRIGGERS`. Per ogni bussola, `describe_dev_id`, "esterna" o "interna" con il parametro da cui si legge, e la soglia della fitness da `Limits::from_params` ("Soglia non nota" senza il flag esterno o senza `COMPASS_CAL_FIT`).
- **Condizioni:**
  - disarmato (HEARTBEAT);
  - fix 3D (GPS_RAW_INT);
  - bussola presente e sana (SYS_STATUS, `mag0`);
  - batteria collegata, con la tensione;
  - collegamento Wi-Fi attivo: il Raspberry Pi e la radio sono accesi come in volo;
  - flusso EXTRA3, con il nome del parametro e il valore (> 0; decisione 2);
  - "All'aperto, lontano da auto, metallo e ferri del cemento armato" (osservazione dell'operatore);
  - eliche tolte.

  Poi "Avvia calibrazione bussola" con `cal_mask(compass_slots(…))`.
- **Rotazione guidata** (`Running`):
  - a sinistra la sfera, con la maschera della prima bussola della sessione (di solito la 0; la legenda dice quale), l'assetto di ATTITUDE, il campo di RAW_IMU e `next` = `hint.section` (dal task 21b lo scoperto della zona scelta dalla guida dei movimenti, che sta a destra della sfera);
  - sotto, per bussola, la barra "settori coperti k/80", `completion_pct` in cifre grandi (20 px) e "tentativo n";
  - il testo di `hint`; sotto, la riga del WMM sulla linea del campo (aggiunta con il task 23 dopo il task 8, solo con il fix 3D e dentro il modello);
  - la barra del ritmo da |`attitude_rates`| in °/s, con la fascia 30-90 (scelta della procedura) e la parola "Lento", "Giusto" o "Veloce" (ambra, verde, ambra, con l'icona; dal task 21b la parola sta nella guida dei movimenti);
  - "Annulla", sempre attivo;
  - con `stale`: "MAG_CAL_PROGRESS non arriva da 3 s: controlla il flusso EXTRA3".
- **Rapporto** (`Reported`), per bussola:
  - in testa l'esito della scheda, `board_sentence(status)`: è l'esito, e "Accetta" dipende solo da quello. Con `board_sentence` `None` (stato intermedio) la testa dice "—" e "codice N non riconosciuto" come esito, e "Accetta" resta spento;
  - poi una tabella con valore, limite, fonte ed esito. La fonte delle righe giudicate è `COMPUTED_SOURCE` ("calcolato da G-Controller sui numeri del rapporto"), con il limite di `computed_criteria`. La riga di un criterio con `judgement.disagrees(cause)` mostra i due giudizi e la frase `DISAGREEMENT`; le altre righe no ("Il calcolo di G-Controller non coincide con l'esito della scheda: vale la scheda."), senza mai trasformare un SUCCESS in un fallimento né il contrario. Le righe:
  - fitness contro la soglia (`COMPASS_CAL_FIT` o il doppio);
  - offset come vettore, con le componenti contro `COMPASS_OFFS_MAX` (il giudizio del firmware), la lunghezza contro 600 (soglia empirica del wiki) e la nota "atteso per questo drone: circa 90 mG";
  - diagonale fra 0,2 e 5,0 e fuori diagonale sotto 1,0, estremi esclusi (limiti del firmware);
  - `scale_factor` come correzione del raggio in %, o "nessuna posizione";
  - orientamento con `orientation_sentence`: "Controllo dell'orientamento superato / non superato / non eseguito", con la fiducia come numero. In SUCCESS la fiducia non si confronta con `CONFIDENCE_MIN` (con la rotazione configurata il controllo passa anche sotto 2); in FAILED_ORIENTATION "invariata" non vuol dire "confermata"; senza controllo la riga non mostra la rotazione nuova né la fiducia, che sono di una corsa precedente.

  Poi "Accetta e salva" (principale, solo con tutti SUCCESS) e "Scarta e riprova" (`Cancel`, poi di nuovo le condizioni).
- **Fallimento:** l'esito della scheda, poi tutte le cause (`judge(…).causes()`), ognuna con il suo `advice` etichettato "consiglio di G-Controller" (`ADVICE_SOURCE`); dal secondo fallimento consecutivo con una causa in comune (`RepeatTracker::record`) il riquadro "Alternative", con i compromessi scritti per esteso:
  - allontanarsi dai disturbi;
  - controllare `AHRS_ORIENTATION` e `COMPASS_ORIENTx`;
  - parti magnetizzate o `COMPASS_OFFS_MAX`;
  - la calibrazione "large vehicle" con la prua nota, come ripiego da campo: ogni grado di errore sulla prua vale circa 4 mG di offset, e la diagonale torna a 1.
- **Dopo l'"Accetta":** mai "Calibrazione salvata" dal solo ACK. La pagina mostra `MagOutcome::text()` di `Accepted`, `AcceptFailed`, `AcceptUnknown`, `Cancelled { accept_sent: true }` e `Interrupted { accept_sent: true }`, `AcceptRecord::warning()` del segno quando la fase non lo dice (un «Accetta» di prima ancora senza risposta, o non eseguito) e `EARLIER_ACCEPT_WARNING` con `earlier_accept`. Per ogni bussola della maschera il verdetto è `calib::mag::save_check(rapporto, elenco dei parametri, &params_after)`, mai calcolato nella pagina: `Saved` → "salvati: i parametri riletti coincidono con il rapporto"; `Differs(nomi)` → "non salvati" con i nomi e i due valori; `NotReread(nomi)` → "—" e "non riletto" (mai "salvati"); `NoInstance` → "istanza non trovata: rileggi i parametri"; `skipped` → "non presenti in questo firmware" con i nomi. Accanto i valori riletti e quelli del rapporto (offset in mG, diagonale, fuori diagonale e scala senza unità), e `COMPASS_ORIENT*` solo se diversa dalla rotazione vecchia. Senza avanzamenti dopo l'ACK dello START, `stale` dice "la scheda non ha avviato la calibrazione". Poi il pulsante principale "Riavvia la FC" (il riavvio vuole la conferma "eliche tolte" ancora attiva, che consuma, e nessuna scrittura dei parametri aperta (`WriteOpen`)). Test: `accept_outcomes_show_their_text_and_reread`, `saved_verdict_comes_from_save_check` (i quattro verdetti e `skipped`), `earlier_accept_is_not_shown_as_this_board`.
- **Uscita dalla pagina:** `on_leave` restituisce `Cancel` se la sessione è `Running`; il guscio lo manda e subito dopo `PropsRemoved(false)`.
- **Rapporto lasciato in attesa:** uscire con la sessione `Reported` non salva e non scarta niente (`LEAVE_NOTE`). La sessione resta viva come `Flow::MagReport`: il worker rifiuta gli avvii delle altre calibrazioni (`CalError::Busy(Flow::MagReport)`) e le scritture dei parametri (`WriteError::CompassReportWaiting`), con la stessa frase `calib::MAG_REPORT_WAITS`; le pagine lo dicono prima del clic (la riga `BoardState::mag_report_row` sugli Accelerometri). Sopra ogni altra pagina, tranne la Bussola e la schermata di volo, il guscio mostra l'avviso con «Vai alla pagina Bussola». Il riavvio non è bloccato: chiude la sessione `Interrupted`, senza salvare.
- **Armamento con il rapporto in attesa:** il worker rifiuta l'«Accetta» con la scheda armata (`action_gate`; il firmware non lo rifiuta, `Compass::handle_mag_cal_command` su master), e quando la scheda si arma con il rapporto che aspetta manda CANCEL a tutti i calibratori e chiude la sessione `MagOutcome::Armed` (`REPORT_DISCARDED_ARMED`: «Rapporto della bussola scartato: la scheda è stata armata»), detto nella pagina e nell'avviso del guscio, che si chiude con «Chiudi». L'armamento non si ritarda né si blocca.
- **Chiusura dell'app:** con una sessione viva o un rapporto in attesa, `on_shutdown` manda il CANCEL dovuto alla scheda (un tentativo, come lo STOP dei motori).
- **Bussole annullate da noi:** gli avanzamenti di una corsa a cui abbiamo mandato CANCEL si ignorano fino a una corsa chiaramente nuova (`new_run`: tentativo o percentuale che tornano indietro, o WAITING_TO_START dopo un RUNNING). Il costo: la corsa di un altro strumento che parte dopo il nostro CANCEL senza far tornare indietro tentativo o percentuale resta non vista fino alla sua fine, o al nostro avvio, a un collegamento nuovo, al riavvio della scheda o a un'altra scheda. Alla scheda non parte niente per questo.
- **Solo con `--sim`:** "Fai ruotare il veicolo finto", "Rotazione veloce ×10", "Fermalo" e "Fai fallire la prossima (residui alti)".

- [ ] **Passo 1:** test che devono fallire:
  - `conditions_need_a_3d_fix_and_extra3`: fix 2 dà la riga del fix falsa; `MAV1_EXTRA3` 0 dà la riga del flusso falsa, con il valore "MAV1_EXTRA3 = 0";
  - `pace_band`: 25 °/s Slow, 60 Good, 95 Fast;
  - `progress_text`: una maschera con 47 settori, 63 % e tentativo 1 dà "settori coperti 47/80 · 63 % · tentativo 1";
  - `report_rows_show_both_verdicts`: un SUCCESS con la fitness 20 contro la soglia 16 lascia "Accetta" attivo e la riga della fitness con la frase `DISAGREEMENT`;
  - `report_rows_of_the_fake_report`: il rapporto del finto (ofs 62, −48, 35) con la soglia 16 dà tutte le righe "Ok", e la riga dell'offset contiene "85,9 mG".
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** controllo completo: PASS. Poi `--sim`:
  - "Fai ruotare il veicolo finto": la sfera si riempie, la freccia magenta sta fra il cursore e il settore suggerito con la punta verso il cursore (con l'assetto; senza assetto verso il settore), la legenda dice quale dei due si sposta, e il testo nomina l'asse;
  - il rapporto compare con "Accetta e salva"; dopo l'accetta e il riavvio la Panoramica mostra la bussola "Fatta";
  - con "Fai fallire la prossima" due volte compaiono le alternative.
- [ ] **Passo 5:** controllo visivo alle tre misure nei due temi; a 1000×640 la sfera resta almeno 300×300 e la colonna destra va sotto.
- [ ] **Passo 6:** commit `G-Controller: pagina della bussola con sfera, suggerimento e rapporto`.

### Task 21b: guida dei movimenti nella rotazione

Chiesta dal proprietario dopo la prova della pagina («riesci a mettere un qualcosa di interattivo che mi dice che movimenti devo fare? a destra ad esempio»), nella forma «figurino con freccia». Interattiva vuol dire che reagisce a quello che il proprietario fa con il drone: nessun pulsante.

- **Che cosa mostra** (`Running`, a destra della sfera; sotto la sfera se il pannello è più stretto di 300 + 18 + 264 px, `progress::sphere_edge`; sulla pagina intera sta accanto alle due finestre, 1000×640 e 1360×860, provato): il figurino del drone di `drone.rs` all'assetto vero di ATTITUDE (rollio e beccheggio, capovolto compreso) con la freccia del prossimo movimento; una frase corta («Abbassa il muso verso terra», «Gira il drone sul suo fianco destro», «Alza il muso verso il cielo», «Gira il drone sul suo fianco sinistro», «Capovolgilo, pancia in su», «Rimettilo in piano, pancia in giù», «Tienilo così e fai un giro su te stesso», «Giralo piano finché la scheda chiude», «Continua a girare con calma: la scheda sta raccogliendo», «Segui la freccia»); la nota con la bussola seguita (quella di `guide_compass`) e il passo della scheda in parole (nel secondo «la scheda raccoglie di nuovo i campioni»); «Zone coperte k di 6» con le sei zone, spunta e parola; la parola del ritmo con i °/s. Sotto restano l'avanzamento per bussola, il suggerimento, la verità sui 300 campioni e la barra del ritmo.
- **Solo dati veri:** la guida viene dalla maschera della scheda (`completion_mask` della bussola seguita), dal campo misurato di RAW_IMU negli assi del corpo e dall'assetto di ATTITUDE, freschi (`Vehicle::mag_mgauss` e `Vehicle::attitude` scadono con il gruppo). Senza assetto il figurino mostra «—» e la frase dice «— Assetto non disponibile: ATTITUDE non arriva»; senza campo «— Campo magnetico non disponibile: RAW_IMU non arriva»; nessuna animazione finta. Il verso del campo non si suppone mai: vale ovunque sulla Terra. Il modello WMM non è un ingresso della guida.
- **Le zone e il movimento** (`gc_core::calc::mag_guide`, accanto a `geodesic`, puro e provato): gli 80 settori si raggruppano per il semiasse del corpo più vicino al centro, sei zone da 12 (gli 8 sulle diagonali in nessuna); una zona è coperta con almeno 6 dei suoi settori (scelta della procedura). La zona del semiasse `a` si copre con `a` lungo il campo (verso terra nell'emisfero nord: in Italia l'inclinazione è circa 58°, e con 58° un giro su se stessi in una posa attraversa tutti i 12 settori della sua zona e nessun altro). `MagGuide::update(board, roll_pitch, field)` dà la posa (la zona in cui cade adesso il campo misurato negli assi del corpo, con isteresi `POSE_MARGIN` 0,17), il `Movement` (`Pose(zona)`, `Spin`, `Steady`, `Wander`), la zona scelta (`Guide::target_axis` è la direzione obiettivo nel corpo), la freccia `Turn` (la rotazione nel mondo senza rotta che porta il semiasse della zona sul campo, come il figurino) e il verso del campo `Vertical`; senza assetto o campo `NoGuide`. Le parole le sceglie il verso del campo nel mondo: oltre sin 30° verso il basso le frasi del nord, oltre sin 30° verso l'alto quelle della zona opposta (sud), in mezzo «Segui la freccia»; anche le parole della griglia seguono il verso (con il campo quasi orizzontale, o non noto, la parte del drone da portare lungo il campo: Pancia, Muso, Coda, Dorso, fianchi). `Guide::sentence` è la sola fonte della frase.
- **Via d'uscita:** con inclinazione forte (oltre circa 67°) o campioni scartati una zona può non arrivare a 6. Se la zona tenuta non guadagna settori mentre `completion_pct` cresce di `STUCK_PCT` (10 punti, scelta della procedura), è fatta per ora e si passa alla prossima; finite le zone utili «Continua a girare con calma: la scheda sta raccogliendo». L'orologio è l'avanzamento della scheda, non il tempo; la memoria si azzera al cambio di bussola, passo o tentativo.
- **La scheda chiude a 300 campioni, non a sfera piena** (ArduPilot master, task 17), in due passi: la guida non promette e non chiede di coprire tutto. L'avanzamento resta `completion_pct`; le zone sono un aiuto per la persona. Nel secondo passo la scheda sfoltisce i campioni e rifà la maschera: una zona può tornare scoperta, e la nota dice che la scheda raccoglie di nuovo. Sfera, guida e suggerimento seguono la prima bussola della sessione ancora in raccolta (`guide_compass`): finita una, la guida passa alla successiva. Quando la scheda ha finito con tutte la guida si ferma, qualunque zona resti: «Fatto: la scheda ha finito, puoi fermarti», e con la calibrazione riuscita la riga delle zone aggiunge «· alla scheda è bastato» (4 di 6 non è una mancanza).
- **Stabilità:** la zona scelta resta finché è scoperta; cambia quando si copre o quando la posa entra in un'altra zona scoperta (allora «giro su te stesso», zero movimento). Fra le scoperte vince la più vicina alla posa (una faccia accanto prima dell'opposta), poi la più scoperta, poi quella verso cui il campo pende, poi l'ordine fisso. La frase cambia solo quando cambia il movimento. Lo stesso ingresso dà la stessa guida e lo stesso disegno; la memoria (`MagGuide` nella pagina) si azzera quando la fase cambia e uscendo. Il riquadro è di misura fissa (264 × 422 px: figurino 200, frase due righe, nota due righe, zone, ritmo) e le cifre stanno in caselle che cominciano sempre nello stesso punto. La freccia è ferma (niente animazione): il disegno cambia solo con assetto e avanzamenti, che chiedono già il ridisegno.
- **Sfera e suggerimento d'accordo:** il settore `next` della sfera e il testo del suggerimento sono quelli dello scoperto della zona scelta più vicino al campo (`mag_guide::next_section`, `geodesic::hint_to`); senza zona (assetto assente, zone tutte coperte) il mancante più vicino al campo, come prima.
- **Disegno:** `drone::guide_figure::draw_guide_figure` riusa il corpo, la terra e la freccia dell'asse X del drone (`axis_arrow`, la stessa della Panoramica, che non cambia), con un'inquadratura sua che contiene ogni assetto e la sfera dell'arco (raggio 1,5) con la punta.
- **Prove:** nel core zone, soglia, posa, isteresi della posa e della zona, stesso ingresso stessa guida, freccia e settore della sfera; in `drone.rs` l'arco e il figurino dentro il riquadro a ogni assetto con ogni freccia; nella pagina ogni stato della guida (ogni movimento, zone ferme, emisfero sud, campo orizzontale, assetto assente, campo assente, secondo passo, fine, la bussola ancora al lavoro seguita, attesa dell'avvio, il caso peggiore con tre bussole) nelle spazzate e in `every_guide_state_in_every_theme_and_scale` (due finestre, due temi, ogni scala di `testkit::SCALES`), i posti fissi, lo stesso disegno a ogni giro, accanto o sotto la sfera; dall'applicazione intera con il worker vero e il finto che gira (`the_movement_guide_follows_the_fake_until_the_board_is_done`): la frase cambia, le zone si spuntano, al rapporto la guida non c'è più.

### Task 22: Pagina Accelerometri: livello e giroscopi

**File:**
- Crea: `crates/gc-app/src/pages/accelerometri/level.rs`
- Modifica: `crates/gc-app/src/pages/accelerometri.rs`

**Interfacce:**
- Consuma: `trim_preview_deg` (task 5), `AccelRequest::{StartLevel, StartGyro, SetLevelChecked}`, `AccelOutcome::{Level, Gyro}`, i rifiuti `TooSoon` e `TrimPending` del worker (task 11, rivisti dal task 14b: i 5 s valgono dopo un livello e dopo il riavvio, non dopo le sei pose).
- Produce: niente di suo per l'attesa: la pagina mostra il rifiuto del worker, che tiene `LEVEL_AFTER_LEVEL` e `TRIM_AFTER_ACK`.

**Come appare** (spec, Accelerometri › Livello e Giroscopi): il riquadro "Livello e giroscopi, solo se servono", sotto le pose.
- **Livello:**
  - anteprima dal vivo del trim che calcolerà la scheda (rollio e beccheggio da RAW_IMU, con "formula del firmware");
  - la nota "Con INS_TRIM_OPTION = 1 la calibrazione a sei posizioni ricalcola già il trim dalla posa in piano: serve solo se quel piano non era in bolla o se la FC è stata rimontata", con il valore letto di `INS_TRIM_OPTION`;
  - la casella della livella;
  - "Calibra livello", con il rifiuto del worker se c'è ("La scheda rifiuta il livello per 5 s dopo un altro livello e dopo l'accensione: aspetta ancora 3 s"), poi "Fermo" fino all'ACK;
  - l'esito con "Trim OK" della scheda accanto all'anteprima, oppure "Trim rifiutato (oltre 10°)".
- **Giroscopi:**
  - in evidenza se c'è il PreArm "Gyros not calibrated" o "Gyros inconsistent";
  - "Calibra giroscopi", poi "Fermo" fino all'ACK (la scheda intanto non manda le IMU), e l'esito;
  - nessun consiglio su `INS_GYR_CAL` = 0.

- [ ] **Passo 1:** test che devono fallire:
  - `level_shows_the_worker_refusal`: con `TooSoon { wait_ms: 3000 }` fra i rifiuti il pulsante dice quanto manca;
  - `gyro_panel_is_offered_by_prearm`: con "PreArm: Gyros not calibrated" il riquadro dei giroscopi è in evidenza.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** controllo completo: PASS. Poi `--sim`: con il finto inclinato di 1° e −2°, l'anteprima dice 1,00° e −2,00° e "Trim OK" lo conferma; subito dopo un livello il pulsante conta i 5 s (dopo le sei pose solo i 2 s del loro «Trim OK»).
- [ ] **Passo 5:** controllo visivo alle tre misure nei due temi.
- [ ] **Passo 6:** commit `G-Controller: livello e giroscopi nella pagina degli accelerometri`.

### Task 23: Pagina Bussola: verifica dopo il riavvio

> **Stato (03/12/2026): fatto senza il WMM** (il task 8 è bloccato; quello che lo aspetta è elencato nel task 8). Costruito con i soli dati della scheda (`calc::mag_check`, `pages/bussola/verify.rs`): la sezione «Verifica dopo il riavvio» sotto il salvataggio, quando il riavvio è partito dopo l'«Accetta»; tabella solo con collegamento, identità, ritorno della scheda, avvio provato dall'orologio della scheda (`calib_ui::boot_after`, comune con gli Accelerometri) e parametri `Complete`. Righe: i PreArm della scheda sulla bussola (`MagPrearm`, master); per bussola la calibrazione tenuta (`save_check` sui parametri di questo avvio contro il rapporto accettato: offset, diagonale, fuori diagonale, scala, `COMPASS_DEV_ID*`), `COMPASS_USE*` e `COMPASS_ORIENT*` (giudicato solo dove l'«Accetta» la scrive); il campo della bussola 0 contro 185–875 mG; il campo della bussola 1 (SCALED_IMU2) e l'accordo fra le due con i limiti di `Compass::consistent` (90°, 60°, 200 mG), e per la terza una riga «non controllato» (SCALED_IMU3 non chiesto); un verdetto solo per le bussole con `COMPASS_USE*` della priorità letto e diverso da 0, perché la scheda non controlla le altre; l'inclinazione misurata senza esito. Sotto, «Gira lentamente il drone» (`SpinCheck`, 10 % e 6°) e «Cammina dritto» (`HeadingCheck`, 10° ad almeno 1 m/s, con il fix 3D). Nome nel codice: le righe le danno `verdict_rows`, `compass_rows`, `live_rows`, `spin_rows`, `walk_rows`, non `verify_summary`.

**File:**
- Crea: `crates/gc-app/src/pages/bussola/verify.rs`
- Modifica: `crates/gc-app/src/pages/bussola.rs`

**Interfacce:**
- Consuma: `calc::wmm::*` (task 8: `expected_field`, `decimal_year`, `measured_inclination_deg`, `inclination_check`, `arming_field_check`, `magthresh_check`, `SpinCheck`/`SpinStats::checks`, `HeadingCheck`/`heading_check`, `POST_CAL`, `ARMING_FIELD_MGAUSS`, `OutOfModel::text`, `PolarZone::text`), `Vehicle::gps_position`, `Vehicle::attitude` (task 15), `RebootTrack` (task 1).
- Produce: `fn verify_summary(expected: Result<&MagneticField, OutOfModel>, measured_i: Option<f64>, spin: Option<&SpinStats>, heading: Option<f64>) -> Vec<Row>`; senza fix 3D la pagina non chiama il modello e passa le righe «Serve il fix GPS 3D». Il verdetto di ogni riga viene da `Check::verdict` del task 8 (`Advice` è «fuori tolleranza della procedura, da ricontrollare», mai un errore; `Wrong` solo per l'intensità fuori da 185-875 mG), con la riga facoltativa di `magthresh_check` se `ARMING_MAGTHRESH` è letto e diverso da 0.

**Come appare** (spec, Bussola › Dopo la calibrazione):
- **Quando:** la sezione compare dopo l'"Accetta", con `reboot.back` vero e i parametri `Complete`.
- **Righe, ognuna con la fonte:**
  - inclinazione attesa dal WMM2025 alla posizione GPS (fra parentesi "WMM2025 alla posizione GPS"; la posizione non si mostra);
  - inclinazione misurata dal vivo, da RAW_IMU con rollio e beccheggio di ATTITUDE, e |ΔI| contro 3°;
  - |B| misurato e |B| del WMM, con la nota "coincidono quasi per costruzione: `scale_factor` porta il raggio all'intensità attesa, quindi non è un controllo";
  - |B| contro 185-875 mG (limite dell'armamento, `arming_field_check`).
- **Aggiunge anche alla rotazione guidata** della pagina Bussola (task 21), sotto il testo di `hint` e solo con il fix 3D, la riga "La linea del campo scende verso nord di 61,2° sotto l'orizzonte (WMM2025 alla posizione GPS)", con `expected_field(…)?.inclination_deg` (verso nord con l'inclinazione positiva, verso sud con quella negativa); senza fix o fuori dal modello la riga non c'è (assente, non «—»): il motivo lo dicono le righe della verifica. **Fatto** (03/12, ramo `g-cal-guida`): `progress::field_line`, «(modello WMM2025 (NOAA) alla posizione GPS e alla data del PC)», con la zona polare se c'è.
- **"Gira lentamente il drone":** raccoglie `SpinCheck` finché si preme "Fine", e mostra la dispersione di |B| e dell'inclinazione contro 10 % e 6°.
- **"Cammina dritto":** `HeadingCheck` con `yaw` di ATTITUDE e `cog` di GPS_RAW_INT (solo a ≥ 1 m/s, con il numero di campioni), e l'errore medio contro 10°.
- **Tolleranze:** ogni soglia porta "tolleranza della procedura".
- **Senza fix 3D:** le righe del WMM dicono "Serve il fix GPS 3D" e restano "—".
- **Fatto** (03/12, ramo `g-cal-guida`, dopo l'unione del task 8): nella tabella «Intensità del modello» accanto al «Campo della bussola 0» (senza esito, con la nota su `scale_factor`), «Inclinazione attesa» e «Differenza d'inclinazione» (misurata meno attesa, con segno, |ΔI| ≤ 3°: oltre è «Oltre», ambra, mai rosso) accanto a «Inclinazione misurata». Fonte «modello WMM2025 (NOAA) alla posizione GPS e alla data del PC»: la data è quella del PC, letta al confine della pagina (`MagSnapshot::read`) e passata alle funzioni pure, perché la scheda non manda la sua in un messaggio che G-Controller legge. Fuori dal 2025,0–2030,0 la riga dice «modello scaduto» (o «prima del 2025,0») in parole. Le verifiche senza modello restano in `calc::mag_check`; `calc::wmm` tiene il modello, `inclination_check` e `magthresh_check` (la riga di `ARMING_MAGTHRESH` resta fuori: la scheda giudica con le sue tabelle, e non è chiesta qui).

- [ ] **Passo 1:** test che devono fallire:
  - `summary_rows`: con l'atteso a 61,2° e il misurato a 62,5°, |ΔI| 1,3° è Ok; con 64,5° non lo è;
  - `no_fix_no_wmm`: senza `gps_position` le righe del WMM valgono "—" e non hanno esito;
  - `position_is_never_printed`: nessun testo prodotto da `verify_summary` contiene le cifre di latitudine o longitudine della posizione data.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** controllo completo: PASS. Poi `--sim`: dopo accetta e riavvio, l'inclinazione misurata del finto (60°) e l'attesa del WMM alla sua posizione stanno entro 3°; il giro lento con "Fai ruotare il veicolo finto" dà le dispersioni.
- [ ] **Passo 5:** controllo visivo alle tre misure nei due temi.
- [ ] **Passo 6:** commit `G-Controller: verifica della bussola contro il WMM2025`.

### Task 24: Pagina ESC e motori: prova motori

**File:**
- Modifica: `crates/gc-app/src/pages/motori.rs`
- Crea: `crates/gc-app/src/pages/motori/test.rs`, `motori/safety.rs`

**Interfacce:**
- Consuma: `calib_ui::*` (task 4), `quad::{draw_quad, needed_height, reserved_height, QuadOutcome, QuadScene, LiveOutputs, OutputMode, LetterOutput, active_letters, pwm_threshold, RAW_OUTPUTS, MIN_SIZE}` (task 13), `calc::motors::*` (task 9), `CalRequest::{Motor, PropsRemoved}`, `MotorView`, `MotorPhase`, `Vehicle::servo_at` (task 18).
- **Quad X (dalla revisione del task 13):**
  - la scena riceve la mappa così come la dà `quad_map(..)` (`&Result<QuadMap, MapError>`, mai scartata);
  - `MOT_PWM_MIN` e `MOT_PWM_MAX` come letti;
  - `mode: OutputMode::MotorTest`;
  - le uscite come `LiveOutputs::Received { values, age }`, con `age` calcolata dalla pagina da `Vehicle::servo_at` (l'istante di arrivo, task 18); `LiveOutputs::Missing` senza messaggio. Oltre `OUTPUTS_MAX_AGE` il disegno non dà nessuna uscita comandata;
  - **altezza:** la pagina riserva al disegno `reserved_height(.., OutputMode::MotorTest, ..)` per la sua larghezza, mai meno di `MIN_SIZE`, prima che una prova possa partire. È l'altezza del caso peggiore del modo: così il disegno non passa a «Spazio insufficiente per il disegno dei motori.» nel momento in cui un'uscita diventa comandata. Se la finestra non può darla, i comandi di avvio ("Avvia sequenza", i "Tieni premuto") restano spenti con la frase «Finestra troppo piccola per il disegno dei motori: ingrandiscila». Un motore che gira non coincide mai con un disegno sostituito da una frase;
  - `draw_quad` restituisce `QuadOutcome`: con `Insufficient` o `TooSmall` i comandi di avvio sono spenti con la stessa frase;
  - **trasferimenti:** durante un trasferimento di parametri, missione o FTP, ArduPilot rallenta i flussi (`get_reschedule_interval_ms`: ×4 per ciascuno, più `stream_slowdown_ms` con una radio piena). L'avviso «Uscite non aggiornate» è quindi atteso, ed è il messaggio vero. La pagina tiene spenti i comandi di avvio durante un trasferimento, con il motivo;
  - `letter_rows` distingue `LetterOutput::NotVisible` da `Idle`.
- **Debito da chiudere qui:** togliere `cfg_attr(not(test), expect(dead_code, …))` da `mod quad` in `main.rs` e da `Icon::Pulse` in `widgets.rs`, che da qui sono usati.
- Produce:
  - `pub struct Motori`, la `Page` con id `esc` e due schede (`widgets::segmented`): "Prova motori" e "Calibrazione ESC" (task 25);
  - `fn stop_trigger(displayed: bool, focused: bool, key: Option<egui::Key>, two_beeps_step: bool) -> StopTrigger`, con `enum StopTrigger { None, Stop, TwoBeeps }`;
  - `fn letter_rows(view: &MotorView, map: &QuadMap, spin_answers: &[Option<bool>; 4]) -> Vec<Row>`.

**Come appare** (spec, Prova motori › Pagina e sicurezza):
- **STOP:** `stop_button` in cima alla colonna destra, o in cima alla pagina in colonna unica, sempre visibile; `live` mentre una fase è attiva. Manda `MotorRequest::Stop`, cioè `stop_command()` del task 9, mai un disarmo: un DISARM non ferma la prova, e chiudere la pagina o perdere il collegamento non può fermare una prova già partita (solo il timeout T la chiude), per questo la durata si mostra prima di partire.
- **Comandi:**
  - "Ho tolto le eliche";
  - gas con un cursore da 5 a 20 % (passo 1 %, di default 10 %; "scelta della procedura");
  - T con i segmenti 1, 2 e 3 s (di default `SEQUENCE_SECONDS_DEFAULT`, 2 s);
  - "Avvia sequenza", spento con il motivo, con accanto la durata totale della sequenza (la fine dell'ultimo motore di `sequence_schedule`: 11 s con T = 2, 16,5 s con T = 3) mostrata prima di partire e la nota "Durante la prova il firmware spegne i failsafe del gas e della GCS: se G-Controller si chiude o il collegamento cade, la sequenza finisce da sola dopo 11 s" (con la durata calcolata);
  - con un motore senza uscita o su più uscite (`QuadMap::start_outputs`), "Avvia sequenza", i quattro "Tieni premuto" e i comandi degli ESC sono spenti con la frase di `StartError` ("Il motore B non ha un'uscita: nessun SERVOn_FUNCTION vale 36."), mentre il Quad X si disegna con "senza uscita" o con le uscite;
  - quattro pulsanti "Tieni premuto per far girare A / B / C / D": `Hold` mentre il puntatore è premuto, `Release` al rilascio.
- **Disegno:** il Quad X con le uscite dal vivo, la lettera in corso con l'anello magenta e il conto alla rovescia da `sequence_schedule`, con la nota "tempi calcolati: servono solo per il conto alla rovescia".
- **Modo PWM:** se la sequenza va in modo PWM (decisione 7), la riga "Parametri RC non validi per la percentuale (RC3_MIN 1350 > 1300): la prova usa il modo PWM con 1100 µs; li accorda la pagina del joypad".
- **Durante la prova:**
  - la fascia rossa "Prova motori – ARMATO" (icona lucchetto) se l'heartbeat dice armato;
  - gli STATUSTEXT "Motor Test: …", "starting motor test" e "finished motor test" riportati testualmente;
  - per la lettera che gira, "Il motore B gira in senso orario (CW), visto dall'alto?" con "Sì" e "No" (osservazione dell'operatore). Su "No": "Scambia due dei tre fili del motore: su BLHeli senza DShot il verso non si inverte da software".
- **Riepilogo per lettera** (`letter_rows`): uscita attesa, uscita vista, µs, verso e nota. Un'uscita diversa dall'attesa dice "Errore di cablaggio o di SERVOn_FUNCTION".
- **Stop automatici:**
  - in `ui`, che gira solo con la pagina a schermo, `KeepAlive` a ogni frame mentre una fase è attiva;
  - in `ui`, `stop_trigger` con il fuoco della finestra e il tasto premuto: con `Stop` si manda `MotorRequest::Stop`;
  - `on_leave` restituisce `Stop`; il guscio lo manda e subito dopo `PropsRemoved(false)`;
  - nessun pulsante della pagina tiene il fuoco da tastiera, così Spazio non attiva altro.
- **Arresto in corso:** con `Stopping`, accanto allo STOP, «Arresto richiesto, in attesa della conferma della scheda», finché l'heartbeat non dice disarmato o la scheda non risponde con un rifiuto.
- **Collegamento perso:** con `Stopped(LinkLost)`, "Collegamento perso: i comandi brevi si fermano da soli entro 2 s; la sequenza già partita finisce da sola fra 9 s" (da `remaining_after_loss`).

- [ ] **Passo 1:** test che devono fallire:
  - `leaving_losing_focus_or_any_key_stops` (punto di attenzione 3):
    - `stop_trigger(false, true, None, false) == Stop`;
    - `stop_trigger(true, false, None, false) == Stop`;
    - `stop_trigger(true, true, Some(Key::A), false) == Stop` e `stop_trigger(true, true, Some(Key::Space), false) == Stop`;
    - `stop_trigger(true, true, Some(Key::Space), true) == TwoBeeps`, ma `Some(Key::Escape)` dà `Stop`;
    - `stop_trigger(true, true, None, false) == None`;
  - `letter_rows_flag_a_wiring_error`: con B vista sull'uscita 2, la riga di B dice "Errore di cablaggio o di SERVOn_FUNCTION".
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** controllo completo: PASS. Poi `--sim`:
  - eliche e "Avvia sequenza": le uscite 1, 4, 2 e 3 si accendono a 1100 nell'ordine, con le domande sul verso;
  - un tasto qualsiasi a metà sequenza ferma tutto;
  - cambiare pagina, o passare a un'altra finestra, ferma tutto;
  - "Tieni premuto" su C accende l'uscita 2 solo finché è premuto.
- [ ] **Passo 5:** controllo visivo alle tre misure nei due temi; lo STOP resta visibile senza scorrere anche a 1000×640. Poi la misura dell'area vera che la pagina dà al Quad X a 1360×860, 1000×860 e 1000×640, confrontata con `reserved_height` dei due modi, al 100 % e al 200 %. A 1000×640 le prove devono poter partire in ogni stato. Il risultato si scrive nel rapporto del task, e se le aree sono diverse dalle stime si aggiorna `PAGE_AREAS` nei test di `quad.rs`.

  Il margine misurato dal task 13, con 250 px di altezza: la riserva della calibrazione degli ESC ci sta fino a 687 px di larghezza (a 692 sono 5 px), quella della prova motori fino a 417 px.

  Se l'area vera è più piccola della riserva di un modo, e `the_reserve_fits_the_page_areas` cade, la strada è questa, in ordine:
  1. la pagina dà al disegno almeno la riserva del modo: a 1000×640 la colonna unica lo deve permettere, per esempio stringendo margini o pannelli intorno;
  2. altrimenti si riduce il caso peggiore del task 13 senza togliere informazione. Per esempio si toglie `ESC_NOTE` («(calibrazione degli ESC)») dalle righe delle etichette, perché la legenda degli ESC (`MEANING_ESC`) lo dice già, e si aggiornano DESIGN.md e il task 25. Mai testo sotto le misure leggibili di DESIGN.md, mai testo accorciato;
  3. altrimenti decide il coordinatore.
- [ ] **Passo 6:** commit `G-Controller: prova motori in sequenza seguita sulle uscite`.

### Task 25: Pagina ESC e motori: calibrazione degli ESC

**File:**
- Crea: `crates/gc-app/src/pages/motori/esc.rs`, `motori/sounds.rs`
- Modifica: `crates/gc-app/src/pages/motori.rs`, `crates/gc-app/src/pages/mod.rs` (`PageCx::esc`), `crates/gc-app/src/app.rs` (registro letto all'avvio con `esc_register::load(path)`; `path` è `%APPDATA%\G-Controller\calibrazioni\esc.json`, scelto da gc-app come `pilot::config::default_dir` fa per il joypad e passato a gc-core; senza `APPDATA` il registro è «non disponibile», con il motivo; nessuna chiave di eframe)

**Interfacce:**
- Consuma: `EscRecord`, `EscRecord::from_params`, `esc_need`, `spin_arm_pwm`, `calib::esc_register::{EscRegister, RegisterError, load, append}` (task 9), `MotorRequest::{EscMax, EscTwoBeeps, Ramp, Spinning, Stop}` (task 18), `Command::SetParam` e `CalRequest::Reboot` (base e task 1), `stop_trigger` (task 24).
- Produce:
  - `PageCx::esc: &'a mut EscStore`, con `pub struct EscStore { path: Option<PathBuf>, state: Result<EscRegister, RegisterError> }`, `fn need(&self, board: Result<&str, NoBoard>, simulated: bool, params) -> (NeedView, Option<String>)` (dalla revisione 2: l'ultima voce della scheda con `esc_need` e la sua data, o perché le calibrazioni passate non si leggono: simulatore, registro rifiutato o non disponibile, scheda non confermata o senza UID) e `fn append(&mut self, record: EscRecord) -> Result<(), RegisterError>` (chiama `esc_register::append` e tiene il registro che ne torna); `fn board_of(s: &Shared) -> Result<String, NoBoard>`;
  - `enum EscStep { Need, Safety, Protocol, Max, Beeps, Outcome, Verify, Protect }` (otto passi dalla revisione 2), con `fn esc_step(view: &MotorView, local: &EscLocal) -> EscStep`;
  - `const SOUNDS: [&str; 4] = ["Due bip", "Bip lungo", "Tre bip", "1 2 3"]` e `fn next_sound(heard: &[bool; 4]) -> Option<usize>`.

**Le due schede** (dalla revisione del task 24): `Motori` ha due schede, «Prova motori» (il corpo del task 24) e «Calibrazione ESC» (questo task), scelte con un segmentato (`widgets::segmented`) in cima al corpo, fuori dallo scorrimento, sopra la parte che scorre e mai nella barra dello STOP in fondo alla pagina (lo STOP resta ancorato al fondo, nello stesso rettangolo, e nessun altro controllo va al suo posto). Il segmentato è spento, con il motivo in parole, mentre qualcosa può girare (`safety::live`) o un avvio aspetta: cambiare scheda con un motore comandato non deve succedere. La riga del segmentato toglie circa 40 px all'altezza visibile del corpo: il task 25 rifà le misure del passo 5 del task 24 (`PAGE_AREAS`, a 1000×640 e 1360×860, con la barra dello STOP e con gli avvisi del guscio sopra) e `the_reserve_fits_the_page_areas` le usa; se la riserva non ci sta più, vale il passo 5 del task 24.

**Come appare** (spec, Calibrazione con la prova motori in modo PWM; decisione 20). Mappa fissa dei passi, "Passo k di 8" (i passi 5 e 6 uniti dalla revisione 2):
1. **Serve davvero?** Si propone solo se `esc_need` dà `NoRecord` o `Changed` (con le differenze), oppure se l'operatore dichiara "Ho un ESC nuovo, riprogrammato o azzerato". Altrimenti: "La calibrazione resta negli ESC (verificato il 01/12): non serve rifarla". Con `Unread` la riga dice «Parametri non letti: …» e non dice né «serve» né «non serve». Con il registro rifiutato (`RegisterError`) la riga riporta il motivo e il file resta com'è: non vale come `NoRecord`. Il registro è per scheda: senza l'identità confermata della scheda, con una scheda senza UID o con il simulatore la riga dice «Calibrazioni passate non lette: …», mai «non serve», e «Calibra lo stesso» lascia proseguire.
2. **Sicurezza:** "Ho tolto le eliche", "Gli ESC sono spenti" e "Nessuno è vicino" (osservazioni dell'operatore), con la nota "G-Controller non può accorgersi dell'accensione degli ESC: il sensore di corrente non vede il ramo degli ESC".
3. **Protocollo:** `MOT_PWM_TYPE` = 2 e `RC_SPEED` = 1600 (consigliati del profilo), altrimenti "Calibra con lo stesso protocollo con cui voli: imposta prima MOT_PWM_TYPE e RC_SPEED". Si mostrano `MOT_PWM_MIN` e `MOT_PWM_MAX`, "che gli ESC impareranno".
4. **"Porta le uscite al massimo":** `EscMax` (vuole `MOT_SAFE_DISARM` a 0: altrimenti il rifiuto `EscSafeDisarm`, o «Parametri non letti» se non è letto). Le uscite salgono una lettera alla volta (`EscMax { letter, .. }`), e una lettera non vista al massimo ferma tutto (`Stopped(EscNotRaised)`). Si prosegue solo con le uscite 1-4 a `MOT_PWM_MAX` in SERVO_OUTPUT_RAW, mostrate sul Quad X con `mode: OutputMode::EscCalibration`. Il disegno dice allora, per ogni motore:
   - "Uscita al massimo: 2000 µs (calibrazione degli ESC)" a `MOT_PWM_MAX`;
   - "Uscita sopra il massimo: … (calibrazione degli ESC)" oltre `MOT_PWM_MAX`;
   - "Uscita sopra il minimo: … (calibrazione degli ESC)" sotto `MOT_PWM_MAX`;
   - mai "In prova": gli ESC possono essere spenti, e un'uscita comandata non è un motore che gira.

   Il resto come nel task 24: mappa da `quad_map(..)` ed età delle uscite. L'altezza riservata è `reserved_height(.., OutputMode::EscCalibration, ..)`, prima che `EscMax` possa partire. "Porta le uscite al massimo" resta spento con «Finestra troppo piccola per il disegno dei motori: ingrandiscila» in due casi:
   - la finestra non dà l'altezza riservata;
   - `draw_quad` restituisce `QuadOutcome::Insufficient` o `QuadOutcome::TooSmall`.

   Nella verifica (passo 8, rampa) il modo torna `MotorTest`, con la sua altezza riservata. Il task 13 prova che nelle aree stimate delle due finestre (692×250 a 1000×640, 604×360 a 1360×860) la riserva sta in tutti e due i modi (`the_reserve_fits_the_page_areas`); il task 24 misura le aree vere (passo 5).

   **Da confermare al banco:** se SERVO_OUTPUT_RAW continua ad arrivare, a 10 Hz, mentre le uscite sono tenute al massimo per la calibrazione degli ESC. Finché non è confermato vale il comportamento sicuro: se durante `EscMax` le uscite diventano vecchie (il disegno dice «Uscite non aggiornate»), il passo non dice di collegare l'alimentazione degli ESC, e il core non rinnova il massimo: al rinnovo manda lo STOP (`Stopped(EscNotAtMax)`). Al banco si conferma o si cambia.
5. **Batteria e due bip** (revisione 2 del task 25: la discesa la dà l'operatore ai due bip): con le quattro uscite al massimo e aggiornate, "Collega adesso la batteria degli ESC e ascolta. Ai due bip premi subito «Ho sentito i due bip» o la barra spaziatrice" (`EscTwoBeeps`): la discesa parte subito, dal clic, che il pulsante grande prende al primo colpo (solo la guardia del suo posto). Compare la striscia "Cosa sentirai", con i due bip come "il prossimo" in magenta. Nessun conto dal clic e nessuna discesa automatica; resta "STOP automatico fra" dal worker (`ESC_MAX_HOLD`). Chi preme tardi o non preme: "un ESC può essere entrato in programmazione: premi STOP, stacca la batteria degli ESC e rifai; con le uscite al minimo nessun valore si salva e nessun motore gira".
6. **Esito:** bip lungo, tre bip e "1 2 3", ognuno con "Sentito" o "Non sentito" (osservazione dell'operatore). La discesa del passo 5 è già lo STOP: la fase finisce `Stopped(EscAtMin)`, oppure `Stopped(EscMinNotSeen)`, e allora la pagina dice che le uscite al minimo non si sono viste in SERVO_OUTPUT_RAW. Con "1 2 3 1 2 3" ("l'ESC è in programmazione") l'unica istruzione è "Stacca l'alimentazione degli ESC". Con tutti i suoni sentiti si costruisce `EscRecord::from_params(parametri, data locale di oggi AAAA-MM-GG, scheda)` e si aggiunge con `esc_register::append`; senza la scheda confermata non si registra, con il motivo. Se la voce non si costruisce o la scrittura fallisce: «Calibrazione riuscita ma non registrata: <motivo>», e il pezzo non diventa «Fatto».
7. **Verifica:** per ogni lettera la rampa (`Ramp`) e il pulsante "Gira" (`Spinning`). Il PWM di partenza letto si confronta, come informazione, con `MOT_SPIN_ARM` in µs. Poi la domanda "Partono insieme e girano alla stessa velocità?" (osservazione dell'operatore).
8. **Protezione:** "Imposta ESC_CALIBRATION = 9" (scrittura normale dei parametri, con rilettura), con la spiegazione dal firmware.

**Ripiego con `ESC_CALIBRATION` = 3: non costruito** (revisione del task 25). Dopo il riavvio la scheda resta cieca nel ciclo bloccante di `esc_calibration_auto` fino allo spegnimento (master non ne esce; il watchdog di systemd non è verificato), con il massimo fisso di 5 s che non si può fermare dalla pagina: nessuno STOP, nessuna uscita vista. La pagina offre solo la calibrazione con la prova motori in modo PWM; la procedura del ripiego resta descritta in `Calibrazione_ESC.md` per chi la fa a mano.

- [ ] **Passo 1:** test che devono fallire:
  - `steps_follow_the_view`:
    - `EscMax { at_max: false }` dà `Max`;
    - `at_max: true` dà `Beeps`;
    - `EscMin` dà `Outcome`;
  - `next_sound_in_emax_order`: con niente sentito, `Some(0)`; con [vero, falso, falso, falso], `Some(1)`; con tutti, `None`;
  - `need_says_when_not_needed`: con un registro uguale ai parametri il passo 1 dice "non serve rifarla" e non propone di proseguire, salvo "ESC nuovo";
  - `record_saved_after_all_sounds`: dopo i quattro "Sentito", in una cartella temporanea, `esc_register::load(path)` dà `latest_for(scheda)` con `MOT_PWM_TYPE` 2 e la data del giorno;
  - `refused_register_is_shown_and_kept`: con un file guasto il passo 1 riporta il motivo e il file resta byte per byte.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa.
- [ ] **Passo 4:** controllo completo: PASS. Poi `--sim`:
  - gli otto passi fino a "Imposta ESC_CALIBRATION = 9";
  - nel passo 5, senza toccare niente, nessuna discesa: lo STOP a `ESC_MAX_HOLD`; con Spazio la discesa parte subito; con Esc tutto si ferma;
- [ ] **Passo 5:** controllo visivo alle tre misure nei due temi.
- [ ] **Passo 6:** commit `G-Controller: calibrazione degli ESC con la prova motori in modo PWM`.

### Task 26: Registro degli ESC nella Panoramica e documenti allineati

**File:**
- Modifica: `crates/gc-core/src/checks.rs`, `crates/gc-core/tests/checks.rs`, `crates/gc-app/src/app.rs`, `crates/gc-app/src/pages/panoramica.rs`
- Modifica: `Docs/Analisi_G-Controller.md` (§4 pezzi 2, 3 e ESC; §9), `Docs/Calibrazione_Bussola_Accelerometri.md` e `Docs/Calibrazione_ESC.md` (dove le decisioni di questo piano precisano la spec), `DESIGN.md` (solo se il costruito si è discostato dal task 4)

**Interfacce:**
- Consuma: `EscRecord`, `esc_need`, `EscRegister::latest` (task 9), `PageCx::esc` (task 25).
- Produce: `pub fn evaluate(p: &Profile, params: &dyn ParamLookup, pilot: &PilotFacts, esc: EscRegisterFact<'_>) -> Vec<PieceReport>` (`pilot` dal task 17 del Piano_Joypad, che ha tolto `v: &Vehicle`). `EscRegisterFact` (costruito, al posto del `Result<Option<&EscRecord>, &RegisterError>` del progetto, che non sapeva dire «non letto») ha tre casi: `Latest(Option<&EscRecord>)`, l'ultima voce della scheda collegata (`EscStore::fact`; le voci di un'altra scheda e quelle senza scheda non contano); `Refused(&RegisterError)`, il registro rifiutato o non disponibile, che non vale come «nessuna calibrazione»; `NotRead(&'static str)`, le calibrazioni passate non lette (simulatore, scheda non confermata o senza UID), con la frase che lo dice. `NotRead` e `Refused` danno «In dubbio», mai «Da fare» né «Fatto».

**Regole da fissare:**
- **Pezzo `esc`** (prima sempre Todo):
  - Done se `esc_need` dà `UpToDate`;
  - Partial se dà `Changed`, con il dettaglio "MOT_PWM_TYPE da 0 a 2: ricalibra";
  - Todo senza registro: "Nessuna calibrazione degli ESC registrata da G-Controller";
  - con `Unread`, né Done né Partial: «Parametri degli ESC non letti: …»; con il registro rifiutato, «Registro degli ESC non leggibile: <motivo>», diverso da «Nessuna calibrazione registrata».
- **Documenti:**
  - in Calibrazione_Bussola_Accelerometri.md, `SR0_EXTRA3` diventa `MAV1_EXTRA3 (SR0_EXTRA3 sui firmware vecchi)`;
  - la maschera per priorità (decisione 3), le tolleranze delle verifiche (decisione 14) e i numeri della sicurezza dei motori (decisione 6) si scrivono come scelte della procedura;
  - in Analisi §4 i pezzi costruiti rimandano a questo piano.

- [ ] **Passo 1:** test che devono fallire, in `tests/checks.rs`:
  - `esc_piece_follows_the_record`: `Latest(None)` dà Todo con quel dettaglio; un registro uguale ai `bench_params` dà Done; un registro con `MOT_PWM_TYPE` 0 sui `bench_params` dà Partial, con un dettaglio che contiene "MOT_PWM_TYPE da 0 a 2"; un registro con `RC_SPEED` non letto dà «Parametri degli ESC non letti: RC_SPEED», né Done né Partial;
  - `refused_register_is_not_no_record`: con `Refused(&RegisterError::Corrupt(…))` il dettaglio è «Registro degli ESC non leggibile: …»;
  - gli altri test di `evaluate` passano `Latest(None)`; `unread_register_says_so_and_is_no_verdict` (`NotRead`) e, in `gc-app`, `the_overview_fact_follows_board_and_simulator` (`EscStore::fact`: scheda giusta, un'altra scheda, simulatore, senza identità, senza UID, registro rifiutato).
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa; il guscio passa `EscStore::fact` a `evaluate` (con `EscStore::board_of(s)` preso nel blocco dei dati condivisi e il fatto chiesto fuori).
- [ ] **Passo 4:** controllo completo: PASS, con le spazzate di `pages::panoramica` (ogni scala di `testkit::SCALES`, le due dimensioni, i due temi) con il pezzo ESC in ognuno dei suoi stati. Con `--sim` il pezzo ESC dice «Calibrazioni passate non lette: …» e resta «In dubbio»: il simulatore non legge e non scrive il registro degli ESC veri (decisione del task 25), quindi «Fatto» dopo la calibrazione e dopo il riavvio dell'app (file riletto con `load`) si vede solo con la scheda vera, ed è una voce del task 27.
- [ ] **Passo 5:** rileggi i documenti modificati contro il codice: nessun valore diverso, nessun rimando rotto.
- [ ] **Passo 6:** commit `G-Controller: pezzo ESC dalla calibrazione registrata e documenti allineati`.

### Task 27: Verifica al banco

**File:**
- Modifica: `Docs/Verifica_al_banco_calibrazioni.md` (la lista del proprietario, scritta dal task 26: con gli esiti e la data), `Docs/Calibrazione_Bussola_Accelerometri.md` e `Docs/Calibrazione_ESC.md` (sezioni "Da verificare al banco", con gli esiti e la data), `Docs/Analisi_G-Controller.md` §9; le tolleranze in `calc/pose.rs`, `calc/accel_check.rs`, `calc/wmm.rs` e `calib/motors.rs` solo se il banco le smentisce, con i loro test.

Questa verifica la fa l'utente al banco e all'aperto, **sempre senza eliche**, con la FC collegata via UDP 14550. L'agente prepara la lista, guida, e scrive gli esiti.
- [ ] **Passo 1:** `cargo build --release -p gc-app` e avvio senza argomenti: collegato, parametri letti, pagine 2, 3 ed ESC aperte.
- [ ] **Passo 2:** accelerometri:
  - calibrazione completa da G-Controller (`accel_cal.py` non era mai stato provato sul drone);
  - i vettori di ogni posa letti contro la tabella, inclinando il drone, con `AHRS_ORIENTATION` 4;
  - SCALED_IMU2 porta l'IMU 2 con la sua temperatura;
  - le frequenze effettive di RAW_IMU e SCALED_IMU2;
  - le tolleranze non bloccano un sensore non calibrato: annota angoli e dispersioni viste;
  - nessun riavvio del watchdog durante la sessione;
  - livello, giroscopi e verifica dopo il riavvio, con i valori;
  - una calibrazione con la posa sbagliata di proposito, per vedere il rifiuto.
- [ ] **Passo 3:** bussola, all'aperto:
  - la maschera 1 dalle priorità;
  - la IST8310 interna o esterna (`COMPASS_EXTERNAL`, bus del `DEV_ID`);
  - MAG_CAL_PROGRESS e MAG_CAL_REPORT arrivano con l'intervallo chiesto e con `MAV1_EXTRA3`;
  - `xmag` di RAW_IMU grezzo o corretto (prima e dopo l'"Accetta");
  - la sfera contro la realtà, ruotando un asse solo;
  - i valori di `COMPASS_MIN/MAX_SCALE_FACTOR`;
  - verifica dopo il riavvio: ΔI, dispersioni nel giro lento, prua camminando, con i valori, per tarare le tolleranze della decisione 14.
- [ ] **Passo 4:** prova motori:
  - la sequenza al 10 % con T = 3 (uscite 1, 4, 2, 3 a 1100);
  - lo STOP a metà sequenza (gas 0, timeout 0, nessun motore) ferma subito;
  - G-Controller chiuso a metà sequenza: la sequenza finisce entro 16,5 s;
  - chiuso durante "Tieni premuto": il motore si ferma entro 2 s;
  - la finestra che perde il fuoco ferma i motori.
- [ ] **Passo 5:** calibrazione degli ESC:
  - le uscite 1-4 salgono a `MOT_PWM_MAX` una lettera alla volta e restano lì insieme; lo STOP le porta a `MOT_PWM_MIN` insieme;
  - il modo PWM accetta `MOT_PWM_MAX`;
  - i tempi veri degli EMAX dal collegamento: due bip circa 2 s dopo, programmazione circa 2 s dopo i bip con il massimo tenuto; che cosa fa un EMAX con il minimo prima dei bip; che con il minimo dopo l'ingresso in programmazione nulla si salvi; il tetto di 30 s del massimo (`ESC_MAX_HOLD`) basta per collegare;
  - che cosa vedono gli ESC da disarmati (`MOT_SAFE_DISARM`);
  - per il ripiego `ESC_CALIBRATION` = 3, solo per chi lo fa a mano: arriva lo STATUSTEXT? La frequenza di 50 Hz sul PCA9685 (con un analizzatore logico) e la chiusura dopo circa 20 s.
- [ ] **Passo 6:** scrivi gli esiti nei documenti; correggi le tolleranze smentite, con i loro test; controllo completo: PASS.
- [ ] **Passo 7:** commit `G-Controller: verifica delle calibrazioni assistite sulla scheda`.
