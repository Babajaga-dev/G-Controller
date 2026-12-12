# G-Controller: analisi

Che cos'è G-Controller, che cosa fa e come è fatto, allineato al software della 0.4.8. Il disegno dell'interfaccia è in `DESIGN.md`, il prodotto in `PRODUCT.md`; le specifiche delle parti più delicate sono in [Joypad_Sicurezza.md](Joypad_Sicurezza.md), [Schermata_di_volo.md](Schermata_di_volo.md), [Calibrazione_Bussola_Accelerometri.md](Calibrazione_Bussola_Accelerometri.md) e [Calibrazione_ESC.md](Calibrazione_ESC.md). I piani `Piano_*.md` sono il registro dello sviluppo: il codice ne cita decisioni e task.

Fonti sulla scheda: `Tools/rpi_check/` (script pymavlink), `Tools/rpi_check/baseline/params_2026-11-18.txt`, `Docs/Report_Prove_FC_RPi3.md`, `Docs/Piano_Prove_FC_RPi3.md` §8-§11, `Docs/Analisi_Telaio_F450.md` §2bis.

---

## 1. Che cos'è

Una ground station in Rust per la FC_RPi3 / SeaController (ArduCopter V4.8.0-dev, F450 Quad X), al posto di Mission Planner per configurare, calibrare e pilotare con il joypad. Mostra solo le pagine e i parametri di questa scheda, sa che cosa c'è a bordo e quali valori sono stati decisi (profilo `profile/seacontroller.toml`), e dice in ogni momento che cosa manca prima del volo. Gli script Python restano per il lavoro al banco.

Fuori da G-Controller: installazione del firmware (`seacontroller-install.sh` sul Pi), missioni, log, hardware facoltativo che la scheda non ha (OSD, CAN, sonar, gimbal, sensore d'aria), altri veicoli e geometrie.

## 2. La scheda

| Voce | Valore | In G-Controller |
|---|---|---|
| Firmware | ArduCopter V4.8.0-dev su Linux (board SeaController): ha `MAV_SYSID` / `MAV_GCS_SYSID`, a 32 bit (letto su master, la scheda ha la 4.8.0-dev) | Metadati dei parametri presi dalla stessa versione di ArduCopter |
| Parametri | circa 1000 | Lista completa con ricerca; scaricamento iniziale di qualche secondo |
| Collegamenti | TCP 5760 (**un solo client**) e UDP 14550 in broadcast, scheda su 192.168.100.204 | Default **UDP 14550**: così convive con Mission Planner e con gli script, che usano TCP |
| ID MAVLink | Gli script usano `source_system 250`; `MAV_GCS_SYSID 255` sulla scheda | La GCS usa 255 (come Mission Planner), configurabile |
| Sensori | IMU ICM-45686 + LSM6DSV16X, baro BMP581 (primario) + MS5611, bussola IST8310 di bordo, GNSS NEO-M9N su SPI a 10 Hz | Pagina Stato con un indicatore per ogni sensore atteso |
| Uscite | PCA9685, OneShot125 (`MOT_PWM_TYPE 2`), `RC_SPEED 1600`, nessun servo | Pagina motori senza la parte servo |
| Batteria | ADS1115 + INA169 (`BATT_MONITOR 4`), LiPo 3S 5000 mAh | Pagina batteria con i valori 3S del §2bis come riferimento |
| Telaio | F450 Quad X (`FRAME_CLASS 1`, `FRAME_TYPE 1`), MT2213 935KV, eliche 1045 | Solo Quad X; niente altre geometrie |
| Ingresso RC | Nessuna ricevente: un joypad Bluetooth genera i canali virtuali (decisione del 01/12/2026) | Pagina joypad al posto della radio, vedi [Joypad_Sicurezza.md](Joypad_Sicurezza.md) |


### 2.1 Messaggi e comandi MAVLink

| Funzione | Messaggi e comandi | Script Python equivalente (`Tools/rpi_check/`) |
|---|---|---|
| Collegamento | `HEARTBEAT` (la GCS ne manda uno al secondo), `MAV_CMD_SET_MESSAGE_INTERVAL`; `REQUEST_DATA_STREAM` solo se la scheda non risponde al primo (vedi §7) | tutti |
| Parametri | `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ`, `PARAM_SET`, `PARAM_VALUE` (rilettura dopo ogni scrittura), `PARAM_ERROR` (scrittura rifiutata o nome che la scheda non ha: letto su master, la scheda ha la 4.8.0-dev) | `mav_tool.py` |
| Stato | `SYS_STATUS` (presente/attivo/sano), `STATUSTEXT`, `AUTOPILOT_VERSION` via `MAV_CMD_REQUEST_MESSAGE`, `GPS_RAW_INT`, `ATTITUDE`, `RAW_IMU` / `SCALED_IMU2`, `SCALED_PRESSURE` / `2`, `RC_CHANNELS`, `SERVO_OUTPUT_RAW` | `mav_check.py` |
| Gyro, livello, accelerometri | `MAV_CMD_PREFLIGHT_CALIBRATION` (p1 = 1 gyro, p5 = 1 sei posizioni, p5 = 2 livello), `MAV_CMD_ACCELCAL_VEHICLE_POS` in entrambe le direzioni | `accel_cal.py` |
| Bussola | `MAV_CMD_DO_START_MAG_CAL`, `MAG_CAL_PROGRESS`, `MAG_CAL_REPORT`, `MAV_CMD_DO_ACCEPT_MAG_CAL` / `CANCEL` | `mag_cal.py` |
| Joypad (ex radio) | `MANUAL_CONTROL` in uscita a 50 Hz; `RC_CHANNELS` in ritorno (l'eco della scheda); `HEARTBEAT.custom_mode`; `COMMAND_LONG` con risposta per modo (`MAV_CMD_DO_SET_MODE`), armamento e disarmo (`MAV_CMD_COMPONENT_ARM_DISARM`, mai forzati), decollo (`MAV_CMD_NAV_TAKEOFF`, solo in Guided) e funzioni ausiliarie (`MAV_CMD_DO_AUX_FUNCTION`). Nessuna scrittura di `RCn_MIN/MAX/TRIM`: i valori di fabbrica sono quelli giusti, e il cancello del joypad li controlla soltanto | — |
| Motori | `MAV_CMD_DO_MOTOR_TEST` | — |
| Riavvio | `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` | `mav_tool.py` |


## 3. Le pagine

**La base**, nel gruppo «Scheda» del binario:

| Parte | Cosa fa |
|---|---|
| Connessione | UDP 14550 (default) o TCP 5760, indirizzo salvato, riconnessione automatica, heartbeat della GCS. I flussi si chiedono con `MAV_CMD_SET_MESSAGE_INTERVAL`; se la scheda non risponde, G-Controller passa da solo alla vecchia richiesta `REQUEST_DATA_STREAM` e lo dice in vista. Su ArduCopter quella richiesta cambia le frequenze solo in memoria, niente di permanente (su Plane e Rover verrebbero salvate nei parametri): se il veicolo non è un multicottero non la manda da sola |
| Barra in alto e piè di pagina | Collegato/no, firmware e versione, armato/disarmato, modo, batteria, GPS; ultimo messaggio della scheda. Il nome del firmware compare solo quando la scheda lo dichiara (`AUTOPILOT_VERSION`), con il tipo (dev, alpha, beta, rc) e, per beta e rc, il numero del pre-rilascio quando il byte lo dà ("beta 2"); prima c'è un trattino. Se `HEARTBEAT.type` non è un multicottero il modo si mostra come "modo N" con un avviso, mai con un nome di modo di ArduCopter. I sensori attesi dal profilo stanno nella Panoramica e nello Stato |
| Messaggi | Pagina Messaggi con la storia degli `STATUSTEXT`: ora, gravità (icona e parola) e testo intero (i "PreArm: …" dicono cosa manca) |
| Stato | I sensori, come li stampa `mav_check.py`: presente/attivo/sano, IMU, barometri, bussola, GPS, con i dati in arrivo. Canali radio e uscite non stanno qui: sono delle pagine «Joypad e modi di volo» (levette dal vivo ed eco di RC_CHANNELS) e «ESC e motori» (uscite verso gli ESC) |
| Parametri | Lista completa con ricerca, descrizione, unità e limiti; modifica, scrittura con rilettura, annulla; salva e carica `.parm`; **confronto** con un file (`baseline/params_2026-11-18.txt`, `defaults.parm`). La lettura dice "N di M" e, se alla fine mancano indici, quanti non sono arrivati; salva, carica e confronta chiedono una lettura completa (salvare valori non più aggiornati si può, con l'ora della lettura scritta nell'avviso e in testa al file) |
| Panoramica | Elenco dei nove pezzi con il loro giudizio (fatto, parziale, da fare, dopo il primo volo), i sensori attesi e il drone dal vivo. Un parametro non letto dà "non letto", mai un esito. I motivi PreArm sono solo quelli che la scheda ha ripetuto negli ultimi 45 s (scelta del programma: ArduPilot ripete i motivi validi circa ogni 30 s) |

| Schermata di volo | HUD sopra il video della telecamera della scheda (o l'orizzonte artificiale senza video), mappa, otto strumenti e il riquadro «Azioni di volo» (Arma, Disarma, Decolla alla quota scritta, Atterra, modo); si apre anche da sola all'armamento. Con il simulatore, al posto della mappa la vista di addestramento, con l'ambiente 3D e il figurino che mostra anche la «Mappa tasti». Specifica: [Schermata_di_volo.md](Schermata_di_volo.md) |
| Impostazioni | Mappa predefinita (Esri con ripiego su OpenStreetMap), chiave ArcGIS, cache delle tessere |

**I pezzi**, nel gruppo «Configura», uno per pagina, nell'ordine del profilo (voci `[[piece]]`). Ogni pezzo ha un giudizio «fatto / da fare» che la Panoramica mostra; le pagine di configurazione non scrivono mai sulla scheda: propongono le modifiche alla pagina Parametri, che le scrive con la revisione, il blocco da armato e la rilettura.

| # | Pezzo | Cosa fa | Parametri principali | Prova del piano |
|---|---|---|---|---|
| 1 | Telaio e verso della scheda | Quad X fisso (proposto se la scheda ha altro); verso della scheda fra le otto rotazioni in piano, una tessera disegnata per ciascuna, con la prova dal vivo «alza il muso»; offset dei sensori: si scrive la posizione del punto O della scheda rispetto al baricentro e G-Controller ne calcola tre (due IMU e antenna GNSS) con gli offset fissi del profilo (`[sensor_offsets]`). Il giudizio guarda `FRAME_*` e `AHRS_ORIENTATION` | `FRAME_*`, `AHRS_ORIENTATION`, `INS_POS1_*`, `INS_POS2_*`, `GPS1_POS_*` | 8.1, 8.2 |
| 2 | Accelerometri | Sei posizioni con disegno della posizione; prima di ogni conferma la posa è verificata su **entrambe** le IMU (angolo, immobilità, separazione dalle pose già confermate); poi livello e giroscopi, e verifica dopo il riavvio (costruito dal [Piano_Calibrazioni.md](Piano_Calibrazioni.md), task 16-22; requisiti: [Calibrazione_Bussola_Accelerometri.md](Calibrazione_Bussola_Accelerometri.md)) | `INS_ACC*OFFS_*`, `INS_ACC*SCAL_*`, `AHRS_TRIM_*` | 9.1 |
| 3 | Bussola | Calibrazione di bordo con sfera di 80 settori dalla `completion_mask`, rapporto (fitness, offset, orientamento con fiducia), "Accetta" esplicito, verifica dopo il riavvio (inclinazione contro WMM, prua contro rotta GPS), la stessa verifica sulla calibrazione già salvata con «Verifica la bussola» (dal [Piano_Calibrazioni.md](Piano_Calibrazioni.md), task 15, 21 e 23; il CompassMot sul gas non è costruito; requisiti: [Calibrazione_Bussola_Accelerometri.md](Calibrazione_Bussola_Accelerometri.md)) | `COMPASS_OFS_*`, `COMPASS_DIA_*`, `COMPASS_ORIENT`, `COMPASS_MOT*` | 9.2 |
| 4 | Joypad e modi di volo | Il joypad Bluetooth sostituisce la radio (nessuna ricevente): sicurezza in [Joypad_Sicurezza.md](Joypad_Sicurezza.md). Pagina a sette schede (Volo, Levette, Curve, Pulsanti, Scheda, Prova al banco, Prova del sonno). «Fatto» con i parametri del cancello giusti, gli altri uguali al consigliato, la prova al banco superata con il joypad scelto e un'eco di RC_CHANNELS che non smentisce l'uscita; senza la prova al banco è «Parziale» (la prova è consigliata, non obbligatoria) | `MAV_GCS_SYSID*`, `RC_OVERRIDE_TIME`, `RC_FS_TIMEOUT`, `RC_OPTIONS`, `RC_PROTOCOLS`, `FLTMODE_CH`, `RC1..4_*`, `RCMAP_*`, `ARMING_SKIPCHK`, `ARMING_RUDDER`, `FS_THR_VALUE`, `FS_GCS_*`, `FS_OPTIONS`, `PILOT_*`, `THR_DZ`, `LOIT_SPEED_MS` | 9.3 |
| 5 | ESC e motori | Calibrazione ESC con la prova motori in modo PWM (il ripiego `ESC_CALIBRATION` = 3 non si costruisce: lascia la scheda cieca fino allo spegnimento), registro delle calibrazioni per scheda che la Panoramica legge, motor test in sequenza con schema del Quad X e uscite dal vivo, verso di rotazione e STOP, `MOT_SPIN_*`, `MOT_PWM_*` (costruito dal [Piano_Calibrazioni.md](Piano_Calibrazioni.md), task 18-26; requisiti: [Calibrazione_ESC.md](Calibrazione_ESC.md)) | `MOT_*`, `ESC_CALIBRATION` | 9.4, 10.1, 10.2 |
| 6 | Batteria | Tensione e corrente dal vivo (BATTERY_STATUS), taratura guidata col multimetro (media di 5 s; nuovi `BATT_VOLT_MULT` e `BATT_AMP_PERVLT`, con `BATT_AMP_OFFSET` se i punti sono due), soglie 3S con i valori del §2bis. Il sensore di corrente vede solo il ramo della FC: niente failsafe sulla capacità | `BATT_*`, `MOT_BAT_VOLT_*` | 4.2, 4.3, 9.5 |
| 7 | Failsafe | Radio, batteria, GCS ed EKF in una pagina, con l'azione scelta scritta per esteso; il recinto si mostra e si propone, ma non entra nel giudizio | `FS_*`, `BATT_FS_*`, `RC_FS_TIMEOUT`, `FENCE_*` | 9.6 |
| 8 | Parametri iniziali | Calcolo da elica 10" e 3S con le formule di "Initial Parameter Setup" di Mission Planner, con anteprima delle differenze; «Fatto» quando la scheda ha i valori calcolati, «Parziale» dopo l'AutoTune (normale). `MOT_THST_HOVER` non si giudica: la scheda lo impara in volo | `MOT_THST_EXPO`, `INS_GYRO_FILTER`, `INS_ACCEL_FILTER`, `ATC_ACC_R_MAX`, `ATC_ACC_P_MAX`, `ATC_ACC_Y_MAX`, `ATC_RAT_*_FLT*`, `ATC_THR_MIX_MAN` | 11 (prima del volo) |
| 9 | Filtro notch | Notch legato al gas: la pagina prepara il log delle vibrazioni (`INS_LOG_BAT_MASK`), l'utente scrive la frequenza in hover letta fuori da G-Controller, e G-Controller calcola frequenza, banda e riferimento dal `MOT_THST_HOVER` imparato, per tutte le IMU (`INS_HNTCH_OPTS` bit 3). Finché `INS_HNTCH_ENABLE` non è 1 il pezzo dice «Si imposta dopo il primo volo, con i dati di vibrazione»; acceso, si giudicano modo, riferimento e opzioni | `INS_HNTCH_*`, `INS_LOG_BAT_MASK` | 11.5 |

**Il simulatore:** la scelta «Simulatore» del collegamento, o `gc-app --sim`, usa un veicolo finto in memoria che parla MAVLink come la scheda (`gc-core::sim`), con una scheda finta già configurata e salvata su file; `--sim` dà anche un joypad finto comandato dalla pagina, `--sim --sdl` il joypad vero.

**Una sola istanza** (dalla 0.4.8): due finestre collegate alla stessa scheda le manderebbero comandi tutte e due, quindi un secondo avvio non parte e porta in primo piano la finestra già aperta (un mutex con nome nella sessione di Windows, liberato dal sistema alla fine del processo; `instance.rs`). Con `--sim` il controllo non si fa: una prova sul veicolo finto si apre accanto all'istanza in uso.

**Zona degli avvisi** (dalla 0.4.8): le fasce del joypad, con i comandi d'emergenza, e gli avvisi del guscio stanno in una striscia in un posto fisso sopra la pagina, solo quando c'è un avviso; «Avvisi (N)» apre l'elenco intero sotto di lei. Nessuna pagina si sposta o perde spazio quando un avviso compare o sparisce (DESIGN.md, «Zona degli avvisi»; `banner.rs`, `GcApp::band`).

## 4. Architettura

```
G-Controller/
├─ crates/
│  ├─ gc-core/    niente interfaccia: si prova con i test, senza scheda
│  │  ├─ link.rs, link/, transport.rs, streams.rs   collegamento UDP/TCP, worker, heartbeat, flussi
│  │  ├─ vehicle.rs, modes.rs                        stato del veicolo dai messaggi, nomi dei modi
│  │  ├─ params/                                     scaricamento, scrittura con rilettura, .parm, metadati
│  │  ├─ profile.rs, checks.rs, config.rs            profilo della scheda, giudizio dei pezzi, proposte
│  │  ├─ calc/, calib/                               calcoli e procedure delle calibrazioni e dei pezzi
│  │  ├─ failsafe.rs                                 i failsafe scritti per esteso
│  │  ├─ pilot/                                      il pilota del joypad: sagomatura, gesti, sicurezza, prova al banco
│  │  ├─ flight/                                     dati, avvisi, strumenti e tessere della schermata di volo
│  │  ├─ training/, figure.rs                        addestramento: mondo, urti, esercizi, telecamere; figurino
│  │  └─ sim/                                        il veicolo finto
│  ├─ gc-pad/     lettura del joypad con SDL3 (unico crate che dipende da SDL3)
│  └─ gc-app/     interfaccia egui/eframe 0.37: guscio, binario, zona degli avvisi, pagine (`pages/`), vista 3D (`scene3d`)
├─ profile/seacontroller.toml   che cosa c'è a bordo e i valori decisi
├─ vendor/sdl3/                 SDL3 3.4.20 con lo SHA-256 verificato
└─ installer/                   MSI (WiX)
```

- **`gc-core` non sa nulla dell'interfaccia.** Il worker del collegamento riceve i messaggi e aggiorna lo stato condiviso; l'interfaccia legge fotografie dello stato e manda comandi e intenti. Il core si prova senza scheda, con il veicolo finto.
- **«Limitato al nostro FC» è un file, non codice sparso.** Il profilo elenca sensori attesi, telaio, batteria, protocollo dei motori, offset fissi dei sensori, consigliati con il perché e la fonte, e i pezzi con i loro parametri.
- **Librerie:** `mavlink` 0.21 (ardupilotmega), `eframe`/`egui` 0.37 con wgpu su DirectX 12 (`main.rs`, `wgpu_options`: con Vulkan e DirectX 12 nella stessa istanza, la scelta di fabbrica, la finestra mostrava ogni tanto un quadro vuoto), `serde` + `toml`, `crossbeam-channel`; `image` per le tessere, `rfd` per le finestre dei file, `glam` per la vista 3D, `openh264` per il video della telecamera, SDL3 per il joypad. Nessun runtime async: thread e canali.
- **Metadati dei parametri:** `apm.pdef.json` di ArduCopter copiato nel progetto (scaricato il 30/11/2026, provenienza e licenza in `crates/gc-core/data/apm.pdef.provenienza.md`), così G-Controller funziona senza rete.

## 5. Sicurezza

- Motor test e calibrazione ESC si aprono solo dopo la conferma "eliche tolte" e solo da disarmato.
- Nessuna scrittura di parametri da armato (pulsanti disattivati).
- Ogni scrittura è riletta: se il valore riletto è diverso, la riga resta rossa.
- Una scrittura che la scheda rifiuta con `PARAM_ERROR` (sola lettura, valore non valido, nome che non ha: `handle_param_set` di master) si legge «Rifiutato dalla scheda» con il motivo e il valore che la scheda tiene, mai come una mancata risposta; non si rimanda.
- Prima di scrivere modifiche che vengono da un file, o più di 5 (scelta del programma), una conferma con l'elenco nome, vecchio → nuovo e il conto. La coda si ferma al primo timeout e dice quante modifiche non sono state mandate.
- I parametri di sola lettura e volatili secondo i metadati non diventano mai modifiche: il caricamento di un file li esclude e dice quanti.
- Un valore fuori dall'intervallo dei metadati è un avviso in ambra che nomina l'intervallo, non un blocco: il profilo stesso consiglia `RC_SPEED` 1600 con un intervallo 50-490.
- Avviso se si sceglie TCP 5760 mentre è già occupato (un solo client).

- Joypad, armamento, disarmo e comandi d'emergenza: [Joypad_Sicurezza.md](Joypad_Sicurezza.md). Mai disarmo né armamento forzati; il disarmo e i comandi d'emergenza non si bloccano né si nascondono in nessun modo di volo.

## 6. Punti aperti

- **Verifiche del proprietario sulla scheda vera**, ognuna con la sua lista e il posto per gli esiti: base ([Verifica_al_banco_base.md](Verifica_al_banco_base.md)), calibrazioni ([Verifica_al_banco_calibrazioni.md](Verifica_al_banco_calibrazioni.md)), configurazione ([Verifica_al_banco_configurazione.md](Verifica_al_banco_configurazione.md)), joypad (tabella «Da verificare» di [Joypad_Sicurezza.md](Joypad_Sicurezza.md)), schermata di volo e addestramento ([Verifica_volo.md](Verifica_volo.md)).
- **Calibrazione ESC:** passa dalla prova motori in modo PWM, da verificare al banco; il ripiego `ESC_CALIBRATION` = 3 resta una procedura a mano, che G-Controller non costruisce ([Calibrazione_ESC.md](Calibrazione_ESC.md)).
- **Obiettivo di quota** sul quadrante: solo dopo la verifica al banco del segno di `NAV_CONTROLLER_OUTPUT.alt_error`; fino ad allora la scala è automatica.
- **Metadati:** il file è quello di autotest del 30/11/2026, costruito da master: ha tutti i 1000 nomi della lettura della scheda del 18/11 e tutti i nomi del profilo. Un parametro che la scheda ha e il file no si cerca solo per nome esatto: il dettaglio dice «Nessuna descrizione in questa versione dei metadati» e il gruppo è «Senza metadati».
- **Firma MAVLink** (decisione aperta 3.9 del report): se la si adotta, G-Controller deve gestirla; per la rete di casa non serve.
