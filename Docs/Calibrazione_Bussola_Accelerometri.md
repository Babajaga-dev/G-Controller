# Calibrazione di bussola e accelerometri in G-Controller

Ricerca di riferimento: [Ricerche/Calibrazioni_assistite.md](Ricerche/Calibrazioni_assistite.md).

I requisiti delle pagine dei pezzi 2 (Accelerometri) e 3 (Bussola), costruite con il [Piano_Calibrazioni.md](Piano_Calibrazioni.md). Le indicazioni vengono dalla sessione di lavoro sul firmware della FC (FC_Raspy), con lo stato misurato all'aperto il 01/12/2026, senza eliche. Ogni soglia scelta da G-Controller è una **scelta della procedura**: a schermo porta l'etichetta "tolleranza della procedura" e non si presenta come limite di ArduPilot.

Riferimenti nel repository HW Prj_Fc_RPi3:
- `Tools/rpi_check/mag_cal.py`: calibrazione di bordo della bussola via MAVLink;
- `Tools/rpi_check/mag_wmm.py`: controllo contro il modello WMM, senza stampare la posizione;
- `Tools/rpi_check/accel_cal.py`: la stessa logica delle sei posizioni, scritta ma non ancora provata sul drone.

## Il veicolo
- **Drone:** SeaController, quad F450, ArduCopter. La scheda monta ArduCopter V4.8.0-dev, una versione di sviluppo di `master` (detto dal proprietario il 01/12/2026); G-Controller mostra quella che la scheda manda in AUTOPILOT_VERSION. Le soglie e i comportamenti del firmware citati qui sono letti sul sorgente di ArduPilot `master` (4.8.0-dev) il 01/12/2026 e confrontati con il tag Copter-4.7.3: dove la 4.7.3 è diversa, è detto.
- **Orientamento della scheda:** `AHRS_ORIENTATION` vale 4, cioè la FC è montata con la freccia J5 verso la coda. Tutte le posizioni, quindi, sono riferite al **muso del drone**, non alla scheda.

## Stato misurato il 01/12, all'aperto
- **GPS:** fix SBAS con 11 satelliti e HDOP 1,23, dopo circa 3 minuti all'aperto. L'EKF3 usa il GPS, con test ratio sotto 0,07.
- **Bussola non calibrata.**
  - |B| 494 mG contro 476 del WMM: rapporto 1,04.
  - Inclinazione 50,6° contro i 61,2° attesi; componente orizzontale 314 mG contro 229.
  - Sono offset del drone montato: la differenza orizzontale è compatibile con circa 90 mG di ferro duro.
- **Messaggi PreArm:** "3D Accel calibration needed", "Compass not calibrated", "RC not found".
  - "RC not found" riguarda l'assenza di un ingresso RC. Senza ricevente (il joypad la sostituisce) deve sparire quando arrivano i canali virtuali: da verificare.
  - "RC not calibrated" dipende solo dai parametri `RCn_*`, non dall'ingresso: le soglie sono in [Calibrazione_ESC.md](Calibrazione_ESC.md), Prova motori.
- **IMU:** le due IMU stavano fra 21 e 47 °C.

## Bussola (pezzo 3)

### Condizioni
All'aperto, lontano da auto e metallo, senza eliche, con la batteria collegata come in volo, con il Raspberry Pi e il suo Wi-Fi accesi (fanno parte del ferro duro, quindi si calibra come in volo) e con il fix GPS presente.

Il fix serve a riscalare il raggio della sfera all'intensità del WMM (`scale_factor`); senza posizione ArduPilot manda "MagCal: No location, fix_radius skipped" e `scale_factor` vale 0. **Il controllo dell'orientamento non usa il WMM.** Per ogni rotazione candidata porta i campioni nel riferimento terrestre, ciascuno con l'assetto AHRS memorizzato in quel momento, e misura quanto varia il campo ricostruito. Il controllo si fa solo con `COMPASS_AUTO_ROT` ≠ 0 e su una rotazione fissa: nessuna rotazione per una bussola interna, `COMPASS_ORIENTx` per una esterna, che con una rotazione personalizzata (100-102) non si controlla. Si fa per ultimo, dopo che il fit e il raggio sono passati. La fiducia è il rapporto fra la seconda e la prima varianza. Passa se vince la rotazione configurata, con qualsiasi fiducia; altrimenti oltre 4, oppure oltre 2 con `COMPASS_AUTO_ROT` = 3 (stessa tolleranza anche per le rotazioni di 45°); se no, la fiducia si ricalcola fra le sole rotazioni di 90° e passa oltre 2 (`calculate_orientation`, `CompassCalibrator.cpp`, `master` 4.8.0-dev; uguale nella 4.7.3).

Prima dell'avvio la pagina mostra dal vivo le condizioni: disarmato (HEARTBEAT), fix 3D (GPS_RAW_INT), bussola presente e sana (SYS_STATUS), tensione della batteria e la frequenza del flusso EXTRA3, letta da `MAV1_EXTRA3` (il nome che ha la scheda) o, se manca, da `SR0_EXTRA3`. MAG_CAL_PROGRESS e MAG_CAL_REPORT viaggiano sul flusso EXTRA3, e con frequenza zero la calibrazione "sembra bloccata". L'avvio si accende solo con tutte le condizioni vere, e il motivo di un pulsante spento è scritto accanto. In alternativa al parametro, G-Controller chiede i messaggi 191 e 192 con `MAV_CMD_SET_MESSAGE_INTERVAL` (da verificare).

### Comandi
- **Avvio:** prima `MAV_CMD_DO_CANCEL_MAG_CAL`, poi `MAV_CMD_DO_START_MAG_CAL` con:

  | Parametro | Valore | Motivo |
  |---|---|---|
  | param1, maschera | il bit della priorità (da 0, dopo aver chiuso i buchi dell'elenco `COMPASS_PRIOn_ID` come fa il firmware) per ogni bussola con `COMPASS_USE` della stessa priorità letto e diverso da zero; con maschera 0 il comando non parte, perché per il firmware 0 vuol dire "tutte" | con una maschera esplicita, una bussola che non parte dà un NACK invece di sparire |
  | param2, retry | 0 | con retry 1, in `master` lo stato di fallimento resta 500 ms (`COMPASS_CAL_RETRY_REPORT_HOLD_MS`) e poi la calibrazione riparte (nella 4.7.3 non si pubblica mai: `set_status` passa subito a WAITING_TO_START): a bassa frequenza di EXTRA3 la GCS vede solo `attempt` che cresce e perde la causa |
  | param3, autosave | 0 | l'utente legge fitness, offset e orientamento **prima** che qualcosa venga scritto; un'interruzione del collegamento non salva nulla |
  | param4, ritardo | 3-5 s | tempo per prendere in mano il drone; scelta della procedura |
  | param5, riavvio automatico | 0 | il riavvio lo propone G-Controller dopo l'"Accetta" |

- **Conferma:** `MAV_CMD_DO_ACCEPT_MAG_CAL` chiede il salvataggio, solo dopo che l'utente ha letto il rapporto ("Accetta e salva"), e **una volta sola**. Il COMMAND_ACK **non** conferma il salvataggio. Su `master` `_accept_calibration_mask` (`AP_Compass_Calibration.cpp`) ferma **tutti** i calibratori della maschera qualunque sia l'esito, e `_accept_calibration` salva solo una bussola con il rapporto SUCCESS, nell'istanza dietro la priorità: offset (con loro `save_offsets` salva anche `COMPASS_DEV_ID*` con l'ID rilevato), diagonali e fuori diagonale se compilate, scala, e la rotazione solo per una bussola esterna con `COMPASS_AUTO_ROT` ≥ 2; non scrive `COMPASS_PRIOn_ID`. FAILED vuol dire che almeno una bussola non è stata salvata e le altre forse sì; il gestore (`handle_mag_cal_command`) dà solo ACCEPTED o FAILED, quindi un altro risultato vuol dire che non è stato raggiunto: niente fermato né salvato, e si può accettare di nuovo; ACCEPTED vuol dire "nessun errore", non "salvato", perché `_accept_calibration` rende vero senza salvare per un calibratore già fermo o già salvato. Un secondo "Accetta" troverebbe tutti fermi e avrebbe ACCEPTED senza salvare niente: dopo una risposta, o senza risposta entro 5 s, G-Controller non lo offre più, dice quali bussole possono essere state salvate e rilegge i parametri che l'"Accetta" può aver scritto (`COMPASS_OFS*`, `COMPASS_DIA*`, `COMPASS_ODI*`, `COMPASS_SCALE*`, `COMPASS_ORIENT*`, `COMPASS_DEV_ID*`): che cosa la scheda tiene lo dicono loro, confrontati esattamente con il rapporto nell'istanza dietro la priorità (`calib::mag::save_check`). Il segno di un "Accetta" senza risposta resta anche dopo "Scollega", "Collega" o un collegamento caduto, e torna quando risponde di nuovo la stessa scheda. Lo START scrive `COMPASS_LEARN` = 0 (`_start_calibration`): la scheda l'ha cambiato, e G-Controller lo rilegge alla fine di ogni sessione avviata. Dopo l'"Accetta" non arrivano più rapporti, quindi `autosaved` = 1 non arriva (si vede solo con autosave 1).
- **Annulla:** `MAV_CMD_DO_CANCEL_MAG_CAL` scarta e ferma il rapporto, che altrimenti si ripete all'infinito. Si manda anche dopo un fallimento ("Scarta e riprova"), quando l'avvio resta senza ACK (la scheda può calibrare lo stesso) e con "Scollega" a calibrazione in corso.
- **Cosa fa la scheda (`master`):** il calibratore non ha timeout, e a collegamento perso continua finché qualcuno non lo ferma; armare è impedito per tutta la calibrazione (`compass_checks`, "Compass calibration running", non saltabile con `ARMING_SKIPCHK`), e se la scheda è già armata la calibrazione si sospende; un secondo START con una calibrazione in corso non la fa ripartire e ha ACK ACCEPTED (`CompassCalibrator::start` ritorna subito se `_running()`); lo stop chiesto da CANCEL o da "Accetta" si applica al giro dopo del calibratore, e fino ad allora può partire ancora il rapporto vecchio: per questo un rapporto conta solo dopo un avanzamento della stessa bussola nella sessione. Un riavvio perde la calibrazione.

### Avanzamento
`MAG_CAL_PROGRESS` porta `completion_pct` e `completion_mask`.
- **`completion_pct` conta campioni, non copertura.** I 300 campioni della prima fase si possono raccogliere coprendo solo da un quarto a metà della sfera. Per questo non basta la percentuale.
- **`completion_mask`** ha 10 byte: 80 bit, uno per settore di un icosaedro con ogni faccia divisa in quattro. Ogni bit dice "il campo terrestre è arrivato da questa direzione del corpo", non "il drone è stato tenuto in questo assetto". I settori sono nel riferimento del corpo e si ricalcolano a ogni fit: la sfera si ridisegna da ogni messaggio, non si accumula.
- **Sfera della copertura:** si costruisce una volta dai venti triangoli dell'icosaedro e dalle loro quattro suddivisioni. Settori acquisiti pieni in ciano, mancanti solo contornati, prossimo consigliato in magenta; gli assi del corpo hanno un'etichetta (Muso, Destra, Pancia). Per avere tutta la sfera senza grafica 3D: una proiezione ortografica ruotata con l'assetto vero, oppure due emisferi affiancati, con mesh e linee del painter di egui.
- **Freccia "verso dove":** ArduPilot manda `direction_x/y/z` sempre a zero, quindi la freccia magenta la calcola G-Controller dalla `completion_mask` e dal campo misurato. Punta al settore mancante più vicino, lungo la rotazione minima, e la scritta accanto dice quale parte del drone puntare, e in che verso, lungo il campo. È un calcolo su dati veri, ma approssimato: vedi il cursore.
- **Cursore "sei qui":** direzione del campo misurato nel riferimento del corpo, da `xmag`, `ymag` e `zmag` di RAW_IMU. Non è la stessa grandezza che ArduPilot mette nei settori: RAW_IMU porta il campo della bussola 0 corretto con gli offset SALVATI, mentre il calibratore mette nei settori il campo grezzo corretto con la sua stima in corso, che parte da offset nullo. Per questo il cursore e il suggerimento sono approssimati, e la maschera da usare è quella della bussola 0. La differenza è il ferro duro: qui al massimo circa 11° (90 mG su 476), meno della metà di un settore.
- **Istruzione:** "Punta {parte} del drone dove punta il campo magnetico: a nord e, nell'emisfero nord, in basso" (calcolata da `geodesic::hint`, task 6 del piano). Il verso conta: puntare la parte opposta copre il settore agli antipodi. Con inclinazione di 61° la linea entra nel terreno circa 0,67 m a nord di un drone tenuto a 1,2 m, quindi la regola "ogni lato verso terra" sbaglia questa direzione di 29°, più di un settore. In generale si ruota lentamente il drone in tutte le posizioni (muso su e giù, i due fianchi, a pancia in su), per circa un minuto.
- **Contatori:** accanto alla barra "settori coperti k/80", `completion_pct` e il contatore `attempt` della scheda. La mappa dei passi resta fissa.
- **Barra del ritmo:** da `rollspeed`, `pitchspeed` e `yawspeed` di ATTITUDE. La fascia 30-90 °/s è una scelta della procedura.

### Risultato
`MAG_CAL_REPORT` porta `cal_status`, `fitness` in mG, `ofs_xyz`, `diag` e `offdiag`, `scale_factor`, `orientation_confidence`, `old_orientation` e `new_orientation`. Si mostrano per bussola:
- **Fitness** contro `COMPASS_CAL_FIT`: 16 per la bussola primaria esterna (valore predefinito), 32 (il doppio) per le interne o le altre; entrambi letti dai parametri. G-Controller non tocca `COMPASS_CAL_FIT`. Le fasce 8/15/25 di QGroundControl si possono mostrare solo con l'etichetta "fasce di QGroundControl".
- **Offset** come vettore. Il firmware lo giudica componente per componente, ciascuna strettamente sotto `COMPASS_OFFS_MAX` (1800 per default; `fit_acceptable_status` di `CompassCalibrator.cpp` in `master`, che dà FAILED_OFFSETS; nella 4.7.3 lo stesso limite in `fit_acceptable`, con il FAILED generico); la lunghezza si mostra contro la soglia empirica di 600 del wiki. Accanto, l'ordine di grandezza atteso per questo drone: circa 90 mG. Un offset molto più grande indica un disturbo durante la rotazione.
- **Diagonale e fuori diagonale** contro i limiti del firmware (fra 0,2 e 5,0 estremi esclusi, e |offdiag| < 1,0).
- **`scale_factor`** come correzione del raggio in percentuale; 0 vuol dire "nessuna posizione".
- **Orientamento** come "Controllo dell'orientamento superato / non superato / non eseguito", con la fiducia come numero, mai "fiducia contro 2" in una riuscita:
  - SUCCESS: superato. Se la rotazione è invariata la scheda la conferma, anche con una fiducia sotto 2 (vince la rotazione configurata); se è cambiata, la scheda l'ha corretta e la salva con "Accetta";
  - FAILED_ORIENTATION: non superato. Con la rotazione cambiata la scheda ne ha trovata una attendibile (fiducia oltre 2) ma non la applica: si applica solo a una bussola esterna con `COMPASS_AUTO_ROT` ≥ 2. Con la rotazione invariata non ne ha trovata nessuna attendibile: il firmware lascia nuova = vecchia, che lì **non** vuol dire confermata;
  - non eseguito, o non riconoscibile: il firmware non azzera fiducia e rotazione trovata fra una corsa e l'altra, quindi in un rapporto FAILED, FAILED_RADIUS o 8-10, con `COMPASS_AUTO_ROT` = 0 o con una bussola esterna con `COMPASS_ORIENTx` personalizzata, possono essere quelle di una corsa precedente, e G-Controller non le mostra. I codici 7-10 di `master` possono venire sia dal primo fit (orientamento non controllato) sia dal fit rifatto dopo una correzione. Con `COMPASS_AUTO_ROT` = 1 ArduPilot controlla l'orientamento senza correggerlo, e su una bussola interna non lo corregge comunque.
- **IST8310 interna o esterna:** G-Controller ricava chip, bus e indirizzo da `COMPASS_DEV_ID*` e interna o esterna da `COMPASS_EXTERNAL`/`EXTERN2`/`EXTERN3` dell'istanza con quel `DEV_ID`, e lo scrive a schermo. Se è interna, la sua rotazione viene da `AHRS_ORIENTATION` e la soglia è il doppio di `COMPASS_CAL_FIT` (32 col valore predefinito). Se è esterna, con `COMPASS_AUTO_ROT` = 1 la scheda segnala il problema e fallisce, senza cambiare `COMPASS_ORIENT`.

Quando la calibrazione fallisce, `cal_status` sceglie la diagnosi:

| `cal_status` | Dove guardare |
|---|---|
| FAILED_RADIUS | Fix GPS e disturbi |
| FAILED_ORIENTATION | `AHRS_ORIENTATION` o `COMPASS_ORIENTx` |
| FAILED_RESIDUALS_HIGH | Disturbi, copertura, cavi che si muovono |
| FAILED_OFFSETS | Parti magnetizzate o `COMPASS_OFFS_MAX` troppo basso |
| FAILED_DIAG_SCALING | Diagonale fuori dai limiti del firmware: disturbi o copertura |
| FAILED, nessun numero fuori limite | Calibrazione fallita: leggi i messaggi della scheda |

Su `master`, la versione della scheda, ogni criterio ha il suo codice. `fit_acceptable_status` dà il primo che fallisce, in quest'ordine: fitness NaN (FAILED_RESIDUALS_HIGH), raggio fuori da 150-950 mG (FAILED_RADIUS), offset (FAILED_OFFSETS), diagonale o fuori diagonale (FAILED_DIAG_SCALING), fitness oltre la soglia (FAILED_RESIDUALS_HIGH). Poi `fix_radius` dà FAILED_RADIUS con la correzione del raggio fuori da 1/1,5-1,5, e `calculate_orientation` FAILED_ORIENTATION. Il generico FAILED resta per la prima fase che non migliora: la fitness è quella iniziale, di solito enorme o NaN, e la causa che si legge è "residui alti". La scheda si ferma al primo criterio.

**L'esito è quello della scheda.** In testa al rapporto una frase dice solo quello che ha detto la scheda ("La scheda: calibrazione riuscita.", "La scheda: offset oltre il limite." e così via, una per codice 4-10), e "Accetta" dipende solo da quella. A parte, con la provenienza "calcolato da G-Controller sui numeri del rapporto" e il limite usato, G-Controller giudica offset, diagonale e fitness. Le cause da spiegare sono quella del codice della scheda più **ogni** altro criterio che i numeri non rispettano, ognuna col "consiglio di G-Controller"; se non resta nessuna causa compare "leggi i messaggi della scheda". Se il calcolo non coincide con l'esito su un criterio (un criterio che la scheda ha già superato per il suo codice e che il calcolo trova fuori: tutti e tre in una riuscita e nel codice 6, l'offset nel 9, offset e diagonale nel 10 con fitness non NaN; oppure il criterio del codice 8, 9 o 10 trovato rispettato: limiti cambiati dopo l'avvio, parametri non riletti, o la fitness arrotondata sul bordo), la riga di quel criterio mostra i due giudizi con la frase "Il calcolo di G-Controller non coincide con l'esito della scheda: vale la scheda.", e una riuscita resta una riuscita, un fallimento un fallimento.

Nella 4.7.3 i codici 8-10 non esistono (`enum class Status` di `CompassCalibrator.h` finisce a 7): offset, diagonale, fitness e raggio fuori da 150-950 mG danno il FAILED generico, che G-Controller spiega dai numeri nello stesso modo.

I disturbi tipici sono metallo, ferri del cemento armato, auto e telefoni. Dopo due fallimenti consecutivi con una causa in comune (scelta della procedura), la pagina mostra le alternative con i loro compromessi. La calibrazione "large vehicle", con la prua nota, resta un ripiego da campo: ogni grado di errore sulla prua vera vale circa 4 mG di offset, e la diagonale torna a 1.

### Dopo la calibrazione
1. Si chiede un riavvio (`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`): come ogni riavvio chiesto da G-Controller, vuole la conferma "eliche tolte" ancora attiva, che consuma, e nessuna scrittura dei parametri aperta.
2. Pagina di verifica. **|B| coincide con il WMM quasi per costruzione**, perché `scale_factor` porta il raggio all'intensità attesa, quindi non è un controllo. Valgono:
   - l'inclinazione misurata contro il WMM2025, calcolata dal campo misurato e da rollio e beccheggio di ATTITUDE, senza usare l'imbardata della bussola in esame;
   - la costanza di |B| e dell'inclinazione mentre si gira lentamente il drone;
   - la prua contro la rotta GPS (`cog`) camminando dritti.

   Il WMM2025 (pubblico dominio, valido fino al 2030) si calcola nella GCS alla posizione GPS e a schermo porta l'etichetta "modello WMM2025 (NOAA) alla posizione GPS e alla data del PC" (`MODEL_SOURCE`). Le fasce di accettazione sono tolleranze della procedura (decisione 14 del piano), da tarare al banco: |ΔI| ≤ 3° contro il WMM (righe «Inclinazione attesa» e «Differenza d'inclinazione»), dispersione di |B| ≤ 10 % e dell'inclinazione ≤ 6° nel giro lento e prua contro la rotta GPS ≤ 10° camminando ad almeno 1 m/s, con almeno 50 campioni per il giro e 50 per la prua (`calc::mag_check::POST_CAL`, con `inclination_deg` 3, task 23). Per gli accelerometri rifatti vale più avanti «Dopo la calibrazione»: angolo ≤ 3° e | |a| − 1000 mG | ≤ 30 mG (`calc::accel_check::VERIFY`). `mag_wmm.py` fa già lo stesso confronto, senza stampare la posizione.
3. All'armamento ArduPilot chiede solo che |B| stia fra 185 e 875 mG e, con `ARMING_MAGTHRESH` a 100 mG, confronta le componenti NED con il WMM. Con i numeri del 01/12 il drone non calibrato potrebbe perfino passare (Δxy di circa 84 mG): per questo serve il confronto di G-Controller.
4. La stessa verifica, senza il confronto con il rapporto accettato, si fa anche sulla calibrazione già salvata, senza rifarla: «Verifica la bussola» prima di una calibrazione (dalla 0.4.8). Aspetta solo collegamento, identità della scheda e parametri scaricati per intero, e non manda comandi.

### CompassMot
Non è costruito in G-Controller. I fatti del firmware che servono per farlo: si avvia con `MAV_CMD_PREFLIGHT_CALIBRATION` e param6 = 1, con le eliche montate; la scheda arma i motori da sola e manda COMPASSMOT_STATUS ogni 500 ms, e si ferma solo al primo COMMAND_ACK, con la bussola non sana o con il disarmo: **non c'è timeout**. Il modo (corrente o gas) lo sceglie il firmware: con una corrente valida usa la corrente e vuole più di 3 A, ma il sensore di questo drone non vede il ramo degli ESC (0,04 A con i motori in rotazione), quindi finirebbe con «Failed». L'alternativa che non fa girare nulla è stimare la compensazione dai log di volo con MagFit.

## Collegamento
La porta TCP 5760 di ArduPilot accetta un solo client, e gli strumenti di banco la usano. G-Controller usa UDP 14550, perché SERIAL0 è un broadcast UDP: così le due cose funzionano insieme. È già il collegamento di default di G-Controller.

## Da verificare al banco
Senza eliche. La lista in ordine di prova, con che cosa fare e che cosa vedere, è in [Verifica_al_banco_calibrazioni.md](Verifica_al_banco_calibrazioni.md) (task 27); qui sotto restano i fatti da confermare.
- **Accelerometri:**
  - `accel_cal.py` non è ancora stato provato sul drone;
  - i vettori attesi per posa, inclinando il drone;
  - che SCALED_IMU2 porti l'IMU 2 con la sua temperatura;
  - le frequenze effettive a 20-50 Hz;
  - che le tolleranze non blocchino un sensore non calibrato;
  - il watchdog durante una sessione completa;
  - dopo una calibrazione a sei pose riuscita e il riavvio:
    - `INS_ACC1_CALTEMP` e `INS_ACC2_CALTEMP` esistono e sono vicini alla temperatura delle IMU;
    - i valori di `INS_ACC3_ID`, `INS_ACC3OFFS_*` e `INS_ACC3SCAL_*`;
  - RAW_IMU e SCALED_IMU2 col drone fermo e in piano dopo il riavvio:
    - |a| a pochi mG da 1000 su tutte e due le IMU (valori calibrati);
    - la loro differenza con la formula dell'armamento, contro `ARMING_ACCTHRESH`;
  - nei primi 10-15 s dopo il riavvio, se "PreArm: Accels inconsistent" compare e poi sparisce;
  - le sei pose a mano contro un supporto:
    - l'angolo raggiunto in ognuna, per tarare i 3° della verifica;
    - l'angolo della posa in piano contro il montaggio della FC (`AHRS_TRIM_X/Y` dopo il livello);
  - una calibrazione fallita apposta (muovendo il drone): dal sorgente la scheda manda i PARAM_VALUE di offset a 0 e scale a 1, dice "3D Accel calibration needed", e al riavvio tornano gli offset e le scale salvati prima, con `INS_ACCn_CALTEMP` invariati — da confermare;
  - il tempo fino al FAILED di un avvio, di un livello e dei giroscopi con il drone mosso (dal sorgente almeno 30,275 s, uguale per il livello, più il lavoro della scheda): decide se `ACK_WAIT` = 35 s basta;
  - durante i giroscopi: che la scheda risponda subito agli altri comandi (livello TEMPORARILY_REJECTED, giroscopi e avvio ACCEPTED) che si fermi la telemetria mentre continuano heartbeat, parametri e STATUSTEXT, e che arrivi "Initialising ArduPilot" subito e poi ogni 5 s;
  - in una sessione fallita, l'ordine sul filo fra i PARAM_VALUE di offset e scale e "Calibration FAILED" (dal sorgente prima gli annunci, poi il testo dalla coda);
  - la finestra del trim del livello (circa 500 ms con `SCHED_LOOP_RATE` 400, `delay(3)` sotto la soglia della callback): niente heartbeat e niente risposte ai comandi;
  - una sessione delle sei pose con il canale carico (lo scaricamento dei parametri dopo un riavvio): la scheda salta una richiesta se il canale è pieno, e l'istante avanza lo stesso;
  - se la scheda arriva all'heartbeat già oltre i 5 s dall'accensione, cioè se il rifiuto del livello dopo l'accensione si vede mai;
  - l'ordine sul filo dell'ACK del livello e di "Trim OK" (e dell'ACK FAILED e di "Disarm to allow calibration"): dal sorgente il testo passa da una coda e l'ACK parte al ritorno del gestore, confidenza media;
  - la cadenza vera delle richieste delle pose e della fine ripetuta (dal sorgente più di 1 s a passi di 10 Hz, circa 1,1 s);
  - il primo giro dei PreArm circa 30 s dopo l'accensione (`PREARM_DISPLAY_PERIOD`);
  - quali azioni di `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` sono compilate nella scheda (spegnimento, memoria di massa): G-Controller manda solo param1 = 1.
- **Bussola:**
  - che `MAV_CMD_SET_MESSAGE_INTERVAL` valga per i messaggi 191 e 192, e il valore di `MAV1_EXTRA3`;
  - che gli ACK di `MAV_CMD_DO_START_MAG_CAL` e `MAV_CMD_DO_ACCEPT_MAG_CAL` arrivino ben dentro i 5 s di `calib::mag::ACK_WAIT` (dal sorgente il gestore risponde appena avvia o salva, senza attese);
  - CANCEL e START dell'avvio su una calibrazione in corso: la calibrazione riparte, o resta ferma senza avanzamenti (dal sorgente lo stop è differito e `start()` non riparte su un calibratore in corso);
  - le corse dell'"Accetta" con un CANCEL di un'altra GCS durante il rapporto, e la rilettura dei parametri dopo FAILED;
  - dopo DENIED, TEMPORARILY_REJECTED o UNSUPPORTED all'"Accetta" la sessione torna al rapporto e si può premere di nuovo "Accetta" (letto su ArduPilot master: il gestore dà solo ACCEPTED o FAILED), da confermare sulla scheda;
  - `COMPASS_EXTERNAL` e `COMPASS_AUTO_ROT` sulla scheda di oggi (la IST8310 è dichiarata interna dal 19/11);
  - che la scheda mandi davvero i codici 8-10 (ArduCopter V4.8.0-dev, come `master`);
  - la fiducia del rapporto alla prima calibrazione dopo l'avvio, prima di ogni controllo dell'orientamento;
  - se `xmag` di RAW_IMU è grezzo o corretto;
  - il disegno della maschera contro la realtà, ruotando un solo asse;
  - la correzione del raggio entro i limiti del firmware, da 1/1,5 a 1,5 (`COMPASS_MIN/MAX_SCALE_FACTOR` in `AP_Compass_config.h`, `master` e 4.7.3), oltre i quali arriva FAILED_RADIUS.
- **Joypad al posto della ricevente:** le verifiche (eco di RC_CHANNELS, «RC not found», failsafe) stanno nella tabella «Da verificare» di [Joypad_Sicurezza.md](Joypad_Sicurezza.md).
