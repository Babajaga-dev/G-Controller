# G-Controller, pagine di configurazione: piano di sviluppo

> **Registro dello sviluppo.** Questo piano è stato eseguito e resta come registro: il codice cita le sue decisioni e i suoi task, e le caselle dei passi non sono state spuntate. Il software com'è oggi (0.4.8) è descritto in [Analisi_G-Controller.md](Analisi_G-Controller.md), [PRODUCT.md](../PRODUCT.md), [DESIGN.md](../DESIGN.md) e nelle specifiche dei pezzi; le prove ancora da fare sulla scheda sono nelle liste `Verifica_*.md`.

> **Per chi esegue il piano (agente):** SOTTO-SKILL RICHIESTA: superpowers:subagent-driven-development (consigliata) oppure superpowers:executing-plans, un task alla volta. I passi usano le caselle (`- [ ]`) per tenere il conto.

**Obiettivo:** costruire le cinque pagine che oggi nella barra laterale dicono «Questa schermata arriva dopo»:
- **Telaio e verso della scheda** (pezzo `telaio`, prova 8.1 e 8.2);
- **Batteria** (pezzo `batteria`, prove 4.2, 4.3 e 9.5);
- **Failsafe** (pezzo `failsafe`, prova 9.6);
- **Parametri iniziali** (pezzo `iniziali`, prova 11, prima del volo);
- **Filtro notch** (pezzo `notch`, prova 11.5).

Ogni pagina mostra i suoi parametri con il valore della scheda, il consigliato e il perché, propone le modifiche e mostra il giudizio del suo pezzo. Il giudizio è lo stesso della Panoramica, preso dalla stessa sorgente.

**Architettura:**
- `gc-core` resta senza interfaccia. I calcoli sono puri e provati con i test:
  - `calc/initial.rs`: i parametri iniziali;
  - `calc/battery.rs`: la taratura della batteria e le soglie;
  - `calc/notch.rs`: la proposta del notch;
  - `failsafe.rs`: le azioni scritte per esteso.

  Le proposte con i «valori di prima» stanno in `config.rs`. I giudizi dei pezzi stanno in `checks.rs` (l'unico posto). Il worker pubblica i parametri scritti che aspettano un riavvio (`Shared::reboot_due`).
- **Nessuna scrittura nuova.** Una pagina di configurazione non scrive mai da sola. Manda le sue proposte alla pagina Parametri come modifiche non scritte (`Handoff::Edits`, la strada di «Carica da file», decisione 7 del [Piano_Joypad.md](Piano_Joypad.md)). Lì si scrivono con «Scrivi sulla scheda», con la revisione vecchio → nuovo, il controllo dell'armato nel worker e la rilettura che ci sono già. Il riavvio passa da `CalRequest::Reboot`, con i suoi controlli.
- `gc-app` riceve `config_ui.rs` (i pezzi comuni delle cinque pagine) e una pagina per pezzo in `pages/`.
- Il veicolo finto impara quello che serve per provare le pagine con `--sim`:
  - una batteria con il valore «vero» e i moltiplicatori;
  - i parametri del notch che compaiono alla rilettura dopo l'attivazione o solo dopo il riavvio (due modi del banco).

**Tecnologie:** come i piani di prima. Rust stable, `mavlink` 0.21 (dialetto ardupilotmega), `eframe`/`egui` 0.37, `crossbeam-channel`, `serde` + `toml`. **Nessuna crate nuova.**

**Spec:**
- [Analisi_G-Controller.md](Analisi_G-Controller.md): §4 (pezzi 1, 6, 7, 8, 9), §8 (sicurezza), §10 (aspetto);
- [`../PRODUCT.md`](../PRODUCT.md) e [`../DESIGN.md`](../DESIGN.md), in particolare «Lista "pronto al volo"», «Calibrazioni guidate» e «Do's and Don'ts»;
- `Docs/Piano_Prove_FC_RPi3.md` §4.2, §4.3, §8.1, §8.2, §9.5, §9.6, §11 e §11.3-§11.7 (nella cartella `Docs/` del progetto);
- `Docs/Analisi_Telaio_F450.md` §2bis.

Lo stato della scheda viene dai rapporti datati più recenti, non dal dump del 18/11:
- `Report_Prove_FC_RPi3.md` (29/11 e 01/12);
- `Report_Sensori_FC_RPi3.md` (30/11);
- Analisi_Telaio §2bis (`AHRS_ORIENTATION` 4 dal 30/11-01/12).

---

## Scelte da confermare

Sono scelte di prodotto: decide il proprietario. Le risposte arrivano come menu; la prima opzione è la consigliata. **I task sono scritti sulla consigliata**; per ogni scelta è indicato quali task cambiano con l'altra.

**S1. Che cosa può cambiare la pagina «Telaio e verso della scheda»?**
1. **(Consigliata)** Quad X fisso, solo verificato: se la scheda ha un'altra classe o un altro tipo, la pagina propone `FRAME_CLASS` 1 e `FRAME_TYPE` 1. Il verso si sceglie fra le 8 rotazioni in piano (`AHRS_ORIENTATION` 0-7), ognuna con il disegno, e si prova dal vivo alzando il muso. Gli offset dei sensori si inseriscono in centimetri. — *Motivo:* PRODUCT.md dice «Solo Quad X»; il verso è l'unica cosa del telaio che cambia con il montaggio.
2. Solo verifica, nessuna proposta: per cambiare qualcosa si va nei Parametri. — *Cambiano:* task 10 (niente scelta del verso, niente offset, niente proposte).
3. Anche la classe e il tipo si scelgono liberamente. — *Cambiano:* task 1 (il profilo ammette altri telai), task 10, e la riga «Solo Quad X» di PRODUCT.md (task 15). Contraddice la spec.

**S2. Come si tarano tensione e corrente della batteria (prove 4.2 e 4.3)?**
1. **(Consigliata)** Taratura guidata con il multimetro. La pagina fa la media di 5 s della lettura della scheda. Tu scrivi quello che leggi sul multimetro. G-Controller calcola il nuovo `BATT_VOLT_MULT` (un punto) e il nuovo `BATT_AMP_PERVLT`, con `BATT_AMP_OFFSET` se fai due punti con due carichi noti, e li propone. — *Motivo:* è la prova 4.2/4.3 come la descrive il piano delle prove, con il calcolo fatto da G-Controller su dati veri.
2. La pagina mostra solo i valori dal vivo; i moltiplicatori si scrivono a mano. — *Cambiano:* task 5 (niente calcoli della taratura), task 8 (niente batteria «vera» nel finto), task 11 (niente pannello di taratura).

**S3. Da dove vengono i «Parametri iniziali»?**
1. **(Consigliata)** Calcolati da G-Controller con le formule di Mission Planner («Initial Parameter Setup», `ConfigInitialParams.cs`), con l'elica e le celle prese dal profilo (10", 3S LiPo). Prima di proporre c'è l'anteprima delle differenze. — *Motivo:* è quello che chiede l'Analisi §4 (pezzo 8). Con 10" e 3S dà `MOT_THST_EXPO` 0,60, `INS_GYRO_FILTER` 42 Hz, `ATC_ACC_R/P_MAX` 1167 e `ATC_ACC_Y_MAX` 270 °/s².
2. Dalla tabella del wiki di ArduPilot («Setting the Aircraft up for Tuning», valori per 10"): 0,65, 40 Hz, 1100 e 200, scritti nel profilo come consigliati. — *Cambiano:* task 4 (tabella al posto delle formule) e task 13 (il testo delle regole).
3. Solo dal profilo, senza calcolo: i valori si scrivono a mano nel TOML. — *Cambiano:* task 4 (sparisce `calc/initial.rs`; il pezzo usa il confronto con i consigliati) e task 13 (niente regole).

**S4. Quando il pezzo «Parametri iniziali» è «Fatto»?**
1. **(Consigliata)** Quando i valori della scheda sono uguali al calcolo. Dopo l'AutoTune (prova 11.8) i valori cambiano e il pezzo diventa «Parziale» con la nota «diverso dal calcolo: normale dopo la messa a punto in volo». `MOT_THST_HOVER` non si giudica e non si propone (scelta del coordinatore, dal 03/12: si scosta da Mission Planner, che lo scrive a 0,2), perché la scheda lo impara in volo e un valore diverso da 0,2 può essere quello imparato. — *Motivo:* solo dati veri della scheda, nessun registro da tenere.
2. Quando G-Controller ha registrato su disco di averli scritti (un registro come quello degli ESC). Dopo resta «Fatto» anche se l'AutoTune li cambia. — *Cambiano:* task 4 (registro in `%APPDATA%` e giudizio dal registro), task 13 e task 15.

**S5. Il recinto (`FENCE_*`) nel pezzo «Failsafe»?**
1. **(Consigliata)** Il recinto si mostra, si spiega e si propone con i valori suggeriti da Mission Planner (`FENCE_ENABLE` 1, `FENCE_TYPE` 7, `FENCE_ACTION` 3, `FENCE_ALT_MAX` 120 m, `FENCE_RADIUS` 150 m), ma **non** entra nel giudizio del pezzo. È un consiglio: oggi il GPS è bloccato dal disturbo HW-13, e un recinto attivo può chiedere la posizione per armare (da verificare). — *Motivo:* «preciso ma non paranoico»; il pezzo non resta «Parziale» per una cosa che oggi non si può provare.
2. Il recinto entra nel giudizio con quei valori, come gli altri failsafe. — *Cambiano:* task 1 (i `FENCE_*` nei `params` del pezzo `failsafe`) e task 12.
3. Il recinto resta fuori dalla pagina (solo nei Parametri). — *Cambiano:* task 1 (nessuna voce `FENCE_*`), task 6 e task 12.

**S6. Come si imposta il filtro notch?**
1. **(Consigliata)** A mano, con l'aiuto della pagina. La pagina prepara il log delle vibrazioni (`INS_LOG_BAT_MASK` 1). Tu scrivi la frequenza in hover, ed eventualmente la minima, letta dall'analisi del log fatta fuori da G-Controller (per esempio con il Filter Review Tool web di ArduPilot). G-Controller calcola `INS_HNTCH_FREQ`, `_BW` e `_REF` da quella frequenza e dal `MOT_THST_HOVER` imparato dalla scheda, accende il notch su tutte le IMU (`INS_HNTCH_OPTS` bit 3) e propone. — *Motivo:* la scheda non ha i giri dei motori (niente DShot), e la FFT di bordo non c'era nel dump del 18/11 (`FFT_ENABLE` assente). L'analisi dei log è fuori dal primo passo (Analisi §3).
2. In più, quando la scheda ha la FFT di bordo (`FFT_ENABLE` presente), anche la via automatica: hover con la funzione ausiliaria 162 «Auto Throttle Notch Setup» comandata dal joypad. — *Cambiano:* task 7, task 8 (FFT nel finto) e task 14. Dipende dal piano del joypad (funzioni ausiliarie) e da una verifica sul firmware.

---

## Vincoli globali

Valgono per ogni task.

**Dati**
- **Solo dati veri.** Ogni valore a schermo viene da un messaggio MAVLink, da un parametro della scheda o da un calcolo di G-Controller su quei dati. Se il valore è ignoto o scaduto si mostra «—»: mai un numero inventato, mai una stima dei documenti presentata come dato (per esempio i «75-95 Hz» del §2bis non si mostrano).
- **Etichette** (`calib_ui::TagKind`):
  - ogni numero scelto da G-Controller (finestre di media, soglie dei consigli) porta «scelta della procedura» o «tolleranza della procedura»;
  - ogni numero scritto dall'utente (multimetro, frequenza dal log, misure degli offset, verso osservato) porta «osservazione dell'operatore».
- **Tre stati senza valore.** Un parametro che serve ed è senza valore si dice in tre modi, con le parole e le regole di `checks` (DESIGN «Lista "pronto al volo"»): «non letto», «in dubbio» o «assente sulla scheda». Non si confondono e non si inventano.
- **Un solo giudizio.** La pastiglia del pezzo in testa a ogni pagina è il `PieceReport` di `cx.pieces`, cioè lo stesso `checks::evaluate` della Panoramica. Nessuna pagina calcola un suo «fatto / da fare». Il giudizio di un pezzo cambia solo in `checks.rs`, con i suoi test in `tests/checks.rs`.
- **Profilo.** I valori consigliati e i dati del telaio stanno in `profile/seacontroller.toml`, ognuno con `why` e `source`, non nel codice.

**Scritture e sicurezza**
- **Scritture.** Si scrive solo a scheda disarmata, con conferma, rilettura e la possibilità di tornare al valore di prima:
  - le pagine propongono (`Handoff::Edits`) e la pagina Parametri scrive con i suoi controlli. Il worker rifiuta le scritture da armato (Analisi §8): nessuna scorciatoia;
  - ogni proposta tiene i «valori di prima» della scheda (`config::Before`), e «Riproponi i valori di prima» li ripropone per la stessa strada;
  - i parametri con `RebootRequired` nei metadati mostrano «Serve il riavvio» finché la scheda non si riavvia davvero (`Shared::reboot_due`). Il riavvio passa da `CalRequest::Reboot`, con le eliche tolte confermate, come nelle calibrazioni.
- **Preciso ma non paranoico.** Le buone pratiche sono consigli (`Condition::advice`, pastiglia «Consiglio» ambra), mai blocchi. Bloccano solo:
  - le regole di sicurezza (armato, identità della scheda non confermata, scrittura aperta, eliche per il riavvio);
  - i valori fuori dall'intervallo che il firmware accetta, quando un calcolo darebbe un numero che la scheda rifiuterebbe.
- **Nessuna proposta hardware.** L'elettronica della scheda è chiusa: nessun testo propone modifiche alla scheda. Un limite dell'hardware (per esempio il sensore di corrente che non vede il ramo degli ESC) si dice come fatto, con la sua fonte.

**Interfaccia**
- **Disposizione.** Nessun testo tagliato, eliso con i puntini o sovrapposto, in queste condizioni:
  - finestre 1360×860 e 1000×640 (`testkit::SIZES`);
  - tema scuro e chiaro;
  - scale 1,0, 1,25, 1,5 e 2,0 (`testkit::SCALES`).

  Si controlla con `testkit::check` in un test di fotografie per pagina. Le righe vanno a capo o cambiano disposizione.
- **Colori.** Lo stato non si dice mai con il solo colore: verde, ambra e rosso sempre con icona e parola. Ciano o blu = valore impostato o selezionato; magenta = consigliato (DESIGN «La Legenda Fissa»).
- **Lingua e numeri.** Testi a schermo in italiano, virgola decimale, segno meno «−» (U+2212), unità accanto a ogni numero.

**Lavoro e prove**
- **Nessuna crate nuova** senza l'approvazione del proprietario. Questo piano non ne chiede.
- **Debito tecnico zero.** Niente TODO, niente codice morto, nessun avviso di clippy. Un `#[expect(dead_code)]` che il task rende inutile si toglie nello stesso task. I documenti si allineano nel task che cambia il comportamento.
- **Prove senza rete, dispositivi veri o `%APPDATA%`.** Le prove del core usano elenchi di parametri (`HashMap<String, f32>`), `ParamStore` costruiti nei test e il veicolo finto su `memory_pair` o UDP locale come oggi. Le prove dell'interfaccia usano `testkit`.
- **Controllo del task** (da `G-Controller/`):
  - i test nominati nel task (`cargo test -p <crate> --test <file>` o `--lib <modulo>`);
  - `cargo clippy --workspace --all-targets -- -D warnings`;
  - `cargo fmt --check`.

  La suite completa (`cargo test --workspace`) si fa solo all'unione in master. Prima di ogni compilazione si controlla la RAM libera (al massimo 5 agenti che compilano).
- **Git.** Ramo `g-config` da master. Commit a fine task con `git add` dei percorsi espliciti, mai `git add -A`. Ogni commit si chiude con la riga `Co-Authored-By` della sessione. All'unione in master, versione, MSI e push li gestisce l'orchestratore secondo le regole del progetto.

## Punti di attenzione (Review Focus)

Cinque casi che la spec implica e che nessun test di base esercita. Ognuno ha il suo test nel task che possiede il codice.

1. **Il valore della scheda cambia dopo la proposta** (un'altra GCS, uno script, una rilettura). Ci si aspetta che «Riproponi i valori di prima» riproponga solo i nomi che valgono ancora il valore scritto da noi, e che dica quali ha lasciato perché cambiati altrove. Test: `revert_skips_values_changed_elsewhere` (task 2).
2. **La lettura della batteria si ferma o è nulla durante la media** (Wi-Fi, BATTERY_STATUS fermo, corrente −1). Ci si aspetta nessun moltiplicatore calcolato, la riga a «—» e il motivo. Test: `stale_or_missing_samples_do_not_average`, `zero_board_reading_is_refused` (task 5).
3. **I parametri del notch non esistono finché il notch è spento** (compaiono dopo `INS_HNTCH_ENABLE` 1 e il riavvio). Ci si aspetta «assenti sulla scheda» con i nomi, «rileggi i parametri; se mancano ancora, riavvia la scheda» (senza assicurare che serva il riavvio: dopo ENABLE 1 possono comparire già alla rilettura) e il pulsante «Rileggi i parametri», mai «non letto» per sempre. Test: `notch_params_appear_after_enable_and_reboot_by_default` e `with_the_switch_the_notch_params_appear_on_reread_and_are_writable` (task 8), `enabled_notch_without_its_params_says_reboot` (task 7).
4. **Un riavvio non visto e una riconnessione.** Una riconnessione senza riavvio della scheda non deve togliere «Serve il riavvio»; un riavvio riconosciuto sì. Test: `reconnect_without_reboot_keeps_reboot_due`, `board_reboot_clears_reboot_due` (task 3).
5. **Valori che la pagina non sa disegnare o tradurre:** `AHRS_ORIENTATION` non in piano (per esempio 8, Roll180), un'azione di failsafe che la tabella italiana non ha (firmware più nuovo). Ci si aspetta il nome dei metadati con la nota «nome del firmware, senza traduzione», nessun disegno inventato, nessun panico e la scelta del verso spenta. Test: `non_flat_orientation_is_named_not_drawn` (task 10), `unknown_action_uses_the_metadata_name` (task 6).

## Decisioni prese senza l'utente

Prese con la regola «la scelta più sicura e tecnicamente migliore». Ognuna va confermata alla revisione del piano.

1. **Le pagine propongono, i Parametri scrivono.** È la stessa strada del joypad (decisione 7 del suo piano): una sola coda di scrittura, una sola revisione e un solo controllo dell'armato. Il pulsante «Proponi ai Parametri» manda `Handoff::Edits { from: <titolo della pagina>, values }` e apre la pagina Parametri (`cx.goto = Some("parametri")`). Il primo task che usa `Handoff::Edits` toglie il suo `#[expect(dead_code)]`. Se la pagina del joypad (task 20 del suo piano) è già unita, si toglie quello che resta.
2. **I «valori di prima» vivono nella pagina, per la sessione.** Si prendono dalla scheda quando la proposta parte (`config::Before`). Chiudendo G-Controller si perdono: la pagina consiglia «Salva i parametri in un file» (la funzione dei Parametri) prima di proporre più di 5 modifiche, la stessa soglia della revisione. Non si scrive niente su disco.
3. **Nomi del firmware 4.8 (master).** Verificati su `apm.pdef.json` (autotest, 30/11) e sulla lettura della scheda del 18/11 (vedi «Fatti del firmware»). Nell'Analisi §4 il piano corregge:
   - `GPS_POS1_*` → `GPS1_POS_*`;
   - `ATC_ACCEL_*` → `ATC_ACC_R_MAX`, `ATC_ACC_P_MAX`, `ATC_ACC_Y_MAX` (in °/s², non in centigradi);
   - l'`ACRO_YAW_P` di Mission Planner non esiste più (c'è `ACRO_Y_RATE`) e si esclude: niente conversioni inventate.
4. **Parametri iniziali senza batteria né recinto.** Le soglie della batteria calcolate da Mission Planner (11,0 / 10,8 / 10,5 V per 3S) non entrano nel pezzo 8: la batteria è del pezzo 6, con le scelte del proprietario del 01/12 (11,3 / 10,5 / 10,2). Neanche le «impostazioni suggerite» di Mission Planner entrano nel pezzo 8: batteria e recinto sono del pezzo 7. `MOT_BAT_VOLT_MAX/MIN` restano nel pezzo 6, che li ha già: le formule danno gli stessi 12,6 e 9,9 V. Così ogni parametro ha un solo giudice.
5. **Arrotondamenti come Mission Planner.** `Math.Round` di C# arrotonda al pari sui mezzi; `RoundTo(x, −2)` arrotonda alle centinaia. Gli `ATC_ACC_*` di Mission Planner sono in centigradi e si scrivono divisi per 100 sui nomi nuovi.
6. **Una posizione scritta, tre calcolate (Configurazione 17, 05/12).** Le due IMU e l'antenna del GNSS (patch di bordo) stanno sulla stessa scheda ma in punti diversi (sul PCB la seconda IMU sta 4,4 cm più avanti della prima, e la patch dall'altro lato): una posizione sola per tutti e tre sarebbe falsa. L'utente scrive dove sta il punto O, il centro della piastra blu del case alla quota della faccia superiore della FC, rispetto al baricentro (X avanti, Y destra, Z giù, in cm a schermo, in m sulla scheda). G-Controller somma a O i tre offset fissi della scheda e propone nove valori diversi a `INS_POS1_*`, `INS_POS2_*` e `GPS1_POS_*`, arrotondati al mm. Gli offset fissi (cm da O: prima IMU −0,54; 1,08; −0,04, seconda IMU 3,89; 1,82; −0,04, antenna GNSS 0,21; −1,08; −0,35) stanno nel profilo della scheda, sezione `[sensor_offsets]` di `profile/seacontroller.toml`, con la fonte (coordinate Altium di `FC_Board_Manual.PcbDoc` e montaggio di `genera_case_fc.py` v4, scheda girata di 180°). Il limite di ±500 cm vale sulla posizione scritta e su ognuna delle tre calcolate: se una esce, non si propone e la pagina dice quale. La pagina mostra le tre posizioni prima di «Proponi gli offset», con «—» dove il campo non è valido. Gli offset non entrano nel giudizio del pezzo 1: tutti a 0 danno il consiglio «Offset dal baricentro non inseriti (prova 8.2)».
7. **La verifica del verso è un'osservazione.** La pagina chiede «Alza il muso del drone» e mostra il beccheggio di ATTITUDE dal vivo (positivo = muso in su) e il drone di `drone.rs` che lo segue. L'esito «il disegno si muove come il drone» è dell'operatore e non entra nel giudizio.
8. **Taratura della batteria:**
   - media su 5 s di BATTERY_STATUS (batteria 0), con almeno 8 campioni freschi (scelte della procedura);
   - due punti di corrente distanti almeno 0,5 A (tolleranza della procedura); con un punto solo cambia solo `BATT_AMP_PERVLT`;
   - formula del firmware (`AP_BattMonitor_Analog.cpp`, master): V = (Vpin − `BATT_VLT_OFFSET`) × `BATT_VOLT_MULT` e I = (Vpin − `BATT_AMP_OFFSET`) × `BATT_AMP_PERVLT`. Quindi il nuovo moltiplicatore della tensione è il vecchio × V(multimetro) / V(scheda), qualunque sia l'offset.
9. **Il sensore di corrente vede solo il ramo della FC.** Gli ESC hanno un XT60 a parte (Report_Prove, 01/12: «il sensore di corrente resta a 0,04 A: non vede il ramo degli ESC»). La pagina Batteria lo dice con la fonte (nota del profilo), e non propone i failsafe sulla capacità (`BATT_LOW_MAH`, `BATT_CRT_MAH`): i mAh consumati non contano i motori.
10. **Notch** (con S6 consigliata):
    - in hover: `INS_HNTCH_FREQ` = frequenza in hover, `INS_HNTCH_BW` = metà della frequenza in hover, `INS_HNTCH_REF` = `MOT_THST_HOVER` letto;
    - con una frequenza minima: `INS_HNTCH_FREQ` = minima e `INS_HNTCH_REF` = `MOT_THST_HOVER` × (minima / hover)² (wiki «Throttle Based Dynamic Notch»);
    - `INS_HNTCH_MODE` 1, e il bit 3 di `INS_HNTCH_OPTS` acceso con gli altri bit lasciati come sono;
    - `INS_HNTCH_HMNCS` e `INS_HNTCH_ATT` non si toccano: si mostrano spiegati.
11. **`AHRS_ORIENTATION` consigliato resta 4.** È già nel profilo, e il pezzo 1 lo giudica già (`vs_recommended`). La scelta del verso propone un altro valore solo se lo chiede l'utente, e il giudizio lo dirà diverso dal consigliato.
12. **Pagine registrate subito.** Il task 9 registra le cinque pagine con il corpo «Questa schermata arriva dopo» (`pages::coming_later`); i task 10-14 lo sostituiscono. Così i task delle pagine non toccano `pages/mod.rs`.

## Fatti del firmware usati dal piano

Fonte: `crates/gc-core/data/apm.pdef.json` (autotest di ArduPilot da master, 30/11/2026), la lettura della scheda del 18/11 (`params_2026-11-18.txt`, solo per sapere quali nomi ha) e le pagine ufficiali citate. «Da verificare» = non confermato sulla scheda o sul sorgente di master.

| Parametri | Unità e intervallo (metadati) | Note |
|---|---|---|
| `FRAME_CLASS`, `FRAME_TYPE` | valori; riavvio | 1 = Quad, 1 = X |
| `AHRS_ORIENTATION` | valori 0-7 in piano (None, Yaw45 … Yaw315), poi rollio e beccheggio | Sulla scheda 4 dal 30/11 (Analisi_Telaio §2bis) |
| `INS_POS1_*`, `INS_POS2_*`, `GPS1_POS_*` | m, da −5 a 5, passo 0,01 | Sulla scheda ci sono `GPS1_POS_*`; i `GPS_POS1_*` dei metadati sono il nome vecchio |
| `BATT_MONITOR` | valori; riavvio | 4 = tensione e corrente analogiche |
| `BATT_VOLT_MULT`, `BATT_AMP_PERVLT` (A/V), `BATT_AMP_OFFSET` (V), `BATT_VLT_OFFSET` (V) | — | Sulla scheda 15,7 e 27,32 (Report_Sensori §3) |
| `BATT_CAPACITY`, `BATT_LOW_MAH`, `BATT_CRT_MAH`, `BATT_ARM_MAH` | mAh, passo 50 | — |
| `BATT_ARM_VOLT`, `BATT_LOW_VOLT`, `BATT_CRT_VOLT` | V | — |
| `BATT_LOW_TIMER` | s, 0-120 | — |
| `BATT_FS_VOLTSRC` | 0 grezza, 1 compensata | — |
| `BATT_FS_LOW_ACT`, `BATT_FS_CRT_ACT` | valori 0-7 | 0 solo avviso, 1 Land, 2 RTL … |
| `MOT_BAT_VOLT_MAX/MIN` | V, 6-53 | — |
| `FS_THR_ENABLE` (0-7), `FS_THR_VALUE` (µs) | — | — |
| `FS_GCS_ENABLE` (0-7), `FS_GCS_TIMEOUT` (s) | — | — |
| `FS_OPTIONS` | bit 0-5 | — |
| `FS_EKF_ACTION` (0-3), `FS_EKF_THRESH` (0-1) | — | — |
| `FENCE_ENABLE`, `FENCE_TYPE` (bit 0-3), `FENCE_ACTION` (0-5) | — | — |
| `FENCE_ALT_MAX` | m, 10-1000 | — |
| `FENCE_RADIUS` | m, 30-10000 | — |
| `FENCE_MARGIN` | m, 1-10 | — |
| `MOT_THST_EXPO` | −1 … 1 | — |
| `MOT_THST_HOVER` | 0,125-0,6875 | Sulla scheda 0,35 il 18/11 con `MOT_HOVER_LEARN` 2. Che 0,35 sia il valore di fabbrica è da verificare su master |
| `INS_GYRO_FILTER`, `INS_ACCEL_FILTER` | Hz, 0-256 | — |
| `ATC_RAT_{RLL,PIT,YAW}_FLT{D,T,E}` | Hz | — |
| `ATC_ACC_{R,P}_MAX` | °/s², 0-1800 | — |
| `ATC_ACC_Y_MAX` | °/s², 0-720 | — |
| `ATC_THR_MIX_MAN` | 0,1-0,9 | — |
| `INS_HNTCH_ENABLE`, `_MODE` (0-5; 1 = gas) | — | Gli altri `INS_HNTCH_*` compaiono dopo ENABLE 1, alla rilettura o solo dopo il riavvio (wiki «Notch Filtering»; da verificare al banco) |
| `INS_HNTCH_FREQ` | Hz, 10-495 | — |
| `INS_HNTCH_BW` | Hz, 5-250 | — |
| `INS_HNTCH_REF` | 0-1; riavvio | — |
| `INS_HNTCH_FM_RAT` | 0,1-1 | — |
| `INS_HNTCH_ATT` | dB, 5-50 | — |
| `INS_HNTCH_HMNCS` | bit; riavvio | — |
| `INS_HNTCH_OPTS` | bit; riavvio; bit 3 = tutte le IMU | — |
| `INS_LOG_BAT_MASK` | bit IMU; riavvio | — |
| `INS_LOG_BAT_OPT` | bit 0 frequenza del sensore, 1 dopo il filtro, 2 prima e dopo | — |
| `FFT_ENABLE` | riavvio | Assente nel dump del 18/11: la FFT di bordo non è nella build. Da verificare sulla 4.8.0-dev di oggi |

**Formule dei parametri iniziali** (`ArduPilot/MissionPlanner`, `GCSViews/ConfigurationView/ConfigInitialParams.cs`, master letto il 03/12/2026; *p* = pollici dell'elica):

| Parametro | Formula | 10", 3S LiPo |
|---|---|---|
| `MOT_THST_EXPO` | min(round(0,15686·ln *p* + 0,23693; 2); 0,80) | 0,60 |
| `INS_GYRO_FILTER` | max(20; round(289,22·*p*^−0,838)) | 42 Hz |
| `ATC_RAT_RLL/PIT_FLTD`, `_FLTT`, `ATC_RAT_YAW_FLTT` | max(10; filtro del giroscopio / 2) | 21 Hz |
| `ATC_RAT_RLL/PIT_FLTE`, `ATC_RAT_YAW_FLTD` | 0 | 0 |
| `ATC_RAT_YAW_FLTE` | 2 | 2 Hz |
| `ATC_ACC_P_MAX` = `ATC_ACC_R_MAX` | max(10000; RoundTo(−2,613267·*p*³ + 343,39216·*p*² − 15083,7121·*p* + 235771; −2)) / 100 | 1167 °/s² |
| `ATC_ACC_Y_MAX` | max(8000; RoundTo(−900·*p* + 36000; −2)) / 100 | 270 °/s² |
| `INS_ACCEL_FILTER` | 10 | 10 Hz |
| `ATC_THR_MIX_MAN` | 0,1 | 0,1 |
| `MOT_THST_HOVER` | 0,2 | 0,2 |

Celle (dalla tendina di Mission Planner): LiPo 4,2 / 3,3 V, LiPoHV 4,35 / 3,3 V, LiIon 4,1 / 2,8 V. La tabella del wiki («Setting the Aircraft up for Tuning») per 10" dà invece 0,65, 40 Hz, 1100 e 200: è la scelta S3.

**Da verificare** (vanno nella verifica al banco del task 16 o nel sorgente di master prima del task che li usa):
- che con il notch in modo 1 il centro sia `FREQ` × √(gas / `REF`), limitato da `FM_RAT` (il task 7 lo legge su master prima di scrivere i test);
- che un recinto attivo chieda la posizione per armare;
- che la tensione letta dalla FC sia quella della batteria dei motori in volo (due XT60).

## Dipendenze, esclusioni e dopo questo piano

- **Dipende da:**
  - base e calibrazioni (`calib_ui`, `BoardState`, `CalRequest::Reboot`, `drone.rs`, `testkit`), già in master 0.2.5;
  - la pagina Parametri con `Handoff::Edits`.

  Non dipende dalla pagina del joypad. Se il piano del joypad arriva prima, il pezzo 7 legge già i suoi parametri: `FS_GCS_*`, `FS_OPTIONS` e `RC_FS_TIMEOUT` stanno in tutti e due i pezzi e hanno lo stesso consigliato del profilo, quindi un solo giudizio per nome.
- **Fuori da questo piano:**
  - l'analisi dei log e la FFT dentro G-Controller (Analisi §3: i log sono dopo il primo passo);
  - CompassMot (piano delle calibrazioni);
  - l'AutoTune (prova 11.8);
  - i failsafe di dead reckoning, crash e vibrazioni (`FS_DR_*`, `FS_CRASH_CHECK`, `FS_VIBE_ENABLE`): non sono nella spec del pezzo 7 e restano nei Parametri.
- **Dopo:** la scelta S6-2, se il proprietario la vuole e la scheda ha la FFT.

## Parallelismo

I gruppi partono in ordine. I task di un gruppo non toccano gli stessi file e possono girare insieme su rami separati, da unire a fine gruppo. Fra parentesi i task da cui dipendono.

| Gruppo | Task | Note |
|---|---|---|
| G1 | 1, 2, 3 | 1 profilo, 2 `config.rs`, 3 `link.rs` |
| G2 | 4 (1), 5, 6 (1) | 4 `calc/initial.rs` e `checks.rs`; 5 `vehicle.rs` e `calc/battery.rs`; 6 `failsafe.rs` |
| G3 | 7 (4), 9 (2, 3) | 7 tocca `checks.rs` dopo il 4; 9 `config_ui.rs` e `pages/mod.rs` |
| G4 | 8 (3, 5, 7) | `sim/` |
| G5 | 10 (9), 11 (5, 8, 9), 12 (6, 9) | tre pagine, tre file |
| G6 | 13 (4, 9), 14 (7, 8, 9) | |
| G7 | 15 | documenti e Panoramica |
| G8 | 16 | al banco, con il proprietario |

Proprietà dei file condivisi:
- `checks.rs` e `tests/checks.rs`: solo i task 4, 7 e 15;
- `profile/seacontroller.toml` e `profile.rs`: solo il task 1;
- `link.rs`: solo il task 3;
- `pages/mod.rs`: solo il task 9;
- `sim/mod.rs`: solo il task 8;
- `DESIGN.md` e `Analisi_G-Controller.md`: solo il task 15.

## Struttura dei file

```
G-Controller/
  profile/seacontroller.toml           [airframe], nota della corrente, consigliati del recinto, gruppi (task 1)
  crates/gc-core/
    src/profile.rs                     Airframe, Chemistry, Board::current_note (task 1)
    src/config.rs                      proposte e valori di prima (task 2)
    src/link.rs                        Shared::reboot_due (task 3)
    src/calc/initial.rs                parametri iniziali (task 4)
    src/calc/battery.rs                media, taratura, soglie (task 5)
    src/vehicle.rs                     Battery con corrente e consumo (task 5)
    src/failsafe.rs                    azioni per esteso, opzioni, consigli (task 6)
    src/calc/notch.rs                  proposta del notch (task 7)
    src/checks.rs                      pezzi iniziali e notch (task 4, 7)
    src/sim/…                          batteria «vera», notch dopo il riavvio (task 8)
    tests/config.rs, tests/checks.rs, tests/link.rs, tests/sim_config.rs
  crates/gc-app/src/
    config_ui.rs                       pezzi comuni delle pagine di configurazione (task 9)
    pages/telaio.rs                    (task 10)
    pages/batteria.rs                  (task 11)
    pages/failsafe.rs                  (task 12)
    pages/iniziali.rs                  (task 13)
    pages/notch.rs                     (task 14)
  Docs/Verifica_al_banco_configurazione.md   (task 16)
```

---

### Task 1: Profilo: telaio, batteria, recinto e gruppi

**File:**
- Modifica: `profile/seacontroller.toml`, `crates/gc-core/src/profile.rs`
- Test: `crates/gc-core/tests/profile_meta.rs` e i test interni di `profile.rs`

**Interfacce:**
- Produce:
  - `#[derive(Debug, Clone, Copy, PartialEq, Deserialize)] pub enum Chemistry { LiPo, LiPoHv, LiIon }` (in TOML `"LiPo"`, `"LiPoHV"`, `"LiIon"`), con `pub fn cell_volts(self) -> (f32, f32)` (massima, minima): (4,2, 3,3), (4,35, 3,3), (4,1, 2,8);
  - `pub struct Airframe { pub prop_in: f32, pub cells: u8, pub chemistry: Chemistry, pub source: String }`;
  - `Profile::airframe: Airframe`;
  - `Board::current_note: Option<String>`.

**Regole da fissare:**
- `[airframe]`: `prop_in = 10.0`, `cells = 3`, `chemistry = "LiPo"`, `source = "Analisi_Telaio_F450.md §2bis (eliche 1045, LiPo 3S)"`.
- `current_note` in `[board]`: «Il sensore di corrente vede solo il ramo della FC: gli ESC hanno un XT60 a parte (Report_Prove_FC_RPi3.md, 01/12)».
- `from_toml` rifiuta (nuove voci di `ProfileError`):
  - `prop_in` ≤ 0;
  - `cells` 0;
  - un campo sconosciuto in `[airframe]`.
- Consigliati del recinto (con S5-1 **non** nei `params` del pezzo `failsafe`): `FENCE_ENABLE` 1, `FENCE_TYPE` 7, `FENCE_ACTION` 3, `FENCE_ALT_MAX` 120, `FENCE_RADIUS` 150, con `source = "Mission Planner, impostazioni suggerite (ConfigInitialParams.cs) · da verificare"` e `verify = true`.
- Nuovi `[[group]]` per il filtro della pagina Parametri:
  - «Telaio e verso»: `FRAME_*`, `AHRS_ORIENTATION`, `INS_POS1_*`, `INS_POS2_*`, `GPS1_POS_*`;
  - «Failsafe»: i `params` del pezzo, `FS_THR_VALUE`, `FS_EKF_THRESH`, `BATT_LOW_TIMER`, `BATT_FS_VOLTSRC` e i `FENCE_*` del pannello;
  - «Parametri iniziali»: i nomi della tabella delle formule;
  - «Filtro notch»: `INS_HNTCH_*`, `INS_LOG_BAT_MASK`, `INS_LOG_BAT_OPT`, `MOT_THST_HOVER`, `MOT_HOVER_LEARN`.
- Il pezzo `telaio` non cambia i suoi `params` (decisione 6).

- [ ] **Passo 1:** test che devono fallire:
  - in `profile.rs`:
    - `embedded_profile_has_the_airframe`: 10, 3, `LiPo`, `cell_volts() == (4.2, 3.3)`;
    - `airframe_rejects_zero_cells_and_props` (due TOML ridotti);
    - `airframe_rejects_unknown_fields`;
  - in `tests/profile_meta.rs` (già controlla i nomi): `every_group_and_recommended_name_is_in_the_metadata` copre anche i nuovi nomi; `fence_is_recommended_but_not_judged`: i `FENCE_*` hanno un consigliato e non sono nei `params` di nessun pezzo.
- [ ] **Passo 2:** `cargo test -p gc-core --lib profile --test profile_meta`: FAIL.
- [ ] **Passo 3:** implementa con le firme sopra.
- [ ] **Passo 4:** controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: profilo con telaio, batteria e recinto per le pagine di configurazione`.

### Task 2: Proposte e valori di prima

**File:**
- Crea: `crates/gc-core/src/config.rs` (e `pub mod config;` in `lib.rs`)
- Test: `crates/gc-core/tests/config.rs`

**Interfacce:**
- Consuma: `checks::{ParamLookup, Doubt}`, `params::same_value`, `link::{BoardIdentity, BoardUid}`.
- Produce:
  - `#[derive(Debug, Clone, Copy, PartialEq)] pub enum Hold { NotRead, InDoubt(Doubt), Absent, NotFinite, BoardNotFinite }`: perché un nome della proposta non si può proporre (`NotFinite`: il valore voluto è NaN o infinito; `BoardNotFinite`: il valore letto dalla scheda è NaN o infinito, quindi non noto, e non diventa mai il «prima» di una modifica);
  - `#[derive(Debug, Clone, PartialEq)] pub struct Change { pub name: String, pub before: f32, pub after: f32, pub proposed: Vec<f32> }` (`proposed`: tutti i valori proposti per il nome da quando si tiene `before`, `after` è l'ultimo; in un `Plan` è il solo `after`);
  - `#[derive(Debug, Clone, Default, PartialEq)] pub struct Plan { pub changes: Vec<Change>, pub same: Vec<String>, pub held: Vec<(String, Hold)> }`;
  - `pub fn plan(wanted: &[(String, f32)], params: &dyn ParamLookup) -> Plan`;
  - `impl Plan { pub fn values(&self) -> Vec<(String, f32)> }`: le sole modifiche, per `Handoff::Edits`;
  - `#[derive(Debug, Clone, PartialEq)] pub struct Before { pub taken_at: std::time::SystemTime, pub board: BoardIdentity, pub changes: Vec<Change> }`, da `Before::of(plan: &Plan, at: SystemTime, board: Option<BoardIdentity>) -> Option<Before>` (`None` se l'identità manca o non ha l'UID confermato, `BoardUid::Known`), e `Before::merge(&mut self, newer: Before)` per una proposta nuova sulla stessa scheda (per ogni nome resta il `before` più vecchio, `after` diventa l'ultimo e `proposed` si allunga; un nome non esce mai, perché una proposta può non essere scritta);
  - `#[derive(Debug, Clone, Default, PartialEq)] pub struct Revert { pub refused: Option<Refusal>, pub values: Vec<(String, f32)>, pub changed_elsewhere: Vec<String>, pub not_written: Vec<String>, pub held: Vec<(String, Hold)> }`;
  - `#[derive(Debug, Clone, Copy, PartialEq)] pub enum Refusal { BoardNotConfirmed, OtherBoard }` con `pub fn refusal_text(r: Refusal) -> &'static str`;
  - `impl Before { pub fn revert(&self, params: &dyn ParamLookup, board: Option<BoardIdentity>) -> Revert }`: la scheda collegata adesso.

**Regole da fissare:**
- `plan`:
  - un nome con lo stesso valore (`same_value` con il tipo letto) va in `same`;
  - un nome senza valore va in `held`, con le regole di `checks::without_value`: in dubbio se `doubt` lo dice, non letto se lo scaricamento non è completo, altrimenti assente;
  - un valore voluto non finito va in `held` con `Hold::NotFinite`, prima di ogni altro controllo;
  - un nome ripetuto in `wanted` conta una volta, con l'ultimo valore voluto;
  - non si propone mai un nome in `held`.
- `revert`: se `board` non ha l'UID confermato (`Refusal::BoardNotConfirmed`) o non è uguale a quella di `Before` (`Refusal::OtherBoard`) non si ripropone niente e `refused` dice perché; altrimenti, per ogni `Change` di `before`:
  - il valore attuale è uguale a `before` → `not_written` (la scrittura non è avvenuta o è già tornata: niente da riproporre, e si dice);
  - è uguale a uno qualunque dei `proposed` → l'abbiamo scritto noi: torna a `before`;
  - è diverso da tutti → `changed_elsewhere`;
  - è senza valore → `held`.

- [ ] **Passo 1:** test che devono fallire, in `tests/config.rs` (elenchi `HashMap` e un `ParamStore` con una scrittura aperta):
  - `plan_splits_changes_same_and_held`: `FRAME_CLASS` 1 voluto 1 → `same`; `AHRS_ORIENTATION` 0 voluto 4 → `Change{before: 0, after: 4}`; un nome mancante con scaricamento completo → `Hold::Absent`;
  - `plan_never_proposes_a_value_in_doubt`: un nome con scrittura aperta → `InDoubt(Writing)` e niente in `values()`;
  - `revert_returns_only_what_we_wrote`: dopo la scrittura, `revert` ripropone 0 per `AHRS_ORIENTATION`;
  - `before_needs_a_confirmed_board`, `revert_refuses_another_board_or_an_unconfirmed_one`, `plan_never_proposes_a_value_that_is_not_finite`, `plan_keeps_the_last_of_a_repeated_name`;
  - `revert_skips_values_changed_elsewhere` (Review Focus 1): la scheda ora vale 2 → `changed_elsewhere == ["AHRS_ORIENTATION"]` e `values` vuoto; la scheda vale ancora 0 → `not_written`.
- [ ] **Passo 2:** `cargo test -p gc-core --test config`: FAIL.
- [ ] **Passo 3:** implementa. `without_value` resta privata in `checks`: `checks::without_value` e `config` usano la stessa regola (`config::known`, `pub(crate)`), e un test (`hold_matches_checks_words`) controlla che i tre casi diano le stesse parole di `checks` («non letto», «in dubbio», «assente sulla scheda»), con `pub fn hold_text(h: Hold) -> &'static str`.
- [ ] **Passo 4:** controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: proposte di parametri con i valori di prima`.

### Task 3: Parametri scritti che aspettano il riavvio

**File:**
- Modifica: `crates/gc-core/src/link.rs`, `crates/gc-core/src/params/mod.rs` (il segno del dubbio sull'esito)
- Test: `crates/gc-core/tests/link.rs`; interni a `link.rs` e a `params/mod.rs`

**Interfacce:**
- Consuma: `params::WriteOutcome` (`Confirmed`, `LateReadback`, `Uncertain`), `params::Closed` (l'esito con `doubted`, da `ParamStore::take_outcomes`), `params::meta::MetaDb::embedded()` (`reboot_required`), il riconoscimento del riavvio del worker (`on_reboot` e il riavvio tenuto in attesa della versione).
- Produce: `Shared::reboot_due: std::collections::BTreeSet<String>`, i nomi con `reboot_required` scritti dall'ultimo riavvio della scheda di cui si sa che la scheda ha il valore nuovo.

**Regole da fissare:**
- Un nome entra quando si **sa** che la scheda ha il valore nuovo:
  - con un esito `Confirmed`;
  - con un `LateReadback` che rilegge il valore voluto (una scrittura chiusa senza rilettura, poi riletta), anche quando è la risposta alla rilettura chiesta per nome (è della scheda).

  Non entra un valore in dubbio (`Closed::doubted`: può essere la copia di una risposta di prima, anche con il nome già incerto e quindi senza un `Uncertain` nuovo), né `Mismatch`, `Refused`, `Timeout`, `Interrupted` o un `LateReadback` con un altro valore: la scheda non ha il valore nuovo, o non si sa.
- L'insieme si svuota:
  - quando l'orologio della scheda torna indietro, anche con il riavvio tenuto in attesa della versione (la scheda è ripartita comunque);
  - quando il worker riconosce un riavvio (`on_reboot`);
  - quando cambia la scheda (UID o SYSID diversi);
  - con un `Connect` o un `Disconnect`, dopo cui non si sa più se la scheda è la stessa né se è ripartita (solo dati veri).

  Non si svuota per una riapertura del collegamento o un `Lost` senza riavvio.
- Un nome senza metadati non entra (non si sa).
- Le scritture ancora aperte quando la scheda riparte si chiudono senza rilettura, e in nessun caso entrano: al riavvio tenuto in attesa della versione come alla ripresa (`Timeout`, o l'esito già fissato se congelate; una risposta dopo è una rilettura tardiva `LateReadback`, che non dice se il valore è stato scritto prima del riavvio o dopo); al riavvio riconosciuto subito le chiude `mark_stale` (una congelata finisce `Interrupted`), l'elenco si riscarica e una risposta dopo non è un esito.
- Un nome riscritto al valore in uso resta: il valore in uso dall'avvio non si conosce.
- Vuoto vuol dire «nessuna scrittura da riavviare vista da questo collegamento», non «la scheda non deve ripartire». Finché l'identità della scheda non è confermata l'insieme è un dato di prima.

- [ ] **Passo 1:** test che devono fallire, in `tests/link.rs` con il veicolo finto:
  - `confirmed_reboot_param_is_due`: `SetParam FRAME_CLASS 1` confermato → `reboot_due == {"FRAME_CLASS"}`; `SetParam BATT_LOW_VOLT 10.5` confermato → resta un solo nome;
  - `refused_write_is_not_due`: con `ignore_param_sets(true)` e scadenza → insieme vuoto;
  - `board_reboot_clears_reboot_due` (Review Focus 4): `reboot_board()` → vuoto;
  - `reconnect_without_reboot_keeps_reboot_due` (Review Focus 4): `drop_link(3,5 s)` → il nome resta;

  e interne al worker (`link.rs`, nomi con `reboot_due`) per il riavvio tenuto, le riletture tardive e per nome, il nome già incerto, la scrittura aperta al riavvio e il cambio di scheda; in `params/mod.rs` (nomi con `doubted`) il segno del dubbio.
- [ ] **Passo 2:** `cargo test -p gc-core --test link _due`, `cargo test -p gc-core --lib reboot_due` e `cargo test -p gc-core --lib doubted`: FAIL prima del codice, tranne `a_reread_by_name_with_the_wanted_value_is_reboot_due` e `a_write_open_at_a_reboot_is_closed_and_not_reboot_due`, che fissano comportamenti già giusti e erano già verdi.
- [ ] **Passo 3:** implementa nel punto in cui il worker registra gli esiti in `write_log`.
- [ ] **Passo 4:** controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: parametri scritti che aspettano il riavvio della scheda`.

### Task 4: Calcolo dei parametri iniziali e giudizio del pezzo 8

**File:**
- Crea: `crates/gc-core/src/calc/initial.rs` (e `pub mod initial;` in `calc/mod.rs`)
- Modifica: `crates/gc-core/src/checks.rs` (ramo `PieceKind::Iniziali` e `inputs`)
- Test: interni a `calc/initial.rs`; `crates/gc-core/tests/checks.rs`

**Interfacce:**
- Consuma: `profile::{Airframe, Chemistry}` (task 1).
- Produce:
  - `#[derive(Debug, Clone, PartialEq)] pub struct InitialValue { pub param: &'static str, pub value: f32, pub rule: &'static str, pub judged: bool }`. `rule` è la formula in italiano per la pagina, per esempio «max(20; 289,22 × elica^−0,838), arrotondato all'intero».
  - `#[derive(Debug, Clone, PartialEq)] pub enum InitialError { BadProp, NoCells }`, con `Display` in italiano;
  - `pub fn compute(a: &Airframe) -> Result<Vec<InitialValue>, InitialError>`, nell'ordine della tabella delle formule;
  - `pub const SOURCE: &str = "Mission Planner, Initial Parameter Setup (ConfigInitialParams.cs)"`.

**Regole da fissare:**
- Le formule, gli arrotondamenti e le esclusioni sono quelli della sezione «Fatti del firmware» e delle decisioni 3, 4 e 5. `MOT_THST_HOVER` ha `judged: false`; tutti gli altri `true`.
- Pezzo 8 in `checks` (con S4-1). Si confrontano i soli valori `judged` con `same_value`:
  - tutti uguali → `Done` «Valori uguali al calcolo per elica 10" e 3S LiPo»;
  - alcuni diversi → `Partial`, con l'elenco «NOME attuale (calcolo X)» e la coda «diverso dal calcolo: normale dopo la messa a punto in volo»;
  - nessuno uguale → `Todo`.
  
  I nomi non letti, in dubbio o assenti seguono `without_value`, come gli altri pezzi. Un `compute` in errore (profilo modificato a mano) dà `Blocked` con il motivo.
- `inputs(Iniziali)` dà i nomi `judged`, così `reread` funziona come per gli altri pezzi.

- [ ] **Passo 1:** test che devono fallire:
  - in `calc/initial.rs`:
    - `ten_inch_three_cell_lipo` dà `MOT_THST_EXPO` 0,60, `INS_GYRO_FILTER` 42, `ATC_RAT_RLL_FLTD` 21, `ATC_RAT_RLL_FLTT` 21, `ATC_RAT_PIT_FLTD` 21, `ATC_RAT_PIT_FLTT` 21, `ATC_RAT_YAW_FLTT` 21, `ATC_RAT_RLL_FLTE` 0, `ATC_RAT_PIT_FLTE` 0, `ATC_RAT_YAW_FLTD` 0, `ATC_RAT_YAW_FLTE` 2, `ATC_ACC_R_MAX` 1167, `ATC_ACC_P_MAX` 1167, `ATC_ACC_Y_MAX` 270, `INS_ACCEL_FILTER` 10, `ATC_THR_MIX_MAN` 0,1, `MOT_THST_HOVER` 0,2;
    - `five_inch`: `MOT_THST_EXPO` 0,49 e `INS_GYRO_FILTER` 75;
    - `thirty_inch_clamps`: `INS_GYRO_FILTER` 20 (limite), `MOT_THST_EXPO` 0,77, `ATC_ACC_Y_MAX` 90, `ATC_ACC_P_MAX` 218;
    - `forty_inch_clamps`: `MOT_THST_EXPO` 0,80, `ATC_ACC_Y_MAX` 80;
    - `no_battery_or_acro_yaw`: nessun `BATT_*`, `MOT_BAT_*`, `FENCE_*` né `ACRO_*` fra i nomi;
    - `bad_inputs`: `prop_in` 0 → `BadProp`; `cells` 0 → `NoCells`;
  - in `tests/checks.rs`:
    - `initial_piece_equal_to_the_calculation_is_done`;
    - `initial_piece_after_autotune_is_partial`: `ATC_ACC_R_MAX` 1400 → `Partial`, con «ATC_ACC_R_MAX 1400 (calcolo 1167)» e «normale dopo la messa a punto»;
    - `initial_piece_on_the_baseline_is_todo_or_partial`: sui parametri del 18/11 (`MOT_THST_EXPO` 0,65, filtri 20) il dettaglio elenca le differenze;
    - `hover_thrust_is_not_judged`: `MOT_THST_HOVER` 0,35 non cambia l'esito.
- [ ] **Passo 2:** `cargo test -p gc-core --lib calc::initial --test checks`: FAIL.
- [ ] **Passo 3:** implementa. L'arrotondamento al pari serve solo sui mezzi esatti: `f64::round_ties_even`.
- [ ] **Passo 4:** controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: calcolo dei parametri iniziali e giudizio del pezzo 8`.

### Task 5: Batteria: letture dal vivo, taratura e soglie

**File:**
- Modifica: `crates/gc-core/src/vehicle.rs` (`Battery`)
- Crea: `crates/gc-core/src/calc/battery.rs`
- Test: interni a `calc/battery.rs` e a `vehicle.rs`

**Interfacce:**
- Produce:
  - `vehicle::Battery { pub volt: f32, pub current_a: Option<f32>, pub consumed_mah: Option<f32>, pub remaining_pct: Option<u8>, pub volt_at: Instant, pub current_at: Option<Instant> }` (`volt_at` è l'istante del messaggio che ha portato `volt`; `current_at` quello del BATTERY_STATUS che ha portato `current_a`, `Some` solo se c'è `current_a`), con `fn volt_sample(&self) -> (Instant, f32)` e `fn current_sample(&self) -> Option<(Instant, f32)>`, da BATTERY_STATUS della batteria 0 (`current_battery` −1, `current_consumed` −1 e `battery_remaining` −1 → `None`). SYSTEM_STATUS come ripiego resta solo per la tensione, con le regole di oggi.
  - `pub struct Averager`, con:
    - `pub fn new(window: Duration, min_samples: usize) -> Averager`;
    - `pub fn push(&mut self, reading: Option<(Instant, f32)>)`: la lettura è `Battery::volt_sample()` o `current_sample()` (valore con l'istante del suo messaggio); un messaggio non più nuovo dell'ultimo visto si scarta, così un `push` a ogni fotogramma conta ogni messaggio una volta sola; `None` o un valore non finito vuota la finestra;
    - `pub fn mean(&self, now: Instant) -> Result<Mean, AverageError>`;
    - `pub struct Mean { pub value: f32, pub spread: f32, pub samples: usize }`;
    - `pub enum AverageError { TooFew { have: usize, need: usize }, Stale, Short { covered: Duration, needed: Duration } }`, con `Display` in italiano (`TooFew`: «letture insufficienti: 5 su 8 nella finestra della media»; `Stale`: «la lettura della scheda si è fermata (nessun dato da più di 1 s)»; `Short`: «letture continue solo da 3,2 s: la media ne vuole almeno 4»). `Stale` scatta quando l'ultimo campione tenuto ha più di `MAX_AGE`, anche se la pagina continua a chiedere la media; `Short` quando i campioni coprono meno di `window − MAX_AGE` (appena partita o ripartita dopo un buco);
    - le costanti `pub const WINDOW: Duration` = 5 s, `pub const MIN_SAMPLES: usize` = 8 e `pub const MAX_AGE: Duration` = 1 s (età massima dell'ultimo campione e buco massimo fra due campioni; scelte della procedura).
  - `pub fn volt_mult(old: f32, board_v: f32, meter_v: f32) -> Result<f32, TareError>`;
  - `pub fn amp_scale(old_k: f32, old_off: f32, board_a: f32, meter_a: f32) -> Result<f32, TareError>`;
  - `pub fn amp_two_point(old_k: f32, old_off: f32, p1: (f32, f32), p2: (f32, f32)) -> Result<(f32, f32), TareError>`: (scheda, multimetro) per punto; dà (k, offset);
  - `pub const TWO_POINT_MIN_A: f32` = 0,5 (tolleranza della procedura);
  - `pub enum TareError { ZeroVoltage, ZeroCurrent, NoCurrentChange, PointsTooClose, OutOfRange { param: &'static str, value: f32 } }`, con `Display` in italiano (ogni variante dice la sua soglia; `OutOfRange` con valore non finito dice «non si può calcolare con queste letture»);
  - `pub fn per_cell(v: f32, cells: u8) -> Option<f32>` (`None` con 0 celle);
  - `pub fn threshold_advice(p: &dyn ParamLookup, cells: u8) -> Vec<String>`, i consigli sull'ordine `BATT_ARM_VOLT` > `BATT_LOW_VOLT` > `BATT_CRT_VOLT` ≥ `MOT_BAT_VOLT_MIN` e sulle azioni (critica più debole della bassa). Sono consigli, non blocchi.

**Regole da fissare:**
- Le formule sono quelle della decisione 8: Vpin = I(scheda) / k₀ + offset₀ per ogni punto.
- Il risultato si controlla con l'intervallo dei metadati se ce n'è uno. Per `BATT_VOLT_MULT` e `BATT_AMP_PERVLT` i metadati non lo danno: si rifiuta solo un risultato ≤ 0 o non finito.

- [ ] **Passo 1:** test che devono fallire:
  - `volt_mult(15.7, 11.90, 12.02)` ≈ 15,858 (±1e-3);
  - `amp_scale(27.32, 0.0, 0.50, 0.55)` ≈ 30,052;
  - `amp_two_point(27.32, 0.0, (0.50, 0.55), (2.50, 2.60))` ≈ (28,003, −0,00134);
  - `zero_board_reading_is_refused` (Review Focus 2): `volt_mult(15.7, 0.0, 12.0)` → `ZeroVoltage`;
  - `points_too_close`: 0,3 A di distanza → `PointsTooClose`;
  - `stale_or_missing_samples_do_not_average` (Review Focus 2): 7 campioni → `TooFew{have: 7, need: 8}`; un `None` in mezzo vuota; l'ultimo campione più vecchio di 1 s → `Stale`;
  - `threshold_advice_on_the_owner_values`: 11,3 / 10,5 / 10,2 / 9,9 → nessun consiglio; con `BATT_CRT_VOLT` 10,6 → «BATT_CRT_VOLT sopra BATT_LOW_VOLT»;
  - in `vehicle.rs`: `battery_status_minus_one_is_unknown`: corrente −1 → `current_a == None`; 150 cA → `Some(1.5)`.
- [ ] **Passo 2:** `cargo test -p gc-core --lib calc::battery vehicle::tests::battery`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: letture e taratura della batteria`.

### Task 6: Failsafe per esteso

**File:**
- Crea: `crates/gc-core/src/failsafe.rs` (e `pub mod failsafe;` in `lib.rs`)
- Test: `crates/gc-core/tests/failsafe.rs`

**Interfacce:**
- Consuma: `checks::ParamLookup`, `MetaDb::embedded()`.
- Produce:
  - `#[derive(Debug, Clone, Copy, PartialEq, Eq)] pub enum Trigger { Radio, BatteryLow, BatteryCritical, Gcs, Ekf, Fence, Crash }`, con `fn title(self) -> &'static str` («Joypad perso (radio)», «Batteria bassa», «Batteria critica», «G-Controller perso», «Stima della posizione (EKF)», «Recinto», «Urto rilevato»);
  - `pub fn action_param(t: Trigger) -> &'static str`: `FS_THR_ENABLE`, `BATT_FS_LOW_ACT`, `BATT_FS_CRT_ACT`, `FS_GCS_ENABLE`, `FS_EKF_ACTION`, `FENCE_ACTION`, `FS_CRASH_CHECK`;
  - `pub fn action_text(param: &str, value: f32) -> Option<&'static str>`, per esempio `("BATT_FS_LOW_ACT", 2.0)` → «rientra al punto di decollo e atterra (RTL)»;
  - `#[derive(Debug, Clone, PartialEq)] pub struct Line { pub trigger: Trigger, pub when: String, pub then: Option<String>, pub active: Option<bool>, pub action: Result<f32, Hold> }`.
    - `when` è la condizione con i numeri letti, per esempio «sotto 10,5 V per 10 s (BATT_LOW_VOLT, BATT_LOW_TIMER)» o «nessun heartbeat di G-Controller per 5 s».
    - `then` è `None` se il valore è ignoto: la pagina dice «—» con lo stato non letto, in dubbio o assente.
    - `action` è il valore del parametro dell'azione o il perché non è noto (`config::Hold`): con `then` a `None` e un valore, la pagina mostra il nome dei metadati.
    - `active` è `Some(false)` se il failsafe non può scattare (azione 0, soglia a 0, sensore spento, recinto senza tipo o spento senza auto-accensione), `None` se un dato manca; con `FENCE_ENABLE` 0 e `FENCE_AUTOENABLE` diverso da 0 il recinto si accende da solo e conta come acceso.
  - `pub fn lines(p: &dyn ParamLookup) -> Vec<Line>`;
  - `pub fn options_text(value: f32) -> Vec<&'static str>`: i bit di `FS_OPTIONS` in italiano;
  - `pub fn fence_types_text(value: f32) -> Vec<&'static str>`;
  - `pub fn options_unknown(value: f32) -> Vec<u8>`: i bit accesi di `FS_OPTIONS` senza testo; `pub fn not_a_mask(value: f32) -> Option<&'static str>`: perché un valore non si legge come maschera di bit (`FS_OPTIONS`, `FENCE_TYPE`);
  - `pub fn position_fallback(param: &str, value: f32) -> Option<&'static str>`: dove ripiega il firmware senza posizione (nessun fix 3D);
  - `pub fn advice(p: &dyn ParamLookup, gps_fix_type: Option<u8>, cells: u8) -> Vec<String>` (`cells` dal profilo, `Airframe::cells`; chiude le soglie della batteria con `threshold_advice`, task 12).

**Regole da fissare:**
- La tabella italiana copre tutti i valori dei metadati di oggi per i sette parametri di azione, i bit di `FS_OPTIONS` e quelli di `FENCE_TYPE`. Un valore che non c'è dà `None`: la pagina mostra il nome dei metadati con «nome del firmware, senza traduzione».
- Consigli (mai blocchi):
  - `BATT_FS_LOW_ACT` 0 → «con batteria bassa la scheda avvisa soltanto»;
  - `FS_GCS_ENABLE` 0 → «se G-Controller si perde la scheda non fa niente»;
  - recinto attivo senza fix 3D → «il recinto chiede la posizione per armare (da verificare al banco)»;
  - le soglie della batteria fuori ordine, riusando `calc::battery::threshold_advice`.

- [ ] **Passo 1:** test che devono fallire, in `tests/failsafe.rs`:
  - `every_metadata_value_has_italian_text`: per ognuno dei sette parametri e per i bit di `FS_OPTIONS` e `FENCE_TYPE` dei metadati incorporati, `action_text`/`options_text` danno un testo;
  - `unknown_action_uses_the_metadata_name` (Review Focus 5): `action_text("FS_GCS_ENABLE", 42.0) == None`;
  - `lines_on_the_owner_profile`: con i consigliati del profilo, `BatteryLow` dice «sotto 10,5 V» e «rientra … (RTL)», `BatteryCritical` dice «atterra (Land)», `Gcs` «per 5 s»;
  - `lines_with_unread_param_have_no_action`;
  - `fence_advice_without_fix`;
  - `fs_options_eight_is_continue_landing`: `options_text(8.0) == ["continua un atterraggio in corso, qualunque failsafe"]`.
- [ ] **Passo 2:** `cargo test -p gc-core --test failsafe`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: failsafe scritti per esteso`.

### Task 7: Proposta del notch e giudizio del pezzo 9

**File:**
- Crea: `crates/gc-core/src/calc/notch.rs`
- Modifica: `crates/gc-core/src/checks.rs` (ramo `PieceKind::Notch` e `inputs`)
- Test: interni a `calc/notch.rs`; `crates/gc-core/tests/checks.rs`

**Interfacce:**
- Produce:
  - `pub struct NotchInputs { pub hover_hz: f32, pub min_hz: Option<f32>, pub hover_thrust: f32, pub opts: f32 }` (`opts` è il valore attuale di `INS_HNTCH_OPTS`);
  - `pub enum NotchError { HoverOutOfRange, MinAboveHover, MinOutOfRange, BandOutOfRange, ThrustOutOfRange }`, con `Display` in italiano che nomina l'intervallo dei metadati;
  - `pub fn proposal(i: &NotchInputs) -> Result<Vec<(String, f32)>, NotchError>`;
  - `pub fn enable_step() -> Vec<(String, f32)>`: `INS_HNTCH_ENABLE` 1, prima del riavvio;
  - `pub fn log_step() -> Vec<(String, f32)>`: `INS_LOG_BAT_MASK` 1 per la prova 11.4. `INS_LOG_BAT_OPT` non si tocca: la pagina lo mostra spiegato.
  - `pub const ALL_IMUS_BIT: u8 = 3`.

**Regole da fissare:**
- Le regole della proposta sono quelle della decisione 10. Prima di scrivere i test si legge su master il calcolo della frequenza del notch legato al gas (`Copter::update_dynamic_notch` o l'equivalente di 4.8) e si conferma √(gas / `REF`) con il limite `FM_RAT`. Se master è diverso, si corregge la decisione 10 nel piano e nella pagina, nello stesso commit.
- Pezzo 9 in `checks`:
  - `INS_HNTCH_ENABLE` 0 → `AfterFlight` come oggi;
  - con ENABLE 1 servono `_MODE`, `_FREQ`, `_BW`, `_REF`, `_OPTS`. Assenti con lo scaricamento completo → `Partial` «Notch acceso, ma mancano <nomi>: rileggi i parametri; se mancano ancora, riavvia la scheda» (singolare con un solo nome);
  - `MODE` 1, `REF` > 0 e bit 3 di `OPTS` acceso → `Done` «Filtro notch acceso, legato al gas, su tutte le IMU»;
  - altrimenti `Partial`, con «INS_HNTCH_MODE N (consigliato 1, legato al gas)», «INS_HNTCH_REF 0: il notch non segue il gas» o «solo sull'IMU primaria».

- [ ] **Passo 1:** test che devono fallire:
  - in `calc/notch.rs`:
    - `hover_only`: hover 80 Hz e spinta 0,35 → `FREQ` 80, `BW` 40, `REF` 0,35, `MODE` 1, `ENABLE` 1; `OPTS` 0 → 8;
    - `with_min_frequency`: hover 80, minima 60, spinta 0,35 → `FREQ` 60, `BW` 40, `REF` ≈ 0,1969;
    - `keeps_other_option_bits`: `OPTS` 2 → 10;
    - `out_of_range`: hover 5 Hz → `HoverOutOfRange`; minima 90 con hover 80 → `MinAboveHover`; spinta 0,9 → `ThrustOutOfRange`;
  - in `tests/checks.rs`:
    - `notch_off_is_after_flight`;
    - `notch_on_and_tracking_is_done`;
    - `notch_on_only_primary_imu_is_partial`;
    - `enabled_notch_without_its_params_says_reboot` (Review Focus 3).
- [ ] **Passo 2:** `cargo test -p gc-core --lib calc::notch --test checks notch`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: proposta del notch e giudizio del pezzo 9`.

### Task 8: Veicolo finto per le pagine di configurazione

**File:**
- Modifica: `crates/gc-core/src/sim/mod.rs`, `crates/gc-core/src/sim/telemetry.rs`
- Test: `crates/gc-core/tests/sim_config.rs`

**Interfacce:**
- Consuma: `Shared::reboot_due` (task 3), `Battery` (task 5), le regole del notch (task 7).
- Produce:
  - `FakeVehicle::set_true_battery(&self, volt: f32, amps: f32)`. Il finto manda in BATTERY_STATUS la lettura che darebbe il firmware con i suoi `BATT_VOLT_MULT`, `BATT_AMP_PERVLT` e `BATT_AMP_OFFSET` (le formule della decisione 8), con un «moltiplicatore vero» fisso del banco.
  - Il notch del finto, a due modi (`FakeVehicle::notch_visible_at_once(bool)`): spento (di fabbrica) i parametri `INS_HNTCH_*` oltre a `_ENABLE` non sono in elenco finché `_ENABLE` non vale 1 e il finto non si riavvia (`reboot_board` o `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`), e la scrittura per nome è rifiutata; acceso compaiono alla rilettura dopo `_ENABLE` 1 e si scrivono per nome. Le prove delle pagine reggono in entrambi. Dopo, compaiono con i valori di fabbrica dei metadati (da verificare su master; nel finto bastano valori dentro gli intervalli).

**Regole da fissare:**
- Il «moltiplicatore vero» del banco è 15,9 per la tensione e 28,0 A/V per la corrente, con offset 0. Così, con i 15,7 e 27,32 della scheda, le letture del finto sono sbagliate dell'1-3 %, come al banco, e la taratura ha qualcosa da correggere.
- `bench_params()` resta com'è; la batteria «vera» parte da 12,0 V e 0,5 A.

- [ ] **Passo 1:** test che devono fallire, in `tests/sim_config.rs`:
  - `battery_reading_follows_the_multiplier`: con `BATT_VOLT_MULT` 15,7 la tensione letta è 12,0 × 15,7 / 15,9; dopo `SetParam BATT_VOLT_MULT 15.9` è 12,0 (±0,01);
  - `calibration_round_trip`: la media di 5 s (task 5) e `volt_mult` danno 15,9 (±0,01);
  - `notch_params_appear_after_enable_and_reboot_by_default` (Review Focus 3), più `with_the_switch_the_notch_params_appear_on_reread_and_are_writable`: `INS_HNTCH_MODE` assente; dopo `ENABLE` 1 ancora assente; dopo `reboot_board` e uno scaricamento presente; `reboot_due` contiene `INS_HNTCH_ENABLE` fino al riavvio (se i metadati lo dicono `RebootRequired`, altrimenti vuoto: il test legge i metadati).
- [ ] **Passo 2:** `cargo test -p gc-core --test sim_config`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: finto con batteria tarabile e notch dopo il riavvio`.

### Task 9: Pezzi comuni delle pagine di configurazione

**File:**
- Crea: `crates/gc-app/src/config_ui.rs`
- Modifica: `crates/gc-app/src/main.rs` (`mod config_ui;`), `crates/gc-app/src/pages/mod.rs` (le cinque pagine registrate con «arriva dopo», decisione 12; l'`expect(dead_code)` di `Handoff::Edits` tolto, decisione 1)
- Crea: `pages/telaio.rs`, `pages/batteria.rs`, `pages/failsafe.rs`, `pages/iniziali.rs`, `pages/notch.rs`, ognuna con il solo corpo `coming_later` e l'id del pezzo
- Test: interni a `config_ui.rs`

**Interfacce:**
- Consuma: `config::{plan, Plan, Before, Revert, Refusal, refusal_text, Hold, hold_text}` (task 2: `Before::of(plan, at, board)` dà `None` senza identità confermata; `Before::revert(params, board)` dà un `Revert` con `refused: Option<Refusal>` (`BoardNotConfirmed`, `OtherBoard`) da dire a parole con `refusal_text`; ogni `Hold`, compresi `Hold::NotFinite` (valore voluto non finito) e `Hold::BoardNotFinite` (valore della scheda non finito), si dice con `hold_text`), `Shared::reboot_due` (task 3), `calib_ui::{BoardState, Condition, conditions_panel, props_switch, need_chip, procedure_tag, TagKind}`, `widgets::{status_look, panel, titled_panel, chip}`, `PageCx`.
- Produce (firme finali, dopo il giro 1 della revisione):
  - `pub fn piece_header(ui: &mut Ui, cx: &PageCx, id: &str)`: titolo, «Pezzo N · piano X» e pastiglia dal `PieceReport` di `cx.pieces` (icona, parola, dettaglio che va a capo), lo stesso giudizio della Panoramica. Senza report: «—» con «Parametri non ancora scaricati».
  - `pub struct ParamRow<'a> { pub name: &'a str, pub label: &'a str, pub recommended: Option<&'a Recommended>, pub tag: Option<TagKind> }`.
  - `pub fn param_rows(ui: &mut Ui, cx: &PageCx, rows: &[ParamRow])`: solo le righe, senza pannello attorno (la pagina le mette in un suo `widgets::titled_panel`). Per ogni riga:
    - pastiglia dello stato con icona e parola: uguale, diverso, letto (senza consigliato), non letto, in dubbio, assente, non finito; il motivo è `config::hold_of`, la stessa regola di `plan` e dei controlli dei pezzi;
    - nome e significato;
    - valore della scheda in ciano e consigliato in magenta, con l'unità dei metadati e il nome del valore per i parametri a scelta (`value_text`);
    - `why`, `source`, «consigliato da verificare» ed etichetta del `TagKind`;
    - «Serve il riavvio» se il nome è in `reboot_due`.
  - `pub fn value_text(meta: &MetaDb, name: &str, v: f32) -> String`: il valore come nella pagina Parametri («4 · Yaw180», «11,3 V»), «—» se non finito; per i soli valori che le pagine propongono (`FRAME_CLASS` 1, `FRAME_TYPE` 1) il nome italiano di `italian_name` («1 · Quadricottero», «1 · X»), una fonte sola per righe, pannello della proposta e testi.
  - `pub fn italian_name(name: &str, v: f32) -> Option<&'static str>`: la tabella dei nomi italiani (task 10).
  - `pub const SAVE_ABOVE: usize = 5`: sopra, il pannello consiglia di salvare i parametri in un file.
  - `#[derive(Default)] pub struct Proposer` (campi privati; si crea con `Proposer::default()`), con:
    - `pub fn propose(&mut self, cx: &mut PageCx, from: &str, wanted: &[(String, f32)])` (task 10 e 11): la proposta di un pulsante o di una tessera di una pagina («Proponi i consigliati», «Proponi» di un calcolo), senza il pannello: legge i fatti di adesso e chiama `propose_with` (stesso `plan`, stessi valori di prima, stessa consegna ai Parametri con `Handoff::Edits` e `goto`); senza modifiche non fa niente;
    - `pub(crate) fn propose_block(p: &Plan) -> Option<&'static str>` (libera, non del `Proposer`): il motivo per cui «Proponi» è spento, che le pagine usano per i loro pulsanti;
    - `pub fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx, from: &str, wanted: &[(String, f32)])`: il pannello «Proposta»: differenze (nome, scheda → proposto), nomi già uguali, nomi fermi con `hold_text`, consiglio sopra `SAVE_ABOVE`, «Proponi ai Parametri» (spento con il motivo accanto), la riga dell'armato delle calibrazioni (`BoardState::armed_row`, sempre presente, sotto il pulsante) e il riquadro «Valori di prima» con l'ora, «Riproponi i valori di prima», il rifiuto detto una volta sola dalla pastiglia «Rifiutato», e `changed_elsewhere`, `not_written` e i nomi senza valore scritti per nome. «Proponi» fa `plan`, scrive `cx.handoff = Some(Handoff::Edits { from, values })` e `cx.goto = Some("parametri")`; «Riproponi» fa lo stesso da «`from`, valori di prima» con `Before::revert`.
    - Per le prove delle pagine (`pub(crate)`): `Proposer::{propose_with, ui_with}` e `config_ui::{rows_view, reboot_view}` prendono i fatti della scheda già letti, così la spazzata di una pagina fotografa la scheda collegata, il riavvio dovuto e il drone armato senza un collegamento vero (le pagine le usano con un solo meccanismo, `config_ui::Show`: un metodo per le righe, uno per la proposta e uno per il riavvio, che fanno quello della pagina vera se non sono dati, con `FromGcs` in produzione e un `body_with` per pagina).
    - I valori di prima non si perdono mai: con la stessa scheda confermata una proposta nuova si unisce per nome (per un nome già preso resta il valore di prima più vecchio, vale il proposto più nuovo e si tengono tutti i proposti, con `Before::merge`; un nome non esce mai, perché una proposta può non essere scritta); la riga dell'armato porta sempre la nota «da armato la scrittura sarà rifiutata nei Parametri»; senza identità confermata restano quelli che c'erano e il pannello lo dice; con un'altra scheda si riparte da capo e il pannello lo dice.
  - `pub fn reboot_panel(ui: &mut Ui, cx: &PageCx, names: &[&str])`: se uno dei nomi della pagina è in `reboot_due`, il pannello «Serve il riavvio» con la casella delle eliche (`calib_ui::props_switch`), «Riavvia la FC» (`CalRequest::Reboot`) con la guardia dei clic `app::spot_guard`, e sotto le righe di `BoardState::reboot_rows`.
  - `pub fn layout(work_width: f32) -> calib_ui::CalLayout`: le due colonne di DESIGN «Layout», cioè `calib_ui::cal_layout`.
  - Attese di `dead_code`: tolte dal task 11 (la pagina Batteria usa tutte le entrate qui sopra e costruisce `Handoff::Edits`): le altre pagine non ne hanno da togliere.
  - In `gc-core::config`: `pub fn hold_of(params: &dyn ParamLookup, name: &str) -> Option<Hold>`; un valore della scheda non finito non è mai un valore (`Hold::BoardNotFinite`, in `config::known`), né per `plan` e `Before::revert` né per i controlli dei pezzi, che lo dicono «in dubbio» con le parole di `hold_words`.

**Regole da fissare:**
- «Proponi» non controlla l'armato: lo fanno i Parametri e il worker. Sotto il pulsante però c'è sempre la riga di `BoardState::armed_row` («Drone disarmato», con «Armato», «Disarmato» o «—»), alta sempre uguale, così quando l'HEARTBEAT cambia non sposta niente.
- Nessun testo del pannello si accorcia: i nomi lunghi vanno a capo.

- [ ] **Passo 1:** test che devono fallire, in `config_ui.rs`:
  - `propose_sends_the_handoff_and_opens_parametri`: con un `PageCx` di prova, `propose` lascia `handoff == Some(Edits{from: "Telaio e verso della scheda", values: [("AHRS_ORIENTATION", 4.0)]})` e `goto == Some("parametri")`;
  - `nothing_to_propose_disables_the_button`;
  - `revert_after_write_proposes_the_old_value`;
  - `config_panels_fit` (fotografie): righe con un nome lungo, i tre stati senza valore, «Serve il riavvio» e il pannello della proposta con 12 modifiche, in `testkit::SIZES` × due temi × `testkit::SCALES`, con `testkit::check`;
  - in `pages/mod.rs`, il test esistente `leaving_any_page_retracts_the_props_confirmation` copre le cinque pagine nuove.
- [ ] **Passo 2:** `cargo test -p gc-app config_ui pages::tests`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS. Poi `cargo run -p gc-app -- --sim`: le cinque voci aprono le loro pagine con «arriva dopo».
- [ ] **Passo 5:** commit `G-Controller: pezzi comuni delle pagine di configurazione`.

### Task 10: Pagina «Telaio e verso della scheda»

**File:**
- Modifica: `crates/gc-app/src/pages/telaio.rs`
- Modifica (Configurazione 17): `crates/gc-core/src/profile.rs` (`SensorOffsets`, validazione), `profile/seacontroller.toml` (`[sensor_offsets]`), `crates/gc-core/tests/checks.rs` (il letterale `Profile`)
- Crea, se serve: `crates/gc-app/src/pages/telaio/` (`orient.rs` per il disegno del verso, `shots.rs` per le fotografie)
- Test: interni

**Interfacce:**
- Consuma:
  - `config_ui::{piece_header, param_rows, Proposer, reboot_panel, layout}` (task 9);
  - `drone.rs` (figura e scena) e `Vehicle::attitude`;
  - `MetaDb` (nomi dei valori di `AHRS_ORIENTATION`);
  - il profilo (`FRAME_*` e `AHRS_ORIENTATION` consigliati).
  - `MetaDb::needs_reboot(name)` (task 3, esteso nel giro 1 del task 10): il flag dei metadati o l'elenco `REBOOT_WITHOUT_FLAG` di `params/meta.rs` (oggi `AHRS_ORIENTATION`, la cui descrizione dice «takes affect on next boot»); lo usano `link.rs` (`reboot_due`) e il dettaglio della pagina Parametri. L'elenco si riesamina a ogni aggiornamento dei metadati.
- Produce:
  - `pub(crate) fn flat_yaw_deg(orientation: f32) -> Option<f32>`: 0-7 → 0, 45 … 315; altri → `None`;
  - `pub(crate) fn sensor_positions(origin_cm: [f32; 3], geo: &SensorOffsets) -> Result<[[i64; 3]; 3], usize>` (le tre posizioni in mm, somma in centesimi di cm interi, o l'indice del sensore che esce da ±500 cm) e `pub(crate) fn offsets_values(origin_cm: [f32; 3], geo: &SensorOffsets) -> Result<Vec<(String, f32)>, usize>`: i nove nomi della decisione 6, in m; `geo` è `Profile::sensor_offsets` (`gc-core::profile`, validato da `from_toml`);
  - `pages/telaio/orient.rs`: le otto tessere (`Tile`, `tiles`, `draw_figure`, `arrow_tip`, `camera`) con `drone::draw_drone` e `drone::project` (nessun figurino nuovo); il senso orario della freccia è verificato sul sorgente di ArduPilot (`Vector3::rotate`, `ROTATION_YAW_90`: x = −y, y = x); le tessere hanno la guardia dei clic (`app::spot_guard`) e le righe «Non letto» / «Non disegnabile» stanno sotto di loro;
  - `pages/telaio/live.rs`: la prova dal vivo (`Live`, `panel`): assetto di ATTITUDE, drone di `draw_drone`, casella «Il disegno si muove come il drone» spenta con il motivo finché `AHRS_ORIENTATION` è in `reboot_due` («il nuovo verso vale dopo il riavvio»);
  - gli offset in cm con al più due decimali (il centesimo di cm, la risoluzione della somma; il valore proposto è arrotondato al mm); «Proponi gli offset» ha la guardia dei clic e il consiglio «Offset non inseriti» e gli errori dei campi stanno sotto il pulsante.

**Contenuto (S1-1):**
- In testa la pastiglia del pezzo 1.
- **Telaio:** `FRAME_CLASS` e `FRAME_TYPE` con i nomi in italiano («1 · Quadricottero», «1 · X», da `config_ui::italian_name`). Se uno è diverso: «Proponi Quad X», che manda solo i due nomi, e il riavvio.
- **Verso della scheda:**
  - otto tessere con la vista dall'alto del telaio a X e la freccia della scheda (verso J5) ruotata; la tessera del valore letto è in ciano, la consigliata (4) ha il bordo magenta;
  - un clic su una tessera la propone (scelta, con conferma nella pagina Parametri);
  - un valore non in piano si scrive con il nome dei metadati e «verso non disegnabile qui: si cambia nei Parametri», e le tessere sono spente.
- **Prova dal vivo** (decisione 7): «Alza il muso del drone di circa 20°». Accanto il beccheggio di ATTITUDE in gradi («—» se scaduto) e il drone di `drone.rs` che segue l'assetto. La casella «Il disegno si muove come il drone» porta «osservazione dell'operatore».
- **Offset dal baricentro (prova 8.2):** tre campi in cm (X avanti, Y destra, Z giù) per la posizione del punto O, con la nota che i sensori stanno in punti diversi e che G-Controller somma i loro offset fissi. Sotto i campi, prima di «Proponi gli offset», le tre posizioni calcolate in m con il nome del sensore a parole («—» se un campo non è valido o il profilo non ha la geometria). Sotto, i nove valori letti. «Proponi gli offset». Se sono tutti 0, il consiglio «Offset non inseriti».

- [ ] **Passo 1:** test che devono fallire:
  - `flat_yaw_deg(4.0) == Some(180.0)`, `flat_yaw_deg(8.0) == None`;
  - con O a (0; 0; −6,03) cm, `offsets_values` dà `INS_POS1` (−0,005; 0,011; −0,061), `INS_POS2` (0,039; 0,018; −0,061), `GPS1_POS` (0,002; −0,011; −0,064) m; con O a (2,5; 0; −1) cm dà (0,020; 0,011; −0,010), (0,064; 0,018; −0,010), (0,027; −0,011; −0,014), nove voci diverse (la metà di mm si allontana da zero);
  - la pagina con −6,03 nel campo mostra e propone i valori dell'oracolo; con il profilo senza `[sensor_offsets]` non propone e dice «Il profilo della scheda non ha i suoi offset»; fuori limite il pulsante dice «Una posizione calcolata esce dai limiti»;
  - il limite vale sui valori calcolati: O a (500; 0; 0) è ammesso come scritto ma la seconda IMU esce, e la pagina non propone e lo dice;
  - `non_flat_orientation_is_named_not_drawn` (Review Focus 5): con `AHRS_ORIENTATION` 8 la pagina scrive il nome dei metadati e nessuna tessera è cliccabile;
  - `pick_tile_proposes_the_orientation`: un clic sulla tessera 180° dà `Edits` con `AHRS_ORIENTATION` 4;
  - `telaio_fits` (fotografie, suite normale): parametri non letti e del banco (una sola scheda collegata), a scala 1,0 e 2,0, 2 finestre × 2 temi; `telaio_fits_in_every_state_and_scale` e `telaio_fits_in_the_worst_case_everywhere` (`--ignored`): le quattro scale e gli stati non letti, in dubbio, baseline e banco; il caso peggiore con il riquadro «Valori di prima» pieno, la scheda armata, la pastiglia del pezzo come la Panoramica (`checks::evaluate`), il verso scritto e non ancora in uso e i campi degli offset sbagliati; `telaio_fits` disegna anche la posizione fuori dai limiti sul sensore;
  - `AHRS_ORIENTATION` scritto e confermato entra in `reboot_due` (`tests/link.rs`) e il dettaglio dei Parametri dice «Riavvio»; con il nome in `reboot_due` la casella della prova dal vivo è spenta con il motivo;
  - le tessere e «Proponi gli offset» non si spostano al comparire o sparire delle righe di avviso e non prendono un clic cominciato subito dopo essere comparsi sotto il puntatore.
- [ ] **Passo 2:** `cargo test -p gc-app pages::telaio`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS. Poi `--sim`: verso proposto e scritto dai Parametri, riavvio, pastiglia del pezzo uguale alla Panoramica.
- [ ] **Passo 5:** commit `G-Controller: pagina Telaio e verso della scheda`.

### Task 11: Pagina «Batteria»

**File:**
- Modifica: `crates/gc-app/src/pages/batteria.rs` (con `batteria/` se serve)
- Test: interni

**Interfacce:**
- Consuma: `calc::battery::{Averager, AverageError, Mean, WINDOW, MIN_SAMPLES, MAX_AGE, TareError, volt_mult, amp_scale, amp_two_point, per_cell, threshold_advice}` e `vehicle::Battery` (task 5: ogni fotogramma si spinge `avg.push(battery.map(|b| b.volt_sample()))` o `current_sample()`, mai un valore con `Instant::now()`; `per_cell` dà `None` senza celle, scritto «—»); `Profile::airframe` e `Board::current_note` (task 1); `config_ui` (task 9). Con `FakeVehicle::set_true_battery` consumo, carica e failsafe di bassa tensione restano quelli del modello di volo (non seguono la tensione vera) e BATTERY_STATUS ha il rumore piccolo e deterministico dell'ADC: la media di 5 s si prova su dati non costanti, ma la prova 9.5 (soglie, carica, failsafe) non va scritta contro questo modo.

**Contenuto (S2-1):**
- In testa la pastiglia del pezzo 6.
- **Dal vivo** (colonna di supporto):
  - tensione, tensione per cella (calcolata, con il numero di celle del profilo), corrente e mAh consumati, ognuno con la fonte («BATTERY_STATUS») e «—» se scaduto;
  - sotto, `current_note` del profilo come fatto.
- **Soglie:** le righe dei consigliati del pezzo (`BATT_*`, `MOT_BAT_VOLT_*`), con il valore per cella accanto a ogni tensione, e `threshold_advice` come consigli. «Proponi i consigliati».
- **Taratura della tensione (prova 4.2):**
  - «Misura col multimetro sui pad della batteria e scrivi il valore»;
  - la media della scheda con il conto dei campioni («N di almeno 8») e la dispersione;
  - il campo del multimetro («osservazione dell'operatore»);
  - il nuovo `BATT_VOLT_MULT` calcolato, con la formula scritta;
  - «Proponi». Errori di `TareError` e `AverageError` scritti per esteso.
- **Taratura della corrente (prova 4.3):**
  - «Alimenta da P3/P5 (BATT IN) e metti il multimetro in serie», dal piano delle prove;
  - punto 1 e punto 2 facoltativo, ognuno con «Prendi la media» e il valore del multimetro;
  - con un punto, il nuovo `BATT_AMP_PERVLT`; con due, anche `BATT_AMP_OFFSET`;
  - «Proponi».
- La media riparte quando cambia `BATT_VOLT_MULT` o `BATT_AMP_*` sulla scheda (rilettura dopo la scrittura): la media vecchia non vale più.
- **Fatto (task 11):** `pages/batteria.rs` (`Batteria::{step, draw, apply}`, `Inputs`, `Snapshot`, `Out`) con `batteria/{feed, live, tare, tare_panels, tests}.rs`. «Prendi la media» tiene la media presa (tensione, punto 1, punto 2); la media riparte anche con `BATT_VLT_OFFSET` (cambia la lettura) e quando la lettura manca. Il campo del multimetro vale da 1 a 60 V e da 0 a 100 A (tolleranza della pagina); un cambio del moltiplicatore oltre il 30 % è un consiglio, non un blocco (con due punti guarda solo `BATT_AMP_PERVLT`: `BATT_AMP_OFFSET` è spesso 0 e non ha una scala nota). Scostamenti dal brief: il conto dei campioni è «N di almeno 8» (la media ha un minimo, non un numero fisso: «8 di 8» sarebbe inventato) e «Prendi la media» c'è anche per la tensione (senza, la media scivola mentre si scrive il multimetro). I pulsanti della taratura hanno la guardia dei clic (`app::spot_guard`): sopra di loro le righe cambiano altezza.

- [ ] **Passo 1:** test che devono fallire:
  - `average_resets_when_the_multiplier_changes`;
  - `stale_battery_shows_dash`: BATTERY_STATUS fermo da più di 6 s → «—» in tutte le righe dal vivo e nessun pulsante «Proponi» acceso nella taratura;
  - `voltage_tare_proposes_the_multiplier`: media 11,90, multimetro 12,02 → `Edits` con `BATT_VOLT_MULT` ≈ 15,858;
  - `batteria_fits` (fotografie): dal vivo, scaduto, errore della taratura e due punti, nelle 2 × 2 × 4 combinazioni.
- [ ] **Passo 2:** `cargo test -p gc-app pages::batteria`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS. Poi `--sim`: la taratura porta la tensione letta a 12,00 V (finto del task 8).
- [ ] **Passo 5:** commit `G-Controller: pagina Batteria`.

### Task 12: Pagina «Failsafe»

**File:**
- Modifica: `crates/gc-app/src/pages/failsafe.rs` (con `failsafe/` se serve)
- Test: interni

**Interfacce:**
- Consuma: `failsafe::{lines, Line, Trigger, action_text, options_text, options_unknown, not_a_mask, fence_types_text, position_fallback, advice}` (task 6; `Line::action` per il nome dei metadati di un valore senza testo); `config_ui` (task 9); `Vehicle::gps` (fix) per `advice`.

**Contenuto (S5-1):**
- In testa la pastiglia del pezzo 7.
- **Una scheda per evento** (7 righe, non 6: c'è «Urto rilevato»), nell'ordine di `Trigger`: titolo con la pastiglia «Attivo / Non attivo / Non si sa» (icona e parola), frase «Se … allora …» da `Line` (azione per esteso; un valore senza testo si dice «valore N (non riconosciuto)», col nome dei metadati del firmware solo se ce l'hanno), e i parametri coinvolti con `rows_view` (valore della scheda, consigliato, «Serve il riavvio»).
  - «Joypad perso (radio)» rimanda alla pagina del joypad per la prova al banco («Apri «Joypad e modi di volo»»), senza ripeterne il giudizio.
  - «Perso G-Controller (GCS)» mostra i bit accesi di `FS_OPTIONS` in italiano; i bit senza testo si dicono «bit N (non riconosciuto)».
  - «Recinto» mostra i tipi accesi di `FENCE_TYPE` (`fence_types_text`; i bit senza testo, da `fence_types_unknown`, «bit N (non riconosciuto)», mai «nessun bit acceso» a torto) e la nota «Il recinto è solo un consiglio e non entra nel giudizio del pezzo. Oggi il GPS della scheda non è affidabile (problema hardware noto, HW-13): con un recinto a cerchio o a poligono acceso la scheda chiede la posizione per armare».
- **Proposte:** due pannelli `Proposer` nella colonna di destra, «Consigliati degli eventi» e «Consigliati del recinto (da verificare)», ognuno con le differenze, «Proponi ai Parametri», la riga dell'armato e i valori di prima. Il consigliato viene dal profilo solo per i parametri del pezzo `failsafe` e per `FENCE_*`; le soglie della batteria e `FS_THR_VALUE` si leggono senza consigliato. Azioni della batteria, `FS_GCS_*`, `FS_OPTIONS` e `RC_FS_TIMEOUT` sono anche delle pagine Batteria e Joypad: le proposte possono ripetersi, il giudizio del pezzo è uno solo (`checks`) e la pagina lo dice.
- **Consigli** di `advice(p, gps_fix, cells)` in fondo (colonna di sinistra), come righe «Consiglio» ambra.

- [ ] **Passo 1:** test che devono fallire:
  - `an_unrecognized_action_is_told_with_the_number_and_the_name_if_any`: `FS_GCS_ENABLE` 42 → «valore 42 (non riconosciuto)»; con un nome dei metadati, anche «nome del firmware, senza traduzione»;
  - `fence_is_advice_not_judgment`: con `FENCE_ENABLE` 0 la pastiglia del pezzo è quella di `cx.pieces`, e la pagina non ne mostra un'altra;
  - `unknown_fence_type_bits_are_shown_never_hidden`: `FENCE_TYPE` 16 e 17 dicono «bit 4 (non riconosciuto)»;
  - `failsafe_fits` (fotografie, 14 casi): i consigliati, la baseline del 18/11, nulla letto, valori sconosciuti, tutti i bit di `FS_OPTIONS` e `FENCE_TYPE`, un tipo di recinto sconosciuto e, con la scheda collegata ai pannelli delle proposte, differenze, più di 5 modifiche, valori di prima cambiati altrove, armato, tutto in dubbio; con il giudizio del pezzo che cambia coi parametri; nelle 2 × 2 × 4 combinazioni.
- [ ] **Passo 2:** `cargo test -p gc-app pages::failsafe`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS. Poi `--sim`.
- [ ] **Passo 5:** commit `G-Controller: pagina Failsafe`.

### Task 13: Pagina «Parametri iniziali»

**File:**
- Modifica: `crates/gc-app/src/pages/iniziali.rs`
- Test: interni

**Interfacce:**
- Consuma: `calc::initial::{compute, InitialValue, SOURCE}` (task 4); `Profile::airframe`; `config_ui` (task 9).

**Contenuto (S3-1, S4-1):**
- In testa la pastiglia del pezzo 8.
- **Dati del calcolo:** elica, celle e chimica dal profilo, con la fonte, e «(prova 11, prima del primo volo)».
- **Anteprima delle differenze:** una riga per `InitialValue`, con il valore della scheda, il calcolato in magenta, la regola (`rule`) in testo 2 e lo stato.
  - `MOT_THST_HOVER` è in un pannello a parte, «Non si propone»: riga «Letto» (mai «Diverso»), senza consigliato, con la nota che Mission Planner lo scrive sempre a 0,2 e che questa pagina non lo propone perché la scheda lo impara in volo (`MOT_HOVER_LEARN`). Scelta del coordinatore (03/12), diversa da Mission Planner: non si propone mai, né sopra un valore noto né con il valore ignoto (solo dati veri).
  - I tre `ATC_RAT_*_FLTE` (0, 0 e 2) stanno fuori dall'intervallo 5–50 dei metadati, che viene dal ramo elicottero (`AC_AttitudeControl_Heli`): la riga lo dice, così l'avviso d'intervallo della pagina Parametri per questi nomi è atteso.
  - Sotto, una riga «Esclusi» con il perché: batteria e recinto nei pezzi 6 e 7; `ACRO_YAW_P` assente su questo firmware.
- **«Proponi i parametri iniziali»** (nome del pulsante dato da `Proposer::labelled`): solo i nomi diversi, mai `MOT_THST_HOVER`. Con la scheda armata la riga di `BoardState` lo dice.
- La nota dell'AutoTune è `checks::AUTOTUNE_NOTE`, la stessa che il giudizio del pezzo 8 scrive nel dettaglio; il «4,1» del testo d'errore dell'elica è `MIN_PROP_IN`.

- [ ] **Passo 1:** test che devono fallire:
  - `the_button_sends_only_the_differing_values`: il clic su «Proponi i parametri iniziali» sui parametri del 18/11 manda `Handoff::Edits` firmato «Parametri iniziali» con `MOT_THST_EXPO` 0,60 (era 0,65), `INS_GYRO_FILTER` 42 (era 20), `ATC_ACC_R_MAX` 1167 (era 1100), `ATC_RAT_YAW_FLTE` 2 (era 2,5) e gli altri 8 diversi; non contiene `ATC_ACC_Y_MAX` (già 270), `ATC_RAT_RLL_FLTE` (già 0) né `MOT_THST_HOVER` (0,35 sulla scheda);
  - `iniziali_fits` (fotografie): baseline, tutto uguale e valori non letti, nelle 2 × 2 × 4 combinazioni.
- [ ] **Passo 2:** `cargo test -p gc-app pages::iniziali`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS. Poi `--sim`: dopo la scrittura dai Parametri il pezzo 8 della Panoramica diventa «Fatto».
- [ ] **Passo 5:** commit `G-Controller: pagina Parametri iniziali`.

### Task 14: Pagina «Filtro notch»

**File:**
- Modifica: `crates/gc-app/src/pages/notch.rs`
- Test: interni

**Interfacce:**
- Consuma: `calc::notch::{proposal, enable_step, log_step, NotchInputs, NotchError}` (task 7); `Shared::reboot_due` (task 3); `config_ui` (task 9).

**Contenuto (S6-1):** tre passi con la mappa dei passi di `calib_ui::step_map` («Passo k di 3»).
1. **Prepara**:
   - `INS_GYRO_RATE` letto (consigliato 1, 2 kHz: il profilo lo ha già);
   - «Proponi l'attivazione e il log» (`enable_step` + `log_step`);
   - «Serve il riavvio» con `reboot_panel`;
   - «Rileggi i parametri» quando i parametri del notch sono assenti.
2. **Hover e log** (fuori da G-Controller, prova 11.4): istruzioni brevi. Fai almeno un minuto di hover: la scheda impara `MOT_THST_HOVER` (`MOT_HOVER_LEARN` 2, letto). Poi analizza il log con lo strumento web di ArduPilot.
   - `MOT_THST_HOVER` si mostra con la nota «imparato in volo solo se hai fatto l'hover» e la casella «Ho fatto l'hover con questo peso» («osservazione dell'operatore»).
   - Il valore 0,35 della scheda del 18/11 non si chiama «di fabbrica» finché non è verificato.
3. **Imposta**:
   - campi «frequenza in hover» e «frequenza minima» facoltativa, in Hz, dal log («osservazione dell'operatore»);
   - i valori calcolati con le regole scritte;
   - `INS_HNTCH_HMNCS`, `_ATT` e `INS_LOG_BAT_OPT` mostrati con i nomi dei bit;
   - «Proponi il notch»; errori di `NotchError` per esteso.

- [ ] **Passo 1:** test che devono fallire:
  - `absent_notch_params_offer_reread` (Review Focus 3): ENABLE 1, scaricamento completo, `_MODE` assente → il testo che nomina i parametri assenti (rileggi; se mancano ancora, riavvia) e il pulsante «Rileggi i parametri», mai «non letto»;
  - `propose_without_hover_confirmation_is_off`: «Proponi il notch» resta spento finché la casella dell'hover non è spuntata. È un blocco della procedura, non un consiglio: senza hover `REF` è un valore che la scheda non ha imparato;
  - `notch_fits` (fotografie): i tre passi, errori e assenti, nelle 2 × 2 × 4 combinazioni.
- [ ] **Passo 2:** `cargo test -p gc-app pages::notch`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** controllo del task: PASS. Poi `--sim`: attivazione, riavvio del finto, rilettura, proposta con 80 Hz e pezzo 9 «Fatto».
- [ ] **Passo 5:** commit `G-Controller: pagina Filtro notch`.

### Task 15: Panoramica e documenti allineati

**File:**
- Modifica: `crates/gc-app/src/pages/panoramica.rs` (solo le prove e i testi dei pezzi 8 e 9 se le fotografie lo chiedono), `crates/gc-core/tests/checks.rs` (casi della Panoramica sui parametri del banco)
- Modifica: `Docs/Analisi_G-Controller.md` (§4 pezzi 1, 6-9 con i nomi della decisione 3 e il rimando a questo piano; §4 «Nella base ci sono…»), `DESIGN.md` (componente «Pagine di configurazione»: intestazione con la pastiglia, righe dei parametri, proposta e valori di prima, tessere del verso), `PRODUCT.md` (solo se S1-3)

**Interfacce:**
- Consuma: `checks::evaluate` con i pezzi 8 e 9 nuovi (task 4, 7).

- [ ] **Passo 1:** test che devono fallire, in `tests/checks.rs`:
  - `bench_state_pieces`: sui `bench_params` del finto il pezzo 8 non è più «Il calcolo arriva col pezzo 8» e il pezzo 9 resta `AfterFlight`;
  - `piece_page_and_overview_agree`: per i cinque pezzi, la pastiglia della pagina (da `cx.pieces`) e la riga della Panoramica hanno lo stesso stato e lo stesso dettaglio (un `PieceReport`, due viste).
- [ ] **Passo 2:** FAIL. **Passo 3:** allinea le fotografie della Panoramica con i dettagli nuovi; nessun testo tagliato nelle 2 × 2 × 4 combinazioni.
- [ ] **Passo 4:** rileggi i documenti modificati contro il codice: nessun nome vecchio (`GPS_POS1_*`, `ATC_ACCEL_*`), nessun valore diverso, nessun rimando rotto. Controllo del task: PASS.
- [ ] **Passo 5:** commit `G-Controller: Panoramica e documenti delle pagine di configurazione`.

### Task 16: Verifica al banco con il proprietario

**File:**
- Crea: `Docs/Verifica_al_banco_configurazione.md` (lista e, dopo, esiti con la data)
- Modifica: `Docs/Analisi_G-Controller.md` §9 (esiti) e le tolleranze in `calc/battery.rs` solo se il banco le smentisce, con i loro test

La verifica la fa il proprietario, **sempre senza eliche**, con la FC collegata via UDP 14550. L'agente prepara la lista, guida e scrive gli esiti.

- [ ] **Passo 1:** `cargo build --release -p gc-app`, avvio senza argomenti, parametri letti. Le cinque pagine si aprono; le pastiglie sono uguali alla Panoramica.
- [ ] **Passo 2:** telaio:
  - `FRAME_*` 1/1 e `AHRS_ORIENTATION` 4 letti;
  - alzando il muso il beccheggio sale e il disegno segue;
  - la posizione del punto O misurata col metro dal baricentro (prova 8.2): le tre posizioni calcolate (due IMU e antenna) si leggono prima di «Proponi gli offset» e i nove valori sono diversi; proposti e scritti dai Parametri;
  - riavvio, e la riga «Serve il riavvio» sparisce.
- [ ] **Passo 3:** batteria:
  - prova 4.2 col multimetro: errore prima e dopo, sotto 1 %;
  - prova 4.3 alimentando da P3/P5 con un carico noto e il multimetro in serie: uno o due punti, offset < 0,1 A ed errore < 3 %;
  - annota se la tensione letta dalla FC è quella della batteria dei motori con il cablaggio di volo (due XT60);
  - soglie proposte e scritte.
- [ ] **Passo 4:** failsafe:
  - le frasi per esteso contro i valori nei Parametri;
  - G-Controller chiuso a scheda disarmata: la scheda scrive il failsafe GCS (STATUSTEXT) solo se armata. Annota cosa arriva;
  - con il recinto proposto e senza fix: il PreArm che compare, per la voce «da verificare».
- [ ] **Passo 5:** parametri iniziali: l'anteprima sulla scheda vera, la scrittura dai Parametri (più di 5 modifiche → revisione), «Riproponi i valori di prima» e la riscrittura.
- [ ] **Passo 6:** notch, a terra: attivazione e log, riavvio, i parametri `INS_HNTCH_*` che compaiono, `FFT_ENABLE` presente o no sulla 4.8.0-dev di oggi (per S6-2). Il resto si fa dopo il primo hover (prova 11.4-11.5), con la stessa lista.
- [ ] **Passo 6 bis:** voci del finto da confrontare con la scheda vera (scelte del banco o fatti non verificati nel finto):
  - dopo `INS_HNTCH_ENABLE` = 1 gli altri `INS_HNTCH_*` compaiono alla rilettura o solo dopo il riavvio, e prima del riavvio si scrivono per nome? (decide l'interruttore `notch_visible_at_once` del finto);
  - `INS_HNTCH_ENABLE` ha `RebootRequired` nei metadati incorporati o no (la riga «Serve il riavvio»);
  - i valori di fabbrica (FREQ 80, BW 40, ATT 40, HMNCS 3, REF 0, MODE 1, OPTS 0, FM_RAT 1,0, ESCMSK 0) e l'ordine del gruppo notch;
  - `TRUE_VOLT_MULT` 15,9 e `TRUE_AMP_PERVLT` 28,0 del finto sono scelte del banco, non fatti: con il multimetro i veri valori della scheda;
  - `BATT_MONITOR` 0: la scheda non manda BATTERY_STATUS, il finto sì (dal modello di volo);
  - `AP_BattMonitor_Analog` filtra o media la tensione del pin? (il finto non filtra, ha solo il rumore `PIN_NOISE_*`);
  - il telaio (`FRAME_CLASS`/`FRAME_TYPE`) vale dall'avvio: scritto, la prova motori resta rifiutata fino al riavvio?
- [ ] **Passo 7:** scrivi gli esiti e le date. Correggi i fatti «da verificare» nel piano, nei documenti e nei testi a schermo, con i loro test. Controllo del task: PASS.
- [ ] **Passo 8:** commit `G-Controller: verifica al banco delle pagine di configurazione`.

---

## Autorevisione

- **Copertura della spec** (Analisi §4, pezzi 1, 6-9):
  - telaio Quad X fisso, verso con disegno, offset → task 10;
  - batteria dal vivo, taratura col multimetro, soglie 3S → task 5 e 11;
  - failsafe radio, batteria, GCS, EKF e recinto con l'azione scritta per esteso → task 6 e 12;
  - calcolo da elica 10" e 3S con anteprima → task 4 e 13;
  - notch legato al gas per tutte le IMU → task 7 e 14;
  - un solo giudizio per la Panoramica → task 4, 7 e 15;
  - §8 sicurezza (scrittura da disarmato, conferma, rilettura) → decisione 1, task 2, 3 e 9;
  - §10 aspetto → test di fotografie in ogni pagina;
  - prove 8.1, 8.2, 4.2, 4.3, 9.5, 9.6, 11 e 11.5 → task 16.
- **Coerenza dei tipi:** `Plan`, `Before`, `Revert`, `Hold` (task 2) usati dal task 9; `reboot_due: BTreeSet<String>` (task 3) usato dai task 8, 9 e 14; `Airframe`/`Chemistry` (task 1) usati dai task 4, 11 e 13; `Averager`, `volt_mult`, `amp_scale`, `amp_two_point` (task 5) usati dai task 8 e 11; `Trigger`, `Line`, `lines` (task 6) usati dal task 12; `NotchInputs`, `proposal`, `enable_step`, `log_step` (task 7) usati dal task 14. Nomi controllati uno per uno.
- **Review Focus:** cinque casi, ognuno con il suo test nel task che possiede il codice.
- **Proporzione:** il piano dà firme, regole, valori e nomi dei test, senza corpi di funzione. Le formule stanno una volta sola, nella sezione dei fatti del firmware, e i task le richiamano.
- **Punti da vedere alla revisione:**
  - la regola del notch (decisione 10) dipende da una lettura di master fatta nel task 7 prima dei test;
  - il test `proposal_has_only_differences` del task 13 si scrive sulla baseline vera, nome per nome: la baseline del 18/11 è un dato di prova, non lo stato della scheda di oggi.
