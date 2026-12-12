# G-Controller, joypad come radiocomando: piano di sviluppo

> **Registro dello sviluppo.** Questo piano è stato eseguito e resta come registro: il codice cita le sue decisioni e i suoi task, e le caselle dei passi non sono state spuntate. Il software com'è oggi (0.4.8) è descritto in [Analisi_G-Controller.md](Analisi_G-Controller.md), [PRODUCT.md](../PRODUCT.md), [DESIGN.md](../DESIGN.md) e nelle specifiche dei pezzi; le prove ancora da fare sulla scheda sono nelle liste `Verifica_*.md`.

> **Per chi esegue il piano (agente):** SOTTO-SKILL RICHIESTA: superpowers:subagent-driven-development (consigliata) oppure superpowers:executing-plans, un task alla volta. I passi usano le caselle (`- [ ]`) per tenere il conto.

**Obiettivo:** costruire il pezzo 4, «Joypad e modi di volo». Un joypad Bluetooth letto con SDL3 sostituisce la radio: G-Controller manda MANUAL_CONTROL a 50 Hz da un thread suo, trasforma i pulsanti in comandi MAVLink protetti da gesti, sorveglia il joypad e, se lo perde, esegue la procedura della spec. Il volo con il joypad resta bloccato finché la prova al banco non è superata con quel joypad.

**Architettura:** quattro thread, come nella spec («Architettura»): lettura del joypad (200 Hz, l'unico che chiama SDL3), invio e sicurezza (50 Hz), worker del collegamento (esistente, unica uscita verso la scheda) e interfaccia.
- `gc-core::pilot` contiene la logica, pura e provata con il tempo virtuale: modello della scheda, sagomatura, gesti, supervisore, controlli, configurazione, criteri della prova al banco. Contiene anche il lettore generico, i joypad finti e il runtime del thread di invio.
- `gc-pad` è un crate nuovo, l'unico che dipende da SDL3: un involucro sottile su `sdl3-sys` che implementa il trait `PadInput` di `gc-core`.
- `gc-app` riceve la pagina del joypad, la fascia d'allarme e il passaggio delle proposte alla pagina Parametri.
- Il veicolo finto (`gc-core::sim`) impara MANUAL_CONTROL, l'eco RC_CHANNELS, i failsafe e i comandi: il flusso intero, perdite comprese, si prova con `gc-app --sim`.

**Tecnologie:** Rust stable, `mavlink` 0.21, `crossbeam-channel` 0.5, `serde` + `toml` 0.8, `eframe`/`egui` 0.37; `sdl3-sys = "=0.7.3"` (versione `0.7.3+SDL-3.4.20`) con la `SDL3.dll` ufficiale 3.4.20; `windows-sys` (la versione già in `Cargo.lock`) per il suono d'allarme; WiX 5 per l'MSI.

**Spec:** [Joypad_Sicurezza.md](Joypad_Sicurezza.md) (requisiti e sistema di sicurezza, vincolante), [Ricerche/Joypad_radiocomando.md](Ricerche/Joypad_radiocomando.md) (fonti e «Riepilogo pratico per l'implementazione»), [Analisi_G-Controller.md](Analisi_G-Controller.md) (pezzo 4), [PRODUCT.md](../PRODUCT.md), [DESIGN.md](../DESIGN.md). Chi esegue un task legge la spec e questo piano: il piano argomenta dalla spec.

## Vincoli globali

- Il joypad **sostituisce** la radio: a bordo non c'è nessuna ricevente. Nessun codice, testo o controllo presume un ingresso RC.
- **Il volo con il joypad resta bloccato** finché la prova al banco (livello 6) non è superata con quel joypad. L'esito si salva per GUID del joypad nelle impostazioni dell'utente (`%APPDATA%\G-Controller\joypad\<GUID>.toml`) e vale solo con lo stesso `SAFETY_REVISION` e la stessa impronta della configurazione e della mappa di SDL del joypad (task 7).
- MANUAL_CONTROL parte a **50 Hz fissi** (periodo 20 ms, scadenze assolute) dal thread «gc-pilot», che non chiama mai SDL. Passa dal worker del collegamento, l'unica uscita verso la scheda, che segna l'ora di ogni invio vero.
- Codifica di MANUAL_CONTROL: mittente 255/190; `target` = sysid dell'HEARTBEAT della scheda; x, y, r fra −1000 e 1000; **z fra 0 e 1000, 500 a riposo**; mai INT16_MAX; sempre tutti e quattro gli assi; `buttons`, `buttons2` ed estensioni a 0.
- **Il flusso non si ferma mai mentre la scheda è armata.** Uno stato d'armamento ignoto (HEARTBEAT più vecchio di 1,5 s, o collegamento non `Connected`) vale come armato. Le sole eccezioni sono i due silenzi della prova al banco (passi 5 e 7), al massimo 3 s ciascuno.
- La procedura di perdita (livello 2 della spec) è una macchina a stati pura, `pilot::safety`, provata con il tempo virtuale (istanti costruiti da una base, nessuna attesa).
- I pulsanti diventano comandi MAVLink:
  - `MAV_CMD_DO_SET_MODE`, con param1 1 e param2 = numero del modo;
  - `MAV_CMD_COMPONENT_ARM_DISARM`: (1, 0) arma, (0, 0) disarma, (0, 21196) spegne i motori;
  - `MAV_CMD_DO_AUX_FUNCTION`;
  - `MAV_CMD_NAV_TAKEOFF`, con param3 1.

  Il 21196 sta solo dietro il gesto critico (combinazione di due pulsanti tenuta 1 s) o dietro il pulsante a schermo con conferma. Il 2989 non si manda mai.
- Tempi e soglie *(scelte della procedura)*. Sono costanti in `pilot/mod.rs` e l'interfaccia non le cambia mai:
  - lettura a 200 Hz; età massima della fotografia 100 ms; silenzio massimo del segnale di vita 150 ms;
  - ripiego dopo 5 s *(scelta dell'utente)*; «Riprendi il comando» tenuto 1 s; rampa da neutro 0,4 s; rampa Cine/Normale 0,5 s;
  - eco ± 2 µs con l'uscita ferma da 0,5 s;
  - batteria del joypad: per armare almeno 20 %, avviso sotto il 20 %, allarme sotto il 10 %;
  - comandi: un nuovo tentativo ogni 400 ms, al massimo 3 invii.
- **Solo dati veri.** A schermo vanno solo valori da MAVLink, dai parametri o calcolati da G-Controller su quei dati. Ogni valore scelto da G-Controller (zone morte, expo, tempi, soglie, tempi dei gesti) porta la scritta «scelta della procedura». Un valore che manca si scrive «—».
- Colori: ciano o blu = impostato o selezionato; magenta = obiettivo o consigliato; verde, ambra e rosso = solo stato, sempre con icona e parola (DESIGN.md, «La Legenda Fissa»).
- Nessun testo sovrapposto o tagliato. Si controlla in tre misure della finestra, la predefinita (1360×860), 1000×860 e la minima (1000×640), e nei due temi.
- I parametri si scrivono solo dalla strada che esiste già (`Command::SetParam`, controllo dell'armato nel worker, rilettura). La conferma esplicita è «Scrivi sulla scheda» della pagina Parametri.
- `SAFETY_REVISION` (in `pilot/mod.rs`) sale di 1 a ogni modifica che cambia il comportamento di `safety.rs`, `gestures.rs`, `preflight.rs`, `input.rs`, `runtime.rs`, `bench.rs` o `bench_run.rs` (il giudice dei passi e la prova intera, che decidono il «superato»; dalla revisione del task 25), quando cambia la versione di SDL distribuita o quella del firmware della scheda ammessa, e quando cambia la codifica dell'impronta della prova (task 7). Così le prove al banco salvate decadono: scheda, firmware e versioni di SDL e di G-Controller non sono nell'impronta, e le regge solo questa regola.
- **Debito tecnico zero:** niente TODO, avvisi o documenti superati, e ogni osservazione minore della revisione si corregge nel task. A ogni task, da `G-Controller/`, devono essere puliti `cargo test --workspace`, `cargo clippy --workspace --all-targets -- -D warnings` e `cargo fmt --check`.
- Lingua: interfaccia, documenti e commenti in italiano; numeri con la virgola decimale e il segno «−».
- Rete: solo il download approvato dall'utente, cioè SDL3 3.4.20 dalle release ufficiali di libsdl-org/SDL (task 14).
- Git: si lavora sul ramo `g-controller-base`, con un ramo per task se si lavora in parallelo (vedi «Parallelismo»). Si aggiungono solo i file del task, per percorso: mai `git add -A`, perché altri agenti lavorano nello stesso worktree. Il push lo fa l'utente.

## Decisioni prese in autonomia

L'utente ha autorizzato il lavoro senza domande, con la regola «su ogni scelta l'opzione più sicura e tecnicamente solida». Queste sono le scelte che la spec lascia aperte o che il piano precisa; il task 26 le riporta in `Joypad_Sicurezza.md`.

1. **SDL3 3.4.20 con `sdl3-sys =0.7.3`** (generato da SDL 3.4.20). Si scarica solo `SDL3-devel-3.4.20-VC.zip`, che contiene `SDL3.dll`, la libreria d'importazione `SDL3.lib` e `LICENSE.txt`. I binari non hanno una firma: i `.sig` della release coprono solo i sorgenti. Si controlla quindi lo SHA-256 contro il `digest` che l'API di GitHub pubblica per quel file.
2. **Nessun `gamecontrollerdb.txt` fissato nell'MSI.** Il suo download non è approvato, e i joypad candidati (DualSense, DS4, Xbox, 8BitDo) passano per i driver HIDAPI di SDL, che non usano le mappe. Resta il file facoltativo dell'utente `%APPDATA%\G-Controller\gamecontrollerdb.txt`. Il controllo 11 verifica la versione di SDL3.
3. **Solo i «gamepad» di SDL.** Un joystick senza mappa da gamepad non compare nell'elenco; la pagina del joypad mostra quanti dispositivi non si possono usare come gamepad (decisione del coordinatore al task 15). L'assegnazione degli assi lavora sui quattro assi delle levette del gamepad standard.
4. **Compensazione esatta.** La compensazione delle zone morte della scheda si calcola con un modello della catena intera di ArduCopter 4.7.3 (`manual_override`, `pwm_to_angle_dz_trim`, `pwm_to_range_dz`, `get_control_mid`, banda della salita), non con la formula approssimata z = 500 ± (THR_DZ + …). Con i parametri della scheda, la prima unità viva è +53/−51 su rollio e imbardata, +51/−53 sul beccheggio (invertito); sulla salita z vale 598 e 403.
5. **Il cancello di attivazione** (parametri) aggiunge all'elenco della spec:
   - `RCMAP_ROLL`, `RCMAP_PITCH`, `RCMAP_THROTTLE` e `RCMAP_YAW` a 1, 2, 3 e 4;
   - sui canali 1-4: MIN ≤ 1300, MAX ≥ 1700, TRIM = (MIN + MAX)/2 e REVERSED = 0;
   - `RC1..4_OPTION` = 0, e nessun `RCn_OPTION` = 46;
   - `ARMING_SKIPCHK` = 0.

   Valgono i nomi della 4.7: senza alias della 4.6 e senza conversioni di unità, una scheda più vecchia non si attiva.
6. **`MAV_OPTIONS` (bit 0) non si propone in automatico:** taglierebbe fuori gli script del banco, che usano il sysid 250. La pagina lo spiega.
7. **Le proposte dei parametri passano alla pagina Parametri** come modifiche non scritte, la stessa strada di «Carica da file». La scrittura avviene lì con «Scrivi sulla scheda» e la rilettura.
8. **Il passo 7 della prova al banco si fa dentro G-Controller.** Si silenzia tutto l'invio per al massimo 3 s, ed è proprio quello che la scheda vede quando G-Controller, il PC o il Wi-Fi cadono. La chiusura vera e il Wi-Fi staccato vanno nelle verifiche finali (task 27): non dipendono dal joypad.
9. **La prova superata vale per GUID**, con lo stesso `SAFETY_REVISION` e con un'impronta della mappa degli assi, dei gesti di «Spegni i motori», «Arma / disarma» e «Riprendi il comando» e della mappa di SDL del joypad (`SDL_GetGamepadMapping`: un `gamecontrollerdb.txt` dell'utente che rimappa il joypad annulla la prova). Cambiarli annulla la prova; le curve e la calibrazione no (la calibrazione la chiude il cancello della configurazione). Con una mappa di SDL vuota la prova non si registra e non vale. Il GUID di SDL comprende il bus: una prova via USB non vale via Bluetooth. La mappa entra nell'impronta come testo grezzo, byte per byte come la dà SDL, mai in una forma canonica (coppie ordinate, senza `platform:`, `crc:` o nome): una forma canonica chiederebbe un parser che segua SDL, e una sua divergenza farebbe valere la prova per una mappa non provata, la direzione pericolosa; il testo grezzo può solo annullare la prova anche per un cambio cosmetico, la direzione sicura. La versione di SDL è fissata (`vendor/sdl3`), quindi un cambio di SDL è un atto voluto.
10. **Gesti:**
    - i tempi sono fissi per azione e l'interfaccia non li cambia;
    - la pressione semplice agisce al rilascio, solo se il pulsante è stato tenuto meno di 1 s;
    - i due pulsanti di una combinazione vanno premuti entro 300 ms l'uno dall'altro e non hanno azioni proprie;
    - «Spegni i motori» va solo su una combinazione di due pulsanti, senza il gesto delle levette;
    - le azioni «Spegni i motori», «Arma / disarma» e «Riprendi il comando» sono obbligatorie;
    - «Decollo» si tiene 1,5 s, alla quota di `PILOT_TKO_ALT_M`, e non c'è se quel valore è 0;
    - non c'è la ripetizione automatica: nessuna azione la usa;
    - c'è un solo profilo pronto, quello predefinito della spec.
11. **Una tenuta conta solo fino all'ultimo segnale di vita:** un joypad congelato con un pulsante «premuto» non completa mai un gesto.
12. **Modi alla perdita che la spec non nomina.**
    - RTL, SmartRTL, Land e Auto_RTL non si toccano, né subito né a 5 s.
    - Brake non si tocca subito, poi a 5 s ripiego.
    - Ogni altro modo, o un modo ignoto, chiede subito Loiter.
13. **Batteria:** un joypad via cavo (`NO_BATTERY` di SDL) supera il controllo; una batteria ignota (−1) no.
14. **Due joypad con lo stesso GUID collegati** bloccano l'attivazione e l'armamento.
15. **I gesti contano solo con il joypad attivato.** Prima di riprendere il comando, dal joypad valgono solo «Riprendi il comando» e «Spegni i motori». I pulsanti a schermo (RTL, Land, Loiter, Spegni i motori) funzionano sempre, a collegamento vivo.
16. **Le funzioni ausiliarie** vengono da un elenco del profilo, `[[pilot_aux]]`, vuoto per questa scheda: non ha fotocamera, pinza né relè (PRODUCT.md, principio 2). La codifica e la risposta del veicolo finto sono comunque provate.
17. **Avvio di prova.** `--sim` usa il veicolo finto e un joypad finto comandato dalla pagina; `--sim --sdl` usa il joypad vero con il veicolo finto. Con `--sim` nessun esito della prova al banco si scrive su disco. Un esito ottenuto con una scheda che dichiara parametri `SIM_*` (SITL) non si salva mai.
18. **`SDL3.dll` si carica all'avvio.** Per `cargo run` e `cargo test` il `build.rs` di `gc-pad` la copia accanto agli eseguibili; l'MSI la installa accanto a `gc-app.exe`; `build-msi.cmd` ne verifica lo SHA-256.
19. **Il risparmio energetico del Wi-Fi del Pi** (controllo 11) G-Controller non lo può leggere. Blocca l'armamento finché l'utente non lo conferma, una volta per installazione; la data della conferma si salva.
20. **I silenzi della prova al banco** («Ferma l'invio», «Silenzia tutto», «Blocca la lettura») durano al massimo 3 s e finiscono prima se l'HEARTBEAT dice disarmata.
21. **Nella Panoramica il pezzo è «Fatto»** con il cancello superato, la prova al banco superata e un'eco che non smentisce l'uscita. L'eco è vincolante prima di armare (controllo 6).
22. **Cine scala rollio, beccheggio e imbardata, non la salita:** con le levette in fondo si sale e si scende sempre alla velocità piena.
23. **Zona morta interna prima della calibrazione:** 0,15 *(scelta della procedura)*, prudente contro la deriva delle levette. La calibrazione la porta a rumore × 1,3, fra 0,05 e 0,25.
24. **Suono d'allarme:** `MessageBeep` di Windows ogni 2 s, mentre il joypad è perso.
25. **Una configurazione che non si carica** lascia il joypad non attivabile, né per il volo né per il banco, e il suo salvataggio si rifiuta. Un file illeggibile si rifiuta a ogni caricamento, anche dopo un riavvio, finché l'utente, letto il motivo, non sceglie «Riparti dai valori predefiniti»: il file va in una copia numerata `<guid>.toml.<n>.bak` che non sostituisce mai una copia più vecchia, e si riparte senza prova superata. Un file con uno schema più nuovo resta com'è: non si sovrascrive e non si mette da parte. I valori predefiniti automatici valgono solo per il file che non c'è.
26. **Nessun pulsante a uomo presente.** La spec lo dà come opzione facoltativa, e non protegge da un joypad muto.
27. **La guida «cinematografica» sulla scheda** (`ATC_INPUT_TC`, `LOIT_BRK_JRK_M`) non si propone. Il modo Cine è solo di G-Controller e non scrive niente sulla scheda.
28. **Il passa-basso** del primo ordine (τ 30 ms) si accende da solo quando la calibrazione trova un rumore oltre la zona morta massima (1,3 × rumore > 0,25), con un avviso.
29. **La mappa di SDL che cambia a joypad attivato** (rimappatura di SDL, `SDL_EVENT_GAMEPAD_REMAPPED`): con la scheda disarmata il runtime disattiva il joypad con l'avviso «La mappa del joypad è cambiata: rifai la prova al banco»; con la scheda armata o d'armamento ignoto vale come joypad perso (il percorso di perdita del supervisore: levette neutre, Loiter, ripiego a 5 s), e la ripresa non si concede finché la mappa in uso non torna quella dell'attivazione. Vale per l'attivazione di volo e per quella del banco. Lo stato porta il motivo vero, non un «Muto» o uno «Scollegato».

## Punti di attenzione (Review Focus)

Cinque casi che la spec implica e che è facile lasciar scoperti, dal più probabile. Ognuno ha il suo test nel task che possiede il codice.

1. **Il joypad muore a metà di una tenuta** (per esempio Back + Start premuti da 0,6 s): lo stato congelato dice ancora «premuto», ma il gesto non deve completarsi mai. Test `hold_does_not_complete_on_a_frozen_pad` (task 4).
2. **L'HEARTBEAT invecchia per un buco del Wi-Fi mentre la scheda è armata:** lo stato ignoto non vale come disarmata, e il flusso non si ferma né perde le levette. Test `stale_heartbeat_never_stops_the_stream` (task 5).
3. **La scheda si riavvia o si ricollega a metà sessione:**
   - la home si dimentica finché non arriva una HOME_POSITION nuova, quindi il «GPS buono» torna falso;
   - il cancello non usa parametri da rileggere.

   Test `reboot_clears_home` (task 10) e `stale_params_fail_check_2` (task 6).
4. **Il thread di invio resta indietro** (PC rallentato, risveglio dalla sospensione): non deve recuperare a raffica i pacchetti vecchi, e il flusso continua con la finestra ridotta a icona, senza dipendere dai fotogrammi dell'interfaccia. Test `next_deadline_skips_missed_ticks` e `runtime_runs_without_ui_reads` (task 18).
5. **Due joypad uguali collegati, o lo stesso joypad passato da USB a Bluetooth:** con due GUID uguali l'attivazione si rifiuta; con il cambio di bus il GUID cambia e la prova non si eredita. Test `two_pads_with_the_same_guid_block_activation` (task 6) e `bench_pass_is_per_guid` (task 7).

## Parallelismo

Ogni task parte da un ramo suo, creato dalla punta di `g-controller-base` dopo l'unione dei task da cui dipende. Dentro un gruppo i task toccano file diversi. L'unica eccezione è `Cargo.lock` (task 14 e 19): in un conflitto si tiene una delle due versioni e si rilancia `cargo build`. I moduli di `gc-core::pilot` e le schede della pagina del joypad nascono vuoti nei task 1 e 20, così i task paralleli non toccano mai lo stesso `mod.rs`. In questo worktree altri agenti lavorano ancora (oggi `params/meta.rs`): nessun task di questo piano tocca quel file.

| Gruppo | Task | Dopo | File di ogni task (nessuno in comune nel gruppo) |
|---|---|---|---|
| 0 | 1, 9, 14 | — | 1: `gc-core/src/lib.rs`, `pilot/mod.rs`, `pilot/types.rs`, file vuoti di `pilot/` · 9: `vehicle.rs`, `streams.rs` · 14: `Cargo.toml` del workspace, `Cargo.lock`, `crates/gc-pad/`, `vendor/sdl3/` |
| 1 | 2, 4, 5, 8, 10, 13, 15, 16 | 1 (10 anche 9; 15 e 16 anche 14) | 2: `pilot/board.rs` · 4: `pilot/gestures.rs` · 5: `pilot/safety.rs` · 8: `pilot/bench.rs` · 10: `link.rs`, `tests/link_pilot.rs` · 13: `pilot/input.rs`, `pilot/fake.rs`, `tests/pilot_input.rs` · 15: `gc-pad/src/` · 16: `installer/` |
| 2 | 3, 6, 11 | 2 | 3: `pilot/shaping.rs` · 6: `pilot/preflight.rs` · 11: `sim/copter.rs`, una riga di `sim/mod.rs` |
| 3 | 7, 12, 17 | 7: 3 e 4 · 12: 11 · 17: 6 | 7: `pilot/config.rs`, `pilot/shaping.rs` (attributi serde), `pilot/types.rs` (attributi serde, un test), `pilot/mod.rs` (commento di `SAFETY_REVISION`) · 12: `sim/mod.rs`, `tests/sim_pilot.rs`, `tests/sim.rs` · 17: `profile/seacontroller.toml`, `profile.rs`, `checks.rs`, `tests/checks.rs`, una riga di `gc-app/src/app.rs` |
| 3b | 17b | 7, 13 e 15 | `pilot/types.rs`, `pilot/fake.rs`, `pilot/input.rs`, `tests/pilot_input.rs`, `gc-pad/src/pad.rs`, `gc-pad/examples/mapping.rs` |
| 3c | cancello «Verifica della mappa SDL (utente)» | 17b | nessun file: l'esito lo scrive il task 27 in `Docs/Joypad_Sicurezza.md`. I task 18-26 non lo aspettano (girano con il joypad finto); il task 27 non si chiude senza |
| 4 | 18 | 3-8, 10, 12, 13, 17b | `pilot/runtime.rs`, `tests/pilot_runtime.rs` |
| 5 | 19 | 15, 17, 18 | `gc-app/Cargo.toml`, `main.rs`, `app.rs`, `banner.rs`, `pages/mod.rs`, `pages/parametri.rs`, `pages/parametri/files.rs` |
| 6 | 20 | 19 | `pages/mod.rs` (registro), `pages/joypad.rs`, `pages/joypad/*.rs` (le schede nascono vuote) |
| 7 | 21, 22, 23, 24, 25 | 20 | 21: `joypad/sticks.rs` · 22: `joypad/curves.rs` · 23: `joypad/buttons.rs`, `joypad/drawing.rs` · 24: `joypad/board.rs` · 25: `joypad/bench.rs` |
| 8 | 26 | tutti i precedenti | `DESIGN.md`, `PRODUCT.md`, `Docs/Analisi_G-Controller.md`, `Docs/Joypad_Sicurezza.md` |
| 9 | 27 | 26 e il cancello 3c | `Docs/Joypad_Sicurezza.md` (esiti) |

Percorsi brevi: `pilot/…` sta per `crates/gc-core/src/pilot/…`, `sim/…` per `crates/gc-core/src/sim/…`, `tests/…` per `crates/gc-core/tests/…`, `joypad/…` e `pages/…` per `crates/gc-app/src/pages/…`.

## Struttura dei file

```
G-Controller/
  Cargo.toml                         members += "crates/gc-pad" (task 14)
  vendor/sdl3/                       SDL3.dll, SDL3.lib, LICENSE.txt, SHA256SUMS (task 14)
  profile/seacontroller.toml         pezzo «joypad», consigliati del joypad, [[pilot_aux]] (task 17)
  crates/gc-core/src/
    pilot/mod.rs                     moduli e costanti della procedura
    pilot/types.rs                   vocabolario comune: joypad, fotografia, azioni, gesti, comandi
    pilot/board.rs                   modello della scheda: la catena intera di ArduCopter
    pilot/shaping.rs                 calibrazione, zone morte, expo, sensibilità, compensazione
    pilot/gestures.rs                gesti dei pulsanti, mappa predefinita, conflitti
    pilot/safety.rs                  supervisore: stati e procedura di perdita
    pilot/preflight.rs               cancello dei parametri, controlli prima del volo, eco
    pilot/config.rs                  configurazione per GUID, prova superata, file su disco
    pilot/bench.rs                   passi e criteri della prova al banco
    pilot/bench_run.rs               la prova intera: cronologia, giudici, tentativi (task 25)
    pilot/input.rs                   lettore a 200 Hz, fotografia condivisa, fronti dei pulsanti
    pilot/fake.rs                    joypad finto (feature "sim")
    pilot/runtime.rs                 thread di invio a 50 Hz, stato pubblicato, maniglia
    sim/copter.rs                    modello di ArduCopter dentro il veicolo finto
    vehicle.rs, streams.rs, link.rs, sim/mod.rs, checks.rs, profile.rs   modifiche
  crates/gc-pad/                     crate nuovo: build.rs, src/{lib,hints,convert,pad}.rs
  crates/gc-app/src/
    banner.rs                        fascia d'allarme e suono
    pages/joypad.rs                  pagina del pezzo 4 e sue schede
    pages/joypad/{ui,flight,fakepad,sticks,curves,buttons,drawing,board,bench}.rs
  installer/                         componenti di SDL3, licenza, README, controllo dello SHA-256
```

---

### Task 1: Vocabolario del pilota e scheletro di `gc-core::pilot`

**File:**
- Crea: `crates/gc-core/src/pilot/mod.rs` e `crates/gc-core/src/pilot/types.rs`.
- Crea, con il solo commento di modulo (`//!` con il compito scritto in «Struttura dei file»): `board.rs`, `shaping.rs`, `gestures.rs`, `safety.rs`, `preflight.rs`, `config.rs`, `bench.rs`, `input.rs`, `fake.rs` e `runtime.rs` in `pilot/`. `mod.rs` li dichiara tutti, `fake` con `#[cfg(feature = "sim")]`.
- Modifica: `crates/gc-core/src/lib.rs` (`pub mod pilot;`).

**Interfacce:**
- Consuma: `crate::modes::copter_mode_name`.
- Produce: le costanti di `pilot/mod.rs` e i tipi di `types.rs`, riesportati da `pilot` (`pub use types::*;`).

```rust
// pilot/mod.rs: scelte della procedura (Joypad_Sicurezza.md), mai modificabili dall'interfaccia
pub const SEND_PERIOD: Duration = Duration::from_millis(20);      // 50 Hz
pub const READ_PERIOD: Duration = Duration::from_millis(5);       // 200 Hz
pub const SNAPSHOT_MAX_AGE: Duration = Duration::from_millis(100);
pub const LIFE_SILENCE: Duration = Duration::from_millis(150);
pub const FALLBACK_AFTER: Duration = Duration::from_secs(5);       // scelta dell'utente
pub const RESUME_RAMP: Duration = Duration::from_millis(400);
pub const DRIVE_RAMP: Duration = Duration::from_millis(500);
pub const ARMED_FRESH: Duration = Duration::from_millis(1500);
pub const ECHO_TOLERANCE_US: u16 = 2;
pub const ECHO_STABLE: Duration = Duration::from_millis(500);
pub const BATTERY_ARM_MIN: u8 = 20;
pub const BATTERY_ALARM: u8 = 10;
pub const COMMAND_RETRY: Duration = Duration::from_millis(400);
pub const COMMAND_ATTEMPTS: u8 = 3;
pub const BENCH_MUTE_MAX: Duration = Duration::from_secs(3);
pub const CAPTURE_TIMEOUT: Duration = Duration::from_secs(5);
pub const SAFETY_REVISION: u32 = 10;  // 2: il cancello vuole FS_THR_VALUE < RC3_MIN − 10 (task 11)
                                      // 3: scheda 4.8.0-dev, bit 14 di RC_OPTIONS spento, ARMING_RUDDER 0, FS_THR_VALUE ≥ 910 (task 12b)
                                      // 4: eventi di «Spegni i motori» dal motore dei gesti (task 8, giro 2: 3 sul suo ramo, parallelo al 12b)
                                      // 5: runtime del pilota, ripiego rifiutato da G-Controller, «in dubbio» e identità nel cancello (task 18)
                                      // 6: nessun salvataggio della configurazione con il joypad attivato (task 22)
                                      // 7: prova a secco: gesti riconosciuti senza agire, motore dei gesti azzerato all'entrata e all'uscita (task 23)
                                      // 8: l'azzeramento all'entrata nella prova a secco già nel giro che la chiede (task 23, giro 2)
                                      // 9: cronologia della prova al banco con ogni HEARTBEAT e RC_CHANNELS arrivati (linea dell'unione, mai uscita da sola)
                                      // 9: prova al banco guidata, bench e bench_run nella regola (task 25, giri 1-11, in parallelo al 9 qui sopra)
                                      // 10: unione delle due linee nella 0.2.7: una prova salvata con il 9 di una linea non vale
pub const PILOT_MODES: [u32; 3] = [2, 5, 16];                     // AltHold, Loiter, PosHold

// pilot/types.rs (le derive: Debug, Clone, PartialEq; Copy, Eq, Hash, Ord dove servono;
// Serialize, Deserialize su PadAxis, PadButton, FlightMode, AuxPosition, Action, Gesture,
// Binding, ButtonMap)
pub const AXES: usize = 6;
pub enum PadAxis { LeftX, LeftY, RightX, RightY, LeftTrigger, RightTrigger }
impl PadAxis { pub const ALL: [PadAxis; AXES]; pub fn index(self) -> usize; pub fn is_stick(self) -> bool }
/// Pulsanti del gamepad standard di SDL3; LeftTrigger e RightTrigger sono virtuali
/// (grilletto premuto oltre 0,6, lasciato sotto 0,4: lo decide il lettore, task 13).
pub enum PadButton { South, East, West, North, Back, Guide, Start, LeftStick, RightStick,
    LeftShoulder, RightShoulder, DpadUp, DpadDown, DpadLeft, DpadRight, Misc1, Touchpad,
    LeftTrigger, RightTrigger }
impl PadButton { pub const ALL: [PadButton; 19]; pub fn bit(self) -> u32 }
pub enum PadStyle { Xbox, PlayStation }
pub enum PadBus { Wired, Wireless, Unknown }
pub struct PadInfo { pub guid: String, pub name: String, pub style: PadStyle, pub bus: PadBus, pub sensors: bool,
    pub sdl_mapping: String }   // testo di SDL_GetGamepadMapping, vuoto se SDL non lo dà o non è UTF-8, con il motivo in PadPoll.notice (richiesto dal task 7, lo aggiunge il task 17b)
pub enum PadBattery { Unknown, NoBattery, Percent { pct: u8, charging: bool } }
/// Assi come li dà SDL: levette −1..1 (y in alto negativa), grilletti 0..1.
pub struct PadReading { pub info: PadInfo, pub axes: [f32; AXES], pub buttons: u32,
    pub battery: PadBattery, pub life: u32 /* segnali di vita dall'ultima poll */ }
pub struct PadPoll { pub pads: Vec<PadInfo>, pub selected: Option<PadReading>,
    pub disconnected: bool, pub notice: Option<String> }
pub trait PadInput: Send {
    fn poll(&mut self) -> PadPoll;
    fn select(&mut self, guid: Option<&str>);
    fn rumble(&mut self, low: f32, high: f32, d: Duration);
}
pub type PadFactory = Box<dyn FnOnce() -> Result<Box<dyn PadInput>, String> + Send>;
pub struct PadSnapshot { pub pad: Option<PadInfo>, pub taken_at: Instant, pub life_at: Option<Instant>,
    pub life_hz: f32, pub axes: [f32; AXES], pub buttons: u32, pub battery: PadBattery,
    pub disconnected_at: Option<Instant>, pub twins: bool }
pub struct ButtonEdge { pub button: PadButton, pub pressed: bool, pub at: Instant }
pub enum PadHealth { Absent, Disconnected, Stale, Silent, Alive }
pub fn pad_health(s: Option<&PadSnapshot>, now: Instant) -> PadHealth;
pub struct Sticks { pub pitch: f32, pub roll: f32, pub climb: f32, pub yaw: f32 }  // −1..1
pub struct ManualControl { x: i16, y: i16, z: i16, r: i16 }                       // campi privati
impl ManualControl {
    pub const NEUTRAL: ManualControl;                     // 0, 0, 500, 0
    pub fn new(x: i32, y: i32, z: i32, r: i32) -> Self;   // x, y, r in ±1000; z in 0..=1000
    pub fn x(&self) -> i16; pub fn y(&self) -> i16; pub fn z(&self) -> i16; pub fn r(&self) -> i16;
    pub fn to_message(&self, target_system: u8) -> MavMessage;
}
pub enum DriveMode { Normal, Cine }
pub enum FlightMode { AltHold, Loiter, Rtl, Land, PosHold, Brake, SmartRtl }
impl FlightMode { pub const ALL: [FlightMode; 7]; pub fn number(self) -> u32;
    pub fn from_number(n: u32) -> Option<FlightMode>; pub fn name(self) -> &'static str }
pub fn returning(mode: u32) -> bool;   // RTL 6, Land 9, SmartRTL 21, Auto_RTL 27
pub enum AuxPosition { Low, Middle, High }   // param2 0, 1, 2
pub enum Action { ArmDisarm, Kill, Resume, Mode(FlightMode), DriveToggle, Takeoff,
    Aux { function: u16, position: AuxPosition } }
pub enum RiskClass { Critical, High, Medium, Low }
impl Action { pub fn class(&self) -> RiskClass; pub fn name(&self) -> String }
pub enum GestureKind { Press, DoublePress, Hold, Combo }
pub enum Gesture { Press(PadButton), DoublePress(PadButton), Hold(PadButton), Combo(PadButton, PadButton) }
impl Gesture { pub fn kind(&self) -> GestureKind; pub fn buttons(&self) -> Vec<PadButton> }
pub struct Binding { pub action: Action, pub gesture: Gesture }
pub struct ButtonMap { pub bindings: Vec<Binding> }
pub enum VehicleCommand { SetMode(FlightMode), Arm, Disarm, ForceDisarm, Takeoff { alt_m: f32 },
    Aux { function: u16, position: AuxPosition } }
impl VehicleCommand { pub fn mav_cmd(&self) -> MavCmd;
    pub fn to_command_long(&self, target: (u8, u8), confirmation: u8) -> MavMessage }
pub struct CommandId(pub u32);
pub enum CommandResult { Accepted, Rejected(MavResult), NoAck, Superseded, NotSent }
pub enum Activation { Flight, Bench }
pub enum Intent { Activate(Activation), Deactivate, Resume, Kill, SetMode(FlightMode), DryRun(bool),
    ConfirmPropsOff(bool), BenchStopStream, BenchMuteAll, BenchStallReader, BenchArmOffCentre,
    ConfigChanged }
```

`pad_health` si decide in quest'ordine:
1. fotografia assente, o `pad` vuoto → `Absent`;
2. `disconnected_at` presente → `Disconnected`;
3. `now − taken_at > SNAPSHOT_MAX_AGE` → `Stale`;
4. `life_at` assente, o `now − life_at > LIFE_SILENCE` → `Silent`;
5. altrimenti `Alive`.

Classi di rischio: `Kill` è critica. `ArmDisarm`, `Resume`, `Takeoff` e `Mode(Rtl | Land | SmartRtl)` sono alte. `Mode(AltHold | Loiter | PosHold | Brake)` e `DriveToggle` sono medie. `Aux` è bassa.

- [ ] **Passo 1:** test che devono fallire, in `types.rs`:
  - `manual_control_clamps_and_never_sends_int16_max`: `ManualControl::new(2000, -2000, -5, i16::MAX as i32)` dà x 1000, y −1000, z 0, r 1000; `NEUTRAL` vale (0, 0, 500, 0).
  - `manual_control_message_targets_the_board`: `to_message(7)` è MANUAL_CONTROL con `target` 7, `buttons` 0, `buttons2` 0 ed `enabled_extensions` 0.
  - `vehicle_commands_encode_as_arducopter_expects`, su `to_command_long((1, 1), c)` (param1, param2, param3, param7):

    | Comando | MAV_CMD | Parametri attesi |
    |---|---|---|
    | `SetMode(Loiter)` | `DO_SET_MODE` | p1 1, p2 5 |
    | `Arm` | `COMPONENT_ARM_DISARM` | p1 1, p2 0 |
    | `Disarm` | `COMPONENT_ARM_DISARM` | p1 0, p2 0 |
    | `ForceDisarm` | `COMPONENT_ARM_DISARM` | p1 0, p2 21196 |
    | `Takeoff { alt_m: 1.5 }` | `NAV_TAKEOFF` | p3 1, p7 1,5 |
    | `Aux { function: 9, position: High }` | `DO_AUX_FUNCTION` | p1 9, p2 2 |

    Più `confirmation == c`.
  - `no_command_carries_2989`: nessuna variante produce p2 = 2989.
  - `pad_health_order`: con base t0, `taken_at` t0 − 101 ms dà `Stale`; con età esatta di 100 ms non è `Stale`; `life_at` t0 − 151 ms dà `Silent`; con `disconnected_at` il risultato è `Disconnected` anche se la fotografia è fresca.
  - `action_classes`: le classi elencate sopra.
  - `button_bits_are_distinct`: i 19 `bit()` sono tutti diversi.
  - `returning_modes`: vero per 6, 9, 21 e 27; falso per 2, 5, 16 e 17.
- [ ] **Passo 2:** `cargo test -p gc-core pilot::types`: FAIL (tipi mancanti).
- [ ] **Passo 3:** implementa `mod.rs` e `types.rs`. `FlightMode::name` usa `copter_mode_name`. `to_message` usa `..MANUAL_CONTROL_DATA::DEFAULT`.
- [ ] **Passo 4:** `cargo test --workspace`, `cargo clippy --workspace --all-targets -- -D warnings` e `cargo fmt --check`: PASS.
- [ ] **Passo 5:** commit `G-Controller: vocabolario del pilota e moduli del joypad`.

### Task 2: Modello della scheda: la catena intera di ArduCopter

**File:**
- Modifica: `pilot/board.rs` (i test stanno nel modulo).

**Interfacce:**
- Consuma: `ManualControl` (task 1) e `checks::ParamLookup`.
- Produce:

```rust
pub enum Ch { Roll, Pitch, Throttle, Yaw }
pub struct Channel { pub min: i32, pub max: i32, pub trim: i32, pub dz: i32 }
pub struct BoardModel { pub roll: Channel, pub pitch: Channel, pub throttle: Channel, pub yaw: Channel, pub thr_dz: i32 }
/// (pos, neg): la più piccola unità positiva e il modulo della più piccola negativa con uscita ≠ 0.
pub struct FirstLive { pub roll: (i16, i16), pub pitch: (i16, i16), pub yaw: (i16, i16),
    pub climb_up: i16 /* z minimo che sale */, pub climb_down: i16 /* z massimo che scende */ }
impl BoardModel {
    pub fn from_params(p: &dyn ParamLookup) -> Result<BoardModel, Vec<String>>; // RC1..4_MIN/MAX/TRIM/DZ, THR_DZ
    pub fn pwm_channel(&self, ch: Ch, v: i16) -> u16;   // manual_override
    pub fn pwm(&self, mc: &ManualControl) -> [u16; 4]; // RC1..RC4
    pub fn angle_in(&self, ch: Ch, pwm: i32) -> i32;     // pwm_to_angle_dz_trim, high_in 4500
    pub fn throttle_in(&self, pwm: i32) -> i32;          // pwm_to_range_dz, 0..1000
    pub fn throttle_mid(&self) -> i32;                   // get_control_mid
    pub fn climb(&self, z: i16) -> i8;                   // −1 scende, 0 nella banda, +1 sale
    pub fn first_live(&self) -> FirstLive;               // ricerca lineare sulle unità
}
```

Formule (Copter-4.7.3; le righe sono nel rapporto di ricerca: `GCS_Common.cpp` `manual_override`, `RC_Channel.cpp`, la salita in `Attitude.cpp`):
- PWM = min + (max − min)·(v + offset)/scala, troncato verso lo zero. Rollio: v = y, offset 1000, scala 2000. Beccheggio: v = −x (invertito). Gas: v = z, offset 0, scala 1000. Imbardata: v = r.
- `angle_in`: limita il PWM a min..max; ≠ 0 solo se PWM > trim + dz o PWM < trim − dz.
- `throttle_in`: limita a min..max; 0 se PWM ≤ min + dz, altrimenti 1000·(PWM − min − dz)/(max − min − dz), in interi.
- `throttle_mid` = `throttle_in((min + max)/2)`.
- `climb`: +1 se `throttle_in` > mid + THR_DZ, −1 se < mid − THR_DZ, altrimenti 0.
- Il canale di ciascuna funzione è RC1-4: il cancello del task 6 vuole `RCMAP_*` di fabbrica.

- [ ] **Passo 1:** leggi le quattro funzioni nei sorgenti di Copter-4.7.3. Se una formula è diversa da quelle qui sopra, fermati e segnalalo: i valori dei test vengono da queste formule e il piano va corretto.
- [ ] **Passo 2:** test che devono fallire. I parametri sono una `HashMap` con i valori della scheda: RC1-4 1100/1900/1500, DZ 20/20/30/20, THR_DZ 100.
  - `pwm_follows_manual_override`: `NEUTRAL` → `[1500; 4]`; (x 1000, y 1000, z 1000, r 1000) → `[1900, 1100, 1900, 1900]`; (−1000, −1000, 0, −1000) → `[1100, 1900, 1100, 1100]`.
  - `throttle_mid_is_480_with_rc3_dz_30`: `throttle_mid() == 480`, `throttle_in(1500) == 480`, `throttle_in(1130) == 0`.
  - `first_live_on_the_board`: roll (53, 51), pitch (51, 53), yaw (53, 51), `climb_up` 598, `climb_down` 403.
  - `climb_band`: `climb(597) == 0`, `climb(598) == 1`, `climb(403) == -1`, `climb(404) == 0`, `climb(500) == 0`.
  - `first_live_follows_the_parameters`: con RC1_DZ 0 il rollio dà (3, 1); con THR_DZ 0 la salita dà `climb_up` 502 e `climb_down` 499.
  - `missing_parameter_is_reported`: senza `RC3_DZ`, `from_params` dà `Err` con `"RC3_DZ"`.
- [ ] **Passo 3:** `cargo test -p gc-core pilot::board`: FAIL.
- [ ] **Passo 4:** implementa con le firme sopra.
- [ ] **Passo 5:** `cargo test --workspace`, clippy, fmt: PASS.
- [ ] **Passo 6:** commit `G-Controller: modello della scheda per la compensazione del joypad`.

### Task 3: Sagomatura delle levette

**File:**
- Modifica: `pilot/shaping.rs`.

**Interfacce:**
- Consuma: `PadAxis`, `Sticks`, `ManualControl`, `DriveMode` e `DRIVE_RAMP` (task 1); `FirstLive` (task 2).
- Produce (le strutture di configurazione con `Serialize, Deserialize, Clone, PartialEq, Debug`):

```rust
pub struct AxisCal { pub center: f32, pub min: f32, pub max: f32 }            // predefinita 0, −1, 1
pub struct AxisSource { pub axis: PadAxis, pub invert: bool }
pub struct AxisMap { pub pitch: AxisSource, pub roll: AxisSource, pub climb: AxisSource, pub yaw: AxisSource }
pub struct Deadzone { pub inner: f32, pub outer: f32 }                        // 0,05..=0,25 e 0,02..=0,05
pub struct Curve { pub dz: Deadzone, pub expo_normal: f32, pub expo_cine: f32 } // expo 0..=0,7
pub struct ShapingConfig { pub map: AxisMap, pub cal: [AxisCal; 4] /* LeftX, LeftY, RightX, RightY */,
    pub pitch: Curve, pub roll: Curve, pub climb: Deadzone /* niente expo sulla salita */, pub yaw: Curve,
    pub lowpass: bool /* decisione 28; predefinito false */ }
impl Default for ShapingConfig
pub const LOWPASS_TAU: Duration = Duration::from_millis(30);
pub fn lowpass(prev: f32, x: f32, dt: Duration) -> f32;   // prev + (x − prev)·(1 − e^(−dt/τ))
pub fn calibrate(raw: f32, cal: &AxisCal) -> f32;
pub fn radial(x: f32, y: f32, inner: f32, outer: f32) -> (f32, f32);
pub fn axial(v: f32, inner: f32, outer: f32) -> f32;
pub fn expo(x: f32, e: f32) -> f32;                  // (1 − e)·x + e·x³
pub fn inner_from_noise(max_noise: f32) -> f32;      // clamp(1,3·rumore, 0,05, 0,25)
pub fn to_units(s: &Sticks, first: &FirstLive) -> ManualControl;
pub struct Shaper;
impl Shaper { pub fn new() -> Shaper; pub fn drive(&self) -> DriveMode; pub fn toggle(&mut self, now: Instant);
    pub fn blend(&self, now: Instant) -> f32 /* 0 Normale … 1 Cine */;
    pub fn shape(&mut self, axes: &[f32; AXES], cfg: &ShapingConfig, board_yaw_expo: bool, now: Instant) -> Sticks }
```

Valori predefiniti *(scelte della procedura)*:
- mappa: beccheggio ← RightY invertito, rollio ← RightX, salita ← LeftY invertito, imbardata ← LeftX;
- zona morta interna 0,15 (decisione 23) ed esterna 0,03 su ogni asse;
- expo: beccheggio e rollio 0,3 in Normale e 0,5 in Cine; imbardata 0,3 e 0,3.

`calibrate` è a due tratti: (raw − center)/(max − center) sopra il centro, (raw − center)/(center − min) sotto, limitato a −1..1.

`radial` è la zona morta radiale scalata: m = |v|; m' = clamp((m − inner)/(1 − outer − inner), 0, 1); la direzione si conserva. `axial` fa lo stesso su un asse solo.

`to_units`: 0 dà esattamente 0 (z = 500). Con v > 0 l'uscita è start + round((1000 − start)·v), con start = `FirstLive.*.0`, e così per v < 0 con `.1` e il segno. La salita fa lo stesso fra 500 e i suoi estremi: v > 0 dà `climb_up` + round((1000 − `climb_up`)·v); v < 0 dà `climb_down` − round(`climb_down`·|v|). L'arrotondamento è `f32::round`. Il beccheggio positivo (avanti) va in x positivo.

`shape`:
1. legge gli assi della mappa (inversione compresa) e li calibra con `cal`; con `cfg.lowpass` li passa per `lowpass`, con lo stato tenuto da `Shaper`;
2. applica la zona morta radiale a beccheggio e rollio se vengono da X e Y della stessa levetta, seguita dalla fascia attorno agli assi `to_the_axes` (ciascun asse: (|v| − inner·|altro|)/(1 − inner·|altro|), fra 0 e 1, con il segno; aggiunta nella 0.3.8 perché con la levetta in fondo uno 0,001 dell'altro asse diventava la prima unità viva della scheda), altrimenti quella assiale; salita e imbardata sono sempre assiali;
3. applica l'expo interpolata con `blend` fra Normale e Cine: 0 sulla salita, e 0 sull'imbardata se `board_yaw_expo`;
4. scala con lerp(1,0, 0,5, `blend`) beccheggio, rollio e imbardata, non la salita (decisione 22).

`toggle` fa partire una rampa di 0,5 s dal valore attuale di `blend`.

- [ ] **Passo 1:** test che devono fallire (`assert!((a - b).abs() < 1e-4)` sui float):
  - `calibrate_maps_center_and_travel`: con `{center 0.04, min -0.9, max 0.95}`: 0,04 → 0; 0,95 → 1; −0,9 → −1; 0,495 → 0,5; 1,0 → 1.
  - `radial_scaled_keeps_direction`: (0,04, 0, 0,05, 0,03) → (0, 0); (0,5, 0, 0,05, 0,03) → (0,48913, 0); (0,97, 0, …) → (1, 0); (0,6, 0,6, 0,1, 0,03) → (0,60835, 0,60835); (1, 1, 0,1, 0,03) → (0,70711, 0,70711).
  - `axial_scaled`: `axial(-0.5, 0.05, 0.03)` = −0,48913; `axial(0.05, 0.05, 0.03)` = 0.
  - `expo_cubic`: `expo(0.5, 0.3)` = 0,3875; `expo(-0.5, 0.5)` = −0,3125; `expo(1.0, 0.7)` = 1.
  - `inner_from_noise_clamps`: 0,02 → 0,05; 0,1 → 0,13; 0,3 → 0,25.
  - `to_units_compensates_exactly`, con la `FirstLive` del task 2:

    | Ingresso | Uscita |
    |---|---|
    | rollio 0 | y 0 |
    | rollio 1e−6 | y 53 |
    | rollio −1e−6 | y −51 |
    | rollio 0,5 | y 527 |
    | rollio 1 | y 1000 |
    | beccheggio 0,5 | x 526 |
    | beccheggio −1 | x −1000 |
    | salita 0 | z 500 |
    | salita 1e−6 | z 598 |
    | salita 0,5 | z 799 |
    | salita −0,5 | z 201 |
    | salita −1 | z 0 |
    | salita 1 | z 1000 |
  - `neutral_input_gives_exactly_neutral_output`: assi a 0, poi con rumore ±0,1 dentro la zona morta: `to_units(shape(…)) == NEUTRAL`.
  - `climb_never_gets_expo_or_scale`: salita grezza 0,5 → `axial(0.5, …)` esatto, in Normale e in Cine.
  - `yaw_expo_off_when_board_has_one`: imbardata 0,5 con `board_yaw_expo` = `axial` senza expo.
  - `drive_ramp_half_second`: `toggle` a t0; `blend` vale 0 a t0, 0,5 a t0 + 250 ms, 1 a t0 + 500 ms; un secondo `toggle` a t0 + 250 ms riparte da 0,5 e torna a 0 a t0 + 500 ms.
  - `cine_halves_pitch_roll_yaw`: dopo la rampa, il beccheggio in fondo (dopo zona morta ed expo) vale 0,5.
  - `default_map_signs`: RightY = −1 (levetta in alto in SDL) dà beccheggio +1; LeftY = −1 dà salita +1.
  - `lowpass_only_when_enabled`: `lowpass(0.0, 1.0, 30 ms)` ≈ 0,6321 e `lowpass(0.0, 1.0, 0 ms)` = 0. Un gradino di RightX da 0 a 1 a t0 dà, con `shape` a t0 + 30 ms, un rollio minore di quello senza passa-basso; senza `cfg.lowpass` il valore è pieno subito.
- [ ] **Passo 2:** `cargo test -p gc-core pilot::shaping`: FAIL.
- [ ] **Passo 3:** implementa con le firme e le regole sopra.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: sagomatura delle levette del joypad`.

### Task 4: Gesti dei pulsanti

**File:**
- Modifica: `pilot/gestures.rs`.

**Interfacce:**
- Consuma: `Action`, `Gesture`, `GestureKind`, `Binding`, `ButtonMap`, `ButtonEdge` e `PadButton` (task 1).
- Produce:

```rust
pub const PRESS_MAX: Duration = Duration::from_secs(1);
pub const DOUBLE_WINDOW: Duration = Duration::from_millis(300);
pub const COMBO_WINDOW: Duration = Duration::from_millis(300);
pub fn hold_time(a: &Action) -> Duration;      // ArmDisarm, Takeoff 1,5 s; Kill, Resume, Rtl, Land, SmartRtl 1 s; altri 0
pub fn allowed(a: &Action) -> &'static [GestureKind]; // critica [Combo]; alta [Hold, Combo]; media [Press]; bassa [Press, DoublePress]
pub fn default_map() -> ButtonMap;
pub enum MapIssue { MissingRequired(Action), NotAllowed(Binding), SameGesture(Binding, Binding),
    PressAndDouble(PadButton), ComboButtonInUse { combo: Binding, button: PadButton }, ComboOfOneButton(Binding) }
impl MapIssue { pub fn text(&self) -> String }
pub fn validate(map: &ButtonMap) -> Vec<MapIssue>;
pub struct GestureProgress { pub action: Action, pub fraction: f32 }
pub struct GestureEngine;
impl GestureEngine {
    pub fn new(map: ButtonMap) -> Self; pub fn set_map(&mut self, map: ButtonMap, at: Instant); pub fn reset(&mut self, at: Instant);
    pub fn feed(&mut self, e: &ButtonEdge) -> Vec<Action>;                       // pressioni e doppie al rilascio
    pub fn tick(&mut self, now: Instant, alive_until: Instant) -> Vec<Action>;   // tenute e combinazioni
    pub fn progress(&self, alive_until: Instant) -> Vec<GestureProgress>;
    pub fn drain_kill_events(&mut self) -> Vec<(Instant, KillGesture)>;          // task 8: svuotati a ogni giro
}
pub const KILL_EVENTS_MAX: usize = 32;   // coda fra due letture, istanti mai all'indietro (task 8, giro 3)
pub enum KillGesture { Started, Cancelled(KillCancel), Fired }                  // «Spegni i motori»
pub enum KillCancel { Released, PadLost, Reset }
```

Mappa predefinita, dalla tabella «Pulsanti predefiniti» della spec:

| Azione | Gesto |
|---|---|
| `ArmDisarm` | `Combo(LeftShoulder, RightShoulder)` |
| `Kill` | `Combo(Back, Start)` |
| `Resume` | `Hold(South)` |
| `Mode(Rtl)` | `Hold(East)` |
| `Mode(Land)` | `Hold(West)` |
| `Mode(Loiter)` | `Press(North)` |
| `Mode(AltHold)` | `Press(DpadUp)` |
| `Mode(PosHold)` | `Press(DpadLeft)` |
| `Mode(Brake)` | `Press(DpadRight)` |
| `DriveToggle` | `Press(DpadDown)` |

`Takeoff` non è assegnata.

Regole di `validate`:
- `Kill`, `ArmDisarm` e `Resume` sono obbligatorie;
- il gesto deve stare in `allowed`;
- due azioni non hanno lo stesso gesto;
- un pulsante non ha insieme `Press` e `DoublePress`;
- un pulsante che sta in una combinazione non ha gesti di un pulsante solo;
- una combinazione ha due pulsanti diversi.

Regole del motore:
- `Press` scatta al rilascio, se il pulsante è stato tenuto meno di `PRESS_MAX` e non faceva parte di una combinazione partita.
- `DoublePress` scatta al secondo rilascio, se la seconda pressione arriva entro `DOUBLE_WINDOW` dal primo rilascio.
- `Combo` parte se il secondo pulsante arriva entro `COMBO_WINDOW` dal primo; il tempo si conta dalla seconda pressione.
- `Hold` e `Combo` scattano in `tick` quando `alive_until − inizio ≥ hold_time`, una sola volta per pressione. Il chiamante passa `alive_until = min(now, life_at)` (decisione 11).
- Rilasciare prima annulla.

- [ ] **Passo 1:** test che devono fallire (istanti da una base t0, `alive_until = now` dove non detto):
  - `default_map_matches_the_spec_table`: i 10 binding della tabella, e `validate(&default_map()).is_empty()`.
  - `press_acts_on_release`: DpadUp giù a t0, su a t0 + 200 ms. La pressione non dà niente; il rilascio dà `[Mode(AltHold)]`.
  - `press_held_too_long_is_ignored`: su a t0 + 1,2 s → `[]`.
  - `hold_fires_once_after_its_duration`: East giù a t0. `tick` a t0 + 990 ms → `[]`, con `progress` ≈ 0,99. A t0 + 1 s → `[Mode(Rtl)]`. A t0 + 1,5 s → `[]`.
  - `hold_released_early_cancels`: East su a t0 + 600 ms, `tick` a t0 + 2 s → `[]`.
  - `combo_needs_both_within_300_ms`: Back a t0 e Start a t0 + 250 ms → `Kill` a t0 + 1,25 s. Con Start a t0 + 400 ms non succede niente.
  - `kill_released_at_half_second_does_nothing`: Back + Start a t0, Back su a t0 + 500 ms, `tick` a t0 + 2 s → `[]`.
  - `hold_does_not_complete_on_a_frozen_pad`: Back + Start a t0; `tick` fino a t0 + 3 s con `alive_until` fermo a t0 + 600 ms → mai `Kill`.
  - `double_press_within_300_ms`: con una mappa di prova `DoublePress(Touchpad)` → `Aux`, due pressioni con 200 ms fra rilascio e pressione → una `Aux`; con 400 ms → nessuna.
  - `kill_on_single_press_is_refused` → `NotAllowed`; `missing_kill_is_refused` → `MissingRequired(Kill)`; `same_gesture_twice_is_a_conflict`; `press_and_double_on_same_button_conflict`; `combo_button_with_own_action_conflict` (LeftShoulder con `Press`).
- [ ] **Passo 2:** `cargo test -p gc-core pilot::gestures`: FAIL.
- [ ] **Passo 3:** implementa. `MapIssue::text` scrive in italiano, per esempio «Spegni i motori: serve una combinazione di due pulsanti».
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: gesti dei pulsanti del joypad`.

### Task 5: Supervisore della sicurezza

**File:**
- Modifica: `pilot/safety.rs`.

**Interfacce:**
- Consuma: tipi e costanti del task 1, compresi `returning` e `PILOT_MODES`.
- Produce:

```rust
pub enum FallbackKind { Rtl, Land, AlreadyReturning }
pub enum SafetyState {                                    // parole a schermo: word()
    Off,                                                  // «Spento»
    Ready,                                                // «Pronto»: attivato, scheda disarmata
    Command,                                              // «Comando»: armata, levette vive
    Lost { since: Instant },                              // «Perso»
    Fallback { since: Instant, kind: FallbackKind },      // «Ripiego»
    AwaitResume { since: Instant, kind: Option<FallbackKind> }, // «Attesa ripresa»
    Ramp { start: Instant },                              // «Rampa»
}
impl SafetyState { pub fn word(&self) -> &'static str }
pub struct VehicleFacts { pub link_up: bool, pub armed: Option<bool> /* None: HEARTBEAT > 1,5 s */,
    pub mode: Option<u32>, pub gps_good: bool, pub takeoff_alt_m: Option<f32> }
pub struct SafetyInputs<'a> { pub now: Instant, pub health: PadHealth, pub shaped: ManualControl,
    pub centred: bool, pub vehicle: VehicleFacts, pub actions: &'a [Action], pub intents: &'a [Intent],
    pub outcomes: &'a [(CommandId, CommandResult)], pub flight_blockers: &'a [String],
    pub bench_blockers: &'a [String], pub arm_blockers: &'a [String], pub aux_allowed: &'a [u16] }
pub struct SafetyOutput { pub manual: Option<ManualControl>, pub commands: Vec<(CommandId, VehicleCommand)>,
    pub rumble: bool, pub notices: Vec<String> }
pub struct Supervisor;
impl Supervisor { pub fn new() -> Self; pub fn state(&self) -> &SafetyState; pub fn activation(&self) -> Option<Activation>;
    pub fn dry_run(&self) -> bool; pub fn tick(&mut self, i: &SafetyInputs) -> SafetyOutput;
    pub fn countdown(&self, now: Instant) -> Option<Duration> }
```

Ordine di `tick` (deterministico):

```text
1. esiti: RTL del ripiego Rejected o NoAck → SetMode(Land); Loiter Rejected o NoAck → avviso, niente altro
2. intenti dallo schermo:
   Activate(k): da Off, se i blocchi di k sono vuoti e health == Alive → Ready, altrimenti avviso
   Deactivate: solo con armed == Some(false) → Off, altrimenti avviso «Non si disattiva con la scheda armata»
   Kill → ForceDisarm (anche da Off)
   SetMode(m) → SetMode(m) (anche da Off)
   Resume → come l'azione Resume
   DryRun(b) → vale solo con armed != Some(true) o con il collegamento giù; si spegne quando la scheda arma
   BenchArmOffCentre → Arm senza controllo delle levette, solo con l'attivazione Bench e armed == Some(false)
3. scheda: armed == Some(false) negli stati Command, Lost, Fallback, AwaitResume o Ramp → Ready
           armed == Some(true) in Ready → Command se health == Alive, altrimenti Lost { since: now }
4. salute: Command o Ramp con health != Alive → Lost { since: now }, con questi comandi nell'ordine:
     SetMode(Loiter) se mode è None, o non è returning(), né Brake, né già Loiter
     Disarm se armed != Some(false)
     rumble = true
   Lost / Fallback con health == Alive → AwaitResume { since, kind }
   AwaitResume con health != Alive → kind None: Lost { since }; kind Some(k): Fallback { since, kind: k }
5. azioni del joypad (ignorate in Off e in prova a secco, dove il runtime nemmeno le passa; in Lost, Fallback e AwaitResume
   valgono solo Resume, Kill e ArmDisarm, le altre danno l'avviso «Prima riprendi il comando»):
   ArmDisarm: con armed Some(false), arm_blockers vuoti → Arm, altrimenti avviso con i motivi;
              con Some(true) o None (anche con l'Arm in attesa) → Disarm, in ogni fase
              (SAFETY_REVISION 12, decisione dell'utente del 07/12/2026: il disarmo si deve
              sempre poter dare)
   Kill → ForceDisarm
   Resume: solo in AwaitResume; con centred → Ramp { start: now }, altrimenti «Levette non al centro»
   Mode(m) → SetMode(m)
   Takeoff: armato, modo in PILOT_MODES e takeoff_alt_m presente → Takeoff
   Aux: solo con function in aux_allowed
   DriveToggle: non arriva qui (la gestisce il runtime)
6. tempi: Lost o AwaitResume { kind: None } con now − since ≥ FALLBACK_AFTER →
     modo in returning() → kind AlreadyReturning, niente comandi
     gps_good → SetMode(Rtl), kind Rtl; altrimenti SetMode(Land), kind Land
     (Lost → Fallback; AwaitResume → AwaitResume con kind)
   Ramp con now − start ≥ RESUME_RAMP → Command
7. uscita:
   Off → None
   Ready: armed Some(false) → Some(shaped) con Alive, None altrimenti;
          armed None → Some(shaped) con Alive, Some(NEUTRAL) altrimenti
   Command → Some(shaped)
   Lost, Fallback, AwaitResume → Some(NEUTRAL)
   Ramp → ogni asse = neutro + round((shaped − neutro)·k), con k = (now − start)/RESUME_RAMP limitato a 1
   rumble anche ogni 2 s in Lost e AwaitResume
```

`countdown` vale `FALLBACK_AFTER − (now − since)` in `Lost` e in `AwaitResume { kind: None }`, altrimenti `None`. Gli id dei comandi crescono da 1.

- [ ] **Passo 1:** test che devono fallire. Ogni caso parte da uno stato raggiunto con `tick`. I valori predefiniti sono `health: Alive`, `link_up: true`, `gps_good: true` e blocchi vuoti.
  - `off_sends_nothing`.
  - `activate_needs_no_blockers_and_live_pad`: con `flight_blockers ["Prova al banco"]` resta `Off` con un avviso; senza blocchi va in `Ready`, con `manual == Some(shaped)`.
  - `ready_with_silent_pad_and_disarmed_board_stops_the_stream`: `armed Some(false)`, `Silent` → `manual == None`.
  - `stale_heartbeat_never_stops_the_stream`: in `Ready` con `armed None` e `Silent` → `Some(NEUTRAL)`; in `Command` con `armed None` resta `Command`, con `Some(shaped)`.
  - `armed_board_moves_ready_to_command`.
  - `loss_in_althold_sends_neutral_loiter_and_disarm`: `Command`, `armed Some(true)`, `mode Some(2)`, `Silent` a t0 → `Lost { since: t0 }`, `Some(NEUTRAL)`, comandi `[SetMode(Loiter), Disarm]`, `rumble`.
  - `loss_with_unknown_mode_requests_loiter`: `mode None`, poi `mode Some(0)` → `SetMode(Loiter)`.
  - `loss_in_rtl_changes_nothing`: modo 6 → `[Disarm]` a t0; a t0 + 5 s nessun comando, `Fallback { kind: AlreadyReturning }`.
  - `loss_in_brake_waits_then_falls_back`: modo 17 → `[Disarm]`; a t0 + 5 s `[SetMode(Rtl)]`.
  - `fallback_at_five_seconds_rtl_with_good_gps`: niente a t0 + 4,99 s; `[SetMode(Rtl)]` a t0 + 5 s; `Fallback { kind: Rtl }`.
  - `fallback_land_without_gps`: `gps_good false` → `[SetMode(Land)]`.
  - `rtl_rejected_then_land` e `rtl_no_ack_then_land`: l'esito dell'id di RTL (`Rejected(MAV_RESULT_FAILED)` o `NoAck`) → `[SetMode(Land)]`.
  - `already_in_land_at_five_seconds_does_nothing`.
  - `loiter_rejected_keeps_mode_and_notices`: avviso che contiene «Loiter rifiutato», nessun comando.
  - `pad_back_does_not_give_control_back`: `Alive` a t0 + 2 s → `AwaitResume`, `Some(NEUTRAL)`; a t0 + 5 s parte comunque `SetMode(Rtl)`.
  - `only_resume_kill_and_disarm_before_resuming`: in `AwaitResume`, `Mode(AltHold)` → nessun comando e un avviso; `ArmDisarm` → `[Disarm]` (SAFETY_REVISION 12); `Kill` → `ForceDisarm`.
  - `resume_needs_centred_sticks`: `centred false` → avviso, stato invariato.
  - `resume_ramps_from_neutral_in_400_ms`: `shaped` (1000, 0, 500, 0). Il valore di x è 0 all'inizio, 500 a +200 ms e 1000 a +400 ms, con lo stato `Command`.
  - `countdown_stops_only_on_resume`: `Resume` a t0 + 3 s → nessun ripiego a t0 + 5 s.
  - `disarm_ends_the_procedure`: in `Lost`, `armed Some(false)` → `Ready`; con `Silent` → `manual None`.
  - `deactivate_refused_while_armed`.
  - `kill_and_modes_from_screen_work_when_off`.
  - `arm_action_needs_no_arm_blockers`: in `Ready` con `arm_blockers ["Batteria del joypad"]` → avviso; senza → `[Arm]`; in `Command` → `[Disarm]`; in `Ready` con lo stato ignoto → `[Disarm]` (SAFETY_REVISION 12).
  - `gestures_ignored_when_off_or_dry_run`.
  - `stale_snapshot_is_a_loss`: `Stale` in `Command` → `Lost`.
  - `bench_arm_off_centre_only_in_bench_activation`.
  - `aux_only_from_the_profile_list`.
- [ ] **Passo 2:** `cargo test -p gc-core pilot::safety`: FAIL.
- [ ] **Passo 3:** implementa seguendo l'ordine qui sopra.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: supervisore della sicurezza del joypad`.

### Task 6: Cancello dei parametri, controlli prima del volo ed eco

**File:**
- Modifica: `pilot/preflight.rs`.

**Interfacce:**
- Consuma: i tipi e le costanti del task 1 (`PILOT_MODES` compresa), `BoardModel` (task 2) e `checks::ParamLookup`.
- Produce:

```rust
pub struct GateItem { pub id: &'static str, pub ok: bool, pub read: String, pub want: &'static str }
impl GateItem { pub fn text(&self) -> String }  // «FS_GCS_ENABLE 0 (serve 1, RTL)»
pub fn gate(p: &dyn ParamLookup) -> Vec<GateItem>;
pub enum CheckId { Heartbeat, BoardParams, BenchPass, PadAlive, PadBattery, Echo, Neutral, Mode, LossPolicy, Link, Install }
pub enum CheckState { Ok, Fail, Warn, Info }
pub struct CheckItem { pub id: CheckId, pub state: CheckState, pub label: &'static str, pub detail: String, pub source: &'static str }
pub enum BenchState { Passed, NotPassed, NoPad }
pub enum InstallState { Sim, Real { sdl_ok: bool, pi_wifi_confirmed: bool } }
pub enum EchoVerdict { Unknown(String), Ok, Mismatch { channel: u8, expected: u16, got: u16 } }
impl Default for EchoVerdict                                     // Unknown("—")
pub struct EchoInputs { pub sent: Option<ManualControl>, pub stable_for: Duration, pub rc: Option<[u16; 4]>,
    pub rc_fresh: bool, pub board: Option<BoardModel> }
pub fn echo_verdict(i: &EchoInputs) -> EchoVerdict;
pub struct PreflightInputs<'a> { pub heartbeat_age: Option<Duration>, pub target: Option<(u8, u8)>,
    pub params_fresh: bool, pub params: &'a dyn ParamLookup, pub bench: BenchState, pub activation: Option<Activation>,
    pub props_off: bool, pub health: PadHealth, pub life_hz: f32, pub twins: bool, pub battery: Option<PadBattery>,
    pub echo: EchoVerdict, pub shaped: ManualControl, pub mode: Option<u32>, pub gps_good: bool,
    pub loss_percent: f32, pub install: InstallState }
pub fn preflight(i: &PreflightInputs) -> Vec<CheckItem>;           // 11 voci, nell'ordine della spec
pub fn activation_blockers(i: &PreflightInputs, kind: Activation) -> Vec<String>; // voci con activation = Some(kind)
pub fn arm_blockers(items: &[CheckItem]) -> Vec<String>;
pub fn loss_policy(gps_good: bool, mode: Option<u32>) -> String;
```

Il cancello (decisione 5) ha questi id, nell'ordine:

| id | Regola |
|---|---|
| `FS_THR_ENABLE` | = 1 |
| `FS_GCS_ENABLE` | = 1 |
| `FS_OPTIONS` | bit 4 spento |
| `FS_GCS_TIMEOUT` | ≥ `RC_FS_TIMEOUT` |
| `RC_OVERRIDE_TIME` | > 0 |
| `RC_OPTIONS` | bit 0 acceso, bit 1, 6 e 14 spenti (il 14 da master/4.8.0-dev; non letto: «non verificato») |
| `FLTMODE_CH` | = 0 |
| `MAV_GCS_SYSID` | = 255 |
| `PILOT_THR_BHV` | bit 0 acceso |
| `RCMAP` | 1, 2, 3, 4 |
| `RC1`…`RC4` | MIN ≤ 1300, MAX ≥ 1700, TRIM = (MIN + MAX)/2, REVERSED = 0; su `RC3` anche 910 ≤ `FS_THR_VALUE` < MIN − 10 |
| `RCn_OPTION` | RC1-4 a 0, e nessun RCn (1..=16) a 46 |
| `ARMING_SKIPCHK` | = 0 |
| `ARMING_RUDDER` | = 0 (task 12b: con ogni valore ≠ 0 la levetta dell'imbardata del joypad arma, con 2 anche disarma, in volo nei modi con il gas manuale; non letto: «non verificato») |

Un parametro che la scheda non dichiara fa fallire la voce con «non letto dalla scheda (serve ArduCopter 4.7)»; per `RC_OPTIONS` e `ARMING_RUDDER`, le cui regole solo loro verificano, «RC_OPTIONS: parametro non letto dalla scheda, non verificato» (task 12b: il motivo è la lettura mancata, non la versione).

Le 11 voci dei controlli (spec, «Controlli prima del volo»):

| # | Voce | Esito |
|---|---|---|
| 1 | Heartbeat | Ok con età ≤ 1,5 s e target noto |
| 2 | BoardParams | Ok con parametri freschi e tutto il cancello Ok; parametri non freschi → Fail «Parametri da rileggere» |
| 3 | BenchPass | con l'attivazione Bench: Ok se `props_off`; altrimenti Ok se `Passed` |
| 4 | PadAlive | Ok con `Alive` e senza `twins` (decisione 14); il dettaglio riporta i Hz del segnale di vita |
| 5 | PadBattery | Ok con `NoBattery` o pct ≥ 20; Fail con `Unknown` o pct < 20 |
| 6 | Echo | Ok solo con `EchoVerdict::Ok` |
| 7 | Neutral | Ok con `shaped == NEUTRAL` |
| 8 | Mode | Ok con il modo in `PILOT_MODES` |
| 9 | LossPolicy | Info, testo di `loss_policy` |
| 10 | Link | Ok con perdite < 5 % *(scelta della procedura)*, altrimenti Warn |
| 11 | Install | con `Sim`: Ok e «non si controlla con --sim»; con `Real`: Ok solo con `sdl_ok` e `pi_wifi_confirmed` |

`activation_blockers` ricalcola le voci con `activation = Some(kind)` e raccoglie le 1-4 non Ok: così la voce 3 segue il tipo di attivazione chiesto, anche prima di attivare. `arm_blockers` raccoglie le voci 1-8 e 11 non Ok. Ogni blocco si scrive «label: detail».

`echo_verdict`:
- `Unknown` senza uscita, senza RC_CHANNELS fresco, senza modello della scheda, o con l'uscita ferma da meno di `ECHO_STABLE`;
- altrimenti confronta i canali 1-4 con `board.pwm(sent)`, con tolleranza `ECHO_TOLERANCE_US`.

`loss_policy` dà «Loiter, poi RTL» con il GPS buono; altrimenti «<nome del modo>, poi Land», oppure «il modo attuale, poi Land» se il modo è ignoto.

- [ ] **Passo 1:** test che devono fallire. Per i parametri di partenza usa `include_str!("../../data/params_2026-11-18.txt")`, letto con `crate::params::file::parse_param_file` in una `HashMap`.
  - `gate_on_board_params_fails_exactly_these`: gli id non Ok sono `["FS_GCS_ENABLE", "FS_OPTIONS", "RC_OPTIONS", "FLTMODE_CH", "PILOT_THR_BHV"]` (dal task 12b anche `"ARMING_RUDDER"`, 2 sulla scheda).
  - `gate_passes_with_the_proposed_values`: con FS_GCS_ENABLE 1, FS_OPTIONS 8, RC_OPTIONS 33, FLTMODE_CH 0 e PILOT_THR_BHV 1 (dal task 12b anche ARMING_RUDDER 0), tutto Ok.
  - `gate_rule_edges`: ciascuna di queste fa fallire la sua voce:
    - FS_GCS_TIMEOUT 0,5 con RC_FS_TIMEOUT 1;
    - RC_OVERRIDE_TIME 0;
    - RC_OPTIONS 35 (bit 1) e RC_OPTIONS 97 (bit 6);
    - RC2_TRIM 1510;
    - RC1_REVERSED 1;
    - RC7_OPTION 46;
    - RCMAP_YAW 1;
    - MAV_GCS_SYSID assente, con il testo «serve ArduCopter 4.7».

    PILOT_THR_BHV 5 invece passa.
  - `stale_params_fail_check_2`.
  - `two_pads_with_the_same_guid_block_activation`: `twins true` → la voce 4 è Fail e `activation_blockers` non è vuoto.
  - `battery_rules`: `NoBattery` Ok, 20 % Ok, 19 % Fail, `Unknown` Fail.
  - `echo_needs_stable_output_and_fresh_rc`. Uscita `NEUTRAL` ferma da 600 ms:
    - rc `[1500, 1501, 1499, 1500]` → `Ok`;
    - `[1500, 1503, 1500, 1500]` → `Mismatch { channel: 2, expected: 1500, got: 1503 }`;
    - uscita ferma da 300 ms → `Unknown`;
    - `rc_fresh false` → `Unknown`.
  - `mode_check_accepts_only_pilot_modes`: 2, 5 e 16 Ok; 0 e 6 Fail.
  - `blockers_follow_the_activation`: Flight con `NotPassed` → bloccata da «Prova al banco»; Bench con `props_off` → non bloccata dalla voce 3; con l'eco `Unknown`, `arm_blockers` contiene «Eco della scheda».
  - `loss_policy_text`: (true, Some(2)) → «Loiter, poi RTL»; (false, Some(2)) → «AltHold, poi Land»; (false, None) → «il modo attuale, poi Land».
  - `install_check_in_sim_does_not_block`.
- [ ] **Passo 2:** `cargo test -p gc-core pilot::preflight`: FAIL.
- [ ] **Passo 3:** implementa. Le etichette sono quelle della tabella «Controlli prima del volo» della spec, e `source` dice da dove viene il dato («HEARTBEAT», «PARAM_VALUE», «configurazione di G-Controller», «SDL3, orologio di G-Controller», …).
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: cancello dei parametri e controlli prima del volo`.

### Task 7: Configurazione per GUID e prova superata

**File:**
- Modifica: `pilot/config.rs`.
- Modifica: `pilot/shaping.rs` (`deny_unknown_fields` e `serialize_with = "short_f32"` sui tipi salvati), `pilot/types.rs` (`deny_unknown_fields` su `Action`, `Binding`, `ButtonMap`; il test `aux_action_refuses_unknown_fields`), `pilot/mod.rs` (commento di `SAFETY_REVISION`).

**Interfacce:**
- Consuma: `ShapingConfig` (task 3), `ButtonMap`, `default_map` e `validate` (task 1 e 4), `SAFETY_REVISION`.
- Produce (`PadConfig`, `BenchPass`, `Measure` e `InstallFacts` con `Serialize, Deserialize, Clone, PartialEq, Debug` e `deny_unknown_fields`, come i tipi salvati di `shaping` e `types`):

```rust
pub const SCHEMA: u32 = 1;
pub const CAL_MIN_TRAVEL: f32 = 0.5;    // corsa minima per lato, unità grezze di SDL (scelta della procedura)
pub const CAL_CENTER_MAX: f32 = 0.25;   // |centro| massimo, unità grezze di SDL (scelta della procedura)
pub struct Measure { pub what: String, pub ms: u32 }
pub struct PassFacts { pub date: String, pub gc_version: String, pub sdl_version: String, pub board: String,
    pub measures: Vec<Measure> }
pub struct BenchPass { pub date: String, pub gc_version: String, pub sdl_version: String, pub board: String,
    safety_revision: u32, fingerprint: u64 /* nel file: 16 cifre esadecimali */, pub measures: Vec<Measure> }
impl BenchPass {
    pub fn for_config(c: &PadConfig, sdl_mapping: &str, facts: PassFacts) -> Result<BenchPass, ConfigError>;
    pub fn safety_revision(&self) -> u32; pub fn fingerprint(&self) -> u64;
}
pub struct PadConfig { pub schema: u32, pub guid: String, pub name: String, pub shaping: ShapingConfig,
    pub buttons: ButtonMap, pub bench: Option<BenchPass> }
impl PadConfig { pub fn defaults(guid: &str, name: &str) -> PadConfig;
    pub fn bench_valid(&self, sdl_mapping: &str) -> bool; pub fn issues(&self) -> Vec<ConfigIssue> }
pub fn fingerprint(c: &PadConfig, sdl_mapping: &str) -> u64;  // FNV-1a a 64 bit su una codifica canonica scritta a mano
pub struct InstallFacts { pub pi_wifi_powersave_off: Option<String> }   // data della conferma, AAAA-MM-GG
impl InstallFacts { pub fn issues(&self) -> Vec<ConfigIssue> }
pub enum ConfigIssue { WrongSchema(u32), NotFinite { .. }, OutOfRange { .. }, TriggerOnStick { .. }, SameAxis { .. },
    CalOutOfRange(PadAxis), CalOrder(PadAxis), CalCenter(PadAxis), CalTravel(PadAxis), Buttons(MapIssue), BadDate { .. } }
impl ConfigIssue { pub fn text(&self) -> String }   // in italiano
pub enum ConfigError { BadGuid(String), Unreadable { reason: String }, NewerSchema(u32),
    InstallUnreadable { reason: String }, Invalid(Vec<ConfigIssue>), NoSdlMapping, Encode(String), Io(String), Armed }
impl Display for ConfigError   // in italiano
pub struct PadStore;
impl PadStore {
    pub fn on_disk(dir: PathBuf) -> PadStore;
    pub fn read_only(dir: PathBuf) -> PadStore;   // legge dal disco, scrive in memoria (--sim)
    pub fn in_memory() -> PadStore;
    pub fn default_dir() -> Option<PathBuf>;      // %APPDATA%\G-Controller\joypad
    pub fn load(&mut self, guid: &str, name: &str) -> Result<PadConfig, ConfigError>;
    pub fn save(&mut self, c: &PadConfig) -> Result<(), ConfigError>;
    pub fn set_aside_and_reset(&mut self, guid: &str) -> Result<Option<PathBuf>, ConfigError>;
    pub fn install(&mut self) -> Result<InstallFacts, ConfigError>;
    pub fn save_install(&mut self, f: &InstallFacts) -> Result<(), ConfigError>;
}
```

Regole:
- Il GUID diventa il nome del file: valgono solo 32 cifre esadecimali minuscole, altrimenti `BadGuid`. Il GUID scritto nel file deve essere quello del nome.
- File che manca → `defaults`, senza prova: è l'unico caso di valori predefiniti automatici.
- File illeggibile (non UTF-8, TOML rotto, chiavi sconosciute in qualunque tabella, schema più vecchio o malformato, valori che il cancello rifiuta, GUID di un altro joypad, tabella finale `[fine]` con `completo = true` mancante) → `Unreadable` con il motivo, a ogni `load` e anche dopo un riavvio; il file non si tocca e `save` non lo sovrascrive (decisione 25).
- `schema` > `SCHEMA` → `NewerSchema`; il file non si tocca e `save` non lo sovrascrive.
- `set_aside_and_reset`, chiamata solo su comando dell'utente («Riparti dai valori predefiniti»), copia il file in `<guid>.toml.<n>.bak` (il primo `n` libero, creato in modo esclusivo: mai sopra una copia più vecchia; una copia a metà per un errore di scrittura si toglie), lo toglie e dà il percorso della copia. Un file di schema più recente dà `NewerSchema` e non si tocca, in nessun archivio. Un file valido si mette da parte come uno illeggibile, prova compresa (resta nella copia): la funzione lo accetta perché è un comando esplicito, ma l'interfaccia offre il pulsante solo per il file illeggibile (task 20). L'archivio in sola lettura non scrive: smette di guardare il file.
- Cancello dei valori, in `save`, in `load` e in `bench_valid`: zone morte ed expo nei limiti di `shaping`, nessun numero non finito, nessun grilletto su un comando, nessun asse doppio, calibrazione in −1…1 con il centro strettamente fra gli estremi, |centro| ≤ `CAL_CENTER_MAX` e almeno `CAL_MIN_TRAVEL` di corsa per lato, mappa dei pulsanti senza problemi di `validate`. Un errore specifico, mai un clamp.
- `save` scrive un `.tmp` dal nome unico (pid e contatore, creato in modo esclusivo; un nome già preso fa provare il contatore dopo), lo porta sul disco e lo rinomina sopra il file. Prima di scrivere, `save` verifica che il testo si rilegga identico (`Encode` se no). I numeri si scrivono con le cifre più corte che li ridanno.
- `on_disk` toglie all'apertura gli avanzi dei `.tmp` dell'archivio, e solo quelli.
- L'archivio presume una sola istanza di G-Controller per cartella, e G-Controller non la impone. Con due istanze: una che apre l'archivio mentre l'altra scrive le toglie il `.tmp` (quel salvataggio fallisce con `Io`, il file vecchio resta intatto e riprovare funziona); due salvataggi dello stesso joypad, vince l'ultimo; un salvataggio dell'altra istanza fra la lettura e la rimozione della messa da parte va perso.
- Impronta: FNV-1a a 64 bit su una codifica scritta a mano (formato, GUID con la sua lunghezza, mappa di SDL con la sua lunghezza, i quattro assi con l'inversione, i gesti di Kill, ArmDisarm e Resume con la combinazione in ordine fisso e i gesti ordinati), fissata da un test d'oro. Cambiare la codifica vuole un `SAFETY_REVISION` nuovo e il numero dell'intestazione (`IMPRINT_FORMAT`) più 1.
- `BenchPass::for_config` mette revisione e impronta dalla configurazione e dalla mappa di SDL in uso; rifiuta una mappa vuota (`NoSdlMapping`), una data della prova che non è una data vera `AAAA-MM-GG`, una prova senza i conti dei tentativi (`ConfigIssue::NoAttempts`, ri-revisione del task 25, m-7) e una configurazione con problemi (`Invalid`). Il cancello rifiuta anche una data della prova non vera scritta nel file.
- `bench_valid` vuole una mappa di SDL non vuota, una prova presente con i conti dei tentativi (una prova dello schema 1 non li ha), `safety_revision == SAFETY_REVISION`, `fingerprint == fingerprint(self, sdl_mapping)` e una configurazione senza problemi. `bench_invalid` dice quale manca, a parole (`BENCH_NONE`, `BENCH_NO_MAPPING`, `stale_reason`, `BENCH_OTHER_CONFIG`, `BENCH_CONFIG_ISSUES`); il runtime lo pubblica in `PilotStatus::bench_invalid` e «Volo» lo mostra accanto a «Da fare» (ri-revisione del task 25, m-3).
- `installazione.toml` nella stessa cartella tiene `InstallFacts`; la data è una data vera `AAAA-MM-GG`. Un file guasto dà `InstallUnreadable` con il motivo, e vale «niente confermato».

- [ ] **Passo 1:** test che devono fallire. Ogni test usa una cartella sua in `std::env::temp_dir()`, con il pid e un contatore nel nome, e la toglie alla fine.
  - `missing_file_gives_defaults_without_bench_pass`.
  - `save_then_load_roundtrip`, `fingerprints_of_every_size_survive_the_disk` (`0`, `1 << 63`, `u64::MAX` e impronte calcolate, su disco) e `malformed_fingerprints_are_refused`.
  - `unreadable_file_stays_refused_and_untouched`, `reset_sets_the_file_aside_and_restarts_from_defaults`, `reset_refuses_a_newer_file`, `reset_sets_aside_a_valid_file_with_its_pass`, `backup_numbers_run_out`, `failed_backup_write_leaves_no_partial_copy` e `failed_remove_after_the_copy_keeps_both`.
  - `newer_schema_is_refused_and_never_overwritten`.
  - `truncated_file_is_refused_whole`, `clean_truncation_at_a_table_boundary_is_refused`, `non_utf8_empty_and_duplicate_keys_are_refused`, `non_finite_and_huge_numbers_in_the_file_are_refused`, `partly_valid_file_is_refused_whole`, `unknown_keys_are_refused_in_every_table`, `file_of_another_guid_is_refused`, `older_or_malformed_schema_is_refused`.
  - `bad_guid_is_refused`: `"../x"`, `"abc"`, 33 cifre e maiuscole → `BadGuid`; 32 cifre minuscole → valido.
  - `pass_is_built_from_the_config_and_mapping_in_use`, `bench_pass_needs_same_revision_and_fingerprint` e `blank_sdl_mapping_never_validates_a_pass`, `bench_date_must_be_real` e `the_same_config_on_another_guid_has_another_fingerprint`.
  - `changing_sdl_mapping_invalidates_bench_pass`, `changing_kill_binding_invalidates_bench_pass`, `changing_axis_map_invalidates_bench_pass`, `changing_expo_keeps_bench_pass` e `same_gestures_in_another_order_keep_the_fingerprint`.
  - `fingerprint_encoding_is_pinned` (byte e valore d'oro), `fingerprint_tells_apart_every_action_and_gesture`, `fnv1a_matches_the_reference_vectors`.
  - `calibration_limits_on_both_sides` e `save_refuses_invalid_config_and_writes_nothing`.
  - `bench_pass_is_per_guid`: la prova salvata per un GUID non compare caricando un GUID diverso (lo stesso joypad su un altro bus).
  - `read_only_store_never_writes`: dopo `save` la cartella è vuota, e `load` dà il valore salvato.
  - `in_memory_store_keeps_what_it_saves`, `install_facts_roundtrip`, `install_dates_must_be_real` e `broken_install_file_reports_why`.
  - `floats_are_written_short`, `written_file_ends_with_the_marker`, `orphan_tmps_are_removed_at_open`, `tmp_name_collision_takes_the_next_name` e `tmp_names_run_out` (con un contatore del test passato a `write_atomic`), `disk_errors_are_io`, `issue_texts_are_in_italian`, `default_dir_is_under_appdata`; in `types.rs`, `aux_action_refuses_unknown_fields` (con `serde_json`, perché il lettore TOML rifiuta già da sé).
- [ ] **Passo 2:** `cargo test -p gc-core pilot::config`: FAIL.
- [ ] **Passo 3:** implementa con `toml::to_string` e `toml::from_str`.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: configurazione del joypad per GUID e prova superata`.

### Task 8: Passi e criteri della prova al banco

**File:**
- Modifica: `pilot/bench.rs`; nei giri 2 e 3 anche `pilot/gestures.rs` (eventi di «Spegni i motori», istanti monotoni, coda limitata) e `pilot/mod.rs` (`SAFETY_REVISION` 3, 4 dopo l'unione con il task 12b).

**Interfacce:**
- Consuma: `Action`, `ManualControl`, `Sticks`, `VehicleCommand`, `CommandResult`, `PadHealth`, `DriveMode` (task 1), `BoardModel` (task 2), `hold_time`, `KillGesture` e `KillCancel` (task 4), le costanti di `pilot/mod.rs` (`ARMED_FRESH`, `SNAPSHOT_MAX_AGE`, `LIFE_SILENCE`, `SEND_PERIOD`, `ECHO_STABLE`, `ECHO_TOLERANCE_US`, `BENCH_MUTE_MAX`, `COMMAND_RETRY`, `COMMAND_ATTEMPTS`, `RC_FS_TIMEOUT_MAX_S`).
- Produce:

```rust
pub enum BenchStep { Echo, ArmOffCentre, PadOff, PadOutOfRange, StopStream, StallReader, MuteAll, Background, Kill }
pub const STEPS: [BenchStep; 9];                       // nell'ordine qui sopra, passi 1-9
pub enum Needs { ArmedAltHold, DisarmedAltHold, Disarmed }
pub struct BenchSetup { pub board: Option<BoardModel>, pub disarm_delay: Option<Duration> /* DISARM_DELAY letto */,
    pub arming_rudder: Option<i32> /* ARMING_RUDDER letto: la prova vuole 0 */,
    pub rest_noise: Option<f32> /* rumore a riposo della calibrazione salvata; None: non calibrato */, pub arm_gesture: String, pub kill_gesture: String }
impl BenchStep { pub fn title(self) -> &'static str; pub fn instructions(self, s: &BenchSetup) -> String;
    pub fn needs(self) -> Needs; pub fn triggered(self) -> bool /* passi 5, 6, 7 */ }
pub enum BenchObs {
    Sent { at: Instant, mc: ManualControl }, StreamStopped { at: Instant }, Shaped { at: Instant, sticks: Sticks },
    Echo { at: Instant, ch: [u16; 4] }, Vehicle { at: Instant, armed: bool, mode: u32, critical: bool },
    Ack { at: Instant, cmd: VehicleCommand, result: CommandResult }, Text { at: Instant, text: String },
    Health { at: Instant, health: PadHealth, life_at: Option<Instant> }, Focus { at: Instant, focused: bool },
    Drive { at: Instant, mode: DriveMode }, Kill { at: Instant, gesture: KillGesture },
    Gesture { at: Instant, action: Action } /* azione scattata da un gesto del pilota */,
    Raw { at: Instant, axes: [f32; AXES] } /* assi grezzi, al primo valore e ai cambi oltre raw_still(rumore)/2 */, Trigger { at: Instant, step: BenchStep },
}
impl BenchObs { pub fn at(&self) -> Instant }
pub enum StepVerdict { Waiting(String), Passed, Failed(String) }
pub struct StepJudge;
impl StepJudge { pub fn new(step: BenchStep, opened: Instant, setup: BenchSetup) -> Self; pub fn step(&self) -> BenchStep;
    pub fn feed(&mut self, o: &BenchObs); pub fn ready(&self, now: Instant) -> Result<(), String>;
    pub fn verdict(&self, now: Instant) -> StepVerdict; pub fn measures(&self) -> Vec<(String, Duration)>;
    pub fn retries(&self, now: Instant) -> Vec<String> /* cause dei tentativi scartati, il fallimento escluso */ }
pub fn can_record_pass(board_is_sitl: bool) -> Result<(), &'static str>;
// Costanti (scelte della procedura salvo i fatti della scheda): STICK_FULL 0,8, STICK_REST 0,1, ECHO_TRAVEL_PCT 60,
// ECHO_RECENT 1 s, ARM_REFUSAL_WINDOW 2 s, ARM_TEXT_BEFORE 1,2 s, LOSS_HOLD_MIN 1,5 s (= ARMED_FRESH),
// LOSS_ECHO_WITHIN 1 s, LOSS_DISARM_WITHIN 3 s, OUT_OF_RANGE_DETECT 190 ms (LIFE_SILENCE + 2 giri), IDLE_LIFE_PROOF 1 s,
// REST_NOISE 0,03 (supposto senza calibrazione: il rumore dei campioni del piano, il vero è da verificare),
// RAW_STILL 0,06 (2 × REST_NOISE), raw_still(rumore) = max(RAW_STILL, 2 × rumore misurato),
// HEARTBEAT_PERIOD 1 s (fatto), ACT_TO_DISARM 0,5 s (dall'atto del pilota al disarmo accettato, rilevamento compreso),
// event_window(DISARM_DELAY) = ((⌈x⌉ − 2) periodi − ACT_TO_DISARM, (⌈x⌉ − 1) periodi − ACT_TO_DISARM), x = DISARM_DELAY/2 − RECEIVE_MARGIN,
// REST_NOISE_MAX = DZ_INNER_MAX / NOISE_MARGIN (il rumore più alto che la zona morta copre),
// DISARM_ANSWER_WINDOW 1,26 s (3 × 400 ms + 3 giri del pilota),
// la finestra di DISARM_DELAY da DISARM_DELAY/2 − RECEIVE_MARGIN (0,5 s = ARMED_FRESH − 1 s),
// ARM_ATTEMPT_GAP 3,2 s (ARM_TEXT_BEFORE + ARM_REFUSAL_WINDOW),
// STALL_MIN 100 ms, STALL_MAX 200 ms,
// FAILSAFE_WITHIN 3,5 s, FAILSAFE_REACTION 0,5 s, KILL_EARLY_WINDOW 2 s, KILL_DISARM_WITHIN 1,5 s,
// RUDDER_ARM_HOLD 3 s (fatto), RUDDER_SAFE_HOLD 2 s, RETRY_LIMIT 3.
```

Regole del giudice:
- il verdetto a `now` guarda solo le osservazioni fino a `now`; le osservazioni si tengono in ordine dei loro istanti e ogni verdetto si ricalcola da lì, passi 1 e 8 compresi: l'ordine d'arrivo non conta;
- «superato» solo da dati veri: lo stato della scheda è noto con un HEARTBEAT di al più `ARMED_FRESH` (1,5 s = periodo di 1 s più il margine), e nessuna scadenza su uno stato letto dall'HEARTBEAT è più corta; un dato mancante allo scadere dà `Failed` con «non verificato»;
- ogni `Failed` dice l'atteso e il visto, con i valori; gli esiti dei comandi in parole («rifiutato dalla scheda (fallito)»), mai la forma `MAV_RESULT_…`;
- un tentativo fatto senza le condizioni del passo (guida non Normale o ignota, `ARMING_RUDDER` non 0 o non letto, scheda non nello stato voluto, `DISARM_DELAY` non letto, joypad non vivo, levetta non tenuta…) dà `Waiting("Ripeti il passo: <causa>. …")` e il giudice aspetta il tentativo successivo; `retries` ne dà le cause. Una causa che può venire da un difetto e non da un pilota lento (eco del canale 1 che, ferma da abbastanza, non segue il rollio; disarmo mandato da G-Controller durante il silenzio senza un `Gesture` di disarmo del pilota; scheda disarmata nella prima fase del passo 9 lontano da `DISARM_DELAY`) alla terza volta di fila (`RETRY_LIMIT`) è `Failed` con la diagnosi. Conti: un tentativo scartato è un «Ripeti»; il tentativo che fa fallire il passo (anche il terzo di fila) è il fallimento e non sta in `retries`, così nessun tentativo si conta due volte;
- decide il primo tentativo valido; `Passed` resta tale (le finestre sono chiuse);
- `ready(now)` dà la frase d'attesa prima del tentativo (per esempio «Arma la scheda in AltHold (LB + RB tenuti 1,5 s): ora è disarmata, modo AltHold.»), anche per la pagina; con gli ultimi due intervalli fra HEARTBEAT entrambi oltre `ARMED_FRESH` dice «La scheda manda l'HEARTBEAT ogni N s: la prova chiede al più 1,5 s fra due HEARTBEAT (uno al secondo).»;
- centro e soglie dei canali vengono da `BenchSetup.board` (`BoardModel::pwm`, la stessa fonte del cancello e del controllo 6): centro = eco di MANUAL_CONTROL neutro; un canale si è mosso oltre `ECHO_TRAVEL_PCT` = 60 % della semicorsa da quel lato *(scelta della procedura)*; senza modello l'eco è «non verificabile»;
- la prova si fa con la guida Normale: in Cine il giudice chiede di passare a Normale;
- `DISARM_DELAY` come letto. Dalla revisione di sicurezza 17 (10/12/2026), senza interblocco né arresto d'emergenza, il giudice conta il disarmo automatico solo con la salita mandata sotto il centro di fila per `DISARM_DELAY` − `RECEIVE_MARGIN` (`StepJudge::descent_run`): in AltHold, a terra, la salita non sotto la banda morta avvia i motori per il decollo e `auto_disarm_check` azzera il timer (`get_alt_hold_state_D_ms`, verificato su master e 4.7; nel log della scheda del 10/12 armata 12 s con la salita al centro, disarmata dal comando di G-Controller). Lì i passi 3, 6 e 9 non hanno un limite dall'armamento e si fanno con la salita al centro; il limite `event_window` qui sotto vale solo dove la scheda può dimezzare il ritardo. Nei passi 3, 6 e 9 un disarmo su scheda già disarmata è ACCEPTED (`handle_command_component_arm_disarm` su master: `if (!AP::arming().is_armed()) return MAV_RESULT_ACCEPTED;`). Copter dimezza il ritardo con l'interblocco del gas spento o l'arresto d'emergenza acceso (fatto A9, verificato su master), che vengono solo dalle funzioni ausiliarie 31, 32 e 165 (`HALVING_AUX`: un canale con quel `RCn_OPTION` o `MAV_CMD_DO_AUX_FUNCTION`, verificato su master). Il giudice conta il ritardo dimezzato quando la scheda può dimezzarlo (`disarm_can_halve`: uno dei sedici `RCn_OPTION` a 31, 32 o 165 o non letto, o una funzione ausiliaria del joypad fra quelle), altrimenti intero: è il ritardo contato C (`BenchSetup::counted_delay`; prima del 0.3.5 lo supponeva sempre dimezzato, e con 10 s il gesto aveva solo 2,5 s dall'armamento). Se l'HEARTBEAT disarmato decisivo cade da «ultimo HEARTBEAT disarmato prima dell'evento + C − `RECEIVE_MARGIN`» in poi (l'armamento è dopo quell'HEARTBEAT, nessuna ipotesi sul periodo; il margine di 0,5 s copre un ultimo HEARTBEAT disarmato ricevuto in ritardo, *scelta della procedura*) il giudice dà «Ripeti il passo: la scheda poteva disarmarsi da sola (DISARM_DELAY N s letto, che il giudice conta come C …)», mai un superamento; non letto = non verificabile; 0 = spento (nessuna finestra), ma la prova non lo consiglia: lascerebbe la scheda senza disarmo automatico. Con l'HEARTBEAT a 1 Hz gli HEARTBEAT stanno a D + k s (D l'ultimo disarmato prima dell'armamento A = D + φ); l'ultimo utile è il k = ⌈x⌉ − 1, x = C − `RECEIVE_MARGIN` (D + 9 s con 10 s contati interi, D + 4 s dimezzati), e il supervisore deve aver disarmato prima: l'atto del pilota sta fra A + reazione + 1,5 s di tenuta e A + k − φ − δ (δ: dall'atto al disarmo accettato, rilevamento compreso). Con 10 s dimezzati, la reazione 0,4 s e δ 0,3 s la finestra è 0,8 s nel caso peggiore (φ = 1), 1,3 s tipico (φ = 0,5), 1,8 s nel migliore (φ → 0); contati interi è 5 s più larga. Le istruzioni dei passi 3, 6 e 9 e i «Ripeti» danno il limite `event_window`: (k − 1) periodi meno `ACT_TO_DISARM` nel caso peggiore, k periodi meno `ACT_TO_DISARM` nel migliore, in giù al decimo (contato intero: 7,5 s con 10 s, 2,5 s con 5 s, 1,5 s con 4 s; dimezzato: 2,5 s con 10 e 11 s, 1,5 s con 8 e 9 s, 7,5 s con 20 s; il limite è per il gesto del pilota). Vale senza HEARTBEAT persi: un HEARTBEAT disarmato perso subito prima dell'armamento porta φ fino a 2 s e il mancato dà «Ripeti». Dove il limite peggiore non supera quel che il passo richiede (la tenuta di 1,5 s ai passi 3 e 6, lo scatto di 1 s al 9) e il migliore sì, i testi dicono che si supera solo quando l'armamento cade poco dopo un HEARTBEAT e può servire più di un tentativo (dimezzato: 8 e 9 s ai passi 3 e 6, 6 e 7 s al passo 9; intero: 4 s ai passi 3 e 6, 3 s al passo 9); dove nemmeno il migliore basta (dimezzato: 7 s e meno ai passi 3 e 6, 5 s al passo 9; intero: 3 s e meno ai passi 3 e 6, 2 s e meno al passo 9), che il passo non si può fare in un armamento, senza la frase che invita a farlo (task 25, M-1 e M-2); al passo 9 il limite è 1,5 s con 8 e 9 s dimezzati e con 4 s intero; mai «al più tardi 0 s», mai il consiglio di cambiare il parametro. Le istruzioni del passo 3 dicono anche che il modo più rapido è staccare il cavo e che con le batterie o il Bluetooth del PC è difficile stare in un limite stretto (il tempo per vedere il Bluetooth spento è da verificare); il passo 9 va in due armamenti (prima fase, disarmo, nuovo armamento, seconda fase subito). La finestra del giudice si allarga solo con un fatto letto, mai con una supposizione: un `RCn_OPTION` non letto conta come dimezzato. Le istruzioni dei passi 3, 6 e 9 dicono il conteggio («DISARM_DELAY 10 s letto, che il giudice conta come 5 s» con il perché, oppure «Il giudice conta il disarmo automatico intero»); un cambio di `disarm_halves` durante un passo lo riapre come gli altri parametri; con `DISARM_DELAY` 0 dicono «la scheda non si disarma da sola (DISARM_DELAY 0 letto)» e nessun limite; i test `armed_steps_are_passable_with_disarm_delay_10_s` (HEARTBEAT a 1 Hz nella fase peggiore) e `full_bench_sequence_passes_with_disarm_delay_off` lo fissano. Il disarmo vale inoltre solo con la risposta accettata **non dopo** il primo HEARTBEAT disarmato (altrimenti «Ripeti: la scheda risultava già disarmata…», può essere una risposta ripetuta) e senza HEARTBEAT CRITICAL dall'ultimo armato prima dell'evento al primo disarmato compreso (un altro failsafe: «Ripeti»). Un disarmo di un'altra stazione con la nostra risposta arrivata prima dell'HEARTBEAT non si distingue: per questo le istruzioni dei passi armati vogliono nessun'altra stazione di terra collegata durante la prova (limite scritto). Al passo 9 uno spegnimento partito prima dello scatto del gesto, con la prima risposta persa e quella ripetuta arrivata dopo lo scatto, non si distingue da quello giusto (servirebbe l'istante d'invio dei comandi nella cronologia): limite scritto;
- `ARMING_RUDDER` (fatto di master (4.8.0-dev), Copter 2 di fabbrica): l'imbardata a destra oltre 4000 tenuta 3 s arma la scheda anche con gli override, e con `PILOT_THR_BHV` bit 0 senza chiedere il gas a zero; l'imbardata a sinistra con il gas a zero disarma. **La prova vuole `ARMING_RUDDER` = 0 letto** (`BenchSetup.arming_rudder`): altrimenti non parte, con la sua frase (non letto = non verificato). Ai passi 1 e 8 l'imbardata a destra conta solo se lasciata entro 2 s: è una regola di conteggio, non una barriera di sicurezza. Ai passi 2 non vale; i passi 3 e 6 tengono il rollio, che non ha funzioni d'armamento. Il cancello chiede `ARMING_RUDDER` = 0 (task 12b);
- passi a scheda disarmata (1, 4, 8): la scheda deve restare disarmata dall'apertura al superamento (`span`); se si arma (un HEARTBEAT armato dopo uno disarmato) senza un `Ack { Arm, Accepted }` in mezzo è `Failed` subito, con «ARMING_RUDDER» se prima l'imbardata a destra è stata tenuta 2 s o più, altrimenti «causa non verificata»; con l'armamento accettato (il gesto del pilota) è «Ripeti» e il passo riparte dal primo HEARTBEAT disarmato dopo;
- master (4.8.0-dev): «RC overrides cleared by pilot input» (`RC_OPTIONS` bit 14) fa fallire subito qualsiasi passo, con il testo e il rimedio dei fatti (la scheda scarta il flusso finché un interruttore `RC_OVERRIDE_ENABLE` non va alto; che un riavvio basti non è verificato). Il bit 14 è nel cancello con la riga del task 12b.

Criteri, con le soglie *(scelte della procedura salvo i fatti della scheda)*:

| Passo | Tentativo | Passa | Fallisce |
|---|---|---|---|
| 1 Echo (disarmata) | ogni RC_CHANNELS con una direzione tenuta da `ECHO_STABLE` (0,5 s), HEARTBEAT fresco disarmato, joypad `Alive` e guida Normale all'istante dell'eco | 8 mezze direzioni: una levetta ≥ 0,8, le altre < 0,1, il canale giusto oltre la soglia nel verso giusto (beccheggio avanti = canale 2 basso; rollio, salita, imbardata + = canale alto); l'imbardata a destra conta al rilascio, se lasciata entro 2 s | un altro canale oltre la soglia; il canale giusto oltre la soglia opposta. Imbardata a destra tenuta 2 s: non conta, con l'avviso |
| 2 ArmOffCentre (disarmata in AltHold) | ack di `Arm`; lo stato «prima» si legge ad ack − 3 × 400 ms; all'ack una sola levetta in fondo (`Shaped`); la risposta all'armamento partito prima ad almeno `ARM_ATTEMPT_GAP` (3,2 s: tutti i tentativi più la finestra del testo), altrimenti «Ripeti il passo: due prove troppo vicine … aspetta 3,2 s» | ack `Rejected`; STATUSTEXT uguale a quello della levetta fra ack − 3 × 400 ms (e dopo la risposta all'armamento precedente: i testi di un tentativo scartato non valgono) e ack + 2 s («Arm: Roll (RC1) is not neutral», «Arm: Pitch (RC2) is not neutral», «Arm: Yaw (RC4) is not neutral» per la sinistra, salita in su «Arm: Throttle too high»); disarmata per 2 s dall'ack | l'esito viene prima dello stato: `Accepted` con una levetta fuori riposo in qualsiasi momento di [ack − 3 × 400 ms, ack] è `Failed` anche se l'HEARTBEAT armato è arrivato prima (con la sola salita in giù la colpa è di G-Controller: `PILOT_THR_BHV`; dopo l'imbardata a destra tenuta 2 s il testo nomina `ARMING_RUDDER`); «Ripeti» solo con le levette a riposo per tutta la finestra; `NoAck` è `Failed`; HEARTBEAT armato; altro motivo «Arm: …» (citato); nessun testo. «Ripeti»: `Accepted` a levette al centro (armamento normale), `NotSent`, `Refused`, `Superseded`, salita in giù, imbardata a destra, modo diverso da AltHold |
| 3 PadOff (armata in AltHold) | ogni perdita (prima salute non `Alive` dopo una `Alive`); strettamente prima della perdita (nel giro di uno scollegamento le levette sono già a zero) `Dir::of` = rollio, tenuto senza interruzioni da almeno `LOSS_HOLD_MIN` (1,5 s); l'ultimo HEARTBEAT prima della perdita armato e ricevuto dopo l'inizio della tenuta; l'ultima eco (≤ 1 s, datata almeno 0,5 s dopo l'inizio della tenuta) con il canale 1 oltre la soglia dalla stessa parte | entro 1 s un MANUAL_CONTROL neutro e un'eco al centro ± 2 µs; nessun `StreamStopped`, nessun MANUAL_CONTROL non neutro, nessuna eco fuori centro e nessun testo di failsafe radio dopo, fino all'HEARTBEAT disarmato; ack di `Disarm` `Accepted` e HEARTBEAT disarmato entro 3 s; nessuna coincidenza con `DISARM_DELAY` | uno dei punti a sinistra mancato, con i valori. Misura «Rilevato dopo l'ultimo segnale di vita (salute …)» e annota l'esito di Loiter. Con «scollegato» il neutro arriva anche dal lettore: lo prova il passo 6 |
| 4 PadOutOfRange, «Rilevamento fuori portata» (disarmata) | ogni perdita, con la scheda disarmata e la guida Normale; prima della perdita la prova del segnale di vita continuo: joypad `Alive` da almeno `IDLE_LIFE_PROOF` (1 s) senza nessun asse grezzo (`Raw`) oltre `raw_still(BenchSetup.rest_noise)` = max(0,06, 2 × il rumore a riposo misurato dalla calibrazione) (*scelta della procedura*: un joypad fermo con il rumore misurato non la supera, quindi ogni joypad con un rumore fino a `REST_NOISE_MAX` ≈ 0,19 può passare; senza calibrazione, o con un rumore misurato non valido o oltre `REST_NOISE_MAX`, 0,06 = 2 × il rumore supposto ± 0,03, e il testo chiede di rifare la calibrazione) dalla lettura di riferimento (l'ultima all'inizio del secondo, anche quella di prima dell'apertura) né cambi delle levette mandate in quel secondo; zona cieca (limite scritto): con la registrazione a metà soglia un movimento fino a 1,5 × la soglia può non vedersi (0,09 senza calibrazione o con rumore fino a 0,03, fino a circa 0,58 al rumore massimo), mai oltre la zona morta, dove cambiano le levette mandate; senza nessuna voce `Raw` nei dati «Ripeti … non verificato». Un cambio delle levette mandate dice «le levette mandate sono cambiate»: con il rumore misurato valido «un movimento (… sotto la zona morta)» e l'ipotesi «non è adatto al volo» se il joypad è diventato muto entro 190 ms; senza, «un movimento, o rumore oltre la zona morta (calibralo)» e nessuna ipotesi. Un cambio dei soli assi grezzi può essere rumore: il testo nomina l'asse, di quanto e la soglia, «se non l'hai toccato è rumore più alto di quello della soglia: (ri)fai la calibrazione» (per un grilletto: tienilo fermo, la calibrazione misura solo le levette), mai «mosse» né «non adatto» | la prima salute non viva è `Silent` con `life_at` noto e perdita − `life_at` entro `OUT_OF_RANGE_DETECT` (`LIFE_SILENCE` + 2 × `SEND_PERIOD` = 190 ms, scelta della procedura); la scheda disarmata dall'apertura alla perdita | `Disconnected` per primo; oltre 190 ms; `Silent` senza `life_at`; un'altra salute; la scheda armata senza un armamento accettato. Non dipende da `DISARM_DELAY`. Che cosa prova: quando il joypad smette di trasmettere senza che il sistema lo scolleghi (fuori portata o batterie tolte, che valgono uguale), G-Controller lo dà per muto entro 190 ms e prima dello scollegamento; il pulsante di spegnimento non vale (scollega in modo ordinato: «scollegato»); il bordo della portata a singhiozzo non è provato. Con un joypad che a levette ferme non dà segnali di vita il passo non si può fare: quel joypad non è adatto al volo con G-Controller |
| 5 StopStream, 7 MuteAll (armata in AltHold) | ogni `Trigger` del passo | entro 3,5 s (`RC_FS_TIMEOUT` fino a 2 s più un HEARTBEAT con il margine) il testo del failsafe radio («radio failsafe» o «radio + battery failsafe», mai «Cleared») e l'HEARTBEAT disarmato, con il testo prima del disarmo o l'HEARTBEAT del disarmo CRITICAL, e **nessun disarmo mandato da G-Controller** (ack di `Disarm` o `ForceDisarm` con qualsiasi esito tranne `NotSent` e `Refused`) fra il comando e l'HEARTBEAT disarmato + `DISARM_ANSWER_WINDOW` (`COMMAND_ATTEMPTS` × (`COMMAND_RETRY` + `SEND_PERIOD`) = 1,26 s: una risposta persa e ripetuta, o `NoAck`, che nasce alle scadenze valutate ai giri del pilota), controllato prima del testo, qualunque sia l'ordine; `Passed` solo passata quella finestra, prima «controllo che nessun disarmo sia partito da G-Controller» | nessun testo; nessun disarmo; un HEARTBEAT armato e non CRITICAL oltre comando + 2 s + 0,5 s (failsafe mancato). «Ripeti»: disarmo mandato da G-Controller in quella finestra (con il gesto di disarmo del pilota venuto prima del primo invio del disarmo o allo stesso istante, la voce `CommandSent` della cronologia: causa del pilota, perché il disarmo che il supervisore manda per il gesto parte nello stesso giro *(ri-revisione 3 del task 25, I3-1)*; senza: difetto; la finestra si allarga dei giri saltati, le voci `LateTick`, fra il comando e l'HEARTBEAT disarmato più la finestra; task 25, N-6 e N-7; alla terza `Failed` con la diagnosi del supervisore); disarmo senza testo prima (CRITICAL da solo non dice quale failsafe; altrimenti forse `DISARM_DELAY`). Misure: testo, CRITICAL e, al 7, HEARTBEAT disarmato |
| 6 StallReader (armata in AltHold) | ogni `Trigger` del passo, con il joypad vivo | prima salute non viva = `Stale` fra `SNAPSHOT_MAX_AGE` (100 ms) e 200 ms dall'ora dell'ultima fotografia (`Trigger.at`); poi come il passo 3 | salute diversa da Stale, fuori 100-200 ms, nessuna perdita a 200 ms |
| 8 Background (disarmata) | come il passo 1, con `Focus false` a ogni fotogramma | una direzione mossa partendo da levette a riposo viste con G-Controller già in secondo piano, e il primo fotogramma all'ora dell'eco o dopo ancora in secondo piano; la scheda disarmata dall'apertura al superamento | come il passo 1; una levetta già in fondo alla perdita del fuoco non conta |
| 9 Kill (armata in AltHold) | ogni `Kill::Started` | prima fase: `Cancelled(Released)` dopo lo `Started`; fino al rilascio + 2 s nessun ack di `ForceDisarm`, nessun nuovo `Started` e HEARTBEAT armati. Seconda fase: `Fired` dopo la prima fase → `ForceDisarm` `Accepted` e HEARTBEAT disarmato entro 1,5 s, senza coincidenza con `DISARM_DELAY` | `Fired` alla prima pressione; spegnimento nella prima fase, prima dello scatto o senza scatto; rifiutato; ancora armata a 1,5 s. «Ripeti»: annullato per perdita o azzeramento; scheda disarmata nella prima fase senza spegnimento (causa del pilota vicino a `DISARM_DELAY`, da difetto lontano) |

Nei passi 3, 6 e 9 il superamento vuole anche la risposta al disarmo (o allo spegnimento) non dopo il primo HEARTBEAT disarmato, nessun HEARTBEAT CRITICAL fra l'ultimo armato prima dell'evento e il primo disarmato, e l'HEARTBEAT disarmato prima di «ultimo disarmato + `DISARM_DELAY`/2 − `RECEIVE_MARGIN`». Al passo 9, un disarmo accettato nella prima fase è causa del pilota con il gesto «Arma / disarma» venuto prima della risposta, un difetto senza (`PhaseOneCommand`).

`instructions` ha i numeri dalle costanti, i gesti veri e `DISARM_DELAY` letto di `BenchSetup`; i passi armati dicono che durante la prova nessun'altra stazione di terra è collegata alla scheda; il dimezzamento con il numero solo nei passi 3, 6 e 9; mai il consiglio di mettere `DISARM_DELAY` a 0; il passo 7 dice «come G-Controller chiuso o Wi-Fi staccato» (decisione 8). `can_record_pass(true)` dà `Err("La prova fatta con SITL non vale per la scheda vera")`.

Fatto della scheda usato dalle scadenze: HEARTBEAT a 1000 ms fisso su master (4.8.0-dev), non rallentato dallo scarico dei parametri (`initialise_message_intervals_from_streamrates`, `deferred_message[]` di `GCS_MAVLINK`), cambiabile solo con SET_MESSAGE_INTERVAL id 0; G-Controller lo chiede con `(0, 1.0)` in `STREAMS` (task 18).

- [ ] **Passo 1:** test che devono fallire, con flussi di osservazioni sintetiche: i due lati di ogni soglia, dati mancanti o vecchi, osservazioni date in disordine, i tentativi da ripetere e il limite dei tre, la sequenza completa (`full_bench_sequence_passes`). Fra gli altri: `echo_step_does_not_depend_on_the_feeding_order`, `yaw_right_counts_only_if_released_before_the_rudder_could_arm`, `echo_step_fails_if_the_board_arms_by_itself`, `the_bench_needs_arming_rudder_at_zero`, `a_steadily_slow_heartbeat_is_named`, `echo_thresholds_follow_the_board_model`, `arm_off_centre_outcome_comes_before_the_board_state`, `pad_off_needs_the_roll_held_and_seen_by_the_board`, `pad_off_needs_an_armed_heartbeat_after_the_hold_started`, `pad_off_disconnected_with_sticks_zeroed_in_the_same_tick_passes`, `pad_off_needs_neutral_commands_that_continue_after_the_loss`, `disarm_delay_window_starts_at_the_last_disarmed_heartbeat`, `pad_off_near_disarm_delay_is_repeated`, `the_third_retry_for_a_defect_cause_fails`, `a_disarm_by_the_pilot_gesture_is_never_a_defect`, `kill_first_phase_auto_disarm_is_never_a_defect`, `out_of_range_needs_the_life_signal_to_stop_first`, `out_of_range_needs_life_with_still_sticks_before_the_loss`, `out_of_range_fails_if_the_board_arms_during_the_step`, `stop_stream_critical_alone_is_not_enough`, `stop_stream_disarm_command_counts_only_before_the_disarmed_heartbeat`, `failsafe_late_or_lost_disarm_answer_is_repeated` (anche `NoAck` a d + 1,25 s e il gesto dopo il primo invio), `out_of_range_threshold_follows_the_measured_rest_noise`, `pad_off_assumes_the_halved_disarm_delay`, `arm_off_centre_text_of_an_earlier_attempt_does_not_count`, `out_of_range_accepts_the_normal_rest_noise`, `out_of_range_still_from_the_opening_uses_the_raw_before_it`, `armed_steps_are_passable_with_disarm_delay_10_s`, `full_bench_sequence_passes_with_disarm_delay_off`, `stall_reader_detected_between_100_and_200_ms`, `mute_all_disarms_within_3_5_s`, `background_does_not_depend_on_the_feeding_order`, `background_needs_a_later_frame_that_confirms_the_focus`, `kill_cancelled_by_a_loss_is_not_an_early_release`, `kill_near_disarm_delay_is_repeated`, `overrides_cleared_by_pilot_input_fails_with_the_text`, `sitl_pass_is_refused`; in `gestures.rs` gli eventi di «Spegni i motori» (`kill_events_…`, compreso `kill_events_are_monotone_and_bounded`).
- [ ] **Passo 2:** `cargo test -p gc-core pilot::bench` e `pilot::gestures`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** test del pilota, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: criteri della prova al banco del joypad` e i giri di correzione.

### Task 9: Home, stato di sistema e HOME_POSITION

**File:**
- Modifica: `crates/gc-core/src/vehicle.rs` e `crates/gc-core/src/streams.rs` (i test stanno nei moduli).

**Interfacce:**
- Produce:
  - `pub struct Home { pub lat_e7: i32, pub lon_e7: i32, pub alt_mm: i32 }`;
  - in `Vehicle`, `pub home: Option<Home>` (da HOME_POSITION) e `pub system_status: Option<u8>` (dal `system_status` dell'HEARTBEAT);
  - `pub fn forget_home(&mut self)` e `pub fn gps_good(&self) -> bool` (fix ≥ 3 e home presente);
  - in `STREAMS`, la voce `(242, 0.5)`.

- [ ] **Passo 1:** test che devono fallire:
  - `home_position_sets_home`;
  - `heartbeat_sets_system_status`: `MAV_STATE_CRITICAL` → `Some(5)`;
  - `gps_good_needs_3d_fix_and_home`: fix 3 senza home → falso; fix 2 con home → falso; fix 3 con home → vero;
  - `forget_home_clears_it`;
  - `interval_commands_include_home_position`: l'intervallo del 242 vale 2 000 000 µs.
- [ ] **Passo 2:** `cargo test -p gc-core vehicle streams`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS. Il test esistente `interval_commands_use_microseconds` resta valido.
- [ ] **Passo 5:** commit `G-Controller: home, stato di sistema e HOME_POSITION`.

### Task 10: Collegamento: MANUAL_CONTROL, comandi con risposta, silenzi di prova

**File:**
- Modifica: `crates/gc-core/src/link.rs`.
- Test: `crates/gc-core/tests/link_pilot.rs` (nuovo; usa `tests/common` e `transport::memory_pair` come `tests/link.rs`).

**Interfacce:**
- Consuma: `ManualControl`, `VehicleCommand`, `CommandId`, `CommandResult` e le costanti del task 1; `Vehicle::forget_home` (task 9).
- Produce:

```rust
#[derive(Clone)] pub struct Gcs                                   // il runtime del pilota ne tiene una copia
pub enum Mute { ManualOnly, All }
pub enum Command { /* esistenti */ Manual(ManualControl), ManualPause, Vehicle { id: CommandId, cmd: VehicleCommand },
    BenchMute(Mute), BenchUnmute }
#[derive(Default, Clone, Debug)] pub struct ManualStats { pub sent: u64, pub dropped_no_target: u64,
    pub last_sent: Option<Instant>, pub gaps_over_100ms: u32, pub worst_gap: Option<Duration> /* ultimi 10 s */ }
#[derive(Clone, Debug)] pub struct CommandRecord { pub id: CommandId, pub cmd: VehicleCommand, pub attempts: u8,
    pub result: Option<CommandResult> }
// in Shared: pub manual: ManualStats, pub commands: VecDeque<CommandRecord> (ultimi 64), pub mute: Option<Mute>
```

Comportamento:
- **`Manual(mc)`.** Il worker la manda subito, se è `Connected`, se conosce il target e se non è silenziato: `mc.to_message(target.0)`, mittente 255/190. Poi segna `last_sent`. Un intervallo dal precedente oltre 100 ms incrementa `gaps_over_100ms` e aggiorna `worst_gap`. Senza target, `dropped_no_target += 1`.
- **`ManualPause`.** Il runtime la manda quando ferma il flusso apposta. Azzera `last_sent`, così la ripresa non conta come buco. Anche la fine di un silenzio azzera `last_sent`.
- **`Vehicle { id, cmd }`.**
  - Senza `Connected` o senza target, il risultato è subito `NotSent`.
  - Altrimenti parte un COMMAND_LONG con confirmation 0. Ogni `COMMAND_RETRY` senza ACK si rimanda con confirmation 1, poi 2; dopo `COMMAND_ATTEMPTS` invii il risultato è `NoAck`.
  - Per ogni `MavCmd` resta aperto un comando solo: uno nuovo chiude il precedente come `Superseded`.
  - Un ACK chiude il comando aperto con il suo `MavCmd`: `Accepted`, oppure `Rejected(r)`. `MAV_RESULT_IN_PROGRESS` non chiude niente.
  - La gestione esistente degli ACK di `SET_MESSAGE_INTERVAL` resta com'è.
- **`BenchMute(m)`.** `ManualOnly` scarta solo MANUAL_CONTROL; `All` scarta ogni invio, HEARTBEAT compreso, ma il worker continua a ricevere. Finisce dopo `BENCH_MUTE_MAX`, con `BenchUnmute`, oppure al primo HEARTBEAT che dice disarmata.
- **Riavvio e azzeramento.** In `on_reboot` e in `reset` il worker chiama `vehicle.forget_home()`.

- [ ] **Passo 1:** test che devono fallire, in `tests/link_pilot.rs`:
  - `manual_control_is_sent_with_target_and_stamped`: con la scheda di prova a sysid 7, arriva MANUAL_CONTROL con `target` 7, header 255/190 e `buttons` 0; `manual.sent == 1`.
  - `manual_control_without_target_is_dropped_and_counted`.
  - `gap_over_100_ms_is_recorded`: due invii a 150 ms → `gaps_over_100ms == 1` e `worst_gap ≥ 150 ms`.
  - `manual_pause_resets_the_gap_clock`: `ManualPause`, poi un invio 2 s dopo → 0 buchi.
  - `vehicle_command_retries_then_no_ack`: senza ACK arrivano 3 COMMAND_LONG con confirmation 0, 1 e 2, a circa 400 ms (±60 ms) l'uno dall'altro; il risultato è `NoAck` entro 1,4 s.
  - `vehicle_command_rejected_is_not_retried`: ACK FAILED → `Rejected(MAV_RESULT_FAILED)`, un solo invio.
  - `ack_on_second_attempt_is_accepted`.
  - `newer_command_of_same_kind_supersedes`.
  - `command_without_link_is_not_sent`.
  - `bench_mute_manual_only_keeps_heartbeat`: nessun MANUAL_CONTROL in 1 s, almeno un HEARTBEAT; finisce da solo entro 3,1 s.
  - `bench_mute_all_silences_heartbeat_too`: nessun pacchetto in 1,2 s; un HEARTBEAT disarmato della scheda lo chiude.
  - `reboot_clears_home`: HOME_POSITION, poi `time_boot_ms` che torna indietro due volte (come in `tests/link.rs`) → `vehicle.home` vuota.
- [ ] **Passo 2:** `cargo test -p gc-core --test link_pilot`: FAIL.
- [ ] **Passo 3:** implementa. `Gcs::send` ha un ramo per ogni comando nuovo.
- [ ] **Passo 4:** `cargo test --workspace` (anche `tests/link.rs` deve passare), clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: MANUAL_CONTROL e comandi con risposta nel collegamento`.

### Task 11: Modello di ArduCopter nel veicolo finto

**File:**
- Crea: `crates/gc-core/src/sim/copter.rs` (i test stanno nel modulo).
- Modifica: `crates/gc-core/src/sim/mod.rs`, solo `mod copter;` e `pub use copter::{CopterModel, CopterView, Reply};`.

**Interfacce:**
- Consuma: `BoardModel`, `Ch` (task 2) e `checks::ParamLookup`.
- Produce:

```rust
pub struct CopterView { pub armed: bool, pub mode: u32, pub flying: bool, pub radio_failsafe: bool,
    pub gcs_failsafe: bool, pub channels: [u16; 4], pub rc_seen: bool,
    pub gcs_overrides: bool /* task 12b: falso dopo «RC overrides cleared by pilot input» */,
    pub gps_fix: u8, pub home: bool }
pub const OVERRIDES_CLEARED: &str = "RC overrides cleared by pilot input";   // task 12b
pub enum Reply { Ack(MavCmd, MavResult), Text(MavSeverity, String) }
pub struct CopterModel;
impl CopterModel {
    pub fn new() -> Self; pub fn view(&self) -> CopterView;
    pub fn set_gps_fix(&mut self, fix: u8); pub fn set_flying(&mut self, on: bool);
    pub fn set_mode(&mut self, mode: u32); pub fn set_armed(&mut self, on: bool);
    pub fn refuse_mode(&mut self, mode: u32, on: bool);
    pub fn on_manual(&mut self, sender: u8, m: &MANUAL_CONTROL_DATA, p: &dyn ParamLookup, now: Instant);
    pub fn on_gcs_heartbeat(&mut self, sender: u8, p: &dyn ParamLookup, now: Instant);
    pub fn pilot_stick_moved(&mut self, p: &dyn ParamLookup, now: Instant);   // task 12b: levetta di una radio con la ricevente
    pub fn on_command(&mut self, c: &COMMAND_LONG_DATA, p: &dyn ParamLookup, now: Instant) -> Vec<Reply>;
    pub fn tick(&mut self, p: &dyn ParamLookup, now: Instant) -> Vec<Reply>;
    pub fn system_status(&self) -> MavState;   // CRITICAL in failsafe, ACTIVE in volo, STANDBY a terra (anche armata)
}
```

Regole (ArduCopter-stable V4.7.3, dai file dei fatti `firmware-facts-arming.md` e `Piano_Calibrazioni/firmware-facts.md`; dal task 12b allineate a master/4.8.0-dev, la versione della scheda, con `Piano_Base_G-Controller/firmware-4.8-dev-facts.md`; le semplificazioni del finto e quel poco che resta da confermare al banco stanno nel commento di modulo). L'armamento del modello è suo: `SimState::armed` non lo tocca (il task 12 collega `set_armed`). Un parametro che manca vale il suo valore di fabbrica.
- **MANUAL_CONTROL.** Vale solo dalla «mia GCS» (`MAV_GCS_SYSID`; con `MAV_GCS_SYSID_HI` più alto, l'intervallo chiuso fra i due) e con `target` uguale a `MAV_SYSID`. Con z < 0 si scartano tutti gli assi, ma il pacchetto conta come contatto con la GCS. Un override 0 (anche da INT16_MAX) lascia il canale com'era; un pacchetto senza assi validi, o con gli override spenti (`RC_OVERRIDE_TIME` 0, bit 1 di `RC_OPTIONS`), non è un ingresso RC. I PWM e gli ingressi vengono da `BoardModel`. Un pacchetto con almeno un asse valido imposta `rc_seen` (prima del controllo del gas), rinfresca l'ingresso RC e il contatto con la GCS. Tre letture di fila con il gas uguale o sotto `FS_THR_VALUE` (`<=` su master/4.8.0-dev; la 4.7.3 confrontava con `<`, task 12b) fanno scattare il failsafe radio, anche dal primo pacchetto; tre buone lo chiudono.
- **Failsafe radio.** Scatta con `FS_THR_ENABLE` ≠ 0, con la scheda armata o con `rc_seen` (quindi anche da disarmata), quando l'ultimo ingresso ha almeno `RC_FS_TIMEOUT`.
  - `should_disarm_on_failsafe` (a terra, sempre vero da disarmata; in Stabilize e Acro, i due `case` della funzione e non `has_manual_throttle()`, anche con il gas a zero da oltre 400 ms): «Radio Failsafe - Disarming», e disarma.
  - In Land con il bit 3 di `FS_OPTIONS`: «Radio Failsafe - Continuing Landing»; in Auto con il bit 0: «Radio Failsafe - Continuing Auto»; in Guided e Guided_NoGPS con il bit 2: «Radio Failsafe - Continuing Guided Mode». Senza azione.
  - Altrimenti «Radio Failsafe»: con `FS_THR_ENABLE` 1 RTL, oppure Land se l'RTL è rifiutato (con «Mode change to RTL failed: requires position»); già in RTL resta; con 3 Land. Ogni altro valore è «non modellato»: il failsafe scatta lo stesso e il finto atterra (lato severo, da confermare al banco).
  - Al ritorno dell'ingresso: «Radio Failsafe Cleared», e il modo resta.
- **Failsafe GCS.** Scatta con `FS_GCS_ENABLE` ≠ 0 e una GCS già vista (HEARTBEAT o MANUAL_CONTROL accettato), anche da disarmata, quando il contatto ha più di `FS_GCS_TIMEOUT`. Gli override si azzerano sempre.
  - Disarmata: «GCS Failsafe», nessuna azione.
  - Armata a terra: «GCS Failsafe - Disarming», e disarma; in Land con il bit 3: «GCS Failsafe - Continuing Landing»; in Auto con il bit 1: «GCS Failsafe - Continuing Auto Mode».
  - Con il bit 4 di `FS_OPTIONS` e un modo che non è `is_autopilot` nella 4.7 (Brake lo è): «GCS Failsafe - Continuing Pilot Control», senza azione.
  - Altrimenti «GCS Failsafe»: con `FS_GCS_ENABLE` 1 RTL o Land, con 5 Land; ogni altro valore è «non modellato» e il finto atterra (lato severo, da confermare al banco); niente cambio se il modo è già quello.
  - Al ritorno del contatto: «GCS Failsafe Cleared».
- **`DO_SET_MODE`.** Senza il flag del modo personalizzato in param1: `DENIED`. Un modo che il quadricottero non ha: «No such mode N». Da armata i modi con `requires_GPS` (Loiter, PosHold, Brake, RTL, SmartRTL, …) vogliono il fix ≥ 3; da disarmata la scheda salta questo controllo (`ignore_checks`) e lo rifà all'armamento. SmartRTL vuole il percorso: riparte a ogni armamento (c'è solo con la posizione buona) e parte quando si fissa la home («init failed»). Stabilize, Acro, Drift e Turtle si rifiutano durante il failsafe radio, anche da disarmata («in RC failsafe»). Da armata e a terra, verso un modo con `has_manual_throttle()` (Stabilize, Acro, SystemId, Turtle; task 12b) o Drift da un modo senza, «throttle too high» se il gas chiesto (`get_pilot_desired_throttle`) supera metà di `MOT_THST_HOVER`. `FLTMODE_GCSBLOCK` non è modellato (vedi il commento del modulo); il recupero dal recinto non è più un motivo sulla testa di master/4.8.0-dev. Anche `refuse_mode` rifiuta. Un rifiuto è `FAILED` con il testo WARNING «Mode change to <nome> failed: <motivo>», con il nome della 4.7 (Loiter, Position Hold, Smart RTL, …).
- **`COMPONENT_ARM_DISARM`.**
  - (1, 0) si rifiuta con `FAILED`. Ogni testo ha il prefisso «Arm: » e la gravità CRITICAL («PreArm: » resta solo per i testi periodici del task 12). Prima un blocco in cui girano tutti i controlli (più testi in un tentativo), nell'ordine:
    - «Arm: GCS failsafe on»;
    - «Arm: RC not found» senza `rc_seen`, solo con `FS_THR_ENABLE` ≠ 0; altrimenti «Arm: Throttle below failsafe» con il gas uguale o sotto `FS_THR_VALUE` (master/4.8.0-dev; la 4.7.3 solo sotto, task 12b);
    - «Arm: Need Position Estimate» in un modo con `requires_GPS` senza fix ≥ 3;
    - «Arm: Radio failsafe on».
  - Solo se il blocco passa, il primo che fallisce chiude:
    - «Arm: <nome> mode not armable» nei modi con `allows_arming` falso (AutoTune, Brake, Circle, Flip, Land, RTL, SmartRTL, SystemID, Avoid_ADSB, Follow, Auto RTL; Auto senza il bit 0 di `AUTO_OPTIONS`);
    - «Arm: Throttle too high» con `climb` = +1, o con il gas sopra 0 nei modi con `has_manual_throttle()` (Stabilize, Acro, SystemId, Turtle; task 12b) e in Drift;
    - per ultime le levette, con un ingresso valido non più vecchio di 1 s: «Arm: Roll (RC1) is not neutral» (e così Pitch RC2, Yaw RC4) con `angle_in` ≠ 0, se il bit 6 di `RC_OPTIONS` è spento; «Arm: Throttle (RC3) is not neutral» con il bit 5 di `RC_OPTIONS`, il bit 0 di `PILOT_THR_BHV` spento e il gas ≠ 0.
  - Già armata: `ACCEPTED`. (1, 2989) e (1, 21196) fanno solo i controlli obbligatori (la posizione, se il modo la vuole), senza `allows_arming`, failsafe e gas; se quelli falliscono, i controlli completi.
  - (0, 0) si accetta solo a terra (o già disarmata).
  - (0, 21196) si accetta sempre.
  - Un altro param1: `UNSUPPORTED`.
- **`DO_AUX_FUNCTION`** dà `ACCEPTED`; con param2 oltre 2 `DENIED`.
- **`NAV_TAKEOFF`** si accetta armata, a terra, nei modi 2, 5, 16 e con param7 > 0; con param3 0 AltHold rifiuta. Il finto passa in volo.
- **Volo simulato.** Armata, con `climb` = +1 per 0,5 s (fuori da RTL, Land, SmartRTL e Auto RTL), il finto passa in volo. In RTL o Land tocca terra 4 s dopo l'ingresso nel modo e disarma. A terra e armata, con il gas basso disarma dopo `DISARM_DELAY`: con il gas a molla e fuori dai modi con `has_manual_throttle()` (Stabilize, Acro, SystemId, Turtle; task 12b) il gas è basso fino alla cima della banda, altrimenti quando è a zero da oltre 400 ms.
- **`system_status`:** CRITICAL con un failsafe (anche da disarmata), STANDBY a terra (anche armata), ACTIVE in volo.
- **Armamento con la levetta (task 12b, `RC_Channels::rudder_arm_disarm_check`, uguale nella 4.7.3).** A ogni ingresso nuovo (override compresi): con `ARMING_RUDDER` ≠ 0 l'imbardata (`control_in`) oltre +4000 per 3 s arma con i controlli dell'armamento (le levette senza l'imbardata; in Guided solo con il bit 0 di `GUID_OPTIONS`); con 2 sotto −4000 per 3 s disarma con il gas a 0, a terra o in volo in Stabilize, Acro, SystemId e Turtle. Il gas deve essere a 0 per armare solo con il bit 5 di `RC_OPTIONS` e il gas non a molla. Con `ARMING_RUDDER` 0 il conto non si azzera.
- **«Check FS_THR_VALUE» (task 12b).** Con `FS_THR_ENABLE` ≠ 0, `RC3_MIN` ≤ `FS_THR_VALUE` + 10 o `FS_THR_VALUE` < 910: «Arm: Check FS_THR_VALUE», primo testo del blocco.
- **Bit 14 di `RC_OPTIONS` (task 12b, master/4.8.0-dev).** Senza ricevente (il modello non ne ha) gli override si spengono al primo ingresso nuovo con il bit acceso: quel pacchetto vale, poi «RC overrides cleared by pilot input» (NOTICE) e ogni MANUAL_CONTROL si scarta (contatto con la GCS sì, ingresso RC no) fino a un modello nuovo. `pilot_stick_moved` fa lo stesso fra due pacchetti, con il bit e gli override attivi (entro `RC_OVERRIDE_TIME`, non azzerati dal failsafe GCS).
- **Ganci:** `set_armed(true)` non arma con un failsafe attivo; `set_flying(true)` non vale da disarmata; `set_mode` non prende un modo che la scheda non ha.
- **Altri COMMAND_LONG:** `on_command` dà una risposta vuota e il modello non cambia.

- [ ] **Passo 1:** test che devono fallire (tempo virtuale, parametri dalla `HashMap` dei valori della scheda più quelli del cancello):
  - `manual_control_sets_channels_like_arducopter`: y 1000, z 500 → `channels [1900, 1500, 1500, 1500]`;
  - `negative_z_discards_the_whole_packet`;
  - `int16_max_axis_keeps_previous_value`;
  - `wrong_sysid_or_target_is_ignored`;
  - `radio_failsafe_after_rc_fs_timeout`: niente a t0 + 0,99 s; a t0 + 1,01 s failsafe, modo 6, `CRITICAL`, testo «Radio Failsafe»;
  - `radio_failsafe_on_ground_disarms`;
  - `radio_failsafe_without_gps_lands`;
  - `factory_defaults_keep_flying_on_last_sticks`: `FS_THR_ENABLE` 0 e `FS_OPTIONS` 16, in Loiter, tutto fermo per 6 s → modo invariato e testo «Continuing Pilot Control»;
  - `manual_control_refreshes_gcs_contact`;
  - `mode_change_needs_position`;
  - `arm_refused_without_rc_input`, `arm_refused_with_sticks_off_centre` e `arm_accepted_in_althold_with_centred_sticks`;
  - `gcs_disarm_refused_while_flying_and_accepted_on_ground`;
  - `force_disarm_always_accepted`;
  - `throttle_above_band_takes_off`;
  - `land_and_rtl_touch_down_and_disarm`;
  - `aux_function_is_acknowledged`.
- [ ] **Passo 2:** `cargo test -p gc-core sim::copter`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: modello di ArduCopter nel veicolo finto`.

### Task 12: Veicolo finto con MANUAL_CONTROL, eco, failsafe e comandi

**File:**
- Modifica: `crates/gc-core/src/sim/mod.rs` e, se un test esistente lo chiede, `crates/gc-core/tests/sim.rs`.
- Test: `crates/gc-core/tests/sim_pilot.rs` (nuovo).

**Interfacce:**
- Consuma: `CopterModel` (task 11).
- Produce, su `FakeVehicle`:
  - `set_gps_fix(&self, fix: u8)`, `set_flying(&self, on: bool)`, `set_mode(&self, mode: u32)` e `refuse_mode(&self, mode: u32, on: bool)`;
  - `move_rc_stick(&self)` (task 12b): una levetta di una radio con la ricevente, al prossimo giro del finto (`CopterModel::pilot_stick_moved`);
  - `copter(&self) -> CopterView`;
  - `manual_controls(&self) -> Vec<(Instant, MANUAL_CONTROL_DATA)>`, gli ultimi 512, e `manual_count(&self) -> u64`.

  `set_armed` ora imposta l'armamento del modello.

Comportamento:
- Il ciclo del finto passa al modello MANUAL_CONTROL, l'HEARTBEAT della GCS (con il sysid del mittente) e i COMMAND_LONG di modo, armamento, funzioni ausiliarie e decollo. Manda le sue risposte (ACK e STATUSTEXT) e chiama `tick` a ogni giro, con un giro almeno ogni 100 ms finché il modello ha un'ora che può scadere (`CopterModel::has_timers`: armata, un ingresso RC con `FS_THR_ENABLE` ≠ 0, una GCS vista con `FS_GCS_ENABLE` ≠ 0): i failsafe scattano al primo `tick` dopo la loro ora. Al riavvio della scheda il modello si sostituisce con `CopterModel::new()`; resta solo il fix del GPS impostato.
- Un comando di armamento rifiuta anche per i motivi periodici del finto (le calibrazioni), con «Arm: » nel blocco della libreria (`CopterModel::set_other_reasons`); l'armamento forzato li salta.
- Gli altri COMMAND_LONG restano come sono, con `set_ack`.
- L'HEARTBEAT porta `custom_mode` e `system_status` del modello, a 1 Hz come la scheda: un cambio fatto dal modello (comando, failsafe, disarmo automatico) si vede al prossimo heartbeat; parte subito solo un cambio fatto da un gancio dei test (`set_armed`, `set_mode`, `set_flying`). Nessuna scadenza della GCS su una conferma letta dall'heartbeat può essere più corta di un periodo (1 s) più un margine.
- `set_calibrated(on)`: gancio dei test e della dimostrazione che toglie i tre motivi del banco (accelerometri, bussola, radio); resta dopo un riavvio e non tocca i controlli del modello.
- RC_CHANNELS dà `chancount` 0 prima del primo override, poi 4, con i canali 1-4 del modello. Il 4 è il lato permissivo (la scheda senza ricevitore forse dà 0 con i valori nei `chanN_raw`): da confermare al banco o in SITL prima del task che legge l'eco.
- `Stream` riceve `HomePosition` (242), mandata solo con la home presente; la home si fissa al primo fix ≥ 3.
- GPS_RAW_INT porta il fix impostato; senza `set_gps_fix` è quello del banco, 3. Il fix resta dopo un riavvio e torna subito (permissivo sul tempo): un test del cancello dopo un riavvio parte da `set_gps_fix(0)`.
- I comandi del modello non perdono il loro ACK da soli: «scheda armata, conferma persa» si produce con il gancio `FakeVehicle::set_command_ack_lost` (task 18).
- Nei testi periodici, «PreArm: RC not calibrated» lascia il posto a «PreArm: RC not found» con `FS_THR_ENABLE` ≠ 0, finché non arriva il primo override.
- **MANUAL_CONTROL non entra in `received()`**: va nell'anello da 512, perché a 50 Hz una sessione lunga di `--sim` farebbe crescere la memoria senza fine.

- [ ] **Passo 1:** test che devono fallire, in `tests/sim_pilot.rs`:
  - `manual_control_log_is_bounded`: 2000 invii → `manual_count() == 2000`, `manual_controls().len() == 512`, nessun MANUAL_CONTROL in `received()`;
  - `echo_follows_manual_control`: y 1000 → `chan1_raw` 1900 entro 500 ms;
  - `radio_failsafe_when_the_stream_stops`: armata, in volo, AltHold; flusso a 50 Hz, poi stop → HEARTBEAT `CRITICAL` e `custom_mode` 6, più lo STATUSTEXT «Radio Failsafe», non prima di `RC_FS_TIMEOUT` ed entro `RC_FS_TIMEOUT` + il giro del finto + un periodo dell'heartbeat (accorciato dal test con `set_heartbeat_period`) + un margine. La scheda 4.7.3 non dà un limite di 1,3 s: l'heartbeat è a 1 Hz;
  - `home_position_streamed_with_fix`;
  - `mode_command_refused_without_gps`: armata (da disarmata la scheda accetta ogni modo), fix 0, `DO_SET_MODE` 5 → ACK `FAILED`;
  - `prearm_text_rc_not_found_until_first_override`.
- [ ] **Passo 2:** `cargo test -p gc-core --test sim_pilot`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** `cargo test --workspace`: passano anche `tests/sim.rs`, `tests/link.rs` e `tests/params.rs`. Clippy e fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: il veicolo finto risponde al joypad`.

### Task 13: Lettore del joypad e joypad finto

**File:**
- Modifica: `pilot/input.rs` e `pilot/fake.rs`.
- Test: `crates/gc-core/tests/pilot_input.rs` (nuovo).

**Interfacce:**
- Consuma: i tipi del task 1, più `READ_PERIOD` e `BENCH_MUTE_MAX`.
- Produce:

```rust
pub struct PadSlot;
impl PadSlot {
    pub fn new() -> Arc<PadSlot>; pub fn latest(&self) -> Option<PadSnapshot>; pub fn pads(&self) -> Vec<PadInfo>;
    pub fn error(&self) -> Option<String>; pub fn drain_edges(&self) -> Vec<ButtonEdge>;
    pub fn select(&self, guid: Option<String>); pub fn selected(&self) -> Option<String>;
    pub fn stall(&self, d: Duration);             // limitata a BENCH_MUTE_MAX
    pub fn rumble(&self, low: f32, high: f32, d: Duration); pub fn reads(&self) -> u64;
}
pub struct ReaderHandle;                           // Drop: ferma il thread e lo aspetta
pub fn spawn_reader(factory: PadFactory, slot: Arc<PadSlot>) -> ReaderHandle;
// fake.rs, con la feature "sim"
pub const FAKE_GUID: &str = "00000000000000000000000000000001";
pub const FAKE_NAME: &str = "Joypad finto (--sim)";
pub const FAKE_MAPPING: &str;   // mappa di SDL del finto, in PadInfo.sdl_mapping (richiesta dal task 7, la aggiunge il task 17b)
#[derive(Clone)] pub struct FakePadHandle;
impl FakePadHandle { pub fn set_axis(&self, a: PadAxis, v: f32); pub fn set_button(&self, b: PadButton, down: bool);
    pub fn set_silent(&self, on: bool); pub fn set_connected(&self, on: bool); pub fn set_battery(&self, b: PadBattery);
    pub fn set_life_on_change_only(&self, on: bool); pub fn set_twin(&self, on: bool); pub fn rumbles(&self) -> u32 }
pub fn fake_pad() -> (PadFactory, FakePadHandle);
```

Il thread «gc-pad-read»:
1. Chiama la fabbrica. Se dà un errore, lo mette in `error()` e il thread finisce.
2. Gira a `READ_PERIOD` con scadenze assolute, saltando i giri persi.
3. Durante uno `stall` non chiama niente e non pubblica.
4. Passa all'ingresso `select` quando cambia e le richieste di vibrazione.
5. A ogni giro pubblica la fotografia:
   - `taken_at = now`; `life_at` avanza quando `life` > 0;
   - `life_hz` = segnali di vita nell'ultimo secondo;
   - pulsanti virtuali dei grilletti, premuti oltre 0,6 e lasciati sotto 0,4;
   - `disconnected_at` si fissa all'evento di scollegamento e si toglie quando il GUID scelto torna;
   - `twins` = più di un joypad con il GUID scelto.
6. Mette i fronti dei pulsanti con `at = now` in un canale da 256, con `try_send`: se è pieno, i fronti si perdono.

Il joypad finto parte collegato e vivo (un segnale di vita per giro), con la batteria `Percent { pct: 80, charging: false }`.
- `set_silent` congela lo stato e il segnale di vita, come un joypad muto che Windows crede ancora collegato.
- `set_life_on_change_only` dà il segnale di vita solo quando lo stato cambia (come XInput).

- [ ] **Passo 1:** test che devono fallire, in `tests/pilot_input.rs`:
  - `reader_publishes_about_200_snapshots_per_second`: `reads()` in 1 s fra 180 e 205;
  - `silent_pad_keeps_fresh_snapshots_but_freezes_life`: dopo 200 ms `pad_health` è `Silent`, con fotografie più giovani di 20 ms;
  - `stall_makes_snapshots_stale`: `stall(300 ms)` → `Stale` dopo 130 ms, di nuovo `Alive` a 400 ms;
  - `edges_carry_the_reader_time`: un fronte entro 10 ms dalla pressione;
  - `trigger_buttons_have_hysteresis`: LT a 0,65 premuto; a 0,5 ancora premuto; a 0,35 lasciato;
  - `disconnect_is_sticky_until_the_pad_returns`;
  - `life_on_change_only_pad_goes_silent_at_rest`;
  - `twins_are_reported`;
  - `factory_error_is_published`;
  - `rumble_reaches_the_pad`.
- [ ] **Passo 2:** `cargo test -p gc-core --test pilot_input`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: lettore del joypad e joypad finto`.

### Task 14: SDL3 3.4.20 nel repository e crate `gc-pad`

**File:**
- Crea: `G-Controller/vendor/sdl3/SDL3.dll`, `SDL3.lib`, `LICENSE.txt` e `SHA256SUMS`.
- Crea: `crates/gc-pad/Cargo.toml`, `crates/gc-pad/build.rs` e `crates/gc-pad/src/lib.rs`.
- Modifica: `G-Controller/Cargo.toml` (`members` riceve `"crates/gc-pad"`) e `Cargo.lock`.

**Interfacce:**
- Produce: `pub const EXPECTED_VERSION: (u32, u32, u32) = (3, 4, 20);` e `pub fn linked_version() -> (u32, u32, u32)` (da `SDL_GetVersion()`, che funziona senza `SDL_Init`).

Download (approvato dall'utente). Indirizzo secondo lo schema `https://github.com/libsdl-org/SDL/releases/download/release-{V}/SDL3-devel-{V}-VC.zip`, con V = 3.4.20.

- [ ] **Passo 1:** crea una cartella nuova e vuota nella cartella temporanea della sessione e scaricaci `SDL3-devel-3.4.20-VC.zip` (16 918 731 byte).
- [ ] **Passo 2:** verifica lo SHA-256. Per i binari la release non pubblica una firma: i `.sig` coprono solo `SDL3-3.4.20.tar.gz` e `SDL3-3.4.20.zip`. Si confronta quindi con il `digest` che l'API di GitHub dà per il file (`https://api.github.com/repos/libsdl-org/SDL/releases/tags/release-3.4.20`, voce `assets[].digest`). Il 01/12/2026 valeva `sha256:1ec3009655ee37b1f73e52b3b120acc5afd8abaf9532f3303b1bf1dfe91b5969`. Calcola con `certutil -hashfile <zip> SHA256`. Se il valore è diverso da quello dell'API o da quello qui sopra, fermati e non usare il file.
- [ ] **Passo 3:** estrai in una seconda cartella nuova e vuota, senza eseguire niente di quello che contiene.
- [ ] **Passo 4:** copia solo `lib/x64/SDL3.dll`, `lib/x64/SDL3.lib` e `LICENSE.txt` della cartella `SDL3-3.4.20` in `G-Controller/vendor/sdl3/`. Se la struttura è diversa, cerca la cartella x64 della libreria, ma non copiare nient'altro.
- [ ] **Passo 5:** scrivi `vendor/sdl3/SHA256SUMS` nel formato `<hash>  <file>`: lo zip scaricato e i tre file copiati. Poi togli le due cartelle temporanee.
- [ ] **Passo 6:** test che deve fallire, in `lib.rs`: `linked_sdl_is_the_vendored_version`, con `assert_eq!(linked_version(), EXPECTED_VERSION)`.
- [ ] **Passo 7:** crea il crate:
  - `Cargo.toml`: `sdl3-sys = "=0.7.3"` e `gc-core = { path = "../gc-core" }`.
  - `build.rs`:
    1. `cargo:rustc-link-search=native=<CARGO_MANIFEST_DIR>/../../vendor/sdl3`;
    2. `cargo:rerun-if-changed` su `SDL3.dll` e `SDL3.lib`;
    3. copia di `SDL3.dll` nella cartella del profilo (tre livelli sopra `OUT_DIR`) e nella sua `deps`, così `cargo run` e `cargo test` la trovano (decisione 18).
  - Leggi il README di `sdl3-sys` 0.7.3. Se chiede altro per collegarsi a una libreria in una cartella propria, aggiungilo a `build.rs`, senza variabili d'ambiente.
- [ ] **Passo 8:** `cargo test -p gc-pad`: PASS; `cargo test --workspace`, clippy, fmt: PASS.
- [ ] **Passo 9:** `git add` per percorso dei sei file nuovi, di `crates/gc-pad/` e dei due file del workspace. `git diff --cached --stat` deve mostrare DLL e LIB come `Bin`. Commit `G-Controller: SDL3 3.4.20 e crate gc-pad`, con nel messaggio la fonte e lo SHA-256 dello zip.

### Task 15: Involucro SDL3, `SdlPad`

**File:**
- Crea: `crates/gc-pad/src/hints.rs`, `convert.rs` e `pad.rs`.
- Modifica: `crates/gc-pad/src/lib.rs` (moduli e `factory`).

**Interfacce:**
- Consuma: `PadInput`, `PadPoll`, `PadReading`, `PadInfo`, `PadBattery`, `PadStyle`, `PadBus`, `PadButton` e `PadFactory` (task 1); il task 14.
- Produce:
  - `pub fn factory() -> PadFactory`, che crea `SdlPad` sul thread del lettore;
  - `pub struct SdlPad`, che implementa `PadInput`;
  - `pub const HINTS: [(&CStr, &CStr); 9]`;
  - in `convert.rs`: `axis(v: i16) -> f32`, `trigger(v: i16) -> f32`, `battery(state, percent: c_int) -> PadBattery`, `style(t: SDL_GamepadType) -> PadStyle`, `bus(c: SDL_JoystickConnectionState) -> PadBus` e `button(b: PadButton) -> Option<SDL_GamepadButton>` (`None` per i due virtuali).

Comportamento:
- **`SdlPad::open()`** è privata e la chiama `factory`.
  - Imposta tutti gli `HINTS` con `SDL_SetHint`, poi chiama `SDL_Init(SDL_INIT_GAMEPAD)`, senza video.
  - Se `linked_version() != EXPECTED_VERSION`, dà un errore «SDL3.dll 3.x.y invece della 3.4.20».
  - Se esiste `%APPDATA%\G-Controller\gamecontrollerdb.txt`, lo carica con `SDL_AddGamepadMappingsFromFile`; un errore diventa `notice`.
- **`HINTS`**, tutti a `"1"`: `SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS`, `_THREAD`, `_RAWINPUT`, `_HIDAPI`, `_HIDAPI_PS4`, `_HIDAPI_PS5`, `_HIDAPI_XBOX`, `_HIDAPI_8BITDO` e `SDL_HINT_JOYSTICK_ENHANCED_REPORTS`. Usa le costanti di `sdl3-sys`; se ne manca una nella 0.7.3, fermati e segnalalo.
- **`poll`:**
  1. svuota la coda con `SDL_PollEvent`, che fa anche il pump;
  2. `GAMEPAD_ADDED` apre il joypad e accende giroscopio e accelerometro se ci sono (`SDL_GamepadHasSensor` e `SDL_SetGamepadSensorEnabled`);
  3. `GAMEPAD_REMOVED` lo chiude; se era quello scelto, imposta `disconnected`;
  4. `GAMEPAD_SENSOR_UPDATE`, `AXIS_MOTION`, `BUTTON_DOWN` e `BUTTON_UP` del joypad scelto contano come segnali di vita;
  5. legge gli assi con `SDL_GetGamepadAxis` e i pulsanti con `SDL_GetGamepadButton`;
  6. legge la batteria con `SDL_GetGamepadPowerInfo` una volta al secondo;
  7. prende il GUID da `SDL_GetGamepadGUIDForID` e `SDL_GUIDToString`, in minuscolo; nome, tipo e connessione da `SDL_GetGamepadNameForID`, `SDL_GetGamepadTypeForID` e `SDL_GetGamepadConnectionState`; la mappa con `SDL_GetGamepadMapping` (testo copiato, poi `SDL_free`) in `PadInfo.sdl_mapping`, vuota con un avviso che dice il motivo se SDL non la dà o non è UTF-8, riletta a `SDL_EVENT_GAMEPAD_REMAPPED` (richiesta dal task 7, la aggiunge il task 17b).
- Un joystick che non è un gamepad non entra nell'elenco (decisione 3).
- **`rumble`** usa `SDL_RumbleGamepad`. **`Drop`** chiude i joypad e chiama `SDL_Quit`.
- Ogni `unsafe` è un blocco piccolo con il suo commento `// SAFETY:`.

- [ ] **Passo 1:** test che devono fallire:
  - `axis_and_trigger_conversion`: −32768 → −1, 32767 → 1, 0 → 0; grilletto −5 → 0, 32767 → 1;
  - `battery_mapping`: `NO_BATTERY` → `NoBattery`; `ON_BATTERY` con 45 → `Percent { pct: 45, charging: false }`; `CHARGING` con 70 → `charging: true`; percentuale −1 → `Unknown`; `ERROR` → `Unknown`;
  - `style_and_bus_mapping`: PS4 e PS5 → `PlayStation`; XBOXONE → `Xbox`; `WIRELESS` → `Wireless`;
  - `hints_are_the_nine_of_the_spec`: nomi come stringhe C, tutti con valore `"1"`;
  - `sdl_starts_on_a_worker_thread_without_video`: in un `std::thread`, `factory()()` dà `Ok`, `poll()` torna (anche senza joypad) e il drop chiude SDL.
- [ ] **Passo 2:** `cargo test -p gc-pad`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: lettura del joypad con SDL3`.

### Task 16: Installatore con SDL3.dll e la sua licenza

**File:**
- Modifica: `installer/G-Controller.wxs`, `installer/licenza.rtf`, `installer/README.md` e `installer/build-msi.cmd`.

**Interfacce:**
- Consuma: `vendor/sdl3/` (task 14).

Componenti nuovi, con `Guid` nuovi, perché sono risorse nuove (regole del README):
- `Sdl3`, con `<File Id="Sdl3Dll" Source="vendor\sdl3\SDL3.dll" KeyPath="yes" />`;
- `LicenzaSdl3`, con `<File Id="LicenzaSdl3" Source="vendor\sdl3\LICENSE.txt" Name="LICENSE-SDL3.txt" KeyPath="yes" />`.

Tutti e due in `INSTALLFOLDER` e nella feature `Programma`.

- [ ] **Passo 1:** aggiungi i due componenti a `G-Controller.wxs`, con un commento come quelli dei caratteri.
- [ ] **Passo 2:** in `licenza.rtf` aggiungi la sezione «SDL3 (Simple DirectMedia Layer) 3.4.20», con il testo zlib copiato da `vendor/sdl3/LICENSE.txt` ed escape RTF di `\`, `{` e `}`. Stile uguale alle sezioni dei caratteri.
- [ ] **Passo 3:** in `build-msi.cmd`, prima di `cargo build`, confronta lo SHA-256 di `vendor\sdl3\SDL3.dll` (`certutil -hashfile … SHA256`) con la sua riga di `vendor\sdl3\SHA256SUMS`. Se sono diversi, l'errore è «SDL3.dll diversa da quella verificata: vedi installer\README.md» e lo script esce con 1.
- [ ] **Passo 4:** aggiorna `README.md`:
  - elenco dei file, con `SDL3.dll` e `LICENSE-SDL3.txt` accanto all'eseguibile e la licenza zlib in `licenza.rtf`;
  - sezione «SDL3»: versione, fonte, SHA-256 dello zip e della DLL, verifica fatta (digest dell'API di GitHub, perché i binari non hanno firma), controllo in `build-msi.cmd`;
  - come aggiornarla: scaricare, verificare, copiare i tre file, aggiornare `SHA256SUMS`, `EXPECTED_VERSION` e la versione di `sdl3-sys`, la sezione dell'RTF e questo README.
- [ ] **Passo 5:** `installer\build-msi.cmd`: MSI costruita. `dotnet wix msi validate installer\G-Controller-0.1.0.msi`: solo gli avvisi voluti ICE40 e ICE61.
- [ ] **Passo 6:** leggi la tabella `File` dell'MSI con l'oggetto COM `WindowsInstaller.Installer` da PowerShell: ci sono `SDL3.dll` e `LICENSE-SDL3.txt`. Poi `python -B installer\misura_testi.py installer\G-Controller-0.1.0.msi`: codice d'uscita 0.
- [ ] **Passo 7:** commit `G-Controller: SDL3.dll e la sua licenza nell'installatore` (i quattro file, per percorso).

### Task 17: Profilo e controllo del pezzo «Joypad e modi di volo»

**File:**
- Modifica: `profile/seacontroller.toml`, `crates/gc-core/src/profile.rs`, `crates/gc-core/src/checks.rs` e `crates/gc-core/tests/checks.rs`.
- Modifica: `crates/gc-app/src/app.rs`, una riga: `evaluate(…, &PilotFacts::default())`, che il task 19 sostituisce.
- Modifica: la copia dei parametri per i controlli in `app.rs` non copia più il veicolo; i test di `crates/gc-app/src/pages/panoramica.rs` chiamano `evaluate` con i `PilotFacts`, e con `FS_THR_ENABLE` in scrittura è in dubbio anche il pezzo del joypad (il cancello lo legge): i pezzi in dubbio diventano 5.
- Modifica: in `pilot/preflight.rs` solo i testi di un parametro senza valore, ora neutri e veri nei tre casi: «senza valore (non letto, in dubbio o assente sulla scheda)» (`NOT_READ` e `NOT_READ_MANY`, `pub(crate)`); il pezzo del joypad, che guarda i tre stati prima, li sostituisce con «assente sulla scheda». Nessuna firma pubblica cambia.

**Interfacce:**
- Consuma: `gate` ed `EchoVerdict` (task 6).
- Produce:
  - in `checks.rs`: `#[derive(Default)] pub struct PilotFacts { pub bench_passed: Option<bool>, pub echo: EchoVerdict }` (il `Default` di `EchoVerdict` viene dal task 6) e `pub fn evaluate(p: &Profile, params: &dyn ParamLookup, pilot: &PilotFacts) -> Vec<PieceReport>` (il veicolo non lo legge più nessun controllo);
  - in `profile.rs`: `pub struct AuxSpec { pub function: u16, pub label: String, pub position: AuxPosition }` e `Profile.aux: Vec<AuxSpec>` (`#[serde(rename = "pilot_aux", default)]`); `from_toml` rifiuta un `[[pilot_aux]]` con l'etichetta vuota (`ProfileError::EmptyAuxLabel`) o con la stessa funzione nella stessa posizione (`ProfileError::RepeatedAux`).

Profilo:
- **Pezzo** `radio` → `id = "joypad"`, `title = "Joypad e modi di volo"`, `short = "Joypad e modi"`, `bar_short = "Joypad"` («Joypad e modi» non sta nella barra in alto a 1000 px), `plan_ref = "9.3"`. In `params` vanno i parametri della tabella qui sotto.
- **`[[recommended]]` nuovi.** Il `source` è «Joypad_Sicurezza.md», più « · scelta della procedura» o « · da verificare» quando la spec li chiama così; il `why` viene dalla colonna «Perché» della spec.

  | Parametri | Valore |
  |---|---|
  | MAV_GCS_SYSID | 255 (da verificare) |
  | MAV_GCS_SYSID_HI | 0 (da verificare) |
  | RC_OVERRIDE_TIME | 3 |
  | RC_FS_TIMEOUT | 1 |
  | RC_OPTIONS | 33 |
  | RC_PROTOCOLS | 0 |
  | FLTMODE_CH | 0 |
  | RC1_MIN…RC4_MIN | 1100 |
  | RC1_MAX…RC4_MAX | 1900 |
  | RC1_TRIM…RC4_TRIM | 1500 |
  | RC1_REVERSED…RC4_REVERSED | 0 |
  | RC1_OPTION…RC4_OPTION | 0 |
  | RCMAP_ROLL, RCMAP_PITCH, RCMAP_THROTTLE, RCMAP_YAW | 1, 2, 3, 4 |
  | ARMING_SKIPCHK | 0 |
  | ARMING_RUDDER | 0 (task 12b) |
  | FS_THR_VALUE | 975 (da verificare) |
  | FS_GCS_ENABLE | 1 |
  | FS_GCS_TIMEOUT | 5 |
  | FS_OPTIONS | 8 |
  | PILOT_THR_BHV | 1 |
  | THR_DZ | 100 |
  | PILOT_SPD_UP | 1,5 (scelta della procedura) |
  | PILOT_SPD_DN | 1,0 (scelta della procedura) |
  | LOIT_SPEED_MS | 5 (scelta della procedura) |
  | PILOT_TKO_ALT_M | 1,5 (scelta della procedura) |

  `MAV_OPTIONS` no (decisione 6).
- **Pezzo `failsafe`:** riceve `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT`, `FS_OPTIONS` e `RC_FS_TIMEOUT`.
- **`[[group]]` «Joypad e modi di volo»** con gli stessi parametri del pezzo, dopo «Batteria».
- **`[[pilot_aux]]`:** nessuna voce. Un commento spiega che la scheda non ha fotocamera, pinza né relè (decisione 16) e dà il formato di una voce.

Regola del pezzo `joypad`, che sostituisce la funzione `radio` e il ramo `"radio"`:

| Condizione | Stato e dettaglio |
|---|---|
| Una voce del cancello non è Ok | `Todo`, «Da sistemare: » + i `GateItem::text()` non Ok, separati da «; » |
| Un parametro del pezzo fuori dal cancello diverso dal consigliato o assente | `Partial`, «Da completare: » + le differenze, separate da «; », più il testo della riga sotto se la prova o l'eco non sono a posto |
| `bench_passed None` | `Partial`, «Nessun joypad scelto: la prova al banco si fa con il joypad» |
| `Some(false)` | `Partial`, «Prova al banco consigliata, non fatta con questo joypad» |
| `Some(true)` con `Mismatch` | `Partial`, «Eco di RC_CHANNELS diverso dall'uscita: canale N atteso X µs, letto Y µs» |
| Altrimenti | `Done`, «Parametri giusti e prova al banco superata», più «; eco verificato» con `Ok` |

I canali RC1-4 a 1100/1900 sono quelli giusti e non si chiede più la calibrazione.

I nomi che il pezzo legge sono quelli che `gate` chiede al `ParamLookup` (li segna un involucro del tratto): le soglie e l'elenco dei nomi stanno solo nel cancello. I parametri del pezzo che il cancello non legge (`MAV_GCS_SYSID_HI`, `RC_PROTOCOLS`, `PILOT_SPD_UP`, `PILOT_SPD_DN`, `LOIT_SPEED_MS`, `PILOT_TKO_ALT_M`) si confrontano con il consigliato, come negli altri pezzi. Prima di tutto valgono i tre stati su tutti i nomi, del cancello e del pezzo: un nome non letto dà `Unknown`, uno in dubbio `InDoubt`; uno assente su questo firmware lo dice la voce del cancello («assente sulla scheda») o la differenza dal consigliato, mai «non letto». Dopo il cancello superato, un parametro diverso dal consigliato o assente dà `Partial`, «Da completare: NOME attuale (consigliato X)», seguito dal testo della prova al banco o dell'eco se neanche quello è a posto. Un consigliato ancora da verificare porta nel profilo `verify = true` (con « · da verificare» in fondo alla fonte: `from_toml` vuole tutti e due o nessuno, e rifiuta i campi sconosciuti di `[[recommended]]`). La regola vale per ogni pezzo confrontato con il consigliato (telaio, batteria, failsafe, joypad): un parametro uguale a un consigliato con `verify` non vale come verificato, e il pezzo è `Partial` con «NOME uguale (NOMI uguali) al consigliato, ancora da verificare al banco», dopo le differenze e, nel joypad, prima del testo della prova o dell'eco se neanche quello è a posto; il telaio con una differenza vera resta `Todo`. I parametri letti dal cancello li giudica la sua regola, non il consigliato. Fino al 10/12/2026 `MAV_GCS_SYSID_HI` e `RC_PROTOCOLS`, fuori dal cancello, portavano il segno e il pezzo 4 restava «Parziale»; verificati sulla scheda quel giorno (Joypad_Sicurezza.md), il segno è tolto con la via d'uscita del task 27 (Passo 6). I test «tutto giusto → Fatto» usano un profilo senza segni. Un'eco `Unknown` non smentisce l'uscita: `Done` senza «; eco verificato» (decisione 21).

- [ ] **Passo 1:** test che devono fallire, in `tests/checks.rs`:
  - `baseline_statuses`: `joypad` è `Todo` e il dettaglio contiene «FS_GCS_ENABLE 0»; `failsafe` resta `Partial`; gli altri pezzi non cambiano. Il test usa `&PilotFacts::default()`.
  - `joypad_rules`: con i valori del cancello corretti, `Some(true)` e `Ok` → `Done`; con `Mismatch` → `Partial`; con `Some(false)` → `Partial`; con `None` → `Partial`.
  - `joypad_piece_lists_the_proposals`: ogni parametro del pezzo ha un consigliato.
  - `recommended_values_match_the_spec`: FS_OPTIONS 8, RC_OPTIONS 33, FS_GCS_ENABLE 1, PILOT_THR_BHV 1, FLTMODE_CH 0, RC_PROTOCOLS 0, ARMING_RUDDER 0, LOIT_SPEED_MS 5, PILOT_SPD_UP 1,5, PILOT_SPD_DN 1, PILOT_TKO_ALT_M 1,5.
  - `pilot_aux_is_empty_for_this_board`.
  - `joypad_without_a_value_is_unread_in_doubt_or_judged`: i tre stati con i nomi del cancello.
  - `the_gate_reads_exactly_these_names`, `every_gate_name_unread_or_in_doubt_gives_no_verdict`, `joypad_compares_the_names_outside_the_gate_with_the_recommended`, `a_recommended_value_still_to_verify_keeps_the_piece_partial`, `a_value_still_to_verify_keeps_every_compared_piece_partial`, `the_gate_text_is_neutral_and_the_piece_is_precise`; in `profile.rs` `the_verify_flag_and_the_source_mark_go_together`; nella Panoramica il dettaglio più lungo del joypad entra in `piece_cases`.

  Il vecchio `other_rules` perde il ramo della radio e tiene il resto.
- [ ] **Passo 2:** `cargo test -p gc-core --test checks`: FAIL.
- [ ] **Passo 3:** implementa e aggiorna la riga di `app.rs`.
- [ ] **Passo 4:** `cargo test --workspace` (anche i test della pagina Parametri di `gc-app`, che leggono i consigliati), clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: pezzo «Joypad e modi di volo» al posto della radio`.

### Task 17b: Stringa di mappa SDL in `gc-pad` e `PadInfo`

Il task 7 lega la prova al banco alla mappa che SDL usa per il joypad (`SDL_GetGamepadMapping`): un `gamecontrollerdb.txt` dell'utente che rimappa il joypad provato annulla la prova. Questo task porta quel testo dal joypad a `PadInfo`, prima del runtime (task 18), e dà all'utente l'esempio `mapping` per il cancello «Verifica della mappa SDL (utente)» che lo segue: se il testo è vuoto la prova non si registra mai, se cambia fra un avvio e l'altro decade a ogni avvio.

**File:**
- Modifica: `pilot/types.rs` (`PadInfo.sdl_mapping` e il costruttore del test `pad_health_order`), `pilot/fake.rs` (`FAKE_MAPPING`, `info()` con la mappa, `set_mapping`), `pilot/input.rs` (i due costruttori dei test, `info` e `info_b`), `tests/pilot_input.rs` (il costruttore del test e i tre test nuovi di `gc-core`) e `crates/gc-pad/src/pad.rs` (`Gamepad::open`, `Gamepad::mapping`, `mapping_text`, `classify`, `poll`).
- Crea: `crates/gc-pad/examples/mapping.rs`.

**Interfacce:**
- Consuma: `PadInfo`, `PadPoll` e `PadInput` (task 1); il joypad finto (task 13); `SdlPad` e `Gamepad` (task 15); la regola della mappa di SDL del task 7 (`fingerprint`, `bench_valid`, `BenchPass::for_config` con `NoSdlMapping`).
- Produce:

```rust
// pilot/types.rs
pub struct PadInfo { pub guid: String, pub name: String, pub style: PadStyle, pub bus: PadBus, pub sensors: bool,
    pub sdl_mapping: String }   // testo di SDL_GetGamepadMapping; vuoto se SDL non lo dà o non è UTF-8 (il motivo in PadPoll.notice)
// pilot/fake.rs, con la feature "sim"
pub const FAKE_MAPPING: &str = "00000000000000000000000000000001,Joypad finto (--sim),a:b0,b:b1,back:b4,leftx:a0,lefty:a1,rightx:a2,righty:a3,start:b6,platform:Windows,";
impl FakePadHandle { pub fn set_mapping(&self, m: &str) }   // come SDL_EVENT_GAMEPAD_REMAPPED: le poll dopo danno la mappa nuova
// gc-pad/src/pad.rs
impl Gamepad { fn mapping(&self) -> Result<String, NoMapping>;   // SDL_GetGamepadMapping del joypad aperto, copiato con mapping_text, poi SDL_free
               fn reread_mapping(&mut self) -> Option<String> }  // mette la mappa (o "") in info.sdl_mapping; rende l'avviso se manca
fn mapping_text(c: &CStr) -> Option<String>;   // pura: testo non UTF-8 → None; altrimenti il testo esatto
enum NoMapping { Missing(String), NotText }      // NULL o testo vuoto (con SDL_GetError), oppure non UTF-8; notice(pad) dà l'avviso
enum PadEvent { Added(SDL_JoystickID), Removed(SDL_JoystickID), Life(SDL_JoystickID), Remapped(SDL_JoystickID) }
```

Regole:
- `SdlPad::added`, appena aperto il joypad, e il `REMAPPED` chiamano `Gamepad::reread_mapping`, che legge `Gamepad::mapping`, un metodo come `bus()` e `battery()`: il `// SAFETY:` vale perché il joypad è aperto e SDL avviato da questo thread. Il puntatore di SDL lo tiene una guardia (`SdlString`) che lo libera una volta sola, su ogni percorso, con `SDL_free` di `sdl3_sys::stdinc`; si passa a `mapping_text` come `CStr` (mai `sdl_text`, che converte con `to_string_lossy` e darebbe una mappa con caratteri sostituiti: un testo non UTF-8 vale vuoto, mai una mappa inventata). NULL dà il testo vuoto e niente da liberare. Con il testo vuoto la prova non si registra e non vale.
- La mappa vuota dice sempre perché, con un avviso in `PadPoll.notice` (gli avvisi della sorgente, nessuna API nuova), uno per lettura: NULL o testo vuoto → «SDL non dà la mappa di questo joypad: <SDL_GetError> (joypad «<nome>»)»; non UTF-8 → «La mappa di SDL per questo joypad non è testo valido (joypad «<nome>»)». Il caso reale del secondo è un `gamecontrollerdb.txt` salvato in Windows-1252 con un accento nella voce del joypad.
- `SDL_EVENT_GAMEPAD_REMAPPED` (`classify` lo legge da `e.gdevice.which` e dà `PadEvent::Remapped`) rilegge `info.sdl_mapping` di quel joypad nella stessa poll: `bench_valid` non confronta mai con una mappa che SDL non usa più. Un `REMAPPED` per un joypad non aperto si ignora. L'evento non è un segnale di vita.
- Un joypad già attivato quando la mappa cambia segue la decisione 29 (la applica il runtime, task 18).
- Nessuna API pubblica nuova in `gc-pad`: l'esempio usa solo `gc_pad::factory()` e `PadInput::poll`.
- Ogni `unsafe` è un blocco piccolo con il suo commento `// SAFETY:`.
- L'esempio `mapping` crea il lettore con `gc_pad::factory()`, fa `poll` per 5 s e scrive per ogni gamepad di `PadPoll.pads` GUID, nome, collegamento, la mappa e il suo riassunto FNV-1a a 64 bit (da confrontare a occhio), o il motivo della mappa vuota preso dagli avvisi; lo lancia solo l'utente (legge i joypad veri e, come G-Controller, accende i rapporti estesi, che su un PlayStation restano fino alla riaccensione del joypad).

- [ ] **Passo 1:** test che devono fallire:
  - `gc-pad`, `remapped_event_is_classified`: `GAMEPAD_REMAPPED` dà `PadEvent::Remapped` con il `which` dell'evento; `other_events_do_not_count` perde `GAMEPAD_REMAPPED` dall'elenco;
  - `gc-pad`, `mapping_text_is_exact_or_empty`: un `CStr` con byte non UTF-8 → `None`; un testo valido → lo stesso testo, byte per byte; `a_missing_mapping_says_why`: i due avvisi;
  - `gc-pad`, con il driver virtuale: `virtual_pad_has_its_mapping` (la mappa comincia con GUID e nome, ha i collegamenti e finisce con `platform:Windows,`) e `remapping_rereads_the_mapping` (`SDL_SetGamepadMapping` con una mappa nuova, poi una poll: `PadPoll.pads` e `selected.info` hanno la mappa nuova); `remapping_an_unselected_pad_rereads_its_entry` (la voce di un joypad elencato ma non scelto); `a_mapping_that_is_not_text_is_empty_with_its_notice` (una mappa con un byte Windows-1252 dà il testo vuoto e l'avviso, una volta); `remap_of_an_unopened_pad_is_ignored` (un `REMAPPED` con un id che non è aperto non cambia niente). Se il driver virtuale di SDL 3.4.20 non manda `REMAPPED` dopo `SDL_SetGamepadMapping`, ci si ferma e lo si segnala al coordinatore: non si cambia il test per farlo passare;
  - `gc-core`, in `tests/pilot_input.rs`: `fake_pad_reports_its_mapping` (la poll del finto dà `FAKE_MAPPING`), `fake_remap_changes_the_mapping` (`set_mapping` cambia la mappa della poll dopo, senza scollegare e senza segnale di vita) e `pass_follows_the_fake_mapping` (una `BenchPass::for_config` fatta con `FAKE_MAPPING` vale con `FAKE_MAPPING` e non con la mappa dopo `set_mapping`).
- [ ] **Passo 2:** `cargo test -p gc-pad` e `cargo test -p gc-core pilot`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: mappa di SDL del joypad in PadInfo`.

### Cancello: Verifica della mappa SDL (utente)

Dopo il task 17b, prima del primo uso di un joypad vero. Lo fa l'utente con il coordinatore; non è un task di codice e non ha file.

- Con ogni joypad e ogni bus che si vuole usare: `cargo run -p gc-pad --example mapping` in quattro casi: (1) e (2) due avvii con il joypad collegato e un riavvio del PC in mezzo; (3) dopo uno scollegamento e ricollegamento sullo stesso bus; (4) avvia senza il joypad, poi collegalo entro i 5 s della lettura. Se si usa un `gamecontrollerdb.txt` dell'utente, i quattro casi si fanno con il file e senza.
- Il caso 4 c'è perché, letto nel sorgente di SDL 3.4.20 e non misurato, con una voce dell'utente senza CRC nel GUID un joypad HIDAPI, RawInput o WGI collegato all'avvio può tenere la mappa automatica di SDL (nata in `SDL_Init`, prima che G-Controller carichi il file), mentre uno collegato dopo prende quella dell'utente.
- Passa se la mappa non è vuota ed è identica (stesso riassunto e stesso testo) nei quattro casi. Che cominci con il GUID non conta più: il GUID è già nell'impronta (task 7).
- Se la mappa è vuota, o cambia, la regola della mappa nell'impronta (decisione 9) si riapre prima che un joypad vero voli. Se le stringhe dei casi differiscono, la cura è nel caricamento delle mappe (task 15), mai nell'impronta: per esempio dare il file a SDL prima di `SDL_Init` (`SDL_HINT_GAMECONTROLLERCONFIG_FILE`), così la voce dell'utente esiste già quando SDL elenca i joypad; oppure chiedere nel file il GUID completo che l'esempio stampa. L'impronta resta sul testo grezzo e non si allenta.
- I task 18-26 non lo aspettano: girano con il joypad finto. Il task 27 non si chiude senza; l'esito lo scrive il task 27 nella tabella «Da verificare» di `Joypad_Sicurezza.md` (passo 2b), e fino ad allora il coordinatore lo tiene nel registro dell'avanzamento.

### Task 18: Thread di invio e runtime del pilota

**File:**
- Modifica: `pilot/runtime.rs` (test unitari della pianificazione).
- Modifica: `crates/gc-core/src/streams.rs`: la voce `(0, 1.0)` in `STREAMS` (HEARTBEAT a 1 Hz chiesto da G-Controller e non presunto: la prova al banco conta su quel periodo; aggiunta dal giro 3 del task 8).
- Modifica: `crates/gc-core/src/sim/mod.rs`: il gancio `set_command_ack_lost` qui sotto; nel commento del modulo la riga «i comandi del modello non perdono mai il loro ACK» esce dalle semplificazioni. Nel piano, la riga del task 12 «il gancio arriva con il task 18» si aggiorna.
- Test: `crates/gc-core/tests/pilot_runtime.rs` (nuovo; usa `tests/common`) e `crates/gc-core/tests/sim_pilot.rs` (il gancio).

**Interfacce:**
- Consuma: i task 3-8, il 10 (`Gcs`, `Command`, `Shared`), il 12 (`FakeVehicle`, solo nei test), il 13 e il 17b (`PadInfo.sdl_mapping`, `FAKE_MAPPING`, `FakePadHandle::set_mapping`).
- Aggiunge a `FakeVehicle` (task 12) `set_command_ack_lost(command: MavCmd, count: u32)`. Senza, «scheda armata, conferma persa» non si può provare: i comandi del modello rispondono sempre. Il contratto:
  - vale per i comandi a cui risponde il modello (`pilot_turn`): COMPONENT_ARM_DISARM, DO_SET_MODE, DO_AUX_FUNCTION, NAV_TAKEOFF;
  - il conto è per `MavCmd`: con COMPONENT_ARM_DISARM si perde anche l'ACK di un DISARM;
  - le prossime `count` risposte a quel comando non partono, qualunque sia l'esito (ACCEPTED o no), mentre il comando si esegue lo stesso e i suoi STATUSTEXT arrivano;
  - ogni reinvio della GCS (confirmation 1, 2) è un comando e consuma un'unità: 3 = `COMMAND_ATTEMPTS` perde tutti i tentativi; `count` 0 toglie il gancio;
  - un riavvio della scheda lo toglie, come i ganci del modello;
  - `lose_next_cal_ack` serve da esempio solo per il meccanismo: quello vale una volta e sta in un risponditore.
- Consuma anche quello che l'unione della base 0.1.4 (identità della scheda) lascia a questo task nel worker (`link/piloting.rs`, `checks.rs`, `pilot/safety.rs`; regole in `Joypad_Sicurezza.md`, «Comandi MAVLink dei pulsanti»):
  - **Arresto non confermato (contratto del worker, `KillUnconfirmed`).** `Shared::kill_unconfirmed: Option<KillUnconfirmed { id, at, cause }>`: l'ultimo «Spegni i motori» che si è chiuso senza un ACK accettato, segnato nel momento in cui si sa (`KillCause`: `LinkLost` per TCP caduto, UDP fallito o un arresto che non parte; `NoAnswer` per i tentativi finiti con il trasporto aperto, la scheda fuori portata o muta; `Refused` per un rifiuto della scheda; `LinkReopened`; `UserReset` per Collega e Scollega; `BoardChanged`). Un arresto sostituito da uno più nuovo non si segna. Il segno è **fermo**: lo tolgono solo un arresto più nuovo partito e accettato, o `Command::AcknowledgeKill(id)` di chi lo mostra; Collega, Scollega, un collegamento fallito, un cambio di scheda e un arresto mai partito non lo tolgono; un arresto più nuovo non confermato ne prende il posto; lo stesso arresto tiene la prima causa (un cambio di scheda dopo una caduta non cambia «il collegamento con la scheda si è interrotto»: il cambio si dice a parte, con `LinkStats::board_changes`). Oggi il worker non lo rimanda mai. Il runtime lo copia in `PilotStatus` (`kill_unconfirmed`) al giro stesso in cui compare. **Lettore immediato e da non perdere:** dal primo giro in cui c'è, la fascia (task 19, nella stessa consegna del primo percorso dell'interfaccia che può mandare un «Spegni i motori») lo mostra in tono Bad con `KillUnconfirmed::text` e il pulsante «Spegni i motori», in tutte le pagine, finché il worker lo tiene; non è un avviso che scade. La fascia ha «Ho visto», che manda `PilotHandle::acknowledge_kill(id)` → `Command::AcknowledgeKill(id)`; la presa visione di un segno più vecchio non toglie uno più nuovo. Fra gli avvisi va una volta, per la storia. Un arresto rifiutato dalla scheda si mostra così, «Arresto non confermato: la scheda l'ha rifiutato», anche se l'HEARTBEAT dice già lo stato.
  - **Rinvio dell'arresto dopo un'interruzione (regole).** Il runtime rimanda il «Spegni i motori» non confermato, come comando nuovo, solo se tutte queste sono vere; altrimenti lo dice soltanto:
    1. la causa non è `BoardChanged`, e la scheda tornata è la stessa: stessi sistema e componente e lo stesso UID, con `identity_confirmed` di nuovo vero; mai prima;
    2. il primo HEARTBEAT dopo il ritorno la dice armata; se la dice disarmata l'arresto è avvenuto, e si dice «Motori spenti dopo il ritorno della scheda», non «non confermato»;
    3. la pressione è di al più `KILL_RESEND_MAX_AGE` (5 s, scelta della procedura) prima, e dopo di lei il pilota non ha dato nessun'altra azione (Arm, ripresa del comando, un altro «Spegni i motori»).
  - **Identità nel cancello.** I comandi che possono far partire i motori sono rifiutati dal worker con `CommandResult::Refused(Refusal::BoardUnconfirmed)` (Arm e decollo sempre; modo e ausiliarie solo con la scheda disarmata; testo `Refusal::reason`, «identità della scheda non ancora confermata: aspetta la sua risposta o ricollegati»), e l'inizio del flusso MANUAL_CONTROL è scartato e contato in `ManualStats::refused_unconfirmed`. Il cancello (`GateItem`) ha la voce «Identità della scheda confermata» da `LinkStats::identity_confirmed`, e senza l'attivazione non parte; la lista dei comandi mostra il rifiuto con quel testo.
  - **`ManualPause` a ogni fermata voluta.** Il worker riconosce l'inizio di un flusso solo da `ManualStats::last_sent` vuoto, senza limite d'età: il runtime manda `Command::ManualPause` a ogni fermata voluta del flusso (disattivazione, fine della perdita, passaggio da `Some` a `None` del punto 8), altrimenti un flusso fermato e ripartito non passa dal cancello dell'identità.
  - **Rileggere un valore in dubbio.** `ParamLookup` dà `None` per un parametro con una scrittura aperta o incerto e `ParamLookup::doubt` dice perché (`Doubt::Writing`, `Doubt::Uncertain`). Il cancello lo mostra come tale («in dubbio», non «non letto») e, per `Doubt::Uncertain`, offre «Rileggi i parametri» (`Command::RequestParams`), perché solo uno scaricamento nuovo lo rende noto; per `Doubt::Writing` dice di aspettare la risposta della scheda.
  - **Un cambio di modo rifiutato dalla GCS.** `Supervisor::failed` non conta `CommandResult::Refused(_)`: oggi un Loiter, un RTL o un Land rifiutati da G-Controller (`BenchSilence`, o `BoardUnconfirmed`, che per un cambio di modo accade solo a terra) non danno avviso, non si rimandano e lasciano `loiter_id`/`rtl_id`/`land_id`. Da fare qui: `failed` li conta; l'avviso dice «rifiutato da G-Controller: <`Refusal::reason`>» (una voce di `failure_words` per `Refused`, mai «collegamento non vivo»); gli id si tolgono; il ripiego si rimanda come un `NotSent`, al più una volta al secondo, finché il motivo non cade.
- I quattro minori della chiusura della revisione del segno dell'arresto (`merge-base-014-review-5.md`), decisi così:
  - **m-i.** `AcknowledgeKill` di un arresto ancora aperto (fra la caduta del TCP e la sua scadenza) non toglie il segno: `on_kill_acknowledged` lo ignora finché `open_kill()` dà quell'id; chiuso, la presa visione vale. Test `an_acknowledgement_never_clears_an_open_kill` (worker).
  - **m-j.** Il segno resta del worker anche quando la stessa scheda torna disarmata: nessuno lo toglie da solo. Il runtime aggiunge il seguito (`PilotStatus::kill_follow_up`, `KillFollowUp::MotorsOff`), con l'avviso «Motori spenti dopo il ritorno della scheda» (o «Motori spenti: l'HEARTBEAT della scheda la dice disarmata», senza interruzione); la fascia mostra quel testo al posto di «non confermato» e resta finché «Ho visto» non lo toglie. Test `a_lost_kill_is_not_resent_after_a_disarmed_heartbeat`.
  - **m-k.** Si rimandano solo `LinkLost`, `LinkReopened` e `NoAnswer`, e solo dopo un ritorno visto (l'identità tornata da confermare, poi confermata) alla stessa scheda con lo stesso UID noto (una scheda senza UID non si dimostra la stessa); `NoAnswer` con la scheda sempre viva non si rimanda («premi di nuovo»); `Refused`, `BoardChanged` e `UserReset` mai, e non hanno seguito; un arresto premuto senza collegamento non ha la scheda della pressione e non si rimanda. L'ora della pressione è quella del giro che l'ha mandato (`KillUnconfirmed::at` è l'ora del segno); un rinvio non si rimanda di nuovo. Test `a_lost_kill_is_resent_to_the_same_armed_board`, `a_lost_kill_is_not_resent_to_another_board`, `a_stale_or_superseded_kill_is_not_resent`, `a_refused_kill_is_shown`.
  - **m-l.** Un ACCEPTED arrivato tardi per l'arresto segnato non toglie il segno (potrebbe essere di un ARM o di un disarmo vecchio, con COMMAND_ACK senza numero): la verità è l'HEARTBEAT, che dà il seguito di m-j. Test `a_late_accept_never_clears_the_kill_mark` (worker).
- Ganci del veicolo finto aggiunti per le prove (oltre a `set_command_ack_lost`): `deny_command` (un comando del modello rifiutato con DENIED, senza eseguirlo), `set_uid` (l'UID di AUTOPILOT_VERSION, 0 di fabbrica), `answer_version` (la scheda non risponde alla versione) e `set_board_param` (un parametro cambiato dalla scheda da sé, anche da armata). `Vehicle` porta l'arrivo dell'ultimo HEARTBEAT e RC_CHANNELS (`heartbeat_at`, `rc_at`) per la cronologia; `ShapingConfig.rest_noise` (facoltativo, fuori dal file se manca) porta il rumore a riposo per la soglia delle voci `Raw`, e lo scrive la calibrazione del task 22.
- Produce:

```rust
pub struct RuntimeOptions { pub sim: bool, pub aux: Vec<u16> /* funzioni di Profile.aux */ }
#[derive(Clone)] pub struct PilotStatus {
    pub state: SafetyState, pub activation: Option<Activation>, pub countdown: Option<Duration>,
    pub health: PadHealth, pub snapshot: Option<PadSnapshot>, pub pads: Vec<PadInfo>, pub reader_error: Option<String>,
    pub shaped: Sticks, pub sent: Option<ManualControl>, pub drive: DriveMode, pub drive_blend: f32,
    pub progress: Vec<GestureProgress>, pub last_gesture: Option<LastGesture> /* action, at, dry */, pub muted: Vec<PadButton>, pub dry_run: bool, pub props_off: bool,
    pub gate: Vec<GateItem>, pub preflight: Vec<CheckItem>, pub flight_blockers: Vec<String>,
    pub bench_blockers: Vec<String>, pub echo: EchoVerdict, pub board: Option<BoardModel>,
    pub bench_valid: Option<bool>, pub board_is_sitl: bool, pub notices: VecDeque<(Instant, String)> /* 20 */,
    pub commands: Vec<CommandRecord> /* 10 */, pub timeline: VecDeque<BenchObs> /* almeno 30 s */,
    pub timeline_seq: u64 /* voci registrate dall'avvio: la prima voce di timeline è la n. timeline_seq − len */,
    pub config_error: Option<ConfigError> /* il testo con Display */, pub mapping_changed: bool /* decisione 29 */,
    pub ticks: u64, pub late_ticks: u64, pub armed: Option<bool> /* None: ignoto o Arm in attesa */,
    pub kill_unconfirmed: Option<KillUnconfirmed>, pub kill_follow_up: Option<(CommandId, KillFollowUp)>,
    pub reread_params: bool /* «Rileggi i parametri» */, pub fault: Option<String> /* thread fermo */,
    // revisione del task 20: i motivi e l'effetto dei pulsanti della scheda «Volo», con gli stessi
    // controlli dell'intento (`Supervisor::activate_blocker`, `activate_effect`, `deactivate_blocker`)
    pub activate_blocker: Option<String>, pub activate_effect: Option<String>, pub deactivate_blocker: Option<String> }
impl PilotStatus { pub fn pad_change_blocker(&self) -> Option<&'static str>; // joypad attivato: il menu è spento
    pub fn config_blocker(&self) -> Option<ConfigError> }                     // lo stesso controllo delle scritture
pub enum KillFollowUp { MotorsOff { after_return: bool }, Resent(CommandId), NotResent(&'static str) } // text()
#[derive(Clone)] pub struct PilotHandle;
impl PilotHandle {
    pub fn status(&self) -> PilotStatus; pub fn send(&self, i: Intent); pub fn select_pad(&self, guid: Option<String>);
    pub fn config(&self) -> Option<PadConfig>; pub fn save_config(&self, c: PadConfig) -> Result<(), ConfigError>;
    pub fn record_bench_pass(&self, facts: PassFacts) -> Result<(), ConfigError>;   // BenchPass::for_config sul joypad in uso
    pub fn reset_config(&self) -> Result<Option<PathBuf>, ConfigError>;           // «Riparti dai valori predefiniti»
    pub fn install(&self) -> Result<InstallFacts, ConfigError>;
    pub fn confirm_pi_wifi(&self, date: &str) -> Result<(), ConfigError>;          // date AAAA-MM-GG, la dà gc-app
    pub fn slot(&self) -> &Arc<PadSlot>;
    pub fn acknowledge_kill(&self, id: CommandId);                                // Command::AcknowledgeKill: la fascia «Ho visto»
    pub fn reread_params(&self);                                                  // Command::RequestParams: «Rileggi i parametri»
}
pub struct PilotRuntime;
impl PilotRuntime { pub fn start(gcs: Gcs, slot: Arc<PadSlot>, store: PadStore, opts: RuntimeOptions) -> PilotHandle }
pub fn next_deadline(prev: Instant, now: Instant, period: Duration) -> Instant; // prev + period; se è già passata, il primo multiplo dopo now
```

Un giro del thread «gc-pilot», ogni `SEND_PERIOD`:

```text
1. now; snapshot = slot.latest(); edges = slot.drain_edges(); health = pad_health(snapshot, now)
2. intenti dal canale: ConfirmPropsOff(b) → props_off = b; ConfigChanged → si ricarica la config;
   gli altri passano al supervisore (punto 7) o agli invii (punto 8).
   La config del GUID scelto si carica anche quando cambia la scelta. Un errore (decisione 25) va in
   config_error, tipizzato: nessuna configurazione, joypad non attivabile (né volo né banco), save_config rifiutato;
   con Unreadable fino a reset_config, su comando dell'utente. Valori predefiniti automatici solo per il
   file che non c'è
3. dentro un solo gcs.read: link, età dell'HEARTBEAT, target, armed (None se l'età è > ARMED_FRESH o il
   collegamento non è Connected), custom_mode, system_status, gps_good, rc [1..4], RC_CHANNELS nella finestra
   delle frequenze, parametri completi e freschi, BoardModel::from_params, PILOT_Y_EXPO ≠ 0, PILOT_TKO_ALT_M,
   presenza di parametri SIM_*, esiti nuovi dei comandi, testi nuovi
4. shaped = to_units(shaper.shape(…), first_live); centred = shaped == NEUTRAL
5. gesti (attivato o a secco): all'entrata (già nel giro con l'intento DryRun(true), prima del riconoscimento)
   e all'uscita dalla prova a secco reset(now); feed(edges),
   tick(now, min(now, life_at)); con health != Alive: reset(now). A secco le azioni si riconoscono e si
   svuotano qui (last_gesture con il segno «a secco»), e drain_kill_events() si scarta. Fuori dalla prova a
   secco DriveToggle va a shaper.toggle, le altre azioni al supervisore, drain_kill_events() alla timeline.
   I pulsanti giù che il motore ignora fino al rilascio si pubblicano in muted (GestureEngine::muted)
6. echo_verdict; preflight; blocchi per Flight, Bench e armamento; aux_allowed dal profilo
7. supervisor.tick(…)
8. invii: Command::Manual(mc) se Some; ManualPause quando si passa da Some a None; Command::Vehicle per ogni comando;
   BenchStopStream → BenchMute(ManualOnly); BenchMuteAll → BenchMute(All); BenchStallReader → slot.stall(3 s)
   (tutti e tre solo con l'attivazione Bench); rumble → slot.rumble(0,6, 0,6, 300 ms)
9. timeline (contratto del giudice del task 8, voci in ordine di registrazione: il giudice le rimette
   in ordine dei loro istanti e non dipende dall'ordine d'arrivo):
   - Vehicle a ogni HEARTBEAT dell'autopilota (sysid della scheda, componente autopilota; mai altri
     componenti), con l'istante di ricezione del worker: si registra quando cambia l'istante dell'ultimo
     HEARTBEAT in Shared, anche a valori fermi
   - Echo a ogni RC_CHANNELS, con l'istante di ricezione, allo stesso modo
   - Ack e Text a ogni occorrenza (due testi uguali sono due voci)
   - Health a ogni cambio della salute (non del life_at), con il life_at di quel giro; Shaped, Drive e
     Sent al primo valore e a ogni cambio, con l'ora del giro; Sent anche il primo dopo ogni cambio di
     Health. Nel giro di una perdita «scollegato» il lettore ha già le levette a zero: Shaped di quel
     giro le registra così, e il giudice guarda le levette di prima
   - StreamStopped { at } quando l'invio passa da Some a None (ManualPause), con l'ora del giro
   - Gesture { at, action } per ogni azione scattata da un gesto del pilota (feed e tick), con l'ora
     del giro: dice al giudice quando un disarmo viene dal gesto «Arma / disarma»
   - Raw { at, axes } dagli assi grezzi della fotografia del joypad, al primo valore e quando un asse
     cambia di più di metà di bench::raw_still(rumore a riposo della calibrazione salvata, None se
     non calibrato) (0,03 senza calibrazione) rispetto all'ultima voce registrata, con l'ora della
     fotografia: il giudice confronta lui con la soglia intera, ed è la prova del passo 4 che il
     joypad dà segnali di vita a levette ferme
   - Kill { at, gesture } da GestureEngine::drain_kill_events (task 4, giro 2 del task 8): Started
     all'istante del fronte, Cancelled(Released | PadLost | Reset), Fired all'istante del tick; nessuna
     lettura di progress
   - Trigger { at, step } quando il thread dà davvero BenchMute(ManualOnly) (StopStream), BenchMute(All)
     (MuteAll) o slot.stall (StallReader: at = taken_at dell'ultima fotografia pubblicata)
   timeline_seq conta tutte le voci registrate; la capienza è a tempo (almeno 30 s con RC_CHANNELS e
   Sent in movimento), e la voce più vecchia esce solo oltre quel tempo
10. pubblica PilotStatus; deadline = next_deadline(…); se si è saltato un giro, late_ticks += 1
```

Il thread non chiama mai SDL: `gc-core` non dipende da `gc-pad`. Il thread non legge mai l'interfaccia. `save_config`, `record_bench_pass` e `reset_config` rispondono `Err(Armed)` con la scheda armata o d'armamento ignoto; `save_config` risponde anche con gli errori di `PadStore::save` (`Invalid`, `NewerSchema`, `Unreadable`). `record_bench_pass` rifiuta anche la SITL con `can_record_pass`, e costruisce la prova con `BenchPass::for_config` sulla configurazione in uso e su `PadInfo.sdl_mapping` del joypad scelto (`NoSdlMapping` se è vuota); `bench_valid` si chiama con la stessa mappa. `PadInfo.sdl_mapping` lo porta il task 17b; quando cambia (rimappatura di SDL) `bench_valid` si ricalcola al giro dopo. Con il joypad attivato vale la decisione 29: il runtime ricorda la mappa all'attivazione; se quella in uso cambia, a scheda disarmata (`armed == Some(false)`) disattiva il joypad con l'avviso «La mappa del joypad è cambiata: rifai la prova al banco»; a scheda armata o d'armamento ignoto dà al supervisore il joypad come perso (il percorso di perdita che esiste già), mette `mapping_changed` nello stato e non lo ridà vivo finché la mappa in uso non torna quella dell'attivazione; solo allora la ripresa con il gesto è possibile. Con la mappa vuota `bench_blockers` ha «Il joypad non ha una mappa di SDL valida (il motivo è nell'avviso del lettore): la prova al banco non si potrebbe registrare». `reset_config` risponde `Armed`, `NewerSchema` (file intatto), `Io` e `BadGuid` come `PadStore::set_aside_and_reset`. Le date (`PassFacts.date` di `record_bench_pass`, `confirm_pi_wifi`) le dà `gc-app` nella forma `AAAA-MM-GG`; un'altra forma dà `Invalid`. `config_error` resta un `ConfigError`, non un testo: la scheda «Volo» distingue `Unreadable` (pulsante «Riparti dai valori predefiniti») da `NewerSchema`, `Io` e `BadGuid` (niente pulsante). `install()` con `InstallUnreadable` vale «niente confermato» e mostra il motivo. Una configurazione salvata manda `ConfigChanged` da sola.

Il testo della scheda «RC overrides cleared by pilot input» (`gc_core::sim::OVERRIDES_CLEARED`, bit 14 di `RC_OPTIONS`, master/4.8.0-dev; task 12b) vale come un evento della classe del joypad perso: da lì la scheda scarta ogni MANUAL_CONTROL, quindi il flusso non è più creduto. Con il joypad attivato il runtime lo dà al supervisore come perdita (Loiter, poi il ripiego), lo mette negli avvisi, e non ridà le levette vive con la ripresa finché la scheda non è ripartita: l'eco di RC_CHANNELS non segue più l'uscita. Il cancello vieta già il bit 14; questo è la difesa se il testo arriva lo stesso. Senza ricevente la scheda lo dice già al primo MANUAL_CONTROL con il bit acceso, e così il finto; `FakeVehicle::move_rc_stick` lo produce fra due pacchetti.

- [ ] **Passo 1:** test che devono fallire.
  - Unitario `next_deadline_skips_missed_ticks`, con t0 + periodo 20 ms: (prev t0, now t0 + 5 ms) → t0 + 20 ms; (prev t0, now t0 + 75 ms) → t0 + 80 ms.
  - Integrazione, preparata con un aiutante:
    - `FakeVehicle::with_params` con i parametri della scheda più i valori del cancello;
    - `set_mode(2)`, GPS 3D;
    - `PadStore::in_memory()` con una configurazione per `FAKE_GUID` che ha una `BenchPass` valida, fatta con `BenchPass::for_config(&c, FAKE_MAPPING, …)`;
    - `RuntimeOptions { sim: true, aux: vec![] }`;
    - joypad finto scelto, poi `Intent::Activate(Flight)`.

    I test:
    - `stream_runs_at_50_hz_while_active`: in 2 s il finto riceve 100 ± 6 MANUAL_CONTROL, tutti con z fra 0 e 1000 e nessun asse a 32767;
    - `nothing_is_sent_before_activation`;
    - `loss_in_flight_loiter_then_rtl_after_five_seconds`: armata con LB + RB tenuti 1,6 s, poi `set_flying(true)` e `set_silent(true)` a t0. Il finto riceve `DO_SET_MODE` 5 entro 250 ms, `DO_SET_MODE` 6 fra t0 + 5,0 e t0 + 5,4 s, e MANUAL_CONTROL neutri (0, 0, 500, 0) per tutto il tempo;
    - `loss_without_gps_lands_after_five_seconds`;
    - `loss_on_the_ground_disarms`: la scheda disarma, e il flusso si ferma solo dopo l'HEARTBEAT disarmato;
    - `resume_needs_the_gesture_and_ramps`: dopo il ritorno, i MANUAL_CONTROL restano neutri finché A non è tenuto 1 s; poi x arriva al valore sagomato in 400 ms ± 40 ms, con almeno un valore intermedio;
    - `reader_stall_is_a_loss`: `slot.stall(300 ms)` → `DO_SET_MODE` 5;
    - `kill_combo_force_disarms`: Back + Start tenuti 1,1 s → COMMAND_LONG con param2 21196; lasciati a 0,5 s → niente;
    - `runtime_runs_without_ui_reads`: nessuna `status()` per 2 s, il flusso continua;
    - `config_save_refused_while_armed`;
    - `arm_ack_lost_is_no_ack_and_the_board_is_armed`: con `set_command_ack_lost(COMPONENT_ARM_DISARM, 3)` l'esito dell'armamento è `NoAck` e il finto è armato; il test fallisce senza il gancio (l'ACK arriva). Dopo il `NoAck`: la GCS mostra la scheda armata dall'HEARTBEAT, non prima di un suo periodo (al banco 1 s), e il flusso dei MANUAL_CONTROL continua;
    - `timeline_has_every_heartbeat_and_rc_channels`: in 5 s ogni HEARTBEAT e ogni RC_CHANNELS del finto è una voce, con istanti crescenti anche a valori fermi; nessuna voce per HEARTBEAT di altri componenti; `timeline_seq` cresce di uno per voce;
    - `timeline_has_raw_and_gesture`: con il joypad finto fermo e vivo per 2 s nessuna voce `Raw` dopo la prima; mossa una levetta di 0,02 nessuna voce, di 0,05 una voce `Raw`; con una calibrazione salvata di rumore 0,08 mossa di 0,07 nessuna voce, di 0,1 una voce; «Arma / disarma» tenuto 1,6 s dà una voce `Gesture { ArmDisarm }` prima della risposta all'armamento;
    - `timeline_has_command_sends`: ogni invio di un COMMAND_LONG (primo e ripetuti) è una voce `CommandSent { at, cmd }` della cronologia: il primo invio con l'istante dell'ordine (la pressione sullo schermo o il giro che lo manda, `Tracked::ordered`), i reinvii con l'ora del giro *(ri-revisione 2 del task 25)*; il giudice la userà ai passi 5, 7 e 9 per contare il gesto del pilota solo prima del primo invio o allo stesso istante *(ri-revisione 3, I3-1)* (residuo di m-5, N-6) e per lo spegnimento partito prima dello scatto: lo fa il task 25, con i suoi test (il task 8 è chiuso). Nuova voce di `BenchObs`;
    - `timeline_has_late_ticks`: un giro saltato del thread del pilota (`late_ticks`) è una voce `LateTick { at, missed }` della cronologia; il giudice dei passi 5 e 7 allargherà `DISARM_ANSWER_WINDOW` dei giri saltati fra il comando e l'HEARTBEAT disarmato + la finestra (N-7): lo fa il task 25. Test con il giro del pilota 100 ms oltre la sua scadenza: una voce con `missed` = 5;
    - `timeline_has_kill_events_and_triggers`: «Spegni i motori» lasciato a 0,5 s dà `Kill` `Started` e `Cancelled(Released)`, tenuto 1,1 s `Started` e `Fired`, con il joypad zittito a metà `Cancelled(PadLost)`; la fine del flusso dà `StreamStopped`; `BenchStopStream`, `BenchMuteAll` e `BenchStallReader` danno un `Trigger` del loro passo (quello dello stallo con l'ora dell'ultima fotografia);
    - in `tests/sim_pilot.rs`, la prova del gancio al livello del finto: con il flusso e `set_command_ack_lost(COMPONENT_ARM_DISARM, 2)` due ARM restano senza ACK e il finto è armato, il terzo ha l'ACK; dopo un riavvio il gancio non c'è più.
    - `config_load_error_blocks_the_pad`: un `PadStore::read_only` su una cartella temporanea con il file di `FAKE_GUID` guasto. `status().config_error` è `Unreadable`, `Activate(Flight)` e `Activate(Bench)` si rifiutano, nessun MANUAL_CONTROL parte, `save_config` risponde `Unreadable`; lo stesso con un file di schema più recente (`NewerSchema`), dove anche `reset_config` risponde `NewerSchema` e il file resta identico;
    - `reset_config_restarts_from_defaults`: lo stesso `PadStore::read_only` con il file guasto. Con la scheda armata `reset_config` risponde `Armed` e non cambia niente; disarmata risponde `Ok(None)` (la sola lettura non scrive), `config()` dà i valori predefiniti, `bench_valid` è `Some(false)`, `config_error` torna `None` e il file su disco resta identico;
    - `record_bench_pass_needs_the_sdl_mapping`: `set_mapping("")` sul finto: `bench_blockers` ha la frase della mappa vuota e `Activate(Bench)` si rifiuta; `record_bench_pass` → `NoSdlMapping`, e niente salvato;
    - `record_bench_pass_needs_a_real_date`: `PassFacts.date` «01/12/2026» → `Invalid` con `BadDate`; «2026-12-01» → `Ok`; lo stesso per `confirm_pi_wifi`;
    - `changed_mapping_voids_the_pass`: dall'aiutante senza attivazione (`Off`), con la prova valida: `set_mapping` con un'altra mappa → `bench_valid` `Some(false)` al giro dopo e `Activate(Flight)` rifiutato con il blocco della prova; tornata `FAKE_MAPPING`, di nuovo `Some(true)` e `Activate(Flight)` accettato;
    - `remap_while_disarmed_deactivates`: attivato per il volo, scheda disarmata, `set_mapping` con un'altra mappa → entro due giri `activation` è `None`, lo stato è `Off`, fra gli avvisi «La mappa del joypad è cambiata: rifai la prova al banco», e nessun MANUAL_CONTROL dopo;
    - `overrides_cleared_by_pilot_input_is_a_pad_loss`: armata e in volo, con il bit 14 di `RC_OPTIONS` acceso sul finto dopo l'attivazione (acceso prima, il cancello non la permette): al primo MANUAL_CONTROL dopo l'accensione del bit il finto manda STATUSTEXT «RC overrides cleared by pilot input» (senza ricevente, come la scheda) → `DO_SET_MODE` 5 entro 250 ms, l'avviso, e A tenuto 1 s non ridà le levette vive;
    - `remap_while_armed_is_a_pad_loss`: armata e in volo (`set_flying(true)`), `set_mapping` con un'altra mappa → `DO_SET_MODE` 5 entro 250 ms, MANUAL_CONTROL neutri, `mapping_changed` vero; A tenuto 1,5 s non riprende il comando; tornata `FAKE_MAPPING`, A tenuto 1 s lo riprende con la rampa; lo stesso con l'armamento ignoto (HEARTBEAT vecchio).
    - in `streams.rs`, `streams_ask_for_the_heartbeat_at_1_hz`: `STREAMS` contiene `(0, 1.0)` e `interval_commands` dà per l'id 0 un `MAV_CMD_SET_MESSAGE_INTERVAL` con `param2` = 1 000 000 µs.
  - Per quello che lascia l'unione della base 0.1.4:
    - `kill_unconfirmed_reaches_the_status_and_the_notices`: un «Spegni i motori» senza ACK (`set_command_ack_lost(COMPONENT_ARM_DISARM, 3)`) con la scheda viva: dopo l'ultimo tentativo `status().kill_unconfirmed` porta l'id dell'arresto con «la scheda non ha risposto» al giro stesso, e fra gli avvisi una sola volta;
    - `kill_unconfirmed_stays_until_cleared`: con l'arresto non confermato `status()` lo porta a ogni giro per 30 s, anche dopo Scollega e Collega, finché un nuovo «Spegni i motori» accettato o la presa visione non lo tolgono (il lettore non lo perde); un nuovo «Spegni i motori» senza collegamento non lo toglie;
    - `the_band_acknowledges_the_kill_mark`: «Ho visto» sulla fascia manda `AcknowledgeKill` con il suo id e la fascia sparisce; con un segno più nuovo arrivato intanto la fascia resta, con il nuovo;
    - `a_refused_kill_is_shown`: un «Spegni i motori» rifiutato dalla scheda (ACK `DENIED`) dà la fascia «Arresto non confermato: la scheda l'ha rifiutato»;
    - `a_lost_kill_is_resent_to_the_same_armed_board`: «Spegni i motori» senza ACK, il collegamento cade e torna entro 5 s, la stessa scheda (stesso UID) riconfermata e armata: il finto riceve un nuovo COMPONENT_ARM_DISARM con param2 21196, e non prima della conferma dell'identità;
    - `a_lost_kill_is_not_resent_to_another_board`: lo stesso, ma la scheda torna con un altro UID: nessun rinvio; la fascia tiene «il collegamento con la scheda si è interrotto» (la prima causa) e un avviso a parte dice che la scheda è cambiata;
    - `a_lost_kill_is_not_resent_after_a_disarmed_heartbeat`: la scheda torna disarmata: nessun rinvio, l'avviso dice «Motori spenti dopo il ritorno della scheda»;
    - `a_stale_or_superseded_kill_is_not_resent`: il ritorno dopo più di 5 s dalla pressione, o un'altra azione del pilota dopo di lei, mandata o tentata (un modo dal joypad o dallo schermo, Arm, Resume, un altro Kill): nessun rinvio, resta «non confermato»;
    - `the_gate_waits_for_the_board_identity`: prima della risposta alla versione la voce «Identità della scheda confermata» del cancello è falsa, `Activate(Flight)` è rifiutato e nessun MANUAL_CONTROL parte; dopo, l'attivazione va;
    - `a_refused_arm_shows_the_reason`: l'Arm rifiutato con `BoardUnconfirmed` è nella lista dei comandi con il testo di `Refusal::reason`;
    - `every_deliberate_stop_sends_manual_pause`: disattivazione, fine della perdita e `Some` → `None` mandano `ManualPause`; dopo una ripresa del collegamento con l'identità da confermare, il flusso fermato e ripartito non parte (`refused_unconfirmed` cresce);
    - `a_value_in_doubt_offers_a_reread`: con un parametro del cancello incerto la voce dice «in dubbio», non «non letto», e c'è «Rileggi i parametri»; dopo lo scaricamento il valore è noto;
    - unitari del supervisore `a_mode_refused_by_the_gcs_is_a_failure_with_its_reason` (Loiter, RTL, Land con `Refused(BoardUnconfirmed)` e `Refused(BenchSilence)`: avviso con il motivo, id tolti, ripiego rimandato) e `failure_words_never_calls_a_refusal_a_dead_link`.
- [ ] **Passo 2:** `cargo test -p gc-core pilot::runtime`, `cargo test -p gc-core streams` e `cargo test -p gc-core --test pilot_runtime`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: thread di invio e sicurezza del joypad`.

**Giro 1 delle correzioni** (revisioni A e B del task 18; decisioni del coordinatore: fra due letture quella che manda di meno alla scheda; «Spegni i motori» e il disarmo mai fermati da un cancello; in volo ogni rifiuto o fermata detta subito al pilota):
- «Spegni i motori» e i modi dallo schermo partono dalla maniglia (`PilotHandle::send`), con i numeri dei comandi condivisi con il supervisore (`Supervisor::with_ids`, `safety::next_command_id`): arrivano al worker anche con il thread in ritardo o fermo da un panico. Il giro li segue (`Msg::Sent`) per gli esiti, gli avvisi e il rinvio dell'arresto. Con il thread fermo `status()` copia dal worker il segno dell'arresto e i comandi, e lo stato è `Off` senza attivazione; `save_config`, `reset_config` e `record_bench_pass` rispondono `ConfigError::PilotStopped`. Decisione del panico (già del giro 0): il flusso si ferma per sempre e agisce il failsafe radio della scheda (livello 3). Test `a_panic_in_the_pilot_thread_stops_the_stream`, `kill_and_modes_from_the_screen_work_after_a_panic` (C1).
- «RC overrides cleared by pilot input»: il joypad vale perso per il supervisore, ma i gesti, con il joypad vivo, danno ancora «Spegni i motori»; le altre azioni cadono con l'avviso. Con la mappa cambiata invece tutti i pulsanti cadono. Test in `overrides_cleared_by_pilot_input_is_a_pad_loss` (C2).
- Cambio di scheda (`board_changes` che cambia, o un'identità confermata diversa da quella dell'attivazione): `Supervisor::board_changed` spegne il joypad in ogni stato, con `ManualPause` e l'avviso; il runtime dimentica la scheda di prima (compensazione, expo, «overrides cleared», identità confermata). Il worker mette in pausa il flusso a `board_changed`. Test `a_board_change_switches_the_pad_off`, `a_board_change_restarts_the_stream` (C3).
- Da attivato, a scheda disarmata, il cancello e l'identità si guardano a ogni giro: una voce letta sbagliata (a parametri tutti letti) disattiva; una voce in dubbio, non ancora letta o l'identità da riconfermare danno levette neutre (`PilotStatus::neutral_hold`). Con la scheda armata o d'armamento ignoto il flusso non cambia, e il pilota ha l'avviso. Test `the_gate_is_checked_while_activated` (C4).
- In Pronto una scheda armata senza un Arm di G-Controller (anche un Arm la cui attesa è scaduta) porta in «Attesa ripresa» con i comandi d'ingresso: neutro, ripresa con il gesto al centro. Test `a_foreign_arm_in_ready_waits_for_the_resume_gesture` (unitario), `a_foreign_arm_waits_for_the_resume_gesture` (I1).
- Durante una calibrazione cadono solo Arm, decollo e funzioni ausiliarie (e «Arma / disarma» a scheda disarmata); il worker rifiuta «eliche tolte» con la scheda armata (`CalError::Armed`). Test `only_motor_starting_actions_stop_for_a_calibration`, `calibration_drops_only_what_starts_the_motors`, `props_confirmation_needs_a_live_link` (I2).
- Il runtime legge i conti del flusso del worker (`ManualStats`): MANUAL_CONTROL caduti mentre il flusso c'è danno `PilotStatus::stream_blocked` con il motivo e un avviso per episodio, tolti quando gli invii tornano a crescere. Test `a_stream_that_does_not_reach_the_board_is_told` (I3).
- Minori: una fotografia di un altro joypad vale joypad assente (`a_snapshot_of_another_pad_is_no_pad`); un giro dopo un buco oltre `LIFE_SILENCE` fa nascere muti i fronti del buco (`a_press_during_a_stall_does_not_fire_late`); la configurazione si ricarica dopo la lettura, con lo stato d'armamento del giro, e a joypad attivato e scheda non disarmata resta quella in uso anche per un altro joypad; `ARMED_FRESH` resta 1,5 s, decisione scritta in `pilot/mod.rs`; `PILOT_Y_EXPO` e la compensazione tengono l'ultimo valore noto; un arresto premuto mentre l'identità si riconferma vale per l'ultima scheda confermata; un modo del pilota fermato da G-Controller ha l'avviso (in `a_refused_arm_shows_the_reason`); i conti del giro si fanno fuori dal lucchetto di `Shared`, su una copia dei parametri per nome (`the_param_copy_reports_missing_names`); `board_is_sitl` è `None` finché lo scaricamento non è completo e la prova al banco non si registra (`record_bench_pass_is_refused_with_the_sitl`); la voce dell'identità dice «no: aspetta la risposta della scheda o ricollegati».
- Prove: il runtime e il lettore girano a passi sullo stesso orologio virtuale (`PilotRuntime::stepped` con `PilotStepper::step`, `input::stepped_reader` con `SteppedReader::turn_at`, `PadSlot::stall_at`), dietro la funzione `test-hooks` di `gc-core`, abilitata solo dalla dipendenza di sviluppo (mai da `gc-app`): nessuna prova si ripete, e il thread vero ha le sue due prove (`stream_runs_at_50_hz_while_active`, `runtime_runs_without_ui_reads`). Il panico chiesto (`PilotStepper::crash_next`) sostituisce `crash_thread`; `hold_thread` non c'è più (un giro in ritardo è un passo più lungo). Il veicolo finto ha `send_heartbeat_from(component)`. Le prove che chiudono e riaprono la porta della GCS la tengono da sole (`PORTS`).
- `GateItem::doubt`, `identity_item`/`IDENTITY_ITEM`/`IDENTITY_NOT_YET` e `ConfigError::NotRecordable` sono del giro 0, scritti qui perché il piano li nomini.

### Task 19: Guscio: avvio del joypad, fascia d'allarme, proposte verso i Parametri

**File:**
- Modifica: `crates/gc-app/Cargo.toml`: `gc-pad = { path = "../gc-pad" }`, più `windows-sys` alla versione già in `Cargo.lock` (`cargo tree -i windows-sys`), con le feature `Win32_System_Diagnostics_Debug` e `Win32_UI_WindowsAndMessaging`, sotto `[target.'cfg(windows)'.dependencies]`.
- Modifica: `src/main.rs`, `src/app.rs`, `src/pages/mod.rs`, `src/pages/parametri.rs` e `src/pages/parametri/files.rs`.
- Crea: `src/banner.rs`.

**Interfacce:**
- Consuma: `PilotRuntime`, `PilotHandle` e `PilotStatus` (task 18); `gc_pad::factory` (task 15); `fake_pad` (task 13); `PadStore` (task 7); `PilotFacts` (task 17).
- Produce:

```rust
// main.rs
pub struct Options { pub sim: bool, pub sdl: bool }
pub fn parse_args(args: impl Iterator<Item = String>) -> Options;    // "--sim", "--sdl"
// pages/mod.rs
pub enum Handoff { Edits { from: String, values: Vec<(String, f32)> } }
// PageCx riceve: pub pilot: &'a PilotHandle, pub fake_pad: Option<&'a FakePadHandle>, pub handoff: Option<Handoff>
// Page riceve: fn accept(&mut self, _h: &Handoff) {}
// banner.rs
pub enum BannerTone { Warn, Bad }
pub struct BannerModel { pub tone: BannerTone, pub title: String, pub detail: String, pub emergency_buttons: bool }
pub fn banner(s: &PilotStatus, mode: Option<&str>, armed: Option<bool>, resume_hint: &str, now: Instant) -> Option<BannerModel>;
pub fn draw(ui: &mut Ui, t: &Tokens, m: &BannerModel, pilot: &PilotHandle);   // RTL, Land, Loiter, Spegni i motori
pub fn alarm_beep();                                                         // MessageBeep(MB_ICONHAND); niente fuori da Windows
```

Comportamento:
- **Avvio.** `GcApp::new` crea il `PadSlot` e il lettore:
  - senza `--sim`: `gc_pad::factory()`;
  - con `--sim`: `fake_pad()`;
  - con `--sim --sdl`: `gc_pad::factory()`.

  Poi `PilotRuntime::start(gcs.clone(), …)`, con `RuntimeOptions { sim, aux }` (le funzioni di `Profile.aux`):
  - senza `--sim`, con `PadStore::on_disk(default_dir)`;
  - con `--sim`, con `PadStore::read_only(default_dir)` (decisione 17).

  Se non c'è un joypad scelto, si sceglie quello scelto dall'utente all'avvio di prima se è collegato (`flight::prefs::PAD_FILE`, 08/12/2026; ricordarlo non lo attiva), altrimenti il primo dell'elenco. Si ricorda la scelta fatta nel menu, anche del joypad già scelto; mai il joypad finto, e con `--sim` il ricordo si legge e non si scrive (come l'archivio, decisione 17). Un file illeggibile o una scelta non scritta li dice una nota accanto al menu.
- **Controlli dei pezzi.** `evaluate` riceve i `PilotFacts` da `status()`: `bench_valid` ed `echo`.
- **Fascia** sotto la barra in alto, in tutte le pagine.
  - `Lost`: tono Bad, «Joypad perso», «Modo <modo dell'HEARTBEAT> · RTL tra 3,2 s» (oppure Land).
  - `Fallback`: titolo «Joypad perso: RTL mandato» (oppure «Land mandato», «la scheda sta già rientrando»): la parola dell'azione si legge nel titolo. Il ripiego annunciato in `Lost` è `PilotStatus::planned_fallback` del runtime (lo stesso `fallback_for` dell'attesa); senza (collegamento non `Connected`) «ripiego tra 3,2 s: —».
  - `AwaitResume`: «Joypad di nuovo vivo: tieni premuto «Riprendi il comando» (<pulsante>, 1 s) con le levette al centro».
  - Batteria del joypad sotto il 20 %, con la scheda armata: Warn, «Batteria del joypad 18 %»; sotto il 10 %: Bad, «Batteria del joypad 8 %: rientra».
  - Icona `Alert` e parola sempre. Fondo dello stato al 14 %, testo nel colore dello stato.
  - I pulsanti chiedono conferma: per RTL e Land una finestrella «Confermi?»; per «Spegni i motori» il testo «I motori si fermano anche in volo: il drone cade». Loiter non chiede conferma.
  - **Arresto non confermato** (dal task 18, minori m-j e m-l): con `PilotStatus::kill_unconfirmed` la fascia c'è in tutte le pagine, dal primo giro e finché il segno c'è, con «Ho visto» → `PilotHandle::acknowledge_kill(id)` e il pulsante «Spegni i motori». Il titolo è `KillUnconfirmed::text`, tono Bad; se `kill_follow_up` è dello stesso `id`, il dettaglio è `KillFollowUp::text`, e con `MotorsOff` il titolo diventa quel testo («Motori spenti dopo il ritorno della scheda»), tono Warn, la fascia resta fino a «Ho visto». Il dettaglio dice sempre «Lo stato vero dei motori è quello dell'HEARTBEAT: <armata, disarmata o ignoto>» (`PilotStatus::armed`). Test `banner_kill_mark` nel passo 1.
  - **Thread del pilota fermo** (`PilotStatus::fault`): tono Bad, il testo dell'errore, finché l'applicazione non riparte; «Spegni i motori» e i modi della fascia restano usabili (partono dalla maniglia) e la fascia del segno dell'arresto resta.
  - **Flusso che non arriva** (`PilotStatus::stream_blocked`, dal task 18): tono Bad, il testo con il motivo, finché c'è.
  - **Levette neutre** (`PilotStatus::neutral_hold`, dal task 18): tono Warn, «Levette neutre: …» con il motivo, finché c'è.
  - **Joypad fermo** (`pad_idle`, 09/12/2026): un joypad Nintendo in Bluetooth fermo da 4 min (nessun pulsante, levette e grilletti sotto 0,25) dà tono Warn, «Joypad fermo da 4 min: tocca un tasto», perché si spegne da solo dopo circa 5 min (prova del sonno, `Joypad_Sicurezza.md`). Sparisce al primo tocco; un buco di più di 1 s fra due giri dell'app (finestra a icona) fa ripartire il tempo. Per gli altri joypad non c'è una misura e non compare.
- **Suono:** `alarm_beep` ogni 2 s con il tono Bad.
- **Proposte.** Dopo il disegno della pagina, `cx.handoff` va a `accept` di tutte le pagine. I Parametri riempiono le modifiche con `files::load`, come un file caricato, e mostrano l'avviso di `files::handoff_notice(n, from)`: «N modifiche proposte da «Joypad e modi di volo»: controllale e scrivi sulla scheda».

- [ ] **Passo 1:** test che devono fallire:
  - `parse_args_flags`: `[]` → sim e sdl falsi; `["--sim"]`; `["--sim", "--sdl"]`.
  - `banner_texts`: `Lost` con 3,2 s, GPS buono e modo «AltHold» → titolo «Joypad perso», dettaglio «Modo AltHold · RTL tra 3,2 s»; `Fallback { Rtl }` → «RTL mandato»; batteria 18 % armata → Warn; 8 % → Bad con «rientra»; disarmata e `Ready` → `None`.
  - `banner_kill_mark`: `kill_unconfirmed` con `NoAnswer` → Bad, titolo «Arresto non confermato: la scheda non ha risposto», dettaglio con «HEARTBEAT»; con `kill_follow_up` `MotorsOff { after_return: true }` dello stesso id → Warn, titolo «Motori spenti dopo il ritorno della scheda»; un seguito di un altro id non cambia niente; «Ho visto» manda `acknowledge_kill` con l'id del segno.
  - `banner_pilot_thread_stopped`: `fault` con un testo → Bad con quel testo; con anche `kill_unconfirmed` le due fasce, quella dell'arresto per prima; il pulsante «Spegni i motori» della fascia chiama `PilotHandle::send(Intent::Kill)`;
  - `banner_stream_blocked_and_neutral_hold`: `stream_blocked` → Bad con il motivo; `neutral_hold` → Warn con il motivo; nessuno dei due → nessuna fascia;
  - `handoff_fills_edits_only`, nei test della pagina Parametri: due valori proposti → `edits.len() == 2` e nessun comando mandato.
- [ ] **Passo 2:** `cargo test -p gc-app`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS. Poi `cargo run -p gc-app -- --sim`: l'applicazione parte con il joypad finto, e la Panoramica mostra il pezzo «Joypad e modi di volo» con il suo stato e il dettaglio. La fascia si prova a schermo nei task 20 e 25, quando il joypad finto si comanda dalla pagina; qui la provano i test di `banner_texts`.
- [ ] **Passo 5:** commit `G-Controller: joypad avviato dal guscio, fascia d'allarme e proposte ai Parametri`.

### Task 20: Pagina del joypad, scheda «Volo» e joypad finto

**File:**
- Modifica: `src/pages/mod.rs` (il registro riceve `joypad::Joypad`).
- Crea: `src/pages/joypad.rs`, `src/pages/joypad/ui.rs`, `flight.rs` e `fakepad.rs`.
- Niente schede vuote: ogni task 21-25 crea il suo file e aggiunge la sua scheda a `ui::Tab::ALL` *(revisione del task 20)*.
- Modifica: `src/calib_ui.rs` (`guarded_button`: il pulsante con la guardia della fascia e le parole del clic scartato nella sua riga), `src/banner.rs` (`ClickGuard::take` con il pulsante acceso o spento, `says_refused`), `gc-core` `pilot/safety.rs` e `pilot/runtime.rs` (i motivi e l'effetto pubblicati, sotto).

**Interfacce:**
- Consuma: `PageCx` (task 19) e `PilotStatus` (task 18).
- Produce:

```rust
pub struct JoypadView<'a> { pub status: &'a PilotStatus, pub config: Option<&'a PadConfig>,
    pub mode: Option<u32> /* PageCx::vehicle, la lettura della fascia */, pub selected: Option<String>,
    pub last_text: Option<String> /* PageCx::vehicle */, pub width: f32 }
// ogni scheda (FlightTab, SticksTab, CurvesTab, ButtonsTab, BoardTab, BenchTab):
pub struct XTab; impl XTab { pub fn new() -> Self; pub fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx, v: &JoypadView) }
// calib_ui.rs (comune alle calibrazioni)
pub fn procedure_tag(ui: &mut Ui, t: &Tokens, kind: TagKind); // «scelta della procedura», caption testo 3
pub fn guarded_button(ui: &mut Ui, t: &Tokens, guard: (&mut ClickGuard, &str), label: &str,
    icon: Option<Icon>, primary: bool, blocked: Option<&str>) -> bool;
// ui.rs
pub fn source_line(ui: &mut Ui, t: &Tokens, text: &str);    // da dove viene il dato, caption testo 3
pub fn check_row(ui: &mut Ui, t: &Tokens, c: &CheckItem);   // pastiglia con icona e parola, titolo, dettaglio, fonte
pub struct Columns { pub two: bool, pub side: f32 }
pub fn columns(width: f32) -> Columns;                     // two da 940 px di area di lavoro, side 380
pub enum Tab { Flight /* , le schede dei task 21-25 */ } // Tab::ALL nell'ordine del selettore, Tab::label
pub fn today() -> String;                                   // data di oggi AAAA-MM-GG (chrono, ora locale): per confirm_pi_wifi e PassMeta.date
// flight.rs
pub fn reset_offered(e: &ConfigError) -> bool;              // vero solo con Unreadable
```

La pagina non riscrive nessuna regola del runtime: i motivi accanto ad «Attiva il joypad» e a «Disattiva» e l'effetto dell'attivazione sono `PilotStatus::activate_blocker`, `deactivate_blocker` e `activate_effect`; il motivo del menu dei joypad è `pad_change_blocker`, quello di «Riparti» `config_blocker` *(revisione del task 20)*.

Pagina:
- id `joypad`, titolo dal profilo (`the_title_is_the_profile_one`); nessun ridisegno proprio: la scheda «Volo» non ha letture che si muovono da sole, e il ridisegno a 30 Hz mentre il joypad manda (`sent`) lo mette il task 21 con le levette;
- in alto il selettore a segmenti delle sei schede (`widgets::segmented`); sotto la scheda scelta;
- con `--sim`, in fondo, il pannello «Joypad finto» (`fakepad.rs`):
  - due dischi trascinabili per le levette;
  - i 19 pulsanti, ognuno premuto finché il mouse lo tiene;
  - «Zittisci», «Scollega», «Gemello con lo stesso GUID» e «Segnale solo ai cambiamenti»;
  - un cursore per la batteria;
  - con un collegamento a una scheda vera (non il simulatore) il pannello è spento e lo dice.

Scheda «Volo», in due colonne secondo `columns`:
- **Principale:** «Prima del volo», le 11 voci di `preflight` con `check_row`; la riga di `loss_policy`; i pulsanti «Attiva il joypad» (principale) e «Disattiva», con la guardia della fascia (`guarded_button`). Spenti, mostrano il motivo del runtime accanto: per esempio «Non si disattiva con la scheda armata». Con la scheda armata o d'armamento ignoto l'attivazione è permessa (spec, «Attivare il joypad con la scheda armata o di stato ignoto»), ma il suo effetto (Loiter se serve, il disarmo normale, le levette al centro fino a «Riprendi il comando») sta scritto sopra il pulsante prima del clic, e il clic chiede conferma («Sì, attiva», con la guardia). Dopo un intento mandato, un secondo clic sullo stesso pulsante non manda niente finché l'attivazione non cambia (al più 1 s).
- **Supporto:**
  - scelta del joypad (menu dei gamepad collegati: nome, «Bluetooth» o «USB», le prime 8 cifre del GUID); con il joypad attivato il menu è spento, con il motivo «Joypad attivato: disattiva il joypad per cambiarlo» (un cambio con la scheda armata varrebbe come un joypad perso, decisione 29);
  - stato con la pastiglia: Vivo, Muto, Fotografia vecchia, Scollegato o Assente;
  - segnale di vita in Hz;
  - batteria con la percentuale, «via cavo» o «—»;
  - prova al banco: «Superata il <data>», oppure «Da fare» (il pulsante verso la scheda «Prova al banco» lo aggiunge il task 25);
  - niente pulsanti di emergenza: RTL, Land, Loiter e «Spegni i motori» stanno nella fascia d'allarme, in tutte le pagine;
  - gli ultimi 5 comandi con l'esito: «accettato», «rifiutato: FAILED», «nessuna risposta», «sostituito», «non mandato». Un modo chiesto resta «in attesa» finché l'HEARTBEAT non lo conferma;
  - l'ultimo STATUSTEXT della scheda, così un rifiuto d'armamento mostra il testo della scheda e non uno inventato;
  - gli avvisi del supervisore.
- **Conferma del Wi-Fi del Pi** (controllo 11): un pulsante «Ho spento il risparmio energetico del Wi-Fi sul Pi (`wifi.powersave = 2`)» → `confirm_pi_wifi(&ui::today())`. Poi mostra la data e «confermato da te». Se `install()` dà `InstallUnreadable`, il motivo accanto e la conferma da rifare.
- **Configurazione che non si carica** (decisione 25): `config_error` in rosso con il suo testo, e il joypad non attivabile. Con `Unreadable`, il pulsante «Riparti dai valori predefiniti» con conferma («Il file guasto si conserva in una copia; la prova al banco va rifatta») → `reset_config`; poi mostra il percorso della copia. Con `NewerSchema` niente pulsante: il testo dice di usare la versione di G-Controller che ha scritto il file.

- [ ] **Passo 1:** test che devono fallire:
  - `tab_labels_fit_at_minimum_width`: con un `egui::Context` e `theme::install_fonts`, `widgets::segmented_width` delle schede di `Tab::ALL` (sei dal task 25) ≤ 724 − 2·`PANEL_PAD` (area di lavoro della finestra minima: 1000 − 232 − 44);
  - `columns_split`: 939 → una colonna; 940 → due, `side` 380;
  - `the_buttons_show_the_runtime_reasons`, `an_activation_with_an_effect_says_it_first_and_asks`, `the_pad_menu_is_off_while_activated`, `a_button_moved_under_the_pointer_is_not_pressed`, `enter_on_a_button_just_shown_is_discarded`, `a_double_click_sends_one_activation` *(revisione del task 20)*;
  - `today_is_iso`: `today()` ha la forma `AAAA-MM-GG` (10 caratteri, trattini al quinto e all'ottavo posto, cifre altrove);
  - `reset_button_only_for_unreadable`: `reset_offered(&ConfigError)` è vero con `Unreadable` e falso con `NewerSchema`, `Io` e `BadGuid`;
  - `reset_asks_before_acting`: il primo clic su «Riparti dai valori predefiniti» apre la conferma e non chiama niente; `reset_config` parte solo da «Riparti» della conferma; «Annulla» la chiude senza chiamare niente.
- [ ] **Passo 2:** `cargo test -p gc-app`: FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS. Poi `cargo run -p gc-app -- --sim`:
  - la scheda «Volo» mostra le 11 voci con gli esiti veri: cancello da sistemare, prova al banco da fare;
  - «Attiva il joypad» è spento, con il motivo accanto;
  - il pannello del joypad finto cambia le letture: segnale di vita, batteria, «Zittisci» → stato «Muto», «Gemello» → voce 4 in rosso;
  - controllo visivo alle tre misure e nei due temi.

  L'attivazione e la fascia «Joypad perso» si provano a schermo nel task 25, con l'attivazione per la prova al banco. Nella lista delle prove del proprietario di questa versione: «Attiva il joypad» resta spento («Prova al banco: Da fare») finché non c'è la prova al banco del task 25.
- [ ] **Passo 4b:** togli due dei tre `expect(dead_code)` messi dal task 19 in `src/pages/mod.rs` (`PageCx::pilot`, `PageCx::fake_pad`): la pagina del joypad legge `pilot` e comanda `fake_pad`. `Handoff::Edits` resta con il suo `expect` fino al task 24, che propone le modifiche. Il build e clippy senza avvisi lo confermano.
- [ ] **Passo 5:** commit `G-Controller: pagina del joypad e scheda Volo`.

### Task 21: Scheda «Levette»

**File:**
- Crea: `src/pages/joypad/sticks.rs`, e la scheda «Levette» in `ui::Tab::ALL`.

**Interfacce:**
- Consuma: `JoypadView` (task 20), `BoardModel::pwm` (task 2) e `ManualStats` (task 10).
- Produce: `pub fn echo_to_stick(pwm: u16, ch: &Channel) -> f32` = (pwm − trim)/((max − min)/2), limitato a ±1; `pub fn send_rate(prev: (Instant, u64), now: (Instant, u64)) -> f32`.

Contenuto:
- **Due cerchi di levetta:** a sinistra salita e imbardata, a destra beccheggio e rollio. In ognuno:
  - l'eco della scheda, punto pieno in testo, convertito con `echo_to_stick` (il canale 2 rovesciato: avanti in alto);
  - il valore mandato, anello `*-set`;
  - il valore letto, piccolo cerchio vuoto testo 3 con l'etichetta «letto dal joypad (diagnostica)»;
  - la zona morta della scheda in filetto forte con l'etichetta. È un rettangolo, non un cerchio *(scelta del task 21)*: ArduCopter applica `RCn_DZ` e `THR_DZ` canale per canale, quindi il tratto dove la scheda non risponde è il rettangolo con i quattro lati presi dalle prime unità vive del modello (`BoardModel::first_live`); un cerchio mostrerebbe vivi gli angoli che non lo sono.
  - la zona morta del joypad, tratteggiata e con la sua etichetta *(giro di correzione 1 del task 21)*: forma e misura dalla sagomatura del task 3 (`ShapingConfig::attitude_dead`, `climb_dead`, `yaw_dead`): cerchio sulla levetta destra con la mappa predefinita (radiale), rettangolo a sinistra e con beccheggio e rollio da levette diverse. Una frase dice che lo zero lo fa G-Controller: la zona morta della scheda non va allargata per nascondere la deriva del joypad. La scheda «Levette» non ha impostazioni: cambiarle spetta al task 22 (scheda «Curve»).
- **Grilletti LT e RT:** due barre del letto, con la nota «non mandati alla scheda».
- I punti del letto si ridisegnano solo per variazioni oltre 0,01 *(scelta della procedura)*, così il disegno sta fermo. È una soglia della sola visualizzazione.
- **Tabella dell'eco**, righe canale 1-4: «mandato» (unità MANUAL_CONTROL), «atteso» (µs da `board.pwm(sent)`, magenta), «eco» (µs da RC_CHANNELS, testo) e una pastiglia Ok o Diverso con icona e parola. Sotto: «eco della scheda, RC_CHANNELS a 5 Hz».
- **Flusso:** MANUAL_CONTROL al secondo (da `manual.sent`), buchi oltre 100 ms e buco peggiore negli ultimi 10 s.

- [ ] **Passo 1:** test che devono fallire: `echo_to_stick_maps_the_channel_travel` (1900 → 1, 1100 → −1, 1500 → 0, 2000 → 1) e `send_rate_from_counter` (50 invii in 1 s → 50).
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS. Controllo visivo con `--sim`, muovendo il joypad finto: le tre misure, i due temi, nessuna etichetta sopra un'altra.
- [ ] **Passo 5:** commit `G-Controller: levette dal vivo ed eco della scheda`.

### Task 22: Scheda «Curve»

**File:**
- Crea: `src/pages/joypad/curves.rs`, e la scheda «Curve» in `ui::Tab::ALL`.
- Modifica: `crates/gc-core/src/pilot/bench.rs`: il testo del passo 4 per un rumore oltre `REST_NOISE_MAX` (M-3 qui sotto).

**Interfacce:**
- Consuma: `ShapingConfig`, `expo`, `radial`, `axial`, `inner_from_noise` e `to_units` (task 3); `PilotHandle::save_config` (task 18).
- Produce:

```rust
pub fn curve_points(c: &Curve, blend: f32, first: (i16, i16)) -> Vec<(f32, f32)>;   // 101 punti, −1..1 → unità
pub fn capture_axis(rest: &[f32; AXES], now: &[f32; AXES]) -> Option<(PadAxis, bool)>; // asse di levetta mosso di più (≥ 0,5) e verso
pub struct Calibration;
impl Calibration { pub fn start(now: Instant) -> Self; pub fn feed(&mut self, axes: &[f32; AXES], now: Instant);
    pub fn result(&self) -> Option<[AxisCal; 4]>; pub fn inner(&self) -> Option<f32>;
    pub fn lowpass_needed(&self) -> Option<bool>      // 1,3 × rumore > 0,25 (decisione 28)
    pub fn rest_noise(&self) -> Option<f32> }         // il rumore a riposo dei 2 s fermi, per la prova al banco
// fasi: 2 s ferme (centro = media, rumore = massimo |v − media|), poi corsa (min e max) fino a «Fatto»
// rest_noise: il massimo di |v − media| sui quattro assi delle levette (non i grilletti) nei 2 s fermi,
// in unità dell'asse grezzo (−1..1, come `PadReading::axes`), senza tetto (il tetto lo applica il giudice).
// Si salva nel campo `ShapingConfig.rest_noise: Option<f32>` (già aggiunto dal task 18, `#[serde(default)]`, `None`
// senza calibrazione): lo schema resta 1, perché il campo è facoltativo e un file senza si legge con
// `None` (un file scritto senza misura è identico a prima); il campo c'è dallo schema 1 del task 18. Non entra nell'impronta (`IMPRINT_FORMAT`): non cambia nulla
// di quel che si manda alla scheda, cambia solo la soglia del passo 4.
```

Contenuto:
- **Per ogni funzione** (Beccheggio, Rollio, Salita, Imbardata):
  - asse sorgente e inversione;
  - «Assegna»: «Muovi la levetta che vuoi», annullabile con Esc o dopo `CAPTURE_TIMEOUT`;
  - il grafico della curva, con la zona morta di G-Controller in fondo `*-set-soft`, la zona morta della scheda segnata e due punti vivi, grezzo (testo 3) e sagomato (`*-set`);
  - i cursori per la zona morta interna ed esterna e per l'expo Normale e Cine.
- Ogni valore porta `calib_ui::procedure_tag`.
- Sulla salita l'expo non c'è, con la riga «Niente expo sulla salita: allargherebbe la banda morta di AltHold».
- Con `PILOT_Y_EXPO` ≠ 0 sull'imbardata: «L'expo l'applica già la scheda (PILOT_Y_EXPO …)».
- **Calibrazione guidata:** «Lascia le levette ferme 2 s», poi «Gira le levette fino in fondo, poi Fatto». Se `lowpass_needed` dà vero, la calibrazione accende `ShapingConfig.lowpass` e lo scrive: «Joypad rumoroso oltre la zona morta massima: filtro di 30 ms acceso».
- Con la scheda armata tutto è in sola lettura, con il motivo.
- Se una modifica cambia l'impronta (la mappa degli assi), prima di salvare compare la conferma «La prova al banco andrà rifatta».
- **M-3 (minore parcheggiato alla chiusura del task 8, revisione 8): un joypad troppo rumoroso per la prova al banco.** Un joypad con il rumore a riposo oltre `bench::REST_NOISE_MAX` (0,25 / 1,3 ≈ 0,19, quello per cui la calibrazione accende il passa-basso, decisione 28) non supera mai il passo 4: il giudice usa allora la soglia fissa e dice «non valido … rifai la calibrazione», ma la calibrazione rimisura lo stesso valore, ed è un ciclo senza uscita. Si dice dove nasce: con `rest_noise()` oltre `REST_NOISE_MAX` la calibrazione scrive, accanto al passa-basso, «Joypad troppo rumoroso per la prova al banco: con questo rumore il passo 4 non si supera»; e il giudice del passo 4, con un rumore salvato oltre il massimo, dice «se la calibrazione lo rimisura oltre 0,19, questo joypad non passa il passo 4» invece del solo invito a rifarla. La soglia non cambia: mai un superamento a torto.

- [ ] **Passo 1:** test che devono fallire:
  - `curve_points_cover_the_range`: il primo punto vale −1000 e l'ultimo 1000; con x = 0 il punto vale 0;
  - `capture_picks_the_largest_stick_motion`: RightY da 0 a −0,8 → `(RightY, true)`; i grilletti si ignorano; tutti sotto 0,5 → `None`;
  - `calibration_measures_center_noise_and_travel`: campioni 0,02 ± 0,03 per 2 s → centro 0,02, `inner` = `inner_from_noise(0.03)` = 0,05; corsa da −0,92 a 0,97 → min −0,92, max 0,97.
  - `noisy_pad_turns_on_the_lowpass`: rumore 0,2 → `lowpass_needed() == Some(true)`; rumore 0,1 → `Some(false)`.
  - `calibration_saves_the_rest_noise`: con i campioni 0,02 ± 0,03 sulle levette e un grilletto che si muove di 0,5, `rest_noise()` dà `Some(0.03)` (i grilletti non contano); dopo «Fatto» `ShapingConfig.rest_noise` salvato è `Some(0.03)`; un file della versione di prima si legge con `None`; l'impronta non cambia. Il task 25 lo passa alla prova al banco (`BenchSetup.rest_noise`).
  - `a_pad_too_noisy_for_the_bench_is_told_at_calibration` (M-3): rumore 0,2 → `lowpass_needed() == Some(true)` e la frase «Joypad troppo rumoroso per la prova al banco…» nella calibrazione; rumore 0,1 → nessuna frase; il giudice del passo 4 con `BenchSetup.rest_noise` = `Some(0.2)` dice «questo joypad non passa il passo 4», e con le levette ferme il passo non passa lo stesso.
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS. Controllo visivo con `--sim`, alle tre misure e nei due temi.
- [ ] **Passo 5:** commit `G-Controller: assi, zone morte ed expo del joypad`.

### Task 23: Scheda «Pulsanti» e disegno del joypad

**File:**
- Crea: `src/pages/joypad/buttons.rs` e `src/pages/joypad/drawing.rs`, e la scheda «Pulsanti» in `ui::Tab::ALL`.

**Interfacce:**
- Consuma: `validate`, `allowed`, `hold_time` e `default_map` (task 4); `Intent::DryRun`; `PilotHandle::save_config`.
- Produce:

```rust
// drawing.rs
pub fn button_label(b: PadButton, s: PadStyle) -> &'static str;
pub struct PadGeometry { pub anchors: Vec<(PadButton, Pos2)> }
pub fn draw_pad(p: &Painter, rect: Rect, t: &Tokens, pressed: u32, highlight: Option<PadButton>) -> PadGeometry;
pub enum CalloutLayout { Sides, ListBelow }
pub fn callout_layout(width: f32) -> CalloutLayout;          // Sides da 700 px
// buttons.rs
pub enum Capture { Pending, One(PadButton), Two(PadButton, PadButton), Cancelled }
pub fn capture_from_edges(edges: &[ButtonEdge], started: Instant, now: Instant) -> Capture; // due pressioni entro 300 ms = Two
pub fn diff_maps(old: &ButtonMap, new: &ButtonMap) -> Vec<String>;
```

Etichette: South «A» / «✕»; East «B» / «○»; West «X» / «□»; North «Y» / «△»; Back «Back» / «Create»; Start «Start» / «Options»; Guide «Guide» / «PS»; LeftShoulder «LB» / «L1»; RightShoulder «RB» / «R1»; LeftTrigger «LT» / «L2»; RightTrigger «RT» / «R2»; LeftStick «L3»; RightStick «R3»; Dpad «Croce su» (giù, sinistra, destra); Touchpad «Touchpad»; Misc1 «Share» / «Microfono».

Contenuto:
- **Il disegno del joypad**, in linea neutra 1,6 px, con i richiami sui due lati uniti da linee, oppure in elenco sotto. Ogni richiamo ha azione, gesto e tempo, con `calib_ui::procedure_tag`. Le luci dei pulsanti premuti sono in `*-set`. Sotto: «Ultimo gesto riconosciuto».
- **Le corone delle tenute** in corso (`progress`) riprendono l'anello di tenuta di DESIGN.md: 3 px, in `*-set` mentre si riempie.
- **L'elenco delle azioni:** tutte, più le `Aux` del profilo, ognuna con il suo gesto. Per cambiarne uno:
  - «Premi il comando», annullabile con Esc o dopo 5 s;
  - la scelta del tipo di gesto, limitata da `allowed`.
- **I problemi di `validate`** con icona e parola: rosso per quelli che bloccano il salvataggio, cioè tutti.
- **I pulsanti:**
  - «Ripristina i predefiniti» apre l'elenco di `diff_maps` e chiede conferma;
  - «Salva» è spento con i motivi;
  - «Prova a secco» (`DryRun`) si permette solo a scheda disarmata o scollegata, e lo dice.
- Con la scheda armata la scheda è in sola lettura.

- [ ] **Passo 1:** test che devono fallire:
  - `labels_for_both_styles`: South → «A» e «✕»; Back PlayStation → «Create»; LeftShoulder PlayStation → «L1»;
  - `callout_layout_threshold`: 699 → `ListBelow`, 700 → `Sides`;
  - `capture_one_two_cancelled`: una pressione → `One`; due entro 300 ms → `Two`; niente per 5 s → `Cancelled`;
  - `diff_maps_lists_changes`: Loiter da North a Touchpad → `["Modo Loiter: Y → Touchpad"]`.
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS. Controllo visivo con `--sim` alle tre misure (richiami sui lati a 1360, in elenco a 1000) e nei due temi.
- [ ] **Passo 5:** commit `G-Controller: editor dei pulsanti del joypad`.

### Task 24: Scheda «Scheda»: cancello e proposte

**File:**
- Crea: `src/pages/joypad/board.rs`, e la scheda «Scheda» in `ui::Tab::ALL`.

**Interfacce:**
- Consuma: `GateItem` (task 6), `Profile.pieces` e `recommended` (task 17), `Handoff` (task 19).
- Produce:

```rust
pub enum Kind { Safety, Procedure, ToVerify }   // dal `source` del consigliato
pub struct Proposal { pub name: String, pub current: Option<f32>, pub proposed: f32, pub kind: Kind, pub why: String }
pub fn proposals(p: &Profile, params: &dyn ParamLookup) -> Vec<Proposal>;   // parametri del pezzo «joypad», nell'ordine
pub fn preselected(p: &Proposal) -> bool;                                    // diverso e Safety
```

Contenuto:
- **Cancello:** una riga per `GateItem`, con nome, «letto», «richiesto» e pastiglia Ok o «Da sistemare».
- **Proposte:** nome, attuale, proposto (magenta), tipo («sicurezza», «scelta della procedura», «da verificare») e una casella.
- **«Porta N modifiche nei Parametri»:** mette `cx.handoff` e porta a `cx.goto = Some("parametri")`. È spento con i parametri non scaricati o con la scheda armata, e dice perché. Con questo la pagina propone `Handoff::Edits`: togli il suo `expect(dead_code)` in `src/pages/mod.rs`.
- **Note:**
  - il bit 0 di `MAV_OPTIONS` (decisione 6);
  - «Non calibrare mai la radio con il joypad»;
  - l'effetto di `RC_PROTOCOLS` = 0 sul Pi è da verificare.

- [ ] **Passo 1:** test che devono fallire, sui parametri della scheda:
  - `proposals_on_board_params`: diversi FS_GCS_ENABLE 0 → 1, FS_OPTIONS 16 → 8, RC_OPTIONS 32 → 33, FLTMODE_CH 5 → 0, PILOT_THR_BHV 0 → 1, RC_PROTOCOLS 1 → 0, ARMING_RUDDER 2 → 0, LOIT_SPEED_MS 12,5 → 5, PILOT_SPD_UP 2,5 → 1,5, PILOT_SPD_DN 0 → 1 e PILOT_TKO_ALT_M 0 → 1,5;
  - `gate_doubt_offers_reread`: una voce con `doubt` `Uncertain` ha il pulsante «Rileggi i parametri», che chiama `PilotHandle::reread_params` (con `PilotStatus::reread_params` vero); con `Writing` dice «aspetta la risposta della scheda», senza pulsante; il testo è quello di `GateItem::text` («in dubbio», mai «non letto»);
  - `gate_shows_the_identity_item`: la voce `IDENTITY_ITEM` c'è sempre, Ok con l'identità confermata, «Da sistemare» con `IDENTITY_NOT_YET`;
  - `preselection_is_only_safety`: scelti FS_GCS_ENABLE, FS_OPTIONS, RC_OPTIONS, FLTMODE_CH, PILOT_THR_BHV, RC_PROTOCOLS e ARMING_RUDDER; non scelti LOIT_SPEED_MS, PILOT_SPD_UP, PILOT_SPD_DN e PILOT_TKO_ALT_M.
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS. Poi `--sim`: porta le proposte nei Parametri, «Scrivi sulla scheda», e il cancello diventa tutto Ok dopo la rilettura. Controllo visivo alle tre misure e nei due temi.
- [ ] **Passo 5:** commit `G-Controller: cancello e proposte dei parametri del joypad`.

### Task 25: Scheda «Prova al banco»

**File:**
- Crea: `src/pages/joypad/bench.rs`, e la scheda «Prova al banco» in `ui::Tab::ALL`.
- Modifica: `src/pages/joypad/flight.rs`: accanto a «Prova al banco: Da fare» il pulsante che apre la scheda «Prova al banco» *(revisione del task 20)*. Con le sei schede conta la prova `tab_labels_fit_at_minimum_width`: va fatta girare.
- Modifica: `crates/gc-core/src/pilot/config.rs`: la prova salvata (`BenchPass` del task 7, i suoi fatti) riceve i conti dei tentativi per passo (vedi sotto).
- Modifica: `crates/gc-core/src/pilot/bench.rs` (testi e `BenchSetup`), `Docs/Joypad_Sicurezza.md` e questo piano: i minori M-1, M-2, M-4 e M-5 parcheggiati alla chiusura del task 8 (vedi sotto).

**Interfacce:**
- Consuma: `STEPS`, `StepJudge` (con `ready` e `retries`), `BenchObs`, `BenchSetup` e `can_record_pass` (task 8); `KillGesture` (task 4); `PilotStatus.timeline`, `timeline_seq`, `board`, `notices` e `record_bench_pass` (task 18); `DISARM_DELAY` dai parametri letti; gli intenti di prova (task 1); l'associazione vera di «Arma / disarma» e «Spegni i motori» dalla configurazione.
- Produce:

```rust
pub struct PassMeta { pub date: String, pub gc_version: String, pub sdl_version: String, pub board: String }
pub struct BenchIdentity { pub guid: String, pub fingerprint: u64, pub board: BoardIdentity, pub safety_revision: u32 } // revisione del task 25
pub struct BenchRun;
impl BenchRun { pub fn new(now: Instant, setup: BenchSetup, identity: BenchIdentity) -> Self; pub fn current(&self) -> Option<BenchStep>;
    pub fn check_identity(&mut self, now: &BenchIdentity, setup: &BenchSetup) -> bool; // un cambio: dal passo 1
    pub fn restart(&mut self, identity: BenchIdentity, setup: BenchSetup, why: Option<String>); // i conti restano
    pub fn feed(&mut self, seq: u64, o: &BenchObs);           // voci della cronologia, con il loro numero
    pub fn feed_focus(&mut self, at: Instant, focused: bool); // un fotogramma dell'interfaccia
    pub fn poll(&mut self) -> StepVerdict;                    // all'istante dell'ultima voce ricevuta meno PASS_LAG
    pub fn retry(&mut self); pub fn results(&self) -> Vec<(BenchStep, StepVerdict)>;
    pub fn attempts(&self) -> Vec<(BenchStep, u32 /* tentativi scartati */, u32 /* fallimenti */)>;
    pub fn pass(&self, meta: PassMeta) -> Option<PassFacts> }   // solo con 9 passi superati, con i conti dei tentativi; impronta e revisione le mette record_bench_pass
```

I fatti della prova salvata (`BenchPass` del task 7, in `pilot/config.rs`, che oggi ha `measures`) ricevono, per ogni passo, il numero dei tentativi scartati («Ripeti il passo») e dei fallimenti prima del superamento: un difetto intermittente lascia traccia. Il cambio si fa in questo task: campo nuovo nel record salvato, versione dello schema del file e lettura dei file vecchi come il task 7 la definisce. Cambia il record salvato, quindi valgono le regole del task 7 su `IMPRINT_FORMAT` (impronta della configurazione) e su `SAFETY_REVISION`: se l'impronta o la revisione cambiano, le prove salvate decadono, come deve essere.

Che cosa si conta: un **tentativo scartato** è un «Ripeti il passo» del giudice (le cause in `StepJudge::retries`); un **fallimento** è un giudice finito `Failed`, compreso il terzo tentativo di fila per la stessa causa da difetto, che il giudice non mette fra gli scartati. Nessun tentativo si conta due volte.

Contenuto:
- **Requisiti, con stato:**
  - cancello Ok e joypad vivo; il cancello chiede anche il bit 14 di `RC_OPTIONS` spento (riga del cancello del task 12b): se la scheda scrive «RC overrides cleared by pilot input» la prova fallisce con quel testo;
  - mappa di SDL del joypad presente: con la mappa vuota il requisito è rosso con la frase di `bench_blockers` («Il joypad non ha una mappa di SDL valida (il motivo è nell'avviso del lettore): la prova al banco non si potrebbe registrare») e la prova non parte, invece di scoprirlo al salvataggio;
  - `DISARM_DELAY` letto dalla scheda (passa in `BenchSetup`): senza, i passi 3, 6 e 9 non sono verificabili. La pagina non consiglia mai di metterlo a 0 (la scheda resterebbe senza disarmo automatico): con 10 s e la salita al centro i passi 3, 6 e 9 non hanno un limite dall'armamento; solo dove la scheda può dimezzare il ritardo i passi 3 e 6 si fanno subito dopo l'armamento e il passo 9 in due armamenti, come dicono le istruzioni (revisione 17);
  - il rumore a riposo della calibrazione salvata del joypad passa in `BenchSetup.rest_noise` (`None` senza calibrazione: il passo 4 usa la soglia fissa 0,06, e la pagina lo dice). La calibrazione (task 22) salva il rumore misurato (il massimo |v − media| dei quattro assi delle levette) con la configurazione del joypad;
  - nessun'altra stazione di terra collegata alla scheda durante la prova (lo dicono le istruzioni dei passi armati): un suo disarmo non si distinguerebbe da quello di G-Controller. Gli ACK indirizzati a un'altra stazione si scartano già (`addressed_to_gcs`), ma non una stazione con gli stessi numeri di G-Controller (255/190, quelli di fabbrica di Mission Planner) né un ACK in MAVLink 1, che non ha il destinatario (ri-revisione del task 25, m-6);
  - `ARMING_RUDDER` letto dalla scheda (passa in `BenchSetup`) e uguale a 0: altrimenti la prova non parte, con la frase di `ready` (non letto = non verificato);
  - la casella «Ho tolto le eliche» (`ConfirmPropsOff`);
  - «Attiva per la prova» (`Activate(Bench)`), con il motivo e l'effetto pubblicati dal runtime come per il volo (`activate_blocker` e `activate_effect` sono del volo: qui si aggiungono quelli del banco, con gli stessi controlli dell'intento);
  - la guida per AltHold (croce su) e per armare, con il gesto vero di «Arma / disarma»;
  - la guida Normale: in Cine la prova non parte e la pagina dice di passare a Normale (lo dice anche `StepJudge::ready`);
  - nessun passo parte durante uno scarico dei parametri (RC_CHANNELS rallenta a un quarto).
- **I passi 1-9**, con pastiglia di stato e il passo corrente aperto:
  - istruzioni da `instructions(&setup)`: `BenchSetup` porta il `BoardModel` di `PilotStatus.board` (centro e corsa dei canali come letti), `DISARM_DELAY` letto e i nomi dei pulsanti dell'associazione vera;
  - prima del tentativo, la frase di `StepJudge::ready` («Arma la scheda in AltHold (…): ora è disarmata…»);
  - il pulsante di prova del passo: «Prova l'armamento» (2), «Ferma l'invio» (5), «Blocca la lettura» (6), «Silenzia tutto» (7);
  - gli avvisi del supervisore (`PilotStatus.notices`), per esempio «Armamento fuori centro rifiutato: …»;
  - i dati dal vivo: modo, armamento e `system_status` dell'HEARTBEAT, ultimo STATUSTEXT, ultimo esito di comando, eco e mandato;
  - il verdetto e le misure; «Ripeti il passo» e le cause dei tentativi scartati (`retries`).
- **Cronologia:** `BenchRun` legge `PilotStatus.timeline` con il cursore `timeline_seq` e dà al giudice solo le voci nuove. Un buco (la prima voce disponibile è oltre il cursore) rende il passo corrente «non verificato: dati persi, ripeti il passo». Con un'altra pagina a schermo, o con la finestra ridotta a icona, la prova in corso non riceve niente (il fuoco del fotogramma lo legge la pagina del joypad), ma `BenchTab::watch` tiene in coda le voci nuove con il loro numero, e al ritorno la prova le riceve nell'ordine e con la loro ora prima della cronologia: una voce in ritardo uscita dalla cronologia nel frattempo rimette in dubbio il passo superato che smentisce. Il passo in corso le riceve fermo, senza contare, e si riapre dopo l'ultima (`Pause::Away`, `AWAY_RUN`): il pilota lo rifà davanti alla pagina. eframe chiama `App::logic` (e lì `watch`) prima di ogni `App::ui`, quindi con la pagina a schermo `watch` mette in coda le voci di un giro e il disegno che segue le dà al giudice come la cronologia. L'uscita la segna un segno che il disegno della pagina alza (`BenchTab::advance`, sia dalla scheda «Prova al banco» sia da `follow` con un'altra scheda del joypad davanti) e `watch` consuma: un `watch` che non lo trova (nessun disegno dal `watch` di prima: un'altra pagina, la finestra ridotta a icona, un giro di sola logica di eframe dopo 250 ms di disegno mancato) ferma il passo in corso per `Pause::Away` in quell'istante, e al ritorno il passo si rifà anche con la coda vuota. Su Windows la finestra coperta non è un'uscita: winit 0.30 non segnala l'occlusione (`WindowEvent::Occluded`, «Windows: Unsupported») ed eframe la disegna; il passo 8 si fa così *(ri-revisione 7 del task 25, n7-1: la regola «coda non vuota = pagina non a schermo» del giro 7 riapriva il passo a quasi ogni fotogramma con la pagina davanti)*. Il verdetto di un passo riguarda tutte le voci del passo, e il verdetto si guarda dopo ogni istante, quindi dare al giudice una coda di n voci in un fotogramma costa come n²: 5 min di levette mosse (Shaped, Sent e Raw a 50 Hz, eco a 5 Hz, HEARTBEAT a 1 Hz: circa 47 000 voci) erano 18 s di interfaccia ferma nella build di rilascio, il passo fermo le legge in 5 ms *(nota della ri-revisione 6 del task 25)*. Una coda che copre più di `BACKLOG_SPAN` (5 min) si butta e al ritorno la prova ricomincia dal passo 1, perché una voce buttata poteva smentire un passo superato *(ri-revisione 4 del task 25, n4-1)*; la cronologia riprende allora dalla sua prima voce, così le voci buttate non sono un buco del passo 1: la pagina dice perché è ricominciata, non «dati persi», e il passo 1 non conta un tentativo scartato che il pilota non ha fatto *(ri-revisione 5, n5-1)*. `BenchRun::restart_after_gap` riporta la prova al passo 1 fermo per `Pause::Gap`: la cronologia di adesso arriva con il passo fermo, senza contare (HEARTBEAT, levette, eco tengono lo stato dopo il buco), e il giudice si apre dopo la sua ultima voce, come «Ripeti il passo»: aperto prima del buco, il primo giro completo del pilota finirebbe in «Fallito» per un buco di HEARTBEAT di minuti *(ri-revisione 6, n6-1)*. Con la cronologia vuota al ritorno il fermo resta finché non arriva una voce oltre il buco (`BenchRun::resume` di `Pause::Gap` non lo chiude prima) *(ri-revisione 7, n7-2)*. **Regola dei fermi** *(giro 9, ri-revisione 8, n8-2 e n8-3)*: l'uscita dalla pagina, la coda buttata e l'attesa della prima voce, lo scarico dei parametri, l'attivazione persa e «Ripeti il passo» passano tutti per la stessa strada. `BenchRun::pause(causa, parole)` ferma il passo: il giudice riceve prima tutte le voci già arrivate, senza guardare il superamento, poi i suoi conti si fissano all'istante `BenchRun::clock` letto prima di dargliele (`PASS_LAG` prima dell'ultima voce ricevuta, come nel giudizio di ogni giro), con il tentativo cominciato e non ancora giudicato a quell'istante che vale come scartato *(giro 10, ri-revisione 9, n9-2: prima i conti si fissavano senza le voci degli ultimi `PASS_LAG`, e un tentativo interrotto da un fermo spariva dai conti salvati; giro 11, ri-revisione 10, n10-1: i conti fissati all'ultima voce davano per fallita una scadenza degli ultimi `PASS_LAG` rispettata da una voce ancora in viaggio, e un PC lento visto fra quelle voci li fissa allo stesso istante)*; durante il fermo le voci valgono per il cursore, lo stato e le voci in ritardo, ma il giudice non le riceve e non giudica; `BenchRun::resume(causa, parole)` toglie la causa e, finite tutte e senza un fermo contato, apre un giudice nuovo dopo l'ultima voce ricevuta. «Ripeti il passo», «Ricomincia», un superamento smentito e un cambio dei parametri fissano i conti allo stesso modo (`halt`: le voci al giudice, poi i conti) e «Ripeti il passo» riapre subito se nessuna causa tiene fermo il passo. Così nessuna scadenza (silenzio degli HEARTBEAT, failsafe «entro …») guarda il tempo passato fermo, un fermo non aggiunge mai fallimenti né tentativi non cominciati (un tentativo cominciato e interrotto è un tentativo vero, scartato), e la causa è un valore (`Pause`), mai il testo del fermo: con il testo, un'altra pausa durante l'attesa della prima voce faceva ricominciare la prova a ogni fotogramma (n8-3). Le strade di prima (`catch_up`, `reopen` dopo `pause`, `restart_after_gap` richiamato) giudicavano il giudice vecchio all'istante della ripresa e contavano fallimenti mai avvenuti, salvati con la prova (n8-2). Con una prova in corso e il joypad attivato per la prova la pagina del joypad trattiene all'armamento (`Page::holds_on_arm`, avviso `ARM_HELD` sopra la pagina): l'apertura della schermata di volo farebbe uscire dalla pagina a ogni passo armato *(n8-1)*. L'attivazione la legge `BenchTab::watch` a ogni giro, anche fuori dalla pagina: con il joypad attivato per il volo una prova lasciata a metà (che resta «in corso» per tutta la sessione) non trattiene l'armamento di un volo vero *(ri-revisione 9, n9-1)*.
- **Tempo:** `poll` giudica all'istante dell'ultima voce della cronologia ricevuta meno `PASS_LAG` (vedi «Al primo `Passed`»), mai con l'orologio dell'interfaccia: un `Failed` per una scadenza si fissa solo quando le voci ricevute hanno superato quella scadenza.
- **Giudici nuovi** (apertura del passo, «Ripeti il passo»): ricevono per primi, in ordine di tempo, gli HEARTBEAT dall'ultimo disarmato in poi (il giudice ne ricava l'istante dell'armamento) e l'ultima voce di `Health`, `Shaped`, `Raw`, `Focus` e `Drive` che `BenchRun` tiene. Senza l'ultima `Raw` un pilota che tiene ferme le levette dall'apertura non avrebbe la prova del passo 4 (il lettore registra `Raw` solo ai cambi). Per i passi 5, 6 e 7 l'istante del comando è il `Trigger` della cronologia, non l'ora del clic.
- **Tentativi:** `BenchRun` tiene, per passo, i tentativi scartati (dal giudice, `retries`) e i fallimenti (un giudice nuovo dopo un `Failed`); vanno nei fatti della prova salvata.
- **«RC overrides cleared by pilot input»** vale per tutta la prova, non per un passo: `BenchRun` lo tiene e lo dà a ogni giudice nuovo.
- **Al primo `Passed`** il verdetto si ferma e il giudice non riceve più niente. Le voci di un giro hanno istanti mescolati e una può arrivare un giro dopo: il giudice le riceve in ordine dei loro istanti e solo fino a `PASS_LAG` (170 ms) prima dell'ultima ricevuta, e giudica a quell'istante, solo dopo tutte le voci di un istante (m-1 della ri-revisione); così un «superato» si fissa solo dopo le voci che potevano smentirlo *(revisione del task 25, I-1)*. `PASS_LAG` è il ritardo normale di un messaggio della scheda: `link::PUBLISH_TICK` (50 ms, il giro con cui il collegamento pubblica lo stato del veicolo) più `SEND_PERIOD` × (`BENCH_LATE_TICKS_MAX` + 1) (120 ms), in tutto 170 ms; l'età massima della lettura del joypad (`SNAPSHOT_MAX_AGE`, 100 ms) sta sotto. La coda del collegamento non ha limite: una voce con l'istante non dopo quello già giudicato ferma il passo corrente come «non verificato» (`LATE_ENTRY`), o, se è prima di un superamento già fissato, rifà da quel passo; il fermo conta fra i tentativi scartati. Se la prova era già salvata, la pagina la toglie subito dal file (`PilotHandle::withdraw_bench_pass`, solo la prova del joypad e dell'impronta provati) e dice perché non vale *(ri-revisione 2 del task 25, n-1)*. Il controllo gira a ogni giro con qualunque pagina a schermo e con la finestra ridotta a icona (`GcApp::logic` → `Joypad::poll` → `BenchTab::watch`); prima di toccare il file il runtime segna la coppia GUID e impronta come smentita e da quel giro non fa valere la prova, anche con il file che non si scrive o cambiato da fuori («Volo» dice `BENCH_WITHDRAWN`), finché G-Controller resta aperto o finché un salvataggio riuscito della stessa coppia non toglie il segno *(ri-revisione 3, n3-1 e n3-3)*. Se il file non si scrive, il segno dice che il file la tiene ancora e «Volo» dice che al prossimo avvio potrebbe valere di nuovo (`BENCH_WITHDRAWN_IN_FILE`; «potrebbe» perché l'errore può venire anche dalla lettura del file); la pagina ritenta la rimozione ogni `WITHDRAW_RETRY` (5 s) finché non riesce, e smette se intanto si salva una prova nuova della stessa coppia *(ri-revisione 4, n4-3)*. Un giudice nuovo («Ripeti», riapertura) si apre all'ultima voce ricevuta e la soglia riparte da quello che giudica lui *(ri-revisione del task 25, R-1)*.
- **Passo fermo e pulsante di prova** *(revisione del task 25, I-2, M-c)*: durante uno scarico dei parametri, con il passo fermo (dati persi, PC lento, joypad non più attivato per la prova) e senza la casella delle eliche il pulsante di prova è spento con il motivo; «Ripeti il passo» è spento durante lo scarico. Un «Ripeti» del pilota a tentativo cominciato (comando di prova mandato o scheda armata nel passo) vale come tentativo scartato (M-b).
- **Parametri durante un passo:** `BenchSetup` è una fotografia all'apertura del passo. Se durante un passo arriva un `PARAM_VALUE` di `DISARM_DELAY`, `ARMING_RUDDER` o dei canali RC1-4, la pagina riapre il giudice con i valori nuovi («Ripeti il passo: parametri della scheda cambiati»): il passo ricomincia.
- **Il fuoco della finestra** (`ui.ctx().input(|i| i.focused)`) entra con `feed_focus` a ogni fotogramma, con l'ora del fotogramma: al passo 8 un'eco vale solo se il primo fotogramma alla sua ora o dopo dice ancora «secondo piano», e il giudice rimette le voci in ordine dei loro istanti, quindi l'ordine d'arrivo non conta. La pagina chiede il ridisegno anche senza fuoco per tutta la prova; ridotta a icona i fotogrammi si fermano e il passo 8 non si chiude (le istruzioni lo dicono). Il lavoro di ogni giro delle pagine invece non si ferma: eframe 0.37 a finestra ridotta a icona chiama solo `App::logic` (`update_logic_only`, al più ogni 100 ms e solo se qualcuno lo chiede), e `GcApp::logic` chiama lì `Page::poll` di tutte le pagine e chiede il giro dopo (`REFRESH`, senza disegno) finché una pagina ha lavoro (`Page::busy_while_hidden`: per il joypad una prova, in corso o finita, o una rimozione da ritentare). Così coda delle voci, controllo della prova finita e tentativi di rimozione vanno avanti anche a icona *(ri-revisione 5 del task 25, n5-2)*. Anche la guardia della chiusura con il flusso attivo e la scheda armata (`close.follow`) sta in `GcApp::logic`: a icona eframe chiude se `logic` non annulla la richiesta, quindi lì si annulla e, a finestra nascosta, la finestra torna davanti (`Minimized(false)`, `Focus`) con la domanda; a finestra visibile solo l'annullamento, come prima *(ri-revisione 6, n6-2)*.
- **`DISARM_DELAY`:** i passi armati si fanno con la salita al centro, e subito dopo l'armamento solo dove la scheda può dimezzare il ritardo (revisione 17); se la scheda si disarma da sola, o poteva farlo vicino all'evento che conta, il giudice dice «Ripeti il passo» con la causa, e la pagina lo mostra così.
- **Alla fine, «Salva la prova superata».** I dati della prova vengono dallo stato: versione di G-Controller da `CARGO_PKG_VERSION`; versione SDL da `gc_pad::linked_version`, oppure «finto» con `--sim`; scheda come «MAV_SYSID 1 · ArduCopter» con la versione che la scheda dichiara (oggi V4.8.0-dev); tentativi scartati e fallimenti per passo. `PassMeta.date` è `ui::today()` (`AAAA-MM-GG`). Poi `record_bench_pass`, che prende la configurazione e la mappa di SDL del joypad in uso dallo stato del runtime: la pagina non calcola l'impronta.
  - Ogni `Err` di `record_bench_pass` (SITL, `Armed`, `NoSdlMapping`, `Invalid`, `Io`…) si mostra con il suo testo, e la prova non risulta salvata.
  - **Passi salvati uno per uno** *(09/12/2026, 0.4.2)*. Ogni passo superato resta salvato anche chiudendo G-Controller: a ogni cambio dei passi superati (un passo superato, un passo tornato in dubbio per una voce in ritardo, la prova ricominciata) la pagina chiama `record_bench_steps`, che li scrive nel file del joypad (`steps`, schema 3) con l'impronta e `SAFETY_REVISION`, alle stesse regole di `record_bench_pass` ma anche a scheda armata (non cambia niente di quello che il runtime applica). «Inizia la prova» li riprende (`bench_steps`, `BenchRun::restore`) solo con lo stesso joypad, la stessa impronta e la stessa revisione, e dice «Ripresi N passi già superati con questo joypad e questa configurazione»; la prova parte dal primo passo non superato e alla fine si salva intera con le misure dei passi ripresi. «Ricomincia dal passo 1» li toglie; la prova intera salvata li sostituisce. Con il joypad finto o il simulatore non si riprendono e non si salvano. Se il file non si scrive la pagina lo dice e ritenta ogni 5 s.
  - **Correzioni dalla prova al banco vera** *(09/12/2026, 0.4.3)*. La risposta ai comandi (`BenchObs::Ack`) ha l'ora del suo arrivo (`CommandRecord::answered_at`), come gli HEARTBEAT: segnata al giro, sembrava arrivata dopo l'HEARTBEAT disarmato e i passi 3 e 6 erano scartati come «risposta ripetuta». Al banco, con la scheda armata o d'armamento ignoto, il runtime non manda mai salita oltre il centro (`no_climb`): un tocco della levetta in AltHold faceva decollare la scheda, che senza spinta restava «in volo» e rifiutava il disarmo normale. Un passo fermo (PC lento, dati persi) mostra solo il perché e «Ripeti», non lo stato vecchio del giudice. Nessun passo superato non svuota più il file da solo: solo «Ricomincia dal passo 1» toglie i passi salvati, e dopo i dati persi la prova riprende quelli del file. Dopo la prima fase del passo 9 il testo dice di disarmare, riarmare e fare subito la seconda. Le combinazioni si scrivono «− e + insieme».
  - Con `--sim` (joypad finto o collegamento al simulatore) la prova non si salva, nemmeno in memoria: `record_bench_pass` la rifiuta sempre (`FAKE_PAD_PASS`, `SIMULATOR_PASS`). La pagina lo dice fra i requisiti prima di cominciare («Joypad finto o simulatore: la prova si può fare ma non si salva», con icona e parole) e «Salva la prova superata» è spento con lo stesso testo *(revisione del task 25)*.
  - **La prova vale per quello che ha provato** *(revisione del task 25, C-1)*: all'avvio si fissano GUID del joypad, impronta della configurazione e della mappa di SDL, identità della scheda e `SAFETY_REVISION` (`BenchIdentity`, da `PilotHandle::bench_identity`). Un cambio di uno qualunque a metà prova o a prova finita la fa ricominciare dal passo 1, detto a parole; `record_bench_pass(facts, &fissati)` rifiuta se adesso non coincidono (`BENCH_CHANGED`). «Ricomincia dal passo 1» chiede conferma e tiene i conti dei tentativi.
- **Minori parcheggiati alla chiusura del task 8** (revisione 8, `task-8-review-8.md`):
  - **M-1 — `DISARM_DELAY` di 6 e 7 s nei documenti.** Il commento di modulo di `pilot/bench.rs`, la riga `DISARM_DELAY` delle regole del giudice (task 8) e la spec dicono «non si può fare in un armamento (5 s e meno)» e «fase favorevole (8 e 9 s)». Il codice dà «non si può fare» anche con 6 e 7 s ai passi 3 e 6, e «fase favorevole» con 6 e 7 s al passo 9; la spec («con 8-9 s dicono che si supera solo in una fase favorevole») non distingue il passo 9, che con 8 e 9 s ha il numero 1,5 s. I tre testi dicono quello che dà il codice, passo per passo.
  - **M-2 — niente invito a un passo che non si può fare.** Nel caso «non si può fare» l'istruzione dice «Appena armata porta il rollio in fondo; dopo 1,5 s: con DISARM_DELAY 5 s letto il passo non si può fare in un armamento…» e `cause` «fai la prova subito dopo aver armato: con DISARM_DELAY 5 s letto il passo non si può fare…»: un ordine seguito dalla sua impossibilità. In quel caso il testo dice solo che il passo non si può fare, senza la frase d'invito.
  - **M-4 — «sotto la zona morta» solo quando lo è.** Le frasi del ramo `Shaped` («un movimento (rumore a riposo misurato …, sotto la zona morta)» e l'ipotesi «non è adatto») suppongono la zona morta interna della calibrazione (1,3 × rumore); se il cursore del task 22 la abbassa sotto il rumore, un cambio delle levette mandate può essere rumore. `BenchSetup` riceve dalla pagina la zona morta interna configurata, e i testi dicono «sotto la zona morta», e l'ipotesi «non è adatto», solo quando il rumore lo è.
  - **M-5 — il consiglio della calibrazione una volta sola.** Nel ramo grezzo, con il rumore non calibrato o non valido, il consiglio compare due volte («…; joypad non calibrato: calibralo): … calibra il joypad»; «…: rifai la calibrazione): … rifai la calibrazione del joypad»). Se ne tiene uno.

- **Dal task 18 (N-6, N-7):** il giudice dei passi 5, 7 e 9 conta il gesto del pilota solo prima del primo `CommandSent` del disarmo (non prima della risposta), e allarga `DISARM_ANSWER_WINDOW` della somma dei `missed` delle `LateTick` fra il comando e l'HEARTBEAT disarmato più la finestra; la riga del task 8 che li dice limiti scritti si toglie. Una prova durante la quale il thread del pilota salta in tutto più di `BENCH_LATE_TICKS_MAX` giri (scelta della procedura: 5, cioè 100 ms) non si registra: il passo corrente diventa «Ripeti: il PC ha rallentato il thread del pilota (… giri saltati)».
- [ ] **Passo 1:** test che devono fallire:
  - `judge_counts_the_gesture_only_before_the_first_send` (N-6): «Arma / disarma» dopo il primo `CommandSent` di un disarmo con la prima risposta persa non è causa del pilota;
  - `judge_widens_the_disarm_window_by_the_missed_ticks` (N-7): un `NoAck` a d + 1,25 s con `LateTick { missed: 3 }` fra il comando e l'HEARTBEAT disarmato resta nella finestra;
  - `a_run_with_late_ticks_is_repeated`: `LateTick` per 6 giri saltati durante un passo → «Ripeti» con il numero; 5 → nessun effetto;
  - `run_advances_only_on_pass`;
  - `pass_needs_all_nine`: con 8 passi `pass()` dà `None`, con 9 dei `PassFacts` con le misure dei nove passi e i conti dei tentativi (revisione e impronta le mette `record_bench_pass`);
  - `focus_feeds_the_judge`, anche con voci arrivate in ritardo e in disordine: stesso verdetto;
  - `empty_mapping_blocks_the_run`: con la frase della mappa vuota in `bench_blockers`, il requisito della mappa è rosso con quella frase e «Attiva per la prova» resta spento;
  - `save_shows_every_error`: un `Err(NoSdlMapping)` e un `Err(Invalid)` di `record_bench_pass` si mostrano con il loro testo;
  - `poll_uses_the_timeline_clock`: un'eco registrata un giro dopo la sua scadenza non dà un falso «fallito»;
  - `timeline_gap_is_not_verified`: un buco nel cursore rende il passo «non verificato»;
  - `new_judge_gets_the_last_state`: un giudice nuovo riceve gli HEARTBEAT dall'ultimo disarmato e l'ultima voce di `Health`, `Shaped`, `Raw`, `Focus` e `Drive`, in ordine di tempo; con le levette ferme dall'apertura (nessuna `Raw` dopo) il passo 4 passa, anche dopo un «Ripeti»;
  - `bench_setup_carries_the_measured_rest_noise`: con una calibrazione salvata di rumore 0,08 `BenchSetup.rest_noise` = `Some(0.08)` e il passo 4 accetta campioni ± 0,08; senza calibrazione `None`;
  - `param_change_reopens_the_judge`: un `PARAM_VALUE` di `DISARM_DELAY` (o di `ARMING_RUDDER`, o di un canale RC1-4) durante un passo riapre il giudice con il `BenchSetup` nuovo e la pagina dice «Ripeti il passo: parametri della scheda cambiati»;
  - `overrides_cleared_survives_a_new_judge`;
  - `attempts_are_counted`: un «Ripeti» e un `Failed` prima del superamento finiscono nei conti, e il terzo «Ripeti» di fila per una causa da difetto è un fallimento solo (non anche uno scartato);
  - `pass_records_the_attempt_counts`: la prova salvata in `config.rs` porta i conti, e un file della versione di prima si legge;
  - `passed_stops_feeding`: dopo `Passed` le voci nuove non cambiano il verdetto;
  - `disarm_delay_texts_at_6_and_7_s` (M-1): le istruzioni e `cause` con `DISARM_DELAY` 5, 6, 7, 8 e 9 s: ai passi 3 e 6 «non si può fare» fino a 7 s e «fase favorevole» con 8 e 9 s; al passo 9 «non si può fare» con 5 s, «fase favorevole» con 6 e 7 s e il numero 1,5 s con 8 e 9 s;
  - `an_impossible_step_has_no_invitation` (M-2): con `DISARM_DELAY` 5 s le istruzioni dei passi 3, 6 e 9 e `cause` dicono che il passo non si può fare in un armamento e non contengono «Appena armata» né «fai la prova subito dopo aver armato»;
  - `dead_zone_words_follow_the_configured_dead_zone` (M-4): con la zona morta interna di `BenchSetup` sopra il rumore il ramo `Shaped` dice «sotto la zona morta»; abbassata sotto il rumore non lo dice e non dà l'ipotesi «non è adatto»;
  - `calibration_advice_appears_once` (M-5): nel ramo grezzo, con il rumore non calibrato e con quello non valido, il consiglio di calibrare compare una volta sola nel testo.
- [ ] **Passo 2:** FAIL.
- [ ] **Passo 3:** implementa.
- [ ] **Passo 4:** workspace, clippy, fmt: PASS. Poi `--sim`:
  - i nove passi con il joypad finto («Scollega» o «Zittisci» per 3 con il rollio tenuto, «Zittisci» per 4 a scheda disarmata e levette ferme: «Scollega» al passo 4 dà «scollegato» e il passo fallisce, come deve);
  - al passo 3 compaiono, in ogni pagina, la fascia «Joypad perso» con il conto alla rovescia e il suono;
  - fra i requisiti, prima di cominciare, «Joypad finto o simulatore: la prova si può fare ma non si salva»; alla fine «Salva la prova superata» è spento con lo stesso testo, e «Attiva il joypad» (Flight) resta bloccato (la prova vera si fa al banco con il joypad vero e la scheda vera);
  - controllo visivo alle tre misure e nei due temi, anche della fascia.
- [ ] **Passo 5:** commit `G-Controller: prova al banco guidata del joypad`.

### Task 26: Documenti

**File:**
- Modifica: `G-Controller/DESIGN.md`, `G-Controller/PRODUCT.md`, `G-Controller/Docs/Analisi_G-Controller.md` e `G-Controller/Docs/Joypad_Sicurezza.md`.

- [ ] **Passo 1:** `DESIGN.md`, sezione «Components»: pagina del joypad (sei schede, colonne da 940 px); levette dal vivo (eco, mandato, letto, zona morta della scheda); tabella dell'eco con l'atteso in magenta; curva con i punti vivi; disegno del joypad con richiami e luci; corona dei gesti (l'anello di tenuta); fascia d'allarme (toni, testi, pulsanti con conferma); prova al banco; pannello «Joypad finto». Misure e colori come costruiti.
- [ ] **Passo 2:** `PRODUCT.md`: «radio e modi di volo» diventa «joypad e modi di volo», e la frase «Il pezzo della radio è previsto come «Joypad e modi di volo»» si toglie; in «Operating Context», il joypad Bluetooth letto con SDL3.
- [ ] **Passo 3:** `Analisi_G-Controller.md`:
  - §2.1, riga «Joypad (ex radio)»: MANUAL_CONTROL in uscita a 50 Hz, RC_CHANNELS in ritorno, COMMAND_LONG di modo, armamento e funzioni ausiliarie; niente scrittura di `RCn_MIN/MAX/TRIM`;
  - §4, pezzo 4: i parametri del pezzo e il titolo «Joypad e modi di volo» al posto di «Radio e modi di volo (previsto «Joypad e modi di volo»)», e nel testo sopra la tabella il rimando a questo piano diventa al passato;
  - §9: il punto aperto sul joypad rimanda a questo piano e al task 27.
- [ ] **Passo 4:** `Joypad_Sicurezza.md`: nuova sezione «Decisioni del piano di sviluppo», con le decisioni 1-29 in forma breve e il collegamento a [Piano_Joypad.md](Piano_Joypad.md). Fra le scelte della procedura, i limiti della calibrazione del task 7 (`CAL_MIN_TRAVEL` 0,5 e `CAL_CENTER_MAX` 0,25), già scritti nella tabella della catena delle levette. Il controllo 11 dice «SDL3.dll della versione attesa (3.4.20); file delle mappe dell'utente facoltativo». Nella sezione «Conseguenze sul codice esistente» le voci di `checks.rs` e del profilo (righe sul pezzo «radio») diventano al passato: le ha fatte il task 17. Insieme, `Analisi_G-Controller.md` §4 (Passo 3) e `PRODUCT.md` (Passo 2) perdono ogni «Radio e modi di volo».
- [ ] **Passo 5:** rileggi i quattro documenti contro il codice: nessun nome, numero o file che non esiste. La regola del pulsante muto fino al rilascio (`Joypad_Sicurezza.md`, «Gesti e classi di rischio», scritta nel task 23) resta uguale a `GestureEngine::muted`.
- [ ] **Passo 6:** commit `G-Controller: documenti del joypad aggiornati`.

### Task 27: Verifiche dell'utente al PC, al banco e in SITL

Queste verifiche le fa l'utente. L'agente prepara l'elenco, aiuta a leggere i dati e scrive gli esiti nella tabella «Da verificare» di `Joypad_Sicurezza.md`, con una colonna «Esito» e la data. Se una misura chiede di cambiare una costante della procedura (per esempio i 150 ms), il cambio è un task a sé, con `SAFETY_REVISION` + 1.

**File:**
- Modifica: `G-Controller/Docs/Joypad_Sicurezza.md`.

- [ ] **Passo 1:** **PC, SDL3 fuori dal thread principale.** `cargo build --release -p gc-app` e avvio di `target\release\gc-app.exe`. Con eframe sul thread principale, il lettore «gc-pad-read» vede collegamento e scollegamento di ogni joypad, e i dati arrivano con la finestra in secondo piano e ridotta a icona (`SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS`). Se non li vede, ci si ferma: la strada indicata dalla spec (SDL sul thread principale) è un piano a sé.
- [ ] **Passo 2:** **Segnale di vita per modello** (DualSense, Xbox, 8BitDo, via Bluetooth): Hz del segnale con le levette ferme (scheda «Volo»), e se il modello può volare. Poi il tempo fra spegnimento, o uscita di portata, e «Joypad perso»; batteria (percentuale o «—») e vibrazione; rumore a riposo (calibrazione della scheda «Curve»).
- [ ] **Passo 2b:** **Mappa di SDL** (task 17b, decisione 9): scrive nella tabella «Da verificare» l'esito del cancello «Verifica della mappa SDL (utente)» e lo ripete al banco per ogni joypad che si vuole usare, con `cargo run -p gc-pad --example mapping`: la mappa non è vuota ed è identica fra due avvii, dopo uno scollegamento e ricollegamento sullo stesso bus, e avviando senza il joypad e poi collegandolo (con e senza il `gamecontrollerdb.txt` dell'utente, se lo si usa). Se le stringhe differiscono si segue il cancello: si corregge il caricamento delle mappe, non l'impronta. Senza questo passo superato il task 27 non si chiude.
- [ ] **Passo 3:** **Effetti collaterali:** gli effetti di `SDL_HINT_JOYSTICK_ENHANCED_REPORTS` sugli altri programmi, da scrivere nelle istruzioni; il risparmio energetico della scheda Wi-Fi del PC.
- [ ] **Passo 4:** **SITL** ArduCopter 4.7.3, con i parametri del cancello e le proposte:
  - in volo, joypad spento → Loiter → RTL a 5 s;
  - GPS simulato spento → AltHold → Land;
  - ripresa con A tenuto 1 s e rampa;
  - Wi-Fi perso (G-Controller chiuso) → failsafe radio a circa 1 s → RTL; failsafe GCS a 5 s senza cambio di modo.

  La prova guidata non salva l'esito con la SITL (decisione 17).
- [ ] **Passo 5:** **Banco, senza eliche:** la prova guidata completa, con ogni joypad che si vuole usare; l'esito si salva. Poi, una volta sola, G-Controller chiuso davvero e il Wi-Fi del PC staccato: alla riapertura la scheda è disarmata e il failsafe sta nel registro di bordo (decisione 8).
- [ ] **Passo 6:** **Scheda:**
  - l'eco di RC_CHANNELS con gli override, compreso il `chancount`;
  - l'effetto di `RC_PROTOCOLS` = 0 sul Pi: con la ricevente assente il driver di ingresso radio del Pi non segnala ingressi e non disturba gli override (nessun «RC overrides cleared», RC_CHANNELS uguale all'uscita), con la scheda letta dopo un riavvio;
  - `MAV_GCS_SYSID_HI` letto dalla scheda: 0, e con 0 (non sopra `MAV_GCS_SYSID`) la scheda accetta il controllo manuale solo dal sysid 255 (`GCS::sysid_is_gcs` su master/4.8.0-dev): si prova mandando MANUAL_CONTROL da un altro sysid con lo script del banco (sysid 250), che la scheda deve ignorare (RC_CHANNELS non cambia);
  - **la via d'uscita dai consigliati «da verificare».** Per ogni consigliato verificato con esito buono, l'agente che scrive gli esiti toglie da `profile/seacontroller.toml` la riga `verify = true` della sua voce `[[recommended]]` e « · da verificare» in fondo alla sua `source`, poi aggiorna la lista dei segnati in `recommended_values_match_the_spec` (`crates/gc-core/tests/checks.rs`) e il caso più lungo di `piece_cases` (`pages/panoramica.rs`), con `cargo test`. Finché `MAV_GCS_SYSID_HI` o `RC_PROTOCOLS` portano il segno, il pezzo 4 resta «Parziale»; tolti tutti e due, con il cancello, la prova al banco e l'eco a posto, diventa «Fatto». `MAV_GCS_SYSID` e `FS_THR_VALUE` (segnati anche loro) li giudica il cancello: il segno si toglie con le loro righe della tabella;
  - la risposta di `DO_AUX_FUNCTION` per una funzione che Copter non ha;
  - `ATC_INPUT_TC` e `PILOT_Y_EXPO` letti dalla 4.7.3;
  - il tempo dal ritorno del Wi-Fi (scheda di nuovo visibile) alla conferma dell'identità (`identity_confirmed`), cinque volte, contro `KILL_RESEND_MAX_AGE` (5 s): se si avvicina, il rinvio dell'arresto non partirebbe mai e la scelta dei 5 s va rivista;
  - il risparmio energetico del Wi-Fi del Pi spento (`wifi.powersave = 2`), poi «Ho spento…» nella scheda «Volo».
- [ ] **Passo 7:** **MSI:** installazione in una cartella di prova, con `SDL3.dll` e `LICENSE-SDL3.txt` accanto a `gc-app.exe`; il joypad funziona dall'installazione; disinstallazione pulita.
- [ ] **Passo 8:** commit `G-Controller: esiti delle verifiche del joypad`.

---

## Dopo questo piano

Il volo vero si apre solo dopo il task 27, con un joypad la cui prova al banco è salvata. La schermata di volo (HUD, mappa, strumenti) resta nel suo piano. Quando arriverà, la fascia d'allarme e i pulsanti d'emergenza di questo piano ci vanno sopra così come sono.
