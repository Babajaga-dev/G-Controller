# G-Controller, schermata di volo: piano di sviluppo

> **Registro dello sviluppo.** Questo piano è stato eseguito e resta come registro: il codice cita le sue decisioni e i suoi task, e le caselle dei passi non sono state spuntate. Il software com'è oggi (0.4.8) è descritto in [Analisi_G-Controller.md](Analisi_G-Controller.md), [PRODUCT.md](../PRODUCT.md), [DESIGN.md](../DESIGN.md) e nelle specifiche dei pezzi; le prove ancora da fare sulla scheda sono nelle liste `Verifica_*.md`.

> **Per chi esegue il piano (agente):** SOTTO-SKILL RICHIESTA: superpowers:subagent-driven-development (consigliata) oppure superpowers:executing-plans, un task alla volta. I passi usano le caselle (`- [ ]`) per tenere il conto.

**Obiettivo:** costruire la «Schermata di volo»: mappa a sinistra, HUD con l'orizzonte artificiale a destra e, sotto, sei strumenti in stile avionico. Sta sempre nel gruppo «Scheda» del binario, raggiungibile collegati o no, armati o no, e si apre anche da sola quando la scheda si arma; stringe il binario a icone, non manda niente al drone e non mostra mai come attuale un dato fermo, scaduto o non garantito.

**Stato (03/12/2026):** i task 1-17 sono fatti (la schermata di volo ha mappa, HUD, sei strumenti, fascia degli avvisi, divisori, preferenze, volo finto, chiave e cache nelle Impostazioni); il task 18 sono i documenti; restano il task 19, la verifica del proprietario (`Docs/Verifica_volo.md`), e dal task 20 in poi, che aspettano il segno di `alt_error` e l'esito dell'addestramento. Le caselle dei task 1-17 sono spuntate; dove un passo aveva una parte da guardare a occhio con `--sim`, la parte è nella verifica.

**Emendamento del proprietario (01/12/2026):** «a sinistra nel menu scheda metti sempre la voce volo con le parti che stai sviluppando (sempre accessibile)» e «indipendentemente che sia armabile o no quella schermata la voglio vedere sempre con lo stato del mezzo al momento in cui ci entro». Quindi: la voce è nel gruppo «Scheda» dopo «Messaggi» (non in un gruppo «Volo»); la pagina c'è dal primo task (11a, con il 10) e cresce una parte alla volta: ognuna delle tre parti mostra la parte vera o, finché il suo task non è unito, un riquadro «In sviluppo» che dice che cosa arriverà, senza valori; una riga di stato dice già dal primo task, dal vivo, collegamento, modo, armamento, tensione e GPS; niente aspetta l'armamento (spec §2.1, §2.6, §2.7). Dal task 16 le tre parti sono tutte vere e nessun riquadro «In sviluppo» è rimasto. L'apertura all'armamento resta, nel task 11b. Ogni task che cambia quello che la pagina mostra entra in master appena è rivisto (numero di versione e MSI come per la base).

**Architettura:**
- `gc-core::flight`: tutto quello che si può provare senza interfaccia. Telemetria del volo dentro `Vehicle` (posizione, EKF, energia, gli ultimi due campioni d'assetto; dal task 20 anche `alt_error` di NAV_CONTROLLER_OUTPUT, senza correzione di segno), sessione di volo (armamento, tempo, traccia, ultima posizione nota), geografia (Web Mercator, distanze), scorrimento dell'assetto fra due campioni veri, matematica degli strumenti, dati pronti da disegnare con le regole di freschezza, avvisi, disposizione della pagina e dell'HUD, regole delle tessere (indirizzi, cache HTTP, coda).
- `gc-core::sim`: il veicolo finto impara a volare (`sim/flight.rs`).
- `gc-app`: `pages/volo.rs` con un file per parte (`hud`, `gauges`, `map`, `alerts`, `simpanel`); `tiles.rs` con il motore delle tessere (thread suoi, disco, HTTP di Windows, decodifica); il guscio impara il binario stretto e l'apertura all'armamento.
- Il thread dell'interfaccia legge una fotografia (`flight::view::flight_data`) e disegna. Rete e disco stanno solo nei thread «gc-tiles».

**Tecnologie:** Rust stable, `mavlink` 0.21, `eframe`/`egui` 0.37, `serde`. **Nessun crate nuovo** (vedi «Crate»): HTTP con WinHTTP attraverso `windows-sys` 0.61.2, PNG e JPEG con `image` 0.25.10, tutti e due già in `Cargo.lock`.

**Spec:** [Schermata_di_volo.md](Schermata_di_volo.md) (vincolante; i paragrafi citati qui sotto come «spec §N» sono i suoi), [`PRODUCT.md`](../../../G-Controller/PRODUCT.md), [`DESIGN.md`](../../../G-Controller/DESIGN.md), `Docs/Analisi_G-Controller.md` §3, §5, §8, §10, `Docs/Bozze/G-Controller_bozze.html` (schermata «Volo»). Base già costruita: `Docs/Piano_Base_G-Controller.md`. Tutti i percorsi dei task partono da `G-Controller/`.

## Vincoli globali

- **Solo dati veri.** Ogni valore a schermo viene da MAVLink, da un parametro letto o da un calcolo su di essi. Sconosciuto o scaduto è «—»: mai un valore di ripiego, ricordato o inventato. L'unico valore vecchio che si mostra è l'ultima posizione nota, sempre con ora ed età (spec §2.5). Ogni soglia è un parametro della scheda; le tre scelte del programma (freschezza 1,0 s e 2,0 s, finestra dei messaggi 30 s, limiti delle richieste di tessere) portano quella scritta in `DESIGN.md`.
- **Sicurezza prima di tutto.** La schermata è un display: in questo piano non manda niente al veicolo, salvo le azioni di volo del task 32 (chieste dal proprietario il 04/12/2026), che passano dagli stessi cancelli del piano del joypad (`Joypad_Sicurezza.md`, «Azioni della schermata di volo»). Le funzioni che disegnano non ricevono `Gcs` né la maniglia del pilota: restituiscono le richieste, e `Page::ui` le passa al pilota (`PilotHandle::send`); la pagina legge lo stato solo con `gcs.read`.
- **Nessun testo sovrapposto o tagliato**, e i puntini contano come taglio: a 1360 × 860 e a 1000 × 640, nei due temi, alle scale 1,0 e 2,0 (le prove usano anche 1,25 e 1,5, come `testkit::SCALES`). Una prova disegnata per ogni stato della pagina.
- **Stato mai con il solo colore:** icona e parola. Colori secondo la Legenda Fissa di `DESIGN.md`.
- **Lingua:** testi dell'interfaccia, commenti e documenti in italiano; virgola decimale, segno «−» (U+2212), «—» per il valore che manca (`fmt.rs`).
- **Niente `unwrap`/`expect` nei percorsi di produzione.** Un errore delle mappe non ferma mai la telemetria.
- **Debito tecnico zero:** niente TODO, niente codice morto, niente avvisi, documenti allineati al codice a fine task; ogni osservazione minore della revisione si corregge nel task.
- **Modulare:** geometria e logica in `gc-core` (pure, provate); in `gc-app` solo disegno, thread e sistema.
- **Le prove non toccano la rete, dispositivi veri né `%APPDATA%`.** Le tessere delle prove le genera la prova. La cache delle prove sta in una cartella temporanea creata e tolta dalla prova. **La chiave ArcGIS non compare mai** in registri, file, prove, messaggi d'errore o documenti: nelle prove si usa una chiave finta, scritta solo nel codice delle prove e fatta in modo che non somigli a una vera.
- **Download:** niente si scarica nel repository. A runtime l'applicazione chiede tessere solo a `tile.openstreetmap.org` e `ibasemaps-api.arcgis.com`, e solo quelle visibili (spec §8). **Un crate nuovo chiede il sì del proprietario:** questo piano non ne ha; se `cargo build --offline` dovesse chiedere la rete, il task si ferma e lo riferisce (NEEDS_CONTEXT).
- **Niente strumenti di controllo del desktop.** Le verifiche visive sono le prove disegnate e, al più, immagini della finestra dell'applicazione stessa da una build di prova con `--sim`.
- **Controlli di ogni task** (da `G-Controller/`, con `-j 4`): le prove del codice toccato (`cargo test -p <crate> <filtro>`), `cargo clippy --workspace --all-targets -- -D warnings`, `cargo fmt --check`. La suite intera (`cargo test --workspace`) si lancia solo all'unione.
- **Git:** un ramo per task, creato dalla punta della linea dopo l'unione dei task da cui dipende. Si committa a fine task solo se il proprietario ha autorizzato i commit per questa esecuzione; solo i file del task, per percorso, mai `git add -A`. Il push lo fa il proprietario. Chi esegue un task non tocca i numeri di versione: li alza il coordinatore a ogni unione in master (numero di versione e MSI, come per la base).

## Punti di attenzione (Review Focus)

Cinque modi di sbagliare che questa schermata rende probabili, dal più pericoloso. Ognuno ha la sua prova nel task che possiede il codice.

1. **Un assetto fermo disegnato come vivo** (un buco del Wi-Fi di 2 s): l'orizzonte deve sparire dopo 1,0 s e la grafica non deve mai andare oltre l'ultimo campione. Prove `attitude_never_goes_past_the_newest_sample` (task 3), `stale_attitude_is_not_drawable` (task 6), `a_stale_attitude_draws_no_horizon` (task 12).
2. **Uno zero preso per un dato:** GLOBAL_POSITION_INT con latitudine e longitudine a zero, o senza i bit dell'EKF, non è una posizione; un `-1` di BATTERY_STATUS non è una corrente. Prove `position_needs_the_ekf_bit`, `null_island_is_not_a_position`, `minus_one_is_unknown` (task 1), `the_track_ignores_unproven_positions` (task 5).
3. **Il thread dell'interfaccia che aspetta la rete o il disco:** con il servizio delle mappe muto l'HUD deve continuare a 60 quadri al secondo. Prova `the_ui_thread_never_waits_for_tiles` (task 14).
4. **Una violazione dei termini dei servizi o una chiave che scappa:** tessere chieste fuori dalla vista, tessere Esri su disco senza che le intestazioni lo permettano, tessere servite oltre il tempo concesso, la chiave in un nome di file o in un errore. Prove `only_visible_tiles_are_wanted` (task 8), `no_store_never_reaches_the_disk`, `a_tile_past_its_allowance_is_deleted_not_shown`, `the_key_never_reaches_files_or_errors` (task 14).
5. **Riavvio, ritorno o cambio della scheda a metà volo:** un ritorno del collegamento non è un nuovo armamento e non deve cancellare traccia e tempo; un riavvio azzera tempo e casa; un'altra scheda non eredita niente. Prove `a_link_return_keeps_the_session`, `a_reboot_ends_the_timer_and_keeps_the_track_visible`, `a_new_board_inherits_nothing` (task 5), `a_link_return_does_not_reopen_the_page` (task 11b).

## Decisioni

Ogni voce dice di chi è: **decisa dal proprietario il 01/12/2026**, oppure **scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario**, oppure scelta tecnica del piano (le altre, che non cambiano quello che il proprietario vede o usa). Le scelte provvisorie sono anche nella spec §12.

1. **Sei strumenti: Comando motori, Velocità al suolo, Quota sopra casa (il nome è alla voce 21), Rotta, Variometro, Energia** — «Comando motori» al posto di «Assetto» (l'assetto è già l'HUD): **deciso dal proprietario il 01/12/2026**. `PRODUCT.md` è già allineato.
2. **Apertura all'armamento, sempre**, una volta per armamento, con il veto della pagina (`Page::holds_on_arm`); al disarmo la schermata resta; la voce del gruppo «Scheda» c'è sempre (emendamento): **deciso dal proprietario il 01/12/2026**.
3. **«Scambia» non si costruisce** (spec §2.4): così l'HUD è sempre largo almeno 540 px e la sua disposizione si dimostra. **Scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario.**
4. **Binario stretto senza i nove pezzi** (spec §2.3): **scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario.**
5. **Freschezza propria della schermata:** assetto 1,0 s, posizione 2,0 s (spec §3.2).
6. **I bit dell'EKF fanno da garanzia** per posizione, velocità e quote (spec §3.3): senza EKF_STATUS_REPORT quei valori sono «—».
7. **Niente VFR_HUD:** GLOBAL_POSITION_INT dà posizione, velocità, quota e salita. Frequenze fisse (spec §3.5). **ATTITUDE a 20 Hz: scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario.**
8. **Scorrimento fra due campioni veri**, ritardo di un campione, numeri mai interpolati (spec §4).
9. **Sessione di volo nel core**, dentro `Vehicle`: traccia e tempo da armato non dipendono dai quadri dell'interfaccia né dalla pagina aperta.
10. **La casa è quella del piano del joypad** (`Vehicle::home`, commit `26415d2` e `7ff3c42` del ramo `g-controller-plans`): si prendono quei commit, non si riscrive (task 1).
11. **Soglie della batteria e dell'EKF dai parametri della scheda**, mai fisse. **Percentuale nascosta se `BATT_CAPACITY` non è quello del profilo** (spec §6.6): **scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario.**
12. **Avvisi in una fascia della pagina**, al massimo quattro righe (spec §7) (superato dal 04/12: fascia fissa in fondo, due righe, contatore dei nascosti).
13. **Mappe: cache HTTP e basta**, secondo i termini letti (spec §8); nessuno scaricamento di zone; nessuna coordinata salvata: **deciso dal proprietario il 01/12/2026**.
14. **HTTP con WinHTTP, immagini con `image`:** nessun crate nuovo. `walkers` (citato in Analisi §6) si scarta: porterebbe decine di crate nuovi e una cache sua, di cui non controlliamo il rispetto dei termini.
15. **Cache in `%LOCALAPPDATA%\G-Controller\tiles`** (non segue l'utente su altri PC), 200 MB al massimo. **User-Agent `G-Controller/<versione>`**, senza contatto: **scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario.**
16. **Preferenze della pagina** (divisori, livello, zoom) nei dati persistenti di egui: nessun cambio alla firma di `pages::registry`.
17. **Chiave nell'indirizzo** (`?token=`), come nel tutorial Esri letto, solo su HTTPS e senza seguire reindirizzamenti; l'intestazione al suo posto è da confermare (spec §12, B5).
18. **Zoom da 3 a 19** per tutti e due i livelli (dal 04/12 la vista arriva a 21 ingrandendo le tessere del 19); a scala ≥ 150 % si usano le tessere del livello dopo.
19. **Numeri al posto dei quadranti alla finestra minima** (quadrante sotto 84 px: forma compatta per tutti e sei gli strumenti): **deciso dal proprietario il 01/12/2026**.
20. **Pastiglia «ARMATO» dell'HUD con il testo scuro** sul rosso: il bianco della bozza non arriva a 4,5 di contrasto.
21. **Il terzo strumento si chiama «Quota sopra casa»** (è quello che la scheda manda; la bozza dice «Quota dal decollo»): **scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario.** Finché il proprietario non risponde, la pagina e la spec usano «Quota sopra casa» ovunque.
22. **L'obiettivo di quota aspetta la verifica al banco del segno di `alt_error`** (nota del task 1): nessun task lo calcola o lo disegna prima del task 20.
23. **Avviso sopra una pagina che trattiene all'armamento** (spec §2.2, §12.2 A12): ambra, con il lucchetto e «Chiudi»; si chiude lasciando la pagina o con una sessione nuova, torna al prossimo armamento. **Scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario.**

## Crate

**Nuovi: nessuno.** Controllato in `Cargo.lock` il 01/12/2026: non c'è un client HTTP (né `ureq` né `reqwest` né una libreria TLS); `image` 0.25.10 c'è (lo porta `eframe`), con `png`; `zune-jpeg` 0.5.15 e `zune-core` 0.5.4 ci sono (li porta `tiff`); `windows-sys` 0.61.2 c'è (lo porta `eframe`) e ha la feature `Win32_Networking_WinHttp`; `serde` c'è (lo usa `gc-core`).

Dipendenze dirette che `gc-app` dichiara in più (task 14), tutte già nel lock e già sul disco:

| Crate | Versione nel lock | Feature | A che serve | Licenza |
|---|---|---|---|---|
| `image` | 0.25.10 | `default-features = false`, `png`, `jpeg` | decodifica delle tessere (PNG di OpenStreetMap, JPEG di Esri) | MIT OR Apache-2.0 |
| `zune-jpeg`, `zune-core` (indirette, accese da `image/jpeg`) | 0.5.15, 0.5.4 | | JPEG | MIT OR Apache-2.0 OR Zlib |
| `windows-sys` | 0.61.2 | `Win32_Foundation`, `Win32_Networking_WinHttp` | HTTPS con il TLS e i certificati di Windows | MIT OR Apache-2.0 |
| `serde` | quella del lock | `derive` | preferenze della pagina | MIT OR Apache-2.0 |

La pagina Impostazioni, costruita a parte, userà con ogni probabilità lo stesso `windows-sys` con `Win32_Security_Cryptography`: all'unione le due liste di feature si sommano.

**Se il proprietario preferisse un crate nuovo** (non consigliato, e non presunto): `ureq` con `rustls` (MIT OR Apache-2.0) toglierebbe il codice `unsafe` di WinHTTP ma aggiungerebbe una ventina di crate; `walkers` (MIT) darebbe la mappa pronta ma con la sua rete e la sua cache.

## Linea di partenza, dipendenze e che cosa può andare in conflitto

- **Linea:** la base corrente di G-Controller (master all'ultima versione unita; da lì parte ogni task del volo). Il piano funziona anche sulla linea che ha già le calibrazioni e il joypad; cambia solo dove atterrano i ganci (sotto).
- **Dipende dal piano del joypad, task 9** (`Vehicle::home`, `Home`, `system_status`, `forget_home`, HOME_POSITION a 0,5 Hz): se la linea non li ha, il task 1 li prende con `git cherry-pick 26415d2 7ff3c42` dal ramo `g-controller-plans`. Adattati a questa linea (task 1, fatto) toccano `vehicle.rs`, `streams.rs` e `tests/link.rs`: `link.rs` no, perché il riavvio confermato passa già da `Vehicle::restart`, che azzera la casa.
- **Dipende dalla pagina «Impostazioni»** (`setup-page-brief.md`): solo il task 17 (chiave, svuotamento della cache). Fino ad allora «Satellite» è spento con il suo motivo; tutto il resto non la aspetta.
- **Conflitti attesi con il ramo delle calibrazioni e del joypad** (`g-controller-plans`), tutti piccoli e nominati:
  - `sim.rs`: là è diventato `sim/mod.rs` + `sim/telemetry.rs` + `sim/motion.rs` + `sim/copter.rs`, e l'heartbeat del finto viene dal modello `copter`. Il task 1 ha già aggiunto in `sim.rs` i tre flussi del volo a terra (varianti `Stream` 33, 193, 242, costanti `BENCH_*`, i loro rami in `Telemetry::message`); il task 9 mette il volo in un file nuovo (`sim/flight.rs`) e tocca `sim.rs` nei punti elencati: all'unione quelle aggiunte e quei punti si riapplicano a mano (`Stream` e `Telemetry::message` stanno in `telemetry.rs`; modo, armato e `system_status` li decide `copter`). **Conviene eseguire il task 9 dopo che la divisione di `sim` è sulla linea.**
  - `vehicle.rs`, `link.rs`: poche righe (un campo, tre chiamate), in funzioni che l'altro ramo ha allungato.
  - `streams.rs`: la riga di ATTITUDE e tre righe nuove. L'altro ramo ha ancora `(74, 5.0)` VFR_HUD, che la base ha tolto: all'unione vale la base.
  - `pages/mod.rs`: due metodi nuovi nel tratto `Page` (`margins` nel task 11a, `holds_on_arm` nel 11b), accanto a `on_leave` dell'altro ramo; l'apertura all'armamento deve passare da `leave_page` di quel ramo.
  - `pages/mod.rs` fra i task del volo: l'11b (dopo il 5) aggiunge `holds_on_arm` al tratto e l'11c (dopo il 6) cambia la riga di `registry` in `Volo::new()`. Possono girare insieme: righe diverse dello stesso file, un conflitto piccolo all'unione al più.
  - `pages/volo.rs` fra i task 12, 13 e 15: nessuna riga in comune (task 11c, giro di correzione 1). Ognuno cambia il corpo della sua funzione di parte, i nomi dei suoi parametri e il suo controllo nelle prove; `Volo`, `Volo::new()`, `Status` e `draw` non li tocca nessuno (i campi della mappa stanno in `map::MapMemory`, nel file del 15).
  - `app.rs`: larghezza del binario e margini della pagina.
  - `banner.rs` del joypad (fascia d'allarme del guscio) e la fascia degli avvisi del volo sono due cose: file diversi, nessun conflitto; da riguardare insieme dopo l'unione.
  - `Cargo.lock`: cambia solo la lista delle dipendenze di `gc-app`.
- **Unione fatta (G-Controller 0.2.0):** le due linee sono una. I tre flussi del volo a terra stanno in `sim/telemetry.rs` (senza il fix 3D GLOBAL_POSITION_INT non ha posizione e l'EKF non ha i bit della posizione assoluta, come GPS_RAW_INT sotto il 2D); `system_status` scade come la telemetria e si dimentica a un riavvio, come sulla linea del joypad; l'apertura all'armamento e il binario stretto cambiano pagina da `go_to`, cioè da `leave_page`. Il task 9 parte da questa linea.

## Parallelismo

Il coordinatore tiene al più tre agenti che compilano. Dentro un gruppo i task non toccano gli stessi file, con due eccezioni nominate: in `pages/volo.rs` i task 12, 13 e 15 cambiano ognuno solo la funzione della sua parte (`hud_area`, `gauges_area`, `map_area`: il corpo e i nomi dei suoi parametri, che il 11c lascia con il trattino basso) e il suo controllo nelle prove (`check_hud_part`, `check_gauges_part`, `check_map_part`), senza nessuna riga in comune: tutto quello che toccherebbero insieme (`Status`, `Volo` e `Volo::new`, `registry`, `parts`, `draw`, la copia della traccia, le firme) lo fa prima il task 11c, e quello che la mappa tiene fra i quadri sta in `map::MapMemory`, nel file del 15; in `widgets.rs` i task 12 e 15 tolgono righe `expect` attaccate (una e cinque), un piccolo conflitto da risolvere all'unione togliendole tutte. I moduli di `gc-core::flight` nascono vuoti nel task 1 e i file di `pages/volo/` nel task 11a: i task paralleli non toccano mai lo stesso `mod.rs`.

| Gruppo | Task | Dopo | File di ogni task |
|---|---|---|---|
| G0 | 1, 10 + 11a | — | 1 (fatto): `gc-core/src/lib.rs`, `flight/mod.rs` e i file vuoti, `flight/telemetry.rs`, `vehicle.rs`, `streams.rs`, `tests/link.rs`, `sim.rs`, `tests/sim.rs` (i flussi del volo del finto a terra) · 10 + 11a (un ramo solo, fatto): `theme.rs`, `widgets.rs`, `chrome.rs`, `app.rs`, `conn.rs`, `pages/mod.rs`, `testkit.rs`, `pages/volo.rs` e i file di `pages/volo/` con il solo `//!` |
| G1 | 2, 3, 4 | 1 | 2: `flight/geo.rs` · 3: `flight/smooth.rs` · 4: `flight/gauges.rs` |
| G2 | 5, 7, 8 | 5: 1 e 2 · 7: 1 · 8: 2 | 5: `flight/session.rs`, `vehicle.rs`, `link.rs`, `tests/link.rs` · 7: `flight/layout.rs` · 8: `flight/tiles.rs` |
| G3 | 6, 9, 11b | 6: 3, 4, 5 · 9: 5 · 11b: 5, 11a | 6: `flight/view.rs`, `flight/alerts.rs` · 9: `sim/flight.rs`, `sim.rs`, `tests/sim_flight.rs` · 11b: `app.rs`, `pages/mod.rs` (il metodo `holds_on_arm`), l'epoca in `flight/session.rs` (`Default` di `FlightSession`) e due prove di `link.rs` (giro di correzione 1) |
| G3b | 11c | 6, 7, 11a | `pages/volo.rs`, `pages/volo/map.rs` (`MapMemory` vuota), `pages/mod.rs` (la riga di `registry` e `PageCx::rail_settled`), `app.rs` (`rail_settled`), `pages/parametri/shots.rs` (una riga) |
| G4 | 12, 13, 14 | 12: 6, 7, 11c · 13: 4, 6, 7, 11c · 14: 8 | 12: `pages/volo/hud.rs`, `pages/volo.rs` (`hud_area`, `check_hud_part`), `widgets.rs` (una riga) · 13: `pages/volo/gauges.rs`, `pages/volo.rs` (`gauges_area`, `check_gauges_part`) · 14: `gc-app/Cargo.toml`, `Cargo.lock`, `main.rs`, `tiles.rs`, `tiles/*.rs` |
| G5 | 15 | 2, 6, 11c, 14 | `pages/volo/map.rs` (con i campi di `MapMemory`), `pages/volo.rs` (`map_area`, `check_map_part`), `widgets.rs` (cinque righe) |
| G6 | 16 | 9, 11b, 12, 13, 15 | `pages/volo.rs`, `pages/volo/alerts.rs`, `pages/volo/simpanel.rs` |
| G7 | 17, 18 | 17: 16 e la pagina Impostazioni · 18: 16 | 17: la pagina Impostazioni, `pages/volo.rs` (una riga) · 18: `DESIGN.md`, `PRODUCT.md`, `Docs/*` |
| G8 | 19 | 18 (17 se c'è la chiave) | `Docs/Verifica_volo.md` (esiti) |
| G9 | 20 | 19, con l'esito del segno di `alt_error` | `flight/telemetry.rs`, `streams.rs`, `flight/gauges.rs`, `flight/view.rs`, `sim/flight.rs`, `sim.rs`, `pages/volo/hud.rs`, `pages/volo/gauges.rs`, `Docs/Schermata_di_volo.md`, `DESIGN.md` |

Percorsi brevi: `flight/…` sta per `crates/gc-core/src/flight/…`, `sim/…` e `sim.rs` per `crates/gc-core/src/…`, `tests/…` per `crates/gc-core/tests/…`, `pages/…`, `tiles…`, `app.rs`, `theme.rs`, `widgets.rs`, `testkit.rs`, `main.rs` per `crates/gc-app/src/…`.

## Struttura dei file

```
G-Controller/
  crates/gc-core/src/
    flight/mod.rs            moduli della schermata di volo (task 1)
    flight/telemetry.rs      posizione, EKF, energia, due campioni d'assetto (task 1); `alt_error` grezzo (task 20)
    flight/geo.rs            Web Mercator, tessere visibili, distanze, barra di scala (task 2)
    flight/smooth.rs         scorrimento dell'assetto fra due campioni veri (task 3)
    flight/gauges.rs         scala della quota, angoli delle lancette, tacche dei nastri (task 4)
    flight/session.rs        armamento, tempo da armato, traccia, ultima posizione nota (task 5)
    flight/view.rs           i dati pronti da disegnare, con le regole di freschezza (task 6)
    flight/alerts.rs         le condizioni della fascia degli avvisi (task 6)
    flight/layout.rs         disposizione della pagina e dell'HUD (task 7); il riquadro delle azioni (task 32)
    flight/actions.rs        quota del decollo, a terra dall'HEARTBEAT, motivi, tenuta (task 32)
    flight/tiles.rs          servizi, indirizzi, cache HTTP, coda delle richieste (task 8)
    flight/prefs.rs          preferenze della pagina (`volo.json`): proporzioni dei divisori, zoom, livello (task 16),
                             quota del decollo (task 32)
    sim/flight.rs            il volo del veicolo finto (task 9)
    vehicle.rs, streams.rs, link.rs, sim.rs      ganci (task 1, 5, 9)
  crates/gc-app/src/
    theme.rs                 cielo, terra, video, mappa, inchiostro dell'HUD (task 10)
    widgets.rs               icone nuove (task 10), voce stretta del binario `nav_icon` (task 11a)
    app.rs, pages/mod.rs     voce «Schermata di volo» nel gruppo «Scheda», binario stretto, margini (task 11a); apertura all'armamento (task 11b)
    conn.rs                  icona dello stato (una tabella sola), punto dell'heartbeat e pulsante del collegamento del binario
                             stretto con il riquadro di collegamento in un popup (task 11a)
    testkit.rs               `Chrome`, disegno ad altezza vera, regole per i disegni sovrapposti (task 11a)
    pages/volo.rs            la pagina (task 11a): cornice `parts`, riga di stato `status_line`, mappa vera `map_rect`, e una
                             funzione per parte (`map_area`, `hud_area`, `gauges_area`) che al task 11a avevano il riquadro «In sviluppo»; il task
                             11c porta i dati del volo (`Status`, `Volo::new`, `parts` = `flight::layout::page`); i task 15, 12 e 13
                             sostituiscono ognuno il corpo della sua funzione; il task 16 aggiunge fascia, divisori, preferenze
                             e toglie quel che resta dei riquadri; l'obiettivo di quota (task 20) arriva da `status.data` dentro
                             `hud.rs` e `gauges.rs`, senza toccare `pages/volo.rs`
    pages/volo/hud.rs        HUD (task 12)
    pages/volo/gauges.rs     gli strumenti (task 13; 4 + 4 dal 09/12/2026)
    pages/volo/map.rs        mappa (task 15)
    pages/volo/alerts.rs     testi della fascia degli avvisi (task 16)
    pages/volo/simpanel.rs   i guasti finti del simulatore e il loro effetto sul finto (task 16; la finestra «Volo
                             finto» l'ha tolta il task 32)
    pages/volo/actions.rs    il riquadro fisso «Azioni di volo» sotto gli strumenti (task 32), con il selettore «Modo» (task 36)
    pages/volo/prefs.rs      il thread che scrive `volo.json`, con la nota del file illeggibile (task 16)
    pages/volo/slot.rs       il posto del motore delle tessere, uno solo per la mappa e le Impostazioni (task 17)
    keystore.rs              la chiave ArcGIS, cifrata con la DPAPI in `arcgis-key.dpapi` (pagina Impostazioni)
    tiles.rs, tiles/{engine,disk,decode,winhttp}.rs   motore delle tessere (task 14)
  Docs/Schermata_di_volo.md, Docs/Piano_Volo.md, Docs/Verifica_volo.md   (task 18)
```

---

### Task 1: Telemetria del volo nel core

**File:**
- Crea: `flight/mod.rs`, `flight/telemetry.rs`; vuoti, con il solo commento `//!` del modulo: `geo.rs`, `smooth.rs`, `gauges.rs`, `session.rs`, `view.rs`, `alerts.rs`, `layout.rs`, `tiles.rs`.
- Modifica: `crates/gc-core/src/lib.rs` (`pub mod flight;`), `vehicle.rs`, `streams.rs`; in più (fatto, scostamento accettato dal coordinatore) `sim.rs` e `tests/sim.rs`: il finto manda GLOBAL_POSITION_INT, EKF_STATUS_REPORT e HOME_POSITION di un drone fermo (vedi il task 9).

**Prima del codice:** se `Vehicle` non ha il campo `home`, `git cherry-pick 26415d2 7ff3c42` (ramo `g-controller-plans`); le loro prove devono passare. Se il cherry-pick non si applica pulito, fermati e riferisci.

**Interfacce:**
- Consuma: `Vehicle::apply`, `Vehicle::expire`, `Vehicle::restart`, `streams::valid_for`, `Vehicle::home`.
- Produce:

```rust
// flight/telemetry.rs
pub struct Position { pub lat_e7: i32, pub lon_e7: i32, pub relative_alt_mm: i32,
    pub vx_cms: i16, pub vy_cms: i16, pub vz_cms: i16, pub at: Instant }
pub struct Ekf { pub flags: u16, pub velocity_var: f32, pub pos_horiz_var: f32, pub pos_vert_var: f32,
    pub compass_var: f32, pub at: Instant }
pub struct Power { pub current_a: Option<f32>, pub consumed_mah: Option<f32>, pub remaining_pct: Option<u8>, pub at: Instant }
pub struct AttSample { pub roll: f32, pub pitch: f32, pub yaw: f32, pub boot_ms: u32, pub at: Instant }
#[derive(Default, Clone)]
pub struct FlightTelemetry { pub position: Option<Position>, pub ekf: Option<Ekf>,
    pub power: Option<Power>, pub attitude: [Option<AttSample>; 2] }   // attitude[1] è il più nuovo
// `Nav` (alt_error di NAV_CONTROLLER_OUTPUT) e il flusso 62: task 20
pub const EKF_VELOCITY_HORIZ: u16 = 2;  pub const EKF_VELOCITY_VERT: u16 = 4;
pub const EKF_POS_HORIZ_ABS: u16 = 16;  pub const EKF_POS_VERT_ABS: u16 = 32;  pub const EKF_GPS_GLITCHING: u16 = 32768;
impl FlightTelemetry {
    pub(crate) fn apply(&mut self, msg: &MavMessage, now: Instant);
    pub(crate) fn expire(&mut self, now: Instant) -> bool;
    /// La posizione garantita: messaggio non scaduto, bit EKF_POS_HORIZ_ABS, latitudine e longitudine non entrambe zero.
    pub fn proven_position(&self) -> Option<(i32, i32)>;
}
// Il giudizio sulle varianze (correzione della revisione): un valore non finito è un guasto del
// filtro, non un «non noto»: chi giudica lo mostra come guasto (task 6, `EkfVerdict::Fault`), non
// come oltre la soglia, non noto o «Ok»; `over` lo restituisce comunque come `Some`.
pub enum Variance { Velocity, PosHoriz, PosVert, Compass }
impl Ekf {
    /// La peggiore, con il valore com'è arrivato; un valore non finito è peggiore di ogni numero.
    pub fn worst(&self) -> (Variance, f32);
    /// La peggiore se è non finita (con qualunque soglia) o, con una soglia finita e positiva,
    /// se la raggiunge. Con una soglia non finita, 0 o negativa un numero non si giudica: `None`,
    /// che allora non vuol dire «Ok». Con una soglia valida `None` = tutte sotto.
    pub fn over(&self, threshold: f32) -> Option<(Variance, f32)>;
}
// vehicle.rs
pub flight: FlightTelemetry,     // campo nuovo di Vehicle
```
- In `STREAMS`: `(30, 20.0)` al posto di `(30, 10.0)`; nuove `(33, 5.0)`, `(193, 2.0)`. NAV_CONTROLLER_OUTPUT (62) non si chiede: nessuno lo leggerebbe prima del task 20, che lo aggiunge.

**Regole da fissare:**
- GLOBAL_POSITION_INT → `position`; EKF_STATUS_REPORT → `ekf` (`flags.bits()`); BATTERY_STATUS con `id == 0` → `power`: `current_battery` −1 → `None`, altrimenti cA / 100; `current_consumed` −1 → `None`; `battery_remaining` fuori da 0-100 → `None`.
- ATTITUDE: il campione nuovo va in `attitude[1]` e il vecchio `[1]` in `[0]`; un `time_boot_ms` non maggiore dell'ultimo svuota `[0]` (riavvio o doppione: niente scorrimento).
- Ogni voce scade con `streams::valid_for` del suo messaggio (33 e 30: 3 s; 193 e 147: 6 s); l'assetto scade tutto insieme.
- `Vehicle::apply` chiama `flight.apply` dopo il suo `match`; `Vehicle::expire` chiama `flight.expire` e ne riporta il cambiamento; `Vehicle::restart` lo azzera (è già nel `..Vehicle::default()`).

**Nota dal controllo del firmware (01/12/2026, ArduPilot master; la scheda ha ArduCopter V4.8.0-dev):**
- `NAV_CONTROLLER_OUTPUT.alt_error` su master si manda con il segno meno rispetto alla 4.7. La convenzione del segno è **da verificare al banco** (spec §12, B2) prima che uno strumento la usi. Per questo il task 1 non lo legge né lo chiede: **`alt_error`, il flusso 62 e l'obiettivo di quota sono tutti del task 20 («Obiettivo di quota»)**, che parte solo dopo l'esito della verifica al banco (task 19, passo 3: il proprietario legge `alt_error` con pymavlink in AltHold, salendo e scendendo). Fino ad allora sulla pagina l'obiettivo non esiste: nessun indice, nessuna scritta, nemmeno un «—» (spec §3.4).
- `MAV_CMD_NAV_TAKEOFF`: su master il param3 è un campo di bit. La schermata non manda comandi; la nota serve al piano del joypad e a chi un giorno leggerà quel comando.

- [x] **Passo 1:** prove che devono fallire (in `telemetry.rs` e nei moduli toccati):
  - `global_position_fills_position`: lat 454_384_000, lon 109_916_000, relative_alt 25_300, vx 300, vy −400, vz −50 → gli stessi numeri;
  - `minus_one_is_unknown`: BATTERY_STATUS con `current_battery` −1, `current_consumed` −1, `battery_remaining` −1 → tre `None`; con 1610, 1850, 62 → 16,1 A, 1850 mAh, 62;
  - `battery_of_another_id_is_ignored`;
  - `position_needs_the_ekf_bit`: posizione valida ma `flags` 1 + 4 + 32 → `proven_position()` è `None`; con 63 → `Some`;
  - `null_island_is_not_a_position`: lat 0 e lon 0 con `flags` 63 → `None`;
  - `attitude_keeps_the_last_two_samples`: tre campioni a `boot_ms` 100, 150, 200 → `[150, 200]`;
  - `attitude_going_back_in_time_drops_the_older_sample`: 200 poi 50 → `[None, 50]`;
  - `values_expire_with_their_stream`: posizione sparita a 3,1 s, EKF ancora lì a 5,9 s e sparito a 6,1 s;
  - `restart_clears_flight_telemetry`;
  - in `streams.rs`: `attitude_is_asked_at_20_hz` (intervallo 50 000 µs), `flight_streams_are_asked` (33 → 200 000; 193 → 500 000; 62 non chiesto).
- [x] **Passo 2:** `cargo test -p gc-core flight:: streams::`: FAIL.
- [x] **Passo 3:** implementa. Aggiorna le prove esistenti che contavano le voci di `STREAMS` o l'intervallo di ATTITUDE.
- [x] **Passo 4:** `cargo test -p gc-core flight:: streams:: vehicle::` e `--test link`, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: telemetria del volo nel core (posizione, EKF, energia, due campioni d'assetto)`.

### Task 2: Geografia

**File:** Modifica `flight/geo.rs`.

**Interfacce (produce):**

```rust
// Gradi; campi privati: un LatLon esiste solo entro ±90° / ±180°, finito (si costruisce con new o from_e7).
#[derive(Debug, Clone, Copy, PartialEq)] pub struct LatLon { lat: f64, lon: f64 }
impl LatLon { pub fn new(lat: f64, lon: f64) -> Option<LatLon>;  pub fn from_e7(lat_e7: i32, lon_e7: i32) -> Option<LatLon> }
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)] pub struct TileId { pub z: u8, pub x: u32, pub y: u32 }
pub const TILE_PX: f64 = 256.0;  pub const MAX_LAT: f64 = 85.051_128_78;
pub const MIN_ZOOM: u8 = 3;  pub const MAX_TILE_ZOOM: u8 = 19;  pub const MAX_ZOOM: u8 = MAX_TILE_ZOOM + 2;  /* dal 04/12: tessere fino a 19, vista fino a 21 */  pub const START_ZOOM: u8 = 17;
pub fn world_px(p: LatLon, zoom: u8) -> (f64, f64);       // latitudine limitata a ±MAX_LAT
pub fn lat_lon(x: f64, y: f64, zoom: u8) -> Option<LatLon>; // None con pixel non finiti; la colonna gira, la riga si ferma
pub fn meters_per_px(at: LatLon, zoom: u8) -> f64;        // ai poli vale quella di MAX_LAT
pub fn distance_m(a: LatLon, b: LatLon) -> f64;          // semisenoverso, raggio 6 371 008,8 m
pub fn bearing_deg(from: LatLon, to: LatLon) -> Option<f64>; // da 0 a meno di 360, 0 = nord; None: punti coincidenti o antipodi, partenza su un polo
/// Le tessere che toccano una vista di `size` px centrata su `center`, dalla più vicina al centro alla più lontana.
pub fn visible_tiles(center: LatLon, zoom: u8, size: (f64, f64)) -> Vec<TileId>;   // vuota: lato ≤ 0, non finito o > 65 536 px, zoom > MAX_TILE_ZOOM; ogni tessera una volta: la lista da chiedere ai servizi
/// Il posto di ogni tessera in ogni copia del mondo che la vista tocca (x già spostata di k × 256 × 2^z), stesso ordine: la lista da disegnare.
#[derive(Debug, Clone, Copy, PartialEq)] pub struct PlacedTile { pub tile: TileId, pub origin: (f64, f64) }
pub fn placed_tiles(center: LatLon, zoom: u8, size: (f64, f64)) -> Vec<PlacedTile>;
pub fn tile_origin_px(t: TileId) -> (f64, f64);          // nella copia principale del mondo
/// Gli spostamenti k × 256 × 2^z con cui un oggetto che occupa in x `span` (pixel del mondo) tocca la vista: uno per copia in vista.
pub fn world_shifts(center: LatLon, zoom: u8, view_width: f64, span: (f64, f64)) -> Vec<f64>;
/// Un tratto di traccia in pixel del mondo, ogni punto a meno di mezzo mondo in x dal precedente (l'antimeridiano resta un segmento corto).
pub fn unwrap_path(points: &[LatLon], zoom: u8) -> Vec<(f64, f64)>;
/// La lunghezza tonda più lunga (1, 2 o 5 × 10^n m) che sta in `max_px`: (metri, px).
pub fn scale_bar(m_per_px: f64, max_px: f64) -> Option<(f64, f64)>;  // None: valori non positivi o non finiti
/// Il livello delle tessere per una vista a `zoom` con `ppp` pixel per punto: zoom + 1 da 1,5 in su, mai oltre MAX_TILE_ZOOM.
pub fn tile_zoom(zoom: u8, ppp: f32) -> u8;
```

Formule: spec §9.1. La colonna gira modulo 2^z; la riga si limita a 0 … 2^z − 1 (oltre non ci sono tessere).

- [x] **Passo 1:** prove che devono fallire:
  - `the_origin_is_the_middle_of_the_world`: (0, 0) a z 0 → (128, 128);
  - `the_corner_is_the_top_left`: (85,05112878, −180) a z 0 → (0, 0) entro 1e-6;
  - `london_is_tile_511_340_at_zoom_10`: (51,5074, −0,1278) → tessera (511, 340);
  - `there_and_back`: `lat_lon(world_px(p, 17), 17)` torna a `p` entro 1e-9 per (45,4384, 10,9916);
  - `meters_per_pixel`: lat 0 a z 0 → 156 543,03392; lat 60 a z 10 → 76,437 entro 0,001;
  - `one_degree_of_latitude`: da (45, 10) a (46, 10) → 111 195,08 m entro 0,01 m (con 6 371 000 m verrebbe 111 194,93); direzione 0°, verso sud 180°; verso est a pari latitudine 89,6464° entro 0,001° (e 90° entro 0,5°: la lossodromia darebbe 90° esatti), verso ovest 270,3536° entro 0,001°;
  - `visible_tiles_cover_the_view_and_nothing_more`: vista 640 × 640 a z 17 centrata nel mezzo di una tessera → 9 tessere; centrata su un angolo di tessera → 16; la prima è quella del centro;
  - `columns_wrap_and_rows_stop`: a z 3 con il centro a lon 179,9 → 16 tessere, colonne solo 6, 7, 0, 1; a lat 85 → 8 tessere, righe solo 0 e 1;
  - `scale_bar_is_round`: 0,84 m/px e 100 px → (50 m, 59,5 px); 1,9 m/px → (100 m, 52,6 px); 0,2 m/px → (20 m, 100 px); 10 m/px → 1000 m; 0,0099 m/px → 0,5 m;
  - `tile_zoom_follows_the_scale`: (17, 1,0) → 17; (17, 1,25) → 17; (17, 1,5) → 18; (19, 2,0) → 19; ppp NaN → zoom; (255, 2,0) → `MAX_ZOOM`.
  - input fuori campo: `a_point_must_be_on_the_earth` (NaN, ∞, oltre ±90 / ±180, limiti esatti, `from_e7(i32::MIN, i32::MAX)` → `None`); `the_poles_stop_at_the_edge_of_the_world`; `pixels_outside_the_world_wrap_or_stop`; `pixels_that_are_not_numbers_have_no_point`; `the_antimeridian_is_one_degree_wide` (111 195,08 m entro 0,01 m, rotta 90°, ±180° stesso meridiano); `a_bearing_needs_two_distinct_points_away_from_the_poles` (coincidenti, ±180°, dal polo, antipodi → `None`; verso il polo 0°); `visible_tiles_go_from_the_center_outwards`; `a_view_wider_than_the_world_has_each_tile_once` (z 0 → una tessera; z 1, 2000 px → 4); `a_view_out_of_range_has_no_tiles` (lato 0, negativo, NaN, ∞, oltre 65 536 px, zoom oltre `MAX_ZOOM`); `tile_origin` ((511, 340) a z 10 → (130 816, 87 040)); `a_scale_bar_needs_real_numbers`;
  - giro del mondo (prove del core, diverse dalle prove disegnate del task 15 con nomi simili): `the_antimeridian_has_no_gap` (lon 179,9, z 3, 640 px: origini x 1536, 1792, 2048, 2304, colonne contigue che coprono la vista; `visible_tiles` = le stesse tessere nello stesso ordine); `a_view_wider_than_the_world_draws_every_copy` (z 3, 5000 × 640: 80 posti da −1536 a 3328 px senza buchi, ognuno spostato di mondi interi; 32 tessere da chiedere); `world_shifts_bring_objects_across_the_antimeridian` (casa a lon −179,95 → [2048]; il centro → [0]; lon 0 → nessuno); `world_shifts_repeat_objects_in_a_view_wider_than_the_world` ([−2048, 0, 2048]); `world_shifts_reject_bad_input` (larghezza 0, NaN, oltre 65 536; span NaN, ∞, rovesciato, largo (−1e300, 1e300), lontano (1e20, 1e20 + 20) e (−1e300, −1e300); a 1024 mondi l'oggetto c'è, un mondo oltre no); `a_path_across_the_antimeridian_stays_short` (±1,1378 px fra lon 179,9 e −179,9 a z 3, in tutte e due le direzioni; lontano dall'antimeridiano uguale a `world_px`).
- [x] **Passo 2:** `cargo test -p gc-core flight::geo`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: Web Mercator, tessere visibili, distanze e barra di scala`.

### Task 3: Scorrimento dell'assetto

**File:** Modifica `flight/smooth.rs`.

**Interfacce:**
- Consuma: `AttSample` (task 1), `vehicle::Attitude`.
- Produce:

```rust
pub const MAX_GAP_MS: u32 = 250;
/// L'assetto da disegnare a `now` e l'età dell'ultimo campione. `None` senza
/// campioni o con un ultimo campione non finito.
pub fn attitude_at(samples: &[Option<AttSample>; 2], now: Instant) -> Option<(Attitude, Duration)>;
```

**Algoritmo** (spec §4): siano A = `samples[0]`, B = `samples[1]`. Senza B, o con un angolo di B non finito: `None`. Senza A, con un angolo di A non finito, o con `B.boot_ms − A.boot_ms` pari a 0, negativo o maggiore di `MAX_GAP_MS`, o con rollio o imbardata che cambiano di più di 90° fra A e B (differenza in ±π; 90° esatti si scorrono): B così com'è, non interpolato. Oltre 90° il verso della rotazione non è più certo: a 20 Hz vorrebbe dire più di 1800 °/s, quindi è il salto di rappresentazione a beccheggio ±90° o un mezzo giro esatto; con campioni a 200-250 ms (360-450 °/s) può essere una rotazione vera; in tutti e due i casi si mostra B. Altrimenti `u = (now − B.at) / (B.boot_ms − A.boot_ms)` in millisecondi, limitato fra 0 e 1 (a 0 esattamente A, a 1 esattamente B); beccheggio `A + (B − A) × u`; rollio e imbardata per la via più corta (differenza riportata in ±π, risultato in ±π), così un mezzo capovolto non passa mai per il dritto. L'età è `now − B.at`, zero se `now` è prima di `B.at`.

- [x] **Passo 1:** prove che devono fallire, con istanti costruiti da una base (nessuna attesa):
  - `at_arrival_the_drawing_is_on_the_previous_sample`: A (0°, 0 ms), B (10°, 50 ms) arrivato a t: a t → 0°;
  - `half_a_period_later_it_is_halfway`: a t + 25 ms → 5°;
  - `attitude_never_goes_past_the_newest_sample`: a t + 50 ms, t + 200 ms e t + 5 s → 10°, esatto;
  - `yaw_takes_the_short_way`: da 350° a 10° a metà → 0° (non 180°);
  - `a_long_gap_is_not_glided`: A e B a 300 ms sulla scheda → B subito;
  - `a_single_sample_is_shown_as_is`;
  - `age_is_measured_from_the_newest_arrival`;
  - `the_glide_lasts_the_board_gap_not_the_arrival_gap`: A arrivato a t − 5 ms con 0 ms, B a t con 100 ms → a t + 50 ms 5°, a t + 100 ms 10°;
  - `a_flip_through_vertical_is_not_glided` (rollio e prua da 0° a 180° con beccheggio 85° → B subito), `a_half_turn_tie_is_not_glided` (rollio da +90° a −90° → B subito), `a_large_but_real_turn_is_glided` (80° a metà → 40°), `the_glide_limit_is_ninety_degrees` (rollio 0° → 89° e 0° → 90°, prua 0° → −89° e 0° → −90°, a metà la metà; rollio o prua a 91° → B subito);
  - `a_non_finite_newest_sample_is_nothing` e `a_non_finite_previous_sample_shows_the_newest_as_is`: ciascun angolo, NaN e ±∞.
- [x] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: assetto che scorre fra due campioni veri, senza estrapolare`.

### Task 4: Matematica degli strumenti

**File:** Modifica `flight/gauges.rs`.

**Interfacce (produce):**

```rust
pub fn nice_step(x: f64) -> Option<f64>;               // il primo fra 1, 2, 2,5, 5, 10 × 10^n che è ≥ x; None se x non è positivo e finito o il passo non è rappresentabile
#[derive(Debug, Clone, Copy, PartialEq)] pub struct AltDial { pub full_scale: f64, pub major: f64, pub minor: f64 }   // `auto`: task 20
pub struct AltScale { /* fondo scala corrente */ }
impl AltScale { pub fn new() -> AltScale;               // parte da 20 m
                pub fn update(&mut self, alt_m: f64) -> AltDial; }   // sempre a scala automatica; `target_m`: task 20
pub const DIAL_START_DEG: f32 = 135.0;  pub const DIAL_SWEEP_DEG: f32 = 270.0;
pub fn dial_angle(value: f64, min: f64, max: f64) -> Option<f32>;   // gradi sullo schermo, valore limitato a [min, max]; None (nessuna lancetta) se il valore è NaN o la scala non esiste
pub fn vario_angle(v_ms: f64) -> Option<f32>;               // 180 + v × 32,4, v limitato a ±5; None se v è NaN
pub fn tape_marks(value: f64, half_span: f64, floor: Option<f64>) -> Vec<(i64, bool)>;  // (valore intero, maggiore = multiplo di 5); vuota se valore, ampiezza o pavimento non sono numeri validi
pub fn heading_marks(heading_deg: f64) -> Vec<(i32, f32, bool)>;   // (gradi 0-359 multipli di 5, scarto in gradi da −35 a 35, maggiore = multiplo di 30); vuota senza prua finita
pub fn cardinal(deg: i32) -> Option<&'static str>;          // 0 N, 90 E, 180 S, 270 O (gradi modulo 360)
pub fn wrap180(deg: f64) -> f64;                            // in −180 … <180; NaN per NaN o infinito
pub fn motor_fraction(us: u16, pwm_min: Option<f32>, pwm_max: Option<f32>) -> Option<f32>;   // None se manca un parametro, uno non è finito, o min < 1 o min ≥ max (`check_mot_pwm_params` di ArduCopter)
pub fn ground_speed(vx_cms: i16, vy_cms: i16) -> f32;       // m/s
```

Scala della quota: `DESIGN.md`, Quadrante della quota, e spec §6. `major` = il valore di `nice_step(full_scale / 6)` (che ora dà un `Option`: per le sei scale automatiche è sempre `Some`, perciò i passi stanno nella tabella costante `AUTO_DIALS` e una prova li confronta con `nice_step`), `minor = major / 5`. Qui la scala è solo automatica: il ramo con l'obiettivo (parametro `target_m`, fondo scala 2 × obiettivo, campo `auto`, le prove `a_target_sits_at_twelve` e `a_zero_or_negative_target_is_no_target`) e `has_alt_target` sono del task 20 («Obiettivo di quota»), perché il segno di `alt_error` sulla scheda non è ancora verificato (nota del task 1): nessun codice del piano prima del task 20 conosce l'obiettivo.

- [x] **Passo 1:** prove che devono fallire:
  - `nice_steps`: 8,33 → 10; 3,3 → 5; 1,7 → 2; 0,3 → 0,5; 16,7 → 20; 2,2 → 2,5;
  - `auto_scale_changes_only_outside_the_band`: da 20: quota 16 → 20; 18 → 50; 14 (con fondo scala 50) → 50; 12 → 20; 5 → 10; 400 → 500; 900 → 500;
  - `dial_angles`: (0, 0, 20) → 135; (10, 0, 20) → 270; (25, 0, 20) → 405; (−3, 0, 20) → 135; (11,1, 9,6, 12,6) → 270;
  - `vario_angles`: 0 → 180; +5 → 342; −5 → 18; +9 → 342;
  - `tape_marks_stop_at_the_floor`: valore 3,2, mezza ampiezza 9, pavimento 0 → da 0 a 12; senza pavimento da −5 a 12;
  - `heading_marks_wrap`: prua 358 → contiene (0, +2, vero) e (355, −3, falso);
  - `motor_fractions`: (1500, 1000, 2000) → 0,5; (900, …) → 0; senza parametri → `None`; (1000, 1000) → `None`; `motor_limits_must_be_real_pwm`: min 0,5 e 0,99 → `None`, (1 µs, 1, 2) → 0, (1, 1) → `None`;
  - `ground_speed_is_the_hypotenuse`: (300, −400) → 5,0.
- [x] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: scala della quota, lancette e nastri degli strumenti di volo`.

### Task 5: Sessione di volo: armamento, tempo, traccia, ultima posizione

**File:** Modifica `flight/session.rs`, `vehicle.rs`, `link.rs`, `tests/link.rs`.

**Interfacce:**
- Consuma: `LatLon`, `distance_m` (task 2), `FlightTelemetry::proven_position` (task 1).
- Produce:

```rust
// flight/session.rs
pub(crate) const TRACK_MAX: usize = 4096;  pub(crate) const TRACK_STEP_M: f64 = 2.0;  pub(crate) const TRACK_BREAK_M: f64 = 500.0;
const TRACK_GAP: Duration = 3 s;  const SILENCE: Duration = 3 s;  const CLOCK_TOLERANCE: Duration = 1 s;  const DRIFT_PPM: i64 = 200;
#[derive(Default, Clone)] pub struct Track { /* punti e inizi dei tratti */ }
impl Track { pub fn push(&mut self, p: LatLon);  pub(crate) fn end_segment(&mut self);  pub(crate) fn clear(&mut self);
             pub fn segments(&self) -> Vec<&[LatLon]>;  pub fn len(&self) -> usize;  pub fn is_empty(&self) -> bool;
             pub fn revision(&self) -> u64; }                  // cresce a ogni cambiamento, unica nel processo
#[derive(Debug, Clone, Copy, PartialEq)] pub struct LastFix { pub at: LatLon, pub seen: Instant, pub wall: SystemTime }
#[derive(Clone)]   // `Default` a mano: ogni sessione nuova prende un'epoca nuova (emendamento del task 11b)
pub struct FlightSession { pub epoch: u64,   // unica nel processo, mai indietro; la tiene la sessione che resta
                          pub armed_since: Option<Instant>, pub arm_events: u32, pub track: Track, pub last_fix: Option<LastFix>,
                          armed: Option<bool>,   // l'armamento dell'ultimo heartbeat di questa scheda; `None` prima del primo
                          /* privati: start, floor, newest_boot_ms, checking, heard, armed_fix (prova dell'orologio, buchi della traccia) */ }
impl FlightSession {
    pub(crate) fn on_heartbeat(&mut self, armed: bool, now: Instant);
    pub(crate) fn on_board_clock(&mut self, boot_ms: u32, now: Instant);   // `time_boot_ms` di ATTITUDE e GLOBAL_POSITION_INT
    pub(crate) fn on_position(&mut self, p: LatLon, now: Instant, wall: SystemTime);   // in traccia se `armed == Some(true)`
    pub(crate) fn on_reboot(&mut self);
    pub(crate) fn on_reopen(&mut self);   // da `Vehicle::keep_history`: la prova dell'orologio di nuovo
}
// vehicle.rs
pub session: FlightSession,           // campo nuovo di Vehicle
pub(crate) fn flight_rebooted(&mut self);
```

**Regole da fissare:**
- Heartbeat (`was` è il campo privato `armed` della sessione, l'armamento dell'ultimo heartbeat): `was == Some(false)` e `armed` → `arm_events += 1`, `armed_since = Some(now)`, traccia azzerata. `was == None` e `armed` (collegati a un drone già armato) → `arm_events += 1`, `armed_since` resta `None`, traccia azzerata. `was == Some(true)` e non `armed` → `armed_since = None`; la traccia resta. Negli altri casi niente. La regola della traccia (spec §2.6, §9.3, decisione del coordinatore del 01/12/2026): prima del primo armamento della sessione nessuna traccia; dopo il disarmo resta quella dell'ultimo volo; un armamento nuovo ne comincia una nuova.
- `Vehicle::apply`, sull'HEARTBEAT, chiama `session.on_heartbeat(armed, now)`. L'armamento di prima lo tiene la sessione, non `Vehicle`: dopo una riapertura del TCP (`keep_history`) `Vehicle` non ha più i campi dell'heartbeat, e con `was = self.mav_type.map(|_| self.armed)` il ritorno della stessa scheda armata conterebbe un armamento nuovo e cancellerebbe la traccia (spec §2.5: al ritorno della stessa scheda traccia e tempo continuano; task 11b: il numero non sale a un ritorno). Scostamento dal piano deciso nel task 5 (02/12/2026).
- Posizione: dopo `flight.apply` di un GLOBAL_POSITION_INT, se `proven_position().and_then(|(lat, lon)| LatLon::from_e7(lat, lon))` c'è: `last_fix` si aggiorna sempre; da armato il punto va in traccia. Un valore fuori da ±90° / ±180° (`from_e7` dà `None`) non è una posizione: niente traccia, niente `last_fix`.
- Traccia: il primo punto di un tratto entra sempre; poi solo se dista almeno `TRACK_STEP_M` dall'ultimo; se dista più di `TRACK_BREAK_M`, o se la posizione garantita da armati di prima è di oltre `TRACK_GAP` (3 s, la validità di GLOBAL_POSITION_INT) fa (silenzio del collegamento o posizione non garantita), comincia un tratto nuovo: niente linea dritta sopra un periodo senza dati. A `TRACK_MAX` punti si toglie un punto sì e uno no fra i primi 2048, tenendo l'inizio di ogni tratto; se così non esce nessun punto (i primi 2048 sono tutti inizi di tratto) esce il tratto più vecchio, e il limite vale sempre. `revision` viene da un contatore del processo: una traccia nuova (un'altra scheda) non riprende un numero già copiato.
- Prova dell'orologio (revisioni del task 5, 02/12/2026): un riavvio dentro un silenzio di oltre 3 s, o dentro una riapertura del TCP anche più corta, il collegamento lo vede solo dopo il ritorno, quando la versione conferma la stessa scheda (correzione del 03/12/2026; prima non lo vedeva mai; anche dopo una ripresa corta di oltre 2 s si aspetta la versione), e la sessione non deve aspettarlo. `Vehicle::apply` passa alla sessione il `time_boot_ms` di ATTITUDE e di GLOBAL_POSITION_INT (`on_board_clock`, lo stesso `AP_HAL::millis()` della scheda); `Vehicle::keep_history` chiama `on_reopen`. Lo scarto di un campione è arrivo − `time_boot_ms`; il riferimento è lo scarto più basso dell'avvio (`floor`, il campione arrivato con meno ritardo), non l'ultimo campione, che prima di una caduta del Wi-Fi porta spesso secondi di coda del TCP. Dopo un silenzio di oltre `SILENCE` (nessun heartbeat, orologio o posizione) o una riapertura, `armed_since` è `None` («—») finché un campione non decide, con `Δ` = scarto − scarto più basso: −`CLOCK_TOLERANCE` (1 s) ≤ `Δ` ≤ 1 s + `DRIFT_PPM` (200 ppm, scelta della procedura: il doppio di un quarzo scadente) × (il `time_boot_ms` più alto visto fuori dalla prova − quello del riferimento) → lo stesso avvio, il tempo torna quello del primo armamento; `Δ` oltre il bordo alto (dati in coda, o un altro avvio) → si aspetta: l'attesa finisce con un campione entro la tolleranza (la coda si svuota), con un armamento visto, o mai se è un altro avvio; orologio indietro o `Δ` < −1 s (l'orologio della scheda non corre più del tempo; la deriva di una scheda più veloce la segue il riferimento, e conta solo dentro un silenzio di ore) → un altro avvio, `armed_since` `None` fino al prossimo armamento visto e il tratto si chiude. Un armamento visto con l'attesa aperta rifà il riferimento dai campioni dopo. Senza un campione prima: `None` fino al prossimo armamento visto. Limiti scritti (spec §2.5, §3.1, verifica nel task 19): un disarmo e un riarmo nello stesso avvio dentro un silenzio non si vedono, e il tempo continua dal primo armamento; il giro di `time_boot_ms` (u32, 49,7 giorni) durante un silenzio dà «—»; una scheda più lenta del PC alza lo scarto di continuo, e il bordo alto cresce con il tempo della scheda per questo; una deriva oltre `DRIFT_PPM` dà «—» dopo ore di collegamento. Un riavvio non entra mai nella banda: dopo un riavvio `Δ` è almeno l'accensione `U` della scheda al suo ultimo campione (meno la latenza più bassa), il bordo alto al più 1 s + 0,0002 · `U`, quindi servirebbe `U` sotto circa 1 s.
- **Epoca della sessione** (emendamento del task 11b, giro di correzione 1, 02/12/2026): `FlightSession::default()` prende `epoch` da un contatore del processo (come `revision`), che non torna mai indietro, nemmeno a `reset`. Ogni sessione nuova (`reset`, `board_changed`) ha quindi un'epoca nuova e più alta; la sessione che resta (ritorno, riapertura del TCP, riavvio della stessa scheda) tiene la sua. Il veicolo pubblicato porta `epoch` e `arm_events` nella stessa copia: chi legge riconosce una sessione nuova anche quando il suo 0 non arriva mai a una copia (il cambio di scheda dall'heartbeat, con la nuova già armata, azzera e conta nello stesso messaggio: 1 → 1, o 2 → 1). Prove: `the_epoch_never_repeats_and_never_goes_back` (sessione), `a_board_change_from_the_heartbeat_starts_a_new_epoch` (link: epoca nuova, numero 1; con Scollega un'altra ancora); `a_reopen_of_the_same_board_keeps_the_flight_session` controlla anche che l'epoca resti.
- `Vehicle::restart`, `Vehicle::resume` e `Vehicle::keep_history` **tengono** `session` (come `restart` tiene i campi dell'heartbeat): un ritorno dopo una perdita, anche con il TCP riaperto, è la stessa scheda finché l'identità non dice il contrario. Un collegamento nuovo (`reset`, `Vehicle::default()`) comincia una sessione nuova.
- `link.rs`: nel ramo del riavvio di `on_reboot` (dove `restart_vehicle` azzera già il veicolo) si chiama `self.vehicle.flight_rebooted()`: `armed_since = None`, tratto della traccia chiuso, `last_fix` resta. In `board_changed`, dopo `restart`, `self.vehicle.session = FlightSession::default()`. `forget_home()` non si chiama da nessuna parte: `restart` azzera già la casa (il cherry-pick adattato nel task 1 non chiama `forget_home` in `on_reboot`; la chiama solo il worker della linea del joypad).

- [x] **Passo 1:** prove che devono fallire:
  - `no_track_before_the_first_arming`: collegati disarmati con posizioni garantite → traccia vuota, `last_fix` sì; `arming_starts_the_timer_and_a_new_track`; `disarming_stops_the_timer_and_keeps_the_track` (la traccia dell'ultimo volo resta intera dopo il disarmo, fino al prossimo armamento);
  - `connecting_to_an_armed_vehicle_counts_but_has_no_start`: `arm_events` 1, `armed_since` `None`;
  - `repeated_armed_heartbeats_count_once`;
  - `the_track_ignores_unproven_positions`: posizioni senza il bit dell'EKF o a (0, 0) non entrano in traccia né in `last_fix`;
  - `the_track_grows_only_while_armed`; `points_closer_than_two_meters_are_skipped`; `a_jump_starts_a_new_segment` (600 m → due tratti);
  - `the_track_is_bounded`: 10 000 punti distanti 3 m → `len() ≤ 4096`, il primo e l'ultimo punto ci sono ancora;
  - `revision_grows_on_every_change`;
  - prova dell'orologio e buchi della traccia (revisioni): `a_silence_in_the_same_boot_keeps_the_timer` (4 s di silenzio, `armed_since` `None` dopo l'heartbeat, poi l'orologio avanti di 4,05 s → di nuovo quello del primo armamento), `the_clock_tolerance_is_one_second_each_way` (`Δ` +1000 e −1000 ms lo stesso avvio, +1001 si aspetta, −1001 un altro avvio), `a_late_reference_is_the_same_boot` (l'ultimo campione prima del silenzio arrivato 2 s tardi, il campione dal vivo dopo → lo stesso avvio), `a_reboot_in_a_silence_ends_the_timer_and_splits_the_track` (torna armata con l'orologio indietro: `None` anche dopo, `arm_events` 1, tratto nuovo), `a_reboot_keeps_waiting_even_when_the_new_clock_is_larger` (riferimento 40 s, ritorno dopo 120 s con l'orologio a 114 s: si aspetta per sempre; un armamento visto rifà il riferimento), `a_tcp_burst_returns_to_counting_within_the_burst` (campioni in coda, poi entro la tolleranza dentro la raffica, e il tempo resta per il resto del volo), `a_late_backlog_waits_for_a_live_sample`, `without_clock_evidence_the_timer_is_unknown`, `a_short_pause_needs_no_proof` (2,9 s), `a_hovering_drone_keeps_one_segment`, `a_gap_without_positions_starts_a_new_segment` (4 s senza posizione garantita → due tratti; 2,9 s → uno), `the_track_gap_is_the_position_validity`, `a_drifting_board_clock_after_hours_is_the_same_boot` (+50, +100 e −50 ppm dopo 3, 8 e 24 h di collegamento, silenzio di 4 s → lo stesso avvio), `a_reboot_after_hours_is_never_the_same_boot` (le stesse derive a 3, 8, 24 e 48 h, orologio nuovo vicino a 0 o oltre il riferimento → mai lo stesso avvio), `the_drift_band_cannot_hold_a_reboot` (8 h e 48 h);
  - in `link.rs` (tempo virtuale): `a_reopen_of_the_same_board_keeps_the_flight_session` (tempo «—» fino all'orologio, poi quello di prima), `a_quick_reopen_after_a_reboot_needs_the_clock_proof` (riapertura di 0,1 s dopo un riavvio, torna armata: «—» e tratto chiuso dall'orologio), `a_quick_reopen_of_the_same_boot_continues_after_the_proof`, `a_reopen_to_another_board_starts_a_new_session` (con la finestra prima dell'UID), `a_new_connection_starts_a_new_session`, `another_board_by_its_heartbeat_inherits_nothing`, `a_reboot_with_an_unproven_uid_starts_a_new_session`, `after_a_reboot_a_new_arming_has_its_start`;
  - in `tests/link.rs`, con la scheda scriptata: `a_link_return_keeps_the_session` (armata, 5 punti, silenzio fino a Lost, ritorno: `arm_events` 1 e traccia invariati, `armed_since` `None` finché l'orologio della scheda non prova lo stesso avvio, poi quello di prima); `a_reboot_ends_the_timer_and_keeps_the_track_visible` (`time_boot_ms` tornato indietro: `armed_since` `None`, `home` `None`, traccia con gli stessi punti, e un punto nuovo comincia un tratto nuovo); `a_new_board_inherits_nothing` (UID diverso: traccia vuota, `last_fix` `None`, `arm_events` 0).
- [x] **Passo 2:** `cargo test -p gc-core flight::session` e `--test link`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** le stesse prove più `vehicle::`, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: sessione di volo nel core (armamento, tempo, traccia limitata, ultima posizione nota)`.

### Task 6: Dati della schermata e avvisi

**File:** Modifica `flight/view.rs`, `flight/alerts.rs`.

**Interfacce:**
- Consuma: `Vehicle`, `LinkStats`, `LinkState`, `ParamStore`, `Download`, `StatusText`; task 1, 2, 3, 4, 5.
- Produce:

```rust
// flight/view.rs
pub const ATTITUDE_FRESH: Duration = Duration::from_millis(1000);
pub const POSITION_FRESH: Duration = Duration::from_millis(2000);
pub const HEARTBEAT_FRESH: Duration = Duration::from_secs(3);
#[derive(Default, Debug, Clone, Copy, PartialEq)]
pub struct FlightParams { pub battery_read: bool, pub batt_low_volt: Option<f32>, pub batt_crt_volt: Option<f32>, pub batt_capacity: Option<f32>,
    pub fs_ekf_thresh: Option<f32>, pub loiter_speed_ms: Option<f32>, pub mot_pwm_min: Option<f32>, pub mot_pwm_max: Option<f32> }
impl FlightParams { pub fn read(params: &ParamStore) -> FlightParams }
pub enum LinkPhase { Closed, Opening, Connected, Lost { secs: Option<u32> }, Failed }
pub enum Att { Fresh { newest: Attitude, drawn: Attitude }, Stale { age: Duration }, Missing }
pub enum Fix { Live(LatLon), Last { at: LatLon, wall: SystemTime, age: Duration }, None }
pub enum Remaining { Percent(u8), CapacityMismatch { board_mah: f32, profile_mah: f32 }, Unknown }
// `Variance` è quella del task 1 (`flight::telemetry::Variance`): non se ne fa un'altra.
pub enum EkfVerdict { Ok, Fault { which: Variance }, Over { which: Variance, value: f32, threshold: f32 }, NoVerdict { worst: f32 }, Missing }
pub struct FlightData {
    pub link: LinkPhase, pub copter: Option<bool>, pub custom_mode: Option<u32>, pub armed: Option<bool>,
    pub system_status: Option<u8>, pub armed_for: Option<Duration>,
    pub attitude: Att, pub heading_deg: Option<f32>,
    pub ground_speed: Option<f32>, pub rel_alt: Option<f32>, pub climb: Option<f32>,   // alt_target: task 20
    pub fix: Fix, pub home: Option<LatLon>, pub home_distance_m: Option<f32>, pub home_bearing_deg: Option<f32>,
    pub gps: Option<(u8, Option<u8>)>, pub gps_glitch: bool, pub loss_percent: Option<f32>,
    pub volt: Option<f32>, pub current_a: Option<f32>, pub consumed_mah: Option<f32>, pub remaining: Remaining,
    pub battery_unhealthy: bool, pub rc_unhealthy: bool, pub servo: Option<[u16; 4]>, pub ekf: EkfVerdict,
}
pub fn flight_data(link: &LinkStats, v: &Vehicle, p: &FlightParams, profile_capacity_mah: Option<f32>,
                   now: Instant) -> FlightData;
// flight/alerts.rs
pub const TEXT_WINDOW: Duration = Duration::from_secs(30);  pub const MAX_ROWS: usize = 4;  /* tolto il 04/12 con `fold` */
pub enum Alert { NoLink, LinkLost { secs: Option<u32> }, LinkFailed, Emergency, Failsafe, AttitudeStale { age: Duration }, AttitudeMissing,
    RcUnhealthy, EkfFault { which: Variance }, EkfOver { which: Variance, value: f32, threshold: f32 },
    BatteryCritical { volt: f32, threshold: f32 }, BatteryUnhealthy, BoardText { at: SystemTime, severity: u8, text: String },
    BatteryLow { volt: f32, threshold: f32 }, BatteryThresholdsUnread { volt: Option<f32> }, BatteryUnknown { low: bool, critical: bool },
    EkfMissing, GpsGlitch, NoFix { fix: Option<u8> } }
impl Alert { pub fn is_bad(&self) -> bool }     // falso per NoLink (grigio) e per gli ultimi sei (ambra)
pub fn alerts(d: &FlightData, p: &FlightParams, texts: &VecDeque<StatusText>, wall: SystemTime) -> Vec<Alert>;
/// Le righe da mostrare e, se sono troppe, gli avvisi che finiscono in «Altri avvisi».
pub fn fold(all: Vec<Alert>) -> (Vec<Alert>, Vec<Alert>);  // tolta il 04/12
```

**Regole da fissare** (spec §3, §6.6, §7):
- `FlightParams::read`: soglie solo con lo stato `Complete` o `Incomplete` con totale > 0; altrimenti tutte `None` e `battery_read` falso («non lette», mai quelle di una lettura di prima). `battery_read` vero con `Complete`, o con `Incomplete` se `BATT_LOW_VOLT` e `BATT_CRT_VOLT` sono arrivati tutti e due o `BATT_MONITOR` è arrivato a 0; altrimenti falso, e le due soglie della batteria `None` (una mancante può essere fra gli indici mai arrivati: non letta, mai spenta). Con `battery_read` una soglia della batteria `None` è spenta o assente sulla scheda. `loiter_speed_ms`: `LOIT_SPEED_MS` (m/s); il vecchio `LOIT_SPEED` non esiste sulla 4.8.0-dev e non si legge. Una soglia non finita (NaN, ±∞), 0 o meno → `None` (cioè vale solo con `v.is_finite() && v > 0.0`: un `v <= 0.0` lascerebbe passare il NaN, e con una soglia NaN ogni confronto è falso, cioè nessun avviso).
- `link`: `Disconnected` → `Closed`; `Connecting`, `WaitingForVehicle` → `Opening` al primo collegamento, `Lost` se la scheda è già stata sentita in questo collegamento (`last_heartbeat_at`, che solo un `Connect` nuovo azzera); `Lost` → `Lost` con la scheda già sentita, `Failed` senza (il primo TCP che non si apre: non si è perso niente); `secs` sono i secondi di `heartbeat_age`, `None` senza (la riapertura del TCP la azzera), mai «da 0 s»; `Failed` → `Failed`. Da non `Connected` niente sembra dal vivo: restano solo `copter`, `fix` come `Last` (o `None`) e `home` senza età finché il core la tiene (scade con HOME_POSITION, si dimentica alla riapertura del TCP); ogni altro campo è non noto (`Att::Missing`, `EkfVerdict::Missing`, `Remaining::Unknown`, `false`, `None`).
- `armed`, `copter`, `custom_mode`: come nel guscio, `None` finché l'heartbeat non dice il tipo. `system_status`: solo con `heartbeat_age` ≤ `HEARTBEAT_FRESH`.
- `attitude`: da `flight::smooth::attitude_at(&v.flight.attitude, now)` (task 3), che dà `Option<(Attitude, Duration)>` con `Attitude` = `vehicle::Attitude`. `None` (nessun campione, o l'ultimo con un angolo non finito) → `Missing`; `Some((drawn, age))` con `age` ≤ `ATTITUDE_FRESH` → `Fresh { newest, drawn }`, dove `newest` è `v.flight.attitude[1]` (un `AttSample`, finito, garantito da `Some`) portato ad `Attitude` con i suoi `roll`, `pitch`, `yaw`; oltre → `Stale { age }`. `heading_deg` solo se `Fresh`, dal `newest` di `Att::Fresh` (mai letto da `attitude[1]` direttamente) portato a 0-360.
- `ground_speed`, `rel_alt`, `climb`: posizione con età ≤ `POSITION_FRESH` **e** il bit dell'EKF della spec §3.3. Nessun obiettivo di quota: `FlightData` non ha `alt_target` finché il task 20 non lo aggiunge (nota del task 1).
- `armed_for`: `Some(now − armed_since)` solo con `armed == Some(true)` e `session.armed_since` noto; altrimenti `None`. Chi lo disegna guarda prima `armed`: `Some(false)` → «Disarmato: nessun volo in corso» (spec §3.1, §5.4), mai «—» o «0:00»; `Some(true)` con `armed_for` `None` → «—» (armamento non visto: già armata al collegamento, dopo un riavvio, dopo un silenzio senza la prova dell'orologio; spec §3.1), mai «Disarmato»; `None` → «—». Il core lo permette senza indovinare: `armed` dall'heartbeat, `armed_since` dalla sessione (task 5).
- `fix`: `Live` con `proven_position().and_then(|(lat, lon)| LatLon::from_e7(lat, lon))` ed età ≤ `POSITION_FRESH`; altrimenti `Last` da `session.last_fix`; altrimenti `None`. `home`: la stessa conversione da `Vehicle::home`; fuori da ±90° / ±180° è `None`. Distanza e direzione di casa solo con `Live` e `home`: `home_distance_m` = `distance_m(drone, casa) as f32`; `home_bearing_deg` = `bearing_deg(drone, casa).map(|b| b as f32)`, che è `None` quando la rotta non esiste (drone sopra casa, partenza da un polo) mentre la distanza c'è.
- La telemetria del volo si guarda a `now` con le scadenze del core (una copia di `v.flight` con `expire(now)`), anche fra un giro del worker e l'altro; gli altri campi del veicolo scadono con il worker.
- `remaining`: spec §6.6: percentuale o corrente non note → `Unknown`; poi, con `BATT_CAPACITY` e la capacità del profilo tutte e due note (finite e > 0), diverse → `CapacityMismatch`, uguali → `Percent`; una delle due non nota → `Unknown`. `ekf`: spec §3.3 (`Fault` con una varianza non finita; `Ok` sotto la soglia; `Over` con la varianza più alta fra quelle che la raggiungono; `NoVerdict` senza soglia; `Missing` senza messaggio). Il giudizio passa **solo** da `Ekf::worst()` ed `Ekf::over(soglia)` del task 1, mai da un confronto diretto (con un NaN un `>=` diretto darebbe falso, cioè un «Ok» falso): prima `worst()`; se il suo valore non è finito → `Fault { which }`, con o senza soglia (un guasto del filtro, non un «non noto» e non un numero); poi, con una soglia finita e > 0, `over` → `Over` o `Ok`; ogni altra soglia (`None`, NaN, ±∞, 0 o meno: anche in uno `FlightParams` costruito a mano, non solo da `FlightParams::read`) → `NoVerdict { worst }` con `worst().1`, che così è sempre finito. `Over` e `NoVerdict` portano quindi solo numeri. `NoVerdict { worst }` è il numero che la riga di stato del task 16 scrive senza verdetto (spec §3.3): c'è durante ogni scaricamento dei parametri e dopo ogni riavvio, e non è mai un «Ok». Negli avvisi `Fault` → `EkfFault { which }`, alla riga 7 della spec §7 come `EkfOver` (rosso).
- `rc_unhealthy`, `battery_unhealthy`: bit presente e abilitato e non sano, con `sensors_seen`.
- `alerts`: l'ordine è quello della tabella della spec §7 (con le righe 2b, 5b, 11b, 11c). `NoLink` solo con `Closed`, `LinkLost` con `Lost`, `LinkFailed` con `Failed`, niente con `Opening`; `AttitudeStale` ed `EkfMissing` solo con `Connected`; `NoFix` solo da armato (voluto: da disarmati il fix è sempre nella riga di stato e nella barra in alto, e al banco senza fix l'avviso sarebbe fisso; spec §7); `BoardText`: gravità ≤ 3 e `at` negli ultimi `TEXT_WINDOW`, i due più recenti, il più recente prima; `BatteryLow` non compare insieme a `BatteryCritical`. Un dato non noto non spegne un avviso come se fosse buono: da collegati `Att::Missing` → `AttitudeMissing` (riga 5, «Assetto non disponibile.», come nell'HUD del task 12); da collegati, `!battery_read` → `BatteryThresholdsUnread { volt }` (riga 11b, nessun tempo di grazia); da collegati, `battery_read`, tensione non nota con almeno una soglia della batteria valida → `BatteryUnknown { low, critical }` (riga 11c); da armati, GPS non noto → `NoFix { fix: None }` («Stato del GPS non ricevuto.»). Testi e nomi brevi nella spec §7. `system_status` e i bit di salute di SYS_STATUS senza dato non danno avviso (spec §3.1).
- (tolto il 04/12) `fold`: fino a `MAX_ROWS` avvisi → tutti nelle righe; di più → le prime tre nelle righe e gli altri nel resto.

- [x] **Passo 1:** prove che devono fallire (ognuna costruisce un `Vehicle` con `apply` e istanti da una base):
  - `stale_attitude_is_not_drawable`: campione di 1,1 s fa → `Att::Stale`, `heading_deg` `None`; di 0,9 s → `Fresh`;
  - `a_non_finite_attitude_is_missing`: ultimo campione con la prua NaN → `Att::Missing`, `heading_deg` `None`;
  - `speed_and_altitude_need_their_ekf_bits`: senza il bit 2 la velocità è `None` e la quota (bit 32) c'è; senza EKF_STATUS_REPORT sono `None` tutte e tre;
  - `a_position_older_than_two_seconds_becomes_the_last_known_one`: `Fix::Last` con l'età giusta;
  - `home_distance_needs_a_live_fix_and_a_home`: 100 m a nord di casa → 100 ± 0,5 m, direzione di casa 180°;
  - `remaining_is_hidden_on_a_capacity_mismatch`: `BATT_CAPACITY` 3300 e profilo 5000 → `CapacityMismatch`; uguali → `Percent(62)`; corrente non nota → `Unknown`;
  - `a_non_finite_variance_is_a_filter_fault`: posizione orizzontale NaN e le altre 0,1 → `Fault { PosHoriz }` con soglia 0,8 e senza soglia, mai `Ok` né `NoVerdict`; lo stesso con +∞; negli avvisi `EkfFault { PosHoriz }`;
  - `the_ekf_verdict_uses_the_board_threshold`: 0,3 con soglia 0,8 → `Ok`; bussola 0,9 → `Over { Compass, 0,9, 0,8 }`; senza parametro → `NoVerdict { worst: 0,9 }`; `fs_ekf_thresh: Some(NaN)` (uno `FlightParams` costruito a mano), `Some(+∞)` e `Some(0,0)` con varianze 0,3 → `NoVerdict { worst: 0,3 }`, mai `Ok`;
  - `params_count_only_after_a_finished_read`: durante lo scaricamento tutto `None`; `LOIT_SPEED_MS` 12,5 → 12,5, il solo `LOIT_SPEED` 1250 → `None`; `BATT_CRT_VOLT` 0 → `None`; `FS_EKF_THRESH` NaN e `BATT_LOW_VOLT` +∞ → `None`;
  - `system_status_needs_a_fresh_heartbeat`;
  - `armed_without_a_seen_start_is_a_dash_not_disarmed`: collegati a una scheda già armata → `armed` `Some(true)`, `armed_for` `None`; disarmata → `armed` `Some(false)`, `armed_for` `None`; armata davanti a G-Controller 65 s fa → `armed_for` 65 s;
  - `alerts_come_in_the_spec_order`: collegamento perso + failsafe + batteria bassa → in quest'ordine;
  - `low_and_critical_battery_do_not_show_together`;
  - `only_recent_severe_texts_are_alerts`: gravità 4 no; gravità 2 di 31 s fa no; tre di gravità 2 recenti → due;
  - `five_alerts_fold_into_three_rows_and_the_rest`;
  - `only_link_and_amber_alerts_are_not_bad`; `missing_data_while_connected_is_an_alert_not_silence`; `an_armed_drone_without_a_3d_fix_is_an_alert` (GPS non noto → `NoFix { fix: None }`, fix 2 → `Some(2)`, da disarmati mai);
  - revisione 1: `every_alert_in_the_spec_order`, `a_link_that_is_not_working_is_never_silent`, `a_lost_link_raises_no_data_alert`, `battery_thresholds_not_read_are_an_alert`, `health_bits_need_present_enabled_and_unhealthy`, `ok_and_no_verdict_raise_no_alert`, `an_emergency_heartbeat_is_an_alert`, `an_ekf_over_the_threshold_and_a_gps_glitch_are_alerts`; in `view`: `a_lost_link_shows_nothing_live`, `the_heading_is_never_minus_zero_or_360`; i confini (gravità 3, 30 s, tensione alla soglia, 1000 ms, 2000 ms) nelle prove che ci sono; in `vehicle`: `sys_status_voltage_needs_a_battery_monitor` (la tensione di SYS_STATUS vale solo con il bit BATTERY presente e abilitato);
  - revisione 2: `battery_thresholds_count_as_read_only_when_they_arrived` (`Incomplete` con una soglia mancante e `BATT_MONITOR` 4 → non lette; `BATT_MONITOR` 0 → lette e spente; `BATT_MONITOR` non arrivato → non lette; `Complete` con `BATT_MONITOR` 0 → lette); `Lost` con la scheda mai sentita → `Failed` (`system_status_needs_a_fresh_heartbeat`, `a_link_that_is_not_working_is_never_silent`, che usa i parametri non letti: da non collegati niente riga 11b); abilitato ma non presente → nessuna tensione (`sys_status_voltage_needs_a_battery_monitor`).
- [x] **Passo 2:** `cargo test -p gc-core flight::view flight::alerts`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: dati della schermata di volo con le regole di freschezza, e avvisi`.

### Task 7: Disposizione della pagina e dell'HUD

**File:** Modifica `flight/layout.rs`.

**Interfacce (produce):**

```rust
#[derive(Debug, Clone, Copy, PartialEq)] pub struct Box2 { pub x: f32, pub y: f32, pub w: f32, pub h: f32 }
impl Box2 { pub fn right(&self) -> f32;  pub fn bottom(&self) -> f32;  pub fn intersects(&self, o: &Box2) -> bool;  pub fn contains(&self, o: &Box2) -> bool }
#[derive(Debug, Default, Clone, Copy, PartialEq)] pub struct Split { pub map_w: Option<f32>, pub hud_h: Option<f32> }
pub const GAP: f32 = 14.0;  pub const HUD_MIN: f32 = 140.0;  pub const FRAME_MIN_W: f32 = 794.0;   // 240 + 14 + 540 (task 11c)
pub const DIAL_MIN: f32 = 84.0;                                       // task 13
// privati (senza consumatori fuori dal modulo): RIGHT_MIN 540, MAP_MIN 240, GAUGES_ROOM 300, GAUGES_MIN 216,
// SLACK 1/16 (quanto sotto i minimi `hud` e `gauge_cells` accettano ancora), SIDE_MAX 100 000
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PageLayout { pub left: Box2, pub v_split: Box2, pub hud: Box2, pub h_split: Box2, pub gauges: Box2 }
// `left` è la colonna sinistra, non la mappa: in cima ha la riga di stato della pagina
// (task 11a); la mappa vera la calcola `pages/volo.rs::map_rect(left, altezza della riga)`.
// `h_split` e `gauges` ci sono sempre: la cornice c'è da 370 px d'altezza (`FRAME_MIN_H` = 140 + 14 + 216), sotto `None` (giro di correzione 1 del task 16).
pub fn page(area: Box2, split: Split) -> Option<PageLayout>;          // None: la cornice non ci sta
pub fn map_w_from_pointer(area: Box2, x: f32) -> Option<f32>;         // limitata come in `page`; None senza cornice o con x non finito
pub fn hud_h_from_pointer(area: Box2, y: f32) -> Option<f32>;         // None anche sotto 370 px (`FRAME_MIN_H`)
pub fn gauge_cells(gauges: Box2) -> Option<[Box2; 8]>;                // 4 + 4 dal 09/12/2026 (prima 3 + 3), GAUGE_GAP fra le celle; None sotto 540 × 216 (meno SLACK)
#[derive(Debug, Clone, Copy, PartialEq, Eq)] pub enum FrameView { Parts, Blank, TooSmall }
pub fn frame_view(fits: bool, rail_settled: bool) -> FrameView;       // task 11c: con la cornice Parts; senza, Blank a binario in movimento, TooSmall a binario fermo
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HudLayout { pub px_per_deg: f32, pub ladder: Box2, pub heading_box: Box2, pub heading_tape: Option<Box2>,
    pub roll_radius: Option<f32>, pub speed_tape: Box2, pub speed_box: Box2, pub alt_tape: Box2, pub alt_box: Box2,
    pub vario_box: Box2, pub vario_bar: Box2, pub speed_label: Box2, pub alt_label: Box2,
    pub corners: Option<(Box2, Box2)>, pub home: Option<Box2>, pub video_tag: Option<Box2>,
    pub aircraft: Box2, pub ladder_clip: LadderClip }   // aereo: (c.x − 48, c.y − 4, 96, 16)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LadderClip { pub window: Box2, pub keep_out: Box2, pub center: (f32, f32), pub arc: Option<(f32, f32)> }
impl LadderClip { pub fn contains_point(&self, x: f32, y: f32) -> bool;  pub fn contains_box(&self, b: &Box2) -> bool }
pub const ROLL_TICK: f32 = 14.0;  pub const ROLL_INDEX: f32 = 10.0;  pub const LADDER_CLEAR: f32 = 8.0;   // task 12
pub fn hud(w: f32, h: f32) -> Option<HudLayout>;  // coordinate relative all'angolo in alto a sinistra dell'HUD; None sotto 540 × 140 (meno SLACK)
```

**Pagina** (spec §2.4), con W e H dell'area (le formule sono quelle di `pages/volo.rs::parts` del task 11a, che il task 11c sostituisce con questa funzione): `map_w = clamp(split.map_w o min(H, W − 554), 240, W − 554)` (la larghezza della colonna `left`); colonna destra `W − map_w − 14`; `hud_h = clamp(split.hud_h o colonna × 9/16, 140, max(140, H − 314))`; strumenti `H − hud_h − 14`. Se gli strumenti verrebbero sotto 178 px: `gauges = None` e l'HUD prende tutta la colonna (non succede alla finestra minima: lo dice una prova).

**Quello che non ci sta non si mette** (deciso dal proprietario: nessuna parte sopra un'altra o fuori dall'area, mai un rettangolo vuoto o rovesciato; la funzione lo dice): `page` dà `None` se l'area è più stretta di 794 px (240 + 14 + 540), più bassa di 140, non finita o oltre 100 000 px; `hud` dà `None` sotto 540 × 140, dove la sua disposizione non è dimostrata (a 486 di larghezza la scala di beccheggio entra nell'etichetta della velocità). Un valore salvato in `Split` non finito vale `None` (misura iniziale). `page` calcola prima i lati, con i minimi esatti (colonna limitata a 540 anche dopo l'arrotondamento, HUD 140, strumenti 178), poi le posizioni: le parti allineate a destra e in basso partono dal bordo dell'area e gli ulp persi con le coordinate non diadiche (scale 1,25 e 1,5) finiscono nelle fasce dei divisori. Così nessuna parte esce dall'area o entra nella vicina, e quello che `page` dà lo accettano sempre `hud` e `gauge_cells` (prova su ogni cornice, anche a k/1,25 e k/1,5 px). `hud` e `gauge_cells` tollerano in più `SLACK` = 1/16 px sotto i minimi, per la conversione nei rettangoli di egui dei task 12 e 13 (`max − min`). Che cosa la pagina mostra senza cornice lo decide `frame_view` (task 11c; spec §2.3, §2.4, §7): le parti appena la cornice ci sta, solo il fondo mentre il binario si stringe, la riga «troppo piccola» a binario fermo.

**HUD**, con c = (w/2, h/2):

| Elemento | Rettangolo | C'è se |
|---|---|---|
| `heading_tape` | x c.x − tw/2 − 8, y 8, larghezza tw + 16, altezza 32; tw = min(560, 0,36 w) | h ≥ 196 |
| `heading_box` | 62 × 26, centrata in x; y 11 con il nastro, 8 senza | sempre |
| `roll_radius` | min(0,36 h, h/2 − 62), e in più l'arco con le tacche (14 px) a 8 px almeno dai nastri, dalle loro etichette e dagli angoli (vedi sotto) | h ≥ 196 |
| `speed_tape` | x xl − 64, y h/4, 64 × h/2; xl = max(96, 0,1 w) | sempre |
| `alt_tape` | x xr, y h/4, 64 × h/2; xr = min(w − 96, 0,9 w) | sempre |
| `speed_box`, `alt_box` | 64 × 32 sul nastro, centrate su c.y | sempre |
| `vario_box` | x xr, y c.y + 18, 64 × 20 | sempre |
| `vario_bar` | x xr + 70, y c.y − 0,2 h, 6 × 0,4 h | sempre |
| `speed_label` | x 12, y h/4 − 20, 140 × 14 | sempre |
| `aircraft` | (c.x − 48, c.y − 4, 96, 16): ali, punto centrale e linee di 3,5 px dentro | sempre |
| `ladder_clip` | dove la scala di beccheggio si disegna: dentro `ladder`, fuori dall'aereo + 8 px e, con l'arco, nel disco di raggio r − 10 − 8 o sotto y = c.y − (r − 10)/2 + 8 (l'indice, alto 10 px, è il punto più basso dell'arco a ±60°) | sempre (la parte dell'arco con l'arco) |
| `alt_label` | x w − 152, y h/4 − 20, 140 × 14 (testo allineato a destra) | sempre |
| `corners` | sinistro (22, 12, 190, 62); destro (w − 212, 12, 190, 50) | w ≥ 760 e h ≥ 400 |
| `home` | (c.x − 60, h − 88, 120, 42) | h ≥ 300 |
| `video_tag` | (12, h − 40, 300, 28) | h ≥ 260 |
| `ladder` | x 0,3 w, larghezza 0,4 w; da y = max(0,16 h, 46) a y = min(0,84 h, fondo), con fondo = h − 92 se h ≥ 300, h − 46 se h ≥ 260, altrimenti h | sempre |

`px_per_deg = h / 50`.

**Raggio dell'arco di rollio, corretto dalla prova** (Passo 3): con la sola formula della spec l'arco esce dal suo posto in due casi. HUD alto e stretto (540 × 700, divisore trascinato): 0,36 h = 252 e l'arco a ±60° passa sopra i nastri; il raggio si ferma dove l'estremo con la tacca resta 8 px prima del nastro: (c.x − xl − 8) / sin 60° − 14 (a 540 × 700: 177,7). Da circa 400 a 460 px d'altezza a 540 di larghezza: la tacca a 45° arriva a 7 px dall'etichetta della velocità (a 540 × 432); il raggio si ferma 8 px + la tacca prima del punto più vicino delle due etichette e dei due angoli (a 540 × 432: 142,1 invece di 154). Ai 196 px del primo arco il raggio resta 36.

- [x] **Passo 1:** prove che devono fallire:
  - `default_layout_at_the_start_window`: area 1268 × 746 → mappa 714, HUD 540 × 303,75, strumenti alti 428,25;
  - `default_layout_at_the_minimum_window`: 908 × 526 → mappa 354, HUD 540 × 212, strumenti 300;
  - `layout_with_four_alert_rows_and_a_tall_footer`: 908 × 362 → HUD 140, strumenti 208;
  - `below_370_the_frame_is_not_placed` (giro di correzione 1 del task 16; prima `below_332_the_gauges_go`): 908 × 369 → `None`, 908 × 370 → strumenti alti 216 (`GAUGES_MIN`), da 370 a 700 gli strumenti non scendono sotto 216 e l'HUD sotto 140;
  - `a_wide_screen`: 1828 × 966 → mappa 966, colonna 848, HUD 477;
  - `saved_sizes_are_clamped`: `map_w` 50 → 240; 5000 → W − 554; `hud_h` 10 → 140; 5000 → H − 314;
  - `pointer_drags_use_the_same_limits`;
  - `the_parts_tile_the_area`: per le cinque aree sopra, i rettangoli stanno nell'area, non si toccano e lasciano 14 px fra loro;
  - `gauge_cells_are_three_by_two`;
  - `hud_elements_by_size`: (540, 140) → niente nastro di rotta, arco, casa, etichetta, angoli; (540, 196) → nastro e arco con raggio 36; (540, 260) → etichetta; (540, 304) → casa; (760, 400) → angoli; (759, 400) e (760, 399) → niente angoli;
  - `hud_layout_never_overlaps`: per w in {540, 654, 760, 1204} e h in {140, 196, 212, 260, 304, 400, 432, 700}: ogni rettangolo sta in (0, 0, w, h); non si toccano fra loro il blocco della rotta, il nastro della velocità con la sua etichetta, il nastro della quota con etichetta, finestrella e barra del variometro, i due angoli, casa, l'etichetta del video; `ladder` non tocca il blocco della rotta, i nastri, gli angoli, casa né l'etichetta; il punto più alto dell'arco di rollio con la sua tacca (c.y − raggio − 14) sta almeno 8 px sotto il blocco della rotta, e l'arco con le tacche resta a 8 px almeno da ogni elemento;
  - in più (le misure che il proprietario chiede a ogni misura, con valori strani compresi): `odd_saved_sizes_fall_back_to_the_start_sizes`, `a_frame_that_does_not_fit_is_not_placed` (793 × 526, 908 × 139, 0 × 0, negativi, NaN, infiniti, 10⁶ → `None`, anche dai due puntatori), `every_page_size_is_tiled_without_overlaps` (a griglia da 0 a 2600 × 1500, con tre origini e le misure salvate più strane: dentro l'area, nessuna sovrapposizione, i minimi, gli strumenti sempre (la cornice da 370), le celle dentro gli strumenti), `the_ladder_follows_the_spec_window`, `every_hud_size_keeps_its_elements_apart` (a griglia da 0 a 2400 × 1600: le regole di `hud_layout_never_overlaps`, `None` sotto 540 × 140), `a_tall_narrow_hud_keeps_the_roll_arc_off_the_tapes`, `odd_hud_sizes_place_nothing`, `boxes_touching_on_a_side_do_not_intersect` (anche con lati infiniti);
  - giro di correzione 1: `non_dyadic_coordinates_keep_the_minimums` (907,2 × 526 con origine (77,6, 60) → colonna 540 esatta; griglie a k/1,25 e k/1,5 px con origini non diadiche); in ogni cornice di ogni prova `hud` e `gauge_cells` accettano le misure date da `page`, anche rilette come `max − min`; `the_frame_shows_parts_blank_or_too_small` (i quattro casi di `frame_view` e i tre veri: 740 × 526 in movimento → fondo, 908 × 526 → parti, 908 × 130 fermo → «troppo piccola»); nelle griglie i vertici dei tratti lineari (w 960, 1555,6; h 287,5, 352, 575) e le misure meno `SLACK`; in `check_hud` ogni coppia di elementi, fuori dalle quattro sovrapposizioni volute (finestrelle sul loro nastro); in `hud_layout_never_overlaps` le misure vere 540 × 303,75, 563 × 331, 848 × 477;
  - giro di correzione 2: `the_pitch_ladder_never_crosses_the_roll_arc_or_the_aircraft` (alle misure di `hud_layout_never_overlaps`, a quelle vere, ai vertici e con `SLACK` tolto: linee ogni 5° da −30° a +30°, beccheggio da −30° a +30° a passi di 1°, rollio 0 e ±45°: ogni punto che `ladder_clip` permette sta a 8 px almeno dall'arco, dalle tacche, dall'indice in ogni posto e dall'aereo; ogni numero 28 × 14 che `contains_box` accetta è tutto permesso e a 8 px da tutto; la scala si vede sempre almeno in basso); in `check_hud` il simbolo dell'aereo fra gli elementi che non si toccano e l'indice fra i punti dell'arco a 8 px da tutto; il confine di `SLACK` in `gauge_cells_are_three_by_two`; aree con l'angolo dentro ma i bordi oltre 100 000 → `None`, e al limite esatto la cornice c'è e `gauge_cells` la accetta; nella griglia non diadica i divisori trascinati (puntatori a k/1,25 e k/1,5).
- [x] **Passo 2:** `cargo test -p gc-core flight::layout`: FAIL. **Passo 3:** implementa. Se una misura della tabella fa fallire `hud_layout_never_overlaps`, correggi la misura e scrivilo nel rapporto del task: vale la prova.
- [x] **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: disposizione della schermata di volo e dell'HUD, provata a ogni misura`.

### Task 8: Tessere: servizi, cache HTTP, coda

**File:** Modifica `flight/tiles.rs`.

**Interfacce:**
- Consuma: `TileId` (task 2).
- Produce:

```rust
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)] pub enum Layer { Streets, Satellite }
#[derive(Debug)] pub struct Provider { pub host: &'static str, pub folder: &'static str, pub ext: &'static str,
    pub attribution: &'static str, pub link: &'static str, pub needs_key: bool,
    /// Per quanto vale una tessera se la risposta non dice niente sulla cache; `None` = non va su disco.
    pub fallback_fresh_s: Option<u64> }
pub fn provider(layer: Layer) -> &'static Provider;
pub fn tile_path(layer: Layer, t: TileId) -> String;               // senza la chiave
pub fn cache_file(layer: Layer, t: TileId) -> String;              // relativo alla cartella della cache, con «/»
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CacheMeta { pub stored_s: u64, pub fresh_s: u64, pub stale_if_error_s: u64, pub etag: Option<String> }
#[derive(Debug, Clone, Copy, Default)]
pub struct CacheHeaders<'a> { pub cache_control: Option<&'a str>, pub age: Option<&'a str>, pub etag: Option<&'a str>,
    pub expires: Option<&'a str>, pub date: Option<&'a str> }       // valori grezzi, più righe unite con «, »
pub fn cache_meta(layer: Layer, h: &CacheHeaders, now_s: u64) -> Option<CacheMeta>;   // None = non si scrive su disco
impl CacheMeta { pub fn is_fresh(&self, now_s: u64) -> bool;        // età < fresh_s
                 pub fn usable_on_error(&self, now_s: u64) -> bool; // età < fresh_s + stale_if_error_s
                 pub fn to_line(&self) -> String;  pub fn from_line(s: &str) -> Option<CacheMeta>;
                 /// Dopo un 304: allunga solo con il suo max-age, se no tiene o accorcia; None = file e foglietto si cancellano.
                 pub fn revalidated(&self, layer: Layer, h: &CacheHeaders, now_s: u64) -> Option<CacheMeta>; }
#[derive(Debug, Clone, Copy, PartialEq, Eq)] pub enum Outcome { Ok, NotModified, Missing, Rejected(u16), Busy(u16), Network, Invalid }
pub fn outcome_of_status(layer: Layer, status: u16, is_image: bool) -> Outcome;
#[derive(Debug, Clone, Copy, PartialEq)] pub enum HostState { Ok, Offline, Paused { status: u16, until: Instant }, KeyRejected { status: u16 }, Invalid }
pub const MAX_IN_FLIGHT: usize = 2;  pub const MIN_START_GAP: Duration = Duration::from_millis(125);
#[derive(Debug, Default)] pub struct Scheduler { /* privato */ }
impl Scheduler {
    pub fn new() -> Scheduler;
    pub fn want(&mut self, layer: Layer, visible: &[TileId], have: &dyn Fn(TileId) -> bool);   // sostituisce la coda
    pub fn next(&mut self, now: Instant) -> Option<(Layer, TileId)>;
    pub fn done(&mut self, layer: Layer, t: TileId, outcome: Outcome, now: Instant);
    pub fn key_changed(&mut self);                                   // toglie KeyRejected
    pub fn state(&self, layer: Layer, now: Instant) -> HostState;
}
pub const DISK_MAX: u64 = 200 * 1024 * 1024;  pub const DISK_KEEP: u64 = 160 * 1024 * 1024;
/// I file da togliere, dai più vecchi, perché il totale scenda a DISK_KEEP; vuoto se il totale è ≤ DISK_MAX.
pub fn evictions(files: &[(String, u64 /* byte */, u64 /* stored_s */)]) -> Vec<String>;
```

**Valori** (spec §8, §9.7):
- Strade: host `tile.openstreetmap.org`, percorso `/{z}/{x}/{y}.png`, cartella `osm`, attribuzione «© OpenStreetMap contributors», collegamento `https://www.openstreetmap.org/copyright`, senza chiave, ripiego 604 800 s.
- Satellite: host `ibasemaps-api.arcgis.com`, percorso `/arcgis/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}` (**riga prima della colonna**), cartella `esri`, estensione `jpg`, attribuzione «Powered by Esri · Esri, Maxar, Earthstar Geographics, and the GIS User Community», collegamento `https://www.esri.com`, con chiave, ripiego `None`.
- `cache_file`: `<cartella>/<z>/<x>/<y>.<ext>` per tutti e due.
- `cache_meta`: `no-store` → `None`. Durata e regole come in «Fissato nel task 8» qui sotto: `no-cache` → 0; `max-age=N` → N; altrimenti `Expires`; altrimenti 0 con un Cache-Control; il ripiego del servizio (o `None`) solo senza Cache-Control e senza `Expires`. `fresh_s` = durata − età, mai sotto 0. `stale-if-error=N` → N, altrimenti 0; con `must-revalidate` o `no-cache` sempre 0.
- `outcome_of_status`: 200 con immagine → `Ok`; 200 senza immagine → `Rejected(200)` per Satellite, `Invalid` per Strade; 304 → `NotModified`; 404 → `Missing`; 401, 403, 498, 499 → `Rejected`; 429 e 500-599 → `Busy`; il resto → `Busy`.
- Coda: `want` tiene in coda solo le tessere di `visible` che `have` non ha e che non sono già in volo, nell'ordine dato. `next`: niente se ci sono già due richieste in volo, se dall'ultima partenza verso quel servizio sono passati meno di 125 ms, se il servizio è fermo, o se la tessera aspetta il suo ritardo.
- Ritardi: una tessera con `Network` o `Busy` si riprova dopo 30 s, poi 60, 120, 240, 300, 300. Tre `Network` di fila → `Offline` per 30 s, poi una tessera di prova. `Busy(429)` → `Paused` 5 min; `Rejected` per Strade → `Paused` 10 min; `Rejected` per Satellite → `KeyRejected` fino a `key_changed`; `Invalid` → `Invalid` per 5 min; `Missing` → la tessera non si chiede più in questa sessione. Un `Ok` toglie `Offline`.
- Fissato nel task 8 (sempre la lettura più prudente: meno disco, meno richieste):
  - `now_s` e `stored_s` sono secondi dell'epoca Unix: il foglietto deve valere anche alla sessione dopo. Un `now_s` prima di `stored_s` non è né fresco né usabile in caso d'errore.
  - Cache-Control letto come cache privata (RFC 9111): `s-maxage` e `proxy-revalidate` non contano; `public`, `private` (anche con un elenco di campi) e `stale-while-revalidate` non cambiano niente. `no-cache` (anche con un elenco di campi) → fresca 0 ed errore 0, anche con `max-age`. Durata: `no-cache` → 0; poi `max-age` (vince su `Expires`, RFC 9111 §5.3); poi `Expires − Date` (o `Expires − now_s` senza `Date`), al più 2^31, per tutti e due i servizi; poi 0 con un Cache-Control; il ripiego del servizio solo senza Cache-Control e senza `Expires`. Un `Expires` che serve e non si legge (solo IMF-fixdate: i due formati obsoleti di RFC 9110 §5.6.7 non si leggono; `0`, `-1`, fuso non `GMT`, data impossibile o prima del 1970, giorno della settimana sbagliato), non dopo `Date`, o con un `Date` illeggibile → `None`. L'età (RFC 9111 §4.2.3) è la maggiore fra `Age` e `now_s − Date` (un `Date` nel futuro conta 0); un `Date` presente e illeggibile → `None` anche con `max-age`. L'età consuma prima la freschezza e poi la finestra d'errore.
  - Nomi delle direttive senza maiuscole/minuscole, valori anche fra virgolette. Un Cache-Control vuoto, con la sintassi rotta, con un numero che non è di sole cifre o con `max-age`/`stale-if-error` ripetuti, e un `Age` che non è di sole cifre → `None` (niente disco). Un numero oltre 2^31 vale 2^31 (RFC 9111 §1.2.2). Un `ETag` malformato si scarta (la tessera si tiene); il foglietto è `<stored_s> <fresh_s> <stale_if_error_s> <etag o ->`, e `from_line` rifiuta tempi oltre 2^31.
  - 304: la regola è «un 304 allunga la vita solo con il suo `max-age`; in ogni altro caso la tiene o l'accorcia; nel dubbio si riscarica» (più stretta di RFC 9111 §4.3.4, apposta). Un `Cache-Control` del 304 con `max-age` (senza `no-store` né `no-cache`) fa ripartire la vita da `now_s` come per un 200: fresca per `max-age` meno l'età del 304 (la maggiore fra `Age` e `now_s − Date`), finestra d'errore solo dal suo `stale-if-error`. Altrimenti le nuove fini (freschezza e finestra d'errore) sono le minori fra quelle assolute di prima e quelle che le intestazioni del 304 darebbero da `now_s`: un `Expires` più tardo non allunga, `no-cache` dà fresca 0, senza intestazioni restano le fini di prima. `None` con `no-store`, con un `ETag` non identico byte per byte a quello salvato (stessa forma debole/forte; assente con uno salvato; malformato), con `now_s < stored_s`, o con `Age`, `Date` o `Expires` illeggibili. Senza `ETag` da tutte e due le parti va bene.
  - Tessere mancanti (404) ricordate al più 4096, esce la più vecchia.
  - `MAX_IN_FLIGHT` vale per tutti e due i servizi insieme (il motore ha due thread di rete). `want` sostituisce anche la coda dell'altro livello e scarta le tessere fuori dagli zoom 3-19 o dal mondo; una tessera fallita torna in coda solo se è ancora nella vista.
  - Ogni `Busy` ferma il servizio (la spec §9.6 mette i 5xx nello stato «nuove richieste fra N min»): 429 per 5 min, gli altri per 30 s, 60, … 300 di fila; una pausa più corta non accorcia una più lunga. Qualunque risposta (non solo `Ok`) toglie `Offline`: il servizio ha risposto.

- [x] **Passo 1:** prove che devono fallire:
  - `paths`: Strade (17, 69537, 46923) → `/17/69537/46923.png`; Satellite → `/arcgis/rest/services/World_Imagery/MapServer/tile/17/46923/69537`; file `osm/17/69537/46923.png` e `esri/17/69537/46923.jpg`;
  - `the_osm_headers_of_today`: `max-age=92720, stale-while-revalidate=604800, stale-if-error=604800` con `Age: 2131` → fresco per 90 589 s, 604 800 in caso d'errore;
  - `no_store_is_never_stored`; `esri_without_headers_is_never_stored`; `osm_without_headers_keeps_seven_days`;
  - `must_revalidate_forbids_stale_use`: `max-age=0, must-revalidate` → fresco 0, errore 0;
  - `freshness_edges`: arrivata a 1000, fresca 100, errore 50: a 1099 fresca; a 1100 no; a 1149 usabile in caso d'errore; a 1150 no;
  - `meta_line_round_trips`, `a_broken_meta_line_is_none`;
  - `statuses`: i casi dell'elenco sopra, uno per uno;
  - `only_visible_tiles_are_wanted`: 30 tessere volute, due partite, poi `want` con altre 9: `next` non restituisce mai una tessera fuori dalle 9; quelle che `have` ha non partono;
  - `two_in_flight_and_a_gap_between_starts`;
  - `backoff_doubles_to_five_minutes`: 30, 60, 120, 240, 300, 300;
  - `three_network_failures_put_the_host_offline_for_thirty_seconds`;
  - `too_many_requests_pause_five_minutes`; `an_osm_refusal_pauses_ten_minutes`;
  - `a_rejected_key_stops_esri_until_the_key_changes`, e Strade continua;
  - `evictions_remove_the_oldest_down_to_160_mb`;
  - in più, per le regole fissate nel task: `providers`, `the_paths_carry_no_key`, `cache_files_never_leave_the_cache_folder`, `esri_with_a_max_age_is_stored_for_that_long`, `no_cache_means_revalidate_every_time`, `a_header_without_a_lifetime_gets_no_fallback`, `shared_cache_directives_do_not_apply_to_us`, `directives_are_case_insensitive_and_may_be_quoted`, `a_malformed_header_never_reaches_the_disk`, `huge_numbers_are_capped_at_two_to_the_thirty_one`, `age_eats_freshness_then_the_error_window`, `a_malformed_age_never_reaches_the_disk`, `only_a_well_formed_etag_is_kept`, `an_etag_that_would_break_the_line_is_not_written`, `a_tile_in_flight_is_not_queued_twice`, `tiles_outside_the_zoom_range_or_the_world_are_never_asked`, `a_new_want_drops_the_other_layer`, `a_failed_tile_waits_while_the_others_go_on`, `any_answer_from_the_host_ends_offline`, `a_short_pause_never_cuts_a_longer_one`, `invalid_tiles_stop_the_host_five_minutes`, `a_missing_tile_is_never_asked_again`, `done_for_a_tile_not_in_flight_changes_nothing`, `nothing_is_evicted_up_to_200_mb`, `evictions_break_ties_by_name_and_never_overflow`, `http_dates_are_read_exactly`, `unreadable_http_dates_are_none`, `expires_without_cache_control_is_honoured`, `max_age_wins_over_expires`, `an_unreadable_expires_is_never_stored`, `a_past_expires_is_never_stored`, `a_304_without_headers_never_extends_the_lifetime`, `a_304_with_another_etag_deletes`, `a_304_with_a_malformed_etag_deletes`, `the_date_ages_a_response_without_age`, `days_since_epoch_has_no_hidden_preconditions`, `a_304_with_no_store_deletes`, `a_304_with_a_shorter_max_age_shortens`, `a_repeated_max_age_restarts_the_life`, `max_age_does_not_restart_without_the_same_etag_or_with_no_store`, `a_later_expires_does_not_extend`, `the_error_window_is_never_extended_without_max_age`, `a_304_after_the_clock_went_back_deletes`, `a_304_with_an_unreadable_date_or_expires_deletes`, `a_tile_failing_alone_doubles_its_own_delay`, `a_delay_is_forgotten_five_minutes_after_it_ends`, `a_failed_tile_out_of_view_or_of_the_other_layer_is_not_requeued`, `an_empty_want_stops_everything`, `the_in_flight_limit_is_shared_by_the_two_layers`, `missing_tiles_are_bounded`.
- [x] **Passo 2:** `cargo test -p gc-core flight::tiles`: FAIL. **Passo 3:** implementa. **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: servizi delle mappe, cache HTTP secondo i termini e coda delle tessere`.

### Task 9: Il veicolo finto vola

**File:**
- Crea: `sim/flight.rs`, `tests/sim_flight.rs`.
- Modifica: `sim/copter.rs` (le decisioni), `sim/telemetry.rs` e `sim/mod.rs` nei punti sotto.

**Già fatto nel task 1** (scostamento accettato dal coordinatore): in `sim.rs` le varianti `Stream::GlobalPositionInt` (33), `EkfStatusReport` (193), `HomePosition` (242), con HOME_POSITION fuori da REQUEST_DATA_STREAM (`in_legacy_streams`: ArduCopter non la mette in nessun gruppo di flussi); le costanti `BENCH_LAT`, `BENCH_LON`, `BENCH_ALT_MM` (ora in `sim/telemetry.rs`) (la casa: 454 384 000, 109 916 000, 98 000 mm) e `BENCH_EKF_FLAGS` (831); i rami **a terra** di `Telemetry::message` per i tre messaggi; le prove `flight_messages_are_those_of_a_parked_drone` (`sim.rs`) e i controlli del volo in `sim_values_match_the_bench_board` (`tests/sim.rs`). Il task 9 non li rifà: li usa e li estende per il volo.

**Interfacce:**
- Produce, su `FakeVehicle`: `pub fn fly(&self, on: bool)`, `pub fn set_gps_lost(&self, on: bool)`, `pub fn set_failsafe(&self, on: bool)`, `pub fn set_battery_low(&self, on: bool)`, `pub fn set_ekf_variance(&self, v: f32)`.
- In `sim/flight.rs`: `pub(super) struct FlightState` e `pub(super) fn state(t: f64) -> FlightState` (t = secondi dal decollo), nessuna costante `HOME` nuova: la casa sono le `BENCH_*` di `sim.rs` (task 1), i costruttori dei messaggi in volo, e `pub(super) fn gps_lost_flags(since_s: f64) -> u16` (i `flags` dell'EKF a `since_s` secondi dalla perdita del GPS, vedi sotto). Fatto (scostamenti del task 9, giri di correzioni 1 e 2): `state(t: f64, start_yaw: f64, tuning: &Tuning)` (la prua di terra all'armo, che gira dolcemente verso il tratto durante la salita; i motori dentro `MOT_PWM_MIN`/`MOT_PWM_MAX` letti); `Settings::read` legge dai parametri che il finto serve le soglie e le azioni dei failsafe e i parametri del moto (`Tuning`: `WP_SPD`, `WP_SPD_UP`, `WP_SPD_DN`, `WP_ACC`, `WP_ACC_Z`, `RTL_ALT_M`, `RTL_CLIMB_MIN_M`, `RTL_CONE_SLOPE`, `RTL_SPEED_MS`, `RTL_LOIT_TIME`, `LAND_SPD_MS`, `LAND_SPD_HIGH_MS`, `LAND_ALT_LOW_M`, `PSC_D_POS_P`, `MOT_PWM_MIN`, `MOT_PWM_MAX`, `MOT_SPIN_MIN`); la funzione pura e pubblica `gc_core::sim::not_modelled(&params) -> Vec<NotModelled { name, value, acts_as }>` elenca i valori che il finto serve ma non modella (per esempio `FS_THR_ENABLE` 4-7, `FS_EKF_ACTION` 2, `BATT_FS_LOW_ACT` 3-7, `BATT_CRT_VOLT` > 0, `RTL_ALT_FINAL_M` ≠ 0, un `WP_SPD` non positivo) con il valore con cui si comporta invece; vuota con i parametri della scheda; consumatore il pannello «Volo finto» del task 16; i costruttori sono `global_position_int`, `gps_raw_int` (a terra e in volo), `vfr_hud` e `servo_output_raw`; EKF_STATUS_REPORT resta il ramo del task 1, con `flags` e varianza della bussola presi da `flight::Snapshot`, HOME_POSITION non cambia in volo e parte solo con la casa fissata; in più, in due parti: il moto puro (`ReturnPlan`, `LandPlan`, `Descent`, `energy`) e la cellula `Airframe` (dove sta il drone, GPS ed EKF: accensione, perdita, riallineamento; decollo, ritorno, Land, fermo sul punto, parcheggio), più `Settings` (i parametri del volo letti dal finto, con la baseline come ripiego), `thr_action` (l'unica lettura di `FS_THR_ENABLE`), `GpsEnv` e `Snapshot`; su `FakeVehicle` anche `pub fn start_aligned(&self)` (da `with_setup`: una scheda già allineata per le prove; senza, il finto parte appena acceso, anche dopo ogni riavvio). Le decisioni (armato, modo, `system_status`, failsafe della radio, della GCS, dell'EKF e della batteria con i loro testi, il comando di volo) le prende solo `CopterModel` (`sim/copter.rs`): `fly`, `set_gps_lost`, `set_radio_lost`, `set_battery_low`, `set_compass_variance`, `set_cold`, `set_ground_yaw`, `rebooted(now)` e `snapshot(now)`; i cinque metodi del volo di `FakeVehicle` sono ganci del modello (`Pilot::hook`), e il fix, la perdita del GPS, la ricevente, la batteria e la varianza restano dopo un riavvio.

**Fatto: l'unione con la linea in cui `sim` è diviso** (`sim/mod.rs`, `sim/telemetry.rs`, `sim/motion.rs`, `sim/copter.rs`, `sim/accel.rs`). `sim/flight.rs` è arrivato con il moto e la cellula; l'`Autopilot` del ramo non c'è più: `CopterModel` è il solo proprietario di armato, modo, `system_status` e failsafe, tiene la cellula, la comanda (modo 5 da terra o ogni decollo → `take_off`, 6 → `return_home`, 9 → `land_here`, con la pausa di `LAND_WITH_DELAY_MS` se il cambio è di un failsafe, un altro modo dopo un ritorno o un Land → `hold`, disarmo → `park`) e legge da lei `land_complete` (il disarmo dopo il Land e l'RTL, al posto del vecchio atterraggio fisso di 4 s), i `flags` dell'EKF (`position_ok` = posizione assoluta dell'EKF e nessun failsafe dell'EKF, giro 3 M3), la casa e la batteria. Dove i due lati modellavano la stessa cosa resta una sola regola: il failsafe della radio è quello di `CopterModel` (dall'ultimo ingresso, `should_disarm_on_failsafe` completo, «Continuing Auto/Guided»), con dal ramo `is_landing` (anche il sottomodo LAND dell'RTL), «Radio + Battery Failsafe - Continuing Landing», il Land con la pausa e l'azione di `FS_THR_ENABLE` di master (2 RTL, 8 e oltre Land); `fly(true)` accende una ricevente sana che dà un ingresso a ogni giro e `set_failsafe` la spegne; i cambi di modo, l'armamento, i testi STATUSTEXT e il `system_status` dell'heartbeat sono quelli di `CopterModel` (con i failsafe dell'EKF e della batteria in più); il GPS dell'ambiente (`set_gps_fix`) passa dalla cellula. Il finto di fabbrica (anche il «Simulatore» dell'app) parte a freddo; le prove che vogliono subito la posizione usano `start_aligned` (`tests/sim.rs`, `tests/sim_flight.rs`, `common::bare`).

**I punti della telemetria e del ciclo** (`sim/telemetry.rs`, `sim/mod.rs`): `Telemetry::due` prende a ogni invio `CopterModel::snapshot(now)`; in volo GLOBAL_POSITION_INT, VFR_HUD e SERVO_OUTPUT_RAW da `flight`, ATTITUDE e le IMU dall'assetto del volo, i barometri con la quota; sempre GPS_RAW_INT (`flight::gps_raw_int`), EKF_STATUS_REPORT (`flags` e varianza della bussola), HOME_POSITION (solo con la casa), BATTERY_STATUS e SYS_STATUS (ricevente, pre-volo sano da armata, batteria non sana dopo il suo failsafe) dal volo; da armata niente testi «PreArm»; l'heartbeat prende modo e stato da `CopterModel`; il ciclo passa al modello la prua del banco (`set_ground_yaw`), e un riavvio è `CopterModel::rebooted` (disarmata, la cellula ferma dove era che si riaccende alla ripresa).

**Il volo** (i numeri della bozza): `fly(true)` arma e parte. Per 8 s sale dritto a 25 m; poi gira attorno a un punto 40 m a nord di casa, raggio 18 m, 0,28 rad/s, con una deriva di 6 m × sin(0,05 t) verso est. Quota 25 + 1,25 sin(0,2 t) + 0,25 sin(1,3 t) m. Rollio 8° + 1,5° sin(1,7 t), beccheggio −6° + 1,2° sin(1,1 t), prua lungo la velocità. Velocità dalle derivate. Tensione 11,46 − 0,0015 t + 0,03 sin(2,1 t) V; corrente 16,1 + 1,4 sin(0,7 t) A; usati 1850 + 16,1 t / 3,6 mAh; rimasta 62 − 0,02 t %, arrotondata. Motori: base 1525 + 25 sin(0,2 t), con ± 6 µs per grado di rollio e ∓ 5 per grado di beccheggio, nell'ordine M1-M4 del Quad X. Il finto non manda NAV_CONTROLLER_OUTPUT: l'obiettivo di quota e il suo segno sono del task 20. Metri → gradi: 111 195 m per grado di latitudine, diviso il coseno per la longitudine. Fatto, con questi scostamenti (decisi nel task 9 e nel giro di correzioni 1; il commento di `sim/flight.rs` li elenca con il loro lato rispetto alla scheda e le fonti su master): la salita dura **10 s** (2,5 m/s, `PILOT_SPD_UP`: 25 m in 8 s sarebbero più veloci della scheda; decisione del coordinatore), con la prua che parte da quella di terra e gira verso il tratto; dalla verticale del decollo al giro un tratto dritto tangente al giro, accelerando a `WP_ACC` (2,5 m/s²) fino a 5,04 m/s, senza salti di posizione (il giro comincia a circa 18,1 s); il giro attorno a un punto 40 m a nord del **decollo** (casa al primo volo); la quota del giro con t − 10, la deriva del centro con i secondi dall'ingresso nel giro, il rollio che entra in 1 s; fuori dal giro rollio e beccheggio dall'accelerazione più una resistenza tarata sui −6°. Batteria: tensione e corrente come sopra, ma i mAh usati sono l'integrale della corrente dal pieno e la carica rimasta la calcola come la scheda (spec §6.6, `capacity_remaining_pct`) da `BATT_CAPACITY` letto dai parametri del finto, **troncata** (−1 con una capacità fino a 10 mAh): 1850 mAh e 62 % al decollo erano un salto all'armo che la scheda non fa; la batteria non si ricarica fra un volo e l'altro, e i mAh usati ripartono da 0 a ogni riavvio della scheda (`pause_heartbeat`, `reboot_board`, il comando), che riaccende la cellula (a freddo, se il finto non è partito con `start_aligned`) e fa un modello nuovo, disarmato (giro 3, M1); il collegamento che cade (`drop_link`, la «Pausa del collegamento» del pannello del task 16) non è un riavvio: il drone vola, solo non si sente (giro 3, M2). Giro 3: la discesa del Land è in forma chiusa (`Descent`: massima, `sqrt_controller`, `LAND_SPD_MS`), senza cicli a passi, finita per ogni valore accettato dei parametri (I1); `not_modelled` dice anche `FENCE_ENABLE`/`FENCE_AUTOENABLE`, `BATT_MONITOR` ≠ 4, `EK3_DRAG_BCOEF_X/Y` ≠ 0, `GPS1_TYPE` 0 ed `EK3_SRC1_POSXY` ≠ 3 (M4), e `FS_THR_ENABLE` da 8 in su è il `default` di master, Land, modellato (M6). `fly(false)` è l'RTL di master (modo 6, `mode_rtl.cpp`), con i parametri letti dal finto: frena a `WP_ACC`, sale alla quota di `compute_return_target` (`RTL_ALT_M`, `RTL_CLIMB_MIN_M`, cono `RTL_CONE_SLOPE`, mai più in basso) a `WP_SPD_UP`, torna su casa a `RTL_SPEED_MS` o, con 0, `WP_SPD` 10 m/s, resta fermo `RTL_LOIT_TIME` (5 s), con `RTL_ALT_FINAL_M` 0 scende come il Land (`WP_SPD_DN` 1,5 m/s, `sqrt_controller` verso `LAND_ALT_LOW_M` 10 m, poi `LAND_SPD_MS` 0,5 m/s) e si disarma con `land_complete`, 1 s dopo il contatto: dal giro, da 40 a 50 s. Un `fly` vale una volta: un `fly(true)` durante il ritorno si perde. Da armato i testi «PreArm» non partono. Dopo l'atterraggio il drone resta dove è (posizione e prua).

A terra restano i rami del task 1: GLOBAL_POSITION_INT sulla casa con il rumore di un drone fermo (±3 unità in latitudine e longitudine, quota ±60 mm, velocità ±3 cm/s), EKF_STATUS_REPORT con `flags` 831 e varianze fra 0,02 e 0,09, sempre sotto 0,1 (velocità 0,03-0,05, posizione orizzontale 0,02-0,04, posizione verticale 0,05-0,09, bussola 0,04-0,06), HOME_POSITION sulla casa. `flags` 831 = 1 + 2 + 4 + 8 + 16 + 32 + 256 + 512 è quello che manda master per un EKF3 sano con il GPS in uso (`NavEKF3_core::updateFilterStatus`: `pred_horiz_pos_rel` e `pred_horiz_pos_abs` copiano `horiz_pos_rel` e `horiz_pos_abs`, quindi un 63 senza i bit 256 e 512 non esiste con il GPS; `terrain_alt` 64 vuole un sensore di distanza, `const_pos_mode` 128 vuole l'EKF senza aiuti); in volo vale lo stesso 831. `fly(false)` torna a terra e disarma. `set_gps_lost`: come master (EKF3 di un elicottero senza flusso ottico né velocità d'aria, `EK3_DRAG_BCOEF` 0): fix `NO_FIX`; `flags` 831 per i primi 7 s dalla perdita (`posRetryTimeNoVel_ms` = 7000 in `AP_NavEKF3.h`: il modo resta `AID_ABSOLUTE` e l'EKF prosegue sull'IMU), poi 37 = 1 + 4 + 32 fino a 15 s (`posTimeout`: spenti 2, 8, 16, 256, 512), poi 165 = 1 + 4 + 32 + 128 (`tiltDriftTimeMax_ms` = 15000: `AID_NONE`, `const_pos_mode`); latitudine e longitudine **non** vanno a 0: restano ferme all'ultimo punto (master manda la stima dell'EKF, poi `EKF_origin` + `lastKnownPositionNE`, `NavEKF3_core::getLLH`). Per la schermata la posizione vale solo per il bit 16, non perché latitudine e longitudine sono diverse da zero: `proven_position` del task 1 fa già così (il controllo di (0, 0) è in più). I `flags` dopo la perdita li dà la funzione pura `gps_lost_flags`, provata senza attese; la prova d'integrazione controlla solo i primi secondi (831 e fix `NO_FIX`), senza aspettare 7 o 15 s di tempo vero: che 37 e 165 tolgano la posizione garantita lo prova già il task 1 (`position_needs_the_ekf_bit`, `ekf(37)` → `None`). Nessun comando per accorciare i tempi. I tempi di 7 s e 15 s sono letti nel sorgente di master, non misurati: si confermano nel task 19 (passo 3) o in SITL. Una scheda appena accesa, prima che l'EKF usi il GPS (`readyToUseGPS`), manda circa 165 (`AID_NONE`). `set_failsafe`: `system_status` CRITICAL e uno STATUSTEXT «Radio Failsafe». Fatto (giro di correzioni 1), come master: `set_failsafe` dice che il ricevitore della radio non riceve; dopo `RC_FS_TIMEOUT` (1 s) in volo «Radio Failsafe» (WARNING, `announce_failsafe`), CRITICAL e, con `FS_THR_ENABLE` 1 o 2, RTL (3 = Land), anche da Land se c'è la posizione (giro 2: `set_mode_RTL_or_land_with_pause`); atterrando, con `FS_OPTIONS` 8 (`CONTINUE_IF_LANDING`; il 16 della scheda è `GCS_CONTINUE_IF_PILOT_CONTROL`) «Radio Failsafe - Continuing Landing», e con un failsafe della batteria con azione Land «Radio + Battery Failsafe - Continuing Landing»; a terra armato «Radio Failsafe - Disarming» e disarmo (`should_disarm_on_failsafe`); da disarmato con la radio mai vista nessun failsafe (`set_throttle_and_failsafe`; il finto «vede» la radio dal primo `fly(true)`); alla fine «Radio Failsafe Cleared» (WARNING) e il modo resta. SYS_STATUS porta `RC_RECEIVER` presente e abilitato da quando la radio è vista, sano senza failsafe (`GCS::update_sensor_status_flags`). `set_gps_lost`: fatto anche il failsafe dell'EKF di master (`ekf_check.cpp`): 1 s dopo che il bit 16 si spegne «EKF variance: position lost» (CRITICAL), heartbeat CRITICAL e, armati in Loiter o RTL con `FS_EKF_ACTION` 1, Land con 4 s di pausa e «EKF Failsafe: changed to Land Mode» (CRITICAL); al ritorno della posizione, 1 s dopo, «EKF Failsafe Cleared» (solo se il failsafe era nato da armati: giro 2) e il modo resta; con `FS_EKF_THRESH` ≤ 0 il controllo è spento; le varianze restano ferme (non misurato: task 19). `set_battery_low`: tensione 10,30 V; fatto anche il failsafe della batteria di master (giro 2: `check_failsafes` gira solo da armati, quindi il conto sotto `BATT_LOW_VOLT` parte dall'armo, non prima): armati, sotto `BATT_LOW_VOLT` da oltre `BATT_LOW_TIMER` (10 s), «Battery 1 is low 10.30V used N mAh» e «Battery Failsafe» (WARNING), heartbeat CRITICAL e bit `BATTERY` non sano fino al riavvio, anche con `BATT_FS_LOW_ACT` 0; con 1 Land, con 2 RTL (`handle_battery_failsafe`), a terra con un'azione «Battery Failsafe - Disarming». `set_ekf_variance`: la varianza della bussola (da sola non accende il failsafe dell'EKF: `ekf_over_threshold` vuole due voci). Accensione: il finto parte appena acceso (fix dopo `COLD_FIX_S` 30 s, non verificato; poi 10 s di `calcGpsGoodToAlign` con 165, latitudine e longitudine 0 e niente HOME_POSITION; poi 831 e la casa); `start_aligned` lo fa partire già allineato. Il GPS che torna dopo oltre 15 s di perdita serve all'EKF solo dopo 10 s (`GPS_REALIGN_S`, non verificato), con latitudine e longitudine del GPS in quel tempo (`getLLH`); dopo una perdita più breve vale subito. Tutti i valori non verificati sono sulla lista del banco del task 19 (passo 3).

- [x] **Passo 1:** prove che devono fallire:
  - in `sim/flight.rs`: `the_path_starts_at_home_and_climbs` (t 0: su casa, quota 0; t 10: 25 m ± 0,1, mai oltre 2,5 m/s); `the_circle_stays_within_70_m_of_home` (per t da 10 a 300); `speed_matches_the_path` (velocità al suolo fra 4 e 6 m/s nel giro); `the_battery_sags`; `motors_follow_the_attitude` (M2 e M3 più alti di M1 e M4 con rollio a destra); `gps_loss_flags_follow_master` (`gps_lost_flags`: 0 e 6,9 s → 831; 7,1 e 14,9 s → 37; 15,1 e 60 s → 165); fatte anche (task 9) `the_yaw_turns_slowly_at_takeoff`, `the_remaining_charge_is_truncated`, `the_return_lands_at_home_never_faster_than_the_board`, `the_return_climbs_to_the_return_altitude`, `a_land_without_position_drifts_level_and_pauses`, `messages_have_the_right_signs`, `baseline_settings_match_the_parameter_file`, `a_flight_arms_returns_and_disarms`, `a_cold_board_has_no_position_until_aligned`, `gps_loss_freezes_the_position_and_realigns_on_the_gps`, `the_ekf_failsafe_lands_one_second_after_the_position_goes`, `radio_failsafe_in_flight_returns_home`, `radio_failsafe_on_the_ground_follows_master`, `compass_variance_alone_does_not_fail_safe`; nel giro 2 anche `the_motion_follows_the_parameters_the_fake_serves`, `values_the_fake_does_not_model_are_listed`, `a_reboot_starts_the_board_again`, `an_ekf_failsafe_born_on_the_ground_clears_silently`, `radio_failsafe_in_land_with_a_position_returns_home`, `low_battery_actions_follow_master`, e `low_battery_fails_safe_after_the_timer_when_armed` è diventata `low_battery_fails_safe_after_the_timer_from_the_arm` (armata dopo 12 s sotto la soglia: niente per 10 s dall'armo, poi i testi);
  - giro 3 e unione, in `sim/flight.rs`: `fs_thr_enable_follows_master`, `fence_battery_monitor_drag_and_gps_source_are_listed`, `every_parameter_value_ends_in_finite_time` (ogni parametro letto con valori minuscoli, nulli, negativi, enormi e non finiti), `the_closed_form_descent_matches_the_controller`; le prove delle decisioni sono passate in `sim/copter.rs` (`a_flight_arms_returns_and_disarms`, `a_cold_board_has_no_position_until_aligned`, `a_reboot_starts_the_board_again` senza il disarmo a mano, `gps_loss_freezes_the_position_and_realigns_on_the_gps`, `the_ekf_failsafe_lands_one_second_after_the_position_goes`, `an_ekf_failsafe_born_on_the_ground_clears_silently`, `radio_failsafe_in_flight_returns_home`, `radio_failsafe_in_land_with_a_position_returns_home`, `radio_failsafe_on_the_ground_follows_master`, `low_battery_fails_safe_after_the_timer_from_the_arm`, `low_battery_actions_follow_master`, `compass_variance_alone_does_not_fail_safe`) con quelle nuove `the_ekf_check_is_off_with_fs_ekf_thresh_not_positive`, `radio_failsafe_action_follows_fs_thr_enable_in_flight`, `the_ekf_failsafe_still_on_means_no_position`, `radio_and_battery_failsafe_continue_landing`, `the_remaining_charge_is_unknown_up_to_10_mah` (M3, M5, M6), e in `tests/sim_flight.rs` `a_reboot_disarms_the_board` (M1), `a_dropped_link_keeps_the_flight` (M2), `extreme_motion_parameters_keep_the_fake_alive` (I1);
  - in `tests/sim_flight.rs`, con `Gcs` e il finto vero: `a_flight_reaches_the_core` (dopo `fly(true)`: `armed`, `flight.position` con quota > 20 m entro 12 s, `home` presente, `session.arm_events` 1, traccia con più di 5 punti); `gps_loss_reaches_the_core` (dopo `set_gps_lost(true)`: fix `NO_FIX` nel core, `flight.ekf` con `flags` 831 e `proven_position` ancora presente, come dice la scheda nei primi 7 s; latitudine e longitudine uguali a quelle di prima, mai 0); `the_failsafe_shows_as_critical`; `landing_disarms_and_keeps_the_track` (dopo `fly(false)` la traccia del volo resta; prima di `fly(true)` non c'è traccia). Fatto: le prove usano un finto già allineato (`start_aligned`); in `gps_loss_reaches_the_core` il finto vola già oltre 3 m/s, e due posizioni lette ad almeno 1 s l'una dall'altra sono uguali; `the_failsafe_shows_as_critical` è diventata `the_radio_failsafe_in_flight_shows_as_critical_and_returns` (in volo: CRITICAL, «Radio Failsafe», modo RTL; poi «Radio Failsafe Cleared» e il modo resta) più `a_board_that_never_saw_the_radio_has_no_radio_failsafe` (a terra senza radio mai vista: niente, come master); in più `a_cold_board_has_no_position_and_no_home` (la scheda appena accesa: 165, nessun fix, nessuna casa, latitudine e longitudine 0, il volo non parte); `landing_disarms_and_keeps_the_track` aspetta il disarmo al più 90 s (circa 45 s di ritorno e discesa).
- [x] **Passo 2:** `cargo test -p gc-core sim::flight` e `--test sim_flight`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** le stesse più `--test sim`, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: il veicolo finto vola (rotta, assetto, batteria che cala, failsafe e GPS perso a comando)`.

### Task 10: Token e icone

**Fatto insieme al task 11a, nello stesso ramo** (emendamento). Il giro di correzione ha aggiunto `Icon::Clock` (l'orologio: «In attesa del drone», così ogni stato del collegamento ha la sua icona). Le icone che nessuna parte usa ancora (`Home`, `Video`, `Layers`, `Plus`, `Minus`, `Center`) portano `#[cfg_attr(not(test), expect(dead_code, reason = …))]` con il task che le userà: il task che le usa toglie la riga (lo obbliga il compilatore: un `expect` non più vero è un avviso). `Icon::Settings` c'era già (pagina Impostazioni). `every_icon_draws_inside_its_box` controlla anche che le icone siano tutte diverse, con un quarto di pixel di tolleranza per il tratto minimo a 14 px.

**File:** Modifica `theme.rs`, `widgets.rs`.

**Interfacce (produce):**
- In `Tokens`: `pub sky`, `pub ground`, `pub video`, `pub map_land`, `pub map_road` (valori di `DESIGN.md`: scuro `#2C5F8E`, `#6A4A2C`, `#05080C`, `#13202B`, `#2A3B4E`; chiaro `#4F8FCB`, `#9A6B3F`, `#0B1118`, `#EEF0EA`, `#FFFFFF`).
- `pub struct HudTokens { pub ink, pub halo, pub band, pub readout, pub target, pub warn, pub bad, pub bad_ink: Color32 }` e `pub fn hud_tokens() -> HudTokens`: `#F2F7FB`, rgba(5, 8, 12, 0,72), rgba(5, 8, 12, 0,42), rgba(5, 8, 12, 0,9), `#E46AD6`, `#FFB547`, `#FF5A5F`, `#2A0507`. Non dipendono dal tema.
- `pub fn over(top: Color32, bottom: Color32) -> Color32` (il colore opaco che si vede con `top` sopra `bottom`), solo per le prove dei contrasti (`#[cfg(test)]`).
- In `Icon`: `Flight` (il quadricottero della bozza, `#i-flight`), `Home`, `Video`, `Layers`, `Plus`, `Minus`, `Center`, `Settings`. Griglia 24 px, tratto 1,6, come le altre. `Settings` solo se la pagina Impostazioni non l'ha già aggiunta.

I token `map-field`, `map-field-2` e `map-water` di `DESIGN.md` servivano alla mappa finta della bozza: non si aggiungono (task 18 lo scrive).

- [x] **Passo 1:** prove che devono fallire (in `theme.rs`):
  - `the_horizon_line_reads_on_sky_and_ground`: nei due temi `contrast(hud.ink, sky) ≥ 3,0` e `contrast(hud.ink, ground) ≥ 3,0`;
  - `hud_text_reads_over_its_halo`: nei due temi, su cielo e su terra, `contrast(hud.ink, over(hud.halo, fondo)) ≥ 4,5`; lo stesso per `hud.warn`, `hud.bad` e `hud.target` con soglia 3,0;
  - `readout_windows_read`: `contrast(hud.ink, over(hud.readout, sky)) ≥ 7,0`;
  - `the_armed_chip_reads`: `contrast(hud.bad_ink, hud.bad) ≥ 4,5`;
  - `sky_and_ground_are_told_apart_by_the_line_not_by_brightness`: `contrast(sky, ground) < 1,5` nei due temi (la prova fissa il motivo per cui la scala sotto l'orizzonte è tratteggiata);
  - `map_placeholder_reads`: `contrast(tx, map_land) ≥ 4,5` nei due temi;
  - in `widgets.rs`: `every_icon_draws_inside_its_box` esteso alle icone nuove.
- [x] **Passo 2:** `cargo test -p gc-app theme:: widgets::`: FAIL. **Passo 3:** implementa. **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** fatto nel commit del task 11a (un commit solo per i due task: il task 10 da solo avrebbe lasciato avvisi del compilatore).

### Task 11a: Voce «Schermata di volo», cornice della pagina, binario stretto (fatto)

Primo task del volo, insieme al task 10, senza dipendenze: niente qui riguarda l'armamento.

**File:**
- Modifica: `app.rs`, `pages/mod.rs`, `widgets.rs`, `chrome.rs`, `conn.rs`, `testkit.rs`.
- Crea: `pages/volo.rs` (pagina registrata) e, con il solo `//!`: `pages/volo/hud.rs`, `gauges.rs`, `map.rs`, `alerts.rs`, `simpanel.rs` (passano clippy con `-D warnings`).

**Interfacce:**
- Consuma: `Icon::Flight`, `Tokens::video`, `map_land`, `map_road`, `hud_tokens` (task 10); `app::vehicle_view` (i valori che il guscio copia del veicolo, solo da collegati).
- Produce:

```rust
// pages/mod.rs, nel tratto Page (con il corpo di default)
/// I margini dell'area di lavoro per questa pagina; `None` = quelli del guscio.
fn margins(&self) -> Option<Margin> { None }
// app.rs
pub(crate) const RAIL_NARROW: f32 = 64.0;
pub(crate) const FLIGHT_PAGE: &str = "volo";
pub(crate) const PAGE_MARGIN: Margin;                              // 22 ai lati, 20 sopra e sotto
pub(crate) fn rail_width(page: &str) -> f32;                       // 64 per "volo", 232 per le altre
pub(crate) fn narrow_entries(nav: &[NavEntry]) -> Vec<&NavEntry>;  // solo le voci con l'icona
pub(crate) fn wide_content(target: f32, width: f32) -> bool;       // il contenuto largo solo ad allargamento finito
pub(crate) fn page_margin(page: Option<&dyn Page>) -> Margin;
pub(crate) fn narrow_rail(ui: &mut Ui, t: &Tokens, entries: &[&NavEntry], current: &str,
                          conn: &mut ConnPanel, gcs: &Gcs, link: &LinkStats) -> Option<String>;
// chrome.rs
pub const BRAND_MARK: f32 = 28.0;                                  // il lato del marchio, una costante sola
// conn.rs
pub fn link_icon(state: &LinkState) -> Icon;   // una tabella sola: spunta, mezzo cerchio, orologio, triangolo, croce, trattino
pub fn narrow_popup_id() -> egui::Id;
impl ConnPanel {
    pub fn address_text(&self) -> String;                          // «UDP 0.0.0.0:14550»
    pub(crate) fn track(&mut self, state: &LinkState, now: Instant);   // a ogni giro, anche col binario stretto
    /// Punto dell'heartbeat e pulsante dello stato; il pulsante apre `ConnPanel::ui` in un popup accanto.
    pub fn narrow_ui(&mut self, ui: &mut Ui, t: &Tokens, gcs: &Gcs, link: &LinkStats);
}
// widgets.rs
pub const NAV_ICON: Vec2;                                          // 44 × 34
pub fn nav_icon(ui: &mut Ui, t: &Tokens, icon: Icon, selected: bool, tip: &str) -> Response;
// testkit.rs
pub struct Chrome { pub rail: f32, pub side: f32, pub top: f32 }
impl Chrome { pub const PAGES: Chrome;  pub const FLIGHT: Chrome }   // 232/22/20 e 64/14/14
pub fn draw_fixed(ctx: &egui::Context, size: Vec2, chrome: Chrome, body: impl FnMut(&mut Ui)) -> Shot;
pub fn check_overlay(shot: &Shot, case: &str);
impl Shot { pub fn cut(&self, rect: Rect) -> Shot }               // il pezzo del disegno dentro `rect`
// pages/volo.rs
pub struct Volo;                                                   // id "volo", «Schermata di volo», margini 14
pub(crate) struct Status { pub link: LinkState, pub vehicle: Option<VehicleView> }
pub(crate) fn status(s: &Shared) -> Status;
pub(crate) struct Parts { pub left: Rect, pub hud: Rect, pub gauges: Option<Rect> }
pub(crate) fn parts(area: Rect) -> Parts;                          // misure iniziali della spec §2.4
/// La mappa vera: la colonna sinistra meno la riga di stato e i 14 px sotto. L'unico calcolo.
pub(crate) fn map_rect(left: Rect, status_h: f32) -> Rect;
pub(crate) struct Placed { pub parts: Parts, pub map: Rect, pub goto: Option<&'static str> }
/// Tutta la pagina da uno stato, senza `Gcs`; dice dove sono finite le parti e la
/// pagina da aprire, che `Page::ui` scrive in `cx.goto`.
pub(crate) fn draw(ui: &mut Ui, t: &Tokens, status: &Status) -> Placed;
fn status_line(ui: &Ui, t: &Tokens, status: &Status, column: Rect) -> f32;   // altezza usata
fn map_area(ui: &Ui, t: &Tokens, rect: Rect) -> Option<&'static str>;   // il task 15 ne sostituisce il corpo (firma: task 11c)
fn hud_area(ui: &Ui, t: &Tokens, rect: Rect);      // il task 12
fn gauges_area(ui: &Ui, t: &Tokens, rect: Rect);   // il task 13
fn in_development(ui: &Ui, rect: Rect, look: Look, what: &str);   // il riquadro «In sviluppo»; l'ha tolto il task 15, con la mappa
```

**Regole fissate** (spec §2):
- `nav_entries`: nel gruppo `Group::Board` («Scheda»), dopo «Messaggi», la voce `volo` («Schermata di volo», breve «Volo», `Icon::Flight`); sempre in elenco e sempre cliccabile, collegati o no, armati o no.
- Binario: `Panel::left("rail").exact_size(larghezza)`, con la larghezza animata in 0,2 s (`ctx.animate_value_with_time`). Verso lo stretto si disegna subito il contenuto stretto; verso il largo il contenuto largo solo ad animazione finita (`wide_content`), e intanto quello stretto.
- Contenuto stretto (`narrow_rail`): il marchio; le voci di `narrow_entries` (Panoramica, Stato dei sensori, Parametri, Messaggi, Schermata di volo, Impostazioni) con `nav_icon` e il titolo nel tooltip unico del binario (`widgets::rail_tip`, a destra del binario); in fondo il punto dell'heartbeat e sotto il **pulsante dello stato del collegamento** (`ConnPanel::narrow_ui`): l'icona di `link_icon`, una per stato e tutte diverse, nel colore dello stato; stato e indirizzo nel tooltip; un clic apre, accanto al pulsante, lo stesso riquadro di collegamento del binario largo (`ConnPanel::ui`, largo 200 px) in un popup che si chiude con un clic fuori: Collega e Scollega, protocollo e indirizzo, il motivo di un errore (`LinkState::Failed`), l'avviso del collegamento (`link.hint`), quello del firewall dopo 5 s di attesa su UDP e l'errore dell'indirizzo, come nel binario largo.
- `ConnPanel::track` gira a ogni giro dell'applicazione (`GcApp::ui`, un posto solo: `ConnPanel::ui` legge e basta), anche con il binario stretto, così il conto dei 5 s non riparte.
- Il punto dell'heartbeat non si clicca: il suo tooltip dice stato e indirizzo; quello del pulsante aggiunge «clic: collegamento», che è anche il nome del pulsante per gli strumenti di accessibilità (`widget_info`). Il fondo «aperto» del pulsante si decide dopo `Popup::show`, quindi cambia nello stesso giro del clic.
- Margini: il `CentralPanel` usa `page_margin` della pagina corrente; `volo` risponde 14 su tutti i lati.
- Cornice (`parts`): mappa min(H, W − 554) fra 240 e W − 554; colonna destra W − mappa − 14; HUD colonna × 9/16 fra 140 e max(140, H − 314); strumenti il resto, assenti sotto 178 (l'HUD prende la colonna). **I due divisori trascinabili non ci sono ancora: le misure sono quelle iniziali, fisse; li aggiunge il task 16.** Il task 11c sostituisce il calcolo con `flight::layout::page` (task 7), che dà gli stessi numeri.
- Riga di stato (`status_line`), in cima alla colonna della mappa, 14 px sopra la mappa (`map_rect`): stato del collegamento (icona di `link_icon` e la parola del piè di pagina), «Modo N», armamento (lucchetto e «Armato» o «Disarmato»; trattino e «Armamento —»), tensione «N,NN V», «GPS <fix> · N sat»; da `app::vehicle_view` letto solo da collegati, «—» per tutto il resto e per i valori che il core ha tolto perché il loro flusso tace. Va a capo a valori interi. La colonna destra non cambia: le misure della spec §2.4 restano.
- Riquadri «In sviluppo» (`in_development`): mappa su `map_land` con il filetto `map_road`, HUD su `video` con `hud_tokens().ink`, strumenti sul pannello; al centro la pastiglia con il mezzo cerchio e «In sviluppo», sotto la riga della spec §2.7. Nessun valore.
- `Page::ui` fa una sola `cx.gcs.read(status)` e chiama `draw`, che non riceve `Gcs`. Nessun armamento, nessuna condizione su armabile o no.
- `draw_fixed`: stesso guscio finto di `draw`, con `Chrome` e l'altezza vera; `Shot::area` è il rettangolo vero della pagina.
- `check_overlay`: nessun testo accorciato; ogni testo dentro il suo ritaglio e dentro l'area; nessun testo sopra un altro, **tranne** le copie dello stesso testo spostate di al più 2 px da una copia comune (il contorno; la regola accetta anche un doppio disegno dello stesso testo quasi nello stesso posto, che si legge come un testo solo); nessun testo sopra un'icona. Le regole dei filetti e dei rettangoli di `check` qui non valgono: le sostituiscono le prove di geometria del task 7. I pannelli di widget comuni (i riquadri «In sviluppo», la riga di stato, il riquadro di collegamento) hanno `check`, la più severa, sul loro pezzo del disegno (`Shot::cut`); la pagina intera ha solo `check_overlay`.

**Prove:**
- in `app.rs`: `the_flight_entry_is_in_the_board_group_after_messages`; `rail_is_64_on_the_flight_page_and_232_elsewhere`; `the_wide_content_waits_for_the_end_of_the_animation`; `the_narrow_rail_lists_only_entries_with_an_icon` (le sei voci con l'icona, nessun pezzo); `the_page_margins_come_from_the_page`; `the_narrow_rail_draws_whole` (a 640 e 860 di altezza, nei due temi, alle quattro scale, in ogni stato del collegamento: ogni forma dentro i 64 px, nessuna icona sopra un'altra, nessun testo); `the_narrow_rail_opens_the_connection_panel` (popup aperto a 1000 × 640 e 1360 × 860, nei due temi, alle scale 1 e 2, nei sei stati del collegamento, con il motivo dell'errore, l'avviso del collegamento, quello del firewall dopo 6 s di attesa e l'errore dell'indirizzo: con la pagina e il piè di pagina disegnati sotto: il riquadro sta nella finestra e a destra delle icone, e sulle sue forme passa `check`, la più severa; ci sono lo stato, Collega o Scollega e ogni avviso); `the_link_button_opens_and_closes_the_panel` (eventi veri del puntatore e della tastiera: il clic sul pulsante apre il riquadro; i clic su Collega con un indirizzo sbagliato, sul campo dell'indirizzo e su TCP lo lasciano aperto; un secondo clic sul pulsante, un clic sulla pagina, Esc e un clic su un'icona del binario lo chiudono, e l'icona sceglie la sua voce);
- in `conn.rs`: `every_link_state_has_its_own_icon_and_address` (sei icone diverse, la stessa tabella per il segno del riquadro);
- in `testkit.rs`: `draw_fixed_gives_the_real_area` (1000 × 640 con `Chrome::FLIGHT` → area 908 × 526); `overlay_rules_accept_a_halo_and_reject_two_texts`; `a_cut_keeps_only_what_touches_its_rectangle`;
- in `pages/volo.rs`: `the_flight_page_has_14_px_margins`; `the_frame_has_the_spec_proportions` (908 × 526 → mappa 354, HUD 540 × 212, strumenti 300; 1268 × 746 → 714, 540 × 303,75, 428,25; 908 × 362 → HUD 140, strumenti 208; 908 × 331 → niente strumenti; 1828 × 966 → mappa 966, HUD 848 × 477); `the_map_is_the_column_below_the_status_line`; `the_status_comes_from_the_core_only_when_connected`; `every_value_has_an_icon_and_a_word`; `entering_the_page_shows_the_current_values_in_the_first_frame`; `the_flight_page_draws_clean_in_every_link_state` (con `draw_fixed` e `Chrome::FLIGHT`, a 1000 × 640 e 1360 × 860, nei due temi, alle scale 1 e 2, nei sei stati del collegamento — non collegato, in corso, in attesa del drone, perso, errore — e da collegati: al banco senza fix, batteria e GPS scaduti, armato con i valori più larghi («modo 4294967295», «88,88 V», «GPS Nessun fix · 254 sat»): `check` e `check_overlay` passano, la pagina non scorre, la cornice è quella di `parts`; poi un controllo per parte — `check_status_part` (i cinque valori interi nella colonna e sopra `Placed::map`), `check_map_part`, `check_hud_part`, `check_gauges_part` (ognuno: la sua riga dentro la sua parte, la pastiglia «In sviluppo», nessuna cifra nella parte) — e il numero di pastiglie disegnate è la somma di quelle che i controlli contano; su tutta la pagina solo `check_overlay` (`check_whole`), `testkit::check` su ogni riquadro e sulla riga di stato (`Shot::cut`); `Placed::goto` è `None`); `a_haloed_text_in_one_part_passes_the_other_rules` (un testo con il contorno nell'HUD passa `check_whole` e i controlli delle altre parti, non quello dei pannelli dell'HUD); le stesse alle quattro scale in `the_flight_page_draws_clean_dark_every_scale` e `…_light_every_scale` (`#[ignore]`, all'unione);
- le prove dei titoli della barra in alto (`shell::`) valgono anche per «Schermata di volo» e «Volo»: li prendono da `nav_entries`.

Non fatto: il passo `cargo run -p gc-app -- --sim` (nessuna finestra aperta sul desktop in questo task); la verifica a occhio resta al proprietario.

Commit: `G-Controller: voce Schermata di volo nel gruppo Scheda, cornice con le parti in sviluppo e riga di stato, binario a icone; colori e icone del volo`. Giro di correzione 1: `G-Controller: binario stretto con il riquadro di collegamento, icone dello stato tutte diverse, prove per parte; piano con i task 11c e 20`.

### Task 11b: Apertura della schermata all'armamento

**Dopo il task 5** (`Vehicle::session.arm_events`, e `epoch`, emendamento qui sotto) e il 11a.

**File:** Modifica `app.rs`, `pages/mod.rs`; con il giro di correzione 1, `gc-core/src/flight/session.rs` (l'epoca, emendamento al task 5) e le prove di `link.rs`.

**Interfacce:**
- Consuma: `Vehicle::session.epoch` e `Vehicle::session.arm_events` (task 5, con l'emendamento dell'epoca).
- Produce:

```rust
// pages/mod.rs, nel tratto Page (con il corpo di default)
/// La pagina non va lasciata quando la scheda si arma (una prova che arma di proposito).
fn holds_on_arm(&self) -> bool { false }
// app.rs
#[derive(Debug, Default)] pub(crate) struct ArmWatch { seen: (u64, u32) }   // (epoca, armamenti) dell'ultima copia
impl ArmWatch { /// `true` con un'epoca nuova e almeno un armamento, o con la stessa epoca e il numero cresciuto.
                pub(crate) fn update(&mut self, epoch: u64, arm_events: u32) -> bool }
/// L'apertura all'armamento: `ArmWatch` più la pagina che ha trattenuto, finché vale l'avviso.
#[derive(Debug, Default)] pub(crate) struct ArmOpening { watch: ArmWatch, pub(crate) held: Option<String> }
impl ArmOpening { pub(crate) fn update(&mut self, epoch: u64, arm_events: u32, pages: &[Box<dyn Page>], current: &mut String);
                  pub(crate) fn notice_on(&self, current: &str) -> bool }   // l'avviso solo sopra la pagina che ha trattenuto
pub(crate) const ARM_HELD: &str;   // il testo dell'avviso sopra una pagina che resta
pub(crate) fn draw_arm_notice(ui: &mut Ui, t: &Tokens) -> bool   // `true` con «Chiudi»
```

**Regole da fissare** (spec §2.2):
- `Snapshot` porta `arm_epoch` e `arm_events`, letti insieme dalla stessa copia, anche a collegamento perso (la sessione resta: epoca uguale, il numero non scende). Una sessione nuova (collegamento nuovo, un'altra scheda, anche un riavvio con l'UID non provato) ha un'epoca nuova e riparte da 0. **Il calo del numero non basta** (giro di correzione 1, I1): lo 0 di una sessione nuova può non arrivare mai a una copia (cambio di scheda dall'heartbeat con la nuova già armata: 1 → 1 o 2 → 1 nello stesso messaggio; Scollega e Collega fra due copie; la finestra ridotta a icona). Per questo `ArmWatch` confronta la coppia: un'epoca nuova con almeno un armamento è un armamento; la stessa epoca con il numero cresciuto è un armamento; il resto no. Quando `ArmWatch::update` dice vero e la pagina corrente non è `volo` e non risponde `holds_on_arm`, `current` diventa `volo` per la stessa strada di un clic sul binario.
- La voce del binario resta sempre: l'apertura all'armamento si aggiunge, non sostituisce.
- Una pagina che trattiene non nasconde l'armamento: sopra di lei l'avviso `ARM_HELD` (ambra, lucchetto, con «Chiudi»: «La scheda si è armata. Questa pagina resta aperta per non interrompere il lavoro in corso; la schermata di volo è nella voce «Schermata di volo» del menu a sinistra.», il nome della voce nel binario largo e del tooltip della sua icona nel binario stretto). Si disegna solo sopra la pagina che ha trattenuto (`notice_on`: un clic sul binario nello stesso giro non la porta sopra un'altra). Si chiude con «Chiudi», lasciando la pagina o con una sessione nuova (epoca nuova); torna al prossimo armamento. Scelta provvisoria del coordinatore, da confermare dal proprietario (Decisioni, 23; spec §12.2). Le pagine che trattengono (le calibrazioni, la prova al banco del joypad) lo dichiarano alla loro unione con una riga, `fn holds_on_arm(&self) -> bool { true }`, e provano la loro disposizione con `draw_arm_notice` e `draw_notices` sopra, alle due finestre e a tutte le scale: i loro comandi di arresto restano in vista.

- [x] **Passo 1:** prove che devono fallire:
  - `arming_opens_the_flight_page_once`: nella stessa epoca `update(e, 0)` falso, `(e, 1)` vero, `(e, 1)` falso, `(e, 2)` vero; nel guscio la Panoramica passa al volo;
  - `connecting_to_an_armed_board_opens_the_flight_page`: la prima copia porta già 1; dopo un collegamento di prima, con lo 0 visto e senza;
  - `a_page_still_to_come_does_not_hold`: da una voce senza pagina («arriva dopo») si apre il volo;
  - `leaving_the_flight_page_while_armed_does_not_bring_it_back`;
  - `a_link_return_does_not_reopen_the_page`: durante la perdita e al ritorno (e a una riapertura del TCP) epoca e numero restano: sempre falso; un collegamento nuovo `(e2, 0)` falso, poi `(e2, 1)` vero;
  - `a_new_armed_board_after_an_armed_one_opens` (`(e1, 1)` → `(e2, 1)`), `a_dropped_counter_seen_late_still_opens` (`(e1, 2)` → `(e2, 1)`), `a_quick_reconnection_opens` (lo 0 mai pubblicato), `several_sessions_between_two_reads_open_once` (la finestra ridotta a icona: epoche che saltano);
  - `a_holding_page_is_not_left` (una pagina di prova con `holds_on_arm` vero: resta, con l'avviso; l'avviso non passa sopra la pagina scelta con un clic; una sessione nuova lo chiude);
  - `a_second_arming_opens_again`, `no_page_of_the_base_holds_on_arm`;
  - `the_arming_notice_names_the_entry_as_the_menu_does` (il nome della voce del volo dal binario, «menu a sinistra», mai «binario»);
  - `the_arming_notice_draws_whole` (con `testkit::draw_fixed` e `testkit::check`, sopra gli altri due avvisi e sopra i comandi di una pagina che trattiene, che restano in vista, alle due finestre, nei due temi, a tutte le scale);
  - nel core: `the_epoch_never_repeats_and_never_goes_back`, `a_board_change_from_the_heartbeat_starts_a_new_epoch` (emendamento al task 5).
- [x] **Passo 2:** `cargo test -p gc-app app::`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** le stesse, `cargo test -p gc-core flight::session` e le due prove di `link.rs`, clippy, fmt: PASS. La prova con `--sim` («Decolla» da un'altra pagina apre la schermata una volta) è del task 16, passo 4 (implementatore del 16), e della verifica del proprietario al task 19; qui non si apre una finestra.
- [x] **Passo 5:** commit `G-Controller: apertura della schermata di volo all'armamento`. Giro di correzione 1: `G-Controller: epoca della sessione di volo per l'apertura all'armamento, avviso con il nome della voce del menu (revisione 1 del task 11b)`.

### Task 11c: I dati del volo nella pagina

**Dopo i task 6, 7 e 11a; prima dei task 12, 13 e 15.** Un task piccolo che mette in un posto solo quello che i tre task delle parti altrimenti cambierebbero tutti e tre in `pages/volo.rs` (revisione del task 11a, I4): così 12, 13 e 15 toccano solo la funzione della loro parte e il loro controllo nelle prove, senza nessuna riga in comune, e possono girare in parallelo (il solo conflitto rimasto è quello di `widgets.rs` fra 12 e 15, nominato in «Linea di partenza, dipendenze e che cosa può andare in conflitto»).

**File:** Modifica `pages/volo.rs`, `pages/volo/map.rs` (`MapMemory`, vuota), `pages/mod.rs` (la riga di `registry` e il campo `rail_settled` di `PageCx`), `app.rs` (dove si calcola `rail_settled`), `pages/parametri/shots.rs` (il `PageCx` delle prove, `rail_settled: true`).

**Interfacce:**
- Consuma: `FlightData`, `FlightParams`, `flight_data` (task 6), `flight::layout::page`, `hud`, `Split`, `frame_view`, `FrameView`, `GAP`, `FRAME_MIN_W`, `HUD_MIN` (task 7), `AltScale` (task 4), `Track`, `FlightSession::track` (task 5), `Profile::recommended_for`.
- Produce:

```rust
pub(crate) struct Status { pub(crate) link: LinkState, pub(crate) vehicle: Option<VehicleView>,
    pub(crate) data: FlightData, pub(crate) params: FlightParams, pub(crate) rail_settled: bool }
pub(crate) fn status(s: &Shared, capacity_mah: Option<f32>, now: Instant, rail_settled: bool) -> Status;
// params = FlightParams::read(&s.params); data = flight_data(&s.link, &s.vehicle, &params, capacity_mah, now)
// capacity_mah = cx.profile.recommended_for("BATT_CAPACITY") come numero; rail_settled = cx.rail_settled
// pages/mod.rs, in PageCx
pub(crate) rail_settled: bool,                          // l'animazione del binario è finita: (larghezza − obiettivo).abs() < 0,5
// app.rs
pub(crate) fn rail_settled(target: f32, width: f32) -> bool;   // (width − target).abs() < 0,5, accanto a `wide_content`
pub struct Volo { alt: AltScale, track: TrackCopy, map: map::MapMemory }   // nessun task dopo lo tocca
impl Volo { pub fn new() -> Volo }                      // `registry` crea `Volo::new()`; `Default` lo chiama (clippy)
/// La traccia della sessione copiata per la mappa, rifatta solo quando `Track::revision` cambia.
pub(crate) struct TrackCopy { revision: u64, segments: Vec<Vec<LatLon>> }
impl TrackCopy { pub(crate) fn refresh(&mut self, track: &Track) -> bool;   // dentro la `gcs.read` di `Page::ui`
                 pub(crate) fn segments(&self) -> &[Vec<LatLon>] }
// pages/volo/map.rs
#[derive(Debug, Default)] pub(crate) struct MapMemory {}   // i campi della mappa li aggiunge qui il task 15
pub(crate) struct Parts { pub left: Rect, pub hud: Rect, pub gauges: Option<Rect> }   // da `PageLayout`, come oggi
pub(crate) fn parts(area: Rect) -> Option<Parts>;        // `flight::layout::page(area, Split::default())` convertita; None: la cornice non ci sta
pub(crate) struct Placed { pub parts: Option<Parts>, pub map: Option<Rect>, pub goto: Option<&'static str> }
pub(crate) fn draw(ui: &mut Ui, t: &Tokens, page: &mut Volo, status: &Status) -> Placed;
// `Page::ui` scrive `goto` in `cx.goto`
// Le tre parti: ognuna riceve da `draw` solo quello che le serve; i parametri non ancora
// letti hanno il trattino basso, che il task della parte toglie nella sua firma.
fn map_area(ui: &mut Ui, t: &Tokens, rect: Rect, _data: &FlightData, _track: &[Vec<LatLon>],
            _hud_corners: bool, _memory: &mut map::MapMemory) -> Option<&'static str>;
fn hud_area(ui: &mut Ui, t: &Tokens, rect: Rect, _data: &FlightData, _params: &FlightParams);
fn gauges_area(ui: &mut Ui, t: &Tokens, rect: Rect, _data: &FlightData, _params: &FlightParams,
               _alt: &mut AltScale);
/// L'HUD in `hud` mostra gli angoli (`flight::layout::hud(..).corners`): il tempo da armato sta lì,
/// e nell'etichetta della mappa solo quando non ci sono (spec §5.5, §9.3).
pub(crate) fn hud_corners(hud: Rect) -> bool;
fn too_small(ui: &Ui, t: &Tokens, area: Rect);          // la riga «Finestra troppo piccola…» (spec §7), al centro dell'area
pub(crate) fn too_small_text(area: Rect) -> String;     // il suo testo, con i minimi di `flight::layout` e l'area per difetto
```

**Regole da fissare:**
- `parts` diventa una chiamata a `flight::layout::page` con `Split::default()` e dà un `Option` (gli stessi numeri da 794 × 140 in su: `the_frame_has_the_spec_proportions` resta e passa); `map_rect` resta l'unico calcolo della mappa vera. Le copie delle costanti in `pages/volo.rs` (`GAP`, `RIGHT_MIN`, `MAP_MIN`, `HUD_MIN`, `GAUGES_ROOM`, `GAUGES_MIN`) si tolgono: `map_rect` e le prove usano `flight::layout::GAP`.
- **Cornice che non ci sta** (spec §2.3, §2.4, §7): `draw` decide con `frame_view(parts.is_some(), status.rail_settled)`. `Parts` → la riga di stato e le tre parti, come oggi. `Blank` (entrando nella pagina a 1000 px di finestra il binario passa da 232 a 64 in 0,2 s e per circa 64 ms l'area è sotto 794 px) → solo il fondo della pagina, nessun testo: niente lampo «troppo piccola» a ogni ingresso. `TooSmall` → al posto della cornice `too_small`, la riga della spec §7 con i numeri da `FRAME_MIN_W`, `HUD_MIN` e dall'area (interi per difetto, `fmt.rs`), intera, che va a capo a parole, con `testkit::check`. In tutti e due i casi senza cornice `Placed::parts` e `Placed::map` sono `None` e la riga di stato non si disegna (sta nella colonna della mappa, che non c'è).
- `rail_settled` si calcola in `GcApp::ui` accanto a `wide_content`, dalla stessa larghezza animata, e passa alla pagina in `PageCx`; le altre pagine lo ignorano.
- Le tre funzioni di parte ricevono da `draw` i campi che servono loro (`&status.data`, `&status.params`, `&mut page.alt`, i tratti di `page.track`, `hud_corners(parts.hud)`, `&mut page.map`), non `&Status` né `&mut Volo`, ma disegnano ancora il loro riquadro «In sviluppo»: nessun valore nuovo a schermo in questo task. Così `Status`, `Volo` e `draw` sono letti tutti in produzione e non c'è nessun `expect(dead_code)`; i parametri che il riquadro non legge hanno il trattino basso nella firma della loro funzione, e il task della parte li rinomina lì. `map_area` restituisce già la pagina da aprire (`None` per il riquadro; il task 15 ci mette `"impostazioni"` per `MapAction::OpenSettings`): le firme di `draw`, `Page::ui` e delle tre parti non cambiano più.
- Il campo `alt: AltScale` nasce con `AltScale::new()` e `draw` lo passa a `gauges_area`. Quello che la mappa tiene fra i quadri (`MapState`, `Option<TileEngine>`, la chiave dal task 17) sta in `map::MapMemory`, che nasce vuota qui e a cui il task 15 aggiunge i campi nel suo file: il 15 non tocca `Volo`.
- **La traccia per la mappa** (revisione del 11c, I1): `Page::ui`, dentro la stessa `cx.gcs.read` dello stato, chiama `page.track.refresh(&s.vehicle.session.track)`, che copia i tratti solo quando `Track::revision` cambia (mai la traccia intera a ogni quadro: fino a 4096 punti sotto il lucchetto); la revisione è unica nel processo, quindi una sessione nuova (un'altra scheda, un collegamento nuovo) sostituisce la copia, anche con una traccia vuota. `draw` passa `page.track.segments()` a `map_area`.
- **Gli angoli dell'HUD per la mappa** (revisione del 11c, I2): `draw` passa a `map_area` `hud_corners(parts.hud)`, vero quando `flight::layout::hud` del rettangolo dell'HUD ha gli angoli (da 760 × 400); il task 15 scrive il tempo da armato nell'etichetta della mappa solo con `hud_corners` falso (spec §5.5, §9.3).
- **Fatto (11c):** la riga «troppo piccola» ha l'icona `Icon::Alert` da 16 px in `warn`, 8 px prima del testo (Barlow 14 px, testo), che va a capo entro 600 px; il blocco sta al centro dell'area.
- Le prove della pagina hanno già un controllo per parte dal giro di correzione del task 11a: ogni parte ha il suo `check_*_part`, con le regole dei pannelli (`testkit::check`) solo sul suo pezzo del disegno (`Shot::cut`), e la pagina intera ha solo `check_overlay` (`check_whole`). Il numero di pastiglie «In sviluppo» è la somma di quello che ogni controllo conta. Qui le prove cambiano solo per la nuova firma di `status()` e di `draw`.

- [x] **Passo 1:** prove che devono fallire: `the_status_carries_the_flight_data` (da collegati `data.link` è `Connected` e `params` è quello letto; da scollegati `data` dice `Closed`); `registry_builds_the_flight_page_with_new`; `draw_asks_for_no_page_while_the_parts_are_panels` (`Placed::goto` è `None` in ogni stato); `the_rail_is_settled_only_at_the_end_of_the_animation` (in `app.rs`, come `the_wide_content_waits_for_the_end_of_the_animation`); `the_page_is_blank_while_the_rail_narrows` (area 760 × 526, binario non fermo: nessun testo, nessuna forma oltre il fondo, `Placed::parts` `None`); `a_frame_that_does_not_fit_says_so` (area 908 × 130, binario fermo: la riga della spec §7 c'è, intera, con «794 × 140» e «908 × 130», `testkit::check` passa, nei due temi alle quattro scale); `the_frame_appears_as_soon_as_it_fits` (area 800 × 526, binario non fermo: ci sono le parti, alle quattro scale); le prove della pagina con la nuova firma. Giro di correzione 1: `the_track_copy_follows_the_revision` (la copia si rifà solo quando la revisione cambia; una sessione nuova la sostituisce, anche vuota); `the_map_knows_whether_the_hud_shows_the_corners` (alle due finestre di riferimento no, a 848 × 477 sì; confini 760 × 400).
- [x] **Passo 2:** `cargo test -p gc-app volo:: app::`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** le stesse, più `shell::` (i titoli), clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: i dati del volo arrivano alla pagina in un posto solo`.

### Task 12: HUD

**File:** Modifica `pages/volo/hud.rs`; in `pages/volo.rs` solo `hud_area` (il corpo e i nomi dei parametri `_data`, `_params`) e, nelle prove, `check_hud_part`; in `widgets.rs` la riga `expect` di `Icon::Video`. Quella riga è attaccata alle cinque che toglie il task 15: se i due rami girano insieme, all'unione c'è un piccolo conflitto in `widgets.rs` da risolvere togliendo tutte e sei.

**Nella pagina (emendamento, dopo il task 11c):** l'HUD prende il posto del suo riquadro «In sviluppo» appena il task è unito.
- `hud_area(ui: &mut Ui, t: &Tokens, rect: Rect, data: &FlightData, params: &FlightParams)` (firma del task 11c: il 12 toglie solo il trattino basso dei due parametri) chiama `draw_hud(ui, rect, t, &HudView { data, params, mode })` al posto di `in_development`, con il modo scritto da `data.custom_mode` e `data.copter` (`chrome::mode_text`); il riquadro della mappa e quello degli strumenti restano.
- `check_hud_part` (prove della pagina) è l'unico controllo che il task cambia: il controllo della parte sostituisce il suo `testkit::check` (le regole dei pannelli, che il contorno dei testi dell'HUD non passa) con le prove di geometria dell'HUD (ogni testo nel rettangolo del suo elemento di `HudLayout`), e non conta più una pastiglia: nel rettangolo dell'HUD nessun «In sviluppo», c'è la finestrella della prua. `check_whole` (`check_overlay` su tutta la pagina, che il contorno lo ammette) e gli altri controlli per parte non cambiano; il conto totale delle pastiglie segue da solo (somma per parte).
- `Icon::Video` (l'etichetta del video) perde il suo `expect(dead_code)`.
- Nessuna condizione sull'armamento: l'HUD si disegna con il mezzo disarmato, non armabile, al banco o in volo allo stesso modo (spec §2.6). Da disarmati l'angolo sinistro dice, sotto il modo, «Disarmato: nessun volo in corso» al posto del tempo da armato (spec §5.4).
- Nessun obiettivo di quota sul nastro: lo aggiunge il task 20.
- La colonna destra non scende mai sotto 540 (task 7: `page` dà `None` sotto 794 px d'area; mentre il binario si stringe la pagina mostra solo il fondo finché la cornice non ci sta, task 11c). `draw_hud` riceve sempre il rettangolo dell'HUD di `page` e prende la disposizione da `flight::layout::hud` con la larghezza e l'altezza di quel rettangolo; se `hud` desse `None` non disegna niente (con la tolleranza `SLACK` del task 7 non succede: lo dice la prova del task 7 su ogni cornice, e qui `draw_hud_draws_nothing_when_the_hud_does_not_fit`).

**Interfacce:**
- Consuma: `FlightData`, `FlightParams`, `Att` (task 6), `flight::layout::hud` (task 7), `flight::gauges` (task 4), `HudTokens`, `Tokens` (task 10), `testkit::check_overlay`, `testkit::draw_fixed` (task 11a), `hud_area` con `data` e `params` (task 11c), `chrome::mode_text`, `chrome::fix_name`, `fmt`.
- Produce:

```rust
pub enum Backdrop { Horizon { roll: f32, pitch: f32 }, Blank }
pub struct HudView<'a> { pub data: &'a FlightData, pub params: &'a FlightParams, pub mode: Option<&'a str> }
pub fn backdrop(data: &FlightData) -> Backdrop;                 // Horizon solo con Att::Fresh, dall'assetto `drawn`
pub fn draw_hud(ui: &mut Ui, rect: Rect, t: &Tokens, v: &HudView);
pub fn halo_text(p: &Painter, pos: Pos2, anchor: Align2, text: &str, font: FontId, color: Color32, hud: &HudTokens) -> Rect;
```

**Come appare:** spec §5 (strati, elementi, testi, regole di presenza) e la tabella del task 7. In più:
- due strati, in quest'ordine: `paint_backdrop` (cielo, terra) e `paint_symbols` (tutto il resto, linea dell'orizzonte compresa). `paint_symbols` non legge i colori del tema, solo `HudTokens`;
- linee 1,5 px con sotto il contorno `halo` più largo di 2,4 px; simbolo dell'aereo 3,5 px; testi con `halo_text` (otto copie in `halo` spostate di 1,2 px, poi il testo); finestrelle in `readout` con bordo `ink` 1,4 px e angoli 4 px;
- i numeri hanno il posto del valore più largo, allineati a destra: velocità «88,8», quota «−888,8», variometro «+88,8», prua «888°», tensione «88,88», corrente «88,8», percentuale «100», distanza «88888 m», tempo «888:88»;
- con `Backdrop::Blank`: fondo `t.video`; al centro, sopra il simbolo dell'aereo, l'icona di avviso e «Assetto non aggiornato da N,N s» (`Att::Stale`) o «Assetto non disponibile» (`Att::Missing`); nastri, rotta e angoli restano, con i loro valori o «—»;
- armamento negli angoli: armato = pastiglia `bad` con lucchetto e «ARMATO» in `bad_ink`, sotto «m:ss da armato» («—» con `armed_for` `None`, regola del task 6); disarmato = «DISARMATO» in `ink`, sotto «Disarmato: nessun volo in corso»; non noto = «—»;
- **la scala di beccheggio non passa mai sopra l'arco di rollio, le sue tacche, l'indice o il simbolo dell'aereo** (vincolo del proprietario, niente disegni sovrapposti): linee e numeri si disegnano solo dentro `HudLayout::ladder_clip` (task 7). Una linea si spezza nei tratti dove `LadderClip::contains_point` è vero (campionata a 1 px), un numero si disegna solo se `LadderClip::contains_box` accetta il suo rettangolo, altrimenti si omette. Il simbolo dell'aereo sta in `HudLayout::aircraft`; l'arco usa `ROLL_TICK` e l'indice `ROLL_INDEX` (alto 10 px verso il centro, fermo ai capi ±60° quando il rollio va oltre).

- `Page::ui` chiede `ctx.request_repaint_after(16 ms)` solo con la pagina a schermo, `link` `Connected` e un assetto fresco (`horizon_repaint`): l'orizzonte non va a 10 Hz e da scollegati non si ridisegna a vuoto.

- [x] **Passo 1:** prove che devono fallire:
  - `the_pitch_ladder_never_crosses_the_roll_arc_or_the_aircraft`: alle misure di `hud_texts_never_touch`, beccheggio da −30° a +30° a passi di 1°, rollio 0 e ±45° (e 70°, per l'indice fermo a 60°): nessun segmento o testo della scala disegnato tocca l'arco, le tacche, l'indice o il simbolo, e nessuno sta fuori da `ladder_clip`;
  - `a_stale_attitude_draws_no_horizon`: con `Att::Stale` nessuna forma ha il colore del cielo o della terra, nessuna linea di beccheggio, e c'è il testo «Assetto non aggiornato da 1,4 s»; con `Att::Missing` «Assetto non disponibile»;
  - `the_backdrop_uses_the_drawn_attitude_and_the_numbers_the_newest`: `drawn` e `newest` diversi → l'orizzonte ruota con `drawn`, la finestrella della prua mostra `newest`;
  - `lines_below_the_horizon_are_dashed`: le linee di beccheggio negative sono fatte di più segmenti, le positive di uno;
  - `missing_values_are_dashes`: senza posizione le finestrelle di velocità, quota e variometro mostrano «—» e non ci sono tacche sui nastri;
  - `there_is_no_alt_target_on_the_tape`: in nessuno stato il nastro della quota ha un indice magenta o una scritta d'obiettivo (task 20);
  - `disarmed_says_no_flight_in_progress`: disarmato, angoli in vista → «Disarmato: nessun volo in corso», nessun «m:ss da armato», nessun «—» al suo posto;
  - `the_home_arrow_needs_a_live_fix_and_a_home`;
  - `battery_colour_comes_with_icon_and_word`: sotto `BATT_LOW_VOLT` la riga ha il triangolo e «BASSA»; sotto `BATT_CRT_VOLT` la croce e «CRITICA» (la forma dell'icona confrontata con `paint_icon`); senza parametri nessun segno; `the_widest_battery_row_fits_the_corner_at_every_size`; `the_horizon_is_not_mirrored` (beccheggio +10°, rollio ±20°, rovesciato);
  - `the_armed_chip_has_a_lock_and_a_word`;
  - `draw_hud_draws_nothing_when_the_hud_does_not_fit`: rettangolo 539 × 212 → nessuna forma, nessun testo;
  - `hud_texts_never_touch`: per ogni misura di `hud_layout_never_overlaps` (task 7), e in più le misure vere dell'HUD alle finestre di riferimento (540 × 303,75, 540 × 212, 540 × 140, 563 × 331, 848 × 477) e 540 × 212 con origine non diadica (scala 1,25: origine (77,6, 60)), nei due temi, alle quattro scale, con i valori più larghi (velocità 88,8, quota −888,8, variometro +88,8, modo «modo 4294967295», 888:88 da armato): `check_overlay` passa, e ogni testo sta dentro il rettangolo del suo elemento in `HudLayout`;
  - `symbols_ignore_the_theme`: il disegno dei simboli nei due temi dà le stesse forme e gli stessi colori;
  - in `pages/volo.rs`: `check_hud_part` riscritto (sopra); `the_hud_draws_for_a_disarmed_not_armable_vehicle` (disarmato, senza fix, con l'assetto fresco: c'è l'orizzonte); gli stati della prova disegnata della pagina (task 11a e 11c) si allargano con l'HUD nei suoi stati (assetto fresco, fermo, mancante). Le altre parti hanno i loro controlli, che il task non tocca.
- [x] **Passo 2:** `cargo test -p gc-app volo::`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: HUD con l'orizzonte artificiale, pronto a ricevere il video sotto i simboli`.

### Task 13: I sei strumenti

**File:** Modifica `pages/volo/gauges.rs`; in `pages/volo.rs` solo `gauges_area` (il corpo e i nomi dei parametri `_data`, `_params`, `_alt`), la costante `GAUGE_NAMES` (si toglie) e, nelle prove, `check_gauges_part`. Il campo `alt` di `Volo` c'è dal task 11c e `draw` lo passa già: il 13 non tocca `Volo`.

**Nella pagina (emendamento, dopo il task 11c):** gli strumenti prendono il posto del loro riquadro «In sviluppo» appena il task è unito.
- `gauges_area(ui: &mut Ui, t: &Tokens, rect: Rect, data: &FlightData, params: &FlightParams, alt: &mut AltScale)` (firma del task 11c: il 13 toglie solo il trattino basso dei tre parametri) chiama `draw_gauges(ui, rect, t, &GaugesView { data, params, alt: dial })` al posto di `in_development`, con `dial` = `alt.update(quota)` quando `data.rel_alt` c'è (altrimenti la scala di prima); la costante `GAUGE_NAMES` di `pages/volo.rs` si toglie (ci sono `gauges::NAMES`).
- La scala della quota (`AltScale`, task 4) sta nel campo `alt` di `Volo`, che dura fra un disegno e l'altro e arriva come `alt`; `update` si chiama sempre senza obiettivo (task 20).
- `check_gauges_part` è l'unico controllo che il task cambia: sostituisce il suo `testkit::check` con le prove di geometria degli strumenti (ogni testo nella sua cella) e non conta più una pastiglia: nel rettangolo degli strumenti nessun «In sviluppo» e ci sono i sei nomi.
- Nessuna condizione sull'armamento: gli strumenti mostrano i valori veri da disarmati come in volo (spec §2.6).
- Nessun obiettivo di quota nel quadrante: niente indice magenta né scritta «obiettivo» fino al task 20; il quadrante della quota è sempre a «scala automatica».

**Interfacce:**
- Consuma: `FlightData`, `FlightParams`, `Remaining` (task 6), `gauges_area` con `data`, `params` e `alt` (task 11c), `AltScale`, `AltDial`, `dial_angle`, `vario_angle`, `motor_fraction`, `nice_step` (task 4), `gauge_cells`, `DIAL_MIN` (task 7), `Tokens`, `widgets::panel`. Se `gauge_cells` desse `None` (rettangolo sotto 540 × 178, meno `SLACK`), `draw_gauges` non disegna niente: con il rettangolo di `page` non succede (prova del task 7), e una prova qui lo dice (`draw_gauges_draws_nothing_when_the_cells_do_not_fit`, nel Passo 1).
- Produce:

```rust
pub struct GaugesView<'a> { pub data: &'a FlightData, pub params: &'a FlightParams, pub alt: AltDial }
pub const NAMES: [&str; 6] = ["Comando motori", "Velocità al suolo", "Quota sopra casa", "Rotta", "Variometro", "Energia"];
pub const SOURCES: [&str; 6] = ["µs agli ESC, non giri", "stima EKF", "stima EKF, sopra casa",
                                "prua EKF · magenta: casa", "stima EKF", "monitor di batteria"];
/// `true` se i quadranti ci stanno (lato ≥ DIAL_MIN in tutte le celle); altrimenti la forma compatta.
pub fn dials_fit(ui: &Ui, cells: &[Box2; 6]) -> bool;
pub fn draw_gauges(ui: &mut Ui, rect: Rect, t: &Tokens, v: &GaugesView);
```

**Come appare:** spec §6 (tabella, regole comuni, percentuale) e `DESIGN.md` (Griglia strumenti 3+3, Quadrante della quota, spessori). In più:
- una cella è un pannello con 8 px di margine; dall'alto: il quadrante quadrato al centro, poi il nome (etichetta, testo 2), poi la fonte (12 px, testo 3), che va a capo se serve; il lato del quadrante è quello che resta, al più 176 px;
- scritte dentro il quadrante: valore in `number-readout` 15 px, seconda riga ed etichette interne in etichetta 11 px; il valore sta sotto il mozzo, le scritte «max Loiter», «scala automatica», «mAh usati» sopra («obiettivo» la aggiunge il task 20);
- senza dato: tacche e numeri della scala sì, lancetta no, valore «—»; `dial_angle` e `vario_angle` che danno `None` (valore NaN, scala che non esiste) valgono lo stesso: nessuna lancetta;
- i tre quadranti a scala fissa sono velocità (0-20 m/s), variometro (±5 m/s) ed energia (9,6-12,6 V). Il passo maggiore di ognuno è una costante di `pages/volo/gauges.rs`: velocità 5, variometro 2, energia 0,5. Una prova confronta ogni costante con `nice_step(ampiezza / 6)`, come `AUTO_DIALS` del task 4, quindi non serve un ramo per un `None` che con queste scale non può succedere;
- dove stanno le tacche (spec §6, regole comuni): le maggiori sui multipli del passo maggiore contati da 0, le minori sui multipli di un quinto del passo; gli estremi della scala sono i capi del quadrante, non tacche. Quindi velocità maggiori a 0, 5, 10, 15, 20; variometro maggiori a −4, −2, 0, +2, +4 e minori ogni 0,4 m/s; energia maggiori a 10,0, 10,5, 11,0, 11,5, 12,0, 12,5 e minori ogni 0,1 V;
- forma compatta: nome, valore (15 px), seconda riga, fonte, impilati e centrati; per i motori quattro righe «M1 1525 µs»;
- la riga in più dell'Energia quando la percentuale è nascosta: «% non mostrata: BATT_CAPACITY 3300 mAh, batteria del profilo 5000 mAh», sotto la fonte, a capo se serve.

- [x] **Passo 1:** prove che devono fallire:
  - `no_data_means_no_needle`: senza velocità il quadrante 2 non ha la lancetta e mostra «—»; lo stesso per gli altri cinque;
  - `thresholds_come_from_the_board`: senza parametri nessuna zona ambra o rossa, nessuna tacca «max Loiter», nessuna barra dei motori; con `BATT_LOW_VOLT` 10,5 la zona ambra va da 9,6 a 10,5; con `BATT_CRT_VOLT` 0 nessuna zona rossa;
  - `the_percentage_is_hidden_on_a_capacity_mismatch`: compare la riga «% non mostrata…» e la seconda riga è «16,1 A · — %»;
  - `motors_are_placed_like_the_quad_x`: M1 in alto a destra, M2 in basso a sinistra, M3 in alto a sinistra, M4 in basso a destra;
  - `a_value_past_full_scale_keeps_its_number`: 27,3 m/s → lancetta a 405° e testo «27,3»;
  - `the_alt_dial_is_always_auto_scale`: in ogni stato il quadrante dice «scala automatica» e non ha indice magenta (`alt_error` non c'è nel core fino al task 20);
  - `small_cells_switch_all_six_to_the_compact_form`: celle da 171 × 143 → nessun cerchio di quadrante, sei valori;
  - `draw_gauges_draws_nothing_when_the_cells_do_not_fit`: rettangolo 539 × 300 → nessuna forma, nessun testo;
  - `gauge_texts_never_touch`: celle delle due finestre (171 × 207 e 171 × 143) e di una larga (273 × 231), nei due temi, alle quattro scale, con dati pieni, senza dati e con i valori più larghi: `check_overlay` passa e ogni testo sta nella sua cella;
  - in `pages/volo.rs`: `check_gauges_part` riscritto (sopra); `the_gauges_draw_for_a_disarmed_not_armable_vehicle`; gli altri controlli per parte restano come sono.
- [x] **Passo 2:** `cargo test -p gc-app volo::`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: i sei strumenti della schermata di volo, con la forma compatta`.

### Task 14: Motore delle tessere

**File:**
- Modifica: `crates/gc-app/Cargo.toml`, `Cargo.lock`, `main.rs` (`mod tiles;`); `crates/gc-core/src/flight/tiles.rs` (solo `CacheMeta::revalidated` e le sue prove, per m-12 qui sotto).
- Crea: `tiles.rs`, `tiles/engine.rs`, `tiles/disk.rs`, `tiles/decode.rs`, `tiles/winhttp.rs`.

**Passo 0, prima di tutto:** aggiungi le dipendenze della tabella «Crate» e lancia `cargo build --offline -p gc-app -j 4`. Se cargo chiede la rete o un crate che non è sul disco, **fermati e riferisci** (NEEDS_CONTEXT, con il nome del crate): non scaricare niente. Con `cargo tree -p gc-app -i zune-jpeg` controlla che la versione sia quella del lock.

**Interfacce:**
- Consuma: `flight::tiles` (task 8), `TileId`.
- Produce:

```rust
// tiles.rs
pub struct Secret(String);                       // Debug e Display scrivono «‹chiave›»; nessun Clone pubblico
impl Secret { pub fn new(s: String) -> Secret }
pub struct TileRequest { pub host: &'static str, pub path: String, pub token: Option<Secret>,
    pub if_none_match: Option<String> }          // Debug non mostra il token
/// Le intestazioni sono il valore grezzo, con tutte le righe della stessa intestazione unite con «, ».
pub struct TileResponse { pub status: u16, pub content_type: Option<String>, pub cache_control: Option<String>,
    pub age: Option<String>, pub etag: Option<String>, pub expires: Option<String>, pub date: Option<String>,
    pub body: Vec<u8> }
pub enum FetchError { Network, TooLarge, Redirect(u16) }   // Redirect porta lo stato del 3xx, mai 304
pub trait TileFetch: Send { fn get(&mut self, req: &TileRequest) -> Result<TileResponse, FetchError>; }
pub const USER_AGENT: &str = concat!("G-Controller/", env!("CARGO_PKG_VERSION"));
pub struct TileEngine { /* canali verso i thread */ }
impl TileEngine {
    /// `cache_dir` `None` = solo memoria. `fetchers` ne costruisce uno per thread di rete (due).
    pub fn start(cache_dir: Option<PathBuf>, fetchers: Box<dyn Fn() -> Box<dyn TileFetch> + Send>,
                 repaint: Box<dyn Fn() + Send + Sync>) -> TileEngine;
    pub fn set_key(&self, key: Option<Secret>);              // toglierla o cambiarla svuota la cartella `esri`
    /// Mai bloccante: dice che cosa è visibile, raccoglie le tessere pronte, carica al più 4 texture.
    pub fn frame(&mut self, ctx: &egui::Context, layer: Layer, visible: &[TileId]);
    pub fn texture(&self, layer: Layer, t: TileId) -> Option<&egui::TextureHandle>;
    pub fn state(&self, layer: Layer) -> HostState;
    pub fn disk_writable(&self) -> bool;
    pub fn disk_bytes(&self) -> Option<u64>;                 // l'ultima misura fatta dal thread
    pub fn declared_fresh(&self, layer: Layer) -> Option<Declared>;   // la validità dell'ultima tessera arrivata (task 17: Seconds(s) o NotStorable)
    pub fn clear_disk(&self);                                // lo fa il thread
}
/// Su Windows WinHTTP; sugli altri sistemi un `TileFetch` che risponde sempre `FetchError::Network` (mappa «non in linea»).
pub fn system_fetchers() -> Box<dyn Fn() -> Box<dyn TileFetch> + Send>;
pub fn default_cache_dir() -> Option<PathBuf>;               // %LOCALAPPDATA%\G-Controller\tiles
```

**Regole da fissare** (spec §8, §9.7):
- Thread: «gc-tiles» (la coda di `flight::tiles::Scheduler`, il disco, la decisione) e due «gc-tiles-net» (HTTP e decodifica). Canali `std::sync::mpsc`. L'interfaccia manda messaggi e legge risultati con `try_recv`: nessuna chiamata dell'interfaccia aspetta un thread.
- Per una tessera voluta: in memoria → fatta. Su disco e fresca → si decodifica. Su disco e non fresca → richiesta con `If-None-Match`: 304 → `CacheMeta::revalidated` (`None` → file e foglietto tolti, la tessera resta solo in memoria); errore di rete → la si usa solo se `usable_on_error`, altrimenti si cancella. Non su disco → richiesta.
- Contratto con `flight::tiles` (task 8):
  - Intestazioni: WinHTTP dà una riga per indice (`WinHttpQueryHeaders` con l'indice che avanza); tutte le righe di `Cache-Control`, `Age`, `ETag`, `Expires` e `Date` si uniscono con «, » (RFC 9110 §5.3) prima di `CacheHeaders`: un `no-store` in una seconda riga conta, e un `Age`, un `ETag` o una data ripetuti diventano malformati (niente disco, `ETag` scartato). `Expires` e `Date` arrivano a `cache_meta` e a `revalidated`. Prove `header_lines_are_joined_with_a_comma` (in `tiles/winhttp.rs`, sulla funzione pura che unisce) e `expires_and_date_reach_cache_meta`.
  - `now_s` = secondi dell'epoca Unix (`SystemTime::now().duration_since(UNIX_EPOCH)`), preso subito **prima** di mandare la richiesta (così il tempo del viaggio conta come età e la tessera vale meno, mai di più) e passato a `cache_meta` e a `revalidated` per quella risposta; se l'orologio dà errore non si scrive e non si legge il disco. Prova `meta_files_use_unix_seconds`.
  - La coda segue la vista anche quando la mappa non si disegna: se `frame` non arriva da 500 ms, «gc-tiles» chiama `Scheduler::want(layer, &[], …)`. Prova `leaving_the_page_stops_the_queue`: dopo l'ultimo `frame` e 500 ms il finto non riceve altre richieste.
  - `FetchError` → `Outcome`: `Network` → `Network`; `Redirect(s)` (mai 304) → `outcome_of_status(layer, s, false)` (cioè `Busy(s)`: il servizio si ferma, mai un ciclo); il 304 è un `TileResponse` con le sue intestazioni, diventa `NotModified` e va a `revalidated`; `TooLarge` → `Invalid`. Prova `fetch_errors_map_to_outcomes`.
  - `Scheduler::done` con `Ok` o `NotModified` solo dopo che la tessera è in memoria, così il `want` del quadro dopo non la chiede di nuovo. Prova `a_finished_tile_is_not_asked_twice`.
  - `declared_fresh` è `Seconds(fresh_s)` dell'ultimo `cache_meta` del livello, `NotStorable` quando `cache_meta` dà `None` (con l'orologio fermo resta `None`); `None` prima della prima tessera.
  - 304: la regola è «un 304 allunga la vita solo con il suo `max-age`; in ogni altro caso la tiene o l'accorcia; nel dubbio si riscarica» (più stretta di RFC 9111 §4.3.4, apposta). Conseguenze da non «correggere»: una tessera rivalidata da un 304 senza `max-age` (senza intestazioni di cache, o con solo `Expires`) resta con le fini di prima, quindi dopo la scadenza torna subito non fresca e la richiesta condizionale si ripete a ogni uso: voluto (task 8); un orologio del PC avanti fa sembrare le risposte più vecchie (età da `Date`) e fa rivalidare più spesso: voluto. Prove `a_304_with_max_age_restarts_the_tile` (304 con `max-age` 600 su una tessera scaduta: fresca fino a adesso + 600, nessuna richiesta prima) e `a_304_without_max_age_never_extends_a_stored_tile` (304 con solo `Expires` più tardo: il foglietto non va oltre la fine di prima; 304 con un `ETag` diverso: file e foglietto tolti e tessera richiesta).
- Due Minor lasciati dalla chiusura del task 8 (revisione 4 del task 8), da chiudere qui con la loro prova:
  - **m-12, 304 con un `Expires` già passato:** oggi un 304 senza `max-age` né `no-cache` con un `Expires` già passato (`Expires` ≤ `Date`, o ≤ `now_s` senza `Date`) cancella la tessera, perché `revalidated` passa da `cache_meta(..)?` e `cache_meta` dà `None` per un `Expires` passato. La regola «solo `Expires` → tiene o accorcia» vuole invece fresca 0 ed errore 0 con il file tenuto: la volta dopo è un 304 leggero, non un 200 intero (senza `Date` basta un orologio del PC avanti). Piccola modifica di `flight/tiles.rs::revalidated`, nel ramo che non riparte: un `Expires` leggibile e già passato vale come fine 0 da `now_s` (fresca 0, finestra d'errore 0), mentre un `Expires` illeggibile, un `Date` illeggibile o un `ETag` diverso danno ancora `None`; `cache_meta` di un 200 non cambia (un `Expires` passato in un 200 resta `None`, niente disco). Prova `a_304_with_a_past_expires_keeps_the_tile_at_zero` (in `flight/tiles.rs`, sul foglietto `stored()` delle prove, per i due servizi: 304 con solo `Expires` uguale a `Date` o prima, e senza `Date` con `Expires` non dopo `now_s` → `Some` con `fresh_s` 0, `stale_if_error_s` 0, `stored_s` = `now_s`, lo stesso `ETag`; con in più `no-store` → `None`); il caso `past` di `a_304_with_no_store_deletes` si corregge di conseguenza (da `None` a fresca 0 ed errore 0).
  - **m-13, `now_s` preso prima della richiesta:** la regola sopra (`now_s` subito prima di mandare la richiesta) non ha una prova: `meta_files_use_unix_seconds` controlla solo l'unità. Prova `now_s_is_taken_before_the_request` (in `tiles/engine.rs`): il `TileFetch` finto annota in `get` i secondi Unix del suo ingresso e risponde solo dopo che il secondo è cambiato (attesa sotto 1 s), per un 200 e per un 304 su una tessera scaduta; lo `stored_s` del foglietto scritto è ≤ l'ora annotata (con `now_s` preso dopo la risposta sarebbe più grande).
- Una risposta `Ok` si scrive su disco solo se `cache_meta` dà `Some`: file dell'immagine più `<file>.meta` (una riga, `CacheMeta::to_line`), scritti in un file temporaneo e poi rinominati. Altrimenti resta solo in memoria.
- Decodifica (`image`): PNG per Strade, JPEG per Satellite; l'immagine dev'essere 256 × 256, altrimenti `Outcome::Invalid`. Diventa `egui::ColorImage` nel thread; la texture la crea `frame`.
- Memoria: 128 texture, esce la meno usata di recente; mai una visibile in questo quadro.
- Sgombero: all'avvio e ogni 200 scritture, `flight::tiles::evictions`. Un file senza foglietto, o con il foglietto rotto, si cancella.
- `set_key(None)` o una chiave diversa dalla precedente: cartella `esri` svuotata, texture Satellite tolte, `Scheduler::key_changed`.
- WinHTTP (`tiles/winhttp.rs`, l'unico file con `unsafe`, ogni blocco con il suo commento `// SAFETY:`): sessione con `USER_AGENT` e il proxy automatico di sistema; solo HTTPS, porta 443; `WINHTTP_OPTION_REDIRECT_POLICY` = mai, e un 3xx diverso da 304 è `FetchError::Redirect(stato)`, mentre il 304 è un `TileResponse` con le sue intestazioni; tempi 5 s risoluzione, 5 s collegamento, 5 s invio, 10 s risposta; corpo al più 2 MB (`TooLarge`); il token si aggiunge al percorso come `?token=…` solo dentro questa funzione e la stringa si azzera dopo l'invio; nessuna intestazione `Cache-Control` o `Pragma` nella richiesta; maniglie chiuse in `Drop`.
- Niente `println!`, `eprintln!` o registri con indirizzi: gli stati escono solo da `state()`.

- [x] **Passo 1:** prove che devono fallire (in `tiles/engine.rs`, con un `TileFetch` finto che genera PNG 256 × 256 di un colore che dipende dalla tessera, e una cartella temporanea propria della prova):
  - `a_visible_tile_becomes_a_texture`;
  - `the_ui_thread_never_waits_for_tiles`: il finto non risponde mai; 200 chiamate a `frame` finiscono in meno di 200 ms in tutto;
  - `only_visible_tiles_are_fetched`: il finto registra i percorsi; dopo tre viste diverse ogni percorso chiesto era visibile nell'ultima vista data prima della sua partenza;
  - `a_fresh_tile_on_disk_makes_no_request`;
  - `an_expired_tile_is_revalidated_with_its_etag`: la richiesta porta `If-None-Match`; con 304 il foglietto si rinnova con `CacheMeta::revalidated` e non si riscrive l'immagine; `a_304_with_no_store_deletes_the_tile`;
  - `a_tile_past_its_allowance_is_deleted_not_shown`: scaduta, rete in errore, fuori da `stale-if-error` → nessuna texture e file tolti;
  - `a_stale_tile_is_shown_only_inside_stale_if_error`;
  - `no_store_never_reaches_the_disk`: risposta con `no-store` → texture sì, cartella vuota; lo stesso per Satellite senza intestazioni;
  - `the_key_never_reaches_files_or_errors`: con una chiave finta e un 498: nessun nome di file né contenuto della cartella la contiene; `format!("{:?}")` di `TileRequest`, `Secret`, `HostState` e `FetchError` non la contiene; il percorso che il finto riceve in `TileRequest::path` non la contiene;
  - `changing_or_removing_the_key_clears_the_esri_folder`, e la cartella `osm` resta;
  - `a_wrong_size_image_is_invalid`; `a_json_error_with_status_200_rejects_the_key`;
  - `an_unwritable_cache_falls_back_to_memory`: cartella che è un file → `disk_writable()` falso, texture sì;
  - `memory_is_bounded_to_128_textures`;
  - `now_s_is_taken_before_the_request` (m-13, sopra);
  - in `flight/tiles.rs` (gc-core): `a_304_with_a_past_expires_keeps_the_tile_at_zero` e il caso `past` di `a_304_with_no_store_deletes` corretto (m-12, sopra);
  - in `tiles/winhttp.rs`: `the_token_is_appended_only_to_the_wire_path` (la funzione pura che compone il percorso), `wide_strings_end_with_a_zero` e `a_304_is_a_response_not_a_redirect` (la funzione pura che classifica lo stato: 301, 302, 307, 308 → `Redirect`; 304 → risposta). Nessuna prova apre una connessione.
- [x] **Passo 2:** `cargo test -p gc-app tiles::` e `cargo test -p gc-core flight::tiles`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** prove (le stesse due), `cargo build --offline -p gc-app`, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: motore delle tessere (thread suoi, cache HTTP su disco, WinHTTP, nessun crate nuovo)`.

### Task 15: Mappa

**File:** Modifica `pages/volo/map.rs` (con i campi di `MapMemory`: `MapState` nasce qui e `TileEngine` nel 14, da cui il task 11c non dipende); in `pages/volo.rs` solo `map_area` (il corpo e i nomi dei parametri `_data`, `_track`, `_hud_corners`, `_memory`) e, nelle prove, `check_map_part`; in `widgets.rs` le righe `expect` di `Icon::Home`, `Layers`, `Plus`, `Minus`, `Center` (attaccate a quella di `Video` del task 12: vedi il task 12). `Volo`, `Volo::new()`, `Page::ui` e `draw` non cambiano: la memoria della mappa sta in `map::MapMemory` (che `Volo` tiene dal task 11c) e la copia della traccia la fa già il task 11c.

**Nella pagina (emendamento, dopo il task 11c):** la mappa prende il posto del suo riquadro «In sviluppo» appena il task è unito.
- `map_area(ui: &mut Ui, t: &Tokens, rect: Rect, data: &FlightData, track: &[Vec<LatLon>], hud_corners: bool, memory: &mut map::MapMemory) -> Option<&'static str>` (firma del task 11c: il 15 toglie solo il trattino basso dei quattro parametri) chiama `draw_map` su `rect`, che è `map_rect(left, altezza della riga di stato)`: la colonna sinistra meno la riga di stato e i 14 px sotto (la riga di stato resta in cima). È l'unica funzione che calcola la mappa vera; la usano la pagina e le prove. Un `MapAction::OpenSettings` diventa il valore che `map_area` restituisce, `Some("impostazioni")`: `draw` lo porta in `Placed::goto` e `Page::ui` lo scrive in `cx.goto` (dal task 11a; la firma di `draw` non cambia).
- `MapMemory` (in `map.rs`, con il suo `Default`) riceve i campi della mappa: `MapState` e il `TileEngine` (nasce al primo disegno della pagina: `TileEngine::start(default_cache_dir(), system_fetchers(), …)`, quindi `Option<TileEngine>`, `None` all'inizio). La traccia arriva in `track`: è la copia di `TrackCopy` (task 11c), rifatta solo quando `Track::revision` cambia. Il tempo da armato va in `MapView::armed_for_text` solo con `hud_corners` falso (gli angoli dell'HUD non ci sono e non lo mostrano; spec §5.5, §9.3). Senza chiave (fino al task 17) `key_present` è falso.
- Le icone della mappa perdono il loro `expect(dead_code)`.
- `check_map_part` è l'unico controllo che il task cambia: sostituisce il suo `testkit::check` con le prove di geometria della mappa e non conta più una pastiglia.
- Nessuna condizione sull'armamento: la posizione e casa si disegnano da disarmati. La traccia segue una regola sola (spec §2.6, §9.3): prima del primo armamento della sessione nessuna traccia; dopo il disarmo resta quella dell'ultimo volo; un armamento nuovo ne comincia una nuova. Da disarmati l'etichetta in alto a sinistra dice sempre «Disarmato: nessun volo in corso».

**Interfacce:**
- Consuma: `flight::geo` (task 2), `Fix`, `FlightData` (task 6), `Track` (task 5), `Layer`, `provider`, `HostState` (task 8), `TileEngine` (task 14), `Tokens`, `Icon` (task 10), `testkit` (task 11a), `map_area` con `data`, `track`, `hud_corners` e `MapMemory` (task 11c).
- Produce:

```rust
pub struct MapState { pub zoom: u8, pub layer: Layer, pub follow: bool, free_center: Option<LatLon> }
impl MapState { pub fn new(zoom: u8, layer: Layer) -> MapState }
pub struct MapView<'a> { pub data: &'a FlightData, pub track: &'a [Vec<LatLon>], pub key_present: bool,
    pub armed_for_text: Option<&'a str> }                        // «4:23 da armato» o «—» (armata senza inizio noto, task 6), quando l'HUD non lo mostra
#[derive(Debug, PartialEq)] pub enum MapAction { OpenSettings }
/// Il centro della vista: il drone, l'ultima posizione nota, casa, o niente (spec §9.4).
pub fn center(state: &MapState, data: &FlightData) -> Option<LatLon>;
pub fn status_text(state: HostState, disk_writable: bool, now: Instant) -> Option<(Icon, String)>;
pub fn draw_map(ui: &mut Ui, rect: Rect, t: &Tokens, state: &mut MapState, engine: &mut TileEngine,
                v: &MapView) -> Option<MapAction>;
```

**Come appare:** spec §9 (elementi, comandi, stati e testi, mappa senza tessere). In più:
- ordine del disegno: tessere (o il quadrato `map_land` con il filetto `map_road`), traccia, casa, drone o ultima posizione nota, poi le etichette;
- le etichette usano lo stile `overlay-tag` di `DESIGN.md`: scuro semitrasparente nel tema scuro, chiaro al 90 % con il filetto nel tema chiaro;
- in alto a sinistra, uno sotto l'altro: etichetta di casa, selettore dei livelli (`widgets::segmented`, «Strade», «Satellite»), e sotto il motivo quando Satellite è spento, con «Apri Impostazioni»;
- in alto a destra il nord; sotto, in colonna, «+», «−», «Centra sul drone» (28 px, 6 px fra loro); «Centra» è spento mentre si segue;
- in basso, dal fondo: attribuzione (collegamento che apre `Provider::link` con `ctx.open_url`), barra di scala a destra, etichetta di stato a sinistra; ognuna larga al più la mappa meno 24 px, a capo tra parole;
- l'attribuzione è quella del livello scelto, sempre, anche senza tessere;
- trascinare con il tasto sinistro sposta e toglie «segui»; la rotella cambia un livello per scatto; lo zoom resta fra `MIN_ZOOM` e `MAX_ZOOM`;
- la chiave tolta con il livello Satellite: `state.layer` torna Strade e resta la nota della spec §9.6 (dal task 33 la nota è «Satellite: serve la chiave ArcGIS» e il passaggio lo decide `MapState::resolve`).
- **livelli e unità** (task 2): `tz = geo::tile_zoom(zoom, ppp)`; le tessere vengono da `geo::placed_tiles(centro, tz, misura)` con la misura della mappa in pixel del livello `tz`, cioè punti × 2^(tz − zoom) (con ppp ≥ 1,5 il doppio dei punti: passare i punti chiederebbe un quarto della vista), e si disegnano a 256 / 2^(tz − zoom) punti; al motore (task 14) va `geo::visible_tiles` con gli stessi argomenti. La barra di scala usa il livello della vista, non quello delle tessere: `geo::scale_bar(geo::meters_per_px(centro, zoom), 100.0)` in metri per punto; `None` = niente barra;
- **giro del mondo** (task 2): ogni voce di `placed_tiles` si disegna a `origin − world_px(centro, tz)` dal centro della mappa (scalato come sopra), senza altri conti: la colonna dall'altra parte dell'antimeridiano e ogni copia del mondo in una vista più larga del mondo (a z 3 oltre 2048 punti) hanno già la loro origine. Drone, ultima posizione nota e casa si disegnano una volta per ogni spostamento di `geo::world_shifts(centro, zoom, larghezza, (x − r, x + r))`, con x da `world_px` e r il raggio del simbolo; ogni tratto della traccia passa da `geo::unwrap_path(tratto, zoom)` e si disegna una volta per ogni spostamento di `world_shifts` sull'intervallo in x dei suoi punti (più la mezza linea);
- etichetta di casa senza direzione (`home_bearing_deg` `None` con la distanza presente, drone sopra casa): «Casa N m · —».
- cache delle tessere (task 8, 14): la regola del 304 è «un 304 allunga la vita solo con il suo `max-age`; in ogni altro caso la tiene o l'accorcia; nel dubbio si riscarica» (più stretta di RFC 9111 §4.3.4, apposta). Quindi una tessera rivalidata da un 304 senza `max-age` (senza intestazioni di cache, o con solo `Expires`) resta con le fini di prima, quindi dopo la scadenza torna subito non fresca e la richiesta condizionale si ripete a ogni uso: voluto (task 8); un orologio del PC avanti fa sembrare le risposte più vecchie (età da `Date`) e fa rivalidare più spesso: voluto. La mappa non lo mostra come un errore: nessuno stato né testo nuovo, una tessera in rivalidazione resta disegnata finché il motore la ha in memoria.

- [x] **Passo 1:** prove che devono fallire (motore con il `TileFetch` finto, senza cartella):
  - `the_center_follows_the_spec_order`: drone, poi ultima posizione, poi casa, poi `None`; in «libera» il centro lasciato;
  - `the_attribution_is_always_drawn_and_never_covered`: per i due livelli, con e senza tessere, a 240 e 714 px di larghezza: il testo dell'attribuzione c'è, sta dentro la mappa e nessun'altra etichetta lo tocca;
  - `satellite_without_a_key_is_off_with_its_reason`: segmento spento, testo «Satellite: serve la chiave ArcGIS», pulsante che restituisce `MapAction::OpenSettings`; nessuna tessera Satellite chiesta;
  - `the_vehicle_is_drawn_at_the_center_when_following`; `the_home_mark_is_north_of_the_vehicle_when_home_is_north`;
  - `a_last_known_position_is_hollow_and_labelled`: «Ultima posizione nota · 14:32:07 (da 25 s)»;
  - `without_a_position_the_map_says_so`: il testo della spec §9.4 e nessuna tessera chiesta;
  - `missing_tiles_do_not_hide_the_overlays`: con il finto muto si disegnano lo stesso drone, casa, traccia, nord, barra di scala;
  - `status_texts`: i sei stati della spec §9.6, con il numero HTTP e i minuti giusti, senza indirizzi;
  - `dragging_leaves_follow_and_center_returns_to_it`; `the_wheel_changes_one_level_and_stops_at_the_limits`;
  - `the_scale_bar_is_round_and_fits`;
  - `the_antimeridian_has_no_gap`: centro a lon 179,9, z 3, mappa 714 × 746: la colonna 0 si disegna a destra del bordo del mondo, accanto alla 7, e ogni punto della mappa sta sotto una tessera (o sotto il suo quadrato `map_land`); casa a lon −179,95 si disegna a destra del drone, la traccia che passa l'antimeridiano è un segmento corto;
  - `a_map_wider_than_the_world_has_no_holes`: z 3 (`MIN_ZOOM`) con una mappa più larga di 2048 punti (e alla scala 2,0, con le tessere di z 4): ogni punto della mappa sta sotto una tessera, il drone compare in ogni copia del mondo in vista;
  - `the_home_label_without_a_bearing`: drone sopra casa → «Casa 0 m · —»;
  - `map_texts_never_touch`: le mappe vere, cioè `pages/volo.rs::map_rect` delle colonne 240 × 362 (colonna trascinata al minimo, quattro righe di avvisi e piè di pagina su due righe: la più piccola, circa 240 × 260, con la riga di stato più larga su quattro righe), 354 × 526 (finestra minima, circa 354 × 450), 714 × 746 e 966 × 966, con l'altezza della riga di stato misurata nella prova con i valori più larghi; nei due temi, alle quattro scale, negli stati: in volo; ultima posizione nota; nessuna posizione; Satellite senza chiave; non in linea; chiave rifiutata; cache non scrivibile: `check_overlay` passa e ogni testo sta nella mappa;
  - `the_track_follows_the_session_rule`, due casi: mai armati nella sessione, con posizione e casa → drone e casa ci sono, nessuna traccia, e l'etichetta in alto a sinistra dice, accanto a casa, «Disarmato: nessun volo in corso»; atterrati e disarmati dopo un volo → la traccia dell'ultimo volo c'è ancora, intera, e l'etichetta dice lo stesso «Disarmato: nessun volo in corso» (spec §2.6, §9.3);
  - in `pages/volo.rs`: `check_map_part` riscritto (sopra: nel rettangolo `Placed::map` nessun «In sviluppo», c'è l'attribuzione, le prove di geometria della mappa al posto di `testkit::check`; la riga di stato resta intera sopra, con il suo controllo che non cambia); `the_map_draws_for_a_disarmed_not_armable_vehicle` (disarmato, mai armato, con posizione: il drone c'è, la traccia no); `the_map_asks_for_the_settings` (il pulsante «Apri Impostazioni» di Satellite senza chiave → `Placed::goto` è `Some("impostazioni")`); gli altri controlli per parte restano come sono.
- [x] **Passo 2:** `cargo test -p gc-app volo::`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** prove, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: mappa della schermata di volo con attribuzione sempre in vista`.

### Task 16: Fascia degli avvisi, divisori, preferenze, volo finto

**Non riempie più la pagina** (emendamento): la pagina c'è dal task 11a e HUD, strumenti e mappa ci sono entrati con i task 12, 13 e 15. Questo task aggiunge quello che manca sopra e fra le parti. I riquadri «In sviluppo» (`in_development`, `Look`, `MAP_COMING`, `HUD_COMING`) li ha già tolti il task 15, perché la mappa era l'ultima parte che li usava: qui resta solo la prova che non ne torna nessuno.

**File:** Modifica `pages/volo.rs`, `pages/volo/alerts.rs`, `pages/volo/simpanel.rs`.

**Interfacce:**
- Consuma: tutto quello che precede; `widgets::notice`, `PageCx`, `Profile::recommended_for("BATT_CAPACITY")`; `Status`, `parts`, `status_line`, `map_area`, `hud_area`, `gauges_area` di `pages/volo.rs` (task 11a, 11c, 12, 13, 15).
- Produce:

```rust
// pages/volo.rs
#[derive(Clone, Serialize, Deserialize, PartialEq)]
pub struct FlightPrefs { pub map_w: Option<f32>, pub hud_h: Option<f32>, pub zoom: u8 }   // `satellite: bool` tolto dal task 33
// `Volo` (task 13 e 15) tiene in più le preferenze; `Status` porta in più gli avvisi:
//   pub(crate) rows: Vec<Alert>, pub(crate) rest: Vec<Alert>, pub(crate) key_present: bool
/// Disegna tutta la pagina da uno stato: non riceve `Gcs`.
pub(crate) fn draw(ui: &mut Ui, t: &Tokens, page: &mut Volo, status: &Status) -> Placed;   // come dal task 11c: `Placed::goto` porta la pagina da aprire
// pages/volo/alerts.rs
pub fn alert_text(a: &Alert) -> String;      pub fn alert_short(a: &Alert) -> &'static str;
pub fn alert_look(t: &Tokens, a: &Alert) -> (Color32, Icon);
/// Il valore «EKF» della riga di stato (spec §2.6, §3.3): colore, icona e parola, mai il colore da solo.
pub fn ekf_value(t: &Tokens, link: &LinkPhase, v: &EkfVerdict) -> (Color32, Icon, String);
pub fn draw_alerts(ui: &mut Ui, t: &Tokens, rows: &[Alert], rest: &[Alert]);  // superato dal 04/12: `strip` e `draw_strip`, la fascia fissa in fondo, senza `fold`
// pages/volo/simpanel.rs
pub fn sim_panel(ui: &mut Ui, t: &Tokens, sim: &FakeVehicle);
```

**Regole da fissare:**
- `Page::ui` fa una sola `cx.gcs.read` (lo fa già da 11a): ci aggiunge gli avvisi (`alerts`; `fold` è stato tolto il 04/12, la fascia ordina da sé). Mai `cx.gcs.send`.
- `poll` non fa niente: sessione e traccia sono nel core.
- Dall'alto (superato dal 04/12: la fascia dei messaggi sta in fondo, fissa, due righe): fascia degli avvisi (`widgets::notice` per riga, 6 px fra le righe, 12 px sotto), poi la cornice di `flight::layout::page` sul rettangolo che resta, con le misure delle preferenze (`Split`). La riga di stato resta in cima alla colonna della mappa (spec §2.6).
- Divisori: fascia di 14 px con la maniglia 4 × 56 (`line2`, `acc` al passaggio e durante il trascinamento), cursore di ridimensionamento, doppio clic → `None` (misura iniziale). `DESIGN.md`, Divisori trascinabili. Prendono il posto dei 14 px fissi lasciati dal task 11a: stanno in `PageLayout::v_split` e `h_split`; il divisore orizzontale c'è sempre con la cornice (da 370 px d'altezza). Il trascinamento passa da `map_w_from_pointer` e `hud_h_from_pointer` (task 7), che danno `None` senza cornice o senza divisore: allora la preferenza non cambia.
- Preferenze (come costruite): `gc-core::flight::prefs` (`FlightPrefs`, i divisori come proporzioni della cornice, `Saver` per quando scrivere) e `pages/volo/prefs.rs` (il file `volo.json` nella cartella dei dati, letto all'apertura, scritto atomico dal thread «gc-prefs» 0,5 s dopo l'ultimo cambio e mai durante un trascinamento; un file illeggibile dà i valori iniziali e una nota nella fascia). Non le preferenze di egui: eframe scrive il suo file senza rinomina atomica. Mai una coordinata.
- Il livello della mappa scelto si salvava (spec §9.2; assegnato qui dal coordinatore dopo la revisione del task 15): **regola cambiata dal task 33**: il livello del selettore vale solo per la sessione e non si salva; si salva solo lo zoom (`FlightPrefs::zoom`), e il livello di apertura è la mappa predefinita delle Impostazioni (`flight::prefs::DefaultMap`). Il passaggio da Satellite a Strade senza chiave dice ora «Satellite: serve la chiave ArcGIS» (la vecchia nota «Chiave ArcGIS non più presente: livello Strade.» non c'è più).
- **Il verdetto dell'EKF nella riga di stato** (spec §2.6, §3.3; scelta provvisoria A11 della spec): `status_line` aggiunge, dopo il GPS, il valore di `ekf_value(t, &status.data.link, &status.data.ekf)`, che va a capo come gli altri a valori interi. Cinque casi, ognuno con la sua icona e la sua parola: da non `Connected`, o con `Missing` → trattino grigio, «EKF —» (non noto o scaduto); `Ok` → spunta (tono ok), «EKF ok»; `NoVerdict { worst }` → triangolo ambra, «EKF N,NN senza soglia» (la varianza più alta, senza verdetto: soglia non letta, durante ogni scaricamento dei parametri e dopo ogni riavvio, o non valida); `Over { which, value, .. }` → croce rossa, «EKF oltre la soglia: <nome> N,NN»; `Fault { which }` → croce rossa, «EKF guasto: <nome> non valida». I nomi delle varianze sono quelli del §7; i numeri con `fmt.rs`, mai «NaN» o «inf». È il solo posto dove si vedono «Ok» e il numero senza verdetto; «oltre la soglia» e il guasto hanno anche la riga 7 della fascia. `check_status_part` (task 11a) passa da cinque a sei valori interi nella colonna.
- Testi degli avvisi: spec §7, con i numeri di `fmt.rs`. «Altri avvisi: » seguito dai nomi brevi separati da « · » (superato dal 04/12: il contatore «+N altri · peggiore: …» della fascia fissa).
- **Nessun riquadro «In sviluppo»:** il task 15 ha già tolto `in_development`, `Look`, `MAP_COMING` e `HUD_COMING`; resta la costante `IN_DEVELOPMENT` delle prove, che controllano che nessuno torni. Niente da togliere qui; la spec §2.7 la aggiorna il task 18.
- Con `--sim`, sotto la cornice non c'è posto: il pannello «Volo finto» è una finestra di egui (`egui::Window`, ripiegata all'apertura, che si può spostare) disegnata da `Page::ui` dopo `draw`, con: «Decolla», «Atterra», e gli interruttori «GPS perso», «Failsafe», «Batteria bassa», «EKF oltre la soglia», «Pausa del collegamento 5 s» (`FakeVehicle::drop_link`: il drone continua a volare, solo non si sente; non `pause_heartbeat`, che è un riavvio della scheda, giro 3 del task 9, M2). Le prove disegnate della pagina non la comprendono: `draw` non conosce il veicolo finto.
  - Aggiornamento futuro (richiesta del proprietario, 03/12): pulsanti che simulano guasti nella schermata di volo

- [x] **Passo 1:** prove che devono fallire:
  - `alert_texts_match_the_spec`: una per riga della tabella della spec §7, con i numeri formattati («Collegamento perso da 12 s: …», «EKF oltre la soglia: varianza bussola 0,90 (FS_EKF_THRESH 0,80).», e per `EkfFault` «Guasto del filtro EKF: varianza posizione orizzontale non valida.», mai «NaN» o «inf»), comprese le righe 2b, 5b, 11b, 11c e i testi senza dato: `LinkLost { secs: None }` «Collegamento perso: nessun dato dal drone. I valori scaduti sono segnati con —.», `LinkFailed` «Collegamento non riuscito: nessun dato dal drone.» (anche per il primo TCP che non si apre), `AttitudeMissing` «Assetto non disponibile.», `BatteryThresholdsUnread` con e senza tensione («… tensione 11,20 V non giudicata.», «… tensione non nota.»), `BatteryUnknown` con le due soglie e con una sola, `NoFix { fix: None }` «Stato del GPS non ricevuto.»;
  - `the_rest_row_lists_short_names`: anche «Collegamento non riuscito», «Assetto fermo» per `AttitudeMissing`, «Soglie batteria», «Batteria», «GPS» per `NoFix { fix: None }`;
  - il valore «EKF» della riga di stato, un caso per prova (`ekf_value`: icona, colore e testo; le cinque icone e le cinque parole tutte diverse fra loro): `the_ekf_value_is_a_dash_when_unknown` (`Missing` → «EKF —» con il trattino; da non collegati `flight_data` dà già `Missing`, task 6); `the_ekf_value_is_ok_only_with_a_valid_threshold` (`Ok` → «EKF ok» con la spunta); `the_ekf_value_without_a_threshold_shows_the_number` (`NoVerdict { worst: 0,07 }` → «EKF 0,07 senza soglia» con il triangolo, mai «ok»); `the_ekf_value_over_the_threshold` (`Over { Compass, 0,9, 0,8 }` → «EKF oltre la soglia: bussola 0,90» con la croce); `the_ekf_value_of_a_filter_fault` (`Fault { PosHoriz }` → «EKF guasto: posizione orizzontale non valida» con la croce, mai «NaN»);
  - `every_ekf_value_draws_clean`: la riga di stato da sola e la pagina, a 1000 × 640 e 1360 × 860, nei due temi, alle scale 1 e 2, con ognuno dei cinque valori e con il più largo («EKF guasto: posizione orizzontale non valida») insieme ai valori più larghi degli altri: `testkit::check` sulla riga di stato (`Shot::cut`: nessun testo accorciato o fuori dal ritaglio) e `check_overlay` sulla pagina passano, il valore va a capo intero, la riga di stato resta sopra `Placed::map`;
  - `preferences_round_trip_without_coordinates`: i campi di `FlightPrefs` sono solo quei quattro (la prova li serializza e conta le chiavi);
  - `a_double_click_on_a_divider_restores_the_default`;
  - `the_draw_function_has_no_gcs`: `draw` si chiama nella prova con uno `Status` costruito a mano, senza `Gcs` (è la prova che il disegno non può mandare comandi);
  - `no_in_development_panel_is_left`: in ogni stato della prova qui sotto nessun testo «IN SVILUPPO» e nessuna delle righe dei riquadri;
  - `every_state_of_the_page_draws_clean`: con `testkit::draw_fixed` e `Chrome::FLIGHT`, a 1000 × 640 e 1360 × 860, nei due temi, alle quattro scale, negli stati: (a) nessun collegamento; (b) collegato, disarmato, senza fix, non armabile; (c) in volo con tutti i dati; (d) assetto fermo; (e) collegamento perso con l'ultima posizione nota; (f) sei avvisi insieme; (g) parametri non letti (la riga di stato dice «EKF N,NN senza soglia», mai «EKF ok»); (h) Satellite senza chiave; (i) mappa non in linea; (j) chiave rifiutata; (k) i valori più larghi. Per ognuno: `check_overlay` passa; HUD e strumenti stanno nei rettangoli di `flight::layout::page`, la mappa in `Placed::map` (`map_rect`: la colonna sinistra meno la riga di stato e i suoi 14 px); la fascia degli avvisi non tocca la cornice; la riga di stato è intera sopra la mappa; alla finestra minima con sei avvisi gli strumenti ci sono ancora (forma compatta);
  - `the_page_never_scrolls`: l'altezza disegnata non supera l'area in nessuno degli stati.
- [x] **Passo 2:** `cargo test -p gc-app volo::`: FAIL. **Passo 3:** implementa.
- [x] **Passo 4:** prove, clippy, fmt: PASS. Poi `cargo run -p gc-app -- --sim`: «Decolla» apre la schermata da un'altra pagina; orizzonte, nastri, strumenti, traccia e casa si muovono; «Pausa del collegamento» toglie l'orizzonte dopo 1 s e mostra l'ultima posizione nota; «GPS perso», «Failsafe», «Batteria bassa» danno i loro avvisi; i divisori si trascinano e tornano con il doppio clic. Cattura la finestra dell'applicazione nei due temi alle due misure e allega le immagini al rapporto. (La parte con la finestra non è stata fatta, per la regola di non aprire l'applicazione: è la lista PC di `Docs/Verifica_volo.md`; «Decolla apre la schermata da un'altra pagina» non si prova da lì, perché il pannello «Volo finto» sta nella schermata di volo: si prova al banco.)
- [x] **Passo 5:** commit `G-Controller: schermata di volo (fascia degli avvisi, divisori, preferenze, volo finto), senza più parti in sviluppo`.

### Task 17: Chiave ArcGIS e cache nelle Impostazioni

**Dipende dalla pagina «Impostazioni»** (`setup-page-brief.md`). Se la linea non l'ha ancora, questo task aspetta: il resto del piano è completo senza.

**File:** Modifica la pagina Impostazioni (pannello «Mappe») e `pages/volo.rs`.

**Interfacce:**
- Consuma: `arcgis_key() -> Option<&ApiKey>` della pagina Impostazioni, o la forma equivalente che quella pagina ha consegnato (se è diversa, si adatta solo questa colla); `TileEngine::set_key(chiave, numero)`, `key_seq`, `satellite_ok`, `clear_disk`, `disk_bytes`, `declared_fresh(Layer) -> Option<Declared>`.
- Produce: la schermata di volo passa la chiave al motore a ogni cambiamento; nel pannello «Mappe» due righe nuove e un pulsante.

**Regole da fissare:**
- La chiave passa dalla pagina Impostazioni al motore come `Secret`, costruito nel punto in cui la si legge; la schermata di volo non la tiene in un campo suo e non la confronta: confronta solo «c'è / non c'è» e un numero di versione che la pagina Impostazioni aumenta a ogni salvataggio o rimozione.
- Pannello «Mappe»: la frase «Le mappe arriveranno con la schermata di volo» si toglie. Righe nuove: «Cache delle mappe: N,N MB» («—» finché il thread non l'ha misurata); «Validità dichiarata dai servizi: Strade N h · Satellite N h» («—» finché non è arrivata una tessera; per Satellite «non conservabile» se il servizio non manda intestazioni di cache); il pulsante «Svuota la cache delle mappe», con conferma. Una riga di testo: «Le richieste delle tessere dicono a OpenStreetMap e a Esri quale zona stai guardando.»
- Rimuovere o cambiare la chiave svuota la cartella `esri` (lo fa `set_key`).

- [x] **Passo 1:** prove che devono fallire: `removing_the_key_turns_satellite_off_and_clears_esri`; `the_cache_lines_show_dashes_before_the_first_measure`; `the_settings_panel_draws_clean` (stati: senza misura, con misura, Satellite «non conservabile»; due misure di finestra, due temi, quattro scale); `the_key_is_not_in_the_flight_page_state` (`format!("{:?}")` della pagina non contiene la chiave di prova).
- [x] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** prove del codice toccato, clippy, fmt: PASS.
- [x] **Passo 5:** commit `G-Controller: la schermata di volo usa la chiave delle Impostazioni; cache delle mappe misurata e svuotabile`.

### Task 18: Documenti

**File:**
- Modifica: `DESIGN.md`, `PRODUCT.md`, `Docs/Analisi_G-Controller.md`, `Docs/Piano_Base_G-Controller.md`, `README.md` se elenca le schermate, l'elenco delle licenze dell'installatore.
- Modifica anche: `Docs/Schermata_di_volo.md` (la spec) e `Docs/Piano_Volo.md` (questo piano), che esistono già. Crea: `Docs/Verifica_volo.md`.

- [x] **Passo 1:** `DESIGN.md`, allineato a quello che è stato costruito:
  - Layout: la riga della schermata di volo con i limiti veri (HUD fino a max(140, altezza − 314), strumenti almeno 216: la cornice più bassa è 370 px) e la fascia degli avvisi;
  - Navigation: la voce «Schermata di volo» nel gruppo «Scheda» e il binario stretto ci sono già (task 11a); si aggiunge l'apertura all'armamento (task 11b);
  - la sezione «Schermata di volo» scritta dal task 11a: via i riquadri «In sviluppo», restano la riga di stato e le parti vere; nella spec, il §2.7 senza i riquadri;
  - nella sezione «Mappa»: l'`overlay-tag` della mappa è più piccolo di quello generico (margine 8 × 4 invece di «0 10px», va a capo invece di stare alto 28; token `overlay` e `overlay_ink`), e l'ordine con cui una mappa troppo bassa toglie le etichette: prima la barra di scala; il selettore dei livelli (anche senza motivo: la predefinita si cambia nelle Impostazioni), il pulsante «Apri Impostazioni» del motivo, il motivo della chiave che manca e l'etichetta di stato del servizio, in quest'ordine; la nota del passaggio a Strade, l'attribuzione, casa e l'ultima posizione mai;
  - «HUD stile PFD»: riscritto dalla spec §5 (due strati, regole di presenza per misura, tratteggio sotto l'orizzonte, finestrella del variometro, pastiglia con il testo scuro); via la frase su «Scambia»; l'ambra della batteria da `BATT_LOW_VOLT`, non da 10,5 V;
  - «Griglia strumenti 3+3»: nomi, fonti, forma compatta, soglie dai parametri;
  - sezioni nuove «Mappa» e «Fascia degli avvisi del volo»;
  - le tre scelte del programma con quella scritta: freschezza 1,0 s e 2,0 s; messaggi degli ultimi 30 s; due richieste insieme e otto al secondo per servizio;
  - i token: `*-map-field`, `*-map-field-2` e `*-map-water` segnati «solo nelle bozze».
- [x] **Passo 2:** `PRODUCT.md`: i sei strumenti con «comando motori» (decisione 1, del proprietario) e la frase sulla schermata è già allineata dal task 11a (sempre raggiungibile, si apre da sola all'armamento, cresce un pezzo alla volta). `Analisi` §3 (riga Flight Data, già allineata dal task 11a per l'apertura), §6 (la mappa è fatta in casa, senza `walkers`), §10 e §10.1 (che cosa resta da verificare). `Piano_Base`, «Dopo la base»: la cache su disco è una cache HTTP secondo i termini, con il rimando alla spec §8.
- [x] **Passo 3:** `Docs/Verifica_volo.md`: la lista del task 19, nello stile di `Verifica_al_banco_base.md` (caselle, che cosa fare, che cosa si deve vedere, righe da riempire).
- [x] **Passo 4:** licenze: con `cargo tree -p gc-app -e normal --target x86_64-pc-windows-msvc` controlla che l'elenco dell'installatore copra `image`, `zune-jpeg`, `zune-core` e `windows-sys`; aggiungi quelle che mancano prendendo il testo dal crate sul disco. Aggiungi le attribuzioni di OpenStreetMap ed Esri alla pagina delle note di terze parti.
- [x] **Passo 5:** cerca in tutti i documenti toccati: nessun TODO, nessuna frase che contraddice il codice, nessuna chiave. Controlla che ogni token di `Tokens` e di `HudTokens` sia letto da codice di produzione (il compilatore non lo dice: il `PartialEq` derivato conta come lettura); un token che nessuno usa si toglie da `theme.rs` e da `DESIGN.md`. `cargo fmt --check`: PASS.
- [x] **Passo 6:** commit `G-Controller: documenti della schermata di volo`.

### Task 19: Verifica dell'utente al PC, al banco e sul campo

**File:** Modifica `Docs/Verifica_volo.md` (la lista che il proprietario segue, scritta dal task 18: qui sotto ne è la fonte; esiti e data), `Docs/Schermata_di_volo.md` §12 (risposte), e il codice solo dove una verifica smentisce una regola, con la sua prova.

La fa il proprietario; l'agente prepara la build, guida e scrive gli esiti. **Eliche tolte** per tutto quello che si fa al banco.

- [ ] **Passo 1, al PC con `--sim`** (`cargo build --release -p gc-app`, poi `gc-app --sim`):
  - «Decolla» dal pannello «Volo finto» (che c'è solo nella schermata di volo): armato, tempo e traccia partono; l'apertura da un'altra pagina si prova al banco, armando la scheda vera (passo 3);
  - i divisori si trascinano, restano dopo il riavvio dell'applicazione, tornano con il doppio clic;
  - finestra minima e ingrandita, due temi, scala di Windows 100 % e 200 %: niente tagliato o sovrapposto, a occhio;
  - «Pausa del collegamento»: l'orizzonte sparisce entro circa 1 s, la mappa mostra «Ultima posizione nota», e al ritorno traccia e tempo continuano;
  - «GPS perso», «Failsafe», «Batteria bassa», «EKF oltre la soglia»: l'avviso giusto, con icona e parola;
  - uso della CPU nel Gestione attività con la schermata aperta in volo finto: ______ %.
- [ ] **Passo 2, mappe, con internet:**
  - Strade: le tessere arrivano, l'attribuzione è in vista e apre la pagina giusta;
  - staccare la rete: «Mappa non in linea», le tessere già viste restano, il resto è griglia; l'HUD non rallenta;
  - riaprire il giorno dopo senza rete: annotare che cosa si vede ancora;
  - i 304 dei due servizi (regola del task 8: «un 304 allunga la vita solo con il suo `max-age`; in ogni altro caso la tiene o l'accorcia; nel dubbio si riscarica» (più stretta di RFC 9111 §4.3.4, apposta); con un 304 senza intestazioni di cache ogni uso di una tessera scaduta è una richiesta condizionale, e un orologio del PC avanti fa rivalidare più spesso): i 304 di Strade ripetono `Cache-Control` / `Expires` / `ETag`? ______; quelli di Satellite? ______; ora del PC contro un orologio di riferimento: ______ s;
  - con la chiave ArcGIS nelle Impostazioni: il privilegio che ha funzionato: ______; la «validità dichiarata» di Satellite letta nelle Impostazioni: ______; il testo dei «Acknowledgments» sulla pagina dell'elemento World Imagery: ______; lo zoom più alto con immagini vere nella zona di volo: ______; la carta di credito è stata chiesta per l'account gratuito? ______;
  - chiave sbagliata di proposito: «Chiave ArcGIS rifiutata (HTTP …)», e Strade continua;
  - rimuovere la chiave: Satellite si spegne e la cache Esri si svuota (la riga della cache scende).
- [ ] **Passo 3, al banco con la scheda, senza eliche:**
  - i flussi nuovi arrivano alle frequenze chieste (Stato dei sensori, messaggi al secondo): ATTITUDE ______ Hz, GLOBAL_POSITION_INT ______ Hz, EKF_STATUS_REPORT ______ Hz;
  - muovendo il drone a mano l'orizzonte segue senza scatti e senza ritardo visibile; rollio a destra = orizzonte che ruota a sinistra;
  - portare a mano il muso oltre la verticale e tornare (spec §12, B7: dedotto dalla rappresentazione degli angoli, non ancora osservato): in ATTITUDE (Stato dei sensori o pymavlink) rollio e prua saltano di circa 180° e il beccheggio si riflette; l'orizzonte salta a B senza mostrare per un istante un assetto «a coltello»; annotare: ______;
  - al chiuso senza fix: posizione, velocità e mappa dicono «—» o «Nessuna posizione», mai zero; annotare i `flags` dell'EKF: ______ (atteso circa 165 subito dopo l'accensione, `AID_NONE`);
  - perdita del GPS (antenna coperta o staccata, all'aperto con il fix): `flags` 831 per ______ s (atteso circa 7, `posRetryTimeNoVel_ms`; finto `GPS_HOLD_S` 7 s), poi 37 per ______ s (atteso fino a circa 15, `tiltDriftTimeMax_ms`; finto `GPS_NONE_S` 15 s), poi 165 (i bit verificati in `updateFilterStatus`; finto lo stesso); latitudine e longitudine di GLOBAL_POSITION_INT restano ferme e diverse da zero; la mappa passa a «ultima posizione nota» quando si spegne il bit 16. Tempi letti nel sorgente (task 9), da confermare qui;
  - le voci del veicolo finto da misurare o da confermare sulla scheda (task 9, ognuna «atteso …, finto …»; quelle non verificate sono scritte in `sim/flight.rs` come «non verificato»):
    - dall'accensione al fix 3D: ______ s (finto `COLD_FIX_S` 30 s); dal fix ai `flags` 831: ______ s (atteso 10 s, `calcGpsGoodToAlign`; finto 10 s); dal 831 alla casa (HOME_POSITION): ______ s (atteso subito, `update_home_from_EKF`; finto subito);
    - durante la perdita del GPS: le quattro varianze di EKF_STATUS_REPORT ogni 2 s: ______ (atteso non noto: forse ferme, forse salgono; finto ferme), e al ritorno del GPS: ______;
    - GPS tornato dopo oltre 15 s di perdita: dal ritorno al 831: ______ s (atteso 10 s se `calcGpsGoodToAlign` riparte, subito se no; finto `GPS_REALIGN_S` 10 s); latitudine e longitudine in quel tempo: quelle del GPS? ______ (atteso sì, `getLLH`; finto sì);
    - armati senza eliche, in Loiter con il fix, poi antenna coperta: da quando si spegne il bit 16 al testo «EKF variance: position lost»: ______ s (atteso circa 1 s, `ekf_check`; finto 1 s); poi «EKF Failsafe: changed to Land Mode», modo Land, heartbeat CRITICAL? ______ (atteso sì con `FS_EKF_ACTION` 1; finto sì); dopo la pausa la discesa è come quella con il GPS? ______ (atteso sì, `nogps_run` chiama `land_run_vertical_control` come `gps_run`; finto sì); al ritorno del GPS «EKF Failsafe Cleared» e il modo resta Land? ______ (atteso sì, `failsafe_ekf_off_event`; finto sì); da disarmati, GPS coperto e poi scoperto: «EKF variance: position lost» e poi nessun «EKF Failsafe Cleared»? ______ (atteso sì, l'avviso si accende solo da armati; finto sì);
    - nello stesso caso, il failsafe del dead reckoning (`FS_DR_ENABLE` 2): testi «Dead Reckoning …» o cambio di modo? ______ (atteso nessuno: senza Pitot e con `EK3_DRAG_BCOEF` 0 l'EKF non va in dead reckoning, `updateFilterStatus`; finto nessuno);
    - batteria bassa senza eliche, armati, con `BATT_LOW_VOLT` alzato sopra la tensione per la prova (e poi rimesso): dopo ______ s dall'armo (atteso `BATT_LOW_TIMER` 10 s; finto 10 s) il testo «Battery 1 is low N.NNV used N mAh» e poi «Battery Failsafe», WARNING? ______ (atteso sì; finto sì); heartbeat CRITICAL e bit `BATTERY` non sano? ______ (atteso sì; finto sì); armando con la batteria già bassa da minuti, il testo dopo ______ s dall'armo (atteso `BATT_LOW_TIMER` dall'armo, il conto non corre da disarmati; finto 10 s dall'armo); dopo il disarmo il CRITICAL resta fino al riavvio? ______ (atteso sì; finto sì); la tensione confrontata è quella misurata (`BATT_FS_VOLTSRC` 0)? ______ (atteso sì, `check_failsafe_types`; finto la misurata);
    - failsafe della radio da armati senza eliche (radiocomando spento): dopo ______ s (atteso `RC_FS_TIMEOUT` 1 s; finto 1 s) a terra «Radio Failsafe - Disarming» e disarmo? ______ (atteso sì, `should_disarm_on_failsafe`; finto sì); da disarmati con la radio mai accesa dall'accensione: nessun failsafe? ______ (atteso sì, `set_throttle_and_failsafe`; finto sì);
    - riavvio della scheda (spegnere e riaccendere, al chiuso o all'aperto): la casa torna dopo ______ s e i mAh usati ripartono da 0? ______ (atteso: come dall'accensione, casa dopo fix + 10 s, mAh da 0; finto lo stesso, a freddo);
  - all'aperto con il fix: il drone è sulla mappa al posto giusto; casa compare dopo l'armamento (armando con lo strumento che si usa oggi);
  - quota: alzando il drone di 1 m a mano la quota sale di circa 1 m;
  - `BATT_CAPACITY` sulla scheda: ______; la percentuale è mostrata o nascosta come dice la spec §6.6; tensione contro il multimetro: ______ V;
  - durata dello scaricamento dei parametri al collegamento (quanto resta ambra la riga 11b «Soglie della batteria non ancora lette», spec §7): ______ s; dopo una riapertura o un riavvio: ______ s;
  - `system_status` e bit `RC_RECEIVER` provocando un failsafe senza eliche (per esempio il failsafe della GCS, se è acceso): che cosa mostra la fascia: ______;
  - segno di `alt_error` (per il task 20). G-Controller non lo mostra (nessun task lo legge prima del 20): si legge con pymavlink nell'ambiente WSL del progetto. Eliche tolte. Passi:
    1. G-Controller scollegato (Scollega), perché il collegamento TCP 5760 della scheda accetta un solo client; oppure, se la scheda manda anche su UDP, la porta UDP in uso, con G-Controller chiuso.
    2. In WSL: `source ~/apvenv/bin/activate`, poi un comando di poche righe di Python, scritto lì e non salvato nel repository: `mavutil.mavlink_connection("tcp:192.168.100.204:5760")`, `wait_heartbeat()`, la richiesta del messaggio 62 a 2 Hz (`MAV_CMD_SET_MESSAGE_INTERVAL`, 500 000 µs) e un ciclo che per ogni NAV_CONTROLLER_OUTPUT stampa `alt_error` e, dallo stesso giro, `relative_alt` di GLOBAL_POSITION_INT in metri.
    3. Disarmato, in AltHold (il modo si cambia dal radiocomando o dal joypad, come oggi): alzare a mano il drone di circa 1 m sopra la quota in cui è entrato in AltHold e annotare il segno di `alt_error`; poi abbassarlo sotto e annotare di nuovo. Se l'AltHold da disarmati non insegue una quota (`alt_error` fermo a 0), ripetere con il cambio della quota voluta dallo stick del gas, sempre senza eliche.
    4. Annotare: salendo sopra la quota voluta `alt_error` è ______ (positivo / negativo), scendendo sotto è ______; con 1 m di scarto il valore è circa ______ m; firmware letto nella Stato: ______. Poi ricollegare G-Controller.
  - spegnere il Wi-Fi del PC per 10 s da armato: orizzonte tolto, avviso «Collegamento perso da N s», ritorno pulito senza una seconda apertura della pagina; il tempo da armato è «—» al ritorno e torna quello di prima appena arriva l'orologio della scheda (task 5): dopo ______ s; se resta «—» per il resto del volo, annotarlo, con la latenza dell'ultimo campione prima della caduta (Stato dei sensori o pymavlink: ritardo di ATTITUDE): ______ (è la misura che dice se la tolleranza di 1 s regge);
  - deriva dell'orologio della scheda contro quello del PC, dopo almeno un'ora di collegamento: `time_boot_ms` di ATTITUDE contro l'orologio del PC all'inizio e alla fine (pymavlink in WSL, oppure il registro della GCS): ______ ppm, più lenta / più veloce: ______ (il bordo alto della prova dell'orologio cresce a 200 ppm, task 5; oltre, dopo ore di collegamento un silenzio lascia il tempo a «—»);
  - senza eliche, armati, col Wi-Fi del PC spento: riavviare la scheda e riaccendere il Wi-Fi: il tempo da armato resta «—» (la prova dell'orologio dice un altro avvio) e la traccia si spezza; annotare se la scheda è tornata armata o disarmata: ______;
  - se capita (in volo o al banco) che la stessa scheda si riavvii e torni già armata: la schermata di volo non si riapre da sola (spec §2.2, task 11b: stessa sessione, il conto non sale); annotare da quale pagina, se il pilota l'ha cercata e se la pastiglia «ARMATO» della barra in alto è bastata: ______;
  - limite atteso (task 5): col Wi-Fi spento disarmare e riarmare senza riavviare: al ritorno il tempo continua dal primo armamento (lo stesso avvio, l'orologio non vede il cambio). Annotare che cosa si vede: ______;
- [ ] **Passo 4, sul campo, al primo volo utile:** tema chiaro al sole: si legge? Traccia e casa corrispondono al volo? La mappa, senza internet, mostra quello che la spec §8.3 promette?
- [ ] **Passo 5:** scrivi gli esiti; correggi con la loro prova le regole smentite (bit dell'EKF, testo dell'attribuzione, zoom massimo di Satellite); porta nella spec le risposte del proprietario alle scelte ancora provvisorie (§12). Il segno di `alt_error` va in `Docs/Verifica_volo.md`: è la condizione del task 20. Controlli del codice toccato: PASS.
- [ ] **Passo 6:** commit `G-Controller: verifica della schermata di volo al PC, al banco e sul campo`.

### Task 20: Obiettivo di quota

**Dopo il task 19, e solo con l'esito della verifica al banco del segno di `alt_error`** (passo 3 del task 19) scritto in `Docs/Verifica_volo.md`. Senza quell'esito il task non parte: un indice dell'obiettivo dalla parte sbagliata è un dato falso. Fino ad allora l'obiettivo non esiste sulla pagina (spec §3.4). È l'unico task del piano che conosce l'obiettivo di quota: tutto quello che lo riguarda sta qui.

**File:**
- `crates/gc-core/src/flight/telemetry.rs`: `pub struct Nav { pub alt_error_m: f32, pub at: Instant }`, il campo `nav: Option<Nav>` di `FlightTelemetry`, NAV_CONTROLLER_OUTPUT → `nav` in `apply`, scadenza con `streams::valid_for(62)` (6 s) in `expire`.
- `crates/gc-core/src/streams.rs`: `(62, 2.0)` in `STREAMS`, e la prova `flight_streams_are_asked` con 62 → 500 000.
- `flight/gauges.rs`: `has_alt_target`; `AltScale::update(&mut self, alt_m: f64, target_m: Option<f64>)` (fondo scala 2 × obiettivo) e il campo `auto` di `AltDial`; le prove `a_target_sits_at_twelve` (obiettivo 25 → fondo scala 50, `auto` falso, maggiori 10, minori 2; obiettivo 1 → fondo scala 2) e `a_zero_or_negative_target_is_no_target` (un obiettivo ≤ 0, non finito, o per cui `nice_step(2 × obiettivo / 6)` dà `None`, come f64::MAX, è nessun obiettivo: scala automatica; la prova copre 0, −5, NaN, ∞ e f64::MAX); le chiamate esistenti passano `None`.
- `flight/view.rs`: `alt_target: Option<f32>` in `FlightData`, con la prova `the_alt_target_exists_only_in_altitude_modes`.
- `sim/flight.rs` e `sim.rs`: NAV_CONTROLLER_OUTPUT del finto (la variante 62 in `Stream`), con `alt_error` del segno verificato; a terra 0.
- `pages/volo/hud.rs`: l'indice magenta sul nastro della quota; la prova `there_is_no_alt_target_on_the_tape` (task 12) diventa `the_alt_target_bug_shows_only_with_a_target`.
- `pages/volo/gauges.rs`: indice e «obiettivo N m» nel quadrante della quota, al posto di «scala automatica» quando c'è un obiettivo; la regola «il quadrante della quota è sempre a scala automatica» (task 13) cade, e la prova `the_alt_dial_is_always_auto_scale` diventa `the_alt_dial_shows_target_or_auto`.
- `Docs/Schermata_di_volo.md` §3.1, §3.4, §3.5, §5.3, §6; `DESIGN.md` «Quadrante della quota a scala automatica» e «HUD stile PFD»: via le frasi «solo dopo la verifica», con il segno verificato e il rimando all'esito.
- `pages/volo.rs` no: i dati arrivano a `hud.rs` e `gauges.rs` da `status.data`.

**Regole da fissare:**
- Il segno: quello che la verifica ha trovato sulla scheda (ArduCopter V4.8.0-dev); la formula si scrive con il segno verificato e con il riferimento all'esito. Se la verifica dice che il segno cambia con la versione del firmware, l'obiettivo si mostra solo per le versioni verificate (`Vehicle::firmware`).
- `has_alt_target(custom_mode)`: 2 AltHold, 3 Auto, 4 Guided, 5 Loiter, 6 RTL, 7 Circle, 16 PosHold, 17 Brake, 21 SmartRTL; non 9 Land; solo per un veicolo di ArduCopter.
- `alt_target = rel_alt ± alt_error` (segno verificato), solo con `has_alt_target` e un NAV_CONTROLLER_OUTPUT non scaduto.

- [ ] **Passo 1:** prove che devono fallire: `nav_controller_output_fills_nav` e `nav_expires_with_its_stream` (telemetria); `flight_streams_are_asked` con il 62; `alt_target_modes` (veri e falsi come sopra); `a_target_sits_at_twelve`, `a_zero_or_negative_target_is_no_target`; `the_alt_target_exists_only_in_altitude_modes` e `the_alt_target_follows_the_verified_sign` (i numeri dell'esito al banco: salendo e scendendo in AltHold); `the_alt_target_bug_shows_only_with_a_target` (HUD, al posto di `there_is_no_alt_target_on_the_tape`); `the_alt_dial_shows_target_or_auto` (strumenti, al posto di `the_alt_dial_is_always_auto_scale`); il finto manda `alt_error` con lo stesso segno della scheda.
- [ ] **Passo 2:** FAIL. **Passo 3:** implementa. **Passo 4:** prove del codice toccato (`gc-core` `flight::` `streams::` `sim::`; `gc-app` `volo::`), clippy, fmt: PASS.
- [ ] **Passo 5:** commit `G-Controller: obiettivo di quota nell'HUD e nel quadrante, con il segno verificato al banco`.

## Dopo questo piano

«Scambia», se manca; una fonte di mappe che permetta l'uso senza rete; missioni e recinto sulla mappa; la fascia degli avvisi del volo e quella del joypad riguardate insieme.

## Addestramento nel simulatore (approvato dal proprietario il 03/12)

**Che cosa ha chiesto il proprietario (03/12):** «nel simulatore invece della mappa metti il figurino 3d del drone simulato che si muove in un ambiente artificiale, magari deve fare curve, aggirare ostacoli, in maniera che sia un training per il pilota con il joypad (di fatto invece della mappa rappresentazione 3d dell'ambiente simulato); cerca on line come fanno altri (programmalo nella sezione volo)». Poi: il drone è «il figurino stile quello che si vede nello stato dei sensori»; «già ti anticipo di cercare una libreria o motore 3d e scaricalo»; «hai già la mia approvazione»; «quindi anche il figurino può essere fatto meglio con il motore 3d però come stile quello che ti ho detto».

**Obiettivo:** quando il collegamento è «Simulatore», il rettangolo della mappa della schermata di volo mostra una vista 3D del drone finto in un campo artificiale con un percorso (decollo, hovering, curve, ostacoli da aggirare, atterraggio), così il pilota impara il joypad prima di volare con il F450. Con una scheda vera la mappa resta com'è, e le due cose non si confondono mai.

**Ricerca:** [Ricerche/Addestramento_simulato.md](Ricerche/Addestramento_simulato.md) (fonti, fatti e deduzioni distinti). Quello che ne viene qui sotto lo cita come «ricerca §N».

**Ordine di lavoro:** il piano segue l'ordine Base → Calibrazioni → Joypad → Volo; questa parte sta in Volo, dopo i task 1-20. Possono partire prima, se il coordinatore ha posto, solo i task che non dipendono da nessun task del volo: **22, 23, 24, 25** (core puro e geometria del figurino). Gli altri aspettano i task nominati nella tabella sotto.

### Il disegno

**Dove compare.** Nel rettangolo della mappa (`pages/volo.rs::map_rect`, `Placed::map`), al posto di `map_area`, solo mentre il collegamento è `Proto::Sim` («Simulatore», `conn.rs`). Con UDP o TCP la mappa del task 15, sempre: la vista di addestramento non esiste con una scheda vera (la sua memoria chiede un `&FakeVehicle`, che c'è solo con il simulatore). La scritta «SIMULATORE» resta dove sta già (riquadro di collegamento, piè di pagina, riga di stato del volo) e in più la vista ha in alto a sinistra l'etichetta «Ambiente simulato» (stile `overlay-tag`, icona e parola). HUD e strumenti restano dove sono e mostrano la telemetria del finto come sempre: nessun valore della vista 3D li sostituisce.

**Che cosa si disegna**, tutto con il disegnatore 3D (sotto) salvo i testi:
- terra piana con la griglia (1 m sottile, 5 m più marcata), l'orizzonte e il cielo, nei colori del tema (nuovi token `train-ground`, `train-grid`, `train-sky`, scuro e chiaro);
- **il drone: il figurino della pagina Stato dei sensori e della Panoramica** (`drone.rs`, `DroneStyle::live`) fatto in solidi veri: stesse proporzioni (bracci a X da `MOTORS`, piastra `PLATE_HALF`, batteria `BATTERY_HALF`, eliche `PROP_RADIUS` a `PROP_Z`), stessi ruoli di colore (corpo e asse X in `tx`, piastra in `panel`, eliche in `tx` con il riempimento al 6 %, assi minori in `tx2`), il muso segnato come nel figurino, con la freccia «X avanti» (la freccia c'è sempre, l'etichetta solo quando il drone è grande abbastanza da non toccare niente). Le eliche girano solo da armato con l'uscita sopra `MOT_PWM_MIN` (SERVO_OUTPUT_RAW, come `quad.rs`), ferme altrimenti. **Una geometria sola** (task 22): i numeri del figurino si spostano in un modulo puro che `drone.rs` e la vista 3D leggono tutti e due; nessun numero del drone si copia;
- ostacoli e bersagli come solidi semplici: piazzola (disco con la «H»), coni, paletti (cilindri), porte (quattro travi), il confine dell'area (linea a terra);
- **la quota si legge** in tre modi: l'ombra del drone proiettata in verticale sulla terra, una linea a piombo dal drone alla terra con una tacca ogni metro, e l'etichetta «12,3 m» accanto al drone (la quota sopra casa di GLOBAL_POSITION_INT, «—» se manca, come l'HUD);
- la linea del percorso dell'esercizio a terra, e la prossima meta evidenziata (`acc`), con la freccia verso di lei quando è fuori vista;
- in sovrimpressione (testi di egui, con le regole delle sovrapposizioni): nome dell'esercizio, modo richiesto e modo attuale, tempo, il giudizio che si sta formando, e alla fine il risultato.

**Da dove viene il drone che si vede.** Posizione e assetto disegnati sono quelli della telemetria che G-Controller riceve dal finto (GLOBAL_POSITION_INT trasformata in metri attorno a casa con `flight::geo`, ATTITUDE con lo scorrimento del task 3), non lo stato interno del finto: la vista mostra quello che la stazione sa, come la mappa, con le stesse regole di freschezza (spec §3.2). Un assetto scaduto toglie il drone e lascia l'ombra tratteggiata dell'ultima posizione nota, come la mappa. Il giudizio degli esercizi usa gli stessi campioni.

**La vista (telecamera).** Di fabbrica **«Dal posto del pilota»**: telecamera ferma a 1,7 m d'altezza, 5 m dietro la piazzola, che ruota per tenere il drone al centro e stringe il campo visivo quando il drone si allontana (il drone non scende mai sotto circa 40 px). Motivi (ricerca §6): il proprietario volerà a vista; la difficoltà da imparare è il muso che cambia direzione rispetto al pilota, che le scuole e Zephyr allenano apposta; la vista «Line of Sight» di VelociDrone è proprio questa; ingrandire aiuta. Alternative, nel selettore della vista: «Inseguimento» (dietro il drone, segue la prua: più facile, utile per cominciare, ma toglie la difficoltà vera), «Dall'alto» (nord in alto, come una mappa). La soggettiva no: il F450 non ha una telecamera FPV, e la soggettiva ha dato più errore e più carico nello studio citato.

**Gli esercizi** (ricerca §1-2), dal più facile; ognuno parte con il drone disarmato sulla piazzola, dice il modo richiesto e, finché la scheda finta non è in quel modo, lo dice e non conta. Regola comune presa dal NIST: **un urto o l'uscita dall'area chiudono la prova**; il tempo conta solo per una prova completa; «non è una gara»: prima si completa, poi si migliora. Tolleranze e durate qui sotto sono scelte del programma, segnate come tali nel codice (`DESIGN.md`):
1. **Decollo e hovering** (Zephyr «Throttle Control», «Hovering»): decollare, salire a 2 m ± 0,5 dentro l'anello di 2 m di diametro, restarci 10 s, atterrare. Giudizio: secondi dentro l'anello su secondi in aria, scarto massimo, quota massima e minima.
2. **Atterraggio di precisione** (la misura dello studio sui 81 piloti): da 3 m sopra un segno a 5 m, atterrare sulla piazzola. Giudizio: distanza dal centro all'arresto (centimetri), velocità verticale all'appoggio.
3. **Le quattro direzioni del muso** (Zephyr «Forward Flight», le scuole): hovering 10 s con il muso lontano, a sinistra, a destra, verso il pilota; nel secondo giro spostarsi di 3 m e tornare con ogni direzione. Giudizio: tempo nell'anello per direzione.
4. **Quadrato di 10 m** (Zephyr «Horizontal Flight», il quadrato di coni delle scuole, i circuiti dello studio): quattro coni, fermo 3 s su ognuno, a 2 m; prima senza imbardata, poi con il muso sempre avanti. Giudizio: scarto medio e massimo dal lato, tempo agli angoli, scarto fra partenza e arrivo.
5. **Otto attorno a due paletti** (Zephyr «Figure 8», Coptrz «Figure of 8»): due giri uguali, il muso lungo il percorso. Giudizio: scarto dal percorso, regolarità della velocità, nessun paletto toccato.
6. **Slalom** (la richiesta: «curve, aggirare ostacoli»): cinque paletti a 6 m, andata e ritorno. Giudizio: paletti passati dal lato giusto, scarto, tempo per la prova completa.
7. **Porte**: sei porte a quote diverse in un giro chiuso; il tempo di una prova completa e, se il proprietario lo vuole (domanda 6), il confronto con la migliore.
Ogni esercizio si fa prima in AltHold (la documentazione di ArduPilot lo consiglia a chi impara, ricerca §4), poi in Stabilize; Loiter come variante. Quale modo è quello giusto lo dice il proprietario (domanda 4).

**Urto e uscita dall'area.** Un urto (drone contro un solido o terra a velocità di schianto) lo decide il finto, che conosce il mondo: il drone si ferma contro l'ostacolo e cade a terra con i motori al minimo; il disarmo e il suo testo solo come fa la scheda (il controllo dello schianto di ArduCopter, da verificare su master prima di modellarlo: senza verifica il finto non manda nessun testo e resta armato a terra, il lato severo). La prova si chiude con «Urto: prova finita» e il punto dell'urto segnato. L'uscita dall'area (confine a terra, 40 × 40 m) chiude la prova con «Fuori dall'area» e non fa niente al finto: la scheda vera non ha un recinto acceso, e il finto non ne inventa uno.

**Ricomincia.** Il pulsante «Ricomincia» (anche al termine, con «Esercizio successivo») rimette il finto disarmato sulla piazzola: è un gancio dell'ambiente del finto (`FakeVehicle::place_on_pad`, come `set_gps_fix`), non un messaggio MAVLink, e c'è solo con il simulatore. Da armato «Ricomincia» è spento con il motivo («Disarma prima di ricominciare»): niente teletrasporto di un drone in volo.

**Sicurezza.** La vista non manda niente al veicolo, come il resto della schermata (vincoli globali); il volo lo fa il joypad con il suo piano e i suoi cancelli. Il solo comando nuovo, «Ricomincia», tocca il finto in memoria e non esiste con una scheda vera.

### Regole di onestà applicate

- **Simulato sempre segnato:** «SIMULATORE» dove c'è già, «Ambiente simulato» nella vista, e ogni risultato dice «nel simulatore».
- **Il mondo esiste solo nel simulatore:** nessun ostacolo, porta o confine si disegna sulla mappa di una scheda vera, e nessun dato del mondo arriva al core di un collegamento vero.
- **Il finto vola come ArduCopter, mai più gentile né più pronto.** Un addestramento che insegna riflessi sbagliati è peggio di nessuno (ricerca §4). Quindi: ogni regola del moto è verificata sul codice di master (file e funzione nel commento) oppure è una costante con il nome, «non verificato», sulla lista del banco. Da verificare su master prima del task 26: `ModeStabilize::run` (`mode_stabilize.cpp`), `ModeAltHold::run` (`mode_althold.cpp`), `ModeLoiter::run` e `AC_Loiter` (`mode_loiter.cpp`, `libraries/AC_WPNav/AC_Loiter.cpp`), `get_pilot_desired_lean_angles`, `get_pilot_desired_yaw_rate`, `get_pilot_desired_climb_rate` (`Attitude.cpp`, `mode.cpp`), la formatura degli ingressi di `AC_AttitudeControl` (`ATC_INPUT_TC`, `ATC_ACCEL_*_MAX`, `ATC_ANGLE_MAX`), la spinta e l'hover di `AP_MotorsMulticopter` (`MOT_THST_HOVER`, `MOT_THST_EXPO`, `MOT_SPIN_*`, l'aumento con l'inclinazione), il rilevatore d'atterraggio (`land_detector.cpp`) e il controllo dello schianto (`crash_check.cpp`). Da misurare sul F450 (task 30): spinta di hover, tempo di risposta dell'assetto, salita e discesa massime, spazio di frenata in Loiter, **ritardo joypad → eco in RC_CHANNELS** (il finto è nello stesso programma e non ha il Wi-Fi: senza questa costante sarebbe più pronto della scheda, ricerca §5).
- **Semplificazioni dichiarate** (nel commento del modulo, ognuna con il suo lato): niente vento all'inizio (il lato permissivo: va detto nella vista, «Senza vento»), drone rigido e terra piana, urto come arresto e caduta (non un rimbalzo), sensori perfetti salvo quelli che il finto già degrada (GPS perso, EKF).
- **Taglia del drone:** il disegno ha le proporzioni del figurino (lo stile chiesto); l'urto usa le misure vere del F450 (450 mm da asse motore ad asse motore sulla diagonale, cioè 0,225 m dal centro: «non verificato» finché non si misura il drone; il raggio d'urto con le eliche montate lo dà il proprietario), così un passaggio che nel disegno sembra largo non è più largo del vero.

### Il motore 3D e la fattibilità

**Scelta: un disegnatore nostro sul wgpu di eframe, con `glam` 0.34.3 per la matematica** (ricerca §7, con la tabella dei candidati). G-Controller disegna con wgpu 30 (eframe 0.37.0, feature di fabbrica); egui-wgpu 0.37 offre `CallbackTrait` per disegnare dentro un rettangolo di egui. `three-d` 0.19 obbligherebbe tutta l'app a passare a OpenGL e la sua integrazione è per egui 0.34; `bevy` 0.20 usa lo stesso wgpu 30 ma è un'applicazione intera, non un pezzo da mettere in un rettangolo; `kiss3d` e `fyrox` hanno la loro finestra; `rend3` è fermo al 2022. Un crate nuovo, MIT OR Apache-2.0, già nella cache di cargo di questa macchina (provato il 03/12, ricerca §7).

**Come si disegna.** Ogni quadro: la scena si rende in una texture propria (colore con MSAA 4×, profondità `Depth32Float`) grande quanto il rettangolo × `pixels_per_point`, rifatta solo quando la misura cambia; il passo `paint` del richiamo la copre sul rettangolo con un quadrilatero. Così il depth buffer è nostro e `NativeOptions` non cambia. Luce: una direzionale più ambiente (Lambert), colori dai token del tema passati come uniformi, quindi i due temi senza codice in più. Ombra: l'impronta piatta del figurino (piastra, teste della batteria, bracci e anelli, senza sovrapposizioni) schiacciata sul piano di terra lungo la verticale e mescolata con la trasparenza del token (nessuna mappa d'ombra, nessuna matrice di proiezione): è esattamente il segno della quota che serve. Griglia calcolata nello shader della terra (due triangoli). I testi li disegna egui sopra, così le prove delle sovrapposizioni restano quelle di `testkit`.

**Quanto costa un quadro.** Drone: circa 1 600 triangoli con la linea a piombo e le sue tacche a 30 m di quota (quattro dischi d'elica e anelli, quattro bracci, piastra, batteria, perni, tre assi con la punta); un paletto 64, un cono 32, una porta 48, la piazzola 64, terra 2; il percorso più ricco (sette esercizi, al più una trentina di solidi) misura circa 2 800 triangoli, sotto 10 000, e le chiamate di disegno sono quattro (terra, solidi con drone e linea a piombo, ombra, dischi delle eliche), più la copertura del rettangolo. Per qualunque scheda video è niente; anche il disegnatore software di Windows (WARP) l'ha reso nella prova. 60 quadri al secondo con `request_repaint_after(16 ms)` (task 16) solo mentre la pagina è a schermo. Niente scarto per distanza né livelli di dettaglio: non servono a questi numeri; il ritaglio ai bordi lo fa la scheda video.

**Che cosa NON si fa:** terreno vero, edifici o alberi da file, trame fotografiche, acqua, nebbia, riflessi, mappe d'ombra morbide, fisica dei corpi rigidi per gli urti, soggettiva. Se un giorno il proprietario li volesse, la via sarebbe caricare modelli glTF (`gltf`, un crate in più con le sue dipendenze, da approvare) o passare a un motore intero (`bevy`, che vorrebbe la sua finestra): fuori da questo lavoro.

**Aggiornamento 0.3.5 (08/12/2026, scelta del proprietario).** La vista è diventata più realistica sullo stesso disegnatore: cielo dall'orizzonte allo zenit con il sole, foschia con la distanza, ombre del sole con una mappa d'ombra (la sola profondità dei solidi opachi vista dal sole, 2048 × 2048 pixel su 128 × 128 m), finiture dello shader (erba, grana, lastre, asfalto, mattoni e finestre) e, nel Giardino, i modelli 3D di Kenney (CC0) letti con il crate `gltf` 1.4.1 (approvato) al posto delle auto, del cedro e della conifera piccola. L'ombra verticale del drone resta: è il segno della quota. Il resto di «Che cosa NON si fa» vale ancora. Come funziona: `DESIGN.md` (scena di addestramento) e il doc di `scene3d/draw.rs` e `scene3d/models.rs`.

**Senza wgpu.** Se `cc.wgpu_render_state` manca (eframe partito con un altro disegnatore, o la scheda video rifiuta la texture), la vista dice «Vista 3D non disponibile: la scheda video non la permette.» e sotto torna la mappa del task 15, mai più bassa di `map::MIN_HEIGHT` (220 punti, sotto cui i suoi testi si toccano): se il testo non le lascia tanto, perde prima il motivo della scheda video e poi, se ancora non basta, sta da solo al posto della mappa. Nessun `unwrap`: ogni errore di wgpu (texture, pipeline) diventa quel testo e una riga nel registro.

**Prove senza finestra.** Tutta la logica sta nel core e si prova come il resto: mondo, urti, esercizi, telecamera (matrici e zoom), costruzione delle maglie dalla geometria del figurino. Il disegnatore si prova con wgpu senza finestra sul disegnatore software di Windows (`force_fallback_adapter`: WARP, DirectX 12, parte di Windows), che non tocca la scheda video e dà gli stessi pixel su ogni PC: si rende una scena nota in una texture e si leggono pochi pixel (il drone davanti al paletto, il paletto davanti al drone, l'ombra sotto il drone, i colori dei due temi). Provato il 03/12 su questa macchina (ricerca §7).

### Che cosa manca al finto per un volo con il joypad

Oggi (linea unica, con il task 9 unito) il finto riceve MANUAL_CONTROL, lo passa per la catena della scheda (`pilot::board::BoardModel`) e il modello di ArduCopter (`sim/copter.rs`) ne ricava canali, armamento, modi, failsafe e «in volo» (salita sopra la banda per 0,5 s). Ogni decollo (`FakeVehicle::fly(true)`, la salita del joypad, NAV_TAKEOFF, `set_flying`) fa volare la cellula di `sim/flight.rs` (`Airframe`) su un volo **scritto**: salita a 25 m, giro attorno a un punto, RTL e Land con la discesa di master, con batteria, GPS ed EKF; in volo ATTITUDE, GLOBAL_POSITION_INT, VFR_HUD e SERVO_OUTPUT_RAW vengono da quel moto, a terra l'assetto viene ancora da `sim/motion.rs`. Il volo non risponde alle levette: un modo diverso da RTL/Land ferma il drone sul punto (`hold`) e ogni decollo rifà la stessa rotta. Mancano quindi:
- la risposta alle levette in ogni modo usato con il joypad (Stabilize: inclinazione, velocità d'imbardata, spinta; AltHold: velocità verticale con la banda morta; Loiter: velocità orizzontale con accelerazione e frenata), con i parametri letti dalla tabella del finto;
- il moto che ne segue (assetto con la sua risposta, accelerazione, velocità, posizione, contatto con la terra, atterraggio rilevato come la scheda) e la telemetria in volo da quel moto (ATTITUDE, GLOBAL_POSITION_INT, VFR_HUD, SERVO_OUTPUT_RAW) dalle levette, accanto alla rotta scritta;
- un mondo con gli ostacoli, l'urto, e il gancio per rimettere il drone sulla piazzola;
- il ritardo del collegamento vero (costante dal banco).
Il volo scritto del task 9 resta per il pannello «Volo finto»: chi muove il drone lo decide un solo stato (`Airframe` del task 9), con due guide, lo script o le levette, mai insieme.

### Task 21: Dipendenza `glam`, licenze e vista 3D vuota nel rettangolo della mappa

**File:** `gc-app/Cargo.toml` (`glam = { version = "=0.34.3", features = ["bytemuck"] }`), `Cargo.lock`, `installer/Licenze-terze-parti.txt` (rigenerato con `python -B installer\terze_parti.py`; `glam` porta `LICENSE-MIT` e `LICENSE-APACHE` nel pacchetto), `installer/README.md` se nomina i crate o la misura della MSI, crea `gc-app/src/scene3d.rs` e `gc-app/src/scene3d/target.rs`; in `pages/volo.rs` solo il ramo di `map_area` con il simulatore.

**Interfacce:**
- Consuma: `map_area`, `map_rect` (task 11c, 15), `Proto::Sim` (`conn.rs`), `egui_wgpu::CallbackTrait` (eframe 0.37).
- Produce:

```rust
// scene3d.rs
pub struct Viewport3d;                       // richiamo di egui-wgpu: texture propria, MSAA 4×, Depth32Float
pub fn viewport_callback(rect: Rect, clear: Color32) -> egui::PaintCallback;
pub enum Unavailable { NoWgpu, Device(String) }   // il testo della vista quando non c'è wgpu
// scene3d/target.rs
pub(crate) struct Target { /* colore, risolto, profondità, misura in pixel */ }
pub(crate) fn render_offscreen(device: &wgpu::Device, queue: &wgpu::Queue, size: [u32; 2], clear: Color32) -> Vec<u8>; // solo prove
```

- [ ] **Passo 1:** prove che devono fallire: `glam_is_in_the_licence_list` (`terze_parti.py --controlla` esce con 0 dopo la rigenerazione; il file nomina `glam 0.34.3` e le due licenze); `the_viewport_clears_to_the_theme_colour` (WARP, 64 × 48: ogni pixel è il colore di fondo chiesto, nei due temi); `the_viewport_follows_the_rect_size` (una misura nuova rifà la texture, la stessa no); `a_real_board_keeps_the_map` (con UDP `map_area` disegna la mappa, nessun richiamo 3D fra le forme); `the_simulator_gets_the_viewport` (con `Proto::Sim` fra le forme del rettangolo c'è un `Shape::Callback` grande quanto `Placed::map`, più l'etichetta «Ambiente simulato» che passa `check_overlay`); `without_wgpu_the_page_says_so` (`Unavailable::NoWgpu` → il testo e la mappa).
- [ ] **Passo 2-4:** FAIL, implementa, PASS; clippy, fmt; `cargo build --offline` deve riuscire (la cache c'è): se chiedesse la rete, NEEDS_CONTEXT. Il coordinatore rifà la MSI e ne confronta la misura (oggi circa 8 MB).
- [ ] **Passo 5:** commit `G-Controller: glam per la vista 3D, licenze aggiornate e vista vuota del simulatore nel posto della mappa`.

### Task 22: Una geometria sola per il figurino

**File:** crea `gc-core/src/figure.rs` (numeri puri: `MOTORS`, `PROP_RADIUS`, `PROP_Z`, `PLATE_HALF`, `PLATE_Z`, `BATTERY_HALF`, `BATTERY_Z`, la punta dell'asse X, in unità del figurino con il braccio = 1, assi NED del corpo), `gc-core/src/lib.rs` (`pub mod figure;`); modifica `gc-app/src/drone.rs` (le costanti vengono da `gc_core::figure`, il disegno non cambia).

**Interfacce:** Produce `pub mod figure { pub const MOTORS: [[f32; 2]; 4]; …; pub const UNIT_M: f32 /* metri per unità nella vista 3D: 0,225, metà dei 450 mm da asse motore ad asse motore sulla diagonale del F450, «non verificato» finché non si misura */; }`. Consuma: niente.

- [ ] **Passo 1:** `the_figurine_numbers_have_one_home` (in `figure.rs`: i valori sono quelli che `drone.rs` aveva; nessuna costante del corpo resta in `drone.rs`, controllo sul sorgente con `include_str!`); le prove esistenti di `drone.rs`, `sphere.rs`, `accelerometri/stage.rs` e `panoramica.rs` passano senza cambiare un numero (il disegno è identico).
- [ ] **Passo 2-5:** come sempre; commit `G-Controller: i numeri del figurino in un posto solo, per la vista 3D`.

### Task 23: Mondo del simulatore e urti

**File:** crea `gc-core/src/training/mod.rs`, `training/world.rs`, `training/collide.rs`; `gc-core/src/lib.rs` (`pub mod training;`).

**Interfacce:** Produce:

```rust
pub struct P3 { pub n: f32, pub e: f32, pub d: f32 }          // metri NED attorno alla piazzola
pub enum Solid { Pad { at: P3, radius: f32 }, Cone { at: P3, radius: f32, height: f32 },
    Pole { at: P3, radius: f32, height: f32 }, Gate { at: P3, yaw: f32, width: f32, height: f32, bar: f32 } }
pub struct World { pub solids: Vec<Solid>, pub bound_half: f32 }   // confine quadrato
pub const DRONE_RADIUS_M: f32;                                     // «non verificato»: eliche comprese
pub enum Contact { None, Solid(usize), Ground { vz: f32 }, OutOfBounds }
pub fn contact(world: &World, from: P3, to: P3) -> Contact;        // il tratto di un passo, non il solo punto
```

- [ ] **Passo 1:** `a_pole_stops_a_drone_that_passes_through_in_one_step` (passo lungo attraverso il paletto: urto, non salto); `a_gate_lets_the_drone_through_the_middle_and_stops_it_on_the_bar`; `the_pad_is_ground_not_an_obstacle`; `touching_the_ground_fast_is_a_crash_slow_is_a_landing` (soglia con il nome, «scelta del programma»); `leaving_the_square_is_out_of_bounds`; `nan_positions_are_no_contact_and_never_panic`.
- [ ] **Passo 2-5:** commit `G-Controller: mondo del simulatore con ostacoli e urti`.

### Task 24: Esercizi e giudizio

**File:** crea `training/exercise.rs`, `training/syllabus.rs`.

**Interfacce:** Consuma `World`, `Contact`, `P3` (task 23). Produce:

```rust
pub enum ExerciseId { TakeoffHover, PrecisionLanding, FourHeadings, Square10, FigureEight, Slalom, Gates }
pub struct Sample { pub t: f64, pub pos: Option<P3>, pub yaw_deg: Option<f32>, pub mode: Option<u32>,
    pub armed: Option<bool>, pub landed: Option<bool> }            // solo dati della telemetria; None = «—»
pub enum Phase { WaitingMode { want: u32 }, Running { step: usize }, Done(Result), Failed(Fail) }
pub enum Fail { Crash { at: P3 }, OutOfBounds, LinkStale }
pub struct Result { pub scores: Vec<(String, String)>, pub complete: bool, pub elapsed_s: Option<f32> }
pub struct Exercise { /* stato */ }
impl Exercise { pub fn new(id: ExerciseId, world: &World) -> Exercise; pub fn feed(&mut self, s: &Sample) -> &Phase; }
pub fn syllabus() -> &'static [ExerciseId];                        // l'ordine della sezione «Gli esercizi»
pub fn world_for(id: ExerciseId) -> World;
```

- [ ] **Passo 1:** una prova per esercizio con una traccia costruita a mano che lo completa e una che lo sbaglia (per esempio `hover_counts_only_seconds_inside_the_ring`, `landing_scores_the_distance_from_the_centre`, `the_slalom_needs_each_pole_on_its_side`, `gates_must_be_flown_in_order`); `a_crash_ends_the_trial`, `leaving_the_area_ends_the_trial`; `time_counts_only_for_a_complete_trial` (NIST); `the_wrong_mode_does_not_count` (modo diverso: `WaitingMode`, nessun secondo contato); `a_stale_sample_pauses_and_says_so` (posizione `None` per più di 2 s: `LinkStale`, mai un valore ricordato); i testi dei punteggi con `fmt.rs` (virgola, «—»).
- [ ] **Passo 2-5:** commit `G-Controller: esercizi di addestramento e loro giudizio`.

### Task 25: Telecamere della vista

**File:** crea `training/camera.rs`.

**Interfacce:** Produce `pub enum CameraKind { PilotSpot, Chase, TopDown }`, `pub struct Eye { pub pos: P3, pub target: P3, pub vfov_deg: f32 }`, `pub fn eye(kind: CameraKind, drone: Option<P3>, yaw_deg: Option<f32>, prev: Option<&Eye>, dt: f32, aspect: f32) -> Eye` (smorzata, mai un salto). La matrice la fa `gc-app` con `glam` (task 27): il core non dipende da `glam`.

- [ ] **Passo 1:** `the_pilot_spot_never_moves_only_turns`; `the_zoom_keeps_the_drone_at_least_40_px` (per distanze da 2 a 38 m: l'area arriva a circa 33 m dal pilota e a 60 m con 10° il drone sarebbe 27 px; con la proiezione del task 27 rifatta nella prova con numeri: l'angolo del drone ≥ 40 px su 400 px d'altezza; campo visivo fra 10° e 60°); `chase_follows_the_heading`; `top_down_has_north_up`; `without_a_position_the_eye_stays_put`; `the_camera_never_jumps` (variazione per quadro limitata).
- [ ] **Passo 2-5:** commit `G-Controller: telecamere della vista di addestramento`.

### Task 26a: Il finto risponde alle levette: Stabilize

**Dopo:** task 9 portato sulla linea (`Airframe`), con la verifica su master dei fatti elencati sopra per Stabilize. **File:** crea `sim/dynamics.rs`; modifica `sim/mod.rs` (il passo del moto nel ciclo, la telemetria in volo da `dynamics`) e `sim/telemetry.rs` (ATTITUDE, GLOBAL_POSITION_INT, SERVO_OUTPUT_RAW da `dynamics` quando guidano le levette).

**Interfacce:** Consuma `BoardModel` (ingressi dei controllori), `CopterView` (`armed`, `mode`, `flying`), la tabella dei parametri del finto. Produce `pub(super) struct Body { pos, vel, att, rates }`, `pub(super) fn step(body: &mut Body, input: &PilotInput, mode: u32, p: &dyn ParamLookup, dt: f64)`, con un modulo `//!` che elenca fonti, costanti «non verificato» e semplificazioni con il loro lato.

- [ ] **Passo 1:** `full_roll_stick_leans_to_angle_max_and_no_further`; `released_sticks_level_the_drone_but_keep_the_drift` (in Stabilize il drone non frena da solo); `yaw_stick_is_a_rate_and_release_holds_heading`; `throttle_below_hover_sinks_above_climbs` (l'hover da `MOT_THST_HOVER`); `the_attitude_lags_the_stick_like_atc_input_tc` (mai istantaneo); `the_telemetry_follows_the_body` (ATTITUDE e GLOBAL_POSITION_INT del finto in volo vengono da `Body`, non più dai rami fissi); `the_scripted_flight_and_the_sticks_never_drive_together`.
- [ ] **Passo 2-5:** commit `G-Controller: il finto vola con le levette in Stabilize`.

### Task 26b: AltHold e Loiter

**Dopo:** 26a, verifica su master di AltHold e Loiter. **File:** `sim/dynamics.rs`, e per i modi con le levette e il decollo anche `sim/copter.rs`, `sim/flight.rs`, `sim/mod.rs`.

- **Chiude il limite del 26a:** uscendo da Stabilize il copione di `sim::flight` riprende e frena (lato «più gentile» dichiarato nel `//!` di `dynamics.rs` e nella doc di `CopterModel::set_sticks_flight`). Con AltHold e Loiter con le levette quel passaggio al copione non serve più per i modi con le levette: il 26b toglie quella riga dai due `//!` e fa valere `the_scripted_flight_and_the_sticks_never_drive_together` per gli altri modi.
- [ ] **Passo 1:** `althold_mid_stick_holds_height_inside_thr_dz`; `althold_full_stick_climbs_at_pilot_spd_up` e `_sinks_at_pilot_spd_dn`; `loiter_stick_is_a_speed_up_to_loit_speed_ms`; `loiter_brakes_after_loit_brk_delay_with_loit_brk_acc_m`; `loiter_needs_a_position_like_the_board` (senza fix il finto fa quello che fa la scheda, verificato).
- [ ] **Passo 2-5:** commit `G-Controller: il finto vola con le levette in AltHold e Loiter`.

### Task 26c: Terra, urto, piazzola e ritardo del collegamento

**Dopo:** 23, 26b. **File:** `sim/dynamics.rs`, `sim/mod.rs` (`FakeVehicle::set_world`, `FakeVehicle::place_on_pad`, `FakeVehicle::set_link_delay`), e per il passaggio dal copione alle levette `sim/copter.rs` e `sim/flight.rs`.

- **Dal copione alle levette (lavoro lasciato dal 26b, fatto dal 26c):** fino al 26b un modo con le levette dato durante un RTL o un Land fermava il drone sul punto e le levette riprendevano solo da terra, mentre sulla scheda i comandi tornano subito; per un allievo che preme RTL per sbaglio e torna in AltHold o Loiter è un riflesso sbagliato proprio nel caso più probabile dell'addestramento. Il 26c fa riprendere le levette dalla posizione, dalla velocità e dall'assetto che il copione ha in quel momento (il corpo si inizializza dallo stato dello script, come `D_init_controller` e `init_target` alla scheda: `Airframe::resume_with_sticks`), e ha sostituito l'ultima voce del `//!` di `dynamics.rs` con il lato che resta (la scheda continua con il bersaglio del controllore di RTL o Land, il finto riparte dallo stato: differenza piccola e di segno non noto). Prova: `the_sticks_take_over_from_rtl_and_land` (RTL e Land poi AltHold e Loiter: il drone risponde alle levette senza passare da terra).
- **Urti:** Per gli urti usa `training::contact_timed(world, from, to, dt)` con il `dt` del passo: `contact` legge il passo come di 1 s e la `vz` di `Ground` sarebbe troppo bassa (uno schianto sembrerebbe un atterraggio).

- [ ] **Passo 1:** `the_drone_rests_on_the_ground_and_takes_off_from_it`; `landing_is_detected_like_the_board` (con il rilevatore verificato, o la costante marcata); `a_pole_stops_the_drone_and_it_falls` (motori al minimo, a terra; disarmo e testo solo se verificati su master); `place_on_pad_is_refused_while_armed`; `the_link_delay_holds_back_manual_control` (con 120 ms di ritardo un MANUAL_CONTROL agisce non prima di 120 ms, tempo virtuale); `without_a_world_nothing_changes` (le prove del finto esistenti passano).
- [ ] **Passo 2-5:** commit `G-Controller: il finto tocca terra, urta gli ostacoli e torna sulla piazzola`.

### Task 27: Il disegnatore della scena

**Dopo:** 21, 22, 23, 25. **File:** crea `gc-app/src/scene3d/mesh.rs` (maglie del drone da `gc_core::figure`, dei solidi del mondo, della terra), `scene3d/shader.wgsl`, `scene3d/draw.rs` (pipeline, uniformi, ombra proiettata, linea a piombo); `theme.rs` (i token `train-*`); `gc-core/src/training/route.rs` e `exercise.rs` (`Exercise::route`); `scene3d/target.rs` (`Warp` e il blocco delle prove).

**Interfacce:** Produce `pub struct Scene<'a> { pub world: &'a World, pub drone: Option<DronePose>, pub eye: Eye, pub route: Option<&'a Route>, pub style: SceneStyle }`, `pub struct DronePose { pub pos: P3, pub att: Att, pub props_spinning: bool }`, `pub fn scene_callback(rect: Rect, scene: &Scene) -> egui::PaintCallback`, `pub fn project(eye: &Eye, aspect: f32, p: P3) -> Option<Pos2>` (la stessa matrice dello shader, per mettere i testi di egui accanto al drone), `pub fn direction(eye: &Eye, p: P3) -> Option<Vec2>` (il verso dello schermo di un punto, anche fuori vista o dietro l'occhio, per la freccia di egui), e nel core `Exercise::route() -> Route { path, next }` (`gc-core/src/training/route.rs`: il percorso a terra e la prossima meta come punti nord/est).

**Nota (dal Task 25):** il campo visivo del posto del pilota va da 10° a 60°: con l'ingombro di 0,7 m il drone fa 40 px su 400 a 40 m (conto del task 25: `px = ingombro / distanza × 200 / tan(metà campo)`) e 27 px a 60 m; nel rettangolo minimo della vista (220 punti) fa meno px, ed è corretto. La direzione di sguardo di `Eye` non è mai a meno di 2° dalla verticale (il core sposta il bersaglio), quindi la matrice usa `-d` come «su» senza un «su» alternativo.

- [ ] **Passo 1 (WARP, `force_fallback_adapter`):** `the_drone_is_drawn_where_project_says`; `a_pole_in_front_hides_the_drone_and_behind_does_not` (profondità); `the_shadow_is_under_the_drone_on_the_ground`; `the_two_themes_use_their_tokens`; `the_figurine_mesh_has_the_figurine_proportions` (dalla maglia: bracci, piastra, batteria ed eliche nelle proporzioni di `figure.rs`); `props_spin_only_when_armed_with_output`; `a_scene_of_the_richest_course_stays_under_10k_triangles`.
- [ ] **Passo 2-5:** commit `G-Controller: disegno 3D della scena di addestramento`.

**Com'è stato fatto (Task 27):** `Scene`, `DronePose`, `SceneStyle` (i token `train-*`, in `DESIGN.md`), `scene_callback`, `project`, `direction` e `props_spinning` stanno in `scene3d.rs`. `project` dà coordinate unitarie nel rettangolo (0,0 in alto a sinistra, 1,1 in basso a destra, `None` dietro l'occhio) con la stessa matrice dello shader; `direction` dà il versore dello schermo di un punto (x a destra, y in basso) anche fuori dal campo e dietro l'occhio, dove `project` non risponde. `props_spinning(armed, map, outputs, pwm_min, pwm_max)` legge le uscite come `quad.rs` (`QuadMap`, `active_letters` e la regola sola `quad::usable_outputs`, che la vista dei motori e la scena condividono: uscite mancanti, scadute o soglia non valida, ferme): niente uscite 1-4 presunte. Le maglie (`mesh.rs`) sono costruite sulla CPU con la posa già applicata; i quattro strati (terra con la griglia nello shader, solidi, ombra, dischi delle eliche: quattro chiamate) sono in `draw.rs` con `shader.wgsl`. La profondità è invertita (vicino 1, infinito 0, `Greater`): i segni a terra stanno a 3-9 mm e si distinguono anche a 45 m (prova WARP). L'ombra è l'impronta piatta del figurino proiettata sulla terra con la trasparenza, non il drone intero. Il percorso (nastri a terra) e la prossima meta (anello) sono maglie della scena, da `Exercise::route()` del core. **Il drone poggia a terra:** l'origine della maglia è il punto d'appoggio dei piedini (il fondo della batteria): con `d = 0` nessun pezzo del corpo è sotto la terra, in volo il corpo sta 4,7 cm sopra il punto (dichiarato in `DESIGN.md`; il disegnatore non ha quote sue). Le prove di WARP sono una alla volta: `target::tests::warp` dà un `Warp` che tiene il blocco finché il dispositivo vive (più dispositivi che disegnano insieme facevano uscire WARP con STATUS_ACCESS_VIOLATION; la causa prima non è diagnosticata, il blocco è una mitigazione, e una prova sul testo dei sorgenti chiede che `Instance::new` stia solo lì).

### Task 28: La vista di addestramento nella pagina

**Dopo:** 16, 24, 26c, 27. **File:** crea `pages/volo/training.rs` (`TrainingMemory`: esercizio, vista scelta, risultati della sessione); `pages/volo.rs` (il ramo del simulatore di `map_area`, `check_map_part` per il ramo del simulatore); `pages/volo/simpanel.rs` (il mondo dell'esercizio al finto); `scene3d.rs` (il Passo 0), `pages/volo/map.rs` (le etichette che la vista riusa), `flight/geo.rs` (`offset_m`), `drone.rs` (`Att::from_euler`), `quad.rs` (`usable_outputs`) e `pages/volo/training_tests.rs`.

**Gancio del volo:** `simpanel.rs` accende `FakeVehicle::set_sticks_flight(true)` (di fabbrica spento: i decolli del finto restano a copione). Il gancio resta dopo un riavvio della scheda e lo spegne chi lo ha acceso (all'uscita dall'addestramento).

**Come appare** (disposizione scelta nel 28: una colonna sola a sinistra, al più 300 pt, che lascia libera la scena): in alto «Ambiente simulato», sotto i selettori (menu) dell'esercizio, della vista e del modo, poi il modo richiesto e quello attuale con icona e parola e lo stato della prova; in basso tempo e giudizio; alla fine un riquadro con il risultato, «Ricomincia», «Esercizio successivo». Tutti i testi con le regole della pagina (nessun taglio, nessuna sovrapposizione, a capo tra parole).

- [ ] **Passo 0 (debito del 27, da chiudere qui):** il 27 lascia `#[cfg_attr(not(test), expect(dead_code, reason = "la pagina di volo la usa dal Task 28"))]` su `Scene`, `DronePose`, `SceneStyle` (e `SceneStyle::new`), `props_spinning`, `project`, `direction`, `scene_callback`, `SceneView` e `SceneView::new` in `scene3d.rs`; il Task 28 li usa, quindi diventano avvisi `unfulfilled_lint_expectations`: **togliere i `cfg_attr(not(test), expect(dead_code))` del 27** uno per uno finché `cargo build` non dà più avvisi (`mesh.rs` e `draw.rs` non ne hanno più: tutto ciò che serve solo alle prove è sotto `#[cfg(test)]`). Se resta un elemento che il 28 non usa, è codice morto: si toglie.
- [ ] **Passo 0b (la freccia «fuori vista»):** la sovrimpressione di egui con la freccia verso la prossima meta quando non si vede è del 28. Il 27 lascia pronte: `Exercise::route().next` (la meta, `Mark { at: [nord, est], radius }`), `scene3d::project(&eye, aspect, P3::new(n, e, 0.0))` (`None` o fuori da 0..1: fuori vista) e `scene3d::direction(&eye, P3::new(n, e, 0.0))` (il versore dello schermo, anche per un punto alle spalle; `None` solo sull'asse dello sguardo, allora niente freccia). La freccia parte dal centro del rettangolo e si ferma sul bordo (margine di una freccia dal bordo); mai sopra i testi (`check_overlay`); con la meta in vista niente freccia, con `next` a `None` nemmeno. Il percorso e l'anello della meta li disegna già il 27: la pagina passa `Some(&exercise.route())` in `Scene::route`.
- [ ] **Passo 1:** `the_training_view_appears_only_with_the_simulator`; `every_training_state_draws_clean` (`testkit::draw_fixed` con `Chrome::FLIGHT`, 1000 × 640 e 1360 × 860, due temi, quattro scale, nelle fasi `WaitingMode`, `Running`, `Done`, `Failed(Crash)`, `Failed(OutOfBounds)`, `LinkStale`, senza wgpu: `check_overlay` passa e ogni testo sta nel rettangolo); `restart_is_off_while_armed_with_its_reason`; `results_say_in_the_simulator`; `a_stale_attitude_removes_the_drone_and_leaves_the_last_known_shadow`; `the_page_sends_nothing_to_the_vehicle` (come `the_draw_function_has_no_gcs`).
- [ ] **Passo 4:** con il joypad e `--sim`, il coordinatore fa i sette esercizi e allega le immagini della finestra nei due temi.
- [ ] **Passo 5:** commit `G-Controller: addestramento con il joypad nel simulatore, al posto della mappa`.

**Com'è stato fatto (Task 28):** `pages/volo/training.rs` ha `Memory` (esercizio, mondo, vista, giudizio, prove finite della sessione, richiesta del pilota), `pose` (la posa dalla telemetria: la posizione in metri attorno a casa con `flight::geo::offset_m`, la quota sopra casa, l'assetto con lo scorrimento, `Att::from_euler`; senza casa, posizione, quota o assetto il drone non c'è e resta l'ombra tratteggiata dell'ultima posizione nota con la ragione in parole) e `Memory::view`. Il giudizio riceve un campione per ogni posizione arrivata (`Feed::position_at`), o uno senza posizione se non è viva (dopo 2 s va in pausa e lo dice); dopo «Ricomincia» la posizione di prima non conta per 1 s (`SETTLE`, scelta del programma). Il modo richiesto si sceglie da un selettore, nell'ordine della domanda 4 del piano: AltHold di fabbrica (`DEFAULT_MODE`), poi Stabilize e Loiter; vale da quando il finto è sulla piazzola (la richiesta è `Pick`, esercizio e modo), quindi il selettore è spento da armati come gli altri e «Ricomincia» tiene il modo scelto; l'ordine definitivo lo decide il proprietario (domanda 4). La vista non parla con il collegamento: le richieste al finto (`set_sticks_flight`, `set_world`, `place_on_pad`) le esegue `simpanel::drive_training` a ogni quadro in cui la vista si disegna, e `release_training` le spegne quando la vista è lasciata (`ViewState::poll` dice se è stata lasciata). Da armato, o con l'armamento non noto, «Ricomincia», «Esercizio successivo» e i selettori dell'esercizio e del modo sono spenti con il motivo scritto (quello della vista no). Quando lo spazio non basta si rinuncia, nell'ordine, al selettore della vista, a quello dell'esercizio, a quello del modo e alla riga dei modi, poi le righe del riquadro dei punteggi scorrono (righe intere). Fuori vista la freccia verso la meta (`scene3d::direction`) sta sul bordo e scivola via dalle scritte; accanto al drone la quota («12,3 m»), nel posto libero più vicino. `Result::note` e `Fail::text` si scrivono così come sono. Il punto dell'urto è un segno (croce) e lo stato dice «Urto: prova finita», non il solo colore. L'etichetta «X avanti» sta accanto alla punta del muso (l'asse X del figurino portato dall'assetto) nel posto libero più vicino, solo se la punta cade ad almeno due raggi di freccia dal centro del drone sullo schermo (drone abbastanza grande) e c'è un posto che non copre altre scritte; la freccia dell'asse è nella maglia. Non fatto: il confronto con la migliore prova (domanda 6).

**Revisione del Task 28 (04/12/2026).** Lasciata la vista con il drone in volo alle levette, il finto non resta alle levette: `set_sticks_flight(false)` lo porta al copione, che frena e tiene la quota (`AirOrder::Hold`, come per un modo che le levette non guidano), e riaccese le levette riprendono dallo stato del copione; è lato più sicuro (nessun volo di levette senza chi lo guida a schermo) e il drone resta fermo in aria, senza limite di tempo (`Airframe::hold` con pausa infinita), finché non si torna alla vista o non si atterra (`Schermata_di_volo.md` §10; il pannello «Volo finto» non lo riprende: «Decolla» non parte con il drone già in aria). A terra, «Decolla» e «Atterra» del pannello «Volo finto» funzionano con la vista accesa (il decollo dei ganci è la rotta fissa del copione, «Atterra» dà il ritorno). Il finto ha ora `sticks_flight()` e `has_world()` di sola lettura, e le prove del cablaggio della pagina leggono il finto, non il flag della memoria. La vista chiede un quadro ogni 16 ms mentre è a schermo: la CPU non è misurata, e non si rallenta a posizione ferma perché il finto manda la posizione a flusso continuo anche da fermo (nessun risparmio); la misura è del task 30.

### Task 29: Documenti

**Dopo:** 28. **File:** `Docs/Schermata_di_volo.md` (una sezione «Addestramento nel simulatore»: dove, che cosa, testi, stati), `DESIGN.md` (token `train-*`, la vista, le etichette), `PRODUCT.md` (la riga dell'addestramento), questo piano (stato dei task), `Docs/Ricerche/Addestramento_simulato.md` se qualcosa è cambiato.

- [x] Commit `G-Controller: documenti dell'addestramento nel simulatore` (ramo `g-docs-035`, 08/12/2026: `Schermata_di_volo.md` §13, `DESIGN.md` «Vista di addestramento», `PRODUCT.md`, `Verifica_volo.md` §6; la ricerca non è cambiata).

### Task 30: Verifica del proprietario e misure sul drone vero

**Dopo:** 29 e il task 19. **File:** `Docs/Verifica_volo.md` (esiti).
- Al PC con il joypad: i sette esercizi, le tre viste, i tre modi, «Ricomincia», un urto, l'uscita dall'area, la pagina senza simulatore (deve esserci la mappa); il carico della CPU con la vista a 16 ms per quadro (task 28, m7).
- Al banco e sul campo, prima di dare per buono l'addestramento: spinta di hover (`MOT_THST_HOVER` imparato), risposta dell'assetto a un gradino di levetta (`ATT_FOLLOW_S`), resistenza dell'aria (`flight::drag_per_s`), salita e discesa a fondo corsa in AltHold (la risposta verticale reale contro il ciclo d'accelerazione ideale del finto, e il tempo di distacco dal suolo: con `TKOFF_SLEW_TIME` 2 s il finto stacca a circa 0,8 s), frenata in Loiter (spazio e tempo di arresto da 12,5 m/s, e l'inclinazione reale a 12,5 m/s: nel finto circa 15-22°), ritardo joypad → eco in RC_CHANNELS (da dare a `FakeVehicle::set_link_delay`, di fabbrica 0), raggio d'urto vero del drone con le eliche (`DRONE_RADIUS_M`), soglia dello schianto (`CRASH_VZ_MPS` 3 m/s, scelta del programma da confermare: sta sopra `PILOT_SPD_DN` di fabbrica, 2,5 m/s, così la discesa lecita a fondo corsa in AltHold è un atterraggio e non uno schianto, con 0,5 m/s di margine per il sorpasso del controllore) e quanto l'urto contro un solido si legge dalla telemetria (`CONTACT_SINK_M`, 5 cm dentro il solido ingrossato lungo il passo, scelta del programma: in un contatto radente può restare fuori di pochi millimetri) e come si vede il drone fermo sulla cima di un solido o dentro un solido dopo l'urto (vista 3D, Task 27 e 28). Ogni costante «non verificato» del finto prende il valore misurato o resta sulla lista; una differenza grande blocca l'uso dell'addestramento per quel modo, detto nella vista.

### Task 31 (facoltativo, non nella prima consegna): il figurino 3D anche in Stato dei sensori e Panoramica

Sostituire il disegno col painter di `drone.rs` con la stessa maglia 3D del task 27. Solo se resta provabile senza finestra (WARP) e se nessuna scritta viene tagliata o coperta. **Rischi:** le etichette degli assi e la scena delle pose (`pose_scene`) cercano posti liberi fra le linee disegnate, cosa che con una texture 3D non si può più fare sui tratti: andrebbe rifatta sulla proiezione; il disegno delle miniature (1,1 px) e della sfera della bussola dipende da `Projector`; il richiamo 3D non compare nelle immagini delle prove di `testkit`, che oggi controllano il disegno; e una pagina che oggi funziona senza scheda video ne avrebbe bisogno. Si decide dopo la verifica del task 30.

### Task 32: Azioni di volo

**Richiesta del proprietario (04/12/2026):** il riquadro flottante «Volo finto» va fisso sotto gli strumenti, ricavando lo spazio; resta anche con il drone vero per decollo e atterraggio; «Decolla» chiede la quota a cui fermarsi; «Arma» e «Disarma» sono tasti. Regole del coordinatore: le regole del task 32 stanno in `Docs/Joypad_Sicurezza.md` («Azioni della schermata di volo») e in `DESIGN.md` («Azioni di volo» nella sezione «Schermata di volo»).

**File:** crea `gc-core/src/flight/actions.rs` (limiti della quota, `on_ground` dall'HEARTBEAT, motivi di «Disarma» e «Atterra», la tenuta `Hold`) e `gc-app/src/pages/volo/actions.rs` (il riquadro); modifica `gc-core/src/flight/layout.rs` (`page_with_actions`, `actions_area`), `flight/prefs.rs` (`takeoff_alt_m`), `pilot/types.rs` (`Intent::Arm`, `Intent::Disarm`, `Intent::GuidedTakeoff`, `VehicleCommand::Guided`, `GUIDED_MODE`), `pilot/safety.rs` (gli intenti dello schermo, il decollo fra Guided e NAV_TAKEOFF, `VehicleFacts::on_ground`), `pilot/runtime.rs` (i motivi pubblicati, «Disarma» dalla maniglia, i blocchi della calibrazione e degli override, `on_ground`), `pilot/mod.rs` (`TAKEOFF_GUIDED_WAIT`, `SAFETY_REVISION` 11), `link/piloting.rs` (la strada di Guided), `sim/copter.rs` e `sim/flight.rs` (il finto decolla in Guided: `ClimbPlan`), `gc-app/src/pages/volo.rs` (la disposizione e le richieste), `pages/volo/simpanel.rs` (solo i guasti finti, niente finestra), `pages/volo/alerts.rs` (`FRAME_KEEP`), `pages/joypad/flight.rs` (le parole di Guided); documenti `Joypad_Sicurezza.md`, `Schermata_di_volo.md`, `Verifica_volo.md`, `DESIGN.md`.

**Interfacce:**

```rust
// gc-core::flight::actions
pub const TAKEOFF_ALT_DEFAULT_M: f32 = 2.0; pub const TAKEOFF_ALT_MIN_M: f32 = 1.0; pub const TAKEOFF_ALT_MAX_M: f32 = 20.0;
pub const HOLD_FOR: Duration;                       // 1,5 s
pub fn takeoff_alt(alt_m: f32) -> Option<f32>;
pub fn on_ground(system_status: Option<u8>) -> Option<bool>;   // STANDBY a terra, ACTIVE in volo
pub struct BoardFacts { pub fresh: bool, pub armed: Option<bool>, pub mode: Option<u32> }
pub fn disarm_offer(f: &BoardFacts) -> Result<(), &'static str>;
pub fn land_offer(f: &BoardFacts) -> Result<(), &'static str>;
pub struct Hold; impl Hold { pub fn step(&mut self, now: Duration, pressed: bool, enabled: bool, began: bool) -> HoldStep }
// gc-core::flight::layout
pub fn page_with_actions(area: Box2, split: Split, forms: &[f32]) -> Option<(PageLayout, Option<(usize, Box2)>)>;
pub fn actions_area(area: Box2, forms: &[f32]) -> Option<(usize, Box2)>;
// gc-core::pilot
pub enum Intent { …, Arm, Disarm, GuidedTakeoff { alt_dm: u16 }, … }
pub enum VehicleCommand { …, Guided, Takeoff { alt_m: f32, after_guided: bool }, … }  // after_guided: lo schermo
pub enum Refusal { …, TakeoffAfter(Interruption), TakeoffWithoutGuided, TakeoffNotInGuided }
pub enum Interruption { Mode, Land, Arm, Disarm, Kill, Aux }  // words(): le parole degli avvisi
pub enum CommandResult { …, NotRepeated, … }
impl Supervisor { pub fn screen_arm_refusal(&self, raw: &SafetyInputs) -> Option<&'static str>;
                  pub fn screen_takeoff_refusal(&self, raw: &SafetyInputs) -> Option<&'static str>;
                  pub fn drop_screen_takeoff(&mut self, what: Interruption, guided: bool) -> Option<String> }
pub struct PilotStatus { …, pub screen_arm_blocker: Option<String>, pub screen_takeoff_blocker: Option<String>, … }
```

**Disposizione** (superata in parte dal task 36: riquadro ristudiato, 8 px sotto gli strumenti, forma bassa di 96 px, `FRAME_KEEP` = 370 + 8 + 96). Il riquadro sta in fondo alla colonna destra, largo come lei, 14 px sotto gli strumenti; la colonna sinistra resta alta quanto la cornice. HUD e strumenti si dispongono con le regole di prima nel resto della colonna (`actions_area`, anche per il divisore dell'HUD). La parte del drone vero è alta 92 px (riga dei pulsanti 32, due righe di motivi e la riga dell'ultimo comando da 16 px, margini 6 e 4): la fascia degli avvisi la lascia sempre (`alerts::FRAME_KEEP` = 370 + 14 + 92), passando le righe in «Altri avvisi» e, al minimo, con due o più avvisi, alla sola riga «Avvisi: …» con i nomi brevi di tutti (`alerts::all_text`; con un avviso solo, il suo testo intero). Quello che cede quando lo spazio non basta, nell'ordine: la fascia degli avvisi fino a una riga, l'HUD fino a 140 px (regola di prima), la parte del simulatore dalle caselle al menu «Guasti finti», poi la parte del simulatore intera, per ultimo il riquadro intero (solo con la fascia d'allarme del joypad su una finestra bassa, che ha i suoi comandi d'emergenza). La parte del drone vero non cede mai a pezzi.

- [x] **Passo 1:** prove che devono fallire (core): la codifica di Guided (`vehicle_commands_encode_as_arducopter_expects`); il supervisore (`the_screen_arm_goes_through_the_joypad_gate`, `the_screen_disarm_is_the_normal_disarm`, `the_screen_takeoff_asks_guided_then_takes_off`, `the_screen_takeoff_waits_for_the_guided_ack`, `the_screen_takeoff_refusals`, `a_screen_takeoff_without_guided_is_dropped`, `anything_the_pilot_does_cancels_the_screen_takeoff`); il finto (`guided_takeoff_climbs_to_the_altitude_and_holds`, `a_guided_takeoff_lands_with_land`); la revisione (`a_bench_pass_saved_with_an_older_revision_must_be_redone`).
- [x] **Passo 2:** il core: intenti, sequenza Guided → NAV_TAKEOFF, motivi pubblicati, `on_ground`, il finto in Guided, la disposizione e la preferenza della quota, con le loro prove (`the_actions_take_the_bottom_of_the_right_column`, `the_hud_drag_stops_above_the_actions`, `the_takeoff_altitude_is_kept_or_corrected`, quelle di `flight::actions`, e nel runtime `the_screen_arms_and_takes_off_in_guided`, `the_screen_arm_waits_for_the_calibrations`).
- [x] **Passo 3:** la pagina: il riquadro (`every_actions_state_draws_clean`, `arm_needs_the_whole_hold`, `takeoff_sends_the_field_altitude`, `disarm_and_land_are_guarded_clicks`, `the_fault_items_ask_the_fake`, le parole), la pagina con il riquadro (`the_actions_sit_below_the_gauges_and_cede_in_order`), la finestra «Volo finto» tolta con la sua prova.
- [x] **Passo 4:** documenti, clippy, fmt.
- [x] **Giro 2 delle correzioni (ri-revisione N1-N6):** il NAV_TAKEOFF dello schermo (`after_guided`) parte dal worker solo con l'ultimo Guided accettato e nessun altro comando aperto dopo di lui, da qualunque sorgente; l'ordine dei comandi sul filo è uno solo, quindi la gara con un comando diretto mandato dentro il giro del decollo è chiusa per costruzione (`a_screen_takeoff_never_leaves_after_another_command`, `a_screen_takeoff_needs_the_last_guided_accepted`, nel runtime `a_loiter_from_the_banner_in_the_takeoff_tick_cancels_it` e le varianti con Land, disarmo e «Spegni i motori»); solo quello dello schermo si ripete soltanto in Guided (`NotRepeated`), il gesto «Decollo» si ripete come prima (`the_gesture_takeoff_is_resent_in_the_pilot_mode`); nelle forme corte dei motivi un acceso non sta mai con uno spento (`no_group_mixes_on_and_off_buttons`); l'avviso del Guided senza risposta con l'HEARTBEAT in Guided dice che la scheda resta in Guided (`a_guided_without_answer_seen_in_guided_says_the_board_stays_guided`); `Verifica_volo.md` dice quello che la pagina mostra.
- [x] **Giro 3 delle correzioni (verifica di N1, M1-M2):** anche al primo invio il NAV_TAKEOFF dello schermo vuole l'ultimo HEARTBEAT del worker in Guided, altrimenti chiude con `Refusal::TakeoffNotInGuided` (`a_screen_takeoff_needs_the_heartbeat_in_guided`); un comando diretto premuto dopo «Decolla» vince sempre: letto nello stesso giro l'intento cade, arrivato fra la lettura e gli invii il Guided non parte (lucchetto `Inner::directs` fra la maniglia e il giro), letto dopo il Guided il decollo cade con l'avviso, che dopo un disarmo dice che la scheda resta in Guided (`a_loiter_read_with_decolla_wins`, `a_disarm_read_with_decolla_wins`, `a_loiter_in_the_guided_tick_wins`, `a_land_in_the_guided_tick_wins`, `a_disarm_after_the_guided_says_it_stays_guided`, `a_loiter_after_the_guided_leaves_guided`); lo stesso per l'Arm di «Arma» e del gesto: l'intento letto prima di un comando diretto cade, il gesto che arma letto con un comando diretto cade, l'Arm non parte se dalla lettura è arrivato un comando diretto (`ARM_OVERRIDDEN`, `Supervisor::forget_arm`; `a_disarm_read_with_arma_wins`, `a_kill_read_with_arma_wins`, `a_disarm_in_the_arm_tick_wins`, `a_kill_in_the_arm_tick_wins`, `a_disarm_during_the_arm_gesture_wins`).
- [x] **Giro 4 delle correzioni (verifica del giro 3, m1-m5):** «Arma fuori centro» del banco letto prima di un comando diretto nello stesso giro cade come «Arma» (`a_disarm_read_with_the_bench_arm_off_centre_wins`); con la scheda disarmata l'avviso del decollo annullato non consiglia «Atterra», spento, ma dice «la scheda resta in Guided, disarmata: scegli un modo dal joypad prima di armare di nuovo» (`SCREEN_STAYS_GUIDED_DISARMED`; `a_takeoff_dropped_disarmed_does_not_advise_land`); un disarmo o «Spegni i motori» chiudono nel worker il Guided aperto, senza altri tentativi, e con il Guided partito senza risposta l'avviso dice che la scheda può essere in Guided (`SCREEN_MAY_BE_GUIDED_DISARMED`, `Supervisor::hold_guided` per il Guided trattenuto; `a_disarm_or_a_kill_closes_the_open_guided`, `a_direct_command_says_where_the_board_may_stay`, `a_disarm_after_an_unanswered_guided_closes_it`); il gesto «Arma / disarma» ha una prova per meccanismo al giro che completa la tenuta, al posto di `a_disarm_during_the_arm_gesture_wins` (`a_disarm_read_on_the_arm_gesture_tick_drops_the_gesture` per il filtro del passo 5, `a_disarm_in_the_arm_gesture_tick_holds_the_arm` per il controllo agli invii e `forget_arm`); `a_loiter_after_the_guided_leaves_guided` e `a_disarm_after_the_guided_says_it_stays_guided` guardano anche il modo del finto.
- [ ] **Passo 5 (proprietario):** la lista del banco del rapporto e di `Verifica_volo.md`, senza eliche.

### Parallelismo dell'addestramento

| Gruppo | Task | Dopo | File di ogni task |
|---|---|---|---|
| T0 (può partire prima) | 22, 23 | — | 22: `gc-core/src/figure.rs`, `lib.rs`, `gc-app/src/drone.rs`, `pages/volo.rs`, `pages/volo/map.rs`, `scene3d.rs` · 23: `training/mod.rs`, `training/world.rs`, `training/collide.rs`, `lib.rs` |
| T1 (può partire prima) | 24, 25 | 23 (`P3`, `World`) | 24: `training/exercise.rs`, `training/syllabus.rs` · 25: `training/camera.rs` |
| T2 | 21 | 15, 16 | `gc-app/Cargo.toml`, `Cargo.lock`, `installer/*`, `scene3d.rs`, `scene3d/target.rs`, `pages/volo.rs` (il ramo del simulatore di `map_area`) |
| T3 | 26a | 9 portato | `sim/dynamics.rs`, `sim/mod.rs`, `sim/telemetry.rs` |
| T4 | 26b, 27 | 26b: 26a · 27: 21, 22, 23, 25 | 26b: `sim/dynamics.rs`, `sim/copter.rs`, `sim/flight.rs`, `sim/mod.rs` · 27: `scene3d/mesh.rs`, `shader.wgsl`, `draw.rs`, `theme.rs` |
| T5 | 26c | 23, 26b | `sim/dynamics.rs`, `sim/mod.rs`, `sim/copter.rs`, `sim/flight.rs` |
| T6 | 28 | 16, 24, 26c, 27 | `pages/volo/training.rs`, `pages/volo.rs`, `pages/volo/simpanel.rs` |
| T7 | 29 | 28 | `Docs/*`, `DESIGN.md`, `PRODUCT.md` |
| T8 | 30 | 29, 19 | `Docs/Verifica_volo.md` |
| — | 31 (facoltativo) | 30 e il sì del proprietario | `drone.rs`, `pages/panoramica.rs`, `pages/accelerometri/stage.rs`, `sphere.rs` |

Conflitti attesi: `gc-core/src/lib.rs` fra 22 e 23 (una riga ciascuno); `sim/mod.rs` fra 26a e 26c (in serie, nessun conflitto); `pages/volo.rs` fra 21 e 28 (in serie). `theme.rs` del 27 tocca solo i token nuovi.

### Domande per il proprietario

Ogni domanda ha già la sua risposta di fabbrica, quella consigliata: si costruisce quella se il proprietario non risponde. **Scelta provvisoria del coordinatore, da confermare.**

1. **Libreria 3D** (approvata in generale il 03/12; la scelta della libreria resta sua): **un disegnatore nostro sul wgpu di eframe con `glam` 0.34.3 (Consigliata)**: un crate in più, MIT OR Apache-2.0, nessun cambio al disegnatore dell'app, provato su questa macchina; · `three-d` 0.19: tutta l'app passa a OpenGL, sette crate in più più il ramo OpenGL di eframe; · `bevy` 0.20: un'applicazione intera, non si mette in un rettangolo di egui senza lavoro grosso.
2. **Vista di fabbrica:** **dal posto del pilota, con lo zoom automatico (Consigliata)** · inseguimento da dietro · dall'alto.
3. **I primi esercizi della prima consegna:** **decollo e hovering, atterraggio di precisione, le quattro direzioni del muso (Consigliata)**, poi quadrato, otto, slalom e porte in una seconda consegna · tutti e sette subito · subito slalom e porte (curve e ostacoli), gli altri dopo.
4. **In che modo si fanno gli esercizi:** **prima AltHold, poi Stabilize, Loiter come variante (Consigliata)** · solo il modo che il pilota sceglie, senza richiesta · solo Loiter.
5. **Quanto è severo l'urto:** **come la scheda: prova finita, drone a terra, disarmo solo se verificato su master (Consigliata)** · urto segnato e si continua · niente urti, gli ostacoli si attraversano.
6. **Risultati salvati:** **solo nella sessione, persi alla chiusura (Consigliata)** · salvati sul PC con data e ora (nessuna coordinata), con il migliore per esercizio · salvati e con il «fantasma» del migliore da inseguire.
7. **La vista di addestramento con una scheda vera collegata:** **no, mai (Consigliata)** · sì, solo il drone e la terra, senza mondo né esercizi.
8. **Il muso a vista:** **come il figurino, con la freccia «X avanti» (Consigliata)** · in più i due bracci anteriori in un colore diverso, uguale a quello dei bracci del F450 (il proprietario dice quale) · le eliche anteriori colorate.
9. **Vento:** **senza vento nella prima consegna, detto nella vista (Consigliata)** · vento costante regolabile · vento con raffiche.
10. **Il figurino 3D anche in Stato dei sensori e Panoramica (task 31):** **dopo la verifica del task 30, facoltativo (Consigliata)** · subito con la prima consegna · mai, il figurino col painter resta.

### Task 33: Mappa predefinita

**Richiesta del proprietario (04/12/2026):** «di default la mappa è quella di Esri; se non ho la chiave o non funziona allora prendo OpenStreetMap (comunque in impostazioni posso scegliere quale default voglio)».

**Dopo:** 16, 17. **File:** `gc-core/src/flight/prefs.rs` (`DefaultMap`, `MAP_FILE`, `load_default_map`, `save_default_map`; `FlightPrefs` senza `satellite`); `gc-core/src/flight/tiles.rs` (`Scheduler::want_probe`); `gc-app/src/tiles/engine.rs` (`TileEngine::probe_other`); `pages/volo/slot.rs` (la mappa predefinita nel posto condiviso); `pages/volo/map.rs` (`MapState::resolve`, `choose`, `set_default`, note per causa, prova dell'altro servizio); `pages/volo.rs` (solo `with_prefs`, `follow_default`, `remember_map`); `pages/impostazioni.rs` (il selettore); `app/frames.rs`, `pages/volo/prefs.rs` (prove); `Docs/Schermata_di_volo.md` §9.2 e §9.6, `DESIGN.md`, `Docs/Verifica_volo.md`.

**Regole (vincolanti):**
1. Impostazioni › Mappe: «Mappa predefinita» con «Satellite (Esri)» e «Strade (OpenStreetMap)»; di fabbrica Satellite; si salva subito in `mappa.json` (cartella dei dati dell'utente, accanto a `volo.json`), senza passare dalla pagina di volo.
2. All'apertura la mappa mostra la predefinita.
3. Con Satellite voluto e senza chiave, con la chiave rifiutata o con Esri che non risponde (non in linea, fermo, tessere non valide) la mappa passa da sola a Strade e lo dice sotto il selettore con una nota per causa, in icona e parole. Quando la causa passa torna a Satellite da sola, solo se Satellite è la predefinita e l'utente non ha scelto Strade a mano in questa sessione. Finché la nota c'è il segmento «Satellite» è spento (come senza chiave): nessun clic muto; con Strade scelto a mano e Esri che non risponde, il clic su «Satellite» fa comparire la nota e spegne il segmento.
   - **Senza rete** la mappa **resta su Satellite**, con le tessere del disco e l'etichetta di stato di Esri, senza nota di ripiego: Strade non ha niente più da dare (il campo senza internet). Il ripiego scatta solo quando Strade può dare qualcosa, cioè con Esri non in ordine (non in linea, fermo, tessere non valide) solo se Strade è in ordine **e ha già mandato un'immagine in questa sessione** (`TileEngine::streets_ok`); con Strade non in linea, ferma, con tessere non valide o mai risposta la mappa resta su Satellite, per tutte le coppie di stati (`the_fallback_needs_a_streets_that_can_answer`). Così un PC che parte senza rete non mostra nemmeno per un quadro Strade con la nota di Esri (`a_page_without_a_network_never_shows_the_fallback_note`). Senza chiave o con la chiave rifiutata il ripiego c'è comunque; a 240 × `MIN_HEIGHT` anche con Strade non in linea i testi non si toccano, perché una mappa bassa lascia cadere per primi la barra di scala, il selettore, il pulsante «Apri Impostazioni», il motivo della chiave che manca e l'etichetta di stato (l'ordine sta in `Plan::new`, la nota del perché del ripiego è l'ultima a cadere; misurato nei casi «chiave rifiutata e Strade non in linea» e «senza chiave e Strade non in linea»). In una mappa molto bassa il selettore sulla mappa non c'è e la predefinita si cambia nelle Impostazioni, che lo dicono.
   - **L'ultima scelta a mano vale:** «Strade» a mano ferma il ritorno automatico, e «Satellite» scelto poi a mano (con Satellite predefinita) lo riprende. Provato in `a_streets_pick_by_hand_blocks_the_return`.
   - Con Satellite scelto a mano sopra una predefinita Strade che cade resta Strade, con la nota, che passa quando Esri torna in ordine; da sola non torna.
4. Il selettore sulla mappa vale solo per la sessione. Il vecchio `satellite` di `volo.json` si lascia cadere alla lettura (il livello lasciato sul selettore non era una preferenza): la predefinita è quella di fabbrica finché l'utente non la sceglie.
5. Con Strade predefinita Esri non si chiede mai da soli.
6. La chiave ArcGIS non compare mai in registri, testi d'errore, nomi di file, prove, commit, rapporti; le prove usano «chiave-di-prova» e non toccano la rete.

**Prova dell'altro servizio.** Un servizio non in linea esce da quello stato solo con una risposta, e un servizio che la vista non usa nessuno lo chiede: `Scheduler::want_probe` e `TileEngine::probe_other` fanno chiedere una sola tessera della vista all'altro servizio, dopo le tessere della vista e con l'attesa di 30 s del servizio non in linea, una per volta e mai sopra `MAX_IN_FLIGHT`. Due casi: a Esri, mentre la mappa mostra Strade al posto di Satellite per Esri non in linea (solo con una chiave, mai con la chiave rifiutata, che riparte con una chiave nuova); a Strade, mentre la mappa resta su Satellite perché anche Strade non è in linea o non ha ancora risposto (senza questa prova uno stato «non in linea» di Strade, rimasto da un guasto di prima, terrebbe la mappa su Satellite per sempre). La prima risposta la chiude e la stessa tessera non si richiede finché la mappa non toglie la prova. Esri fermo (429, 5xx) e tessere non valide non si provano: tornano da soli allo scadere dell'attesa (un breve ritorno a Satellite a ogni attesa, 5 min).

- [x] **Passo 1:** prove che devono fallire: in `gc-core` `a_probe_*`, `an_answered_probe_is_not_asked_again_until_it_is_taken_back`, `no_probe_means_no_request`, `the_default_map_is_satellite_and_round_trips`, `an_unreadable_default_map_gives_the_factory_one_and_says_why`, `a_file_from_before_reads_and_drops_the_old_map_choice`; in `gc-app` `the_esri_probe_finds_out_when_esri_answers_again`, `the_esri_probe_needs_a_key`, `the_streets_probe_finds_out_when_streets_answers_again`, le prove di `MapState` (`a_satellite_default_falls_back_for_each_cause_and_comes_back`, `a_streets_pick_by_hand_blocks_the_return`, `a_streets_default_never_goes_to_esri_by_itself`, `a_new_default_replaces_the_pick_of_the_session`, `the_probe_is_for_an_esri_that_does_not_answer_and_nothing_else`, `without_a_network_the_map_stays_on_satellite_and_probes_streets`, `the_note_of_a_failed_pick_goes_when_esri_is_back`, `a_click_on_satellite_while_esri_is_mute_shows_the_note`), `every_cause_has_its_own_note`, `esri_is_probed_only_while_the_map_waits_for_it_to_return`, le prove del posto (`slot::tests`), `with_streets_by_default_the_page_never_asks_esri_by_itself`, `the_map_zoom_is_saved_and_the_layer_is_not`, `the_page_follows_the_default_map_of_the_settings`; dopo la revisione: `a_click_on_the_default_map_selector_changes_saves_and_shows_the_choice` (il clic vero, il file, il segmento), `the_page_goes_back_to_satellite_when_esri_answers_again` (il ciclo intero a tempo finto), `the_selector_yields_to_the_status_texts_in_a_low_map`, le prove della prova nello `Scheduler` (`a_probe_waits_for_a_free_place_and_comes_after_the_view`, `a_probe_in_flight_is_the_only_one`, `a_probe_answered_with_a_pause_closes_and_pauses`, `a_probe_can_ask_streets_while_the_view_is_satellite`); dopo la seconda revisione: `the_fallback_needs_a_streets_that_can_answer` (tutte le coppie di stati), `a_streets_never_heard_is_probed_before_the_fallback`, `streets_is_answered_only_by_an_image_from_it`, `a_page_without_a_network_never_shows_the_fallback_note`, `the_notes_have_single_spaces_and_no_line_breaks`, i casi di `cases()` con Strade non in linea o ferma (chiave rifiutata, senza chiave, Esri fermo, Esri non valido), nessun testo delle Impostazioni › Mappe con due spazi di fila.
- [x] **Passo 2:** il codice; le prove di disposizione (`map_texts_never_touch`, `the_map_is_clean_at_its_floor`, `the_settings_page_never_cuts_or_overlaps_text`) hanno i casi nuovi (una per causa, Satellite predefinita senza chiave, rete assente, file della mappa predefinita illeggibile); ogni caso dichiara la sua altezza minima (`Case::floor`, mai sopra `MIN_HEIGHT`) e si prova a quella e a `MIN_HEIGHT`. Una mappa troppo bassa per i testi di stato toglie il selettore invece di toccarli.
- [x] **Passo 3:** documenti allineati (spec §9.2 e §9.6, `DESIGN.md`, `Docs/Verifica_volo.md`, task 15 e 16 qui sopra).
- [x] **Passo 4:** commit `G-Controller: mappa predefinita (task 33)`.

### Task 36: Il modo dalla schermata di volo e il riquadro delle azioni ristudiato

**Richiesta del proprietario (04/12/2026):** «il modo devo poterlo cambiare dalla schermata di volo», con il simulatore e con il drone vero; poi «ristudia il riquadro azioni che sia usabile e non si complichi troppo, magari prendi più spazio dagli strumenti» e «fai gli strumenti più vicini (dimensione lasciala invariata)».

- **Selettore «Modo»** nel riquadro: i modi sui pulsanti del joypad in uso senza Land, che è «Atterra» (`ButtonMap::screen_modes`, pubblicati come `PilotStatus::screen_modes`), un clic del puntatore con la guardia, nessuna conferma, anche sul modo che la scheda ha già; parte dalla maniglia del pilota (`Intent::ScreenMode`, la strada dei comandi diretti dei modi della fascia e di «Atterra», con il motivo controllato anche all'invio), quindi vince dopo «Arma» e «Decolla» come gli altri comandi diretti. Acceso con il collegamento vivo e dove il gesto del modo del joypad varrebbe, stretto all'attivazione per il volo (`Supervisor::screen_mode_refusal`, `PilotStatus::screen_mode_blocker`). Segna solo il modo dell'HEARTBEAT; a parole il modo della scheda e quello chiesto finché la scheda non lo conferma. `SAFETY_REVISION` resta 11: nessun comando cambia strada o regole. Regole in `Joypad_Sicurezza.md`, «Azioni della schermata di volo».
- **Riquadro ristudiato** (`DESIGN.md`, «Azioni di volo»): dall'alto l'ultimo comando (un posto solo), il modo della scheda con i motivi, la riga dei modi, e sul fondo la riga dei comandi nell'ordine d'uso (Arma, quota, Decolla; Atterra e Disarma a destra, sempre nello stesso posto). Con poco spazio la riga dei modi diventa il menu «Modo». La parte del simulatore sta in cima, con i guasti sempre nel menu.
- **Strumenti più vicini**: 8 px fra le celle e sopra il riquadro (`GAUGE_GAP`); i quadranti vogliono il lato che la cella di 14 px lasciava (`gauges::dial_side_want`), gli strumenti l'altezza che chiedono, o la forma compatta a 216 se non ci stanno (`volo::gauges_want`), e l'HUD tutto il resto (`page_with_actions`), con lo stesso limite per la partenza e il trascinamento (`layout::hud_max`); prova `the_gauges_sit_closer_and_keep_their_dials`.
- **Giro 1 della revisione** (`task-36-fix-report.md`): il clic sul modo attuale si manda (I1), quadranti come nella 0.2.8 (I2, regola rifatta nel giro 2), «chiesto» chiuso dalla conferma (I3), il motivo controllato all'invio (m1), Land fuori dal selettore (m2), il menu dopo «Decolla» (m3).

- [x] **Passo 1:** prove viste fallire (rapporto `task-36-report.md`).
- [x] **Passo 2:** il codice, le prove di disposizione con i modi (nessuno, quelli predefiniti, tutti).
- [x] **Passo 3:** documenti allineati (`DESIGN.md`, `Joypad_Sicurezza.md`, `Schermata_di_volo.md`, `Verifica_volo.md`).
- [x] **Giro 2 della revisione** (`task-36-fix2-report.md`): la regola dei quadranti senza il riferimento della 0.2.8 nel codice (R1), un limite solo per la partenza e il trascinamento dell'HUD (R2), il messaggio del pilota fermo vero (R3), documenti e storia della revisione (R4), la conferma del modo al primo HEARTBEAT dopo l'ACK (R5), un solo `direct` con il motivo sotto il lucchetto (R6), la prova del giro della perdita (R7).
