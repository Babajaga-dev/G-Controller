# Addestramento del pilota nel simulatore: come fanno gli altri e che cosa ne segue per G-Controller

Il proprietario, 03/12: «nel simulatore invece della mappa metti il figurino 3d del drone simulato che si muove in un ambiente artificiale, magari deve fare curve, aggirare ostacoli, in maniera che sia un training per il pilota con il joypad (di fatto invece della mappa rappresentazione 3d dell'ambiente simulato); cerca on line come fanno altri (programmalo nella sezione volo)». Poi, lo stesso giorno: «già ti anticipo di cercare una libreria o motore 3d e scaricalo», «hai già la mia approvazione» e «quindi anche il figurino può essere fatto meglio con il motore 3d però come stile quello che ti ho detto» (il figurino della pagina Stato dei sensori).

In breve. I simulatori che insegnano a volare (non a correre) fanno tutti la stessa cosa: una scala di esercizi corti, dal gas da solo al volo con tutte le levette, ognuno con una zona da cui non uscire, un giudizio automatico e la ripartenza immediata. I programmi formali per piloti di multirotori (NIST, i manuali delle scuole) misurano la precisione: stare fermi in un punto, allinearsi a un bersaglio, tornare al punto di partenza, con l'orientamento del muso che cambia. Per un pilota che volerà **a vista** con il joypad in Stabilize, AltHold e Loiter, la vista giusta da allenare è quella **dal posto del pilota**, ferma a terra, non quella in soggettiva da corsa. Il punto debole di ogni simulatore è la dinamica: un finto più docile del drone vero insegna riflessi sbagliati. Per il disegno 3D la via più corta e sicura è un piccolo disegnatore nostro sul wgpu che eframe usa già, con il solo crate `glam` in più: provato su questa macchina, si compila con eframe 0.37 e disegna anche senza finestra e senza scheda video.

Ogni fatto qui sotto ha la sua fonte. Le righe che cominciano con **Deduzione** sono mie, non delle fonti.

## 1. I simulatori: esercizi, viste, giudizio

### Zephyr (simulatore per la formazione professionale)

- **Addestramento di base: 25 moduli in cinque gruppi**, in ordine. *Throttle Control* 1-3: solo il gas, stare dentro una zona. *Landing* 1-6: atterrare dentro le aree segnate. *Hovering* 1-6: rollio e beccheggio per restare dentro gli anelli; il 6 con tutti i comandi. *Forward Flight* 1-4: restare dentro zone che si muovono, con il muso che parte ogni volta in una direzione diversa (muso avanti, muso verso il pilota, a sinistra, a destra). *Horizontal Flight* 1-6: un quadrato nelle quattro direzioni del muso, poi il volo più basso possibile, poi un'andata e ritorno bassa. **Lo schianto è una bocciatura automatica.** Il punteggio premia lo stare nelle zone; il metodo non è pubblicato ([Zephyr, Basic Training](https://wiki.zephyr-sim.com/getting-started/scenarios/basic-training)).
- **Pratica dei percorsi: Out and Back, Figure 8, Rectangle, Circuit.** Ognuno: decollo e hovering a 6,5 ft (circa 2 m) sul segno, il percorso, di nuovo hovering al centro, atterraggio il più vicino possibile al punto di partenza. Out and Back: 10 m dritti, fermo nell'anello, 10 m indietro. Il giudizio guarda **la precisione del percorso, la regolarità della velocità e, nell'Out and Back, l'orientamento del muso** ([Zephyr, Flight Path Practice](https://wiki.zephyr-sim.com/getting-started/scenarios/flight-path-practice)).
- **Le prove del NIST dentro il simulatore**: Position, Traverse, Recon, Orbit, Spiral a 10, 20 e 30 ft, in un corso di addestramento con gli aiuti visivi e in un corso di prova senza. Si vola fra i «supporti a secchi» numerati; il punto si prende fotografando il bersaglio in fondo al secchio con l'anello verde allineato (cerchio continuo); la quota ha una tolleranza del 30 % ([Zephyr, NIST](https://wiki.zephyr-sim.com/getting-started/scenarios/nist)). Zephyr presentava l'aggiunta così: voli registrati e giudicati in modo oggettivo, meteo cambiabile fra una prova e l'altra, istruttore che segue i progressi a distanza ([sUAS News](https://suasnews.com/2021/08/nist-open-lane-test-coming-to-the-zephyr-drone-simulator)).

### VelociDrone (corsa FPV, ma con la vista «a vista»)

- **Due viste del pilota**, con il tasto F: in soggettiva (FPV) e **Line of Sight**, la telecamera messa «come se guardassi il modello a terra davanti a te»; in quella vista le scie sono spente. In più le telecamere da spettatore, fisse nello scenario, che seguono il drone ([manuale VelociDrone](https://velocidrone.com/desktop_manual)).
- **Modi di volo del simulatore**: Angle (si rimette in piano, per chi comincia), Horizon, Rate, Acro ([manuale VelociDrone](https://velocidrone.com/desktop_manual)).
- **Gioco**: Time Attack contro il proprio **fantasma** (il giro migliore o il precedente, registrabile e riproducibile a metà o a un quarto della velocità), gare a giri, frecce verso la prossima porta («Gate Navigation»). **Dopo uno schianto**, con l'armamento automatico, il drone **riparte dall'ultima porta passata**; con l'armamento manuale resta dov'è e va raddrizzato ([manuale VelociDrone](https://velocidrone.com/desktop_manual)).
- Testimonianze (2019, aneddotiche): la vista a vista del simulatore è più difficile della vista a vista vera; ingrandire la vista con la rotella aiuta molto ([IntoFPV](https://intofpv.com/printthread.php?tid=7835)).

### Liftoff, DRL, Uncrashed, RealFlight, DJI

- Per Liftoff non ho trovato documentazione ufficiale su fantasma o porte; una guida descrive una vista da appena dietro il drone come allenamento per chi comincia, dicendo però che forse è un difetto di una versione ([wiki auxdrone](https://github-wiki-see.page/m/terrytaylorbonn/auxdrone/wiki/FPV-simulators)). Dato debole, non lo uso.
- RealFlight 9.5: nel menu dell'addestramento ci sono «Heli Hover Trainer», «Heli Orientation Trainer», «Airplane Hover Trainer» ([manuale RealFlight 9.5](https://horizonhobby.com/on/demandware.static/-/Sites-horizon-master/default/Manuals/RealFlight-9.5-Manual.pdf), riportato dalla ricerca; il PDF non l'ho letto per intero). La Trainer Edition ha lezioni con un pilota che spiega gli aiuti al volo ([Steam](https://store.steampowered.com/app/1314820/RealFlight_Trainer_Edition/)).
- DJI Flight Simulator: addestramento delle abilità di base, volo libero, addestramento applicativo ([DJI](https://DJI.com/downloads/products/simulator)). Gli esercizi esatti non li ho trovati.
- DRL Simulator e Uncrashed: non ho trovato pagine ufficiali con gli esercizi; non li cito.

## 2. I programmi formali

### NIST, metodi di prova standard per piccoli UAS

- Prove su **corsie aperte con supporti a secchi**: Position (fermarsi e allinearsi ai secchi a 10 e 20 ft lungo la corsia), Traverse (spostarsi di lato attorno ai supporti), Orbit (girare attorno seguendo i numeri dei secchi), più Recon e Spiral. I secchi sono a 90° e a 45° ([NIST, introduzione](https://www.nist.gov/system/files/documents/2020/07/06/NIST%20sUAS%20Test%20Methods%20-%20Introduction%20(2020B1).pdf), riportato dalla ricerca; [Zephyr, NIST](https://wiki.zephyr-sim.com/getting-started/scenarios/nist)).
- **Come si conta** (livello 4, corsie con ostacoli): 20 allineamenti, 5 punti per l'anello intero, 1 per l'anello parziale, 0 senza, fino a 100. **Il contatto con un apparato o l'uscita da un confine chiude la prova.** Il tempo conta solo per le prove perfette («efficienza»). Limiti tipici 5 min per le prove di manovra. «Le prove non sono gare»: si ripete finché una prova completa diventa normale ([NIST, Aerial Systems](https://www.nist.gov/el/intelligent-systems-division-73500/standard-test-methods-response-robots/aerial-systems-1)).
- I livelli sono cinque: Basic Proficiency, Maneuvering, Open Lanes, Obstructed, Confined (stessa pagina). Le schede del livello 1 sono PDF che non sono riuscito a estrarre: i loro dettagli non li uso.

### Scuole e associazioni

- Manovre di una scuola britannica: «Lazy 8», «Figure of 8» (due anelli uguali attorno a un cono centrale; a ore 3 il drone guarda il pilota), «Clock Face» (il punto a ore 12 a 15 m), «Top Hat» (5 m avanti, 5 su, 5 avanti, 5 giù, 10 avanti, prima in coda verso il pilota), salita e discesa a 45°, e un quadrato di 10 m con quattro coni per decollo e atterraggio ([Coptrz](https://coptrz.com/drone-flying-manoeuvres/)).
- BMFA (Regno Unito): il certificato multirotore ha controlli prima del volo, uscita verso l'area di decollo, manovre, ritorno, domande ([BMFA, certificati multirotore](https://achievements.bmfa.org/wp-content/uploads/2023/03/Multi-Rotor-Certificates-Mar-2023.pdf), dalla ricerca). L'elenco delle manovre è in un PDF con i caratteri incorporati che non ho potuto estrarre: non lo uso.
- Un manuale universitario di istruzione, citato dalla ricerca, tratta il volo con il **muso verso il pilota** come lezione a sé e nota che chi comincia deve pensare quale levetta muove che cosa ([UC Drones, sintesi della ricerca](https://ucdrones.github.io/library/trainings/FlightInstruction/Guide_to_Drone_Flight_Instruction.pdf); il file oggi risponde 404, quindi lo cito solo come indizio).

### Il simulatore serve davvero?

- Studio con 81 persone (39 di controllo, 42 addestrate con DJI Flight Simulator): tre circuiti quadrati (orizzontale senza imbardata, verticale, orizzontale con l'imbardata per tenere il muso avanti), poi gli stessi dal vero con un drone da 249 g. La misura è **lo scarto fra il punto di partenza e quello d'arrivo**: in media 1,475 m senza simulatore, 0,998 m con, circa il 32 % in meno (p = 0,007, effetto piccolo-medio). Limiti dichiarati: assegnazione non casuale, un solo simulatore, addestramento breve, ritenzione non misurata ([Somerville et al., Drones 2024](https://www.mdpi.com/2504-446X/8/11/640)).
- Uno studio in realtà virtuale con 19 persone ha confrontato quattro viste (esterna fissa, soggettiva, inseguimento, terza persona) su percorsi di anelli: **la soggettiva ha dato lo scarto dal percorso più grande, i tempi più lunghi (circa 143 s contro 76 s della terza persona) e il carico mentale più alto**; la terza persona era la preferita ([Vona et al., arXiv 2510.19604](https://arxiv.org/html/2510.19604v1)). Non misura il passaggio al volo vero.
- Una rassegna sul volo in realtà virtuale riporta, dalla letteratura, risultati che vanno dal trasferimento negativo a quello positivo ([Preprints 202601.0964](https://www.preprints.org/manuscript/202601.0964/v1/download), dalla ricerca).

**Deduzione:** il simulatore aiuta la precisione, ma solo se gli esercizi assomigliano a quelli veri e il drone finto risponde come quello vero. Il segno del trasferimento non è garantito.

## 3. Come ArduPilot fa il simulato e che cosa mostrano le stazioni di terra

- In SITL i dati dei sensori vengono da un modello dinamico esterno o interno; il simulatore interno si usa di solito con MAVProxy ([ArduPilot, SITL](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html), [Simulation](https://ardupilot.org/dev/docs/simulation-2.html)).
- **RealFlight** (solo Windows, versioni 8 e 9) fa da modello fisico e da vista 3D per SITL attraverso FlightAxis, con i primi 12 canali in ingresso e 12 uscite ([ArduPilot, RealFlight](https://ardupilot.org/dev/docs/sitl-with-realflight.html), [FlightAxis](https://ardupilot.org/dev/docs/flightaxis.html)).
- **Gazebo** (Garden e Harmonic, su Ubuntu 22.04) con il plugin ufficiale ([ArduPilot, Gazebo](https://ardupilot.org/dev/docs/sitl-with-gazebo.html), [ardupilot_gazebo](https://www.github.com/ArduPilot/ardupilot_gazebo)).
- **Deduzione:** in tutti questi casi la vista 3D è di un programma esterno e la stazione di terra mostra il veicolo simulato come uno vero (mappa, HUD). G-Controller fa il contrario: il finto è dentro il programma, quindi la vista 3D può stare nella stazione di terra, al posto della mappa. Nessuna delle fonti lette lo fa così; è una scelta nostra.

## 4. Che cosa comandano le levette in ArduCopter (quello che il finto deve imitare)

Dalla documentazione di ArduPilot (da verificare sul codice di master, la scheda ha ArduCopter V4.8.0-dev):

- **Stabilize**: rollio e beccheggio danno **l'inclinazione**, al più `ATC_ANGLE_MAX` (30° di fabbrica secondo la pagina); levette lasciate, il drone torna in piano. L'imbardata dà **la velocità di rotazione**; lasciata, tiene la prua. **Il gas dà la spinta media dei motori**: va corretto di continuo per tenere la quota; la scheda aggiunge un po' di gas quando il drone è inclinato. Il vento sposta il drone ([Stabilize](https://ardupilot.org/copter/docs/stabilize-mode.html)). La stessa pagina consiglia a chi impara AltHold o Loiter.
- **AltHold**: il gas dà **la velocità verticale**: fra il 40 e il 60 % tiene la quota, a fondo corsa ±2,5 m/s; `THR_DZ` è la banda morta, `PILOT_SPD_UP`, `PILOT_SPD_DN`, `PILOT_ACC_Z` i limiti. Rollio, beccheggio e imbardata come in Stabilize ([AltHold](https://ardupilot.org/copter/docs/altholdmode.html)).
- **Loiter**: rollio e beccheggio danno **la velocità orizzontale** (5 m/s al massimo, `LOIT_SPEED_MS`); lasciate le levette il drone frena e tiene il punto (`LOIT_ACC_MAX_M`, `LOIT_BRK_ACC_M`, `LOIT_BRK_DELAY`, `LOIT_BRK_JRK_M`, `LOIT_ANG_MAX`); il gas come in AltHold; serve il GPS 3D ([Loiter](https://ardupilot.org/copter/docs/loiter-mode.html)).
- Il progetto ha già la catena MANUAL_CONTROL → canali → ingressi dei controllori rifatta sul codice (`gc-core/src/pilot/board.rs`: `pwm_to_angle_dz_trim`, `pwm_to_range_dz`, banda della salita) e il modello dei modi e dell'armamento (`gc-core/src/sim/copter.rs`). Manca il passo dopo: dagli ingressi al moto del drone.

**Deduzione (la più importante per la sicurezza):** il pilota del F450 volerà con il joypad in questi tre modi. Un finto in cui Stabilize si comporta come Loiter (si ferma da solo) o in cui il drone risponde in modo istantaneo insegna a non correggere, cioè il riflesso sbagliato proprio nel modo in cui serve. Ogni costante del moto (tempo di risposta dell'assetto, accelerazione, frenata, salita) deve venire dai parametri della scheda letti dal finto e dal codice di master, oppure essere marcata «non verificato» e misurata sul drone vero.

### Quale modo usare, e quando (guida agli esercizi)

- **Decollo e atterraggio in AltHold.** Il gas dà la velocità verticale e al centro tiene la quota, quindi la salita e la discesa sono dolci e prevedibili ([AltHold](https://ardupilot.org/copter/docs/altholdmode.html)). AltHold però non tiene la posizione: il drone deriva con il vento e va corretto con rollio e beccheggio, come in Stabilize.
- **Raggiunta la quota, Loiter per spostarsi.** In Loiter le levette danno la velocità e, lasciate, il drone frena e tiene il punto con il GPS: è il modo che non fa derivare il drone ([Loiter](https://ardupilot.org/copter/docs/loiter-mode.html)). Per atterrare si torna in AltHold.
- **Senza GPS nessun modo ferma la deriva.** Stabilize e AltHold non sanno dove sta il drone; Loiter, PosHold e gli altri modi che tengono la posizione hanno bisogno di una posizione dall'EKF, che senza GPS non c'è ([Modi di volo](https://ardupilot.org/copter/docs/flight-modes.html)). Fa eccezione un sensore di flusso ottico: con lui c'è FlowHold, che però su molti droni oscilla e tiene male il punto (la pagina stessa consiglia Loiter con un telemetro), oppure Loiter se l'EKF usa il flusso ([FlowHold](https://ardupilot.org/copter/docs/flowhold-mode.html)). Il F450 non ha il flusso ottico. Quindi, senza GPS buono, si vola **in AltHold correggendo a mano la deriva**.
- **Nota sul drone vero (09/12).** Oggi l'EKF della scheda **non usa il GPS** (HDOP troppo alto): Loiter non si può inserire o non tiene il punto. Finché l'EKF non usa il GPS, sul drone vero si vola in AltHold; Loiter si prova solo nel simulatore, dove il GPS finto è sempre buono.

Nel simulatore questo è il modo «AltHold e Loiter» del selettore: la prova conta sia in AltHold sia in Loiter, e il consiglio chiede AltHold a terra e, staccati da terra, il passaggio a Loiter per spostarsi. Il modo di fabbrica resta AltHold, quello del drone vero di oggi.

## 5. Ritardo

- Su un quadricottero da ricerca il ritardo dal comando all'attuazione misurato è di 35-40 ms a bordo e oltre 75 ms con il comando che passa da un collegamento radio; il tempo dei motori è circa 39 ms, e gli autori legano il ritardo all'errore di inseguimento ([Agilicious, arXiv 2307.06100](https://arxiv.org/pdf/2307.06100)).
- Nello studio in realtà virtuale il ritardo stimato era sotto 50 ms ma non misurato, e gli autori dicono che può aver pesato nelle manovre difficili ([Vona et al.](https://arxiv.org/html/2510.19604v1)).
- Non ho trovato una soglia validata per il pilotaggio umano di un multirotore.

**Deduzione:** con il joypad la catena vera è joypad → G-Controller → Wi-Fi → scheda → motori. Il finto, che sta nello stesso programma, risponde senza il Wi-Fi: è più pronto della scheda. Il ritardo del collegamento vero va misurato al banco (il tempo fra un MANUAL_CONTROL e l'eco in RC_CHANNELS) e messo nel finto come costante marcata, mai lasciato a zero.

## 6. Vista: a vista, inseguimento o soggettiva

- Viste offerte: soggettiva e «a vista» dal posto del pilota a terra (VelociDrone); telecamere fisse che seguono il drone (VelociDrone); terza persona e inseguimento (studio in realtà virtuale).
- La soggettiva ha dato più errore e più carico dell'esterna nello studio citato ([Vona et al.](https://arxiv.org/html/2510.19604v1)).
- Le scuole e Zephyr allenano apposta le quattro direzioni del muso rispetto al pilota (sezioni 1 e 2): il problema del volo a vista è proprio il muso verso il pilota, con rollio e imbardata che sembrano rovesciati.

**Deduzione:** il proprietario volerà **a vista**. La vista da allenare è quella dal posto del pilota, fermo, a altezza d'occhi, che ruota per tenere il drone in vista e ingrandisce quando il drone si allontana (l'aiuto che i piloti di VelociDrone dicono utile). Una vista che insegue il drone da dietro tiene il muso sempre «avanti» e toglie proprio la difficoltà da imparare: va bene come vista di riserva per cominciare, non come quella di fabbrica. La soggettiva non serve: il F450 non ha una telecamera FPV.

## 7. La libreria 3D

Che cosa usa G-Controller per disegnare: `eframe` 0.37.0 con le feature di fabbrica più `persistence` (`G-Controller/crates/gc-app/Cargo.toml`). Fra le feature di fabbrica di eframe 0.37.0 c'è `wgpu`, non `glow` (il `Cargo.toml` di eframe 0.37.0 nel registro locale); il `Cargo.lock` porta wgpu 30.0.2 ed egui-wgpu 0.37.0. Quindi la finestra si disegna con **wgpu 30** (su Windows DirectX 12 o Vulkan). egui-wgpu offre `CallbackTrait` (`prepare`, `finish_prepare`, `paint`) per disegnare con wgpu dentro un rettangolo di egui, con risorse proprie conservate nel disegnatore di egui (`egui-wgpu 0.37.0, renderer.rs`). Un disegno 3D dentro la pagina di volo deve quindi passare da lì e usare **lo stesso wgpu 30**: una seconda versione di wgpu è esclusa.

Candidati (versioni e dipendenze lette dall'API di crates.io il 03/12; le quote in più contate con `cargo tree` su Windows contro eframe da solo):

| | Disegnatore nostro su egui-wgpu + `glam` | `three-d` 0.19.0 | `bevy` 0.20.1 | `kiss3d` 0.47.0 | `rend3` 0.3.0 | `fyrox` 1.0.1 |
|---|---|---|---|---|---|---|
| Dentro la pagina di egui 0.37 | Sì: `CallbackTrait` di egui-wgpu 0.37, lo stesso wgpu 30 | Solo cambiando tutta l'app al disegnatore OpenGL (`glow`); la sua integrazione con egui è per egui 0.34 (inutilizzabile) | Usa wgpu 30, ma è un motore con la sua app, il suo ciclo e la sua finestra: metterlo dentro un rettangolo di egui non è previsto. Non pratico | Ha la sua finestra; l'integrazione egui è per egui 0.36. No | No (fermo al 2022, wgpu vecchio): escluso | Motore con editor e finestra sua. No |
| Crate nuovi | **1** (`glam`; `bytemuck` e `pollster` ci sono già) | 7 propri (`three-d`, `three-d-asset`, `cgmath`, `approx`, `open-enum`, `open-enum-derive`) più il ramo OpenGL di eframe (`egui_glow`, `glutin`, `glutin-winit`, `glutin_egl_sys`) | Centinaia (non misurato) | Decine (non misurato) | — | Centinaia (non misurato) |
| Licenze aggiunte | `glam`: MIT OR Apache-2.0 | `three-d`: MIT; le altre non verificate una per una | MIT OR Apache-2.0 (il crate; l'albero non verificato) | BSD-3-Clause | — | — |
| Manutenzione | `glam` 0.34.3 del 08/11/2026, richiede Rust 1.85 | 17/04/2026 | 28/10/2026 | 04/10/2026 | 12/02/2022 | 28/03/2026 |
| DLL in più su Windows | Nessuna (wgpu c'è già) | Nessuna, ma tutta l'app passa a OpenGL | — | — | — | — |
| Prove senza finestra | Sì: provato (sotto) | Da provare | Difficile | — | — | — |

**Scelta consigliata: un disegnatore nostro, piccolo, sul wgpu di eframe, con `glam` 0.34.3 per la matematica.** È l'unica via che sta dentro la pagina senza cambiare il disegnatore di tutta l'app e senza una seconda versione di wgpu; aggiunge un crate solo, con licenza permissiva; il codice che disegna (poche centinaia di righe di Rust e di WGSL) è nostro e si prova.

**Prova fatta su questa macchina (03/12)**, in una cartella usa e getta fuori dal repository: un crate con `eframe = "=0.37.0"` (feature `persistence`, come il progetto), `glam = "=0.34.3"` (feature `bytemuck`), `bytemuck` 1.25.2 e `pollster` 1.0.3 (tutti e due già nel `Cargo.lock` del progetto). `cargo fetch` ha scaricato il solo `glam` nella cache di cargo. Alberi su Windows: 180 crate con eframe da solo, 181 con `glam` (più il crate di prova). Le licenze dell'albero intero (`cargo metadata`) sono tutte già nell'albero di eframe che il progetto distribuisce oggi (MIT, Apache-2.0, Zlib, BSD-2/3, ISC, 0BSD, Unlicense OR MIT, Unicode-3.0, BSL-1.0, OFL-1.1 e Ubuntu-font per i caratteri, e una «Apache-2.0 OR GPL-2.0-only» con la scelta Apache): `glam` non ne aggiunge nessuna, ed è MIT OR Apache-2.0. La prova contiene un `CallbackTrait` che prepara una scena (cubo illuminato con il depth buffer) e una prova che la disegna **senza finestra** in una texture e rilegge i pixel. Risultati: la prima compilazione ha richiesto circa 4,5 min (quasi tutta eframe, da zero); la prova passa sulla scheda video (Intel Arc, Vulkan) e **anche sul disegnatore software di Windows** (WARP, «Microsoft Basic Render Driver», DirectX 12, con `force_fallback_adapter`) con gli stessi pixel. Quindi il disegnatore stesso si può provare senza finestra e senza scheda video. Correzioni d'API trovate: in wgpu 30 `depth_write_enabled` e `depth_compare` sono `Option`, i `buffers` del vertex sono `Option`; in glam 0.34 la proiezione sta in `glam::camera::rh::proj::directx::perspective` e la vista in `glam::camera::rh::view::look_at_mat4`.
