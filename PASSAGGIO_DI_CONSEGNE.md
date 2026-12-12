# G-Controller — passaggio di consegne (08/12/2026, sera)

Per l'agente che riprende il progetto. Leggi questo file, poi i due file che rimanda.

## 1. Che cos'è

Ground station in Rust (egui + eframe 0.37, wgpu) per la scheda FC_RPi3 / SeaController
(ArduCopter V4.8.0-dev, telaio F450 Quad X). Workspace in `G-Controller/`:

- `crates/gc-core` — collegamento MAVLink, calibrazioni, pilota del joypad (`pilot/`), simulatore (`sim/`).
- `crates/gc-app` — l'applicazione (`pages/…`).
- `crates/gc-pad` — lettura del joypad (SDL3).

Documenti di prodotto: `G-Controller/PRODUCT.md`, `G-Controller/DESIGN.md`,
`G-Controller/Docs/Analisi_G-Controller.md`, `G-Controller/Docs/Joypad_Sicurezza.md`.

## 2. Dove siamo

- **Rilasciata la 0.3.4**: `master` = `origin/master` = `9b7e8dc`.
- Installer unico: `G-Controller/installer/G-Controller-0.3.4.msi`.
- Suite completa verde su `9b7e8dc` (core 2118 + integrazione, gc-app 1400, `app::frames` 54, lente 61); fmt e clippy puliti.
- La 0.3.4 corregge il passo 2 della prova al banco: «Prova l'armamento» era sempre rifiutato con un joypad vero perché il tremolio della levetta azzerava l'attesa dell'«uscita ferma». Ora la finestra è in PWM, ±1 µs dall'uscita iniziale (eco ±2 µs invariata), e il rifiuto si legge sotto il pulsante. `SAFETY_REVISION` è 14.

Avanzamento: **182 attività, 168 fatte**, 1 in corso, 6 da fare, 7 in attesa del proprietario.

### Da fare (agenti)

| Piano | Attività | Nota |
|---|---|---|
| Rilascio 0.3.5 | Ambiente 3D realistico (cielo, sole, ombre, texture, modelli glTF liberi) | crate glTF approvata in linea di principio; licenze da verificare; scaricare file chiede il sì del proprietario |
| Rilascio 0.3.5 | Vista «Mappa» dei tasti del joypad nella Schermata di volo | accanto a «Consiglio»; solo Y, X, A, B, croce, levette; nome della funzione dalla mappatura corrente, senza funzione «—»; tasto premuto acceso dal vivo |
| Joypad | «Prova del sonno» guidata nell'app | ferma per ordine del proprietario; ripartire pulito da master con un piano a menu; la traccia `pad-sveglio-traccia.patch` NON va applicata |
| Joypad | Documenti del joypad | |
| Configurazione | Panoramica e documenti allineati (in corso) | codice approvato; restano i documenti |
| Volo | Obiettivo di quota | dopo la verifica al banco |
| Volo | Addestramento: documenti | |
| Volo | Figurino 3D in Stato e Panoramica | facoltativo |
| — | Orologio finto per le prove `app::frames` | chiedere col menu |
| — | Zona morta più larga se la deriva resta; ondeggiamento in PosHold | |

### In attesa del proprietario

- Installare la 0.3.4 e **rifare la prova al banco** (quelle salvate non valgono più). Al passo 2: levetta ferma mezzo secondo, poi «Prova l'armamento».
- Verifiche al banco di Base, Calibrazioni, Configurazione, Joypad, Volo e addestramento sul drone vero.
- Decisioni aperte: limiti del salvataggio dei settaggi, pulsante rapido a 1000 × 640, «Salva con nome / Carica», cancellare i rami già uniti (`g-pad-libero`, `g-sim-deriva`, `g-eco-ferma`), se la soglia della quota resta all'85 %.

## 3. Dove sta lo stato completo

Cartella (ignorata da git): `.claude/worktrees/g-controller-base/.superpowers/sdd/`

- `STATO_CORRENTE.md` — il registro dell'orchestrazione. **Leggere per prima l'ultima sezione «PASSAGGIO DI CONSEGNE».**
- `avanzamento.json` — tutte le attività (stati `fatto`, `in_corso`, `da_fare`, `tocca_a_te`). La tabella si disegna con `python avanzamento_widget.py` da quella cartella.
- `REGOLE_AGENTI.md` — le regole per i sottoagenti.
- `Piano_*` — i piani; `*-report.md` e `*-review.md` — report e revisioni di ogni task.
- `rilascio-034-prove.txt` — l'esito delle prove dell'ultimo rilascio.

La memoria del proprietario (regole e preferenze) sta in
`C:\Users\vince\.claude\projects\C--Users-vince-Documents-Progetti-Prj-Fc-RPi3\memory\MEMORY.md`.

## 4. Regole del proprietario

**Modo di lavorare**

- Italiano, dare del «tu». Messaggi corti, niente riepilogo per agente; l'avanzamento lo chiede lui.
- L'orchestratore orchestra soltanto: il codice lo scrivono i sottoagenti, uno per task, ciascuno seguito da una revisione in sola lettura e da UNA ri-revisione mirata.
- Scelte di piano con un menu, la consigliata per prima. Un piano nuovo si approva prima di lavorare.
- Scelte in autonomia: la più sicura e tecnicamente migliore, registrata come «Ruling» in `STATO_CORRENTE.md`.
- Debito tecnico zero: anche i rilievi minori si chiudono; niente TODO, avvisi o documenti vecchi; niente rilascio con prove rosse.

**Quota e macchine**

- Leggere la quota a ogni consegna. Da 82 % niente agenti nuovi; a 85 % fermare tutto e aspettare il suo via. Ultima lettura 83 %, rinnovo 09/12/2026 alle 22:00 locali.
- Esecutori Sonnet; Opus solo per il codice di sicurezza e le sue revisioni, o dopo più di due giri.
- Al più 7 sottoagenti, 5 che compilano; RAM libera ≥ 2 GB prima di compilare, `-j 2`.
- Cancellare `target` delle worktree ferme e dopo i rilasci. Mai `du`, usare `df`.

**Prove e rilasci**

- In un task solo le prove del codice toccato; al rilascio i pezzi toccati, i dipendenti e `app::frames`. Suite completa per il core di sicurezza o prima di un volo vero. fmt e clippy del workspace a ogni rilascio.
- Tempi: gc-app senza frames ~20-25 min, `app::frames` ~6 min, lente (`--ignored`) ~17-28 min. Lanciarle a pezzi in background.
- Ogni ingresso in master = numero di versione + prove + MSI. Tenere solo l'MSI più nuovo (cancellare i vecchi e i `.wixpdb`).
- MSI: dalla cartella `G-Controller\installer` della worktree, `cmd /c .\build-msi.cmd`; poi spostarlo nel checkout principale.
- `git push origin master` a ogni rilascio: solo master, fast-forward, mai force, mai rami di lavoro. Se origin ha commit che il locale non ha, fermarsi e dirlo.
- `git add` dei soli file propri, mai `-A` (c'è un fantasma di `core.autocrlf` su `crates/gc-core/src/config.rs`).
- Crate nuove solo con la sua approvazione.

**Interfaccia**

- Solo dati veri: MAVLink o calcolati da MAVLink; l'ignoto è «—».
- Niente testo tagliato o sovrapposto a 1360 × 860 e 1000 × 640, nei due temi. Lo stato mai solo col colore.
- Calibrazioni precise ma non paranoiche: le buone pratiche sono consigli, non blocchi.

**Sicurezza (non negoziabile)**

- Mai disarmo forzato (21196) né armamento forzato. Mai NAV_TAKEOFF fuori da Guided. «Decolla» non arma mai.
- Il disarmo e i comandi d'emergenza non si bloccano, nascondono, spostano o ritardano mai, in nessun modo di volo.
- Nessun caso speciale «se simulatore» in `checks.rs` o nel core di sicurezza.
- `pilot/preflight.rs`, `safety.rs` e `SAFETY_REVISION` si toccano solo con una ragione di sicurezza dichiarata.
- I fatti di firmware si verificano su ArduPilot master.

**Cose da non toccare**

- La chiave ArcGIS: mai in chat, repo, log, nomi di file, prove o testi d'errore. Non leggere `%APPDATA%\G-Controller\data\arcgis-key.dpapi`.
- `%APPDATA%` e le cartelle dell'utente: leggere sì, scrivere no.
- `gc-app.exe` in esecuzione e i processi non avviati dall'agente.
- La scheda vera (spenta): niente senza accordo. Elettronica chiusa: le idee hardware vanno in `Migliorie_HW`.
- La worktree `joy-t14` (ramo `g-pad-sveglio`, ~300 righe non committate).
- Gli agenti non aprono l'app, non fanno screenshot e non usano strumenti di controllo del desktop. Le prove non toccano dispositivi veri né la rete.
- Il simulatore: il proprietario ha detto che va bene così.
