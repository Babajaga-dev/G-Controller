# Product

<!-- impeccable:product-schema 1 -->

## Platform

web

## Stack

Rust + egui/eframe (scelta dell'utente, 30/11/2026). Applicazione desktop nativa per Windows, un solo eseguibile. Le bozze di design sono HTML solo come anteprima: il prodotto non ha una versione web né mobile. Ogni effetto visivo deve essere realizzabile in egui (riempimenti pieni, rettangoli arrotondati, linee, forme e animazioni disegnate col painter; niente sfocature o effetti CSS).

## Users

- Chi costruisce e configura un drone con la scheda FC_RPi3 (firmware ArduCopter "SeaController" su Raspberry Pi): oggi il proprietario del progetto, in futuro anche altre persone (amici, un club) che montano la stessa scheda e non conoscono la storia del progetto.
- Il lavoro: collegarsi alla scheda, capire cosa manca per volare, fare le configurazioni e le calibrazioni, controllare i sensori, gestire i parametri.
- Dove: al banco col PC e all'aperto col portatile (calibrazione bussola, prove a terra, primi voli).

## Product Purpose

Una ground station su misura per una sola scheda, che sostituisce Mission Planner nella parte di configurazione. Mission Planner mostra tutto quello che ArduPilot sa fare su qualunque veicolo; G-Controller mostra solo quello che riguarda questa scheda e questo telaio, e dice in ogni momento cosa è fatto e cosa manca. Successo: una persona nuova porta il drone da "appena montato" a "pronto al primo volo" senza aprire Mission Planner e senza leggere i documenti del progetto.

## Positioning

Conosce la scheda: sa quali sensori ci sono (2 IMU, 2 barometri, bussola, GNSS di bordo), quali uscite, quale batteria e quale telaio, e quali valori sono stati decisi. Per questo può dire "atteso / trovato" e "consigliato / attuale" invece di mostrare 1000 parametri anonimi. Un'altra GCS generica non può farlo.

## Operating Context

- Collegamento MAVLink in rete: UDP 14550 (broadcast della scheda) o TCP 5760 (un solo client). Scheda di riferimento su 192.168.100.204.
- Procedure di riferimento: `Docs/Piano_Prove_FC_RPi3.md` §8-§11 (orientamento, offset, calibrazioni accelerometri e bussola, radio, ESC, batteria, failsafe, motor test, parametri iniziali, notch).
- Nessuna radio: il drone si pilota con un joypad Bluetooth collegato al PC, letto con SDL3 (`SDL3.dll` accanto all'eseguibile, installata dall'MSI). G-Controller manda alla scheda MANUAL_CONTROL a 50 Hz e i comandi di modo e d'armamento; la sicurezza è in `Docs/Joypad_Sicurezza.md`.
- Script Python esistenti in `Tools/rpi_check/` (pymavlink) fanno oggi a riga di comando parte di questo lavoro: `mav_tool.py`, `mav_check.py`, `accel_cal.py`, `mag_cal.py`.
- Lingua dei documenti e dell'utente: italiano.

## Capabilities and Constraints

- G-Controller configura la scheda, la fa volare con il joypad e insegna a pilotarla nel simulatore. Missioni, log e installazione del firmware ne restano fuori.
- Schermata operativa di volo (richiesta dell'utente, 30/11/2026): sempre raggiungibile dal gruppo «Scheda» del binario, armati o no, con HUD sopra il video della telecamera della scheda (dal 09/12/2026, 0.4.4; senza video l'orizzonte artificiale), mappa e otto strumenti in stile avionico (orizzonte, comando motori, velocità al suolo, quota, rotta, variometro, energia, corrente: «comando motori» al posto di «assetto», deciso dal proprietario il 01/12/2026, perché l'assetto è già l'HUD; dal 09/12/2026 l'orizzonte classico fra gli strumenti, perché lo sfondo dell'HUD è il video, e la corrente in uno strumento suo). Si apre anche da sola all'armamento, sempre (deciso dal proprietario il 01/12/2026); le mappe usano solo la cache HTTP che i servizi permettono, senza zone scaricate (deciso dal proprietario il 01/12/2026); alla finestra minima gli strumenti mostrano i numeri al posto dei quadranti (deciso dal proprietario il 01/12/2026). Disegnata nelle bozze e costruita (`Docs/Schermata_di_volo.md`): manda al drone solo le quattro azioni del riquadro sotto gli strumenti, «Arma», «Disarma», «Decolla» alla quota scritta e «Atterra» (richiesta del proprietario, 04/12/2026), dietro i cancelli del joypad (`Docs/Joypad_Sicurezza.md`), e quello che resta da vedere sul PC, al banco e sul campo è in `Docs/Verifica_volo.md`.
- Addestramento nel simulatore: con il veicolo finto la mappa della schermata di volo lascia il posto a una vista 3D del drone finto in un ambiente artificiale («Campo» o «Giardino»), con sette esercizi guidati e giudicati dalla telemetria, tre punti di vista e un consiglio sui comandi del joypad (`Docs/Schermata_di_volo.md` §13). Serve a imparare a pilotare con il joypad prima del drone vero; il simulatore non ha vento e le sue costanti non sono misurate sul drone (lista in `Docs/Verifica_volo.md`).
- Due temi scelti dall'utente: scuro (blu notte e ciano) e chiaro ad alto contrasto per l'aperto. Bozze in `Docs/Bozze/G-Controller_bozze.html`.
- Struttura modulare: una base (connessione, stato, messaggi, parametri, panoramica) e poi un pezzo alla volta, nell'ordine del profilo (telaio e verso della scheda, accelerometri, bussola, joypad e modi di volo, ESC e motori, batteria, failsafe, parametri iniziali, filtro notch).
- Le caratteristiche della scheda stanno in un file di profilo, non nel codice.
- Sicurezza: motor test e calibrazione ESC solo da disarmato e dopo la conferma "eliche tolte"; nessuna scrittura di parametri da armato; ogni scrittura viene riletta; prima di scrivere modifiche da un file, o più di 5, una conferma con l'elenco vecchio → nuovo, e la coda si ferma al primo timeout; i parametri di sola lettura e volatili non diventano mai modifiche.
- Solo Quad X, solo ArduCopter.
- Non deciso: lingua dell'interfaccia oltre all'italiano (se le altre persone ne avranno bisogno).

## Brand Commitments

- Nome: G-Controller.
- Identità propria: non deve somigliare alla famiglia Sea (SeaXterm, SeaTracking, SeaEdificius) né a Mission Planner. Decisione dell'utente, 30/11/2026.

## Evidence on Hand

- Dati veri della scheda: `Tools/rpi_check/baseline/params_2026-11-18.txt` (1000 parametri), `Docs/Report_Prove_FC_RPi3.md` (misure dei sensori), `Docs/Analisi_Telaio_F450.md` (telaio, motori, batteria, valori 3S).
- Foto del drone in `foto/`.
- Nessun logo, nessuna immagine di marca, nessun utente esterno ancora: non inventarli.

## Product Principles

1. Dire cosa manca prima di chiedere cosa fare: lo stato della configurazione è sempre visibile.
2. Solo ciò che esiste a bordo: niente opzioni per hardware che la scheda non ha.
3. Comprensibile a chi non conosce il progetto: ogni valore con la sua spiegazione e il valore consigliato.
4. Sicuro per costruzione: le azioni pericolose chiedono conferme concrete e sono bloccate negli stati sbagliati.
5. Dati dal vivo: ogni calibrazione mostra mentre la si fa quello che leggono i sensori.
6. Solo dati veri (regola dell'utente, 30/11/2026): si mostra solo ciò che la scheda manda via MAVLink o ciò che G-Controller calcola da quei dati (distanza da casa, tempo da armato, pacchetti persi). Niente valori inventati, niente soglie o obiettivi che la scheda non conosce. Senza dato (per esempio senza fix GPS) si mostra un trattino, non un numero; un valore il cui flusso si è fermato scade (trattino, o segnato vecchio con la sua età) e il nome del firmware compare solo quando la scheda lo dichiara. A bordo non ci sono tubo di Pitot (`ARSPD_ENABLE 0`), sensore di distanza (`RNGFND1_TYPE 0`) né flusso ottico (`FLOW_TYPE 0`): niente velocità rispetto all'aria né quota dal suolo misurata.
