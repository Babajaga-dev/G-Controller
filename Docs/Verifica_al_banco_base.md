# G-Controller: verifica al banco della base

Data: 01/12/2026, aggiornata il 02/12/2026 al firmware della scheda (ArduCopter V4.8.0-dev: i fatti sono letti su master). Sedici prove sulla scheda vera, nell'ordine in cui è più probabile che qualcosa non vada, per la base. Ogni passo dice cosa fare e cosa si deve vedere; si spunta la casella quando corrisponde, e sotto si scrive quello che è successo davvero se è diverso.

Prima di cominciare: MSI installata dalla versione da provare, FC accesa sulla rete di casa (192.168.100.204), eliche tolte, multimetro a portata di mano, Mission Planner chiuso.

## 1. Avvio e collegamento

- [ ] **Avvio dal collegamento installato.** Si apre solo la finestra di G-Controller, nessuna finestra nera della console accanto. La versione di G-Controller si legge nella barra del titolo della finestra.
- [ ] **Firewall di Windows.** Al primo avvio compare la richiesta del firewall: va accettata per le reti private. Su UDP, "Collegato" arriva entro pochi secondi.
- [ ] **Suggerimento UDP.** Se lo stato resta "In attesa del drone" per più di 5 s compare il suggerimento: controllare il firewall per le reti private e chiudere le altre ground station sulla porta. (Si prova negando l'accesso nel firewall, poi si rimette.) L'installatore non aggiunge regole al firewall.

## 2. Convivenza con Mission Planner

- [ ] **Mission Planner aperto apposta.** Con G-Controller su UDP, aprire Mission Planner: compare il messaggio sulla porta 14550.
- [ ] **TCP.** Passare a TCP 5760 con un altro client già collegato: compare il suggerimento "un solo client".

## 3. Barra in alto

- [ ] **Firmware.** Prima che la scheda dichiari la versione (`AUTOPILOT_VERSION`) il firmware è "—", mai "ArduCopter" scritto a priori; poi compaiono nome, versione e tipo (dev, alpha, beta, rc), se la versione ne ha uno, con il numero del pre-rilascio per beta e rc (una beta2 si legge "beta 2": ArduPilot la manda come 128 + 1 = 129, da confermare con una scheda in pre-rilascio). La scheda ha la 4.8.0-dev: atteso "ArduCopter 4.8.0 dev" con l'icona di avviso ambra (su master `FW_TYPE` è `FIRMWARE_VERSION_TYPE_DEV`, il byte basso 0). Annotare se compare altro: ______.
- [ ] **SYSID e modo.** SYSID uguale a `MAV_SYSID` della scheda; il modo ha un nome di ArduCopter (la scheda dichiara un quadricottero).
- [ ] **Batteria.** I volt della pill contro il multimetro sui morsetti della LiPo: scarto annotato qui: ______ V.
- [ ] **GPS.** Fix e satelliti coerenti con quello che dice la scheda; senza satelliti noti "—", mai 255.

## 4. Lettura dei parametri

- [ ] **Tempo.** Dal collegamento alla fine della lettura: ______ s.
- [ ] **Conto.** Lo stato dice "N di M" e alla fine N = M, il totale della scheda (circa 1000). Se mancano indici dice "N di M, K non ricevuti": in quel caso Salva, Carica e Confronta restano spenti e la Panoramica dice "non letto" per i parametri mancanti, mai un esito.
- [ ] **Non richiedibili.** Annotare se compare la nota "N parametri non richiedibili (indice oltre 32767)": ______.

## 5. Flussi dopo il collegamento

- [ ] **`MAV1_*`.** Nei Parametri, confrontarli con la baseline del 18/11: annotare quali sono cambiati. Sulla 4.8.0-dev della scheda le frequenze dei flussi sono solo `MAVn_*` (`SRn_*` su master non esiste). Se la scheda non ha risposto a `SET_MESSAGE_INTERVAL`, G-Controller dice in vista che sta usando la vecchia richiesta dei flussi; su ArduCopter questa cambia le frequenze solo in memoria (`persist_streamrates` falso): dopo un riavvio della scheda i `MAV1_*` devono essere quelli di prima. Con il bit 2 di `MAV1_OPTIONS` («Ignore Streamrate», letto su master; non il bit 12 di `SERIALn_OPTIONS` delle versioni vecchie) la scheda ignora la vecchia richiesta: annotare il valore di `MAV1_OPTIONS`: ______.

## 6. Panoramica

- [ ] **Telaio.** "Fatto" con `FRAME_CLASS` 1, `FRAME_TYPE` 1 e `AHRS_ORIENTATION` 4 (il consigliato del profilo dal 01/12). Se dice "Da fare", annotare il valore letto.
- [ ] **Radio.** "Bloccato" senza ricevente: è atteso (il joypad arriva con il suo piano).
- [ ] **Sensori.** Una riga per sensore atteso, con la nota intera (niente puntini). Annotare se l'IMU 2 ha un verdetto suo (la scheda manda i bit `GYRO2` e `ACCEL2`) o quello comune.
- [ ] **PreArm.** Compaiono solo i motivi che la scheda ha ripetuto negli ultimi 45 s, con la scritta che è una scelta del programma; un motivo risolto sparisce entro un minuto.

## 7. Stato dei sensori

- [ ] **Dati in arrivo.** Tutte e sei le righe "Ok".
- [ ] **Barometri.** `BARO_PRIMARY` letto dalla scheda: se è 0 l'app mostra il MS5611 come Primario; scrivere 1 (consigliato dal profilo) e controllare che il BMP581 diventi Primario. (L'ordine delle istanze, BARO1 = MS5611 e BARO2 = BMP581, è confermato dal proprietario il 01/12.)
- [ ] **Temperature delle IMU.** Presenti tutte e due.
- [ ] **Valori che scadono.** Con un flusso fermo (per esempio a collegamento perso) il valore diventa "—" o è segnato vecchio con la sua età, mai mostrato come attuale.

## 8. Scrittura di un parametro

- [ ] **Parametro innocuo.** Cambiarne uno (per esempio `BATT_CAPACITY` a 5000), scrivere: la riga dice "Confermato" dopo la rilettura. Poi rimetterlo com'era e scrivere di nuovo.
- [ ] **Sola lettura.** `STAT_BOOTCNT`: il dettaglio lo segna come di sola lettura e non si può modificare né scrivere.
- [ ] **Fuori intervallo.** "Usa il consigliato" su `RC_SPEED` (1600, intervallo dei metadati 50-490): compare l'avviso ambra che nomina l'intervallo, e la scrittura resta possibile. Non scrivere se `RC_SPEED` è già 1600.

## 9. Armato

- [ ] **Senza eliche, armare.** "Scrivi sulla scheda" si spegne, una scrittura in coda viene rifiutata, la pill diventa rossa "Armato" con il lucchetto. Poi disarmare.

## 10. Riavvii

- [ ] **Solo ArduPilot.** Riavviare ArduPilot: Perso → Collegato da solo, su UDP e su TCP; i parametri vengono riletti; il firmware della scheda di prima non resta a schermo; nella pagina Messaggi i testi di prima restano sotto la riga "Nessun heartbeat dalle … alle …" (si tolgono quando il riavvio è riconosciuto: anche dopo un silenzio di oltre 2 s, dal `time_boot_ms` tornato indietro, appena la risposta della versione conferma che è la stessa scheda; o con un'altra scheda; nella pagina Stato, intanto, accanto all'UID "Orologio della scheda ripartito: si aspetta la versione…" e, per un attimo dopo ogni ritorno, "Orologio della scheda da verificare…"), con la riga "Scheda non ancora riconfermata…" finché l'UID non torna; il piè di pagina dice "Nessun messaggio dopo l'ultima interruzione degli heartbeat" finché la scheda non parla, e nella Panoramica nessun motivo PreArm di prima del silenzio è dato per attuale.
- [ ] **Pi spento e riacceso.** Stessa cosa con un ciclo di alimentazione del Pi.

## 11. Wi-Fi staccato

- [ ] **10 s senza rete.** "Collegamento perso" nel binario e nel piè di pagina, le pill vanno a "—", e il collegamento torna senza cliccare niente.

## 12. File `.parm`

- [ ] **Salva.** Salvare un `.parm` a lettura completa.
- [ ] **Riavvia e confronta.** Riavviare la scheda, poi Confronta con lo stesso file: annotare quali parametri differiscono: ______.
- [ ] **Carica.** Caricare lo stesso file: l'avviso dice quanti parametri di sola lettura e volatili (per esempio `STAT_BOOTCNT`, `STAT_RUNTIME`, `BARO1_GND_PRESS`) sono stati esclusi, e nessuno di loro diventa una modifica. Premendo "Scrivi sulla scheda" compare prima la conferma con il conto e l'elenco nome, vecchio → nuovo: controllare che non ci siano `MAV_SYSID`, `SERIALn_*` o `NET_*`, poi annullare (non serve scrivere).

## 13. Finestra piccola

- [ ] **1000×640, due temi, scala 200 %.** Passare per Panoramica, Stato, Parametri e Impostazioni: nessun testo tagliato o con i puntini, niente di sovrapposto. Annotare le schermate dove qualcosa non va: ______.

## 14. Due monitor

- [ ] **Finestra allargata su due schermi.** La finestra non supera la dimensione massima che la scheda video può disegnare e G-Controller non si chiude con un errore della superficie.

## 15. Chiave delle mappe

- [ ] **Chiave salvata dopo il riavvio.** In Impostazioni → Mappe incollare la propria chiave ArcGIS (con «Mostra» si controlla, con «Nascondi» torna ai pallini) e premere «Salva»: la pastiglia dice «Chiave salvata» e sotto ci sono solo le ultime quattro cifre. Chiudere e riaprire G-Controller: di nuovo «Chiave salvata», con le stesse quattro cifre. In `%APPDATA%\G-Controller\data\arcgis-key.dpapi` la chiave non si legge in chiaro. Il collegamento «Crea un account gratuito…» apre nel browser la pagina di registrazione di Esri.

## 16. Una lettura nuova per il veicolo finto

Il veicolo finto (e molte prove) parte dalla lettura della scheda del 18/11 (`crates/gc-core/data/params_2026-11-18.txt`), fatta prima dei cambi di fine novembre e di dicembre. Una lettura nuova la sostituisce: non la scrive nessuno a mano.

- [ ] **Salvare la lettura di oggi.** Collegato alla scheda, nella pagina Parametri aspettare la fine della lettura con N = M (nessun «K non ricevuti»: con indici mancanti il pulsante resta spento). Premere «Salva su file…» nella barra della pagina e salvare il file come `params_AAAA-MM-GG.parm` (la data di oggi) nella cartella `G-Controller/crates/gc-core/data/` del progetto, accanto a quello del 18/11, senza toglierlo e senza cambiare nient'altro. Il formato `NOME,VALORE` che G-Controller scrive è quello che il finto legge. Il cambio della baseline nel codice (e delle prove che contano sui valori del 18/11) lo fa un incarico a parte con il file salvato: annotare qui il nome del file e il numero di parametri del messaggio «Salvati N parametri in …»: ______.

## Esito

| Passi | Esito | Note |
|---|---|---|
| 1-16 | | |
