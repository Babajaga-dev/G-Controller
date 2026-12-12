# G-Controller: verifica della schermata di volo (PC, banco, campo)

Data: 03/12/2026. La lista del proprietario per la schermata di volo (`Docs/Schermata_di_volo.md`, piano in `Docs/Piano_Volo.md`, task 19), con quello che i task 11-17 hanno lasciato da guardare a occhio, sulla scheda vera o con le mappe vere. Tre gruppi, nell'ordine in cui conviene farli: **PC** (con `--sim`, senza scheda, poi con internet), **banco** (la scheda accesa, eliche tolte) e **campo** (il primo volo utile). Ogni passo dice cosa fare e cosa si deve vedere; si spunta la casella quando corrisponde, e sotto si scrive quello che si è letto o visto. Dove una verifica smentisce una regola, si corregge il codice con la sua prova e si annota qui.

Prima di cominciare: MSI installata dalla versione da provare (o `cargo build --release -p gc-app`), per il PC `gc-app --sim`, per il banco la FC accesa sulla rete di casa (192.168.100.204), **eliche tolte** per tutto quello che si fa al banco, multimetro a portata di mano, Mission Planner chiuso.

**La chiave delle mappe** si mette solo nelle Impostazioni, pannello «Mappe»: «Crea un account gratuito e una chiave su ArcGIS Location Platform» apre il browser (serve il privilegio «Basemaps», `premium:user:basemaps`), la chiave si incolla nel campo con Ctrl+V (con «Mostra» si controlla, con «Nascondi» torna ai pallini) e si preme «Salva». Non va scritta in questo file, né in un altro file del progetto, né in un messaggio o in un comando salvato: quello che si annota qui sono le risposte, mai la chiave.

## 1. Al PC con `--sim` (nessuna scheda)

I valori sono finti, quindi qui si guarda come si comporta la schermata, non quanto vale un numero. Il riquadro fisso «Azioni di volo» sta sotto gli strumenti, sempre; solo con `--sim` ha sotto un filetto la parte del simulatore (la frase «Solo il simulatore: qui niente arriva a un drone vero.» e i guasti finti). Con il simulatore «Arma» e «Decolla» vogliono il joypad attivato per il volo, come con il drone vero: quello vero, fisico, con `--sdl`, o il finto, senza; i passi qui sotto si fanno con quello vero.

### 1.1 Aspetto e apertura

- [ ] **La schermata e la riga di stato.** Aprire «Schermata di volo» dal gruppo «Scheda»: il binario si stringe a icone (64 px), compaiono la mappa, l'HUD e gli otto strumenti (4 + 4, con l'Orizzonte in testa e la Corrente accanto all'Energia), e in cima alla colonna della mappa la riga di stato con sei valori: il collegamento con «· SIMULATORE», «Modo N», Armato o Disarmato, la tensione, il GPS e l'EKF. Niente è «In sviluppo».
- [ ] **Azioni di volo, spente con il perché.** Senza il joypad attivato: i modi, «Arma» e «Decolla» grigi con «Modo, Arma e Decolla: joypad non attivato per il volo»; «Disarma» e «Atterra» grigi con «già disarmato» e «disarmato, niente da far atterrare» (senza collegamento «collegamento non vivo»). Da armato, con «Pausa del collegamento 5 s» del simulatore: «Disarma» e «Atterra» restano accesi senza parole finché l'ultimo HEARTBEAT ha al più 3 s (l'armamento è ancora quello noto), poi sono grigi con «Disarma e Atterra: collegamento non vivo» fino alla ripresa; non c'è un momento in cui la pagina mostra «armamento non noto, vale come armato», che serve solo a un HEARTBEAT fresco con l'armamento non leggibile e non si prova qui. Mai un pulsante grigio senza parole.
- [ ] **Arma, decolla, atterra (task 32).** Attivare il joypad vero (con `--sdl`) per il volo nella pagina Joypad (modo AltHold, Loiter o PosHold), tornare alla schermata: «Arma» dice «tieni premuto 1,5 s». Tenerlo meno di 1,5 s: niente. Premerlo e scivolare fuori dal pulsante tenendo giù: niente, anche tornando sopra. «Decolla» acceso dice anche la quota («tieni premuto 1,5 s: sale a 2,0 m»). Tenerlo 1,5 s (la barra si riempie): la pastiglia «ARMATO» dell'HUD e della barra in alto diventa rossa con il testo scuro, il tempo da armato corre, e l'ultimo comando dice «Arma: accettato». Scrivere la quota (per esempio 3,5) e tenere «Decolla»: «Modo Guided: accettato», poi «Decollo a 3,5 m: accettato»; il drone sale dritto fino a 3,5 m e resta lì, la traccia cresce. «Disarma» in volo: «rifiutato (FAILED), in volo non disarma». «Atterra»: Land, scende, a terra «Disarmato» e la traccia dell'ultimo volo resta. Chiudere e riaprire G-Controller: la quota scritta è ancora lì.
- [ ] **Il modo dalla schermata (task 36).** Con il joypad attivato per il volo e la scheda finta in Stabilize: la riga dice «Scheda in Stabilize», nessun modo segnato. Un clic su «AltHold»: per un attimo «Scheda in Stabilize, chiesto AltHold» e «Ultimo comando: Modo AltHold: in corso» o «accettato, in attesa dell'HEARTBEAT», poi «Scheda in AltHold» con «AltHold» segnato. Nella vista di addestramento con «Modo richiesto: AltHold» l'avviso si soddisfa così. Da armato senza GPS (guasto «GPS perso»), un clic su «Loiter»: «rifiutato (FAILED), motivo nei messaggi» e il modo resta quello di prima. Con il joypad spento i modi sono grigi con il perché; Spazio e Invio sui modi non mandano niente. Land non è fra i modi (c'è «Atterra»). Un clic sul modo segnato manda di nuovo il modo e la riga dice «accettato». Dopo «Scheda in AltHold», il guasto «Failsafe»: la riga dice il modo del failsafe, mai «chiesto AltHold» o «in attesa».
- [ ] **Apertura da un'altra pagina: solo al banco.** Le azioni di volo stanno solo nella schermata di volo, quindi «Arma da un'altra pagina» non si prova qui: è il passo 3.1 (con il joypad).
- [ ] **Divisori.** Trascinare il divisore fra mappa e colonna destra e quello fra HUD e strumenti (il cursore diventa di ridimensionamento, la maniglia passa al colore dell'impostato); doppio clic su ognuno: misura iniziale. Trascinarli di nuovo, chiudere e riaprire G-Controller: restano dove li hai lasciati (il file è `volo.json` in `%APPDATA%\G-Controller\data`). Ridimensionando la finestra le proporzioni restano.
- [ ] **Zoom e mappa predefinita.** Cambiare zoom, chiudere e riaprire: lo zoom torna com'era. Il livello scelto sul selettore della mappa no: vale solo per la sessione, e la mappa si apre sulla mappa predefinita delle Impostazioni › Mappe (di fabbrica «Satellite (Esri)»; senza chiave si apre su Strade con «Satellite: serve la chiave ArcGIS»). Cambiare la predefinita nelle Impostazioni e tornare alla schermata di volo: la mappa riparte da quella. Il centro della mappa no: a ogni apertura segue il drone.
- [ ] **Preferenze illeggibili.** Con G-Controller chiuso, rovinare a mano `volo.json` (per esempio cancellare metà del testo) e riaprire: la schermata parte con le misure iniziali, in cima c'è una riga grigia con la «i» che dice che le preferenze erano illeggibili, e dopo un attimo la riga sparisce, perché il file si riscrive subito con le misure iniziali.

### 1.2 Finestre, temi, scale

- [ ] **Finestra minima e ingrandita.** A 1000 × 640 (binario stretto) l'area della pagina è 908 × 526, di cui 50 px in fondo per la fascia dei messaggi (sempre presente, anche vuota): la cornice è 908 × 476, con l'HUD 540 × 142, gli strumenti in forma compatta (numeri, senza quadranti: decisione del proprietario) e, 8 px sotto gli strumenti, il riquadro «Azioni di volo» alto 96 px con il menu «Modo» al posto della riga dei modi (con o senza `--sim`; con `--sim` la parte del simulatore non c'è: non ci sta). A 1360 × 860 (area 746, cornice 696): senza simulatore gli otto strumenti (4 + 4) hanno i quadranti di 113 px (quanto la larghezza delle celle li lascia), l'HUD 178 e il riquadro 132 con la riga dei modi; con `--sim` i quadranti sono 101,5, l'HUD 140, e il riquadro (193) tiene la riga dei modi e la parte del simulatore in cima. Quando lo spazio non basta la riga dei modi cede al menu «Modo» perché i quadranti restino. Gli strumenti stanno a 8 px fra loro. Alla finestra minima il divisore dell'HUD si trascina fin dove l'HUD parte, senza salti. In ogni forma «Atterra» e «Disarma» stanno in fondo a destra, sempre nello stesso posto. In tutte e due: nessun testo tagliato, con i puntini o sovrapposto. Provare i due temi e la scala di Windows al 100 % e al 200 %: ______ (annotare dove qualcosa non va).
- [ ] **Finestra più piccola ancora.** Sotto 794 × 370 px per la cornice le parti spariscono e al loro posto c'è la riga «Finestra troppo piccola per la schermata di volo…», a parole. Mentre il binario si stringe entrando nella schermata la riga non lampeggia.
- [ ] **Le due fasce con il joypad** (dalla 0.4.8). Alla finestra minima, con la fascia del joypad piena (più voci) e quella del volo piena (tutti gli avvisi del passo 1.3): la striscia degli avvisi compare sopra la pagina senza spostarla, la cornice resta intera; «Avvisi (N)» apre l'elenco sopra la pagina, senza coprire le azioni in fondo; mai due testi uno sopra l'altro. Annotare che cosa copre la striscia: ______.
- [ ] **Scelte visive dell'HUD** (task 12): per ognuna «va bene» o che cosa cambiare. (a) I numeri della scala di beccheggio restano diritti con il rollio, e sotto l'orizzonte hanno il segno «−»: ______. (b) L'indice del rollio ha la base sull'arco e la punta verso il centro: ______. (c) Senza un assetto fresco sparisce anche l'arco con le tacche, non solo la scala: ______. (d) Il simbolo dell'aereo è in inchiostro dell'HUD, non ciano: ______. (e) Gli angoli dell'HUD sono a spigolo vivo: ______. (f) Il modo, la pastiglia e la batteria negli angoli (la batteria con «BASSA» o «CRITICA» dopo i valori) stanno bene a 760 px di larghezza: ______.
- [ ] **Scelte visive degli strumenti** (task 13): (a) il quadrante sta in un quadrato con angoli arrotondati, non in un cerchio: ______. (b) Nei quadranti piccoli le scritte stanno su una targhetta che copre un pezzo della corona e un numero della scala che non starebbe libero non si scrive: ______. (c) Oltre il fondo scala un triangolo fuori dalla corona dice «oltre»: ______. (d) «BASSA» e «CRITICA» per la tensione, sopra «mAh usati»: ______. (e) Le lettere A-D accanto a M1-M4: ______. (f) La rosa senza prua tiene il nord in alto, senza indici né drone: ______. (g) Variometro con «SCENDE» sotto «m/s»: ______. (h) La tacca di Loiter è in colore «impostato» (`*-set`); se la vuoi neutra si cambia il colore: ______. (i) I numeri della scala dell'energia hanno un decimale (10,0 … 12,5) e nei quadranti piccoli in parte non si scrivono: ______.

### 1.3 Comportamenti del volo finto

- [ ] **Pausa del collegamento.** «Pausa del collegamento 5 s» da armato: entro circa 1 s l'orizzonte sparisce (niente orizzonte fermo, mai), nella fascia dei messaggi, in fondo alla pagina, compare «Collegamento perso da N s…» con il conto che va avanti (e la pagina non si muove), la mappa mostra «Ultima posizione nota · hh:mm:ss (da N s)», i valori diventano «—». Al ritorno: nessuna seconda apertura della pagina, la traccia riprende con un tratto nuovo e il tempo da armato torna appena arriva l'orologio della scheda: dopo ______ s. Con il simulatore la scheda finta parte configurata (`FS_GCS_ENABLE` 1, `FS_GCS_TIMEOUT` 5): una pausa di 5 s da armato può far scattare il failsafe della GCS (rientro, come su una scheda vera) e allora il modo cambia; per vedere la sola pausa si preme «Scheda nuova» nel riquadro del simulatore (disarmati) prima di armare, che mette `FS_GCS_ENABLE` a 0.
- [ ] **Gli avvisi, uno per uno.** «GPS perso», «Failsafe», «Batteria bassa», «EKF oltre la soglia» (le caselle, o il menu «Guasti finti» che dice quanti sono accesi): per ognuno compare nella fascia dei messaggi, in fondo alla pagina, l'avviso giusto, con icona e parola intera (non solo il colore), e nella riga di stato l'EKF dice «EKF oltre la soglia: …» con la croce rossa. Disattivandoli l'avviso sparisce. In nessun caso la mappa, l'HUD, gli strumenti e il riquadro delle azioni si muovono o cambiano misura al comparire o sparire dell'avviso.
- [ ] **Tutti insieme.** Accesi insieme, la fascia (sempre alta due righe) mostra i più gravi interi e a destra il contatore «+N altri · peggiore: …» con l'icona del più grave fra i nascosti; passando il puntatore sulla fascia il tooltip li elenca tutti interi. Restringendo la finestra la fascia non cambia altezza, e la nota grigia delle preferenze (se c'è) è in fondo all'elenco. Con un messaggio della scheda lunghissimo il testo si taglia con «…» tenendo ora e gravità, e il tooltip lo dà intero.
- [ ] **Uso della CPU.** Gestione attività, con la schermata aperta in volo finto (HUD in movimento): ______ %. Con la mappa ferma e disarmati: ______ %.

## 2. Mappe, con internet

Con il PC in rete (anche con `--sim`: la mappa è sul punto del drone finto). Le tessere si chiedono solo per la vista che si guarda.

### 2.1 Strade

- [ ] **Le tessere arrivano.** Livello Strade: le tessere si riempiono dopo qualche istante (WinHTTP contro `tile.openstreetmap.org`, mai provato con il servizio vero: è la prima volta). Se il PC ha un proxy di sistema, annotare se funziona: ______.
- [ ] **L'attribuzione.** In basso a destra «© OpenStreetMap contributors» è sempre in vista (anche con la mappa stretta, anche senza tessere) e un clic apre la pagina openstreetmap.org/copyright.
- [ ] **Rete staccata.** Staccare la rete del PC: dopo tre richieste fallite la mappa dice «Mappa non in linea: si vedono drone, casa e traccia, e le tessere già in cache.»; le tessere già viste restano, il resto è il quadrato `*-map-land` con il filetto; drone, casa, traccia e scala sono al loro posto; l'HUD e gli strumenti non rallentano. Riattaccata la rete la mappa riprende da sola (entro circa 30 s). All'apertura senza rete la mappa resta su Satellite, senza passare nemmeno un attimo da Strade con la nota di Esri: Strade non ha ancora risposto, e si prova con una tessera.
- [ ] **Il giorno dopo, senza rete.** Chiudere G-Controller dopo aver guardato la zona; il giorno dopo aprirlo senza rete: che cosa si vede ancora della mappa? ______ (atteso: le tessere guardate, perché la cache su disco in `%LOCALAPPDATA%\G-Controller\tiles\osm` le tiene da usare se la rete manca, fino a sette giorni dopo la scadenza che OpenStreetMap dichiara; oltre, il quadrato vuoto).
- [ ] **Tessere che scadono.** Con la rete, riaprire dopo che la validità dichiarata di Strade è passata (si legge nelle Impostazioni, «Validità dichiarata dai servizi»): le tessere si rivalidano e sullo schermo non resta un quadrato vuoto per più di un attimo. Annotare se si vede lampeggiare un quadrato: ______.
- [ ] **Intestazioni dei 304 di Strade.** Con `curl -sI -A "G-Controller-prova-manuale" https://tile.openstreetmap.org/0/0/0.png` e poi di nuovo con `-H "If-None-Match: <l'ETag letto>"`: il 304 ripete `Cache-Control`, `Expires`, `ETag`? ______ (regola del task 8: un 304 allunga la vita di una tessera solo con il suo `max-age`; senza, ogni uso di una tessera scaduta è una richiesta condizionale).
- [ ] **Orologio del PC.** Ora del PC contro un orologio di riferimento: ______ s (un orologio del PC avanti fa rivalidare più spesso).

### 2.2 Satellite, con la propria chiave

- [ ] **La chiave nelle Impostazioni.** Seguire il testo qui sopra: la pastiglia diventa «Chiave salvata» e sotto c'è «Salvata su questo PC · termina con …» con le ultime quattro cifre (solo da 16 caratteri in su); sotto, l'esito con Esri è «Non ancora provata con Esri in questa sessione…». Il campo, chiuso e riaperto G-Controller, torna a pallini e la chiave non si legge da nessuna parte.
- [ ] **Chiave accettata.** Nella schermata di volo, con Satellite predefinita (o scegliendo «Satellite» sul selettore): arrivano le immagini; nelle Impostazioni l'esito diventa «Accettata da Esri». Annotare: il privilegio che ha funzionato ______; lo zoom più alto con immagini vere nella zona di volo ______ (si assume 19); la «validità dichiarata» di Satellite letta nelle Impostazioni ______ (o «non conservabile» se Esri non manda intestazioni di cache: allora la cache Esri sta solo in memoria); se la carta di credito è stata chiesta per l'account gratuito ______.
- [ ] **L'attribuzione di Esri.** In basso a destra: «Powered by Esri · Esri, Maxar, Earthstar Geographics, and the GIS User Community», sempre in vista, e un clic apre esri.com. Confrontarla con il testo dei «Acknowledgments» sulla pagina dell'elemento World Imagery e annotare quello vero: ______.
- [ ] **Chiave rifiutata.** Prima provare con una chiave sbagliata di proposito (per esempio una chiave vera con una lettera cambiata, o una scaduta): nelle Impostazioni «Rifiutata da Esri (HTTP NNN)» con l'HTTP che ha mandato Esri: ______; nella mappa, che passa da sola a Strade, la nota «Chiave ArcGIS rifiutata (HTTP NNN): mappa su Strade.» con «Apri Impostazioni» e il segmento «Satellite» spento, e Strade continua a funzionare. Con una chiave giusta nelle Impostazioni la mappa torna da sola a Satellite. **Il formato degli errori di Esri:** con la stessa chiave sbagliata, da una console tua e senza salvare il comando, `curl -si` su una tessera Esri: lo stato HTTP e il `Content-Type` della risposta d'errore: ______ (oggi solo un corpo `application/json` vale come chiave rifiutata; se è `text/plain`, la mappa dice «Tessere non valide dal servizio.» e la regola va corretta con la sua prova).
- [ ] **Un'altra chiave, o nessuna.** «Salva» con un'altra chiave, o «Rimuovi la chiave» (domanda ambra, poi «Rimuovi»): prima di ogni clic le Impostazioni dicono che le immagini satellitari in cache si cancellano. Dopo, Satellite si spegne (segmento spento, «Satellite: serve la chiave ArcGIS» con «Apri Impostazioni»), se la mappa era su Satellite torna a Strade con «Chiave ArcGIS non più presente: livello Strade.», e la riga «Cache delle mappe: N,N MB» scende (la cache Esri è vuota).
- [ ] **La chiave salvata sopravvive al riavvio, e la cache Esri con lei.** Salvare la chiave, guardare Satellite, chiudere e riaprire: l'esito torna «Non ancora provata…» (la prova si rifà), il livello Satellite c'è, e se Esri permette la cache su disco la riga «Cache delle mappe» non è ripartita da zero. Annotare: ______.
- [ ] **La chiave non finisce nei file.** Con la ricerca di Windows o `findstr /s` cercare un pezzo della tua chiave (per esempio le prime otto lettere) nella cartella `%APPDATA%\G-Controller` e in `%LOCALAPPDATA%\G-Controller`: nessun risultato (la chiave sta cifrata in `arcgis-key.dpapi`).
- [ ] **Svuotare la cache.** «Svuota la cache delle mappe»: compare sotto la domanda ambra con la dimensione, «Svuota» e «Annulla»; dopo, la riga dice quasi 0 MB e le tessere fuori schermo si riscaricano (quelle già in memoria restano fino alla chiusura).
- [ ] **Le Impostazioni non chiedono tessere.** Aprire solo le Impostazioni (mai la schermata di volo) per qualche minuto: la riga della cache si misura, nessuna richiesta di rete parte (si vede dal traffico di rete di Gestione attività).

## 3. Al banco, con la scheda, senza eliche

Collegare G-Controller alla scheda accesa (UDP o TCP 5760). Dove una voce dice «atteso» e «finto» sono i due valori da confrontare: il finto non deve essere più gentile né più veloce del firmware (i valori «non verificati» sono marcati così in `crates/gc-core/src/sim/flight.rs`).

### 3.1 Apertura e flussi

- [ ] **Si apre da sola all'armamento.** Da un'altra pagina (per esempio Parametri), armare la scheda con lo strumento che si usa oggi (senza eliche): la schermata di volo si apre da sola, una volta, e il binario si stringe. Tornando su Parametri non si riapre. Disarmare e riarmare: si riapre (un armamento nuovo).
- [ ] **Collegarsi a una scheda già armata.** Scollegare e ricollegare con la scheda armata: la schermata si apre; stessa cosa con un riavvio del programma.
- [ ] **Un riavvio che torna già armata** (solo se capita): la stessa scheda che si riavvia e torna già armata non riapre la schermata (stessa sessione). Annotare da quale pagina, se il pilota l'ha cercata e se la pastiglia «ARMATO» della barra in alto è bastata: ______.
- [ ] **Frequenze dei flussi.** Nello Stato dei sensori (messaggi al secondo): ATTITUDE ______ Hz (chiesti 20), GLOBAL_POSITION_INT ______ Hz (chiesti 5), EKF_STATUS_REPORT ______ Hz (chiesti 2), BATTERY_STATUS ______ Hz (chiesti 2), SERVO_OUTPUT_RAW ______ Hz (chiesti 5), HOME_POSITION ______ Hz (chiesti 0,5).
- [ ] **Una pagina che trattiene.** Quando un'altra pagina chiederà di restare aperta all'armamento (la prova al banco del joypad), compare sopra di lei l'avviso ambra con il lucchetto: «La scheda si è armata. Questa pagina resta aperta…» con «Chiudi». Nessuna pagina della base lo fa oggi.
- [ ] **Interasse dei motori** (taglia del figurino nella vista 3D). Con un metro, da asse motore ad asse motore sulla diagonale, eliche smontate: ______ mm (finto: 450, e `figure::UNIT_M` è metà, 0,225 m dal centro; non verificato).

- [ ] **Il modo dalla schermata con la scheda vera (task 36), senza eliche.** Joypad attivato per il volo, scheda disarmata: un clic su un modo lo porta alla scheda (HEARTBEAT nel modo, il pulsante segnato); la scheda resta disarmata. Armata a terra al chiuso: «Loiter» rifiutato con «Mode change to Loiter failed: requires position» nei messaggi, il modo resta. Joypad spento: i modi grigi con «joypad non attivato per il volo».
- [ ] **Azioni di volo con la scheda vera (task 32), senza eliche.** Joypad spento: «Arma» e «Decolla» grigi con «joypad non attivato per il volo». Joypad attivato per il volo, controlli passati, modo AltHold, Loiter o PosHold: tenere «Arma» 1,5 s → la scheda si arma, il pilota resta in comando (nessuna «Attesa ripresa», nessun conto alla rovescia) e l'ultimo comando dice «Arma: accettato». «Disarma» a terra: disarma. Riarmare, «Atterra»: la scheda va in Land e a terra disarma. «Decolla» si guarda solo spento e acceso con i suoi motivi (spento da disarmato con «prima arma», acceso armato a terra); **non premerlo al banco**: la scheda porterebbe i motori alla spinta del decollo. Due prove in più, senza eliche: (a) con un failsafe acceso (per esempio quello della GCS, a scheda armata a terra) «Decolla» è spento con «failsafe attivo (CRITICAL), motivo nei messaggi»; (b) al chiuso senza fix, da armato, «Decolla» si può premere: manda Guided, la scheda risponde «Mode change to GUIDED failed: requires position», il decollo cade con l'avviso e nessun NAV_TAKEOFF parte (l'ultimo comando dice «Modo Guided: rifiutato…»; senza posizione la scheda non entra in Guided, quindi non sale). Annotare (a): ______, (b): ______. Con la scheda armata in Guided (solo in SITL o all'aperto) le levette di rollio, beccheggio e gas non muovono niente e l'imbardata sì. Annotare: ______.

### 3.2 HUD, strumenti, dati veri

- [ ] **L'orizzonte segue il drone.** Muovendo il drone a mano l'orizzonte segue senza scatti e senza ritardo visibile. Rollio a destra = orizzonte che ruota a sinistra.
- [ ] **Muso oltre la verticale** (spec §12, B7: dedotto dagli angoli di Eulero, non osservato). Portare a mano il muso oltre la verticale e tornare: in ATTITUDE (Stato dei sensori o pymavlink) rollio e prua saltano di circa 180° e il beccheggio si riflette; l'orizzonte salta al nuovo assetto senza mostrare per un istante un assetto «a coltello». Annotare: ______.
- [ ] **Al chiuso, senza fix.** Posizione, velocità e mappa dicono «—» o «Nessuna posizione dal drone…», mai zero. Annotare i `flags` dell'EKF: ______ (atteso circa 165 subito dopo l'accensione, `AID_NONE`).
- [ ] **All'aperto con il fix.** Il drone è sulla mappa al posto giusto; casa compare dopo l'armamento (armando con lo strumento che si usa oggi). Alzando il drone di 1 m a mano la quota sale di circa 1 m.
- [ ] **Batteria.** `BATT_CAPACITY` sulla scheda: ______; la percentuale è mostrata o nascosta come dice la spec §6.6 (nascosta se `BATT_CAPACITY` non è quello del profilo, con «% non mostrata» al posto della carica e la riga «BATT_CAPACITY N ≠ profilo M mAh» sotto la fonte); la tensione dello strumento Energia contro il multimetro: ______ V. Annotare `battery_remaining` e `current_consumed` come arrivano: ______ (spec B4).
- [ ] **Comando motori.** Con la prova dei motori della pagina ESC e motori (eliche tolte): i quattro µs di M1-M4 si muovono con i motori giusti (M1 avanti a destra, M2 dietro a sinistra, M3 avanti a sinistra, M4 dietro a destra).
- [ ] **Scaricamento dei parametri.** Durata per cui resta ambra la riga «Soglie della batteria non ancora lette…» al collegamento: ______ s; dopo una riapertura o un riavvio: ______ s.
- [ ] **`system_status` e `RC_RECEIVER`.** Provocando un failsafe senza eliche (per esempio il failsafe della GCS, se è acceso): che cosa mostra la fascia: ______ (spec B3).

### 3.3 Perdita del GPS e EKF

- [ ] **Perdita del GPS** (antenna coperta o staccata, all'aperto con il fix): i `flags` valgono 831 per ______ s (atteso circa 7, `posRetryTimeNoVel_ms`; finto `GPS_HOLD_S` 7 s), poi 37 per ______ s (atteso fino a circa 15, `tiltDriftTimeMax_ms`; finto `GPS_NONE_S` 15 s), poi 165; latitudine e longitudine di GLOBAL_POSITION_INT restano ferme e diverse da zero; la mappa passa a «Ultima posizione nota» quando si spegne il bit 16. Tempi letti nel sorgente (task 9), da confermare qui.
- [ ] **Dall'accensione.** Al fix 3D: ______ s (finto `COLD_FIX_S` 30 s, non verificato); dal fix ai `flags` 831: ______ s (atteso 10 s, `calcGpsGoodToAlign`; finto 10 s); dal 831 alla casa (HOME_POSITION): ______ s (atteso subito, `update_home_from_EKF`; finto subito).
- [ ] **Durante la perdita.** Le quattro varianze di EKF_STATUS_REPORT ogni 2 s: ______ (atteso non noto: forse ferme, forse salgono; finto ferme); al ritorno del GPS: ______.
- [ ] **GPS tornato dopo oltre 15 s di perdita.** Dal ritorno al 831: ______ s (atteso 10 s se `calcGpsGoodToAlign` riparte, subito se no; finto `GPS_REALIGN_S` 10 s); latitudine e longitudine in quel tempo: quelle del GPS? ______ (atteso sì, `getLLH`; finto sì).
- [ ] **Armati, in Loiter con il fix, poi antenna coperta.** Da quando si spegne il bit 16 al testo «EKF variance: position lost»: ______ s (atteso circa 1 s, `ekf_check`; finto 1 s); poi «EKF Failsafe: changed to Land Mode», modo Land, heartbeat CRITICAL? ______ (atteso sì con `FS_EKF_ACTION` 1; finto sì). Dopo la pausa la discesa è come quella con il GPS? ______ (atteso sì, `nogps_run` chiama `land_run_vertical_control` come `gps_run`). Al ritorno del GPS «EKF Failsafe Cleared» e il modo resta Land? ______ (atteso sì, `failsafe_ekf_off_event`).
- [ ] **Da disarmati.** GPS coperto e poi scoperto: «EKF variance: position lost» e poi nessun «EKF Failsafe Cleared»? ______ (atteso sì, l'avviso si accende solo da armati; finto sì).
- [ ] **Dead reckoning.** Nello stesso caso, il failsafe del dead reckoning (`FS_DR_ENABLE` 2): testi «Dead Reckoning …» o cambio di modo? ______ (atteso nessuno: senza Pitot e con `EK3_DRAG_BCOEF` 0 l'EKF non va in dead reckoning, `updateFilterStatus`; finto nessuno).

### 3.4 Batteria e radio

- [ ] **Batteria bassa.** Armati senza eliche, con `BATT_LOW_VOLT` alzato sopra la tensione per la prova (e poi rimesso): dopo ______ s dall'armo (atteso `BATT_LOW_TIMER` 10 s; finto 10 s) il testo «Battery 1 is low N.NNV used N mAh» e poi «Battery Failsafe», WARNING? ______ (atteso sì); heartbeat CRITICAL e bit `BATTERY` non sano? ______ (atteso sì). Armando con la batteria già bassa da minuti, il testo dopo ______ s dall'armo (atteso `BATT_LOW_TIMER` dall'armo, il conto non corre da disarmati; finto 10 s dall'armo). Dopo il disarmo il CRITICAL resta fino al riavvio? ______ (atteso sì). La tensione confrontata è quella misurata (`BATT_FS_VOLTSRC` 0)? ______ (atteso sì, `check_failsafe_types`).
- [ ] **Failsafe della radio.** Armati senza eliche, radiocomando spento: dopo ______ s (atteso `RC_FS_TIMEOUT` 1 s; finto 1 s), a terra, «Radio Failsafe - Disarming» e disarmo? ______ (atteso sì, `should_disarm_on_failsafe`). Da disarmati con la radio mai accesa dall'accensione: nessun failsafe? ______ (atteso sì, `set_throttle_and_failsafe`).
- [ ] **Riavvio della scheda.** Spegnere e riaccendere (al chiuso o all'aperto): la casa torna dopo ______ s e i mAh usati ripartono da 0? ______ (atteso: come dall'accensione, casa dopo fix + 10 s, mAh da 0; finto lo stesso, a freddo).

### 3.5 Collegamento perso, orologio

- [ ] **Wi-Fi spento 10 s da armato.** Orizzonte tolto, avviso «Collegamento perso da N s», ritorno pulito senza una seconda apertura della pagina; il tempo da armato è «—» al ritorno e torna quello di prima appena arriva l'orologio della scheda: dopo ______ s. Se resta «—» per il resto del volo, annotarlo con la latenza dell'ultimo campione prima della caduta (Stato dei sensori o pymavlink, ritardo di ATTITUDE): ______ (dice se la tolleranza di 1 s regge).
- [ ] **Deriva dell'orologio della scheda** contro quello del PC, dopo almeno un'ora di collegamento: `time_boot_ms` di ATTITUDE contro l'orologio del PC all'inizio e alla fine (pymavlink in WSL, oppure il registro della GCS): ______ ppm, più lenta / più veloce: ______ (il bordo alto della prova dell'orologio cresce a 200 ppm; oltre, dopo ore di collegamento un silenzio lascia il tempo a «—»).
- [ ] **Riavvio della scheda col Wi-Fi spento.** Senza eliche, armati, col Wi-Fi del PC spento: riavviare la scheda e riaccendere il Wi-Fi: il tempo da armato resta «—» e la traccia si spezza; annotare se la scheda è tornata armata o disarmata: ______.
- [ ] **Limite noto.** Col Wi-Fi spento disarmare e riarmare senza riavviare: al ritorno il tempo continua dal primo armamento (lo stesso avvio, l'orologio non vede il cambio). Annotare che cosa si vede: ______.

### 3.6 Il segno di `alt_error` (condizione del task 20)

G-Controller non lo mostra e non lo legge: nessun indice di obiettivo di quota esiste finché questo passo non è fatto. Si legge con pymavlink nell'ambiente WSL del progetto, eliche tolte.

- [ ] **Lettura.** (1) Scollegare G-Controller (la porta TCP 5760 della scheda accetta un solo client; se la scheda manda anche su UDP, la porta UDP in uso con G-Controller chiuso). (2) In WSL: `source ~/apvenv/bin/activate`, poi poche righe di Python scritte lì e non salvate nel repository: `mavutil.mavlink_connection("tcp:192.168.100.204:5760")`, `wait_heartbeat()`, la richiesta del messaggio 62 a 2 Hz (`MAV_CMD_SET_MESSAGE_INTERVAL`, 500 000 µs) e un ciclo che per ogni NAV_CONTROLLER_OUTPUT stampa `alt_error` e, dallo stesso giro, `relative_alt` di GLOBAL_POSITION_INT in metri. (3) Disarmato, in AltHold (il modo si cambia dal radiocomando o dal joypad): alzare a mano il drone di circa 1 m sopra la quota in cui è entrato in AltHold e annotare il segno di `alt_error`; poi abbassarlo sotto e annotare di nuovo. Se l'AltHold da disarmati non insegue una quota (`alt_error` fermo a 0), ripetere con il cambio della quota voluta dallo stick del gas, sempre senza eliche. (4) Poi ricollegare G-Controller.
  - Salendo sopra la quota voluta `alt_error` è ______ (positivo / negativo), scendendo sotto è ______; con 1 m di scarto il valore è circa ______ m; firmware letto nello Stato dei sensori: ______.

## 4. Sul campo, al primo volo utile

- [ ] **Il tema chiaro al sole.** Si legge? HUD, mappa e strumenti, con il sole in faccia e di lato: ______ (spec B6).
- [ ] **Traccia e casa.** Dopo il volo la traccia sulla mappa corrisponde a dove il drone è andato; casa è dov'è stato l'armamento; da disarmati l'etichetta dice «Disarmato: nessun volo in corso» e la traccia dell'ultimo volo resta.
- [ ] **Senza internet.** Il portatile sulla rete del drone e senza internet: la mappa mostra quello che la spec §8.3 promette, cioè le tessere guardate a casa nei giorni che il servizio concede (per Strade circa un giorno, e fino a sette giorni dopo se la rete manca), poi il quadrato vuoto con drone, casa e traccia al loro posto. Con Satellite predefinita la mappa **resta su Satellite** (con Esri e Strade tutte e due non in linea Strade non ha niente più da dare): le tessere satellitari del disco si vedono, in basso «Mappa non in linea», nessuna nota di ripiego. Annotare che cosa si vede: ______.
- [ ] **Se capita in volo:** un collegamento che cade e torna, un failsafe, un riavvio della scheda già armata: l'avviso giusto, nessun orizzonte fermo, nessuna seconda apertura della pagina. Annotare: ______.

## 5. Scelte provvisorie da confermare

Le risposte vanno nella spec, §12.2 A′ (e il passo si chiude con la loro prova se cambiano una regola):

| # | Scelta provvisoria | Confermata? |
|---|---|---|
| A3 | Niente pulsante «Scambia» fra HUD e mappa | |
| A5 | User-Agent `G-Controller/<versione>`, senza contatto | |
| A6 | ATTITUDE sempre a 20 Hz | |
| A7 | Percentuale della batteria nascosta se `BATT_CAPACITY` non è quello del profilo | |
| A9 | Il terzo strumento si chiama «Quota sopra casa» | |
| A10 | Binario stretto: solo le sei voci con l'icona | |
| A11 | Verdetto dell'EKF nella riga di stato, cinque casi | |
| A12 | L'avviso ambra sopra una pagina che trattiene all'armamento | |
| A13 | Avvisi per il dato che manca (righe 2b, 5b, 11b, 11c) e nessun tempo di grazia per le soglie della batteria | |
| A14 | La riga «Assetto non disponibile» rossa fra il primo heartbeat e il primo ATTITUDE | |
| — | La nota delle preferenze illeggibili sta nella fascia del volo, non in Messaggi | |
| — | Quando la mappa è troppo bassa: prima la barra di scala, poi il selettore dei livelli (la predefinita si cambia nelle Impostazioni), il pulsante «Apri Impostazioni» del motivo, il motivo della chiave che manca e l'etichetta di stato del servizio; mai la nota di Satellite sostituito da Strade, l'attribuzione, casa né l'ultima posizione | |

## 6. Addestramento nel simulatore

Il piano del volo, task 30 (spec §13). Prima al PC, poi al banco e sul campo: finché le misure del 6.2 non ci sono, un risultato dell'addestramento vale solo «nel simulatore».

### 6.1 Al PC con il joypad (`gc-app --sim`, oppure `--sim --sdl` con il joypad vero)

- [ ] **I sette esercizi**, ognuno fino al risultato: il modo richiesto, «In attesa del modo richiesto» finché la scheda finta non ci è, i punteggi che si formano, il risultato con «Ricomincia» ed «Esercizio successivo».
- [ ] **Le tre viste**: «Dal posto del pilota», «Inseguimento», «Dall'alto»; nel Giardino nessuna entra in un albero, in un palazzo o in un'auto.
- [ ] **I tre modi**: AltHold (di fabbrica), Stabilize e Loiter dal selettore «Modo».
- [ ] **«Ricomincia»** rimette il drone disarmato sulla piazzola; da armati è spento con «Disarma prima di ricominciare».
- [ ] **Un urto** (contro un paletto o un albero): «Urto: prova finita» e il punto segnato. **L'uscita dall'area**: «Fuori dall'area».
- [ ] **Il consiglio joypad** dice tasti e levette del proprio joypad, e non blocca niente.
- [ ] **La pagina senza simulatore** (UDP o TCP): c'è la mappa, mai la vista.
- [ ] **Il carico della CPU** con la vista aperta (un quadro ogni 16 ms): ______ %.

### 6.2 Al banco e sul campo, sul drone vero

Ogni costante «non verificata» del finto prende il valore misurato o resta sulla lista; una differenza grande blocca l'uso dell'addestramento per quel modo, e la vista lo dice.

| Che cosa | Nel finto | Misurato |
|---|---|---|
| Spinta di hover (`MOT_THST_HOVER` imparato) | 0,35 | |
| Risposta dell'assetto a un gradino di levetta (`ATT_FOLLOW_S`) | 0,06 s | |
| Resistenza dell'aria (`flight::drag_per_s`) | | |
| Salita e discesa a fondo corsa in AltHold, e tempo di distacco dal suolo | con `TKOFF_SLEW_TIME` 2 s stacca a circa 0,8 s | |
| Frenata in Loiter da 12,5 m/s: spazio, tempo, inclinazione | inclinazione circa 15-22° | |
| Ritardo joypad → eco in RC_CHANNELS (`FakeVehicle::set_link_delay`) | 0 | |
| Raggio d'urto del drone con le eliche (`DRONE_RADIUS_M`) | 0,35 m | |
| Soglia dello schianto (`CRASH_VZ_MPS`) | 3 m/s, sopra `PILOT_SPD_DN` 2,5 m/s | |
| Quanto si legge l'urto dalla telemetria (`CONTACT_SINK_M`) | 5 cm dentro il solido | |
| Il drone fermo sulla cima di un solido o dentro un solido dopo l'urto, nella vista 3D | | |

## Esito

| Gruppo | Esito | Note |
|---|---|---|
| 1 PC con `--sim` | | |
| 2 Mappe con internet | | |
| 3 Banco | | |
| 4 Campo | | |
| 5 Scelte provvisorie | | |
| 6 Addestramento | | |
