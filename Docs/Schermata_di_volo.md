# G-Controller: la schermata di volo

Data: 01/12/2026. Specifica della «Schermata di volo» chiesta dal proprietario il 30/11/2026 (`PRODUCT.md`, Capabilities and Constraints). Il piano di sviluppo è [Piano_Volo.md](Piano_Volo.md). Linea di partenza: la base corrente di G-Controller (master all'ultima versione unita).

Fonti interne: `PRODUCT.md`, `DESIGN.md` (Layout, Mappa, HUD stile PFD, Quadrante della quota, Griglia strumenti 4+4, Fascia degli avvisi del volo, Divisori trascinabili), `Docs/Analisi_G-Controller.md`, `Docs/Bozze/G-Controller_bozze.html` (schermata «Volo»), `Docs/Piano_Base_G-Controller.md` («Dopo la base»), il codice della base. Le fonti dei servizi di mappa sono al §8, con la data di lettura. Quello che resta da vedere sul PC, al banco e sul campo è in [Verifica_volo.md](Verifica_volo.md).

Parole usate qui: **fresco** = un valore il cui ultimo messaggio è arrivato da meno della soglia della schermata (§3.2); **scaduto** = tolto dal core perché il suo flusso tace (`streams::valid_for`); **«—»** = il valore non c'è.

---

## 1. Che cos'è

Una schermata che si legge in volo: a sinistra la mappa, a destra l'HUD con l'orizzonte artificiale e, sotto, otto strumenti in stile avionico. Manda al drone solo le azioni del riquadro «Azioni di volo» (Arma, Disarma, Decolla, Atterra e il modo), dietro i cancelli del joypad (§10). Tutto quello che mostra arriva da MAVLink o è calcolato da quei dati; quello che manca o è vecchio non si disegna come attuale.

Nelle bozze approvate la schermata è questa:

- una sola cornice con tre parti: la **mappa** grande a sinistra (quadrata quando lo spazio lo permette), l'**HUD** in 16:9 in alto a destra, la **griglia 4 + 4** degli strumenti sotto l'HUD;
- due **divisori trascinabili** di 14 px, con la maniglia di 4 × 56 px: uno verticale fra mappa e colonna destra, uno orizzontale fra HUD e strumenti; il doppio clic riporta la misura iniziale; le misure restano salvate;
- il **binario** si stringe a 64 px e mostra solo icone;
- l'HUD ha come sfondo il video della telecamera della scheda quando arriva (§5), altrimenti l'orizzonte artificiale a tutto campo; sopra, sempre, con la scala di beccheggio, l'arco di rollio, il nastro di rotta in alto, il nastro della velocità a sinistra e quello della quota a destra, la freccia verso casa in basso e l'etichetta del video;
- la mappa mostra il drone con la prua, la traccia, casa («H»), il nord, la barra di scala e l'etichetta «Casa 84 m · 212°»;
- gli otto strumenti sono, nell'ordine: **Orizzonte**, **Comando motori**, **Velocità al suolo**, **Quota sopra casa** (nella bozza «Quota»; il nome è la scelta provvisoria A9, §12); **Rotta**, **Variometro**, **Energia**, **Corrente** (decisione del proprietario, A1; Orizzonte e Corrente aggiunti il 09/12/2026, A1). Sotto ognuno, il nome e una riga che dice da dove arriva il dato.

Differenze volute rispetto alla bozza, ognuna spiegata dove serve: la voce nel gruppo «Scheda», sempre raggiungibile (§2.1), e la riga di stato in cima alla colonna della mappa (§2.6), chieste dal proprietario il 01/12/2026; niente pulsante «Scambia» (§2.4), soglie della batteria lette dalla scheda e non fisse (§6.6), linee di beccheggio tratteggiate sotto l'orizzonte (§11), finestrella del variometro sotto quella della quota (§5.3).

## 2. Dove sta, quando si apre da sola e come se ne esce

### 2.1 Dove sta: sempre raggiungibile
Una voce del binario, «Schermata di volo» (id `volo`, titolo breve «Volo», icona del quadricottero), nel gruppo «Scheda», subito dopo «Messaggi» (emendamento del proprietario, 01/12/2026: «a sinistra nel menu scheda metti sempre la voce volo»). La voce c'è sempre e si apre in ogni momento: collegati o no, armati o no, con la scheda armabile o no. Serve anche per guardare mappa, GPS e batteria prima di armare.

### 2.2 Si apre da sola all'armamento
Oltre che dalla voce del binario, la schermata si apre da sola quando la scheda passa da disarmata ad armata (task 11b del piano, dopo la sessione di volo del task 5). Vale anche se G-Controller si collega a un drone già armato (il primo heartbeat dice «armato»). Non è l'unico modo di vederla: l'armamento la porta in primo piano, non la rende disponibile.

- L'apertura avviene **una volta per armamento**. Se il pilota poi va su un'altra pagina, G-Controller non lo riporta indietro fino al prossimo armamento.
- Una pagina può chiedere di non essere lasciata (`Page::holds_on_arm`): nessuna pagina della base lo fa. Serve alla prova al banco del joypad, che arma il drone senza eliche restando sulla sua pagina.
- Sopra una pagina che trattiene compare l'avviso ambra con il lucchetto e «Chiudi»: «La scheda si è armata. Questa pagina resta aperta per non interrompere il lavoro in corso; la schermata di volo è nella voce «Schermata di volo» del menu a sinistra.» Si chiude con «Chiudi», lasciando la pagina, con un collegamento nuovo o con un'altra scheda; torna al prossimo armamento. Non è l'unico segno: la pastiglia «ARMATO» resta nella barra in alto. (Scelta provvisoria del coordinatore, da confermare dal proprietario, §12.2, A12.)
- Al disarmo la schermata **resta**: il pilota legge gli ultimi valori e la traccia dell'ultimo volo, che resta sulla mappa fino al prossimo armamento (§2.6). Lo stato «Disarmato» è nella barra in alto, come sempre.
- Un ritorno del collegamento dopo una perdita non conta come armamento: il core ricorda l'ultimo stato detto dalla scheda.
- Un armamento visto mentre il collegamento non è attivo non apre subito: la schermata si apre quando la scheda torna collegata e armata; se torna collegata e disarmata, l'armamento si scarta.
- Un armamento già finito (la scheda è di nuovo disarmata) quando G-Controller lo guarda non apre la schermata, anche se era un armamento vero: per esempio un volo intero fatto con la finestra ridotta a icona, quando l'interfaccia non gira. Al ritorno la barra dice «Disarmato» e la schermata resta raggiungibile dalla voce del binario. (Cambia una regola del proprietario: da segnalargli.)
- Una scheda che il core giudica un'altra (§2.5), o un collegamento nuovo, comincia una sessione nuova: se è armata, si apre la schermata, anche quando la scheda di prima era armata anch'essa.
- La stessa scheda che si riavvia e torna già armata resta nella sua sessione (§2.5: il riavvio chiude il tempo da armato e il tratto della traccia, non la sessione): l'armamento detto dall'heartbeat resta «armato», il conto non sale e la schermata non si riapre da sola. È voluto: un riavvio normale torna disarmato, e il riarmo dopo è un armamento visto, che la apre; e il ritorno della stessa scheda non deve riportare il pilota alla schermata ogni volta. Lo stato «ARMATO» resta comunque nella barra in alto. Da osservare se succede in volo (task 19 del piano).

### 2.3 Il binario
Con la schermata di volo aperta il binario è largo 64 px (transizione 0,2 s) e mostra: il marchio; le icone delle voci che ne hanno una, nell'ordine del binario largo (Panoramica, Stato dei sensori, Parametri, Messaggi, Schermata di volo, Impostazioni), ognuna con il nome nel tooltip, che si apre a destra del binario e mai sotto l'icona (coprirebbe la voce successiva). Tutti i tooltip passano da un solo meccanismo (`widgets::tip` e `widgets::rail_tip`, mostrato da `show_tips`): passando da una voce all'altra cambia testo e posto senza un quadro vuoto in mezzo, e lo stesso vale per il punto e il pulsante del collegamento; in fondo il punto dell'heartbeat (pieno a ogni battito da collegati, spento negli altri stati) e sotto il pulsante dello stato del collegamento, con un'icona per stato, tutte diverse, così lo stato si legge anche senza il colore (spunta collegato, mezzo cerchio in apertura, orologio in attesa del drone, triangolo perso, croce in errore, trattino scollegato), con stato, protocollo e indirizzo nel tooltip. Un clic sul pulsante apre accanto, in un riquadro sopra la pagina, lo stesso pannello di collegamento del binario largo: Collega e Scollega, protocollo e indirizzo, il motivo di un errore, l'avviso del collegamento, quello del firewall dopo 5 s di attesa su UDP e l'errore dell'indirizzo; un clic fuori lo chiude. Dalla schermata di volo ci si collega e scollega senza lasciarla. I nove pezzi della configurazione non sono elencati: si raggiungono uscendo dalla schermata (un clic su un'icona riporta il binario a 232 px). La versione resta nel titolo della finestra. Lo stato del collegamento a parole resta nel piè di pagina, che non cambia.

Mentre il binario si stringe si disegna subito il contenuto stretto; mentre si allarga, il contenuto largo si disegna solo ad allargamento finito: nessun testo resta tagliato a metà. Allo stesso modo, mentre il binario si stringe entrando nella schermata di volo, la cornice compare appena ci sta (§2.4); prima si disegna solo il fondo della pagina, senza la riga «Finestra troppo piccola…», che compare solo a binario fermo.

### 2.4 Disposizione
Margine della pagina 14 px. Dall'alto: la cornice; in fondo, la **fascia dei messaggi**, di misura fissa: 42 px di altezza (due righe di testo da 13 px e 5 px sopra e sotto) con 8 px sopra; nelle pagine alte più di 960 px la fascia ha una riga in più per ogni riga di testo di pagina in più, fino a sei (richiesta del proprietario del 09/12: nelle finestre grandi più messaggi interi): la misura dipende solo dall'altezza della pagina, mai dai messaggi, quindi un messaggio che compare non sposta niente, sempre presente, con o senza messaggi (decisione del 04/12, richiesta del proprietario: «l'apparizione dei messaggi fa muovere tutta la schermata»). Dice gli avvisi del veicolo (collegamento, assetto, EKF, batteria, GPS, testi della scheda: §7) e la nota delle preferenze illeggibili; senza niente da dire lo dice a parole: «Nessun avviso. I messaggi gravi della scheda compaiono qui per 30 s, poi stanno nella pagina Messaggi.». Più messaggi stanno in ordine di gravità (Emergenza, Failsafe, i testi della scheda per gravità 0-3 fra gli altri rossi, ambra, il grigio di «Nessun collegamento», la nota) e, a parità, nell'ordine del core (i testi della scheda dal più recente): il peggiore sta sempre in vista. Ognuno ha il testo intero, che va a capo dentro la fascia, con l'icona del tono (croce, triangolo, trattino, «i») e, per un messaggio della scheda, l'ora e la parola della gravità. Quelli che non entrano nelle due righe si contano a destra con l'icona del più grave fra loro, «+N altri · peggiore: <parola> · nomi» (nomi uguali raggruppati, «Messaggi ×2»; senza i nomi se non ci stanno; poi «+N · <parola>»); solo se neanche il più grave sta intero, con il contatore più corto, se ne taglia il testo con «…» tenendo l'ora e la parola della gravità: mai una frase generica al posto del messaggio. Il tooltip della fascia ha tutti i messaggi interi. Il fondo e il bordo hanno il tono del messaggio più grave, 10 % e 50 %, angoli 6 px. **La fascia d'allarme del joypad, nel guscio, non è fissa**: porta i comandi d'emergenza e quando compare o cresce accorcia l'area della pagina, che si ridispone; è l'unico elemento che ancora la muove, e riservarle un posto fisso è una scelta del proprietario (la prova `the_band_bounds_leave_the_flight_frame` fissa il comportamento di oggi: la fascia non esce mai da `app::band_bounds`).

In cima alla colonna della mappa, sopra la mappa e 14 px prima di lei, la **riga di stato** (§2.6); la colonna destra (HUD, strumenti e, in fondo, il riquadro fisso «Azioni di volo» dei task 32 e 36, 8 px sotto gli strumenti e largo come loro) prende tutta l'altezza della cornice. HUD e strumenti seguono le misure qui sotto nella colonna meno il riquadro e i suoi 8 px. Gli strumenti prendono solo l'altezza dei loro quadranti, larghi quanto la cella di 14 px lasciava, senza vuoto, e l'HUD tutto il resto, anche oltre il 16:9, mai sotto 140 px (task 36; dal 09/12, richiesta del proprietario, lo spazio che avanza va all'HUD e non più alle celle): a 1360 × 860 senza simulatore i quadranti sono 113 (vedi sotto); se l'utente ha mosso il divisore vale la sua misura, ma il divisore non scende oltre il punto in cui gli strumenti avrebbero vuoto.

| Parte | Misura iniziale | Limiti |
|---|---|---|
| Mappa (larghezza) | min(altezza della cornice, larghezza − 554) | da 240 a larghezza − 554 px |
| HUD (altezza) | 9/16 della larghezza della colonna destra | da 140 a max(140, altezza − 314) px |
| Strumenti | quello che resta sotto l'HUD | almeno 216 px |

La colonna destra è larga almeno 540 px. La cornice ha bisogno di almeno 794 × 370 px (240 + 14 + 540 in larghezza; HUD minimo 140 + 14 + strumenti minimi 216 in altezza: più in basso la forma compatta degli strumenti non sta intera, con la fonte di ogni valore, e la colonna della mappa, stretta fino a 240 px, non tiene la riga di stato e la mappa senza che un testo tocchi l'altro; la spazzata dell'altezza della pagina, da 168 px in su a passi di 1 px, lo prova). Se l'area è più piccola nessuna parte si disegna rimpicciolita: al posto della cornice la riga «Finestra troppo piccola…» del §7 (mentre il binario si stringe, solo il fondo: §2.3). Fra le parti ci sono i due divisori trascinabili, nelle fasce di 14 px (`DESIGN.md`, Divisori trascinabili). Le misure trascinate si salvano per utente, come proporzioni della cornice, in un file della schermata di volo con lo zoom e il livello della mappa; non si salva nessuna coordinata. Un trascinamento si ferma ai limiti della tabella: non porta mai alla riga «Finestra troppo piccola…».

Alla finestra minima (1000 × 640, binario stretto) l'area della pagina è 908 × 526, di cui 50 per la fascia dei messaggi, e la cornice è 908 × 476 (474 il minimo: 2 px di margine, provati a ogni scala da `the_frame_keeps_its_474_px_at_every_scale`): mappa 354, HUD 540 × 142, strumenti compatti 540 × 216 e il riquadro delle azioni 540 × 96 con il menu «Modo» (la riga dei modi non ci sta più; con o senza simulatore). Gli strumenti stanno a 8 px fra loro e dal riquadro (task 36): senza una misura dell'utente i quadranti vogliono il lato che la larghezza delle celle lasciava con 14 px fra loro (la regola della 0.2.8), gli strumenti l'altezza che quei quadranti chiedono, e l'HUD tutto il resto, anche oltre il 16:9, mai sotto 140; se lì i quadranti non ci stanno, la forma compatta a 216 e il resto all'HUD. Il trascinamento dell'HUD ha gli stessi limiti della misura di partenza: in giù si ferma dove gli strumenti avrebbero più di quanto vogliono. A 1360 × 860 (area 746, cornice 696), con la griglia 4 + 4 (09/12/2026): senza simulatore quadranti 113 (quanto la larghezza delle celle li lascia), HUD 178, strumenti 364, riquadro 132; con il simulatore quadranti 101,5, HUD 140, strumenti 341, riquadro 193 con la riga dei modi e la parte del simulatore (con la 3 + 3 erano 146 e 133,5, e col simulatore la riga dei modi diventava il menu). Dove i quadranti passerebbero alla forma compatta la riga dei modi del riquadro diventa il menu «Modo» (`first_form`: la prima forma del riquadro con cui gli strumenti hanno i quadranti, con o senza simulatore; il selettore resta raggiungibile con il menu «Modo», un gesto in più, e «Atterra» e «Disarma» non si muovono; prova `the_mode_selector_stays_reachable_while_the_dials_are_kept`). La fascia dei messaggi prende sempre 50 px in fondo, con o senza messaggi, e quindi non toglie niente al comparire di uno; il suo costo è quello appena detto. **Che cosa cede** quando lo spazio non basta, nell'ordine: il vuoto fra gli strumenti, poi l'HUD fino a 140 px; poi nel riquadro la riga dei modi diventa il menu «Modo» e, se così i quadranti restano, si tiene il menu (`first_form`); poi i quadranti; poi la parte del simulatore sparisce; per ultimo l'intero riquadro, solo quando la cornice è al suo minimo (la fascia d'allarme del joypad su una finestra bassa, che ha i suoi comandi d'emergenza). La parte del drone del riquadro non cede mai a pezzi (`DESIGN.md`, «Azioni di volo»). La fascia d'allarme del joypad, su questa pagina, si restringe per lasciarle la cornice più bassa con i margini e la fascia dei messaggi (`volo::min_page_height`, `app::band_bounds`) e, come detto, ridispone la pagina quando compare; se la sua prima fascia e i comandi d'emergenza da soli non ci stanno, o la finestra è troppo piccola, la cornice non si disegna e c'è la riga «Finestra troppo piccola…», a parole. Le prove coprono tutte le altezze, la spazzata della fascia ogni scala alle due finestre e l'invarianza della disposizione al comparire dei messaggi (`the_layout_does_not_move_with_the_messages`).

**«Scambia» non si costruisce.** La bozza aveva un pulsante che scambia HUD e mappa. Con l'HUD nel riquadro grande, alla finestra minima, i suoi elementi non hanno una disposizione dimostrabile senza sovrapposizioni; si è preferito tenere HUD e mappa al loro posto. È una scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario (§12.2, A3).

### 2.5 Collegamento perso mentre è aperta
La schermata resta aperta. Non si torna a un'altra pagina e non si chiude niente.

- La fascia dei messaggi dice «Collegamento perso da N s: nessun dato dal drone. I valori scaduti sono segnati con —.»; quando non si sa da quanto (la riapertura del TCP azzera l'età dell'heartbeat) «Collegamento perso: nessun dato dal drone. I valori scaduti sono segnati con —.». Un collegamento che non si apre affatto, anche il primo TCP che non risponde, è la riga 2b, «Collegamento non riuscito: nessun dato dal drone.» (§7).
- Da perso, non riuscito, chiuso o in apertura i valori sono «—» subito, senza aspettare la loro scadenza (§3.2): `flight_data` non porta dati dal vivo; l'orizzonte è tolto, i nastri, gli strumenti e il verdetto dell'EKF dicono «—», e la fascia dice solo il collegamento e i messaggi della scheda.
- Restano due cose. L'ultima posizione nota: sulla mappa il drone diventa «ultima posizione nota», simbolo vuoto tratteggiato in testo 2, con l'etichetta «Ultima posizione nota · HH:MM:SS (da N s)»; la traccia resta. È l'unico valore vecchio che si mostra con la sua età: serve a ritrovare il drone. E la casa, un punto fissato e non una misura, che non ha età: c'è finché il core la tiene, cioè sparisce quando scade HOME_POSITION (24 s) o alla prima riapertura del TCP.
- Al ritorno senza una riapertura (UDP, o TCP rimasto aperto) la schermata torna dal vivo appena arriva l'heartbeat: finché non arriva il loro messaggio nuovo, i valori mostrati sono quelli ancora dentro la loro scadenza (§3.2: assetto 1 s, posizione 2 s, gli altri quella del core), mai uno scaduto. Dopo una riapertura del TCP il veicolo riparte vuoto e ogni valore aspetta il suo messaggio.
- Al ritorno della stessa scheda traccia e tempo da armato continuano; la traccia con un tratto nuovo (§9.3), il tempo appena l'orologio della scheda (`time_boot_ms`) prova che l'avvio è lo stesso, dopo ogni silenzio e ogni riapertura del collegamento: fino ad allora è «—». Se la scheda si è riavviata, il tempo da armato torna «—», casa si dimentica e la traccia resta in vista ma non continua; un riavvio dentro un silenzio lo dice l'orologio della scheda al ritorno. Se la scheda è un'altra, non resta niente, da quando lo dice il suo heartbeat o il suo UID: dopo un silenzio, una scheda con lo stesso SYSID entra nella sessione di prima fino all'arrivo dell'UID. Limiti: un disarmo e un riarmo dentro un silenzio, senza riavvio, non si vedono, e al ritorno il tempo continua dal primo armamento (verifica al banco, task 19 del piano); `time_boot_ms` gira dopo 49,7 giorni di accensione, e un giro durante un silenzio dà «—», come un orologio della scheda che si allontana da quello del PC più di 200 milionesimi (dopo ore di collegamento; la deriva vera si misura al banco).

### 2.6 Sempre lo stato del mezzo, armabile o no
Il proprietario, 01/12/2026: «indipendentemente che sia armabile o no quella schermata la voglio vedere sempre, con lo stato del mezzo al momento in cui ci entro».

- **Nessuna parte aspetta l'armamento.** Ogni parte della pagina mostra lo stato dal vivo del mezzo ogni volta che il collegamento lo porta: disarmato, non armabile, al banco o in volo, allo stesso modo. Assetto sull'orizzonte, prua, quota, velocità, batteria, GPS e satelliti, EKF, modo, armamento, messaggi, posizione sulla mappa, gli otto strumenti. Niente si nasconde perché i controlli prima dell'armamento non passano (i loro motivi si mostrano).
- **Lo stato al momento in cui si entra.** Aprire la pagina mostra subito quello che il core tiene già: la pagina legge lo stesso stato condiviso delle altre, senza riscaldamento e senza «in attesa dell'armamento». I valori che non ci sono o che sono scaduti sono «—» con le regole del §3.2; senza collegamento la pagina si apre lo stesso, dice «Non collegato» e ogni valore è «—».
- Quello che per natura esiste solo da armati ha, da disarmati, il suo stato detto a parole, mai un riquadro nascosto: il tempo da armato è «Disarmato: nessun volo in corso». **La traccia, una regola sola** (precisazione del coordinatore, 01/12/2026): prima del primo armamento della sessione nessuna traccia; dopo il disarmo resta quella dell'ultimo volo, intera, fino al prossimo armamento, che ne comincia una nuova; da disarmati l'etichetta della mappa dice sempre «Disarmato: nessun volo in corso», con la traccia o senza (§9.3).
- **La riga di stato.** In cima alla colonna della mappa, una riga con i valori che il core pubblica già per il guscio, ognuno con l'icona e la parola: lo stato del collegamento (l'icona dello stato, la stessa del binario stretto (§2.3), e la parola del piè di pagina: «Non collegato», «Collegato», «Collegamento perso»…), «Modo N», l'armamento (lucchetto e «Armato» in rosso o «Disarmato»; trattino e «Armamento —» finché l'heartbeat non dice il tipo del veicolo), la tensione («12,34 V»), il GPS («GPS 3D · 12 sat») e lo stato dell'EKF («EKF ok», §3.3). I primi cinque sono gli stessi valori delle pill della barra in alto; tutti si leggono solo da collegati: perso, scollegato o in attesa sono tutti «—». Quando la riga non ci sta nella larghezza della mappa va a capo a valori interi.

### 2.7 Che cosa mostra la pagina, parte per parte
La pagina è cresciuta una parte alla volta (piano, task 11a, 12, 13, 15 e 16), ogni parte unita in master appena rivista, e oggi tutte e tre le parti della cornice sono vere: la mappa (§9), l'HUD (§5) e gli otto strumenti (§6), con la riga di stato (§2.6), la fascia dei messaggi (§7) e i due divisori (§2.4). Nessuna parte mostra più un riquadro «In sviluppo», né un valore di prova, né un disegno finto: dove un dato non c'è si legge «—» o la parola che dice perché. La prova `no_in_development_panel_is_left` lo controlla in ogni stato della pagina, e le prove disegnate (le due finestre, i due temi, le scale 1, 1,25, 1,5 e 2) controllano che nessun testo sia tagliato o sovrapposto.

---

## 3. I dati

### 3.1 Messaggi e campi

| Dato a schermo | Messaggio · campo | Unità a schermo | Senza dato |
|---|---|---|---|
| Rollio, beccheggio | ATTITUDE · `roll`, `pitch` | ° | orizzonte tolto (§5.1) |
| Prua | ATTITUDE · `yaw`, portato a 0-360 | ° | «—» |
| Posizione | GLOBAL_POSITION_INT · `lat`, `lon` | (solo sulla mappa) | §9.4 |
| Velocità al suolo | GLOBAL_POSITION_INT · √(`vx`² + `vy`²) | m/s (e km/h nello strumento) | «—» |
| Quota sopra casa | GLOBAL_POSITION_INT · `relative_alt` | m | «—» |
| Velocità verticale | GLOBAL_POSITION_INT · −`vz` (positiva in salita) | m/s | «—» |
| Obiettivo di quota | quota + NAV_CONTROLLER_OUTPUT · `alt_error`, solo nei modi con controllo di quota, **solo dopo la verifica al banco del segno** (§3.4) | m | non esiste finché il segno non è verificato |
| Casa | HOME_POSITION · `latitude`, `longitude` | (mappa) | niente «H», niente freccia |
| Distanza e direzione di casa | calcolo fra posizione e casa | m, ° | «—» |
| Stato dell'EKF | EKF_STATUS_REPORT · `flags` e le varianze | numero puro | §3.3 |
| Modo | HEARTBEAT · `custom_mode` (nomi di ArduCopter, come nella barra in alto) | | «—» |
| Armato | HEARTBEAT · `base_mode` | | «—» |
| Failsafe | HEARTBEAT · `system_status` (5 = CRITICAL, 6 = EMERGENCY) | | nessun avviso |
| Tempo da armato | calcolo: da quando G-Controller ha visto passare la scheda da disarmata ad armata, nello stesso avvio della scheda | m:ss | da disarmati «Disarmato: nessun volo in corso»; armato senza il passaggio visto (già armato al collegamento, dopo un riavvio, dopo un silenzio finché l'orologio della scheda non prova lo stesso avvio) «—»; un disarmo e un riarmo dentro un silenzio non si vedono (§2.5) |
| Tensione | BATTERY_STATUS batteria 0 (ripiego SYS_STATUS solo con il bit `BATTERY` presente e abilitato, cioè un monitor configurato: `GCS::update_sensor_status_flags` di master lo mette sempre fra i presenti e fra gli abilitati solo con un monitor; senza, SYS_STATUS porta 0 mV, che non è una misura). Con il bit, anche 0 V è una lettura (un pacco staccato con la scheda alimentata da USB). Limite noto: con solo `BATT2_MONITOR` configurato il bit è abilitato, l'istanza 0 manda 0 V e si vede «0,00 V»; con la configurazione della scheda (`BATT_MONITOR` 4, `BATT2_MONITOR` 0) non succede | V | «—» |
| Corrente | BATTERY_STATUS · `current_battery` (−1 = non nota) | A | «—» |
| Carica usata | BATTERY_STATUS · `current_consumed` (−1 = non nota) | mAh | «—» |
| Carica rimasta | BATTERY_STATUS · `battery_remaining` (−1 = non nota), con la regola del §6.6 | % | «—» |
| Fix e satelliti | GPS_RAW_INT (come oggi) | | «—» |
| Pacchetti persi | `LinkStats::loss_percent` (calcolo sui numeri di sequenza) | % | «—» |
| Comando ai motori | SERVO_OUTPUT_RAW · `servo1_raw`…`servo4_raw` | µs | «—» |
| Salute di ricevitore RC e batteria | SYS_STATUS · bit `RC_RECEIVER` e `BATTERY` | | nessun avviso |
| Messaggi della scheda | STATUSTEXT (come oggi) | | |
| Soglie | parametri letti dalla scheda: `BATT_LOW_VOLT`, `BATT_CRT_VOLT`, `BATT_CAPACITY`, `FS_EKF_THRESH`, `LOIT_SPEED_MS`, `MOT_PWM_MIN`, `MOT_PWM_MAX` | | la soglia non si disegna |

A bordo non ci sono tubo di Pitot, sensore di distanza né flusso ottico (`PRODUCT.md`, principio 6): niente velocità rispetto all'aria, niente quota dal suolo misurata. La quota sul livello del mare (`alt`) non si mostra. Non c'è un indicatore di scivolata: per un multicottero nessun messaggio lo porta.

I parametri valgono solo dopo una lettura finita (completa, o incompleta con il totale noto), come per i controlli dei pezzi: durante una rilettura le soglie non si disegnano. In una lettura incompleta una soglia che manca può essere fra gli indici mai arrivati: le soglie della batteria contano come lette solo se `BATT_LOW_VOLT` e `BATT_CRT_VOLT` sono arrivati, o se `BATT_MONITOR` è arrivato a 0 (senza monitor i `BATT_*` non ci sono davvero); altrimenti sono «non lette» (riga 11b del §7), mai «spente».

### 3.2 Freschezza
Il core toglie un valore quando il suo flusso tace per dodici periodi, mai meno di 3 s. Per una schermata che si guarda in volo è troppo per l'assetto e la posizione, quindi la schermata ha due soglie sue, più strette (**scelte del programma**, scritte in `DESIGN.md`):

| Dato | Fresco fino a | Poi |
|---|---|---|
| Assetto e prua (ATTITUDE) | 1,0 s dall'ultimo campione | orizzonte tolto, prua «—», avviso con l'età |
| Posizione, velocità, quota, velocità verticale (GLOBAL_POSITION_INT) | 2,0 s | valori «—»; sulla mappa «ultima posizione nota» |
| Tutti gli altri | la scadenza del core | «—» |

Le soglie tengono conto del rallentamento durante la lettura dei parametri (ArduPilot allunga di 4 volte gli intervalli: ATTITUDE a 20 Hz arriva ogni 0,2 s, GLOBAL_POSITION_INT a 5 Hz ogni 0,8 s).

### 3.3 Che cosa garantisce l'EKF
ArduCopter manda GLOBAL_POSITION_INT anche quando non ha una posizione, e i numeri non lo dicono: prima che l'EKF abbia un'origine latitudine e longitudine valgono zero; dopo una perdita del GPS restano la stima dell'EKF e poi l'ultima posizione nota, diverse da zero e uguali a un dato vero; senza velocità valida le velocità valgono zero (ArduPilot master, `send_global_position_int`, `NavEKF3_core::getLLH`). Per questo posizione, velocità e quote si mostrano solo se l'ultimo EKF_STATUS_REPORT, non scaduto, accende il bit giusto; il controllo di (0, 0) è solo in più:

| Dato | Bit di `flags` richiesto |
|---|---|
| Posizione (mappa, casa, traccia) | `EKF_POS_HORIZ_ABS` (16), e latitudine e longitudine non entrambe zero |
| Velocità al suolo | `EKF_VELOCITY_HORIZ` (2) |
| Quota | `EKF_POS_VERT_ABS` (32) |
| Velocità verticale | `EKF_VELOCITY_VERT` (4) |

Senza un EKF_STATUS_REPORT valido i quattro dati sono «—» e la fascia dice «Stato dell'EKF non ricevuto: posizione, velocità e quota non mostrate.»

Il verdetto dell'EKF usa la soglia della scheda, `FS_EKF_THRESH`: «Ok» se tutte e quattro le varianze (velocità, posizione orizzontale, posizione verticale, bussola) sono sotto la soglia; «Oltre la soglia» se almeno una la raggiunge, con il nome e il valore della peggiore. Senza il parametro letto (durante ogni scaricamento dei parametri, quindi anche dopo ogni riavvio della scheda), o con `FS_EKF_THRESH` non finito, a 0 o sotto, si mostra il numero più alto senza verdetto (mai un «Ok»). Una varianza non finita (NaN, infinita) non è un valore non noto e non è un numero: è un **guasto del filtro**, con la soglia o senza; si mostra come tale, rosso con la croce e il testo «Guasto del filtro EKF: varianza <nome> non valida.» (riga 7 del §7), mai come «NaN», «inf», un numero o «—» (che vuol dire «non noto»).

Il verdetto ha un posto fisso: il valore «EKF» della riga di stato (§2.6; **scelta provvisoria del coordinatore**, A11 del §12.2). Cinque casi, ognuno con la sua icona e la sua parola, mai il colore da solo:

| Caso | Icona, tono | Testo |
|---|---|---|
| Nessun EKF_STATUS_REPORT valido, scaduto, o non collegati | trattino, grigio | «EKF —» |
| Soglia valida, tutte e quattro sotto | spunta, tono ok | «EKF ok» |
| Soglia non letta o non valida | triangolo, ambra | «EKF N,NN senza soglia» (la varianza più alta) |
| Una varianza raggiunge la soglia | croce, rosso | «EKF oltre la soglia: <nome> N,NN» |
| Una varianza non finita | croce, rosso | «EKF guasto: <nome> non valida» |

Gli ultimi due danno anche la riga 7 della fascia (§7); «Ok» e il numero senza verdetto si vedono solo qui. Il bit `EKF_GPS_GLITCHING` (32768) dà un avviso suo.

### 3.4 Obiettivo di quota
ArduCopter manda `alt_error` in ogni modo, anche dove non insegue una quota. L'indice magenta dell'obiettivo si mostra solo nei modi 2 AltHold, 3 Auto, 4 Guided, 5 Loiter, 6 RTL, 7 Circle, 16 PosHold, 17 Brake e 21 SmartRTL, e solo per un veicolo di ArduCopter. In Land (9) no: lì la scheda insegue una velocità di discesa. Da confermare al banco (§12, B2).

**Prima della verifica al banco l'obiettivo non esiste.** Sul firmware master di ArduPilot (la scheda ha ArduCopter V4.8.0-dev) `alt_error` si manda con il segno meno rispetto alla 4.7: con il segno sbagliato l'indice starebbe dalla parte opposta, un dato falso. Finché la verifica al banco non ha stabilito il segno sulla scheda (in AltHold, salendo e scendendo: piano, task 19), nessuna parte della pagina calcola o disegna l'obiettivo: niente indice sul nastro né nel quadrante, niente «obiettivo N m», e nemmeno un «—» al suo posto; il quadrante della quota è sempre a scala automatica. L'obiettivo arriva con il task 20 del piano, con il segno verificato.

### 3.5 Flussi chiesti alla scheda e costo
Prima della schermata di volo `streams.rs` chiedeva dieci messaggi. La schermata di volo ne aggiunge quattro (tre fino al task 20, che aggiunge NAV_CONTROLLER_OUTPUT) e raddoppia ATTITUDE. Le frequenze restano fisse per tutta la sessione (non cambiano aprendo la pagina): la traccia e l'armamento si seguono anche da un'altra pagina.

| Messaggio | Prima del volo | Con il volo | Byte al massimo | Byte/s in più |
|---|---|---|---|---|
| ATTITUDE (30) | 10 Hz | **20 Hz** | 40 | +400 |
| GLOBAL_POSITION_INT (33) | — | **5 Hz** | 40 | +200 |
| NAV_CONTROLLER_OUTPUT (62) | — | **2 Hz** (solo dal task 20 del piano, con l'obiettivo di quota, §3.4) | 38 | +76 |
| EKF_STATUS_REPORT (193) | — | **2 Hz** | 38 | +76 |
| HOME_POSITION (242) | — | **0,5 Hz** | 72 | +36 |

«Byte al massimo» è il messaggio MAVLink 2 senza firma: 12 byte di involucro più il carico intero; gli zeri in coda si troncano, quindi il vero è minore. Prima del volo la scheda mandava circa 85 messaggi e 3,7 kB al secondo; con il volo circa 105 messaggi e 4,5 kB al secondo (36 kbit/s): su Wi-Fi è trascurabile. La voce HOME_POSITION a 0,5 Hz è la stessa del piano del joypad (task 9).

VFR_HUD non serve: velocità, quota e salita vengono tutte da GLOBAL_POSITION_INT, che porta anche la posizione.

## 4. Movimento fluido senza inventare dati

ATTITUDE arriva a 20 Hz; lo schermo si ridisegna fino a 60 volte al secondo. Fra un campione e l'altro la grafica dell'assetto **scorre fra gli ultimi due campioni veri**, mai oltre l'ultimo:

- quando arriva il campione nuovo B, la grafica è sul precedente A; nel tempo che sulla scheda è passato fra A e B (`time_boot_ms`), la grafica va da A a B in linea retta (la prua e il rollio per la via più corta, così un mezzo capovolto non passa mai per il dritto) e lì si ferma;
- quindi **il disegno è in ritardo di un campione** (50 ms a 20 Hz, 200 ms durante la lettura dei parametri) e non anticipa mai: nessuna estrapolazione;
- se fra A e B sono passati più di 250 ms sulla scheda, o il tempo è tornato indietro (riavvio), o A ha un angolo non finito, o rollio o prua cambiano di più di 90° fra A e B (oltre, il verso della rotazione non è più certo: a 20 Hz vorrebbe dire più di 1800 °/s, quindi è il salto degli angoli a beccheggio ±90° o un mezzo giro esatto; con campioni a 200-250 ms, 360-450 °/s, può essere una rotazione vera; il salto alla verticale è da verificare al banco, §12 B7), non si interpola: si mostra B; un B con un angolo non finito non è un assetto (nessun orizzonte);
- dopo 1,0 s senza campioni l'orizzonte si toglie (§3.2).

**I numeri non si interpolano mai**: le finestrelle (prua, velocità, quota, variometro) e gli strumenti mostrano sempre l'ultimo campione vero. Posizione, nastri e lancette si muovono a scatti di 5 Hz, come i dati.

Ridisegno: 16 ms mentre la schermata è a schermo e il collegamento è attivo; altrimenti il passo del guscio (100 ms). Il lavoro di rete, di disco e di decodifica delle mappe non sta mai nel thread dell'interfaccia (§9.7).

## 5. L'HUD

L'HUD si disegna in due strati, e solo il primo cambia con il video:

1. **Fondo**: il **video della telecamera** della scheda quando è vivo, cioè quando l'ultimo fotogramma è arrivato da meno di 0,5 s (`crates/gc-app/src/video.rs`). Sulla scheda `seacontroller-video.service` (repo del firmware, `hwdef/SeaController`) serve H.264 1280×720 a 30 fotogrammi al secondo sulla porta TCP 5600; G-Controller si collega all'IP da cui parla la scheda collegata (in TCP quello dell'indirizzo, in UDP quello della scheda seguita), solo mentre la scheda è collegata e la schermata di volo è a schermo, e mai con il simulatore; decodifica con OpenH264 e tiene solo l'ultimo fotogramma. Il video riempie l'HUD senza deformarsi (si taglia, centrato, quello che avanza) e ha sopra un velo nero al 31 %, perché i simboli restino leggibili su un cielo chiaro. Senza video vivo: l'orizzonte (cielo `*-sky`, terra `*-ground`) oppure, senza assetto fresco, il pieno `*-video`. Mai un fotogramma fermo come se fosse vivo.
2. **Simboli**: tutto il resto, in inchiostro `hud-ink` con il contorno `hud-halo` (testi) e le bande `hud-band` e `hud-readout`. Non dipende dal tema né dal fondo.

La geometria dei simboli non usa niente del fondo: è la stessa sopra il video (realtà aumentata) e sopra cielo e terra. La linea dell'orizzonte sopra il video segue l'assetto dell'EKF, non è allineata otticamente con l'orizzonte vero dell'immagine.

### 5.1 Orizzonte, beccheggio, rollio
- Linea dell'orizzonte: 2 px `hud-ink`, a tutta larghezza, ruotata di −rollio e spostata di beccheggio × (altezza / 50) px.
- Scala di beccheggio: una linea ogni 5° da −30° a +30° (non a 0°), numeri ogni 10° ai due capi; sopra l'orizzonte linee piene, **sotto tratteggiate** (6/5); ritagliata in una finestra del 40 × 68 % al centro. La scala non passa mai sopra l'arco di rollio, le sue tacche, l'indice o il simbolo dell'aereo: resta a 8 px da loro (dentro l'arco, sotto l'indice ai capi, fuori dall'aereo); dove non c'è posto una linea si interrompe e un numero si omette (piano, task 7, `ladder_clip`).
- Simbolo dell'aereo fisso al centro, 3,5 px, con il punto centrale: ali larghe 96 px, da 4 px sopra il centro a 12 sotto.
- Arco di rollio da −60° a +60° con tacche a 0, ±10, ±20, ±30, ±45, ±60 e l'indice triangolare (alto 10 px verso il centro) che ruota con il rollio e si ferma ai capi dell'arco quando il rollio va oltre ±60°. Raggio min(0,36 × altezza, altezza / 2 − 62) px, e in più tale che l'arco con le sue tacche resti a 8 px almeno dai nastri, dalle loro etichette e dagli angoli (HUD alto e stretto; piano, task 7).
- Assetto non fresco: fondo `*-video`, niente linea, scala, arco di rollio con le sue tacche e indice; al centro l'icona di avviso e «Assetto non aggiornato da N,N s»; senza nessun campione «Assetto non disponibile». **Mai un orizzonte fermo.**

### 5.2 Rotta
In alto al centro la finestrella 62 × 26 con la prua a tre cifre («033°»). Dietro, il nastro: 70° visibili, una tacca ogni 5°, una scritta ogni 30° (N, E, S, O e i numeri), largo min(560, 0,36 × larghezza). L'indice magenta di casa compare sul nastro quando casa è entro ±35° dalla prua. La prua è quella stimata dall'EKF, non la rotta sul terreno.

### 5.3 Nastri
- A sinistra la velocità al suolo, a destra la quota: nastri larghi 64 px e alti metà dell'HUD, una tacca per unità, numeri ogni 5; al centro la finestrella 64 × 32 con il valore a un decimale.
- Sotto la finestrella della quota, quella del variometro (64 × 20), con il segno; a destra del nastro la barra del variometro, piena a ±3 m/s.
- Sul nastro della quota l'indice magenta dell'obiettivo, solo dopo la verifica del segno (§3.4).
- Sopra i nastri le etichette: «VEL. SUOLO m/s» (allineata al bordo sinistro dell'HUD) e «QUOTA m · VARIO m/s» (al bordo destro).
- La velocità al suolo non scende sotto zero; la quota può essere negativa (sotto casa) e il nastro la segue.

### 5.4 Angoli, casa, etichetta
- **Angoli**: in alto a sinistra il modo (18 px) con la pastiglia dell'armamento (lucchetto e «ARMATO» su rosso, oppure «DISARMATO» in inchiostro) e, sotto, «m:ss da armato» (da disarmati «Disarmato: nessun volo in corso», §2.6); in alto a destra «GPS <fix> · N sat», «pacchetti persi N,N %», «NN,NNV·NN,NA·NN%» (unità attaccate, per stare con icona e parola nell'angolo). La riga della batteria è in ambra con il triangolo e «BASSA» sotto `BATT_LOW_VOLT` e in rosso con la croce e «CRITICA» sotto `BATT_CRT_VOLT`.
- **Casa**: in basso al centro la freccia magenta che punta verso casa rispetto alla prua e «Casa N m».
- **Etichetta** in basso a sinistra: icona della telecamera e lo stato del video: «Video della telecamera» (vivo), «Video fermo · orizzonte artificiale» (ultimo fotogramma vecchio), «Video non collegato · orizzonte artificiale» (nessun video).

### 5.5 Che cosa si mostra a ogni misura
La colonna destra è larga almeno 540 px; l'altezza va da 140 px in su. Sotto 540 × 140 l'HUD non si dispone (non succede: con un'area più piccola di 794 × 370 la cornice intera non c'è, §2.4). Un elemento che non ci sta si toglie intero, per regola:

| Elemento | Si mostra se |
|---|---|
| Fondo, linea dell'orizzonte, scala di beccheggio, simbolo dell'aereo, nastri con le finestrelle e le etichette, finestrella della prua | sempre |
| Nastro di rotta, arco di rollio (questo solo con l'assetto fresco) | altezza ≥ 196 |
| Etichetta del video | altezza ≥ 260 |
| Freccia e distanza di casa | altezza ≥ 300, con posizione e casa note |
| Angoli | larghezza ≥ 760 e altezza ≥ 400 |

Niente di quello che si toglie va perso: modo, armamento, batteria e GPS sono sempre nella barra in alto; i pacchetti persi nel piè di pagina; casa nell'etichetta della mappa; percentuale e mAh nello strumento Energia, la corrente nello strumento Corrente. Il tempo da armato sta solo negli angoli: con gli angoli tolti lo mostra l'etichetta della mappa (§9.3).

## 6. Gli otto strumenti

Griglia 4 + 4 con 8 px fra i riquadri (task 36: gli strumenti più vicini). L'Orizzonte resta visibile qui anche quando lo sfondo dell'HUD è il video della telecamera. Ogni riquadro è un pannello con il quadrante (fondo `*-inset`, cornice 3 px `*-line-strong`, lancetta 3 px in testo), sotto il **nome** in etichetta e una riga in testo 3 che dice la **fonte**. Senza dato il quadrante resta con le sue tacche, **senza lancetta**, e il valore è «—».

Quando il quadrante verrebbe più piccolo di 84 px (succede alla finestra minima) lo strumento passa alla **forma compatta**: nome, valore, seconda riga, fonte, senza quadrante. Vale per tutti e otto insieme.

| # | Nome | Dato | Scala | Che cosa mostra | Riga della fonte |
|---|---|---|---|---|---|
| 1 | Orizzonte | assetto (§3.1), solo fresco (§3.2) | sfera ±30° dal centro al bordo; rollio con tacche fisse a 10, 20, 30, 45, 60° per parte | la sfera cielo/terra (colori dello sfondo dell'HUD) che ruota col rollio e trasla col beccheggio, linea dell'orizzonte, linee a ±10° e ±20°, indice del rollio che punta il cielo, indice fisso dello zero, simbolo fisso dell'aereo; senza assetto fresco niente sfera e «—»; nella forma compatta «rollio +N°», «beccheggio −N°» | «assetto EKF» |
| 2 | Comando motori | SERVO_OUTPUT_RAW 1-4 | barra da `MOT_PWM_MIN` a `MOT_PWM_MAX` | i quattro motori in croce come sul Quad X: M1 avanti a destra, M2 dietro a sinistra, M3 avanti a sinistra, M4 dietro a destra; per ognuno i µs, sotto la percentuale fra `MOT_PWM_MIN` e `MOT_PWM_MAX` quando il quadrante è alto abbastanza, e la barra; «AVANTI» in alto (su una riga sua sopra i motori davanti quando la cella è stretta); nella forma compatta «M1 1525 52 %» | «µs agli ESC, non giri» |
| 3 | Velocità al suolo | §3.1 | 0-20 m/s, 270° | lancetta; valore «N,N» e sotto «m/s · NN km/h»; tacca tratteggiata «max Loiter N,N» a `LOIT_SPEED_MS` | «stima EKF» |
| 4 | Quota sopra casa | §3.1 | automatica (`DESIGN.md`, Quadrante della quota) | lancetta, finestrella 72 × 26, «0 – N m», «scala automatica»; dopo la verifica del segno (§3.4), con l'obiettivo, l'indice magenta a ore 12 e «obiettivo N m» al posto di «scala automatica» | «stima EKF, sopra casa» |
| 5 | Rotta | prua (§3.1) | rosa di 360° che gira, indice fisso in alto | N, E, S, O e le decine; al centro il drone; valore «033°»; indice magenta di casa | «prua EKF · magenta: casa» |
| 6 | Variometro | §3.1 | ±5 m/s | lancetta orizzontale a zero, «SALE» sopra e «SCENDE» sotto, valore con il segno | «stima EKF» |
| 7 | Energia | tensione, carica | 9,6-12,6 V, 270° | lancetta sulla tensione; «NN,NN V», sotto «carica NN %» (o «% non mostrata», §6.6), sopra «NNNN mAh usati»; zona ambra sotto `BATT_LOW_VOLT`, rossa sotto `BATT_CRT_VOLT` | «monitor di batteria» |
| 8 | Corrente | corrente (§3.1) | 0-40 A, 270°, maggiori ogni 10 | lancetta; valore «N,N» e sotto «A»; nella forma compatta «N,N A» | «monitor di batteria» |

Regole comuni:
- un valore oltre il fondo scala lascia la lancetta a fondo corsa e il numero vero;
- senza i parametri letti le barre dei motori, la tacca di Loiter e le zone della batteria non si disegnano; numeri e lancette sì;
- una soglia a 0 sulla scheda (per esempio `BATT_CRT_VOLT` 0) vuol dire «spenta»: la zona non si disegna;
- la scala della quota segue le regole di `DESIGN.md`: con l'obiettivo (solo dopo la verifica del segno, §3.4), fondo scala = 2 × obiettivo; senza, il primo fra 10, 20, 50, 100, 200, 500 m che è ≥ max(10, quota × 1,6), e cambia solo quando la quota esce dal 30-85 % del fondo scala;
- tacche dei quadranti con una scala numerica (velocità, quota, variometro, energia, corrente): il passo maggiore è il primo fra 1, 2, 2,5, 5 × 10^n che è ≥ ampiezza / 6, e il minore è un quinto del passo maggiore. Le maggiori stanno sui multipli del passo contati da 0, e così le minori; gli estremi della scala sono i capi del quadrante, non tacche. Per esempio: velocità maggiori a 0, 5, 10, 15, 20; variometro a −4, −2, 0, +2, +4 (minori ogni 0,4 m/s); energia a 10,0, 10,5, …, 12,5 (minori ogni 0,1 V); corrente a 0, 10, 20, 30, 40 A (minori ogni 2 A). È una scelta del piano (la tabella sopra non lo diceva), da confermare con il proprietario.

### 6.6 La percentuale della batteria
La percentuale la calcola la scheda da `BATT_CAPACITY` e dai mAh usati, partendo da «piena» all'accensione. Si mostra solo se: la scheda la manda (non −1), la corrente è misurata (non −1) e `BATT_CAPACITY` letto dalla scheda è uguale a quello consigliato dal profilo (5000 mAh). Se `BATT_CAPACITY` è diverso (nella baseline del 18/11 era 3300) la riga della carica dice «% non mostrata» e sotto la fonte compare «BATT_CAPACITY N ≠ profilo M mAh» (dal 09/12/2026 più corta di «% non mostrata: BATT_CAPACITY N mAh, batteria del profilo M mAh», perché stia in due righe nelle celle strette della griglia 4 + 4). Una percentuale sbagliata in volo è peggio di nessuna.

## 7. Avvisi, errori e i loro testi

In fondo alla pagina, a tutta larghezza, la **fascia dei messaggi**, di misura fissa: 42 px di altezza (due righe di testo da 13 px e 5 px sopra e sotto) con 8 px sopra; nelle pagine alte più di 960 px la fascia ha una riga in più per ogni riga di testo di pagina in più, fino a sei (richiesta del proprietario del 09/12: nelle finestre grandi più messaggi interi): la misura dipende solo dall'altezza della pagina, mai dai messaggi, quindi un messaggio che compare non sposta niente, sempre presente, con o senza messaggi (decisione del 04/12, richiesta del proprietario: «l'apparizione dei messaggi fa muovere tutta la schermata»). Dice gli avvisi del veicolo (collegamento, assetto, EKF, batteria, GPS, testi della scheda: §7) e la nota delle preferenze illeggibili; senza niente da dire lo dice a parole: «Nessun avviso. I messaggi gravi della scheda compaiono qui per 30 s, poi stanno nella pagina Messaggi.». Più messaggi stanno in ordine di gravità (Emergenza, Failsafe, i testi della scheda per gravità 0-3 fra gli altri rossi, ambra, il grigio di «Nessun collegamento», la nota) e, a parità, nell'ordine del core (i testi della scheda dal più recente): il peggiore sta sempre in vista. Ognuno ha il testo intero, che va a capo dentro la fascia, con l'icona del tono (croce, triangolo, trattino, «i») e, per un messaggio della scheda, l'ora e la parola della gravità. Quelli che non entrano nelle due righe si contano a destra con l'icona del più grave fra loro, «+N altri · peggiore: <parola> · nomi» (nomi uguali raggruppati, «Messaggi ×2»; senza i nomi se non ci stanno; poi «+N · <parola>»); solo se neanche il più grave sta intero, con il contatore più corto, se ne taglia il testo con «…» tenendo l'ora e la parola della gravità: mai una frase generica al posto del messaggio. Il tooltip della fascia ha tutti i messaggi interi. Il fondo e il bordo hanno il tono del messaggio più grave, 10 % e 50 %, angoli 6 px. **La fascia d'allarme del joypad, nel guscio, non è fissa**: porta i comandi d'emergenza e quando compare o cresce accorcia l'area della pagina, che si ridispone; è l'unico elemento che ancora la muove, e riservarle un posto fisso è una scelta del proprietario (la prova `the_band_bounds_leave_the_flight_frame` fissa il comportamento di oggi: la fascia non esce mai da `app::band_bounds`). Quando le condizioni sono di più delle due righe, le prime in ordine di gravità si leggono intere e le altre si contano: il dettaglio di ognuna si legge nel tooltip della fascia, nella riga di stato, negli strumenti e nella pagina «Messaggi». I pulsanti di sicurezza del riquadro delle azioni valgono più del dettaglio (regola confermata dal proprietario, task 32).

| # | Condizione (dato) | Tono, icona | Testo | Nome breve |
|---|---|---|---|---|
| 1 | Nessun collegamento aperto | grigio, trattino | «Nessun collegamento. Si apre dal binario: lascia la schermata di volo con una delle icone a sinistra.» | Nessun collegamento |
| 2 | Collegamento perso (`LinkState::Lost`, o in apertura, dopo aver già sentito la scheda in questo collegamento) | rosso, croce | «Collegamento perso da N s: nessun dato dal drone. I valori scaduti sono segnati con —.»; senza l'età dell'heartbeat (la riapertura del TCP la azzera) «Collegamento perso: nessun dato dal drone. I valori scaduti sono segnati con —.» | Collegamento perso |
| 2b | Collegamento non riuscito (`LinkState::Failed`: non si è potuto aprire, o il worker si è fermato; e `Lost` con la scheda mai sentita, il primo TCP che non si apre) | rosso, croce | «Collegamento non riuscito: nessun dato dal drone.» | Collegamento non riuscito |
| 3 | `system_status` 6, heartbeat fresco | rosso, croce | «La scheda dichiara emergenza (MAV_STATE_EMERGENCY).» | Emergenza |
| 4 | `system_status` 5, heartbeat fresco | rosso, croce | «Failsafe attivo: la scheda dichiara lo stato CRITICAL. Il motivo è nei messaggi della scheda.» | Failsafe |
| 5 | Assetto non fresco, da collegato: l'ultimo campione è di 1,0-3,0 s fa (poi il core lo toglie ed è la riga 5b) | rosso, croce | «Assetto non aggiornato da N,N s.» | Assetto fermo |
| 5b | Nessun assetto da disegnare, da collegato: nessun ATTITUDE (mai arrivato, o tolto dal core dopo 3 s), o l'ultimo con un angolo non finito | rosso, croce | «Assetto non disponibile.» | Assetto fermo |
| 6 | Bit `RC_RECEIVER` presente, abilitato e non sano | rosso, croce | «Ricevitore RC non sano (SYS_STATUS).» | RC non sano |
| 7 | Una varianza ≥ `FS_EKF_THRESH`, o una varianza non finita (guasto del filtro, anche senza la soglia; §3.3) | rosso, croce | «EKF oltre la soglia: varianza <nome> N,NN (FS_EKF_THRESH N,NN).»; con una varianza non finita «Guasto del filtro EKF: varianza <nome> non valida.» | EKF |
| 8 | Tensione < `BATT_CRT_VOLT` (> 0) | rosso, croce | «Batteria sotto la soglia critica: NN,NN V (BATT_CRT_VOLT NN,N V).» | Batteria critica |
| 9 | Bit `BATTERY` presente, abilitato e non sano | rosso, croce | «Batteria non sana (SYS_STATUS).» | Batteria non sana |
| 10 | Messaggi della scheda di gravità 0-3 arrivati negli ultimi 30 s (i due più recenti) | rosso, croce | «HH:MM:SS <parola della gravità>: <testo>» | Messaggi |
| 11 | Tensione < `BATT_LOW_VOLT` (> 0) e non sotto la critica | ambra, triangolo | «Batteria sotto la soglia bassa: NN,NN V (BATT_LOW_VOLT NN,N V).» | Batteria bassa |
| 11b | Soglie della batteria non lette, da collegato (scaricamento in corso: dopo ogni collegamento, riapertura o riavvio; o lettura incompleta senza di loro, §3.1): le righe 8 e 11 non si possono giudicare, e le soglie di prima non si ricordano | ambra, triangolo | «Soglie della batteria non ancora lette: tensione NN,NN V non giudicata.»; con la tensione non nota «Soglie della batteria non ancora lette: tensione non nota.» | Soglie batteria |
| 11c | Parametri letti, almeno una delle due soglie valida, tensione non nota, da collegato (i flussi tacciono con l'heartbeat vivo) | ambra, triangolo | «Tensione della batteria non nota: soglie bassa e critica non controllate.»; con una sola soglia valida «Tensione della batteria non nota: soglia bassa non controllata.» o «… soglia critica non controllata.» | Batteria |
| 12 | EKF_STATUS_REPORT assente o scaduto, da collegato | ambra, triangolo | «Stato dell'EKF non ricevuto: posizione, velocità e quota non mostrate.» | EKF non ricevuto |
| 13 | Bit `EKF_GPS_GLITCHING` | ambra, triangolo | «L'EKF segnala dati GPS difettosi.» | GPS difettoso |
| 14 | Armato e fix sotto il 3D (solo da armati, voluto: da disarmati il fix è sempre nella riga di stato e nella barra in alto, e al banco senza fix l'avviso resterebbe fisso a coprire gli altri) | ambra, triangolo | «GPS senza fix 3D: <nome del fix>.»; con GPS_RAW_INT non noto «Stato del GPS non ricevuto.» | GPS |

I nomi delle varianze: «velocità», «posizione orizzontale», «posizione verticale», «bussola». I 30 s del punto 10 sono una **scelta del programma** e lo dice `DESIGN.md`; il messaggio resta nel piè di pagina e nella storia come sempre. Lo stato `system_status` vale solo con un heartbeat arrivato da meno di 3 s.

Le righe 2b, 5b, 11b, 11c, il testo della riga 2 senza durata e quello della riga 14 senza GPS sono **scelte provvisorie del coordinatore** (A13 del §12.2; la regola dell'assetto è la A14): un dato che manca non spegne un avviso come se fosse buono. Da non collegati (perso, non riuscito, chiuso, in apertura) la fascia dice solo il collegamento e i messaggi della scheda: i dati non sono dal vivo e non danno righe. Senza dato `system_status` e i bit di salute di SYS_STATUS non danno avviso (§3.1).

Gli avvisi del guscio («La scheda collegata è cambiata…», «Veicolo non multicottero…») stanno nella zona degli avvisi, come nelle altre pagine: una striscia in un posto fisso sopra la pagina, solo quando c'è un avviso, che non sposta niente (DESIGN.md, «Zona degli avvisi»).

**Cornice che non ci sta** (§2.4): non è un avviso della fascia, ma la riga che prende il posto della cornice, al centro dell'area, con l'icona di avviso (ambra, triangolo) e il testo intero, che va a capo a parole: «Finestra troppo piccola per la schermata di volo: servono almeno 794 × 370 px per la cornice, qui ce ne sono N × M. Ingrandisci la finestra.» N × M è l'area della cornice in punti, interi per difetto (`fmt.rs`); 794 e 140 vengono da `flight::layout` (`FRAME_MIN_W`, `FRAME_MIN_H`). Con il binario in movimento non compare (§2.3).

Testi della mappa: §9.6.

## 8. I servizi di mappa: termini letti e che cosa ne segue

Pagine lette il 01/12/2026. Dove un termine vieta quello che le note vecchie davano per buono, la schermata segue il termine.

### 8.1 OpenStreetMap (strade)

Fonti: «Tile Usage Policy» (https://operations.osmfoundation.org/policies/tiles/), «Copyright and License» (https://www.openstreetmap.org/copyright), «Attribution Guidelines» (https://osmfoundation.org/wiki/Licence/Attribution_Guidelines).

| Voce | Che cosa dice il termine | Che cosa fa G-Controller |
|---|---|---|
| Uso da un'applicazione | Permesso alle applicazioni che rispettano la politica; l'accesso si può togliere senza preavviso se l'uso pesa sul servizio | Usa `https://tile.openstreetmap.org/{z}/{x}/{y}.png`, solo HTTPS |
| User-Agent | Chiaro e unico, con il nome dell'applicazione; un contatto è facoltativo; vietati quelli generici delle librerie e quelli che imitano un browser | `G-Controller/<versione>`, senza contatto: scelta provvisoria del coordinatore (quella consigliata), da confermare dal proprietario (§12.2, A5) |
| Referer | Lo mandano i browser; un'applicazione nativa di solito non ce l'ha, e va bene | Non lo manda |
| Cache | Vietato mandare `no-cache` di default; si rispettano `Cache-Control`, `Expires`, `ETag`; chi non sa leggerli tiene le tessere almeno 7 giorni; per le tessere scadute si usano le richieste condizionali | Cache su disco che legge le intestazioni e rivalida con `If-None-Match`; il ripiego dei 7 giorni vale solo se le intestazioni mancano. Un 304 allunga la vita solo con il suo `max-age`; in ogni altro caso la tiene o l'accorcia; nel dubbio si riscarica: più stretto di RFC 9111 apposta. Ne segue che con un 304 senza `max-age` una tessera scaduta si rivalida a ogni uso, e che un orologio del PC avanti fa rivalidare più spesso |
| Scaricamento in blocco | Vietato scaricare tessere che l'utente non sta guardando: niente aree precaricate, niente archivi; l'uso «offline» del servizio non è permesso | Si chiedono solo le tessere visibili adesso; nessuna funzione «scarica la zona» |
| Attribuzione | Visibile sulla mappa, non nascosta né dietro un comando; il testo storico «© OpenStreetMap contributors» va bene; dove si può, con il collegamento a openstreetmap.org/copyright | Etichetta sempre in vista in basso a destra nella mappa, che apre quella pagina |

Intestazioni viste oggi su una tessera (`/0/0/0.png`): `Cache-Control: max-age=92720, stale-while-revalidate=604800, stale-if-error=604800`, con `ETag`. Quindi oggi una tessera vale circa un giorno e, se la rete non risponde, altri sette. I numeri veri sono quelli che il servizio manda ogni volta.

La politica letta oggi non dà un numero massimo di connessioni né un livello di zoom massimo: due richieste insieme e otto nuove al secondo per servizio sono una **scelta del programma**, prudente; l'ultimo livello di tessere chiesto è 19, quello del livello standard (la vista stringe oltre ingrandendole, §9.1).

### 8.2 Esri World Imagery (satellite)

Fonti: «ArcGIS Location Platform Agreement» E204, revisione 21/11/2025 (https://esri.com/content/dam/esrisites/en-us/media/legal/platform/platform-legal.pdf); «Product-Specific Terms of Use» E300, 10/11/2026 (https://www.esri.com/content/dam/esrisites/en-us/media/legal/product-specific-terms-of-use/e300.pdf); il tutorial Esri per le librerie non Esri (https://developers.arcgis.com/openlayers/maps/raster-tile-basemaps/display-multiple-basemap-layers/); «Static basemap tiles service» (https://developers.arcgis.com/rest/static-basemap-tiles/); «Basemap styles service» (https://developers.arcgis.com/rest/basemap-styles/); prezzi (https://location.arcgis.com/pricing/); «API key authentication» (https://developers.arcgis.com/documentation/security-and-authentication/api-key-authentication/); FAQ dei servizi di mappa (https://developers.arcgis.com/documentation/mapping-and-location-services/faq/).

| Voce | Che cosa dice la fonte | Che cosa fa G-Controller |
|---|---|---|
| Indirizzo | Il tutorial usa `https://ibasemaps-api.arcgis.com/arcgis/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}?token=<chiave>`: prima la riga, poi la colonna | Usa quell'indirizzo; la chiave va solo lì, su HTTPS |
| Chiave e privilegio | Il tutorial chiede una chiave con il privilegio «Location services › Basemaps › Static basemap tiles» | Lo dice la pagina Impostazioni. **Da confermare** con una chiave vera (§12, B5) |
| Chi crea la chiave | E300, nota 97: l'utente a cui un'applicazione chiede una chiave deve crearla con ArcGIS Location Platform, non con ArcGIS Online | Ogni utente mette la sua chiave nelle Impostazioni; G-Controller non ne distribuisce |
| Durata della chiave | Una chiave vale al massimo un anno | Stato «Chiave ArcGIS rifiutata» quando il servizio la respinge |
| Fascia gratuita | 2 milioni di tessere al mese gratis, poi 0,15 $ ogni 1000 | Una schermata piena sono 9-30 tessere; un volo ne chiede poche decine |
| **Cache** | E204 §3.1.d.6: vietato raschiare, scaricare, estrarre, mettere in cache o conservare i risultati, **tranne** la cache permessa dalle intestazioni HTTP che il servizio manda, per quanto serve all'applicazione | La cache su disco tiene una tessera Esri solo se la risposta lo permette e solo per il tempo che dichiara. Senza intestazioni di cache, o con `no-store`, la tessera resta in memoria fino alla chiusura e non va su disco |
| Un utente per richiesta | E204 §3.1.d.2: il risultato di una richiesta serve un solo utente | La cache è per utente di Windows, nella sua cartella dei dati |
| Fine dell'abbonamento | E204 §7.3.b: alla fine si svuota la cache del client | Togliere o cambiare la chiave svuota la cache Esri; c'è «Svuota la cache delle mappe» |
| Esportazioni | E300, nota 10: vietato l'uso programmato per esportare volumi di tessere | Solo le tessere visibili; nessun precaricamento |
| Attribuzione | E204 §3.1.d.4: obbligatoria per i risultati del servizio delle mappe di base. La documentazione chiede «Powered by Esri» e i nomi dei fornitori dei dati, anche con librerie non Esri; il tutorial prende il testo dai «Acknowledgments» dell'elemento World Imagery | Etichetta sempre in vista: «Powered by Esri · Esri, Maxar, Earthstar Geographics, and the GIS User Community». Il testo esatto è **da confermare** sulla pagina dell'elemento (§12, B5) |
| Uso | E204 §3.1.d.3: i risultati servono solo per la visualizzazione dentro l'applicazione | È quello che fa la mappa |

Non verificato (**da confermare**, §12): quali intestazioni di cache manda il servizio con una chiave valida (senza chiave risponde con un testo di errore); lo zoom massimo utile nella zona di volo (si assume 19, l'ultimo livello di tessere chiesto; la vista ingrandisce oltre senza chiedere); se l'account gratuito chiede una carta di credito; se la chiave si può mandare in un'intestazione invece che nell'indirizzo. La pagina «Esri and data attribution» oggi non si è lasciata leggere per intero.

### 8.3 Che cosa cambia rispetto alle note vecchie
`Piano_Base_G-Controller.md` scriveva «cache su disco». Resta, ma **solo come cache HTTP**: tiene quello che il pilota ha guardato, per il tempo che ogni servizio dichiara. Non è una mappa offline. In pratica: sul campo, con il portatile sulla rete del drone e senza internet, si vedono le tessere guardate a casa nei giorni che il servizio concede (oggi, per OpenStreetMap, circa otto). Oltre, la mappa disegna drone, casa e traccia sulla griglia (§9.5). Il proprietario ha deciso: cache HTTP e basta (§12.2, A4, 01/12/2026); un'altra fonte che permetta l'uso senza rete resta fuori da questo lavoro (§12.1).

Le richieste delle tessere dicono ai due servizi quale zona si sta guardando: è inevitabile con una mappa in linea, e la pagina Impostazioni lo scrive. G-Controller non salva e non scrive in nessun registro le coordinate.

## 9. La mappa

### 9.1 Proiezione e tessere
Web Mercator, tessere da 256 px, nord in alto, sempre. Per un punto di latitudine φ e longitudine λ (gradi) al livello z:

- x = (λ + 180) / 360 × 256 × 2^z;
- y = (1 − ln(tan φ + 1 / cos φ) / π) / 2 × 256 × 2^z, con φ limitata a ±85,05112878°;
- la tessera è (⌊x / 256⌋, ⌊y / 256⌋); la colonna gira modulo 2^z;
- metri per pixel = 156 543,03392 × cos φ / 2^z.

Zoom della vista da 3 a 21, iniziale 17 (una tessera è larga circa 215 m alla latitudine della scheda di riferimento). I due limiti sono distinti (decisione del 04/12, richiesta del proprietario «uno zoom più vicino»): l'ultimo livello di **tessere** chiesto alla rete resta 19 (`geo::MAX_TILE_ZOOM`: oltre non è garantito che il fornitore ne abbia, e nessuna richiesta nuova parte, nessuna tessera «dati non disponibili»), la **vista** stringe di altri due livelli (`geo::MAX_ZOOM`, 21) ingrandendo le tessere del 19: ×2 a 20 e ×4 a 21 (le tessere si fanno più morbide, non più dettagliate; la barra di scala, il drone, casa, la traccia e il raggio seguono lo zoom della vista e restano giusti: a 21 un pixel è 7,5 cm all'equatore e la barra dice «5 m»). Il pulsante «Ingrandisci» si spegne a 21, e lo zoom salvato nelle preferenze accetta fino a 21. A scala di Windows 150 % o più si usano le tessere del livello dopo, disegnate a metà misura, fino al massimo del livello di tessere (19, anche a 20 e 21): restano nitide finché c'è un livello dopo.

### 9.2 Livelli
Un selettore a due segmenti, con parola: «Strade» (OpenStreetMap) e «Satellite» (Esri World Imagery). La mappa si apre sulla **mappa predefinita**, che si sceglie nelle Impostazioni › Mappe («Satellite (Esri)» o «Strade (OpenStreetMap)»; di fabbrica Satellite) e si salva (file `mappa.json`, accanto a `volo.json`). Quello che si sceglie sul selettore vale **solo per la sessione**: non si salva, e una predefinita cambiata nelle Impostazioni lo sostituisce (task 33; prima il livello scelto si salvava, e il valore `satellite` dei vecchi `volo.json` si lascia cadere alla lettura).

«Satellite» si accende solo con una chiave nelle Impostazioni (`arcgis_key()`). Senza chiave il segmento è spento e sotto il selettore c'è, intero, «Satellite: serve la chiave ArcGIS» con il pulsante «Apri Impostazioni».

**Passaggio da solo a Strade.** Se la mappa voluta è Satellite (la predefinita, o scelta a mano) e Satellite non si può avere, la mappa mostra Strade e lo dice sotto il selettore, una nota per causa, con icona e parole: la chiave manca («Satellite: serve la chiave ArcGIS», con «Apri Impostazioni»), la chiave è rifiutata («Chiave ArcGIS rifiutata (HTTP NNN): mappa su Strade.», con «Apri Impostazioni»), Esri non risponde («Esri non risponde: mappa su Strade.», o «Esri non risponde (HTTP NNN), riprova fra N min: mappa su Strade.» se il servizio ha chiesto di rallentare), Esri manda tessere non valide («Esri manda tessere non valide: mappa su Strade.»). Finché la nota c'è il segmento «Satellite» è spento, come senza chiave: non si sceglie e non c'è un clic che non fa niente; con Strade scelto a mano e Esri che non risponde, il clic su «Satellite» fa comparire la nota e spegne il segmento. La nota resta finché dura la causa. Quando la causa passa (la chiave si mette o si cambia, Esri risponde di nuovo) la mappa torna a Satellite da sola, **ma solo se Satellite è la predefinita e in questa sessione non si è scelto Strade a mano**. L'ultima scelta a mano vale: «Strade» a mano ferma il ritorno, e «Satellite» scelto poi a mano lo riprende (di nuovo da sola a Satellite quando Esri risponde, di nuovo a Strade con la nota se non risponde). Con Satellite scelto a mano sopra una predefinita Strade, un guasto lascia Strade con la nota, che passa quando Esri torna in ordine (allora «Satellite» si può scegliere di nuovo); da sola la mappa non torna. Con Strade predefinita Esri non si chiede mai da soli. **Senza rete** Strade non ha niente più di Satellite da dare: con Esri non in ordine (non in linea, fermo, tessere non valide) e Strade non in linea, ferma, con tessere non valide o che in questa sessione non ha ancora mandato un'immagine, la mappa **resta su Satellite**, con le tessere che il disco ha già (il campo senza internet) e l'etichetta di stato di Esri del §9.6, senza nota di ripiego, nemmeno per un quadro all'apertura; appena Strade manda un'immagine e Esri no, passa a Strade con la nota. Con la chiave mancante o rifiutata Strade è il ripiego comunque. Per sapere che un servizio torna (un servizio non in linea lo dice solo una risposta) il motore chiede una sola tessera della vista all'altro servizio, con l'attesa di 30 s del servizio non in linea: a Esri mentre la mappa mostra Strade al posto di Satellite per Esri che non risponde, a Strade mentre la mappa resta su Satellite senza rete (non in linea o non ancora risposta); la chiave rifiutata non si prova (riparte con una chiave nuova), e Esri fermo (429, 5xx) o con tessere non valide torna da solo allo scadere dell'attesa, senza prova. La schermata non vede, non mostra e non conserva la chiave: la passa al motore delle tessere, che la mette solo nella richiesta a Esri. La chiave non compare in testi di errore, nomi di file, registri o prove.

### 9.3 Che cosa si disegna sopra le tessere
- **Drone**: il quadricottero con la linea della prua, in `*-set`, 2 px, ruotato con la prua.
- **Ultima posizione nota** (§2.5): lo stesso simbolo vuoto e tratteggiato, in testo 2, con la sua etichetta.
- **Casa**: cerchio con «H», fondo pannello e bordo testo.
- **Traccia**: linea `*-set` al 60 %, 2 px. È la traccia del volo: parte all'armamento, cresce solo da armato e con una posizione garantita dall'EKF, resta dopo il disarmo, si azzera al prossimo armamento. Prima del primo armamento della sessione la mappa non ha traccia; dopo il disarmo resta quella dell'ultimo volo, intera; in tutti e due i casi l'etichetta di casa dice «Disarmato: nessun volo in corso» (§2.6). Un punto ogni 2 m di spostamento; al massimo 4096 punti: quando sono pieni si toglie un punto sì e uno no dalla metà più vecchia. Un salto di oltre 500 m fra due posizioni spezza la linea, e così un buco di oltre 3 s fra due posizioni garantite da armati (collegamento perso o posizione non garantita): niente linea dritta sopra un periodo senza dati.
- **Nord**: «N» con la freccia, in alto a destra.
- **Etichetta di casa**, in alto a sinistra: «Casa N m · NNN°»; senza casa o senza posizione «Casa —». Da disarmati, accanto: «Disarmato: nessun volo in corso» (§2.6), sempre: prima del primo armamento la mappa senza traccia non sembra un errore, e dopo un volo è chiaro che la traccia in vista è quella dell'ultimo volo. Da armati, quando l'HUD non mostra gli angoli (§5.5), accanto: «m:ss da armato».
- **Comandi**, a destra sotto il nord: «+», «−» e «Centra sul drone», pulsanti da 28 px con il nome nel tooltip e l'icona.
- **Barra di scala**: una lunghezza tonda (1, 2 o 5 × 10^n m) lunga al più 100 px, con il numero («20 m», «1 km»).
- **Attribuzione**: sempre in vista (§8), in basso a destra, larga al più quanto la mappa meno 24 px; va a capo.

In fondo alla mappa gli elementi stanno uno sopra l'altro, dal basso: attribuzione, barra di scala, etichetta di stato (§9.6). Nessuno copre l'altro, anche a 240 px di larghezza. In una mappa bassa cadono, in quest'ordine: la barra di scala, il selettore dei livelli (la predefinita si cambia nelle Impostazioni), il pulsante «Apri Impostazioni» del motivo, il motivo della chiave che manca, l'etichetta di stato del servizio; mai la nota del passaggio a Strade, l'attribuzione, casa e l'ultima posizione.

### 9.4 Seguire, spostare, ingrandire
- **Segui** (iniziale): il centro della mappa è il drone.
- Trascinando la mappa si passa a **libera**: il centro resta dove lo si lascia, in memoria fino alla chiusura. «Centra sul drone» torna a seguire.
- Rotella: un livello per scatto, attorno al drone (segui) o al puntatore (libera). «+» e «−» fanno lo stesso attorno al centro.
- Senza posizione fresca: se c'è l'ultima posizione nota si centra lì; altrimenti su casa; altrimenti la mappa non ha un centro e dice «Nessuna posizione dall'EKF: la mappa compare quando usa il GPS.»

### 9.5 Senza tessere
Una tessera che manca (non ancora arrivata, non in cache, rete assente) è un quadrato `*-map-land` con il filetto `*-map-road`. Drone, casa, traccia, nord, barra di scala ed etichette si disegnano lo stesso: la geometria non dipende dalle tessere. Nessun girello, nessuna tessera di un altro livello ingrandita al suo posto.

### 9.6 Stati della mappa e testi
L'etichetta di stato, in basso a sinistra, compare solo quando serve, con icona e testo intero:

| Stato | Testo |
|---|---|
| Rete assente (tre richieste fallite di fila) | «Mappa non in linea: si vedono drone, casa e traccia, e le tessere già in cache.» |
| Il servizio chiede di rallentare o rifiuta (HTTP 429, 403 di OpenStreetMap, 5xx) | «Il servizio delle mappe non risponde (HTTP NNN): nuove richieste fra N min.» |
| Chiave rifiutata da Esri (HTTP 401, 403, 498, 499, o una risposta che non è un'immagine), Esri non in linea o fermo, tessere Esri non valide | la mappa passa da sola a Strade e lo dice con la nota sotto il selettore del §9.2 (una per causa), non nell'etichetta di stato; con Esri non in ordine e Strade non in linea, ferma, con tessere non valide o non ancora risposta la mappa resta su Satellite e c'è solo l'etichetta di stato di Esri |
| Chiave tolta mentre il livello è Satellite | la mappa passa a Strade; sotto il selettore c'è «Satellite: serve la chiave ArcGIS» con «Apri Impostazioni» (§9.2) |
| Tessere non valide (non si decodificano o non sono 256 × 256) | «Tessere non valide dal servizio.» |
| Cartella della cache non scrivibile | «Cache delle mappe non scrivibile: le tessere restano in memoria fino alla chiusura.» |
| Nessuna posizione | il testo del §9.4, al centro |

Si mostra il numero dello stato HTTP, mai il corpo della risposta né l'indirizzo.

### 9.7 Rete, disco, memoria
- **Il thread dell'interfaccia non aspetta mai la rete né il disco.** A ogni disegno dice al motore quali tessere sono visibili, raccoglie quelle pronte e carica al più quattro immagini; tutto il resto succede in thread a parte.
- Al più due richieste insieme e otto nuove al secondo per servizio. Si chiedono solo le tessere visibili in questo momento: quelle di una vista superata si tolgono dalla coda.
- Una tessera fallita si riprova dopo 30 s, poi il doppio, fino a 5 min. Tre fallimenti di rete di fila mettono il servizio «non in linea» per 30 s. Un 429 lo ferma per 5 min; un 403 di OpenStreetMap per 10 min; un rifiuto della chiave fino al cambio della chiave.
- Nessun reindirizzamento viene seguito: la chiave non deve arrivare a un altro indirizzo. Si parla solo con `tile.openstreetmap.org` e `ibasemaps-api.arcgis.com`. Tempi massimi: 5 s per collegarsi, 10 s per la risposta; al più 2 MB per tessera.
- **Cache su disco** nella cartella dei dati locali dell'utente (`%LOCALAPPDATA%\G-Controller\tiles\osm` e `…\esri`), che non segue l'utente su altri PC, un file per tessera più il suo foglietto (quando è arrivata, per quanto vale, `ETag`). Regole: §8. Al massimo 200 MB in tutto; oltre, si tolgono le più vecchie fino a 160 MB. Una tessera oltre il tempo concesso si cancella quando la si incontra. Il nome dei file non contiene mai la chiave.
- **In memoria** al più 128 tessere decodificate; le meno usate escono.

## 10. Sicurezza

- La schermata manda al drone **solo** le azioni del riquadro «Azioni di volo» (richiesta del proprietario, 04/12/2026; piano, task 32 e 36): «Arma» e «Decolla» come intenti al supervisore del joypad, dallo stesso cancello dei controlli prima del volo e solo con il joypad attivato per il volo; «Disarma» (il disarmo normale, mai quello forzato), «Atterra» (Land) e i modi del selettore «Modo» (quelli sui pulsanti del joypad senza Land, che è «Atterra»; con il joypad attivato per il volo, controllato anche all'invio) dalla maniglia del pilota; con un joypad scelto e non attivato per il volo, la riga dell'attivazione manda gli intenti d'attivazione della pagina Joypad → Volo (mai un armamento). Le regole stanno in `Joypad_Sicurezza.md`, «Azioni della schermata di volo». Niente scritture di parametri, niente modi fuori dalla lista del joypad. La funzione che la disegna non riceve né il canale dei comandi né la maniglia: restituisce le richieste, e `Page::ui` le passa.
- Niente di fermo mostrato come vivo (§3.2, §5.1); niente zeri mostrati come dati (§3.3); niente soglie inventate (§6, §7); niente percentuale dubbia (§6.6).
- Aprire la schermata all'armamento non interrompe una procedura che deve restare sulla sua pagina (§2.2).
- Un errore del motore delle mappe non ferma l'HUD: mappa e telemetria non condividono thread né stato.
- Solo con il simulatore, nella vista di addestramento (piano del volo, task 28): se si esce dalla vista (un'altra pagina, la finestra ridotta a icona) con il drone finto in aria, il finto frena e resta fermo in quota, senza limite di tempo, finché non si torna alla vista o non si atterra con «Atterra» del riquadro «Azioni di volo». Non è un comportamento del firmware ma dell'ambiente di prova, dal lato più sicuro: nessun volo alle levette senza chi lo guida a schermo.

## 11. Colori e leggibilità

- **Cielo e terra hanno quasi la stessa luminosità** (contrasto 1,2 nel tema scuro e 1,3 nel chiaro): si distinguono solo per la tinta. Chi non distingue i colori legge l'orizzonte dalla linea bianca di 2 px (contrasto con cielo e terra almeno 3 nei due temi) e dalla scala: piena sopra, tratteggiata sotto. Per questo il tratteggio è una regola e non un abbellimento.
- I testi dell'HUD sono in `hud-ink` con il contorno `hud-halo`, o dentro le finestrelle `hud-readout`: il contrasto con il contorno sopra cielo e terra è almeno 4,5 nei due temi.
- Ambra e rosso dell'HUD (`hud-warn`, `hud-bad`) compaiono sempre con un'icona e una parola. La pastiglia «ARMATO» ha il testo scuro (`#2A0507`) sul rosso: il bianco della bozza arriva solo a 3,0.
- Il magenta resta «obiettivo» anche qui: casa, obiettivo di quota. Sulla mappa il ciano o blu resta «il mio drone»: simbolo e traccia (l'HUD è tutto in `hud-ink`).
- Fascia degli avvisi, etichette della mappa e strumenti usano i colori del tema, con le regole di sempre (icona e parola).
- Le prove misurano questi contrasti sui token, non a occhio.

## 12. Fuori da questo lavoro e domande per il proprietario

### 12.1 Non si costruisce qui
Comandi al drone oltre a quelli del riquadro «Azioni di volo»; pulsante «Scambia»; missioni, waypoint, recinto; scaricamento di zone per l'uso senza rete; rilievo del terreno; quota sul livello del mare, dal suolo, velocità all'aria; indicatore di scivolata; più droni insieme; registrazione o riproduzione di un volo; allarmi sonori; unità diverse da quelle metriche; rotazione della mappa con la prua.

### 12.2 Decisioni e domande

**A. Decise dal proprietario il 01/12/2026**

| # | Domanda | Decisione |
|---|---|---|
| A1 | `PRODUCT.md` elencava fra i sei strumenti «assetto»; bozza, `DESIGN.md` e l'analisi di allora mettono al suo posto «Comando motori» | Sei strumenti con «Comando motori» (l'assetto era già l'HUD): Comando motori, Velocità al suolo, Quota sopra casa, Rotta, Variometro, Energia. Dal 09/12/2026 otto, 4 + 4: l'Orizzonte in testa (lo sfondo dell'HUD diventerà il video) e la Corrente accanto all'Energia. `PRODUCT.md` è allineato |
| A2 | Apertura automatica all'armamento, senza un'opzione per spegnerla | Sì, sempre; una pagina può chiedere di restare (§2.2); la voce del binario c'è comunque sempre (§2.1) |
| A4 | Mappa sul campo senza internet: i termini vietano di precaricare | Cache HTTP e basta (§8.3) |
| A8 | Alla finestra minima gli strumenti sono in forma compatta (numeri, senza quadranti) | Sì: numeri al posto dei quadranti; a finestra ingrandita i quadranti ci sono |

**A′. Scelte provvisorie del coordinatore (quelle consigliate), da confermare dal proprietario**

| # | Domanda | Scelta provvisoria |
|---|---|---|
| A3 | Il pulsante «Scambia» della bozza | Non costruirlo (§2.4); si aggiunge dopo se manca |
| A5 | Il contatto nello User-Agent per OpenStreetMap (facoltativo) | Solo `G-Controller/<versione>` finché non c'è un indirizzo pubblico del progetto |
| A6 | ATTITUDE a 20 Hz sempre (0,4 kB/s in più) | Sì |
| A7 | Percentuale della batteria nascosta se `BATT_CAPACITY` non è quello del profilo | Sì (§6.6) |
| A9 | Il terzo strumento si chiama «Quota sopra casa» (la bozza dice «Quota dal decollo», l'elenco del proprietario «Quota») | «Quota sopra casa»: è quello che la scheda manda. Finché non c'è risposta, la pagina e questa spec usano solo questo nome |
| A10 | Con il binario stretto i nove pezzi non sono elencati | Sì: come nella bozza, solo le sei voci con l'icona (i pezzi a due clic) |
| A11 | Dove si vede il verdetto dell'EKF (§3.3), che la bozza non mette da nessuna parte: senza un posto, «non giudicabile» (senza soglia, a ogni scaricamento dei parametri) si confonde con «Ok» | Un valore «EKF» nella riga di stato (§2.6), con i cinque casi del §3.3; «oltre la soglia» e il guasto anche nella fascia (§7, riga 7) |
| A12 | Una pagina che trattiene all'armamento (§2.2): come si vede l'armamento senza lasciarla | Un avviso ambra con il lucchetto e «Chiudi» nella zona degli avvisi sopra la pagina (testo nel §2.2; «Avvisi (N)» apre l'elenco con «Chiudi»); si chiude lasciando la pagina, con un collegamento nuovo o un'altra scheda, e torna al prossimo armamento |
| A13 | Che cosa dice la fascia quando il dato di una condizione manca, o quando il collegamento non funziona | Mai vuota mentre il collegamento non funziona (salvo la prima apertura): riga 2 anche senza durata e in apertura dopo una perdita, riga 2b per un collegamento non riuscito. Un dato che manca ha la sua riga: 5b (assetto non disponibile), 11b (soglie della batteria non lette: non si ricordano quelle di prima), 11c (tensione non nota), 14 senza GPS. Da non collegati i dati della schermata sono tutti «—» (§2.5): restano solo l'ultima posizione nota, con la sua età, e la casa, senza età, finché il core la tiene; niente verdetto dell'EKF, niente righe dei dati. Nessun tempo di grazia per la riga 11b: è ambra per tutto lo scaricamento dei parametri, a ogni collegamento (la durata si misura al banco, piano task 19). Testi e nomi brevi nel §7 |
| A14 | Fra il primo heartbeat e il primo ATTITUDE (fino a 2 s, la richiesta dei flussi) la riga 5b compare rossa a ogni collegamento | Si accetta: è vero che l'assetto non c'è ancora. Regola definitiva: la riga 5 («Assetto non aggiornato da N,N s.») vale con l'ultimo campione di 1,0-3,0 s fa; dopo 3 s il core toglie i campioni ed è la riga 5b («Assetto non disponibile.»). L'orizzonte è già tolto da 1 s e la riga resta rossa: l'età oltre 3 s non cambia nessuna decisione |

**B. Da confermare con la scheda o con una chiave vera** (sono in [Verifica_volo.md](Verifica_volo.md))

| # | Che cosa |
|---|---|
| B1 | La scheda manda EKF_STATUS_REPORT a 2 Hz e accende i bit del §3.3 come ci si aspetta, a terra e in volo |
| B2 | `alt_error` di NAV_CONTROLLER_OUTPUT nei modi del §3.4 (era già nell'analisi di allora). Sul firmware master di ArduPilot (la scheda ha ArduCopter V4.8.0-dev) `alt_error` si manda con il segno meno rispetto alla 4.7 (controllo del codice del 01/12/2026): la convenzione del segno si verifica al banco prima che un indice la usi |
| B3 | `system_status` CRITICAL nei failsafe (letto nel codice di ArduCopter 4.7.3 dal lavoro sul joypad; uguale su master, la scheda ha la 4.8.0-dev: `vehicle_system_status`) e il bit `RC_RECEIVER` con il joypad al posto della radio |
| B4 | `battery_remaining`, `current_consumed` e `BATT_CAPACITY` sulla scheda di oggi |
| B5 | Esri, con la chiave: privilegio giusto, intestazioni di cache, testo dell'attribuzione, zoom massimo nella zona di volo, se l'account gratuito chiede una carta |
| B6 | Leggibilità al sole del tema chiaro e uso della CPU del portatile con la schermata aperta |
| B7 | Al passaggio del muso oltre la verticale ATTITUDE fa saltare rollio e prua di circa 180° e riflette il beccheggio (dedotto dagli angoli di Eulero ZYX di ArduPilot, non osservato sulla scheda V4.8.0-dev): l'orizzonte deve saltare all'ultimo campione senza mostrare un assetto «a coltello» (§4). Se smentito, si corregge la regola dei 90° del §4 con la sua prova |
| B8 | La rete vera: WinHTTP non è mai stato provato contro i due servizi (proxy di sistema, HTTPS, redirect rifiutati, tempi di 5 e 10 s, intestazioni di cache lette come arrivano); il formato degli errori di Esri con una chiave sbagliata o scaduta (stato HTTP, `Content-Type`: oggi solo un corpo `application/json` conta come chiave rifiutata, ogni altro non-immagine è «tessere non valide»); la mappa dopo un riavvio con la sola cache su disco |
| B9 | Le due fasce all'unione con il joypad: dalla 0.4.8 la fascia del joypad sta nella zona degli avvisi, sopra la pagina, e non la ridispone più (il proprietario, 11/12/2026: le pagine non si devono mai muovere); la schermata di volo tiene sempre la sua cornice, e la striscia ne copre l'inizio finché c'è un avviso. Le prove coprono ogni altezza e la spazzata della zona ogni scala; la prova dell'occhio è del proprietario |

## 13. Addestramento nel simulatore

Costruito con il piano del volo, task 21-28 ([Piano_Volo.md](Piano_Volo.md), «Addestramento nel simulatore»; la ricerca è in [Ricerche/Addestramento_simulato.md](Ricerche/Addestramento_simulato.md)); l'aspetto è in `DESIGN.md`, «Vista di addestramento».

### 13.1 Dove e quando

Solo con il collegamento «Simulatore»: nel rettangolo della mappa, al posto della mappa, c'è la vista 3D del drone finto in un ambiente artificiale. Con UDP o TCP c'è sempre la mappa: la vista non esiste con una scheda vera, e nessun ostacolo, porta o confine del mondo finto si disegna sulla mappa di una scheda vera. HUD, strumenti, riquadro delle azioni e fascia dei messaggi restano dove sono e mostrano la telemetria del finto come sempre. Se la scheda video non permette la vista (wgpu assente o vista rifiutata), in cima al rettangolo c'è il perché e sotto torna la mappa.

Si pilota con il joypad, con il suo piano e i suoi cancelli (`Joypad_Sicurezza.md`): col simulatore interno il joypad scelto si attiva per il volo da solo. La vista non manda niente al veicolo; le sue sole richieste («Ricomincia», il mondo dell'esercizio, le levette in volo) vanno al veicolo finto in memoria, mai al collegamento.

### 13.2 Che cosa si vede

- **Il drone** è il figurino della Panoramica fatto in solidi, con la stessa geometria (`gc_core::figure`), il muso con la freccia «X avanti», le eliche che girano solo da armato con l'uscita sopra `MOT_PWM_MIN`. Posizione e assetto sono quelli della telemetria che la stazione riceve dal finto (GLOBAL_POSITION_INT attorno a casa, ATTITUDE), con le regole di freschezza del §3.2: senza un dato il drone non si disegna, resta l'ombra tratteggiata dell'ultima posizione nota e «Drone non visibile: …» con la ragione.
- **La quota** si legge dall'ombra a piombo sulla terra, dalla linea a piombo con una tacca ogni metro e dall'etichetta della quota sopra casa accanto al drone («—» se manca).
- **L'ambiente**, scelto con «Ambiente»: il «Campo» (area di 40 × 40 m, la piazzola e i solidi dell'esercizio) o il «Giardino» (60 × 60 m: il cortile vero del proprietario, ricostruito da una foto dall'alto e dalle foto da terra, a misure stimate e non rilevate: il vialetto di pietra a opus incertum con la piazzola a metà, il sentierino a passi, il cedro azzurro, la magnolia a più tronchi, gli alberi spogli con le foglie secche a terra, uno giallo e uno porpora, gli alberelli a capitozza, il ginepro, il lauroceraso e i rosai, le panchine in cerchio attorno all'albero con il cestino, i lampioni bassi a globo, l'area giochi con lo scivolo e la scaletta, il campo da tennis in terra rossa, la recinzione rossa, il muretto con la ringhiera bianca e la siepe secca, la strada con le auto e il lampione stradale e i palazzi attorno: le torri di mattone bruno e, oltre la strada, il condominio d'intonaco grigio-verde con i balconi; il prato è senza griglia). Ogni solido ha gli urti. Nel Giardino ci stanno gli esercizi lungo il vialetto (decollo, atterraggio di precisione, quattro direzioni, quadrato, otto); lo slalom e le porte passano la recinzione e le auto, come succederebbe dal vero. La scelta vale per tutti gli esercizi, si salva con le preferenze della schermata di volo e si cambia solo da disarmati. L'etichetta in alto dice sempre «Ambiente simulato: Campo · senza vento» (o «Giardino»): il finto non ha vento, il lato permissivo.
- **La vista**, scelta con «Vista»: «Dal posto del pilota» (di fabbrica: occhio fermo a 1,7 m d'altezza, 5 m a sud della piazzola, che ruota e stringe il campo visivo per tenere il drone grande), «Inseguimento» (dietro il drone, segue la prua) e «Dall'alto» (nord in alto). Nessuna vista entra in un solido. **Col mouse sulla scena** (09/12): trascinando col tasto sinistro l'occhio gira attorno al drone alla stessa distanza (0,3° per pixel, mai oltre 85° sopra o sotto l'orizzonte, sempre sopra la terra e fuori dai solidi), la rotella stringe o allarga il campo visivo (×1,15 a scatto, zoom da 0,5 a 6), il doppio clic torna alla vista scelta; cambiare vista azzera lo sguardo del mouse. Scelte del programma.
- **Il consiglio**: il riquadro «Consiglio joypad», con il figurino del joypad dell'utente e una frase corta su che cosa premere o muovere adesso secondo l'esercizio. È solo un consiglio. Accanto, la linguetta «Mappa tasti» mostra sullo stesso figurino Y, X, A, B, la croce e le due levette con la funzione presa dalla mappatura corrente del joypad (il modo del gesto in piccolo: tieni, due volte, con LB; «—» se il tasto non ha funzione o la mappa non si conosce), la riga che dice quando i gesti non agiscono e il tasto premuto acceso dal vivo. Un clic sceglie la linguetta, che resta in grassetto e sottolineata; alla finestra minima resta solo la frase del consiglio, perché la mappa toglierebbe dalla colonna il riquadro dei punteggi.

### 13.3 Gli esercizi

Sette, dal più facile, nel selettore «Esercizio» (`gc_core::training::syllabus`). Ognuno parte con il drone disarmato sulla piazzola e chiede un modo: di fabbrica AltHold, oppure Stabilize o «AltHold e Loiter» dal selettore «Modo». Finché la scheda finta non è nel modo richiesto la prova aspetta e non conta.

**Quale modo.** Decollo e atterraggio si fanno in AltHold; raggiunta la quota si passa a Loiter per spostarsi, perché Loiter tiene il punto con il GPS e il drone non deriva. Con «AltHold e Loiter» la prova conta in tutti e due i modi (`training::exercise::mode_counts`), e il consiglio chiede AltHold a terra e, staccati da terra e fuori dall'appoggio, il passaggio a Loiter. Senza GPS nessun modo di ArduCopter ferma la deriva (con un sensore di flusso ottico ci sarebbe FlowHold, e il F450 non lo ha): si vola in AltHold correggendo a mano. **Sul drone vero, oggi**, l'EKF non usa il GPS (HDOP alto), quindi Loiter non si usa: si vola in AltHold. Fonti e dettagli nella ricerca ([Ricerche/Addestramento_simulato.md](Ricerche/Addestramento_simulato.md) §4).

| # | Esercizio | Che cosa chiede | Che cosa misura |
|---|---|---|---|
| 1 | Decollo e hovering | salire a 2 m ± 0,5 dentro l'anello di 2 m di diametro, restarci 10 s, atterrare | tempo dentro l'anello, scarto massimo dal centro, quota massima e minima, velocità verticale all'appoggio |
| 2 | Atterraggio di precisione | da 3 m sopra un segno a 5 m, atterrare sulla piazzola | distanza dal centro (cm), velocità verticale all'appoggio, appoggio sulla piazzola |
| 3 | Le quattro direzioni del muso | 10 s nell'anello con il muso lontano, a sinistra, a destra e verso il pilota; nel secondo giro uno spostamento di 3 m e ritorno | tempo nell'anello per direzione |
| 4 | Quadrato di 10 m | quattro angoli, fermo 3 s su ognuno, a 2 m; due giri, il secondo con il muso lungo il lato | scarto medio e massimo dal lato, tempo fra gli angoli, scarto fra partenza e arrivo, scarto del muso |
| 5 | Otto attorno a due paletti | due giri, il muso lungo il percorso | scarto medio e massimo dal percorso, regolarità della velocità, scarto del muso, paletti toccati |
| 6 | Slalom | cinque paletti, andata e ritorno | paletti passati dal lato giusto, scarto medio dal passaggio ideale |
| 7 | Porte | sei porte a quote diverse in un giro chiuso davanti al pilota | porte passate, porte passate fuori ordine, tempo della prova completa |

Le misure «Dal piano» (anello, quote, soste, distanze, area) vengono dalla sezione «Gli esercizi» del piano del volo; il resto (tolleranza della prua 20°, passaggio entro 1,5 m, piazzola di 1 m di raggio, attese) è una scelta del programma, segnata così nel codice.

### 13.4 Stati e testi

| Stato | Testo | Che cosa succede |
|---|---|---|
| Modo diverso da quello richiesto | «In attesa del modo richiesto» | non conta niente; la riga «Modo richiesto: … · attuale: …» ha il triangolo ambra |
| In corso | «Prova in corso» | il riquadro dei punteggi dice «Giudizio in corso» e si riempie |
| Finita | «Prova completa» o «Prova non completa» | il riquadro «Risultato nel simulatore (prova N in questa sessione)» con i punteggi e «Tempo della prova» per la prova completa |
| Urto | «Urto: prova finita» | prova chiusa, punto dell'urto segnato. Un urto è il drone contro un solido, o contro la terra a più di 3 m/s in discesa (`CRASH_VZ_MPS`, scelta del programma) |
| Fuori dall'area | «Fuori dall'area» | prova chiusa; al finto non succede niente (la scheda vera non ha un recinto acceso) |
| Disarmato in aria | «Disarmato in volo: prova finita» | prova chiusa |
| Posizione scaduta | «Posizione scaduta: prova in pausa» | la prova aspetta e riprende quando la posizione torna |

«Ricomincia» rimette il finto disarmato sulla piazzola e riparte con lo stesso esercizio; «Esercizio successivo» passa al prossimo. Tutti e due, come il selettore dell'ambiente, sono spenti da armati («Disarma prima di ricominciare») o con l'armamento non noto («Armamento non noto: non si ricomincia»): niente teletrasporto di un drone che potrebbe volare. Se si lascia la vista (un'altra pagina, la finestra ridotta a icona) le levette e il mondo dell'addestramento si spengono nel finto (§10).

### 13.5 Che cosa non è vero

Il finto vola come ArduCopter per quanto verificato sul codice di master, ma senza vento, con il drone rigido, la terra piana e l'urto come arresto e caduta. Le costanti non misurate sul drone vero (spinta di hover, risposta dell'assetto, resistenza dell'aria, frenata in Loiter, ritardo del joypad, raggio d'urto `DRONE_RADIUS_M` 0,35 m, soglia dello schianto, `CONTACT_SINK_M` 5 cm) sono nella lista di [Verifica_volo.md](Verifica_volo.md) §6: finché non sono misurate, un risultato vale solo «nel simulatore».
