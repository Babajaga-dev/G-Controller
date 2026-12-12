# Il joypad sostituisce la radio, in sicurezza

G-Controller può far volare l'F450 con un joypad Bluetooth al posto della radio mandando MANUAL_CONTROL a ritmo fisso da un thread suo, leggendo il joypad con SDL3 su un altro thread e trasformando ogni pulsante in un comando MAVLink. La sicurezza però poggia su un fatto che rovescia l'intuizione: **per ArduCopter ogni MANUAL_CONTROL vale come un heartbeat della stazione di terra**, quindi finché G-Controller manda levette, anche al centro, nessun failsafe della scheda scatta. La perdita del joypad la deve gestire G-Controller da solo: levette al centro senza mai fermare il flusso, Loiter, e dopo 5 s RTL se il GPS è buono, altrimenti Land. I failsafe della scheda servono quando a cadere sono G-Controller, il PC o il Wi-Fi, e con i valori di fabbrica non bastano: con `FS_OPTIONS` = 16 il failsafe GCS non fa niente in AltHold, Loiter e PosHold, e con `FS_THR_ENABLE` = 0 la scheda vola per sempre con le ultime levette ricevute. Su ArduCopter 4.7.3 la configurazione giusta è `FS_THR_ENABLE` = 1 e `FS_GCS_ENABLE` = 1 (RTL, che la scheda trasforma in Land se l'RTL non è possibile), `FS_OPTIONS` = 8, `RC_OPTIONS` con il bit 0, `PILOT_THR_BHV` = 1 e `z` sempre fra 0 e 1000 con 500 a riposo. Il documento `Joypad_Sicurezza.md` ha l'impianto giusto ma tre errori di sostanza. Senza ricevente il timer del failsafe è `RC_FS_TIMEOUT` (1 s), non `RC_OVERRIDE_TIME`. Un pulsante a uomo presente non protegge da un joypad muto, perché l'ultimo stato letto resta «premuto». E i «circa 10 s» vengono da una misura su Linux: su Windows l'avviso può non arrivare mai. Il rischio residuo più grande sta nell'hardware: quali joypad diano un segnale di vita continuo con SDL3 su questo PC si sa solo provandoli.

## Ogni MANUAL_CONTROL vale come heartbeat: il lato ArduCopter 4.7.3

I fatti di questa sezione sono letti nel codice del tag `Copter-4.7.3`, l'ultima versione stabile (14/11/2026), e sono stabili. Quelli presi da `master`, che oggi si dichiara ArduCopter 4.8.0-dev e non ha ancora un ramo di rilascio, sono segnati e possono ancora cambiare ([ReleaseNotes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt#L3); [version.h di master](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/version.h)).

### Copter legge quattro assi e scarta i pulsanti

MANUAL_CONTROL (id 69) porta quattro assi normalizzati fra −1000 e 1000: `x` è il beccheggio (avanti positivo), `y` il rollio, `z` la spinta, `r` l'imbardata. Ci sono poi i pulsanti e alcuni campi di estensione ([MAVLink](https://mavlink.io/en/messages/common.html#MANUAL_CONTROL)). ArduCopter usa solo i quattro assi. **Se `z` è negativo scarta l'intero pacchetto** («Copter doesn't do negative thrust»). Altrimenti trasforma `y` nell'override del rollio, `x` (invertito) in quello del beccheggio, `z` fra 0 e 1000 nel gas e `r` nell'imbardata. `buttons`, `buttons2` e le estensioni non vengono mai letti ([GCS_MAVLink_Copter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/GCS_MAVLink_Copter.cpp#L867-L880)). I pulsanti li usa solo ArduSub, che li lega a funzioni con i parametri `BTNn_FUNCTION` ([joystick.cpp di ArduSub](https://github.com/ArduPilot/ardupilot/blob/master/ArduSub/joystick.cpp#L49-L111)). Il pacchetto passa solo se il mittente ha un sysid da stazione di terra e se `target` coincide con `MAV_SYSID`. Il componente (190 per G-Controller) non si controlla. Subito dopo la scheda chiama `sysid_mygcs_seen`, con il commento che un MANUAL_CONTROL «is considered to be a 'heartbeat' from the ground station for failsafe purposes» ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L7437-L7457)).

Da qui vengono tre regole di codifica per G-Controller. `target` si prende dal sysid dell'HEARTBEAT della scheda. `z` si limita sempre a 0..1000, con 500 a riposo: un solo `z` negativo fa sparire anche rollio, beccheggio e imbardata, e una serie di pacchetti scartati sembra alla scheda un flusso morto. Infine si mandano sempre tutti e quattro gli assi. Il valore INT16_MAX («asse non valido») produce un override nullo ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L7420-L7435)), e senza ricevente il canale tiene il valore che aveva prima ([RC_Channel.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/RC_Channel/RC_Channel.cpp#L302-L320)): uno stato nascosto che non deve esistere.

La scala è lineare fra `RCn_MIN` e `RCn_MAX` e non usa `RCn_TRIM`. Con i valori di fabbrica 1100/1900 un'unità vale 0,4 µs su rollio, beccheggio e imbardata e 0,8 µs sul gas. La zona morta di fabbrica di Copter, 20 µs sui primi tre canali e 30 µs sul gas ([radio.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/radio.cpp#L7-L18)), vale quindi circa ±50 unità. Una levetta al centro cade su (MIN+MAX)/2: **`RCn_TRIM` va tenuto a metà, 1500**, altrimenti il joypad fermo si legge come una levetta spostata. MANUAL_CONTROL segue `RCMAP_*` da solo e non può toccare né il canale dei modi né i canali ausiliari. Per questo è preferibile a RC_CHANNELS_OVERRIDE, il messaggio che usa Mission Planner: con gli override dei canali la documentazione avverte che il modo di volo può cambiare senza volerlo ([ArduPilot dev](https://ardupilot.org/dev/docs/mavlink-rcinput.html)). Il ritorno è garantito: la scheda manda RC_CHANNELS con i valori che sta usando davvero, override compresi ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L2165-L2180)). Quell'eco è ciò che le levette a schermo devono mostrare. I valori locali del joypad compaiono solo in una diagnostica con un'etichetta chiara.

### La 4.7 ha rinominato i parametri che servono

Nella 4.7 il sysid, il sysid della GCS e le frequenze dei flussi sono passati ai parametri `MAV_` ([ReleaseNotes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt#L1020)). `SYSID_THISMAV` è diventato `MAV_SYSID`, `SYSID_MYGCS` è diventato **`MAV_GCS_SYSID`**, e la scheda li converte all'avvio ([Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L1296-L1297)); i vecchi `SRn_*` sono diventati `MAVn_*`. `MAV_GCS_SYSID` vale 255 di fabbrica, quindi coincide già con G-Controller, e decide da chi si accettano failsafe GCS, override e controllo manuale. Il bit 0 di `MAV_OPTIONS` fa accettare MAVLink solo da quei sysid ([GCS.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS.cpp#L44-L65)). `ARMING_CHECK` è stato sostituito da **`ARMING_SKIPCHK`**, con la logica rovesciata: si elencano i controlli da saltare, e 0 non salta niente ([ReleaseNotes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt#L685-L693); [AP_Arming.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/AP_Arming/AP_Arming.cpp#L195-L201)). I parametri del pilota sono passati ai metri: `PILOT_SPEED_UP` è diventato **`PILOT_SPD_UP`**, `PILOT_ACCEL_Z` è diventato `PILOT_ACC_Z` e `PILOT_TKOFF_ALT` è diventato `PILOT_TKO_ALT_M` ([Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L1327-L1329)); Loiter usa `LOIT_SPEED_MS`. G-Controller deve quindi usare i nomi che la scheda dichiara e convertire le unità (cm/s prima, m/s dopo), mai nomi scritti a mano per una sola versione.

### «RC not found» si cura facendo partire il flusso

Il controllo prima dell'armamento «RC not found» scatta solo se `FS_THR_ENABLE` ≠ 0 e se dall'avvio la scheda non ha mai visto né una ricevente né un override ([AP_Arming_Copter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/AP_Arming_Copter.cpp#L95-L125)). La cura non è spegnere i controlli ma **far partire MANUAL_CONTROL prima di armare**: il primo override accettato chiude il controllo, che diventa una prova da capo a capo del collegamento. «RC not calibrated», il messaggio citato dalla pagina del joystick, non esiste nei sorgenti di `AP_Arming.cpp` dalla 4.0 alla 4.7.3. I controlli veri chiedono `RCn_MIN` ≤ 1300, `RCn_MAX` ≥ 1700 e MIN ≤ TRIM ≤ MAX ([AP_Arming.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/AP_Arming/AP_Arming.cpp#L2027-L2052); [AP_Arming.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/AP_Arming/AP_Arming.cpp#L876-L926)), e **i valori di fabbrica 1100/1900/1500 li passano**. Il trucco 1101/1901 della documentazione è innocuo ma inutile, e la stessa pagina avverte di non fare mai la calibrazione della radio con il joystick ([wiki joystick](https://ardupilot.org/copter/docs/common-joystick.html)).

`ARMING_SKIPCHK` resta 0. La pagina sul volo con la sola GCS consiglia di saltare il controllo RC, ma parla di volo senza joystick ([wiki GCS-only](https://ardupilot.org/copter/docs/common-gcs-only-operation.html)); con un joypad i controlli RC sono proprio quelli utili. All'armamento, anche da GCS, la scheda rifiuta rollio, beccheggio o imbardata non neutri e, se il controllo del gas è attivo, un gas non a zero. Il bit 6 di `RC_OPTIONS` salterebbe il primo controllo e va lasciato spento ([AP_Arming.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/AP_Arming/AP_Arming.cpp#L810-L874)). Un effetto tocca il codice esistente. In `G-Controller/crates/gc-core/src/checks.rs` il pezzo «radio» segna come «da fare» i canali 1-4 ancora a 1100/1900 e chiede un segnale radio. Con il joypad al posto della radio quei valori sono quelli giusti, e il controllo va riscritto quando il pezzo diventa quello del joypad.

### Senza ricevente il timer è RC_FS_TIMEOUT, e i valori di fabbrica tradiscono

Quando MANUAL_CONTROL smette di arrivare, `read_input()` non trova niente di nuovo e nessun canale si aggiorna: **la scheda continua a volare con le ultime levette ricevute** ([RC_Channels.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/RC_Channel/RC_Channels.cpp#L88-L112)). Dopo `RC_FS_TIMEOUT` (1 s di fabbrica, regolabile dalla 4.4, [ReleaseNotes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt#L2760)) scatta il failsafe radio. Scatta però solo se `FS_THR_ENABLE` ≠ 0 e se la scheda è armata o ha già visto un ingresso ([radio.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/radio.cpp#L92-L133)). Da quel momento le levette valgono zero (inclinazione, velocità, imbardata e salita nulle) e parte l'azione di `FS_THR_ENABLE` ([mode.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/mode.cpp#L558-L600)). La pagina del joystick dice che senza radio è `RC_OVERRIDE_TIME` a fissare il tempo del failsafe ([wiki joystick](https://ardupilot.org/copter/docs/common-joystick.html)), ma **il codice della 4.7.3 la smentisce**. Il timer parte dall'ultimo ingresso nuovo e usa `RC_FS_TIMEOUT`. `RC_OVERRIDE_TIME` (3 s) decide solo se resta il valore dell'override o il valore precedente del canale, che sono uguali. Va comunque lasciato positivo, perché 0 spegne del tutto gli override ([RC_Channels_VarInfo.h](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/RC_Channel/RC_Channels_VarInfo.h#L84-L90)).

Il failsafe GCS è il secondo strato, e di fabbrica non protegge. L'ora dell'ultimo contatto con la GCS si rinfresca con HEARTBEAT, MANUAL_CONTROL e RC_CHANNELS_OVERRIDE ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L4338-L4345)). `FS_GCS_ENABLE` vale 0 di fabbrica e `FS_GCS_TIMEOUT` 5 s. **`FS_OPTIONS` vale 16, cioè il bit 4 «continua se il pilota ha il comando»** ([Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L831-L838)). Con quel bit acceso, in un modo non automatico come AltHold, Loiter o PosHold, il failsafe GCS annuncia «GCS Failsafe - Continuing Pilot Control» e non fa niente ([events.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/events.cpp#L163-L232)). Prima azzera gli override, ma senza rileggere i canali, che quindi restano fermi ([RC_Channels.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/RC_Channel/RC_Channels.cpp#L127-L136)). Ne esce il caso peggiore: **con `FS_THR_ENABLE` = 0 e `FS_OPTIONS` di fabbrica, un collegamento morto lascia il drone sulle ultime levette per sempre**. Nel 2020 un utente di Copter 4.0 lo raccontava così: il drone «would stay on the last command» ([Discourse](https://discuss.ardupilot.org/t/joystick-disconnection-big-risk/55809)). La pagina sul volo con la sola GCS suggerisce proprio `FS_THR_ENABLE` = 0 se non si vuole un failsafe quando il joystick si guasta ([wiki GCS-only](https://ardupilot.org/copter/docs/common-gcs-only-operation.html)). Per questo drone è il consiglio da non seguire.

La configurazione giusta mette d'accordo le due protezioni. Con **`FS_THR_ENABLE` = 1** e **`FS_GCS_ENABLE` = 1** entrambe chiedono RTL, e l'azione RTL passa per `set_mode_RTL_or_land_with_pause`, cioè RTL, oppure Land se l'RTL non è possibile ([events.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/events.cpp#L485-L520)). È la politica scelta dall'utente, portata sulla scheda. Attenzione ai numeri: i due parametri non usano la stessa tabella. Land è 3 in `FS_THR_ENABLE` e 5 in `FS_GCS_ENABLE` ([Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L124-L129); [Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L96-L101)), quindi «stessa azione» non vuol dire «stesso numero». **`FS_OPTIONS` = 8** spegne il bit 4 e accende il bit 3, così un atterraggio in corso continua invece di diventare un RTL ([events.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/events.cpp#L13-L88)). `FS_GCS_TIMEOUT` resta 5 s, più lungo di `RC_FS_TIMEOUT`, perché agisca prima il failsafe radio. `FS_THR_VALUE` resta 975: con MANUAL_CONTROL il gas più basso vale esattamente `RC3_MIN` (1100), e `z` = 0 non lo fa mai scattare.

| Tempo dalla perdita del Wi-Fi | Cosa fa la scheda (4.7.3, parametri consigliati) | Cosa vede G-Controller quando il collegamento torna |
|---|---|---|
| da 0 a 1 s | vola con le ultime levette ricevute | niente |
| circa 1 s (`RC_FS_TIMEOUT`) | failsafe radio: levette a zero, RTL (Land senza posizione valida) | HEARTBEAT con `system_status` CRITICAL, STATUSTEXT «Radio Failsafe», modo RTL |
| circa 5 s (`FS_GCS_TIMEOUT`) | failsafe GCS con la stessa azione, quindi nessun cambio | STATUSTEXT del failsafe GCS |
| ritorno del collegamento | failsafe chiuso, modo **non** ripristinato | «Cleared»; il pilota riprende con un pulsante di modo |

Lo stato CRITICAL nell'HEARTBEAT copre ogni failsafe attivo ([GCS_MAVLink_Copter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/GCS_MAVLink_Copter.cpp#L67-L72)). Il sensore RC_RECEIVER di SYS_STATUS è sano solo fuori dal failsafe radio ([GCS.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS.cpp#L615-L622)). A terra e armata la scheda disarma; da disarmata non fa niente ([events.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/events.cpp#L463-L482); [wiki radio failsafe](https://ardupilot.org/copter/docs/radio-failsafe.html)). Dalla 4.7, durante il failsafe radio, la scheda rifiuta Stabilize, Acro, Drift e Turtle ([ReleaseNotes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt#L734)). Questi tempi sono letti dal codice e non misurati: vanno confermati in SITL.

### Con il gas a molla si vola solo in AltHold, Loiter e PosHold

La levetta del gas di un joypad ha la molla: lasciata, torna a metà. In AltHold, Loiter e PosHold la metà vuol dire «tieni la quota». Fra metà − `THR_DZ` e metà + `THR_DZ` la salita richiesta è zero; sopra e sotto cresce in modo lineare fino a `PILOT_SPD_UP` e `PILOT_SPD_DN`, 2,5 m/s di fabbrica ([Attitude.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Attitude.cpp#L69-L112); [Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L1136-L1170)). Il parametro che rende coerente il tutto è **`PILOT_THR_BHV` = 1**, «feedback from mid stick», pensato proprio per le radio con il gas a molla ([Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L53-L58)). Dalla 4.2 toglie il controllo «gas a zero» all'armamento ([ReleaseNotes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt#L3330)). Fa anche contare la levetta al centro come «gas basso» per il disarmo automatico dopo l'atterraggio ([motors.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/motors.cpp#L11-L58)). Senza quel bit l'armamento con la levetta al centro fallisce, e dopo un atterraggio il drone non si disarma mai da solo. Resta attivo il controllo che rifiuta l'armamento con la levetta sopra la banda, «Throttle too high» ([AP_Arming_Copter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/AP_Arming_Copter.cpp#L617-L640)).

Stabilize va tolto dai pulsanti di questo drone, per quattro motivi. Al centro dà circa la spinta del volo stazionario senza tenere la quota ([mode.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/mode.cpp#L975-L1000)). Per armare vuole il gas a zero: il pilota deve tenere la levetta in basso, e i motori rispondono appena la lascia. Un failsafe con il gas a zero disarma in aria ([events.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/events.cpp#L463-L482)). E dalla 4.7 in Stabilize non si entra durante il failsafe radio. Il decollo diventa una sequenza semplice. Si sceglie AltHold, Loiter o PosHold e si aspetta la conferma dall'HEARTBEAT. Si arma con tutte le levette al centro. Poi, entro `DISARM_DELAY` (10 s), si porta il gas sopra la banda, oppure si manda MAV_CMD_NAV_TAKEOFF con `param3` = 1, il valore che lo fa accettare anche ai modi del pilota ([GCS_MAVLink_Copter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/GCS_MAVLink_Copter.cpp#L611-L629)). Con `PILOT_TKO_ALT_M` > 0 il decollo dato col gas sale da solo fino a quella quota.

Due dettagli di Loiter contano per la sicurezza. Il codice della 4.7.3 dà `LOIT_SPEED_MS` = **12,5 m/s** di fabbrica ([AC_Loiter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/AC_WPNav/AC_Loiter.cpp#L8-L25)), mentre la pagina di Loiter dice 5 m/s ([wiki Loiter](https://ardupilot.org/copter/docs/loiter-mode.html)). Vale il codice, e con un Wi-Fi di portata limitata conviene abbassarlo. Inoltre Loiter non frena di colpo. Con le levette al centro aspetta `LOIT_BRK_DELAY` (1 s) e poi frena entro i limiti di `LOIT_BRK_ACC_M` e `LOIT_BRK_JRK_M` ([AC_Loiter.cpp di master](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AC_WPNav/AC_Loiter.cpp)). Lo spazio d'arresto dopo una perdita del joypad dipende da questi valori.

### Cosa cambia nella 4.8-dev

In `master` (4.8-dev, può ancora cambiare) il gestore di MANUAL_CONTROL di Copter è invariato, e il controllo del `target` passa per `mavlink_msg_get_target_system` ([GCS_Common.cpp di master](https://github.com/ArduPilot/ardupilot/blob/master/libraries/GCS_MAVLink/GCS_Common.cpp#L7811-L7832)). Tre differenze toccano il progetto. Il failsafe sul valore del gas confronta con `<=` invece che con `<` ([radio.cpp di master](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/radio.cpp)). A terra il failsafe radio disarma solo se l'azione impostata non è «nessuna» ([events.cpp di master](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/events.cpp)). `RC_OPTIONS` guadagna il bit 14, che cancella gli override a ogni movimento delle levette di una radio vera e quindi serve solo con una ricevente ([RC_Channels_VarInfo.h di master](https://github.com/ArduPilot/ardupilot/blob/master/libraries/RC_Channel/RC_Channels_VarInfo.h#L96)). `FS_OPTIONS` resta 16 di fabbrica anche lì ([Parameters.cpp di master](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/Parameters.cpp#L782)). Nessuna di queste differenze cambia le raccomandazioni del rapporto, ma ricorda che G-Controller deve rileggere parametri e testi dalla scheda invece di presumerli.

## SDL3 legge il joypad in secondo piano, ma vuole un thread suo

La scelta di SDL3 fatta dall'utente è anche la migliore fra le opzioni esaminate. gilrs, l'alternativa in puro Rust, usa di fabbrica Windows.Gaming.Input, che **consegna i dati solo se una finestra del processo ha il fuoco** ([docs.rs gilrs](https://docs.rs/gilrs/latest/gilrs/)). Per un comando di volo vuol dire che un clic su un'altra finestra ferma le levette. Il ramo XInput di gilrs legge anche in secondo piano, ma solo joypad di tipo Xbox, al massimo quattro ([Microsoft XInput](https://learn.microsoft.com/en-us/windows/win32/xinput/getting-started-with-xinput)). SDL3 ha i driver HIDAPI per DualSense, DS4, Xbox e 8BitDo, legge batteria e vibrazione, e legge in secondo piano se glielo si chiede. QGroundControl è passato a SDL3 e accende quella lettura con il commento «critical for ground stations» ([QGC SDLJoystick.cc](https://api.qgroundcontrol.com/master/SDLJoystick_8cc_source.html)).

Per Rust ci sono due crate. `sdl3` 0.23.0 avverte nel README «Expect some bugs and missing features» ([sdl3-rs](https://github.com/vhspace/sdl3-rs)). `sdl3-sys` 0.7.3 copre SDL dalla 3.2.0 alla 3.4.20 e di fabbrica si collega a una libreria condivisa `SDL3`; il collegamento statico esiste, ma «SDL doesn't recommend doing this» ([docs.rs sdl3-sys](https://docs.rs/crate/sdl3-sys/latest)). La strada giusta è quella già decisa: **un involucro sottile di G-Controller sopra `sdl3-sys`**, con la `SDL3.dll` ufficiale della stessa versione dei binding accanto all'eseguibile nell'MSI. Va nell'MSI anche una copia fissata di `gamecontrollerdb.txt`, più un file utente che la sovrascrive, come fa QGC, che evita `SDL_ReloadGamepadMappings` perché riporterebbe alle mappe di fabbrica ([QGC SDLJoystick.cc](https://api.qgroundcontrol.com/master/SDLJoystick_8cc_source.html); [SDL_GameControllerDB](https://github.com/mdqinc/SDL_GameControllerDB)). Le mappature del pilota (asse → funzione, inversione, curve, pulsanti → azioni) restano nella configurazione di G-Controller, una per GUID del joypad. L'assegnazione «muovi il comando che vuoi» lavora sugli assi grezzi di `SDL_Joystick` partendo da una fotografia a riposo, così funziona anche con i joypad che non hanno una mappa.

I suggerimenti si impostano prima dell'avvio di SDL, partendo dall'insieme di QGC. **`SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS` = 1, che di fabbrica è 0** ([SDL3 wiki](https://wiki.libsdl.org/SDL3/SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS)). `SDL_HINT_JOYSTICK_THREAD` = 1, che su Windows sposta la scoperta dei joypad su un thread di SDL ([SDL3 wiki](https://wiki.libsdl.org/SDL3/SDL_HINT_JOYSTICK_THREAD)). RawInput e i driver HIDAPI per PS4, PS5, Xbox e 8BitDo. E `SDL_HINT_JOYSTICK_ENHANCED_REPORTS` = 1, che serve per la vibrazione dei PlayStation via Bluetooth. Quest'ultimo però non si spegne senza riaccendere il joypad e rompe DirectInput per le altre applicazioni che non usano SDL ([SDL3 wiki](https://wiki.libsdl.org/SDL3/SDL_HINT_JOYSTICK_ENHANCED_REPORTS)). Per un joypad dedicato al volo è accettabile, purché le istruzioni lo dicano.

Il punto aperto è il thread. Nei binding `Sdl` non è `Send` e «represents the main thread», perché `SDL_PumpEvents()` «may only be called on the main thread» ([docs.rs sdl3::Sdl](https://docs.rs/sdl3/latest/sdl3/struct.Sdl.html)). Il thread principale però lo tiene eframe, che ridisegna solo quando serve: legare la lettura delle levette ai fotogrammi dell'interfaccia sarebbe sbagliato. La prova sul PC deve quindi confermare una cosa precisa: SDL3, avviato senza il sottosistema video dentro un `std::thread` e aggiornato da lì con `SDL_UpdateGamepads`, vede collegamenti, scollegamenti e dati in secondo piano. Se non li vede, la strada da provare è invertire i ruoli, con SDL sul thread principale e l'interfaccia su un altro, se eframe lo permette su Windows. È un'ipotesi da verificare, non un fatto letto.

Il Bluetooth non è il collo di bottiglia della latenza. Misure su Windows 11 danno al **DualSense via Bluetooth circa 5-6 ms di media e circa 800 rapporti al secondo**, con un massimo di 17 ms ([Gamepadla DualSense](https://gamepadla.com/sony-dualsense.html)). Il **joypad Xbox Series via Bluetooth** sta su **circa 12-13 ms e 111-133 Hz**, con un massimo di 21 ms ([Gamepadla Xbox](https://gamepadla.com/xbox-core-controller.html)). L'8BitDo Ultimate 2C via Bluetooth misura 14,7 ms e al massimo 100 Hz ([Gamepadla 8BitDo](https://gamepadla.com/versus/8bitdo-ultimate-2c-bluetooth_vs_sony-dualsense.html)). Sommando campionamento e invio a 50 Hz si resta sotto i 50 ms circa prima del Wi-Fi: va bene per i modi assistiti, non per il volo acrobatico. Sull'8BitDo via Bluetooth le recensioni sono discordi, e alcune consigliano su PC il ricevitore a 2,4 GHz ([PCWelt](https://www.pcwelt.de/article/1947419/test-8bitdo-ultimate-bluetooth-controller.html)).

Il rischio vero del Bluetooth è lo scollegamento silenzioso. Su Linux uno sviluppatore che guidava una carrozzina con un joypad Bluetooth ha visto arrivare l'evento di scollegamento **circa 10 s dopo aver tolto la batteria**. Il joypad ha rifiutato un tempo di supervisione più corto, e il manutentore di BlueZ ha sconsigliato il Bluetooth classico per comandare qualsiasi cosa ([linux-bluetooth](https://lore.kernel.org/all/CAGssATiZsC28X06aVQDTO=8va-0dtoe-1a2Mi6JZv4P9UMdGqg@mail.gmail.com/)). Per Windows non c'è un valore autorevole, solo segnalazioni di dispositivi spenti che Windows crede ancora collegati ([Microsoft Support](https://support.microsoft.com/windows/bluetooth-keeps-disconnecting-in-windows-81a9cb1e-d15c-4e72-b025-cc0d992dca9f)). Non basta neppure guardare se arrivano dati. Con XInput il numero del pacchetto avanza solo quando lo stato cambia, quindi un pilota fermo e un joypad muto si vedono uguali ([Microsoft XInput](https://learn.microsoft.com/en-us/windows/win32/xinput/getting-started-with-xinput)). Il DualSense, con il suo ritmo alto di rapporti, è il candidato migliore per un segnale di vita, ma che i rapporti arrivino anche a levette ferme, per lui come per gli altri modelli, lo dirà la prova. La batteria si legge con `SDL_GetGamepadPowerInfo`, che dà una percentuale, oppure −1 se non è nota, e avverte di non prenderla mai «as absolute truth» ([SDL3 wiki](https://wiki.libsdl.org/SDL3/SDL_GetGamepadPowerInfo)). La vibrazione (`SDL_RumbleGamepad`, [SDL3 CategoryGamepad](https://wiki.libsdl.org/SDL3/CategoryGamepad)) è solo un avviso in più, perché manca proprio quando il joypad non c'è.

## La guida morbida sta in quattro passi, perché il resto lo fa la scheda

ArduCopter leviga già i comandi. Rollio e beccheggio passano per un modello di comando con costante di tempo `ATC_INPUT_TC`, 0,15 s di fabbrica nel codice di `master` ([AC_AttitudeControl.cpp di master](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AC_AttitudeControl/AC_AttitudeControl.cpp)); il valore della 4.7.3 si legge dalla scheda. La salita è limitata da `PILOT_ACC_Z` (2,5 m/s²) e passa per la banda `THR_DZ`. Rollio, beccheggio e imbardata hanno una zona morta assiale di 20 µs ([radio.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/radio.cpp#L7-L18)). Loiter limita accelerazione e strappo in frenata. Un filtro passa-basso pesante in G-Controller aggiungerebbe solo ritardo sopra tutto questo. **G-Controller fa quindi quattro cose: una zona morta calibrata, un'expo cubica, una scala di sensibilità e la compensazione delle zone morte della scheda**, senza filtri e senza limiti di velocità sulle levette.

| Passo | Cosa fa | Valori |
|---|---|---|
| 1. Lettura | assi di SDL3 normalizzati a −1..1, nessun filtro della libreria | — |
| 2. Calibrazione | centro e corsa di ogni asse; rumore a riposo misurato per 2 s | zona morta interna = rumore massimo × 1,3, fra 0,05 e 0,25; esterna 0,02-0,05 *(scelte della procedura)* |
| 3. Zona morta | levetta destra (beccheggio e rollio): radiale scalata; levetta sinistra (salita e imbardata): assiale scalata | — |
| 4. Expo | y = (1 − e)·x + e·x³ | e = 0,3 in Normale e 0,5 in Cine su rollio e beccheggio; **0 sulla salita**; 0 sull'imbardata se `PILOT_Y_EXPO` ≠ 0, altrimenti 0,3 *(scelte della procedura)* |
| 5. Sensibilità | scala del modo di guida | Cine 0,5, Normale 1,0, cambio con rampa di 0,5 s *(scelte della procedura)* |
| 6. Compensazione | l'uscita diversa da zero parte appena oltre la zona morta della scheda | `RCn_DZ`, `THR_DZ`, `RCn_MIN/MAX` letti dalla scheda |
| 7. Codifica | x, y, r in −1000..1000; z in 0..1000, 500 a riposo | limiti fissi |
| 8. Invio | MANUAL_CONTROL a ritmo costante, anche con le levette ferme | 50 Hz *(scelta della procedura)* |

La forma delle zone morte viene dai videogiochi. Quella assiale fa scattare la levetta verso gli assi, quella radiale semplice salta da zero al bordo. Quella **radiale scalata**, (m − d)/(1 − d) con la direzione conservata, è la forma consigliata ([Sutphin](https://www.gamedeveloper.com/business/doing-thumbstick-dead-zones-right); [Minimuino](https://github.com/Minimuino/thumbstick-deadzones)), anche da Microsoft, che per XInput dà come valori prudenti 0,24 e 0,265 ([Microsoft XInput](https://learn.microsoft.com/en-us/windows/win32/xinput/getting-started-with-xinput)). In Loiter la levetta destra comanda una traslazione, e la radiale tiene morbide le diagonali. La sinistra porta due assi indipendenti, e lì l'assiale evita che la salita sporchi l'imbardata. QGC, il riferimento più completo, usa invece una zona morta assiale e un'expo cubica con il massimo al 50 % ([QGC Joystick.cc](https://raw.githubusercontent.com/mavlink/qgroundcontrol/master/src/Joystick/Joystick.cc)): G-Controller ne riprende l'expo, non la zona morta.

Due regole evitano la doppia levigatura. La prima: niente expo sulla salita, perché la pagina di AltHold avverte che un'expo sulla radio «directly increases the size of the Alt Hold throttle dead band» ([wiki AltHold](https://ardupilot.org/copter/docs/altholdmode.html)). La seconda: niente expo sull'imbardata se la scheda ne ha già una, cioè con `PILOT_Y_EXPO` ≠ 0 (0 di fabbrica nel `config.h` di `master`, [config.h di master](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/ArduCopter/config.h)). La compensazione va per ultima, dopo la curva, perché la zona morta della scheda viene subito dopo: messa in fondo, la compensazione la cancella esattamente e lascia intatta la curva; messa prima, la curva piegherebbe anche lo scalino. Le zone morte che si sommano sono un problema noto anche fra Steam e i giochi ([Steam, segnalazioni di utenti](https://steamcommunity.com/app/1675200/discussions/0/4208120159999890212)). Per la salita vale z = 500 ± (`THR_DZ` + (500 − `THR_DZ`)·|v|). Il pilota sente così una sola zona morta, e la fascia morta fra il 40 e il 60 % di AltHold sparisce dalla sensazione della levetta. Si compensa esattamente il valore letto dalla scheda, mai di più, per non scoprire la deriva delle levette.

I limiti di velocità servono solo nei passaggi discreti: una rampa di 0,5 s cambiando fra Cine e Normale e una rampa da neutro di 0,4 s alla ripresa del comando *(scelte della procedura)*. Un passa-basso del primo ordine con τ ≤ 30 ms si accende solo per un joypad rumoroso oltre la zona morta. Una soglia di 0,01-0,02 serve solo a tenere ferma la visualizzazione *(scelte della procedura)*. La guida davvero «cinematografica» si ottiene con i parametri della scheda: `ATC_INPUT_TC` più alto, `LOIT_SPEED_MS`, `PILOT_SPD_UP` e `LOIT_BRK_JRK_M` più bassi. Se G-Controller li offre, li scrive solo con una conferma esplicita e mostra i valori riletti. Il modo Cine di sola GCS (scala 0,5, expo 0,5) non scrive niente sulla scheda ed è sicuro. ArduSub ha un precedente, un pulsante che porta il guadagno fra il 50 % e il 100 %. La sua funzione «input hold», che mantiene le levette dove sono, invece non va copiata: con il joypad perso continuerebbe a spingere ([ArduSub buttons](https://ardupilot.org/sub/docs/buttons.html)).

MANUAL_CONTROL è anche il segnale di vita verso la scheda, quindi parte a ritmo fisso anche con le levette ferme. QGC usa 25 Hz e scende a 5 Hz quando il joystick è fermo ([QGC Joystick docs](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/joystick.html); [QGC Joystick.SettingsGroup.json](https://github.com/mavlink/qgroundcontrol/blob/master/src/Settings/Joystick.SettingsGroup.json#L41-L71)). **50 Hz costanti** *(scelta della procedura)* danno 50 pacchetti dentro il secondo di `RC_FS_TIMEOUT` e 20 ms di quantizzazione, con circa 30 byte a pacchetto. UDP va bene: ogni pacchetto porta lo stato completo e vince l'ultimo, quindi i pacchetti vecchi dopo un blocco si buttano invece di recuperarli. L'HEARTBEAT a 1 Hz resta su un timer suo, come già fa il collegamento di G-Controller. Sul Pi il risparmio energetico del Wi-Fi porta il ping da meno di 1 ms a circa 280 ms. Va spento in modo permanente nella configurazione di NetworkManager (`wifi.powersave = 2`), perché uno script all'avvio non basta ([ctrl.blog](https://www.ctrl.blog/entry/linux-wifi-dpm-latency)). I flussi verso il PC si chiedono con SET_MESSAGE_INTERVAL dopo ogni ricollegamento, perché le note della 4.7 dicono che le frequenze richieste non si salvano più ([ArduPilot dev](https://ardupilot.org/dev/docs/mavlink-requesting-data.html); [ReleaseNotes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt#L814)). Per l'eco basta RC_CHANNELS a 5 Hz. A schermo, il comando di salita si calcola da `z`, `THR_DZ` e `PILOT_SPD_UP/DN` letti dalla scheda e si mostra accanto alla velocità verticale misurata da VFR_HUD. La curva si disegna con un punto vivo grezzo e uno sagomato, come nella guida dell'Airpeak di Sony ([Sony Airpeak](https://helpguide.sony.net/airpeak/arss1/v1/en/contents/TP1000524574.html)).

## I pulsanti diventano comandi MAVLink, con un gesto che pesa quanto il rischio

Poiché ArduCopter ignora i pulsanti di MANUAL_CONTROL, ogni pulsante è un'azione di G-Controller che diventa un comando. I modi passano per MAV_CMD_DO_SET_MODE con `param1` = 1 (modo personalizzato) e `param2` = numero del modo. La scheda risponde con COMMAND_ACK ACCEPTED o FAILED, mentre il vecchio messaggio SET_MODE non risponde ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L2878-L2922)). I numeri sono AltHold 2, Loiter 5, RTL 6, Land 9, PosHold 16, Brake 17 e SmartRTL 21 ([Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L149-L152)). L'armamento usa MAV_CMD_COMPONENT_ARM_DISARM. (1, 0) arma con tutti i controlli e (0, 0) disarma, e **Copter rifiuta il disarmo da GCS mentre vola** ([AP_Arming_Copter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/AP_Arming_Copter.cpp#L790-L802)). Il valore 2989 in `param2` forza l'armamento; il 21196 salta anche i controlli del disarmo, quindi spegne i motori in aria ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L5240-L5266)). QGC usa proprio il 21196 per il suo «Emergency Stop» ([QGC Vehicle.cc](https://github.com/mavlink/qgroundcontrol/blob/master/src/Vehicle/Vehicle.cc#L2129-L2136)). Il 2989 non va mai su un pulsante. Il decollo a un tasto è MAV_CMD_NAV_TAKEOFF con `param3` = 1. Le funzioni ausiliarie (trim automatico, fotocamera, pinza) passano per MAV_CMD_DO_AUX_FUNCTION con il numero di `RCx_OPTION`, senza nessun canale ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L3170-L3183)). Così non serve RC_CHANNELS_OVERRIDE sui canali ausiliari, che la documentazione sconsiglia e che può far fallire i controlli dell'armamento.

Su UDP si possono perdere sia il comando sia la risposta. Senza COMMAND_ACK entro 300-500 ms G-Controller ritenta, al massimo 2-3 volte, aumentando `confirmation` *(scelte della procedura)*. Con FAILED non ritenta e mostra il motivo dallo STATUSTEXT. Il modo a schermo resta «in attesa» finché l'HEARTBEAT non lo conferma: nessun nome di modo che la scheda non abbia detto. I comandi, a differenza del controllo manuale, non sono filtrati per sysid. L'unica difesa della scheda contro un altro dispositivo sul Wi-Fi che manda armamenti o modi è **il bit 0 di `MAV_OPTIONS`** ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L7178-L7201)), da accendere se nessun altro mittente deve comandare il drone.

Il gesto si sceglie dal rischio, come fanno i droni commerciali. DJI accende e spegne i motori con una combinazione delle due levette e, di fabbrica, permette lo spegnimento in volo solo nelle emergenze; l'atterraggio automatico chiede una pressione tenuta come conferma ([manuale DJI Air 3](https://www.manualslib.com/manual/3138508/Dji-Air-3.html?page=25)). Sony Airpeak ferma i motori con le due levette tenute almeno 0,5 s, e lasciarle prima annulla ([Sony Airpeak](https://helpguide.sony.net/airpeak/arss1/v1/en/contents/TP1000431240.html)). QGC ammette combinazioni di più pulsanti ([QGC Joystick.cc](https://raw.githubusercontent.com/mavlink/qgroundcontrol/master/src/Joystick/Joystick.cc)). Le linee guida Xbox chiedono di poter rimappare tutto, invertire ogni asse e regolare la sensibilità almeno del 50 %. Chiedono anche di evitare tenute e combinazioni quando si può, ma accettano tenute sotto i 3 s ([XAG 107](https://learn.microsoft.com/en-us/gaming/accessibility/xbox-accessibility-guidelines/107)). Ne vengono quattro classi *(scelte della procedura)*. **Critica** (spegnere i motori): solo una combinazione di due pulsanti tenuta 1 s, mai una pressione singola, con un'alternativa a schermo che chiede conferma. **Alta** (armare, disarmare, RTL, Land, riprendere il comando): una tenuta di 1-1,5 s con una corona che si riempie. **Media** (cambi di modo, Cine/Normale): una pressione che agisce al rilascio. **Bassa** (fotocamera, display): anche doppia pressione o ripetizione, sapendo che la doppia pressione ritarda di 250-300 ms la singola. Nessuna azione che «mantiene» le levette.

L'editor delle mappe disegna il joypad con i richiami sui due lati, uniti da linee, e assegna con «premi il comando», annullabile con Esc o dopo 5 s. Segnala i conflitti: stesso pulsante e stesso gesto per due azioni, una pressione singola su un pulsante che ha anche la doppia, un pulsante di una combinazione critica che ha anche un'azione sua. Offre profili pronti e un ripristino che elenca cosa cambia. Rifiuta di salvare un profilo in cui l'azione critica manca o è una pressione singola, e diventa di sola lettura mentre la scheda è armata. La schermata di prova mostra i punti grezzi e sagomati, la curva con il punto vivo, le zone morte di G-Controller e della scheda, le luci dei pulsanti e l'ultimo gesto riconosciuto. Ha una prova a secco che non manda niente, permessa solo a scheda disarmata o scollegata. I pulsanti a schermo RTL, Land, Loiter e «Spegni i motori» restano sempre usabili col mouse.

## Joypad_Sicurezza.md regge, ma nove punti vanno corretti

Il documento `G-Controller/Docs/Joypad_Sicurezza.md` ha l'impianto giusto. G-Controller sorveglia il joypad da solo, reagisce con Loiter e poi RTL o Land, tiene i failsafe della scheda come riserva, controlla il proprio thread, pone condizioni prima dell'armamento e chiede una prova al banco. La ricerca conferma anche il fatto su cui poggia: poiché ogni MANUAL_CONTROL è un heartbeat, mandare levette al centro dopo aver perso il joypad zittisce i failsafe della scheda, e quindi G-Controller deve agire da solo. Nove punti però vanno corretti o aggiunti. Per ciascuno ci sono il motivo e il testo corretto, pronto da sostituire.

### 1. Intestazione: SDL3 è deciso e i 10 s sono una misura su Linux

L'intestazione dice ancora che SDL3 è una scelta provvisoria e presenta i 10 s come un comportamento di Windows. La decisione dell'utente è definitiva, con la DLL ufficiale nell'MSI, e la prova sul PC verifica solo il thread di lettura. I 10 s vengono da una misura su Linux; per Windows ci sono solo segnalazioni di dispositivi spenti che restano «collegati». Manca soprattutto la premessa da cui discende tutto il disegno: MANUAL_CONTROL vale come heartbeat.

> Decisioni dell'utente (01/12/2026), vincolanti:
> - un joypad Bluetooth **sostituisce la radio**: a bordo non c'è nessuna ricevente;
> - la guida è morbida;
> - tutti i pulsanti sono configurabili con azioni;
> - per leggere il joypad si usa **SDL3**, con i binari ufficiali: `SDL3.dll` va nell'MSI. La prova sul PC verifica il thread di lettura, non la scelta della libreria;
> - se il joypad si perde: **Loiter subito, dopo 5 s RTL se il GPS è buono (fix 3D e home valida), altrimenti Land**;
> - su ogni scelta si prende l'opzione più sicura.
>
> Questo documento descrive il sistema di sicurezza contro il rischio principale: **il joypad smette di funzionare e Windows non se ne accorge**, o se ne accorge tardi. Su Linux l'avviso è arrivato circa 10 s dopo aver tolto la batteria a un joypad Bluetooth; su Windows ci sono segnalazioni di dispositivi spenti che restano «collegati». Il tempo vero su questo PC si misura, e il sistema non conta su nessun avviso di Windows.
>
> Il disegno poggia su un fatto di ArduCopter: **ogni MANUAL_CONTROL vale come un heartbeat della stazione di terra**. Finché G-Controller manda levette, anche al centro, nessun failsafe della scheda scatta. La perdita del joypad quindi la gestisce G-Controller; i failsafe della scheda intervengono quando cadono G-Controller, il PC o il Wi-Fi.
>
> I numeri marcati *(scelta della procedura)* sono scelte di G-Controller, non dati della scheda, e a schermo si scrivono come tali. I numeri da misurare si fissano dopo la prova sul PC e al banco.

### 2. Livello 1: il pulsante a uomo presente non salva da un joypad muto

La frase «un joypad fermo non manda niente» è vera con XInput, dove il contatore dei pacchetti avanza solo a ogni cambiamento, ma non si può generalizzare: il DualSense via Bluetooth arriva a circa 800 rapporti al secondo ([Gamepadla DualSense](https://gamepadla.com/sony-dualsense.html)), e se li manda anche da fermo con SDL3 lo deve dire la prova. L'errore serio è l'alternativa proposta per i joypad senza segnale di vita, il pulsante a uomo presente. Quando il joypad tace, l'ultimo stato letto resta fermo finché il sistema non lo dichiara scollegato, e in quello stato il pulsante risulta ancora premuto: G-Controller continuerebbe a mandare le ultime levette per circa 10 s, o per sempre. Il pulsante a uomo presente, che nella robotica è la regola ([teleop_twist_joy](https://github.com/ros2/teleop_twist_joy)), protegge solo dal joypad che cade di mano mentre il collegamento funziona. È una deduzione dal modo in cui le API tengono l'ultimo stato, e va confermata al banco. Manca infine il suggerimento di SDL3 per la lettura in secondo piano, che di fabbrica è spento.

> ### 1. G-Controller controlla da solo che il joypad sia vivo
> - **Il silenzio non dimostra niente.** Non ci si fida del «collegato/scollegato» di Windows. Alcuni joypad mandano dati solo quando qualcosa cambia (con XInput il contatore dei pacchetti avanza solo a ogni cambiamento), quindi un pilota fermo e un joypad spento si vedono uguali.
> - **Si vola solo con un joypad che dà un segnale di vita continuo**: rapporti, o dati dei sensori, che arrivano anche con le levette ferme. Il DualSense via Bluetooth arriva a circa 800 rapporti al secondo ed è il candidato migliore; quali segnali dà davvero ogni modello con SDL3 su questo PC, anche da fermo, lo dice la prova sul PC. Se il segnale tace per più di 150 ms *(scelta della procedura)*, il joypad è perso.
> - **Il pulsante a uomo presente non sostituisce il segnale di vita.** Se il joypad tace, l'ultimo stato letto, pulsante premuto compreso, resta fermo finché Windows non dichiara il joypad scollegato. Il pulsante a uomo presente protegge solo dal joypad che cade di mano mentre il collegamento funziona: si può aggiungere come opzione, mai al posto del segnale di vita.
> - **Anche l'evento di scollegamento di SDL3 vale come perdita**, quando arriva.
> - **Finestra in secondo piano:** SDL3 legge il joypad in secondo piano solo con `SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS` = 1, impostato prima dell'avvio di SDL (di fabbrica è 0). La prova sul PC lo conferma. Se la lettura si fermasse lo stesso, il controllo del segnale di vita la vede come joypad perso, senza casi speciali.

### 3. Livello 2: il flusso non si ferma e i modi automatici non si toccano

«Smette di mandare le levette, manda i comandi al centro» si può leggere come «ferma il flusso», che è l'opposto del giusto. Se il flusso si ferma, la scheda tiene le ultime levette per 1 s e poi entra nel suo failsafe radio, saltando il Loiter scelto dall'utente ([radio.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/radio.cpp#L92-L133)). Il testo non dice cosa fare se la scheda è già in RTL o Land: chiedere Loiter interromperebbe un ritorno o un atterraggio, mentre ArduPilot stesso, con il bit 3 di `FS_OPTIONS`, lascia continuare un atterraggio. Non dice cosa succede se la scheda rifiuta il Loiter perché non ha una posizione, né cosa fare a terra. Qui la regola della scheda è chiara: nei modi del pilota un failsafe disarma solo se il drone è a terra ([events.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/events.cpp#L463-L482)), e il disarmo normale da GCS è accettato solo a terra ([AP_Arming_Copter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/AP_Arming_Copter.cpp#L790-L802)). Mandare il disarmo normale riproduce quindi la stessa regola usando il rilevatore d'atterraggio della scheda, ed evita un RTL partito da terra. Va chiarito anche quando si ferma il conto alla rovescia.

> ### 2. Cosa fa G-Controller quando perde il joypad
> 1. **Subito (t = 0):**
>    - continua a mandare MANUAL_CONTROL a 50 Hz *(scelta della procedura)* con le levette al centro: x = y = r = 0, z = 500. **Il flusso non si ferma mai mentre la scheda è armata**: fermarlo lascerebbe alla scheda le ultime levette ricevute per 1 s (`RC_FS_TIMEOUT`) e poi farebbe scattare il suo failsafe, saltando il Loiter;
>    - se la scheda è in AltHold, Loiter o PosHold, chiede **Loiter** con MAV_CMD_DO_SET_MODE e controlla la risposta (COMMAND_ACK) e il modo nell'HEARTBEAT. Se la scheda è già in RTL, SmartRTL, Land o Brake, non cambia modo: un ritorno o un atterraggio in corso continua;
>    - se la scheda rifiuta il Loiter (nessuna posizione valida), resta nel modo in cui è, con le levette al centro: in AltHold vuol dire quota tenuta e deriva col vento;
>    - se la scheda è armata, manda anche il disarmo normale (MAV_CMD_COMPONENT_ARM_DISARM, 0, 0). La scheda lo accetta solo se è a terra, come fa da sola nei suoi failsafe, e in volo lo rifiuta. Un drone armato a terra si ferma così subito, invece di partire in RTL dopo 5 s *(scelta della procedura)*.
> 2. **Avvisi:** fascia rossa a tutta larghezza con icona e testo («Joypad perso», il modo letto dall'HEARTBEAT e il conto alla rovescia), suono e, se il joypad risponde ancora, vibrazione. I pulsanti a schermo RTL, Land, Loiter e «Spegni i motori» restano usabili col mouse.
> 3. **Dopo 5 s *(scelta dell'utente, 01/12/2026)* senza ripresa del comando:** RTL se il GPS è buono, altrimenti Land. «GPS buono» vuol dire fix 3D (`GPS_RAW_INT.fix_type` ≥ 3) e home valida (HOME_POSITION ricevuto), letti dalla scheda. L'ultima parola è della scheda: se rifiuta l'RTL, G-Controller manda Land. Se la scheda è già in RTL o Land, G-Controller non fa niente. Il conto alla rovescia si ferma solo quando il pilota riprende il comando (punto 4), non quando il joypad ricompare.
> 4. **Il ritorno del joypad non ridà il comando da solo.** Il pilota lo riprende tenendo premuto «Riprendi il comando» per 1 s *(scelta della procedura)* con le levette al centro. Le levette tornano vive con una rampa da neutro di 0,4 s *(scelta della procedura)*. Se nel frattempo la scheda è passata a RTL o Land, ci resta: il pilota sceglie il modo con un pulsante, come con l'interruttore dei modi di una radio.

### 4. Livello 3: il timer è RC_FS_TIMEOUT e FS_OPTIONS va cambiato

Il testo dice che la scheda «dopo `RC_OVERRIDE_TIME` lascia i valori di override». Senza ricevente quel parametro non decide nessun tempo: il failsafe radio scatta dopo `RC_FS_TIMEOUT`, e solo con `FS_THR_ENABLE` ≠ 0 ([radio.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/radio.cpp#L92-L133)). Il testo non dice che con il valore di fabbrica di `FS_OPTIONS` il failsafe GCS non fa niente nei modi del pilota ([events.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/events.cpp#L163-L232)), né che i numeri delle azioni non coincidono fra i due parametri. Lascia aperto il comportamento senza ricevente, che il codice ha chiarito. Va aggiunta anche una regola sul flusso a scheda disarmata, che fa controllare alla scheda stessa tutta la catena prima del volo.

> ### 3. Quando cadono G-Controller, il PC o il Wi-Fi: interviene la scheda
> Senza ricevente la scheda vede solo MANUAL_CONTROL e HEARTBEAT. Quando smettono di arrivare (ArduCopter 4.7.3, letto dal codice; i tempi si confermano in SITL):
> - **da 0 a 1 s** la scheda vola con le ultime levette ricevute;
> - **a `RC_FS_TIMEOUT` (1 s)** scatta il failsafe radio, se `FS_THR_ENABLE` ≠ 0: le levette valgono zero e parte l'azione (1 = RTL, oppure Land se l'RTL non è possibile). `RC_OVERRIDE_TIME` non decide nessun tempo; va solo lasciato positivo, perché 0 spegne gli override;
> - **a `FS_GCS_TIMEOUT` (5 s)** scatta il failsafe GCS, se `FS_GCS_ENABLE` ≠ 0 e se il bit 4 di `FS_OPTIONS` è spento. Con il valore di fabbrica (16, bit 4 acceso), in AltHold, Loiter e PosHold il failsafe GCS non fa niente («Continuing Pilot Control»). La sua azione sostituisce quella del failsafe radio, quindi deve essere la stessa;
> - a terra e armata la scheda disarma; disarmata non fa niente. Quando il failsafe finisce, la scheda resta nel modo del failsafe;
> - **con `FS_THR_ENABLE` = 0 e `FS_OPTIONS` di fabbrica la scheda continua per sempre con le ultime levette.** È il caso da escludere.
>
> **G-Controller non lascia attivare il joypad** finché non legge dalla scheda questi valori (nomi della 4.7; per la 4.6 vedi «Parametri della scheda»):
> - `FS_THR_ENABLE` = 1 e `FS_GCS_ENABLE` = 1, cioè RTL per tutti e due. Attenzione: i numeri delle azioni non coincidono fra i due parametri (Land è 3 nel primo e 5 nel secondo);
> - `FS_OPTIONS` con il bit 4 spento (valore consigliato 8, che lascia continuare un atterraggio in corso);
> - `FS_GCS_TIMEOUT` ≥ `RC_FS_TIMEOUT`; `RC_OVERRIDE_TIME` > 0;
> - `RC_OPTIONS` con il bit 0 acceso e il bit 1 spento; `FLTMODE_CH` = 0;
> - `MAV_GCS_SYSID` = 255; `PILOT_THR_BHV` con il bit 0 acceso.
>
> Mostra i valori letti e propone quelli del profilo.
>
> **Flusso a scheda disarmata** *(scelta della procedura)*: G-Controller manda MANUAL_CONTROL solo se il joypad è vivo. Senza joypad la scheda vede mancare il comando e rifiuta da sola l'armamento («RC not found» o failsafe radio attivo): così anche la scheda controlla tutta la catena prima del volo. Da armata il flusso non si ferma mai (livello 2). Disattivare il joypad a scheda armata non è permesso.

### 5. Livello 4: due thread, due età e le regole di codifica

Il livello 4 usa 100 ms e il livello 1 usa 150 ms: non è un'incoerenza, sono due età diverse, e il testo deve dirlo. La prima è l'età della fotografia passata dal thread di lettura al thread di invio, la seconda è il silenzio del joypad. Lettura e invio vanno su due thread separati perché una chiamata di SDL3 può fermarsi dentro un driver durante uno scollegamento Bluetooth: il thread di invio, che non chiama mai SDL, se ne accorge e passa al neutro. Questa è una deduzione di progetto, non un difetto documentato di SDL. Mancano infine le regole di codifica che il codice di ArduCopter impone ([GCS_MAVLink_Copter.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/GCS_MAVLink_Copter.cpp#L867-L880)).

> ### 4. G-Controller sorveglia sé stesso
> - La lettura del joypad (SDL3) e l'invio dei comandi stanno su due thread separati, entrambi fuori dall'interfaccia. Il thread di lettura produce di continuo una fotografia del joypad con l'ora della lettura. Il thread di invio manda MANUAL_CONTROL a 50 Hz fissi *(scelta della procedura)*, con scadenze assolute, e non chiama mai SDL.
> - Una fotografia più vecchia di 100 ms *(scelta della procedura)* non si manda come levetta: vale come joypad perso (livello 2). Così anche un blocco dentro SDL, per esempio durante uno scollegamento Bluetooth, non ferma il flusso né congela le levette. È un'età diversa dai 150 ms del livello 1, che misurano il silenzio del joypad.
> - Il collegamento segna l'ora di ogni MANUAL_CONTROL partito davvero; un buco oltre 100 ms si registra e si mostra.
> - Se si blocca G-Controller intero, i comandi smettono e interviene la scheda (livello 3).
> - **Regole di codifica**, verificate da test:
>   - `target` = sistema della scheda, letto dal suo HEARTBEAT; mittente 255/190;
>   - x, y, r fra −1000 e 1000;
>   - **z fra 0 e 1000, 500 a riposo**: con z negativo la scheda scarta tutto il pacchetto, e il flusso sembra morto;
>   - mai il valore «asse non valido» (INT16_MAX), che congela il canale;
>   - campi dei pulsanti a 0, perché ArduCopter li ignora.

### 6. Livello 5: l'eco della scheda prova che il comando arriva

L'elenco non contiene la prova più forte che il comando arriva davvero: l'eco di RC_CHANNELS, che riporta i valori usati dalla scheda, override compresi ([GCS_Common.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp#L2165-L2180)). Non dice cosa fare se la batteria non è nota, caso che SDL3 prevede con il valore −1 ([SDL3 wiki](https://wiki.libsdl.org/SDL3/SDL_GetGamepadPowerInfo)). Non mostra al pilota cosa succederebbe perdendo il joypad. «Chiede l'atterraggio» sotto il 10 % è ambiguo. Va detto anche che la scheda fa poi i suoi controlli, e che il testo del rifiuto viene dalla scheda.

> ### 5. Prima di armare
> Si arma solo se tutte queste condizioni sono vere:
> - joypad collegato e vivo (livello 1), e prova del livello 6 superata con questo joypad;
> - batteria del joypad nota e sopra il 20 % *(scelta della procedura)*; se SDL3 non la conosce (−1), la condizione non è verificata;
> - flusso MANUAL_CONTROL attivo ed **eco della scheda giusta**: RC_CHANNELS, canali 1-4 a 1500 µs con le levette al centro, a meno di 2 µs *(scelta della procedura)*;
> - levette al centro: l'uscita di G-Controller è esattamente neutra;
> - modo AltHold, Loiter o PosHold, letto dall'HEARTBEAT;
> - parametri della scheda giusti (livello 3);
> - pressione lunga di LB + RB per 1,5 s *(scelta della procedura)*.
>
> A schermo c'è, calcolato dai dati, cosa succederebbe perdendo il joypad: «Loiter, poi RTL» con GPS buono, «AltHold, poi Land» senza. La scheda fa poi i suoi controlli (levette neutre, gas non troppo alto, failsafe radio spento); se rifiuta, G-Controller mostra il suo testo (STATUSTEXT) senza inventarne uno.
>
> In volo, con la batteria del joypad sotto il 20 % compare un avviso giallo; sotto il 10 % *(scelta della procedura)* un allarme rosso invita a rientrare. G-Controller non cambia modo da solo finché il joypad risponde; se il joypad si spegne vale il livello 2.

### 7. Livello 6: al banco la scheda disarma, il volo si prova in SITL

La prova descritta si aspetta che, spegnendo il joypad o chiudendo G-Controller, si vedano un Loiter o un cambio di modo. Al banco non succede. Da disarmata la scheda non reagisce ai failsafe, e da armata ma a terra disarma ([events.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/events.cpp#L463-L482); [wiki radio failsafe](https://ardupilot.org/copter/docs/radio-failsafe.html)). Al chiuso il Loiter è rifiutato perché manca il GPS. Chiudendo G-Controller, inoltre, non resta nessuno a vedere lo STATUSTEXT. Servono quindi la scheda armata senza eliche, risultati attesi scritti in termini di disarmo, comandi di prova che fermano un solo pezzo per volta, e il simulatore per la sequenza in volo. La pagina del joystick chiede proprio di provare i failsafe senza eliche ([wiki joystick](https://ardupilot.org/copter/docs/common-joystick.html)).

> ### 6. Prova del sistema di sicurezza
> **Al banco, senza eliche, con la scheda armata in AltHold** (da disarmata i failsafe non fanno niente). Una procedura guidata fa provare ogni livello e mostra solo dati veri: modo e stato dall'HEARTBEAT, STATUSTEXT, COMMAND_ACK, eco RC_CHANNELS, valori inviati. A terra la scheda **disarma** invece di fare RTL: al banco è il risultato atteso.
> - **Eco:** ogni levetta muove il canale giusto, nel verso giusto, in RC_CHANNELS.
> - **Armamento rifiutato:** con una levetta fuori centro la scheda rifiuta e G-Controller mostra il suo testo.
> - **Spegnere il joypad**, e in un'altra prova portarlo fuori portata: G-Controller se ne accorge entro il tempo misurato, manda le levette al centro (eco a 1500 µs) e la scheda accetta il disarmo normale perché è a terra. Al chiuso il Loiter viene rifiutato: è atteso.
> - **Fermare l'invio** (comando di prova che ferma solo MANUAL_CONTROL e lascia l'HEARTBEAT): dopo circa 1 s la scheda va in failsafe radio e disarma; si vedono lo STATUSTEXT e lo stato CRITICAL nell'HEARTBEAT.
> - **Bloccare la lettura** (comando di prova che ferma il thread di SDL3): dopo 100 ms G-Controller passa al livello 2.
> - **Chiudere G-Controller**, e in un'altra prova **staccare il Wi-Fi del PC**: alla riapertura la scheda è disarmata e il failsafe è nel registro di bordo.
> - **Secondo piano:** con G-Controller in secondo piano l'eco segue ancora le levette.
> - **Spegni i motori:** Back + Start tenuti 1 s disarmano (21196); lasciati prima non succede niente.
>
> **In SITL** (ArduCopter 4.7.3 simulato, stessi parametri), una volta e di nuovo a ogni modifica del codice di sicurezza:
> - in volo, joypad perso → Loiter → dopo 5 s RTL;
> - con il GPS simulato spento → AltHold → dopo 5 s Land;
> - ripresa del comando con il gesto e la rampa;
> - Wi-Fi perso → failsafe radio a circa 1 s → RTL.
>
> Finché la prova al banco non è superata con questo joypad, G-Controller non permette il volo con il joypad. *(superato il 08/12/2026: la prova è consigliata, non obbligatoria)*

### 8. Sezione nuova: i parametri della scheda con i nomi della 4.7

Il documento non nomina i parametri da proporre, e i nomi sono cambiati nella 4.7 ([ReleaseNotes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt#L685-L693); [Parameters.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/ArduCopter/Parameters.cpp#L1327-L1329)). Senza un elenco, il livello 3 non è verificabile.

> ## Parametri della scheda
> Nomi della 4.7; fra parentesi il nome fino alla 4.6, quando è cambiato. G-Controller usa i nomi che la scheda dichiara e converte le unità (nella 4.6 le velocità del pilota sono in cm/s).
> - **Comando:** `MAV_GCS_SYSID` (`SYSID_MYGCS`) = 255; `MAV_GCS_SYSID_HI` = 0; bit 0 di `MAV_OPTIONS` acceso, se nessun altro mittente deve comandare la scheda.
> - **Canali:** `RC1..4_MIN/MAX/TRIM` = 1100/1900/1500, e mai la calibrazione della radio con il joypad; `FLTMODE_CH` = 0; nessun `RCn_OPTION` = 46; `RC_OPTIONS` con il bit 0 acceso (33 partendo dal 32 di fabbrica); `RC_PROTOCOLS` = 0; `RC_OVERRIDE_TIME` = 3; `RC_FS_TIMEOUT` = 1.
> - **Controlli:** `ARMING_SKIPCHK` (`ARMING_CHECK`, con la logica rovesciata) = 0: nessun controllo saltato.
> - **Failsafe:** `FS_THR_ENABLE` = 1; `FS_THR_VALUE` = 975; `FS_GCS_ENABLE` = 1; `FS_GCS_TIMEOUT` = 5; `FS_OPTIONS` = 8.
> - **Gas:** `PILOT_THR_BHV` = 1; `THR_DZ` = 100.
> - **Valori di partenza da regolare** *(scelte della procedura)*: `PILOT_SPD_UP` (`PILOT_SPEED_UP`) = 1,5 m/s; `PILOT_SPD_DN` = 1,0 m/s; `LOIT_SPEED_MS` (`LOIT_SPEED`) = 5 m/s; `PILOT_TKO_ALT_M` (`PILOT_TKOFF_ALT`) = 1,5 m.

### 9. «Da misurare»: la lista aggiornata

La voce sul comportamento di ArduCopter senza ricevente ha già una risposta dal codice; resta da confermarne i tempi in SITL. Mancano invece la prova del thread di SDL3, la batteria e il rumore a riposo di ogni modello, l'effetto di `RC_PROTOCOLS` sul Pi e il risparmio energetico del Wi-Fi, che sul Pi alza la latenza fino a circa 280 ms ([ctrl.blog](https://www.ctrl.blog/entry/linux-wifi-dpm-latency)).

> ## Da misurare prima di scrivere il pezzo
> - **Sul PC, con SDL3:** avvio e lettura da un thread che non è quello principale, mentre eframe tiene il suo; arrivo dei dati con G-Controller in secondo piano e il suggerimento acceso.
> - **Per ogni joypad** (DualSense, Xbox, 8BitDo) via Bluetooth:
>   - quale segnale di vita arriva con le levette ferme, e ogni quanto;
>   - quanto passa fra lo spegnimento, o l'uscita di portata, e il primo segnale che G-Controller vede;
>   - se la batteria è nota e se la vibrazione funziona;
>   - il rumore delle levette a riposo, per la zona morta.
> - **Wi-Fi/UDP nel posto in cui si vola:** buchi e perdite, confrontati con `RC_FS_TIMEOUT` (1 s); risparmio energetico del Wi-Fi spento in modo permanente sul Pi; impostazioni di risparmio della scheda Wi-Fi del PC.
> - **Sul Raspberry Pi:** se `RC_PROTOCOLS` = 0 ha effetto sul driver di ingresso radio di Linux.
> - **In SITL:** la sequenza dei failsafe letta nel codice (1 s, 5 s) e la procedura del livello 2 in volo.

## Conclusione

Il joypad prende il posto della radio ma rovescia la logica della sicurezza. Con una radio vera, una ricevente che non sente più il trasmettitore tace, e la scheda se ne accorge da sola. Qui il trasmettitore è G-Controller, che continua a parlare anche quando il joypad è muto: la scheda non può distinguere un pilota fermo da un joypad spento, e l'unico che può accorgersene è il controllo del segnale di vita dentro G-Controller. La scelta del joypad diventa quindi una decisione di sicurezza, non di comodità. Vola solo un modello che manda dati continui anche da fermo, e questo lo decide la prova sul PC, non la scheda tecnica del joypad.

I valori di fabbrica di ArduPilot partono dall'idea che la radio sia il comando principale e la GCS un accessorio. `FS_OPTIONS` = 16 lascia «continuare il pilota» perché presume che il pilota abbia ancora una radio in mano. Togliere la ricevente capovolge quell'ipotesi, ed è per questo che G-Controller deve rifiutarsi di attivare il joypad finché non legge dalla scheda i valori giusti. La configurazione della scheda fa parte del sistema di sicurezza quanto il codice di G-Controller, e va controllata a ogni collegamento.

## Riepilogo pratico per l'implementazione

### Architettura dei moduli: lettura e invio non dipendono dall'interfaccia

La catena usa quattro thread: lettura del joypad, invio e sicurezza, worker del collegamento (già esistente, con il suo thread di ricezione) e interfaccia. Il thread di invio non chiama mai SDL3, così un blocco dentro un driver non ferma il flusso. Il worker resta l'unica uscita verso la scheda e segna l'ora di ogni MANUAL_CONTROL partito. L'interfaccia legge solo fotografie e manda intenzioni: attivare il joypad, riprendere il comando o spegnere i motori da schermo, cambiare la configurazione.

| Modulo | Thread e ritmo | Compito |
|---|---|---|
| `gc-pad`, crate nuovo e unico a dipendere da SDL3 | thread «input», 200 Hz *(scelta della procedura)* | avvia SDL3 con i suggerimenti; legge assi e pulsanti grezzi; misura il segnale di vita; legge batteria, collegamento e scollegamento; comanda la vibrazione; pubblica l'ultima fotografia con l'ora e i fronti dei pulsanti con l'ora |
| `gc-core::pilot::shaping` | funzioni pure, coperte da test | calibrazione, zone morte, expo, sensibilità, compensazione, codifica di MANUAL_CONTROL (z mai negativo, mai INT16_MAX) |
| `gc-core::pilot::gestures` | dentro il thread di invio | pressione al rilascio, tenuta con avanzamento, combinazioni, conflitti; produce azioni |
| `gc-core::pilot::safety` | thread «invio», 50 Hz fissi con scadenze assolute | macchina a stati (Spento, Pronto, Comando, Perso, Ripiego, Attesa ripresa, Rampa); età della fotografia; conto alla rovescia di 5 s; levette vive o neutro; comandi di modo e disarmo |
| worker del collegamento (`gc-core/src/link.rs`) | thread esistente | HEARTBEAT a 1 Hz; invio di MANUAL_CONTROL e dei COMMAND_LONG; ACK e ritentativi; ora dell'ultimo invio vero; eco RC_CHANNELS, GPS, home e STATUSTEXT in `Shared` |
| `gc-core::pilot::config` | file TOML per GUID del joypad | mappa degli assi, curve, gesti, tempi, soglie, esito della prova al banco, versione dello schema |
| `gc-app` | interfaccia | pagina del joypad (editor, curva con punto vivo, prova a secco), fascia d'allarme, controlli prima del volo, prova guidata; legge solo fotografie |

Nel codice esistente vanno toccati due punti. Il controllo del pezzo «radio» in `G-Controller/crates/gc-core/src/checks.rs` diventa quello del joypad (parametri della tabella, eco, prova superata) e smette di chiedere la calibrazione dei canali. Il profilo `G-Controller/profile/seacontroller.toml` ha già `FS_THR_ENABLE` = 1. Vanno aggiunte le voci consigliate di `FS_GCS_ENABLE`, `FS_OPTIONS`, `RC_OPTIONS`, `RC_PROTOCOLS`, `FLTMODE_CH` e `PILOT_THR_BHV`, e il pezzo «failsafe» deve elencare anche `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT`, `FS_OPTIONS` e `RC_FS_TIMEOUT`. La macchina a stati si prova con il veicolo finto (`sim`) di gc-core; i tempi veri della scheda solo in SITL.

### Parametri da proporre alla scheda

| Parametro (4.7) | Fino alla 4.6 | Valore | Perché | Tipo |
|---|---|---|---|---|
| `MAV_GCS_SYSID` | `SYSID_MYGCS` | 255 (fabbrica) | il controllo manuale passa solo da questo sysid | da verificare |
| `MAV_GCS_SYSID_HI` | — | 0 (fabbrica) | nessun intervallo di sysid | da verificare |
| `MAV_OPTIONS` | — | bit 0 acceso | MAVLink accettato solo dai sysid della GCS | sicurezza, se nessun altro mittente deve comandare |
| `RC_OVERRIDE_TIME` | uguale | 3 (fabbrica), mai 0 | 0 spegne gli override | sicurezza |
| `RC_FS_TIMEOUT` | uguale (dalla 4.4) | 1 s (fabbrica) | timer del failsafe radio; 1,5-2 s solo se le misure lo chiedono | sicurezza |
| `RC_OPTIONS` | uguale | bit 0 acceso (33 dal 32 di fabbrica); bit 1 e bit 6 spenti | ignora la ricevente; tiene gli override e il controllo delle levette neutre | sicurezza |
| `RC_PROTOCOLS` | uguale | 0 | nessun protocollo di ricevente | sicurezza, effetto sul Pi da verificare |
| `FLTMODE_CH` | uguale | 0 | nessun modo dai canali | sicurezza |
| `RC1..4_MIN/MAX/TRIM` | uguali | 1100/1900/1500 (fabbrica) | TRIM a metà; mai calibrare con il joypad | sicurezza |
| `RC1..4_OPTION` | uguali | 0; nessun canale a 46 | niente funzioni sui canali dei comandi | sicurezza |
| `ARMING_SKIPCHK` | `ARMING_CHECK` (logica rovesciata) | 0 | nessun controllo saltato | sicurezza |
| `FS_THR_ENABLE` | uguale | 1 (RTL, Land se impossibile) | perdita del flusso | sicurezza (già nel profilo) |
| `FS_THR_VALUE` | uguale | 975 (fabbrica) | resta sotto `RC3_MIN` | da verificare |
| `FS_GCS_ENABLE` | uguale | 1 (RTL) | stessa azione; numeri diversi da `FS_THR_ENABLE` | sicurezza |
| `FS_GCS_TIMEOUT` | uguale | 5 s (fabbrica) | agisce dopo il failsafe radio | sicurezza |
| `FS_OPTIONS` | uguale | 8 | bit 4 spento, bit 3 acceso | sicurezza |
| `PILOT_THR_BHV` | uguale | 1 | gas a molla: arma e disarma con la levetta al centro | sicurezza |
| `THR_DZ` | uguale | 100 (fabbrica) | compensato da G-Controller | — |
| `PILOT_SPD_UP` | `PILOT_SPEED_UP` (cm/s) | 1,5 m/s | primi voli | scelta della procedura |
| `PILOT_SPD_DN` | — | 1,0 m/s | primi voli | scelta della procedura |
| `LOIT_SPEED_MS` | `LOIT_SPEED` | 5 m/s | portata del Wi-Fi | scelta della procedura |
| `PILOT_TKO_ALT_M` | `PILOT_TKOFF_ALT` | 1,5 m | decollo ripetibile | scelta della procedura |

Il trattino nella seconda colonna vuol dire che il nome precedente non è stato verificato: G-Controller usa comunque quello che la scheda dichiara.

### Mappa dei pulsanti predefinita

| Comando del joypad (Xbox / PlayStation) | Azione | Gesto | Classe |
|---|---|---|---|
| Levetta sinistra, su e giù | sali e scendi (`z`, 500 a riposo) | analogico, nessuna expo | — |
| Levetta sinistra, destra e sinistra | imbardata (`r`) | analogico | — |
| Levetta destra, su e giù | avanti e indietro (`x`) | analogico | — |
| Levetta destra, destra e sinistra | rollio (`y`) | analogico | — |
| LB + RB (L1 + R1) | Arma se disarmato; Disarma se armato (la scheda accetta solo a terra) | tenuti 1,5 s, levette al centro | alta |
| Back + Start (Create + Options) | **SPEGNI I MOTORI** (disarmo 21196) | tenuti 1 s; lasciati prima, annulla | critica |
| A (✕) | Riprendi il comando, solo dopo una perdita | tenuto 1 s, levette al centro | alta |
| B (○) | RTL | tenuto 1 s | alta |
| X (□) | Land | tenuto 1 s | alta |
| Y (△) | Loiter | pressione, al rilascio | media |
| Croce direzionale, su | AltHold | pressione, al rilascio | media |
| Croce direzionale, sinistra | PosHold | pressione, al rilascio | media |
| Croce direzionale, destra | Brake | pressione, al rilascio | media |
| Croce direzionale, giù | Cine / Normale | pressione, rampa di 0,5 s | media |
| LT, RT, L3, R3, touchpad, tasto Guide | libere | — | — |

Gesti e tempi sono scelte della procedura. Il decollo si dà portando il gas sopra la banda; l'azione «Decollo» (MAV_CMD_NAV_TAKEOFF) esiste ma non è assegnata di fabbrica. Ogni azione alta o critica ha anche il suo pulsante a schermo con conferma. Nell'editor lo spegnimento dei motori può passare al gesto delle due levette in basso e verso l'esterno, ma mai a una pressione singola.

### Controlli prima del volo

| # | Controllo | Da dove viene il dato | Se manca |
|---|---|---|---|
| 1 | HEARTBEAT della scheda fresco; `target` preso dal suo sysid | HEARTBEAT | joypad non attivabile |
| 2 | Parametri di sicurezza come nella tabella, con i nomi della versione della scheda | PARAM_VALUE | joypad non attivabile |
| 3 | Prova al banco superata con questo joypad (GUID) | configurazione di G-Controller | joypad non attivabile |
| 4 | Joypad vivo: segnale di vita entro 150 ms, fotografia entro 100 ms *(scelte della procedura)* | SDL3, orologio di G-Controller | niente flusso, niente armamento |
| 5 | Batteria del joypad nota e almeno al 20 % *(scelta della procedura)* | `SDL_GetGamepadPowerInfo` | niente armamento |
| 6 | Eco: RC_CHANNELS 1-4 a 1500 µs ± 2 *(scelta della procedura)* con le levette al centro | RC_CHANNELS | niente armamento |
| 7 | Uscita di G-Controller esattamente neutra | catena di sagomatura | niente armamento |
| 8 | Modo AltHold, Loiter o PosHold | `custom_mode` dell'HEARTBEAT | niente armamento |
| 9 | Politica in caso di perdita, a schermo: «Loiter, poi RTL» o «AltHold, poi Land» | GPS_RAW_INT, HOME_POSITION | solo informazione |
| 10 | Collegamento: età dell'HEARTBEAT e perdite dalle sequenze | MAVLink | avviso |
| 11 | Una volta per installazione: risparmio energetico del Wi-Fi spento sul Pi; `SDL3.dll` e `gamecontrollerdb.txt` della versione attesa | Pi, MSI | da sistemare prima del volo |

### Prova al banco

Senza eliche, con la scheda armata in AltHold, osservando solo dati veri.

| # | Prova | Risultato atteso, letto dai dati |
|---|---|---|
| 1 | Muovere ogni levetta | RC_CHANNELS: canale giusto e verso giusto (levetta avanti = canale 2 basso) |
| 2 | Armare con una levetta fuori centro | la scheda rifiuta; G-Controller mostra il suo STATUSTEXT |
| 3 | Spegnere il joypad | rilevato entro il tempo misurato; eco a 1500 µs; disarmo normale ACCEPTED, HEARTBEAT disarmato; Loiter rifiutato al chiuso |
| 4 | Come 3, portando il joypad fuori portata | come 3, con il tempo misurato a parte |
| 5 | «Ferma l'invio» (prova che ferma solo MANUAL_CONTROL) | dopo circa 1 s STATUSTEXT del failsafe radio, `system_status` CRITICAL, disarmo |
| 6 | «Blocca la lettura» (prova che ferma il thread di SDL3) | dopo 100 ms G-Controller passa al livello 2, come in 3 |
| 7 | Chiudere G-Controller; poi lo stesso staccando il Wi-Fi del PC | alla riapertura scheda disarmata, failsafe nel registro di bordo |
| 8 | G-Controller in secondo piano | l'eco segue ancora le levette |
| 9 | Back + Start tenuti 1 s, poi lasciati a 0,5 s | disarmo 21196 ACCEPTED; lasciati prima, niente |
| 10 | SITL 4.7.3, stessi parametri, in volo | joypad perso → Loiter → RTL a 5 s; GPS simulato spento → AltHold → Land; ripresa con gesto e rampa; Wi-Fi perso → failsafe radio a circa 1 s → RTL |

### Cosa resta da verificare sul PC e al banco

| Cosa | Dove | Perché conta |
|---|---|---|
| SDL3 avviato e letto da un `std::thread` senza video, con eframe sul thread principale; dati in secondo piano con il suggerimento acceso | prova sul PC | decide l'architettura della lettura |
| Segnale di vita a levette ferme per DualSense, Xbox e 8BitDo via Bluetooth, e ogni quanto arriva | PC | decide quali joypad possono volare |
| Tempo fra spegnimento o uscita di portata e primo segnale visibile | PC | dimensiona il livello 1 |
| Batteria (percentuale o −1) e vibrazione per ogni modello | PC | condizioni prima di armare e avvisi |
| Rumore a riposo per ogni modello | PC | zona morta iniziale |
| Effetti di `SDL_HINT_JOYSTICK_ENHANCED_REPORTS` sugli altri programmi | PC | istruzioni per l'utente |
| Risparmio energetico della scheda Wi-Fi del PC | PC | non ricercato: possibili picchi di latenza |
| Eco di RC_CHANNELS con gli override (il codice dice di sì) | banco | prova da capo a capo del flusso |
| Effetto di `RC_PROTOCOLS` = 0 sul driver di ingresso radio Linux del Pi | banco | non verificato |
| Valori di `ATC_INPUT_TC` e `PILOT_Y_EXPO` sulla 4.7.3 | lettura dalla scheda | expo dell'imbardata, guida Cine |
| Risposta di MAV_CMD_DO_AUX_FUNCTION per funzioni che Copter non ha | banco | azioni ausiliarie |
| Sequenza dei failsafe (1 s, 5 s), procedura del livello 2 in volo, ripresa del comando | SITL | letti dal codice, mai misurati |
| Buchi e perdite del Wi-Fi nel posto di volo rispetto a `RC_FS_TIMEOUT` | campo | dice se servono 1,5-2 s |
