//! Il joypad come radiocomando: tipi condivisi, costanti della procedura e moduli.
//!
//! Le costanti sono «scelte della procedura» (`Joypad_Sicurezza.md`): l'interfaccia
//! le mostra con questa etichetta e non le modifica mai.

use std::time::Duration;

pub mod bench;
pub mod bench_run;
pub mod board;
pub mod config;
#[cfg(feature = "sim")]
pub mod fake;
pub mod gestures;
pub mod input;
pub mod preflight;
pub mod runtime;
pub mod safety;
pub mod shaping;
pub mod types;

pub use types::*;

/// Periodo di invio di MANUAL_CONTROL (50 Hz).
pub const SEND_PERIOD: Duration = Duration::from_millis(20);
/// Periodo di lettura del joypad (200 Hz).
pub const READ_PERIOD: Duration = Duration::from_millis(5);
/// Età massima della fotografia del joypad.
pub const SNAPSHOT_MAX_AGE: Duration = Duration::from_millis(100);
/// Silenzio massimo del segnale di vita del joypad.
pub const LIFE_SILENCE: Duration = Duration::from_millis(150);
/// Tolleranza di un singhiozzo del joypad in comando, in volo e con il joypad attivato per
/// il volo (a terra e al banco la perdita resta immediata): una fotografia vecchia o muta
/// (`PadHealth::Stale`, `PadHealth::Silent`) che torna viva entro questo tempo non è una
/// perdita. Intanto il flusso è neutro, e al ritorno il comando riparte con la rampa
/// (`RESUME_RAMP`); oltre, la procedura di perdita. Uno scollegamento vero
/// (`PadHealth::Disconnected`, `PadHealth::Absent`) non aspetta. Scelta del proprietario
/// (13/12/2026): un blocco di 100 ms del PC faceva partire Loiter e poi RTL.
pub const PAD_HICCUP_GRACE: Duration = Duration::from_millis(500);
/// Durata minima dello scollegamento nella fotografia: anche se il joypad torna subito, il
/// pilota (50 Hz) vede sempre la perdita.
pub const DISCONNECT_HOLD: Duration = Duration::from_millis(200);
/// Attesa prima del ripiego alla perdita del joypad (scelta dell'utente).
pub const FALLBACK_AFTER: Duration = Duration::from_secs(5);
/// Rampa da neutro quando si riprende il comando.
pub const RESUME_RAMP: Duration = Duration::from_millis(400);
/// Intervallo della vibrazione mentre il joypad è perso o in attesa di ripresa.
pub const RUMBLE_EVERY: Duration = Duration::from_secs(2);
/// Intervallo minimo fra due invii del comando del ripiego (RTL o Land) non riuscito.
pub const FALLBACK_RETRY: Duration = Duration::from_secs(1);
/// Per quanto un Arm mandato dal supervisore fa considerare la scheda forse armata, se
/// nessun esito lo smentisce: i tentativi del comando (3 × 400 ms) più l'età massima
/// dell'HEARTBEAT (1,5 s), arrotondati per eccesso.
pub const ARM_PENDING: Duration = Duration::from_secs(3);
/// Per quanto il decollo della schermata di volo aspetta Guided (l'ACK accettato e
/// l'HEARTBEAT in Guided) prima di cadere: come `ARM_PENDING`, i tentativi del comando più
/// l'età massima dell'HEARTBEAT, arrotondati per eccesso (scelta della procedura).
pub const TAKEOFF_GUIDED_WAIT: Duration = ARM_PENDING;
/// Rampa nel passaggio fra Cine e Normale.
pub const DRIVE_RAMP: Duration = Duration::from_millis(500);
/// Età massima dell'HEARTBEAT per considerare noto lo stato d'armamento.
///
/// Decisione (revisione A del task 18, m4): con l'HEARTBEAT a 1 Hz basta un HEARTBEAT perso
/// perché lo stato d'armamento diventi ignoto. Ignoto vale armata, il lato sicuro: il
/// flusso non tace, la disattivazione e i salvataggi aspettano, e un joypad che sparisce
/// in quel momento avvia la procedura di perdita anche su una scheda forse a terra. Il
/// costo (qualche avviso e un disarmo normale in più a terra con il Wi-Fi debole) è scelto:
/// allungare l'età farebbe credere disarmata per più di 1,5 s una scheda appena armata da
/// altri. `ARM_PENDING` resta derivato da questo valore.
pub const ARMED_FRESH: Duration = Duration::from_millis(1500);
/// Tolleranza dell'eco di MANUAL_CONTROL, in microsecondi.
pub const ECHO_TOLERANCE_US: u16 = 2;
/// Tempo con l'uscita ferma (`ECHO_STILL_US`) prima che l'eco valga come controllo.
pub const ECHO_STABLE: Duration = Duration::from_millis(500);
/// Di quanti microsecondi il PWM di ogni canale (RC1-4 del modello della scheda,
/// `BoardModel::pwm`) si può scostare da quello dell'uscita con cui l'attesa di
/// `ECHO_STABLE` è cominciata (l'àncora) restando «uscita ferma» (`preflight::echo_still`).
/// Una levetta vera tenuta in fondo trema di un'unità sull'altro asse a ogni giro: con
/// l'uguaglianza esatta l'attesa ripartiva sempre e l'eco non si verificava mai. La misura è
/// in PWM e non in unità perché le unità valgono 0,4 µs su rollio, beccheggio e imbardata e
/// 0,8 µs sulla salita (corsa 1100–1900), di più con una corsa larga: con ± 1 µs
/// dall'àncora due uscite della stessa finestra distano al più 2 µs su ogni canale, cioè
/// `ECHO_TOLERANCE_US`, e un RC_CHANNELS che porta ancora un'uscita precedente della stessa
/// finestra non dà mai un falso «Mismatch». Il confronto è con l'àncora, non con l'uscita di
/// prima, così una deriva lenta fa ripartire l'attesa; e un modello cambiato a finestra
/// aperta la fa ripartire (`preflight::EchoWindow`), perché RC_CHANNELS può portare ancora
/// il PWM dei parametri di prima. Senza modello della scheda la finestra riparte a ogni
/// uscita diversa, come fino alla 0.3.3 (l'eco è comunque da verificare per il modello
/// mancante). La garanzia vuole il modello esatto come la scheda (`board.rs`, dal codice di
/// ArduPilot): agli estremi della finestra il margine è zero. Scelta della procedura, decisione del
/// proprietario dell'08/12/2026.
pub const ECHO_STILL_US: u16 = 1;
/// Batteria minima del joypad per armare, in percentuale.
pub const BATTERY_ARM_MIN: u8 = 20;
/// Sotto questa percentuale la batteria del joypad è in allarme.
pub const BATTERY_ALARM: u8 = 10;
/// Intervallo fra due tentativi dello stesso comando.
pub const COMMAND_RETRY: Duration = Duration::from_millis(400);
/// Invii al massimo per ogni comando.
pub const COMMAND_ATTEMPTS: u8 = 3;
/// Durata massima di ciascun silenzio della prova al banco.
pub const BENCH_MUTE_MAX: Duration = Duration::from_secs(3);
/// Giri del thread del pilota saltati in tutto durante un passo della prova al banco oltre i
/// quali il passo non vale e si ripete (scelta della procedura: 5 giri, 100 ms).
pub const BENCH_LATE_TICKS_MAX: u32 = 5;
/// Tempo massimo per catturare un assegnamento di assi o pulsanti.
pub const CAPTURE_TIMEOUT: Duration = Duration::from_secs(5);
/// Sale di 1 a ogni modifica che cambia il comportamento di `safety`, `gestures`,
/// `preflight`, `input`, `runtime`, `bench` (il giudice dei passi) o `bench_run` (la prova
/// intera che decide il «superato»), quando cambia la versione di SDL distribuita o quella del
/// firmware della scheda ammessa, e quando cambia la codifica dell'impronta di `config`: le
/// prove al banco salvate decadono. La prova non porta né la scheda né le versioni di SDL e
/// di G-Controller nell'impronta: le regge solo questa regola.
///
/// Storia:
/// - 2: il cancello vuole `FS_THR_VALUE` < `RC3_MIN` − 10 (task 11);
/// - 3: la scheda ha ArduCopter 4.8.0-dev (master): il cancello vuole anche il bit 14 di
///   `RC_OPTIONS` spento, `ARMING_RUDDER` 0 e `FS_THR_VALUE` ≥ 910 (task 12b);
/// - 4: il motore dei gesti dà gli eventi di «Spegni i motori» (partito, annullato con il
///   perché, scattato) e `reset`/`set_map` vogliono l'istante (task 8, giro 2). Il task 8
///   l'aveva portata a 3 in parallelo al task 12b: all'unione dei due rami è 4.
/// - 5: il runtime del pilota (task 18); il supervisore conta come fallimento un cambio di
///   modo fermato da G-Controller e ne rimanda il ripiego; il cancello dice «in dubbio» un
///   parametro in dubbio e vuole l'identità della scheda confermata. Con il giro 1 delle
///   correzioni (stesso ramo, mai unito con il 5 di prima): una scheda armata senza un Arm
///   di G-Controller porta in «Attesa ripresa», un cambio di scheda spegne il joypad, il
///   cancello e l'identità si guardano a ogni giro da attivato, le calibrazioni fermano solo
///   le azioni che avviano i motori, e la voce dell'identità ha un testo nuovo.
/// - 6: il runtime non salva la configurazione con il joypad attivato
///   (`PilotStatus::config_edit_blocker`, task 22).
/// - 7: nella prova a secco il runtime riconosce i gesti e non li fa agire (niente comandi,
///   niente cronologia della prova al banco), e azzera il motore dei gesti all'entrata e
///   all'uscita: un gesto tenuto oltre il cambio non si completa (task 23, correzione I1).
/// - 8: l'azzeramento all'entrata nella prova a secco avviene già nel giro che la chiede,
///   prima del riconoscimento: in quel giro nessun gesto si completa (task 23, giro 2).
/// - 9: la cronologia della prova al banco prende ogni HEARTBEAT e ogni RC_CHANNELS
///   arrivati (`vehicle::Arrivals`), non solo l'ultimo visto a ogni giro del pilota (prove
///   fragili rese deterministiche, sulla linea dell'unione dopo l'8; mai uscita da sola: la
///   0.2.6 non è stata distribuita, entra con la 0.2.7).
/// - 9 (sul ramo del joypad, in parallelo al 9 qui sopra): la prova al banco guidata (task
///   25 e il suo giro 1): `bench` e `bench_run` entrano nella regola; la prova vale per il
///   joypad, la configurazione e la scheda fissati all'avvio, il giudice riceve le voci in
///   ordine con il ritardo `PASS_LAG`, e una prova senza i conti dei tentativi (schema 1)
///   non vale più. Giro 2: `PASS_LAG` comprende il giro di pubblicazione del collegamento
///   (170 ms), una voce più in ritardo ferma il passo o rifà il passo superato che poteva
///   smentire, e il verdetto si guarda dopo tutte le voci di un istante. Giro 3: il primo
///   invio di un comando entra nella cronologia all'istante dell'ordine (`runtime`), al
///   passo 9 un `ForceDisarm` inviato fra la partenza del gesto e lo scatto fa fallire il
///   passo (`bench`), e una prova salvata che una voce in ritardo rimette in dubbio si
///   toglie dal file. Giro 4: il gesto del pilota allo stesso istante del primo invio del
///   disarmo conta come sua causa (`bench`), e una prova smentita non vale più nel runtime
///   anche se il file non si scrive o è cambiato da fuori (`runtime`, `BENCH_WITHDRAWN`).
///   Giro 5: con il file che non si scrive il runtime dice che la prova smentita è ancora
///   nel file e varrebbe al prossimo avvio (`BENCH_WITHDRAWN_IN_FILE`) e la pagina ritenta
///   la rimozione finché non riesce; una prova in corso con un'altra pagina davanti tiene in
///   coda le voci della cronologia, così una voce in ritardo uscita nel frattempo rimette in
///   dubbio il passo superato che smentisce (la pagina, con `BenchRun::feed`). Giro 6: dopo
///   una coda buttata la prova ricomincia dal passo 1 con la cronologia che riprende dalla
///   sua prima voce, senza un «dati persi» né un tentativo scartato al passo 1 che il pilota
///   non ha fatto (ma con il giudice del passo 1 aperto prima del buco: il primo giro
///   completo del pilota finiva in «Fallito», corretto al giro 7); la prova segue la
///   cronologia anche con la finestra ridotta a icona (`App::logic`); il testo di
///   `BENCH_WITHDRAWN_IN_FILE` dice che la prova «potrebbe» valere al prossimo avvio. Giro
///   7: dopo la coda buttata il giudice del passo 1 si apre oltre il buco, dopo la
///   cronologia di adesso data con il passo fermo e senza contare, come dopo «Ripeti il
///   passo» (`BenchRun::restart_after_gap`): niente «Fallito» per un buco di HEARTBEAT che
///   il pilota non ha fatto, mai un «superato» in più; le voci tenute in coda con la pagina
///   non a schermo non arrivano al giudice del passo in corso, che si rifà al ritorno
///   (`BenchRun::catch_up`, `AWAY_RUN`: la coda costa un tempo lineare, non quadratico, e
///   fuori dalla pagina nessun passo si supera); la domanda della chiusura con il flusso
///   attivo e la scheda armata c'è anche con la finestra ridotta a icona (il guscio, in
///   `App::logic`) (ma con la regola «coda non vuota = pagina non a schermo», mentre `watch`
///   gira prima di ogni disegno: con la pagina davanti il passo si riapriva a quasi ogni
///   fotogramma e nessun passo più lungo di un fotogramma si superava, corretto al giro 8).
///   Giro 8: l'uscita dalla pagina la segna un `watch` senza disegno dal `watch` di prima, e
///   dopo qualunque uscita il passo in corso si rifà, anche senza voci in coda; con la
///   pagina a schermo la coda di un giro va al giudice come la cronologia; dopo la coda
///   buttata, con la cronologia vuota al ritorno, il passo 1 resta fermo senza contare fino
///   alla prima voce (`BenchRun::restart_after_gap` dice di no) (ma il giudice sostituito si
///   contava all'istante della ripresa, senza le voci arrivate durante il fermo: scadenze
///   passate davano fallimenti mai avvenuti, salvati con la prova; e l'attesa della prima
///   voce si riconosceva dal testo del fermo, corretto al giro 9). Giro 9: una regola sola
///   per tutti i fermi della prova (`bench_run::Pause` e «Ripeti solo questo passo»): i conti del
///   giudice si fissano all'istante del fermo, il giudice nuovo si apre dopo l'ultima voce
///   ricevuta, un fermo non aggiunge tentativi né fallimenti, la causa è un valore; con una
///   prova in corso la pagina del joypad trattiene all'armamento (ma anche con il joypad
///   attivato per il volo, così una prova lasciata a metà teneva l'armamento di un volo vero
///   lontano dalla sua schermata; e i conti si fissavano senza le voci degli ultimi
///   `PASS_LAG`, con un tentativo cominciato e interrotto da un fermo che spariva dai conti
///   salvati, corretto al giro 10). Nessun criterio del giudice cambia: il numero resta 9.
///   Giro 10: la pagina del joypad trattiene all'armamento solo con il joypad attivato per
///   la prova (letto da `BenchTab::watch` a ogni giro); a ogni fermo il giudice riceve le
///   voci già arrivate prima di fissare i conti, e un tentativo che il pilota aveva già
///   cominciato e che il fermo interrompe vale come scartato, come con «Ripeti solo questo passo»;
///   il fermo in sé non aggiunge mai fallimenti né tentativi non cominciati (ma i conti si
///   fissavano all'ultima voce ricevuta, non `PASS_LAG` prima: una scadenza di quegli ultimi
///   170 ms rispettata da una voce della scheda ancora in viaggio si salvava come
///   fallimento, corretto al giro 11). Nessun criterio del giudice cambia: il numero resta
///   9. Giro 11: a ogni fermo i conti si fissano all'istante fin dove le voci sono complete,
///   letto prima di dare al giudice quelle arrivate, come nel giudizio di ogni giro; il
///   tentativo cominciato e non giudicato a quell'istante vale come scartato, una volta, e
///   un PC lento visto fra quelle voci fissa i conti allo stesso istante. Nessun criterio
///   del giudice cambia: il numero resta 9.
/// - 10: unione delle due linee nella 0.2.7 (il 9 della cronologia con ogni voce arrivata
///   e il 9 della prova al banco, numerati in parallelo, come per il 4): una prova salvata
///   con il 9 di una linea non vale, perché l'altra linea non l'ha provata.
/// - 11: le azioni della schermata di volo (task 32 del piano del volo): il supervisore
///   prende «Arma» dallo schermo (`Intent::Arm`, lo stesso cancello e lo stesso Arm seguito
///   del gesto, solo con il joypad attivato per il volo e in comando), «Disarma» (il
///   disarmo normale) e «Decolla» (`Intent::GuidedTakeoff`: Guided, poi NAV_TAKEOFF solo
///   con l'ACK accettato e l'HEARTBEAT in Guided, entro `TAKEOFF_GUIDED_WAIT`; ogni azione
///   di volo del pilota lo ferma); il runtime fa cadere «Arma» e «Decolla» dello schermo
///   durante una calibrazione e con gli override scartati, come i gesti, e dà al
///   supervisore il «a terra» dell'HEARTBEAT (`VehicleFacts::on_ground`). Giro 1 della
///   revisione del task 32: «Arma» e «Decolla» premuti mentre il pilota era fermo cadono
///   come le pressioni del joypad (più vecchi di `LIFE_SILENCE` o visti nel giro dopo un
///   buco, `runtime::late_intent`); «Decolla» vuole il pilota in comando (Comando o
///   Rampa, joypad vivo) anche all'intento, come nell'attesa di Guided, e con il suolo
///   non noto dice il perché (failsafe, avvio) dal `system_status` che il runtime gli dà
///   (`VehicleFacts::system_status`); un decollo annullato dopo il Guided accettato dice
///   che la scheda resta in Guided; nel worker ogni comando del pilota chiude il
///   NAV_TAKEOFF aperto e il NAV_TAKEOFF si ripete solo con l'HEARTBEAT in Guided, e
///   Guided vuole l'identità della scheda anche da armata. Giro 2: il decollo dallo
///   schermo (`VehicleCommand::Takeoff` con `after_guided`) parte dal worker solo con
///   l'ultimo Guided accettato e nessun altro comando aperto dopo di lui, da qualunque
///   sorgente (`Refusal::TakeoffAfter`, `Refusal::TakeoffWithoutGuided`), e solo lui si
///   ripete soltanto in Guided (`CommandResult::NotRepeated`); il gesto «Decollo» torna a
///   ripetersi nel modo del pilota; con il Guided senza risposta e l'HEARTBEAT fresco in
///   Guided l'avviso dice che la scheda resta in Guided. Giro 3: anche al primo invio il
///   decollo dallo schermo vuole l'ultimo HEARTBEAT del worker in Guided
///   (`Refusal::TakeoffNotInGuided`), e un comando diretto premuto dopo «Decolla» vince
///   sempre: l'intento letto nello stesso giro cade, il Guided non parte se dalla lettura è
///   arrivato un comando diretto (`runtime::Inner::directs`), e il decollo fatto cadere da
///   un comando diretto lo dice (`SCREEN_TAKEOFF_OVERRIDDEN`); lo stesso per l'Arm di
///   «Arma» e del gesto «Arma / disarma», che non arriva mai alla scheda dopo un comando
///   diretto premuto dopo (`runtime::ARM_OVERRIDDEN`). Giro 4: anche «Arma fuori centro»
///   del banco cade se letto prima di un comando diretto; un disarmo o «Spegni i motori»
///   chiudono nel worker il Guided aperto del decollo dallo schermo, che non si ripete
///   più, e l'avviso con la scheda disarmata non consiglia «Atterra» e dice che la scheda
///   resta, o con il Guided senza risposta può essere, in Guided. Nei giri del task 32 il
///   numero è rimasto 11, perché la 11 non era ancora uscita dal ramo. Task 36 (il selettore
///   «Modo» della schermata, giri 1 e 2): un intento nuovo (`Intent::ScreenMode`) che
///   rispetto al `SetMode` della fascia può solo non partire, controllato all'invio sotto
///   il lucchetto dei comandi diretti, e la conferma dei modi per la pagina
///   (`PilotStatus::mode_confirmed`); al banco il selettore è spento. Nessun criterio del
///   supervisore, della cronologia o del giudice della prova cambia: il numero resta 11; la
///   11 è uscita con la 0.2.8.
/// - 12: il disarmo si deve sempre poter dare (decisione del proprietario, 07/12/2026). Il
///   gesto «Arma / disarma» con la scheda armata o di stato ignoto manda il disarmo normale
///   (param2 = 0, mai il 21196) anche prima di riprendere il comando (Perso, Ripiego,
///   Attesa ripresa), con il nostro Arm in attesa, in Pronto con lo stato ignoto e con gli
///   override scartati dalla scheda; prima dava un avviso o cadeva. L'armamento non
///   cambia: solo in Pronto, con la scheda letta disarmata e senza blocchi, e mai con gli
///   override scartati.
/// - 13: la prova al banco è consigliata, non obbligatoria (decisione del proprietario,
///   08/12/2026). In `preflight` la voce 3 senza la prova valida è un avviso (`Warn`) e non
///   blocca più l'attivazione per il volo né l'armamento; bloccano solo le voci `Fail`. Al
///   banco la voce 3 resta la conferma delle eliche tolte e blocca come prima. Nella stessa
///   revisione la prova al banco riceve lo stato di prima della cronologia
///   (`PilotStatus::timeline_base`, `BenchRun::seed`): la guida, la salute e le levette ferme
///   da oltre `TIMELINE_SPAN` uscivano dalla cronologia e il passo restava per sempre con la
///   guida ignota; e un passo non pronto mostra come sola cosa da fare la riga «Pronto» con
///   il gesto che lo rende pronto (`StepJudge::ready_action`), senza azioni «Adesso» che non
///   conterebbero; per un passo armato con la scheda disarmata nel modo sbagliato il gesto è
///   prima il modo AltHold, poi l'armamento. Con l'attivazione per la prova e le eliche
///   confermate tolte la voce 3 è un'informazione (`Info`), non un «Ok» da via al volo.
///   Nessun criterio di superamento cambia.
/// - 14: l'«uscita ferma» dell'eco della scheda ammette il tremolio (decisione del
///   proprietario, 08/12/2026): nel runtime l'attesa di `ECHO_STABLE` riparte solo quando il
///   PWM del modello di un canale esce di più di `ECHO_STILL_US` da quello dell'uscita con
///   cui è cominciata (`preflight::echo_still`), non a ogni unità; senza modello della
///   scheda riparte a ogni uscita diversa, come prima, e riparte anche quando il modello
///   cambia (`preflight::EchoWindow`). Il confronto dell'eco resta a ±
///   `ECHO_TOLERANCE_US` con l'ultima uscita, e due uscite della stessa finestra non
///   distano mai più di così. Con un joypad vero, una levetta tenuta in fondo
///   tremava sull'altro asse e l'eco non si verificava mai: «Arma fuori centro» del passo 2
///   era sempre rifiutato. L'avviso del rifiuto comincia con `safety::BENCH_ARM_REFUSED`.
/// - 15: nella prova al banco il giudice conta `DISARM_DELAY` dimezzato solo quando la scheda
///   può dimezzarlo (`bench::disarm_can_halve`: un `RCn_OPTION` a 31, 32 o 165 o non letto,
///   o una funzione ausiliaria del joypad fra quelle), altrimenti intero: con 10 s il gesto
///   dei passi 3, 6 e 9 ha 7,5 s dall'armamento invece di 2,5 s. Le scadenze della scheda
///   non cambiano.
/// - 16: al passo 2 della prova al banco un armamento rifiutato solo per motivi che non sono
///   di una levetta (GPS senza fix, recinto senza posizione, batteria bassa: la scheda li
///   controlla prima delle levette) scarta il tentativo invece di farlo fallire, e dice che
///   il passo si fa con la scheda pronta ad armarsi (`bench::BOARD_NOT_READY`). Il motivo di
///   un'altra levetta resta un fallimento; i criteri di superamento non cambiano.
/// - 17: nella prova al banco, senza interblocco né arresto d'emergenza, il giudice conta il
///   disarmo automatico solo con la salita mandata sotto il centro di fila per `DISARM_DELAY`
///   (`StepJudge::descent_run`): in AltHold, a terra, con la salita non sotto la banda morta
///   la scheda avvia i motori per il decollo e `auto_disarm_check` azzera il timer
///   (verificato su master e 4.7, e nel log della scheda del 10/12/2026: armata 12 s con la
///   salita al centro, disarmata dal comando di G-Controller). I passi 3, 6 e 9 non hanno
///   più il limite di 7,5 s dall'armamento, troppo stretto per una persona; con
///   l'interblocco o l'arresto d'emergenza il conteggio resta quello della revisione 15. Il
///   simulatore segue la scheda: a terra in AltHold e Loiter non si disarma da solo con la
///   salita al centro.
/// - 18: in volo, con il joypad attivato per il volo, un singhiozzo del joypad (fotografia
///   vecchia o muta) più corto di `PAD_HICCUP_GRACE` non è una perdita: levette neutre
///   intanto, poi il comando torna con la rampa (`RESUME_RAMP`), senza Loiter, disarmo né
///   ripiego. Oltre, e subito per uno scollegamento, una mappa cambiata o gli override
///   scartati, la procedura di perdita come prima. A terra e al banco non cambia niente.
///   Richiesta del proprietario del 13/12/2026, dopo un blocco di circa 100 ms del PC nel
///   simulatore che aveva fatto partire Loiter e poi RTL.
pub const SAFETY_REVISION: u32 = 18;
/// Modi di volo in cui il pilota può stare: AltHold, Loiter, PosHold.
pub const PILOT_MODES: [u32; 3] = [2, 5, 16];
/// Perdite di pacchetti, in percentuale, da cui il collegamento va in avviso.
pub const LINK_LOSS_WARN: f32 = 5.0;
/// `RCn_MIN` più alto che il cancello accetta sui canali 1-4, in µs.
pub const RC_MIN_HIGHEST: i32 = 1300;
/// `RCn_MAX` più basso che il cancello accetta sui canali 1-4, in µs.
pub const RC_MAX_LOWEST: i32 = 1700;
/// `RCn_MIN` più basso che il cancello accetta sui canali 1-4, in µs: per la scheda un
/// PWM 0 è «nessun override».
pub const RC_PWM_LOWEST: i32 = 800;
/// `RCn_MAX` più alto che il cancello accetta sui canali 1-4, in µs.
pub const RC_PWM_HIGHEST: i32 = 2200;
/// `RC_FS_TIMEOUT` più lungo che il cancello accetta, in secondi: se il PC o il
/// collegamento cadono, la scheda vola con le ultime levette per tutto quel tempo.
pub const RC_FS_TIMEOUT_MAX_S: f32 = 2.0;
/// `FS_GCS_TIMEOUT` più lungo che il cancello accetta, in secondi.
pub const FS_GCS_TIMEOUT_MAX_S: f32 = 5.0;
/// Margine di `FS_THR_VALUE` sotto `RC3_MIN`, in µs: il cancello vuole `FS_THR_VALUE` <
/// `RC3_MIN` − 10, come il controllo della scheda «Check FS_THR_VALUE» (RC3_MIN >
/// FS_THR_VALUE + 10). Così la discesa piena (z 0 → `RC3_MIN`) non fa mai scattare il
/// failsafe del gas, che su master (4.8.0-dev) scatta anche con il gas uguale a
/// `FS_THR_VALUE` (`<=`; la 4.7.3 solo sotto): `RC3_MIN` resta almeno 11 µs sopra.
pub const FS_THR_MARGIN_US: i32 = 10;
