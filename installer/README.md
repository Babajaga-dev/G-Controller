# Installatore di G-Controller

`build-msi.cmd` costruisce `installer\G-Controller-<versione>.msi`, un pacchetto
Windows Installer per tutto il computer (chiede i diritti di amministratore). La
versione è quella della sezione `[package]` di `crates\gc-app\Cargo.toml`.

File: `G-Controller.wxs` (pacchetto, file, registro, chiusura di G-Controller),
`Interfaccia.wxs` (sequenza delle finestre e le due finestre modificate),
`it-IT.wxl` (testi italiani propri), `licenza.rtf` (la licenza che
l'installatore mostra: le licenze OFL dei caratteri incorporati, la licenza zlib di
SDL3 e la MS-RL delle finestre), `MS-RL.txt` (Microsoft Reciprocal License del WiX Toolset, com'è in
<https://raw.githubusercontent.com/wixtoolset/wix/main/LICENSE.TXT>),
`misura_testi.py` (verifica che i testi delle finestre entrino nelle loro caselle),
`Licenze-terze-parti.txt` (i crate Rust dentro `gc-app.exe` con le loro licenze,
installato accanto all'eseguibile come le licenze OFL dei caratteri) e
`terze_parti.py`, che lo scrive. Accanto all'eseguibile l'installatore mette anche
`SDL3.dll` (la libreria per il joypad) e la sua licenza `LICENSE-SDL3.txt`, dalla
cartella `vendor\sdl3`.

Le finestre vengono da WixUI del WiX Toolset: `Interfaccia.wxs` (CartellaDlg,
ErroreDlg e la sequenza delle finestre) ne deriva ed è distribuito con la sua
stessa licenza, la MS-RL, che `licenza.rtf` riporta per intero dopo una nota su
`Interfaccia.wxs`.

## Licenze dei crate

`Licenze-terze-parti.txt` elenca i crate da cui è costruito `gc-app.exe`
(dipendenze normali di `gc-app` per Windows, senza quelle degli script di
compilazione o dei test), con versione, licenza e repository: prima quelli
nell'eseguibile, poi a parte le macro procedurali, che girano solo durante la
compilazione. Riporta una volta sola ogni testo di licenza della radice dei
pacchetti, poi i testi delle cartelle interne (per esempio le licenze dei
caratteri di egui in `epaint_default_fonts/fonts`, la licenza del codice
generato di `mavlink`). Per i crate il cui pacchetto non ha il testo della
propria licenza riporta quello scaricato una volta (01/12/2026, con il permesso
del proprietario) dal repository che il crate dichiara, al commit da cui è stato
pubblicato o al tag della versione: i file sono in `licenze-scaricate/`, con
indirizzo, data e controllo in `licenze-scaricate/INDICE.txt`; un crate senza
testo né nel pacchetto né lì è elencato con la licenza dichiarata e il
repository. Dice anche
quali caratteri di egui sono incorporati (la feature `monochrome_emoji_fonts`
aggiunge gli emoji). Riporta anche le attribuzioni di OpenStreetMap ed Esri, le condizioni
con cui la mappa della schermata di volo chiede le sue tessere. Usa solo dati locali (`cargo metadata --offline`, i
sorgenti già nel registro di cargo e `licenze-scaricate/`) e non scarica niente. Dopo ogni cambio di
`Cargo.lock`, dalla cartella `G-Controller`:

```
python -B installer\terze_parti.py
```

`build-msi.cmd` lancia lo stesso script con `--controlla` prima di compilare e
si ferma se il file non corrisponde più a `Cargo.lock`. Lo script termina con 0
se ha scritto il file (con `--controlla`, se è aggiornato), 1 (con l'errore di
cargo) se cargo non risolve le dipendenze senza rete, 2 se con `--controlla` il
file non è aggiornato.

## SDL3

`SDL3.dll` è SDL 3.4.20, licenza zlib, dal pacchetto ufficiale
`SDL3-devel-3.4.20-VC.zip` (<https://github.com/libsdl-org/SDL/releases/tag/release-3.4.20>).
I binari non hanno firma: la verifica è il digest SHA-256 che l'API di GitHub
dichiara per il pacchetto, confrontato con quello del file scaricato:

- zip: `1ec3009655ee37b1f73e52b3b120acc5afd8abaf9532f3303b1bf1dfe91b5969`;
- `SDL3.dll` (x64) dentro lo zip: `66844f10251cc1c10619ed5d8e4e3224f564900ee6d69ba87d63de782addae40`.

I due file e `LICENSE.txt` stanno in `vendor\sdl3` con le somme in `SHA256SUMS`.
`build-msi.cmd` confronta lo SHA-256 di `vendor\sdl3\SDL3.dll` con la sua riga di
`SHA256SUMS` prima di compilare e si ferma con «SDL3.dll diversa da quella
verificata» se sono diversi. La DLL viene installata da subito; la usa
`gc-pad` (task 14 del joypad), ma `gc-app` non dipende ancora da `gc-pad`: a
leggerla all'avvio sarà il task che collega il joypad all'applicazione. L'installatore non aggiunge
nessuna regola del firewall.

Per aggiornarla: scaricare il nuovo pacchetto, verificarne il digest con quello
dell'API di GitHub, copiare in `vendor\sdl3` `SDL3.dll`, `SDL3.lib` e
`LICENSE.txt`, aggiornare `SHA256SUMS`, `EXPECTED_VERSION` (in `gc-pad`) e la
versione di `sdl3-sys`, poi la sezione SDL3 di `licenza.rtf` e questo paragrafo.

## Costruirlo

Servono Rust, Python 3, il .NET SDK e le due estensioni di WiX 5.0.2 nella cache di WiX
(una volta sola per computer):

```
dotnet tool restore
dotnet wix extension add -g WixToolset.UI.wixext/5.0.2 WixToolset.Util.wixext/5.0.2
```

Poi, da qualsiasi cartella:

```
G-Controller\installer\build-msi.cmd
```

Lo script controlla che `Licenze-terze-parti.txt` segua `Cargo.lock` e che
`SDL3.dll` sia quella verificata, compila
`gc-app` in release, ripristina WiX come strumento locale
(`dotnet-tools.json`) e scrive la MSI accanto a sé; si ferma con un errore se
non trova la versione. MSI, `.wixpdb` e log non vanno nel repository.

Le icone e le due immagini delle finestre (`banner.bmp`, `dialog.bmp`) si
rifanno con `python -B assets\icon\gen_icons.py` (Python 3 con Pillow).

## Che cosa fa

- **Finestre**: prima installazione benvenuto → licenza → cartella → conferma.
  La finestra della cartella (predefinita `C:\Program Files\G-Controller`) ha la
  casella "Crea un collegamento sul desktop", spuntata in partenza.
- **Aggiornamento**: una MSI più nuova, o ricostruita con la stessa versione
  (ogni costruzione ha un ProductCode nuovo), lanciata sopra un'installazione
  esistente la riconosce dall'`UpgradeCode`: benvenuto → conferma, senza licenza
  né cartella. Installa nella cartella di prima, con la stessa scelta per il
  collegamento sul desktop (tutte e due ricordate in `HKLM\Software\G-Controller`,
  `InstallDir` e `DesktopShortcut`), poi toglie la versione vecchia. In
  Installazione applicazioni resta una sola voce. Rilanciare la stessa identica
  MSI apre invece Ripara / Rimuovi; una MSI più vecchia si rifiuta con un
  messaggio.
- **G-Controller aperto**: all'aggiornamento, alla riparazione e alla
  disinstallazione l'installatore chiude, prima di toccare i file, solo le copie
  di G-Controller avviate dalla cartella installata (una copia di sviluppo, per
  esempio da `target\release`, resta aperta). Lo fa con un comando PowerShell
  silenzioso: chiede a ogni copia di chiudere la finestra (salva le
  impostazioni), aspetta fino a 10 secondi che esca e chiude a forza solo quelle
  ancora aperte. Se non ce n'è nessuna non aspetta e non scrive nulla nel log.
  La cartella il comando la legge da `HKLM\Software\G-Controller\InstallDir` e
  parte solo se quel valore c'è: nel testo di PowerShell non entra la cartella
  scelta, così un nome con `$`, `` ` `` o `$( )` resta un nome e non diventa
  codice eseguito come amministratore.
- **Dopo una chiusura forzata** l'installatore aspetta 3 secondi prima di
  controllare i file in uso. Senza questa pausa, nelle prove con una copia che
  non rispondeva (4 prove su 4) il controllo dei file in uso di Windows
  Installer (azione InstallValidate, tra le due righe `Note: 1: 2727` del log)
  restava fermo 30-56 secondi, con il Restart Manager spento e anche acceso,
  anche aspettando che il processo fosse uscito; con la pausa (7 prove su 7)
  dura meno di un secondo. Non succede se la copia si chiude normalmente, né se
  la stessa copia bloccata viene chiusa a forza prima di avviare l'installatore:
  a fermarsi è Windows Installer quando il suo controllo parte subito dopo la
  chiusura forzata di una finestra che non risponde.
- **Collegamenti**: nel menu Start e, se scelto, sul desktop, con l'icona
  dell'eseguibile. Dalla riga di comando `DESKTOPSHORTCUT=0` toglie quello sul
  desktop solo alla prima installazione; dopo vale, per scelta, quella salvata:
  aggiornamenti e riparazioni, che non mostrano la finestra della cartella, la
  rileggono dal registro anche se la riga di comando dice altro. Per cambiare
  idea: disinstallare e reinstallare.
- **Disinstallazione**: toglie programma, licenze, collegamenti e
  `HKLM\Software\G-Controller`. Le impostazioni personali
  (`%APPDATA%\G-Controller`, scritte da G-Controller stesso) restano, come
  all'aggiornamento. Nella stessa cartella c'è anche la chiave ArcGIS delle mappe,
  se è stata salvata (`data\arcgis-key.dpapi`, cifrata da Windows per l'utente):
  resta anche lei. Per toglierla: «Rimuovi la chiave» in Impostazioni → Mappe prima
  di disinstallare, oppure cancellare quel file. I collegamenti hanno come chiave un valore in
  `HKCU\Software\G-Controller` dell'utente che ha installato (lo vogliono le
  verifiche ICE di Windows Installer): la disinstallazione lo toglie dal profilo
  di chi disinstalla, quindi se è un altro amministratore quella chiave (due
  numeri) resta nel profilo di chi aveva installato.

## Icone

`assets\icon\gen_icons.py` disegna ogni misura a sé: a 16 px cerchio diviso e
barra ciano; a 20 px anche il punto centrale del simbolo del velivolo; a 24 px
in più l'anello; a 32-40 px anello, ali dritte staccate e punto; a 48-64 px
tutto (ali a L, punto, anello, indice magenta); a 128-256 px anche la scala di
rollio. L'eseguibile contiene l'ICO con tutte le misure (Esplora risorse,
collegamenti, app aggiunta alla barra delle applicazioni). La finestra aperta
usa invece la PNG da 64 px, che eframe riduce alle misure del sistema: da 64 px
le icone della barra del titolo restano nitide fino al 200 %, mentre da 256 px
la scala di rollio diventerebbe una sbavatura; oltre il 200 % eframe la
ingrandisce e perde un po' di nitidezza.

## Testi delle finestre

Nessun testo può andare a capo oltre la sua casella o essere tagliato. Dopo ogni
modifica ai testi (`it-IT.wxl`) o alle finestre (`Interfaccia.wxs`), ricostruita
la MSI, dalla cartella `G-Controller` (per la versione di adesso):

```
python -B installer\misura_testi.py installer\G-Controller-0.1.0.msi
```

Termina con codice 0 se tutti i testi entrano, 1 se almeno uno no, 2 (con la
riga d'uso) se manca il file .msi.

Lo script misura con GDI, a 96, 120 e 144 dpi (100, 125 e 150 %), ogni testo
scritto nella MSI che le finestre mostrano, contro la sua casella: testi,
pulsanti, caselle e pulsanti di opzione di tutte le finestre; le intestazioni
delle colonne degli elenchi dei volumi; le righe di avanzamento (anche "Raccolta
delle informazioni necessarie in corso...") in ogni casella che le mostra; i
messaggi di errore di Windows Installer in italiano e quello della versione più
recente già installata. Il carattere è quello della MSI: Tahoma 8, Tahoma 9
grassetto per i titoli, Tahoma 12 per quelli grandi. Stampa una tabella con
tutte le misure e termina con un errore se un testo non entra. Non misura i dati
che Windows inserisce durante l'installazione (percorso della cartella, righe
degli elenchi di volumi, applicazioni e cartelle, nomi dei file in corso di
copia), i testi della MSI che queste finestre non mostrano (albero delle
funzionalità, tempo rimanente), i titoli delle finestre (la barra del titolo li
accorcia con i puntini), i suggerimenti dei controlli (la finestrella si adatta
al testo) né la licenza (scorre). Per far entrare tutti i testi:

- `it-IT.wxl` sostituisce la descrizione della finestra della cartella, il
  pulsante "Indietro" della finestra di attesa del calcolo dello spazio, un
  testo di avanzamento (COM+) e l'intestazione "Dimensioni disco" degli elenchi
  dei volumi, ora "Dimensione" (39 px di margine a 144 dpi): entrava per 2 px,
  troppo poco per colonne che qui non si sono potute vedere; le altre
  intestazioni hanno almeno 29, 40 e 44 px di margine a 96, 120 e 144 dpi;
- `Interfaccia.wxs` usa una finestra degli errori più grande di quella di WixUI,
  dove alcuni messaggi (1603, 1605, 1720 e altri) verrebbero tagliati.

## Comandi utili

Da un prompt dei comandi come amministratore, nella cartella `installer`
(`0.1.0` è la versione del momento):

```
rem installazione silenziosa in un'altra cartella, con il log
msiexec /i G-Controller-0.1.0.msi /qn INSTALLFOLDER="C:\Temp\GC-test\" /l*v install.log

rem senza il collegamento sul desktop (solo alla prima installazione;
rem dopo vale la scelta salvata)
msiexec /i G-Controller-0.1.0.msi /qn DESKTOPSHORTCUT=0

rem disinstallazione (con la MSI della versione installata)
msiexec /x G-Controller-0.1.0.msi /qn /l*v uninstall.log
```

## Regole da non rompere

- L'`UpgradeCode` in `G-Controller.wxs` non cambia mai: è quello che fa
  riconoscere l'installazione esistente.
- Componenti e `Guid` (regole dei componenti di Windows Installer), rispetto
  all'ultima versione distribuita. La versione vecchia si toglie *dopo* aver
  installato la nuova (`afterInstallExecute`): un suo componente il cui `Guid`
  la nuova non ha più viene rimosso con tutte le sue risorse, anche quelle che
  la nuova ha appena messo con lo stesso nome nella stessa cartella. Per il
  componente `Programma` vorrebbe dire cancellare il `gc-app.exe` nuovo e, con
  `RemoveRegistryKey`, tutta `HKLM\Software\G-Controller`. Quindi:
  - un componente esistente non cambia: stesso `Guid` e stesse risorse. Un file
    che cambia solo contenuto (`gc-app.exe` ricostruito: stesso nome, byte
    nuovi) tiene il `Guid`, proprio perché con un `Guid` nuovo la rimozione del
    vecchio cancellerebbe l'exe appena installato;
  - le risorse nuove vanno in un componente nuovo, con un `Guid` nuovo;
  - se le risorse di un componente esistente devono cambiare, il componente
    prende un `Guid` nuovo **e** ogni sua risorsa un nome o una cartella nuovi,
    così la rimozione del vecchio non tocca niente del nuovo; oppure quella
    versione toglie la vecchia prima di installare la nuova
    (`MajorUpgrade Schedule="afterInstallValidate"`), e allora le regole dei
    componenti non contano. Il predefinito resta `afterInstallExecute`: i
    componenti in comune non vengono mai tolti e reinstallati, restano
    installati per tutto l'aggiornamento (anche se, con `REINSTALLMODE=amus`, la
    versione nuova ne riscrive comunque tutti i file, i valori di registro e i
    collegamenti).
- `dotnet wix msi validate G-Controller-<versione>.msi` dà due avvisi voluti:
  ICE40 (`REINSTALLMODE=amus`, perché una MSI ricostruita con la stessa versione
  sostituisca comunque `gc-app.exe`) e ICE61 (l'aggiornamento accetta anche la
  stessa versione, `AllowSameVersionUpgrades`).
