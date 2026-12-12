# Video della telecamera nell'HUD — proposta e realizzazione (09/12)

Stato: **approvata dal proprietario il 09/12 (1280×720, servizio scritto qui con avvio
automatico) e realizzata in G-Controller 0.4.4**. Lo stesso giorno la risoluzione è scesa a
**640×480** perché a 720p la telecamera disturba il GPS (misure in fondo). Le misure vere sono in fondo.

## Cosa si vuole

- Nella Schermata di volo il riquadro in alto a destra oggi disegna l'orizzonte
  artificiale (cielo/terra) con sopra i simboli dell'HUD. Con la telecamera accesa
  lo sfondo diventa il **video**, e i simboli restano sopra: HUD in stile realtà
  aumentata (linea dell'orizzonte, scala di beccheggio, arco di rollio, nastri,
  rotta, angoli).
- L'**orizzonte artificiale classico** (sfera cielo/terra con aereo fisso) diventa
  uno **strumento a parte** nella griglia sotto.
- Senza video (telecamera spenta, collegamento perso, video vecchio) l'HUD torna
  da solo allo sfondo cielo/terra di oggi, con l'etichetta che dice perché. Mai un
  fotogramma fermo spacciato per vivo (stessa regola dell'assetto `Att::Stale`).

## Soluzione consigliata

**Sulla scheda:** `rpicam-vid` con l'encoder H.264 **hardware** del Pi 4, in un
servizio systemd che ascolta in TCP e parte solo quando G-Controller si collega.

```
rpicam-vid -t 0 -n --width 640 --height 480 --framerate 30 \
  --codec h264 --profile baseline --inline --intra 15 --bitrate 3000000 \
  --flush --listen -o tcp://0.0.0.0:5600
```

- Niente `--rotation`: la camera è montata capovolta e l'immagine la raddrizza già il
  sistema con `dtoverlay=imx219,rotation=0` (thread «Verificare la telecamera», scheda e
  repo del firmware). Un `--rotation 180` in più la capovolgerebbe di nuovo.
- `--listen` + `Restart=always`: nessun IP del PC da configurare, nessun flusso
  quando nessuno guarda, ripartenza automatica se G-Controller si scollega.
- `nice` alto (es. `Nice=10`) e `CPUAffinity` lontano dal core di ArduCopter, così
  il video non gli ruba tempo.

**Su G-Controller:** un modulo `video` piccolo e isolato.
- Un thread apre `tcp://192.168.100.204:5600` (indirizzo nelle impostazioni,
  accanto a quello MAVLink), legge lo stream Annex-B e lo decodifica con il crate
  **`openh264`** (feature `source`: il codice di Cisco compilato da cargo, nessuna
  DLL da installare, va nell'MSI senza passi in più).
- Tiene **solo l'ultimo fotogramma** (decodifica tutto, mostra l'ultimo: la coda
  non cresce mai, la latenza non si accumula) e la sua età.
- La pagina di volo lo carica in una texture di egui e la disegna come sfondo
  dell'HUD al posto di cielo/terra; i simboli di oggi restano identici sopra.
- Stato a tre valori come l'assetto: `Vivo`, `Vecchio` (> 0,5 s), `Assente`.

**Griglia degli strumenti:** l'orizzonte classico come colonna a sinistra alta due
righe (quadrante tondo, più grande degli altri), poi i sei strumenti di oggi 3+3.
I minimi della pagina (`flight::layout`) crescono di una colonna; le prove di
«niente scritte sovrapposte» si estendono alla nuova cella.

## Perché questa e non le altre

| Opzione | Pro | Contro |
|---|---|---|
| **H.264 hardware via TCP + openh264** (consigliata) | CPU del Pi quasi zero (encoder VideoCore); 2–3 Mbit/s; una sola dipendenza Rust; niente da installare sul PC | su Wi-Fi molto disturbato TCP può avere scatti (si mostra comunque l'ultimo fotogramma) |
| H.264 via UDP grezzo | latenza minima | un pacchetto perso sporca l'immagine fino al prossimo I-frame; serve l'IP del PC sulla scheda |
| MJPEG (decodifica con `image`, già presente) | nessuna dipendenza nuova; fotogrammi indipendenti | in `rpicam-vid` l'MJPEG è codificato **in software** sulla CPU del Pi, proprio dove gira ArduCopter; 10–20 Mbit/s |
| GStreamer / ffmpeg / RTSP | standard, usabile anche da QGC | runtime pesante da installare su Windows e sul Pi; troppo per un solo riquadro |
| Media Foundation di Windows (decodifica hardware) | GPU del PC | molto codice COM per un 720p che `openh264` decodifica in pochi ms |

Latenza attesa: circa 150–250 ms dalla lente allo schermo (stima, da misurare al
banco con un cronometro inquadrato). Per pilotare a vista basta; per FPV puro no,
ma non è l'obiettivo.

## Come è stato fatto (09/12)

- Scheda: `seacontroller-video.service` nel repo del firmware (`hwdef/SeaController`, installato
  da `seacontroller-install.sh`); `bcm2835_codec` tolto dalla blacklist dei moduli, perché è
  l'encoder H.264 hardware. Niente `--rotation`: l'immagine la raddrizza già il `dtoverlay`.
- G-Controller: `crates/gc-app/src/video.rs` (thread, OpenH264, ultimo fotogramma, `Shown`),
  indirizzo dall'IP da cui parla la scheda collegata (`LinkStats::board_ip`, `video::board_of`), anche in UDP, sfondo e etichetta in
  `pages/volo/hud.rs`, velo scuro sopra il video per leggere i simboli.
- Orizzonte classico e strumento della corrente nella griglia degli strumenti, ora 4+4.

## Misure al banco (09/12, ArduCopter acceso)

- `rpicam-vid`: circa 9 % di un core del Pi; ArduCopter invariato.
- Banda: 2,7 Mbit/s; primi byte 0,6 s dopo il collegamento.
- G-Controller con il video a schermo: circa mezzo core del PC (decodifica e disegno a 30 fps).
- Bussola di bordo: circa 9 mG di spostamento orizzontale con il video acceso (circa 2° di
  rotta), che torna allo spegnimento.
- Il servizio riparte da solo dopo ogni scollegamento di G-Controller.
- La latenza dalla lente allo schermo non è ancora misurata con un cronometro inquadrato.

## GPS e risoluzione (09/12 sera, `rf_check.py` con ArduCopter fermo, tre misure di seguito)

| | video spento | 640×480 | 1280×720 |
|---|---|---|---|
| Indice di disturbo CW (jamInd /255) | 17 | 24-25 | 69 |
| Segnale dei 4 satelliti migliori | 31,0 dB-Hz | 30,8 dB-Hz | 22,5 dB-Hz |

A 720p la telecamera e il suo flat mettono picchi nella banda L1 (1559,8, 1562,5, 1564,3 MHz)
e tolgono circa 8 dB di segnale, abbastanza da perdere il fix al chiuso; a 640×480 il GPS va
come a telecamera spenta. Il servizio ora gira a 640×480 (repo del firmware, `aa6331b922`).
L'HUD non cambia: `cover_uv` riempie il riquadro con qualunque proporzione senza deformare.
