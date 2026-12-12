---
version: 1
slug: "docs-bozze-g-controller-bozze-html"
primary_target: "Docs/Bozze/G-Controller_bozze.html"
related_targets: []
---

## Scope

Bozze cliccabili (HTML, solo anteprima del futuro programma egui) delle schermate: Panoramica, Stato dei sensori, Parametri, Calibrazione accelerometri, Bussola, e il cruscotto di volo che compare da armato. Modo: Operate. Due temi: scuro e chiaro, stessa grammatica.

Utenti: chi configura la FC_RPi3, anche persone nuove del progetto. Compito: capire cosa manca, calibrare, controllare i sensori, gestire i parametri; in volo leggere assetto, quota, velocità, rotta, batteria.

Momento memorabile: le calibrazioni dal vivo, il drone disegnato che si muove come quello vero.

Da evitare (utente): effetti da videogioco o da astronave, densità alla Mission Planner, schermate vuote, troppo colore.

## Direction contract

THESIS: G-Controller parla la lingua dei colori dell'avionica: ogni colore ha un significato fisso (ciano = valore impostato, magenta = obiettivo, verde/ambra/rosso = stato) e il resto è neutro. Rifiuta il grigio uniforme di Mission Planner e il cruscotto al neon.

OWN-WORLD: Scuro: fondo blu notte #0B1118, pannelli #101A25, filetti #1D2B3A, testo #D8E4EE, ciano #2FD3C6. Chiaro da campo: fondo #F3F4F6, pannelli bianchi, testo #14181D, accento #1F6FEB. Etichette in maiuscoletto spaziato, numeri a spaziatura fissa tabellari, angoli 4-6 px, nessuna sfumatura né bagliore.

STORY: si apre, si capisce in un colpo d'occhio cosa manca, si clicca il prossimo pezzo, lo si fa guardando i sensori rispondere, si torna alla panoramica che si aggiorna.

FIRST VIEWPORT: barra di navigazione a sinistra con i pezzi numerati e il loro stato, barra in alto con veicolo, modo, batteria e armamento, a destra la lista "pronto al volo" e il drone disegnato dal vivo; striscia dei messaggi della scheda in basso. Mossa firma: il drone in linea vettoriale che segue l'assetto vero, con gli assi delle due IMU.

FORM: scelta dell'utente (opzioni B scuro e C chiaro della prima bozza a tre stili), che prevale sul sorteggio; seed key 93ffec15, direzione sorteggiata (Maschera e serigrafia) non adottata; la mappa della scheda resta come contenuto della pagina Stato.

FINISH: unreviewed and undocumented is unfinished; this build ends with the finish review, the verdict, DESIGN.md, and every shipping raster carrying its provenance
