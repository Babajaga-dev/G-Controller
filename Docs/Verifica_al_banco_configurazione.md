# G-Controller: verifica al banco delle pagine di configurazione (task 16 del piano)

Lista del proprietario per il task 16 di [Piano_Configurazione.md](Piano_Configurazione.md), «Verifica al banco con il proprietario»: le cinque pagine Telaio e verso della scheda, Batteria, Failsafe, Parametri iniziali e Filtro notch sulla scheda vera. Gli esiti si scrivono qui, con la data; se il banco smentisce una tolleranza, si corregge nel codice con il suo test (`calc/battery.rs`) e nei documenti, altrimenti si scrive «confermata».

Prima di cominciare:
- **Sempre senza eliche.**
- MSI installata della versione da provare, FC accesa sulla rete di casa, collegamento UDP 14550 (quello predefinito), Mission Planner chiuso, multimetro a portata.
- Le pagine non scrivono mai sulla scheda: ogni proposta va alla pagina Parametri, che la scrive con «Scrivi sulla scheda» e la rilettura. Oltre 5 modifiche i Parametri chiedono la revisione.

## 1. Apertura

- [ ] Avvio senza argomenti, parametri letti. Le cinque pagine si aprono; la pastiglia in testa a ognuna dice la stessa parola e lo stesso dettaglio della riga del pezzo nella Panoramica.

## 2. Telaio e verso della scheda (prove 8.1 e 8.2)

- [ ] `FRAME_CLASS` 1 e `FRAME_TYPE` 1 letti (Quad X); `AHRS_ORIENTATION` 4 letto, con la tessera «letto · consigliato».
- [ ] **Alza il muso del drone**: il beccheggio sale (positivo = muso in su) e il disegno segue il drone.
- [ ] **Offset (prova 8.2):** misura col metro la posizione del punto O (centro della piastra del case, alla quota della faccia superiore della FC) rispetto al baricentro, X avanti, Y destra, Z giù: ______ / ______ / ______ cm. Scritta nella pagina, le tre posizioni calcolate (IMU 1, IMU 2, antenna GNSS) si leggono prima di «Proponi gli offset» e i nove valori `INS_POS1_*`, `INS_POS2_*`, `GPS1_POS_*` sono diversi. Proposti e scritti dai Parametri.
- [ ] Riavvio dalla pagina: la riga «Serve il riavvio» sparisce.
- [ ] Il telaio vale dall'avvio: con `FRAME_*` scritti e non ancora riavviati, la prova motori resta rifiutata fino al riavvio? ______

## 3. Batteria (prove 4.2, 4.3)

- [ ] **Tensione (4.2)** col multimetro: errore prima ______ % e dopo la taratura ______ %, sotto 1 %.
- [ ] **Corrente (4.3)** alimentando da P3/P5 con un carico noto e il multimetro in serie, uno o due punti: offset ______ A (< 0,1 A), errore ______ % (< 3 %).
- [ ] Con il cablaggio di volo (due XT60) la tensione letta dalla FC è quella della batteria dei motori? ______
- [ ] Soglie proposte e scritte: armamento 11,3 V, bassa 10,5 V, critica 10,2 V (3S).
- [ ] I veri moltiplicatori della scheda contro le scelte del finto (`TRUE_VOLT_MULT` 15,9 e `TRUE_AMP_PERVLT` 28,0, che non sono fatti): ______ / ______.
- [ ] `BATT_MONITOR` 0 sulla scheda: niente BATTERY_STATUS (il finto lo manda dal modello di volo). `AP_BattMonitor_Analog` filtra o media la tensione del pin? (il finto non filtra, ha solo rumore) ______

## 4. Failsafe

- [ ] Le frasi per esteso della pagina dicono la stessa cosa dei valori nei Parametri.
- [ ] G-Controller chiuso a scheda disarmata: la scheda scrive il failsafe GCS (STATUSTEXT) solo se armata. Che cosa arriva: ______
- [ ] Con il recinto proposto e senza fix: il PreArm che compare (per la voce «da verificare»): ______

## 5. Parametri iniziali

- [ ] L'anteprima sulla scheda vera; la scrittura dai Parametri (più di 5 modifiche → revisione); «Riproponi i valori di prima» e la riscrittura.

## 6. Filtro notch, a terra

- [ ] Attivazione e log (`INS_LOG_BAT_MASK`), riavvio, i parametri `INS_HNTCH_*` che compaiono; `FFT_ENABLE` presente o no sulla 4.8.0-dev di oggi: ______
- [ ] Dopo `INS_HNTCH_ENABLE` = 1 gli altri `INS_HNTCH_*` compaiono alla rilettura o solo dopo il riavvio, e prima del riavvio si scrivono per nome? (decide l'interruttore `notch_visible_at_once` del finto) ______
- [ ] `INS_HNTCH_ENABLE` chiede il riavvio nei metadati (la riga «Serve il riavvio»)? ______
- [ ] I valori di fabbrica della scheda (nel finto FREQ 80, BW 40, ATT 40, HMNCS 3, REF 0, MODE 1, OPTS 0, FM_RAT 1,0, ESCMSK 0) e l'ordine del gruppo notch: ______

Il resto del notch si fa dopo il primo hover (prove 11.4-11.5), con la stessa pagina.

## Esito

| Gruppo | Esito | Data | Note |
|---|---|---|---|
| 1 Apertura | | | |
| 2 Telaio | | | |
| 3 Batteria | | | |
| 4 Failsafe | | | |
| 5 Parametri iniziali | | | |
| 6 Filtro notch | | | |
