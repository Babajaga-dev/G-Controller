# Provenienza di `apm.pdef.json`

- **Che cos'è:** le definizioni dei parametri di ArduCopter (nome, descrizione, unità, intervallo, valori, maschere di bit, flag) che ArduPilot genera dai commenti dei suoi sorgenti. `gc-core` lo incorpora (`params/meta.rs`), quindi viaggia dentro `gc-app.exe`.
- **Da dove:** <https://autotest.ardupilot.org/Parameters/ArduCopter/apm.pdef.json>, scaricato il 30/11/2026 con il permesso dell'utente e aggiunto nel commit f16d48a.
- **Dimensione:** 2 282 739 byte nel repository (fine riga LF). Una copia di lavoro con le fine riga di Windows è più grande, con lo stesso contenuto.
- **Versione del firmware:** il file non la dichiara. È quella che autotest pubblicava quel giorno, costruita da master, non per forza quella della scheda (ArduCopter V4.8.0-dev, build del proprietario). Ha già i nomi di master: `GNDEFF_*` e non `GND_EFFECT_COMP`, `BARO_THST_FILT`, `MAVn_DEVID`, `LOIT_SPEED_MS`, niente `COMPASS_CUS_*`. Controllato il 02/12/2026: tutti i 1000 nomi della lettura della scheda del 18/11 (`params_2026-11-18.txt`) e tutti i nomi del profilo ci sono. I parametri che la scheda ha e il file no si mostrano senza metadati, con «Nessuna descrizione in questa versione dei metadati»: la descrizione si cerca solo per nome esatto.

## Licenza

Il file non contiene nessuna dichiarazione di licenza o di copyright (nessuna occorrenza di "License", "GPL" o "Copyright"), e nel repository non c'è un altro file che ne dichiari una. Il testo delle descrizioni viene dai sorgenti di ArduPilot, che il progetto ArduPilot distribuisce sotto la GNU General Public License versione 3: questo vale per i sorgenti da cui il file è generato, e non si può verificare dal file stesso né dai file di questo repository. Fino a una verifica sul repository di ArduPilot, va trattato come materiale di ArduPilot sotto GPLv3, e chi distribuisce `gc-app.exe` ne tiene conto.

## Aggiornarlo

Si riscarica dallo stesso indirizzo (chiedendo prima all'utente, con la dimensione), si aggiornano qui data, dimensione e commit, e si lanciano i test di `gc-core` (`tests/meta.rs`).
