# World Magnetic Model 2025: provenienza dei file

- **Che cos'è:** i coefficienti ufficiali del World Magnetic Model 2025 (WMM2025) di NOAA NCEI e del British Geological Survey, per conto di NGA (Stati Uniti) e DGC (Regno Unito), e i valori di prova ufficiali. `gc-core` incorpora `WMM2025.COF` (`calc/wmm.rs`, `include_str!`), quindi il file viaggia dentro `gc-app.exe`; il programma non usa la rete. I due file di valori di prova servono solo ai test di `calc/wmm.rs` e non entrano nell'eseguibile.
- **Scaricati il 03/12/2026** dal sito di NOAA NCEI, con il permesso del proprietario, solo dalla fonte ufficiale (nessuna copia di altri progetti), byte per byte come pubblicati (fine riga LF, come nell'archivio; `.gitattributes` li esclude dalle conversioni delle fine riga):

| File | Da dove | Byte | SHA-256 |
|---|---|---|---|
| `WMM2025.COF` | `WMM2025COF/WMM2025.COF` dentro <https://www.ncei.noaa.gov/sites/default/files/2024-12/WMM2025COF.zip> (identico a `WMM2025COF/WMM.COF` dello stesso archivio) | 4554 | `dfa8597825af4e0b87ff4198a5b4fb661b3c49f4cd090cd0164e0259b075582f` |
| `WMM2025_TestValues.txt` | `WMM2025COF/WMM2025_TestValues.txt` dello stesso archivio: 100 righe, dieci date dal 2025,0 al 2029,5, sei decimali | 21774 | `e6975b093dddeb6153e0b23cc418425c438167e7c5b1dd795da379cb654f5819` |
| `WMM2025_TEST_VALUES.txt` | <https://www.ncei.noaa.gov/sites/default/files/2025-02/WMM2025_TEST_VALUES.txt>: le 12 righe della tabella 6 del rapporto tecnico, al decimo di nT e al centesimo di grado | 2652 | `ae289c94e2200e4deeae2dfdedf543a8a0e93096512b30d6a754199731f570d0` |

  L'archivio `WMM2025COF.zip` (42 887 byte) ha SHA-256 `2e76569370d081f2cd7919490218bd094ca9afde347b198eff5621e0af460d03`. Il collegamento «WMM2025 Coefficient File» della pagina del modello passa da un sondaggio facoltativo e porta a <https://www.ncei.noaa.gov/products/world-magnetic-model/wmm-coefficients>, che punta all'archivio.
- **Controllato:** l'intestazione è `2025.0  WMM-2025  11/13/2024` (epoca, nome del modello, data di uscita all'americana), poi 90 righe di coefficienti dal grado 1 al 12 (`n m g h ġ ḣ`, nT e nT/anno) e le due righe di chiusura di soli 9; nessun carattere di controllo oltre il fine riga. Il `README-WMM-COEFS.txt` dell'archivio dice di controllare la stessa intestazione.
- **Validità:** dal 2025,0 al 2030,0 escluso. La pagina dei file: «WMM Coefficient file (WMM.COF) valid for 2025 - 2030» e «WMM is valid for five years from the "Model Epoch"»; il rapporto tecnico: «valid from 2025.0 to 2030.0» e «valid from January 1, 2025 to December 31, 2029»; la pagina del modello dice anche «will remain valid until late 2029». Quote da 1 km sotto l'ellissoide WGS 84 a 850 km sopra (rapporto tecnico, dalla specifica MIL-PRF-89500B). Fuori da queste finestre `calc::wmm` dice il motivo (`OutOfModel`) e non estrapola.
- **Riferimenti:** la pagina del modello <https://www.ncei.noaa.gov/products/world-magnetic-model>; il rapporto tecnico, Chulliat e altri (2025), «The US/UK World Magnetic Model for 2025-2030: Technical Report», <https://doi.org/10.25923/prbc-s316> (PDF collegato dalla pagina: <https://library.oarcloud.noaa.gov/noaa_documents.lib/NESDIS/NCEI/WWM_Report_2025.pdf>), da cui vengono le equazioni, le tolleranze (0,1 nT e 0,1 nT/anno fra 89,992° S e 89,992° N) e le zone intorno ai poli magnetici (zona nera con H sotto 2000 nT, cautela sotto 6000 nT).

## Condizioni d'uso

La pagina del modello (<https://www.ncei.noaa.gov/products/world-magnetic-model>, letta il 03/12/2026) dice, testualmente:

> Note: The WMM source code is in the public domain and not licensed or under copyright. The information and software may be used freely by the public. As required by 17 U.S.C. 403, third parties producing copyrighted works consisting predominantly of the material produced by U.S. government agencies must provide notice with such work(s) identifying the U.S. Government material incorporated and stating that such material is not subject to copyright protection.

Il WMM è un'opera del governo degli Stati Uniti. G-Controller non è fatto prevalentemente di quel materiale, ma l'avviso si dà lo stesso: `installer/Licenze-terze-parti.txt` dice quale materiale del governo degli Stati Uniti è incorporato e che non è soggetto a copyright.

## Aggiornarlo

Il prossimo modello (WMM2030) si scarica dalla stessa pagina con il permesso del proprietario; si sostituisce `WMM2025.COF` e i valori di prova, si aggiornano qui file, date e impronte, il nome del file in `calc/wmm.rs` e l'avviso in `installer/terze_parti.py`, e si lanciano i test di `calc::wmm`.
