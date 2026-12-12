# G-Controller

Stazione di terra per il quadricottero ArduCopter della FC_RPi3: Rust ed egui, crate
`gc-core` (collegamento MAVLink, parametri, profilo, pilota, simulatore), `gc-pad`
(lettura del joypad con SDL3) e `gc-app` (l'interfaccia). Il progetto dell'interfaccia
è in `DESIGN.md`.

## Documenti

Ogni documento ha la sua copia in PDF in `Docs/PDF/`.

- Che cos'è e per chi: `PRODUCT.md`; com'è fatto oggi: `Docs/Analisi_G-Controller.md`;
  aspetto e pagine: `DESIGN.md`.
- Specifiche dei pezzi: `Docs/Calibrazione_Bussola_Accelerometri.md`,
  `Docs/Calibrazione_ESC.md`, `Docs/Joypad_Sicurezza.md`, `Docs/Schermata_di_volo.md`.
- Prove da fare sulla scheda e in volo: `Docs/Verifica_al_banco_base.md`,
  `Docs/Verifica_al_banco_calibrazioni.md`, `Docs/Verifica_al_banco_configurazione.md`,
  `Docs/Verifica_volo.md`.
- Registro dello sviluppo (il codice ne cita decisioni e task): `Docs/Piano_*.md`.
- Ricerche alla base delle scelte: `Docs/Ricerche/`; bozze delle schermate:
  `Docs/Bozze/G-Controller_bozze.html`.

## Prove

Le prove si lanciano dalla cartella `G-Controller`, con al più 4 compilazioni
insieme:

```
cargo test -p gc-core -j 4
cargo test -p gc-app -j 4
```

Le prove disegnate della pagina Parametri (`crates/gc-app/src/pages/parametri/shots.rs`)
nella passata normale coprono i casi principali; le passate complete (i due temi, le
scale 1, 1,25, 1,5 e 2, le soglie delle disposizioni a ±1/±0,5/±0,25 punti, la soglia
di "Cosa fa") sono segnate `#[ignore]` perché lente. Si lanciano all'unione di un ramo,
oltre alla passata normale:

```
cargo test -p gc-app -j 4 -- --ignored
```

Prima di ogni unione anche:

```
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -j 4 -- -D warnings
```
