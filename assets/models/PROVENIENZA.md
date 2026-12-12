# Modelli 3D della vista di addestramento: provenienza

I modelli che vestono il «Giardino» nella vista 3D (`crates/gc-app/src/scene3d/models.rs`,
incorporati in `gc-app.exe` con `include_bytes!`). Tutti di Kenney (www.kenney.nl),
licenza **Creative Commons Zero (CC0 1.0)**,
<http://creativecommons.org/publicdomain/zero/1.0/>: uso libero anche commerciale,
citare l'autore non è obbligatorio (lo facciamo qui e in `installer/Licenze-terze-parti.txt`).

Scaricati l'08/12/2026, con il permesso del proprietario, dalle pagine che Kenney stesso
pubblica su OpenGameArt (la pagina di kenney.nl dà il file solo da un pulsante del
browser). La licenza è quella del `License.txt` dentro ciascun pacchetto.

| Pacchetto | Versione (dal `License.txt`) | Da dove |
|---|---|---|
| Nature Kit | 2.1, 29-04-2020 | <https://opengameart.org/content/nature-kit> (`Nature Kit (2.1).zip`), cartella `Models/GLTF format` |
| Car Kit | 3.1, 02-04-2026 | <https://opengameart.org/content/car-kit> (`kenney_car-kit_3.1.zip`), cartella `Models/GLB format` |

Le pagine ufficiali: <https://kenney.nl/assets/nature-kit>, <https://kenney.nl/assets/car-kit>.

| File | Byte | SHA-256 |
|---|---|---|
| `colormap.png` | 12371 | `f3622a03a20c6696065cae9cbe391351be873508af190c2ebd1d420c055787a5` |
| `hatchback-sports.glb` | 197804 | `bd5c9d4c3b4bdd254a66b8426563a68b1487ae7a5076df3a2488e6ffed7be64f` |
| `sedan.glb` | 172216 | `b532ea7d2c59f7f6b22b138cf1955218a2c1898f1cea932af4d3fd563c3959b7` |
| `suv.glb` | 207572 | `9df31f6e89e927a8176fc792aa125f0b19dc1ba29d2025bfef7c4f4d6ab1778a` |
| `tree_pineGroundA.glb` | 6704 | `dfffda4e4f0796076c502561cbf9527245656b7384b67657edc2a45205bbce51` |
| `tree_pineTallA_detailed.glb` | 10708 | `9ba6337460e718b8baf165b23c02f39455e3d5757b1911505410c46bc88a86b5` |

`colormap.png` è la tavolozza delle auto del Car Kit (`Models/GLB format/Textures`): le
auto ne leggono i colori con le coordinate della texture. `tree_pineGroundA.glb` (il
cedro: rami fino a terra, senza tronco) e `tree_pineTallA_detailed.glb` (conifera
stretta) vengono dal Nature Kit; `sedan.glb`, `suv.glb` e `hatchback-sports.glb` dal Car Kit.
Nessun file è stato modificato.
