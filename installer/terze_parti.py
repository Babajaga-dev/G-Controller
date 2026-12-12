"""Scrive installer/Licenze-terze-parti.txt: i crate da cui è costruito gc-app.exe,
con la loro licenza e i testi delle licenze che i pacchetti portano con sé.

Usa solo dati locali: `cargo metadata --offline` (il Cargo.lock del progetto) e i
sorgenti dei crate già scaricati da cargo nel suo registro. Non scarica niente:
se cargo non risolve le dipendenze senza rete, si ferma con l'errore di cargo.

Si lancia dalla cartella G-Controller, dopo ogni cambio di Cargo.lock:

    python -B installer\\terze_parti.py

Con `--controlla` non scrive niente: confronta il file con quello che scriverebbe
(build-msi.cmd lo fa prima di costruire la MSI).

Termina con 0 se ha scritto il file (o, con --controlla, se è aggiornato), 1 se
cargo non ha risposto, 2 se con --controlla il file non è aggiornato.
"""

import json
import os
import re
import subprocess
import sys

TARGET = "x86_64-pc-windows-msvc"
ROOT = "gc-app"
OUT = os.path.join("installer", "Licenze-terze-parti.txt")
# Testi scaricati una volta dal repository dei crate che non li hanno nel pacchetto
# (indirizzi e controlli in INDICE.txt). Lo script li legge e basta.
FETCHED = os.path.join("installer", "licenze-scaricate")
LICENSE_FILE = re.compile(r"(?i)^(licen[cs]e|copying|notice|copyright|unlicense)")
# Cartelle di un pacchetto che non finiscono nell'eseguibile.
SKIP_DIRS = {"tests", "benches", "examples", "target", ".git"}
NO_TEXT = "testo della licenza non incluso: non presente nel pacchetto locale"


def metadata():
    cmd = ["cargo", "metadata", "--format-version", "1", "--offline",
           "--filter-platform", TARGET]
    run = subprocess.run(cmd, capture_output=True)
    if run.returncode != 0:
        sys.stderr.write(run.stderr.decode("utf-8", "replace"))
        sys.exit(1)
    return json.loads(run.stdout)


def reached(m):
    """I pacchetti di terze parti raggiunti da gc-app per dipendenze normali (né
    build né dev), con le feature attive di ciascuno."""
    packages = {p["id"]: p for p in m["packages"]}
    nodes = {n["id"]: n for n in m["resolve"]["nodes"]}
    root = next(p["id"] for p in m["packages"] if p["name"] == ROOT)
    seen, todo = set(), [root]
    while todo:
        pid = todo.pop()
        if pid in seen:
            continue
        seen.add(pid)
        for dep in nodes[pid]["deps"]:
            if any(k["kind"] is None for k in dep["dep_kinds"]):
                todo.append(dep["pkg"])
    third = [packages[i] for i in seen if packages[i]["source"]]
    features = {packages[i]["name"]: nodes[i]["features"] for i in seen}
    return sorted(third, key=lambda p: (p["name"].lower(), p["version"])), features


def is_proc_macro(p):
    return all("proc-macro" in t["kind"] for t in p["targets"])


def read(path):
    with open(path, "rb") as f:
        return f.read().decode("utf-8", "replace").replace("\r\n", "\n").strip() + "\n"


def license_texts(p):
    """(testi della radice del pacchetto, testi nelle sottocartelle). Nelle
    sottocartelle valgono i file con un nome da licenza e, in una cartella `fonts`,
    tutti i .txt (le licenze dei caratteri)."""
    folder = os.path.dirname(p["manifest_path"])
    own, inner = [], []
    for here, dirs, files in os.walk(folder):
        dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS)
        for name in sorted(files):
            path = os.path.join(here, name)
            rel = os.path.relpath(path, folder).replace("\\", "/")
            if here == folder:
                if LICENSE_FILE.match(name):
                    own.append((rel, read(path)))
            elif LICENSE_FILE.match(name) or (
                os.path.basename(here) == "fonts" and name.lower().endswith(".txt")
            ):
                inner.append((rel, read(path)))
    return own, inner


def fetched_texts(p):
    """I testi scaricati per questo crate, con l'indirizzo da cui vengono."""
    folder = os.path.join(FETCHED, f"{p['name']}-{p['version']}")
    if not os.path.isdir(folder):
        return []
    urls = {}
    with open(os.path.join(FETCHED, "INDICE.txt"), encoding="utf-8") as f:
        for line in f:
            cells = line.rstrip("\n").split("\t")
            if len(cells) == 5 and cells[4].startswith("ok"):
                urls[(cells[0], cells[1])] = (cells[2], cells[3])
    out = []
    for name in sorted(os.listdir(folder)):
        url = urls.get((os.path.basename(folder), name))
        if url:
            out.append((name, url, read(os.path.join(folder, name))))
    return out


def row(p):
    return f"{p['name']} {p['version']}  {p['license']}  {p.get('repository') or '-'}"


def build():
    crates, features = reached(metadata())
    linked = [p for p in crates if not is_proc_macro(p)]
    macros = [p for p in crates if is_proc_macro(p)]
    emoji = "monochrome_emoji_fonts" in features.get("epaint_default_fonts", [])
    egui_fonts = "Ubuntu-Light, Hack e egui-icons"
    if emoji:
        egui_fonts += ", Noto Emoji ed emoji-icon-font"
    lines = [
        "G-Controller: componenti di terze parti",
        "",
        "gc-app.exe contiene il codice dei crate Rust del primo elenco qui sotto,",
        "ognuno con la sua licenza (l'espressione SPDX dichiarata dal crate;",
        "\"A OR B\" vuol dire che si può scegliere). Il secondo elenco sono le",
        "macro procedurali: girano solo durante la compilazione e non sono",
        "nell'eseguibile, ma il codice che generano sì. L'elenco è generato da",
        "installer\\terze_parti.py con cargo metadata --offline per",
        f"{TARGET}: dipendenze normali di gc-app, senza quelle che servono",
        "solo agli script di compilazione o ai test.",
        "",
        "Caratteri incorporati: Barlow e JetBrains Mono, con la licenza OFL nei",
        "file OFL-Barlow.txt e OFL-JetBrainsMono.txt accanto all'eseguibile;",
        f"quelli di egui ({egui_fonts}), dal crate",
        "epaint_default_fonts, con le loro licenze riportate qui sotto con quel",
        "crate (fonts/UFL.txt, fonts/Hack-Regular.txt, fonts/egui-icons.txt;",
    ]
    if emoji:
        lines += ["fonts/OFL.txt e fonts/emoji-icon-font-mit-license.txt per gli emoji)."]
    else:
        lines += [
            "fonts/OFL.txt e fonts/emoji-icon-font-mit-license.txt sono dei caratteri",
            "emoji, che questa costruzione non incorpora: feature",
            "monochrome_emoji_fonts spenta).",
        ]
    lines += [
        "",
        "gc-app.exe contiene anche le definizioni dei parametri di ArduCopter",
        "(apm.pdef.json, da https://autotest.ardupilot.org/Parameters/ArduCopter/,",
        "scaricato il 30/11/2026). Il file non dichiara una licenza; è generato dai",
        "sorgenti di ArduPilot, distribuiti dal progetto ArduPilot sotto la GNU GPL",
        "versione 3, e va trattato come tale. Provenienza e limiti di questa",
        "verifica nel repository di G-Controller, in",
        "crates/gc-core/data/apm.pdef.provenienza.md.",
        "",
        "gc-app.exe contiene anche la numerazione degli 80 settori della",
        "calibrazione della bussola (crates/gc-core/src/calc/geodesic.rs), presa",
        "da ArduPilot (AP_Math/AP_GeodesicGrid.h e .cpp, tag Copter-4.7.3,",
        "Copyright (C) 2016 Intel Corporation, GNU GPL versione 3): l'ordine dei",
        "20 triangoli dell'icosaedro e la regola dei sotto-triangoli. I test di",
        "quel file usano anche i vettori di prova del firmware",
        "(AP_Math/tests/test_geodesic_grid.cpp) e i nove numeri di _inverses[0].",
        "Nessun codice è copiato: l'algoritmo è scritto da capo.",
        "",
        "gc-app.exe contiene anche i coefficienti del World Magnetic Model 2025",
        "(WMM2025.COF, da WMM2025COF.zip di NOAA NCEI,",
        "https://www.ncei.noaa.gov/products/world-magnetic-model, scaricato il",
        "03/12/2026), materiale del governo degli Stati Uniti: non è soggetto a",
        "copyright. NOAA: \"The WMM source code is in the public domain and not",
        "licensed or under copyright. The information and software may be used",
        "freely by the public.\" Il calcolo del modello è scritto da capo in",
        "crates/gc-core/src/calc/wmm.rs; provenienza e impronte nel repository di",
        "G-Controller, in crates/gc-core/data/wmm/LEGGIMI.md.",
        "",
        "gc-app.exe contiene anche cinque modelli 3D e una tavolozza di Kenney",
        "(www.kenney.nl) per la vista di addestramento: dal Nature Kit 2.1",
        "tree_pineGroundA.glb e tree_pineTallA_detailed.glb, dal",
        "Car Kit 3.1 sedan.glb, suv.glb, hatchback-sports.glb e colormap.png.",
        "Licenza Creative Commons Zero (CC0 1.0,",
        "http://creativecommons.org/publicdomain/zero/1.0/): pubblico dominio.",
        "Grazie a Kenney. Provenienza e impronte nel repository di G-Controller,",
        "in assets/models/PROVENIENZA.md.",
        "",
        "La mappa della schermata di volo chiede le sue tessere, mentre il",
        "programma gira, a due servizi; le tessere non sono nel programma né",
        "nell'installatore:",
        "- OpenStreetMap (tile.openstreetmap.org): i dati sono di OpenStreetMap",
        "  contributors, sotto la Open Data Commons Open Database License (ODbL);",
        "  le condizioni sono su https://www.openstreetmap.org/copyright. G-Controller",
        "  tiene sempre in vista sulla mappa l'attribuzione «© OpenStreetMap",
        "  contributors», che apre quella pagina.",
        "- Esri World Imagery (ibasemaps-api.arcgis.com): le immagini si chiedono",
        "  con la chiave ArcGIS che ogni utente mette nelle Impostazioni",
        "  (G-Controller non ne distribuisce) e secondo i termini di Esri per",
        "  ArcGIS Location Platform. G-Controller tiene sempre in vista sulla",
        "  mappa l'attribuzione «Powered by Esri · Esri, Maxar, Earthstar",
        "  Geographics, and the GIS User Community», che apre https://www.esri.com;",
        "  conserva le immagini su disco solo quanto le intestazioni del servizio",
        "  permettono e svuota quella cache quando la chiave si toglie o cambia.",
        "",
        "Il sorgente di ogni crate è su crates.io, alla versione indicata; per",
        "serialport (MPL-2.0) il sorgente è anche all'indirizzo del suo repository.",
        "",
        "Crate nell'eseguibile: crate, versione, licenza, repository",
        "-" * 72,
    ]
    lines += [row(p) for p in linked]
    lines += ["", "Macro procedurali: crate, versione, licenza, repository", "-" * 72]
    lines += [row(p) for p in macros]
    lines += ["", f"Totale: {len(linked)} crate nell'eseguibile, {len(macros)} macro procedurali.", ""]

    shared, inner_texts, fetched, missing = {}, [], [], []
    for p in crates:
        own, inner = license_texts(p)
        if not own:
            got = fetched_texts(p)
            if got:
                fetched.append((p, got))
            else:
                missing.append(p)
        for name, text in own:
            shared.setdefault(text, []).append(f"{p['name']} {p['version']} ({name})")
        if inner:
            inner_texts.append((p, inner))

    lines += [
        "Testi delle licenze",
        "=" * 72,
        "",
        "Ogni testo compare una volta, con i crate che lo portano nella radice del",
        "loro pacchetto.",
        "",
    ]
    for text, owners in sorted(shared.items(), key=lambda kv: kv[1][0].lower()):
        lines += ["-" * 72, "Da: " + ", ".join(owners), "-" * 72, text]
    lines += [
        "Testi nelle cartelle interne dei pacchetti",
        "=" * 72,
        "",
        "Licenze di parti di un crate (caratteri, tabelle, codice generato), con il",
        "percorso del file nel pacchetto.",
        "",
    ]
    for p, inner in inner_texts:
        for name, text in inner:
            lines += ["-" * 72, f"{p['name']} {p['version']}: {name}", "-" * 72, text]
    if fetched:
        lines += [
            "Testi scaricati dal repository del crate",
            "=" * 72,
            "",
            "Il pacchetto di questi crate non contiene il testo della propria",
            "licenza: il testo viene dal repository che il crate dichiara, con",
            "l'indirizzo e la data dello scaricamento.",
            "",
        ]
        for p, got in fetched:
            for name, (url, date), text in got:
                lines += ["-" * 72, f"{p['name']} {p['version']}: {name}",
                          f"da {url}, {date}", "-" * 72, text]
    if missing:
        lines += [
            "Crate senza il testo della propria licenza",
            "=" * 72,
            "",
            "Il pacchetto di questi crate non contiene il testo della licenza che",
            "dichiarano: vale quella licenza, con il testo e l'avviso di copyright",
            "del loro repository.",
            "",
        ]
        for p in missing:
            lines.append(f"{row(p)}  ({NO_TEXT})")
        lines.append("")
    summary = (f"{len(linked)} crate, {len(macros)} macro, {len(shared)} testi, "
               f"{sum(len(i) for _, i in inner_texts)} testi interni, "
               f"{len(fetched)} con testi scaricati, {len(missing)} senza testo")
    return "\n".join(lines), summary


def main():
    text, summary = build()
    if "--controlla" in sys.argv[1:]:
        try:
            with open(OUT, encoding="utf-8", newline="") as f:
                current = f.read().replace("\r\n", "\n")
        except FileNotFoundError:
            current = None
        if current != text:
            # Testo senza accenti: la console di build-msi.cmd non è in UTF-8.
            print(f"{OUT} non e' aggiornato rispetto a Cargo.lock: "
                  "lancia python -B installer\\terze_parti.py")
            sys.exit(2)
        print(f"{OUT}: aggiornato ({summary})")
        return
    with open(OUT, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(text)
    print(f"{OUT}: {summary}")


if __name__ == "__main__":
    main()
