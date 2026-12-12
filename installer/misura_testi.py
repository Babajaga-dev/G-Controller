"""Misura ogni testo scritto nelle finestre di una MSI di G-Controller contro la sua casella.

Uso, dopo ogni modifica a testi (it-IT.wxl) o finestre (Interfaccia.wxs):

    python -B installer\\misura_testi.py installer\\G-Controller-<versione>.msi

Stampa una tabella Markdown, una riga per testo, con le misure a 96, 120 e
144 dpi (100, 125 e 150 %), e termina con codice 1 se almeno un testo non entra.
Senza argomento, o se il file non esiste, stampa l'uso e termina con codice 2.

Testi misurati:
- Text, PushButton, CheckBox e GroupBox di tutte le finestre e i pulsanti di
  opzione (RadioButton);
- le intestazioni delle colonne degli elenchi dei volumi (VolumeCostList, testi
  UIText VolumeCost*) contro la larghezza della colonna scritta nel controllo;
- le righe di avanzamento (ActionText e il testo UIText ScriptInProgress) in ogni
  casella che le mostra (controlli Text abbonati all'evento ActionText);
- i messaggi di errore di Windows Installer (Error da 1000 in su, con un percorso
  di 40 caratteri al posto di [n]) e quello di LaunchCondition nella casella del
  testo della finestra degli errori.
Non misurati, perche' li riempie Windows durante l'installazione: il percorso
della cartella, le righe degli elenchi (volumi, applicazioni in uso, cartelle) e
il dettaglio ActionData con i nomi dei file; i testi UIText che queste finestre
non mostrano (albero delle funzionalita', TimeRemaining); i titoli delle finestre
(la barra del titolo li accorcia con i puntini), i suggerimenti dei controlli (la
finestrella si adatta al testo) e la licenza (ScrollableText, scorre).

Come: le tabelle si esportano dalla MSI con l'oggetto COM di Windows Installer in
una cartella temporanea, decodificando i caratteri di escape del formato .idt
(0x11 ritorno a capo, 0x19 nuova riga, 0x15 tabulazione); i testi si misurano
con GDI, come li disegna Windows Installer:
- unita' dell'installatore -> pixel: 4/3 a 96 dpi (la finestra di 370 unita' e'
  larga 493 px) e in proporzione a 120 e 144 dpi;
- caratteri della tabella TextStyle con altezza -MulDiv(punti, dpi, 72) e il
  grassetto dal bit 1 di StyleBits; stile {\\Nome} in testa al testo, altrimenti
  DefaultUIFont;
- testi a capo con DrawText(DT_WORDBREAK | DT_EXPANDTABS), come i controlli
  STATIC; le [proprieta'] con il valore della tabella Property, [\\x] reso come x;
- pulsanti, caselle, pulsanti di opzione e intestazioni su una riga, tolti il
  bordo (4+4 px), il segno (13+5 px) o il margine dell'intestazione (3 volte
  SM_CXEDGE per lato, 6+6 px), in proporzione al dpi.
Un testo passa se entra a tutte e tre le scale. Prima di misurare, lo script
controlla se stesso: un testo di tre righe deve risultare troppo alto per una
casella di una riga.
"""

import ctypes
import os
import re
import subprocess
import sys
import tempfile
from ctypes import wintypes
from pathlib import Path

DPIS = (96, 120, 144)
TABLES = ("Control", "TextStyle", "Property", "RadioButton", "ActionText", "Error", "LaunchCondition",
          "UIText", "EventMapping")
SAMPLE_PATH = "\\".join(["C:", "Program Files", "G-Controller", "gc-app.exe"])
EDGE = {"PushButton": 8, "CheckBox": 18, "RadioButton": 18, "GroupBox": 16, "Intestazione": 12}  # px a 96 dpi
# Colonne di VolumeCostList, nell'ordine in cui Windows Installer le mostra.
VOLUME_COLUMNS = ("VolumeCostVolume", "VolumeCostSize", "VolumeCostAvailable", "VolumeCostRequired",
                  "VolumeCostDifference")
# Caratteri di escape dei file .idt per a capo e tabulazioni dentro un campo.
IDT_ESCAPES = {0x11: "\r", 0x19: "\n", 0x15: "\t"}

# Esporta le tabelle in file .idt; percorsi passati per variabili d'ambiente.
EXPORT = r"""
$installer = New-Object -ComObject WindowsInstaller.Installer
$db = $installer.GetType().InvokeMember('OpenDatabase', 'InvokeMethod', $null, $installer, @($env:GC_MSI, 0))
$view = $db.GetType().InvokeMember('OpenView', 'InvokeMethod', $null, $db, @('SELECT `Name` FROM `_Tables`'))
$view.GetType().InvokeMember('Execute', 'InvokeMethod', $null, $view, $null) | Out-Null
$present = @()
while ($rec = $view.GetType().InvokeMember('Fetch', 'InvokeMethod', $null, $view, $null)) {
    $present += $rec.GetType().InvokeMember('StringData', 'GetProperty', $null, $rec, @(1))
}
foreach ($t in $env:GC_TABLES.Split(',')) {
    if ($present -contains $t) {
        $db.GetType().InvokeMember('Export', 'InvokeMethod', $null, $db, @($t, $env:GC_OUT, "$t.idt")) | Out-Null
    }
}
"""

DT_WORDBREAK, DT_SINGLELINE, DT_EXPANDTABS, DT_CALCRECT, DT_NOPREFIX = 0x10, 0x20, 0x40, 0x400, 0x800
# Bit di Control.Attributes: per i Text NoPrefix e NoWrap, per i PushButton Bitmap e Icon.
ATTR_NOPREFIX, ATTR_NOWRAP, ATTR_BITMAP, ATTR_ICON = 0x20000, 0x40000, 0x40000, 0x80000

gdi32 = ctypes.windll.gdi32
user32 = ctypes.windll.user32
gdi32.CreateFontW.restype = wintypes.HFONT
gdi32.CreateFontW.argtypes = [ctypes.c_int] * 5 + [wintypes.DWORD] * 8 + [wintypes.LPCWSTR]
gdi32.SelectObject.argtypes = [wintypes.HDC, wintypes.HGDIOBJ]
gdi32.SelectObject.restype = wintypes.HGDIOBJ
gdi32.CreateCompatibleDC.argtypes = [wintypes.HDC]
gdi32.CreateCompatibleDC.restype = wintypes.HDC
user32.DrawTextW.argtypes = [wintypes.HDC, wintypes.LPCWSTR, ctypes.c_int, ctypes.POINTER(wintypes.RECT), wintypes.UINT]


def export_tables(msi: Path, out: Path) -> None:
    env = dict(os.environ, GC_MSI=str(msi), GC_OUT=str(out), GC_TABLES=",".join(TABLES))
    subprocess.run(["powershell.exe", "-NoLogo", "-NoProfile", "-NonInteractive", "-Command", EXPORT],
                   env=env, check=True)


def decode_field(value: str) -> str:
    return value.translate(IDT_ESCAPES)


def read_table(folder: Path, name: str) -> list[dict[str, str]]:
    path = folder / f"{name}.idt"
    if not path.exists():
        return []
    lines = path.read_text(encoding="cp1252", newline="").split("\r\n")
    columns = lines[0].split("\t")
    return [dict(zip(columns, (decode_field(v) for v in line.split("\t")))) for line in lines[3:] if line]


class Ruler:
    """Misura testi con i caratteri della tabella TextStyle."""

    def __init__(self, styles: dict[str, dict[str, str]]):
        self.styles = styles
        self.fonts: dict[tuple[str, int], int] = {}
        self.hdc = gdi32.CreateCompatibleDC(None)

    def name(self, style: str) -> str:
        s = self.styles[style]
        bold = " grassetto" if int(s["StyleBits"] or 0) & 1 else ""
        return f"{s['FaceName']} {s['Size']}{bold}"

    def font(self, style: str, dpi: int) -> int:
        if (style, dpi) not in self.fonts:
            s = self.styles[style]
            height = -((int(s["Size"]) * dpi + 36) // 72)
            weight = 700 if int(s["StyleBits"] or 0) & 1 else 400
            self.fonts[(style, dpi)] = gdi32.CreateFontW(height, 0, 0, 0, weight, 0, 0, 0, 1, 0, 0, 0, 0, s["FaceName"])
        return self.fonts[(style, dpi)]

    def measure(self, text: str, style: str, dpi: int, width: float, single: bool, noprefix: bool) -> tuple[int, int]:
        gdi32.SelectObject(self.hdc, self.font(style, dpi))
        rect = wintypes.RECT(0, 0, int(width), 0)
        flags = DT_CALCRECT | DT_EXPANDTABS | (DT_SINGLELINE if single else DT_WORDBREAK)
        if noprefix:
            flags |= DT_NOPREFIX
        height = user32.DrawTextW(self.hdc, text, -1, ctypes.byref(rect), flags)
        return rect.right - rect.left, height

    def check(self, kind: str, text: str, style: str, w_units: int, h_units: int,
              noprefix: bool = False, single: bool = False) -> tuple[bool, list[str]]:
        """Entra a tutte le scale? E le misure a ogni scala, "testo in casella" in pixel."""
        fits, cells = True, []
        for dpi in DPIS:
            k = 4 / 3 * dpi / 96
            w, h = w_units * k, h_units * k
            if kind == "Text":
                tw, th = self.measure(text, style, dpi, w, single, noprefix)
            else:
                tw, th = self.measure(text, style, dpi, 100000, True, False)
                w -= EDGE[kind] * dpi / 96
            ok = tw <= w and th <= h
            fits &= ok
            cells.append(f"{tw}×{th} in {w:.0f}×{h:.0f}{'' if ok else ' NO'}")
        return fits, cells


def self_check(ruler: Ruler, style: str) -> None:
    """Un testo di tre righe, scritto come nei file .idt, non deve entrare in una casella di una riga."""
    lf = chr(0x11) + chr(0x19)
    text = decode_field(f"Prima riga{lf}Seconda riga{lf}Terza riga")
    one_line, _ = ruler.check("Text", text, style, 200, 10, noprefix=True)
    three_lines, _ = ruler.check("Text", text, style, 200, 30, noprefix=True)
    if one_line or not three_lines:
        sys.exit("verifica interna fallita: le righe dei testi .idt non sono misurate")


def resolve(text: str, props: dict[str, str]) -> str:
    text = re.sub(r"\[\\(.)\]", r"\1", text)
    return re.sub(r"\[([^\]]+)\]", lambda m: props.get(m.group(1), m.group(0)), text)


def split_style(text: str, default: str) -> tuple[str, str]:
    m = re.match(r"\{[\\&]([^}]+)\}", text)
    return (m.group(1), text[m.end():]) if m else (default, text)


def collect(folder: Path, ruler: Ruler, props: dict[str, str]) -> list[tuple[bool, str, str, str, list[str], str]]:
    default = props["DefaultUIFont"]
    controls = {(c["Dialog_"], c["Control"]): c for c in read_table(folder, "Control")}
    ui_text = {r["Key"]: r["Text"] for r in read_table(folder, "UIText")}
    rows = []

    def add(kind, where, text, style, w_units, h_units, **flags):
        ok, cells = ruler.check(kind, text, style, w_units, h_units, **flags)
        rows.append((ok, where, kind, ruler.name(style), cells, text))

    for c in controls.values():
        kind, attrs = c["Type"], int(c["Attributes"] or 0)
        if kind == "VolumeCostList":
            widths = [int(w) for w in re.findall(r"\{(\d+)\}", c["Text"])]
            for key, width in zip(VOLUME_COLUMNS, widths):
                add("Intestazione", f"{c['Dialog_']}/{c['Control']} ({key})", ui_text[key], default,
                    width, int(c["Height"]))
            continue
        if (kind not in EDGE and kind != "Text") or not c["Text"]:
            continue
        if kind == "PushButton" and attrs & (ATTR_BITMAP | ATTR_ICON):
            continue  # pulsanti con immagine
        style, text = split_style(resolve(c["Text"], props), default)
        add(kind, f"{c['Dialog_']}/{c['Control']}", text, style, int(c["Width"]), int(c["Height"]),
            **({"noprefix": bool(attrs & ATTR_NOPREFIX), "single": bool(attrs & ATTR_NOWRAP)} if kind == "Text" else {}))

    for r in read_table(folder, "RadioButton"):
        group = next(c for c in controls.values() if c["Type"] == "RadioButtonGroup" and c["Property"] == r["Property"])
        style, text = split_style(resolve(r["Text"], props), default)
        add("RadioButton", f"{group['Dialog_']}/{group['Control']}/{r['Order']}", text, style, int(r["Width"]), int(r["Height"]))

    errors = props["ErrorDialog"]
    err = controls[(errors, "ErrorText")]
    for lc in read_table(folder, "LaunchCondition"):
        add("Text", f"{errors}/ErrorText (LaunchCondition)", lc["Description"], default,
            int(err["Width"]), int(err["Height"]), noprefix=True)
    for e in read_table(folder, "Error"):
        code = int(e["Error"])
        if code >= 1000:
            text = re.sub(r"\[\d+\]", lambda m: SAMPLE_PATH, f"Errore {code}. {e['Message']}")
            text = text.replace("{{", "").replace("}}", "")
            add("Text", f"{errors}/ErrorText (errore {code})", text, default,
                int(err["Width"]), int(err["Height"]), noprefix=True)

    progress = [(a["Action"], a["Description"]) for a in read_table(folder, "ActionText")]
    progress.append(("ScriptInProgress", ui_text["ScriptInProgress"]))
    boxes = [controls[(m["Dialog_"], m["Control_"])] for m in read_table(folder, "EventMapping")
             if m["Event"] == "ActionText" and m["Attribute"] == "Text"]
    for box in boxes:
        for action, text in progress:
            add("Text", f"{box['Dialog_']}/{box['Control']} ({action})", text, default,
                int(box["Width"]), int(box["Height"]), noprefix=True)
    return sorted(rows, key=lambda r: r[1])


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    if len(sys.argv) != 2 or not Path(sys.argv[1]).is_file():
        print("Uso: python misura_testi.py <file .msi>", file=sys.stderr)
        return 2
    msi = Path(sys.argv[1]).resolve()
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        export_tables(msi, folder)
        styles = {r["TextStyle"]: r for r in read_table(folder, "TextStyle")}
        props = {r["Property"]: r["Value"] for r in read_table(folder, "Property")}
        ruler = Ruler(styles)
        self_check(ruler, props["DefaultUIFont"])
        rows = collect(folder, ruler, props)
    print(f"Testi di {msi.name}: misura in pixel, testo in casella, a 96, 120 e 144 dpi.")
    print("Verifica interna: un testo di tre righe non entra in una casella di una riga.\n")
    print("| Esito | Finestra / controllo | Tipo | Carattere | 96 dpi | 120 dpi | 144 dpi | Testo |")
    print("|---|---|---|---|---|---|---|---|")
    for ok, where, kind, font, cells, text in rows:
        short = " ".join(text.split())
        short = short if len(short) <= 70 else short[:67] + "..."
        short = short.replace("|", "\\|")
        print(f"| {'ok' if ok else 'NON ENTRA'} | {where} | {kind} | {font} | {' | '.join(cells)} | {short} |")
    bad = sum(not r[0] for r in rows)
    print(f"\n{len(rows)} testi misurati, {bad} non entrano")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
