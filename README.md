# Intelligens, gépi látáson alapuló állatriasztó rendszer

Szakdolgozat elektronikus melléklete.
Szerző: Szatmári Zalán, üzemmérnök-informatikus (BProf), SZTE TTIK Informatikai Intézet.
Témavezető: Dr. Mingesz Róbert.

A rendszer egy kamera képén YOLO11 objektumdetektorral felismeri a kutyát és a macskát. A célpontot egy forgató-billentő (pan-tilt) fejjel követi, és célzott vízsugárral, valamint lézeres jelzéssel riasztja el. Ember jelenlétében a rendszer lefegyverez.

**Mi készült el:**

- a PC-oldali vezérlő szoftver (`pc/`): detektálás, célkiválasztás, PID-szabályozás, emberkizárás, tüzelési logika, soros kommunikáció, 19 hardver nélküli egységteszt;
- az Arduino Uno firmware (`arduino/allat_riaszto/`): parancsértelmezés, watchdog, permetezési időkorlát;
- a zárt pan-tilt mechanika paraméteres OpenSCAD-terve és az exportált STL-fájlok (`cad/`);
- a detektormodellek mérése és a vezérlőhurok szimulációja (`eval/`);
- egy szemléltető animáció a tervezett működésről (`media/`).

**Mi nem készült el:** a hardver nem épült meg. A firmware és a vezérlő szoftver hardveren (kamerával, Arduinóval, szervókkal) nem futott, a mechanika nincs kinyomtatva. A dolgozat eredményei szoftveres mérésekből és szimulációból származnak, nem hardveres mérésből. Az animáció sematikus ábra, nem valós eszközről készült felvétel.

## Mappaszerkezet

```
├── pc/
│   ├── main.py                 # kamera, YOLO-detektálás, soros kapcsolat, megjelenítés
│   ├── control.py              # vezérlő logika: PID, prediktor, SafetyGate, Controller
│   ├── config.py               # konstansok (küszöbök, PID-erősítések, soros port, kamera)
│   └── tests/test_control.py   # hardver nélküli egységtesztek (19 db)
├── arduino/allat_riaszto/
│   └── allat_riaszto.ino       # Arduino Uno firmware
├── cad/
│   ├── sentry_turret.scad      # paraméteres OpenSCAD-modell
│   └── stl/                    # exportált alkatrészek és összeállítás
├── eval/
│   ├── prepare_subset.py       # COCO val2017 részhalmaz előállítása
│   ├── evaluate.py             # pontosság (mAP) és képszintű biztonsági mutatók
│   ├── latency_benchmark.py    # felváltott CPU-késleltetésmérés
│   ├── safety_threshold.py     # a person-küszöb hatása
│   ├── simulate_tracking.py    # a vezérlőhurok szimulációja
│   └── *.json                  # a dolgozatban közölt mérési eredmények
├── media/
│   └── allatriaszto_animacio.mp4   # szemléltető animáció (dolgozat 5.9. szakasz)
├── requirements.txt
└── LICENSE
```

## Telepítés

Tesztelt környezet: Python 3.11. A dolgozat mérései Ultralytics 8.4.250 és PyTorch 2.2.2 mellett készültek, a `requirements.txt` ezeket a verziókat rögzíti. A PyTorch 2.2.2 csak NumPy 1.x-szel működik, ezért a NumPy és az OpenCV verziója is rögzített.

```bash
python -m venv venv
# Windows: venv\Scripts\activate    Linux/macOS: source venv/bin/activate
pip install -r requirements.txt
```

Linuxon a PyPI-ről telepített PyTorch CUDA-s változat. A kisebb, csak CPU-s változathoz:

```bash
pip install -r requirements.txt --extra-index-url https://download.pytorch.org/whl/cpu
```

**Modellsúlyok:** a `.pt` fájlok nincsenek a repóban. Az Ultralytics az első használatkor automatikusan letölti őket a megadott néven és helyre (például `yolo11n.pt`), a hivatalos kiadásukból (https://github.com/ultralytics/assets/releases).

## Futtatás teszt módban

A `pc/config.py` fájlban a `TESZT_MOD = True` az alapértelmezés. Ilyenkor nem kell Arduino: a program a soros parancsokat (`PAN,TILT,FIRE`) csak kiírja. Webkamera viszont kell hozzá (`CAMERA_INDEX = 0`).

```bash
cd pc
python main.py
```

Kilépés: `q` a videóablakban. Kilépéskor a program kiírja az FPS- és késleltetési összesítést.

Valós hardverrel a `config.py`-ban `TESZT_MOD = False` és a megfelelő `SERIAL_PORT` (alapérték: `COM8`) beállítása szükséges.

Kamera nélkül a vezérlő logika az egységtesztekkel és a szimulációval (`eval/simulate_tracking.py`) próbálható ki.

## Egységtesztek

```bash
cd pc
python -m unittest discover -s tests -v
```

Várt eredmény: `Ran 19 tests ... OK`. A tesztek nem igényelnek kamerát, modellsúlyt vagy hardvert.

## Mérések és szimuláció reprodukálása

A szkripteket az `eval/` mappából kell futtatni. A dolgozat számai a repóban lévő JSON-fájlokból származnak. A futtatás felülírja ezeket a fájlokat.

**1. Tesztadat (COCO val2017).** A képek és az annotációk nincsenek a repóban. Letöltés az `eval/data/` mappába:

- képek: http://images.cocodataset.org/zips/val2017.zip (kb. 815 MB) → `eval/data/val2017.zip`
- annotációk YOLO-formátumban (Ultralytics): https://github.com/ultralytics/assets/releases/download/v0.0.0/coco2017labels.zip (kb. 49 MB) → átnevezve `eval/data/labels.zip`

```bash
cd eval
python prepare_subset.py
```

A szkript rögzített magértékkel (42) osztályonként legfeljebb 150 képet választ ki. Eredménye 556 kép (`eval/data/subset/`) és az `eval/subset.yaml`, ami a dolgozat 6.1. táblázatának felel meg.

**2. Mérések és szimuláció.** A modellsúlyokat (YOLO11 és YOLOv8, n/s/m) az Ultralytics automatikusan letölti.

| Szkript | Kimenet | Dolgozat |
|---|---|---|
| `python evaluate.py` | `results.json` | 7.1. táblázat (mAP), 7.2. táblázat, 7.3. táblázat; a 7.1. szakaszban említett pontossági futásbeli késleltetés |
| `python latency_benchmark.py` | `latency_results.json` | 7.1. táblázat (késleltetés átlag / p95, FPS) |
| `python safety_threshold.py` | `safety_results.json` | 7.4. táblázat |
| `python simulate_tracking.py` | `sim_results.json` | 7.5., 7.6. és 7.7. táblázat |

A `simulate_tracking.py` a `latency_results.json` késleltetési értékeit használja. COCO-adat és modellsúly nem kell hozzá, és determinisztikus: a repóban lévő `sim_results.json`-nal azonos eredményt ad.

A késleltetésértékek gépfüggők. A dolgozat számai x86_64 CPU-n (macOS, 6 szál, GPU nélkül) készültek.

## Firmware és mechanika

**Firmware feltöltése (Arduino IDE):**

1. Nyisd meg az `arduino/allat_riaszto/allat_riaszto.ino` fájlt.
2. Válaszd ki az alaplapot (*Tools → Board → Arduino Uno*) és a portot.
3. Töltsd fel (*Upload*).

A firmware az IDE-be beépített Servo könyvtárat használja. A soros sebesség 115200 baud. Lábkiosztás: pan szervó D9, tilt szervó D10, lézer D7, pumparelé D6 (alapértelmezésben aktív alacsony relé).

**STL-fájlok (`cad/stl/`):** mind a `cad/sentry_turret.scad` modellből készült. A modell a `PART` változóval választja ki az alkatrészt.

| Fájl | `PART` | Alkatrész |
|---|---|---|
| `sentry_01_talp.stl` | `pedestal` | talp, benne a pan szervó, kábeltömszelence |
| `sentry_02_talp_fedel.stl` | `cap` | a talp tömítéses fedele |
| `sentry_03_forgo_alap.stl` | `yoke_base` | forgó alap csepegtető peremmel, a pan szervó hajtja |
| `sentry_04_villa.stl` | `yoke_arms` | villa két karral, a bal karban a tilt szervó helye |
| `sentry_05_tilt_fedel.stl` | `yoke_cover` | tömítéses doboz a tilt szervó fölé |
| `sentry_06_kapszula.stl` | `capsule` | zárt fej kameraablakkal, fúvóka- és lézertartóval, esővédővel |
| `sentry_07_kapszula_hatlap.stl` | `lid` | a fej tömítéses hátlapja tömszelencével |
| `sentry_turret_osszeszerelt.stl` | `assembly` | teljes összeállítás (csak megjelenítéshez) |

Egy alkatrész újraexportálása OpenSCAD-dal:

```bash
openscad -D 'PART="cap"' -o cap.stl cad/sentry_turret.scad
```

A modell fejléce szerint javasolt nyomtatási beállítás: PETG vagy ASA, 0,2 mm rétegvastagság, 5 fal, 50% kitöltés. A szervótengely-eltolásokat (`pan_off`, `tilt_off`) a valós szervón kell lemérni.

## Felhasznált külső eszközök és licencek

A repó saját kódja MIT licencű (`LICENSE`). A külső eszközök a saját licencük alá tartoznak, és nincsenek a repóban:

| Eszköz | Szerep | Licenc |
|---|---|---|
| Ultralytics (8.4.250) és az előtanított YOLO11 / YOLOv8 súlyok | detektálás | AGPL-3.0 (https://ultralytics.com/license) |
| PyTorch (2.2.2), torchvision | neurálishálós futtatás | BSD-3-Clause |
| OpenCV (opencv-python) | kamerakezelés, megjelenítés | Apache-2.0 |
| NumPy | numerikus számítás | BSD-3-Clause |
| pySerial | soros kommunikáció | BSD-3-Clause |
| Arduino Servo könyvtár | szervóvezérlés a firmware-ben | LGPL-2.1 |
| OpenSCAD | CAD-modellezés (eszköz) | GPL-2.0 |
| COCO val2017 | tesztadat | annotációk: CC BY 4.0; képek: a Flickr felhasználási feltételei szerint |

Az Ultralytics AGPL-3.0 licencű. A MIT licenc csak a repó saját fájljaira vonatkozik. Ha a programot az Ultralyticsszal együtt terjesztik vagy hálózati szolgáltatásként üzemeltetik, az Ultralytics AGPL-3.0 feltételei is érvényesek.

A COCO adathalmaz: T.-Y. Lin et al., „Microsoft COCO: Common Objects in Context”, ECCV 2014, https://cocodataset.org. A val2017 képek és annotációk a fenti linkekről érhetők el; a repó COCO-képet nem tartalmaz.
