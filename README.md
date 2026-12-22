# MechaniCraft

Współczesne, wieloplatformowe narzędzie w Ruście do analizy i (docelowo) syntezy oraz optymalizacji **mechanizmów płaskich**. Kinematykę liczy metodą elementów skończonych (van der Werff, Klein Breteler).

> Projekt clean-room: nie zawiera kodu, zasobów ani plików przykładowych innych programów. Import plików `.SAM` (SAM 8.5) służy wyłącznie interoperacyjności.

## Stan: faza 7, kreatory, DXF i krzywe
- Prawa ruchu: stała prędkość, harmoniczne, cykloidalne, wielomian 3-4-5, trapezowe, splajn przez punkty i plik ruchu (`t u` albo `t u v a` w SI). Ruch składa się z dowolnej liczby części, panel napędu pokazuje podgląd przebiegu.
- Sprężyny liniowe, nieliniowe (z tablicy) i gazowe, tłumiki, tarcie i czujniki: między dwoma węzłami albo jako obrotowe w przegubie. Nie zmieniają ruchu, tylko siły napędu; długość, prędkość i siła każdego elementu mają własny wykres.
- Koła zębate (także wewnętrzne), pasy (także skrzyżowane) i zębatki, w tym przekładnie obiegowe z dowolną liczbą obrotów. Koło może mieć własny napęd i moment bezwładności. Element pilnuje przełożenia; odległość osi muszą utrzymać człony albo podpory.
- Tory: węzeł prowadzony po gładkiej krzywej związanej z podłożem albo z członem (suwak krzywoliniowy). Tor może być zamknięty, jak rowek krzywki. Krzywą wygina się, przeciągając jej punkty; zjechanie z końca toru zatrzymuje ruch z komunikatem.
- Optymalizacja: tryb Optimize szuka położeń węzłów, dla których tor przechodzi najbliżej podanych punktów albo wzór ma najmniejszy szczyt, RMS lub największą wartość, z ograniczeniami przez cały ruch. Najlepszy projekt widać na tle rysunku, a jego przyjęcie to jeden krok cofania.
- Kreatory (Wizard…): czworobok z długości, człon przechodzący przez trzy położenia, zadana zależność kątów (trzy pary) i prostowody Watta, Robertsa, Czebyszewa, Hoeckena i Evansa. Okno pokazuje tor na żywo i mówi, których położeń mechanizm nie osiąga.
- Krzywe w trybie View: wektor prędkości z hodografem, środki krzywizny toru (ewoluta) i centroidy wybranego członu. Widok można przybliżać i przesuwać, podwójne kliknięcie pokazuje całość.
- DXF: linie rysunku (LINE i łamane) otwierają się jako belki złączone w punktach styku, a eksport zapisuje położenie klatki z torem w milimetrach. Eksport CSV daje tabelę wszystkich wykresów i wzorów.
- Wzory użytkownika na wykresach, na przykład `hypot(x2', y2')` albo `DRV5 * A5'`.
- Siły na węzłach i momenty na członach z edytowalnych tabel, zależne od czasu albo położenia węzła.

Faza 4:
- Edytor w `mcraft-view` (tryb Edit): rysowanie belek i suwaków przeciąganiem z przyciąganiem do węzłów i siatki, podpory, napędy, masy, grawitacja, połączenia sztywne, scalanie węzłów (upuszczenie jednego na drugi), długość i kąt członu z klawiatury, cofanie i ponawianie. Pasek na dole mówi, czego brakuje do ruchu; niedokończony mechanizm też można zapisać.
- Zamykanie z niezapisanymi zmianami zawsze pyta, także przy „Zakończ” z Docka macOS. Na macOS jest menu aplikacji z Cmd+H, Cmd+M i Cmd+Q.
- Własny format `.mcraft` (JSON z numerem wersji). Plik `.SAM` otwiera się do edycji, ale zapis tworzy zawsze nowy `.mcraft`.

Faza 3:
- Podgląd `mcraft-view` (desktop i przeglądarka, egui): wczytanie `.SAM` (okno wyboru lub przeciągnięcie pliku), animacja mechanizmu z podporami, wykres wybranego kanału z linią bieżącego czasu (klik w wykres przewija animację), tor wybranego węzła. Na starcie otwiera się wbudowany korbowód (`fixtures/demo/slider-crank.sam`).

Faza 1 i 2:
- Elementy: belka (także jako siłownik liniowy), suwak, przegub (`HINGE`), napęd obrotowy (`ROTMOTOR`), podpory x/y/kąt.
- Wyniki: położenia, prędkości i przyspieszenia wszystkich współrzędnych (Newton-Raphson).
- Obciążenia: masy węzłowe, masy i momenty bezwładności członów, grawitacja, siły zewnętrzne w węzłach (także tablicowe, zależne od położenia węzła), wczytywane również z `.SAM`.
- Kinetostatyka (analiza quasi-statyczna): moment lub siła napędowa i moc każdego wejścia, reakcje na współrzędnych zablokowanych, siły normalne belek.
- Import `.SAM` (podzbiór); nieobsługiwana treść daje czytelny błąd z numerem linii. Z `.SAM` wczytywane są belki, suwaki, przeguby, napędy obrotowe i ruch `CLINEAR`; pozostałe elementy i prawa ruchu są dostępne tylko w edytorze i formacie `.mcraft`.

Ograniczenia (szczegóły i plan prac w [backlogu](docs/backlog.md)):
- Tarcie ma stałą siłę, niezależną od nacisku; w pobliżu zerowej prędkości jest wygładzone.
- Przy błędzie solvera sił `analyze --forces` zapisuje wynik częściowy (kod wyjścia `2`).

## Użycie
```bash
cargo test --workspace
cargo run -p mc-cli -- analyze projekt.sam -o wyniki.csv
cargo run -p mc-cli -- analyze projekt.sam --nodes 3
cargo run -p mc-cli -- analyze projekt.sam --forces
cargo run -p mc-cli -- analyze projekt.mcraft --forces
cargo run -p mc-cli -- check katalog_z_projektami
cargo run -p mc-app --release            # edytor i podgląd na desktopie
```
Wersja w przeglądarce (cel `wasm32-unknown-unknown` i `wasm-bindgen-cli` w wersji z `Cargo.lock`):
```bash
cargo build -p mc-app --release --target wasm32-unknown-unknown
wasm-bindgen --target web --no-typescript --out-dir web target/wasm32-unknown-unknown/release/mcraft-view.wasm
```
Do katalogu `web` trzeba dodać `index.html` z płótnem `<canvas id="mc_canvas">` i skryptem `import init from "./mcraft-view.js"; init();`, a potem go serwować (np. `python3 -m http.server`). `crates/mc-app/index.html` jest przygotowany pod `trunk serve`, ale ta droga nie była jeszcze sprawdzona.
Kanały wykresu: `x3`, `y3`, `A1001` (położenie), z `'` prędkość, z `''` przyspieszenie, `DRV<nr>` i `PWR<nr>` jak w CSV, `E<nr>` długość lub obrót sprężyny, tłumika albo czujnika, `F<nr>` jego siła lub moment (dodatnia ściąga końce).
Z `--forces` po kolumnach węzłów dochodzą: `DRV<nr>`, `PWR<nr>` (siła lub moment napędowy i moc każdego wejścia), `RX<nr>`, `RY<nr>`, `RA<nr>` (reakcje na współrzędnych zablokowanych: węzły rosnąco, potem kąty) i `N<nr>` (siła normalna belki, dodatnia przy rozciąganiu). `check` sprawdza import, kinematykę i kinetostatykę.

Kody wyjścia `analyze`: `0` pełny wynik, `2` wynik częściowy kinematyki lub sił (CSV zapisany, błąd na stderr), `1` błąd importu lub argumentów.

## Struktura
| Crate | Rola |
|---|---|
| `mc-motion` | prawa ruchu wejść, siatka czasu |
| `mc-core` | model mechanizmu, mody deformacji elementów, solver kinematyki |
| `mc-kineto` | model obciążeń, siły uogólnione, solver kinetostatyki |
| `mc-samfile` | parser i import plików SAM ASCII |
| `mc-view` | model widoku bez GUI: dokument, geometria klatki, odtwarzanie, kanały, tor węzła |
| `mc-edit` | edycja bez GUI: szkic, operacje, narzędzia rysowania, cofanie, format `.mcraft` |
| `mc-dxf` | odczyt linii i zapis rysunków w ASCII DXF |
| `mc-opt` | optymalizacja wymiarów: losowe próbki, ewolucja różnicowa, Nelder–Mead |
| `mc-synth` | kreatory: czworobok, trzy położenia, funkcja kąta, prostowody |
| `mc-app` | edytor i podgląd `mcraft-view` (eframe/egui, desktop i WASM) |
| `mc-cli` | narzędzie `mcraft` |

Testy na przykładach SAM czytają je z `SAM_EXAMPLES_DIR` (domyślnie `C:\Users\Public\Documents\Sam\Examples`) i pomijają się, gdy katalogu nie ma.

## Dokumentacja
- [Projekt i mapa drogowa](docs/superpowers/specs/2026-11-08-mechanismcraft-design.md)
- [Plan fazy 1](docs/superpowers/plans/2026-11-08-phase1-kinematic-core.md)
- [Plan fazy 2](docs/superpowers/plans/2026-11-09-phase2-kinetostatics.md)
- [Plan fazy 3](docs/superpowers/plans/2026-11-19-phase3-viewer.md)
- [Projekt fazy 4](docs/superpowers/specs/2026-12-22-phase4-editor-design.md) i [plan fazy 4](docs/superpowers/plans/2026-12-22-phase4-editor.md)
- [Projekt fazy 5](docs/superpowers/specs/2026-12-22-phase5-elements-design.md)
- [Backlog fazy 1](docs/backlog-phase1.md) i [backlog kolejnych faz](docs/backlog.md)
