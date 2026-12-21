# Faza 4: edytor, plan implementacji

**Cel:** mechanizm 4-członowy zbudowany od zera w interfejsie, zapisany i otwarty ponownie.
**Projekt:** [2026-12-22-phase4-editor-design.md](../specs/2026-12-22-phase4-editor-design.md)
**Architektura:** `mc-edit` (bez GUI) trzyma model `Sketch`, historię, format pliku i obsługę wskaźnika. `mc-app` tylko rysuje i przekazuje zdarzenia. `mc-view` liczy i pokazuje wynik jak dotąd.

## Ograniczenia
- Interfejs zostaje po angielsku, jak w fazie 3.
- `RUSTFLAGS=-D warnings`, `cargo fmt --check`, cel `wasm32-unknown-unknown` musi się budować.
- `mc-core`, `mc-motion` i `mc-kineto` nie dostają zależności od serde.
- Nowe zależności: `serde`, `serde_json` (`mc-edit`), `egui_kittest 0.37` (tylko testy `mc-app`).

## Na co uważać w przeglądzie
1. Usunięcie węzła lub członu z napędem, masą, siłą lub połączeniem: nie zostają wiszące odwołania.
2. Porzucenie niezapisanych zmian przez Nowy, Otwórz, upuszczenie pliku lub zamknięcie okna: zawsze pytanie.
3. Uszkodzony lub nowszy plik `.mcraft`: czytelny błąd, bieżący projekt zostaje.
4. Układ z dobrą liczbą równań, ale osobliwy: stan nie może brzmieć „gotowy”.
5. Węzeł przeciągnięty na drugi koniec własnego członu (długość 0): zmiana odrzucona.

## Zadania

### 1. Kontrola startu w `mc-core`
`solver.rs`: `pub fn check_start(mech: &Mechanism) -> Result<(), SolveError>`. Te same kontrole co `analyze`, plus rząd jakobianu w położeniu początkowym (SVD, próg względny 1e-10), bez całego przebiegu.
- [ ] Testy: korbowód przechodzi; brak wejść to `NoInputs`; brak podpory to `NotSquare`; układ z jedną częścią przesztywnioną i drugą luźną to `Singular`.

### 2. Model `mc-edit::Sketch`
`sketch.rs`: `Sketch { nodes, angles, elements, inputs, gravity, forces }`, `compile() -> Result<Project, EditError>`, `from_project(&Project) -> Sketch`, `status() -> Status { Empty, NoDrive, Missing(n), Excess(n), Singular, Invalid(String), Ready }`.
`ops.rs`: `add_link`, `move_node`, `set_support`, `add_drive`, `remove_drive`, `set_welded`, `set_direction_fixed`, `delete_node`, `delete_link`, `set_segment` (czas i kroki wspólne dla wszystkich wejść).
- [ ] Testy: czworobok z operacji jest `Ready` i liczy pełny obrót; demo `.SAM` po `from_project` i `compile` daje ten sam projekt; usuwanie nie zostawia odwołań; punkty 1, 4 i 5 z listy wyżej.

### 3. Historia `mc-edit::Editor`
`apply` (jeden krok), `apply_merged(key, ..)` i `end_merge` (przeciąganie jako jeden krok), `undo`, `redo`, `is_dirty`, `mark_saved`. Zmiana łamiąca niezmiennik jest odrzucana.
- [ ] Testy: cofnij i ponów; scalanie; odrzucona zmiana nic nie zmienia; `is_dirty` po cofnięciu do stanu zapisanego.

### 4. Format `mc-edit::format`
`to_json(&Sketch) -> String`, `from_json(&[u8]) -> Result<Sketch, FormatError>`.
- [ ] Testy: zapis i odczyt daje to samo, także z siłami i niedokończony; zły format, nowsza wersja, wiszące odwołania i za duża liczba kroków to błędy.

### 5. Wskaźnik `mc-edit::Canvas`
Narzędzia, przyciąganie, zaznaczenie i szkic rysowanego członu we współrzędnych modelu. Test buduje czworobok samymi zdarzeniami wskaźnika.
`mc-view`: `Camera` (przesuwanie, zoom w punkcie), `ViewTransform::to_model`, `Document::analyze(name, Imported)`, `read_sam`.

### 6. Interfejs `mc-app`
Tryby podglądu i edycji, płótno z siatką, właściwości, pasek stanu, zapis i otwieranie `.mcraft`, skróty, pytanie o niezapisane zmiany.
- [ ] Testy `egui_kittest`: zbudowanie czworoboku myszą i przejście do animacji; pytanie o porzucenie zmian.

### 7. Sprawdzenie i dokumentacja
Budowa WASM i czworobok od zera w przeglądarce, przegląd zmian, README, backlog.
