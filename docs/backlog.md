# Backlog

## Faza 2

Odłożone uwagi z review fazy 2 (kinetostatyka). Poprawki wykonane w trakcie fazy 2 i potwierdzone przez review nie są tu wymienione. Podobne uwagi z różnych przeglądów zostały połączone w jeden punkt.

- `crates/mc-kineto/src/forces.rs` (105-114) oraz `crates/mc-core/src/modes.rs` (180): bezwładność obrotowa J suwaka liczona jest z `line_angle = atan2(q-p)`. Długość suwaka jest w trybie Free, więc węzeł suwaka może przejść przez N2 (L=0). Wtedy gradient i człon konwekcyjny są nieskończone, a kinetostatyka zgłasza `Singular` dla fizycznie regularnej konfiguracji. Do obrotu suwaka użyć jego współrzędnej kąta (A1) albo odrzucać J suwaka, dopóki problem nie zostanie rozwiązany.
- `crates/mc-kineto/src/solve.rs` (28-48): brak komentarzy dokumentacyjnych przy `ForceState::t` oraz przy polach `ForceTrajectory` (`stresses`, `states`, `failure`).
- `crates/mc-kineto/src/solve.rs`: `ForceTrajectory::stress` przeszukuje `stresses` liniowo przy każdym wywołaniu. Przy pętlach po wielu krokach i modach warto dodać indeks.
- `crates/mc-kineto/tests/analytic.rs`: brak testów ścieżki `KinetoError::Singular` (zachowane stany przed krokiem awarii, `failure = Some(Singular { step, .. })`), `KinetoError::Setup` oraz `StateLength` dla `q` i `qd` (pokryte jest tylko `qdd`).
- `crates/mc-kineto/tests/analytic.rs`, `slider_crank_power_balance`: przy sztywnych belkach d·ḋ≈0, więc test nie sprawdza członu `conv_alpha`. Robi to dopiero `rotational_inertia_includes_convective_term`. Dodać przypadek bilansu mocy z belką o zmiennej długości (sterowaną), która ma J.
- `crates/mc-kineto/src/forces.rs`: brak testu bezwładności elementu typu Slider oraz brak testu, że brakująca lub nierozwiązywalna referencja daje zerowy wkład bez paniki (test opcjonalny).
- `crates/mc-samfile/tests/kinetostatics.rs` (97-121), `examples_power_balance`: (a) brak strażnika na `forces.failure` i na niepustość `forces.states`, więc test może przejść pusto; (b) indeksuje `f_in[c]` i `f_app[c]` długością qd; (c) na nieobciążonych przykładach wynik to 0 == 0. Dodać strażnika i asercję, że przynajmniej jeden przykład ma niezerową moc oczekiwaną. Przy równaniu solvera ten test jest bliski tożsamości: sprawdza wzór mocy i jego znak, a nie `f_in`.
- `crates/mc-samfile/tests/kinetostatics.rs` (130): `max > 0.0` powinno używać sensownego progu (np. względnego), bo szum zmiennoprzecinkowy też przejdzie.
- `crates/mc-cli/tests/cli.rs` (~351), `check_runs_kinetostatics`: test nie rozróżnia przypadków. Plik nazywa się `torque`, więc `stdout.contains("torque")` jest zawsze spełnione, a odrzucenie ISTORQUE następuje już w imporcie. Zmienić nazwę pliku, asertować fragment szczegółu (`torque at line`) i dodać fixture, który przechodzi kinematykę, a nie przechodzi kinetostatyki (oczekiwane `FAILED` i prefiks `kinetostatics: `).
- `crates/mc-cli/tests/cli.rs` (~313), `analyze_forces_adds_columns`: sprawdza tylko nagłówek i to, że komórki są skończone. Dodać fizyczne kontrole: `RY1 + RY3 = m·g`, `RA1005 == DRV3`, `DRV3` niezerowe w pewnym wierszu.
- `crates/mc-cli/tests/cli.rs`: brak testów kodu wyjścia 2 przy awarii sił (`ForceTrajectory.failure`, wiersze = min(stany kinematyki, stany sił)) oraz kodu wyjścia 1 przy `KinetoError` zwróconym jako `Err`. Oba są opisane w sekcji Produces zadania T7 planu.
- `crates/mc-cli/src/main.rs`, `ForceColumns::values`: bezpośrednie indeksowanie `forces.states[step]`, `state.driving[i]` i `state.reactions[id.0]`. Jest bezpieczne przy obecnych niezmiennikach, ale `.get(..).copied().unwrap_or(f64::NAN)` byłoby odporniejsze.
- `crates/mc-samfile/src/import.rs`, `read_force`: liczba z `TABLE:<n>` nie jest porównywana z liczbą sparsowanych wierszy, więc obcięta tabela jest przyjmowana po cichu. Numer linii w `BadNumber` (`table.line + 1 + index`) zakłada, że wiersze idą bezpośrednio po TABLE.
- `crates/mc-samfile/src/import.rs`, `reject_stray_forceblocks`: `is_doflist` jest prawdziwe dla DOFLIST na dowolnej głębokości, więc FORCEBLOCK pod NODE zagnieżdżonego DOFLIST przechodzi kontrolę, choć `read_loads` go nigdy nie czyta. Liczyć to tylko dla węzłów najwyższego poziomu.
- `crates/mc-samfile/src/import.rs`, `read_loads`: czytany jest tylko pierwszy blok MASS węzła, a drugi jest ignorowany bez komunikatu. Odrzucić duplikat albo zsumować masy.
- `crates/mc-samfile/src/import.rs`, `slider_cog_is_unsupported` i `hinge_inertia_is_unsupported`: testy nie sprawdzają numeru linii (XL lub J1). Dodać asercję `line_of`, jak w testach torque i stray FORCEBLOCK.
- `crates/mc-samfile/src/import.rs`, testy `load_tests`: brak testów dla ścieżek błędów: niezgodność EDNR w FORCEBLOCK, niepusty FNAME (`force file`), MASS na ANGLE, GRAVITY z VALUE:0 dające None, brak ARGPROP lub FORCEANYARG, błędny wiersz TABLE (`BadNumber` w TABLE+1+indeks), HINGE (nie ROTMOTOR) z J2 oraz `ForceArg::NodeY`. Dodać małe testy, żeby każda gałąź była sprawdzona.
- `crates/mc-kineto/src/loads.rs`, testy `validate_rejects_bad_loads`: brak przypadków dla nieznanego `NodalForce.node` (testowany jest tylko węzeł argumentu `NodeX`), ujemnej lub NaN masy/bezwładności elementu (`InvalidValue` testowane jest tylko dla masy węzła), NaN `cog` (daje `CogOutOfRange` przez `contains`, ale nic tego nie sprawdza) oraz grawitacji z nieskończonym `angle`. Dodać po jednym przypadku.
- `crates/mc-kineto/src/loads.rs`, `validate` (pętla bezwładności elementu): kolejność kontroli w jednym wpisie nie jest opisana w planie. Obecnie to: rodzaj, duplikat, masa, bezwładność, `cog`, `cog` suwaka. Dopisać do komentarza dokumentacyjnego zdanie opisujące tę kolejność, bo ułatwi to testy importu w T5.
- `crates/mc-kineto/src/loads.rs`, `ForceTable::eval`: dla argumentu NaN zwracany jest pierwszy wiersz. To ukrywa niepoprawny stan wyższego poziomu (np. rozbieżne q) za wiarygodną siłą. Rozważyć propagację NaN (zwracanie `(NaN, NaN)`) albo sprawdzanie, czy q jest skończone przed wywołaniem `eval` w T3 i T4.
- `crates/mc-core/src/system.rs` (126, 146): `assemble` i `full_jacobian` indeksują `q` i `qd` bezpośrednio, więc przy wycinku krótszym niż `mech.coords.len()` wystąpi panika. To błąd wywołującego, a nie danych wejściowych, ale warto opisać kontrakt długości w dokumentacji albo dodać `debug_assert`. Obecnie kinetostatyka sprawdza długości przed wywołaniem, więc jest to bezpieczne.
- Duplikacja list przykładów: `PHASE1_EXAMPLES` w `crates/mc-samfile/tests/examples.rs` powiela listę w `phase1_examples_analyze`, a lista EXAMPLES w `crates/mc-samfile/tests/kinetostatics.rs` to trzecia kopia. Wyciągnąć jedną wspólną stałą.
- `crates/mc-kineto/Cargo.toml`: `nalgebra` jest zadeklarowane, ale jeszcze nieużywane. To zgodne z sekcją Interfaces planu i nie daje ostrzeżeń. Potwierdzić użycie w T3 lub T4, albo usunąć zależność.
- Historia commitów: poprawki T1 (`dfcd5ef`) i T3 (`4db8816`) dodają pliki brakujące w commitach `25b3149` i `91c623a`, więc te commity nie budują się same (zagrożenie dla bisect). Rozważyć squash każdej pary przed scaleniem. Gałąź ma 9 commitów kodu dla 7 zadań.
- Proces: stopki `Co-Authored-By` w commitach (w tym `74d36e6`) wskazują Sonnet 5.5 lub Haiku 5.5. Sprawdzić, czy odpowiadają faktycznym wykonawcom. Dotyczy to wyłącznie procesu, nie kodu.
- Weryfikacja po scaleniu: w momencie T6 `crates/mc-cli/tests/cli.rs` miał niezacommitowane zmiany innego agenta (T7), więc pełny `cargo test --workspace` nie został zweryfikowany dla tego commitu. Uruchomić ponownie po scaleniu T7.

## Faza 3

Uwagi z review podglądu, odłożone.

- `crates/mc-app/src/view_ui.rs`, `plot`, i `canvas::paint`: próbki kanału i tor węzła są liczone i alokowane w każdej klatce. Zapamiętać je dla pary (dokument, kanał lub węzeł). Bounds są już liczone raz przy wczytaniu.
- Lista kanałów w rozwijanym menu jest długa (każda współrzędna razy trzy pochodne). Pogrupować (węzły, kąty, siły) albo dodać filtr.
- Kryterium fazy (`SLCR.SAM` z animacją i wykresem x(t)) trzeba sprawdzić na Windows z przykładami SAM. Droga `trunk serve` nie była uruchamiana.

## Faza 4

Świadomie poza zakresem edytora albo odłożone.

- Scalanie dwóch istniejących węzłów (upuszczenie węzła na węzeł).
- Zmiana długości i kąta członu przez wpisanie wartości. Dziś są tylko do odczytu, zmienia je przesunięcie węzła.
- Zamykanie okna z niezapisanymi zmianami (`CancelClose`) nie ma testu automatycznego;
  sprawdzone ręcznie na macOS (czerwony przycisk i Cmd+Q).
- macOS: domyślne menu winit jest wyłączone, bo jego „Quit” omija pytanie o zapis. Nie ma więc
  Cmd+H, a „Zakończ” z Docka i wylogowanie nadal zamykają bez pytania. Potrzebne własne menu
  i `applicationShouldTerminate`.

## Faza 5

- Import z `.SAM`: `CSINQ`, `CMOTIONFILE` i nowe elementy. Nazwy kluczy trzeba ustalić na przykładach SAM (Windows).
- Tarcie zależne od siły nacisku: siła przegubu zależy wtedy od niewiadomych, więc potrzebna jest iteracja.
- Moment bezwładności kół zębatych i pasowych. Dziś masę mają tylko węzły i człony.
- Napęd wprost na kole bez członu (koło „on its own”). Dziś trzeba dorysować korbę.
- Tory zamknięte (rowek krzywki): splajn okresowy i parametr liczony modulo długość.

## Faza 6

- Kryterium fazy z przykładem SAM (optymalizacja toru) sprawdzić na Windows. Dziś jest test na własnym czworoboku.
- Zmienne inne niż położenia węzłów: masy, sztywności sprężyn, promienie kół.
- Równoległe ocenianie projektów na komputerze (wątki); w przeglądarce ich nie ma.

## Faza 7

- Trzy położenia: kreator sam nie przesuwa przegubów, gdy mechanizm nie osiąga któregoś położenia. Tryb Optimize może poprawić wynik.
- Funkcja kąta: więcej niż trzy pary (dopasowanie zamiast dokładnego rozwiązania).
- DXF: łuki, okręgi i bloki (INSERT) są pomijane z komunikatem. Import zawsze otwiera nowy projekt; nie dokłada linii do otwartego.
- Eksport DXF sprawdzić w prawdziwym programie CAD. Test automatyczny czyta tylko własnym parserem.
- Krzywe (hodograf, ewoluta, centroidy) nie trafiają do eksportu DXF.
