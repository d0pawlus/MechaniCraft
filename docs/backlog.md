# Backlog

## Faza 2

Uwagi z review kinetostatyki; pozostałe są już zrobione.

- `crates/mc-kineto/src/solve.rs`: `ForceTrajectory::stress` przeszukuje `stresses` liniowo przy każdym wywołaniu. Przy bardzo dużych mechanizmach warto dodać indeks.
- `crates/mc-samfile/src/import.rs`, `read_force`: tabela krótsza niż zapowiada `TABLE:<n>` jest odrzucana. Znaczenie `n` sprawdzić na przykładach SAM (Windows). Numer linii błędnego wiersza zakłada, że wiersze idą bezpośrednio po `TABLE`.
- `crates/mc-samfile/tests`: lista przykładów jest w dwóch plikach. Zaostrzone testy bilansu mocy na przykładach uruchomić na Windows; na macOS same się pomijają.

## Faza 3

Uwagi z review podglądu, odłożone.

- `crates/mc-app/src/view_ui.rs`, `plot`, i `canvas::paint`: próbki kanału i tor węzła są liczone i alokowane w każdej klatce. Zapamiętać je dla pary (dokument, kanał lub węzeł). Bounds są już liczone raz przy wczytaniu.
- Kryterium fazy (`SLCR.SAM` z animacją i wykresem x(t)) trzeba sprawdzić na Windows z przykładami SAM. Droga `trunk serve` nie była uruchamiana.

## Faza 4

Świadomie poza zakresem edytora albo odłożone.

- Zamykanie okna z niezapisanymi zmianami (`CancelClose`) nie ma testu automatycznego;
  sprawdzone ręcznie na macOS (czerwony przycisk i Cmd+Q).
- macOS: domyślne menu winit jest wyłączone, bo jego „Quit” omija pytanie o zapis. Nie ma więc
  Cmd+H, a „Zakończ” z Docka i wylogowanie nadal zamykają bez pytania. Potrzebne własne menu
  i `applicationShouldTerminate`.

## Faza 5

- Import z `.SAM`: `CSINQ`, `CMOTIONFILE` i nowe elementy. Nazwy kluczy trzeba ustalić na przykładach SAM (Windows).
- Tarcie zależne od siły nacisku: siła przegubu zależy wtedy od niewiadomych, więc potrzebna jest iteracja.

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
