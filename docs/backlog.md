# Backlog

## Faza 2

Uwagi z review kinetostatyki; pozostałe są już zrobione.

- `crates/mc-kineto/src/solve.rs`: `ForceTrajectory::stress` przeszukuje `stresses` liniowo przy każdym wywołaniu. Przy bardzo dużych mechanizmach warto dodać indeks.
- `crates/mc-samfile/src/import.rs`, `read_force`: liczba z `TABLE:<n>` nie jest sprawdzana, więc ucięta tabela przechodzi bez komunikatu. Najpierw ustalić na przykładach SAM (Windows), czy `n` to liczba wierszy. Numer linii błędnego wiersza zakłada, że wiersze idą bezpośrednio po `TABLE`.
- `crates/mc-samfile/tests`: lista przykładów jest w dwóch plikach. Zaostrzone testy bilansu mocy na przykładach uruchomić na Windows; na macOS same się pomijają.

## Faza 3

Uwagi z review podglądu, odłożone.

- Kryterium fazy (`SLCR.SAM` z animacją i wykresem x(t)) trzeba sprawdzić na Windows z przykładami SAM. Droga `trunk serve` nie była uruchamiana.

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
