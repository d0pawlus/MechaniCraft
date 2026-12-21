# Faza 4: edytor mechanizmu (projekt)

**Data:** 2026-12-22. **Status:** zatwierdzony.

**Cel:** zbudować mechanizm 4-członowy od zera w interfejsie, zapisać go i otworzyć ponownie. Dotąd mechanizm można było tylko wczytać z `.SAM`.

## Podejścia
- **A. Osobny model edycji `Sketch` w nowym crate `mc-edit` (wybrane).** Dopuszcza stan niedokończony, cofanie to kopie modelu, a logikę da się testować bez okna.
- **B. Edycja wprost na `mc_core::Mechanism`.** Mniej kodu na start, ale usunięcie węzła przesuwa `CoordId` we wszystkich elementach, a obciążenia żyją osobno.

## Zachowanie
1. **Rysowanie.** Narzędzia: zaznacz, belka, suwak, podpora, napęd. Przeciągnięcie tworzy człon. Końce przyciągają się do węzła, a gdy go nie ma w pobliżu, do siatki.
2. **Kąty ukryte.** Każdy koniec członu ma własny kąt, który edytor tworzy i usuwa sam. Połączenie sztywne to `Hinge` z `fixed`, stały kierunek członu to zablokowany kąt.
3. **Napęd.** Belka z końcem podpartym w x i y dostaje napęd obrotowy względem podłoża, suwak dostaje napęd długości. Wszystkie wejścia mają wspólny czas i liczbę kroków, bo wymaga tego solver.
4. **Stan niedokończony** jest widoczny i można go zapisać. Pasek stanu mówi, czego brakuje (podpora lub napęd), a animacja działa, gdy układ da się policzyć.
5. **Cofnij i ponów** dla każdej zmiany; przeciąganie to jeden krok.
6. **Format `.mcraft`:** JSON z polami `format` i `version`. `.SAM` otwiera się do edycji i zapisuje wyłącznie jako `.mcraft`.
7. **Ochrona pracy:** nowy projekt, otwarcie innego i zamknięcie okna pytają o porzucenie niezapisanych zmian.

## Niezmiennik
Każdy `Sketch` w edytorze przechodzi `compile()` (numery, odwołania, długości, obciążenia). Zmiana, która by to naruszyła, jest odrzucana w całości z komunikatem. Niekompletność (za mało więzów lub napędów) nie jest naruszeniem.

## Poza zakresem
Edycja tablic sił (są zachowywane), nowe typy elementów, DXF, scalanie dwóch istniejących węzłów.
