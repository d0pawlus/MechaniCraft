# Faza 6: optymalizacja

**Cel:** użytkownik wskazuje, które położenia węzłów wolno zmieniać, co ma być jak najmniejsze i czego nie wolno przekroczyć, a program szuka najlepszych wymiarów.

## Wzory (`mc-view/formula.rs`)

- Zmienne to etykiety wykresów (`x3`, `y3'`, `A5''`, `DRV3`, `F7`, `RX1`) i czas `t`. Współrzędne podparte też są dostępne.
- Działania `+ - * / ^`, stała `pi`, funkcje trygonometryczne, `sqrt`, `abs`, `exp`, `ln`, `sign`, `deg`, `rad`, `atan2`, `min`, `max`, `hypot` oraz `segdist(px, py, ax, ay, bx, by)`: odległość punktu od odcinka (wykrywanie kolizji).
- Nieznana nazwa jest zgłaszana przed startem obliczeń.

## Zadanie (`mc-edit/study.rs`, zapisywane w projekcie, format 6)

- **Zmienne:** współrzędna `x` lub `y` węzła z zakresem.
- **Cele z wagami:** szczyt `|f|`, RMS (ważone czasem), największa wartość `f`, odchylenie toru węzła od punktów. Odchylenie mierzymy od każdego punktu docelowego do toru, bo miara odwrotna nagradzałaby węzeł, który prawie się nie rusza.
- **Ograniczenia:** `f ≤ c` albo `f ≥ c` przez cały ruch.

## Szukanie (`mc-opt`)

- **Porównanie projektów** zamiast wag kar: najpierw brakująca część ruchu, potem przekroczenie ograniczeń, na końcu wartość celu. Mapa drogowa mówiła o karach; kolejność daje to samo bez dobierania ich wag. Wszystkie użyte metody potrzebują tylko porównań.
- **Etapy:** losowe próbki (pierwszą jest rysunek użytkownika), ewolucja różnicowa, Nelder–Mead. Etapy można pomijać (tylko losowanie, tylko doszlifowanie).
- **Krokowo:** jedno wywołanie `step()` ocenia jeden projekt. Interfejs robi tyle kroków, ile mieści się w klatce, więc działa to też w przeglądarce bez wątków. Generator liczb losowych ma ziarno, wynik jest powtarzalny.
- Siły liczymy tylko wtedy, gdy jakiś wzór ich używa.

## Interfejs (6b)

Trzeci tryb „Optimize”: zmienne, cele, ograniczenia, start i stop, podgląd najlepszego projektu na tle rysunku, przebieg poprawy. Zastosowanie wyniku to jeden krok cofania.

## Gotowe, gdy

Test odtwarza czworobok przegubowy z punktów jego własnego toru po zaburzeniu wymiarów. Przykład z SAM pozostaje niesprawdzony (Windows).
