# Faza 5: elementy i prawa ruchu — projekt

**Data:** 2026-12-22
**Cel:** dopełnić zestaw praw ruchu i elementów z mapy drogowej, od rdzenia po edytor.

Faza dzieli się na cztery części, każda od rdzenia po interfejs i w osobnym PR:

1. **5a** prawa ruchu i plik ruchu
2. **5b** elementy siłowe: sprężyny, tłumiki, tarcie
3. **5c** koła zębate, pas, zębatka
4. **5d** suwak krzywoliniowy i czujnik

## Ograniczenie: import `.SAM`

Nazwy kluczy bloków `CSINQ`, `CMOTIONFILE`, kół, pasów, sprężyn itd. nie są udokumentowane w tym repozytorium, a przykłady SAM są tylko na Windows. Nie zgadujemy ich: importer nadal zgłasza `Unsupported` z numerem linii, bo import liczący co innego niż SAM jest gorszy niż błąd. Kryterium „22 przykłady wczytują się i liczą” pozostaje **niesprawdzone** do czasu pracy z przykładami na Windows. Wszystkie elementy są dostępne w edytorze i formacie `.mcraft`.

## 5a. Prawa ruchu (`mc-motion`)

- `Segment { duration, steps, displacement, profile }`. Profil to funkcja ułamka czasu `s ∈ [0, 1]`, więc siatka czasu nie zależy od prawa ruchu, a napędy z różnymi prawami mają wspólną siatkę.
- Profile od 0 do 1: liniowy, harmoniczny, cykloidalny (sinusoidalne przyspieszenie), wielomian 3-4-5, trapezowy (`ramp` ∈ (0; 0,5]).
- Krzywe z własnymi wartościami: splajn sześcienny (zerowa prędkość na końcach) i tablica `t u v a`. `displacement` jest wtedy mnożnikiem.
- Tablica jest interpolowana wielomianem 5. stopnia zgodnym z `u`, `v`, `a` obu próbek, więc `v` i `a` są zawsze pochodnymi `u`. Położenie liczy się od pierwszej próbki.
- Plik ruchu: kolumny `t u` albo `t u v a` w SI, do 10 000 wierszy. Próbki trafiają do `.mcraft`; program nigdy nie otwiera ścieżki zapisanej w cudzym pliku.
- Części ruchu dodaje się i usuwa dla wszystkich napędów naraz.

## 5b. Elementy siłowe (`mc-kineto`)

- Nie dodają równań: nie zmieniają kinematyki ani liczby stopni swobody. Są częścią `Loads`, nie `ElementKind`.
- Siła uogólniona to `−∂e/∂q · s(e, ė)`, gdzie `e` to odległość dwóch węzłów albo względny kąt dwóch członów.
- Rodzaje: sprężyna liniowa (`k`, długość swobodna), sprężyna z tablicy, sprężyna gazowa (siła wstępna, objętość, wykładnik), tłumik, tarcie.
- Tarcie ma stałą siłę przeciwną do prędkości, wygładzoną przy zerze. Nie zależy od siły nacisku: takie sprzężenie czyni układ równań niejawnym.

## 5c. Koła, pas, zębatka (`mc-core`)

- Mod: `r1·(φ1 − ψ) ± r2·(φ2 − ψ) = 0`, gdzie `ψ` to obrót linii środków. Nie ustala on odległości osi: do tego służy belka albo podpory.
- `ψ` jest wewnętrzną współrzędną solvera z równaniem `wrap(ψ − Δα) = 0`. Dzięki temu przekładnia obiegowa może robić dowolnie wiele obrotów; liczenie `Δα` wprost z `atan2` skacze co obrót.
- Współrzędne wewnętrzne nie są widoczne w kanałach, CSV ani edytorze.

## 5d. Suwak krzywoliniowy i czujnik

- Suwak krzywoliniowy: węzeł prowadzony po gładkiej krzywej (splajn klasy C²) związanej z członem albo z podłożem. Parametr krzywej jest współrzędną wewnętrzną.
- Czujnik: mierzy odległość dwóch węzłów albo kąt względny. Nie wpływa na ruch, daje kanał wykresu i wartość dla optymalizacji.

## Format `.mcraft`

Każda część podnosi numer wersji. Nowe pola mają wartości domyślne, więc pliki starszych wersji się otwierają (test z plikiem wersji 1).

## Weryfikacja

- Gradient i człon konwekcyjny każdego modu: różnice skończone.
- Przekładnia obiegowa: co najmniej dwa pełne obroty jarzma, porównanie ze wzorem.
- Elementy siłowe: moc napędu równa przyrostowi energii i rozpraszaniu.
- Prawa ruchu: `v` i `a` względem różnic skończonych, łączenia części, dwa napędy na jednej siatce.
