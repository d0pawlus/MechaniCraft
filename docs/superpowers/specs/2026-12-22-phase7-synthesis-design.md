# Faza 7: kreatory, DXF, krzywe

## 7a: kreatory (`mc-synth`)

Każdy kreator zwraca gotowy szkic (`Design`): mechanizm z napędem, węzeł, którego tor warto pokazać, i uwagi. Wynik jest zwykłym projektem, który można dalej edytować i optymalizować.

- **Czworobok z długości:** typ według Grashofa. Gdy korba nie może się obrócić, napęd dostaje zakres, w którym mechanizm się nie zacina.
- **Trzy położenia:** człon przechodzi przez trzy zadane położenia. Użytkownik podaje przeguby na członie (podpory to środki okręgów przez trzy położenia przegubu) albo podpory (to samo w układzie członu).
- **Funkcja kąta:** trzy pary kątów wejścia i wyjścia, równanie Freudensteina.
- **Prostowody:** Watt, Roberts, Czebyszew, Hoecken, Evans; użytkownik podaje długość odcinka prostego.

Synteza nie gwarantuje, że wszystkie położenia leżą na tej samej gałęzi. Dlatego kreator liczy ruch wyniku i zgłasza, których położeń mechanizm nie osiąga, zamiast obiecywać poprawność.

## 7b: DXF (`mc-dxf`)

- Własny zapis i odczyt ASCII (tekstowe pary kod–wartość), bez zależności.
- **Eksport:** człony, koła, tory i tor wybranego węzła, na osobnych warstwach, w położeniu klatki.
- **Import:** odcinki i łamane stają się belkami; końce bliższe niż tolerancja są jednym węzłem. Łuki, okręgi i krzywe są pomijane z komunikatem.

## 7c: krzywe w podglądzie (`mc-view`)

- **Hodograf** węzła: koniec wektora prędkości, w skali dobranej do rysunku.
- **Ewoluta** toru węzła: środki krzywizny.
- **Centroidy** członu: tor chwilowego środka obrotu w układzie podłoża (nieruchoma) i członu (ruchoma).
- Punkty uciekające do nieskończoności przerywają krzywą.

**Gotowe, gdy:** kreator generuje mechanizm Watta (roadmapa), a DXF czyta własny eksport.
