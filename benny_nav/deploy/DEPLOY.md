# Benny: moduł decyzyjny nawigacji A→B (integracja z ROS 2), wersja v3

Ten katalog zawiera gotowy moduł decyzyjny, niezależny od ROS. Moduł bierze mapę SLAM, ostatni skan LiDAR-u,
pozycję robota i cel, a zwraca kolejną decyzję: **obrót o dowolny kąt, a potem jazdę o dowolną odległość** (do 0.5 m).
Isaac Sim, Isaac Lab ani torch nie są do tego potrzebne.

Na robocie działa węzeł zespołu [`computer/nav/benny_nav_node.py`](../../computer/nav/benny_nav_node.py)
(`ros.sh nav` / `ros.cmd nav`), który robi wszystko, co opisano niżej. Ten dokument jest dla kogoś, kto chce
zrozumieć albo zmienić tę integrację.

| Plik | Co zawiera |
|------|------------|
| `config.py` | **wszystkie ustawienia w jednym miejscu** (jednostka i znak obrotu, położenie areny, promień sukcesu, warstwa skanu, filtr bezpieczeństwa, ścieżka modelu) |
| `decider.py` | klasa `BennyDecider` (`decide(...)`, pamięć sieci, filtr bezpieczeństwa) i `scan_to_points(...)` |
| `navigator.py` | pętla nawigacji bez ROS (stan, kolejka poleceń, czekanie na wynik i skan, limity), testowana offline |
| `ros_node.py` | alternatywny węzeł ROS 2 oparty na `navigator.py` (tryby `auto` / `step` / `dry_run`) |
| `obs_numpy.py` | warstwa skanu, pogrubienie przeszkód, maska areny, wirtualny LiDAR i wektor wejściowy sieci (numpy) |
| `contract.py` | stałe kontraktu obserwacji/akcji (nie zmieniać bez ponownego treningu) |
| `models/policy.onnx` | wytrenowana polityka v3 (wejścia `obs float32[1, 81]` i `h_in float32[1, 1, 256]`, wyjścia `actions [1, 2]` i `h_out`) |
| `example_offline.py` | przykład działania w pętli na syntetycznej mapie (bez ROS), także z książką na drodze |
| `tests/` | testy: zgodność obserwacji z symulacją, testy offline modułu i pętli nawigacji |

## 1. Instalacja

```bash
pip install numpy onnxruntime        # wymagane (Python >= 3.9)
pip install pytest                   # opcjonalnie, do testów
```

Moduł importuje się jako `benny_nav.deploy` (katalog główny repozytorium musi być w `PYTHONPATH`). Szybki test:

```bash
python -m benny_nav.deploy.example_offline          # robot omija przeszkody i książkę na syntetycznej mapie
python -m pytest benny_nav/deploy/tests
```

`BennyDecider` sprawdza przy starcie, czy model pasuje do kontraktu (81 wejść, 2 wyjścia), i zgłasza błąd, jeśli
`models/policy.onnx` jest ze starej wersji.

## 2. Arena i przeszkody (ważne!)

* Arena ma wymiary **2.0 m × 2.0 m** i **nie ma fizycznych ścian**. Jej granica istnieje tylko w mapie.
* **W chwili startu SLAM robot stoi na środku areny.** Kierunek, w który wtedy patrzy, to oś +x areny. W ramie
  `map` arena to `x ∈ [-1, 1]`, `y ∈ [-1, 1]`. Inne ustawienie: `ARENA_CENTER_X/Y`, `ARENA_YAW_DEG` w `config.py`
  (albo `arena_center_x/y`, `arena_yaw_deg` w `computer/config/benny_nav.yaml`).
* Przeszkody muszą być **wyższe niż płaszczyzna LiDAR-u (~10 cm)**. Książka leżąca płasko jest niewidoczna.
* W treningu były: pudełka 10–25 cm, stojące książki 3–4 × 20–25 cm, ściany/deski 4–5 × 60–80 cm, walce
  o promieniu 5–8 cm, skupiska stykających się przeszkód (kształty L/T), do 8 przeszkód.
* Cel musi leżeć w arenie, co najmniej 15 cm od krawędzi i najlepiej co najmniej 22 cm od przeszkód.
* Odstęp: w treningu porażką było zbliżenie środka robota na mniej niż **12 cm** do przeszkody (także w trakcie
  jazdy), a kara za bliskość działała od 27 cm.

## 3. Decyzja = obrót, potem jazda

Sieć zwraca dwie liczby `(a_rot, a_move)` z zakresu [-1, 1]:

* obrót `a_rot × 180°` (dodatni = w lewo, CCW); obroty mniejsze niż 2° nie są wysyłane;
* jazda do przodu `(a_move + 1) / 2 × 0.5 m`; jazda krótsza niż 3 cm nie jest wysyłana.

Robot najpierw obraca się (`/robot_bridge/rotate`), po wyniku od razu jedzie (`/robot_bridge/move`), a po wyniku
jazdy zapada następna decyzja. Jeśli żadne polecenie nie jest potrzebne, decyzja ma typ `wait` i moduł pyta
ponownie przy następnym skanie. W treningu kara za krok była proporcjonalna do szacowanego czasu ruchu na robocie
(łagodny start ~1 s, hamowanie, obrót), więc polityka sama wybiera długie ruchy na wolnej przestrzeni.

**Pamięć sieci (GRU):** polityka pamięta poprzednie decyzje, np. którą stronę objazdu przeszkody wybrała. Dlatego:
* `decider.reset()` przy każdym nowym celu (zeruje pamięć);
* `decide(...)` wołamy **dokładnie raz na wykonaną decyzję** (każde wywołanie przesuwa pamięć).

## 4. Które tematy zasilają które argumenty

`decide(grid, map_info, pose_xy_yaw, velocity, heading_yaw, goal_xy, scan_points=None, prev_action="auto")`

| Argument | Źródło | Konwersja |
|----------|--------|-----------|
| `grid` | `/map` (`nav_msgs/OccupancyGrid`) | `np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)` |
| `map_info` | `/map`: `msg.info` | `(resolution, origin.position.x, origin.position.y, yaw(origin.orientation))` |
| `pose_xy_yaw` | `/robot_bridge/pose` (`PoseStamped`, rama `map`) | `(x, y, yaw)`, yaw w radianach, CCW |
| `velocity` | `/robot_bridge/velocity` (`TwistStamped`) | `(linear.x, angular.z)`; po zatrzymaniu ≈ 0 |
| `heading_yaw` | — | `None` (`/robot_bridge/heading` jest w ramie `odom`; moduł weźmie yaw z pozycji) |
| `goal_xy` | `/goal_pose` (`PoseStamped`, rama `map`) | `(x, y)` |
| `scan_points` | `/scan` (`LaserScan`) + TF `map → laser` | `scan_to_points(ranges, angle_min, angle_increment, x, y, yaw, range_min, 3.0)`, gdzie `(x, y, yaw)` to położenie lasera w mapie z TF |
| `prev_action` | pamiętane w module | zostaw `"auto"` |

Wynik `Decision`: `kind` (`"go"` / `"wait"` / `"done"`), `commands` (np. `[("rotate", 35.2), ("move", 0.42)]`),
`move_m` / `requested_move_m` (po i przed filtrem bezpieczeństwa), `shortened`, `distance_to_goal`.

Wartości komórek mapy: `-1` nieznana, `0` wolna, `100` zajęta (`>= 50` = zajęta). **Nieznane = wolne.**

## 5. Warstwa bieżącego skanu (nowe przeszkody)

slam_toolbox dodaje skan do mapy dopiero po przejechaniu 10 cm albo obrocie o ~10°, a gdy robot stoi, nie dodaje
nic. Dlatego przed każdą decyzją moduł nanosi na mapę punkty ostatniego skanu (od 10 cm do 3 m): każdy punkt
zaznacza swoją komórkę jako zajętą. **Nowa przeszkoda jest widoczna przy najbliższej decyzji**, nawet jeśli
slam_toolbox jeszcze jej nie dodał. Ta sama warstwa była w treningu. Wyłączenie (tylko do testów):
`SCAN_OVERLAY = False`.

## 6. Kiedy wołać `decide` i co publikować

1. **Nowy cel**: zapamiętaj `goal_xy`, wywołaj `decider.reset()`.
2. **Czekaj na świeże dane**: pozycja z `/robot_bridge/pose` nowsza niż wynik ostatniego polecenia oraz skan
   `/scan` nowszy niż ten wynik (najwyżej 0.5 s, potem bierz ostatni; skan starszy niż 1 s nie jest używany).
   **Na mapę się nie czeka**, bierze się ostatnią (`map_update_interval: 0.5` w slam_toolbox).
3. `d = decider.decide(...)`; dla `"go"` wyślij obrót, a po jego wyniku i świeżej pozycji
   `m = decider.confirm_move(grid, map_info, pose, jazda, scan_points)` i jazdę `m` (jeśli `m > 0`);
   `"wait"` → wróć do 2.; `"done"` → koniec.

**Obsługa błędów:** `result.level != 0` → stop; brak wyniku przez `result_timeout` → stop i `cancel`; robot poza
areną → stop; limit 150 decyzji na cel; 12 decyzji z rzędu bez jazdy → stop (`stuck`).

## 7. Filtr bezpieczeństwa

Przed wysłaniem jazdy moduł liczy na **surowej** mapie z warstwą skanu (bez pogrubienia) największą bezpieczną
odległość w nowym kierunku: środek robota nie może się zbliżyć na mniej niż `SAFETY_RADIUS = 0.11 m` do środka
zajętej komórki przed robotem i musi skończyć co najmniej 11.5 cm od krawędzi areny (robot, który przejechał
linię, zawsze może wrócić do środka). Jeśli sieć chce jechać dalej, **jazda jest skracana** (w logu węzła:
`safety filter shortened the move 0.50 -> 0.23 m`). Po obrocie jazda jest sprawdzana jeszcze raz z pozycji, w której
robot naprawdę się zatrzymał (obrót nigdy nie jest idealny). Komórka mapy ma 5 cm, więc zapas zależy od ułożenia
siatki: przeszkoda ok. 8 cm obok toru zwykle zatrzymuje robota, a przejście 30 cm (najwęższe w treningu) zwykle
pozostaje przejezdne dla robota jadącego środkiem. Wyłączenie: `SAFETY_FILTER = False`.

## 8. Zmiana jednostek / kierunku obrotu

```python
ROTATE_UNIT = "deg"   # "deg" albo "rad": jednostka wartości publikowanej na /robot_bridge/rotate
ROTATE_SIGN = +1      # +1: wartość dodatnia = obrót w lewo (CCW). -1, jeśli firmware kręci odwrotnie
```

Zakresy ruchu (±180°, 0–0.5 m) są częścią kontraktu; ich zmiana wymaga ponownego treningu.

## 9. Co dokładnie liczy moduł

1. Mapa SLAM jest przepróbkowywana (najbliższy sąsiad) do siatki areny 44 × 44 komórek po 0.05 m.
2. Punkty ostatniego skanu zaznaczają swoje komórki jako zajęte.
3. Zajęte komórki wewnątrz areny są pogrubiane o 1 komórkę (3 × 3), co zamyka szczeliny między ukośnymi
   komórkami cienkich przedmiotów.
4. Komórki poza areną dostają wartość 100 (wirtualna ściana).
5. **Wirtualny LiDAR**: 72 promienie co 5°, promień 0 = przód robota, kolejne CCW; marsz co 2 cm do 3.0 m;
   nieznane = wolne. Odległość dzielona przez 3.0 m.
6. Cel `(min(dystans / 3.0, 2), sin ψ, cos ψ)`; kurs `(sin, cos)`; prędkość `(v / 0.2, ω / 1.0)`;
   poprzednia wykonana decyzja `(obrót / 180°, jazda / 0.5 m)`.
7. Wektor 81 liczb i pamięć `h_in` trafiają do sieci ONNX (GRU 256 + MLP 256-128), która zwraca `(a_rot, a_move)`
   i nową pamięć `h_out`.

Ten sam kod (w wersji torch) liczy obserwacje w symulacji; `tests/test_obs_equivalence.py` sprawdza zgodność.
Pełny opis kontraktu: `benny_nav/OBS_CONTRACT.md`.

## 10. Pomiar czasów ruchu na robocie (opcjonalnie)

`scripts/measure_action_times.py` wysyła obroty (10–180°) i jazdy (0.05–0.5 m; robot wraca, potrzeba ~0.6 m
wolnego miejsca przed nim), mierzy czasy i dopasowuje model `czas = stała + współczynnik × kąt / odległość`.
Wypisuje wartości `time_*` do `benny_nav/benny_nav_env_cfg.py`. Obecny model był trenowany na szacunkach.
