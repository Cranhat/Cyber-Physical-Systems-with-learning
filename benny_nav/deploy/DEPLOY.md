# Benny: moduł decyzyjny nawigacji A→B (integracja z ROS 2)

Ten katalog zawiera gotowy moduł decyzyjny, niezależny od ROS. Moduł bierze mapę SLAM, pozycję robota i cel,
a zwraca kolejne polecenie dla robota (`move` / `rotate` / `done`). Węzeł ROS 2 tylko odbiera tematy, woła
`decide(...)` i publikuje wynik. Isaac Sim, Isaac Lab ani torch nie są do tego potrzebne.

| Plik | Co zawiera |
|------|------------|
| `config.py` | **wszystkie ustawienia w jednym miejscu** (jednostki obrotu, znak, długość kroku, położenie areny, promień sukcesu, ścieżka modelu) |
| `decider.py` | klasa `BennyDecider` z metodą `decide(...)` |
| `obs_numpy.py` | maska areny, wirtualny LiDAR na mapie i budowa wektora wejściowego sieci (numpy) |
| `contract.py` | stałe kontraktu obserwacji/akcji (nie zmieniać bez ponownego treningu) |
| `models/policy.onnx` | wytrenowana polityka (wejście `float32[1, 82]`, wyjście: numer akcji 0/1/2) |
| `example_offline.py` | przykład działania w pętli na syntetycznej mapie (bez ROS) |
| `tests/` | testy: zgodność obserwacji z symulacją, testy offline modułu |

## 1. Instalacja

```bash
pip install numpy onnxruntime        # wymagane (Python >= 3.9)
pip install pytest                   # opcjonalnie, do testów
```

Moduł importuje się jako `benny_nav.deploy` (katalog główny repozytorium musi być w `PYTHONPATH`). Można też
skopiować cały katalog `benny_nav/deploy/` do własnego pakietu: wewnątrz używane są wyłącznie importy względne.
Szybki test, uruchamiany z katalogu głównego repozytorium:

```bash
python -m benny_nav.deploy.example_offline          # robot omija przeszkody na syntetycznej mapie
python -m pytest benny_nav/deploy/tests/test_decider_offline.py
```

## 2. Konwencja ustawienia areny (ważne!)

* Arena ma wymiary **2.0 m × 1.0 m** i **nie ma fizycznych ścian**. Jej granica istnieje tylko w mapie
  (wirtualna ściana: wszystko poza prostokątem areny moduł traktuje jako zajęte).
* **W chwili startu SLAM robot stoi na środku areny, przodem wzdłuż dłuższego boku (+x).** Początek mapy SLAM
  leży wtedy w środku areny, więc w ramie `map` arena to `x ∈ [-1, 1]`, `y ∈ [-0.5, 0.5]`.
* Jeśli arena leży inaczej względem mapy, ustaw w `config.py` pola `ARENA_CENTER_X`, `ARENA_CENTER_Y`
  (środek areny w ramie `map`, w metrach) oraz `ARENA_YAW_DEG` (kierunek dłuższego boku, w stopniach, CCW).
* Przeszkody muszą być wyższe niż płaszczyzna LiDAR-u (~10 cm), inaczej nie trafią do mapy.
* Cel (`/goal_pose`) musi leżeć wewnątrz areny, co najmniej ~15 cm od jej krawędzi i od przeszkód.
* Robot w treningu ma promień ~0.10 m: zbliżenie środka robota na mniej niż 0.10 m do przeszkody lub do granicy
  areny było porażką.

## 3. Które tematy zasilają które argumenty

`decide(grid, map_info, pose_xy_yaw, velocity, heading_yaw, goal_xy, prev_action="auto")`

| Argument | Źródło | Konwersja |
|----------|--------|-----------|
| `grid` | `/map` (`nav_msgs/OccupancyGrid`) | `np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)` |
| `map_info` | `/map`: `msg.info` | `(msg.info.resolution, msg.info.origin.position.x, msg.info.origin.position.y, yaw(msg.info.origin.orientation))` (dla slam_toolbox yaw = 0) |
| `pose_xy_yaw` | `/robot_bridge/pose` (`PoseStamped`, rama `map`) | `(p.position.x, p.position.y, yaw(p.orientation))`, yaw w radianach, CCW |
| `velocity` | `/robot_bridge/velocity` (`TwistStamped`) | `(t.linear.x, t.angular.z)` (m/s, rad/s CCW); po zatrzymaniu ≈ 0 |
| `heading_yaw` | `/robot_bridge/heading` (`QuaternionStamped`) | `yaw(q)` **tylko jeśli jest w ramie `map`**; w przeciwnym razie podaj `None` (moduł weźmie yaw z pozycji) |
| `goal_xy` | `/goal_pose` (`PoseStamped`, rama `map`) | `(p.position.x, p.position.y)` (orientacja celu jest ignorowana) |
| `prev_action` | pamiętane w module | zostaw domyślne `"auto"`; po nowym celu wywołaj `decider.reset()` |

`yaw` z kwaternionu: `math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))`.

Wartości komórek mapy: `-1` nieznana, `0` wolna, `100` zajęta (komórki `>= 50` traktowane są jako zajęte).
**Komórki nieznane moduł traktuje jako wolne** (tak samo jak w treningu).

## 4. Kiedy wołać `decide` i co publikować

Robot wykonuje **jedno** polecenie, zatrzymuje się i dopiero wtedy publikuje wynik na `/robot_bridge/result`
(`diagnostic_msgs/DiagnosticStatus`). Kolejne polecenie wolno wysłać dopiero po wyniku. Schemat działania węzła:

1. **Nowy cel** (`/goal_pose`): zapamiętaj `goal_xy`, wywołaj `decider.reset()` i przejdź do kroku 2.
2. **Czekaj na świeże dane.** `decide` wołamy, gdy jednocześnie:
   * poprzednie polecenie się zakończyło: przyszło `result` z `level == 0`. Przy pierwszym poleceniu dla nowego
     celu wystarczy, że robot stoi;
   * przyszła wiadomość **`/map` nowsza niż chwila zakończenia ruchu**, czyli `msg.header.stamp` późniejszy niż
     czas odebrania `result` (mapa musi już zawierać skan zrobiony po ruchu);
   * jest aktualna pozycja z `/robot_bridge/pose` (po zakończeniu ruchu).
3. **Wywołaj `kind, value = decider.decide(...)` i opublikuj wynik:**
   * `("move", 0.15)`: `std_msgs/Float32(data=value)` na `/robot_bridge/move` (metry, tylko do przodu);
   * `("rotate", ±20.0)`: `std_msgs/Float32(data=value)` na `/robot_bridge/rotate` (domyślnie stopnie, dodatnie = w lewo/CCW);
   * `("done", None)`: cel osiągnięty (robot jest bliżej niż `SUCCESS_RADIUS = 0.15 m`), nic nie publikuj, koniec.
4. Wróć do kroku 2.

**Obsługa błędów:**
* `result.level == 2` (polecenie się nie udało): **zatrzymaj nawigację**, nie wysyłaj kolejnych poleceń,
  zgłoś błąd. Poziomy `1` (WARN) i `3` (STALE) też najbezpieczniej traktować jako błąd.
* Brak `result` przez dłuższy czas (np. 10 s): zatrzymaj nawigację.
* Zalecany limit: maksymalnie ~150 decyzji na jeden cel (w treningu tyle wynosił limit epizodu). Typowo
  wystarcza 10–30.
* Jeżeli pozycja robota wyjdzie poza arenę, zatrzymaj nawigację (moduł nie robi tego sam).

**Konfiguracja slam_toolbox (do sprawdzenia przez zespół):** domyślnie slam_toolbox dodaje skan do mapy dopiero
po przejechaniu `minimum_travel_distance = 0.5 m` lub obrocie o `minimum_travel_heading = 0.5 rad`. Przy krokach
0.15 m / 20° mapa by się wtedy nie odświeżała, więc zalecamy ustawić np. `minimum_travel_distance: 0.05`,
`minimum_travel_heading: 0.1`, `map_update_interval: 1.0`, `resolution: 0.05`. Polityka była trenowana także
z okazjonalnie nieodświeżoną mapą (20% decyzji), więc pojedyncze opóźnienia nie są problemem.

## 5. Zmiana jednostek / kierunku obrotu

W `config.py`:

```python
ROTATE_UNIT = "deg"   # "deg" albo "rad": jednostka wartości publikowanej na /robot_bridge/rotate
ROTATE_STEP = 20.0    # wielkość obrotu w tej jednostce; dla "rad" ustaw 0.349066 (= 20°)
ROTATE_SIGN = +1      # +1: wartość dodatnia = obrót w lewo (CCW). -1, jeśli firmware kręci odwrotnie
MOVE_STEP_M = 0.15    # długość kroku do przodu [m]
```

Ustawienia można też podać bez edycji pliku: `BennyDecider(ROTATE_UNIT="rad", ROTATE_STEP=0.349066)`.
**Polityka była trenowana dla 0.15 m i 20°.** Zmiana *wielkości* kroku bez ponownego treningu zmienia zachowanie
robota (wolno zmieniać tylko jednostkę i znak, nie wartość fizyczną).

## 6. Szkic węzła rclpy

```python
import math, numpy as np, rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Float32
from diagnostic_msgs.msg import DiagnosticStatus
from benny_nav.deploy import BennyDecider

def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

class BennyNavNode(Node):
    def __init__(self):
        super().__init__("benny_nav")
        self.decider = BennyDecider()
        self.map = self.pose = self.goal = None
        self.vel = (0.0, 0.0)
        self.busy = False            # polecenie w trakcie wykonywania
        self.done_time = None        # kiedy skończył się ostatni ruch (czas ROS)
        self.steps = 0
        self.create_subscription(OccupancyGrid, "/map", self.on_map, 1)
        self.create_subscription(PoseStamped, "/robot_bridge/pose", self.on_pose, 10)
        self.create_subscription(TwistStamped, "/robot_bridge/velocity", self.on_vel, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 1)
        self.create_subscription(DiagnosticStatus, "/robot_bridge/result", self.on_result, 10)
        self.pub_move = self.create_publisher(Float32, "/robot_bridge/move", 1)
        self.pub_rot = self.create_publisher(Float32, "/robot_bridge/rotate", 1)

    def on_map(self, m):
        self.map = m
        self.try_decide()

    def on_pose(self, p):
        self.pose = (p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation))

    def on_vel(self, t):
        self.vel = (t.twist.linear.x, t.twist.angular.z)

    def on_goal(self, g):
        self.goal = (g.pose.position.x, g.pose.position.y)
        self.decider.reset()
        self.steps = 0
        self.done_time = self.get_clock().now()   # potrzebna mapa nowsza niż ta chwila
        self.try_decide()

    def on_result(self, r):
        self.busy = False
        if r.level != 0:                          # 2 = błąd -> stop
            self.get_logger().error(f"polecenie nieudane: {r.message}")
            self.goal = None
            return
        self.done_time = self.get_clock().now()   # czekamy na /map nowszą niż ta chwila

    def try_decide(self):
        if self.busy or self.goal is None or self.map is None or self.pose is None:
            return
        if Time.from_msg(self.map.header.stamp) <= self.done_time:
            return                                # mapa sprzed zakończenia ruchu
        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        map_info = (info.resolution, info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation))
        kind, value = self.decider.decide(grid, map_info, self.pose, self.vel, None, self.goal)
        if kind == "done" or self.steps >= 150:
            self.get_logger().info(f"koniec: {kind}")
            self.goal = None
            return
        self.steps += 1
        self.busy = True
        (self.pub_move if kind == "move" else self.pub_rot).publish(Float32(data=float(value)))

def main():
    rclpy.init()
    rclpy.spin(BennyNavNode())
```

Uwaga: porównanie `header.stamp` z `get_clock().now()` wymaga, by SLAM i węzeł korzystały z tego samego zegara
(oba czas systemowy albo oba `use_sim_time`).

## 7. Co dokładnie liczy moduł (dla ciekawych)

1. Mapa SLAM jest przepróbkowywana (najbliższy sąsiad) do siatki areny 44 × 24 komórek po 0.05 m (arena plus margines 0.1 m).
2. Komórki poza prostokątem areny dostają wartość 100 (wirtualna ściana).
3. **Wirtualny LiDAR**: 72 promienie co 5°, promień 0 = przód robota, kolejne **przeciwnie do ruchu wskazówek
   zegara (CCW)**; marsz po siatce co 2 cm do 2.5 m. Promień zatrzymuje komórka `>= 50`, a nieznana (-1) liczy
   się jako wolna. Odległość dzielona jest przez 2.5 m.
4. Cel: `(dystans / 2.5, sin ψ, cos ψ)`, gdzie ψ to kąt do celu względem przodu robota; do tego kurs robota
   w ramie areny `(sin, cos)`, prędkość `(v / 0.2, ω / 1.0)` oraz one-hot poprzedniej akcji (3).
5. Wektor 82 liczb trafia do sieci ONNX, która zwraca numer akcji: `0` MOVE, `1` ROTATE_L, `2` ROTATE_R.

Ten sam kod (w wersji torch) liczy obserwacje w symulacji. Test `tests/test_obs_equivalence.py` sprawdza, że obie
wersje dają identyczny wynik. Pełny opis kontraktu: `benny_nav/OBS_CONTRACT.md`.
