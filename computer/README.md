# computer/ — most Robot ↔ ROS 2

Pakiet ROS 2 `robot_bridge`: serwer TCP, do którego łączy się robot (ESP32), bufor komend ruchu,
wykrywanie awarii robota, publikacja danych z czujników i SLAM (`slam_toolbox`). Protokół: [PROTOCOL](PROTOCOL).

```
computer/                                (= pakiet ROS 2 robot_bridge)
├── communication/                       odbiór pakietów od robota: TCPserver + parsery lidaru, VELOCITY/ANGLE, RESPONSE/STATE/SETTING
├── include/robot_bridge/robot_link.hpp  wysyłanie komend, bufor, watchdog (bez ROS-a)
├── src/robot_link.cpp
├── src/robot_bridge_node.cpp            węzeł ROS 2
├── nav/benny_nav_node.py                nawigacja do celu modelem z Isaac Lab (../benny_nav/)
├── config/robot_bridge.yaml             parametry mostu (także TF i położenie lidaru)
├── config/benny_nav.yaml                parametry nawigacji (położenie areny, timeouty)
├── config/slam_toolbox.yaml             parametry slam_toolbox
├── config/robot_bridge.rviz             widok RViz2
├── Configurator/                        strona z ustawieniami robota (FastAPI, klient ROS mostu)
├── launch/robot_bridge.launch.xml       most + slam_toolbox (slam:=false wyłącza SLAM, nav:=true dodaje benny_nav)
└── maps/                                mapy zapisane przez save_map (tworzony przy starcie / zapisie)
```

Odbiór działa jak wcześniej: `TCPserver::receiveData()` czyta bajt typu i przekazuje resztę do odpowiedniego parsera.
Parsery odrzucają ramki lidaru z błędnym CRC i nieprawdopodobne pary VELOCITY/ANGLE, bo robot przesyła surowe
bajty z UART lidaru i ramki bywają ucięte.

## Jak działa

* Komendy (`move` [m], `rotate` [°], przeciwnie do ruchu wskazówek zegara, jak w ROS) wychodzą z mocą `power_mode` (duty x/255, min. 100) i dostają **id żądania** (1, 2, 3, …), trafiają do kolejki i są wysyłane do robota
  **pojedynczo**: następna wychodzi dopiero po pakiecie RESPONSE z id poprzedniej.
* RESPONSE `status = 0` → komenda wykonana, `1` → nieudana (reszta bufora jest wtedy odrzucana, bo kolejne ruchy
  zakładały wykonanie poprzedniego). Odpowiedź z nieznanym id (np. spóźniona) jest ignorowana.
* Stan robota (pakiet STATE): przy `PROCESSING`/`CALIBRATING` most czeka z wysłaniem, przy `FAILURE` bufor jest odrzucany.
  Przejście `PROCESSING → READY` bez RESPONSE oznacza zgubioną odpowiedź → komenda od razu nieudana.
* Brak odpowiedzi w czasie `max_move_time` / `max_rotation_time` (limity robota z `robot/main/Config.hpp`) `+ response_margin` → `UNRESPONSIVE`.
* Każda komenda kończy się wynikiem na `/robot_bridge/result` (także te odrzucone z bufora, z powodem `not sent: …`).
  Komenda, której most w ogóle nie przyjął (robot w `DEBUG`, pełny bufor, zła wartość, restart robota), dostaje
  wynik `ERROR` z id `0` i powodem `rejected: …`, więc klient czekający na wynik się nie zawiesza.
* `cancel`, `reboot`, `enter_debug` (serwisy `std_srvs/Trigger`) i `configure` (topic `diagnostic_msgs/KeyValue`, wartość jako surowe bity `0x...`)
  omijają bufor i idą do robota od razu. `cancel`/`reboot`/`enter_debug` czyszczą też bufor, a przerwany ruch
  kończy się wynikiem `cancelled` (to nie jest awaria).
* `enter_debug`: robot przechodzi w `DEBUG` i wysyła wszystkie ustawienia → `/robot_bridge/settings`
  (wartość `"2500 (0x451c4000)"`). W `DEBUG` ruch jest odrzucany, `configure` zapisuje ustawienie w pamięci robota,
  działa ono po restarcie. Z `DEBUG` wychodzi się tylko przez `reboot`; po restarcie most sam zamyka stare połączenie
  i czeka na ponowne (nie liczy się jako awaria).
* Strona z ustawieniami: [Configurator/](Configurator/) (`ros.cmd config`, http://localhost:8000) — wczytuje
  ustawienia, sprawdza wartości, wysyła zmienione i restartuje robota, wszystko przez most.
* Stan robota:

  | stan | znaczenie |
  |---|---|
  | `WAITING_FOR_ROBOT` | brak połączenia |
  | `IDLE` | połączony, dane płyną |
  | `EXECUTING` | robot wykonuje komendę |
  | `UNRESPONSIVE` | **robot się wywalił / zawiesił**: brak danych przez `idle_timeout` albo brak RESPONSE w czasie |

  Przy awarii bufor jest czyszczony. Po `drop_after` s połączenie jest zamykane i most czeka, aż robot połączy się ponownie.

## SLAM (slam_toolbox)

Launch uruchamia razem z mostem gotowy `slam_toolbox` w trybie *online async mapping*: launch
`online_async_launch.py` z pakietu slam_toolbox z parametrami z [config/slam_toolbox.yaml](config/slam_toolbox.yaml).

```
 /scan (LaserScan, frame laser) ───────────────┐
 TF odom → base_link   (most, z odometrii)     ├──► slam_toolbox ──► /map (OccupancyGrid), TF map → odom
 TF base_link → laser  (most, statyczny)       ┘
```

* Odometria zaczyna się w miejscu, w którym robot stoi przy pierwszym pakiecie ruchu po starcie mostu: `x = y = yaw = 0`.
  Rama `map` slam_toolbox to `odom` z chwili startu, więc oś +x mapy to kierunek, w który robot wtedy patrzył
  (a nie kierunek z chwili włączenia robota). Po restarcie robota pozycja i kąt są kontynuowane.
* Most publikuje TF `odom → base_link` z tej samej odometrii co `/odom` (slam_toolbox bierze odometrię z TF)
  oraz statyczny `base_link → laser` z parametrów `laser_x/y/z/yaw` w [config/robot_bridge.yaml](config/robot_bridge.yaml).
  **Ustaw `laser_yaw`**, jeśli 0° lidaru LD06 nie patrzy do przodu robota, inaczej mapa rozjeżdża się przy obrotach.
  `publish_tf: false` wyłącza oba TF (np. gdy publikuje je inny węzeł).
* slam_toolbox publikuje `/map`, `/map_metadata` i TF `map → odom`; pozycja robota na mapie to TF `map → base_link`.
* Robot jeździ krótkimi komendami, więc nowy skan trafia do mapy już po 0,1 m / 10° (`minimum_travel_distance/heading`),
  a mapa jest publikowana co 0,5 s (`map_update_interval`).
* `save_map NAZWA` zapisuje `maps/NAZWA.pgm + .yaml` (mapa w formacie nav2) i `maps/NAZWA.posegraph + .data`
  (graf slam_toolbox; żeby kontynuować mapowanie, ustaw `map_file_name` w `config/slam_toolbox.yaml`).

## Interfejs modelu Isaac Lab

| topic | typ | znaczenie |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | mapa prosto ze slam_toolbox (QoS reliable + transient local) |
| `/robot_bridge/pose` | `geometry_msgs/PoseStamped` | pozycja robota na mapie SLAM: ostatni TF `map → odom` (slam_toolbox) złożony z bieżącą odometrią, rama `map_frame_id`. Bez SLAM-u nie jest publikowana |
| `/robot_bridge/velocity` | `geometry_msgs/TwistStamped` | z filtru Kalmana robota: `twist.linear.x` = prędkość [m/s], ujemna = do tyłu; `twist.angular.z` = prędkość kątowa [rad/s], przeciwnie do wskazówek zegara. Rama `base_link` |
| `/robot_bridge/heading` | `geometry_msgs/QuaternionStamped` | kąt obrotu z filtru Kalmana robota jako obrót wokół Z w ramie `odom`: `yaw = 2·atan2(z, w)` [rad], przeciwnie do wskazówek zegara (jak w ROS), w zakresie −π..π |
| `/robot_bridge/move` | `std_msgs/Float32` | model → robot: jazda o [m] |
| `/robot_bridge/rotate` | `std_msgs/Float32` | model → robot: obrót o [°], dodatni przeciwnie do ruchu wskazówek zegara (jak `heading` i `pose`; most odwraca znak dla robota) |
| `/robot_bridge/result` | `diagnostic_msgs/DiagnosticStatus` | robot → model: ruch ukończony (`OK`) lub nieudany (`ERROR`), także odrzucony przez most (id `0`) |
| `/goal_pose` | `geometry_msgs/PoseStamped` | Ty → model: cel w ramie `map` (`ros.cmd goal x y` albo RViz „2D Goal Pose”) |

`velocity`, `heading` i `pose` przychodzą z każdym pakietem ruchu robota (ok. 20 Hz), z tym samym `header.stamp`:
czasem odebrania pakietu na komputerze (zegar ROS, jak w `/odom` i `/scan`). `heading` to kąt od startu mostu
(rama `odom`), a orientacja w `pose` to kąt na mapie, poprawiony przez SLAM.
Model powinien wysyłać następny ruch po wyniku poprzedniego na `~/result`, bo komendy w buforze wykonują się po kolei.

## Nawigacja do celu (benny_nav)

[nav/benny_nav_node.py](nav/benny_nav_node.py) to węzeł ROS dla modułu decyzyjnego zespołu Isaac Lab
(`benny_nav/deploy/` w katalogu głównym repozytorium, opis: `benny_nav/deploy/DEPLOY.md`). Uruchamia go
`ros.cmd nav` (launch `nav:=true`). Skrypty ustawiają `BENNY_NAV_ROOT` na katalog główny repozytorium, skąd węzeł
importuje moduł; potrzebuje `numpy` i `onnxruntime` (są w obrazie Dockera).

* Decyzja = obrót o dowolny kąt (±180°), a potem jazda o dowolną odległość (0–0,5 m). Węzeł wysyła `rotate`,
  po wyniku od razu `move`, a po jego wyniku czeka na `pose` i `/scan` nowsze niż ten wynik (skan najwyżej
  `scan_wait_timeout` = 0,5 s) i decyduje dalej. Na mapę nie czeka: bierze ostatnią `/map` i dorysowuje do niej
  punkty ostatniego skanu (TF `map → laser`), więc nowa przeszkoda jest widoczna od razu.
* Filtr bezpieczeństwa w module skraca jazdę, która za bardzo zbliżyłaby robota do przeszkody
  (w logu: `safety filter shortened the move ...`); 12 decyzji z rzędu bez jazdy kończy nawigację (`stuck`).
* Koniec: `DONE` (robot bliżej celu niż 0,15 m), `FAILED` (wynik `ERROR`, w tym `cancel`; brak wyniku przez
  `result_timeout`; robot poza areną; ponad `max_steps` kroków), `STOPPED` (serwis `/benny_nav/stop`).
  Stan na `/benny_nav/status` (`ros.cmd echo nav`).
* **Arena 2 × 2 m istnieje tylko w mapie.** Przy starcie (`ros.cmd nav`) robot musi stać na środku areny, przodem
  wzdłuż osi +x areny: wtedy środek areny to `(0, 0)` mapy, a arena to `x ∈ [-1, 1]`, `y ∈ [-1, 1]`.
  Inne ustawienie: `arena_center_x/y`, `arena_yaw_deg` w [config/benny_nav.yaml](config/benny_nav.yaml).
* Cel musi leżeć w arenie, najlepiej co najmniej 15 cm od krawędzi i od przeszkód; cel poza areną jest odrzucany.
* Przeszkody muszą być wyższe niż lidar (~10 cm), inaczej nie trafią do mapy. W trakcie jednego kroku robot nie
  reaguje na przeszkody; `ros.cmd cancel` zatrzymuje go od razu (i kończy nawigację).

## Wizualizacja (RViz2)

[config/robot_bridge.rviz](config/robot_bridge.rviz): widok z góry z mapą `/map`, skanem `/scan` (czerwone punkty),
strzałkami `/odom` i ramkami TF (`map`, `odom`, `base_link`, `laser`). Fixed frame to `map`.
Narzędzie **2D Goal Pose** na pasku: kliknięcie (i przeciągnięcie) na mapie wysyła cel na `/goal_pose` dla nawigacji
(`ros.cmd nav`); liczy się tylko punkt, kierunek jest ignorowany. Przy `ros.cmd nav` widać też arenę
(`/benny_nav/markers`): zielona ramka to granica areny, żółta to obszar, w którym warto klikać cel (15 cm od
krawędzi), a niebieski krąg to bieżący cel (promień 0,15 m, w którym cel uznaje się za osiągnięty).

* Windows: `computer\scripts\ros.cmd rviz` w drugim terminalu otwiera okno RViz2 z kontenera przez WSLg
  (Windows 11 + Docker Desktop na WSL2; renderowanie programowe, bez GPU).
* Linux: `./computer/scripts/ros.sh rviz` startuje most + SLAM + RViz2 razem, a `./computer/scripts/ros.sh view`
  otwiera samo RViz2 obok działającego węzła.
* Ręcznie: `ros2 launch robot_bridge robot_bridge.launch.xml rviz:=true`.

## Uruchomienie

Skrypt kompiluje pakiet (Ninja) i uruchamia serwer TCP, który czeka na robota.
Komendy wysyła się z drugiego terminala, tym samym skryptem.

**Windows** (potrzebny tylko Docker Desktop; za pierwszym razem pobiera ROS 2 Jazzy, ok. 1 GB, potem kompiluje tylko zmienione pliki):

```bat
computer\scripts\ros.cmd                # most + SLAM, czeka na robota
computer\scripts\ros.cmd nav            # to samo + nawigacja modelem

# w drugim terminalu:
computer\scripts\ros.cmd goal 0.6 0.2   # cel na mapie [m] dla nawigacji
computer\scripts\ros.cmd move 0.2       # ręcznie: jazda o 0,2 m
computer\scripts\ros.cmd rotate 90      # ręcznie: w lewo (przeciwnie do wskazówek zegara), -90 w prawo
computer\scripts\ros.cmd cancel         # zatrzymuje robota od razu, czyści bufor, kończy nawigację
computer\scripts\ros.cmd status         # albo: result
computer\scripts\ros.cmd echo pose      # jedna wiadomość: pose | velocity | heading | odom | scan | map | nav | /dowolny/temat
computer\scripts\ros.cmd save_map room  # mapa do computer\maps\room.*
computer\scripts\ros.cmd rviz           # okno RViz2
computer\scripts\ros.cmd config         # ustawienia robota (DEBUG, configure, reboot): http://localhost:8000
computer\scripts\ros.cmd shell          # albo: stop | rebuild
```

Obraz Dockera zawiera `slam_toolbox`, `nav2_map_server` i `rviz2`; po zmianie Dockerfile skrypt sam buduje nowy obraz.

**Linux** (ROS 2 Jazzy/Humble w `/opt/ros` oraz `sudo apt install ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-nav2-map-server ros-$ROS_DISTRO-rviz2`;
workspace w `~/robot_bridge_ws`, zmiana przez `ROBOT_BRIDGE_WS`):

```bash
chmod +x computer/scripts/ros.sh
./computer/scripts/ros.sh
./computer/scripts/ros.sh move 0.2       # w drugim terminalu
```

Przed startem skrypt sprawdza `robot/.env` (`SERVER_IP`, `SERVER_PORT`) i `robot/main/main.cpp` i ostrzega,
gdy robot się nie połączy, czyli gdy `wifiEnabled = false` albo komputer nie ma adresu IP, pod który łączy się robot.
`ros.sh config` na Linuksie potrzebuje `sudo apt install python3-fastapi python3-uvicorn`.