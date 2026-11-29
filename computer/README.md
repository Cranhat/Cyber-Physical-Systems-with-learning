# computer/ — most Robot ↔ ROS 2

Pakiet ROS 2 `robot_bridge`: serwer TCP, do którego łączy się robot (ESP32), bufor komend ruchu,
wykrywanie awarii robota, publikacja danych z czujników i SLAM (`slam_toolbox`). Protokół: [PROTOCOL](PROTOCOL).

```
computer/                                (= pakiet ROS 2 robot_bridge)
├── communication/                       odbiór pakietów od robota: TCPserver + parsery lidaru, VELOCITY/ANGLE, RESPONSE/STATE
├── include/robot_bridge/robot_link.hpp  wysyłanie komend, bufor, watchdog (bez ROS-a)
├── src/robot_link.cpp
├── src/robot_bridge_node.cpp            węzeł ROS 2
├── config/robot_bridge.yaml             parametry mostu (także TF i położenie lidaru)
├── config/slam_toolbox.yaml             parametry slam_toolbox
├── config/robot_bridge.rviz             widok RViz2
├── launch/robot_bridge.launch.xml       most + slam_toolbox (slam:=false wyłącza SLAM)
└── maps/                                mapy zapisane przez save_map (tworzony przy starcie / zapisie)
```

Odbiór działa jak wcześniej: `TCPserver::receiveData()` czyta bajt typu i przekazuje resztę do odpowiedniego parsera.
Parsery odrzucają ramki lidaru z błędnym CRC i nieprawdopodobne pary VELOCITY/ANGLE, bo robot przesyła surowe
bajty z UART lidaru i ramki bywają ucięte.

## Jak działa

* Komendy (`move` [m], `rotate` [°]) wychodzą z mocą `power_mode` (duty x/255, min. 100) i dostają **id żądania** (1, 2, 3, …), trafiają do kolejki i są wysyłane do robota
  **pojedynczo**: następna wychodzi dopiero po pakiecie RESPONSE z id poprzedniej.
* RESPONSE `status = 0` → komenda wykonana, `1` → nieudana (reszta bufora jest wtedy odrzucana, bo kolejne ruchy
  zakładały wykonanie poprzedniego). Odpowiedź z nieznanym id (np. spóźniona) jest ignorowana.
* Stan robota (pakiet STATE): przy `PROCESSING`/`CALIBRATING` most czeka z wysłaniem, przy `FAILURE` bufor jest odrzucany.
  Przejście `PROCESSING → READY` bez RESPONSE oznacza zgubioną odpowiedź → komenda od razu nieudana.
* Brak odpowiedzi w czasie `max_move_time` / `max_rotation_time` (limity robota z `robot/main/Config.hpp`) `+ response_margin` → `UNRESPONSIVE`.
* Każda komenda kończy się wynikiem na `/robot_bridge/result` (także te odrzucone z bufora, z powodem `not sent: …`).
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

* Most publikuje TF `odom → base_link` z tej samej odometrii co `/odom` (slam_toolbox bierze odometrię z TF)
  oraz statyczny `base_link → laser` z parametrów `laser_x/y/z/yaw` w [config/robot_bridge.yaml](config/robot_bridge.yaml).
  **Ustaw `laser_yaw`**, jeśli 0° lidaru LD06 nie patrzy do przodu robota, inaczej mapa rozjeżdża się przy obrotach.
  `publish_tf: false` wyłącza oba TF (np. gdy publikuje je inny węzeł).
* slam_toolbox publikuje `/map`, `/map_metadata` i TF `map → odom`; pozycja robota na mapie to TF `map → base_link`.
* Robot jeździ krótkimi komendami, więc nowy skan trafia do mapy już po 0,1 m / 10° (`minimum_travel_distance/heading`).
* `save_map NAZWA` zapisuje `maps/NAZWA.pgm + .yaml` (mapa w formacie nav2) i `maps/NAZWA.posegraph + .data`
  (graf slam_toolbox; żeby kontynuować mapowanie, ustaw `map_file_name` w `config/slam_toolbox.yaml`).

## Wizualizacja (RViz2)

[config/robot_bridge.rviz](config/robot_bridge.rviz): widok z góry z mapą `/map`, skanem `/scan` (czerwone punkty),
strzałkami `/odom` i ramkami TF (`map`, `odom`, `base_link`, `laser`). Fixed frame to `map`, a bez SLAM-u `odom`.

* Windows: `computer\scripts\ros.cmd rviz` w drugim terminalu otwiera okno RViz2 z kontenera przez WSLg
  (Windows 11 + Docker Desktop na WSL2; renderowanie programowe, bez GPU). Po starcie `bridge`: `ros.cmd rviz odom`.
* Linux: `./computer/scripts/ros.sh rviz` startuje most + SLAM + RViz2 razem, a `./computer/scripts/ros.sh view`
  otwiera samo RViz2 obok działającego węzła.
* Ręcznie: `ros2 launch robot_bridge robot_bridge.launch.xml rviz:=true`.

## Uruchomienie

Skrypt kompiluje pakiet (Ninja) i uruchamia serwer TCP, który czeka na robota.
Komendy wysyła się z drugiego terminala, tym samym skryptem.

**Windows** (potrzebny tylko Docker Desktop; za pierwszym razem pobiera ROS 2 Jazzy, ok. 1 GB, potem kompiluje tylko zmienione pliki):

```bat
computer\scripts\ros.cmd
computer\scripts\ros.cmd move 0.2      # w drugim terminalu
computer\scripts\ros.cmd rotate 90
computer\scripts\ros.cmd status        # albo: result | odom | scan | map | clear | shell | stop | rebuild
computer\scripts\ros.cmd save_map room  # mapa do computer\maps\room.*
computer\scripts\ros.cmd rviz           # okno RViz2
computer\scripts\ros.cmd bridge         # start bez SLAM-u
```

Obraz Dockera zawiera `slam_toolbox`, `nav2_map_server` i `rviz2`; po zmianie Dockerfile skrypt sam buduje nowy obraz.

**Linux** (ROS 2 Jazzy/Humble w `/opt/ros` oraz `sudo apt install ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-nav2-map-server ros-$ROS_DISTRO-rviz2`;
workspace w `~/robot_bridge_ws`, zmiana przez `ROBOT_BRIDGE_WS`):

```bash
chmod +x computer/scripts/ros.sh
./computer/scripts/ros.sh
./computer/scripts/ros.sh move 0.2       # w drugim terminalu
```

Przed startem skrypt sprawdza `robot/main/main.cpp` i ostrzega, gdy robot się nie połączy, czyli gdy
`wifiEnabled = false` albo komputer nie ma adresu IP, pod który łączy się robot.