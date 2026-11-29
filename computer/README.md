# computer/ — most Robot ↔ ROS 2

Pakiet ROS 2 `robot_bridge`: serwer TCP, do którego łączy się robot (ESP32), bufor komend ruchu,
wykrywanie awarii robota i publikacja danych z czujników. Protokół: [PROTOCOL](PROTOCOL).

```
computer/                                (= pakiet ROS 2 robot_bridge)
├── communication/                       odbiór pakietów od robota: TCPserver + parsery lidaru, VELOCITY/ANGLE, RESPONSE/STATE/SETTING
├── include/robot_bridge/robot_link.hpp  wysyłanie komend, bufor, watchdog (bez ROS-a)
├── src/robot_link.cpp
├── src/robot_bridge_node.cpp            węzeł ROS 2
├── config/robot_bridge.yaml             parametry
├── Configurator/                        strona z ustawieniami robota (FastAPI, klient ROS mostu)
└── launch/robot_bridge.launch.xml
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
* `cancel`, `reboot`, `enter_debug` (serwisy `std_srvs/Trigger`) i `configure` (topic `diagnostic_msgs/KeyValue`)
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

## Uruchomienie

Skrypt kompiluje pakiet (Ninja) i uruchamia serwer TCP, który czeka na robota.
Komendy wysyła się z drugiego terminala, tym samym skryptem.

**Windows** (potrzebny tylko Docker Desktop; za pierwszym razem pobiera ROS 2 Jazzy, ok. 1 GB, potem kompiluje tylko zmienione pliki):

```bat
computer\scripts\ros.cmd
computer\scripts\ros.cmd move 0.2      # w drugim terminalu
computer\scripts\ros.cmd rotate 90
computer\scripts\ros.cmd status        # albo: result | odom | scan | clear | shell | stop | rebuild
computer\scripts\ros.cmd config        # strona z ustawieniami robota: http://localhost:8000
computer\scripts\ros.cmd cancel        # albo: reboot | debug | settings
```

**Linux** (ROS 2 Jazzy/Humble w `/opt/ros`; workspace w `~/robot_bridge_ws`, zmiana przez `ROBOT_BRIDGE_WS`):

```bash
chmod +x computer/scripts/ros.sh
./computer/scripts/ros.sh
./computer/scripts/ros.sh move 0.2       # w drugim terminalu
```

Przed startem skrypt sprawdza `robot/.env` (`SERVER_IP`, `SERVER_PORT`) i `robot/main/main.cpp` i ostrzega,
gdy robot się nie połączy, czyli gdy `wifiEnabled = false` albo komputer nie ma adresu IP, pod który łączy się robot.
`ros.sh config` na Linuksie potrzebuje `sudo apt install python3-fastapi python3-uvicorn`.