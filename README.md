# LRS – Zadanie č.1 - Autonómne plánovanie a vykonávanie misie

Tento repozitár obsahuje implementáciu systému pre autonómne riadenie dronu v prostredí ROS 2. Cieľom zadania je:
- plánovanie trasy v mape,
- vykonávanie indoor misii,
- vykonávanie outdoor misii s GPS,
- vizualizáciu plánu a trajektórie.

Repozitár je rozdelený do dvoch hlavných modulov:
- `lrs_planning` – plánovanie a mapové operácie,
- `lrs_control` – správa misií, stavový automat, MAVROS integrácia, outdoor/internetčná logika.

### Zadania v repozitári

Obe zadania sú vo vetve `devel`, každé vo vlastnom workspace, a builduju sa oddelene:

| Zadanie | Priečinok | Balíky | Build |
|---|---|---|---|
| 1 – plánovanie a misie | `src/` | `lrs_planning`, `lrs_control` | [Build projektu](#build-projektu) |
| 2 – find-and-follow | `lrs_a2_ws/` | `lrs_bringup`, `lrs_vision`, `lrs_follow` | [Build projektu A2](#build-projektu-a2) |

Mená balíkov sa neopakujú a `lrs_a2_ws/` obsahuje súbor `COLCON_IGNORE`, takže build Zadania 1
do Zadania 2 nevojde a naopak. Zadanie 2 nepotrebuje nič zo Zadania 1.

---

## Obsah

- [Prehľad zadania](#prehľad-zadania)
- [Štruktúra repozitára](#struktúra-repozitára)
- [Architektúra systému](#architektúra-systému)
- [Build projektu](#build-projektu)
- [Stavový automat](#stavový-automat)

---

## Prehľad zadania

Zadanie je rozdelený na viacero úloh:

1. A1.1 – plánovanie trasy v mape
2. A1.2 – indoor misia a vykonávanie úloh v uzavretom prostredí
3. A1.3 – outdoor misia s GPS a automatizovaným leteckým správaním

---

## Štruktúra repozitára

```text
LRS_Maslen_Kormanikova/
├── README.md
├── .gitignore
├── docs/
├── src/
│   ├── lrs_planning/
│   │   ├── apps/
│   │   │   └── plan_cli.cpp
│   │   ├── config/
│   │   │   └── planning.yaml
│   │   ├── include/
│   │   │   └── lrs_planning/
│   │   ├── src/
│   │   │   ├── astar_planner.cpp
│   │   │   ├── inflation.cpp
│   │   │   ├── path_simplifier.cpp
│   │   │   ├── planning_algorithm.cpp
│   │   │   └── voxel_map.cpp
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   └── lrs_control/
│       ├── config/
│       │   ├── indoor.yaml
│       │   └── outdoor.yaml
│       ├── include/
│       │   └── lrs_control/
│       ├── missions/
│       │   ├── exam_example.csv
│       │   ├── mission_3_all.csv
│       │   └── test_open.csv
│       ├── rviz/
│       │   ├── lrs.rviz
│       │   └── outdoor.rviz
│       ├── scripts/
│       │   ├── plot_outdoor.py
│       │   └── record_outdoor.sh
│       ├── src/
│       │   ├── gps_info_node.cpp
│       │   ├── indoor_mission_node.cpp
│       │   ├── mavros_vehicle.cpp
│       │   ├── mission.cpp
│       │   ├── mission_executor.cpp
│       │   ├── outdoor_executor.cpp
│       │   ├── outdoor_mission_node.cpp
│       │   ├── plan_viz_node.cpp
│       │   └── viz.cpp
│       ├── test/
│       │   ├── geo_test.cpp
│       │   ├── mission_sim.cpp
│       │   ├── outdoor_sim.cpp
│       │   └── sim_vehicle.hpp
│       ├── CMakeLists.txt
│       └── package.xml
```

---

## Architektúra systému

```mermaid
flowchart TD
    A[plan_cli<br/>A1.1, bez ROS] --> B[MissionExecutor<br/>plán, let, úlohy]
    C[plan_viz<br/>A1.1, RViz] --> B
    D[indoor_mission<br/>A1.2, misia z CSV] --> B
    E[outdoor_mission<br/>A1.3, GPS misia] --> F[OutdoorExecutor<br/>stavový automat]
    G[gps_info<br/>A1.3, výpis GPS] --> H[Vehicle / MAVROS Vehicle]
    I[Planner<br/>A* planner] --> J[VoxelMap + inflácia + map]
    K[Mission CSV<br/>waypoints a úlohy] --> B

    B --> I
    F --> H
    H --> L[MAVROS / ArduPilot / SITL / Gazebo]
    J --> M[map.pcd + box / map]
    M --> I
```
---

## Build projektu

- v prvom rade si vytvoríme pracovný priestor a naklonujeme zadanie z vetvy `devel`

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
mkdir -p ~/lrs_ws/src
cd ~/lrs_ws/src
git clone -b devel https://github.com/D0mc1c1/LRS_Maslen_Kormanikova.git
cd ~/lrs_ws
```

- zbuildíme naklonované zadanie
  
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/lrs_ws
colcon build --symlink-install
source install/setup.bash
```

Zbuildujú sa len balíky Zadania 1 (`lrs_planning`, `lrs_control`). Workspace Zadania 2 (`lrs_a2_ws`)
colcon preskočí kvôli súboru `COLCON_IGNORE`.

- príkazy Zadania 1 nižšie používajú cesty `src/...` relatívne ku koreňu repozitára, preto ich spúšťame odtiaľ (v každom novom termináli):

```bash
source ~/lrs_ws/install/setup.bash
cd ~/lrs_ws/src/LRS_Maslen_Kormanikova
```

## A1.1 – plánovač
- spustíme plánovač a pracujeme s mapou v PCD formáte

```bash
MAP=~/LRS-URK/maps/FEI_LRS_PCD/map.pcd
ros2 run lrs_planning plan_cli $MAP 13 7 1 8.65 2.02 1 [radius=0.5]
```
- plánovanie celej misie z csv

```bash
MAP=~/LRS-URK/maps/FEI_LRS_PCD/map.pcd
ros2 run lrs_planning plan_cli $MAP --mission src/lrs_control/missions/exam_example.csv
```
- skontrola obsadenosti bodu

```bash
MAP=~/LRS-URK/maps/FEI_LRS_PCD/map.pcd
ros2 run lrs_planning plan_cli $MAP --query 5.945 6.818 2.45
```

## A1.2 – indoor misia

V `src/lrs_control/config/indoor.yaml` nastav `map_path`. Potom 3 terminály podľa LRS-URK README (Gazebo, SITL, MAVROS) a:

- Indoor časť rieši misie v uzavretom priestore, kde nie je potrebné používať GPS. Vytvára sa plán z mapy a následne sa vykonáva postupnosť úloh.
- 
```bash
ros2 run lrs_control indoor_mission --ros-args \
  --params-file src/lrs_control/config/indoor.yaml \
  -p mission_file:=src/lrs_control/missions/exam_example.csv
```

- `mission_file` – ľubovoľné CSV `x,y,z,precision,task` (map frame)
- `planner:=astar` (default) – A* z A1.1
- abort počas letu: `ros2 service call /indoor_mission/abort std_srvs/srv/Trigger`

### Offline test (bez ROS a simulátora)

```bash
SIM_MAP=$MAP ros2 run lrs_control mission_sim src/lrs_control/missions/exam_example.csv   # A* + stavovy automat
ros2 run lrs_control mission_sim src/lrs_control/missions/test_open.csv                   # priamky
```

## A1.3 – outdoor misia

Outdoor časť je zameraná na GPS navigáciu, prácu s lokálnym ENU súradnicovým systémom a správu letu dronu.

### Simulácia (outdoor svet)

```bash
cd ~/LRS-URK && scripts/run_gazebo.sh fei_lrs_outdoor.world                          # terminál 1
cd ~/LRS-URK && HOME_LOCATION=48.15144444,17.07375000,150,0 scripts/run_sitl.sh      # terminál 2
cd ~/LRS-URK && scripts/run_mavros.sh                                                # terminál 3
```

### Časť 1: GPS, home, kompas

```bash
ros2 run lrs_control geo_test      # prevod LLA <-> ENU a kompasu, bez ROS
ros2 run lrs_control gps_info      # 1 Hz: lat/lon/alt, ENU od home, local position, kurz
```


### Časť 2: vzlet, stabilné držanie, pristátie

Stavy: `WAIT_CONNECTION → WAIT_GPS → WAIT_ORIGIN → SET_MODE → ARM → TAKEOFF → HOLD → LAND → DONE`
(+ `ABORT`). Bez použiteľného GPS dron **nearmuje**. Ak pilot prepne mód z RC, program
prestane posielať setpointy a nič neprikazuje (nebojuje s pilotom).

```bash
ros2 run lrs_control outdoor_sim normal    # offline test, aj: nohome nogps rc abort
ros2 run lrs_control outdoor_mission --ros-args --params-file src/lrs_control/config/outdoor.yaml
ros2 service call /outdoor_mission/abort std_srvs/srv/Trigger    # núdzové pristátie
```

### Časť 3: štvorec s natáčaním na POI

Po vzlete sa dron natočí na POI, preletí na W1 a obletí štvorec W1→W2→W3→W4→W1 (S = 5 m,
stred = POI). Smer na POI sa počíta **každý tick** zo skutočnej polohy, len vodorovne
(yaw, nie gimbal). Úseky majú lichobežníkový profil rýchlosti; do setpointu ide aj rýchlosť
a rýchlosť otáčania ako feedforward. Na konci sa vráti nad miesto vzletu a pristane.

```bash
ros2 run lrs_control outdoor_sim normal    # aj: noff setpoint latlon nohome nogps geofence rc abort
ros2 run lrs_control outdoor_mission --ros-args --params-file src/lrs_control/config/outdoor.yaml
# POI cez lat/lon:  ... -p poi_lat:=48.1514867 -p poi_lon:=17.0737554
```

### Časť 4: osmička (časová trajektória)

Po štvorci presun do stredu nad POI (yaw sa cestou plynulo stočí na tangentu), potom
`x = A sin θ, y = A sin θ cos θ`, `θ = ω·(now − t_start)` – v každom ticku riadiaceho
timera (20 Hz) nový setpoint (poloha + rýchlosť + yaw = tangenta + yaw_rate). Yaw je
unwrapnutý. Rozbeh/dobeh fázy `fig8_ramp` odstráni skok rýchlosti na štarte.

```bash
ros2 run lrs_control outdoor_sim normal    # aj: noramp fast toofast noff abort ...
ros2 run lrs_control outdoor_mission --ros-args --params-file src/lrs_control/config/outdoor.yaml
# pomalšie:  ... -p fig8_omega:=0.15
```

### Časť 5: abort, zásah pilota, strata spojenia (indoor aj outdoor)

| Udalosť | Reakcia programu |
|---|---|
| `~/abort` alebo chyba misie (timeout, odchýlka) | prepne do `abort_mode` (outdoor LAND/RTL/BRAKE/LOITER, indoor vždy LAND); po potvrdení módu node skončí |
| pilot prepne mód z RC, disarm vo vzduchu | **prestane posielať setpointy, nič neprikazuje** (nebojuje s pilotom), node skončí |
| MAVROS spadne / FCU odpojené (`/mavros/state` > 3 s, poloha > 1 s) | to isté – prestane riadiť, ArduPilot drží pozíciu, ďalej pilot a failsafe |

```bash
ros2 service call /outdoor_mission/abort std_srvs/srv/Trigger
ros2 service call /indoor_mission/abort std_srvs/srv/Trigger
ros2 run lrs_control outdoor_sim rc          # aj: abort abortrtl linkloss
SIM_RC=30 ros2 run lrs_control mission_sim src/lrs_control/missions/test_open.csv   # aj SIM_ABORT, SIM_LINK
```

### Časť 6: rosbag a graf preletenej vs. prikázanej trasy

`outdoor_mission` publikuje fázu misie (`/lrs/outdoor/state`), POI, plánovanú trasu,
značky a preletenú trasu (`/lrs/outdoor/*`, frame `map` = MAVROS local ENU). Prikázaná
trajektória je `/mavros/setpoint_raw/local`, skutočná `/mavros/local_position/pose`.

```bash
# terminál 4: záznam (spustiť PRED misiou, Ctrl+C po pristátí)
ros2 run lrs_control record_outdoor.sh ~/lrs_bags/outdoor_run1
# terminál 5: misia
ros2 run lrs_control outdoor_mission --ros-args --params-file src/lrs_control/config/outdoor.yaml
# RViz (voliteľne)
rviz2 -d src/lrs_control/rviz/outdoor.rviz
# graf + súhrn (chyba na POI, odchýlka osmičky, yaw vs. tangenta, rozmery, geofence)
ros2 run lrs_control plot_outdoor.py ~/lrs_bags/outdoor_run1
# bez Gazeba: záznam z offline simulácie
SIM_CSV=/tmp/sim.csv ros2 run lrs_control outdoor_sim normal && ros2 run lrs_control plot_outdoor.py --csv /tmp/sim.csv
```

Výstup: `outdoor_xy.png` (pohľad zhora + detail osmičky), `outdoor_poi.png`,
`outdoor_fig8.png`, `outdoor_alt.png` v adresári bagu.

---

## Stavový automat

Stavový automat je srdcom vykonávania misie. V procese sa prechádza cez jednotlivé fázy, pričom systém kontroluje bezpečnostné podmienky, aborty, pilotov zásah a GPS/komunikáciu.


```mermaid
flowchart TB
    A([Štart]) --> B[WAIT_CONNECTION]
    B --> C[PLAN]
    C --> D[SET_MODE]
    D --> E[ARM]
    E --> F[TAKEOFF]
    F --> G[ARRIVE]
    G --> H[NAVIGATE]
    H --> I[ROTATE]
    I --> J[TASK_YAW]
    J --> K[NEXT_WAYPOINT]

    K -->|Ďalší bod| C
    K -->|Koniec misie| L[GROUND_WAIT]
    L --> M[LAND]
    M --> N([DONE])

    C -. Chyba / abort .-> X[ABORT]
    D -. Chyba / abort .-> X
    E -. Chyba / abort .-> X
    F -. Chyba / abort .-> X
    G -. Chyba / abort .-> X
    H -. Chyba / abort .-> X
    I -. Chyba / abort .-> X
    J -. Chyba / abort .-> X
    K -. Chyba / abort .-> X

    X --> M
```

---

# LRS – Zadanie č.2 - Find-and-follow (nájdi a sleduj rover)

Druhé zadanie rozširuje riadiaci uzol zo Zadania 1. Dva drony v Gazebe naraz hľadajú a potom sledujú každý svoj pohybujúci sa rover len pomocou spodnej kamery. Cieľom zadania je:
- spustiť a prepojiť dve vozidlá v ROS 2 (2× SITL, 2× MAVROS, kamery),
- nájsť vlastnú ArUco značku a ignorovať cudziu,
- prepočítať detekciu na polohu roveru vo svete,
- sledovať náhodne sa pohybujúci rover, po strate ho znova nájsť a nikdy nepristáť.

Zadanie 2 má vlastný workspace `lrs_a2_ws`, oddelený od Zadania 1, s tromi balíkmi:
- `lrs_bringup` – spúšťanie oboch dronov, launch misie, kontrolné a testovacie skripty,
- `lrs_vision` – ArUco detektor a výpočet polohy značky vo svete,
- `lrs_follow` – stavový automat misie `follow_mission` (hľadanie, sledovanie, abort). Vychádza z `lrs_control` zo Zadania 1, ale má vlastné meno, aby sa balíky oboch zadaní nebili.

Podrobná dokumentácia: [`docs/zadanie2/zadanie2.pdf`](docs/zadanie2/zadanie2.pdf).

---

## Obsah

- [Prehľad zadania 2](#prehľad-zadania-2)
- [Štruktúra workspace](#štruktúra-workspace)
- [Architektúra systému A2](#architektúra-systému-a2)
- [Build projektu A2](#build-projektu-a2)
- [Spustenie simulácie](#spustenie-simulácie)
- [Stavový automat A2](#stavový-automat-a2)

---

## Prehľad zadania 2

Zadanie je rozdelené na štyri časti, ktoré na seba nadväzujú:

1.  dve vozidlá prepojené do ROS 2
2.  hľadanie a identifikácia vlastnej značky
3.  prepočet detekcie na polohu vo svete
4.  sledovanie roveru a cyklus strata/nájdenie

Prácu sme rozdelili podľa vrstiev systému: **spúšťanie a videnie** (`lrs_bringup`, `lrs_vision`) a **riadenie** (`lrs_follow`). Obe vrstvy spája jediné rozhranie, téma `/drone_N/target/pose`.

---

## Štruktúra workspace

```text
LRS_Maslen_Kormanikova/
├── README.md
├── docs/
│   └── zadanie2/
│       ├── zadanie2.tex
│       └── zadanie2.pdf
├── src/                       (Zadanie 1)
└── lrs_a2_ws/                 (Zadanie 2)
    ├── COLCON_IGNORE          (build Zadania 1 sem nevojde)
    ├── README.md
    └── src/
        ├── lrs_bringup/
        │   ├── config/
        │   │   ├── bridge.yaml
        │   │   └── bridge_truth.yaml
        │   ├── launch/
        │   │   ├── bringup.launch.py
        │   │   └── follow.launch.py
        │   ├── scripts/
        │   │   ├── sitl_2x.sh
        │   │   ├── check_bringup.sh
        │   │   ├── verify_pose.py
        │   │   ├── run_follow_test.sh
        │   │   ├── analyze_follow_log.py
        │   │   └── record.sh
        │   ├── CMakeLists.txt
        │   └── package.xml
        │
        ├── lrs_vision/
        │   ├── config/
        │   │   └── vision.yaml
        │   ├── include/
        │   │   └── lrs_vision/
        │   │       └── marker_pose.hpp
        │   ├── src/
        │   │   └── aruco_detector_node.cpp
        │   ├── test/
        │   │   └── marker_pose_test.cpp
        │   ├── CMakeLists.txt
        │   └── package.xml
        │
        └── lrs_follow/
            ├── config/
            │   └── follow.yaml
            ├── include/
            │   └── lrs_follow/
            │       ├── follow_executor.hpp
            │       ├── search_pattern.hpp
            │       ├── target_tracker.hpp
            │       ├── mavros_vehicle.hpp
            │       └── vehicle.hpp, geometry.hpp, geo.hpp, trajectory.hpp
            ├── src/
            │   ├── follow_mission_node.cpp
            │   ├── follow_executor.cpp
            │   ├── fake_target_node.cpp
            │   └── mavros_vehicle.cpp
            ├── test/
            │   ├── follow_sim.cpp
            │   └── sim_vehicle.hpp
            ├── CMakeLists.txt
            └── package.xml
```

---

## Architektúra systému A2

Tok dát pre jeden dron (`drone_N`), druhý je identický:

```mermaid
flowchart LR
    GZ["Gazebo<br/>fyzika, kamera"] -->|obraz| BR["ros_gz_bridge"]
    BR -->|"image_raw, camera_info"| DET["aruco_detector<br/>vnímanie"]
    GZ -->|"FDM 9002 / 9012"| SITL["ArduPilot SITL"]
    SITL -->|"MAVLink 14550 / 14560"| MAV["MAVROS<br/>/drone_N/mavros"]
    MAV -->|poloha drona| DET
    DET -->|"/drone_N/target/pose"| FM["follow_mission<br/>rozhodovanie + riadenie"]
    MAV -->|stav, poloha| FM
    FM -->|setpointy, služby| MAV
```

| Téma / služba (namespace `/drone_N`) | Typ | Význam |
|---|---|---|
| `target/pose` | `geometry_msgs/PoseStamped` | poloha vlastného roveru (len pri detekcii vlastnej značky) |
| `follow_mission/state` | `std_msgs/String` | aktuálny stav automatu |
| `follow_mission/abort` | `std_srvs/Trigger` | abort → LOITER (nikdy LAND) |
| `aruco_detector/debug` | `sensor_msgs/Image` | ladiaci obraz (`debug:=true`) |

---

## Build projektu A2

- naklonujeme repozitár z vetvy `devel` do domovského priečinka (aj keď už je naklonovaný v `~/lrs_ws/src` kvôli Zadaniu 1; sú to dva nezávislé priečinky)

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~
git clone -b devel https://github.com/D0mc1c1/LRS_Maslen_Kormanikova.git
```

- zbuildíme **len** workspace Zadania 2, `--base-paths src` je povinné (kvôli `COLCON_IGNORE` by samotné `colcon build` nenašlo nič)

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/LRS_Maslen_Kormanikova/lrs_a2_ws
colcon build --symlink-install --base-paths src
source install/setup.bash
```

- v každom novom termináli pre Zadanie 2 urobíme `source ~/LRS_Maslen_Kormanikova/lrs_a2_ws/install/setup.bash` (Zadanie 1 netreba sourcovať; ak je sourcované, nevadí, mená balíkov sa nebijú)

Potrebné: ROS 2 Jazzy, MAVROS, `ros_gz_bridge`, `cv_bridge`, OpenCV s ArUco, `tmux`, ArduPilot v `~/ardupilot` a repozitár predmetu [LRS-URK](https://github.com/KocurMaros/LRS-URK) v `~/LRS-URK`.

---

## Spustenie simulácie

Každý krok vo vlastnom termináli:

```bash
cd ~/LRS-URK && scripts/run_gazebo.sh fei_lrs_precision_landing.world   # terminál 1
ros2 run lrs_bringup sitl_2x.sh --no-build                                # terminál 2
ros2 launch lrs_bringup bringup.launch.py truth:=true                     # terminál 3
```

- konzoly SITL: `tmux attach -t sitl2x` (prepínanie `Ctrl+b 0` / `Ctrl+b 1`, odpojenie `Ctrl+b d`)
- podľa verzie MAVROS: ak `check_bringup.sh` hlási témy `/drone_N/mavros/mavros/...`, spusti bring-up s `mavros_ns:=drone` (natrvalo `export LRS_MAVROS_NS=drone`)

## 1 – dve vozidlá v ROS 2

- `sitl_2x.sh` zbuilduje ArduCopter raz a spustí dva SITL (`--instance 0/1`, `--sysid 1/2`, streamrate 20 Hz)
- `bringup.launch.py` spustí dva MAVROS a bridge `image_raw` + `camera_info` oboch kamier
- kontrola: každá téma má skutočného publishera, MAVROS je pripojený, poloha aspoň 3 Hz

```bash
ros2 run lrs_bringup check_bringup.sh       # -> "Vsetko PASS (2 dron/y)"
```

## 2 – hľadanie a identifikácia značky

Dron vzlietne (drone_1 10 m, drone_2 12 m) a letí po rozširujúcom sa štvorci s rozostupom podľa záberu kamery. Detektor publikuje len značku s `id == SYSID_THISMAV`, cudziu ignoruje. Sledovanie začne po 3 detekciách za 1 s.

```bash
ros2 launch lrs_bringup follow.launch.py slow:=true debug:=true          # oba drony
ros2 run rqt_image_view rqt_image_view /drone_1/aruco_detector/debug      # ladiaci obraz
```

- `drones:=1` – len jeden dron, `fake:=true` – falošný rover namiesto detektora
- `slow:=true` – dlhšie timeouty pre pomalú simuláciu
- v logu: `SEARCH -> TRACK (ciel potvrdeny …)`, `ignorujem cudziu znacku id 2 (moja je 1)`

## 3 – poloha roveru vo svete

Rohy značky → `solvePnP` (`SOLVEPNP_IPPE_SQUARE`, intrinziky z `camera_info`, strana čierneho štvorca 0.638 m) → telo drona (kamera 3 cm pod telom, pitch 90°) → lokálne ENU (poloha a natočenie z MAVROS).

```bash
ros2 run lrs_vision marker_pose_test                              # offline test výpočtu
ros2 run lrs_bringup verify_pose.py 1 --csv ~/verify_d1.csv        # spustiť, kým dron stojí
ros2 launch lrs_bringup follow.launch.py drones:=1 slow:=true      # Ctrl+C vo verify = súhrn
```

- `verify_pose.py` porovná odhad so skutočnou polohou roveru z Gazeba (len na overenie, misia ju nepoužíva) a vypíše medián chyby, stály posun a pomer vzdialeností

## 4 – sledovanie a cyklus strata/nájdenie

Alfa-beta filter odhaduje polohu a rýchlosť roveru, dron sa drží 6 m nad ním. Po `lost_timeout` bez detekcie začne nové hľadanie od aktuálnej polohy. Misia nikdy nepristáva.

```bash
~/LRS-URK/scripts/randomize_rovers.py --seed 42                           # náhodný pohyb roverov
ros2 service call /drone_1/follow_mission/abort std_srvs/srv/Trigger      # abort -> LOITER
ros2 run lrs_bringup run_follow_test.sh --slow 42 7 123                   # automatický test so seedmi
ros2 run lrs_follow follow_sim gazebo                                     # offline test automatu
```

- `run_follow_test.sh`: rosbag, randomizér, misia 300 s, pristátie po skončení misie a vyhodnotenie (`TRACK`, strata → nájdenie, ABORT), výsledky v `~/lrs_tests/seed<N>_<čas>/`
- v logu: `TRACK -> SEARCH (ciel strateny …)`, `… znova najdeny po … s`

| Udalosť | Reakcia programu |
|---|---|
| `~/abort` (z ľubovoľného stavu) | prepne do `abort_mode` (LOITER), ďalej riadi ArduPilot |
| chyba pri štarte (dron už armnutý, GUIDED/arm zlyhá, vzlet nedosiahne výšku) | ABORT, prestane riadiť |
| strata cieľa dlhšie ako `lost_timeout` | nové hľadanie od aktuálnej polohy vo výške hľadania |
| detekcia s NaN | zahodí sa (detektor aj `follow_mission`), filter sa nepokazí |
| pilot prepne mód, MAVROS spadne | prestane posielať setpointy, nebojuje s pilotom |

---

## Stavový automat A2

Do `ABORT` sa dá prejsť z **každého stavu**. Služba `~/abort` prepne dron do `abort_mode` (LOITER), pri chybe, strate spojenia alebo zásahu pilota program len prestane posielať príkazy a nebojuje s pilotom.

```mermaid
flowchart TB
    A([Štart]) --> B[WAIT_CONNECTION]
    B --> C[SET_MODE]
    C --> D[ARM]
    D --> E[TAKEOFF]
    E --> F[SEARCH]
    F -->|3 detekcie za 1 s| G[TRACK]
    G -->|lost_timeout bez detekcie| F

    B -. abort / dron už armnutý .-> X[ABORT]
    C -. abort / GUIDED zlyhal / strata spojenia .-> X
    D -. abort / arm zlyhal / strata spojenia .-> X
    E -. abort / výška nedosiahnutá / pilot / strata spojenia .-> X
    F -. abort / pilot / strata spojenia .-> X
    G -. abort / pilot / strata spojenia .-> X

    X -->|služba ~/abort| L([LOITER, ďalej riadi ArduPilot])
    X -->|chyba, pilot, strata spojenia| N([prestane riadiť, nič neprikazuje])
```

| Stav | Čo spôsobí ABORT |
|---|---|
| WAIT_CONNECTION | dron je už armnutý pred štartom, `~/abort` |
| SET_MODE | GUIDED sa nepodarí nastaviť, strata spojenia, `~/abort` |
| ARM | arm sa nepodarí (prearm checky), strata spojenia, `~/abort` |
| TAKEOFF | vzlet nedosiahne výšku včas, pilot zmení režim, strata spojenia, `~/abort` |
| SEARCH, TRACK | pilot prevezme riadenie, strata spojenia, `~/abort` |
