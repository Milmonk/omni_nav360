# omni_nav360 – 360° vizuálna navigácia pomocou kamery

**ROS 2 Jazzy · Gazebo Harmonic · Python (rclpy, OpenCV, NumPy, SciPy)** · Autori: Martin Duračka, Tibor Horcsin

> **Zadanie 4 – 360° vizuálna navigácia pomocou kamery.**
> Robot využíva 360° kameru na detekciu prekážok vo všetkých smeroch a bezpečné plánovanie
> pohybu bez nutnosti otáčania sa za senzorom. Cieľom je bezkolízny prejazd cez priestor
> s náhodne umiestnenými prekážkami zo štartu do cieľa.

![RViz počas jazdy](docs/images/rviz.png)

*RViz počas jazdy: mapa postavená iba z kamery, plán A\* (zelená), prejdená dráha (modrá). Dole panoráma
360° so segmentáciou podlahy a pohľad zhora.*

**Video:** [`docs/video/omni_nav360_video.mp4`](docs/video/omni_nav360_video.mp4) (1:25 min, tri jazdy za sebou) ·
**PDF:** [`README.pdf`](README.pdf) · **Prezentácia:** [`obhajoba/`](obhajoba/)

## 1. Čo riešenie robí

| Požiadavka zadania | Ako je splnená |
|---|---|
| **360° kamera** | 4 kamery so spoločným optickým stredom na stožiari (0,75 m). Uzol `panorama_stitcher` ich skladá do panorámy 360° (1440 × 360 px), rovnako ako reálne 360° kamery. |
| **Prekážky vo všetkých smeroch** | Uzol `obstacle_detector` rozpozná v panoráme podlahu a v každom z 360 smerov vypočíta vzdialenosť k päte prekážky. Iba z farebného obrazu, bez lidaru a bez hĺbkového senzora. |
| **Bezpečné plánovanie pohybu** | Mapa obsadenosti z kamery, plánovač A\* s nafúknutými prekážkami a priebežným preplánovaním, 360° bezpečnostný filter v regulátore. |
| **Bez otáčania sa za senzorom** | Holonómny robot (3 omni kolesá) ide dopredu, bokom aj dozadu bez otočenia. Zmena natočenia je **0,0°** vo všetkých jazdách. |
| **Náhodné prekážky, bezkolízny prejazd** | Izba 18 × 11 m, v každej jazde nové náhodné rozloženie **34 kusov nábytku** (alebo 44 blokov). Nezávislý rozhodca nameral **40 / 40 úspešných jázd, 0 kolízií**. |

Navigácia nepozná mapu ani polohu prekážok, jediný senzor na ich detekciu je kamera. Poloha robota sa berie
z odometrie simulátora (lokalizácia nie je predmetom zadania).

## 2. Inštalácia a spustenie

### 2.1 Závislosti (Ubuntu 24.04 / Linux Mint 22, ROS 2 Jazzy)

ROS 2 Jazzy musí byť nainštalovaný podľa [oficiálneho návodu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
(pridaný apt repozitár ROS 2). Potom:

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz ros-jazzy-xacro \
                 ros-jazzy-cv-bridge ros-jazzy-message-filters python3-venv
```

Gazebo Harmonic sa nainštaluje spolu s `ros-jazzy-ros-gz`. Balík `ros-dev-tools` obsahuje `colcon`.
Python knižnice uzlov (OpenCV, SciPy) sa inštalujú do virtuálneho prostredia **venv** zo súboru
[`requirements.txt`](requirements.txt).

### 2.2 Stiahnutie a zostavenie

Repozitár: **https://github.com/Milmonk/omni_nav360**

```bash
mkdir -p ~/omni_nav_ws/src
cd ~/omni_nav_ws/src
git clone https://github.com/Milmonk/omni_nav360.git omni_nav360
```

Namiesto `git clone` sa dá na GitHube stiahnuť ZIP (*Code → Download ZIP*), rozbaliť ho do
`~/omni_nav_ws/src/` a rozbalený priečinok (napr. `omni_nav360-main`) premenovať na `omni_nav360`.

```bash
cd ~/omni_nav_ws
python3 -m venv --system-site-packages venv      # venv vidí aj knižnice ROS 2
touch venv/COLCON_IGNORE                         # colcon priečinok venv nezostavuje
source venv/bin/activate
pip install -r src/omni_nav360/requirements.txt  # NumPy 1.x, OpenCV, SciPy
source /opt/ros/jazzy/setup.bash
python3 -m colcon build --symlink-install
source install/setup.bash
```

Zostavenie cez **`python3 -m colcon build`** (nie iba `colcon build`) zapíše do spúšťacích skriptov uzlov
Python z venv, takže uzly používajú knižnice z venv. NumPy musí zostať vo verzii 1.x, lebo ROS 2 Jazzy
(`cv_bridge`) je skompilovaný pre NumPy 1.26, preto treba inštalovať knižnice z `requirements.txt`.
V každom novom termináli treba zopakovať `source ~/omni_nav_ws/venv/bin/activate`,
`source /opt/ros/jazzy/setup.bash` a `source ~/omni_nav_ws/install/setup.bash`.

### 2.3 Spustenie

```bash
ros2 launch omni_nav360 bringup.launch.py
```

Otvorí sa **Gazebo** (svet: izba, robot, zelená vlajka = štart, červená = cieľ) a **RViz** (čo robot vidí
a plánuje). Robot vyrazí sám asi 3 s po štarte a prejde **3 jazdy** za sebou, jedna trvá asi 45 s. Po každej
jazde sa nábytok náhodne preskupí, robot sa vráti na štart s novým natočením a ide znova. Rozhodca
(`mission_supervisor`) vypíše po každej jazde do terminálu výsledok a na konci súhrn. Ukončenie: **Ctrl+C**.

```bash
ros2 launch omni_nav360 bringup.launch.py seed:=42 runs:=10           # iné rozloženia, 10 jázd
ros2 launch omni_nav360 bringup.launch.py scene:=blocks               # farebné bloky namiesto nábytku
ros2 launch omni_nav360 bringup.launch.py start_yaw:=3.14159 runs:=1  # robot štartuje chrbtom k cieľu
ros2 launch omni_nav360 bringup.launch.py headless:=true rviz:=false auto_exit:=true   # bez okien
```

Ďalšie argumenty: `obstacles` (počet kusov, predvolene 34 / 44), `start_x`, `start_y`, `goal_x`, `goal_y`
(predvolene −7,8; −4,2 → 7,8; 4,2), `arena_length`, `arena_width` (18 × 11 m). V RViz sa dá nástrojom
**2D Goal Pose** kliknúť nový cieľ.

### 2.4 Výsledky, hromadné overenie a testy

Po každej jazde sa do `~/.ros/omni_nav360/results/` uloží JSON so všetkými meraniami a obrázok jazdy,
po poslednej jazde aj `session_summary.json`.

```bash
ros2 run omni_nav360 run_trials --runs 20                  # 20 jázd bez okien + summary.md / summary.csv
ros2 run omni_nav360 run_trials --runs 20 --scene blocks
python3 -m colcon test --packages-select omni_nav360 && colcon test-result --verbose  # 68 testov + štýl
```

## 3. Architektúra

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic"]
        WORLD["náhodný svet<br/>(world_gen.py)"]
        ROBOT["holonómny robot<br/>VelocityControl + OdometryPublisher"]
        CAMS["360° kamera<br/>4 × 110°, 15 Hz"]
    end
    CAMS -- "4 × Image + CameraInfo" --> STITCH["panorama_stitcher"]
    STITCH -- "/omni_camera/image_raw<br/>equirectangular 1440×360" --> DET["obstacle_detector<br/>(visual sonar)"]
    DET -- "/omni_camera/scan<br/>LaserScan 360°" --> MAP["occupancy_mapper<br/>(log-odds)"]
    DET -- "/omni_camera/scan" --> CTRL["holonomic_controller<br/>(pure pursuit + 360° safety)"]
    MAP -- "/map" --> PLAN["global_planner<br/>(A*, replanning)"]
    PLAN -- "/nav360/plan" --> CTRL
    CTRL -- "/cmd_vel (vx, vy)" --> ROBOT
    ROBOT -- "/tf, /odom" --> MAP & PLAN & CTRL
    ROBOT -- "/odom (skutočná poloha)" --> SUP["mission_supervisor<br/>(rozhodca + režisér jázd)"]
    WORLD -. "skutočná geometria" .-> SUP
    SUP -. "/nav360/reset, /goal_pose" .-> PLAN
    SUP -. "presun nábytku a robota" .-> GZ
```

| Uzol | Úloha |
|---|---|
| `panorama_stitcher` | z 4 obrázkov kamier (kalibrácia z `CameraInfo` a TF) skladá panorámu 360° |
| `obstacle_detector` | rozpozná podlahu, vypočíta 360 vzdialeností (`/omni_camera/scan`, typ `LaserScan`) |
| `occupancy_mapper` | log-odds mapa obsadenosti `/map` |
| `global_planner` | A\* na nafúknutej mape, preplánovanie, stav misie |
| `holonomic_controller` | sledovanie trasy a 360° bezpečnostný filter, výstup `/cmd_vel` |
| `mission_supervisor` | nezávislý rozhodca a režisér viacerých jázd |

Algoritmy sú v `omni_nav360/core/` bez závislosti na ROS (dajú sa samostatne testovať), ROS uzly
v `omni_nav360/nodes/` sú iba tenká vrstva nad nimi. Parametre všetkých uzlov sú v `config/nav360.yaml`,
model robota v `urdf/omni_robot.urdf.xacro`.

## 4. Robot a 360° kamera

Okrúhly robot s priemerom 44 cm a tromi omni kolesami pootočenými o 120° (holonómny podvozok, pohyb
modeluje systém `VelocityControl` v Gazebe). Na stožiari vo výške 0,75 m sú 4 kamery (dopredu, vľavo,
dozadu, vpravo) so spoločným optickým stredom, každá 110° × 110°, 480 × 480 px, 15 Hz, sklon 25° nadol.
Gazebo nemá senzor s panoramatickým výstupom, preto sa obraz skladá softvérovo, rovnako ako pri reálnych
360° kamerách s viacerými šošovkami. Panoráma pokrýva celý kruh bez dier, slepá zóna okolo robota má
polomer 0,33 m (vlastné telo robota má polomer 0,22 m).

![Panoráma so segmentáciou](docs/images/panorama_overlay.png)

*Panoráma 360° z kamery robota. Červená = nie je podlaha, farebné body = päty prekážok (zelená ďaleko,
červená blízko), biela čiara = horizont.*

## 5. Algoritmy

1. **Skladanie panorámy** (`core/panorama.py`). Pre každý pixel panorámy sa vypočíta smer lúča a kamera,
   ktorá ho vidí najbližšie k optickej osi. Mapovacia tabuľka sa vypočíta raz, každý snímok je potom
   jedno `cv2.remap` (asi 3,5 ms).
2. **Detekcia prekážok – „visual sonar“** (`core/floor_vision.py`). Podlaha je rovná a kamera je vo
   výške `h`, takže pixel pod horizontom v uhle `α` vidí podlahu vo vzdialenosti **`d = h / tan α`**.
   Podlaha sa rozpozná podľa farby v priestore CIE-Lab (model sa učí z okolia robota). V každom stĺpci
   panorámy sa hľadá zdola prvý úsek, ktorý nie je podlaha: to je päta prekážky a jej riadok dáva
   vzdialenosť. Výsledok je 360° scan s dosahom 6 m.
3. **Mapa** (`core/occupancy.py`). Log-odds mriežka 21 × 14 m s bunkou 5 cm. Lúče scanu uvoľňujú bunky,
   cez ktoré prechádzajú, a obsadzujú bunky, kde končia. Zapisuje sa iba do 4,5 m (bližšie je kamera presnejšia).
4. **Plánovanie** (`core/planning.py`). A\* na mriežke 10 cm. Prekážky sú nafúknuté o polomer robota:
   bližšie než 4 cm k telu robota je zakázané, pásmo do 12 cm má vysokú cenu (iba úzke priechody), ďalej
   cena klesá so vzdialenosťou, takže trasa vedie stredom voľného priestoru. Neznámy priestor je povolený.
   Preplánuje sa každú sekundu a hneď, keď nová prekážka zablokuje trasu.
5. **Riadenie** (`core/holonomic.py`). Pure pursuit (bod 0,6 m pred robotom) priamo vo vektore rýchlosti
   `(vx, vy)`, natočenie sa nemení. 360° bezpečnostný filter funguje v ľubovoľnom smere pohybu:
   odpudzovanie od blízkych prekážok, brzdenie tak, aby robot vždy stihol zastaviť, a zákaz pohybu
   k prekážke bližšej než 10 cm. Ak je scan z kamery starší než 0,6 s, robot zastaví.
6. **Náhodný svet** (`core/scenes.py`, `core/world_gen.py`). Izba 18 × 11 m, štart (−7,8; −4,2), cieľ
   (7,8; 4,2). Zo zásoby 42 kusov nábytku (pohovky, kreslá, šatník, klavír, písací stôl, akvárium, knižnice,
   rastliny, lampy…) sa náhodne vyberie a rozmiestni 34, pri blokoch 44 z 54. Asi 45 % kusov sa položí
   blízko priamky štart→cieľ. Rozloženie sa prijme, iba ak priamku blokujú aspoň 2 kusy a A\* na skutočnej
   mape nájde cestu s odstupom aspoň 15 cm, takže neúspech je vždy chyba navigácie. Nábytok nemá previsy
   pod výškou kamery (kamera meria vzdialenosť k päte prekážky), toto pravidlo stráži test.
7. **Rozhodca** (`core/evaluation.py`, `mission_supervisor`). Pozná skutočné pôdorysy prekážok a skutočnú
   polohu robota, navigácia jeho údaje nedostane. Meria kolízie, skutočný odstup, čas, dráhu, chybu zastavenia,
   zmenu natočenia a raz za sekundu porovná scan z kamery so skutočnými vzdialenosťami. Medzi jazdami
   preskupí nábytok v bežiacej simulácii a vráti robota na štart.

## 6. Výsledky

`ros2 run omni_nav360 run_trials --runs 20` (izba) a `--scene blocks` (bloky), seedy 1 – 20, v každej
jazde nové rozloženie a náhodné natočenie robota na štarte, maximálna rýchlosť 0,5 m/s:

| Metrika | Izba (20 jázd, 34 kusov nábytku) | Bloky (20 jázd, 44 blokov) |
|---|---|---|
| **úspešné jazdy** (cieľ bez kolízie) | **20 / 20** | **20 / 20** |
| **kolízie** | **0** | **0** |
| najmenší skutočný odstup od prekážky (priemer minim jázd) | 16,2 cm (26,3 cm) | 8,5 cm (22,0 cm) |
| čas jazdy: priemer (najmenej – najviac) | 44,7 s (40,5 – 50,1 s) | 45,3 s (40,9 – 55,5 s) |
| prejdená dráha / najkratšia možná cesta | 21,4 m / 18,2 m | 21,5 m / 18,2 m |
| efektivita dráhy | 0,85 | 0,85 |
| chyba zastavenia v cieli: priemer (najviac) | 4,0 cm (4,8 cm) | 3,8 cm (4,9 cm) |
| **celková zmena natočenia robota** | **0,0° v každej jazde** | **0,0° v každej jazde** |
| chyba vízie: priemer / 95 % kvantil | 1,7 cm / 7,0 cm | 2,4 cm / 9,4 cm |
| chyba vízie podľa vzdialenosti 0–2 / 2–4 / 4–6 m | 0,5 / 1,9 / 5,0 cm | 0,7 / 2,7 / 7,1 cm |
| detekcia prekážok do 5,5 m / falošné detekcie | 99,99 % / 0,1 % | 100,00 % / 0,1 % |
| počet porovnaní vízie so skutočnosťou | 268 708 | 276 283 |

Najmenší odstup 8,5 cm nastal v jedinej jazde s blokmi (seed 10) v úzkej medzere medzi valcom a kvádrom.
V hustej aréne sú medzery medzi prekážkami už od 0,7 m, takže robot s priemerom 0,44 m v nich má aj pri
jazde stredom najviac 13 cm z každej strany. Pevnú hranicu 4 cm plánovač nikdy neprekročí; v 16 z 20 jázd
s blokmi bol odstup aspoň 15 cm. Efektivita pod 1 je prirodzená: robot prostredie nepozná a trasu opraví,
keď kamera odhalí prekážku. Pri štarte chrbtom k cieľu (`start_yaw:=3.14159`) robot prejde celú trasu
dozadu, bez jediného otočenia. Výsledky každej jazdy (JSON, obrázok, tabuľka) sú v
[`docs/trials/`](docs/trials/).

<img src="docs/images/gazebo.png" width="44%"> <img src="docs/images/mission_report.png" width="55%">

*Vľavo náhodne zariadená izba v Gazebe (34 kusov nábytku). Vpravo obrázok, ktorý rozhodca uloží po jazde:
čierna je mapa z kamery, farebné obrysy sú skutočné prekážky (robot ich nepozná), modrá je prejdená dráha.*

## 7. Obmedzenia

* **Podlaha sa rozpoznáva podľa farby:** prekážku vo farbe podlahy by kamera nevidela, koberec inej farby
  by považovala za prekážku. Riešením by bola naučená segmentácia (CNN), zvyšok systému by sa nemenil.
* **Prekážka musí stáť na podlahe:** previsy pod výškou kamery (stôl na tenkých nohách) by boli zmerané zle.
  Potrebný by bol odhad hĺbky (stereo, pohyb kamery).
* **Rovná podlaha a presná poloha zo simulátora:** na reálnom robote by polohu dodával SLAM alebo vizuálna odometria.
* **Simulácia:** ideálny podvozok (`VelocityControl`), statické prekážky, bez tieňov a odleskov.

## 8. Riešenie problémov

| Problém | Riešenie |
|---|---|
| `Package 'omni_nav360' not found` | V termináli chýba `source ~/omni_nav_ws/install/setup.bash`. |
| `No module named 'cv2'` (alebo `'scipy'`), `compiled using NumPy 1.x cannot be run in NumPy 2.x` | Nie je aktivovaný venv, chýbajú knižnice z `requirements.txt`, alebo sa zostavovalo iba `colcon build`. Aktivovať venv, `pip install -r src/omni_nav360/requirements.txt` a znova `python3 -m colcon build --symlink-install`. |
| Chýba niektorý balík ROS 2 | `rosdep install --from-paths src --ignore-src -y` (prvýkrát `sudo rosdep init && rosdep update`, na Linux Mint pridať `--os=ubuntu:noble`). |
| Robot stojí, stav `WAITING_FOR_MAP`, alebo je hneď „v cieli“ | Beží stará simulácia z predošlého spustenia: `pkill -f "gz sim"; pkill -f omni_nav360` a spustiť znova. |
| Simulácia ide pomaly | `headless:=true` (prípadne aj `rviz:=false`), výsledky sa nemenia (všetko beží v čase simulácie). |
| Hlásenie `process has died … gz sim` pri ukončení | Neškodné, Gazebo sa pri vypínaní ukončuje signálom. |

## 9. Použité zdroje

### Softvér a dokumentácia

1. ROS 2 Jazzy Jalisco – dokumentácia a tutoriály (uzly, topicy, parametre, launch, tf2, Python knižnice
   vo virtuálnom prostredí). <https://docs.ros.org/en/jazzy/>,
   <https://docs.ros.org/en/jazzy/How-To-Guides/Using-Python-Packages.html>
2. Gazebo Harmonic – dokumentácia (SDFormat svety, senzory kamier, systémy `VelocityControl`
   a `OdometryPublisher`, služba `set_pose_vector`). <https://gazebosim.org/docs/harmonic/>,
   <https://gazebosim.org/api/sim/8/>
3. ros_gz – mostík ROS 2 ↔ Gazebo (`ros_gz_bridge`, `ros_gz_sim`). <https://github.com/gazebosim/ros_gz>
4. SDFormat – špecifikácia formátu sveta a modelov. <http://sdformat.org/spec>
5. REP 103 – Standard Units of Measure and Coordinate Conventions.
   <https://www.ros.org/reps/rep-0103.html>
6. REP 105 – Coordinate Frames for Mobile Platforms. <https://www.ros.org/reps/rep-0105.html>
7. OpenCV 4 – dokumentácia (`cv2.remap`, prevod farieb do CIE-Lab, mediánový filter, morfologické
   operácie). <https://docs.opencv.org/4.x/>,
   <https://docs.opencv.org/4.x/de/d25/imgproc_color_conversions.html>
8. SciPy – `scipy.ndimage.distance_transform_edt` (euklidovská distančná transformácia pri nafúknutí
   prekážok). <https://docs.scipy.org/doc/scipy/reference/generated/scipy.ndimage.distance_transform_edt.html>
9. NumPy – dokumentácia. <https://numpy.org/doc/>
10. RViz 2, `cv_bridge`, `message_filters` (synchronizácia štyroch kamier) – dokumentácia balíkov
    ROS 2 Jazzy. <https://docs.ros.org/en/jazzy/p/>

### Odborná literatúra

11. P. E. Hart, N. J. Nilsson, B. Raphael: *A Formal Basis for the Heuristic Determination of Minimum
    Cost Paths.* IEEE Transactions on Systems Science and Cybernetics, 4(2), 1968, s. 100–107.
    (algoritmus A\*)
12. H. Moravec, A. Elfes: *High Resolution Maps from Wide Angle Sonar.* Proc. IEEE International
    Conference on Robotics and Automation (ICRA), 1985, s. 116–121. (mapa obsadenosti)
13. A. Elfes: *Using Occupancy Grids for Mobile Robot Perception and Navigation.* Computer, 22(6), 1989,
    s. 46–57.
14. S. Thrun, W. Burgard, D. Fox: *Probabilistic Robotics.* MIT Press, 2005. (log-odds mapa
    obsadenosti, kap. 9)
15. R. C. Coulter: *Implementation of the Pure Pursuit Path Tracking Algorithm.* Technical Report
    CMU-RI-TR-92-01, Carnegie Mellon University, 1992. (sledovanie trasy)
16. O. Khatib: *Real-Time Obstacle Avoidance for Manipulators and Mobile Robots.* The International
    Journal of Robotics Research, 5(1), 1986, s. 90–98. (odpudzovanie od prekážok)
17. I. Ulrich, I. Nourbakhsh: *Appearance-Based Obstacle Detection with Monocular Color Vision.*
    Proc. AAAI Conference on Artificial Intelligence, 2000, s. 866–871. (prekážka = to, čo nemá farbu
    podlahy)
18. S. Lenser, M. Veloso: *Visual Sonar: Fast Obstacle Avoidance Using Monocular Vision.* Proc. IEEE/RSJ
    International Conference on Intelligent Robots and Systems (IROS), 2003. (vzdialenosť k päte
    prekážky z obrazu)
19. H. A. Mallot, H. H. Bülthoff, J. J. Little, S. Bohrer: *Inverse Perspective Mapping Simplifies
    Optical Flow Computation and Obstacle Detection.* Biological Cybernetics, 64(3), 1991, s. 177–185.
    (inverzná perspektíva, pohľad zhora)
20. R. Rojas, A. G. Förster: *Holonomic Control of a Robot with an Omnidirectional Drive.*
    KI – Künstliche Intelligenz, 20(2), 2006, s. 12–17. (kinematika podvozku s omni kolesami)

### Ďalšie

21. Equirectangular projection – Wikipedia (formát 360° panorámy).
    <https://en.wikipedia.org/wiki/Equirectangular_projection>
