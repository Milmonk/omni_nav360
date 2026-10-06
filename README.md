# omni_nav360 – 360° vizuálna navigácia pomocou kamery

**ROS 2 Jazzy · Gazebo Harmonic · Python (rclpy, OpenCV, NumPy, SciPy)**

Autori: Martin Duračka, Tibor Horcsin

> **Zadanie 4 – 360° vizuálna navigácia pomocou kamery.**
> Robot využíva 360° kameru na detekciu prekážok vo všetkých smeroch a bezpečné plánovanie
> pohybu bez nutnosti otáčania sa za senzorom. Cieľom je bezkolízny prejazd cez priestor
> s náhodne umiestnenými prekážkami zo štartu do cieľa.

![RViz počas misie](docs/images/rviz.png)

*RViz počas jazdy: mapa postavená iba z kamery, nafúknuté prekážky, plán A\* (zelená), prejdená dráha
(modrá), detegované obrysy prekážok so vzdialenosťami. Dole panoráma 360° so segmentáciou podlahy
a virtuálny pohľad zhora.*

## Obsah

1. [Čo riešenie robí](#1-čo-riešenie-robí)
2. [Inštalácia a spustenie](#2-inštalácia-a-spustenie)
3. [Architektúra systému](#3-architektúra-systému)
4. [Robot a 360° kamera](#4-robot-a-360-kamera)
5. [Algoritmy](#5-algoritmy)
6. [Vyhodnotenie a výsledky](#6-vyhodnotenie-a-výsledky)
7. [Parametre](#7-parametre)
8. [Štruktúra projektu](#8-štruktúra-projektu)
9. [Obmedzenia a možné rozšírenia](#9-obmedzenia-a-možné-rozšírenia)
10. [Riešenie problémov](#10-riešenie-problémov)
11. [Zhrnutie](#11-zhrnutie)

---

## 1. Čo riešenie robí

| Požiadavka zadania | Ako je splnená |
|---|---|
| **360° kamera** | Na stožiari robota (0,75 m) je kamerový rig so 4 šošovkami so spoločným optickým stredom. Uzol `panorama_stitcher` z nich skladá **equirectangular panorámu 360° × 90°** (1440 × 360 px), rovnaký výstup ako pri reálnych 360° kamerách (Ricoh Theta, Insta360). |
| **Detekcia prekážok vo všetkých smeroch** | Uzol `obstacle_detector` rozpozná v panoráme podlahu a pre každý z 360 azimutov vypočíta vzdialenosť k päte najbližšej prekážky (inverzná perspektíva, *visual sonar*). Výstupom je 360° `LaserScan` iba z farebného obrazu, bez lidaru a bez hĺbkového senzora. |
| **Bezpečné plánovanie pohybu** | Log-odds mapa obsadenosti → A\* na nafúknutej mape s cenou za blízkosť prekážok → priebežné preplánovanie. Regulátor má **360° bezpečnostný filter**, ktorý brzdí a obmedzuje rýchlosť voči prekážkam v *akomkoľvek* smere pohybu. |
| **Bez nutnosti otáčania sa za senzorom** | Robot je **holonómny** (3 omni kolesá). Kamera vidí všade, preto sa nikdy neotáča: ide dopredu, do boku aj dozadu s konštantnou orientáciou. Na štarte je natočený náhodne a rozhodca meria celkovú zmenu natočenia. Vo všetkých jazdách je **0,0°**. |
| **Náhodne umiestnené prekážky** | Každá jazda má nové náhodné rozloženie: zariadená izba (pohovky, kreslá, komody, rastliny, lampy…) alebo abstraktné bloky. Priamu cestu štart→cieľ vždy blokujú aspoň 2 kusy a generátor overí, že bezkolízna cesta existuje. |
| **Bezkolízny prejazd zo štartu do cieľa** | Nezávislý „rozhodca“ `mission_supervisor` pozná skutočnú geometriu sveta a meria skutočnú vzdialenosť robota od prekážok, kolízie, čas, dráhu aj presnosť vízie. Výsledky sú v [kapitole 6](#6-vyhodnotenie-a-výsledky): **40 jázd, 40 úspešných, 0 kolízií**. |

Navigácia **nepozná mapu ani polohu prekážok**. Jediný senzor na detekciu prekážok je 360° kamera.
Poloha robota sa berie z odometrie simulátora (lokalizácia nie je predmetom zadania).

## 2. Inštalácia a spustenie

### 2.1 Závislosti (Ubuntu 24.04 / Linux Mint 22, ROS 2 Jazzy)

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
                 ros-jazzy-cv-bridge ros-jazzy-message-filters \
                 python3-opencv python3-scipy python3-yaml
```

### 2.2 Stiahnutie a zostavenie

```bash
mkdir -p ~/omni_nav_ws/src
git clone https://github.com/Milmonk/omni_nav360.git ~/omni_nav_ws/src/omni_nav360
cd ~/omni_nav_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Príkaz `source install/setup.bash` treba zopakovať v každom novom termináli.

### 2.3 Spustenie

```bash
ros2 launch omni_nav360 bringup.launch.py
```

Otvoria sa dve okná:

* **Gazebo** – simulovaný svet: zariadená izba, robot so stožiarom a 360° kamerou, zelená vlajka
  (štart) a červená vlajka (cieľ).
* **RViz** – čo robot vidí a plánuje: mapa z kamery, plánovaná trasa, prejdená dráha, dole panoráma
  360° a pohľad zhora.

Robot vyrazí sám, keď kamera dodá prvú mapu (asi 3 s po štarte). Predvolene prejde **3 jazdy**
za sebou. Po každom dojazde do cieľa sa nábytok náhodne preskupí, robot sa vráti na štart s novým
náhodným natočením a ide znova. Po každej jazde vypíše `mission_supervisor` do terminálu výsledok
a po poslednej súhrnnú tabuľku. Všetko sa ukončí klávesmi **Ctrl+C** v termináli.

Ďalšie užitočné varianty:

```bash
# iné náhodné rozloženia, 10 jázd za sebou
ros2 launch omni_nav360 bringup.launch.py seed:=42 runs:=10

# jedna jazda (napr. na zopakovanie konkrétneho seedu)
ros2 launch omni_nav360 bringup.launch.py seed:=12 runs:=1

# abstraktná scéna: farebné kvádre a valce na sivej podlahe, viac prekážok
ros2 launch omni_nav360 bringup.launch.py scene:=blocks obstacles:=26

# robot otočený CHRBTOM k cieľu: celú trasu prejde bez jediného otočenia (zadnou kamerou)
ros2 launch omni_nav360 bringup.launch.py start_yaw:=3.14159 runs:=1

# vlastný štart a cieľ
ros2 launch omni_nav360 bringup.launch.py start_x:=-5.8 start_y:=3.2 goal_x:=5.8 goal_y:=-3.2

# bez okien (rýchle overenie alebo slabší počítač), po poslednej jazde sa všetko ukončí
ros2 launch omni_nav360 bringup.launch.py headless:=true rviz:=false auto_exit:=true
```

Počas jazdy sa dá v RViz nástrojom **2D Goal Pose** kliknúť nový cieľ a robot k nemu hneď vyrazí.

| Argument | Predvolená hodnota | Význam |
|---|---|---|
| `scene` | `room` | `room` = zariadená izba s parketami, `blocks` = farebné kvádre a valce |
| `seed` | `7` | seed rozloženia prvej jazdy, jazda *k* používa `seed + k − 1` |
| `runs` | `3` | počet jázd v jednom spustení, každá s novým rozložením |
| `obstacles` | podľa scény (14 / 22) | počet kusov v jednom rozložení |
| `start_yaw` | `random` | natočenie robota na štarte: `random` alebo uhol v radiánoch |
| `start_x`, `start_y` | `-5.8`, `-3.2` | štart robota [m] |
| `goal_x`, `goal_y` | `5.8`, `3.2` | cieľ [m] |
| `arena_length`, `arena_width` | `14`, `9` | rozmer miestnosti [m] |
| `headless` | `false` | Gazebo bez okna (kamery sa renderujú mimo obrazovky) |
| `rviz` | `true` | spustiť RViz |
| `auto_exit` | `false` | po poslednej jazde ukončiť celý systém |

### 2.4 Kde sú výsledky

Po každej jazde sa do `~/.ros/omni_nav360/results/` uloží:

* `run_<scéna>_seed<N>_<čas>.json` – všetky namerané hodnoty jazdy,
* `run_<scéna>_seed<N>_<čas>.png` – obrázok: mapa z kamery, skutočné obrysy prekážok, prejdená dráha,
* `session_summary.json` – súhrn všetkých jázd posledného spustenia.

Vygenerované svety (SDF + YAML popis + textúra podlahy) sú v `~/.ros/omni_nav360/worlds/`.

### 2.5 Hromadné overenie a testy

```bash
# 20 jázd bez okien, na konci tabuľka + summary.md / summary.csv
ros2 run omni_nav360 run_trials --runs 20
ros2 run omni_nav360 run_trials --runs 20 --scene blocks

# iba vygenerovať svet (SDF + YAML), bez simulácie
ros2 run omni_nav360 generate_world --seed 3 --scene room

# unit testy algoritmov + kontrola štýlu kódu (ament_flake8, ament_pep257)
colcon test --packages-select omni_nav360 && colcon test-result --verbose
```

### 2.6 Užitočné príkazy počas behu

```bash
ros2 node list                       # bežiace uzly
ros2 topic hz /omni_camera/scan      # frekvencia 360° scanu z kamery (~15 Hz)
ros2 topic echo /nav360/status       # stav misie: WAITING_FOR_MAP, NAVIGATING, GOAL_REACHED…
ros2 topic echo /nav360/result       # výsledok poslednej jazdy (JSON)
ros2 run rqt_graph rqt_graph         # graf uzlov a topicov
```

## 3. Architektúra systému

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

| Uzol | Vstupy | Výstupy | Úloha |
|---|---|---|---|
| `panorama_stitcher` | 4 × `Image`, `CameraInfo`, TF | `/omni_camera/image_raw` | „ovládač“ 360° kamery: kalibrácia z CameraInfo + TF, skladanie panorámy |
| `obstacle_detector` | panoráma | `/omni_camera/scan`, `/omni_camera/obstacles`, `/omni_camera/debug/*` | rozpoznanie podlahy, 360° meranie vzdialeností, vizualizácia |
| `occupancy_mapper` | scan, TF | `/map` | pravdepodobnostná mapa obsadenosti |
| `global_planner` | `/map`, TF, `/goal_pose` | `/nav360/plan`, `/nav360/costmap`, `/nav360/status` | A\*, preplánovanie, stav misie |
| `holonomic_controller` | plán, scan, TF | `/cmd_vel`, `/nav360/controller_markers` | sledovanie trasy, 360° bezpečnostný filter |
| `mission_supervisor` | `/odom`, scan, stav, plán, mapa | `/nav360/result`, `/nav360/reset`, `/goal_pose`, `/nav360/trajectory`, JSON + PNG | rozhodca (kolízie, odstup, presnosť vízie) a režisér (preskupenie sveta medzi jazdami) |

Všetky uzly okrem supervisora počúvajú aj `/nav360/reset` (`std_msgs/Empty`): pred novou jazdou
zabudnú mapu, trasu a ukotvené natočenie.

Súradnicové systémy (REP-105): `map` ≡ `odom` (odometria Gazeba je vo svetových súradniciach) → `base_link`
(stred robota na podlahe) → `omni_camera_link` (optický stred, 0,75 m) → `cam_*_optical_frame`.

Kód má dve vrstvy. V `omni_nav360/core/` sú algoritmy **bez závislosti na ROS**, ktoré sa dajú
samostatne testovať. ROS uzly v `omni_nav360/nodes/` sú iba tenká vrstva nad nimi: prijmú správu,
zavolajú algoritmus a pošlú výsledok.

## 4. Robot a 360° kamera

![Gazebo](docs/images/gazebo.png)

*Gazebo Harmonic: náhodne zariadená izba (scéna `room`). Zelená vlajka je štart, červená cieľ.*

**Podvozok.** Okrúhly robot (priemer 44 cm) s tromi omni kolesami pootočenými o 120°
(„kiwi drive“, ako napr. Festo Robotino). Kinematiku omni kolies abstrahuje Gazebo systém
`VelocityControl`: robot ideálne sleduje príkaz `(vx, vy, ωz)` v súradniciach robota.

**360° kamera.** Gazebo nemá senzor, ktorý by priamo dával equirectangular obraz. Rovnako ako reálne
360° kamery (napr. Ricoh Theta má 2 fisheye šošovky, Insta360 Pro 6 šošoviek) je preto kamera zložená
z viacerých šošoviek, ktorých obraz sa skladá do jednej panorámy:

| Parameter | Hodnota |
|---|---|
| počet kamier | 4 (dopredu, vľavo, dozadu, vpravo), spoločný optický stred |
| zorné pole jednej kamery | 110° × 110°, 480 × 480 px, 15 Hz, Gaussovský šum σ = 0,006 |
| sklon | 25° nadol (aby bola vidieť aj podlaha tesne pri robotovi) |
| výška optického stredu | 0,75 m nad podlahou |
| výstup | equirectangular 1440 × 360 px, 0,25 °/px, elevácia +15° … −75° |
| pokrytie | **100 %** panorámy (úplné pokrytie od +18,9° do −75,6°) |
| slepá zóna | kruh s polomerom 0,33 m (vlastné telo robota má polomer 0,22 m) |

Konfigurácia (110°, sklon 25°) bola vybraná výpočtom pokrytia pre rôzne kombinácie zorného poľa,
rozlíšenia a sklonu, aby panoráma nemala medzi kamerami „diery“.

![Surová panoráma](docs/images/panorama_raw.png)

*Surový výstup 360° kamery (equirectangular 1440 × 360). Stred obrázka je smer dopredu, okraje
dozadu. Dole je vidieť vlastné telo robota (oranžová značka = predná strana).*

Pomocné značky štartu a cieľa v Gazebe majú `visibility_flags = 0x2` a kamery robota
`visibility_mask = 0x1`, takže ich vidí iba človek v okne Gazeba, nie robot.

## 5. Algoritmy

### 5.1 Skladanie panorámy (`core/panorama.py`)

Pixel `(u, v)` panorámy šírky `W` zodpovedá azimutu a elevácii

```
ψ(u)  = π − (u + ½) · 2π/W            (stred obrázka = dopredu, ľavá polovica = vľavo)
el(v) = el_max − (v + ½) · 2π/W
```

a lúču `d = (cos el · cos ψ, cos el · sin ψ, sin el)` v súradniciach rigu. Pre každú kameru `k`
s rotáciou `R_k` (z TF) a maticou `K_k` (z `CameraInfo`) sa lúč premietne pinhole modelom

```
d_k = R_k · d,     u_k = f_x · d_k,x / d_k,z + c_x,     v_k = f_y · d_k,y / d_k,z + c_y
```

a vyberie sa kamera, ktorá daný smer vidí najbližšie k optickej osi (najmenšie skreslenie).
Mapovacia tabuľka sa vypočíta **raz**. Každý snímok je potom jedno `cv2.remap` (≈ 3,5 ms).
Kalibrácia sa číta z ROS (`CameraInfo` + TF), takže rovnaký kód funguje pre ľubovoľný rig.

### 5.2 Detekcia prekážok – „visual sonar“ (`core/floor_vision.py`)

Robot sa pohybuje po rovnej podlahe a kamera je vo známej výške `h`. Každý pixel pod horizontom
(elevácia `el < 0`) preto vidí práve jeden bod podlahy vo vodorovnej vzdialenosti

```
d = h / tan(−el)          (inverzné perspektívne mapovanie)
```

Každý stĺpec panorámy je jeden azimut, takže celá panoráma predstavuje hustý 360° vejár takýchto lúčov.

1. **Rozpoznanie podlahy.** Obraz sa prevedie do farebného priestoru CIE-Lab, ktorý oddeľuje jas
   od farby. Pixel patrí podlahe, ak sa od modelu podlahy líši vo farbe (chrominancii) o menej než
   13 a v jase o menej než 28. Model podlahy sa inicializuje z prstenca podlahy tesne okolo robota
   (0,4 – 0,9 m) a počas jazdy sa pomaly adaptuje (robustný medián, rýchlosť učenia 0,03), ale iba
   vtedy, keď je prstenec prevažne voľný. Maska sa vyčistí mediánovým filtrom a morfologickým
   otvorením a zatvorením. Vďaka tomu vízia zvláda aj **drevené parkety**: rozdiely medzi doskami
   sú v tolerancii a tenké škáry filter odstráni.
2. **Hľadanie päty prekážky.** V každom stĺpci sa postupuje od spodku (najbližšia podlaha) nahor.
   Prvý súvislý úsek aspoň 4 pixelov (1°), ktorý nie je podlaha, je päta najbližšej prekážky.
   Jej elevácia dáva metrickú vzdialenosť. Riadky, na ktorých je vidieť vlastné telo robota,
   sú vynechané (maska začína 1,5° nad okrajom tela).
3. **360° scan.** 1440 stĺpcov sa zlúči do 360 lúčov po 1° (minimum). Výsledok sa publikuje ako
   `sensor_msgs/LaserScan` s dosahom 6 m, takže ďalšie vrstvy môžu fungovať rovnako ako s lidarom.

Detegovať sa takto dá prekážka ľubovoľného tvaru, ktorá **stojí na podlahe** a farbou alebo jasom
sa od nej líši. Časti prekážok nad výškou kamery (tienidlo lampy, koruna stromčeka, doska barového
stolíka) sú nad horizontom a meranie neovplyvňujú.

![Panoráma so segmentáciou](docs/images/panorama_overlay.png)

*Panoráma so segmentáciou: červeno = nie je podlaha, farebné body = nájdené päty prekážok
(zelená ďaleko, červená blízko), biela čiara = horizont.*

![Pohľad zhora](docs/images/birdseye.png)

*Pohľad zhora (inverzná perspektíva celej panorámy). Podlaha je metricky správna, preto sú na nej
vidieť kružnice 1 – 4 m. Prekážky sa „ťahajú“ radiálne od robota, lebo ich vyššie časti nie sú na
podlahe. To je vlastnosť inverznej perspektívy, nie chyba. Metricky presná je päta prekážky
(body), a presne tú detektor meria.*

### 5.3 Mapovanie (`core/occupancy.py`)

Log-odds mriežka 17 × 12 m s rozlíšením 5 cm. Každý lúč scanu zníži log-odds buniek, cez ktoré
prechádza (voľný priestor, `l_free = −0,35`), a zvýši log-odds bunky, kde končí na prekážke
(`l_occ = +0,9`). Log-odds sú orezané na interval ⟨−2; 3,5⟩, aby mapa vedela reagovať na zmeny.
Monokulárne meranie je presnejšie nablízku, preto sa do mapy zapisuje iba do vzdialenosti 4,5 m.
Lúče bez detekcie vyčistia voľný priestor do tejto vzdialenosti.

### 5.4 Globálne plánovanie (`core/planning.py`, `global_planner`)

1. Mapa sa zmenší na 10 cm (konzervatívne: bunka je obsadená, ak je obsadená ktorákoľvek jemná bunka).
2. **Nafúknutie prekážok:** euklidovská distančná transformácia dá vzdialenosť `D` každej bunky od
   najbližšej prekážky. Okolo prekážok sú tri pásma (r = 0,22 m je polomer robota):
   * **zakázané** `D < r + 0,04 m`: stred robota tam nesmie nikdy,
   * **úzke** `D < r + 0,12 m`: povolené, ale s vysokou cenou 40. Plánovač ho použije iba vtedy,
     keď širšia cesta neexistuje (tesné medzery medzi nábytkom),
   * **voľné**: cena `c = 1 + 6 · exp(−(D − 0,34) / 0,3)`, takže trasa vedie stredom voľného priestoru.

   Neprebádané bunky sú povolené (optimistické plánovanie do neznáma) s malou prirážkou 0,4.
3. **A\*** (8-okolie, oktilová heuristika, zákaz „rezania rohov“ cez zakázané bunky).
4. **Vyhladenie:** skracovanie priamou viditeľnosťou. Skratka je povolená iba vtedy, ak nevedie cez
   drahšie (bližšie k prekážke) bunky než pôvodná cesta, takže sa bezpečnosť nezhorší.
5. **Preplánovanie** každú sekundu a okamžite, keď nová mapa zablokuje aktuálnu cestu.
   **Hysteréza:** nová cesta sa prijme iba vtedy, ak je aspoň o 15 % lacnejšia než zvyšok aktuálnej,
   takže robot nekmitá medzi rovnocennými trasami.
6. Jazda končí stavom `GOAL_REACHED`, keď je stred robota bližšie než 5 cm od cieľa.

### 5.5 Riadenie a 360° bezpečnosť (`core/holonomic.py`)

Robot je holonómny, preto sa riadi priamo vektor rýchlosti `v = (vx, vy)`. Natočenie, ktoré mal
robot na začiatku jazdy, sa iba udržiava (`heading_mode: fixed`).

1. **Pure pursuit:** `v` smeruje k bodu na trase vzdialenému 0,6 m, rýchlosť je
   `min(v_max, 0,9 · zostávajúca_dĺžka)`.
2. **Odpudzovanie:** body scanu bližšie než 0,45 m od obrysu robota pridajú malú rýchlosť smerom od seba.
3. **Brzdný koridor:** pre body v páse, ktorý by robot prešiel v smere pohybu, sa obmedzí rýchlosť tak,
   aby robot vždy stihol zastaviť: `|v| ≤ √(2 · a_brzd · (s − s_stop))`.
4. **Tvrdé obmedzenie:** ak je prekážka bližšie než 0,1 m, z `v` sa odstráni zložka smerujúca k nej
   (pohyb pozdĺž prekážky alebo od nej zostáva povolený, robot ju teda môže obísť bokom).
5. Obmedzenie zrýchlenia (0,8 m/s²) a **fail-safe**: ak je scan z kamery starší než 0,6 s, robot zastaví.

Kroky 2 – 4 fungujú pre **ľubovoľný smer pohybu** (dopredu, bokom, dozadu), pretože scan pokrýva celý
kruh. Robot so senzorom iba dopredu by sa pred každým pohybom bokom alebo dozadu musel najprv otočiť.
Presne to 360° kamera odstraňuje.

### 5.6 Náhodný svet (`core/scenes.py`, `core/world_gen.py`)

Miestnosť má 14 × 9 m, štart je (−5,8; −3,2) a cieľ (5,8; 3,2).

| Scéna | Zásoba kusov | Kusov v jazde | Podlaha |
|---|---|---|---|
| `room` | 21: 2 pohovky, 3 kreslá, 2 komody, 2 konferenčné stolíky, 2 knižnice, 2 taburety, 3 rastliny, 2 lampy, 2 boxy, barový stolík | 14 | drevené parkety (procedurálna textúra), biele steny |
| `blocks` | 30 kvádrov a valcov náhodnej veľkosti a sýtej farby | 22 | jednofarebná sivá |

Pre každú jazdu generátor:

* náhodne vyberie kusy zo zásoby a dá im náhodnú polohu a natočenie, asi 45 % z nich blízko
  priamky štart→cieľ,
* dodrží voľné okolie štartu a cieľa (1,1 m) a medzeru aspoň 0,7 m medzi kusmi a od stien,
* rozloženie prijme, iba ak (a) priamku štart→cieľ blokujú aspoň 2 kusy a (b) A\* na skutočnej
  mape nájde cestu, na ktorej má robot od všetkého odstup aspoň 15 cm. Neúspech jazdy je teda vždy
  chyba navigácie, nie neriešiteľného sveta. Dĺžka najkratšej cesty slúži ako referencia pre efektivitu,
* náhodne zvolí natočenie robota na štarte.

Rovnaký seed dá vždy rovnaké rozloženie (reprodukovateľnosť).

**Pravidlo pre nábytok:** každý kus stojí na podlahe celým obrysom a pod výškou kamery nemá žiadny
previs. Kamera totiž meria vzdialenosť k miestu, kde prekážka stojí na podlahe. Stôl na tenkých
nohách by bol zmeraný nesprávne ([kapitola 9](#9-obmedzenia-a-možné-rozšírenia)). Pravidlo stráži
automatický test.

### 5.7 Rozhodca a režisér jázd (`core/evaluation.py`, `mission_supervisor`)

`mission_supervisor` stojí mimo navigácie. Pozná skutočné pôdorysy prekážok (z generátora)
a skutočnú polohu robota (zo simulátora) a robot jeho údaje nikdy nedostane.

**Ako rozhodca meria:**

* **kolízie** a **skutočný minimálny odstup** obrysu robota od prekážok (presná vzdialenosť bodu
  od kruhu alebo otočeného obdĺžnika mínus polomer robota),
* čas jazdy, prejdenú dráhu, **efektivitu** (referenčná dĺžka / prejdená dráha), rýchlosť,
  **chybu zastavenia** v cieli,
* **celkovú zmenu natočenia** robota,
* **presnosť vízie:** každú sekundu porovná 360° scan z kamery so skutočnými vzdialenosťami
  (ray-casting v skutočnej geometrii). Lúč scanu je široký 1°, preto sa porovnáva so stredom
  aj s oboma okrajmi lúča.

**Ako režisér** medzi jazdami (argument `runs`): pošle `/nav360/reset`, jedným volaním služby Gazeba
`set_pose_vector` presunie všetok nábytok do nového rozloženia (nepoužité kusy čakajú pod podlahou)
a robota na štart s novým natočením, počká na nový obraz z kamery a pošle cieľ na `/goal_pose`.
Výmena trvá 2,5 s simulovaného času.

## 6. Vyhodnotenie a výsledky

### 6.1 Zariadená izba: 20 jázd

`ros2 run omni_nav360 run_trials --runs 20` (scéna `room`, seedy 1 – 20, v každej jazde 14 náhodne
rozmiestnených kusov nábytku a náhodné natočenie robota na štarte, max. rýchlosť 0,5 m/s):

| Metrika | Výsledok |
|---|---|
| **úspešnosť** (cieľ dosiahnutý bez kolízie) | **20 / 20 (100 %)** |
| **kolízie** | **0** |
| najmenší skutočný odstup od prekážky (zo všetkých jázd) | **0,184 m** (priemer minim jednotlivých jázd 0,433 m) |
| čas jazdy | priemer 32,5 s (najmenej 29,1 s, najviac 38,0 s), priemerná rýchlosť 0,48 m/s |
| efektivita dráhy (referencia / prejdená dráha) | 0,89 |
| chyba zastavenia v cieli | priemer 4,0 cm (najviac 4,8 cm) |
| **celková zmena natočenia robota** | **0,0° vo všetkých jazdách** |
| chyba merania vzdialenosti kamerou (priemer, 95 % kvantil) | 1,8 cm, 7,1 cm |
| chyba podľa vzdialenosti: 0 – 2 m / 2 – 4 m / 4 – 6 m | **0,5 cm** / 1,8 cm / 4,8 cm |
| detekcia prekážok do 5,5 m (podiel lúčov) | 100,00 % |
| falošné detekcie | 0,1 % lúčov |
| počet porovnaných meraní vízie | 177 913 |

| jazda | seed | úspech | kolízie | min. odstup [m] | čas [s] | dráha [m] | referencia [m] | efektivita | zastavenie [cm] | zmena natočenia [°] | natočenie na štarte [°] | plány | chyba vízie [cm] |
|---:|---:|:---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 1 | ✔ | 0 | 0,206 | 33,4 | 15,87 | 13,53 | 0,85 | 3,5 | 0,0 | -43 | 6 | 1,8 |
| 2 | 2 | ✔ | 0 | 0,447 | 30,3 | 14,42 | 14,11 | 0,98 | 3,6 | 0,0 | 150 | 2 | 2,0 |
| 3 | 3 | ✔ | 0 | 0,385 | 30,4 | 14,43 | 13,71 | 0,95 | 3,9 | 0,0 | 118 | 5 | 1,8 |
| 4 | 4 | ✔ | 0 | 0,393 | 29,1 | 13,84 | 13,58 | 0,98 | 4,2 | 0,0 | 164 | 1 | 2,1 |
| 5 | 5 | ✔ | 0 | 0,394 | 30,8 | 14,60 | 13,59 | 0,93 | 3,5 | 0,0 | 89 | 6 | 2,0 |
| 6 | 6 | ✔ | 0 | 0,508 | 33,2 | 15,59 | 13,63 | 0,87 | 4,0 | 0,0 | 106 | 8 | 2,0 |
| 7 | 7 | ✔ | 0 | 0,428 | 33,5 | 15,98 | 13,56 | 0,85 | 3,6 | 0,0 | 93 | 4 | 1,7 |
| 8 | 8 | ✔ | 0 | 0,526 | 33,5 | 16,05 | 13,62 | 0,85 | 4,3 | 0,0 | -50 | 5 | 1,6 |
| 9 | 9 | ✔ | 0 | 0,639 | 36,2 | 17,34 | 13,59 | 0,78 | 3,7 | 0,0 | -60 | 6 | 1,5 |
| 10 | 10 | ✔ | 0 | 0,701 | 33,6 | 16,03 | 13,48 | 0,84 | 4,5 | 0,0 | -132 | 2 | 2,0 |
| 11 | 11 | ✔ | 0 | 0,441 | 29,5 | 14,05 | 13,58 | 0,97 | 4,6 | 0,0 | -179 | 3 | 1,8 |
| 12 | 12 | ✔ | 0 | 0,194 | 33,5 | 15,91 | 13,76 | 0,86 | 3,8 | 0,0 | 78 | 9 | 1,7 |
| 13 | 13 | ✔ | 0 | 0,510 | 31,4 | 14,98 | 13,89 | 0,93 | 4,8 | 0,0 | 163 | 2 | 1,9 |
| 14 | 14 | ✔ | 0 | 0,371 | 34,1 | 16,35 | 13,60 | 0,83 | 4,6 | 0,0 | 131 | 5 | 1,6 |
| 15 | 15 | ✔ | 0 | 0,623 | 29,7 | 14,14 | 13,64 | 0,96 | 4,4 | 0,0 | 121 | 3 | 1,8 |
| 16 | 16 | ✔ | 0 | 0,477 | 31,7 | 15,16 | 13,85 | 0,91 | 4,6 | 0,0 | 178 | 3 | 1,6 |
| 17 | 17 | ✔ | 0 | 0,184 | 32,5 | 15,40 | 13,58 | 0,88 | 3,8 | 0,0 | 93 | 7 | 1,8 |
| 18 | 18 | ✔ | 0 | 0,340 | 30,9 | 14,67 | 13,47 | 0,92 | 3,6 | 0,0 | 76 | 3 | 2,0 |
| 19 | 19 | ✔ | 0 | 0,515 | 35,5 | 16,86 | 13,86 | 0,82 | 4,7 | 0,0 | 23 | 8 | 1,7 |
| 20 | 20 | ✔ | 0 | 0,383 | 38,0 | 18,20 | 13,43 | 0,74 | 3,3 | 0,0 | -11 | 9 | 1,4 |

Efektivita pod 1 je prirodzená: robot prostredie nepozná a trasu plánuje optimisticky cez
neprebádaný priestor. Keď kamera odhalí prekážku alebo príliš úzku medzeru, trasu zmení
(stĺpec *plány*). Referencia je najkratšia cesta vypočítaná so znalosťou celej mapy.
Presnosť vízie klesá so vzdialenosťou (pri 6 m zodpovedá jeden pixel panorámy asi 20 cm), preto sa
do mapy zapisuje len do 4,5 m. Pre bezpečnosť sú rozhodujúce blízke prekážky a tie kamera meria
najpresnejšie.

### 6.2 Abstraktné bloky: 20 jázd

`ros2 run omni_nav360 run_trials --runs 20 --scene blocks` (22 náhodných kvádrov a valcov v každej jazde):

| Metrika | Výsledok |
|---|---|
| **úspešnosť** (cieľ dosiahnutý bez kolízie) | **20 / 20 (100 %)** |
| **kolízie** | **0** |
| najmenší skutočný odstup od prekážky (zo všetkých jázd) | **0,157 m** (priemer minim jednotlivých jázd 0,300 m) |
| čas jazdy | priemer 33,0 s (najmenej 30,8 s, najviac 38,3 s), priemerná rýchlosť 0,47 m/s |
| efektivita dráhy (referencia / prejdená dráha) | 0,87 |
| chyba zastavenia v cieli | priemer 3,7 cm (najviac 4,7 cm) |
| **celková zmena natočenia robota** | **0,0° vo všetkých jazdách** |
| chyba merania vzdialenosti kamerou (priemer, 95 % kvantil) | 2,7 cm, 10,6 cm |
| chyba podľa vzdialenosti: 0 – 2 m / 2 – 4 m / 4 – 6 m | **0,7 cm** / 2,9 cm / 7,5 cm |
| detekcia prekážok do 5,5 m (podiel lúčov) | 100,00 % |
| falošné detekcie | 0,1 % lúčov |
| počet porovnaných meraní vízie | 191 284 |

Výsledky každej jazdy (JSON + obrázok) sú v [`docs/trials/room/`](docs/trials/room/) a
[`docs/trials/blocks/`](docs/trials/blocks/), súhrny v súboroch `summary.md`.

### 6.3 Výstup jednej jazdy

![Výsledok misie](docs/images/mission_report.png)

*Obrázok, ktorý rozhodca ukladá po každej jazde. Čierna je mapa postavená iba z kamery,
farebné obrysy sú skutočné prekážky (robot ich nepozná), modrá je prejdená dráha. Robot vidí iba
strany prekážok otočené k nemu, zadné strany a priestor za nimi ostávajú neznáme (sivé).*

### 6.4 Robot otočený chrbtom k cieľu

`ros2 launch omni_nav360 bringup.launch.py start_yaw:=3.14159 runs:=1`: robot štartuje otočený
o 180° od smeru k cieľu. Celú trasu prejde „cúvaním“ a zadnou kamerou, **bez jediného otočenia**.
Robot so senzorom iba dopredu by sa musel najprv otočiť, 360° kamera to robí zbytočným.
V hromadných testoch je natočenie na štarte náhodné (stĺpec *natočenie na štarte*) a výsledok od
neho nezávisí.

![Misia s robotom otočeným chrbtom](docs/images/mission_report_backwards.png)

### 6.5 Automatické testy

`colcon test` spúšťa 67 testov: unit testy všetkých algoritmov v `core/` (geometria panorámy
a skladanie, visual sonar na syntetických panorámach, mapa, A\* a nafúknutie, regulátor
a bezpečnostný filter, generátor sveta, scény, vyhodnotenie) a kontrolu štýlu kódu
(`ament_flake8`, `ament_pep257`).

## 7. Parametre

Všetky parametre sú v [`config/nav360.yaml`](config/nav360.yaml). Najdôležitejšie:

| Uzol | Parameter | Hodnota | Význam |
|---|---|---|---|
| obstacle_detector | `camera_height` | 0,75 m | výška optického stredu (musí sedieť s URDF) |
| | `chroma_threshold` / `lightness_threshold` | 13 / 28 | prahy rozpoznania podlahy v CIE-Lab |
| | `max_range` | 6 m | dosah visual sonaru |
| occupancy_mapper | `resolution` / `trusted_range` | 0,05 m / 4,5 m | rozlíšenie mapy, dosah zápisu do mapy |
| global_planner | `safety_margin` / `min_margin` | 0,12 m / 0,04 m | preferovaný a najmenší povolený odstup tela robota |
| | `replan_period` / `switch_ratio` | 1 s / 0,85 | preplánovanie a hysteréza |
| | `goal_tolerance` | 0,05 m | kedy je cieľ dosiahnutý |
| holonomic_controller | `max_speed` / `max_accel` | 0,5 m/s / 0,8 m/s² | dynamické limity |
| | `stop_distance` / `influence_distance` | 0,1 m / 0,45 m | 360° bezpečnostný filter |
| | `heading_mode` | `fixed` | `fixed` = robot sa neotáča, `face_motion` = natáča sa do smeru jazdy |
| mission_supervisor | `mission_timeout` | 180 s | časový limit jednej jazdy |

## 8. Štruktúra projektu

```
omni_nav360/
├── launch/
│   ├── bringup.launch.py         # svet + Gazebo + robot + navigácia + RViz
│   └── navigation.launch.py      # iba navigačný stack (bez simulácie)
├── config/
│   ├── nav360.yaml               # parametre všetkých uzlov
│   ├── gz_bridge.yaml            # mostík Gazebo <-> ROS 2
│   └── nav360.rviz               # konfigurácia RViz
├── urdf/omni_robot.urdf.xacro    # holonómny robot + 360° kamera
├── omni_nav360/
│   ├── core/                     # algoritmy bez závislosti na ROS
│   │   ├── panorama.py           # equirectangular geometria, skladanie panorámy
│   │   ├── floor_vision.py       # rozpoznanie podlahy, visual sonar, pohľad zhora
│   │   ├── occupancy.py          # log-odds mapa
│   │   ├── planning.py           # nafúknutie, A*, vyhladenie
│   │   ├── holonomic.py          # pure pursuit, 360° bezpečnostný filter
│   │   ├── geometry.py           # pôdorysy prekážok, vzdialenosti, ray-casting
│   │   ├── scenes.py             # zásoby kusov: nábytok (room), bloky (blocks)
│   │   ├── world_gen.py          # náhodné rozloženie, textúra podlahy, SDF svet
│   │   ├── evaluation.py         # vyhodnotenie jazdy (rozhodca)
│   │   └── report.py             # obrázok s výsledkom jazdy
│   ├── nodes/                    # ROS 2 uzly (tenká vrstva nad core/)
│   │   ├── panorama_stitcher.py
│   │   ├── obstacle_detector.py
│   │   ├── occupancy_mapper.py
│   │   ├── global_planner.py
│   │   ├── holonomic_controller.py
│   │   └── mission_supervisor.py
│   ├── tools/run_trials.py       # hromadné overenie
│   ├── gz_utils.py               # presun modelov v bežiacom Gazebe
│   └── ros_utils.py
├── test/                         # unit testy + ament_flake8 + ament_pep257
├── docs/
│   ├── images/                   # obrázky do dokumentácie
│   └── trials/                   # výsledky hromadného overenia (room, blocks)
└── obhajoba/                     # prezentácia na obhajobu (PDF, PPTX s poznámkami rečníka)
```

## 9. Obmedzenia a možné rozšírenia

* **Rozpoznanie podlahy podľa farby:** funguje na podlahe s rovnomerným vzhľadom (jednofarebná,
  parkety) a pre prekážky, ktoré sa od nej farbou alebo jasom líšia. Drevený nábytok na drevenej
  podlahe by vízia nevidela a koberec inej farby by považovala za prekážku. Nábytok v scéne `room`
  má preto farby odlišné od dreva. Riešením by bola naučená sémantická segmentácia (napr. CNN nad
  panorámou). Zvyšok systému by sa nemenil.
* **Prekážka musí stáť na podlahe:** meria sa vzdialenosť k päte prekážky. Previsy pod výškou
  kamery (doska stola na tenkých nohách, polica) by boli zmerané nesprávne. Na to by bol potrebný
  hĺbkový odhad (stereo, pohyb kamery).
* **Rovná podlaha:** meranie vzdialenosti predpokladá rovinu podlahy a známu výšku kamery.
  Na nerovnom teréne by bolo treba odhadovať rovinu (napr. z IMU).
* **Lokalizácia:** poloha sa berie z odometrie simulátora, ktorá je presná. Na reálnom robote by
  ju dodával SLAM alebo vizuálna odometria.
* **Ideálny podvozok:** kinematiku omni kolies nahrádza plugin `VelocityControl`.
* **Statické prekážky:** mapa zvláda pomalé zmeny (orezané log-odds) a bezpečnostný filter reaguje
  okamžite, ale pohyb prekážok sa nepredvída.
* **Osvetlenie:** simulácia je bez tieňov a odleskov. V reálnej miestnosti by ich bolo treba otestovať.
* **Rozšírenie:** kamera sa dá vymeniť za reálnu 360° kameru s equirectangular výstupom (napr.
  Ricoh Theta cez `usb_cam`/`gscam`). Stačí vynechať `panorama_stitcher` a nastaviť `camera_height`.

## 10. Riešenie problémov

| Problém | Príčina a riešenie |
|---|---|
| `Package 'omni_nav360' not found` | V termináli chýba `source ~/omni_nav_ws/install/setup.bash`. |
| Robot sa nepohne a stav je stále `WAITING_FOR_MAP` | Neprichádza obraz z kamier. Skontroluj `ros2 topic hz /omni_camera/front/image_raw`. Najčastejšie z predošlého spustenia ostal bežať starý Gazebo: `pkill -f "gz sim"` a spusti znova. |
| Robot je hneď „v cieli“ alebo sa správa nezmyselne | Bežia dve simulácie naraz (rovnaká príčina ako vyššie). Ukonči všetko: `pkill -f "gz sim"; pkill -f omni_nav360`. |
| Simulácia ide pomaly (RTF hlboko pod 100 %) | Slabšia grafika. Použi `headless:=true` (RViz ostane), prípadne aj `rviz:=false`. Výsledok sa nemení, všetky uzly používajú čas simulácie. |
| Okno Gazeba je prázdne alebo sivé | Prvé načítanie sveta trvá pár sekúnd. Ak nepomôže, skús `headless:=true`. |
| V RViz chýba mapa | Mapa sa zobrazí až po prvých snímkach z kamery (do 3 s). Skontroluj, že *Fixed Frame* je `map`. |
| Chyba `rviz/glsl120/indexed_8bit_image.vert` v termináli | Neškodné hlásenie RViz pri niektorých grafických ovládačoch, zobrazenie funguje. |
| Hlásenie `process has died … gz sim` pri ukončení | Neškodné. Gazebo sa pri vypínaní ukončuje signálom. |

## 11. Zhrnutie

1. **Kamera:** 4 kamery s jedným optickým stredom sa skladajú do panorámy 360°, rovnako ako reálna 360° kamera.
2. **Vízia:** podlaha sa rozpozná podľa farby. Kde podlaha v danom smere končí, tam stojí prekážka.
   Zo známej výšky kamery a uhla pod horizontom vychádza vzdialenosť `d = h / tan(uhol)`.
   Výsledkom je 360 vzdialeností, teda „lidar z kamery“.
3. **Mapa:** z meraní sa postupne skladá mapa (log-odds). Prekážky, ktoré robot ešte nevidel, nepozná.
4. **Plánovanie:** A\* na mape s nafúknutými prekážkami. Keď kamera odhalí novú prekážku v ceste,
   trasa sa hneď prepočíta.
5. **Pohyb:** robot je holonómny, ide ľubovoľným smerom bez otáčania. Bezpečnostný filter kontroluje
   prekážky v smere pohybu, nech je to ktorýkoľvek.
6. **Dôkaz:** nezávislý rozhodca so skutočnou mapou meria kolízie a odstupy. Na 40 náhodných
   rozloženiach (20 v zariadenej izbe, 20 s blokmi): **40/40 úspešne, 0 kolízií**, najmenší odstup
   od prekážky 16 cm, robot sa ani raz neotočil (0,0°) a zastaví do 5 cm od cieľa.
