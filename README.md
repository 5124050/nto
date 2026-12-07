# Обследование ЛЭП квадрокоптером

## Содержание

1. [Состав репозитория](#состав-репозитория)
2. [Требования](#требования)
3. [Пошаговый запуск](#пошаговый-запуск)
4. [Запуск без ROS](#запуск-без-ros)
5. [Как это работает](#как-это-работает)
6. [Формат `/insulators`](#формат-insulators)
7. [Эталонное описание мира](#эталонное-описание-мира)
8. [Параметры](#параметры)
9. [Проверка и тесты](#проверка-и-тесты)
10. [Соответствие критериям](#соответствие-критериям)
11. [Диагностика](#диагностика)
12. [Ограничения](#ограничения)
13. [Видео демонстрации работы](#видео-демонстрации-работы)

---

## Состав репозитория

```
nto/
├── README.md                        этот файл
├── insulator_vision/                catkin-пакет ROS 1
│   ├── config/mission.yaml          параметры миссии
│   ├── launch/                      launch-файлы
│   ├── scripts/
│   │   ├── inspector_node           нода распознавания
│   │   ├── flight_inspector_node.py полётная нода
│   │   └── run_mission.py           единый запуск обеих нод
│   ├── insulator_vision/            библиотека: детектор, геометрия, реестр
│   ├── webapp/                      веб-приложение (Python + HTML/JS)
│   ├── insulator_msgs/              опциональные типизированные сообщения
│   └── tests/                       тесты распознавания и геометрии
└── NTO/                             Gazebo-часть
    ├── setup_clover_simulation.py   настройка карты, мира, камеры и моделей
    ├── lep_spawner.py               генератор случайного мира ЛЭП
    ├── LEP/                         модель решётчатой опоры
    ├── ISOLCH/                      чёрный изолятор
    ├── ISOLKR/                      коричневый изолятор
    ├── ISOLKO/                      красный изолятор
    └── SINIIKVADRAT/                синяя табличка лицевой стороны
```

Пакет `insulator_vision` собирается catkin как обычный ROS 1 пакет. Пакет
`insulator_msgs` лежит внутри и нужен только при `~use_typed_msg:=true`;
по умолчанию результаты публикуются как JSON в `std_msgs/String`.

---

## Требования

* Образ **Clover 5** (Ubuntu 20.04, ROS Noetic, Gazebo 11, PX4 SITL) или
  DevContainer из официальной документации Clover.
* Python 3.8+.
* `python3-opencv`, `python3-numpy`, `python3-yaml` — в образе Clover уже есть.
* Для запуска без ROS: `pip install -r insulator_vision/requirements.txt`.

Официальная установка образа и DevContainer:
<https://clover.klever-doc.tech/ru/simulation_vm.html>.

Все команды ниже выполняются **в образе Clover** (пользователь `clover`,
рабочее пространство `~/catkin_ws`).

---

## Пошаговый запуск

### Шаг 1. Клонирование репозитория

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/5124050/nto.git nto
cd nto
```

В рабочем пространстве появится пакет
`~/catkin_ws/src/nto/insulator_vision` — catkin найдёт его при сборке.

### Шаг 2. Настройка симулятора

Скрипт `NTO/setup_clover_simulation.py`:

1. генерирует карту ArUco **12 × 12** (маркеры 0.33 м, шаг 0.8 м, нижний левый
   угол в начале координат);
2. генерирует текстуры маркеров, material-скрипт и мир `clover_aruco.world`;
3. копирует модели ЛЭП в `~/catkin_ws/src/sitl_gazebo/models`;
4. добавляет фронтальную камеру в `clover4.xacro`;
5. добавляет статический TF `base_link → front_camera_optical`;
6. включает ArUco и VPE в `clover.launch` и указывает ему карту `aruco_map.txt`.
   VPE нужен, потому что EKF2 в прошивке Clover использует vision position
   и vision height.

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash

python3 ~/catkin_ws/src/nto/NTO/setup_clover_simulation.py
```

Скрипт идемпотентный: повторный запуск обновляет блоки, помеченные
`BEGIN/END insulator_vision`.

Проверить результат:

```bash
head -5 ~/catkin_ws/src/clover/aruco_pose/map/aruco_map.txt
ls ~/catkin_ws/src/sitl_gazebo/models/LEP
rostopic list | grep front_camera     # после запуска симулятора
```

### Шаг 3. Сборка

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

Если `catkin_make` не находит `insulator_msgs` — это не критично, пакет
опциональный. Для сборки типизированных сообщений:

```bash
catkin_make --pkg insulator_msgs
```

### Шаг 4. Запуск симулятора Gazebo

```bash
source ~/catkin_ws/devel/setup.bash
rm -rf ~/.gazebo/paging
roslaunch clover_simulation simulator.launch
```

`simulator.launch` из Clover использует мир
`clover_simulation/resources/worlds/clover_aruco.world`, который сгенерировал
скрипт на шаге 2. Поэтому отдельно указывать мир не нужно.

Должны запуститься:

* Gazebo с полем ArUco-маркеров;
* PX4 SITL и MAVROS;
* нижняя камера (`/main_camera/image_raw`) для навигации;
* фронтальная камера (`/front_camera/image_raw`) для осмотра опор;
* сервисы Clover `navigate`, `get_telemetry`, `land`.

### Шаг 5. Генерация мира ЛЭП

В новом терминале:

```bash
source ~/catkin_ws/devel/setup.bash
python3 ~/catkin_ws/src/nto/NTO/lep_spawner.py
```

Скрипт случайно размещает **3 опоры**, **12 изоляторов** и **8 проводов**
(2 пролёта × 4 провода) внутри карты ArUco и сохраняет эталон:

```
~/Desktop/lep_gt_spawned.json
```

Пример вывода:

```
Layout: yaw=137.4 deg, d12=3.82, d23=4.71
Ground truth saved: /home/clover/Desktop/lep_gt_spawned.json
Done. 3 poles, 12 insulators, 3 squares, 8 wires.
```

Если нужен другой мир — просто запустите `lep_spawner.py` ещё раз: старые
модели удаляются по именам и создаются заново.

### Шаг 6. Запуск миссии

Вариант A — одной командой (рекомендуется):

```bash
source ~/catkin_ws/devel/setup.bash
python3 ~/catkin_ws/src/nto/insulator_vision/scripts/run_mission.py \
    --config ~/catkin_ws/src/nto/insulator_vision/config/mission.yaml
```

Скрипт запускает:

* `insulator_vision/inspector_node` — распознавание;
* `insulator_vision/flight_inspector_node.py` — полёт и обследование.

Полётная нода **ждёт команду `start`** из веб-приложения (параметр
`auto_start: false`). Это нужно, чтобы кнопка «Старт» действительно управляла
миссией.

Вариант B — вручную в двух терминалах:

```bash
rosrun insulator_vision inspector_node
```

```bash
rosrun insulator_vision flight_inspector_node.py \
    _auto_start:=false _control_topic:=/mission/control
```

Запуск без веб-приложения (сразу):

```bash
rosrun insulator_vision flight_inspector_node.py _auto_start:=true
```

Ручная команда старта:

```bash
rostopic pub -1 /mission/control std_msgs/String "data: 'start'"
```

### Шаг 7. Веб-приложение

В новом терминале:

```bash
source ~/catkin_ws/devel/setup.bash
python3 ~/catkin_ws/src/nto/insulator_vision/webapp/server.py --port 8080
```

Откройте <http://localhost:8080> и нажмите **Старт**.

Кнопки:

| Кнопка | Действие |
|:--|:--|
| **Старт** | публикует `start` в `/mission/control`; полётная нода взлетает и начинает облёт. Во время миссии кнопка недоступна |
| **Стоп** | публикует `stop`; обследование прерывается, дрон садится на текущем месте |
| **Kill switch** | публикует `kill`; обследование прерывается, дрон дизармится |

Карта и список обновляются автоматически из `/insulators`; границы карты
берутся из `/aruco_map/map` (`aruco_pose/MarkerArray`).

### Шаг 8. Просмотр результатов

```bash
rostopic echo /insulators
```

Или в браузере — на карте и в списке веб-приложения. После посадки полётная
нода публикует итоговый снимок всех найденных изоляторов.

---

## Запуск без ROS

Проверить распознавание на изображении или видео можно без ROS и Gazebo:

```bash
cd ~/catkin_ws/src/nto/insulator_vision
pip install -r requirements.txt

python3 -m insulator_vision.cli path/to/frame.png --out out.png --json out.json
python3 -m insulator_vision.cli path/to/video.mp4 --out out.mp4 --no-display
python3 demo.py
```

Веб-интерфейс в демо-режиме (без ROS):

```bash
python3 webapp/server.py --mock --port 8080
```

---

## Как это работает

### 1. Расширенная карта ArUco

`setup_clover_simulation.py` вызывает `aruco_pose/genmap.py` и создаёт карту
`12 × 12` с маркерами 0.33 м и шагом 0.8 м. Карта покрывает:

* точку взлёта и посадки;
* всю зону размещения ЛЭП (опоры, изоляторы, провода);
* маршруты облёта и возврата.

Мир Gazebo генерируется **из того же файла карты**: идентификаторы, размеры и
координаты маркеров совпадают. Нижняя камера и `aruco_pose` используют эту
карту для навигации.

### 2. Вторая камера и TF

В `clover4.xacro` добавляется:

* камера `front_camera` с разрешением 640 × 480, 30 Гц, FOV 60°;
* топики `/front_camera/image_raw` и `/front_camera/camera_info`;
* TF `base_link → front_camera_optical` (оптическая система: x вправо,
  y вниз, z вперёд).

Нижняя камера Clover (`/main_camera/image_raw`) продолжает работать
одновременно и используется для ArUco-навигации.

### 3. Распознавание изоляторов

`insulator_vision/detector.py`:

1. строит маску насыщенных и тёмных пикселей;
2. выполняет морфологические операции;
3. фильтрует компоненты по площади, вытянутости, заполнению и выпуклости;
4. классифицирует цвет по HSV:

| Цвет | Состояние | Код |
|:--|:--|:--|
| Чёрный | Исправен | `ok` |
| Коричневый | Износ | `wear` |
| Красный | Дефект | `defect` |

`pylon.py` группирует изоляторы по опорам, находит синюю табличку и нумерует
изоляторы:

* спереди: `1` — верх-право, `2` — верх-лево, `3` — низ-лево, `4` — низ-право;
* сзади: номера зеркальны, но физически те же.

Нумерация не зависит от положения дрона: она привязана к лицевой стороне,
отмеченной синей табличкой.

### 4. Координаты опоры

`geometry.py` оценивает центр основания опоры по кадру:

* расстояние — по видимой высоте изоляторов (0.15 м). Это устойчивый признак:
  при взгляде на опору сбоку горизонтальный размах траверс схлопывается почти
  в ноль и раньше давал ошибочную глубину в десятки метров;
* направление — по пикселю и `camera_info`;
* перевод в `aruco_map` — через TF.

`registry.py` накапливает наблюдения. Новая опора создаётся только после
`confirm_hits` (по умолчанию 2) согласованных кадров, поэтому одиночный выброс
глубины не превращается в новую `pylon_N`. Пара **(pylon_id, number)**
обновляет запись, а координаты одной опоры сглаживаются EMA.

### 5. Полёт

`flight_inspector_node.py`:

1. ждёт `start` (или `auto_start:=true`);
2. взлетает один раз;
3. сканирует карту по расширяющейся сетке;
4. для каждой найденной опоры подлетает на `inspect_offset` метров и зависает
   на `hover_time` секунд;
5. принимает наблюдения из `/insulators`;
6. по завершении возвращается в `start_pos`, садится и публикует итог;
7. по `stop` — садится на текущем месте, по `kill` — дизармится.

За миссию выполняется не более одного взлёта и одной посадки.

### 6. Веб-приложение

`webapp/server.py` — HTTP-сервер без внешних зависимостей:

* `GET /api/state` — снимок состояния;
* `GET /api/stream` — SSE-обновления;
* `POST /api/mission` — команды `start`, `stop`, `kill`;
* `--mock` — демо-данные без ROS.

В ROS-режиме сервер подписывается на `/insulators`, `/aruco_map/map` и публикует
команды в `/mission/control`. Каждый снимок `/insulators` считается полным
состоянием: список опор и изоляторов заменяется, поэтому старые дубли не
накапливаются в интерфейсе.

---

## Формат `/insulators`

`std_msgs/String` с JSON (тип сообщения команда выбирает самостоятельно):

```json
{
  "stamp": 1795812607.4,
  "frame_id": "aruco_map",
  "count": 12,
  "insulators": [
    {
      "pylon_id": "pylon_1",
      "x": 2.31,
      "y": -0.44,
      "number": 1,
      "color": "black",
      "status": "ok",
      "confidence": 0.96
    }
  ],
  "pylons": [
    {
      "pylon_id": "pylon_1",
      "x": 2.31,
      "y": -0.44,
      "numbering": "front",
      "insulators": [
        {"number": 1, "color": "black", "status": "ok", "confidence": 0.96}
      ]
    }
  ]
}
```

Для каждого изолятора передаются:

* уникальный в рамках миссии `pylon_id`;
* координаты центра основания опоры `(x, y)` в `aruco_map`;
* номер `1…4`;
* цвет `black | brown | red`;
* состояние `ok | wear | defect`.

Пара `pylon_id + number` однозначно определяет объект. Повторное наблюдение
обновляет запись.

Опционально можно включить типизированный топик:

```bash
rosrun insulator_vision inspector_node _use_typed_msg:=true
```

Типы: `insulator_msgs/Insulator` и `insulator_msgs/InsulatorArray`.

---

## Эталонное описание мира

`lep_spawner.py` сохраняет `~/Desktop/lep_gt_spawned.json`:

```json
{
  "poles": [
    {
      "id": 1,
      "position": [3.12, 4.55],
      "front_yaw": 0.84,
      "insulators": [
        {"id": 1, "color": "black", "state": "ok"},
        {"id": 2, "color": "brown", "state": "wear"},
        {"id": 3, "color": "red", "state": "defect"},
        {"id": 4, "color": "black", "state": "ok"}
      ]
    }
  ],
  "wires": [],
  "map_bounds": {"min_x": 0.8, "max_x": 8.0, "min_y": 0.8, "max_y": 8.0}
}
```

`front_yaw` — направление нормали лицевой стороны (синей таблички) в
`aruco_map`, радианы. ROS-нода **не читает** этот файл: координаты, цвета и
состояния определяются только по изображению и TF.

Проверка результатов:

```bash
python3 - <<'PY'
import json
gt = json.load(open('/home/clover/Desktop/lep_gt_spawned.json'))
for p in gt['poles']:
    print(p['id'], p['position'], p['front_yaw'])
    for i in p['insulators']:
        print('  ', i)
PY
```

---

## Параметры

### `config/mission.yaml` → `inspector_node`

| Параметр | По умолчанию | Смысл |
|:--|:--|:--|
| `image_topic` | `/front_camera/image_raw` | фронтальная камера |
| `camera_info_topic` | `/front_camera/camera_info` | внутренние параметры |
| `output_topic` | `/insulators` | топик результатов |
| `map_frame` | `aruco_map` | система координат карты |
| `min_confidence` | `0.35` | порог уверенности |
| `publish_period` | `0.5` | период публикации, с |
| `publish_image` | `false` | публиковать размеченный кадр |
| `merge_distance` | `0.6` | радиус объединения наблюдений одной опоры, м |
| `ema_alpha` | `0.5` | коэффициент сглаживания координат |
| `stale_after` | `3.0` | время жизни неподтверждённого наблюдения, с |
| `confirm_hits` | `2` | сколько согласованных кадров подтверждают новую опору |

### `config/mission.yaml` → `flight_inspector_node`

| Параметр | По умолчанию | Смысл |
|:--|:--|:--|
| `mavros_wait` | `20` | ожидание `/mavros/state`, с |
| `takeoff_alt` | `2.5` | высота взлёта, м |
| `inspect_alt` | `2.0` | высота облёта, м |
| `hover_time` | `3.0` | зависание у опоры, с |
| `min_confidence` | `0.35` | порог уверенности |
| `arrival_tol` | `0.4` | допуск прибытия, м |
| `start_pos` | `[0,0,0]` | точка старта/посадки |
| `map_min_x/max_x` | `1.0/7.8` | границы поиска по X |
| `map_min_y/max_y` | `1.0/7.8` | границы поиска по Y |
| `search_step` | `3.0` | шаг сетки поиска, м |
| `search_patience` | `20` | шагов без новых опор до остановки |
| `inspect_offset` | `2.0` | дистанция осмотра, м |
| `auto_start` | `false` | не ждать кнопку «Старт» |
| `control_topic` | `/mission/control` | топик команд миссии |

Если карта ArUco другого размера — поменяйте `map_min_*`/`map_max_*`.
`lep_spawner.py` пишет фактическое `map_bounds` в эталонный JSON.

### Быстрая подстройка распознавания

Пороги собраны в `DetectorConfig` и `ColorClassifier`. Если в вашем мире цвета
выглядят иначе:

1. снимите кадр с фронтальной камеры;
2. запустите `python3 -m insulator_vision.cli frame.png --json out.json`;
3. посмотрите поля `hsv` и `lab`;
4. поправьте `black_v_max`, `black_s_max`, `min_sat`, `red_hue_max`,
   `brown_hue_max`.

Если изолятор не находится — уменьшите `min_area_frac`; если ловятся тени —
увеличьте `min_solidity` и `min_aspect`.

---

## Проверка и тесты

```bash
cd ~/catkin_ws/src/nto/insulator_vision

python3 tests/test_recognition.py -n 100
python3 tests/test_geometry.py
python3 tests/test_registry.py
```

Ожидаемый вывод распознавания:

```
Синтетические сцены: 100/100 полностью верных
Изоляторы по цвету/статусу: 400/400
Референсное изображение: OK -> {1: 'black', 2: 'brown', 3: 'red', 4: 'black'}
ИТОГ: OK
```

Тест ROS-ноды на заглушках:

```bash
python3 tests/test_ros1_node.py
```

Демонстрация без ROS:

```bash
python3 demo.py
```

---

## Соответствие критериям

| Пункт | Что сделано | Где |
|:--|:--|:--|
| 1 | Образ Clover 5 (VMware/UTM/DevContainer) | раздел «Требования» |
| 2.1 | Пошаговая инструкция, скрипты настройки, клонирование | этот README, `NTO/setup_clover_simulation.py` |
| 2.2 | Карта ArUco 12×12, мир генерируется из неё | `setup_clover_simulation.py` |
| 2.3 | Вторая камера, два топика, TF optical | `setup_clover_simulation.py` |
| 3.1 | Решётчатая опора: 4 стойки, 2 яруса, раскосы, узлы, основание, материалы | `NTO/LEP` |
| 3.2 | 8 проводов (2 пролёта × 4) | `lep_spawner.py` |
| 3.3 | 12 изоляторов 0.15 × 0.1 м, три цвета | `NTO/ISOL*` |
| 4.1 | Случайные 3 опоры, расстояния 5–10 м и ≥1 м, границы карты | `lep_spawner.py` |
| 4.2 | Случайные цвета, в каждом мире есть все три | `lep_spawner.py` |
| 4.3 | Эталонный JSON с координатами, `front_yaw`, номерами, цветами и состояниями | `~/Desktop/lep_gt_spawned.json` |
| 5.1 | Облёт всех опор, поиск по сетке | `flight_inspector_node.py` |
| 5.2 | Координаты центра основания по изображению и TF | `geometry.py` |
| 5.3 | Привязка к опоре, номер, цвет, состояние | `detector.py`, `pylon.py`, `registry.py` |
| 5.4 | Один взлёт и одна посадка | `flight_inspector_node.py` |
| 5.5 | Возврат в `start_pos` и посадка | `flight_inspector_node.py` |
| 5.6 | Публикация в `/insulators` | `ros1_node.py`, `flight_inspector_node.py` |
| 6.1 | Старт / Стоп / Kill switch | `webapp/`, `flight_inspector_node.py` |
| 6.2 | 2D-карта с опорами, номерами и состояниями | `webapp/static/app.js` |
| 6.3 | Список изоляторов с координатами и состояниями | `webapp/static/app.js` |
| 7 | Видео прохождения миссии | приложено к ответу |

---

## Диагностика

**Нет топиков `/front_camera/*`.**

```bash
source ~/catkin_ws/devel/setup.bash
python3 ~/catkin_ws/src/nto/NTO/setup_clover_simulation.py
cd ~/catkin_ws && catkin_make && source devel/setup.bash
rm -rf ~/.gazebo/paging
roslaunch clover_simulation simulator.launch
rostopic list | grep front_camera
```

**Камера есть, но TF не находится.**

```bash
rosrun tf tf_echo base_link front_camera_optical
```

Должен быть статический TF. Если его нет — проверьте, что
`setup_clover_simulation.py` добавил блок в
`~/catkin_ws/src/clover/clover/launch/clover.launch`.

**ArUco не видит карту.**

```bash
ls -l ~/catkin_ws/src/clover/aruco_pose/map/aruco_map.txt
rostopic echo -n1 /aruco_map/map
```

`/aruco_map/map` — это `aruco_pose/MarkerArray`, а не `nav_msgs/OccupancyGrid`.
Если топик пуст, ArUco-нода не запущена или не видит маркеры: проверьте
`rostopic list | grep aruco`, `/main_camera/image_raw` и `clover.launch`.

Мир Gazebo должен быть `clover_aruco.world`; он генерируется скриптом
настройки.

**Дрон армится, но не взлетает, в логе `primary EKF changed ... (filter fault)`
и `Takeoff detected`.**

`Takeoff detected` в PX4 — не доказательство реального взлёта. Если EKF
потерял оценку, OFFBOARD-контроллер не выдаёт тягу, и дрон остаётся на земле.
В симуляторе Clover EKF2 настроен на vision position/height, поэтому проверьте:

```bash
rostopic echo -n1 /mavros/local_position/pose
rostopic echo -n1 /mavros/local_position/velocity_local
rostopic echo -n1 /mavros/estimator_status
rostopic echo -n1 /mavros/vision_pose/pose
rostopic hz /main_camera/image_raw
```

`x/y/z` и `vx/vy/vz` должны быть конечными числами, `filter_fault_flags`
должен быть `0`, а `/mavros/vision_pose/pose` — идти с частотой камеры.
Если `vision_pose` пуст, включите `aruco_vpe=true` (это делает
`setup_clover_simulation.py`) и убедитесь, что карта ArUco реально
распознаётся: `rosrun tf tf_echo map aruco_map`.

Если ArUco уже работает, но EKF всё равно падает в fault, проверьте
`rostopic hz /mavros/imu/data` и `/clock`, а также real-time factor Gazebo.
На слабой VM задайте `PX4_SIM_SPEED_FACTOR` равным фактическому real-time
factor (например, `0.5`) и при необходимости `maintain_camera_rate:=true`.

**Миссия не начинается после «Старт».**

Проверьте, что полётная нода запущена и подписана на `/mission/control`:

```bash
rostopic info /mission/control
rostopic pub -1 /mission/control std_msgs/String "data: 'start'"
```

Если `auto_start: true`, кнопка не нужна — дрон взлетает сразу.

**В веб-интерфейсе много одинаковых опор.**

Раньше глубина считалась по горизонтальному размаху изоляторов: при взгляде
сбоку он схлопывался, и одна опора превращалась в десятки `pylon_N`. Теперь
глубина считается по высоте изоляторов, а новая опора подтверждается двумя
согласованными кадрами. Дубли от старого запуска не исчезнут сами: реестр
хранится в памяти процессов, поэтому перезапустите `run_mission.py` и
веб-сервер.

**Дрон выходит за карту.** Уменьшите `map_min_*`/`map_max_*` в
`config/mission.yaml` или перегенерируйте карту большего размера.

**Чёрные изоляторы не появляются.** В старых копиях репозитория файл
`NTO/ISOLCH/ISOLCH.sdf` мог быть повреждён. В этом репозитории он исправлен;
удалите кэш Gazebo `rm -rf ~/.gazebo/paging` и перезапустите симулятор.

---

## Ограничения

* Для уверенной нумерации нужны обе колонки изоляторов в кадре; при сильном
  ракурсе часть изоляторов может быть закрыта — запись обновится на следующем
  кадре.
* Синяя табличка должна быть различима: по ней определяется лицевая сторона.
* Оценка координат по кадру — вспомогательная; основную навигацию даёт
  ArUco-карта.
* Скрипт настройки рассчитан на стандартный образ Clover с
  `~/catkin_ws/src/clover` и `~/catkin_ws/src/sitl_gazebo`.
* `lep_spawner.py` сохраняет эталон в `~/Desktop/lep_gt_spawned.json`.

---

## Видео демонстрации работы

https://drive.google.com/file/d/1Uj42JnASwYAxvvsk5NuVz9CSnkMjAqFF/view?usp=drive_link