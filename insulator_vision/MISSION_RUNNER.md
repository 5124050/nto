# Миссия облёта ЛЭП — единый запуск

Скрипт `scripts/run_mission.py` поднимает обе ROS-ноды проекта:

* `insulator_vision/inspector_node` — компьютерное зрение (публикует `/insulators`);
* `insulator_vision/flight_inspector_node.py` — полётная нода (авто-поиск опор
  через MAVROS, итог публикует в `/insulators` после посадки).

## Что делает скрипт

1. Ждёт появления ROS master (или поднимает `roscore` с флагом `--roscore`).
2. Ждёт появления `/mavros/state` (Gazebo + Clever/PX4).
3. Запускает `inspector_node` с параметрами из `config/mission.yaml`.
4. Через 1.5 с запускает `flight_inspector_node.py`.
5. Следит за процессами: упавшие перезапускает (кроме полётной ноды по
   умолчанию — чтобы не было повторных взлётов).
6. При штатном завершении полётной ноды гасит обе ноды и, если поднимал,
   `roscore`.

## Быстрый запуск

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash

# 1. Мир Gazebo
roslaunch <ваш_мир> world.launch
# 2. Clever / PX4 + MAVROS
roslaunch clover clover.launch

# 3. Миссия
python3 ~/catkin_ws/src/insulator_vision/scripts/run_mission.py \
    --config ~/catkin_ws/src/insulator_vision/config/mission.yaml

# С автоматическим roscore:
python3 ... --roscore
```

## Флаги

| Флаг | Значение |
|:--|:--|
| `--config PATH` | YAML с параметрами (по умолчанию `config/mission.yaml`) |
| `--no-restart` | Не перезапускать упавшие ноды |
| `--roscore` | Поднять `roscore`, если он не запущен |

---

## Все параметры конфигурации

Файл `config/mission.yaml` — три секции: `vision`, `flight`, `nodes`.
Все значения прокидываются в ноды как приватные параметры (`_имя:=значение`)
и могут быть переопределены вручную через `rosrun`.

### `vision` → `inspector_node`

| Параметр | Тип | По умолчанию | Смысл |
|:--|:--|:--|:--|
| `image_topic` | string | `/front_camera/image_raw` | Топик фронтальной камеры |
| `camera_info_topic` | string | `/front_camera/camera_info` | Внутренние параметры камеры |
| `output_topic` | string | `/insulators` | Куда публиковать наблюдения |
| `map_frame` | string | `aruco_map` | Система координат карты |
| `min_confidence` | float | `0.35` | Порог уверенности зрения |
| `publish_period` | float | `0.5` | Период публикации, с |
| `publish_image` | bool | `false` | Публиковать размеченный кадр |

### `flight` → `flight_inspector_node.py`

| Параметр | Тип | По умолчанию | Смысл |
|:--|:--|:--|:--|
| `mavros_wait` | float | `20` | Ожидание `/mavros/state`, с |
| `takeoff_alt` | float | `2.5` | Высота взлёта, м |
| `inspect_alt` | float | `2.0` | Высота облёта/поиска, м |
| `hover_time` | float | `3.0` | Зависание у опоры, с |
| `min_confidence` | float | `0.35` | Порог уверенности для приёма наблюдений |
| `arrival_tol` | float | `0.4` | Допуск прибытия в точку, м |
| `start_pos` | list[float] | `[0,0,0]` | Точка старта/посадки |
| `search_step` | float | `3.0` | Шаг расширяющейся сетки поиска, м |
| `search_radius` |