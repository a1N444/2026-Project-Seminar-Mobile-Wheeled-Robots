# Практическая работа 5. SLAM

Вариант 7. TurtleBot3 Burger объезжает цифры 0 и 7 на площадке 6 × 6 м. Сцена и эталонная карта взяты из четвёртой практики. Эталон нужен для сравнения карт в ноутбуке.

## Сборка

Команды для Bash в контейнере курса с ROS 2 Jazzy и Webots R2025a. Подключи папку practices этой рабочей копии как ~/practices_ws/src.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/practices_ws
colcon build --base-paths src/practice-05 --symlink-install
source install/setup.bash
cd src/practice-05
```

## Запуск

```bash
ros2 launch slam_practice run.launch.py experiment:=standard_0 bags_dir:=bags-repeat
```

| `experiment` | `encoderNoise`, рад | Конфигурация |
| --- | ---: | --- |
| `standard_0` | 0 | Стандартная |
| `standard_002` | 0.02 | Стандартная |
| `standard_01` | 0.1 | Стандартная |
| `tuned_0` | 0 | Подобранная |

Для повторения запусти команду по одному разу для каждой строки. По умолчанию открываются Webots и RViz, а записи идут в `bags`. В команде выше указана новая папка для повторных прогонов. Для запуска на виртуальном дисплее добавь перед командой `xvfb-run -a`, а в конец добавь `gui:=false use_rviz:=false`.

Все запуски начинаются из позы `(2 м, 0 м, π/2 рад)`. Узел движения публикует команды `0.2 м/с` и `0.1 рад/с` в `/cmd_vel`. После четырёх кругов по истинной траектории робот останавливается. Launch закрывает запись после получения следующей карты.

## Настройки и запись

В стандартном YAML из примера курса изменены `base_frame` на `base_link`, `resolution` на 0.01 м и `max_laser_range` на 3.5 м под LDS-01. Для всех узлов, которым нужны часы ROS, включено время симуляции.

Подобранные параметры в `slam_tuned.yaml` отличаются от стандартных.

- `minimum_travel_distance` и `minimum_travel_heading` — оба 0.25.
- `correlation_search_space_dimension` — 0.1, `correlation_search_space_smear_deviation` — 0.02.
- `coarse_search_angle_offset` — 0.05238, `coarse_angle_resolution` — 0.01746.
- `do_loop_closing` и `use_response_expansion` — оба `false`.

В MCAP записываются три топика.

- `/clock` — время симуляции.
- `/tf` — истинная поза `world → base_link_gt`, колёсная одометрия `odom → base_link` и поправка SLAM `map → odom`.
- `/map` — сетка занятости SLAM.

## Ноутбук

В окружении курса используются `rosbag2_py`, MCAP, NumPy, Matplotlib, Pillow и PyYAML. Из папки практики и в терминале с окружением ROS:

```bash
python3 -m venv --system-site-packages ~/.venvs/slam
source ~/.venvs/slam/bin/activate
python -m pip install jupyterlab 'matplotlib-inline<0.2'
jupyter lab analysis/slam.ipynb
```

В [ноутбуке](analysis/slam.ipynb) сохранены графики, таблицы и выводы. Для анализа повторных прогонов поменяй `"bags"` на `"bags-repeat"` в ячейке с `runs`.
