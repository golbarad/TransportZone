# Clover 4 в мире polygon

В `src/clover` находятся исходники COEX Clover 4. Пакет `clover_simulation` запускает службы симулятора, а `clover_description` содержит модель, камеру и дальномер. В `src/polygon_clover` находятся настройки камеры для полигона и ROS-узел чтения QR-кодов. [Штатная модель](src/clover/clover_description/urdf/clover/clover4.xacro) · [Модель для полигона](src/polygon_clover/urdf/clover4.xacro)

### Структура исходников

```text
clover_workspace/src/
├── clover/
├── polygon_clover/
│   ├── launch/clover.launch
│   ├── scripts/read_qr.py
│   └── urdf/clover4.xacro
├── ros_led/
├── mav_comm/
├── PX4-Autopilot -> /opt/PX4-Autopilot
├── sitl_gazebo   -> /opt/PX4-Autopilot/Tools/sitl_gazebo
└── mavlink       -> /opt/PX4-Autopilot/mavlink
```

`clover` закреплён как Git-подмодуль на ревизии `dd9de115`. Каталоги `ros_led` и `mav_comm` отведены под локальные копии исходников. Три ссылки рассчитаны на Linux с PX4 в `/opt/PX4-Autopilot`. На Windows при `core.symlinks=false` Git показывает эти ссылки как файлы с путями.

### Подключение к запущенному полигону

В подготовленной среде ROS Noetic с Clover и PX4 SITL откройте второй терминал того же ROS master. Для структуры с корнем `/root/workspace` выполните

```bash
source /root/workspace/clover_workspace/devel/setup.bash
source /root/workspace/catkin_workspace/devel/local_setup.bash
roslaunch polygon_clover clover.launch
```

В текущем мире Gazebo появится модель `clover`. Узел `aruco_detect` использует словарь `DICT_4X4_250` и карту `polygon/config/nto_map.txt`. Узел `qr_reader` читает кадры `/main_camera/image_raw_throttled` и публикует текст распознанных QR-кодов, например `CNT-1827`. Для чтения используется установленный `pyzbar` или QR-декодер OpenCV. [Файл запуска](src/polygon_clover/launch/clover.launch)

### Камера и дальномер

| Параметр нижней камеры `main_camera` | Штатный Clover 4 | Полигон |
|---|---:|---:|
| Разрешение, пиксели | 320 × 240 | 1600 × 1200 |
| Заданная частота кадров | 40 Гц | 20 Гц |
| Горизонтальный угол обзора | 120° | 120° |

Камера смотрит вертикально вниз. При расстоянии от камеры до крышки контейнера 1–1,5 м QR-код со стороной 35 см занимает около 162–108 пикселей по ширине. На дальней границе это 3,7 пикселя на ячейку QR. Частота 20 Гц ограничивает нагрузку на рендеринг. Штатный дальномер публикует расстояние до поверхности под коптером в метрах.

На расчётных кадрах из PNG-текстур мира OpenCV прочитал 80 напольных меток, посадочную метку 120 и все 8 QR-кодов. Проверка охватила высоты 1, 1,25 и 1,5 м при поворотах камеры в плане на 0° и 37°. Для проверки использовалась проекция вертикальной камеры.

Для проверки в Gazebo поместите коптер над контейнером с напольной меткой в поле зрения. На высотах 1 и 1,5 м проверьте расстояние, идентификатор метки и строку контейнера. Каждая команда читает одно сообщение.

```bash
rostopic echo -n 1 /rangefinder/range/range
rostopic echo -n 1 /aruco_detect/markers/markers
rostopic echo -n 1 /qr_reader/codes
```

Изображение доступно в `rqt_image_view` по теме `/main_camera/image_raw`, калибровка — в `/main_camera/camera_info`.
