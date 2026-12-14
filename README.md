# TransportZone · запуск задачи 1

Инструкция для Windows, Docker Desktop в режиме Linux-контейнеров и PowerShell.
Задача 1 запускает полигон Gazebo, контроллер платформы, Clover и PX4 SITL.
Дрон остаётся на старте. Автономный полёт и запись отчёта относятся к задаче 2.

## Быстрый запуск с готовыми томами Clover и PX4

В PowerShell из корня `TransportZone` после изменения Dockerfile соберите образ и обновите контейнер.

```powershell
docker compose up -d --build gazebo
docker compose exec gazebo bash start_b1.sh 42
```

Вторую команду выполняйте после успешной сборки. Для задачи 2 укажите `start_b2.sh`.
Камера доступна на [localhost:8081](http://localhost:8081/). Для остановки нажмите **Ctrl+C**.

## Подробная инструкция

| Если у вас… | С чего начать |
|---|---|
| Уже есть настроенный контейнер `nto_gazebo` | [Подключение](#connect), затем [запуск](#launch) |
| Контейнера нет, но тома Clover и PX4 сохранились | [Создание контейнера](#create), затем [первая сборка](#build) |
| Новый компьютер или пустые тома | [Создание контейнера](#create), [перенос томов](#volumes) и [первая сборка](#build) |

<a id="connect"></a>
## 1. Подключение к существующему контейнеру

Запустите Docker Desktop. Откройте **PowerShell** в папке с `docker-compose.yml`.
Замените путь, если проект находится в другом каталоге.

```powershell
Set-Location 'J:\WorkProjects\TransportZone'
docker compose ps -a
```

Если в списке нет `nto_gazebo`, перейдите к [созданию контейнера](#create).
Если у `nto_gazebo` статус `Exited`, выполните `docker compose start gazebo`.
Если статус `Up`, сразу откройте Bash.

```powershell
docker compose exec gazebo bash
```

Равнозначная команда из любого каталога — `docker exec -it nto_gazebo bash`.
Ожидаемое приглашение — `root@…:/workspace/catkin_workspace#`.
Для уже настроенного контейнера переходите к [шагу 5](#launch).

<a id="create"></a>
## 2. Создание и запуск нового контейнера

Выполните в **PowerShell**. Для первой сборки нужен доступ к репозиториям Ubuntu, ROS и Python.

```powershell
Set-Location 'J:\WorkProjects\TransportZone'
docker version
docker compose version
docker compose config --quiet
docker compose build gazebo
```

Дождитесь успешной сборки. Если она завершилась ошибкой, сначала устраните её.
Иначе Docker может использовать старый локальный образ с неполным набором пакетов.
После успешной сборки выполните в **PowerShell** следующие команды.

```powershell
docker compose up -d --no-build gazebo
docker compose ps
docker compose exec gazebo bash
```

Сервис `gazebo` создаёт контейнер `nto_gazebo` из образа `nto_gazebo:noetic`.
Команда контейнера — `sleep infinity`. Статус `Up` означает, что контейнер готов к подключению.
Симуляция запускается отдельно.

<a id="volumes"></a>
## 3. Проверка и перенос Clover и PX4

В **Bash контейнера** проверьте наличие собранных компонентов.

```bash
ls -l /workspace/clover_workspace/devel/setup.bash \
      /workspace/clover_workspace/devel/lib/px4/px4 \
      /workspace/clover_workspace/devel/lib/libgazebo_mavlink_interface.so \
      /workspace/clover_workspace/src/polygon_clover/urdf/clover4.xacro \
      /opt/PX4-Autopilot/package.xml \
      /opt/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/rcS
```

Если все файлы есть, переходите к [шагу 4](#build).

**На чистой машине нужны два подготовленных тома.** Compose подключает папку проекта
`./catkin_workspace` с диска Windows. Для Clover и PX4 он создаёт отдельные Docker-тома
`clover_workspace` и `px4_workspace`. Dockerfile устанавливает зависимости.
Исходники и готовые бинарные файлы в эти тома нужно перенести отдельно.
Папка `clover_workspace` из репозитория автоматически туда не копируется.

### Как перенести готовые тома с рабочего компьютера

1. На рабочем компьютере завершите симуляцию через Ctrl+C. Оставьте контейнер включённым.
   В **PowerShell** из корня проекта создайте архив. Выберите новое имя, если этот файл уже существует.

   ```powershell
   docker compose exec -T gazebo tar -czf /workspace/catkin_workspace/transportzone-volumes.tar.gz -C / workspace/clover_workspace opt/PX4-Autopilot
   ```

2. Скопируйте `catkin_workspace\transportzone-volumes.tar.gz` в папку `catkin_workspace`
   на новом компьютере. Архив содержит оба рабочих каталога Linux вместе с символьными ссылками.
   Храните его отдельно от Git. Используйте архив от доверенного источника.
3. В **Bash нового контейнера** восстановите архив только в пустые тома.

   ```bash
   if [ -z "$(ls -A /workspace/clover_workspace)" ] && [ -z "$(ls -A /opt/PX4-Autopilot)" ]; then
       tar -xzf /workspace/catkin_workspace/transportzone-volumes.tar.gz -C /
   else
       echo 'В томах уже есть данные. Распаковка пропущена.'
   fi
   ```

4. Повторите проверку файлов в начале раздела. Если у вас нет готовых томов или архива,
   потребуется отдельная установка и сборка совместимых версий Clover и PX4 SITL.
   Сборка пакета `polygon` сама по себе эти компоненты не создаёт.

<a id="build"></a>
## 4. Первая сборка пакета polygon

Выполняйте в **Bash контейнера** после подготовки томов.

```bash
cd /workspace/catkin_workspace
source /opt/ros/noetic/setup.bash
source /workspace/clover_workspace/devel/setup.bash
catkin_make -j2
```

После успешной сборки появится `/workspace/catkin_workspace/devel/setup.bash`.
Повторите сборку при изменении `CMakeLists.txt` или копируемых в `devel` модулей Python.

<a id="launch"></a>
## 5. Запуск start_b1.sh

В каждом новом **Bash контейнера** подготовьте окружение. В проверенном томе Clover
относительная ссылка на PX4 ведёт в `/workspace/PX4-Autopilot`, а Docker монтирует
PX4 в `/opt/PX4-Autopilot`. Условие ниже создаёт недостающую ссылку без замены файлов.

```bash
cd /workspace/catkin_workspace
if [ ! -e /workspace/PX4-Autopilot ] && [ ! -L /workspace/PX4-Autopilot ]; then
    ln -s /opt/PX4-Autopilot /workspace/PX4-Autopilot
fi
source /opt/ros/noetic/setup.bash
source /workspace/clover_workspace/devel/setup.bash
source /workspace/catkin_workspace/devel/setup.bash --extend
source /usr/share/gazebo/setup.sh
export GAZEBO_PLUGIN_PATH="/workspace/clover_workspace/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
rospack find polygon
rospack find polygon_clover
rospack find px4
roslaunch --nodes polygon transport_zone.launch
```

Первые три проверки должны вывести пути к пакетам. Последняя выводит список узлов без их запуска.
В списке ожидаются `/gazebo`, `/platform_controller`, `/sitl_0`, `/aruco_detect`, `/aruco_map`.
Если симуляция уже идёт, подключитесь к ней по [шагу 6](#check). Два экземпляра используют одни порты.

### Запуск с графическим клиентом Gazebo

GUI включён для обеих задач. Для видимого окна контейнеру нужен доступ к X-серверу.
Скрипт использует заданный `DISPLAY`. Если он пуст, Gazebo запускается на виртуальном
дисплее Xvfb и окно на рабочем столе Windows не отображается.

```bash
bash start_b1.sh
```

По умолчанию используется seed `42`. Для другого расположения объектов укажите число,
например `bash start_b1.sh 77`. Запуск через Bash не требует `chmod +x`.

Камеру можно посмотреть через браузер. Программный рендеринг может снизить FPS.

При запуске без аргументов скрипт вызывает `start_simulation.py --task 1 --seed 42`,
заново генерирует мир, текстуры и эталонный CSV в папке проекта, затем запускает
`transport_zone.launch`. В терминале появится `Generated seed=42` для стандартного seed.
Оставьте этот терминал открытым.

<a id="check"></a>
## 6. Проверка работы

На Windows откройте [список видеопотоков](http://localhost:8081/)
или [изображение основной камеры](http://localhost:8081/stream?topic=/main_camera/image_raw&type=mjpeg).
Compose перенаправляет порт Windows `8081` на порт `8080` контейнера.

Для проверки ROS откройте **второе окно PowerShell**.

```powershell
docker exec -it nto_gazebo bash
```

В **Bash второго терминала** выполните следующие команды.

```bash
source /workspace/catkin_workspace/devel/setup.bash
rosnode list
timeout 10s rostopic hz /clock
timeout 10s rostopic hz /main_camera/image_raw
rostopic echo -n 1 /mavros/state
```

В норме у обоих топиков появляются строки `average rate`, а в состоянии MAVROS
после подключения PX4 видно `connected: True`. Команда `timeout` завершает замер через 10 секунд.

## 7. Остановка и повторный запуск

1. В первом терминале нажмите **Ctrl+C** один раз. Дождитесь остановки ROS и возврата приглашения Bash.
2. Для нового запуска в этом же терминале повторите команду запуска с нужным seed.
3. Для выхода из Bash введите `exit`. Контейнер продолжит работать в фоне.
4. Чтобы остановить сам контейнер, в **PowerShell** из корня проекта выполните `docker compose stop gazebo`.
   Для следующего запуска вернитесь к [шагу 1](#connect).

**Не используйте `docker compose down -v` для обычной остановки.** Флаг `-v` удаляет тома с Clover и PX4.

## Если запуск прервался

| Сообщение или симптом | Что проверить |
|---|---|
| `Failed to fetch`, `Connection failed`, код 100 при сборке | Проверьте сеть Docker Desktop, повторите `docker compose build gazebo`. Смотрите первую строку `E:` в журнале. |
| `ROS_MASTER_URI: unbound variable` | В том же Bash перед скриптом выполните `source /opt/ros/noetic/setup.bash`. Скрипт включает строгий режим `set -u`. |
| `devel/setup.bash: No such file` | Для пути Clover проверьте тома по шагу 3. Для пути catkin выполните шаг 4. |
| `package 'px4' not found` | Проверьте `readlink -f /workspace/clover_workspace/src/PX4-Autopilot` и наличие `/opt/PX4-Autopilot/package.xml`. Повторите шаг 5 и `rospack profile`. |
| Нет `xvfb-run`, `xacro`, `qrcode` или `egm96-5.pgm` | В PowerShell выполните `docker compose up -d --build gazebo`. Обычный перезапуск сохраняет старый образ. |
| `cannot open display` | Проверьте значение `DISPLAY` внутри контейнера и доступность указанного X-сервера. |
| `$'\r': command not found` | Сохраните скрипт запуска с окончаниями строк LF, затем повторите запуск. |
| `Address already in use` | Проверьте другие терминалы и `rosnode list`. Завершите предыдущую симуляцию через Ctrl+C в её терминале. |
