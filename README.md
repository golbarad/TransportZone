# Запуск B1 и B2 на виртуальной машине Clover


```bash
cd ~/TransportZone
sudo docker build --target simulator -t nto_gazebo:full .
```

##  Создание и запуск контейнера

После успешной сборки запустить контейнер

```bash
cd ~/TransportZone
ws=/workspace/catkin_workspace
mkdir -p results/{reports,ground_truth}

sudo docker run -d --rm --init --name nto_full --hostname "$(hostname)" \
  -e DISPLAY="$DISPLAY" -e XAUTHORITY=/tmp/clover.xauth -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  --mount "type=bind,src=${XAUTHORITY:-$HOME/.Xauthority},dst=/tmp/clover.xauth,readonly" \
  -v "$PWD/catkin_workspace/start_b1.sh:$ws/start_b1.sh:ro" \
  -v "$PWD/catkin_workspace/start_b2.sh:$ws/start_b2.sh:ro" \
  -v "$PWD/catkin_workspace/takeoff.sh:$ws/takeoff.sh:ro" \
  -v "$PWD/results/reports:$ws/src/polygon/reports" \
  -v "$PWD/results/ground_truth:$ws/src/polygon/ground_truth" \
  --entrypoint sleep nto_gazebo:full infinity
```

##Запуск мира B1

```bash
sudo docker exec -it nto_full bash start_b1.sh seed
```

Получение скорости платформы в м/с.
```bash
sudo docker exec -it nto_full bash -c 'source /opt/ros/noetic/setup.bash && exec rostopic echo /platform/speed'
```

### Демонстрационный полёт B1
```bash
sudo docker exec -it nto_full bash takeoff.sh
```

## Запуск автономной миссии B2

Запустить миссию в уже открытом мире B1 с **тем же `seed`**.
```bash
sudo docker exec -it nto_full bash start_b2.sh 42
```
Миссия выполняется автономно. После сообщения `MISSION SUMMARY` откройте отчёт в свободном терминале ВМ.
```bash
cat ~/TransportZone/results/reports/report_42.csv
```
Эталонные координаты B1 сохранены в `~/TransportZone/results/ground_truth/ground_truth_42.csv`.

## Изображение с камеры

**Распознанные метки ArUco**
```bash
sudo docker exec -d nto_full bash -c 'source /opt/ros/noetic/setup.bash && exec rosrun rqt_image_view rqt_image_view /aruco_detect/debug'
```

**Разметка грузов и QR-кодов во время обследования**
```bash
sudo docker exec -d nto_full bash -c 'source /opt/ros/noetic/setup.bash && exec rosrun rqt_image_view rqt_image_view /mission_debug/image'
```