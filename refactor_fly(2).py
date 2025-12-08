# Рефакторинг скрипта для полета по точкам
# Использование библиотеки pymavlink, pyproj
#
# Автор Верхоглядов Олег Андреевич

import math  # Математические функции (гипотенуза, углы)
import sys

import constant
# Библиотеки
from pymavlink import mavutil, mavwp  # Для связи с дроном по MAVLink
from pyproj import Geod  # Точные геодезические расчеты (WGS84)


# Константы
class constant:
    # Настройки работы программы
    DEFAULT_CONNECTION_IP = 'tcp:127.0.0.1:14550'  # IP для подключения к устройству
    DEFAULT_ALT_M = 50  # Высота полета дрона

    # Блок глубокой настройки
    HEARTBEAT_TIMEOUT = 1 # Ожидание ответа от HEARTBEAT
    ACK_TIMEOUT = 1 # Ожидание ответа от ACK
    QUEST_TIMEOUT = 1 # Ожидание запроса следующей точки
    CLEAR_TIMEOUT = 1 # Ожидание на очистку миссии

    # Геоданные для работы программы
    GPS_FACTOR = 1e7  # Коэффициент для перевода в float
    WGS84_ELIPS = "WGS84" # Коэффициент для расчета координат ellps="WGS84" = стандарт Земли для GPS

    # Создание геодезического объекта для расчетов
    geod = Geod(ellps = WGS84_ELIPS)

# Подключение к дрону
def connect():
    # Функция занимается подключением к симулятору SITL и ожидание HEARTBEAT

    # Константы для подключения
    connection_string = constant.DEFAULT_CONNECTION_IP
    master = mavutil.mavlink_connection(connection_string)

    # Таймаут на связь
    master.wait_heartbeat(timeout = constant.HEARTBEAT_TIMEOUT)

    # Проверка подключения
    if not master.target_system:
        print(f"Connection failed to: {connection_string}")
        sys.exit()

    print(f"Connection successfully to: {connection_string}")

    # Возвращаем мастер данные
    return master

# Взятие текущих данных о положении
def get_current_position(master):
    # Функция занимается получением широты и долготы из сообщения GLOBAL_POSITION_INT. Возвращает lat/lon

    # Таймаут на включение
    message = master.recv_match(
        type = 'GLOBAL_POSITION_INT',
        blocking=True,
        timeout = constant.QUEST_TIMEOUT
    )

    # Проверка получения текущей позиции GPS
    if not message:
        print("Can't get current position GPS")
        sys.exit()

    message = message.to_dict()

    # Применяем коэффициент для данных с GPS
    lat = message["lat"] / constant.GPS_FACTOR
    lon = message["lon"] / constant.GPS_FACTOR

    # Вывод текущих координат
    print(f"Current position GPS: {lat:.7f}, {lon:.7F}")
    # Возвращаем значения lat lon
    return lat, lon

# Добавляем контейнеры для точек с типами данных
def add_waypoint_latlon(
    wp_loader: mavwp.MAVWPLoader,  # Контейнер для точек миссии
    master: mavutil.mavfile,       # MAVLink соединение
    lat_deg: float,                # Широта в градусах
    lon_deg: float,                # Долгота в градусах
    alt_m: float,                  # Высота в метрах (относительная)
    current: int = 0,              # current=1 означает "текущая точка"
    frame: int = None,             # Система координат миссии
    command: int = None,           # Тип команды (NAV_WAYPOINT = лететь к точке)
):
# Функция добавляет точку миссии с абcолютными координатами lat/lon. Возвращает данные lat_new/lon_new
# Формат для констант MISSION_ITEM_INT + константа для масштабирования

    # Проверяем данные на их отсутствие
    if frame is None:
        frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT  # относительная высота над землёй
    if command is None:
        command = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT  # лететь к точке

    autocontinue = 1
    # Преобразование данных для масштабирования
    lat = int(lat_deg * constant.GPS_FACTOR)
    lon = int(lon_deg * constant.GPS_FACTOR)

    # Добавляем точку
    wp_loader.add(
        mavutil.mavlink.MAVLink_mission_item_int_message(
            master.target_system,
            master.target_component,
            0,
            frame,
            command,
            current,
            autocontinue,
            0,0,0,0,
            lat, lon, alt_m,
        )
    )

# Добавляем точки миссии по относительно координатам
def add_waypoint_offset_m(
    wp_loader: mavwp.MAVWPLoader,
    master: mavutil.mavfile,
    base_lat_deg: float,
    base_lon_deg: float,
    north_m: float,
    east_m: float,
    alt_m: float,
    current: int = 0,
    frame: int = None,
    command: int = None,
):
    # Функция добавляет точки миссии по относительно координатам используя смещение в метрах

    # Проверка на пустые данные
    if frame is None:
        frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
    if command is None:
        command = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT

    # Логика расчета точки
    # Длина вектора и азимут (0° = север, 90° = восток)
    distance = math.hypot(north_m, east_m)
    if distance == 0:
        azimuth_deg = 0.0
    else:
        azimuth_deg = math.degrees(math.atan2(east_m, north_m))  # arctan(y/x), x - ось севера, y - ось востока

    # Вычисляем новые координаты по геодезии WGS84
    # geod.fwd принимает (lon, lat, azimuth_deg, distance_m)
    lon_new, lat_new, _ = constant.geod.fwd(base_lon_deg, base_lat_deg, azimuth_deg, distance)

    # Используем функцию добавления по абсолютным координатам
    add_waypoint_latlon(
        wp_loader,
        master,
        lat_new,
        lon_new,
        alt_m,
        current=current,
        frame=frame,
        command=command,
    )

    return lat_new, lon_new

# Строим миссию
def mission (master, lat_deg, lon_deg, alt_m = constant.DEFAULT_ALT_M):
    # Функция выполняет по точкам сформированным из списка
    # Также функция выполняет взлет и RTH
    wp = mavwp.MAVWPLoader() # Загрузчик миссии

    # Формирование новой точки для текущей позиции (домашняя)
    add_waypoint_latlon(
        wp_loader = wp,
        master = master,
        lat_deg = lat_deg,
        lon_deg = lon_deg,
        alt_m = 0,   # Текущий параметр равен 0, потому что стоим на земле
        current = 0, # Текущий пункт миссии
        frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        command = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
    )
    # Взлет
    add_waypoint_latlon(
        wp_loader = wp,
        master = master,
        lat_deg = lat_deg,
        lon_deg = lon_deg,
        alt_m = alt_m,
        current = 1, # Текущий пункт миссии
        frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        command = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
    )

    # Точка 1: смещение в метрах от текущей позиции
    add_waypoint_offset_m(
        wp_loader=wp,
        master=master,
        base_lat_deg=lat_deg,
        base_lon_deg=lon_deg,
        north_m=150.0,  # 100 м на север
        east_m=-100.0,  # 100 м на восток
        alt_m=alt_m,
        current=0,
    )

    # Точка 2: смещение в метрах от текущей позиции
    add_waypoint_offset_m(
        wp_loader=wp,
        master=master,
        base_lat_deg=lat_deg,
        base_lon_deg=lon_deg,
        north_m=150.0,  # на север
        east_m=100.0,  # на восток
        alt_m=alt_m,
        current=0,
    )

    # Точка 3: смещение в метрах от текущей позиции
    add_waypoint_offset_m(
        wp_loader=wp,
        master=master,
        base_lat_deg=lat_deg,
        base_lon_deg=lon_deg,
        north_m=-150.0,  # на север
        east_m=100.0,  # на восток
        alt_m=alt_m,
        current=0,
    )

    # Точка 4: смещение в метрах от текущей позиции
    add_waypoint_offset_m(
        wp_loader=wp,
        master=master,
        base_lat_deg=lat_deg,
        base_lon_deg=lon_deg,
        north_m=-150.0,  # на север
        east_m=-100.0,  # на восток
        alt_m=alt_m,
        current=0,
    )

    # Возвращение домой
    add_waypoint_latlon(
        wp_loader=wp,
        master=master,
        lat_deg=lat_deg,
        lon_deg=lon_deg,
        alt_m=alt_m,
        current=1,
        command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
    )

    return wp

# Функция выгрузки миссии
def upload_mission(master, wp_loader):
    # Функция выполняет загрузку миссии в автопилот + проверка таймаута ACK

    # Очистим контроллер от прошлой миссии
    master.waypoint_clear_all_send()

    # Таймаут на проверку ACK
    master.recv_match(type = 'MISSION_ACK', blocking=True, timeout = constant.ACK_TIMEOUT)

    # Проверка на подтягивание миссии (по количеству)
    count = wp_loader.count()
    print(f"Load mission in {count} waypoints")
    master.waypoint_count_send(count)

    # Создаем запрос на миссию с таймаутом
    for i in range(count):
        message = master.recv_match(
            type = ['MISSION_REQUEST', 'MISSION_REQUEST_INT'],
            blocking = True,
            timeout = constant.QUEST_TIMEOUT
        )
        if not message:
            print(f"Error in mission {i}")
            return False
        if message.get_type() == 'MISSION_REQUEST' or message.get_type() == 'MISSION_REQUEST_INT':
            seq = message.seq
            print(f"Seq: {seq}")
            master.mav.send(wp_loader.wp(seq))

    # Ожидаем подтверждения от ACK + таймаут
    ack = master.recv_match(
        type = 'MISSION_ACK',
        blocking = True,
        timeout = constant.ACK_TIMEOUT
    )
    # Проверка на подтверждение от ACK
    if not ack:
        print(f"Mission upload failed")
        return False

    # Проверка кодов результатов
    if ack.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
        print(f"Mission accepted")
    else:
        print(f"Mission rejected {ack.type}")
        sys.exit(0)
    return True

# Головная функция
def main():
    # Функция занимающаяся вызовом других функций в правильном порядке

    # Подключение к дрону
    master = connect()

    # Получаем текущее значение позиции
    lat, lon = get_current_position(master)

    # Создаем миссию
    wp_loader = mission(master, lat, lon, alt_m = constant.DEFAULT_ALT_M)

    # Загрузка и запуск миссии
    upload_mission(master, wp_loader)

if __name__ == "__main__":
    main()
