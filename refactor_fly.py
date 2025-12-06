# Рефакторинг скрипта для полета по точкам
# Использование библиотеки pymavlink, pyproj
#
# Автор Верхоглядов Олег Андреевич

# Библиотеки
from pymavlink import mavutil, mavwp    # Для связи с дроном по MAVLink
from pyproj import Geod                 # Точные геодезические расчеты (WGS84)
import math                             # Математические функции (гипотенуза, углы)
import sys
from doctest import master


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

# Подключение к дрону
def connect():
    # Функция занимается подключением к симулятору SITL и ожидание HEARTBEAT

    # Константы для подключения
    connection_string = constant.DEFAULT_CONNECTION_IP
    master = mavutil.mavlink_connection(connection_string)

    # Таймаут на связь
    master.wait_heartbeat(timeout=constant.HEARTBEAT_TIMEOUT)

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
    lat = message['lat'] / constant.GPS_FACTOR
    lon = message['lon'] / constant.GPS_FACTOR

    # Вывод текущих координат
    print(f"Current position GPS: {lat:.7f}, {lon:.7F}")
    # Возвращаем значения lat lon
    return lat, lon

def main():
    # Подключение к дрону
    master = connect()
    # Получаем текущее значение позиции
    lat, lon = get_current_position(master)

if __name__ == "__main__":
    main()