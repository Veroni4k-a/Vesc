from machine import Pin, SoftSPI,PWM
import machine
import time
import utime
import struct
import uctypes
from uctypes import BFUINT32, BF_POS, BF_LEN


GPIO_RELAY = Pin(10,Pin.OUT)
GPIO_KSI =  Pin(2,Pin.OUT)
GPIO_FWD =  Pin(48,Pin.OUT)
GPIO_REV  = Pin(47, Pin.OUT)
GPIO_EN  =  Pin(1,Pin.OUT)


CRSF_MIN = 172    
CRSF_MAX = 1811

throttle_MIN = 172
throttle_MAX = 1811

CRSF_MID = (CRSF_MAX + CRSF_MIN) / 2
CRSF_AMP = CRSF_MAX - CRSF_MID

PWM_MAX = 65536
PWM_FREQ = 2400

motor_pwm = PWM(Pin(9), freq=PWM_FREQ, duty_u16=0)

# Структура для распаковки CRSF каналов
CHANNELS_STRUCT = {}

for i in range(16):
    bitpos = i * 11
    nbyte = bitpos // 8
    nbit = bitpos - (nbyte * 8)
    CHANNELS_STRUCT.update({f"ch{i}": nbyte | BFUINT32 | nbit << BF_POS | 11 << BF_LEN})



def get_channels(data):
    """Распаковка каналов из CRSF пакета"""
    if len(data) < 22:  # Нужно минимум 22 байта для 16 каналов
        return None
    
    channels = uctypes.struct(uctypes.addressof(data), CHANNELS_STRUCT, uctypes.LITTLE_ENDIAN)
    channel_values = []
    for i in range(16):
        channel_values.append(getattr(channels, f"ch{i}"))
    return channel_values

# Настройка UART для CRSF и VESC
crsf_uart = machine.UART(1, baudrate=420000, rx=13)
vesc_uart = machine.UART(2, baudrate=115200, tx=45, rx=0)  # TX на пине 45



def gray_to_binary_fast(data):
    if len(data) != 2:
        return 0
    gray = (data[0] << 8) | data[1]
    binary = gray
    mask = binary >> 1
    while mask:
        binary ^= mask
        mask >>= 1
    return binary

def read_crsf_channels():
    buffer = bytearray()
    timeout_start = utime.ticks_ms()
    
    while utime.ticks_diff(utime.ticks_ms(), timeout_start) < 100:
        if crsf_uart.any():
            data = crsf_uart.read(crsf_uart.any())
            if data:
                buffer.extend(data)
                
                while len(buffer) >= 26:
                    if buffer[0] == 0xC8:
                        length = buffer[1]
                        if len(buffer) >= length + 2:
                            packet_type = buffer[2]
                            
                            if packet_type == 0x16:
                                # Используем новую функцию распаковки
                                channels_data = bytes(buffer[3:25])
                                channels = get_channels(channels_data)
                                
                                if channels:
                                    buffer = buffer[length + 2:]
                                    return channels
                            
                            buffer = buffer[length + 2:]
                    else:
                        buffer = buffer[1:]
        
        utime.sleep_ms(1)
    
    return None

def crsf_to_pwm_motor(crsf_value):
    """Преобразование CRSF значения в PWM скважность"""
    # Ограничиваем значения
    if crsf_value < CRSF_MIN:
        crsf_value = CRSF_MIN
    if crsf_value > CRSF_MAX:
        crsf_value = CRSF_MAX
    
    # Вычисляем отклонение от середины
    throttle = crsf_value - CRSF_MID
    abs_throttle = abs(throttle)
    
    # Мертвая зона вокруг центра
    deadzone = 50
    if abs_throttle < deadzone:
        return 0
    
    # Преобразуем в PWM (0 - PWM_MAX)
    if throttle > 0:  # Вперед
        pwm_value = int((abs_throttle - deadzone) / (CRSF_AMP - deadzone) * PWM_MAX)
    else:  # Назад
        pwm_value = int((abs_throttle - deadzone) / (CRSF_AMP - deadzone) * PWM_MAX)
    
    # Ограничиваем максимальное значение
    return min(pwm_value, PWM_MAX)
            
def steering_control(ch0):
 
    current = (ch0 - CRSF_MID) * MAX_CURRENT / CRSF_AMP
   
    if current > MAX_CURRENT:
        current = MAX_CURRENT
    elif current < -MAX_CURRENT:
        current = -MAX_CURRENT
    
    print(f"Steering current: {current:.2f}A")
    
   
    if abs(current) < DEADZONE:
        packet = vesc.set_current_brake(0)  
        print_packet_hex(packet, "STEERING_BRAKE")
        print("Steering deadzone - braking")
        return
    
    
    if current > 0:  
        if right_endstop_hit():
            
            packet = vesc.set_current_brake(0)
            print_packet_hex(packet, "STEERING_BRAKE")
            print("RIGHT endstop hit - steering blocked")
        else:
            
            packet = vesc.set_current(current)
            print_packet_hex(packet, f"STEERING_RIGHT_{current:.2f}A")
            print(f"RIGHT steering: {current:.2f}A")
    
    elif current < 0:  
        if left_endstop_hit():
            
            packet = vesc.set_current_brake(0)
            print_packet_hex(packet, "STEERING_BRAKE")
            print("LEFT endstop hit - steering blocked")
        else:
            # Поворот влево разрешен
            packet = vesc.set_current(current)
            print_packet_hex(packet, f"STEERING_LEFT_{abs(current):.2f}A")
            print(f"LEFT steering: {current:.2f}A")
        
    

def throttle_control(channels):
    """Основная задача управления PWM и H-мостом"""
    if channels and len(channels) >= 5:
        # Канал 4 (индекс 3) - включение системы
        if channels[4] > CRSF_MID:
            GPIO_KSI.value(1)
            
            # Канал 1 (индекс 0) - поворот 
            # Канал 2 (индекс 1) - движение вперед/назад
            throttle_channel = channels[1]
            
            # Управление направлением
            if throttle_channel > CRSF_MID + 200:
                # ДВИЖЕНИЕ ВПЕРЕД
                GPIO_REV.value(0)
                GPIO_FWD.value(1)
                time.sleep_ms(20)
                GPIO_EN.value(1)
                time.sleep_ms(20)
                pwm_duty = crsf_to_pwm_motor(throttle_channel)
                safe_pwm  = limit_pwm(65535 - pwm_duty)
                motor_pwm.duty_u16(safe_pwm)
                print(f"ВПЕРЕД: PWM={pwm_duty}")
                
            elif throttle_channel < CRSF_MID - 200:
                # ДВИЖЕНИЕ НАЗАД
                GPIO_FWD.value(0)
                GPIO_REV.value(1)
                time.sleep_ms(20)
                GPIO_EN.value(1)
                time.sleep_ms(20)
                pwm_duty = crsf_to_pwm_motor(throttle_channel)
                safe_pwm  = limit_pwm(65535 - pwm_duty)
                motor_pwm.duty_u16(safe_pwm)
                print(f"НАЗАД: PWM={pwm_duty}")
                
            else:
                # НЕЙТРАЛЬ - СТОП
                GPIO_EN.value(0)
                GPIO_FWD.value(0)
                GPIO_REV.value(0)
                motor_pwm.duty_u16(65535)
                print("СТОП")
        else:
            # Система выключена
            GPIO_KSI.value(0)
            GPIO_EN.value(0)
            GPIO_FWD.value(0)
            GPIO_REV.value(0)
            motor_pwm.duty_u16(65535)
    

def limit_pwm(value):
    
    if value <0:
        return 0
    if value > 65535:
        return 65535
    return int(value)
        
while True:
   
    channels = read_crsf_channels()
    print(f"Каналы: {channels}")
    steering_control(channels[0])
    throttle_control(channels)
    utime.sleep_ms(10)


