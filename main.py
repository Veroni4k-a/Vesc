from machine import Pin, SoftSPI, PWM,WDT
import machine
import time
import utime
import struct
import uctypes
from uctypes import BFUINT32, BF_POS, BF_LEN


GPIO_RELAY = Pin(10, Pin.OUT)
GPIO_KSI = Pin(2, Pin.OUT)
GPIO_FWD = Pin(47, Pin.OUT)
GPIO_REV = Pin(48, Pin.OUT)
GPIO_EN = Pin(1, Pin.OUT)


LEFT_ENDSTOP_PIN = 3
RIGHT_ENDSTOP_PIN = 35
left_endstop = Pin(LEFT_ENDSTOP_PIN, Pin.IN, Pin.PULL_UP)
right_endstop = Pin(RIGHT_ENDSTOP_PIN, Pin.IN, Pin.PULL_UP)

PWM_MAX = 65536
PWM_FREQ = 2400
motor_pwm = PWM(Pin(9), freq=PWM_FREQ, duty_u16=0)

CRSF_MIN = 172
CRSF_MAX = 1811
CRSF_MID = (CRSF_MAX + CRSF_MIN) / 2
CRSF_AMP = CRSF_MAX - CRSF_MID

MAX_CURRENT = 8.0
DEADZONE = 0.1


crsf_uart = machine.UART(1, baudrate=420000, rx=13)
vesc_uart = machine.UART(2, baudrate=115200, tx=45, rx=0)
wdt = WDT(timeout=1000)

CHANNELS_STRUCT = {}
for i in range(16):
    bitpos = i * 11
    nbyte = bitpos // 8
    nbit = bitpos - (nbyte * 8)
    CHANNELS_STRUCT.update({f"ch{i}": nbyte | BFUINT32 | nbit << BF_POS | 11 << BF_LEN})

def left_endstop_hit():
    return left_endstop.value() == 1

def right_endstop_hit():
    return right_endstop.value() == 1

def get_channels(data):
   
    if len(data) < 22:
        return None
    
    channels = uctypes.struct(uctypes.addressof(data), CHANNELS_STRUCT, uctypes.LITTLE_ENDIAN)
    channel_values = []
    for i in range(16):
        channel_values.append(getattr(channels, f"ch{i}"))
    return channel_values

"""
def print_packet_hex(packet, command_name):
    
    hex_string = " ".join(["{:02x}".format(b) for b in packet])
    print(f"VESC {command_name} packet: [{hex_string}] (len={len(packet)})")
"""
def steering_control(ch0):

    ch0 = (CRSF_MAX + CRSF_MIN) - ch0
 
    current = (ch0 - CRSF_MID) * MAX_CURRENT / CRSF_AMP
   
    if current > MAX_CURRENT:
        current = MAX_CURRENT
    elif current < -MAX_CURRENT:
        current = -MAX_CURRENT
    
   # print(f"Steering current: {current:.2f}A")
    
   
    if abs(current) < DEADZONE:
        packet = vesc.set_current_brake(MAX_CURRENT)  
        #print_packet_hex(packet, "STEERING_BRAKE")
        #print("Steering deadzone - braking")
        return
    
    
    if current > 0:  
        if right_endstop_hit():
            
            packet = vesc.set_current_brake(MAX_CURRENT)
            #print_packet_hex(packet, "STEERING_BRAKE")
            #print("RIGHT endstop hit - steering blocked")
        else:
            
            packet = vesc.set_current(current)
            #print_packet_hex(packet, f"STEERING_RIGHT_{current:.2f}A")
            #print(f"RIGHT steering: {current:.2f}A")
    
    elif current < 0:  
        if left_endstop_hit():
            
            packet = vesc.set_current_brake(MAX_CURRENT)
            #print_packet_hex(packet, "STEERING_BRAKE")
            #print("LEFT endstop hit - steering blocked")
        else:
            # Поворот влево разрешен
            packet = vesc.set_current(current)
            #print_packet_hex(packet, f"STEERING_LEFT_{abs(current):.2f}A")
            #print(f"LEFT steering: {current:.2f}A")


def crsf_to_pwm_motor(crsf_value):
    """Преобразование CRSF значения в PWM скважность"""
   
    if crsf_value < CRSF_MIN:
        crsf_value = CRSF_MIN
    if crsf_value > CRSF_MAX:
        crsf_value = CRSF_MAX
    
   
    throttle = crsf_value - CRSF_MID
    abs_throttle = abs(throttle)
    
    
    deadzone = 50
    if abs_throttle < deadzone:
        return 0
    
  
    pwm_value = int((abs_throttle - deadzone) / (CRSF_AMP - deadzone) * PWM_MAX)
    
  
    return min(pwm_value, PWM_MAX)

def limit_pwm(value):
    """Ограничение значения PWM"""
    if value < 0:
        return 0
    if value > 65535:
        return 65535
    return int(value)

def throttle_control(channels):
    
    if channels and len(channels) >= 5:
       
        if channels[4] > CRSF_MID:
            GPIO_KSI.value(1)
           
            throttle_channel = channels[1]
            
        
            if throttle_channel > CRSF_MID + 200:
                
                GPIO_REV.value(0)
                GPIO_FWD.value(1)
                time.sleep_ms(20)
                GPIO_EN.value(1)
                time.sleep_ms(20)
                pwm_duty = crsf_to_pwm_motor(throttle_channel)
                safe_pwm = limit_pwm(65535 - pwm_duty)
                motor_pwm.duty_u16(safe_pwm)
                #print(f"THROTTLE FORWARD: PWM={pwm_duty}")
                
            elif throttle_channel < CRSF_MID - 200:
                
                GPIO_FWD.value(0)
                GPIO_REV.value(1)
                time.sleep_ms(20)
                GPIO_EN.value(1)
                time.sleep_ms(20)
                pwm_duty = crsf_to_pwm_motor(throttle_channel)
                safe_pwm = limit_pwm(65535 - pwm_duty)
                motor_pwm.duty_u16(safe_pwm)
                #print(f"THROTTLE REVERSE: PWM={pwm_duty}")
                
            else:
                
                GPIO_EN.value(0)
                GPIO_FWD.value(0)
                GPIO_REV.value(0)
                motor_pwm.duty_u16(65535)
                #print("THROTTLE STOP")
        else:
            
            GPIO_KSI.value(0)
            GPIO_EN.value(0)
            GPIO_FWD.value(0)
            GPIO_REV.value(0)
            motor_pwm.duty_u16(65535)
            #print("SYSTEM OFF")
    else:

        GPIO_KSI.value(0)
        GPIO_EN.value(0)
        motor_pwm.duty_u16(65535)
        #print("NO CHANNEL DATA")
        
class VescUart:
    def __init__(self, uart):
        self.uart = uart
        self.PACKET_START = 0x02
        self.PACKET_END = 0x03
        self.COMM_SET_DUTY = 0x05
        self.COMM_SET_CURRENT = 0x06
        self.COMM_SET_CURRENT_BRAKE = 0x07
        self.crc16t = [0x0000, 0x1021, 0x2042, 0x3063, 0x4084,
            0x50a5, 0x60c6, 0x70e7, 0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad,
            0xe1ce, 0xf1ef, 0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7,
            0x62d6, 0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
            0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485, 0xa56a,
            0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d, 0x3653, 0x2672,
            0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4, 0xb75b, 0xa77a, 0x9719,
            0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc, 0x48c4, 0x58e5, 0x6886, 0x78a7,
            0x0840, 0x1861, 0x2802, 0x3823, 0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948,
            0x9969, 0xa90a, 0xb92b, 0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50,
            0x3a33, 0x2a12, 0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b,
            0xab1a, 0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
            0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49, 0x7e97,
            0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70, 0xff9f, 0xefbe,
            0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78, 0x9188, 0x81a9, 0xb1ca,
            0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f, 0x1080, 0x00a1, 0x30c2, 0x20e3,
            0x5004, 0x4025, 0x7046, 0x6067, 0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d,
            0xd31c, 0xe37f, 0xf35e, 0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214,
            0x6277, 0x7256, 0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c,
            0xc50d, 0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
            0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c, 0x26d3,
            0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634, 0xd94c, 0xc96d,
            0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab, 0x5844, 0x4865, 0x7806,
            0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3, 0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e,
            0x8bf9, 0x9bd8, 0xabbb, 0xbb9a, 0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1,
            0x1ad0, 0x2ab3, 0x3a92, 0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b,
            0x9de8, 0x8dc9, 0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0,
            0x0cc1, 0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
            0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0]
        
    def crc16(self, data):
        crc = 0
        for byte in data:
            idx = ((crc >> 8) ^ byte) & 0xFF
            crc = (self.crc16t[idx] ^ (crc << 8)) & 0xFFFF
        return crc
    
    def set_current(self, current):
        current_int = int(current * 1000)
        data = struct.pack('>i', current_int)
        
        payload = bytes([self.COMM_SET_CURRENT]) + data
        payload_length = len(payload)
        
        packet = bytes([self.PACKET_START, payload_length]) + payload
        
        crc = self.crc16(payload)
        packet += struct.pack('>H', crc)
        
        packet += bytes([self.PACKET_END])
        
        self.uart.write(packet)
        return packet
        
    def set_current_brake(self, current_brake):
        current_brake_int = int(abs(current_brake) * 1000)
        data = struct.pack('>i', current_brake_int)
        
        payload = bytes([self.COMM_SET_CURRENT_BRAKE]) + data
        payload_length = len(payload)
        
        packet = bytes([self.PACKET_START, payload_length]) + payload
        
        crc = self.crc16(payload)
        packet += struct.pack('>H', crc)
        
        packet += bytes([self.PACKET_END])
        
        self.uart.write(packet)
        return packet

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


vesc = VescUart(vesc_uart)
last_channels = None
#print("Endstops: LEFT_PIN={}, RIGHT_PIN={}".format(LEFT_ENDSTOP_PIN, RIGHT_ENDSTOP_PIN))
#print("Max current: {}A, Deadzone: {}".format(MAX_CURRENT, DEADZONE))



while True:
    
    channels = read_crsf_channels()
    
    if channels:
        
        channels_changed = (channels != last_channels)
        
        if channels_changed:
            
            steering_control(channels[0])
            
            
            throttle_control(channels)
            
            
            ch0_normalized = (channels[0] - CRSF_MID) / CRSF_AMP
            ch1_normalized = (channels[1] - CRSF_MID) / CRSF_AMP
            #print("CH0(Steer): {:4d} -> {:+.2f}, CH1(Throttle): {:4d} -> {:+.2f}".format(
            #    channels[0], ch0_normalized, channels[1], ch1_normalized))
            
            
            last_channels = channels.copy() if hasattr(channels, 'copy') else channels[:]
    else:
        
        GPIO_KSI.value(0)
        GPIO_EN.value(0)
        GPIO_FWD.value(0)
        GPIO_REV.value(0)
        motor_pwm.duty_u16(65535)
        #print("NO CRSF SIGNAL - SAFETY MODE")
    
    wdt.feed()
    utime.sleep_ms(10)