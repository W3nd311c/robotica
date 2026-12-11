!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor
from pybricks.parameters import Port, Color, Direction 
from pybricks.tools import wait


ev3 = EV3Brick()


def conectar_s(porta, classe_sensor):
    try:
        return classe_sensor(porta)
    except:
        return None

def conectar_m(porta, direcao=Direction.CLOCKWISE):
    try:
        return Motor(porta, direcao)
    except:
        return None


MA = conectar_m(Port.A)
MB = conectar_m(Port.B)
MC = conectar_m(Port.C)
MD = conectar_m(Port.D)

S1 = conectar_s(Port.S1, ColorSensor)
S2 = conectar_s(Port.S2, ColorSensor)
S3 = conectar_s(Port.S3, UltrasonicSensor)
S4 = conectar_s(Port.S4, UltrasonicSensor)
