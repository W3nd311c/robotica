#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor
from pybricks.parameters import Port, Color
from pybricks.tools import wait

ev3 = EV3Brick()

def conectar_sensor(porta, tipo):
    try: return tipo(porta)
    except: return None

def conectar_motor(porta):
    try: return Motor(porta)
    except: return None


def bipe():
    for i in range(5):
        ev3.speaker.beep()
        ev3.screen.draw_text(50, 50, "BIPE")
        wait(1000)


ev3.screen.clear()

bipe()
