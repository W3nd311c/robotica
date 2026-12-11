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

ma = conectar_motor(Port.A)
mb = conectar_motor(Port.B)
frente=-300
rotacao=360

def frente(frente=-300, rotacao=360):
    if ma and mb:
        ev3.screen.draw_text(50, 50, "FRENTE")
        ma.run_angle(frente, rotacao, wait=False) 
        mb.run_angle(frente, rotacao, wait=True) 

ev3.screen.clear()

while True:
    frente()
