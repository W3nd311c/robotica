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


def led_vermelho():
    ev3.light.on(Color.RED)
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "VERMELHO")

def led_verde():
    ev3.light.on(Color.GREEN)
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "VERDE")

def led_desligado():
    ev3.light.off()
    ev3.screen.draw_text(50, 30, "LED")
    ev3.screen.draw_text(50, 50, "DESLIGADO")

ev3.screen.clear()

while True:
    led_vermelho()
    wait(2000)
    ev3.screen.clear()
    led_desligado()
    wait(2000)
    ev3.screen.clear()
    led_verde()
    wait(2000)
    ev3.screen.clear()
