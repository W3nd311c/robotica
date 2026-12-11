#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, TouchSensor, ColorSensor,
                                 InfraredSensor, UltrasonicSensor, GyroSensor)
from pybricks.parameters import Port, Stop, Direction, Button, Color
from pybricks.tools import wait, StopWatch, DataLog
from pybricks.robotics import DriveBase
from pybricks.media.ev3dev import SoundFile, ImageFile

ev3 = EV3Brick()
motor_esq = Motor(Port.A)
motor_dir = Motor(Port.B)


def beep():
    for i in range(5):
        ev3.speaker.beep()
        wait(1000)

def frente():
    motor_esq.run_angle(-360, 720, wait=False) 
    motor_dir.run_angle(-360, 720)
    


def tras():
    motor_esq.run_angle(360, 720, wait=False) 
    motor_dir.run_angle(360, 720)

def giro_90_direita():
    motor_esq.run_angle(-360, 420, wait=False) 
    motor_dir.run_angle(360, 420)



def giro_90_esquerda():
    motor_esq.run_angle(380, 420, wait=False) 
    motor_dir.run_angle(-380, 420)

for in range(2)
    frente()
    tras()
