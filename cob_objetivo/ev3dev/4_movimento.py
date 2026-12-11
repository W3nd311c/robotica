#!/usr/bin/env pybricks-micropython
from pybricks.ev3devices import Motor
from pybricks.parameters import Port
from pybricks.tools import wait


motor_esq = Motor(Port.A)
motor_dir = Motor(Port.B)


while True:

    motor_esq.run_angle(-360, 720, wait=False) 
    motor_dir.run_angle(-360, 720)
