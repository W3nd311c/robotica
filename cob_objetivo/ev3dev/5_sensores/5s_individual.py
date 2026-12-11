#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import GyroSensor
from pybricks.parameters import Port, Color
from pybricks.tools import wait

ev3 = EV3Brick()
sensor_ponte = GyroSensor(Port.S4)
ultimo = None

ev3.screen.clear()
ev3.screen.draw_text(0, 0, "DIAGNOSTICO BRUTO")

while True:
    valor_atual = sensor_ponte.angle()
    
    if valor_atual != ultimo:
        ev3.screen.draw_box(0, 40, 178, 100, fill=True, color=Color.WHITE)
        ev3.screen.draw_text(0, 60, "VALOR: " + str(valor_atual))
        print("Valor bruto cru recebido: ", valor_atual)
        ultimo = valor_atual
        
    wait(100)
