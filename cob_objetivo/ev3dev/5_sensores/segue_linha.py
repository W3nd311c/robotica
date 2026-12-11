#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, GyroSensor
from pybricks.parameters import Port, Color
from pybricks.tools import wait

ev3 = EV3Brick()
sensor_ponte = GyroSensor(Port.S4)
motor_esq = Motor(Port.D)
motor_dir = Motor(Port.A)

EE_VEL = 200
DD_VEL = 200
E_VEL = 50
D_VEL = 50
C_VEL = 100

ultimo_valor = -1

def extrair_com_range(valor_bruto):
    """ Extrai os dígitos e aplica o range de sensibilidade """
    dd = (valor_bruto // 10) % 10
    d  = (valor_bruto // 100) % 10
    c  = (valor_bruto // 1000) % 10
    e  = (valor_bruto // 10000) % 10
    ee = (valor_bruto // 100000) % 10


    DD = 0 if dd in range(0, 2) else 1 
    EE = 1 if ee in range(2, 10) else 0
    D  = 1 if d in range(5, 10) else 0
    C  = 1 if c in range(5, 10) else 0
    E  = 1 if e in range(5, 10) else 0
    
    return EE, E, C, D, DD

ev3.screen.clear()
ev3.screen.draw_text(30, 0, "SEGUE LINHA V8")

while True:
    valor_atual = sensor_ponte.angle()
    EE, E, C, D, DD = extrair_com_range(valor_atual)

    # Atualiza monitor visual sem lag
    if valor_atual != ultimo_valor:
        ev3.screen.draw_box(0, 40, 178, 80, fill=True, color=Color.WHITE)
        visual = "[ {}   {}   {}   {}   {} ]".format(EE, E, C, D, DD)
        ev3.screen.draw_text(20, 60, visual)
        ultimo_valor = valor_atual

    # --- LÓGICA DE MOVIMENTO ENXUTA ---

    if D == 1:
        motor_esq.run(D_VEL)
        motor_dir.run(-D_VEL)

        if DD == 1:
            motor_esq.run(DD_VEL) # Ajustado para usar a variável DD_VEL correta
            motor_dir.run(-DD_VEL)

    elif E == 1:
        motor_esq.run(-E_VEL)
        motor_dir.run(E_VEL)

        if EE == 1:
            motor_esq.run(-EE_VEL)
            motor_dir.run(EE_VEL)

    elif C == 1:
        motor_esq.run(C_VEL)
        motor_dir.run(C_VEL)
        
    else:
        # Se ler tudo 0 (branco) ou tudo 1 (cruzamento), vai reto
        motor_esq.run(200)
        motor_dir.run(200)

    wait(10)
