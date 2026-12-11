#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, UltrasonicSensor, GyroSensor
from pybricks.parameters import Port
from pybricks.tools import wait

ev3 = EV3Brick()

# --- FUNÇÕES DE TESTE ESPECÍFICAS ---

def testa_motor(porta):
    try:
        Motor(porta)
        return 1
    except:
        return 0

def testa_cor(porta):
    try:
        ColorSensor(porta)
        return 1
    except:
        return 0

def testa_ultra(porta):
    try:
        UltrasonicSensor(porta)
        return 1
    except:
        return 0

def testa_giro(porta):
    try:
        GyroSensor(porta)
        return 1
    except:
        return 0

ev3.screen.clear()

while True:
    # 1. TESTANDO MOTORES (M1 a M4)
    m1 = testa_motor(Port.A)
    m2 = testa_motor(Port.B)
    m3 = testa_motor(Port.C)
    m4 = testa_motor(Port.D)

    # 2. TESTANDO SENSORES CONFORME SUA DEFINIÇÃO
    s1 = testa_cor(Port.S1)    # S1: Cor
    s2 = testa_cor(Port.S2)    # S2: Cor
    s3 = testa_ultra(Port.S3)  # S3: Ultrassônico
    s4 = testa_giro(Port.S4)   # S4: Giroscópio (Sensor de linha)

    # 3. ATUALIZAÇÃO DA TELA (LAYOUT SOLICITADO)
    ev3.screen.clear()
    
    # Linha 1: M1 e S1
    ev3.screen.draw_text(0, 0,  "M1 ({}) ... S1 ({})".format(m1, s1))
    
    # Linha 2: M2 e S2
    ev3.screen.draw_text(0, 25, "M2 ({}) ... S2 ({})".format(m2, s2))
    
    # Linha 3: M3 e S3
    ev3.screen.draw_text(0, 50, "M3 ({}) ... S3 ({})".format(m3, s3))
    
    # Linha 4: M4 e S4
    ev3.screen.draw_text(0, 75, "M4 ({}) ... S4 ({})".format(m4, s4))

    # Espera 100ms para a atualização ser visível e estável
    wait(100)
