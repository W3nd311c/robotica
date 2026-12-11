#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import GyroSensor
from pybricks.parameters import Port, Color
from pybricks.tools import wait

# Inicialização
ev3 = EV3Brick()
sensor_ponte = GyroSensor(Port.S4)

ultimo_valor = -1
lim_leitura = 5

def extrair_sensores(valor_bruto):
    """ 
    Mapeamento físico: 
    Unidade = EE (Extremo Esquerdo)
    Dezena de Milhar = DD (Extremo Direito)
    """
    ee_raw = (valor_bruto // 1) % 10        # Unidade
    e_raw  = (valor_bruto // 10) % 10       # Dezena
    c_raw  = (valor_bruto // 100) % 10      # Centena
    d_raw  = (valor_bruto // 1000) % 10     # Milhar
    dd_raw = (valor_bruto // 10000) % 10    # Dezena de Milhar
    
    # NORMALIZAÇÃO: Convertendo as leituras brutas em Binário Lógico (0 ou 1)
    
    # Para EE, E, C, D: Valores altos (>= 5) indicam linha PRETA.
    EE = 1 if ee_raw >= lim_leitura else 0
    E  = 1 if e_raw >= lim_leitura else 0
    C  = 1 if c_raw >= lim_leitura else 0
    D  = 1 if d_raw >= lim_leitura else 0

    # Para DD (Se estiver invertido fisicamente): 
    # Valores baixos (0 ou 1) indicam linha PRETA.
    DD = 0 if dd_raw < 2 else 1 

    # Se você descobriu no teste anterior que o DD NÃO precisa mais de inversão, 
    # apague a linha acima e use esta: 
    # DD = 1 if dd_raw >= 5 else 0
    
    return EE, E, C, D, DD

ev3.screen.clear()
ev3.screen.draw_text(30, 0, "MONITOR DE TESTE")

while True:
    valor_atual = sensor_ponte.angle()

    if valor_atual != ultimo_valor:
        EE, E, C, D, DD = extrair_sensores(valor_atual)
        
        # Limpa a área
        ev3.screen.draw_box(0, 40, 178, 100, fill=True, color=Color.WHITE)
        
        # Visualização (Ordem física: Esquerda para Direita)
        visual = "  {}   {}   {}   {}   {} ".format(EE, E, C, D, DD)
        ev3.screen.draw_text(20, 60, visual)
        
        ev3.screen.draw_text(20, 90, "EE   E   C   D   DD")
        
        # Console
        print("EE:{} E:{} C:{} D:{} DD:{} | Bruto:{}".format(EE, E, C, D, DD, valor_atual))
        
        ultimo_valor = valor_atual

    wait(10)
