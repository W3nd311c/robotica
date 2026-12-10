import rcu
import move
import motor
import trace
import sensor
import time

# --- MAPEAMENTO DE PORTAS E HARDWARE ---
PORTA_ESQ = 1     # Porta do motor esquerdo
PORTA_DIR = 2     # Porta do motor direito
PORTA_TRACER = 7  # Porta do sensor de linha (Trace V2 I2C)
PORTA_COR = 8     # Porta do sensor de cor de parada
PORTA_LUZ = 6     # Porta do sensor de reflex?o/luz de parada
COR_PRETO = 5     # C??digo ID da cor preta no sensor RCU

# Revers?o confirmada da sua RCU
MODO_INICIALIZACAO = "left_reversal"

# --- VELOCIDADES AJUSTADAS PARA MELHOR IMPULSO E GAPS ---
V_RETA = 30        # Velocidade de reta mantida para cruzar gaps com in??rcia
V_CURVA = 50       # Velocidade de curva suave
V_MINIMA = 8      # Reduzido: permite que a roda interna inverta o sentido com for?a em 90��

# --- PAR?METROS DO PID ---
Kp = 8.0   # Ligeiramente elevado para reagir instantaneamente ao tocar a curva de 90��
Kd = 50.0   # Amortecimento mantido para n?o balan?ar na reta
Ki = 0.0
MAX_CORRECAO = 55  # Ampliado para garantir tra??o traseira/inversa nas rodas em curvas fechadas

# Vari??veis globais de controle
erro_anterior = 0.0

def calcular_erro():
    """
    L�� os 7 sensores I2C do rastreador de linha e calcula o centro da linha.
    Retorna um valor float com peso refor?ado nas pontas para rea??o r??pida nas curvas.
    """
    s1 = int(trace.GetTraceV2I2CState(PORTA_TRACER, 1))
    s2 = int(trace.GetTraceV2I2CState(PORTA_TRACER, 2))
    s3 = int(trace.GetTraceV2I2CState(PORTA_TRACER, 3))
    s4 = int(trace.GetTraceV2I2CState(PORTA_TRACER, 4))
    s5 = int(trace.GetTraceV2I2CState(PORTA_TRACER, 5))
    s6 = int(trace.GetTraceV2I2CState(PORTA_TRACER, 6))
    s7 = int(trace.GetTraceV2I2CState(PORTA_TRACER, 7))

    # Pesos progressivos refor?ados nas extremidades (s1, s2, s6, s7) para rea??o imediata em curvas
    soma_pesos = (s1 * -6.0) + (s2 * -3.5) + (s3 * -1.0) + (s4 * 0.0) + (s5 * 1.0) + (s6 * 3.5) + (s7 * 6.0)
    sensores_ativos = s1 + s2 + s3 + s4 + s5 + s6 + s7

    # Se nenhum sensor vir a linha, sinaliza perda de fita
    if sensores_ativos == 0:
        return None

    # M��dia ponderada do erro da linha
    return soma_pesos / sensores_ativos

def segue_linha_pid():
    global erro_anterior

    # 1. Inicializa??o oficial dos motores com a revers?o correta da RCU
    move.SetMoveInitialize(PORTA_ESQ, PORTA_DIR, MODO_INICIALIZACAO)

    print("[LOG] PID Seguidor de Linha Inicializado")
    print("[LOG] Mapeamento: Esq={}, Dir={}, Modo={}".format(PORTA_ESQ, PORTA_DIR, MODO_INICIALIZACAO))
    print("[LOG] Sensores de Parada ativados nas Portas {} (Cor) e {} (Luz)".format(PORTA_COR, PORTA_LUZ))

    leituras_consecutivas_preto = 0

    while True:
        # --- VERIFICA??O DOS SENSORES DE PARADA (PORTAS 8 E 6) ---
        cor_detectada = sensor.GetColorSensor(PORTA_COR, 4)
        valor_luz = sensor.GetLightSensor(PORTA_LUZ)

        # A parada ocorre quando o sensor de cor l�� PRETO e o sensor de luz retorna 0 ao mesmo tempo
        if cor_detectada == COR_PRETO and valor_luz == 0:
            leituras_consecutivas_preto += 1
            print("[LOG] Parada dupla detectada: Cor={}, Luz={} ({}/3)".format(cor_detectada, valor_luz, leituras_consecutivas_preto))

            # Condi??o de parada: 3 leituras consecutivas
            if leituras_consecutivas_preto >= 3:
                print("[STOP] Fim do percurso: Identificado preto e luz=0 simultaneamente!")
                break
        else:
            leituras_consecutivas_preto = 0

        # --- CONTROLE PID SEGUIDOR DE LINHA ---
        erro = calcular_erro()

        # TRATAMENTO INTELIGENTE: GAP VS. PERDA EM CURVA
        if erro is None:
            # Se vinha quase reto, � um GAP: passa reto e liso
            if abs(erro_anterior) < 1.8:
                erro = 0.0
                v_base = V_RETA
            else:
                # Se vinha em curva e perdeu a fita, segura a rota??o forte na velocidade m��nima
                erro = erro_anterior
                v_base = V_MINIMA
        else:
            abs_erro = abs(erro)

            # Sele??o din?mica de velocidade base ajustada para a nova escala de erro
            if abs_erro < 1.2:
                v_base = V_RETA       # Linha reta: velocidade de cruzeiro
            elif abs_erro < 2.8:
                v_base = V_CURVA      # Curva leve a moderada
            else:
                v_base = V_MINIMA     # Curva forte/90��: reduz a base para permitir o contra-ester?o

        # C?LCULO PID LIMPO E SEM RU?DO
        P = erro
        D = erro - erro_anterior

        # Corre??o final
        correcao = (P * Kp) + (D * Kd)

        # Atualiza??o do erro anterior para a pr??xima itera??o
        erro_anterior = erro

        # Limitador de seguran?a suave
        if correcao > MAX_CORRECAO:
            correcao = MAX_CORRECAO
        elif correcao < -MAX_CORRECAO:
            correcao = -MAX_CORRECAO

        # Aplica??o da velocidade diferencial nos dois motores
        vel_esq = v_base + correcao
        vel_dir = v_base - correcao

        # Trava de limites operacionais dos motores (-100 a 100)
        vel_esq = max(min(vel_esq, 100), -100)
        vel_dir = max(min(vel_dir, 100), -100)

        # Envia comando de pot��ncia para os motores
        motor.SetMotor(PORTA_ESQ, int(vel_esq))
        motor.SetMotor(PORTA_DIR, int(vel_dir))

        time.sleep(0.01)

    # Parada total dos motores ao encerrar o loop
    motor.SetMotor(PORTA_ESQ, 0)
    motor.SetMotor(PORTA_DIR, 0)
    print("[LOG] Motores desligados com sucesso.")

# Inicia a execu??o do rob?
segue_linha_pid()
