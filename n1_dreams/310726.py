from hub import light_matrix
from hub import port
from time import sleep
import runloop
import color_sensor
import color
import motor
import time

# Calibração
preto = 10
branco = 100
media = (preto + branco) // 2

# Definição dos motores e sensores
sentido_positivo = -1
sentido_negativo = 1
checagens = 3
motor_esquerdo = port.B
motor_direito = port.A
sensor_frente = port.C
sensor_esquerda = port.E
sensor_direita = port.D

# Definição de cores
preto_cor = color.BLACK
branco_cor = color.WHITE
verde = color.GREEN
vermelho = color.RED
verde = color.UNKNOWN

# Parâmetros PID (ajuste inicial)
Kp = -50 * sentido_positivo
Ki = 0
Kd = 7
integral = 0
erro_anterior = 0
velocidade_base = 150
max_power = 200
ganho_extra = 1.2
max_integral = 200

def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

def parar_motores():
    motor.run_for_degrees(motor_esquerdo, 0, 0)
    motor.run_for_degrees(motor_direito, 0, 0)

def girar_180(graus_giro=720, speed=830):
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, graus_giro, speed)
    motor.run_for_degrees(motor_direito, graus_giro, speed)
    time.sleep_ms(1000)

def girar_90_esquerda(graus_giro_esquerda=360, speed_esquerda=350):
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, graus_giro_esquerda, speed_esquerda)
    motor.run_for_degrees(motor_direito, graus_giro_esquerda, speed_esquerda)
    time.sleep_ms(1000)

def girar_90_direita(graus_giro_direita=360, speed_direita=350):
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, -graus_giro_direita, speed_direita)
    motor.run_for_degrees(motor_direito, -graus_giro_direita, speed_direita)
    time.sleep_ms(1000)

def girar_angulo_esquerda(graus, speed=350):
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, graus, speed)
    motor.run_for_degrees(motor_direito, graus, speed)

def girar_angulo_direita(graus, speed=350):
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, -graus, speed)
    motor.run_for_degrees(motor_direito, -graus, speed)

def mover_para_tras(graus_tras=360, velocidade_tras=300):
    motor.run_for_degrees(motor_esquerdo, graus_tras, velocidade_tras)
    motor.run_for_degrees(motor_direito, -graus_tras, velocidade_tras)

def mover_para_frente(graus_frente=360, velocidade_frente=300):
    motor.run_for_degrees(motor_esquerdo, -graus_frente, velocidade_frente)
    motor.run_for_degrees(motor_direito, graus_frente, velocidade_frente)

def obstaculo():
    cor_frente = color_sensor.color(sensor_frente)
    if cor_frente == branco_cor:
        parar_motores()
        print("Desviando de obstáculo...")
        mover_para_tras(1000)
        time.sleep_m
        s(1000)
        girar_angulo_direita(60)
        time.sleep_ms(4000)
        mover_para_frente()
        time.sleep_ms(1000)
        mover_para_frente()
        time.sleep_ms(1000)
        girar_angulo_esquerda(60)
        time.sleep_ms(4000)
        mover_para_frente()
        time.sleep_ms(1000)
        mover_para_frente()
        time.sleep_ms(1000)
        mover_para_frente()
        time.sleep_ms(1000)
        mover_para_frente()
        time.sleep_ms(2000)
        girar_angulo_esquerda(50)
        time.sleep_ms(4000)
        mover_para_frente()
        time.sleep_ms(1000)
        mover_para_frente()
        time.sleep_ms(3000)
        girar_angulo_direita(50)
        time.sleep_ms(4000)


# ==========================================
# FUNÇÕES DE CHECAGEM
# ==========================================

check_verde_verde = 0
def checagem_verde_verde(contador):
    if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
        for _ in range(checagens):
            if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                contador += 1
                mover_para_tras(graus_tras=50, velocidade_tras=100)
                time.sleep(1)
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                print("Verde-Verde: ", contador)
            else:
                return False
        return True
    return False

check_verde_esquerda = 0
def checagem_verde_esquerda(contador):
    cor_esq = color_sensor.color(sensor_esquerda)
    cor_dir = color_sensor.color(sensor_direita)
    if cor_esq == verde and cor_dir in [branco_cor, preto_cor]:
        for _ in range(checagens):
            cor_esq = color_sensor.color(sensor_esquerda)
            cor_dir = color_sensor.color(sensor_direita)
            if cor_esq == verde and cor_dir in [branco_cor, preto_cor]:
                contador += 1
                mover_para_tras(graus_tras=50, velocidade_tras=100)
                time.sleep(2)
                if color_sensor.color(sensor_direita) == color.BLACK and color_sensor.color(sensor_esquerda) == color.BLACK:
                    mover_para_frente(graus_frente=400)
                    print("PRETO_PRETO")
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                print("Verde-Esquerda: ", contador)
            else:
                return False
        return True
    return False

check_verde_direita = 0
def checagem_verde_direita(contador):
    cor_esq = color_sensor.color(sensor_esquerda)
    cor_dir = color_sensor.color(sensor_direita)
    if cor_dir == verde and cor_esq in [branco_cor, preto_cor]:
        for _ in range(checagens):
            cor_esq = color_sensor.color(sensor_esquerda)
            cor_dir = color_sensor.color(sensor_direita)
            if cor_dir == verde and cor_esq in [branco_cor, preto_cor]:
                contador += 1
                mover_para_tras(graus_tras=50, velocidade_tras=100)
                time.sleep(2)
                if color_sensor.color(sensor_direita) == color.BLACK and color_sensor.color(sensor_esquerda) == color.BLACK:
                    mover_para_frente(graus_frente=400)
                    print("PRETO_PRETO")
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                print("Verde-Direita: ", contador)
            else:
                return False
        return True
    return False

check_vermelho_vermelho = 0
def checagem_vermelho_vermelho(contador):
    if color_sensor.color(sensor_direita) == vermelho and color_sensor.color(sensor_esquerda) == vermelho:
        for _ in range(checagens):
            if color_sensor.color(sensor_direita) == vermelho and color_sensor.color(sensor_esquerda) == vermelho:
                contador += 1
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                mover_para_tras(graus_tras=200, velocidade_tras=100)
                time.sleep(1)
                print("Vermelho-Vermelho: ", contador)
            else:
                return False
        return True
    return False

check_prata_prata = 0
def checagem_prata_prata(contador):
    r_esq, g_esq, b_esq, _ = color_sensor.rgbi(sensor_esquerda)
    r_dir, g_dir, b_dir, _ = color_sensor.rgbi(sensor_direita)

    if (r_esq >= 850 and g_esq >= 800 and b_esq >= 800) and (r_dir >= 850 and g_dir >= 800 and b_dir >= 800):
        for _ in range(checagens):
            r_esq, g_esq, b_esq, _ = color_sensor.rgbi(sensor_esquerda)
            r_dir, g_dir, b_dir, _ = color_sensor.rgbi(sensor_direita)
            if (r_esq >= 850 and g_esq >= 800 and b_esq >= 800) and (r_dir >= 850 and g_dir >= 800 and b_dir >= 800):
                contador += 1
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                mover_para_tras(graus_tras=200, velocidade_tras=100)
                time.sleep(1)
                print("PRATA_PRATA: ", contador)
            else:
                contador = 0
                return False
        return True
    return False

check_obstaculo = 0
def checagem_obstaculo(contador):
    if color_sensor.color(sensor_frente) == branco_cor:
        for _ in range(checagens):
            if color_sensor.color(sensor_frente) == branco_cor:
                contador += 1
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                mover_para_tras(graus_tras=200, velocidade_tras=100)
                time.sleep(1)
                print("Obstaculo: ", contador)
            else:
                return False
        return True
    return False


def resgate():
    print("INICIANDO BUSCA DE VÍTIMAS POR 1 MINUTO")
    tempo_inicial_ms = time.ticks_ms()
    tempo_limite = 60000# 60 segundos em milissegundos

    # Loop será executado apenas enquanto o tempo limite não esgotar
    while time.ticks_diff(time.ticks_ms(), tempo_inicial_ms) < tempo_limite:

        # Faz as leituras ATUALIZADAS a cada volta
        r_esq, g_esq, b_esq, _ = color_sensor.rgbi(sensor_esquerda)
        r_dir, g_dir, b_dir, _ = color_sensor.rgbi(sensor_direita)
        cor_esq = color_sensor.color(sensor_esquerda)
        cor_dir = color_sensor.color(sensor_direita)
        cor_frente = color_sensor.color(sensor_frente)

# Lógica de movimentação dentro da sala
        if (r_esq >= 850 and g_esq >= 800 and b_esq >= 800) and (r_dir >= 850 and g_dir >= 800 and b_dir >= 800):
            girar_180()
            time.sleep_ms(1000)

        elif cor_dir == preto_cor and cor_esq == preto_cor:
            girar_180()
            time.sleep_ms(1000)

        elif cor_frente == vermelho or cor_frente == verde:
            girar_90_direita()
            time.sleep_ms(1000)

        elif cor_frente == branco_cor:
            girar_180()
            time.sleep_ms(1000)

        else:
            # --- ROTINA DE BUSCA DE VÍTIMAS ---

            # 1. Anda para frente por 1s
            motor.run(motor_esquerdo, 300)
            motor.run(motor_direito, -300)
            time.sleep_ms(1000)
            parar_motores()

            # 2. Desce e sobe a garra (Ajuste o valor 150 para os graus corretos da sua garra)
            motor.run_for_degrees(motor_frente, 150, 300)# Desce
            motor.run_for_degrees(motor_frente, -150, 300) # Sobe

            # 3. Anda para trás por 0.5s
            motor.run(motor_esquerdo, -300)
            motor.run(motor_direito, 300)
            time.sleep_ms(500)
            parar_motores()

# ==========================================
# LOOP PRINCIPAL
# ==========================================
while True:
    cor_sensor_esq = color_sensor.color(sensor_esquerda)
    cor_sensor_dir = color_sensor.color(sensor_direita)


    # VERMELHO-VERMELHO
    if cor_sensor_esq == vermelho or cor_sensor_dir == vermelho:
        if cor_sensor_esq == vermelho and cor_sensor_dir == vermelho:
            if checagem_vermelho_vermelho(check_vermelho_vermelho):
                parar_motores()
                time.sleep_ms(3000)
                check_vermelho_vermelho = 0
                break


    # PRATA_PRATA
    r_esq, g_esq, b_esq, _ = color_sensor.rgbi(sensor_esquerda)
    r_dir, g_dir, b_dir, _ = color_sensor.rgbi(sensor_direita)
    if (r_esq >= 850 and g_esq >= 800 and b_esq >= 800) and (r_dir >= 850 and g_dir >= 800 and b_dir >= 800):
        if checagem_prata_prata(check_prata_prata):
            parar_motores()
            time.sleep_ms(1000) # Pausa rápida antes de entrar na sala

            # --- NOVA AÇÃO: Anda 2 rotações (720 graus) para frente ---
            print("Entrando no resgate - 2 rotações para frente")
            mover_para_frente(graus_frente=720, velocidade_frente=300)
            time.sleep_ms(2000) # Tempo de segurança para os motores finalizarem o giro
            # -----------------------------------------------------------

            resgate()
            break

    # VERDE
    if cor_sensor_esq == verde or cor_sensor_dir == verde:
        # Verde-Verde
        if cor_sensor_esq == verde and cor_sensor_dir == verde:
            if checagem_verde_verde(check_verde_verde):
                mover_para_frente(graus_frente=200, velocidade_frente=300)
                time.sleep_ms(2000)
                girar_180()
                time.sleep_ms(2000)
                check_verde_verde = 0
                continue

        # Verde-esquerda
        elif cor_sensor_esq == verde and cor_sensor_dir in [branco_cor, preto_cor]:
            if checagem_verde_esquerda(check_verde_esquerda):
                mover_para_frente(graus_frente=200, velocidade_frente=300)
                time.sleep_ms(2000)
                girar_90_esquerda()
                time.sleep_ms(2000)
                check_verde_esquerda = 0
                continue

        # Verde-direita
        elif cor_sensor_dir == verde and cor_sensor_esq in [branco_cor, preto_cor]:
            if checagem_verde_direita(check_verde_direita):
                mover_para_frente(graus_frente=200, velocidade_frente=300)
                time.sleep_ms(2000)
                girar_90_direita()
                time.sleep_ms(2000)
                check_verde_direita = 0
                continue

    # PID DE SEGUIDOR DE LINHA
    # Se não caiu em nenhum if acima, executa PID normalmente
    valor_esq = color_sensor.reflection(sensor_esquerda)
    valor_dir = color_sensor.reflection(sensor_direita)

    erro = valor_esq - valor_dir
    integral = clamp(integral + erro, -max_integral, max_integral)
    derivada = erro - erro_anterior

    correção = (Kp * erro + Ki * integral + Kd * derivada) * ganho_extra
    erro_anterior = erro

    velocidade_esquerda = clamp(sentido_positivo * velocidade_base + correção, -max_power, max_power)
    velocidade_direita = clamp(sentido_positivo * velocidade_base - correção, -max_power, max_power)

    motor.run(motor_esquerdo, int(velocidade_esquerda))
    motor.run(motor_direito, int(-velocidade_direita))
    time.sleep_ms(50)

    # LINHA FINAL CORRIGIDA (Substituindo a comparação incorreta de porta == cor)
    if (cor_sensor_esq == preto_cor and cor_sensor_dir == preto_cor) and valor_dir <= 10 and valor_esq <= 10:
        mover_para_frente()
        print("PRETO_PRETO")
