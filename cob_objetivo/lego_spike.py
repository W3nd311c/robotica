import motor
from hub import port
import time
import color_sensor
import color

# Calibração
preto = 10
branco = 100
media = (preto + branco) // 2

# Definição dos motores e sensores
sentido_positivo = 1
sentido_negativo = -1
checagens = 3
motor_esquerdo = port.B
motor_direito = port.F
motor_frente = port.D
sensor_frente = port.C
sensor_esquerda = port.E
sensor_direita = port.A
#reflex_sensor_esquerda = color_sensor.reflection(sensor_esquerda)
#reflex_sensor_direita = color_sensor.reflection(sensor_direita)
#reflex_sensor_frente = color_sensor.reflection(sensor_frente)
cor_sensor_esquerda = color_sensor.color(sensor_esquerda)
cor_sensor_direita = color_sensor.color(sensor_direita)
cor_sensor_frente = color_sensor.color(sensor_frente)



#definição de cores
preto = color.BLACK
branco = color.WHITE
verde = color.GREEN
vermelho = color.RED
sem_cor = color.UNKNOWN

# Parâmetros PID (ajuste inicial)
Kp = -5* sentido_positivo # Velocidade para voltar para a linha
Ki = 0 # Velocidade de giro
Kd = 0.001 #Quantidade que balança
integral = 0
erro_anterior = 0
velocidade_base = 300
max_power = 800
ganho_extra = 1.2
max_integral = 1000# limite para integral windup

def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

def parar_motores():
    motor.run_for_degrees(motor_esquerdo, 0, 0)
    motor.run_for_degrees(motor_direito, 0, 0)

def girar_180(graus_giro=1000, speed=300):
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, graus_giro, speed)
    motor.run_for_degrees(motor_direito, graus_giro, speed)
    time.sleep_ms(1000)

def girar_90_esquerda(graus_giro_esquerda=250, speed_esquerda=100):
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, graus_giro_esquerda, speed_esquerda)
    motor.run_for_degrees(motor_direito, graus_giro_esquerda, speed_esquerda)
    time.sleep_ms(1000)

def girar_90_direita(graus_giro_direita=250, speed_direita=100):
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, -graus_giro_direita, speed_direita)
    motor.run_for_degrees(motor_direito, -graus_giro_direita, speed_direita)
    time.sleep_ms(1000)

def girar_angulo_direita(angulo):
    graus_giro_direita = int(580*angulo/90)
    speed_direita=100
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, -graus_giro_direita, speed_direita)
    motor.run_for_degrees(motor_direito, -graus_giro_direita, speed_direita)
    time.sleep_ms(1000)

def girar_angulo_esquerda(angulo):
    graus_giro_esquerda=int(580*angulo/90)
    speed_esquerda=100
    parar_motores()
    motor.run_for_degrees(motor_esquerdo, graus_giro_esquerda, speed_esquerda)
    motor.run_for_degrees(motor_direito, graus_giro_esquerda, speed_esquerda)
    time.sleep_ms(1000)


def mover_para_tras(graus_tras=360, velocidade_tras=300):
    motor.run_for_degrees(motor_esquerdo, -graus_tras, velocidade_tras)
    motor.run_for_degrees(motor_direito, graus_tras, velocidade_tras)

def mover_para_frente(graus_frente=360, velocidade_frente=300):
    motor.run_for_degrees(motor_esquerdo, graus_frente, velocidade_frente)
    motor.run_for_degrees(motor_direito, -graus_frente, velocidade_frente)

def obstaculo():
    if cor_sensor_frente == branco or cor_sensor_frente == branco:
        if cor_sensor_frente == branco and (cor_sensor_frente == branco):
            parar_motores()

            print("Desviando de obstáculo...")
            mover_para_tras(1000)
            time.sleep_ms(1000)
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
            time.sleep_ms(1000)
            girar_angulo_esquerda(60)
            time.sleep_ms(4000)
            mover_para_frente()
            time.sleep_ms(1000)
            mover_para_frente()
            time.sleep_ms(1000)
            girar_angulo_direita(60)
            time.sleep_ms(4000)


check_verde_esquerda = 0
def checagem_verde_esquerda(check_verde_esquerda):
    if color_sensor.color(sensor_esquerda) == verde and (color_sensor.color(sensor_direita) == branco or color_sensor.color(sensor_direita) == preto):
        for x in range(checagens):
            mover_para_frente(graus_frente=100, velocidade_frente=300)
            time.sleep_ms(1000)
            mover_para_tras(graus_tras=100, velocidade_tras=300)
            time.sleep_ms(1000)
            check_verde_esquerda += 1
            if color_sensor.color(sensor_esquerda) == verde and (color_sensor.color(sensor_direita) == branco or color_sensor.color(sensor_direita) == preto):
                time.sleep_ms(1000)
                print("Verde-direita: ", check_verde_esquerda)
                continue
            else:

                return False
        return True



check_verde_direita = 0
def checagem_verde_direita(check_verde_direita):
    if color_sensor.color(sensor_direita) == verde and (color_sensor.color(sensor_esquerda) == branco or color_sensor.color(sensor_esquerda) == preto):
        for x in range(checagens):
            mover_para_frente(graus_frente=100, velocidade_frente=300)
            time.sleep_ms(1000)
            mover_para_tras(graus_tras=100, velocidade_tras=300)
            time.sleep_ms(1000)
            check_verde_direita += 1
            if color_sensor.color(sensor_direita) == verde and (color_sensor.color(sensor_esquerda) == branco or color_sensor.color(sensor_esquerda) == preto):
                time.sleep_ms(1000)
                print("Verde-esquerda: ", check_verde_direita)
                continue
            else:

                return False
        return True

check_verde_verde = 0
def checagem_verde_verde(check_verde_verde = 0):

    if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
        for _ in range(checagens):

            if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                check_verde_verde += 1
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                mover_para_tras(graus_tras=200, velocidade_tras=100)
                time.sleep(1)
                print("Verde-Verde: ", check_verde_verde)



                continue


            else:
                return False
        return True


check_vermelho_vermelho = 0
def checagem_vermelho_vermelho(check_vermelho_vermelho = 0):

    if color_sensor.color(sensor_direita) == vermelho and color_sensor.color(sensor_esquerda) == vermelho:
        for _ in range(checagens):

            if color_sensor.color(sensor_direita) == vermelho and color_sensor.color(sensor_esquerda) == vermelho:
                check_vermelho_vermelho += 1
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                mover_para_tras(graus_tras=200, velocidade_tras=100)
                time.sleep(1)
                print("Vermelho-Vermelho: ", check_vermelho_vermelho)



                continue


            else:
                return False
        return True








parar_motores()
    # Leitura dos sensor





while True:
    cor_sensor_esquerda = color_sensor.color(sensor_esquerda)
    cor_sensor_direita = color_sensor.color(sensor_direita)
    cor_sensor_frente = color_sensor.color(sensor_frente)

#OBSTÁCULO
    if cor_sensor_frente == branco or cor_sensor_frente == preto:

        if cor_sensor_frente == branco:
            obstaculo()

    if cor_sensor_esquerda == vermelho or cor_sensor_direita == vermelho:
#vermelho vermelho
        if cor_sensor_esquerda == vermelho and (cor_sensor_direita == vermelho):
            if checagem_vermelho_vermelho(check_vermelho_vermelho) == True:
                parar_motores()
                time.sleep_ms(3000)
                check_vermelho_vermelho = 0
                break


    if cor_sensor_esquerda == verde or cor_sensor_direita == verde:
#Verde-Verde
        if cor_sensor_esquerda == verde and (cor_sensor_direita == verde):
            if checagem_verde_verde(check_verde_verde) == True:
                girar_180()
                time.sleep_ms(3000)
                check_verde_verde = 0

#Verde-esquerda
        elif cor_sensor_esquerda == verde and (cor_sensor_direita == branco or cor_sensor_direita == preto):
            if checagem_verde_esquerda(check_verde_esquerda == 3 ) == True:
                girar_90_esquerda()
                time.sleep_ms(3000)
                check_verde_esquerda = 0

#Verde-direita
        elif cor_sensor_direita == verde and (cor_sensor_esquerda == branco or cor_sensor_esquerda == preto):
            if checagem_verde_direita(check_verde_direita == 3 ) == True:
                girar_90_direita()
                time.sleep_ms(3000)
                check_verde_direita = 0


    else:
        # Executa PID normalmente
        valor_esq = color_sensor.reflection(sensor_esquerda)
        valor_dir = color_sensor.reflection(sensor_direita)
        erro = valor_esq - valor_dir
        integral = clamp(integral + erro, -max_integral, max_integral)
        derivada = erro - erro_anterior
        correção = ganho_extra * (Kp * erro + Ki * integral + Kd * derivada)
        erro_anterior = erro
        velocidade_esquerda = clamp(sentido_positivo*velocidade_base + correção, -max_power, max_power)
        velocidade_direita = clamp(sentido_positivo*velocidade_base - correção, -max_power, max_power)
        motor.run(motor_esquerdo, int(velocidade_esquerda))
        motor.run(motor_direito, int(-velocidade_direita))
        time.sleep_ms(50)
