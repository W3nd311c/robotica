from hub import light_matrix
from hub import port
from time import sleep
import runloop
import color_sensor
import color
import motor
import time
from hub import motion

# ==========================================
# DEFINIÇÃO DOS MOTORES E SENSORES
# ==========================================
sentido_positivo = 1
sentido_negativo = -1
checagens = 3

motor_esquerdo = port.F
motor_direito = port.B
motor_frente = port.D

sensor_frente = port.A
sensor_esquerda = port.E
sensor_direita = port.C

# ==========================================
# NOVA DEFINIÇÃO DE CORES (Via RGBI)
# ==========================================
# Em vez de usar as cores prontas do cérebro, agora usamos strings
# que serão retornadas pelo nosso próprio calibrador.
preto = "PRETO"
branco = "BRANCO"
verde = "VERDE"
vermelho = "VERMELHO"
prata = "PRATA"
sem_cor = "DESCONHECIDA"


velocidade_rampa = 100  # Bem mais devagar para ter precisão
max_power_rampa = 180   # Limita a força máxima do motor para não dar trancos na subida

check_obstaculo = 0 
check_vermelho_vermelho = 0
check_prata_prata = 0
check_verde_verde = 0
check_verde_esquerda = 0
check_verde_direita = 0 

def identificar_cor(r, g, b):
    if r > 1018 and g > 1018 and b > 1018:
        return prata
    elif (600 < r <= 1000) and (600 < g <= 1000) and (600 < b <= 1000):
        return branco
    elif r < 200 and g < 200 and b < 200:
        return preto
    elif r > 300 and r > (g * 2.0) and r > (b * 1.5):
        return vermelho
    elif g > 200 and g > (r * 1.3) and g > (b * 1.2):
        return verde
    elif b > 200 and b > (r * 1.3) and b > (g * 1.3):
        return "AZUL"
    return sem_cor

def obter_cor(porta_sensor):
    r, g, b, i = color_sensor.rgbi(porta_sensor)
    return identificar_cor(r, g, b)

# ==========================================
# PARÂMETROS PID
# ==========================================
Kp = -50 * sentido_positivo
Ki = 0
Kd = 7
integral = 0
erro_anterior = 0
velocidade_base = 200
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

def mover_para_tras(graus_tras=360, velocidade_tras=300):
    motor.run_for_degrees(motor_esquerdo, -graus_tras, velocidade_tras)
    motor.run_for_degrees(motor_direito, graus_tras, velocidade_tras)

def mover_para_frente(graus_frente=360, velocidade_frente=300):
    motor.run_for_degrees(motor_esquerdo, graus_frente, velocidade_frente)
    motor.run_for_degrees(motor_direito, -graus_frente, velocidade_frente)

def obstaculo():
    # Mantive a sua lógica estrutural
    parar_motores()
    print("Desviando de obstáculo...")
    mover_para_tras(1000)
    time.sleep_ms(1000)
    girar_90_direita(60) # Ajuste: Substituído por girar_90_direita pois girar_angulo não estava definida
    time.sleep_ms(4000)
    mover_para_frente()
    time.sleep_ms(1000)
    mover_para_frente()
    time.sleep_ms(1000)
    girar_90_esquerda(60) # Ajuste
    time.sleep_ms(4000)
    mover_para_frente()
    time.sleep_ms(1000)
    mover_para_frente()
    time.sleep_ms(1000)
    mover_para_frente()
    time.sleep_ms(1000)
    mover_para_frente()
    time.sleep_ms(2000)
    girar_90_esquerda(50) # Ajuste
    time.sleep_ms(4000)
    mover_para_frente()
    time.sleep_ms(1000)
    mover_para_frente()
    time.sleep_ms(3000)
    girar_90_direita(50) # Ajuste
    time.sleep_ms(4000)


def checagem_verde_verde(check_verde_verde=0):
    if obter_cor(sensor_direita) == verde and obter_cor(sensor_esquerda) == verde:
        for _ in range(checagens):
            if obter_cor(sensor_direita) == verde and obter_cor(sensor_esquerda) == verde:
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

def checagem_verde_esquerda(check_verde_esquerda=0):
    if obter_cor(sensor_esquerda) == verde and (obter_cor(sensor_direita) == branco or obter_cor(sensor_direita) == preto):
        for _ in range(checagens):
            if obter_cor(sensor_esquerda) == verde and (obter_cor(sensor_direita) == branco or obter_cor(sensor_direita) == preto):
                check_verde_esquerda += 1
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                mover_para_tras(graus_tras=200, velocidade_tras=100)
                time.sleep(1)
                print("Verde-Esquerda: ", check_verde_esquerda)
                continue
            else:
                return False
        return True

def checagem_verde_direita(check_verde_direita=0):
    if obter_cor(sensor_direita) == verde and (obter_cor(sensor_esquerda) == branco or obter_cor(sensor_esquerda) == preto):
        for _ in range(checagens):
            if obter_cor(sensor_direita) == verde and (obter_cor(sensor_esquerda) == branco or obter_cor(sensor_esquerda) == preto):
                check_verde_direita += 1
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                mover_para_tras(graus_tras=200, velocidade_tras=100)
                time.sleep(1)
                print("Verde-Direita: ", check_verde_direita)
                continue
            else:
                return False
        return True

def checagem_vermelho_vermelho(check_vermelho_vermelho=0):
    if obter_cor(sensor_direita) == vermelho and obter_cor(sensor_esquerda) == vermelho:
        for _ in range(checagens):
            if obter_cor(sensor_direita) == vermelho and obter_cor(sensor_esquerda) == vermelho:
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

def checagem_obstaculo(check_obstaculo=0):
    if obter_cor(sensor_frente) == branco:
        for _ in range(checagens):
            if obter_cor(sensor_frente) == branco:
                check_obstaculo += 1
                mover_para_frente(graus_frente=100, velocidade_frente=100)
                time.sleep(1)
                mover_para_tras(graus_tras=200, velocidade_tras=100)
                time.sleep(1)
                print("Obstaculo: ", check_obstaculo)
                continue
            else:
                return False
        return True

while True:
    cor_sensor_esquerda = obter_cor(sensor_esquerda)
    cor_sensor_direita = obter_cor(sensor_direita)
    cor_sensor_frente = obter_cor(sensor_frente)

    # 1. PRATA - PRATA (Nova Implementação)
    if (cor_sensor_esquerda == prata and cor_sensor_direita == prata) and (cor_sensor_esquerda != branco and cor_sensor_direita != branco):
        print("PRATA-PRATA")
        break
        

    # 2. OBSTÁCULO
    if cor_sensor_frente == branco:
        if checagem_obstaculo(check_obstaculo) == True:
            obstaculo()
            check_obstaculo = 0
            continue

    # 3. VERMELHO VERMELHO
    if cor_sensor_esquerda == vermelho or cor_sensor_direita == vermelho:
        if cor_sensor_esquerda == vermelho and cor_sensor_direita == vermelho:
            if checagem_vermelho_vermelho(check_vermelho_vermelho) == True:
                parar_motores()
                time.sleep_ms(3000)
                check_vermelho_vermelho = 0
                break

    # 4. VERDES
    if cor_sensor_esquerda == verde or cor_sensor_direita == verde:
        # Verde-Verde
        if cor_sensor_esquerda == verde and cor_sensor_direita == verde:
            if checagem_verde_verde(check_verde_verde) == True:
                mover_para_frente(graus_frente=200, velocidade_frente=300)
                time.sleep_ms(2000)
                girar_180()
                time.sleep_ms(2000)
                check_verde_verde = 0
                continue

        # Verde-esquerda
        elif cor_sensor_esquerda == verde and (cor_sensor_direita == branco or cor_sensor_direita == preto):
            if checagem_verde_esquerda(check_verde_esquerda) == True:
                mover_para_frente(graus_frente=200, velocidade_frente=300)
                time.sleep_ms(2000)
                girar_90_esquerda()
                time.sleep_ms(2000)
                check_verde_esquerda = 0
                continue

        # Verde-direita
        elif cor_sensor_direita == verde and (cor_sensor_esquerda == branco or cor_sensor_esquerda == preto):
            if checagem_verde_direita(check_verde_direita) == True:
                mover_para_frente(graus_frente=200, velocidade_frente=300)
                time.sleep_ms(2000)
                girar_90_direita()
                time.sleep_ms(2000)
                check_verde_direita = 0
                continue

    else:
        # 5. EXECUTA PID NORMALMENTE (Ainda usando a reflexão nativa, que é ideal para seguir linha)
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
        time.sleep_ms(50)from hub import light_matrix
from hub import port
from time import sleep
import runloop
import color_sensor
import color
import motor

# Definição dos motores e sensores
sentido_positivo = 1
sentido_negativo = -1

motor_esquerda = port.B
motor_direita = port.D
motor_garra = port.F
sensor_esquerda = port.C
sensor_direita = port.A
sensor_frente = port.E
preto = color.BLACK
branco = color.WHITE
verde = color.GREEN
vermelho = color.RED
cego = color.UNKNOWN
time = 350
speed = -2000

# Parâmetros PID (Normal)
Kp = 40 # Velocidade para voltar para a linha
Ki = 0 # Velocidade de giro
Kd = 0.0001 #Quantidade que balança

# Parâmetros PID (SemiPID)
Kp_Semi = 20
Ki_Semi = 0
Kd_Semi = 0.001

integral = 0
erro_anterior = 0

velocidade_base = 200
max_power = 400
ganho_extra = 1

vel_branco = 550
vel_branco_semi = 250

max_integral = 1000# limite para integral windup



#Parametros para o Prata
prata_minimo = (995, 995, 995, 95)
prata_maximo = (1024, 1024, 1024, 100)
prata_counter = 0


def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)


async def semiseguelinha(integral = 0, erro_anterior = 0):
    # Loop for a short duration to perform the maneuver
    for _ in range(25):
        if color_sensor.color(sensor_esquerda) == verde:
            motor.run(motor_direita, 0)
            await motor.run_for_degrees(motor_esquerda, 50, -100)
        elif color_sensor.color(sensor_direita) == verde:
            motor.run(motor_esquerda, 0)
            await motor.run_for_degrees(motor_direita, 50, 100)
        
        else:
            valor_esq = color_sensor.reflection(sensor_esquerda)
            valor_dir = color_sensor.reflection(sensor_direita)
            erro = valor_esq - valor_dir

            # This is the same PID logic from the main loop
            if -15 < erro < 15:
                # If error is small, go straight
                motor.run(motor_esquerda, -vel_branco_semi)
                motor.run(motor_direita, vel_branco_semi)
            else:
                integral = clamp(integral + erro, -max_integral, max_integral)
                derivada = erro - erro_anterior

                correcao = ganho_extra * (Kp_Semi * erro + Ki * integral + Kd_Semi * derivada)
                erro_anterior = erro

                velocidade_esquerda = clamp(sentido_positivo*velocidade_base + correcao, -max_power, max_power)
                velocidade_direita = clamp(sentido_positivo*velocidade_base - correcao, -max_power, max_power)

                velocidade_esquerda = int(velocidade_esquerda)
                velocidade_direita = int(velocidade_direita)

                motor.run(motor_esquerda, -velocidade_esquerda)
                motor.run(motor_direita, velocidade_direita)

        # Wait for a short period to allow motors to act
        await runloop.sleep_ms(50)

    # Stop motors after the maneuver
    motor.run(motor_esquerda, 0)
    motor.run(motor_direita, 0)

async def saida():
    while True:
        if color_sensor.color(sensor_direita) <= preto and color_sensor.color(sensor_esquerda) <= preto:
            motor.run_for_degrees(motor_direita, 350, -speed)
            motor.run_for_degrees(motor_esquerda, 350, speed)
            break

        elif color_sensor.color(sensor_frente) != cego or ((color_sensor.rgbi(sensor_direita) <= (415, 430, 460, 95) and color_sensor.rgbi(sensor_direita) >= (370, 400, 420, 80)) or (color_sensor.rgbi(sensor_esquerda) <= (410, 430, 460, 95) and color_sensor.rgbi(sensor_esquerda) >= (385, 390, 400, 80))):
            motor.run_for_time(motor_direita, 500, 2000)
            await motor.run_for_time(motor_esquerda, 500, 2000)
        else:
            motor.run_for_time(motor_direita, 100, 2000)
            motor.run_for_time(motor_esquerda, 100, -2000)

def verificar_prata(prata_counter):
    if prata_minimo <= color_sensor.rgbi(sensor_direita) <= prata_maximo and prata_minimo <= color_sensor.rgbi(sensor_esquerda) <= prata_maximo:
        return True
    else:
        return False

async def prata():
    #Entrar e se arrumar
    motor.run_for_degrees(motor_direita, 2000, 1000)
    await motor.run_for_degrees(motor_esquerda, 2000, -1000)
    await motor.run_for_degrees(motor_direita, 980, 800)
    await motor.run_for_degrees(motor_esquerda, 980, 800)

    motor.run_for_time(motor_direita, 5000, -3000)
    await motor.run_for_time(motor_esquerda, 5000, 3000)


    #Abaixar a garra
    await motor.run_for_degrees(motor_garra, 280, -1000)

    #Andar para pegar as vítimas
    for x in range(9):

        while color_sensor.color(port.E) == cego:
            motor.run_for_time(motor_direita, 100, 3000)
            motor.run_for_time(motor_esquerda, 100, -3000)

        await runloop.sleep_ms(800)
        #PAREI AQUI - CONTINUAR ...
        motor.run_for_degrees(motor_direita, 650, 1000)
        motor.run_for_degrees(motor_esquerda, 650, -1000)

        if color_sensor.color(sensor_direita) == preto or color_sensor.color(sensor_esquerda) == preto or prata_minimo <= color_sensor.rgbi(sensor_direita) <= prata_maximo or prata_minimo <= color_sensor.rgbi(sensor_esquerda) <= prata_maximo:
            motor.run_for_time(motor_direita, 750, -3000)
            await motor.run_for_time(motor_esquerda, 750, 3000)

        if color_sensor.color(sensor_frente) == verde or color_sensor.color(sensor_frente) == vermelho:
            motor.run_for_time(motor_direita, 350, -3000)
            await motor.run_for_time(motor_esquerda, 350, 3000)
        else:
            motor.run_for_time(motor_direita, 550, -3000)
            await motor.run_for_time(motor_esquerda, 550, 3000)

        motor.run_for_time(motor_direita, 850, -3000)
        await motor.run_for_time(motor_esquerda, 850, -3000)

    #procurar a área de resgate verde
    while True:
        while color_sensor.color(port.E) == cego:
            motor.run_for_time(motor_direita, 100, 3000)
            motor.run_for_time(motor_esquerda, 100, -3000)

        if color_sensor.color(port.E) == verde:
            print('Verde')
            break

        else:
            motor.run_for_time(motor_direita, 1250, -3000)
            await motor.run_for_time(motor_esquerda, 1250, -3000)

async def main(integral = 0, erro_anterior = 0, run_white = False):
    
    motor.run_for_degrees(motor_garra, 152, 300)

    while True:
        
        #Obstáculo
        if color_sensor.color(sensor_frente) == branco:
            # 1. Para imediatamente
            motor.run(motor_direita, 0)
            motor.run(motor_esquerda, 0)
            await runloop.sleep_ms(200)

            # 2. Dá uma pequena ré para não bater a traseira ao virar
            motor.run_for_degrees(motor_direita, 100, -200)
            await motor.run_for_degrees(motor_esquerda, 100, -200)
            
            # 3. Gira ~90 graus para a DIREITA (ajuste o 250 se ele virar muito ou pouco)
            motor.run_for_degrees(motor_direita, 250, -200)
            await motor.run_for_degrees(motor_esquerda, 250, 200)
            
            # 4. Anda reto passando pela lateral do obstáculo
            motor.run_for_degrees(motor_direita, 600, 300)
            await motor.run_for_degrees(motor_esquerda, 600, 300)
            
            # 5. Inicia uma curva suave para a ESQUERDA voltando para a linha
            # Motor direito mais rápido que o esquerdo faz a curva de arco
            motor.run(motor_direita, 300)
            motor.run(motor_esquerda, 100)
            
            # Fica preso neste loop até que qualquer um dos sensores veja PRETO
            while color_sensor.color(sensor_direita) != preto and color_sensor.color(sensor_esquerda) != preto:
                await runloop.sleep_ms(10) # Checa os sensores a cada 10 milissegundos
                
            # 6. Encontrou a linha! Para os motores.
            motor.run(motor_direita, 0)
            motor.run(motor_esquerda, 0)
            await runloop.sleep_ms(200)

            # 7. Gira um pouquinho para a direita para alinhar o robô de volta na linha
            motor.run_for_degrees(motor_direita, 150, -200)
            await motor.run_for_degrees(motor_esquerda, 150, 200)
            


        #Verde-Esquerda
        elif color_sensor.color(sensor_esquerda) == verde:
            verde_verde = False
            if run_white:
                        motor.run(motor_direita, 150)
                        motor.run(motor_esquerda, -150)
            for i in range(0,5):

                await runloop.sleep_ms(100)
                if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                    motor.run_for_degrees(motor_direita, 75, 300)
                    await motor.run_for_degrees(motor_esquerda, 75, -300)

                    motor.run_for_degrees(motor_direita, 8*70, 200)
                    await motor.run_for_degrees(motor_esquerda, 8*70, 200)
                    while color_sensor.color(sensor_esquerda) == branco:
                        motor.run_for_time(motor_direita, 100, 200)
                        motor.run_for_time(motor_esquerda, 100, 200)
                    motor.run_for_time(motor_direita, 350, 200)
                    await motor.run_for_time(motor_esquerda, 350, 200)
                    verde_verde = True
                    break

            if not verde_verde:

                motor.run_for_time(motor_esquerda, 1000, -350)
                await motor.run_for_time(motor_direita, 1000, 350)
                #motor.run_for_time(motor_esquerda, 550, speed)
                #await motor.run_for_time(motor_direita, 1500, 100)

                #motor.run_for_degrees(motor_direita, 7*70, -speed)
                #await motor.run_for_degrees(motor_esquerda,4*70, -speed)


                while color_sensor.color(sensor_esquerda) != preto:
                    motor.run_for_time(motor_direita, 100, 200)
                    motor.run_for_time(motor_esquerda, 100, 200)
                motor.run_for_time(motor_direita, 100, 200)
                await motor.run_for_time(motor_esquerda, 100, 200)
                motor.run_for_time(motor_direita, 100, 300)
                await motor.run_for_time(motor_esquerda, 100, -300)
        #Verde-Direita
        elif color_sensor.color(sensor_direita) == verde:
            verde_verde = False
            if run_white:
                        motor.run(motor_direita, 150)
                        motor.run(motor_esquerda, -150)
            for i in range(0,5):

                await runloop.sleep_ms(100)
                if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                    motor.run_for_degrees(motor_direita, 75, 300)
                    await motor.run_for_degrees(motor_esquerda, 75, -300)

                    motor.run_for_degrees(motor_direita, 8*70, 300)
                    await motor.run_for_degrees(motor_esquerda, 8*70, 300)
                    while color_sensor.color(sensor_esquerda) == branco:
                        motor.run_for_time(motor_direita, 100, 200)
                        motor.run_for_time(motor_esquerda, 100, 200)
                    motor.run_for_time(motor_direita, 350, 200)
                    await motor.run_for_time(motor_esquerda, 350, 200)
                    verde_verde = True
                    break

            if not verde_verde:

                motor.run_for_time(motor_esquerda, 1000, -350)
                await motor.run_for_time(motor_direita, 1000, 350)

                #await motor.run_for_time(motor_esquerda, 750, speed)

                #motor.run_for_degrees(motor_direita, 7*70, -speed)
                #await motor.run_for_degrees(motor_esquerda,4*70, -speed)


                while color_sensor.color(sensor_direita) != preto:
                    motor.run_for_time(motor_direita, 100, -200)
                    motor.run_for_time(motor_esquerda, 100, -200)
                motor.run_for_time(motor_direita, 100, 200)
                await motor.run_for_time(motor_esquerda, 100, 200)
                motor.run_for_time(motor_direita, 100, 300)
                await motor.run_for_time(motor_esquerda, 100, -300)

        #PRETO-PRETO
        elif color_sensor.color(sensor_direita) == preto and color_sensor.color(sensor_esquerda) == preto:
            #motor.run_for_time(motor_direita, 250, 100)
            #await motor.run_for_time(motor_esquerda, 250, 100)
            motor.run_for_time(motor_direita, 1000, 320)
            await motor.run_for_time(motor_esquerda, 1000, -200)
            while color_sensor.reflection(sensor_direita) > 90 and color_sensor.reflection(sensor_esquerda) > 90:
                motor.run(motor_direita, -320)
                motor.run(motor_esquerda, 200)
            await semiseguelinha()

        #Prata-Prata
        achou_prata = verificar_prata(prata_counter)

        if achou_prata:
            await prata()

        #Finish
        if color_sensor.color(sensor_direita) == vermelho and color_sensor.color(sensor_esquerda) == vermelho:
            motor.run(motor_direita, 0)
            motor.run(motor_esquerda, 0)
            break

        #PID
        else:
            # 1. Lê a inclinação do Hub
            yaw, pitch, roll = motion.yaw_pitch_roll()
            
            # ATENÇÃO: Dependendo de como seu hub está montado, pode ser o 'pitch' ou o 'roll', 
            # e pode ser positivo ou negativo. Geralmente > 10 ou < -10 graus indica a rampa.
            # Estamos usando abs(pitch) para detectar tanto subida quanto descida.
            if abs(pitch) > 10: 
                vel_atual = velocidade_rampa
                limite_power = max_power_rampa
            else:
                vel_atual = velocidade_base
                limite_power = max_power

            valor_esq = color_sensor.reflection(sensor_esquerda)
            valor_dir = color_sensor.reflection(sensor_direita)
            erro = valor_esq - valor_dir

            if -10 < erro < 10:
                # Na rampa, evite usar a "vel_branco" (que é muito alta).
                if abs(pitch) > 10:
                    motor.run(motor_direita, vel_atual)
                    motor.run(motor_esquerda, vel_atual * -1)
                else:
                    motor.run(motor_direita, vel_branco)
                    motor.run(motor_esquerda, vel_branco * -1)
                run_white = True

            else:
                run_white = False
                integral = clamp(integral + erro, -max_integral, max_integral)
                derivada = erro - erro_anterior

                correção = ganho_extra * (Kp * erro + Ki * integral + Kd * derivada)
                erro_anterior = erro

                # 2. Usa a vel_atual e limite_power calculados lá em cima!
                velocidade_esquerda = clamp(sentido_positivo * vel_atual + correção, -limite_power, limite_power)
                velocidade_direita = clamp(sentido_positivo * vel_atual - correção, -limite_power, limite_power)
                
                velocidade_esquerda = int(velocidade_esquerda)
                velocidade_direita = int(velocidade_direita)

                motor.run(motor_esquerda, -velocidade_esquerda)
                motor.run(motor_direita, velocidade_direita)


runloop.run(main())
