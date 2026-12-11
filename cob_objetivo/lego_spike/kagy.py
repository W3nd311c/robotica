from hub import light_matrix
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
            motor.run_for_degrees(motor_direita, 100, -200)
            await motor.run_for_degrees(motor_esquerda, 100, 200)
            
            motor.run_for_degrees(motor_direita, 525, 200)
            await motor.run_for_degrees(motor_esquerda, 525, 200)
            
            
            while color_sensor.color(sensor_direita) == branco and color_sensor.color(sensor_esquerda) == branco:
                motor.run_for_time(motor_direita, 100, 150)
                motor.run_for_time(motor_esquerda, 100, -600)
            motor.run_for_degrees(motor_direita, 300, 200)
            await motor.run_for_degrees(motor_esquerda, 300, -200)
            while color_sensor.color(sensor_esquerda) == branco:
                motor.run_for_degrees(motor_esquerda, 300, 200)

        #Verde-Esquerda
        elif color_sensor.color(sensor_esquerda) == verde:
            verde_verde = False
            if run_white:
                        motor.run(motor_direita, 150)
                        motor.run(motor_esquerda, -150)
            for i in range(0,5):

                await runloop.sleep_ms(800)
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
            valor_esq = color_sensor.reflection(sensor_esquerda)
            valor_dir = color_sensor.reflection(sensor_direita)
            erro = valor_esq - valor_dir

            if -10 < erro < 10:
                motor.run(motor_direita, vel_branco)
                motor.run(motor_esquerda, vel_branco * -1)
                run_white = True

            else:
                run_white = False
                integral = clamp(integral + erro, -max_integral, max_integral)
                derivada = erro - erro_anterior

                correção = ganho_extra * (Kp * erro + Ki * integral + Kd * derivada)
                erro_anterior = erro

                velocidade_esquerda = clamp(sentido_positivo*velocidade_base + correção, -max_power, max_power)
                velocidade_direita = clamp(sentido_positivo*velocidade_base - correção, -max_power, max_power)
                velocidade_esquerda = int(velocidade_esquerda * 1)
                velocidade_direita = int(velocidade_direita)



                motor.run(motor_esquerda, -velocidade_esquerda)
                motor.run(motor_direita, velocidade_direita)


runloop.run(main())
