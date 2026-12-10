# Importa o recurso de controle da matriz de LEDs do Hub SPIKE
from hub import light_matrix
# Importa o gerenciador de portas (A, B, C, D, etc.) para conectar componentes
from hub import port
# Importa sleep (pausa simples) e time (marcação de tempo) para temporizadores
from time import sleep, time
# Importa o loop de execução assíncrona responsável por gerenciar tarefas paralelas
import runloop
# Importa as funções de leitura e controle do sensor de cor
import color_sensor
# Importa o mapa de constantes de cores predefinidas da biblioteca oficial
import color
# Importa as funções para acionamento e leitura dos motores
import motor
# Importa o módulo do sensor ultrassônico para leitura de distâncias em milímetros
import distance_sensor

# Define o multiplicador para sentido de rotação positivo (horário)
sentido_positivo = 1
# Define o multiplicador para sentido de rotação negativo (anti-horário)
sentido_negativo = -1

# MUDANÇA POSSÍVEL: Se alterar as conexões físicas dos motores, mude a letra da porta aqui
# Associa a porta B ao motor que aciona a roda esquerda
motor_esquerda = port.B
# Associa a porta A ao motor que aciona a roda direita
motor_direita = port.A
# Conexão de um motor auxiliar para garra na Porta F (atualmente desativado no código)
#motor_garra = port.F

# MUDANÇA POSSÍVEL: Ajuste as portas conforme o encaixe dos sensores no seu robô
# Associa o sensor de cor esquerdo à porta C
sensor_esquerda = port.C
# Associa o sensor de cor direito à porta D
sensor_direita = port.D
# Associa o sensor de cor/distância frontal à porta F
sensor_frente = port.F

# Mapeia as constantes da biblioteca para variáveis locais mais curtas
preto = color.BLACK
branco = color.WHITE
verde = color.GREEN
vermelho = color.RED
cego = color.UNKNOWN# Retornado quando o sensor não consegue identificar uma cor válida

# Define um tempo base em milissegundos para certas manobras
time_delay = 350
# MUDANÇA POSSÍVEL: Altere a velocidade geral de manobras simples (valores negativos invertem a direção)
speed = -2000

# ==============================================================================
# CONFIGURAÇÕES DO PID (SEGUIDOR DE LINHA PRINCIPAL)
# ==============================================================================
# MUDANÇA POSSÍVEL: Aumente Kp para o robô reagir mais forte à linha, ou diminua se ele estiver "oscilando" demais
Kp = 50
# MUDANÇA POSSÍVEL: Aumente ligeiramente Ki (ex: 0.01) se o robô não conseguir corrigir erros pequenos e persistentes
Ki = 0
# MUDANÇA POSSÍVEL: Aumente Kd para suavizar as curvas bruscas e evitar overshooting (passar do ponto)
Kd = 0.01

# ==============================================================================
# CONFIGURAÇÕES DO SEMI-PID (UTILIZADO EM MANOBRAS DE RECUPERAÇÃO DE LINHA)
# ==============================================================================
# Kp reduzido para correções mais suaves durante o semi-seguidor
Kp_Semi = 20
Ki_Semi = 0
Kd_Semi = 0.01

# Variável para acumular o erro da parte Integral do cálculo PID
integral = 0
# Guarda o erro do ciclo anterior para calcular a taxa de variação (Derivada)
erro_anterior = 0

# MUDANÇA POSSÍVEL: Velocidade base do robô no PID. Aumente para ir mais rápido, diminua para ter mais precisão
velocidade_base = 100
# Limite máximo de potência enviado a cada motor (evita estouro de sinal)
max_power = 1000
# Fator multiplicador para atenuar ou intensificar o efeito final da correção PID
ganho_extra = 0.2
# MUDANÇA POSSÍVEL: Velocidade em linha reta quando ambos os sensores veem branco
vel_branco = 200
# Velocidade em linha reta durante a rotina de semi-seguidor
vel_branco_semi = 150
# Limite para travar a acumulação do termo integral e evitar o efeito 'windup'
max_integral = 1000

# ==============================================================================
# CALIBRAÇÃO DA COR PRATA (RGBI: Red, Green, Blue, Intensity)
# ==============================================================================
# MUDANÇA POSSÍVEL: Mude as tuplas de mínimo e máximo conforme a calibração de iluminação da arena
prata_minimo = (995, 995, 995, 95)
prata_maximo = (1024, 1024, 1024, 100)

# Contador auxiliar para evitar leituras falsas da cor prata
prata_counter = 0


# Função matemática para manter um valor dentro de um intervalo [min_val, max_val]
def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)


# ==============================================================================
# FUNÇÃO DE SEGUIR LINHA SIMPLIFICADO (SEMI-PID)
# ==============================================================================
async def semiseguelinha(integral = 0, erro_anterior = 0):
    # Executa o laço de correção exatamente 25 vezes antes de encerrar
    for _ in range(25):
        # Se o sensor esquerdo detectar verde, ajusta a roda direita
        if color_sensor.color(sensor_esquerda) == verde:
            motor.run(motor_direita, 0)
            await motor.run_for_degrees(motor_esquerda, 50, -100)
        # Se o sensor direito detectar verde, ajusta a roda esquerda
        elif color_sensor.color(sensor_direita) == verde:
            motor.run(motor_esquerda, 0)
            await motor.run_for_degrees(motor_direita, 50, 100)
        # Se não houver verde, faz a correção usando o valor de reflexão de luz
        else:
            valor_esq = color_sensor.reflection(sensor_esquerda)
            valor_dir = color_sensor.reflection(sensor_direita)
            # Calcula a diferença entre a reflexão da esquerda e da direita
            erro = valor_esq - valor_dir

            # Se a diferença for pequena, significa que está alinhado na linha/branco
            if -15 < erro < 15:
                motor.run(motor_esquerda, -vel_branco_semi)
                motor.run(motor_direita, vel_branco_semi)
            # Se houver desvio, calcula a correção do SemiPID
            else:
                integral = clamp(integral + erro, -max_integral, max_integral)
                derivada = erro - erro_anterior
                correcao = ganho_extra * (Kp_Semi * erro + Ki * integral + Kd_Semi * derivada)
                erro_anterior = erro

                # Calcula a nova velocidade individual de cada roda
                velocidade_esquerda = clamp(sentido_positivo*velocidade_base + correcao, -max_power, max_power)
                velocidade_direita = clamp(sentido_positivo*velocidade_base - correcao, -max_power, max_power)
                # Converte o valor calculado para inteiro
                velocidade_esquerda = int(velocidade_esquerda)
                velocidade_direita = int(velocidade_direita)
                # Aplica as velocidades aos motores
                motor.run(motor_esquerda, -velocidade_esquerda)
                motor.run(motor_direita, velocidade_direita)

        # Pausa assíncrona curta para não travar a CPU do robô
        await runloop.sleep_ms(50)

    # Para ambos os motores após completar o ciclo de 25 iterações
    motor.run(motor_esquerda, 0)
    motor.run(motor_direita, 0)


# ==============================================================================
# FUNÇÃO DE ALINHAMENTO DE SAÍDA DE INTERSEÇÃO/OBSTÁCULO
# ==============================================================================
async def saida():
    while True:
        # Se ambos os sensores encontrarem a linha preta, avança um pouco e sai do loop
        if color_sensor.color(sensor_direita) <= preto and color_sensor.color(sensor_esquerda) <= preto:
            # MUDANÇA POSSÍVEL: Ajuste o valor '350' (graus) para alterar a distância de avanço na saída
            motor.run_for_degrees(motor_direita, 350, -speed)
            motor.run_for_degrees(motor_esquerda, 350, speed)
            break
        # Se identificar obstáculo à frente ou leitura de cinza intermediário, força avanço reto
        elif color_sensor.color(sensor_frente) != cego or ((color_sensor.rgbi(sensor_direita) <= (415, 430, 460, 95) and color_sensor.rgbi(sensor_direita) >= (370, 400, 420, 80)) or (color_sensor.rgbi(sensor_esquerda) <= (410, 430, 460, 95) and color_sensor.rgbi(sensor_esquerda) >= (385, 390, 400, 80))):
            motor.run_for_time(motor_direita, 500, 2000)
            await motor.run_for_time(motor_esquerda, 500, 2000)
        # Caso contrário, dá impulsos curtos para a frente
        else:
            motor.run_for_time(motor_direita, 100, 2000)
            motor.run_for_time(motor_esquerda, 100, -2000)


# ==============================================================================
# FUNÇÃO DE CHECAGEM DA COR PRATA
# ==============================================================================
def verificar_prata(prata_counter):
    # Retorna True apenas se AMBOS os sensores estiverem dentro do intervalo da cor prata
    if prata_minimo <= color_sensor.rgbi(sensor_direita) <= prata_maximo and prata_minimo <= color_sensor.rgbi(sensor_esquerda) <= prata_maximo:
        return True
    else:
        return False


# ==============================================================================
# FUNÇÃO DE RESGATE (EXECUTADA AO ENCONTRAR A COR PRATA)
# ==============================================================================
async def prata():
    print("Cor prata identificada! Iniciando sequência de resgate e busca...")
    # MUDANÇA POSSÍVEL: Altere '600' para mudar a distância que o robô entra na sala de resgate
    motor.run_for_degrees(motor_direita, 600, 500)
    await motor.run_for_degrees(motor_esquerda, 600, -500)
    # MUDANÇA POSSÍVEL: Altere '350' para ajustar a curva inicial à esquerda dentro do resgate
    motor.run_for_degrees(motor_direita, 350, 500)
    await motor.run_for_degrees(motor_esquerda, 350, 500)

    # MUDANÇA POSSÍVEL: Se o tempo de resgate da sua competição for diferente, altere '60' (segundos)
    tempo_inicio = time()
    # Loop de busca na área de resgate durante exatamente 1 minuto (60s)
    while (time() - tempo_inicio) < 60:
        # Lê a distância em milímetros do sensor ultrassônico
        distancia = distance_sensor.distance(sensor_frente)
        # Lê as cores dos sensores de linha
        cor_esq = color_sensor.color(sensor_esquerda)
        cor_dir = color_sensor.color(sensor_direita)
        # Confirma se o robô encontrou prata novamente
        eh_prata = verificar_prata(prata_counter)

        # ----------------------------------------------------------------------
        # REGRA 1: PRETO OU PRATA -> Recua e gira 180° para voltar ao campo
        # ----------------------------------------------------------------------
        if cor_esq == preto or cor_dir == preto or eh_prata:
            print("Preto ou Prata detectado -> Recuando e girando 180°")
            # MUDANÇA POSSÍVEL: Ajuste '600' para controlar o quanto ele recua da borda
            motor.run_for_degrees(motor_direita, 600, -500)
            await motor.run_for_degrees(motor_esquerda, 600, 500)
            # MUDANÇA POSSÍVEL: Ajuste '650' para calibrar a rotação de exatos 180° do robô
            motor.run_for_degrees(motor_direita, 650, 500)
            await motor.run_for_degrees(motor_esquerda, 650, 500)

        # ----------------------------------------------------------------------
        # REGRA 2: VERDE OU VERMELHO -> Recua e gira 120°
        # ----------------------------------------------------------------------
        elif cor_esq == verde or cor_dir == verde or cor_esq == vermelho or cor_dir == vermelho:
            print("Verde ou Vermelho detectado -> Recuando e girando 120°")
            # Recua para afastar da marcação
            motor.run_for_degrees(motor_direita, 800, -500)
            await motor.run_for_degrees(motor_esquerda, 800, 500)
            # MUDANÇA POSSÍVEL: Ajuste '800' para calibrar a rotação de exatos 120° do robô
            motor.run_for_degrees(motor_direita, 800, 500)
            await motor.run_for_degrees(motor_esquerda, 800, 500)

        # ----------------------------------------------------------------------
        # REGRA 3: ENCONTRO DE PAREDE OU BOLINHA (< 10cm / 100mm no BRANCO)
        # ----------------------------------------------------------------------
        elif distancia is not None and distancia < 100 and cor_esq == branco and cor_dir == branco:
            print("Parede/Bolinha < 10cm -> Preparando super arrancada de 1.5s!")
            # Recua 300 graus para criar espaço de impulso
            motor.run_for_degrees(motor_direita, 300, -500)
            await motor.run_for_degrees(motor_esquerda, 300, 500)
            # MUDANÇA POSSÍVEL: '1500' é o tempo em ms (1.5s) e '1000' é a potência máxima de arrancada
            motor.run_for_time(motor_direita, 1500, 1000)
            await motor.run_for_time(motor_esquerda, 1500, -1000)
            # MUDANÇA POSSÍVEL: '700' é o giro de desvio após o choque. Ajuste para o ângulo desejado
            motor.run_for_degrees(motor_direita, 700, 500)
            await motor.run_for_degrees(motor_esquerda, 700, 500)
            # Recua após o impacto para descolar da parede
            motor.run_for_degrees(motor_direita, 400, -500)
            await motor.run_for_degrees(motor_esquerda, 400, 500)

        # ----------------------------------------------------------------------
        # REGRA 4: CAMINHO LIVRE (>= 10cm no BRANCO) -> Avança procurando
        # ----------------------------------------------------------------------
        elif (distancia is None or distancia >= 100) and cor_esq == branco and cor_dir == branco:
            print("Buscando parede (>= 10cm) -> Movendo para frente")
            # MUDANÇA POSSÍVEL: Ajuste '200' para mudar a distância dos passos de varredura
            motor.run_for_degrees(motor_direita, 200, 500)
            await motor.run_for_degrees(motor_esquerda, 200, -500)

        # Mantém a frequência do ciclo em 50ms para não sobrecarregar a CPU
        await runloop.sleep_ms(50)

    print("Tempo limite de 1 minuto na área de resgate finalizado!")


# ==============================================================================
# FUNÇÃO PRINCIPAL DO ROBÔ (LOOP GLOBAL DE NAVEGAÇÃO)
# ==============================================================================
async def main(integral = 0, erro_anterior = 0, run_white = False):

    while True:
        # Lê a distância do sensor frontal
        distancia = distance_sensor.distance(sensor_frente)

        # ----------------------------------------------------------------------
        # DESVIO DE OBSTÁCULO NA PISTA (Distância entre 0cm e 20cm / 200mm)
        # ----------------------------------------------------------------------
        if distancia is not None and 0 < distancia < 20:
            # MUDANÇA POSSÍVEL: Altere esses graus se o robô bater no obstáculo durante o desvio
            # Recua um pouco
            motor.run_for_degrees(motor_direita, 100, -200)
            await motor.run_for_degrees(motor_esquerda, 100, 200)
            # Gira para fora da pista
            motor.run_for_degrees(motor_direita, 525, 200)
            await motor.run_for_degrees(motor_esquerda, 525, 200)

            # Contorna o obstáculo até encontrar novamente a área branca
            while color_sensor.color(sensor_direita) == branco and color_sensor.color(sensor_esquerda) == branco:
                motor.run_for_time(motor_direita, 100, 150)
                motor.run_for_time(motor_esquerda, 100, -600)

            # Reposiciona sobre a linha preta
            motor.run_for_degrees(motor_direita, 300, 200)
            await motor.run_for_degrees(motor_esquerda, 300, -200)

            # Garante o alinhamento com o sensor esquerdo
            while color_sensor.color(sensor_esquerda) == branco:
                motor.run_for_degrees(motor_esquerda, 300, 200)

        # ----------------------------------------------------------------------
        # VERIFICAÇÃO DE QUADRADOS VERDES (INTERSEÇÃO À ESQUERDA)
        # ----------------------------------------------------------------------
        elif color_sensor.color(sensor_esquerda) == verde:
            # Inicializa a variável que indica se houve um duplo verde (dois sensores verdes simultaneamente)
            verde_verde = False

            # Se o robô estava andando em linha reta no branco, reduz a velocidade para uma leitura mais precisa
            if run_white:
                # Ajusta os motores para reduzir a velocidade de forma controlada
                motor.run(motor_direita, 10)
                motor.run(motor_esquerda, -10)

            # Pausa de 800ms para estabilizar o robô e confirmar a leitura da cor verde
            for i in range(0,1):
                await runloop.sleep_ms(800)

            # Se AMBOS os sensores forem VERDE (Retorno / Beco sem saída / Duplo Verde)
            if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                # Executa manobra de Giro de 180°
                motor.run_for_degrees(motor_direita, 75, 300)
                await motor.run_for_degrees(motor_esquerda, 75, -300)
                # Aumenta o avanço para posicionar o robô para o giro de 180°
                motor.run_for_degrees(motor_direita, 8*70, 200)
                await motor.run_for_degrees(motor_esquerda, 8*70, 200)
                # Gira o robô até que o sensor encontre a linha novamente
                while color_sensor.color(sensor_esquerda) == branco:
                    motor.run_for_time(motor_direita, 100, 200)
                    motor.run_for_time(motor_esquerda, 100, 200)
                # Avança levemente para completar a saída da interseção
                motor.run_for_time(motor_direita, 350, 200)
                await motor.run_for_time(motor_esquerda, 350, 200)
                # Marca que houve um retorno duplo verde
                verde_verde = True
                break

            # Se for apenas VERDE SIMPLES À ESQUERDA
            if not verde_verde:
                # Executa a curva de 90° para a esquerda
                motor.run_for_time(motor_esquerda, 1000, -350)
                await motor.run_for_time(motor_direita, 1000, 350)
                # Avança até relocalizar a linha preta
                while color_sensor.color(sensor_esquerda) != preto:
                    motor.run_for_time(motor_direita, 100, 200)
                    motor.run_for_time(motor_esquerda, 100, 200)
                # Avança um pouco para centralizar o robô na linha após a curva
                motor.run_for_time(motor_direita, 100, 200)
                await motor.run_for_time(motor_esquerda, 100, 200)
                # Ajusta a posição final com um pequeno movimento
                motor.run_for_time(motor_direita, 100, 300)
                await motor.run_for_time(motor_esquerda, 100, -300)

        # ----------------------------------------------------------------------
        # VERIFICAÇÃO DE QUADRADOS VERDES (INTERSEÇÃO À DIREITA)
        # ----------------------------------------------------------------------
        elif color_sensor.color(sensor_direita) == verde:
            # Inicializa a variável que indica se houve um duplo verde (dois sensores verdes simultaneamente)
            verde_verde = False

            # Se o robô estava andando em linha reta no branco, reduz a velocidade para uma leitura mais precisa
            if run_white:
                # Ajusta os motores para reduzir a velocidade de forma controlada
                motor.run(motor_direita, 10)
                motor.run(motor_esquerda, -10)

            # Pausa de 100ms para estabilizar o robô e confirmar a leitura da cor verde
            for i in range(0,1):
                await runloop.sleep_ms(100)

            # Checagem de duplo verde à direita
            if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                motor.run_for_degrees(motor_direita, 75, 300)
                await motor.run_for_degrees(motor_esquerda, 75, -300)
                motor.run_for_degrees(motor_direita, 8*70, 300)
                await motor.run_for_degrees(motor_esquerda, 8*70, 300)
                while color_sensor.color(sensor_esquerda) == branco:
                    motor.run_for_time(motor_direita, 100, 200)
                    motor.run_for_time(motor_esquerda, 100, 200)
                motor.run_for_time(motor_direita, 390, 200)
                await motor.run_for_time(motor_esquerda, 390, 200)
                verde_verde = True
                break

            # Se for apenas VERDE SIMPLES À DIREITA
            if not verde_verde:
                # Executa curva de 90° para a direita
                motor.run_for_time(motor_esquerda, 1000, -350)
                await motor.run_for_time(motor_direita, 1000, 350)
                while color_sensor.color(sensor_direita) != preto:
                    motor.run_for_time(motor_direita, 100, -200)
                    motor.run_for_time(motor_esquerda, 100, -200)
                motor.run_for_time(motor_direita, 100, 200)
                await motor.run_for_time(motor_esquerda, 100, 200)
                motor.run_for_time(motor_direita, 100, 300)
                await motor.run_for_time(motor_esquerda, 100, -300)

        # ----------------------------------------------------------------------
        # CRUZAMENTO / INTERSEÇÃO EM T OU CRUZ (AMBOS OS SENSORES NO PRETO)
        # ----------------------------------------------------------------------
        elif color_sensor.color(sensor_direita) == preto and color_sensor.color(sensor_esquerda) == preto:
            # Avança sobre o cruzamento para não travar
            motor.run_for_time(motor_direita, 1000, 320)
            await motor.run_for_time(motor_esquerda, 1000, -200)
            # Procura a linha preta novamente
            while color_sensor.reflection(sensor_direita) > 90 and color_sensor.reflection(sensor_esquerda) > 90:
                motor.run(motor_direita, -320)
                motor.run(motor_esquerda, 200)
            # Chama a rotina de alinhamento rápido
            await semiseguelinha()

        # Check contínuo para verificar se entrou na área de resgate (Prata)
        achou_prata = verificar_prata(prata_counter)
        # Se detectar Prata, chama a função assíncrona de resgate
        if achou_prata:
            await prata()

        # ----------------------------------------------------------------------
        # PARADA FINAL (AMBOS OS SENSORES NO VERMELHO)
        # ----------------------------------------------------------------------
        if color_sensor.color(sensor_direita) == vermelho and color_sensor.color(sensor_esquerda) == vermelho:
            # Desliga ambos os motores e encerra a rotina principal
            motor.run(motor_direita, 0)
            motor.run(motor_esquerda, 0)
            break

        # ----------------------------------------------------------------------
        # NAVEGAÇÃO NORMAL COM CÁLCULO PID
        # ----------------------------------------------------------------------
        else:
            # Lê o valor de reflexão de luz (0 a 100) de cada sensor
            valor_esq = color_sensor.reflection(sensor_esquerda)
            valor_dir = color_sensor.reflection(sensor_direita)
            # Calcula o desvio em relação ao centro da linha
            erro = valor_esq - valor_dir

            # Se estiver dentro da margem de erro, avança reto na máxima velocidade do branco
            if -10 < erro < 10:
                motor.run(motor_direita, vel_branco)
                motor.run(motor_esquerda, vel_branco * -1)
                run_white = True

            # Se houver curva ou desvio da linha preta
            else:
                run_white = False
                # Calcula a Integral acumulada travada pelo clamp
                integral = clamp(integral + erro, -max_integral, max_integral)
                # Calcula a variação em relação ao erro anterior
                derivada = erro - erro_anterior
                # Fórmula matemática do controle PID
                correção = ganho_extra * (Kp * erro + Ki * integral + Kd * derivada)
                erro_anterior = erro
                # Calcula a força necessária para cada motor tentar centralizar o robô
                velocidade_esquerda = clamp(sentido_positivo*velocidade_base + correção, -max_power, max_power)
                velocidade_direita = clamp(sentido_positivo*velocidade_base - correção, -max_power, max_power)
                velocidade_esquerda = int(velocidade_esquerda * 1)
                velocidade_direita = int(velocidade_direita)
                # Aplica as forças ajustadas aos motores
                motor.run(motor_esquerda, -velocidade_esquerda)
                motor.run(motor_direita, velocidade_direita)


# Inicializa o loop de eventos assíncronos e roda a função principal `main`
runloop.run(main())
