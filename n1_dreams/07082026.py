# Importa o recurso da matriz de LEDs do hub
from hub import light_matrix
# Importa o módulo de portas do hub para conectar motores e sensores
from hub import port
# Importa a função sleep do módulo time para pausas
from time import sleep
# Importa o módulo runloop para gerenciamento de tarefas assíncronas
import runloop
# Importa o módulo de controle do sensor de cor
import color_sensor
# Importa as constantes de cores predefinidas
import color
# Importa o módulo de controle de motores
import motor
# Importa o módulo do sensor de distância ultrassônico
import distance_sensor # <--- Adicione esta importação no topo do arquivo

# Define o sentido de rotação positivo do motor
sentido_positivo = 1
# Define o sentido de rotação negativo do motor
sentido_negativo = -1
# Associa o motor esquerdo à Porta B
motor_esquerda = port.A
# Associa o motor direito à Porta A
motor_direita = port.B
# Conexão do motor da garra na Porta F (desativado/comentado)
#motor_garra = port.F
# Associa o sensor de cor esquerdo à Porta C
sensor_esquerda = port.D
# Associa o sensor de cor direito à Porta D
sensor_direita = port.C
# Associa o sensor de cor frontal à Porta F
sensor_frente = port.E

# Define a constante para a cor preta
preto = color.BLACK
# Define a constante para a cor branca
branco = color.WHITE
# Define a constante para a cor verde
verde = color.GREEN
# Define a constante para a cor vermelha
vermelho = color.RED
# Define a constante para cor desconhecida/não identificada
cego = color.UNKNOWN

# Define o tempo padrão para certas manobras (em ms)
time = 30
# Define a velocidade padrão para movimentação dos motores
speed = -2000

# Parâmetros PID (Normal)
# Constante Proporcional: intensidade do ajuste de retorno à linha
Kp = 100 # Velocidade para voltar para a linha
# Constante Integral: acúmulo do erro no tempo (desativada)
Ki = 0 # Velocidade de giro
# Constante Derivativa: amortecimento para evitar oscilações
Kd = 0.1 #Quantidade que balança

# Parâmetros PID (SemiPID)
# Constante Proporcional reduzida para o algoritmo SemiPID
Kp_Semi = 40
# Constante Integral para o SemiPID
Ki_Semi = 0
# Constante Derivativa para o SemiPID
Kd_Semi = 0.1

# Inicializa a variável do termo integral do PID em zero
integral = 0
# Inicializa o erro anterior em zero para cálculo da derivada
erro_anterior = 0

# Define a velocidade base dos motores na navegação PID
velocidade_base = 50
# Define o limite máximo de potência enviado aos motores
max_power =900
# Fator de escala para suavizar a correção do PID
ganho_extra = 0.1

# Velocidade de avanço rápido quando o robô está reto no branco (PID normal)
vel_branco = 200
# Velocidade de avanço rápido quando reto no branco (SemiPID)
vel_branco_semi = 100

# Valor máximo para travar a acumulação da integral (evita windup)
max_integral = 1000# limite para integral windup



# Limite inferior de valores RGBI para identificação do tom de Prata
prata_minimo = (995, 995, 995, 95)
# Limite superior de valores RGBI para identificação do tom de Prata
prata_maximo = (1024, 1024, 1024, 100)
# Contador para confirmações da leitura de Prata
prata_counter = 0


# Função auxiliar para limitar um valor entre o mínimo e o máximo especificados
def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)


# Função assíncrona do seguidor de linha simplificado (SemiPID)
async def semiseguelinha(integral = 0, erro_anterior = 0):
    # Executa o laço de correção por 25 iterações rápidas
    for _ in range(25):
        # Se o sensor esquerdo detectar verde, ajusta girando levemente à esquerda
        if color_sensor.color(sensor_esquerda) == verde:
            motor.run(motor_direita, 0)
            await motor.run_for_degrees(motor_esquerda, 50, -100)
        # Se o sensor direito detectar verde, ajusta girando levemente à direita
        elif color_sensor.color(sensor_direita) == verde:
            motor.run(motor_esquerda, 0)
            await motor.run_for_degrees(motor_direita, 50, 100)
        # Se nenhum sensor vir verde, executa a lógica PID para seguir a linha
        else:
            # Lê o valor de reflexão de luz do sensor esquerdo
            valor_esq = color_sensor.reflection(sensor_esquerda)
            # Lê o valor de reflexão de luz do sensor direito
            valor_dir = color_sensor.reflection(sensor_direita)
            # Calcula o erro de centralização da linha
            erro = valor_esq - valor_dir

            # Se o erro for pequeno (robô praticamente alinhado), avança reto
            if -15 < erro < 15:
                # Se erro é pequeno, segue em frente rápido
                motor.run(motor_esquerda, -vel_branco_semi)
                motor.run(motor_direita, vel_branco_semi)
            # Se o erro for significativo, calcula as correções do PID
            else:
                # Atualiza o termo integral garantindo que fique dentro do limite pré-definido
                integral = clamp(integral + erro, -max_integral, max_integral)
                # Calcula a variação do erro (derivada)
                derivada = erro - erro_anterior

                # Calcula o valor total da correção PID ponderada pelo ganho extra
                correcao = ganho_extra * (Kp_Semi * erro + Ki * integral + Kd_Semi * derivada)
                # Salva o erro atual para a próxima iteração
                erro_anterior = erro

                # Aplica a correção na velocidade das rodas esquerda e direita travando nos limites
                velocidade_esquerda = clamp(sentido_positivo*velocidade_base + correcao, -max_power, max_power)
                velocidade_direita = clamp(sentido_positivo*velocidade_base - correcao, -max_power, max_power)

                # Converte o cálculo da velocidade do motor esquerdo para inteiro
                velocidade_esquerda = int(velocidade_esquerda)
                # Converte o cálculo da velocidade do motor direito para inteiro
                velocidade_direita = int(velocidade_direita)

                # Aciona o motor esquerdo na velocidade calculada
                motor.run(motor_esquerda, -velocidade_esquerda)
                # Aciona o motor direito na velocidade calculada
                motor.run(motor_direita, velocidade_direita)

        # Pausa assíncrona curta de 50 milissegundos para dar tempo de resposta aos motores
        await runloop.sleep_ms(50)

    # Para o motor esquerdo após concluir o ciclo do algoritmo
    motor.run(motor_esquerda, 0)
    # Para o motor direito após concluir o ciclo do algoritmo
    motor.run(motor_direita, 0)

# Função assíncrona responsável por manobras de saída
async def saida():
    # Mantém o laço ativo até encontrar uma condição de saída
    while True:
        # Se ambos os sensores detectarem preto ou tons mais escuros
        if color_sensor.color(sensor_direita) <= preto and color_sensor.color(sensor_esquerda) <= preto:
            # Gira o motor direito por 350 graus
            motor.run_for_degrees(motor_direita, 350, -speed)
            # Gira o motor esquerdo por 350 graus em sentido oposto
            motor.run_for_degrees(motor_esquerda, 350, speed)
            # Interrompe o laço de repetição
            break

        # Se o sensor frontal vir algo diferente de 'cego' ou se leituras RGBI específicas forem atingidas
        elif color_sensor.color(sensor_frente) != cego or ((color_sensor.rgbi(sensor_direita) <= (415, 430, 460, 95) and color_sensor.rgbi(sensor_direita) >= (370, 400, 420, 80)) or (color_sensor.rgbi(sensor_esquerda) <= (410, 430, 460, 95) and color_sensor.rgbi(sensor_esquerda) >= (385, 390, 400, 80))):
            # Move o motor direito para a frente por 500 ms a 2000 de velocidade
            motor.run_for_time(motor_direita, 500, 2000)
            # Move o motor esquerdo aguardando o término da manobra
            await motor.run_for_time(motor_esquerda, 500, 2000)
        # Caso não cumpra nenhuma das condições anteriores, faz uma rotação simples
        else:
            # Move o motor direito por 100 ms a 2000 de velocidade
            motor.run_for_time(motor_direita, 100, 2000)
            # Move o motor esquerdo por 100 ms no sentido inverso
            motor.run_for_time(motor_esquerda, 100, -2000)

# Função para checar se a leitura dos sensores corresponde ao chão Prata
def verificar_prata(prata_counter):
    # Verifica se os sensores direito e esquerdo estão dentro da faixa RGBI de cor Prata
    if prata_minimo <= color_sensor.rgbi(sensor_direita) <= prata_maximo and prata_minimo <= color_sensor.rgbi(sensor_esquerda) <= prata_maximo:
        # Retorna Verdadeiro se ambos lerem prata
        return True
    else:
        # Retorna Falso caso contrário
        return False

# Função assíncrona responsável pela rotina da área de resgate (Prata)
async def prata():
    # Entra na sala do resgate e se posiciona
    motor.run_for_degrees(motor_direita, 1000, 500)
    # Move a roda esquerda por 2000 graus
    await motor.run_for_degrees(motor_esquerda, 1000, -500)
    # Ajusta o ângulo do robô avançando com o motor direito por 980 graus
    await motor.run_for_degrees(motor_direita, 980, 800)
    # Comando de rotação desativado no momento
    #await motor.run_for_degrees(motor_esquerda, 980, 800)
    # Executa movimento contínuo dos motores por 5 segundos para alinhar
    motor.run_for_time(motor_direita, 5000, -3000)
    # Aguarda a conclusão do movimento do motor esquerdo por 5 segundos
    await motor.run_for_time(motor_esquerda, 5000, 3000)


    # Comando para abaixar a garra do robô (desativado)
    #await motor.run_for_degrees(motor_garra, 1000, -1000)

    # Inicia padrão de busca para capturar até 9 vítimas na área
    for x in range(9):

        # Avança em pequenos incrementos enquanto o sensor da porta E não detectar nada
        while color_sensor.color(port.E) == cego:
            motor.run_for_time(motor_direita, 100, 300)
            motor.run_for_time(motor_esquerda, 100, -300)
        # Aguarda 800 milissegundos após detectar algo
        await runloop.sleep_ms(800)
        # Nota técnica do autor no código
        #PAREI AQUI - CONTINUAR ...
        # Avança 650 graus com a roda direita
        motor.run_for_degrees(motor_direita, 650, 1000)
        # Avança 650 graus com a roda esquerda
        motor.run_for_degrees(motor_esquerda, 650, -1000)
        # Se encontrar preto ou prata, realiza manobra de recuo por 750 ms
        if color_sensor.color(sensor_direita) == preto or color_sensor.color(sensor_esquerda) == preto or prata_minimo <= color_sensor.rgbi(sensor_direita) <= prata_maximo or prata_minimo <= color_sensor.rgbi(sensor_esquerda) <= prata_maximo:
            motor.run_for_time(motor_direita, 750, -3000)
            await motor.run_for_time(motor_esquerda, 750, 3000)
        # Se o sensor frontal ver verde ou vermelho, faz um recuo mais curto
        if color_sensor.color(sensor_frente) == verde or color_sensor.color(sensor_frente) == vermelho:
            motor.run_for_time(motor_direita, 350, -3000)
            await motor.run_for_time(motor_esquerda, 350, 3000)
        # Caso contrário, recua com um tempo ligeiramente maior
        else:
            motor.run_for_time(motor_direita, 550, -3000)
            await motor.run_for_time(motor_esquerda, 550, 3000)
        # Realiza manobra de recuo reta final por 850 ms
        motor.run_for_time(motor_direita, 850, -3000)
        await motor.run_for_time(motor_esquerda, 850, -3000)

    # Laço para encontrar a zona de evacuação/resgate marcada em verde
    while True:
        # Gira em pequenos passos até o sensor da Porta E identificar algo
        while color_sensor.color(port.E) == cego:
            motor.run_for_time(motor_direita, 100, 3000)
            motor.run_for_time(motor_esquerda, 100, -3000)

        # Se o sensor identificar a cor verde (zona de resgate)
        if color_sensor.color(port.E) == verde:
            # Imprime confirmação no console
            print('Verde')
            # Sai do laço de busca
            break

        # Caso contrário, continua procurando fazendo uma curva por 1250 ms
        else:
            motor.run_for_time(motor_direita, 1250, -3000)
            await motor.run_for_time(motor_esquerda, 1250, -3000)

# Função principal de execução assíncrona do robô
async def main(integral = 0, erro_anterior = 0, run_white = False):

    # Ajuste inicial da posição da garra (desativado)
    #motor.run_for_degrees(motor_garra, 152, 300)

    # Laço principal de execução constante (loop do robô)
    while True:
        # Lê a distância do sensor ultrassônico frontal em milímetros
        distancia = distance_sensor.distance(sensor_frente)

        # Filtro de segurança: verifica se a leitura é válida (não é None), maior que 0 e menor que 10 cm (100mm)
        if distancia is not None and 0 < distancia < 100:

            # Recua ligeiramente a roda direita
            motor.run_for_degrees(motor_direita, 100, -200)
            # Gira a roda esquerda para iniciar o desvio do obstáculo
            await motor.run_for_degrees(motor_esquerda, 100, 200)

            # Avança o motor direito para desviar a lateral do obstáculo
            motor.run_for_degrees(motor_direita, 525, 200)
            # Avança o motor esquerdo simultaneamente
            await motor.run_for_degrees(motor_esquerda, 525, 200)


            # Enquanto ambos os sensores de cor estiverem sobre o espaço branco
            while color_sensor.color(sensor_direita) == branco and color_sensor.color(sensor_esquerda) == branco:
                # Gira o motor direito levemente
                motor.run_for_time(motor_direita, 100, 150)
                # Gira o motor esquerdo em sentido inverso para curva acentuada de retorno
                motor.run_for_time(motor_esquerda, 100, -600)
            # Avança motor direito por 300 graus para alinhar
            motor.run_for_degrees(motor_direita, 300, 200)
            # Recua motor esquerdo por 300 graus para finalizar alinhamento
            await motor.run_for_degrees(motor_esquerda, 300, -200)
            # Enquanto o sensor esquerdo estiver vendo branco, ajusta a posição até reencontrar a linha
            while color_sensor.color(sensor_esquerda) == branco:
                motor.run_for_degrees(motor_esquerda, 300, 200)


        # Tratamento de interseção verde detectada no sensor esquerdo
        elif color_sensor.color(sensor_esquerda) == verde:
            # Variável de controle para verificar se ambos os sensores viram verde
            verde_verde = False

            # Ajuste de velocidade caso estivesse correndo no branco
            if run_white:
                        motor.run(motor_direita, 10)
                        motor.run(motor_esquerda, -10)

            # Laço para confirmação da leitura de verde
            for i in range(0,1):

                # Pausa de 800 ms para verificação do sensor
                await runloop.sleep_ms(800)
                # Se ambos os sensores virem verde, trata como um duplo verde (retorno/beco sem saída)
                if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                    # Gira para reposicionar
                    motor.run_for_degrees(motor_direita, -100, 300)
                    await motor.run_for_degrees(motor_esquerda, -100, -300)
                    # Avança ambas as rodas para dar meia volta/desvio
                    motor.run_for_degrees(motor_direita, 4*70, 200)
                    await motor.run_for_degrees(motor_esquerda, 4*70, 200)
                    # Busca a linha preta até encontrar a área branca
                    while color_sensor.color(sensor_esquerda) == branco:
                        motor.run_for_time(motor_direita, 100, 200)
                        motor.run_for_time(motor_esquerda, 100, 200)
                    # Avança por mais 350 ms para alinhar
                    motor.run_for_time(motor_direita, 350, 200)
                    await motor.run_for_time(motor_esquerda, 350, 200)
                    # Define a flag como verdadeira para ignorar a curva simples
                    verde_verde = True
                    # Sai da verificação do laço
                    break

            # Se não for um duplo verde, executa a curva de 90° para a esquerda
            if not verde_verde:

                # Move os motores em sentidos opostos para virar a 90°
                motor.run_for_time(motor_esquerda, 1000, -100)
                await motor.run_for_time(motor_direita, 1000, 100)
                # Opções alternadas de trajetórias comentadas
                #motor.run_for_time(motor_esquerda, 550, speed)
                #await motor.run_for_time(motor_direita, 1500, 100)
                #motor.run_for_degrees(motor_direita, 7*70, -speed)
                #await motor.run_for_degrees(motor_esquerda,4*70, -speed)

                # Gira até o sensor esquerdo reencontrar a linha preta
                while color_sensor.color(sensor_esquerda) != preto:
                    motor.run_for_time(motor_direita, 100, 200)
                    motor.run_for_time(motor_esquerda, 100, 200)

                # Pequeno impulso de alinhamento
                motor.run_for_time(motor_direita, 100, 200)
                await motor.run_for_time(motor_esquerda, 100, 200)

                # Pequena rotação fina para travar o robô na linha
                motor.run_for_time(motor_direita, 100, 300)
                await motor.run_for_time(motor_esquerda, 100, -300)
        # Tratamento de interseção verde detectada no sensor direito
        elif color_sensor.color(sensor_direita) == verde:
            # Variável de controle para checar se é um duplo verde
            verde_verde = False

            # Desacelera se estivesse no modo de alta velocidade no branco
            if run_white:
                        motor.run(motor_direita, 10)
                        motor.run(motor_esquerda, -10)

            # Executa a verificação
            for i in range(0,1):

                # Pausa rápida de 100 ms para estabilização do sensor
                await runloop.sleep_ms(100)
                # Se ambos virem verde, trata como retorno de 180°
                if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                    motor.run_for_degrees(motor_direita, -100, 300)
                    await motor.run_for_degrees(motor_esquerda, -100, -300)
                    motor.run_for_degrees(motor_direita, 4*70, 300)
                    await motor.run_for_degrees(motor_esquerda, 4*70, 300)
                    while color_sensor.color(sensor_esquerda) == branco:
                        motor.run_for_time(motor_direita, 100, 200)
                        motor.run_for_time(motor_esquerda, 100, 200)
                    motor.run_for_time(motor_direita, 100, 200)
                    await motor.run_for_time(motor_esquerda, 100, 200)
                    verde_verde = True
                    break

            # Se for apenas verde na direita, executa curva de 90° para a direita
            if not verde_verde:

                # Move os motores para efetuar a curva à direita
                motor.run_for_time(motor_esquerda, 150, 350)
                await motor.run_for_time(motor_direita, 100, -350)
                # Opção de trajetória alternativa comentada
                #await motor.run_for_time(motor_esquerda, 750, speed)
                #motor.run_for_degrees(motor_direita, 7*70, -speed)
                #await motor.run_for_degrees(motor_esquerda,4*70, -speed)

                # Gira os motores no sentido de busca até reencontrar o preto
                while color_sensor.color(sensor_direita) != preto:
                    motor.run_for_time(motor_direita, 100, 200)
                    motor.run_for_time(motor_esquerda, 100, -200)

                # Avanca levemente para estabilizar
                motor.run_for_time(motor_direita, 100, 200)
                await motor.run_for_time(motor_esquerda, 100, 200)

                # Ajusta a rotação final do robô
                motor.run_for_time(motor_direita, 100, 300)
                await motor.run_for_time(motor_esquerda, 100, -300)

        # Tratamento para quando ambos os sensores encontram a linha preta (Cruzamento/Interseção)
        elif color_sensor.color(sensor_direita) == preto and color_sensor.color(sensor_esquerda) == preto:
            # Opções de movimento comentadas
            #motor.run_for_time(motor_direita, 250, 100)
            #await motor.run_for_time(motor_esquerda, 250, 100)
            # Realiza um avanço programado para passar o cruzamento
            motor.run_for_time(motor_direita, 1000, 320)
            await motor.run_for_time(motor_esquerda, 1000, -200)
            # Gira enquanto a reflexão de ambos for muito alta (no branco)
            while color_sensor.reflection(sensor_direita) > 90 and color_sensor.reflection(sensor_esquerda) > 90:
                motor.run(motor_direita, -320)
                motor.run(motor_esquerda, 200)
            # Chama a rotina assíncrona do seguidor simplificado para realinhar
            await semiseguelinha()

        # Verifica se o chão é Prata chamando a função de validação
        achou_prata = verificar_prata(prata_counter)

        # Se identificou a cor Prata, inicia a rotina da área de resgate
        if achou_prata:
            await prata()

        # Verifica a condição final da pista (Faixa Vermelha)
        if color_sensor.color(sensor_direita) == vermelho and color_sensor.color(sensor_esquerda) == vermelho:
            # Para o motor direito completamente
            motor.run(motor_direita, 0)
            # Para o motor esquerdo completamente
            motor.run(motor_esquerda, 0)
            # Encerra o laço do robô (Fim do percurso)
            break

        # Execução principal do controle PID (quando navegando normal na linha)
        else:
            # Lê o nível de reflexão do sensor esquerdo
            valor_esq = color_sensor.reflection(sensor_esquerda)
            # Lê o nível de reflexão do sensor direito
            valor_dir = color_sensor.reflection(sensor_direita)
            # Calcula o erro entre os dois sensores
            erro = valor_esq - valor_dir

            # Se o erro for pequeno, avança em velocidade de reta rápida
            if -10 < erro < 10:
                motor.run(motor_direita, vel_branco)
                motor.run(motor_esquerda, vel_branco * -1)
                run_white = True

            # Se estiver fora do centro, calcula as correções PID
            else:
                run_white = False
                # Acumula o erro no termo integral travado nos limites
                integral = clamp(integral + erro, -max_integral, max_integral)
                # Calcula o termo derivativo
                derivada = erro - erro_anterior

                # Calcula o valor total de correção multiplicando as constantes e ganhos
                correção = ganho_extra * (Kp * erro + Ki * integral + Kd * derivada)
                # Salva o erro atual para o próximo ciclo
                erro_anterior = erro

                # Calcula a nova velocidade do motor esquerdo travando em max_power
                velocidade_esquerda = clamp(sentido_positivo*velocidade_base + correção, -max_power, max_power)
                # Calcula a nova velocidade do motor direito travando em max_power
                velocidade_direita = clamp(sentido_positivo*velocidade_base - correção, -max_power, max_power)

                # Converte os resultados para números inteiros
                velocidade_esquerda = int(velocidade_esquerda * 1)
                velocidade_direita = int(velocidade_direita)


                # Aplica as velocidades ajustadas aos motores
                motor.run(motor_esquerda, -velocidade_esquerda)
                motor.run(motor_direita, velocidade_direita)


# Executa a função principal `main()` através do gerenciador assíncrono `runloop`
runloop.run(main())
