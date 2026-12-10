# Importa o recurso da matriz de LEDs do hub
from hub import light_matrix
# Importa o módulo de portas do hub para conectar motores e sensores
from hub import port
# Importa a função sleep do módulo time para pausas síncronas
from time import sleep
# Importa o módulo runloop para gerenciamento de tarefas e rotinas assíncronas (async/await)
import runloop
# Importa o módulo de controle do sensor de cor
import color_sensor
# Importa as constantes de cores predefinidas da biblioteca
import color
# Importa o módulo de controle de motores
import motor
# Importa o módulo do sensor de distância ultrassônico
import distance_sensor
# Define o valor numérico que representa o sentido de rotação positivo do motor
sentido_positivo = 1
# Define o valor numérico que representa o sentido de rotação negativo do motor
sentido_negativo = -1
# Associa o motor da roda esquerda à Porta A do Hub
motor_esquerda = port.A
# Associa o motor da roda direita à Porta B do Hub
motor_direita = port.B
# Associa o sensor de cor da esquerda à Porta D
sensor_esquerda = port.D
# Associa o sensor de cor da direita à Porta C
sensor_direita = port.C
# Associa o sensor de cor frontal à Porta E
sensor_frente = port.E
# Armazena a constante da cor preta em uma variável local
preto = color.BLACK
# Armazena a constante da cor branca em uma variável local
branco = color.WHITE
# Armazena a constante da cor verde em uma variável local
verde = color.GREEN
# Armazena a constante da cor vermelha em uma variável local
vermelho = color.RED
# Armazena a constante de cor não identificada/desconhecida (cego)
cego = color.UNKNOWN
# Define um parâmetro de tempo base em milissegundos
time = 30
# Define uma velocidade padrão negativa para rotações específicas
speed = -2000
# Ganho Proporcional do PID para a navegação principal na linha
Kp = 100 
# Ganho Integral do PID (definido como 0 para desativar a ação integral padrão)
Ki = 0 
# Ganho Derivativo do PID para suavizar oscilações na navegação principal
Kd = 0.1 
# Ganho Proporcional reduzido para o modo de navegação simplificado (SemiPID)
Kp_Semi = 40
# Ganho Integral para o modo SemiPID
Ki_Semi = 0
# Ganho Derivativo para o modo SemiPID
Kd_Semi = 0.1
# Inicializa o acumulador de erro para o cálculo do termo Integral no PID
integral = 0
# Inicializa a variável para armazenar o erro do ciclo anterior (usado na Derivada)
erro_anterior = 0
# Define a velocidade de avanço padrão/base dos motores
velocidade_base = 50
# Limite máximo absoluto de potência/velocidade aplicado aos motores
max_power = 900
# Fator multiplicador para ajustar a escala da correção do PID
ganho_extra = 0.1
# Velocidade de avanço em trechos retos totalmente brancos (PID Principal)
vel_branco = 200
# Velocidade de avanço em trechos brancos durante o modo SemiPID
vel_branco_semi = 100
# Limite máximo de acúmulo da variável integral para evitar windup
max_integral = 1000
# Tupla com os valores mínimos de RGBI (Red, Green, Blue, Intensity) para calibração do Prata
prata_minimo = (995, 995, 995, 95)
# Tupla com os valores máximos de RGBI para identificação do chão Prata
prata_maximo = (1024, 1024, 1024, 100)
# Contador para gerenciar leituras consecutivas da cor prata
prata_counter = 0

# Função auxiliar para restringir um valor dentro de um intervalo [min_val, max_val]
def clamp(val, min_val, max_val):
    # Retorna o valor limitado ao máximo e ao mínimo especificados
    return max(min(val, max_val), min_val)

# Função assíncrona do seguidor de linha simplificado (SemiPID) para correções curtas
async def semiseguelinha(integral=0, erro_anterior=0):
    # Executa o ciclo de correção exatamente 25 vezes
    for _ in range(25):
        # Verifica se o sensor esquerdo detectou a marcação verde
        if color_sensor.color(sensor_esquerda) == verde:
            # Para o motor direito imediatamente
            motor.run(motor_direita, 0)
            # Gira o motor esquerdo por 50 graus a uma velocidade de -100
            await motor.run_for_degrees(motor_esquerda, 50, -100)
        # Verifica se o sensor direito detectou a marcação verde
        elif color_sensor.color(sensor_direita) == verde:
            # Para o motor esquerdo imediatamente
            motor.run(motor_esquerda, 0)
            # Gira o motor direito por 50 graus a uma velocidade de 100
            await motor.run_for_degrees(motor_direita, 50, 100)
        # Se nenhum verde for detectado, aplica a lógica de alinhamento por reflexão
        else:
            # Lê o valor de reflexão de luz do sensor esquerdo
            valor_esq = color_sensor.reflection(sensor_esquerda)
            # Lê o valor de reflexão de luz do sensor direito
            valor_dir = color_sensor.reflection(sensor_direita)
            # Calcula a diferença (erro) entre a reflexão da esquerda e da direita
            erro = valor_esq - valor_dir

            # Se a diferença for muito pequena, considera que o robô está centralizado na linha branca
            if -15 < erro < 15:
                # Aciona o motor esquerdo em sentido de avanço
                motor.run(motor_esquerda, -vel_branco_semi)
                # Aciona o motor direito em sentido de avanço
                motor.run(motor_direita, vel_branco_semi)
            # Se houver desvio relevante, calcula a correção do PID Simplificado
            else:
                # Soma o erro à integral e limita o resultado usando o clamp
                integral = clamp(integral + erro, -max_integral, max_integral)
                # Calcula a taxa de variação do erro (derivada)
                derivada = erro - erro_anterior
                # Calcula a força de correção aplicando as constantes do SemiPID
                correcao = ganho_extra * (Kp_Semi * erro + Ki * integral + Kd_Semi * derivada)
                # Atualiza a memória do erro para a próxima iteração
                erro_anterior = erro
                # Calcula a velocidade corrigida da roda esquerda limitando ao max_power
                velocidade_esquerda = clamp(sentido_positivo * velocidade_base + correcao, -max_power, max_power)
                # Calcula a velocidade corrigida da roda direita limitando ao max_power
                velocidade_direita = clamp(sentido_positivo * velocidade_base - correcao, -max_power, max_power)
                # Aplica a velocidade calculada (convertida para inteiro) no motor esquerdo
                motor.run(motor_esquerda, -int(velocidade_esquerda))
                # Aplica a velocidade calculada (convertida para inteiro) no motor direito
                motor.run(motor_direita, int(velocidade_direita))

            # Aguarda 50 milissegundos de forma não bloqueante
            await runloop.sleep_ms(50)
    # Desliga o motor esquerdo ao término das 25 repetições
    motor.run(motor_esquerda, 0)
    # Desliga o motor direito ao término das 25 repetições
    motor.run(motor_direita, 0)

# Função para validar se a leitura RGBI de ambos os sensores está na faixa da cor Prata
def verificar_prata(prata_counter):
    # Avalia se a leitura dos sensores direito e esquerdo está dentro dos limites calibrados do prata
    if prata_minimo <= color_sensor.rgbi(sensor_direita) <= prata_maximo and prata_minimo <= color_sensor.rgbi(sensor_esquerda) <= prata_maximo:
        # Retorna verdadeiro caso ambos estejam dentro da faixa do prata
        return True
    # Retorna falso se pelo menos um dos sensores não estiver na faixa
    return False

# Função assíncrona responsável por executar a rotina da área de resgate (piso prata)
async def prata():
    # Inicia a rotação do motor direito por 1000 graus a uma velocidade de 500
    motor.run_for_degrees(motor_direita, 1000, 500)
    # Gira o motor esquerdo por 1000 graus a -500 e aguarda a conclusão do movimento
    await motor.run_for_degrees(motor_esquerda, 1000, -500)
    # Gira o motor direito por 980 graus a 800 de velocidade e aguarda a conclusão
    await motor.run_for_degrees(motor_direita, 980, 800)
    # Inicia o motor direito por 5000ms a -3000 de potência
    motor.run_for_time(motor_direita, 5000, -3000)
    # Liga o motor esquerdo por 5000ms a 3000 de potência e aguarda finalizar
    await motor.run_for_time(motor_esquerda, 5000, 3000)

    # Executa o ciclo de varredura e busca por 9 vezes
    for x in range(9):
        # Enquanto o sensor frontal não identificar nenhuma cor válida (leitura desconhecida)
        while color_sensor.color(sensor_frente) == cego:
            # Aciona o motor direito para pequenos passos de ajuste
            motor.run_for_time(motor_direita, 100, 300)
            # Aciona o motor esquerdo para pequenos passos de ajuste
            motor.run_for_time(motor_esquerda, 100, -300)
            # Aguarda 10ms antes do próximo ciclo de verificação
            await runloop.sleep_ms(10)
        # Pausa de segurança de 800ms ao detectar um alvo/obstáculo
        await runloop.sleep_ms(800)
        # Inicia avanço do motor direito por 650 graus na velocidade 1000
        motor.run_for_degrees(motor_direita, 650, 1000)
        # Executa avanço do motor esquerdo por 650 graus na velocidade -1000 e aguarda
        motor.run_for_degrees(motor_esquerda, 650, -1000)
        # Verifica se algum dos sensores encontrou a cor preta ou o chão prata novamente
        if color_sensor.color(sensor_direita) == preto or color_sensor.color(sensor_esquerda) == preto or prata_minimo <= color_sensor.rgbi(sensor_direita) <= prata_maximo or prata_minimo <= color_sensor.rgbi(sensor_esquerda) <= prata_maximo:
            # Recua o motor direito por 750ms
            motor.run_for_time(motor_direita, 750, -3000)
            # Recua o motor esquerdo por 750ms e aguarda
            await motor.run_for_time(motor_esquerda, 750, 3000)
        # Se o sensor frontal detectar a cor verde ou vermelha
        if color_sensor.color(sensor_frente) == verde or color_sensor.color(sensor_frente) == vermelho:
            # Executa um recuo curto no motor direito
            motor.run_for_time(motor_direita, 350, -3000)
            # Executa um recuo curto no motor esquerdo e aguarda
            await motor.run_for_time(motor_esquerda, 350, 3000)
        # Se for qualquer outra cor
        else:
            # Executa um recuo médio no motor direito
            motor.run_for_time(motor_direita, 550, -3000)
            # Executa um recuo médio no motor esquerdo e aguarda
            await motor.run_for_time(motor_esquerda, 550, 3000)
        # Recuo longo do motor direito para reposicionamento
        motor.run_for_time(motor_direita, 850, -3000)
        # Recuo longo do motor esquerdo para reposicionamento e aguarda
        await motor.run_for_time(motor_esquerda, 850, -3000)

    # Loop infinito de alinhamento e saída da área de resgate
    while True:
        # Enquanto o sensor frontal estiver sem leitura válida
        while color_sensor.color(sensor_frente) == cego:
            # Movimenta o motor direito em pequenas rotações
            motor.run_for_time(motor_direita, 100, 3000)
            # Movimenta o motor esquerdo em pequenas rotações
            motor.run_for_time(motor_esquerda, 100, -3000)
            # Pausa não bloqueante de 10ms
            await runloop.sleep_ms(10)
        # Se encontrar a cor verde na frente, encerra o resgate
        if color_sensor.color(sensor_frente) == verde:
            # Imprime 'Verde' no console de depuração
            print('Verde')
            # Sai do loop infinito
            break
        # Se não for verde, realiza uma manobra de correção
        else:
            # Recua o motor direito
            motor.run_for_time(motor_direita, 1250, -3000)
            # Recua o motor esquerdo e aguarda
            await motor.run_for_time(motor_esquerda, 1250, -3000)

# Função principal que coordena a lógica de tomada de decisão do robô
async def main(integral=0, erro_anterior=0, run_white=False):

    # Loop principal contínuo de execução do robô
    while True:
        # Lê a distância medida pelo sensor ultrassônico frontal
        distancia = distance_sensor.distance(sensor_frente)
        # 1. TRATAMENTO DE OBSTÁCULO: Verifica se há um objeto a menos de 10cm (100mm)
        if distancia is not None and 0 < distancia < 100:
            # Dá um pequeno recuo com o motor direito
            motor.run_for_degrees(motor_direita, 100, -200)
            # Dá um pequeno recuo com o motor esquerdo e aguarda
            await motor.run_for_degrees(motor_esquerda, 100, 200)
            # Inicia o desvio do obstáculo virando para um dos lados
            motor.run_for_degrees(motor_direita, 525, 200)
            # Conclui a curva do desvio aguardando a movimentação
            await motor.run_for_degrees(motor_esquerda, 525, 200)
            # Contorna o obstáculo até que um dos sensores encontre a cor diferente de branco
            while color_sensor.color(sensor_direita) == branco and color_sensor.color(sensor_esquerda) == branco:
                # Mantém o robô fazendo a curva ao redor do obstáculo
                motor.run_for_time(motor_direita, 100, 150)
                motor.run_for_time(motor_esquerda, 100, -600)
                # Aguarda 10ms a cada iteração
                await runloop.sleep_ms(10)
            # Inicia manobra de reentrada na pista
            motor.run_for_degrees(motor_direita, 300, 200)
            # Aguarda a movimentação de reentrada
            await motor.run_for_degrees(motor_esquerda, 300, -200)
            # Mantém o giro até que o sensor esquerdo reencontre a linha preta (saia do branco)
            while color_sensor.color(sensor_esquerda) == branco:
                # Gira o motor esquerdo para retornar à linha
                motor.run_for_degrees(sensor_esquerda, 300, 200)
                # Aguarda 10ms a cada leitura
                await runloop.sleep_ms(10)
        # 2. VERDE NA ESQUERDA (Marcador de curva à esquerda)
        elif color_sensor.color(sensor_esquerda) == verde:
            # Inicializa a flag de duplo verde como falsa
            verde_verde = False

            # Se estava em modo de avanço rápido no branco, reduz e equilibra a velocidade
            if run_white:
                motor.run(motor_direita, 10)
                motor.run(motor_esquerda, -10)
            # Aguarda 200ms para estabilização da leitura do sensor
            await runloop.sleep_ms(200)
            # Verifica se ambos os sensores leram Verde (Duplo verde = Retorno de 180°)
            if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                # Recua levemente o motor direito
                motor.run_for_degrees(motor_direita, -100, 300)
                # Recua levemente o motor esquerdo e aguarda
                await motor.run_for_degrees(motor_esquerda, -100, -300)
                # Avança uma distância calibrada para centralizar o ponto de giro
                motor.run_for_degrees(motor_direita, 4 * 70, 200)
                # Aguarda o término do avanço
                await motor.run_for_degrees(motor_esquerda, 4 * 70, 200)
                # Gira 180° até que o sensor encontre a linha novamente (saia do branco)
                while color_sensor.color(sensor_esquerda) == branco:
                    motor.run_for_time(motor_direita, 100, 200)
                    motor.run_for_time(motor_esquerda, 100, 200)
                    await runloop.sleep_ms(10)
                # Avança um pouco mais para alinhar na nova direção
                motor.run_for_time(motor_direita, 350, 200)
                await motor.run_for_time(motor_esquerda, 350, 200)
                # Sinaliza que executou a rotina de duplo verde
                verde_verde = True
            # Se não foi duplo verde, executa a Curva simples de 90° à Esquerda
            if not verde_verde:
                # Avança levemente o eixo para centralizar no cruzamento
                motor.run_for_time(motor_direita, 200, 200)
                await motor.run_for_time(motor_esquerda, 200, -200)
                # Liga os dois motores na mesma direção para girar sobre o próprio eixo à esquerda
                motor.run(motor_esquerda, 250)
                motor.run(motor_direita, 250)
                # Aguarda continuamente até o sensor DIREITO encontrar a linha preta
                while color_sensor.color(sensor_direita) != preto:
                    await runloop.sleep_ms(10)
                # Para ambos os motores imediatamente ao cruzar a linha
                motor.run(motor_esquerda, 0)
                motor.run(motor_direita, 0)
                # Realiza um pequeno ajuste fino final para alinhar o robô perfeitamente
                motor.run_for_time(motor_direita, 100, 150)
                await motor.run_for_time(motor_esquerda, 100, -150)
        # 3. VERDE NA DIREITA (Marcador de curva à direita)
        elif color_sensor.color(sensor_direita) == verde:
            # Inicializa a flag de duplo verde como falsa
            verde_verde = False

            # Se estava em navegação de reta, ajusta os motores
            if run_white:
                motor.run(motor_direita, 10)
                motor.run(motor_esquerda, -10)
            # Aguarda 200ms para confirmação de leitura
            await runloop.sleep_ms(200)
            # Verifica se é um caso de Duplo Verde (Retorno de 180°)
            if color_sensor.color(sensor_direita) == verde and color_sensor.color(sensor_esquerda) == verde:
                # Recua o motor direito
                motor.run_for_degrees(motor_direita, -100, 300)
                # Recua o motor esquerdo e aguarda
                await motor.run_for_degrees(motor_esquerda, -100, -300)
                # Avança a posição central
                motor.run_for_degrees(motor_direita, 4 * 70, 300)
                # Aguarda conclusão do avanço
                await motor.run_for_degrees(motor_esquerda, 4 * 70, 300)
                # Gira o robô até encontrar a linha preta
                while color_sensor.color(sensor_esquerda) == branco:
                    motor.run_for_time(motor_direita, 100, 200)
                    motor.run_for_time(motor_esquerda, 100, 200)
                    await runloop.sleep_ms(10)
                # Alinha o robô na pista após a curva
                motor.run_for_time(motor_direita, 100, 200)
                await motor.run_for_time(motor_esquerda, 100, 200)
                # Marca como executado
                verde_verde = True
            # Se não foi duplo verde, executa a Curva simples de 90° à Direita
            if not verde_verde:
                # Avança levemente o eixo do robô sobre a intersecção
                motor.run_for_time(motor_direita, 200, 200)
                await motor.run_for_time(motor_esquerda, 200, -200)
                # Gira o robô sobre o próprio eixo para a direita
                motor.run(motor_esquerda, -250)
                motor.run(motor_direita, -250)
                # Aguarda até o sensor ESQUERDO encontrar a linha preta
                while color_sensor.color(sensor_esquerda) != preto:
                    await runloop.sleep_ms(10)
                # Para os dois motores imediatamente
                motor.run(motor_esquerda, 0)
                motor.run(motor_direita, 0)
                # Ajuste fino de alinhamento
                motor.run_for_time(motor_direita, 100, 150)
                await motor.run_for_time(motor_esquerda, 100, -150)
        # 4. INTERSECÇÃO EM T OU CRUZAMENTO (Ambos os sensores detectam a linha preta)
        elif color_sensor.color(sensor_direita) == preto and color_sensor.color(sensor_esquerda) == preto:
            # Avança pela intersecção para ultrapassar o cruzamento
            motor.run_for_time(motor_direita, 1000, 320)
            # Aguarda a conclusão da passagem
            await motor.run_for_time(motor_esquerda, 1000, -200)
            # Caso saia da linha (ambos vejam branco com alta reflexão), corrige a rota
            while color_sensor.reflection(sensor_direita) > 90 and color_sensor.reflection(sensor_esquerda) > 90:
                motor.run(motor_direita, -320)
                motor.run(motor_esquerda, 200)
                await runloop.sleep_ms(10)
            # Chama o seguidor de linha simplificado para estabilizar após o cruzamento
            await semiseguelinha()
        # 5. ÁREA DE RESGATE: Verifica se os sensores identificaram o chão prata
        elif verificar_prata(prata_counter):
            # Executa a rotina completa da área de resgate
            await prata()
        # 6. FIM DE PERCURSO: Caso ambos os sensores detectem a marcação vermelha
        elif color_sensor.color(sensor_direita) == vermelho and color_sensor.color(sensor_esquerda) == vermelho:
            # Desliga o motor direito
            motor.run(motor_direita, 0)
            # Desliga o motor esquerdo
            motor.run(motor_esquerda, 0)
            # Sai do loop principal e encerra a execução do código
            break
        # 7. NAVEGAÇÃO NORMAL (Seguidor de Linha Proporcional-Integral-Derivativo - PID)
        else:
            # Obtém a intensidade da luz refletida pelo sensor esquerdo
            valor_esq = color_sensor.reflection(sensor_esquerda)
            # Obtém a intensidade da luz refletida pelo sensor direito
            valor_dir = color_sensor.reflection(sensor_direita)
            # Calcula o desvio/erro atual da linha
            erro = valor_esq - valor_dir
            # Se o erro for pequeno, considera linha reta e acelera
            if -10 < erro < 10:
                # Aplica velocidade de reta no motor direito
                motor.run(motor_direita, vel_branco)
                # Aplica velocidade de reta no motor esquerdo
                motor.run(motor_esquerda, vel_branco * -1)
                # Define a flag indicando aceleração em reta
                run_white = True
            # Se houver curva ou desvio da linha, calcula a correção do PID
            else:
                # Reseta a flag de aceleração em reta
                run_white = False
                # Atualiza a variável integral e restringe ao limite máximo
                integral = clamp(integral + erro, -max_integral, max_integral)
                # Calcula a derivada (diferença em relação ao erro anterior)
                derivada = erro - erro_anterior
                # Calcula o valor total do sinal de correção usando a fórmula PID
                correção = ganho_extra * (Kp * erro + Ki * integral + Kd * derivada)
                # Salva o erro atual para o próximo ciclo
                erro_anterior = erro
                # Aplica a correção na velocidade da roda esquerda e restringe aos limites
                velocidade_esquerda = clamp(sentido_positivo * velocidade_base + correção, -max_power, max_power)
                # Aplica a correção na velocidade da roda direita e restringe aos limites
                velocidade_direita = clamp(sentido_positivo * velocidade_base - correção, -max_power, max_power)
                # Envia o comando de rotação para o motor esquerdo
                motor.run(motor_esquerda, -int(velocidade_esquerda))
                # Envia o comando de rotação para o motor direito
                motor.run(motor_direita, int(velocidade_direita))
        # Aguarda 10 milissegundos para manter o ciclo de amostragem estável
        await runloop.sleep_ms(10)

# Inicia a execução do loop principal através do runloop assíncrono
runloop.run(main())
