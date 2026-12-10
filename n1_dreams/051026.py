# ==============================================================================
# ROBÔ SEGUELINHA + SALA DE MISSÃO AVANÇADA (COM SETAS NA MATRIZ DE LED)
# ==============================================================================
import color# Importa o módulo de cores do hub
import color_sensor# Importa o módulo para controle do sensor de cor
import distance_sensor# Importa o módulo para controle do sensor de distância
import hub# Importa o módulo principal com recursos nativos do hub
import math# Importa funções matemáticas do Python
import motor# Importa o módulo de controle dos motores
import runloop# Importa o gerenciador de tarefas assíncronas
from hub import motion_sensor, port, light_matrix# Importa os sensores de movimento, portas e matriz de luz do hub
from time import sleep, ticks_diff, ticks_ms, time# Importa funções de gerenciamento de tempo e delays

# ==============================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS
# ==============================================================================
CFG_PORTAS = {# Dicionário mapeando as portas físicas dos componentes
    "motor_esq": port.B,# Define a porta B para o motor esquerdo
    "motor_dir": port.A,# Define a porta A para o motor direito
    "sensor_esq": port.D,# Define a porta D para o sensor de cor esquerdo
    "sensor_dir": port.C,# Define a porta C para o sensor de cor direito
    "sensor_frente": port.F,# Define a porta F para o sensor ultrassônico frontal
    "sensor_tras": port.E # define a porta E para o sensor ultrassonico trazeiro
}# Fim do dicionário de portas

CFG_GERAL = {# Dicionário com parâmetros de configuração geral do robô
    "sentido_global": 1,# Define a orientação padrão de rotação dos motores
    "ganho_extra": 1,# Multiplicador global aplicado aos ganhos do PID
    "vel_padrao": 1000,# Velocidade padrão padrão para navegação genérica
    "vel_giro": 150,# Velocidade padrão usada nas manobras de giro
    "graus_por_cm": 20.4,# Fator de conversão aproximado de graus do motor para centímetros
    "cor_cego": -1,# Valor de fallback quando uma cor não é identificada
}# Fim do dicionário geral

CFG_SEGUE_LINHA = {# Parâmetros de ajuste para a navegação por PID (Segue-Linha principal)
    "controle_brusco": 5.0,# Ganho Proporcional (Kp) do algoritmo PID
    "ajuste_fino": 0.0,# Ganho Integral (Ki) do algoritmo PID
    "freio": 0.1,# Ganho Derivativo (Kd) do algoritmo PID
    "max_power": 500,# Potência máxima de saída permitida para os motores
    "max_integral": 1000,# Limite máximo para o acúmulo do erro integral (Anti-windup)
    "vel_base": 220,# Velocidade de cruzeiro sobre a linha preta
    "vel_branco": 300,# Velocidade máxima adotada quando os dois sensores detectam branco
    "limiar_erro": 0,# Margem de tolerância aceitável para considerar o erro nulo
}# Fim da configuração do segue-linha

CFG_SEMI_SEGUE_LINHA = {# Parâmetros de ajuste para o PID reduzido (Semi-Segue-Linha)
    "controle_brusco": 5.0,# Ganho Proporcional (Kp) suavizado
    "ajuste_fino": 0.0,# Ganho Integral (Ki) suavizado
    "freio": 0.1,# Ganho Derivativo (Kd) suavizado
    "max_power": 250,# Limite de potência reduzido para manobras controladas
    "max_integral": 1000,# Limite para o acúmulo do erro integral
    "vel_base": 120,# Velocidade de cruzeiro reduzida para o modo secundário
    "vel_branco": 120,# Velocidade de alinhamento no branco
    "limiar_erro": 15,# Margem de erro mais tolerante
    "graus_correcao_limao": 50,# Ângulo de rotação de motor para correção sobre o marcador verde
    "vel_correcao_limao": 75,# Velocidade aplicada na correção sobre o marcador verde
}# Fim da configuração do semi-segue-linha

CFG_LIMAO = {# Parâmetros para detecção e manobras do marcador verde (Limão)
    "graus_confirmacao": 20,# Deslocamento em graus para confirmar o marcador de cor
    "graus_recuo_duplo": 180,# Recuo em graus em caso de marcador duplo (meia-volta)
    "angulo_duplo": 180,# Ângulo do giroscópio para realizar o retorno de 180 graus
    "graus_avanco_simples": 300,# Deslocamento à frente antes de realizar a curva
    "angulo_esq": -85,# Ângulo de giro no giroscópio para curva à esquerda
    "angulo_dir": 85,# Ângulo de giro no giroscópio para curva à direita
    "vel_avanco": 250,# Velocidade dos motores nos trechos em reta da manobra
    "vel_giro": 300,# Velocidade dos motores nas rotações
}# Fim da configuração do marcador limão

CFG_PRETO_PRETO = {# Parâmetros para cruzamentos em T ou interseções pretas
    "tempo_frente": 1000,# Tempo (ms) de avanço para transpor o cruzamento
    "vel_frente_dir": -180,# Velocidade do motor direito durante a travessia
    "vel_frente_esq": -120,# Velocidade do motor esquerdo durante a travessia
    "iteracoes_semi_pid": 25,# Quantidade de passos de verificação no modo semi-PID
}# Fim da configuração do cruzamento preto-preto

CFG_OBJETO = {# Parâmetros do desvio geométrico de obstáculos
    "distancia_minima_mm": 100,# Distância limite em mm para acionar a desvio
    "lado_desvio": "direita",# Direção inicial da manobra de contorno
    "graus_recuo_inicial": 180,# Rotação do motor no recuo inicial de segurança
    "graus_frente_1": 790,# Rotação para afastar o robô lateralmente do objeto
    "graus_frente_2": 1800,# Rotação para ultrapassar a extensão do objeto
    "graus_frente_3": 700,# Rotação para retornar em direção à linha
    "graus_recuo_final": 180,# Ajuste final de posição ao retomar a pista
    "vel_giro": 150,# Velocidade empregada nas curvas do desvio
    "vel_avanco": 250,# Velocidade nos trechos retos do contorno
}# Fim da configuração do objeto

CFG_MISSAO = {# Parâmetros de navegação na Sala de Resgate / Missão
    "tempo_maximo_s": 120,# Tempo limite (em segundos) de permanência na área
    "graus_entrada_sala": 900,# Deslocamento em graus para adentrar completamente a sala
    "vel_frente_busca": 300,# Velocidade de varredura no interior da área
    "distancia_ultrassonico_mm": 100,# Distância de parada diante de obstáculos/muros
    # LIMAO/RED
    "area_missao": {# Subconfiguração ao encontrar áreas marcadas (Verde/Vermelho)
        "vel_frente": 150,# Velocidade reduzida de aproximação
        "tempo_frente_ms": 1000,# Duração do avanço sobre a área
        "tempo_pausa_ms": 1000,# Tempo de parada para simulação da missão
        "graus_recuo": 1050,# Distância de recuo pós-atendimento
        "vel_recuo": 250,# Velocidade de retorno
        "lado_giro": "direita",# Direção do giro de saída
        "vel_giro": 100,# Velocidade da curva
    },# Fim da subconfiguração de área de missão
    "muro": {# Subconfiguração do comportamento ao encontrar paredes/muros
        "distancia_frente_mm": 100,# 15 cm — parede confirmada à frente
        "distancia_tras_mm": 650,#mm — sensor traseiro também perto (encurralado)
        "vel_frente": 100,# Velocidade de aproximação à parede
        "tempo_frente_ms": 1000,# Tempo de contato/aproximação,
        "tempo_pausa_ms": 1000,
        "graus_recuo": 90,# Distância em graus para se afastar da parede
        "vel_recuo": 100,# Velocidade na manobra de ré
        "angulo_base": 90,# Ângulo base de giro para mudar de direção
        "incremento": 30,# Adicional de rotação por parede subsequente
        "lado_giro": "direita",# Direção padrão de fuga do muro
        "vel_giro": 80,# Velocidade de rotação
    },# Fim da subconfiguração de muro
    "saida": {# Subconfiguração da estratégia de fuga/saída da sala
        "vel_maxima": 300,# Velocidade máxima na varredura de emergência
        "vel_giro": 150,# Velocidade para reorientação de rumo
        "distancia_objeto_mm": 100,# Distância mínima dos obstáculos no trajeto
        "graus_recuo_objeto": 300,# Recuo ao atingir um obstáculo no caminho de saída
        "angulo_giro_objeto": 45,# Correção de trajetória em graus
        "lado_giro_objeto": "direita",# Direção da correção do rumo
    },# Fim da subconfiguração de saída
}# Fim da configuração da missão

CFG_CORES = {# Tabela de mapeamento de cores e limiares do sensor
    "preto": color.BLACK,# Constante de cor preta
    "branco": color.WHITE,# Constante de cor branca
    "limao": color.GREEN,# Constante para a cor verde (marcador limão)
    "fogo": color.RED,# Constante para a cor vermelha (marcador fogo)
    "prata_reflexao_min": 85,# Limiar mínimo de reflexão de luz para a fita prata
    "prata_rgbi_min": 850,# Valor mínimo nos canais RGBI para validar a cor prata
    "limite_reflexao_cruzamento": 85,# Valor limite de luz refletida para validar o cruzamento
}# Fim da configuração de cores

# ==============================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO
# ==============================================================================
m_esq = CFG_PORTAS["motor_esq"]# Atribui a porta do motor esquerdo a uma variável curta
m_dir = CFG_PORTAS["motor_dir"]# Atribui a porta do motor direito a uma variável curta
s_esq = CFG_PORTAS["sensor_esq"]# Atribui a porta do sensor esquerdo a uma variável curta
s_dir = CFG_PORTAS["sensor_dir"]# Atribui a porta do sensor direito a uma variável curta
s_frente = CFG_PORTAS["sensor_frente"]# Atribui a porta do sensor ultrassônico frontal a uma variável curta
s_tras = CFG_PORTAS["sensor_tras"]# Atribui a porta do sensor ultrassônico traseiro a uma variável curta

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação física do motor esquerdo
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação física do motor direito

# ==============================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MOVIMENTO
# ==============================================================================
def clamp(val, min_val, max_val):# Define a função de limitação (saturação) de valores
    return max(min(val, max_val), min_val)# Mantém o valor 'val' dentro do intervalo [min_val, max_val]

def verificar_prata():# Função para validar a presença da fita prata
    ref_esq = color_sensor.reflection(s_esq)# Lê o nível de reflexão de luz do sensor esquerdo
    ref_dir = color_sensor.reflection(s_dir)# Lê o nível de reflexão de luz do sensor direito
    limite_ref = CFG_CORES["prata_reflexao_min"]# Obtém o limiar mínimo de reflexão da configuração

    if ref_esq >= limite_ref or ref_dir >= limite_ref:# Verifica se algum sensor ultrapassou o brilho mínimo
        c_esq = color_sensor.rgbi(s_esq)# Obtém as leituras brutas em RGBI do sensor esquerdo
        c_dir = color_sensor.rgbi(s_dir)# Obtém as leituras brutas em RGBI do sensor direito
        min_rgbi = CFG_CORES["prata_rgbi_min"]# Obtém a intensidade RGBI mínima exigida

        def eh_prata(cor):# Função interna para validar os canais RGB
            if cor is None:# Retorna Falso se a leitura falhar
                return False# Aborta a checagem
            return cor[0] >= min_rgbi and cor[1] >= min_rgbi and cor[2] >= min_rgbi# Retorna Verdadeiro se R, G e B estiverem acima do limiar

        if (ref_esq >= limite_ref and eh_prata(c_esq)) or (# Valida o sensor esquerdo por reflexão e RGB
            ref_dir >= limite_ref and eh_prata(c_dir)# Valida o sensor direito por reflexão e RGB
        ):# Fim da condição de validação
            print("[PRATA CONFIRMADO VIA REFLEXAO + RGBI]")# Imprime mensagem de confirmação no console
            return True# Retorna Verdadeiro se a fita prata for confirmada

    return False# Retorna Falso caso contrário

def obter_yaw():# Função para leitura do ângulo Yaw (giro sobre o próprio eixo)
    try:# Tenta método de leitura mais recente
        return float(motion_sensor.yaw_angle())# Retorna o valor do Yaw em graus
    except AttributeError:# Tratamento para versão legada da biblioteca
        return float(motion_sensor.tilt_angles()[0]) / 10.0# Retorna o ângulo normalizado com divisão por 10

async def girar_giroscopio(angulo_alvo, velocidade):# Função assíncrona para giros precisos usando o giroscópio
    if angulo_alvo == 0:# Se o ângulo requisitado for zero
        return# Sai da função sem executar manobras

    try:# Tenta resetar o eixo Yaw para zero
        motion_sensor.reset_yaw(0)# Zera a referência do giroscópio
    except AttributeError:# Tratamento para bibliotecas que não aceitam o reset
        pass# Ignora a exceção
    await runloop.sleep_ms(50)# Aguarda 50 milissegundos para estabilização do sensor

    print("--- Iniciando Giro ---")# Registra o início da operação no console
    yaw_inicial = obter_yaw()# Grava o valor numérico inicial do Yaw
    angulo_viajado = 0# Inicializa o acumulador do ângulo decorrido

    if angulo_alvo > 0:# Se o giro for para a direita (ângulo positivo)
        motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Liga o motor esquerdo para frente
        motor.run(m_dir, -velocidade * POLARIDADE_DIR)# Liga o motor direito para trás
    else:# Se o giro for para a esquerda (ângulo negativo)
        motor.run(m_esq, -velocidade * POLARIDADE_ESQ)# Liga o motor esquerdo para trás
        motor.run(m_dir, velocidade * POLARIDADE_DIR)# Liga o motor direito para frente

    yaw_anterior = yaw_inicial# Armazena o Yaw lido para comparar na próxima iteração
    t_timeout = ticks_ms()# Registra o instante de tempo de início (medida de segurança)

    while abs(angulo_viajado) < abs(angulo_alvo):# Permanece em loop até atingir o ângulo desejado
        if ticks_diff(ticks_ms(), t_timeout) > 7000:# Caso o giro demore mais que 7 segundos (robô travou)
            print("[AVISO] Giro travado! Abortando.")# Imprime mensagem de alerta de travamento
            break# Interrompe o loop forçadamente

        yaw_atual = obter_yaw()# Lê a orientação atual do giroscópio
        delta = yaw_atual - yaw_anterior# Calcula a variação de ângulo desde a última leitura

        if delta > 180:# Trata a transição descontínua de 180° para -180°
            delta -= 360# Ajusta o delta para manter o valor contínuo
        elif delta < -180:# Trata a transição descontínua de -180° para 180°
            delta += 360# Ajusta o delta para manter o valor contínuo

        angulo_viajado += delta# Acumula a variação calculada no total percorrido
        yaw_anterior = yaw_atual# Atualiza a variável de controle para a próxima iteração
        await runloop.sleep_ms(10)# Cede a execução por 10 ms para não travar o loop de eventos

    motor.run(m_esq, 0)# Desliga a energia do motor esquerdo
    motor.run(m_dir, 0)# Desliga a energia do motor direito
    await runloop.sleep_ms(50)# Aguarda 50 ms para amortecer a inércia do movimento

async def mover_frente_por_tempo(tempo_ms, velocidade):# Move o robô para frente por um tempo pré-determinado
    motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Aciona o motor esquerdo na velocidade parametrizada
    motor.run(m_dir, velocidade * POLARIDADE_DIR)# Aciona o motor direito na velocidade parametrizada
    await runloop.sleep_ms(tempo_ms)# Mantém o deslocamento ativo durante 'tempo_ms'

async def parar_motores(tempo_ms=0):# Parada completa dos dois motores
    motor.run(m_esq, 0)# Para a rotação do motor esquerdo
    motor.run(m_dir, 0)# Para a rotação do motor direito
    if tempo_ms > 0:# Se um tempo de pausa for especificado
        await runloop.sleep_ms(tempo_ms)# Mantém os motores parados pelo tempo indicado

async def recuar_motores(graus, velocidade):# Move o robô para trás controlando a rotação do motor em graus
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ)# Aciona o motor esquerdo para trás
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR)# Aciona o direito e aguarda a conclusão do movimento

async def avancar_motores(graus, velocidade):# Move o robô para frente controlando a rotação do motor em graus
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ)# Aciona o motor esquerdo para frente
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR)# Aciona o direito e aguarda a conclusão do movimento

# ==============================================================================
# 4. SUB-AÇÕES DA SALA DE MISSÃO
# ==============================================================================
async def acao_area_missao(cfg, cor_nome):# Executa rotina ao detectar marcadores na área de missão
    print("[MISSAO] Area de missao:", cor_nome)# Notifica a cor da área detectada no console
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Avança para dentro da área marcada
    await parar_motores(cfg["tempo_pausa_ms"])# Realiza uma pausa para marcar a conclusão do objetivo
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Recua para se afastar do ponto da missão
    mult = 1 if cfg["lado_giro"] == "direita" else -1# Define a direção do giro (1 para direita, -1 para esquerda)
    await girar_giroscopio(90 * mult, cfg["vel_giro"])# Realiza giro de 90° para ajustar a trajetória de varredura

async def acao_muro(cfg, incrementacao_muro):# Executa o desvio progressivo ao identificar uma parede/muro
    angulo_giro = cfg["angulo_base"] + (cfg["incremento"] * incrementacao_muro)# Calcula o ângulo aumentando progressivamente
    print(# Inicia exibição formatada de log no console
        "[MISSAO] Muro detectado! Incremento:",# Texto explicativo
        incrementacao_muro,# Exibe o número da ocorrência
        "Angulo:",# Texto explicativo
        angulo_giro,# Exibe o ângulo calculado
    )# Fim do comando de log


    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Toca brevemente ou aproxima-se do muro
    await parar_motores(cfg["tempo_pausa_ms"])# Para os motores temporariamente
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Dá ré para garantir espaço livre
    mult = 1 if cfg["lado_giro"] == "direita" else -1# Determina o sentido de rotação
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])# Gira o robô para afastar-se da parede
    return incrementacao_muro + 1# Incrementa o contador de encontros com muros e o retorna

async def acao_saida(cfg_saida):# Executa algoritmo de localização da linha preta para sair da sala
    print("[MISSAO] Buscando linha de saida em linha reta...")# Informa a busca no console

    while True:# Loop de varredura ativa até encontrar a linha de saída
        c_esq = color_sensor.color(s_esq)# Lê a cor sob o sensor esquerdo
        c_dir = color_sensor.color(s_dir)# Lê a cor sob o sensor direito

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:# Se a linha preta for detectada por qualquer sensor
            await parar_motores()# Desliga imediatamente os motores
            print("[MISSAO] Saida encontrada!")# Informa a localização bem-sucedida da saída
            break# Interrompe a busca e sai do loop

        dist = distance_sensor.distance(s_frente)# Lê a distância obtida pelo sensor ultrassônico
        if dist is not None and 0 <= dist < cfg_saida["distancia_objeto_mm"]:# Se houver obstáculo no caminho
            await parar_motores()# Interrompe o movimento frontal
            await recuar_motores(cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"])# Dá ré para criar espaço
            mult = 1 if cfg_saida["lado_giro_objeto"] == "direita" else -1# Define a direção de desvio
            await girar_giroscopio(cfg_saida["angulo_giro_objeto"] * mult, cfg_saida["vel_giro"])# Realiza giro evasivo
            continue# Retoma o início do loop com o novo direcionamento

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)# Move o motor esquerdo para frente
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)# Move o motor direito para frente
        await runloop.sleep_ms(20)# Pausa de 20 ms para estabilizar a leitura das tarefas

# ==============================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE MISSÃO
# ==============================================================================
async def missao():# Função principal que gerencia o fluxo dentro da sala de missão
    cfg = CFG_MISSAO# Cria referência curta para as configurações de missão
    incrementacao_muro = 0# Inicializa o contador de interações com paredes
    paredes_encontradas = 0# Inicializa a contagem geral de paredes

    print("[MISSAO] Entrando na sala...")# Notifica a entrada na sala de missão
    # Seta para Noroeste (Prata / Entrada na Sala)
    light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)# Desenha uma seta para Noroeste na matriz LED do hub

    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"])# Adentra completamente o perímetro da sala
    print("[MISSAO] Navegacao iniciada...")# Notifica o início da busca de resgate

    t_inicio = ticks_ms()# Armazena o carimbo de tempo inicial
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000# Converte o tempo limite para milissegundos

    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms:# Executa até esgotar o tempo limite estipulado
        dist_frente = distance_sensor.distance(s_frente)# Medição contínua do sensor de distância frontal
        dist_tras = distance_sensor.distance(s_tras)# Medição contínua do sensor de distância traseiro
        c_esq = color_sensor.color(s_esq)# Leitura de cor no sensor esquerdo
        c_dir = color_sensor.color(s_dir)# Leitura de cor no sensor direito

        # Parede confirmada: só vira se frente <= 15 cm E trás <= 50 mm (encurralado)
        parede_confirmada = (# Evita falso positivo de leitura isolada do ultrassônico
            dist_frente is not None# Garante leitura válida na frente
            and 0 <= dist_frente < cfg["muro"]["distancia_frente_mm"]# ~15 cm à frente
            and dist_tras is not None# Garante leitura válida atrás
            and 0 <= dist_tras < cfg["muro"]["distancia_tras_mm"]# ~50 mm atrás
        )# Fim da confirmação de parede

        if verificar_prata():# Caso encontre a borda prata no chão (limite da sala)
            print("[MISSAO] Prata detectado! Recuando e girando 180°...")# Alerta o console da detecção
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)# Exibe a seta indicadora na matriz
            await recuar_motores(360, 250)# Recua o robô para evitar transpassar a borda
            await girar_giroscopio(180, cfg["area_missao"]["vel_giro"])# Executa meia volta completa (180 graus)
            print("[MISSAO] Meia-volta concluída. Continuando navegação...")# Informa retomada da busca
            continue# Salta para a próxima iteração do loop

        if (# Checa se há uma parede ou obstáculo detectado à frente pelo ultrassônico
            dist_frente is not None# Garante que a leitura do sensor seja válida
            and 0 <= dist_frente < cfg["distancia_ultrassonico_mm"]# Avalia se a distância está abaixo do limite definido
        ):# Fim da condição do ultrassônico
            if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:# Se identificar a marcação limão
                await acao_area_missao(cfg["area_missao"], "Limão")# Executa o protocolo de missão da cor Limão
                continue# Reinicia o loop principal de busca
            elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]:# Se identificar a marcação de fogo (vermelha)
                await acao_area_missao(cfg["area_missao"], "Fogo")# Executa o protocolo de missão da cor Fogo
                continue# Reinicia o loop principal de busca
            elif c_esq == CFG_CORES["branco"] and c_dir == CFG_CORES["branco"] and parede_confirmada:# Só desvia se a parede for confirmada
                paredes_encontradas += 1# Incrementa a contagem geral de paredes
                print("[MISSAO] Parede detectada! Total:", paredes_encontradas)# Exibe a contagem no console

                if paredes_encontradas == 3:
                    print("[MISSAO] parede! Virando...")# Registra o desvio da primeira parede
                    await mover_frente_por_tempo(cfg["muro"]["tempo_frente_ms"], cfg["muro"]["vel_frente"])# Faz a aproximação
                    await parar_motores(cfg["area_missao"]["tempo_pausa_ms"])# Aguarda parado
                    await recuar_motores(cfg["muro"]["graus_recuo"], cfg["muro"]["vel_recuo"])# Dá ré de afastamento
                    await girar_giroscopio(-90, cfg["muro"]["vel_giro"])# Realiza rotação de 90° à esquerda
                    continue# Continua a navegação
                else:# Caso seja a segunda parede ou posterior
                    incrementacao_muro = await acao_muro(cfg["muro"], incrementacao_muro)# Aplica lógica de rotação incremental
                    continue# Continua a navegação

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:# Se encontrar a fita preta da pista
            print("[MISSAO] Linha preta encontrada! Retornando ao segue-linha...")# Avisa que achou a saída
            # Seta para Leste/Direita na saída da sala
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Exibe seta para a direita indicando reorientação na linha

            await parar_motores(100)# Para os motores por 100 ms
            await avancar_motores(300, cfg["vel_frente_busca"])# Avança sobre a linha para se posicionar
            light_matrix.clear()# Apaga o visor LED do hub
            return# Encerra a execução da função de missão, voltando ao programa principal

        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)# Mantém o deslocamento do motor esquerdo
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)# Mantém o deslocamento do motor direito
        await runloop.sleep_ms(20)# Cede processamento por 20 ms

    print("[MISSAO] Tempo limite atingido! Buscando saida...")# Alerta sobre estouro do tempo limite
    await acao_saida(cfg["saida"])# Aciona a rotina forçada de busca por linha de saída

# ==============================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA (PISTA)
# ==============================================================================
async def semiseguelinha(integral=0, erro_anterior=0):# Algoritmo secundário de apoio para reencontrar a linha
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):# Executa pelo número definido de iterações
        if color_sensor.color(s_esq) == CFG_CORES["limao"]:# Se o sensor esquerdo ler o verde (limão)
            motor.run(m_dir, 0)# Tranca o motor direito
            await motor.run_for_degrees(# Executa rotação corretiva no motor esquerdo
                m_esq,# Motor selecionado
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],# Rotação configurada
                -CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],# Velocidade em ré
            )# Fim do ajuste
        elif color_sensor.color(s_dir) == CFG_CORES["limao"]:# Se o sensor direito ler o verde (limão)
            motor.run(m_esq, 0)# Tranca o motor esquerdo
            await motor.run_for_degrees(# Executa rotação corretiva no motor direito
                m_dir,# Motor selecionado
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],# Rotação configurada
                CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],# Velocidade de avanço
            )# Fim do ajuste
        else:# Se nenhum sensor ler verde, executa PID simplificado por reflexão
            valor_esq = color_sensor.reflection(s_esq)# Obtém reflexão do sensor esquerdo
            valor_dir = color_sensor.reflection(s_dir)# Obtém reflexão do sensor direito
            erro = valor_esq - valor_dir# Calcula o desvio entre os dois sensores

            if -CFG_SEMI_SEGUE_LINHA["limiar_erro"] < erro < CFG_SEMI_SEGUE_LINHA["limiar_erro"]:# Se o erro for insignificante
                motor.run(m_esq, -CFG_SEMI_SEGUE_LINHA["vel_branco"])# Move robô em frente com o motor esquerdo
                motor.run(m_dir, CFG_SEMI_SEGUE_LINHA["vel_branco"])# Move robô em frente com o motor direito
            else:# Caso o erro exija correção
                integral = clamp(# Calcula e limita a parcela integral
                    integral + erro,# Acumula o erro
                    -CFG_SEMI_SEGUE_LINHA["max_integral"],# Limite inferior
                    CFG_SEMI_SEGUE_LINHA["max_integral"],# Limite superior
                )# Fim da saturação
                derivada = erro - erro_anterior# Calcula a variação do erro (derivada)
                correcao = CFG_GERAL["ganho_extra"] * (# Calcula o termo total de correção do PID
                    CFG_SEMI_SEGUE_LINHA["controle_brusco"] * erro# Componente Proporcional
                    + CFG_SEMI_SEGUE_LINHA["ajuste_fino"] * integral# Componente Integral
                    + CFG_SEMI_SEGUE_LINHA["freio"] * derivada# Componente Derivativa
                )# Fim da fórmula de correção
                erro_anterior = erro# Armazena o erro atual para a próxima derivada

                vel_esq = clamp(# Calcula e limita a velocidade aplicada ao motor esquerdo
                    CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] + correcao,# Aplica o ajuste de direção
                    -CFG_SEMI_SEGUE_LINHA["max_power"],# Limite mínimo
                    CFG_SEMI_SEGUE_LINHA["max_power"],# Limite máximo
                )# Fim do cálculo
                vel_dir = clamp(# Calcula e limita a velocidade aplicada ao motor direito
                    CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] - correcao,# Aplica o ajuste inverso de direção
                    -CFG_SEMI_SEGUE_LINHA["max_power"],# Limite mínimo
                    CFG_SEMI_SEGUE_LINHA["max_power"],# Limite máximo
                )# Fim do cálculo

                motor.run(m_esq, -int(vel_esq))# Ajusta rotação do motor esquerdo
                motor.run(m_dir, int(vel_dir))# Ajusta rotação do motor direito

        await runloop.sleep_ms(50)# Aguarda 50 ms por iteração
    await parar_motores()# Desliga os motores após concluir todas as iterações

# ==============================================================================
# 7. FUNÇÃO DE SOM
# ==============================================================================
def beep_inicializacao():# Emite alertas sonoros para sinalizar que o código iniciou
    try:# Tenta executar o beep no hub
        hub.sound.beep(8, 2)# Toca a primeira frequência de teste
        runloop.sleep_ms(100)# Pausa de 100 ms entre os sons
        hub.sound.beep(1, 3)# Toca a segunda frequência de teste
    except:# Se o comando de som falhar no modelo do hub
        pass# Continua sem travar
    print("[SISTEMA] Robô Inicializado. Aguardando sensores...")# Exibe status inicial no console

# ==============================================================================
# 8. FUNÇÃO PRINCIPAL (LOOP CONTÍNUO)
# ==============================================================================
async def main(integral=0, erro_anterior=0, run_white=False):# Loop principal do robô
    light_matrix.clear()# Limpa o visor de LED
    beep_inicializacao()# Executa os sinais sonoros de inicialização

    while True:# Loop infinito de processamento de navegação
        dist_frente = distance_sensor.distance(s_frente)# Lê a distância do ultrassônico
        c_esq = color_sensor.color(s_esq)# Lê a cor no sensor esquerdo
        c_dir = color_sensor.color(s_dir)# Lê a cor no sensor direito

        # 1. Parada no Fogo
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]:# Se ambos os sensores detectarem vermelho
            light_matrix.show_image(light_matrix.IMAGE_HEART)# Desenha um coração na matriz de LED
            await parar_motores()# Desliga os motores imediatamente
            break# Interrompe a execução do robô (fim de prova)

        # 2. Fita Prata (Seta Noroeste)
        elif verificar_prata():# Se o robô identificar a fita prata de entrada da área especial
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NE)# Desenha a seta para Noroeste no visor
            await missao()# Transfere o controle para a função de navegação na sala de missão
            light_matrix.clear()# Apaga a matriz de LED ao retornar da missão

        # 3. Objeto (Desvio Geométrico)
        elif (# Checa se há um obstáculo próximo impedindo o avanço pela linha
            dist_frente is not None# Garante leitura válida
            and 0 <= dist_frente < CFG_OBJETO["distancia_minima_mm"]# Avalia se a distância está dentro da zona crítica
        ):# Fim da condição do objeto
            print("OBJETO DETECTADO. Iniciando Desvio Geometrico.")# Registra o evento no console
            light_matrix.show_image(light_matrix.IMAGE_SURPRISED)# Exibe ícone surpreso na matriz de LED

            cfg_obs = CFG_OBJETO# Alias das configurações de objeto
            vel_a = cfg_obs["vel_avanco"]# Velocidade em reta
            vel_g = cfg_obs["vel_giro"]# Velocidade em rotação
            mult = 1 if cfg_obs["lado_desvio"] == "direita" else -1# Multiplicador para o lado do desvio

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)# Dá ré com motor direito
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_inicial"], vel_a)# Dá ré com motor esquerdo
            await girar_giroscopio(90 * mult, vel_g)# Gira 90° para sair do rumo da linha

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)# Avança lateralmente ao objeto (dir)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_1"], -vel_a)# Avança lateralmente ao objeto (esq)
            await girar_giroscopio(-90 * mult, vel_g)# Reorienta o robô paralelamente à pista original

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_2"], vel_a)# Ultrapassa o comprimento do objeto (dir)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_2"], -vel_a)# Ultrapassa o comprimento do objeto (esq)
            await girar_giroscopio(-90 * mult, vel_g)# Aponta o robô de volta em direção à linha

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_3"], vel_a)# Avança para se reaproximar da linha (dir)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_3"], -vel_a)# Avança para se reaproximar da linha (esq)
            await girar_giroscopio(90 * mult, vel_g)# Realinha o robô com a orientação original da pista

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)# Ajuste fino de retorno (dir)
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_final"], vel_a)# Ajuste fino de retorno (esq)

            integral = 0# Reseta o termo integral do PID após o desvio
            erro_anterior = 0# Reseta o erro acumulado do PID
            light_matrix.clear()# Limpa o visor LED do hub

        # 4. Marcadores Limão / Verde
        elif c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:# Identificação do marcador verde nas interseções
            cfg_v = CFG_LIMAO# Alias das configurações do marcador verde
            motor.run_for_degrees(m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"])# Avança um pouco o motor direito
            await motor.run_for_degrees(m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"])# Avança um pouco o motor esquerdo

            c_esq_confirma = color_sensor.color(s_esq)# Faz segunda leitura no sensor esquerdo para confirmação
            c_dir_confirma = color_sensor.color(s_dir)# Faz segunda leitura no sensor direito para confirmação

            # Verifica limão duplo (Seta para Baixo / Meia Volta)
            if (# Avalia se há marcadores em ambos os lados
                c_esq_confirma == CFG_CORES["limao"]# Confirmação no lado esquerdo
                and c_dir_confirma == CFG_CORES["limao"]# Confirmação no lado direito
            ) or (c_esq == CFG_CORES["limao"] and c_dir == CFG_CORES["limao"]):# Ou se a primeira leitura já era verde dupla
                light_matrix.show_image(light_matrix.IMAGE_ARROW_N)# Mostra seta para baixo (Sul) na matriz

                motor.run_for_degrees(m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"])# Dá ré no motor direito
                await motor.run_for_degrees(m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"])# Dá ré no motor esquerdo
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])# Realiza manobra de retorno (meia volta)
                light_matrix.clear()# Apaga os leds

            # Limão simples à esquerda (Seta para a Esquerda)
            elif c_esq == CFG_CORES["limao"] or c_esq_confirma == CFG_CORES["limao"]:# Marcador verde apenas na esquerda
                light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Mostra seta apontando para a esquerda (Oeste) na matriz
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])# Avança o robô além do ponto da curva (dir)
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])# Avança o robô além da curva (esq)
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])# Executa curva de 90° à esquerda
                light_matrix.clear()# Apaga os leds

            # Limão simples à direita (Seta para a Direita)
            elif c_dir == CFG_CORES["limao"] or c_dir_confirma == CFG_CORES["limao"]:# Marcador verde apenas na direita
                light_matrix.show_image(light_matrix.IMAGE_ARROW_W)# Mostra seta apontando para a direita (Leste) na matriz
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])# Avança o robô além do ponto da curva (dir)
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])# Avança o robô além da curva (esq)
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])# Executa curva de 90° à direita
                light_matrix.clear()# Apaga os leds

        # 5. Preto / Preto (Cruzamento)
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:# Se os dois sensores encontrarem linha preta juntos
            light_matrix.show_image(light_matrix.IMAGE_YES)# Exibe um símbolo de confirmação/check na matriz de LED
            cfg_p = CFG_PRETO_PRETO# Alias das configurações de cruzamento
            motor.run_for_time(m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"])# Transpõe o cruzamento (dir)
            await motor.run_for_time(m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"])# Transpõe o cruzamento (esq)

            limite = CFG_CORES["limite_reflexao_cruzamento"]# Obtém o limiar de reflexão para cruzamentos
            while (# Enquanto ambos os sensores estiverem vendo área clara (transição do cruzamento)
                color_sensor.reflection(s_dir) > limite# Sensor direito no claro
                and color_sensor.reflection(s_esq) > limite# Sensor esquerdo no claro
            ):# Loop de recuo
                motor.run(m_dir, -cfg_p["vel_frente_dir"])# Recua levemente o motor direito
                motor.run(m_esq, cfg_p["vel_frente_esq"])# Recua levemente o motor esquerdo
            await semiseguelinha()# Aciona a rotina semi-PID para re-estabilizar o robô na linha
            light_matrix.clear()# Limpa o visor LED

        # 6. Seguidor de Linha (Segue Linha PID)
        else:# Caso geral: navegação contínua sobre a linha usando PID
            valor_esq = color_sensor.reflection(s_esq)# Lê o nível de reflexão do sensor esquerdo
            valor_dir = color_sensor.reflection(s_dir)# Lê o nível de reflexão do sensor direito
            erro = valor_esq - valor_dir# Calcula o erro diferencial entre os sensores
            cfg_segue_linha = CFG_SEGUE_LINHA# Alias das configurações do PID

            if -cfg_segue_linha["limiar_erro"] < erro < cfg_segue_linha["limiar_erro"]:# Se o robô estiver bem centralizado na linha
                motor.run(m_dir, cfg_segue_linha["vel_branco"])# Avança motor direito na velocidade padrão
                motor.run(m_esq, -cfg_segue_linha["vel_branco"])# Avança motor esquerdo na velocidade padrão
                run_white = True# Marca flag indicando alinhamento perfeito
            else:# Se houver desvio da linha
                run_white = False# Desmarca flag de alinhamento reto
                if abs(erro) > 65:# Se o erro for severo (robô muito fora da linha)
                    vel_base_atual = 0# Zera a velocidade base para fazer giro sobre o próprio eixo
                elif abs(erro) > 35:# Se o erro for moderado
                    vel_base_atual = 100# Reduz a velocidade base para permitir curva mais acentuada
                else:# Se o erro for leve
                    vel_base_atual = cfg_segue_linha["vel_base"]# Mantém a velocidade base normal

                integral = clamp(# Calcula e satura a componente integral do PID
                    integral + erro,# Soma o erro atual ao acumulado
                    -cfg_segue_linha["max_integral"],# Limite inferior anti-windup
                    cfg_segue_linha["max_integral"],# Limite superior anti-windup
                )# Fim do clamp da integral
                derivada = erro - erro_anterior# Calcula a componente derivativa (taxa de variação do erro)
                correcao = CFG_GERAL["ganho_extra"] * (# Calcula o valor total de correção a ser aplicado
                    cfg_segue_linha["controle_brusco"] * erro# Termo P
                    + cfg_segue_linha["ajuste_fino"] * integral# Termo I
                    + cfg_segue_linha["freio"] * derivada# Termo D
                )# Fim do cálculo de correção
                erro_anterior = erro# Armazena o erro para uso no próximo cálculo derivativo

                vel_esq = clamp(# Calcula e limita a velocidade do motor esquerdo
                    CFG_GERAL["sentido_global"] * vel_base_atual + correcao,# Aplica o ajuste calculado
                    -cfg_segue_linha["max_power"],# Limite inferior de potência
                    cfg_segue_linha["max_power"],# Limite superior de potência
                )# Fim da saturação
                vel_dir = clamp(# Calcula e limita a velocidade do motor direito
                    CFG_GERAL["sentido_global"] * vel_base_atual - correcao,# Aplica o ajuste calculado de forma invertida
                    -cfg_segue_linha["max_power"],# Limite inferior de potência
                    cfg_segue_linha["max_power"],# Limite superior de potência
                )# Fim da saturação

                motor.run(m_esq, -int(vel_esq))# Aciona o motor esquerdo com a velocidade calculada
                motor.run(m_dir, int(vel_dir))# Aciona o motor direito com a velocidade calculada

            await runloop.sleep_ms(10)# Cede 10 ms para manter a concorrência assíncrona fluida

# ==============================================================================
# EXECUÇÃO DO PROGRAMA
# ==============================================================================
runloop.run(main())# Inicia o loop assíncrono do Pybricks executando a função principal main()
