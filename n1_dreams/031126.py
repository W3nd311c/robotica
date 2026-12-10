# ==============================================================================
# ROBÔ SEGUELINHA - LEGO SPIKE PRIME (MICROPYTHON)
# ==============================================================================
# Importa o módulo de cores pré-definidas da LEGO (ex: BLACK, WHITE, GREEN, RED)
import color
# Importa o módulo de controlo e leitura dos sensores de cor
import color_sensor
# Importa o módulo de leitura dos sensores ultrassónicos de distância
import distance_sensor
# Importa o módulo principal de hardware do Hub LEGO SPIKE (sons, bateria, etc.)
import hub
# Importa a biblioteca matemática padrão para operações numéricas (seno, cosseno, etc.)
import math
# Importa o módulo de controlo de rotação, posição e velocidade dos motores
import motor
# Importa o gerenciador de tarefas assíncronas (loop de execução principal)
import runloop
# Importa elementos específicos do hardware: matriz de LEDs, giroscópio e gestão de portas
from hub import light_matrix, motion_sensor, port
# Importa funções temporizadoras e de medição de tempo em milissegundos
from time import sleep, ticks_diff, ticks_ms, time

# ==============================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS DE PARÂMETROS
# ==============================================================================
# Dicionário que mapeia as portas físicas do Hub aos respetivos componentes
CFG_PORTAS = {
    "motor_esq": port.B,    # Define a porta B para o motor esquerdo
    "motor_dir": port.A,    # Define a porta A para o motor direito
    "sensor_esq": port.D,    # Define a porta D para o sensor de cor esquerdo
    "sensor_dir": port.C,    # Define a porta C para o sensor de cor direito
    "sensor_frente": port.F,# Define a porta F para o sensor ultrassónico frontal (U1)
    "sensor_tras": port.E,    # Define a porta E para o sensor ultrassónico traseiro/lateral (U2)
}

# Dicionário com as configurações gerais de mobilidade e conversão cinemática
CFG_GERAL = {
    "sentido_global": 1,    # Sentido global de avanço (1 para normal, -1 para invertido)
    "ganho_extra": 1,        # Multiplicador global do ganho do algoritmo PID
    "vel_padrao": 1000,    # Velocidade nominal máxima padrão dos motores
    "vel_giro": 150,        # Velocidade padrão para rotações com giroscópio
    "graus_por_cm": 20.4,    # Fator de conversão: graus de motor para centímetros percorridos
    "cor_cego": -1,        # Valor atribuído quando nenhuma cor válida é detetada
}

# Mapeamento do ambiente em matriz/grelha na Sala de Resgate
CFG_GRID = {
    "tamanho_celula_cm": 30.0, # Tamanho de cada quadrado da grelha cartesiana em cm
    "coord_min": -2,        # Limite mínimo do eixo cartesiano (X e Y)
    "coord_max": 2,            # Limite máximo do eixo cartesiano (X e Y)
}

# Parâmetros de decisão lógica para leitura dos sensores ultrassónicos
CFG_DECISAO_SENSORES = {
    "u1_limite_parede_cm": 10.0,# Distância máxima (cm) no U1 (frente) para considerar parede
    "u2_limite_parede_cm": 15.0,# Distância máxima (cm) no U2 (lateral) para detetar parede
    "u2_limite_abertura_cm": 100.0,# Distância mínima (cm) no U2 para identificar porta/saída
}

# Configurações do algoritmo de Controlo PID do Seguidor de Linha Principal
CFG_SEGUE_LINHA = {
    "controle_brusco": 5.0,# Ganho Proporcional (Kp) para correção de erro
    "ajuste_fino": 0.0,        # Ganho Integral (Ki) para correção acumulada
    "freio": 0.1,            # Ganho Derivativo (Kd) para suavizar oscilações
    "max_power": 500,        # Limite máximo de potência de correção nos motores
    "max_integral": 1000,    # Limite de saturação do termo integral (anti-windup)
    "vel_base": 220,        # Velocidade base de cruzeiro sobre a linha
    "vel_branco": 300,        # Velocidade quando ambos os sensores leem branco
    "limiar_erro": 0,        # Margem de tolerância do erro de alinhamento
}

# Configurações do PID reduzido (Semi-Segue-Linha) usado após cruzamentos
CFG_SEMI_SEGUE_LINHA = {
    "controle_brusco": 5.0,    # Ganho Proporcional (Kp) reduzido
    "ajuste_fino": 0.0,            # Ganho Integral (Ki) reduzido
    "freio": 0.1,                # Ganho Derivativo (Kd) reduzido
    "max_power": 250,            # Limite de potência para manobras lentas
    "max_integral": 1000,        # Limite de saturação do termo integral
    "vel_base": 120,            # Velocidade reduzida de estabilização
    "vel_branco": 120,            # Velocidade constante no fundo branco
    "limiar_erro": 15,            # Limiar de erro aumentado para evitar oscilações
    "graus_correcao_limao": 50,    # Graus de motor para corrigir leitura falsa de verde
    "vel_correcao_limao": 75,    # Velocidade do motor durante correção de leitura verde
}

# Configurações para tratamento dos marcadores verdes (verde limão)
CFG_LIMAO = {
    "graus_confirmacao": 20,    # Graus de avanço para confirmar se a leitura do verde é real
    "graus_recuo_duplo": 180,    # Recuo em graus em caso de verde duplo (meia-volta)
    "angulo_duplo": -180,        # Ângulo de rotação completa (180°) para inverter sentido
    "graus_avanco_simples": 300,# Avanço necessário em graus antes de virar 90°
    "angulo_esq": -85,            # Ângulo de giro em graus para virar à esquerda
    "angulo_dir": 85,            # Ângulo de giro em graus para virar à direita
    "vel_avanco": 250,            # Velocidade de translação no alinhamento
    "vel_giro": 300,            # Velocidade de rotação durante a manobra
}

# Configurações para tratamento de cruzamentos perpendiculares (Preto / Preto)
CFG_PRETO_PRETO = {
    "tempo_frente": 1000,        # Tempo (ms) para avançar e cruzar a interseção
    "vel_frente_dir": -180,        # Velocidade do motor direito no cruzamento
    "vel_frente_esq": -120,        # Velocidade do motor esquerdo no cruzamento
    "iteracoes_semi_pid": 25,    # Ciclos do semi-PID para realinhar após o cruzamento
}

# Configurações para contorno de obstáculos (caixas/blocos) na pista
CFG_OBJETO = {
    "distancia_minima_mm": 100,    # Distância mínima (mm) no U1 para detetar obstáculo
    "lado_desvio": "direita",    # Lado padrão de contorno do obstáculo
    "lado_giro_curva": "esquerda", # Lado do giro ao ler PRETO/PRETO durante a curva
    "graus_frente_pos_preto": 150, # Graus para avançar após detetar linha preta
    "graus_recuo_inicial": 180,    # Recuo inicial ao encontrar obstáculo
    "graus_frente_1": 790,        # Rotação para mover o robô lateralmente para fora da linha
    "graus_frente_2": 1800,        # Limite de avanço paralelo ao obstáculo
    "graus_recuo_final": 180,    # Recuo final para alinhamento preciso na linha
    "vel_giro": 150,            # Velocidade de rotação nas manobras de desvio
    "vel_avanco": 250,            # Velocidade de translação nos segmentos de desvio
}

# Configurações da lógica de busca e navegação na Sala de Resgate
CFG_MISSAO = {
    "tempo_maximo_s": 60,        # Tempo limite em segundos para varredura da sala
    "graus_entrada_sala": 900,    # Avanço dos motores em graus ao entrar na sala
    "vel_frente_busca": 300,    # Velocidade de translação durante a busca
    "area_missao": {
        "vel_frente": 150,        # Velocidade de aproximação de alvos
        "tempo_frente_ms": 1000,# Tempo (ms) de avanço para interagir com a zona
        "tempo_pausa_ms": 1000,    # Tempo (ms) de parada para efetuar a missão
        "graus_recuo": 1000,    # Graus de recuo pós-interação
        "vel_recuo": 250,        # Velocidade de recuo pós-interação
        "lado_giro": "esquerda",# Lado de giro padrão ao desengajar da área
        "vel_giro": 100,        # Velocidade de giro ao sair da área
    },
    "muro": {
        "vel_frente": 100,        # Velocidade de aproximação ao tocar o muro
        "tempo_frente_ms": 1000,# Tempo de toque contínuo no muro (ms)
        "tempo_pausa_ms": 1000,    # Tempo de espera estático encostado ao muro
        "graus_recuo": 90,        # Recuo em graus antes do giro de fuga
        "vel_recuo": 100,        # Velocidade de recuo do muro
        "angulo_base": 90,        # Ângulo base de giro para escapar do muro
        "incremento": 30,        # Incremento angular a cada colisão consecutiva
        "lado_giro": "esquerda",# Sentido de giro preferencial no muro
        "vel_giro": 80,            # Velocidade de rotação na manobra de muro
    },
    "saida": {
        "vel_maxima": 300,        # Velocidade máxima de avanço em busca da saída
        "vel_giro": 150,        # Velocidade de giro durante busca da saída
        "distancia_objeto_mm": 100,# Distância mínima de segurança na rota de saída
        "graus_recuo_objeto": 300, # Recuo ao encontrar um bloqueio no caminho da saída
        "angulo_giro_objeto": 45,# Ângulo de desvio ao encontrar obstáculo na saída
        "lado_giro_objeto": "esquerda", # Lado de giro preferencial de fuga
    },
}

# Tabela de calibração de refletividade e identificação de cores
CFG_CORES = {
    "preto": color.BLACK,        # Constante da cor preta
    "branco": color.WHITE,        # Constante da cor branca
    "limao": color.GREEN,        # Constante da cor verde
    "fogo": color.RED,            # Constante da cor vermelha
    "prata_reflexao_min": 85,    # Mínimo de refletividade para validar a fita prata
    "prata_rgbi_min": 850,        # Intensidade mínima nos canais RGBI para fita prata
    "limite_reflexao_cruzamento": 85, # Limiar de reflexão para sair do cruzamento
}

# ==============================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO E ESTADO
# ==============================================================================
# Atribuição dos objetos de hardware às variáveis locais
m_esq = CFG_PORTAS["motor_esq"]        # Instância da porta do motor esquerdo
m_dir = CFG_PORTAS["motor_dir"]        # Instância da porta do motor direito
s_esq = CFG_PORTAS["sensor_esq"]    # Instância do sensor de cor esquerdo
s_dir = CFG_PORTAS["sensor_dir"]    # Instância do sensor de cor direito
s_frente = CFG_PORTAS["sensor_frente"] # Instância do sensor ultrassónico U1 (frente)
s_tras = CFG_PORTAS["sensor_tras"]    # Instância do sensor ultrassónico U2 (trás/lado)

# Polaridades calculadas para alinhar a rotação física com o sentido lógico
POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"] # Polaridade lógica do motor esquerdo
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]# Polaridade lógica do motor direito

# Variáveis globais para controlo do mapa cartesiano e orientação
grid_x = 0.0                    # Posição cartesiana estimada no eixo X
grid_y = 0.0                    # Posição cartesiana estimada no eixo Y
heading_atual_deg = 0.0            # Orientação do robô em graus (0° a 360°)
mapa_paredes = set()            # Conjunto de coordenadas únicas onde há paredes
aberturas_encontradas = []        # Lista de células com portas/vãos identificados
coordenada_entrada = None        # Coordenada da porta de entrada da sala
coordenada_saida = None            # Coordenada da porta de saída da sala

# ==============================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MAPEAMENTO INTELIGENTE
# ==============================================================================
def clamp(val, min_val, max_val):
    """ Restringe um valor numérico entre um limite mínimo e máximo """
    return max(min(val, max_val), min_val) # Retorna o valor ajustado dentro dos limites

def obter_mult_lado(lado_str):
    """ Retorna -1 para rotação à esquerda e 1 para a direita """
    if isinstance(lado_str, str) and lado_str.strip().lower() == "esquerda": # Verifica se a string indica rotação para a esquerda
        return -1 # Retorna multiplicador negativo
    return 1 # Retorna multiplicador positivo para direita

def ler_distancia_cm_segura(porta_sensor, amostras=3):
    """ Lê a distância em cm aplicando filtro de amostragem (mediana) para remover ruídos """
    leituras_validas = [] # Inicializa lista de leituras válidas
    for _ in range(amostras): # Executa a quantidade de amostragem solicitada
        try: # Bloco de proteção contra erros de leitura de hardware
            dist_mm = distance_sensor.distance(porta_sensor) # Lê a distância física em mm
            if dist_mm is not None and 0 < dist_mm < 2000: # Valida se o valor lido é razoável
                leituras_validas.append(dist_mm / 10.0) # Converte para cm e guarda na lista
        except: # Ignora exceções de leitura de porta
            pass # Continua o ciclo
        sleep(0.002) # Pequena pausa entre leituras

    if not leituras_validas: # Se nenhuma leitura válida foi obtida
        return None # Retorna valor nulo
    leituras_validas.sort() # Ordena as leituras do menor para o maior
    return leituras_validas[len(leituras_validas) // 2] # Retorna a mediana para ignorar picos erráticos

def zerar_sensores():
    """ Reseta a orientação do giroscópio (Yaw) e os contadores de rotação dos motores """
    try: # Tenta resetar a orientação de yaw no giroscópio
        motion_sensor.reset_yaw(0) # Zera o ângulo de rotação yaw
    except AttributeError: # Proteção caso a API use outro método
        pass # Ignora se falhar
    try: # Tenta resetar os encoders de rotação acumulada dos motores
        motor.reset_relative_position(m_esq, 0) # Zera o contador do motor esquerdo
        motor.reset_relative_position(m_dir, 0) # Zera o contador do motor direito
    except: # Proteção contra erros de portas
        pass # Ignora se falhar
    print("[SISTEMA] Giroscópio e motores ZERADOS.") # Exibe mensagem de confirmação no console

def atualizar_grid_por_deslocamento(deslocamento_cm):
    """ Atualiza a posição cartesiana (X, Y) com base na distância percorrida e ângulo atual """
    global grid_x, grid_y, heading_atual_deg # Declara acesso às variáveis globais
    fator = CFG_GRID["tamanho_celula_cm"] # Obtém o tamanho da célula do grid
    rad = math.radians(heading_atual_deg) # Converte a orientação em graus para radianos
    delta_x = (deslocamento_cm * math.sin(rad)) / fator # Calcula o deslocamento no eixo X
    delta_y = (deslocamento_cm * math.cos(rad)) / fator # Calcula o deslocamento no eixo Y
    grid_x = clamp( # Atualiza e limita o valor de X nos limites da arena
        grid_x + delta_x,
        float(CFG_GRID["coord_min"]),
        float(CFG_GRID["coord_max"]),
    )
    grid_y = clamp( # Atualiza e limita o valor de Y nos limites da arena
        grid_y + delta_y,
        float(CFG_GRID["coord_min"]),
        float(CFG_GRID["coord_max"]),
    )

def mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm):
    """ Mapeia células do grid registando presença de paredes ou aberturas/portas """
    global mapa_paredes, aberturas_encontradas, coordenada_entrada, coordenada_saida # Acesso global
    if dist_u1_cm is None or dist_u2_cm is None or dist_u1_cm <= 0 or dist_u2_cm <= 0: # Valida leituras
        return # Aborta se as leituras forem inválidas
    tem_parede_frente = dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"] # Avalia parede no U1
    tem_parede_lateral = dist_u2_cm < CFG_DECISAO_SENSORES["u2_limite_parede_cm"] # Avalia parede no U2
    tem_abertura_lateral = dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"] # Avalia porta no U2
    celula_atual = (int(round(grid_x)), int(round(grid_y))) # Arredonda a posição para a célula inteira
    if tem_parede_frente or tem_parede_lateral: # Se detetou qualquer parede
        if celula_atual not in mapa_paredes: # Se a célula ainda não foi registada
            mapa_paredes.add(celula_atual) # Adiciona ao conjunto de paredes
            print("[MAPA DIRECIONAL] Parede detetada na célula discreta:", celula_atual) # Exibe logs
    if tem_abertura_lateral: # Se detetou um vão/porta lateral
        if celula_atual not in aberturas_encontradas: # Se o vão é novo
            aberturas_encontradas.append(celula_atual) # Adiciona à lista de aberturas
            if len(aberturas_encontradas) == 1: # Se for o primeiro vão encontrado
                coordenada_entrada = celula_atual # Define como porta de entrada
                print("[MAPA DIRECIONAL] 1ª MARCAÇÃO (ENTRADA) MAPEADA EM:", coordenada_entrada) # Log da marcação
            elif len(aberturas_encontradas) >= 2: # Se for o segundo vão em diante
                coordenada_saida = celula_atual # Define como porta de saída
                print("[MAPA DIRECIONAL] 2ª MARCAÇÃO (SAÍDA) MAPEADA EM:", coordenada_saida) # Log da marcação

def verificar_prata():
    """ Verifica se os sensores de cor detetaram a fita prata (reflexão + canais RGBI) """
    ref_esq = color_sensor.reflection(s_esq) # Lê luz refletida no sensor esquerdo
    ref_dir = color_sensor.reflection(s_dir) # Lê luz refletida no sensor direito
    limite_ref = CFG_CORES["prata_reflexao_min"] # Limiar mínimo de refletividade

    if ref_esq >= limite_ref or ref_dir >= limite_ref: # Se a reflexão for alta o suficiente
        c_esq = color_sensor.rgbi(s_esq) # Lê valores dos canais RGBI à esquerda
        c_dir = color_sensor.rgbi(s_dir) # Lê valores dos canais RGBI à direita
        min_rgbi = CFG_CORES["prata_rgbi_min"] # Limiar de intensidade RGBI

        def eh_prata(cor): # Função interna de validação dos canais da cor
            if cor is None: # Se a leitura for nula
                return False # Não é prata
            return cor[0] >= min_rgbi and cor[1] >= min_rgbi and cor[2] >= min_rgbi # Confirma canais R, G e B

        if (ref_esq >= limite_ref and eh_prata(c_esq)) or (ref_dir >= limite_ref and eh_prata(c_dir)): # Validação por reflexão e RGBI
            print("[PRATA CONFIRMADO VIA REFLEXAO + RGBI]") # Log de confirmação
            return True # Retorna verdadeiro para prata

    return False # Retorna falso se não for prata

def obter_yaw():
    """ Lê o ângulo atual de Yaw do giroscópio com compatibilidade de firmware """
    try: # Tenta a chamada da biblioteca padrão Spike v3
        return float(motion_sensor.yaw_angle()) # Retorna o ângulo de yaw diretamente
    except AttributeError: # Caso o firmware use a sintaxe de tilt_angles (Spike v2)
        return float(motion_sensor.tilt_angles()[0]) / 10.0 # Converte décimos de grau para graus

async def girar_giroscopio(angulo_alvo, velocidade):
    """ Executa a rotação do robô em torno do próprio eixo controlada por giroscópio """
    global heading_atual_deg # Acesso à variável global da bússola interna
    if angulo_alvo == 0: # Se o ângulo for zero
        return # Cancela o giro
    zerar_sensores() # Zera encoders e o giroscópio antes de iniciar o giro
    await runloop.sleep_ms(50) # Aguarda a estabilização do hardware

    yaw_inicial = obter_yaw() # Guarda o ângulo inicial de partida
    angulo_viajado = 0 # Inicializa acumulador do ângulo percorrido
    if angulo_alvo > 0: # Para giros no sentido horário (positivo)
        motor.run(m_esq, velocidade * POLARIDADE_ESQ) # Aciona motor esquerdo à frente
        motor.run(m_dir, -velocidade * POLARIDADE_DIR) # Aciona motor direito para trás
    else: # Para giros no sentido anti-horário (negativo)
        motor.run(m_esq, -velocidade * POLARIDADE_ESQ) # Aciona motor esquerdo para trás
        motor.run(m_dir, velocidade * POLARIDADE_DIR) # Aciona motor direito à frente

    yaw_anterior = yaw_inicial # Guarda o valor do yaw da iteração anterior
    t_timeout = ticks_ms() # Regista o tempo inicial para segurança (timeout)

    while abs(angulo_viajado) < abs(angulo_alvo): # Mantém o giro até atingir o ângulo
        if ticks_diff(ticks_ms(), t_timeout) > 7000: # Se ultrapassar 7 segundos
            print("[AVISO] Giro travado! Abortando.") # Alerta de travamento
            break # Força a saída do loop

        yaw_atual = obter_yaw() # Lê o yaw atual do sensor
        delta = yaw_atual - yaw_anterior # Calcula a variação angular instantânea
        if delta > 180: # Trata a transição de +180 para -180 graus
            delta -= 360 # Corrige o salto angular
        elif delta < -180: # Trata a transição de -180 para +180 graus
            delta += 360 # Corrige o salto angular

        angulo_viajado += delta # Acumula o progresso do giro
        yaw_anterior = yaw_atual # Atualiza a referência anterior
        await runloop.sleep_ms(10) # Pausa de 10ms do loop assíncrono

    motor.run(m_esq, 0) # Para o motor esquerdo
    motor.run(m_dir, 0) # Para o motor direito
    heading_atual_deg = (heading_atual_deg + angulo_alvo) % 360 # Atualiza o heading global do robô
    await runloop.sleep_ms(100) # Pausa para o robô imobilizar totalmente
    zerar_sensores() # Zera os sensores ao concluir a rotação

async def mover_frente_por_tempo(tempo_ms, velocidade):
    """ Move o robô para a frente por um determinado tempo em milissegundos """
    cm_estimados = (velocidade / 100.0) * (tempo_ms / 1000.0) * 20.0 # Estima distância percorrida em cm
    motor.run(m_esq, velocidade * POLARIDADE_ESQ) # Aciona o motor esquerdo
    motor.run(m_dir, velocidade * POLARIDADE_DIR) # Aciona o motor direito
    await runloop.sleep_ms(tempo_ms) # Aguarda o tempo estipulado
    atualizar_grid_por_deslocamento(cm_estimados) # Atualiza a posição cartesiana estimada

async def parar_motores(tempo_ms=0):
    """ Desliga a alimentação de ambos os motores e opcionalmente faz uma pausa """
    motor.run(m_esq, 0) # Para o motor esquerdo
    motor.run(m_dir, 0) # Para o motor direito
    if tempo_ms > 0: # Se um tempo de pausa for definido
        await runloop.sleep_ms(tempo_ms) # Aguarda o tempo indicado

async def recuar_motores(graus, velocidade):
    """ Faz o robô recuar a uma distância exata medida em graus de motor """
    cm_mov = graus / CFG_GERAL["graus_por_cm"] # Converte graus em cm
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ) # Executa rotação no motor esquerdo
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR) # Rotação síncrona no direito
    atualizar_grid_por_deslocamento(-cm_mov) # Atualiza a posição cartesiana recuada

async def avancar_motores(graus, velocidade):
    """ Fazer o robô avançar uma distância exata em graus de motor """
    cm_mov = graus / CFG_GERAL["graus_por_cm"] # Converte graus em cm
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ) # Aciona motor esquerdo
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR) # Aciona motor direito
    atualizar_grid_por_deslocamento(cm_mov) # Atualiza a posição cartesiana avançada

# ==============================================================================
# 4. SUB-AÇÕES DA SALA DE MISSÃO
# ==============================================================================
async def acao_area_missao(cfg, cor_nome):
    """ Sub-rotina de resgate/interação ao identificar marcadores coloridos na parede """
    print("[MISSAO] Area de missao:", cor_nome) # Log do evento
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"]) # Avança até a área
    await parar_motores(cfg["tempo_pausa_ms"]) # Pausa para simular ação/resgate
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"]) # Recua da zona de missão
    mult = obter_mult_lado(cfg.get("lado_giro", "direita")) # Determina sentido do giro
    await girar_giroscopio(90 * mult, cfg["vel_giro"]) # Gira 90° para desengajar

async def acao_muro(cfg, incrementacao_muro):
    """ Sub-rotina de escape de colisão com muros com incremento angular progressivo """
    angulo_giro = cfg["angulo_base"] + (cfg["incremento"] * incrementacao_muro) # Calcula o ângulo de fuga
    mult = obter_mult_lado(cfg.get("lado_giro", "direita")) # Determina o sentido do giro
    print("[MISSAO] Muro detetado! Incremento:", incrementacao_muro, "Angulo:", angulo_giro * mult) # Log do evento

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"]) # Toca levemente o muro
    await parar_motores(cfg["tempo_pausa_ms"]) # Aguarda parado
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"]) # Recua do muro
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"]) # Gira com o ângulo incrementado
    return incrementacao_muro + 1 # Retorna o contador de impactos no muro atualizado

async def acao_saida(cfg_saida):
    """ Rotina de emergência e navegação direta para sair da Sala de Resgate """
    global coordenada_saida # Acesso à variável global
    print("[RESGATE] INICIANDO ROTA DE SAÍDA RÁPIDA (2ª MARCAÇÃO)...") # Log de alerta

    if coordenada_saida is not None: # Se a coordenada de saída foi armazenada
        print("[RESGATE] Saída localizada nas coordenadas mapeadas:", coordenada_saida) # Log

    while True: # Loop contínuo de busca da saída
        c_esq = color_sensor.color(s_esq) # Lê cor à esquerda
        c_dir = color_sensor.color(s_dir) # Lê cor à direita

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]: # Se encontrar a linha preta de saída
            await parar_motores() # Interrompe os motores
            print("[RESGATE] Linha de saída alcançada com sucesso!") # Log de sucesso
            break # Encerra o loop de saída

        dist_u1_cm = ler_distancia_cm_segura(s_frente) # Lê sensor ultrassónico U1 com filtro
        dist_u2_cm = ler_distancia_cm_segura(s_tras) # Lê sensor ultrassónico U2 com filtro
        mult = obter_mult_lado(cfg_saida.get("lado_giro_objeto", "direita")) # Lado de fuga configurado

        if dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]: # Obstáculo à frente
            await parar_motores() # Para o robô
            await recuar_motores(cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"]) # Recua do bloqueio
            if dist_u2_cm is not None and dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]: # Vão lateral livre
                print("[RESGATE U1+U2] Abertura lateral livre detetada na fuga! A girar...") # Log
                await girar_giroscopio(90 * mult, cfg_saida["vel_giro"]) # Gira 90° em direção ao vão
            else: # Se não houver abertura mapeada
                await girar_giroscopio(cfg_saida["angulo_giro_objeto"] * mult, cfg_saida["vel_giro"]) # Gira ângulo padrão
            continue # Reinicia o ciclo

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ) # Avança motor esquerdo
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR) # Avança motor direito
        await runloop.sleep_ms(20) # Pausa do loop assíncrono

# ==============================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE MISSÃO / RESGATE
# ==============================================================================
async def missao():
    """ Função geradora da varredura inteligente e mapeamento da Sala de Resgate """
    global coordenada_entrada, coordenada_saida, aberturas_encontradas, grid_x, grid_y, heading_atual_deg
    coordenada_entrada = None # Reinicia a entrada mapeada
    coordenada_saida = None # Reinicia a saída mapeada
    aberturas_encontradas = [] # Limpa vãos anteriores
    grid_x = 0.0 # Zera coordenada X da grelha
    grid_y = 0.0 # Zera coordenada Y da grelha
    heading_atual_deg = 0.0 # Zera a bússola lógica
    cfg = CFG_MISSAO # Alias para o dicionário de missão
    incrementacao_muro = 0 # Zera contador de colisões de muro
    paredes_encontradas = 0 # Zera contador de paredes mapeadas

    print("[SALA DE RESGATE] Iniciando busca direcional inteligente...") # Log de início
    light_matrix.show_image(light_matrix.IMAGE_ARROW_NW) # Exibe seta na matriz de LEDs
    zerar_sensores() # Reset completo dos sensores
    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"]) # Avança para dentro da sala
    t_inicio = ticks_ms() # Marca o tempo inicial de varredura
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000 # Converte tempo limite de s para ms

    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms: # Executa durante o tempo limite de 60s
        c_esq = color_sensor.color(s_esq) # Lê cor à esquerda
        c_dir = color_sensor.color(s_dir) # Lê cor à direita
        dist_u1_cm = ler_distancia_cm_segura(s_frente) # Lê U1 com amostragem limpa
        dist_u2_cm = ler_distancia_cm_segura(s_tras) # Lê U2 com amostragem limpa
        mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm) # Atualiza o mapa discreto da arena

        if coordenada_saida is not None: # Se encontrou a 2ª marcação (saída)
            print("[RESGATE] 2ª marcação (SAÍDA) validada no mapa! A acionar rota de saída...") # Log
            await parar_motores(100) # Para brevemente
            await acao_saida(cfg["saida"]) # Dispara rotina de evasão pela saída
            light_matrix.clear() # Limpa a matriz de LEDs
            return # Sai da função de missão

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]: # Se cruzar com a fita preta
            print("[RESGATE] Linha de saída encontrada! Retornando ao segue-linha...") # Log
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E) # Ícone visual
            await parar_motores(100) # Parada técnica
            await avancar_motores(300, cfg["vel_frente_busca"]) # Avança para ultrapassar a linha
            light_matrix.clear() # Limpa display
            return # Retorna ao loop principal de linha

        if verificar_prata(): # Se detetar fita prata (fronteira)
            print("[RESGATE] Prata detetado! Meia-volta...") # Log
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NW) # Exibe seta
            await recuar_motores(360, 250) # Recua
            await girar_giroscopio(180, cfg["area_missao"]["vel_giro"]) # Gira 180° para retornar
            continue # Volta ao topo do loop

        tem_parede_frente_u1 = dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"] # Deteta parede no U1
        if tem_parede_frente_u1: # Se detetar obstrução frontal
            print("[RESGATE] Parede à frente detetada via U1!") # Log
            if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]: # Marcador Limão
                await acao_area_missao(cfg["area_missao"], "Limão") # Executa ação de missão
                continue # Próximo ciclo
            elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]: # Marcador Vermelho
                await acao_area_missao(cfg["area_missao"], "Fogo") # Executa ação de missão
                continue # Próximo ciclo
            else: # Parede sem marcadores (muro comum)
                paredes_encontradas += 1 # Incrementa contador de muros
                print("[RESGATE] Muro detetado. Contagem total:", paredes_encontradas) # Log
                mult = obter_mult_lado(cfg["muro"].get("lado_giro", "direita")) # Sentido de rotação
                if paredes_encontradas == 1: # Primeiro muro encontrado
                    await mover_frente_por_tempo(cfg["muro"]["tempo_frente_ms"], cfg["muro"]["vel_frente"]) # Toca o muro
                    await parar_motores(cfg["muro"]["tempo_pausa_ms"]) # Pausa
                    await recuar_motores(cfg["muro"]["graus_recuo"], cfg["muro"]["vel_recuo"]) # Recua
                    await girar_giroscopio(90 * mult, cfg["muro"]["vel_giro"]) # Vira 90°
                    continue # Próximo ciclo
                else: # Segundo muro em diante
                    incrementacao_muro = await acao_muro(cfg["muro"], incrementacao_muro) # Escape incrementado
                    continue # Próximo ciclo

        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ) # Mantém busca à frente (motor esq)
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR) # Mantém busca à frente (motor dir)
        atualizar_grid_por_deslocamento(0.2) # Incrementa deslocamento estimado
        await runloop.sleep_ms(20) # Pausa assíncrona do loop

    print("[RESGATE] 60 segundos esgotados! Executando saída rápida...") # Log de estouro de tempo
    await acao_saida(cfg["saida"]) # Executa saída forçada

# ==============================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA
# ==============================================================================
async def semiseguelinha(integral=0, erro_anterior=0):
    """ PID simplificado de estabilização rodado por um número fixo de iterações pós-cruzamento """
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]): # Executa o número de ciclos definido
        if color_sensor.color(s_esq) == CFG_CORES["limao"]: # Correção rápida caso leia verde à esquerda
            motor.run(m_dir, 0) # Trava motor direito
            await motor.run_for_degrees(m_esq, CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"], -CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"]) # Corrige à esquerda
        elif color_sensor.color(s_dir) == CFG_CORES["limao"]: # Correção rápida caso leia verde à direita
            motor.run(m_esq, 0) # Trava motor esquerdo
            await motor.run_for_degrees(m_dir, CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"], CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"]) # Corrige à direita
        else: # Navegação normal por refletividade
            valor_esq = color_sensor.reflection(s_esq) # Reflexão esquerda
            valor_dir = color_sensor.reflection(s_dir) # Reflexão direita
            erro = valor_esq - valor_dir # Erro de desvio proporcional

            if -CFG_SEMI_SEGUE_LINHA["limiar_erro"] < erro < CFG_SEMI_SEGUE_LINHA["limiar_erro"]: # Dentro da margem
                motor.run(m_esq, -CFG_SEMI_SEGUE_LINHA["vel_branco"]) # Anda reto sobre o branco (esq)
                motor.run(m_dir, CFG_SEMI_SEGUE_LINHA["vel_branco"]) # Anda reto sobre o branco (dir)
            else: # Fora do limiar, aplica correção PID
                integral = clamp(integral + erro, -CFG_SEMI_SEGUE_LINHA["max_integral"], CFG_SEMI_SEGUE_LINHA["max_integral"]) # Acumula integral
                derivada = erro - erro_anterior # Termo D
                correcao = CFG_GERAL["ganho_extra"] * ( # Cálculo da saída PID
                    CFG_SEMI_SEGUE_LINHA["controle_brusco"] * erro
                    + CFG_SEMI_SEGUE_LINHA["ajuste_fino"] * integral
                    + CFG_SEMI_SEGUE_LINHA["freio"] * derivada
                )
                erro_anterior = erro # Atualiza erro anterior
                vel_esq = clamp(CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] + correcao, -CFG_SEMI_SEGUE_LINHA["max_power"], CFG_SEMI_SEGUE_LINHA["max_power"]) # Velocidade esquerda
                vel_dir = clamp(CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] - correcao, -CFG_SEMI_SEGUE_LINHA["max_power"], CFG_SEMI_SEGUE_LINHA["max_power"]) # Velocidade direita
                motor.run(m_esq, -int(vel_esq)) # Aplica no motor esquerdo
                motor.run(m_dir, int(vel_dir)) # Aplica no motor direito

        await runloop.sleep_ms(50) # Pausa da iteração
    await parar_motores() # Interrompe motores ao fim das iterações

def beep_inicializacao():
    """ Emite beeps sonoros no alto-falante do Hub para confirmar o boot do sistema """
    try: # Proteção contra erros de áudio
        hub.sound.beep(8, 2) # Apito inicial
        runloop.sleep_ms(100) # Pausa sonora
        hub.sound.beep(1, 3) # Segundo apito
    except: # Se falhar a saída de som
        pass # Continua sem travar o código
    print("[SISTEMA] Robô Inicializado com Mapeamento Direcional.") # Log de confirmação

# ==============================================================================
# 7. FUNÇÃO PRINCIPAL (LOOP CONTÍNUO E MÁQUINA DE ESTADOS)
# ==============================================================================
async def main(integral=0, erro_anterior=0, run_white=False):
    """ Máquina de estados principal do robô (loop principal de navegação) """
    light_matrix.clear() # Limpa qualquer imagem antiga dos LEDs
    beep_inicializacao() # Executa sinal sonoro de início
    zerar_sensores() # Reseta encoders e giroscópio no arranque do código

    while True: # Loop infinito da máquina de estados
        c_esq = color_sensor.color(s_esq) # Lê a cor atual do sensor esquerdo
        c_dir = color_sensor.color(s_dir) # Lê a cor atual do sensor direito
        dist_u1_cm = ler_distancia_cm_segura(s_frente) # Lê a distância do ultrassónico frontal U1 (filtrada)

        # ESTADO 1: PARAGEM NO FOGO / FIM DE PROVA (AMBOS VERMELHO)
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]: # Se ambos lerem vermelho
            light_matrix.show_image(light_matrix.IMAGE_HEART) # Exibe ícone de coração
            await parar_motores() # Desliga os motores
            break # Encerra o programa

        # ESTADO 2: FITA PRATA (ENTRADA NA SALA DE RESGATE)
        elif verificar_prata(): # Se detetar refletividade/RGBI de prata
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NE) # Desenha seta de missão
            await missao() # Passa o controlo para o módulo da sala de resgate
            light_matrix.clear() # Limpa o visor ao sair da missão

        # ESTADO 3: OBSTÁCULO NA PISTA (DESVIO AUTOMÁTICO)
        elif dist_u1_cm is not None and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]: # Se houver obstáculo à frente
            print("[PISTA] Objeto detetado. A desviar...") # Log
            light_matrix.show_image(light_matrix.IMAGE_SURPRISED) # Desenha ícone de surpresa
            cfg_obs = CFG_OBJETO # Alias para configurações do obstáculo
            vel_a = cfg_obs["vel_avanco"] # Velocidade de avanço
            vel_g = cfg_obs["vel_giro"] # Velocidade de giro
            mult = obter_mult_lado(cfg_obs.get("lado_desvio", "direita")) # Sentido do desvio
            mult_curva = obter_mult_lado(cfg_obs.get("lado_giro_curva", "esquerda")) # Sentido na curva
            graus_pos_preto = cfg_obs.get("graus_frente_pos_preto", 150) # Graus de ajuste

            # Passo 1: Recuo inicial do obstáculo
            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a) # Recua motor direito
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_inicial"], vel_a) # Recua motor esquerdo

            # Passo 2: Giro de 90° para fora da linha
            await girar_giroscopio(90 * mult, vel_g) # Vira 90° para o lado livre

            # Passo 3: Avanço lateral 1 (afastar da linha)
            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a) # Anda à frente
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_1"], -vel_a) # Anda à frente

            # Passo 4: Giro de -90° (alinha paralelo ao obstáculo)
            await girar_giroscopio(-90 * mult, vel_g) # Realinha o robô paralelo à caixa

            # Passo 5: Avanço lateral 2 com verificação de PRETO/PRETO na curva
            print("[PISTA] Avancando paralelamente ao obstaculo (graus_frente_2)...") # Log
            motor.reset_relative_position(m_dir, 0) # Zera odometria do motor dir
            motor.reset_relative_position(m_esq, 0) # Zera odometria do motor esq
            encontrou_preto_frente2 = False # Flag de controlo de leitura de linha
            while abs(motor.relative_position(m_dir)) < cfg_obs["graus_frente_2"]: # Avanço controlado por graus
                motor.run(m_esq, vel_a * POLARIDADE_ESQ) # Aciona motor esquerdo
                motor.run(m_dir, vel_a * POLARIDADE_DIR) # Aciona motor direito
                c_esq_obs = color_sensor.color(s_esq) # Lê cor à esquerda
                c_dir_obs = color_sensor.color(s_dir) # Lê cor à direita
                if c_esq_obs == CFG_CORES["preto"] and c_dir_obs == CFG_CORES["preto"]: # Se detetar linha preta durante a curva
                    print("[PISTA] Preto/Preto detectado na curva durante graus_frente_2!") # Log
                    await parar_motores(100) # Para os motores
                    print("[PISTA] Avancando " + str(graus_pos_preto) + " graus para a frente...") # Log
                    motor.run_for_degrees(m_dir, graus_pos_preto, vel_a) # Avança ajuste motor dir
                    await motor.run_for_degrees(m_esq, graus_pos_preto, -vel_a) # Avança ajuste motor esq
                    print("[PISTA] Girando para o lado configurado (" + str(cfg_obs["lado_giro_curva"]) + ")...") # Log
                    await girar_giroscopio(90 * mult_curva, vel_g) # Gira para continuar no sentido da pista
                    encontrou_preto_frente2 = True # Marca que interceptou a linha
                    break # Encerra o loop de avanço paralelo
                await runloop.sleep_ms(10) # Pausa do loop

            if not encontrou_preto_frente2: # Se não interceptou a linha no avanço paralelo (reta livre)
                await girar_giroscopio(-90 * mult, vel_g) # Gira de volta apontando para a pista
                print("[PISTA] Retornando a pista: avancando ate identificar PRETO/PRETO...") # Log
                while True: # Avança até reencontrar a pista preta
                    motor.run(m_esq, vel_a * POLARIDADE_ESQ) # Motor esquerdo
                    motor.run(m_dir, vel_a * POLARIDADE_DIR) # Motor direito
                    c_esq_obs = color_sensor.color(s_esq) # Cor esquerda
                    c_dir_obs = color_sensor.color(s_dir) # Cor direita
                    if c_esq_obs == CFG_CORES["preto"] and c_dir_obs == CFG_CORES["preto"]: # Interceptou a linha
                        print("[PISTA] Preto/Preto lido no final! Avançando e alinhando com a pista...") # Log
                        await parar_motores(100) # Para
                        print("[PISTA] Avancando " + str(graus_pos_preto) + " graus para a frente no final...") # Log
                        motor.run_for_degrees(m_dir, graus_pos_preto, vel_a) # Ajusta avanço dir
                        await motor.run_for_degrees(m_esq, graus_pos_preto, -vel_a) # Ajusta avanço esq
                        break # Encerra busca
                    await runloop.sleep_ms(10) # Pausa do ciclo
                await girar_giroscopio(90 * mult, vel_g) # Gira 90° para alinhar no sentido da linha

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a) # Recuo de ajuste final
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_final"], vel_a) # Recuo de ajuste final
            integral = 0 # Reinicia acumulador integral do PID
            erro_anterior = 0 # Reinicia erro anterior do PID
            light_matrix.clear() # Limpa visor LED

        # ESTADO 4: MARCADORES VERDES (CURVAS E INTERSEÇÕES)
        elif c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]: # Se qualquer sensor ler verde
            cfg_v = CFG_LIMAO # Alias das configurações do verde
            motor.run_for_degrees(m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"]) # Avança confirmação dir
            await motor.run_for_degrees(m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"]) # Avança confirmação esq
            c_esq_confirma = color_sensor.color(s_esq) # Segunda leitura de confirmação (esq)
            c_dir_confirma = color_sensor.color(s_dir) # Segunda leitura de confirmação (dir)

            if (c_esq_confirma == CFG_CORES["limao"] and c_dir_confirma == CFG_CORES["limao"]) or \
                (c_esq == CFG_CORES["limao"] and c_dir == CFG_CORES["limao"]): # Verde Duplo (Meia-volta)
                light_matrix.show_image(light_matrix.IMAGE_ARROW_N) # Ícone indicativo
                motor.run_for_degrees(m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"]) # Recua
                await motor.run_for_degrees(m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"]) # Recua
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"]) # Gira 180°
                light_matrix.clear() # Limpa display
            elif c_esq == CFG_CORES["limao"] or c_esq_confirma == CFG_CORES["limao"]: # Verde Simples à Esquerda
                light_matrix.show_image(light_matrix.IMAGE_ARROW_E) # Ícone indicativo
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]) # Avança cruzamento
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]) # Avança cruzamento
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"]) # Virar 90° à esquerda
                light_matrix.clear() # Limpa display
            elif c_dir == CFG_CORES["limao"] or c_dir_confirma == CFG_CORES["limao"]: # Verde Simples à Direita
                light_matrix.show_image(light_matrix.IMAGE_ARROW_W) # Ícone indicativo
                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]) # Avança cruzamento
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]) # Avança cruzamento
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"]) # Virar 90° à direita
                light_matrix.clear() # Limpa display

        # ESTADO 5: CRUZAMENTO PERPENDICULAR (PRETO / PRETO)
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]: # Se ambos lerem preto simultaneamente
            light_matrix.show_image(light_matrix.IMAGE_YES) # Exibe sinal de check nos LEDs
            cfg_p = CFG_PRETO_PRETO # Alias das configurações de cruzamento
            motor.run_for_time(m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"]) # Avança motor dir
            await motor.run_for_time(m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"]) # Avança motor esq
            limite = CFG_CORES["limite_reflexao_cruzamento"] # Limiar de refletividade para sair do preto
            while color_sensor.reflection(s_dir) > limite and color_sensor.reflection(s_esq) > limite: # Mantém avanço até sair do cruzamento
                motor.run(m_dir, -cfg_p["vel_frente_dir"]) # Ajuste motor dir
                motor.run(m_esq, cfg_p["vel_frente_esq"]) # Ajuste motor esq
            await semiseguelinha() # Executa semi-PID para re-estabilizar sobre a linha
            light_matrix.clear() # Limpa display

        # ESTADO 6: SEGUIDOR DE LINHA PRINCIPAL (ALGORITMO PID)
        else: # Quando não está em nenhum estado de exceção
            valor_esq = color_sensor.reflection(s_esq) # Lê refletividade do sensor esquerdo
            valor_dir = color_sensor.reflection(s_dir) # Lê refletividade do sensor direito
            erro = valor_esq - valor_dir # Calcula erro de desvio da linha centrada
            cfg_segue_linha = CFG_SEGUE_LINHA # Alias das configurações PID
            if -cfg_segue_linha["limiar_erro"] < erro < cfg_segue_linha["limiar_erro"]: # Se alinhado (erro próximo de zero)
                motor.run(m_dir, cfg_segue_linha["vel_branco"]) # Executa velocidade cruzeiro dir
                motor.run(m_esq, -cfg_segue_linha["vel_branco"]) # Executa velocidade cruzeiro esq
                run_white = True # Sinaliza estado em branco
            else: # Fora do alinhamento ideal, calcula PID
                run_white = False # Reseta a flag de branco
                if abs(erro) > 65: # Erro muito alto (curva fechada)
                    vel_base_atual = 0 # Zera velocidade base para girar sobre o eixo
                elif abs(erro) > 35: # Erro moderado
                    vel_base_atual = 100 # Reduz velocidade base
                else: # Erro pequeno
                    vel_base_atual = cfg_segue_linha["vel_base"] # Mantém velocidade normal
                integral = clamp(integral + erro, -cfg_segue_linha["max_integral"], cfg_segue_linha["max_integral"]) # Acumula integral
                derivada = erro - erro_anterior # Cálculo da taxa de variação D
                correcao = CFG_GERAL["ganho_extra"] * ( # Cálculo final da saída de correção
                    cfg_segue_linha["controle_brusco"] * erro
                    + cfg_segue_linha["ajuste_fino"] * integral
                    + cfg_segue_linha["freio"] * derivada
                )
                erro_anterior = erro # Atualiza histórico do erro
                vel_esq = clamp(CFG_GERAL["sentido_global"] * vel_base_atual + correcao, -cfg_segue_linha["max_power"], cfg_segue_linha["max_power"]) # Potência final esq
                vel_dir = clamp(CFG_GERAL["sentido_global"] * vel_base_atual - correcao, -cfg_segue_linha["max_power"], cfg_segue_linha["max_power"]) # Potência final dir
                motor.run(m_esq, -int(vel_esq)) # Aplica velocidade calculada ao motor esquerdo
                motor.run(m_dir, int(vel_dir)) # Aplica velocidade calculada ao motor direito

            await runloop.sleep_ms(10) # Pausa de 10ms para permitir troca de contexto assíncrona

# ==============================================================================
# EXECUÇÃO DO PROGRAMA
# ==============================================================================

# Inicia o loop de execução assíncrono do Pybricks chamando a função principal main()
runloop.run(main())
