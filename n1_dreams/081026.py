# =========================================================================================================
# ROBÔ SEGUELINHA + SALA DE MISSÃO AVANÇADA
# =========================================================================================================
import color# Importa o módulo de cores do Pybricks/SPIKE[cite: 1]
import color_sensor# Importa as funções para leitura dos sensores de cor[cite: 1]
import distance_sensor# Importa as funções para leitura dos sensores de distância (ultrassónicos)[cite: 1]
import hub# Importa as funções do hub central[cite: 1]
import math# Importa a biblioteca de operações matemáticas[cite: 1]
import motor# Importa o módulo para controlo dos motores[cite: 1]
import runloop# Importa a biblioteca para gestão de tarefas assíncronas (async/await)[cite: 1]
from hub import light_matrix, motion_sensor, port# Importa a matriz de LED, giroscópio e portas do hub[cite: 1]
from time import sleep, ticks_diff, ticks_ms, time# Importa funções para medição e controlo do tempo[cite: 1]

# =========================================================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS
# =========================================================================================================

CFG_PORTAS = {# Dicionário que define as portas onde os motores e sensores estão ligados[cite: 1]
    "motor_esq": port.B,# Porta do motor esquerdo[cite: 1]
    "motor_dir": port.A,# Porta do motor direito[cite: 1]
    "sensor_esq": port.D,# Porta do sensor de cor esquerdo[cite: 1]
    "sensor_dir": port.C,# Porta do sensor de cor direito[cite: 1]
    "sensor_frente": port.F,# Sensor ultrassónico frontal (U1)[cite: 1]
    "sensor_tras": port.E,# Sensor ultrassónico traseiro/lateral (U2)[cite: 1]
}

CFG_GERAL = {# Parâmetros gerais do comportamento do robô[cite: 1]
    "sentido_global": 1,# Inverte ou mantém o sentido padrão de rotação[cite: 1]
    "ganho_extra": 1,# Multiplicador global de ganho para correções[cite: 1]
    "vel_padrao": 1000,# Velocidade padrão global[cite: 1]
    "vel_giro": 150,# Velocidade padrão para rotações[cite: 1]
    "graus_por_cm": 20.4,# Factor de conversão de graus do motor para cm percorridos[cite: 1]
    "cor_cego": -1,# Valor para indicar ausência de cor/cor desconhecida[cite: 1]
}

# --- MAPEAMENTO DA ARENA EM GRID ---
CFG_GRID = {# Configurações do mapa da sala de resgate em grelha[cite: 1]
    "tamanho_celula_cm": 30.0,# Cada célula do mapa tem 30 cm de lado[cite: 1]
    "coord_min": -2.0,# Limite mínimo do mapa nas eixos X e Y[cite: 1]
    "coord_max": 2.0,# Limite máximo do mapa nas eixos X e Y[cite: 1]
}

# --- LÓGICA DE SENSORES DENTRO DA SALA DE RESGATE ---
CFG_DECISAO_SENSORES = {# Thresholds para os sensores ultrassónicos[cite: 1]
    "u1_limite_parede_cm": 10.0,# U1 (Frente) < 10cm: aciona o giro isoladamente[cite: 1]
    "u2_limite_parede_cm": 15.0,# U2 (Lateral) < 15cm: mapeia parede próxima[cite: 1]
    "u2_limite_abertura_cm": 100.0,# U2 (Lateral) > 100cm: mapeia abertura de Entrada/Saída[cite: 1]
}

CFG_SEGUE_LINHA = {# Parâmetros PID para o seguidor de linha principal[cite: 1]
    "controle_brusco": 5.0,# Ganho Proporcional (Kp)[cite: 1]
    "ajuste_fino": 0.0,# Ganho Integral (Ki)[cite: 1]
    "freio": 0.1,# Ganho Derivativo (Kd)[cite: 1]
    "max_power": 500,# Limite máximo de potência dos motores[cite: 1]
    "max_integral": 1000,# Limite anti-windup para o termo integral[cite: 1]
    "vel_base": 220,# Velocidade base em reta[cite: 1]
    "vel_branco": 300,# Velocidade quando ambos os sensores veem branco[cite: 1]
    "limiar_erro": 0,# Margem de tolerância do erro[cite: 1]
}

CFG_SEMI_SEGUE_LINHA = {# Parâmetros PID reduzidos para o cruzamento[cite: 1]
    "controle_brusco": 5.0,# Ganho Proporcional[cite: 1]
    "ajuste_fino": 0.0,# Ganho Integral[cite: 1]
    "freio": 0.1,# Ganho Derivativo[cite: 1]
    "max_power": 250,# Potência máxima mais baixa para movimentos controlados[cite: 1]
    "max_integral": 1000,# Limite integral[cite: 1]
    "vel_base": 120,# Velocidade base reduzida[cite: 1]
    "vel_branco": 120,# Velocidade em branco[cite: 1]
    "limiar_erro": 15,# Tolerância maior de erro[cite: 1]
    "graus_correcao_limao": 50,# Graus para recuar/corrigir se detetar limão no semi-segue-linha[cite: 1]
    "vel_correcao_limao": 75,# Velocidade da correção ao detetar limão[cite: 1]
}

CFG_LIMAO = {# Configurações para ações em marcadores verdes/limão[cite: 1]
    "graus_confirmacao": 20,# Graus a avançar para confirmar a cor do verde[cite: 1]
    "graus_recuo_duplo": 180,# Graus para recuar se forem 2 verdes (meia-volta)[cite: 1]
    "angulo_duplo": 180,# Ângulo de rotação para meia-volta[cite: 1]
    "graus_avanco_simples": 300,# Graus a avançar antes de virar num verde simples[cite: 1]
    "angulo_esq": -85,# Ângulo para curva à esquerda[cite: 1]
    "angulo_dir": 85,# Ângulo para curva à direita[cite: 1]
    "vel_avanco": 250,# Velocidade de avanço durante a manobra[cite: 1]
    "vel_giro": 300,# Velocidade do giro[cite: 1]
}

CFG_PRETO_PRETO = {# Configurações para cruzamento (ambos os sensores no preto)[cite: 1]
    "tempo_frente": 1000,# Tempo a avançar em milissegundos[cite: 1]
    "vel_frente_dir": -180,# Velocidade do motor direito para avançar no cruzamento[cite: 1]
    "vel_frente_esq": -120,# Velocidade do motor esquerdo no cruzamento[cite: 1]
    "iteracoes_semi_pid": 25,# Número de iterações do PID suave pós-cruzamento[cite: 1]
}

CFG_OBJETO = {# Configurações para desvio de obstáculos na pista[cite: 1]
    "distancia_minima_mm": 100,# Distância limite para considerar obstáculo[cite: 1]
    "lado_desvio": "direita",# Lado padrão para desviar do obstáculo[cite: 1]
    "graus_recuo_inicial": 180,# Graus para recuar ao detetar o obstáculo[cite: 1]
    "graus_frente_1": 790,# Distância do 1º segmento do desvio[cite: 1]
    "graus_frente_2": 1800,# Distância do 2º segmento (passagem lateral)[cite: 1]
    "graus_frente_3": 700,# Distância do 3º segmento (retorno à linha)[cite: 1]
    "graus_recuo_final": 180,# Graus de acerto final[cite: 1]
    "vel_giro": 150,# Velocidade de giro durante o desvio[cite: 1]
    "vel_avanco": 250,# Velocidade nos trechos retos do desvio[cite: 1]
}

CFG_MISSAO = {# Parâmetros gerais da Sala de Resgate/Missão[cite: 1]
    "tempo_maximo_s": 60,# Tempo limite da busca na sala em segundos[cite: 1]
    "graus_entrada_sala": 900,# Graus para adentrar a sala após a fita prata[cite: 1]
    "vel_frente_busca": 300,# Velocidade de navegação interna[cite: 1]
    "area_missao": {# Ações ao detetar áreas coloridas específicas[cite: 1]
        "vel_frente": 150,
        "tempo_frente_ms": 1000,
        "tempo_pausa_ms": 1000,
        "graus_recuo": 1000,
        "vel_recuo": 250,
        "lado_giro": "direita",
        "vel_giro": 100,
    },
    "muro": {# Parâmetros para contornar muros/paredes dentro da sala[cite: 1]
        "vel_frente": 100,
        "tempo_frente_ms": 1000,
        "tempo_pausa_ms": 1000,
        "graus_recuo": 90,
        "vel_recuo": 100,
        "angulo_base": 90,
        "incremento": 30,# Aumento gradual no ângulo de giro a cada colisão[cite: 1]
        "lado_giro": "direita",
        "vel_giro": 80,
    },
    "saida": {# Parâmetros da rotina de saída rápida[cite: 1]
        "vel_maxima": 300,
        "vel_giro": 150,
        "distancia_objeto_mm": 100,
        "graus_recuo_objeto": 300,
        "angulo_giro_objeto": 45,
        "lado_giro_objeto": "esquerda",
    },
}

CFG_CORES = {# Mapeamento de cores e limiares de reflexão[cite: 1]
    "preto": color.BLACK,# Constante para a cor preta[cite: 1]
    "branco": color.WHITE,# Constante para a cor branca[cite: 1]
    "limao": color.GREEN,# Constante para a cor verde[cite: 1]
    "fogo": color.RED,# Constante para a cor vermelha[cite: 1]
    "prata_reflexao_min": 85,# Mínimo de reflexão percentual para identificar prata[cite: 1]
    "prata_rgbi_min": 850,# Mínimo de intensidade de cor RGBI para prata[cite: 1]
    "limite_reflexao_cruzamento": 85,# Limite para considerar linha no cruzamento[cite: 1]
}

# =========================================================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO E ESTADO
# =========================================================================================================
m_esq = CFG_PORTAS["motor_esq"]# Atribui a porta do motor esquerdo à variável[cite: 1]
m_dir = CFG_PORTAS["motor_dir"]# Atribui a porta do motor direito à variável[cite: 1]
s_esq = CFG_PORTAS["sensor_esq"]# Atribui o sensor esquerdo[cite: 1]
s_dir = CFG_PORTAS["sensor_dir"]# Atribui o sensor direito[cite: 1]
s_frente = CFG_PORTAS["sensor_frente"]# Sensor U1 (Frente)[cite: 1]
s_tras = CFG_PORTAS["sensor_tras"]# Sensor U2 (Trás/Lateral)[cite: 1]

POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação do motor esquerdo[cite: 1]
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]# Ajusta o sentido de rotação do motor direito[cite: 1]

# --- Estado Exclusivo da Sala de Resgate ---
grid_x = 0.0# Posição X inicial no mapa da sala[cite: 1]
grid_y = 0.0# Posição Y inicial no mapa da sala[cite: 1]
mapa_paredes = []# Lista para armazenar locais com paredes detetadas[cite: 1]
aberturas_encontradas = []# Lista para armazenar aberturas registradas[cite: 1]
coordenada_entrada = None# Guarda a localização do ponto de entrada[cite: 1]
coordenada_saida = None# Guarda a localização do ponto de saída[cite: 1]

# =========================================================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MAPEAMENTO DA SALA DE RESGATE
# =========================================================================================================
def clamp(val, min_val, max_val):# Função para restringir um valor entre um mínimo e máximo[cite: 1]
    return max(min(val, max_val), min_val)# Devolve o valor truncado no intervalo[cite: 1]

def atualizar_grid(deslocamento_cm_x, deslocamento_cm_y):# Atualiza a posição do robô no mapa[cite: 1]
    """Atualiza as coordenadas do robô dentro da Sala de Resgate."""
    global grid_x, grid_y# Declara as variáveis globais do grid[cite: 1]
    fator = CFG_GRID["tamanho_celula_cm"]# Obtém o tamanho da célula[cite: 1]
    grid_x = clamp(# Calcula e limita a nova posição X[cite: 1]
        grid_x + (deslocamento_cm_x / fator),
        CFG_GRID["coord_min"],
        CFG_GRID["coord_max"],
    )
    grid_y = clamp(# Calcula e limita a nova posição Y[cite: 1]
        grid_y + (deslocamento_cm_y / fator),
        CFG_GRID["coord_min"],
        CFG_GRID["coord_max"],
    )

def mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm):# Regista paredes e entradas/saídas[cite: 1]
    """
    MAPEAMENTO EXCLUSIVO DA SALA DE RESGATE:
    - U2 > 100cm identifica abertura lateral.
    - 1ª marcação identificada -> ENTRADA
    - 2ª marcação identificada -> SAÍDA
    """
    global mapa_paredes, aberturas_encontradas, coordenada_entrada, coordenada_saida# Acessa globais de mapeamento[cite: 1]

    if (# Ignora leituras inválidas ou nulas dos sensores[cite: 1]
        dist_u1_cm is None
        or dist_u2_cm is None
        or dist_u1_cm <= 0
        or dist_u2_cm <= 0
    ):
        return# Sai da função se os dados não forem válidos[cite: 1]

    tem_parede_frente = dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]# Verifica parede à frente[cite: 1]
    tem_parede_lateral = (# Verifica parede ao lado[cite: 1]
        dist_u2_cm < CFG_DECISAO_SENSORES["u2_limite_parede_cm"]
    )
    tem_abertura_lateral = (# Verifica se existe uma lacuna/abertura na lateral[cite: 1]
        dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]
    )

    pos_atual = (round(grid_x, 1), round(grid_y, 1))# Arredonda a posição atual para registar[cite: 1]

    # 1. Registro de Paredes no Mapeamento
    if tem_parede_frente or tem_parede_lateral:# Se detetar qualquer parede próxima[cite: 1]
        if pos_atual not in mapa_paredes:# Se a coordenada ainda não estiver registada[cite: 1]
            mapa_paredes.append(pos_atual)# Adiciona a coordenada ao mapa de paredes[cite: 1]
            print("[MAPA RESGATE] Parede registrada na coordenada:", pos_atual)# Imprime confirmação[cite: 1]

    # 2. Registro da 1ª marcação (ENTRADA) e 2ª marcação (SAÍDA) quando U2 > 100cm
    if tem_abertura_lateral:# Se encontrar uma abertura ampla[cite: 1]
        if pos_atual not in aberturas_encontradas:# Se for um local novo[cite: 1]
            aberturas_encontradas.append(pos_atual)# Adiciona ao histórico de aberturas[cite: 1]
            if len(aberturas_encontradas) == 1:# A primeira abertura registada é a Entrada[cite: 1]
                coordenada_entrada = pos_atual# Salva como coordenada de entrada[cite: 1]
                print(# Imprime mensagem de log[cite: 1]
                    "[MAPA RESGATE] 1ª MARCAÇÃO (ENTRADA) MAPEADA EM:",
                    coordenada_entrada,
                )
            elif len(aberturas_encontradas) == 2:# A segunda abertura registada é a Saída[cite: 1]
                coordenada_saida = pos_atual# Salva como coordenada de saída[cite: 1]
                print(# Imprime mensagem de log[cite: 1]
                    "[MAPA RESGATE] 2ª MARCAÇÃO (SAÍDA) MAPEADA EM:",
                    coordenada_saida,
                )

def verificar_prata():# Função para validar a fita prateada de entrada da sala[cite: 1]
    ref_esq = color_sensor.reflection(s_esq)# Lê a reflexão do sensor esquerdo[cite: 1]
    ref_dir = color_sensor.reflection(s_dir)# Lê a reflexão do sensor direito[cite: 1]
    limite_ref = CFG_CORES["prata_reflexao_min"]# Obtém o threshold mínimo[cite: 1]

    if ref_esq >= limite_ref or ref_dir >= limite_ref:# Se algum sensor vir reflexão alta[cite: 1]
        c_esq = color_sensor.rgbi(s_esq)# Obtém valores RGBI do sensor esquerdo[cite: 1]
        c_dir = color_sensor.rgbi(s_dir)# Obtém valores RGBI do sensor direito[cite: 1]
        min_rgbi = CFG_CORES["prata_rgbi_min"]# Obtém o limiar RGBI mínimo[cite: 1]

        def eh_prata(cor):# Função interna para verificar se RGBI condiz com prata[cite: 1]
            if cor is None:# Se a leitura for nula[cite: 1]
                return False# Retorna falso[cite: 1]
            return (# Verifica se os três canais de cor ultrapassam o limiar[cite: 1]
                cor[0] >= min_rgbi and cor[1] >= min_rgbi and cor[2] >= min_rgbi
            )

        if (ref_esq >= limite_ref and eh_prata(c_esq)) or (# Dupla validação (Reflexão + RGBI)[cite: 1]
            ref_dir >= limite_ref and eh_prata(c_dir)
        ):
            print("[PRATA CONFIRMADO VIA REFLEXAO + RGBI]")# Log de confirmação[cite: 1]
            return True# Confirma presença de fita prata[cite: 1]

    return False# Caso contrário, não é prata[cite: 1]

def obter_yaw():# Função para obter a rotação do robô (Yaw) do giroscópio[cite: 1]
    try:# Tenta obter usando método yaw_angle[cite: 1]
        return float(motion_sensor.yaw_angle())# Retorna o valor em float[cite: 1]
    except AttributeError:# Caso o firmware use outra API[cite: 1]
        return float(motion_sensor.tilt_angles()[0]) / 10.0# Converte os ângulos de inclinação[cite: 1]

async def girar_giroscopio(angulo_alvo, velocidade):# Giro controlado por giroscópio[cite: 1]
    if angulo_alvo == 0:# Se o ângulo for 0, não faz nada[cite: 1]
        return# Sai da função[cite: 1]

    try:# Tenta zerar o contador do Yaw[cite: 1]
        motion_sensor.reset_yaw(0)# Reseta o ângulo de rotação para zero[cite: 1]
    except AttributeError:# Se falhar, ignora[cite: 1]
        pass# Continua a execução[cite: 1]
    await runloop.sleep_ms(50)# Pequena pausa para estabilização[cite: 1]

    yaw_inicial = obter_yaw()# Lê o valor inicial de Yaw[cite: 1]
    angulo_viajado = 0# Inicializa o acumulador de ângulo percorrido[cite: 1]

    if angulo_alvo > 0:# Giro para a direita[cite: 1]
        motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Liga motor esquerdo à frente[cite: 1]
        motor.run(m_dir, -velocidade * POLARIDADE_DIR)# Liga motor direito para trás[cite: 1]
    else:# Giro para a esquerda[cite: 1]
        motor.run(m_esq, -velocidade * POLARIDADE_ESQ)# Liga motor esquerdo para trás[cite: 1]
        motor.run(m_dir, velocidade * POLARIDADE_DIR)# Liga motor direito à frente[cite: 1]

    yaw_anterior = yaw_inicial# Armazena o Yaw do passo anterior[cite: 1]
    t_timeout = ticks_ms()# Regista o tempo de início para evitar bloqueios[cite: 1]

    while abs(angulo_viajado) < abs(angulo_alvo):# Enquanto não atingir o ângulo desejado[cite: 1]
        if ticks_diff(ticks_ms(), t_timeout) > 7000:# Se passar de 7 segundos (travou)[cite: 1]
            print("[AVISO] Giro travado! Abortando.")# Exibe aviso no console[cite: 1]
            break# Força a saída do loop[cite: 1]

        yaw_atual = obter_yaw()# Lê o Yaw atual[cite: 1]
        delta = yaw_atual - yaw_anterior# Calcula a variação de ângulo desde a última leitura[cite: 1]

        if delta > 180:# Trata a transição de +180 para -180 graus[cite: 1]
            delta -= 360# Normaliza a variação[cite: 1]
        elif delta < -180:# Trata a transição de -180 para +180 graus[cite: 1]
            delta += 360# Normaliza a variação[cite: 1]

        angulo_viajado += delta# Acumula a variação no total viajado[cite: 1]
        yaw_anterior = yaw_atual# Atualiza o Yaw anterior[cite: 1]
        await runloop.sleep_ms(10)# Aguarda 10ms até a próxima verificação[cite: 1]

    motor.run(m_esq, 0)# Para o motor esquerdo[cite: 1]
    motor.run(m_dir, 0)# Para o motor direito[cite: 1]
    await runloop.sleep_ms(50)# Pausa de estabilização[cite: 1]

async def mover_frente_por_tempo(tempo_ms, velocidade):# Move o robô à frente por tempo[cite: 1]
    motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Aciona motor esquerdo[cite: 1]
    motor.run(m_dir, velocidade * POLARIDADE_DIR)# Aciona motor direito[cite: 1]
    await runloop.sleep_ms(tempo_ms)# Aguarda o tempo estipulado[cite: 1]

async def parar_motores(tempo_ms=0):# Para ambos os motores[cite: 1]
    motor.run(m_esq, 0)# Desliga motor esquerdo[cite: 1]
    motor.run(m_dir, 0)# Desliga motor direito[cite: 1]
    if tempo_ms > 0:# Se for especificada uma pausa[cite: 1]
        await runloop.sleep_ms(tempo_ms)# Aguarda o tempo indicado[cite: 1]

async def recuar_motores(graus, velocidade):# Faixa de recuo medida em graus de motor[cite: 1]
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ)# Faz o motor esquerdo recuar[cite: 1]
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR)# Faz o motor direito recuar[cite: 1]

async def avancar_motores(graus, velocidade):# Avança uma distância em graus de motor[cite: 1]
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ)# Faz o motor esquerdo avançar[cite: 1]
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR)# Faz o motor direito avançar[cite: 1]

# =========================================================================================================
# 4. SUB-AÇÕES DA SALA DE MISSÃO
# =========================================================================================================
async def acao_area_missao(cfg, cor_nome):# Executa rotina de resgate numa cor específica[cite: 1]
    print("[MISSAO] Area de missao:", cor_nome)# Log do evento[cite: 1]
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Entra na área[cite: 1]
    await parar_motores(cfg["tempo_pausa_ms"])# Pausa no local[cite: 1]
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Recua de volta[cite: 1]

    mult = 1 if cfg["lado_giro"] == "direita" else -1# Define sentido de giro[cite: 1]
    await girar_giroscopio(90 * mult, cfg["vel_giro"])# Vira 90 graus para continuar[cite: 1]

async def acao_muro(cfg, incrementacao_muro):# Trata colisão sequencial com muros[cite: 1]
    angulo_giro = cfg["angulo_base"] + (cfg["incremento"] * incrementacao_muro)# Aumenta ângulo a cada impacto[cite: 1]

    print(# Imprime informações sobre a alteração da rota[cite: 1]
        "[MISSAO] Muro detectado! Incremento:",
        incrementacao_muro,
        "Angulo:",
        angulo_giro,
    )

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Toca no muro[cite: 1]
    await parar_motores(cfg["tempo_pausa_ms"])# Pausa[cite: 1]
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Recua[cite: 1]
    mult = 1 if cfg["lado_giro"] == "direita" else -1# Define a direção de desvio[cite: 1]
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])# Realiza o giro incremental[cite: 1]
    return incrementacao_muro + 1# Retorna o contador de muros incrementado[cite: 1]

async def acao_saida(cfg_saida):# Rotina de fuga acelerada da sala de resgate[cite: 1]
    """
    SALA DE RESGATE (SAÍDA RÁPIDA):
    Aplica a direção do giro definida em `lado_giro_objeto` ("esquerda" ou "direita").
    """
    global coordenada_saida# Acessa variável global de saída[cite: 1]
    print("[RESGATE] INICIANDO ROTA DE SAÍDA RÁPIDA (2ª MARCAÇÃO)...")# Mensagem de log[cite: 1]

    if coordenada_saida is not None:# Se a saída já tiver sido mapeada no grid[cite: 1]
        print("[RESGATE] Saída localizada no mapa em:", coordenada_saida)# Exibe a localização[cite: 1]

    while True:# Loop de navegação para fora da sala[cite: 1]
        c_esq = color_sensor.color(s_esq)# Lê o sensor de cor esquerdo[cite: 1]
        c_dir = color_sensor.color(s_dir)# Lê o sensor de cor direito[cite: 1]

        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:# Se detetar a linha preta exterior[cite: 1]
            await parar_motores()# Para os motores[cite: 1]
            print("[RESGATE] Linha de saída alcançada com sucesso!")# Regista o sucesso[cite: 1]
            break# Encerra a rotina de saída[cite: 1]

        dist_frente_mm = distance_sensor.distance(s_frente)# Lê distância frontal[cite: 1]
        dist_tras_mm = distance_sensor.distance(s_tras)# Lê distância traseira/lateral[cite: 1]

        dist_u1_cm = (# Converte mm para cm do sensor U1[cite: 1]
            (dist_frente_mm / 10.0)
            if (dist_frente_mm is not None and dist_frente_mm > 0)
            else None
        )
        dist_u2_cm = (# Converte mm para cm do sensor U2[cite: 1]
            (dist_tras_mm / 10.0)
            if (dist_tras_mm is not None and dist_tras_mm > 0)
            else None
        )

        lado = str(cfg_saida.get("lado_giro_objeto", "direita")).strip().lower()# Define lado preferencial de fuga[cite: 1]
        mult = 1 if lado == "direita" else -1# Multiplicador para o lado[cite: 1]

        if (# Se encontrar uma parede muito próxima à frente[cite: 1]
            dist_u1_cm is not None
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
        ):
            await parar_motores()# Parar para evitar impacto direto[cite: 1]
            await recuar_motores(# Recuar para abrir espaço de manobra[cite: 1]
                cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"]
            )

            if (# Se o U2 detetar a porta/abertura de saída[cite: 1]
                dist_u2_cm is not None
                and dist_u2_cm > CFG_DECISAO_SENSORES["u2_limite_abertura_cm"]
            ):
                print("[RESGATE U1+U2] Girando para a abertura detectada!")# Log[cite: 1]
                await girar_giroscopio(90 * mult, cfg_saida["vel_giro"])# Vira 90 graus em direção à porta[cite: 1]
            else:# Caso contrário, gira um ângulo padrão[cite: 1]
                await girar_giroscopio(# Vira um valor menor para desviar do obstáculo[cite: 1]
                    cfg_saida["angulo_giro_objeto"] * mult,
                    cfg_saida["vel_giro"],
                )
            continue# Reinicia o loop de varredura[cite: 1]

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)# Move motor esquerdo em velocidade máxima[cite: 1]
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)# Move motor direito em velocidade máxima[cite: 1]
        await runloop.sleep_ms(20)# Pequena pausa assíncrona[cite: 1]

# =========================================================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE MISSÃO / RESGATE
# =========================================================================================================
async def missao():# Função principal para navegação e resgate dentro da sala[cite: 1]
    global coordenada_entrada, coordenada_saida, aberturas_encontradas# Usa variáveis globais[cite: 1]
    coordenada_entrada = None# Limpa registo antigo de entrada[cite: 1]
    coordenada_saida = None# Limpa registo antigo de saída[cite: 1]
    aberturas_encontradas = []# Reseta o array de aberturas[cite: 1]

    cfg = CFG_MISSAO# Carrega configurações da missão[cite: 1]
    incrementacao_muro = 0# Inicializa contador de ajustes por muros[cite: 1]
    paredes_encontradas = 0# Inicializa contador de paredes colididas[cite: 1]

    print("[SALA DE RESGATE] Iniciando busca...")# Log[cite: 1]
    light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)# Mostra seta na matriz de LEDs[cite: 1]

    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"])# Avança para entrar totalmente na sala[cite: 1]
    atualizar_grid(30, 0)# Atualiza as coordenadas para corresponder ao avanço[cite: 1]

    t_inicio = ticks_ms()# Marca o tempo inicial da busca[cite: 1]
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000# Converte limite para milissegundos[cite: 1]

    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms:# Executa até esgotar o tempo limite[cite: 1]
        dist_frente_mm = distance_sensor.distance(s_frente)# Lê sensor U1[cite: 1]
        dist_tras_mm = distance_sensor.distance(s_tras)# Lê sensor U2[cite: 1]
        c_esq = color_sensor.color(s_esq)# Lê a cor no lado esquerdo[cite: 1]
        c_dir = color_sensor.color(s_dir)# Lê a cor no lado direito[cite: 1]

        dist_u1_cm = (# Converte a leitura U1 para cm[cite: 1]
            (dist_frente_mm / 10.0)
            if (dist_frente_mm is not None and dist_frente_mm > 0)
            else None
        )
        dist_u2_cm = (# Converte a leitura U2 para cm[cite: 1]
            (dist_tras_mm / 10.0)
            if (dist_tras_mm is not None and dist_tras_mm > 0)
            else None
        )

        # ----------------------------------------------------------------------
        # A. MAPEAMENTO DA SALA: U1 + U2 (1ª Marcação = Entrada / 2ª = Saída)
        # ----------------------------------------------------------------------
        mapear_ambiente_u1_u2(dist_u1_cm, dist_u2_cm)# Processa o ambiente atual[cite: 1]

        # ----------------------------------------------------------------------
        # A1. SE A 2ª MARCAÇÃO (SAÍDA) FOR ENCONTRADA, VAI DIRETO A ELA
        # ----------------------------------------------------------------------
        if coordenada_saida is not None:# Se identificou o local da saída[cite: 1]
            print(# Imprime informação[cite: 1]
                "[RESGATE] 2ª marcação (SAÍDA) localizada! Dirigindo-se"
                " imediatamente..."
            )
            await parar_motores(100)# Para momentaneamente[cite: 1]
            await acao_saida(cfg["saida"])# Inicia protocolo de saída rápida[cite: 1]
            light_matrix.clear()# Limpa o ecrã LED[cite: 1]
            return# Sai da função da missão[cite: 1]

        # ----------------------------------------------------------------------
        # B. RETORNO CASO ENCONTRE A LINHA DE SAÍDA ANTES DOS 60s
        # ----------------------------------------------------------------------
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:# Se cruzar por acaso a linha preta[cite: 1]
            print(# Regista no console[cite: 1]
                "[RESGATE] Linha de saída encontrada! Retornando ao"
                " segue-linha..."
            )
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Mostra seta no LED[cite: 1]
            await parar_motores(100)# Pausa rápida[cite: 1]
            await avancar_motores(300, cfg["vel_frente_busca"])# Atravessa a fita para voltar à pista[cite: 1]
            light_matrix.clear()# Limpa ecrã LED[cite: 1]
            return# Retorna ao ciclo principal do programa[cite: 1]

        # ----------------------------------------------------------------------
        # C. VERIFICAÇÃO DE FITA PRATA
        # ----------------------------------------------------------------------
        if verificar_prata():# Se detetar novamente o limite de fita prata[cite: 1]
            print("[RESGATE] Prata detectado! Meia-volta...")# Log de aviso[cite: 1]
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NW)# Seta na matriz de LED[cite: 1]
            await recuar_motores(360, 250)# Recua para afastar-se da borda[cite: 1]
            await girar_giroscopio(180, cfg["area_missao"]["vel_giro"])# Faz meia-volta completa[cite: 1]
            continue# Reinicia a verificação[cite: 1]

        # ----------------------------------------------------------------------
        # D. DECISÃO DE GIRO NA PAREDE: U1 ISOLADO
        # ----------------------------------------------------------------------
        tem_parede_frente_u1 = (# Avalia proximidade do obstáculo frontal[cite: 1]
            dist_u1_cm is not None
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
        )

        if tem_parede_frente_u1:# Se estiver muito próximo do muro[cite: 1]
            print("[RESGATE] Parede à frente detectada via U1 isolado!")# Log[cite: 1]

            if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:# Se houver marcador verde na parede[cite: 1]
                await acao_area_missao(cfg["area_missao"], "Limão")# Trata zona de resgate[cite: 1]
                continue# Volta ao início do loop[cite: 1]
            elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]:# Se houver marcador vermelho na parede[cite: 1]
                await acao_area_missao(cfg["area_missao"], "Fogo")# Trata zona de perigo[cite: 1]
                continue# Volta ao início do loop[cite: 1]
            else:# Parede sem áreas especiais de cor[cite: 1]
                paredes_encontradas += 1# Incrementa o número de paredes detetadas[cite: 1]
                print("[RESGATE] Parede acionada por U1! Total:", paredes_encontradas)# Log[cite: 1]

                if paredes_encontradas == 1:# Primeiro encontro com parede[cite: 1]
                    print("[RESGATE] Parede 1! Efetuando giro de 90°...")# Log[cite: 1]
                    await mover_frente_por_tempo(# Aproxima-se para alinhar[cite: 1]
                        cfg["muro"]["tempo_frente_ms"], cfg["muro"]["vel_frente"]
                    )
                    await parar_motores(cfg["muro"]["tempo_pausa_ms"])# Pausa[cite: 1]
                    await recuar_motores(# Recua[cite: 1]
                        cfg["muro"]["graus_recuo"], cfg["muro"]["vel_recuo"]
                    )
                    await girar_giroscopio(90, cfg["muro"]["vel_giro"])# Vira 90 graus à direita[cite: 1]
                    atualizar_grid(0, 30)# Atualiza Y no grid[cite: 1]
                    continue# Continua na sala[cite: 1]
                else:# Segundas colidências e subsequentes[cite: 1]
                    incrementacao_muro = await acao_muro(# Executa desvio com ângulo variável[cite: 1]
                        cfg["muro"], incrementacao_muro
                    )
                    continue# Continua na sala[cite: 1]

        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)# Move motor esquerdo para a frente na busca[cite: 1]
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)# Move motor direito para a frente na busca[cite: 1]
        await runloop.sleep_ms(20)# Aguarda 20ms[cite: 1]

    # --------------------------------------------------------------------------
    # E. FIM DOS 60s: EXECUTA SAÍDA RÁPIDA
    # --------------------------------------------------------------------------
    print("[RESGATE] 60 segundos esgotados! Executando saída rápida...")# Exibe no console caso o tempo limite seja atingido[cite: 1]
    await acao_saida(cfg["saida"])# Força a execução da saída[cite: 1]

# =========================================================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA (PISTA - MANTIDO INTACTO)
# =========================================================================================================
async def semiseguelinha(integral=0, erro_anterior=0):# PID simplificado para re-alinhamento pós-cruzamento[cite: 1]
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):# Repete durante o número fixado de ciclos[cite: 1]
        if color_sensor.color(s_esq) == CFG_CORES["limao"]:# Se detetar limão à esquerda durante o semi-pid[cite: 1]
            motor.run(m_dir, 0)# Para motor direito[cite: 1]
            await motor.run_for_degrees(# Corrige posição com o motor esquerdo[cite: 1]
                m_esq,
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],
                -CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],
            )
        elif color_sensor.color(s_dir) == CFG_CORES["limao"]:# Se detetar limão à direita durante o semi-pid[cite: 1]
            motor.run(m_esq, 0)# Para motor esquerdo[cite: 1]
            await motor.run_for_degrees(# Corrige posição com o motor direito[cite: 1]
                m_dir,
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],
                CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],
            )
        else:# Caso normal de re-alinhamento[cite: 1]
            valor_esq = color_sensor.reflection(s_esq)# Obtém reflexão da esquerda[cite: 1]
            valor_dir = color_sensor.reflection(s_dir)# Obtém reflexão da direita[cite: 1]
            erro = valor_esq - valor_dir# Calcula a diferença entre sensores[cite: 1]

            if (# Se o erro estiver dentro da zona morta (tolerância)[cite: 1]
                -CFG_SEMI_SEGUE_LINHA["limiar_erro"]
                < erro
                < CFG_SEMI_SEGUE_LINHA["limiar_erro"]
            ):
                motor.run(m_esq, -CFG_SEMI_SEGUE_LINHA["vel_branco"])# Avança reto[cite: 1]
                motor.run(m_dir, CFG_SEMI_SEGUE_LINHA["vel_branco"])# Avança reto[cite: 1]
            else:# Se precisar de correção direcional[cite: 1]
                integral = clamp(# Calcula o valor do termo integral acumulado[cite: 1]
                    integral + erro,
                    -CFG_SEMI_SEGUE_LINHA["max_integral"],
                    CFG_SEMI_SEGUE_LINHA["max_integral"],
                )
                derivada = erro - erro_anterior# Calcula a taxa de variação do erro[cite: 1]
                correcao = CFG_GERAL["ganho_extra"] * (# Equação do cálculo PID[cite: 1]
                    CFG_SEMI_SEGUE_LINHA["controle_brusco"] * erro
                    + CFG_SEMI_SEGUE_LINHA["ajuste_fino"] * integral
                    + CFG_SEMI_SEGUE_LINHA["freio"] * derivada
                )
                erro_anterior = erro# Armazena o erro para a próxima iteração[cite: 1]
                vel_esq = clamp(# Limita a velocidade calculada do motor esquerdo[cite: 1]
                    CFG_GERAL["sentido_global"]
                    * CFG_SEMI_SEGUE_LINHA["vel_base"]
                    + correcao,
                    -CFG_SEMI_SEGUE_LINHA["max_power"],
                    CFG_SEMI_SEGUE_LINHA["max_power"],
                )
                vel_dir = clamp(# Limita a velocidade calculada do motor direito[cite: 1]
                    CFG_GERAL["sentido_global"]
                    * CFG_SEMI_SEGUE_LINHA["vel_base"]
                    - correcao,
                    -CFG_SEMI_SEGUE_LINHA["max_power"],
                    CFG_SEMI_SEGUE_LINHA["max_power"],
                )
                motor.run(m_esq, -int(vel_esq))# Ajusta rotação do motor esquerdo[cite: 1]
                motor.run(m_dir, int(vel_dir))# Ajusta rotação do motor direito[cite: 1]

        await runloop.sleep_ms(50)# Aguarda 50ms antes do próximo passo[cite: 1]
    await parar_motores()# Paragem no final da rotina de semi-segue-linha[cite: 1]

def beep_inicializacao():# Emite sinais sonoros indicando que o robô está pronto[cite: 1]
    try:# Bloco protegido para evitar travamentos de áudio[cite: 1]
        hub.sound.beep(8, 2)# Emite o primeiro tom[cite: 1]
        runloop.sleep_ms(100)# Aguarda 100ms[cite: 1]
        hub.sound.beep(1, 3)# Emite o segundo tom[cite: 1]
    except:# Ignora se falhar[cite: 1]
        pass# Continua a execução normalmente[cite: 1]
    print("[SISTEMA] Robô Inicializado.")# Imprime no console[cite: 1]

# =========================================================================================================
# 7. FUNÇÃO PRINCIPAL (LOOP CONTÍNUO)
# =========================================================================================================
async def main(integral=0, erro_anterior=0, run_white=False):# Ponto de entrada do programa principal[cite: 1]
    light_matrix.clear()# Limpa o visor LED[cite: 1]
    beep_inicializacao()# Toca o sinal sonoro de início[cite: 1]

    while True:# Loop principal e infinito[cite: 1]
        dist_frente_mm = distance_sensor.distance(s_frente)# Lê a distância do sensor frontal em mm[cite: 1]
        c_esq = color_sensor.color(s_esq)# Lê a cor no sensor esquerdo[cite: 1]
        c_dir = color_sensor.color(s_dir)# Lê a cor no sensor direito[cite: 1]

        dist_u1_cm = (# Converte valor de distância do U1 para cm[cite: 1]
            (dist_frente_mm / 10.0)
            if (dist_frente_mm is not None and dist_frente_mm > 0)
            else None
        )

        # 1. Parada no Fogo
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]:# Se detetar vermelho em ambos os sensores[cite: 1]
            light_matrix.show_image(light_matrix.IMAGE_HEART)# Desenha um coração nos LEDs[cite: 1]
            await parar_motores()# Interrompe o movimento dos motores[cite: 1]
            break# Encerra a execução do programa principal[cite: 1]

        # 2. Fita Prata (Entrada na Sala de Resgate)
        elif verificar_prata():# Se a fita prateada for detetada[cite: 1]
            light_matrix.show_image(light_matrix.IMAGE_ARROW_NE)# Desenha uma seta nos LEDs[cite: 1]
            await missao()# Inicia a sub-rotina da Sala de Resgate[cite: 1]
            light_matrix.clear()# Limpa os LEDs após voltar da missão[cite: 1]

        # 3. Objeto / Obstáculo na Pista
        elif (# Se o sensor U1 detetar obstáculo próximo[cite: 1]
            dist_u1_cm is not None
            and dist_u1_cm < CFG_DECISAO_SENSORES["u1_limite_parede_cm"]
        ) or (# Ou o sensor frontal medir menos que a distância mínima configurada em mm[cite: 1]
            dist_frente_mm is not None
            and 0 < dist_frente_mm < CFG_OBJETO["distancia_minima_mm"]
        ):
            print("[PISTA] Objeto detectado por U1. Efetuando desvio...")# Imprime aviso[cite: 1]
            light_matrix.show_image(light_matrix.IMAGE_SURPRISED)# Mostra ícone surpreso[cite: 1]

            cfg_obs = CFG_OBJETO# Carrega parâmetros de desvio de obstáculo[cite: 1]
            vel_a = cfg_obs["vel_avanco"]# Velocidade de avanço[cite: 1]
            vel_g = cfg_obs["vel_giro"]# Velocidade de giro[cite: 1]
            mult = 1 if cfg_obs["lado_desvio"] == "direita" else -1# Define o sentido do desvio[cite: 1]

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)# Inicia recuo motor direito[cite: 1]
            await motor.run_for_degrees(# Completa recuo com motor esquerdo[cite: 1]
                m_esq, cfg_obs["graus_recuo_inicial"], vel_a
            )
            await girar_giroscopio(90 * mult, vel_g)# Gira 90 graus para afastar-se da linha[cite: 1]

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)# Avança no 1º trecho reto[cite: 1]
            await motor.run_for_degrees(# Completa avanço do 1º trecho[cite: 1]
                m_esq, cfg_obs["graus_frente_1"], -vel_a
            )
            await girar_giroscopio(-90 * mult, vel_g)# Gira -90 graus para ficar paralelo à linha[cite: 1]

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_2"], vel_a)# Avança no 2º trecho (ultrapassagem)[cite: 1]
            await motor.run_for_degrees(# Completa avanço do 2º trecho[cite: 1]
                m_esq, cfg_obs["graus_frente_2"], -vel_a
            )
            await girar_giroscopio(-90 * mult, vel_g)# Gira -90 graus apontando de volta para a linha[cite: 1]

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_3"], vel_a)# Avança no 3º trecho para regressar à linha[cite: 1]
            await motor.run_for_degrees(# Completa avanço do 3º trecho[cite: 1]
                m_esq, cfg_obs["graus_frente_3"], -vel_a
            )
            await girar_giroscopio(90 * mult, vel_g)# Realinha com o sentido original da pista[cite: 1]

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)# Faz pequeno recuo de acerto[cite: 1]
            await motor.run_for_degrees(# Completa recuo final[cite: 1]
                m_esq, cfg_obs["graus_recuo_final"], vel_a
            )
            integral = 0# Reinicia o acumulador PID[cite: 1]
            erro_anterior = 0# Reinicia o histórico do erro PID[cite: 1]
            light_matrix.clear()# Limpa o ecrã LED[cite: 1]

        # 4. Marcadores Limão / Verde
        elif c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:# Se detetar cor limão/verde[cite: 1]
            cfg_v = CFG_LIMAO# Carrega as configurações de curva/verde[cite: 1]
            motor.run_for_degrees(# Avança uma fração para confirmar se é interseção[cite: 1]
                m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"]
            )
            await motor.run_for_degrees(# Completa avanço de confirmação[cite: 1]
                m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"]
            )
            c_esq_confirma = color_sensor.color(s_esq)# Reavalia a leitura no sensor esquerdo[cite: 1]
            c_dir_confirma = color_sensor.color(s_dir)# Reavalia a leitura no sensor direito[cite: 1]

            if (# Se ambos os sensores confirmarem verde (Duplo Verde = Meia-volta)[cite: 1]
                c_esq_confirma == CFG_CORES["limao"]
                and c_dir_confirma == CFG_CORES["limao"]
            ) or (c_esq == CFG_CORES["limao"] and c_dir == CFG_CORES["limao"]):
                light_matrix.show_image(light_matrix.IMAGE_ARROW_N)# Seta para cima[cite: 1]
                motor.run_for_degrees(# Recua antes de virar[cite: 1]
                    m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(# Completa recuo[cite: 1]
                    m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])# Realiza rotação de 180 graus[cite: 1]
                light_matrix.clear()# Limpa os LEDs[cite: 1]
            elif c_esq == CFG_CORES["limao"] or c_esq_confirma == CFG_CORES["limao"]:# Verde simples na esquerda[cite: 1]
                light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Seta indicando viragem[cite: 1]
                motor.run_for_degrees(# Avança para posicionar as rodas no eixo de giro[cite: 1]
                    m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(# Completa avanço[cite: 1]
                    m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])# Gira à esquerda[cite: 1]
                light_matrix.clear()# Limpa o ecrã LED[cite: 1]
            elif c_dir == CFG_CORES["limao"] or c_dir_confirma == CFG_CORES["limao"]:# Verde simples na direita[cite: 1]
                light_matrix.show_image(light_matrix.IMAGE_ARROW_W)# Seta indicando viragem[cite: 1]
                motor.run_for_degrees(# Avança para posicionar as rodas no eixo de giro[cite: 1]
                    m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"]
                )
                await motor.run_for_degrees(# Completa avanço[cite: 1]
                    m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"]
                )
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])# Gira à direita[cite: 1]
                light_matrix.clear()# Limpa o ecrã LED[cite: 1]

        # 5. Preto / Preto (Cruzamento)
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:# Se detetar linha preta em ambos os sensores[cite: 1]
            light_matrix.show_image(light_matrix.IMAGE_YES)# Exibe ícone de confirmação[cite: 1]
            cfg_p = CFG_PRETO_PRETO# Carrega parâmetros de cruzamento[cite: 1]
            motor.run_for_time(# Move motor direito pelo tempo configurado[cite: 1]
                m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"]
            )
            await motor.run_for_time(# Move motor esquerdo pelo tempo configurado[cite: 1]
                m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"]
            )
            limite = CFG_CORES["limite_reflexao_cruzamento"]# Obtém o limite de reflexão[cite: 1]
            while (# Enquanto ambos os sensores estiverem a ver branco pós-cruzamento[cite: 1]
                color_sensor.reflection(s_dir) > limite
                and color_sensor.reflection(s_esq) > limite
            ):
                motor.run(m_dir, -cfg_p["vel_frente_dir"])# Mantém o motor direito em movimento[cite: 1]
                motor.run(m_esq, cfg_p["vel_frente_esq"])# Mantém o motor esquerdo em movimento[cite: 1]
            await semiseguelinha()# Executa o PID suave para retomar a linha com precisão[cite: 1]
            light_matrix.clear()# Limpa a matriz de LED[cite: 1]

        # 6. Seguidor de Linha PID Padrão
        else:# Caso geral de acompanhamento de linha PID na pista[cite: 1]
            valor_esq = color_sensor.reflection(s_esq)# Obtém reflexão da esquerda[cite: 1]
            valor_dir = color_sensor.reflection(s_dir)# Obtém reflexão da direita[cite: 1]
            erro = valor_esq - valor_dir# Calcula erro (diferença de cor entre os sensores)[cite: 1]
            cfg_segue_linha = CFG_SEGUE_LINHA# Carrega os ganhos PID[cite: 1]

            if (# Se o erro estiver dentro da margem de tolerância (robô centrado)[cite: 1]
                -cfg_segue_linha["limiar_erro"]
                < erro
                < cfg_segue_linha["limiar_erro"]
            ):
                motor.run(m_dir, cfg_segue_linha["vel_branco"])# Avança à velocidade de reta[cite: 1]
                motor.run(m_esq, -cfg_segue_linha["vel_branco"])# Avança à velocidade de reta[cite: 1]
                run_white = True# Marca flag indicando pista reta/branca[cite: 1]
            else:# Se precisar de correção de trajetória[cite: 1]
                run_white = False# Desmarca flag[cite: 1]
                if abs(erro) > 65:# Se a curva for extremamente acentuada[cite: 1]
                    vel_base_atual = 0# Zera a velocidade base para focar no giro[cite: 1]
                elif abs(erro) > 35:# Se for uma curva moderada[cite: 1]
                    vel_base_atual = 100# Reduz a velocidade base[cite: 1]
                else:# Curva leve[cite: 1]
                    vel_base_atual = cfg_segue_linha["vel_base"]# Mantém velocidade base nominal[cite: 1]

                integral = clamp(# Calcula o acúmulo da integral com trava anti-windup[cite: 1]
                    integral + erro,
                    -cfg_segue_linha["max_integral"],
                    cfg_segue_linha["max_integral"],
                )
                derivada = erro - erro_anterior# Calcula a variação do erro (Derivativa)[cite: 1]
                correcao = CFG_GERAL["ganho_extra"] * (# Calcula o valor total da correção PID[cite: 1]
                    cfg_segue_linha["controle_brusco"] * erro
                    + cfg_segue_linha["ajuste_fino"] * integral
                    + cfg_segue_linha["freio"] * derivada
                )
                erro_anterior = erro# Atualiza o erro anterior[cite: 1]
                vel_esq = clamp(# Aplica correção e limita a velocidade do motor esquerdo[cite: 1]
                    CFG_GERAL["sentido_global"] * vel_base_atual + correcao,
                    -cfg_segue_linha["max_power"],
                    cfg_segue_linha["max_power"],
                )
                vel_dir = clamp(# Aplica correção e limita a velocidade do motor direito[cite: 1]
                    CFG_GERAL["sentido_global"] * vel_base_atual - correcao,
                    -cfg_segue_linha["max_power"],
                    cfg_segue_linha["max_power"],
                )
                motor.run(m_esq, -int(vel_esq))# Atualiza a velocidade física do motor esquerdo[cite: 1]
                motor.run(m_dir, int(vel_dir))# Atualiza a velocidade física do motor direito[cite: 1]

        await runloop.sleep_ms(10)# Aguarda 10ms antes de reiniciar o loop principal[cite: 1]

# =========================================================================================================
# EXECUÇÃO DO PROGRAMA
# =========================================================================================================
runloop.run(main())# Inicia o loop de eventos e executa a função principal `main`[cite: 1]
