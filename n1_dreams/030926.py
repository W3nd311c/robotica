# ==============================================================================
# ROBÔ SEGUELINHA + SALA DE MISSÃO AVANÇADA (VERSÃO INTEGRADA COM RETORNO)
# ==============================================================================
# Importa módulos de cor, sensor, distância, hub, matemática, motor e loop.
# Exemplo: 'color' define cores, 'motor' controla os motores do robô.
import color
import color_sensor
import distance_sensor
import hub
import math
import motor
import runloop
# Importa sensores de movimento, portas e matriz de luz do hub.
# Exemplo: 'motion_sensor' mede ângulos, 'port' mapeia conexões físicas.
from hub import motion_sensor, port, light_matrix
# Importa funções de tempo para pausas e medições.
# Exemplo: 'sleep_ms' pausa o código por milissegundos.
from time import sleep, ticks_diff, ticks_ms, time

# ==============================================================================
# FUNÇÃO DE SOM (BEEP NO INÍCIO)
# ==============================================================================
def beep_inicializacao():
    try:
        hub.sound.beep(880, 200)
        runloop.sleep_ms(100)
        hub.sound.beep(1100, 300)
    except:
        pass
    print("[SISTEMA] Robô Inicializado. Aguardando sensores...")

# ==============================================================================
# 1. CONFIGURAÇÕES E DICIONÁRIOS
# ==============================================================================
# Mapeia as portas físicas dos motores e sensores.
# Exemplo: motor esquerdo conectado à porta B, sensor de cor à porta D.
CFG_PORTAS = {
    "motor_esq": port.B,        # Porta do motor esquerdo (ex: B).
    "motor_dir": port.A,        # Porta do motor direito (ex: A).
    "sensor_esq": port.D,    # Porta do sensor de cor esquerdo (ex: D).
    "sensor_dir": port.C,    # Porta do sensor de cor direito (ex: C).
    "sensor_frente": port.F,    # Porta do sensor ultrassônico frontal (ex: F).
}

# Configurações gerais de comportamento do robô.
# Exemplo: 'vel_padrao' define velocidade base de movimento.
CFG_GERAL = {
    "sentido_global": 1,        # Sentido de rotação (1 = normal, -1 = invertido).
    "ganho_extra": 1,        # Multiplicador extra para correções.
    "vel_padrao": 250,        # Velocidade padrão em graus/segundo.
    "vel_giro": 150,            # Velocidade de giro em graus/segundo.
    "graus_por_cm": 20.4,    # Graus do motor por centímetro percorrido.
    "cor_cego": -1,            # Valor para cor não detectada.
}

# --- BIBLIOTECA DO SEGUE LINHA PRINCIPAL ---
# Define ganhos do controlador para seguir a linha.
# Exemplo: 'controle_brusco' reage imediatamente ao erro de posição.
CFG_SEGUE_LINHA = {
    "controle_brusco": 22.0,    # Ganho proporcional (reação imediata).
    "ajuste_fino": 0.0,        # Ganho integral (acúmulo de erro).
    "freio": 0.01,            # Ganho derivativo (suaviza mudanças).
    "max_power": 500,        # Potência máxima dos motores.
    "max_integral": 1000,    # Limite do acúmulo integral.
    "vel_base": 220,            # Velocidade base ao seguir linha.
    "vel_branco": 220,        # Velocidade em área branca (corrigido para 220).
    "limiar_erro": 10,        # Tolerância de erro antes de corrigir.
}

# --- BIBLIOTECA DO SEMI-SEGUE LINHA (Após cruzamento) ---
# Define ganhos para correção suave após cruzamentos.
# Exemplo: 'controle_brusco' menor para ajustes mais delicados.
CFG_SEMI_SEGUE_LINHA = {
    "controle_brusco": 10.0,    # Ganho proporcional reduzido.
    "ajuste_fino": 0.0,        # Sem ação integral.
    "freio": 0.001,            # Frenagem derivativa mínima.
    "max_power": 250,        # Potência máxima limitada.
    "max_integral": 1000,    # Limite integral.
    "vel_base": 120,            # Velocidade base reduzida.
    "vel_branco": 120,        # Velocidade em branco.
    "limiar_erro": 15,        # Tolerância maior de erro.
    "graus_correcao_limao": 50, # Graus de correção ao detectar limão.
    "vel_correcao_limao": 75,# Velocidade de correção no limão.
}

# --- BIBLIOTECA DOS LIMÕES ---
# Define comportamentos ao detectar marcadores limão.
# Exemplo: 'graus_confirmacao' avança para confirmar detecção.
CFG_LIMAO = {
    "graus_confirmacao": 20,        # Graus para confirmar detecção.
    "graus_recuo_duplo": 180,    # Graus de recuo para giro duplo.
    "angulo_duplo": 1440,        # Ângulo de giro duplo (ex: 5 voltas).
    "graus_avanco_simples": 280,    # Graus de avanço para giro simples.
    "angulo_esq": -80,            # Ângulo de giro à esquerda.
    "angulo_dir": 80,            # Ângulo de giro à direita.
    "vel_avanco": 250,            # Velocidade de avanço.
    "vel_giro": 250,                # Velocidade de giro.
}

# --- BIBLIOTECA DO PRETO/PRETO ---
# Define comportamentos em cruzamentos preto/preto.
# Exemplo: 'tempo_frente' avança por tempo determinado.
CFG_PRETO_PRETO = {
    "tempo_frente": 1000,        # Tempo de avanço em ms.
    "vel_frente_dir": 180,        # Velocidade do motor direito.
    "vel_frente_esq": 120,        # Velocidade do motor esquerdo.
    "iteracoes_semi_pid": 25,    # Iterações do semi-segue linha.
}

# --- BIBLIOTECA DO OBJETO (Desvio Quadrado com Frente 3) ---
# Define comportamentos para desvio de objetos.
# Exemplo: 'distancia_minima_mm' aciona desvio a 50mm.
CFG_OBJETO = {
    "distancia_minima_mm": 50,    # Distância mínima para desvio.
    "lado_desvio": "direita",    # Lado preferencial de desvio.
    "graus_recuo_inicial": 180,    # Graus de recuo inicial.
    "graus_frente_1": 790,        # Primeiro segmento de frente.
    "graus_frente_2": 1440,        # Segundo segmento de frente.
    "graus_frente_3": 850,        # Terceiro segmento de frente.
    "graus_recuo_final": 90,        # Graus de recuo final.
    "vel_giro": 150,                # Velocidade de giro.
    "vel_avanco": 250,            # Velocidade de avanço (corrigido para 250).
}

# --- BIBLIOTECA DA MISSÃO AVANÇADA ---
# Define comportamentos da sala de missão.
# Exemplo: 'tempo_maximo_s' limita tempo de busca a 60s.
CFG_MISSAO = {
    "tempo_maximo_s": 60,            # Tempo máximo de missão.
    "graus_entrada_sala": 900,        # Graus para entrar na sala.
    "vel_frente_busca": 300,            # Velocidade de busca.
    "distancia_ultrassonico_mm": 90,    # Distância do ultrassônico.
    "area_missao": {                    # Configuração da área de missão.
        "vel_frente": 120,            # Velocidade de frente.
        "tempo_frente_ms": 1000,        # Tempo de frente.
        "tempo_pausa_ms": 1000,        # Tempo de pausa.
        "graus_recuo": 1440,            # Graus de recuo.
        "vel_recuo": 250,            # Velocidade de recuo.
        "lado_giro": "direita",        # Lado do giro.
        "vel_giro": 150,                # Velocidade do giro.
    },
    "muro": {                        # Configuração do muro.
        "vel_frente": 150,            # Velocidade de frente.
        "tempo_frente_ms": 500,        # Tempo de frente.
        "tempo_pausa_ms": 1000,        # Tempo de pausa.
        "graus_recuo": 90,            # Graus de recuo.
        "vel_recuo": 250,            # Velocidade de recuo.
        "angulo_base": 90,            # Ângulo base do giro.
        "incremento": 15,            # Incremento por muro (corrigido para 15).
        "lado_giro": "direita",        # Lado do giro.
        "vel_giro": 150,                # Velocidade do giro.
    },
    "saida": {                        # Configuração de saída.
        "vel_maxima": 300,            # Velocidade máxima.
        "vel_giro": 150,                # Velocidade de giro.
        "distancia_objeto_mm": 120,    # Distância do objeto.
        "graus_recuo_objeto": 180,    # Graus de recuo.
        "angulo_giro_objeto": 45,    # Ângulo de giro.
        "lado_giro_objeto": "direita",# Lado do giro (corrigido para direita).
    },
}

# ==============================================================================
# 2. VARIÁVEIS GLOBAIS DE ATRIBUIÇÃO
# ==============================================================================
# Atribui portas dos motores e sensores a variáveis curtas.
# Exemplo: 'm_esq' controla o motor esquerdo diretamente.
m_esq = CFG_PORTAS["motor_esq"]    # Motor esquerdo.
m_dir = CFG_PORTAS["motor_dir"]    # Motor direito.
s_esq = CFG_PORTAS["sensor_esq"]    # Sensor de cor esquerdo.
s_dir = CFG_PORTAS["sensor_dir"]    # Sensor de cor direito.
s_frente = CFG_PORTAS["sensor_frente"]# Sensor ultrassônico frontal.

# Define polaridade dos motores baseada no sentido global.
# Exemplo: POLARIDADE_ESQ = -1 inverte direção do motor esquerdo.
POLARIDADE_ESQ = -1 * CFG_GERAL["sentido_global"]# Polaridade esquerda.
POLARIDADE_DIR = 1 * CFG_GERAL["sentido_global"]    # Polaridade direita.

# ==============================================================================
# 3. FUNÇÕES AUXILIARES, GIROSCÓPIO E MOVIMENTO
# ==============================================================================
# Limita um valor entre mínimo e máximo.
# Exemplo: clamp(150, 0, 100) retorna 100.
def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

# Define cores e limites de detecção.
# Exemplo: 'limao' corresponde à cor GREEN do sensor.
CFG_CORES = {
    "preto": color.BLACK,            # Cor preta.
    "branco": color.WHITE,            # Cor branca.
    "limao": color.GREEN,            # Cor limão (verde).
    "fogo": color.RED,                # Cor fogo (vermelho).
    "prata_reflexao_min": 82,        # Limite mínimo de reflexão para prata.
    "prata_rgbi_min": 750,            # Limite mínimo RGBI para prata.
    "limite_reflexao_cruzamento": 85,# Limite de reflexão para cruzamento.
}

# Verifica se há fita prata nos sensores.
# Exemplo: retorna True se reflexão e RGBI indicarem prata.
def verificar_prata():
    ref_esq = color_sensor.reflection(s_esq)    # Reflexão esquerda.
    ref_dir = color_sensor.reflection(s_dir)    # Reflexão direita.
    limite_ref = CFG_CORES["prata_reflexao_min"]    # Limite de reflexão.

    # Verifica se algum sensor ultrapassa o limite de reflexão.
    # Exemplo: ref_esq = 90 > 82 aciona a verificação RGBI.
    if ref_esq >= limite_ref or ref_dir >= limite_ref:
        c_esq = color_sensor.rgbi(s_esq)    # RGBI esquerdo.
        c_dir = color_sensor.rgbi(s_dir)    # RGBI direito.
        min_rgbi = CFG_CORES["prata_rgbi_min"]# Limite RGBI.

        # Função auxiliar para verificar se cor é prata.
        # Exemplo: cor = (800, 800, 800) retorna True.
        def eh_prata(cor):
            if cor is None:
                return False
            return cor[0] >= min_rgbi and cor[1] >= min_rgbi and cor[2] >= min_rgbi

        # Confirma prata se reflexão e RGBI forem válidos.
        # Exemplo: ref_esq = 90 e eh_prata(c_esq) = True.
        if (ref_esq >= limite_ref and eh_prata(c_esq)) or (
            ref_dir >= limite_ref and eh_prata(c_dir)
        ):
            print("[PRATA CONFIRMADO VIA REFLEXAO + RGBI]")
            return True

    return False

# Obtém o ângulo yaw (orientação) do giroscópio.
# Exemplo: retorna 45.0 graus de rotação.
def obter_yaw():
    try:
        return float(motion_sensor.yaw_angle())# Ângulo yaw direto.
    except AttributeError:
        return float(motion_sensor.tilt_angles()[0]) / 10.0# Fallback para tilt.

# Gira o robô usando giroscópio até atingir ângulo alvo.
# Exemplo: girar_giroscopio(90, 150) gira 90° a 150°/s.
async def girar_giroscopio(angulo_alvo, velocidade):
    if angulo_alvo == 0:
        return

    # Reseta o yaw para zero antes do giro.
    # Exemplo: motion_sensor.reset_yaw(0) zera a orientação.
    try:
        motion_sensor.reset_yaw(0)
    except AttributeError:
        pass
    await runloop.sleep_ms(50)    # Pausa curta para estabilizar.

    print("--- Iniciando Giro ---")
    yaw_inicial = obter_yaw()    # Lê orientação inicial.
    angulo_viajado = 0            # Acumula ângulo percorrido.

    # Define direção do giro baseado no sinal do ângulo.
    # Exemplo: angulo_alvo > 0 gira para direita.
    if angulo_alvo > 0:
        motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Motor esquerdo avança.
        motor.run(m_dir, -velocidade * POLARIDADE_DIR)# Motor direito recua.
    else:
        motor.run(m_esq, -velocidade * POLARIDADE_ESQ)# Motor esquerdo recua.
        motor.run(m_dir, velocidade * POLARIDADE_DIR)# Motor direito avança.

    yaw_anterior = yaw_inicial    # Armazena yaw anterior para delta.
    t_timeout = ticks_ms()        # Marca tempo inicial para timeout.

    # Loop até atingir ângulo alvo ou timeout.
    # Exemplo: angulo_viajado = 85 < 90 continua girando.
    while abs(angulo_viajado) < abs(angulo_alvo):
        if ticks_diff(ticks_ms(), t_timeout) > 4000:
            print("[AVISO] Giro travado! Abortando.")
            break

        yaw_atual = obter_yaw()# Lê yaw atual.
        delta = yaw_atual - yaw_anterior# Calcula variação.

        # Ajusta delta para evitar saltos de 360°.
        # Exemplo: delta = 200 vira -160.
        if delta > 180:
            delta -= 360
        elif delta < -180:
            delta += 360

        angulo_viajado += delta# Acumula ângulo percorrido.
        yaw_anterior = yaw_atual# Atualiza yaw anterior.
        await runloop.sleep_ms(10)    # Pausa curta entre leituras.

    motor.run(m_esq, 0)# Para motor esquerdo.
    motor.run(m_dir, 0)# Para motor direito.
    await runloop.sleep_ms(50)    # Pausa para estabilizar.

# Move o robô para frente por tempo determinado.
# Exemplo: mover_frente_por_tempo(1000, 200) avança 1s a 200°/s.
async def mover_frente_por_tempo(tempo_ms, velocidade):
    motor.run(m_esq, velocidade * POLARIDADE_ESQ)# Motor esquerdo avança.
    motor.run(m_dir, velocidade * POLARIDADE_DIR)# Motor direito avança.
    await runloop.sleep_ms(tempo_ms)    # Aguarda tempo especificado.

# Para os motores por tempo opcional.
# Exemplo: parar_motores(500) para por 500ms.
async def parar_motores(tempo_ms=0):
    motor.run(m_esq, 0)# Para motor esquerdo.
    motor.run(m_dir, 0)# Para motor direito.
    if tempo_ms > 0:
        await runloop.sleep_ms(tempo_ms)    # Pausa se tempo > 0.

# Recua os motores por graus especificados.
# Exemplo: recuar_motores(180, 200) recua 180° a 200°/s.
async def recuar_motores(graus, velocidade):
    motor.run_for_degrees(m_esq, graus, -velocidade * POLARIDADE_ESQ)# Esquerdo recua.
    await motor.run_for_degrees(m_dir, graus, -velocidade * POLARIDADE_DIR)# Direito recua.

# Avança os motores por graus especificados.
# Exemplo: avancar_motores(360, 250) avança 360° a 250°/s.
async def avancar_motores(graus, velocidade):
    motor.run_for_degrees(m_esq, graus, velocidade * POLARIDADE_ESQ)# Esquerdo avança.
    await motor.run_for_degrees(m_dir, graus, velocidade * POLARIDADE_DIR)# Direito avança.

# ==============================================================================
# 4. SUB-AÇÕES DA SALA DE MISSÃO
# ==============================================================================
# Executa ação na área de missão (limão ou fogo).
# Exemplo: acao_area_missao(cfg, "Limão") avança, pausa, recua e gira.
async def acao_area_missao(cfg, cor_nome):
    print("[MISSAO] Area de missao:", cor_nome)# Log da ação.
    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Avança.
    await parar_motores(cfg["tempo_pausa_ms"])# Pausa.
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Recua.
    mult = 1 if cfg["lado_giro"] == "direita" else -1# Define direção do giro.
    await girar_giroscopio(90 * mult, cfg["vel_giro"])# Gira 90°.

# Executa ação ao detectar muro.
# Exemplo: acao_muro(cfg, 2) gira 90° + (50° * 2) = 190°.
async def acao_muro(cfg, incrementacao_muro):
    angulo_giro = cfg["angulo_base"] + (cfg["incremento"] * incrementacao_muro)# Calcula ângulo.
    print(
        "[MISSAO] Muro detectado! Incremento:",
        incrementacao_muro,
        "Angulo:",
        angulo_giro,
    )# Log da ação.

    await mover_frente_por_tempo(cfg["tempo_frente_ms"], cfg["vel_frente"])# Avança.
    await parar_motores(cfg["tempo_pausa_ms"])# Pausa.
    await recuar_motores(cfg["graus_recuo"], cfg["vel_recuo"])# Recua.
    mult = 1 if cfg["lado_giro"] == "direita" else -1# Define direção do giro.
    await girar_giroscopio(angulo_giro * mult, cfg["vel_giro"])# Gira.
    return incrementacao_muro + 1# Incrementa contador de muros.

# Busca linha de saída da missão.
# Exemplo: acao_saida(cfg_saida) procura preto ou desvia de objeto.
async def acao_saida(cfg_saida):
    print("[MISSAO] Buscando linha de saida...")# Log de busca.
    while True:
        c_esq = color_sensor.color(s_esq)# Cor esquerda.
        c_dir = color_sensor.color(s_dir)# Cor direita.

        # Verifica se linha preta foi encontrada.
        # Exemplo: c_esq = BLACK aciona retorno.
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            await parar_motores()# Para motores.
            await avancar_motores(90, cfg_saida["vel_maxima"])# Avança pequeno trecho.
            print("[MISSAO] Saida encontrada!")# Log de sucesso.
            break

        dist = distance_sensor.distance(s_frente)# Distância frontal.
        # Verifica objeto à frente.
        # Exemplo: dist = 100 < 120 aciona desvio.
        if dist is not None and 0 <= dist < cfg_saida["distancia_objeto_mm"]:
            await parar_motores()# Para motores.
            await recuar_motores(cfg_saida["graus_recuo_objeto"], cfg_saida["vel_maxima"])# Recua.
            mult = 1 if cfg_saida["lado_giro_objeto"] == "direita" else -1# Direção do giro.
            await girar_giroscopio(cfg_saida["angulo_giro_objeto"] * mult, cfg_saida["vel_giro"])# Gira.
            continue

        motor.run(m_esq, cfg_saida["vel_maxima"] * POLARIDADE_ESQ)# Avança esquerdo.
        motor.run(m_dir, cfg_saida["vel_maxima"] * POLARIDADE_DIR)# Avança direito.
        await runloop.sleep_ms(20)# Pausa curta.

# ==============================================================================
# 5. LÓGICA PRINCIPAL DA SALA DE MISSÃO
# ==============================================================================
# Executa a missão completa na sala.
# Exemplo: missao() entra, navega, detecta cores e retorna ao segue linha.
async def missao():
    cfg = CFG_MISSAO# Carrega configuração da missão.
    incrementacao_muro = 0# Contador de muros detectados.

    print("[MISSAO] Entrando na sala...")# Log de entrada.
    light_matrix.show_image(light_matrix.IMAGE_ARROW_SW)# Mostra seta no display.

    await avancar_motores(cfg["graus_entrada_sala"], cfg["vel_frente_busca"])# Entra na sala.
    print("[MISSAO] Navegacao iniciada...")# Log de início.

    t_inicio = ticks_ms()# Marca tempo inicial.
    tempo_limite_ms = cfg["tempo_maximo_s"] * 1000# Tempo limite em ms.

    # Loop principal da missão.
    # Exemplo: enquanto tempo < 60s, busca cores e objetos.
    while ticks_diff(ticks_ms(), t_inicio) < tempo_limite_ms:
        dist_frente = distance_sensor.distance(s_frente)# Distância frontal.
        c_esq = color_sensor.color(s_esq)# Cor esquerda.
        c_dir = color_sensor.color(s_dir)# Cor direita.

        # Verifica objeto à frente.
        # Exemplo: dist_frente = 80 < 90 aciona detecção.
        if (
            dist_frente is not None
            and 0 <= dist_frente < cfg["distancia_ultrassonico_mm"]
        ):
            if c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
                await acao_area_missao(cfg["area_missao"], "Limão")# Ação limão.
                continue
            elif c_esq == CFG_CORES["fogo"] or c_dir == CFG_CORES["fogo"]:
                await acao_area_missao(cfg["area_missao"], "Fogo")# Ação fogo.
                continue
            elif c_esq == CFG_CORES["branco"] and c_dir == CFG_CORES["branco"]:
                incrementacao_muro = await acao_muro(cfg["muro"], incrementacao_muro)# Ação muro.
                continue

        # Verifica linha preta para retorno.
        # Exemplo: c_esq = BLACK aciona retorno ao segue linha.
        if c_esq == CFG_CORES["preto"] or c_dir == CFG_CORES["preto"]:
            print("[MISSAO] Linha preta encontrada! Retornando ao segue-linha...")# Log.
            light_matrix.show_image(light_matrix.IMAGE_ARROW_E)# Mostra seta.

            await parar_motores(100)# Pausa curta.

            # --- AJUSTE DE ROTAÇÃO APÓS ACHAR O PRETO ---
            # Altere o valor 30 para o ângulo desejado (positivo para direita, negativo para esquerda)
            # Exemplo: 50 gira 50° para direita.
            await girar_giroscopio(30, 150)
            # -------------------------------------------

            await avancar_motores(80, 200)# Avança pequeno trecho.
            return

        motor.run(m_esq, cfg["vel_frente_busca"] * POLARIDADE_ESQ)# Avança esquerdo.
        motor.run(m_dir, cfg["vel_frente_busca"] * POLARIDADE_DIR)# Avança direito.
        await runloop.sleep_ms(20)# Pausa curta.

    print("[MISSAO] Tempo limite atingido! Buscando saida...")# Log de timeout.
    await acao_saida(cfg["saida"])# Busca saída.

# ==============================================================================
# 6. ROTINAS DO SEGUIDOR DE LINHA (PISTA)
# ==============================================================================
# Executa semi-segue linha após cruzamento.
# Exemplo: semiseguelinha() corrige trajetória por 25 iterações.
async def semiseguelinha(integral=0, erro_anterior=0):
    for _ in range(CFG_PRETO_PRETO["iteracoes_semi_pid"]):# Loop de iterações.
        if color_sensor.color(s_esq) == CFG_CORES["limao"]:# Detecta limão esquerdo.
            motor.run(m_dir, 0)# Para motor direito.
            await motor.run_for_degrees(
                m_esq,
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],
                -CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],
            )# Gira esquerdo para corrigir.
        elif color_sensor.color(s_dir) == CFG_CORES["limao"]:# Detecta limão direito.
            motor.run(m_esq, 0)# Para motor esquerdo.
            await motor.run_for_degrees(
                m_dir,
                CFG_SEMI_SEGUE_LINHA["graus_correcao_limao"],
                CFG_SEMI_SEGUE_LINHA["vel_correcao_limao"],
            )# Gira direito para corrigir.
        else:
            valor_esq = color_sensor.reflection(s_esq)# Reflexão esquerda.
            valor_dir = color_sensor.reflection(s_dir)# Reflexão direita.
            erro = valor_esq - valor_dir# Calcula erro.

            # Verifica se erro está dentro da tolerância.
            # Exemplo: erro = 5 < 15 mantém velocidade constante.
            if -CFG_SEMI_SEGUE_LINHA["limiar_erro"] < erro < CFG_SEMI_SEGUE_LINHA["limiar_erro"]:
                motor.run(m_esq, -CFG_SEMI_SEGUE_LINHA["vel_branco"])# Esquerdo constante.
                motor.run(m_dir, CFG_SEMI_SEGUE_LINHA["vel_branco"])# Direito constante.
            else:
                integral = clamp(
                    integral + erro,
                    -CFG_SEMI_SEGUE_LINHA["max_integral"],
                    CFG_SEMI_SEGUE_LINHA["max_integral"],
                )# Acumula erro integral.
                derivada = erro - erro_anterior# Calcula derivada.
                correcao = CFG_GERAL["ganho_extra"] * (
                    CFG_SEMI_SEGUE_LINHA["controle_brusco"] * erro
                    + CFG_SEMI_SEGUE_LINHA["ajuste_fino"] * integral
                    + CFG_SEMI_SEGUE_LINHA["freio"] * derivada
                )# Calcula correção PID.
                erro_anterior = erro# Atualiza erro anterior.

                vel_esq = clamp(
                    CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] + correcao,
                    -CFG_SEMI_SEGUE_LINHA["max_power"],
                    CFG_SEMI_SEGUE_LINHA["max_power"],
                )# Velocidade esquerda.
                vel_dir = clamp(
                    CFG_GERAL["sentido_global"] * CFG_SEMI_SEGUE_LINHA["vel_base"] - correcao,
                    -CFG_SEMI_SEGUE_LINHA["max_power"],
                    CFG_SEMI_SEGUE_LINHA["max_power"],
                )# Velocidade direita.

                motor.run(m_esq, -int(vel_esq))# Aplica velocidade esquerda.
                motor.run(m_dir, int(vel_dir))# Aplica velocidade direita.

        await runloop.sleep_ms(50)# Pausa entre iterações.
    await parar_motores()# Para motores ao final.

# ==============================================================================
# 7. FUNÇÃO DE SOM (BEEP NO INÍCIO)
# ==============================================================================
# Emite beeps de inicialização.
# Exemplo: beep_inicializacao() toca 880Hz e 1100Hz.
def beep_inicializacao():
    try:
        hub.sound.beep(8, 2)# Primeiro beep.
        runloop.sleep_ms(100)# Pausa.
        hub.sound.beep(1, 3)# Segundo beep.
    except:
        pass
    print("[SISTEMA] Robô Inicializado. Aguardando sensores...")# Log.

# ==============================================================================
# 8. FUNÇÃO PRINCIPAL (LOOP CONTÍNUO)
# ==============================================================================
# Função principal que executa o robô.
# Exemplo: main() lê sensores e decide ações.
async def main(integral=0, erro_anterior=0, run_white=False):
    light_matrix.clear()# Limpa display.
    beep_inicializacao()# Toca beep.

    while True:# Loop infinito.
        dist_frente = distance_sensor.distance(s_frente)# Distância frontal.
        c_esq = color_sensor.color(s_esq)# Cor esquerda.
        c_dir = color_sensor.color(s_dir)# Cor direita.

        # 1. Parada no Fogo
        # Exemplo: c_dir = c_esq = FIRE para o robô.
        if c_dir == CFG_CORES["fogo"] and c_esq == CFG_CORES["fogo"]:
            light_matrix.show_image(light_matrix.IMAGE_HEART)# Mostra coração.
            await parar_motores()# Para motores.
            break

        # 2. Fita Prata
        # Exemplo: verificar_prata() = True aciona missão.
        elif verificar_prata():
            await missao()# Executa missão.

        # 3. Objeto (Com Frente 1, Frente 2 e Frente 3)
        # Exemplo: dist_frente = 40 < 50 aciona desvio.
        elif (
            dist_frente is not None
            and 0 <= dist_frente < CFG_OBJETO["distancia_minima_mm"]
        ):
            print("OBJETO DETECTADO. Iniciando Desvio Geometrico.")# Log.
            light_matrix.show_image(light_matrix.IMAGE_SMILE)# Mostra sorriso.

            cfg_obs = CFG_OBJETO# Carrega configuração.
            vel_a = cfg_obs["vel_avanco"]# Velocidade de avanço.
            vel_g = cfg_obs["vel_giro"]# Velocidade de giro.
            mult = 1 if cfg_obs["lado_desvio"] == "direita" else -1# Direção.

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_inicial"], -vel_a)# Recuo direito.
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_inicial"], vel_a)# Recuo esquerdo.
            await girar_giroscopio(90 * mult, vel_g)# Gira 90°.

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_1"], vel_a)# Frente 1 direito.
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_1"], -vel_a)# Frente 1 esquerdo.
            await girar_giroscopio(-90 * mult, vel_g)# Gira -90°.

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_2"], vel_a)# Frente 2 direito.
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_2"], -vel_a)# Frente 2 esquerdo.
            await girar_giroscopio(-90 * mult, vel_g)# Gira -90°.

            motor.run_for_degrees(m_dir, cfg_obs["graus_frente_3"], vel_a)# Frente 3 direito.
            await motor.run_for_degrees(m_esq, cfg_obs["graus_frente_3"], -vel_a)# Frente 3 esquerdo.
            await girar_giroscopio(90 * mult, vel_g)# Gira 90°.

            motor.run_for_degrees(m_dir, cfg_obs["graus_recuo_final"], -vel_a)# Recuo final direito.
            await motor.run_for_degrees(m_esq, cfg_obs["graus_recuo_final"], vel_a)# Recuo final esquerdo.

            integral = 0# Reseta integral.
            erro_anterior = 0# Reseta erro anterior.
            light_matrix.clear()# Limpa display.

        # 4. Marcadores Limão
        # Exemplo: c_esq = LIMAO aciona giro.
        elif c_esq == CFG_CORES["limao"] or c_dir == CFG_CORES["limao"]:
            cfg_v = CFG_LIMAO# Carrega configuração.
            motor.run_for_degrees(m_dir, cfg_v["graus_confirmacao"], cfg_v["vel_avanco"])# Confirma direito.
            await motor.run_for_degrees(m_esq, cfg_v["graus_confirmacao"], -cfg_v["vel_avanco"])# Confirma esquerdo.

            c_esq_confirma = color_sensor.color(s_esq)# Cor esquerda confirmada.
            c_dir_confirma = color_sensor.color(s_dir)# Cor direita confirmada.

            # Verifica limão duplo.
            # Exemplo: ambos sensores = LIMAO aciona giro duplo.
            if (
                c_esq_confirma == CFG_CORES["limao"]
                and c_dir_confirma == CFG_CORES["limao"]
            ) or (c_esq == CFG_CORES["limao"] and c_dir == CFG_CORES["limao"]):
                light_matrix.show_image(light_matrix.IMAGE_SURPRISED)# Mostra surpresa.

                motor.run_for_degrees(m_dir, cfg_v["graus_recuo_duplo"], -cfg_v["vel_avanco"])# Recuo direito.
                await motor.run_for_degrees(m_esq, cfg_v["graus_recuo_duplo"], cfg_v["vel_avanco"])# Recuo esquerdo.
                await girar_giroscopio(cfg_v["angulo_duplo"], cfg_v["vel_giro"])# Gira duplo.
                light_matrix.clear()# Limpa display.

            # Verifica limão esquerdo.
            # Exemplo: c_esq = LIMAO aciona giro à esquerda.
            elif (
                c_esq_confirma == CFG_CORES["limao"]
                or c_esq == CFG_CORES["limao"]
            ):
                light_matrix.show_image(light_matrix.IMAGE_ARROW_S)# Mostra seta sul.

                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])# Avanço direito.
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])# Avanço esquerdo.
                await girar_giroscopio(cfg_v["angulo_esq"], cfg_v["vel_giro"])# Gira esquerda.
                light_matrix.clear()# Limpa display.

            # Verifica limão direito.
            # Exemplo: c_dir = LIMAO aciona giro à direita.
            elif (
                c_dir_confirma == CFG_CORES["limao"]
                or c_dir == CFG_CORES["limao"]
            ):
                light_matrix.show_image(light_matrix.IMAGE_ARROW_N)# Mostra seta norte.

                motor.run_for_degrees(m_dir, cfg_v["graus_avanco_simples"], cfg_v["vel_avanco"])# Avanço direito.
                await motor.run_for_degrees(m_esq, cfg_v["graus_avanco_simples"], -cfg_v["vel_avanco"])# Avanço esquerdo.
                await girar_giroscopio(cfg_v["angulo_dir"], cfg_v["vel_giro"])# Gira direita.
                light_matrix.clear()# Limpa display.

        # 5. Preto / Preto (Cruzamento)
        # Exemplo: c_dir = c_esq = PRETO aciona cruzamento.
        elif c_dir == CFG_CORES["preto"] and c_esq == CFG_CORES["preto"]:
            cfg_p = CFG_PRETO_PRETO# Carrega configuração.
            motor.run_for_time(m_dir, cfg_p["tempo_frente"], cfg_p["vel_frente_dir"])# Frente direito.
            await motor.run_for_time(m_esq, cfg_p["tempo_frente"], -cfg_p["vel_frente_esq"])# Frente esquerdo.

            limite = CFG_CORES["limite_reflexao_cruzamento"]# Limite de reflexão.
            while (
                color_sensor.reflection(s_dir) > limite
                and color_sensor.reflection(s_esq) > limite
            ):# Aguarda sair do cruzamento.
                motor.run(m_dir, -cfg_p["vel_frente_dir"])# Direito recua.
                motor.run(m_esq, cfg_p["vel_frente_esq"])# Esquerdo avança.
            await semiseguelinha()# Executa semi-segue linha.

        # 6. Seguidor de Linha (Segue Linha)
        # Exemplo: erro = 20 aciona correção PID.
        else:
            valor_esq = color_sensor.reflection(s_esq)# Reflexão esquerda.
            valor_dir = color_sensor.reflection(s_dir)# Reflexão direita.
            erro = valor_esq - valor_dir# Calcula erro.
            cfg_segue_linha = CFG_SEGUE_LINHA# Carrega configuração.

            # Verifica se erro está dentro da tolerância.
            # Exemplo: erro = 5 < 10 mantém velocidade constante.
            if -cfg_segue_linha["limiar_erro"] < erro < cfg_segue_linha["limiar_erro"]:
                motor.run(m_dir, cfg_segue_linha["vel_branco"])# Direito constante.
                motor.run(m_esq, -cfg_segue_linha["vel_branco"])# Esquerdo constante.
                run_white = True
            else:
                run_white = False
                if abs(erro) > 65:
                    vel_base_atual = 0# Para em erro grande.
                elif abs(erro) > 35:
                    vel_base_atual = 100# Reduz velocidade.
                else:
                    vel_base_atual = cfg_segue_linha["vel_base"]# Velocidade normal.

                integral = clamp(
                    integral + erro,
                    -cfg_segue_linha["max_integral"],
                    cfg_segue_linha["max_integral"],
                )# Acumula erro integral.
                derivada = erro - erro_anterior# Calcula derivada.
                correcao = CFG_GERAL["ganho_extra"] * (
                    cfg_segue_linha["controle_brusco"] * erro
                    + cfg_segue_linha["ajuste_fino"] * integral
                    + cfg_segue_linha["freio"] * derivada
                )# Calcula correção PID.
                erro_anterior = erro# Atualiza erro anterior.

                vel_esq = clamp(
                    CFG_GERAL["sentido_global"] * vel_base_atual + correcao,
                    -cfg_segue_linha["max_power"],
                    cfg_segue_linha["max_power"],
                )# Velocidade esquerda.
                vel_dir = clamp(
                    CFG_GERAL["sentido_global"] * vel_base_atual - correcao,
                    -cfg_segue_linha["max_power"],
                    cfg_segue_linha["max_power"],
                )# Velocidade direita.

                motor.run(m_esq, -int(vel_esq))# Aplica velocidade esquerda.
                motor.run(m_dir, int(vel_dir))# Aplica velocidade direita.

# ==============================================================================
# EXECUÇÃO DO PROGRAMA
# ==============================================================================
# Inicia o loop principal.
# Exemplo: runloop.run(main()) executa o robô.
runloop.run(main())
